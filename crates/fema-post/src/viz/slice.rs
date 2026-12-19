//! Plane slicing — task M4-07 (contracts §12.6).
//!
//! [`slice_tet10`] cuts a quadratic Tet10 mesh with a [`Plane`] and returns a
//! [`SliceMesh`]: the triangulated cross-section with a nodal scalar field
//! interpolated onto the section vertices. [`slice_unstructured`] does the
//! same for the linear volume cells (tetra, hexahedron, wedge, pyramid) of an
//! [`UnstructuredMesh`](crate::results::UnstructuredMesh).
//!
//! # Algorithm
//!
//! Both functions walk the cells and clip every cell against the plane:
//!
//! 1. The signed distances of the cell's **corner** points decide the classic
//!    linear tetrahedron/plane cases: all corners on one side → nothing to
//!    slice, otherwise the plane crosses 3 or 4 cell edges and the crossing
//!    points (linear projection between the corner distances) form a convex
//!    triangle or quad — the section polygon of the cell.
//! 2. The polygon vertices are sorted CCW around their centroid in an in-plane
//!    basis with `u × v = n̂`, then fan-triangulated, so every triangle is CCW
//!    seen from the plane-normal side (contracts §12.6 winding).
//! 3. Section vertices are merged across cells with a distance-bounded grid
//!    merge (tolerance `1e-9 ·` mesh diagonal — the merge pattern `fema-geometry`
//!    uses for STL vertices), so the same edge crossing computed by two
//!    neighbouring cells becomes one vertex and the slice is one connected
//!    surface per body.
//! 4. For [`slice_tet10`] the field value at a section vertex is the **full
//!    isoparametric evaluation**: the vertex lies on tet edge `(i, j)` at
//!    parameter `s`, its barycentric coordinates are `(1−s)·e_i + s·e_j`
//!    (contracts §2.1 natural-coordinate edge parametrization), and the value
//!    is `Σ N_k(L) · nodal[node_k]` with the quadratic Tet10 shape functions —
//!    mid-edge node data included. For linear unstructured cells the value is
//!    the linear interpolation of the two edge endpoint values.
//!
//! For straight-edged tets (mid-side nodes at the true edge midpoints, the
//! typical structured/testkit case) the isoparametric map is affine, the plane
//! distance is affine, and the corner-tet section *is* the exact section of the
//! quadratic element. For curved Tet10 elements the exact iso-zero contour is
//! a conic; the corner-tet section plus the isoparametric value evaluation is
//! the documented "good enough for visualization" approximation, consistent
//! with the linear corner-tet natural coordinates used by [`crate::locate`].
//!
//! # Robustness
//!
//! * A plane exactly through nodes would put corner distances at zero. The
//!   plane is then **nudged** internally along its normal by `1e-12 ·` mesh
//!   diagonal (a symbolic perturbation) so no corner distance is zero and all
//!   crossing parameters are strictly inside their edges. This shifts section
//!   positions and values by at most `1e-12 ·` diagonal — far below any visual
//!   or testing tolerance. A plane that only *touches* the boundary of the
//!   mesh without crossing it can therefore yield an empty slice or a full
//!   boundary-face section, depending on the nudge direction; the tie is
//!   broken deterministically (the plane moves toward `+normal`).
//! * Mirroring the hardened [`extract_skin`](crate::extract_skin), the
//!   functions never panic on malformed input: tets/cells with out-of-range
//!   node indices or non-finite coordinates are skipped with a
//!   [`tracing::warn!`], too-short value slices are treated as absent, and a
//!   degenerate plane normal yields an empty slice.

use std::collections::HashMap;

use fema_core::ids::{NodeIdx, Vec3};
use fema_core::math::{Aabb, add, cross, dot, norm, normalize, scale, sub};
use fema_core::mesh::Mesh;
use fema_core::topology::TET10_EDGES;
use tracing::warn;

use crate::results::UnstructuredMesh;

/// Relative section-vertex merge tolerance: vertices closer than
/// `MERGE_REL_TOLERANCE ·` mesh diagonal are merged into one. This unifies
/// the round-off (~1 ulp) of the same edge crossing computed by adjacent
/// cells from opposite edge directions while staying far below feature sizes
/// of visual interest.
const MERGE_REL_TOLERANCE: f64 = 1e-9;

/// Relative plane nudge: when a corner point lies exactly on the plane, the
/// plane is shifted along its normal by `NUDGE_REL_TOLERANCE ·` mesh diagonal
/// so no corner distance is zero.
const NUDGE_REL_TOLERANCE: f64 = 1e-12;

/// A cutting plane: an origin point and a normal direction (contracts §12.6).
///
/// `normal` need not be unit length; it is normalized internally. A plane
/// whose normal cannot be normalized (zero or non-finite) slices nothing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plane {
    /// A point on the plane [m].
    pub origin: Vec3,
    /// Normal direction of the plane (any nonzero length).
    pub normal: Vec3,
}

/// Triangulated cross-section of a mesh cut by a plane (contracts §12.6).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SliceMesh {
    /// Section vertex positions [m], referenced by [`SliceMesh::triangles`].
    pub positions: Vec<Vec3>,
    /// Section triangles, CCW seen from the plane-normal side.
    pub triangles: Vec<[u32; 3]>,
    /// Interpolated scalar per section vertex (the given nodal field, or all
    /// zeros when none was given), parallel to [`SliceMesh::positions`].
    pub values: Vec<f64>,
}

impl SliceMesh {
    /// Returns the number of section triangles.
    #[must_use]
    pub fn n_triangles(&self) -> usize {
        self.triangles.len()
    }

    /// Returns the total section area [m²] as the sum of the triangle areas.
    #[must_use]
    pub fn area(&self) -> f64 {
        self.triangles
            .iter()
            .map(|t| {
                let a = self.positions[t[0] as usize];
                let b = self.positions[t[1] as usize];
                let c = self.positions[t[2] as usize];
                norm(cross(sub(b, a), sub(c, a))) / 2.0
            })
            .sum()
    }
}

/// Slices a quadratic Tet10 mesh with a plane (contracts §12.6, task M4-07).
///
/// Every tetrahedron is clipped against the plane using its linear corner
/// tetrahedron (see the [module documentation](self) for the algorithm, the
/// value interpolation and the robustness behavior). The returned
/// [`SliceMesh`] has one connected surface per body: section vertices shared
/// by neighbouring tets are merged, and every triangle is CCW seen from the
/// `plane.normal` side.
///
/// `nodal` is a scalar field indexed by node id; `None` yields all-zero
/// values. A slice shorter than `mesh.nodes.len()` is treated as absent (with
/// a warning) instead of panicking.
pub fn slice_tet10(mesh: &Mesh, plane: &Plane, nodal: Option<&[f64]>) -> SliceMesh {
    let n_nodes = mesh.nodes.len();
    if mesh.tets.is_empty() || n_nodes == 0 {
        return SliceMesh::default();
    }

    // A value slice shorter than the node array cannot be indexed safely.
    let nodal = match nodal {
        Some(values) if values.len() >= n_nodes => Some(values),
        Some(values) => {
            warn!(
                values = values.len(),
                nodes = n_nodes,
                "nodal slice is shorter than the node array; slice values are set to 0"
            );
            None
        }
        None => None,
    };

    let bbox = mesh.bbox();
    let diagonal = bbox.diagonal();
    let shift = bbox.center();

    // Corner distances of every tet: they decide both the nudge (a corner
    // exactly on the plane) and the per-tet side test.
    let Some(mut cutter) = PlaneCutter::new(plane, shift) else {
        warn!("plane normal is degenerate (zero or non-finite); nothing to slice");
        return SliceMesh::default();
    };
    let mut corner_distances: Vec<[f64; 4]> = mesh
        .tets
        .iter()
        .map(|conn| {
            std::array::from_fn(|c| {
                let node = conn[c] as usize;
                if node < n_nodes {
                    cutter.distance(mesh.nodes[node])
                } else {
                    f64::NAN
                }
            })
        })
        .collect();
    apply_nudge(&mut cutter, bbox, corner_distances.as_flattened_mut());

    // Bounding-box cull: if the whole mesh box is strictly on one side of the
    // plane, no tetrahedron can be crossed.
    if bbox_misses(&cutter, bbox) {
        return SliceMesh::default();
    }

    let mut out = SliceBuilder::new(bbox.min, merge_tolerance(diagonal));

    for (tet_index, conn) in mesh.tets.iter().enumerate() {
        if conn.iter().any(|&node| (node as usize) >= n_nodes) {
            warn!(
                tet = tet_index,
                nodes = n_nodes,
                "tetrahedron refers to a node outside the mesh; skipping it"
            );
            continue;
        }
        let corners: [Vec3; 4] = std::array::from_fn(|c| mesh.nodes[conn[c] as usize]);
        if !corners.iter().all(point_is_finite) {
            warn!(
                tet = tet_index,
                "tetrahedron has non-finite corner coordinates; skipping it"
            );
            continue;
        }
        let d = corner_distances[tet_index];
        let side = d.map(|x| x >= 0.0);
        if side.iter().all(|s| *s) || side.iter().all(|s| !*s) {
            continue; // entirely on one side of the plane
        }

        let mut poly = Vec::with_capacity(4);
        for (mid_slot, &[a, b, mid]) in TET10_EDGES.iter().enumerate() {
            if side[a] == side[b] {
                continue; // this edge is not crossed
            }
            // Linear projection between the corner distances: s ∈ (0, 1)
            // because the classified sides differ strictly.
            let s = d[a] / (d[a] - d[b]);
            let pos = lerp3(corners[a], corners[b], s);
            let value = tet10_edge_value(nodal, conn, a, b, mid, mid_slot, s);
            poly.push(SectionVertex { pos, value });
        }
        if poly.len() < 3 || !poly.iter().all(|v| point_is_finite(&v.pos)) {
            warn!(
                tet = tet_index,
                crossings = poly.len(),
                "degenerate tetrahedron/plane configuration; skipping it"
            );
            continue;
        }

        sort_convex_ccw(&mut poly, cutter.u, cutter.v);
        out.add_polygon(&poly);
    }

    out.finish()
}

/// Slices the linear volume cells of an unstructured mesh with a plane
/// (contracts §12.6, task M4-07).
///
/// Supported cell types are VTK tetra (10), hexahedron (12), wedge (13) and
/// pyramid (14) — all convex, so the plane section is a convex polygon.
/// Every other cell type (polyhedra, surface cells) is skipped and reported
/// once with a count, as are cells with out-of-range or non-finite points.
///
/// `point_values` is point data linearly interpolated onto the section
/// vertices (`None` yields all-zero values; a slice shorter than the point
/// array is treated as absent with a warning).
pub fn slice_unstructured(
    m: &UnstructuredMesh,
    plane: &Plane,
    point_values: Option<&[f64]>,
) -> SliceMesh {
    let n_points = m.points.len();
    if m.n_cells() == 0 || n_points == 0 {
        return SliceMesh::default();
    }

    let point_values = match point_values {
        Some(values) if values.len() >= n_points => Some(values),
        Some(values) => {
            warn!(
                values = values.len(),
                points = n_points,
                "point_values is shorter than the point array; slice values are set to 0"
            );
            None
        }
        None => None,
    };

    let bbox = Aabb::from_points(&m.points);
    let diagonal = bbox.diagonal();
    let shift = bbox.center();

    let Some(mut cutter) = PlaneCutter::new(plane, shift) else {
        warn!("plane normal is degenerate (zero or non-finite); nothing to slice");
        return SliceMesh::default();
    };
    let mut distances: Vec<f64> = m.points.iter().map(|&p| cutter.distance(p)).collect();
    apply_nudge(&mut cutter, bbox, &mut distances);

    if bbox_misses(&cutter, bbox) {
        return SliceMesh::default();
    }

    // `offsets` must have one entry per cell plus the end sentinel.
    let n_cells = m.n_cells().min(m.offsets.len().saturating_sub(1));
    if n_cells < m.n_cells() {
        warn!(
            cells = m.n_cells(),
            offsets = m.offsets.len(),
            "cell_types/offsets lengths disagree; trailing cells are skipped"
        );
    }

    let mut out = SliceBuilder::new(bbox.min, merge_tolerance(diagonal));
    let mut skipped_types: HashMap<u8, usize> = HashMap::new();
    let mut skipped_broken = 0usize;

    for cell in 0..n_cells {
        let cell_type = m.cell_types[cell];
        let Some((edges, n_cell_points)) = cell_topology(cell_type) else {
            *skipped_types.entry(cell_type).or_default() += 1;
            continue;
        };
        let start = m.offsets[cell] as usize;
        let end = m.offsets[cell + 1] as usize;
        if end > m.connectivity.len() || end < start || end - start != n_cell_points {
            skipped_broken += 1;
            continue;
        }
        let points: Vec<usize> = m.connectivity[start..end]
            .iter()
            .map(|&p| p as usize)
            .collect();
        if points.iter().any(|&p| p >= n_points) {
            skipped_broken += 1;
            continue;
        }
        let coords: Vec<Vec3> = points.iter().map(|&p| m.points[p]).collect();
        if !coords.iter().all(point_is_finite) {
            skipped_broken += 1;
            continue;
        }

        let d: Vec<f64> = points.iter().map(|&p| distances[p]).collect();
        let side: Vec<bool> = d.iter().map(|&x| x >= 0.0).collect();
        if side.iter().all(|s| *s) || side.iter().all(|s| !*s) {
            continue; // entirely on one side of the plane
        }

        let mut poly = Vec::with_capacity(edges.len() / 2 + 1);
        for &[a, b] in edges {
            if side[a] == side[b] {
                continue;
            }
            let s = d[a] / (d[a] - d[b]);
            let pos = lerp3(coords[a], coords[b], s);
            // Linear cells: the value interpolates linearly along the edge.
            let value = point_values.map_or(0.0, |values| {
                (1.0 - s) * values[points[a]] + s * values[points[b]]
            });
            poly.push(SectionVertex { pos, value });
        }
        if poly.len() < 3 || !poly.iter().all(|v| point_is_finite(&v.pos)) {
            skipped_broken += 1;
            continue;
        }

        sort_convex_ccw(&mut poly, cutter.u, cutter.v);
        out.add_polygon(&poly);
    }

    if !skipped_types.is_empty() {
        warn!(
            counts = ?skipped_types,
            "cells of unsupported types are skipped (supported: tetra 10, hexahedron 12, wedge 13, pyramid 14)"
        );
    }
    if skipped_broken > 0 {
        warn!(
            count = skipped_broken,
            "cells with out-of-range or non-finite points are skipped"
        );
    }

    out.finish()
}

/// Returns the edge list and point count of the supported VTK volume cell
/// types (contracts §2.3 / VTK legacy orderings: tetra 10, hexahedron 12,
/// wedge 13, pyramid 14). All four are convex, so their plane section is a
/// convex polygon.
fn cell_topology(cell_type: u8) -> Option<(&'static [[usize; 2]], usize)> {
    match cell_type {
        10 => Some((&[[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]], 4)),
        12 => Some((
            &[
                [0, 1],
                [1, 2],
                [2, 3],
                [3, 0], // bottom face
                [4, 5],
                [5, 6],
                [6, 7],
                [7, 4], // top face
                [0, 4],
                [1, 5],
                [2, 6],
                [3, 7], // vertical edges
            ],
            8,
        )),
        13 => Some((
            &[
                [0, 1],
                [1, 2],
                [2, 0], // bottom triangle
                [3, 4],
                [4, 5],
                [5, 3], // top triangle
                [0, 3],
                [1, 4],
                [2, 5], // vertical edges
            ],
            6,
        )),
        14 => Some((
            &[
                [0, 1],
                [1, 2],
                [2, 3],
                [3, 0], // base quad
                [0, 4],
                [1, 4],
                [2, 4],
                [3, 4], // edges to the apex
            ],
            5,
        )),
        _ => None,
    }
}

/// Plane evaluation in a shifted frame plus the in-plane CCW basis.
struct PlaneCutter {
    /// Unit plane normal.
    n_hat: Vec3,
    /// Frame origin: distances are `dot(n_hat, p − shift) − offset` (the shift
    /// keeps the arithmetic well conditioned for meshes far from the origin).
    shift: Vec3,
    /// Distance offset of the plane (includes the nudge).
    offset: f64,
    /// In-plane basis with `u × v = n_hat`, so CCW order in `(u, v)` is CCW
    /// seen from the normal side.
    u: Vec3,
    v: Vec3,
}

impl PlaneCutter {
    /// Signed distance of `p` to the (possibly nudged) plane.
    fn distance(&self, p: Vec3) -> f64 {
        dot(self.n_hat, sub(p, self.shift)) - self.offset
    }

    /// Builds the cutter for `plane` in the frame of `shift`; `None` when the
    /// normal is degenerate. The nudge is applied afterwards by
    /// [`apply_nudge`].
    fn new(plane: &Plane, shift: Vec3) -> Option<Self> {
        let n_hat = normalize(plane.normal)?;
        // In-plane basis: pick the world axis least aligned with the normal,
        // u = n̂ × e (unit, orthogonal), v = n̂ × u — then u × v = n̂.
        let mut axis = 0;
        for a in 1..3 {
            if n_hat[a].abs() < n_hat[axis].abs() {
                axis = a;
            }
        }
        let e_axis: Vec3 = std::array::from_fn(|a| if a == axis { 1.0 } else { 0.0 });
        let u = normalize(cross(n_hat, e_axis))?;
        let v = cross(n_hat, u); // unit: n̂ and u are orthogonal unit vectors
        let offset = dot(n_hat, sub(plane.origin, shift));
        Some(Self {
            n_hat,
            shift,
            offset,
            u,
            v,
        })
    }
}

/// Nudges the plane when any point distance is exactly zero (the plane goes
/// right through nodes): shifts the plane along `+normal` by
/// `NUDGE_REL_TOLERANCE ·` box diagonal and subtracts the same amount from
/// every distance, keeping distances and plane consistent.
fn apply_nudge(cutter: &mut PlaneCutter, bbox: Aabb, distances: &mut [f64]) {
    let diagonal = bbox.diagonal();
    if !(diagonal.is_finite() && diagonal > 0.0) || !distances.contains(&0.0) {
        return;
    }
    let nudge = NUDGE_REL_TOLERANCE * diagonal;
    cutter.offset += nudge;
    for d in distances {
        *d -= nudge;
    }
}

/// True when the bounding box lies entirely on one side of the plane, so no
/// cell inside it can be crossed.
fn bbox_misses(cutter: &PlaneCutter, bbox: Aabb) -> bool {
    let mut all_positive = true;
    let mut all_negative = true;
    for corner in 0..8u32 {
        let p = std::array::from_fn(|a| {
            if (corner >> a) & 1 == 0 {
                bbox.min[a]
            } else {
                bbox.max[a]
            }
        });
        let d = cutter.distance(p);
        all_positive &= d >= 0.0;
        all_negative &= d < 0.0;
    }
    all_positive || all_negative
}

/// Merge tolerance for the mesh box diagonal (zero for a degenerate box, so
/// only bitwise-equal section points merge).
fn merge_tolerance(diagonal: f64) -> f64 {
    if diagonal.is_finite() && diagonal > 0.0 {
        MERGE_REL_TOLERANCE * diagonal
    } else {
        0.0
    }
}

/// True when every component of `p` is finite.
fn point_is_finite(p: &Vec3) -> bool {
    p.iter().all(|x| x.is_finite())
}

/// Component-wise linear interpolation `a + s·(b − a)` along an edge.
fn lerp3(a: Vec3, b: Vec3, s: f64) -> Vec3 {
    std::array::from_fn(|k| a[k] + s * (b[k] - a[k]))
}

/// One section-polygon vertex: position and interpolated scalar.
struct SectionVertex {
    pos: Vec3,
    value: f64,
}

/// Sorts a convex section polygon CCW around its centroid in the in-plane
/// basis `(u, v)` with `u × v = n_hat`, i.e. CCW seen from the normal side.
///
/// All comparisons are total (non-finite angles order as equal), so this
/// cannot panic even on degenerate input.
fn sort_convex_ccw(poly: &mut [SectionVertex], u: Vec3, v: Vec3) {
    let n = poly.len();
    if n < 3 {
        return;
    }
    let mut sum = [0.0; 3];
    for vertex in poly.iter() {
        sum = add(sum, vertex.pos);
    }
    let centroid = scale(sum, 1.0 / n as f64);
    let angle = |p: &SectionVertex| {
        let d = sub(p.pos, centroid);
        f64::atan2(dot(d, v), dot(d, u))
    };
    poly.sort_by(|a, b| {
        angle(a)
            .partial_cmp(&angle(b))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
}

/// Accumulates the slice output with distance-bounded vertex merging.
struct SliceBuilder {
    merge: VertexMerge,
    /// Interpolated value per merged vertex (the first computation wins;
    /// the same edge crossing computed by adjacent cells agrees to round-off).
    values: Vec<f64>,
    triangles: Vec<[u32; 3]>,
}

impl SliceBuilder {
    fn new(origin: Vec3, tolerance: f64) -> Self {
        Self {
            merge: VertexMerge::new(origin, tolerance),
            values: Vec::new(),
            triangles: Vec::new(),
        }
    }

    /// Returns the merged vertex id of `p`, recording `value` for new vertices.
    fn vertex(&mut self, p: Vec3, value: f64) -> u32 {
        let (id, is_new) = self.merge.insert(p);
        if is_new {
            self.values.push(value);
        }
        id
    }

    /// Fan-triangulates the convex CCW-ordered `poly` into the output.
    /// Triangles whose vertices collapsed into one merged vertex are dropped
    /// (they would have zero area).
    fn add_polygon(&mut self, poly: &[SectionVertex]) {
        if poly.len() < 3 {
            return;
        }
        let ids: Vec<u32> = poly.iter().map(|v| self.vertex(v.pos, v.value)).collect();
        for k in 1..ids.len() - 1 {
            if ids[0] == ids[k] || ids[k] == ids[k + 1] || ids[k + 1] == ids[0] {
                continue;
            }
            self.triangles.push([ids[0], ids[k], ids[k + 1]]);
        }
    }

    fn finish(self) -> SliceMesh {
        SliceMesh {
            positions: self.merge.positions,
            triangles: self.triangles,
            values: self.values,
        }
    }
}

/// Distance-bounded section-vertex merge on a quantized 3-D grid.
///
/// Vertices are bucketed into a grid whose cells have the merge tolerance's
/// size and every new vertex is compared against the vertices of the 27
/// neighbouring cells (the `fema-geometry` STL merge pattern), so points that
/// straddle a cell boundary merge as well while points farther apart than the
/// tolerance never do. With a zero tolerance only bitwise-equal points merge.
struct VertexMerge {
    tolerance: f64,
    cell: f64,
    origin: Vec3,
    buckets: HashMap<[i64; 3], Vec<u32>>,
    positions: Vec<Vec3>,
}

impl VertexMerge {
    fn new(origin: Vec3, tolerance: f64) -> Self {
        Self {
            tolerance,
            cell: if tolerance > 0.0 { tolerance } else { 1.0 },
            origin,
            buckets: HashMap::new(),
            positions: Vec::new(),
        }
    }

    /// Returns `(vertex id, is new)` for the position `p`.
    fn insert(&mut self, p: Vec3) -> (u32, bool) {
        let key: [i64; 3] =
            std::array::from_fn(|a| ((p[a] - self.origin[a]) / self.cell).floor() as i64);
        let mut best: Option<(f64, u32)> = None;
        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    let Some(bucket) = self.buckets.get(&[key[0] + dx, key[1] + dy, key[2] + dz])
                    else {
                        continue;
                    };
                    for &candidate in bucket {
                        let distance = norm(sub(p, self.positions[candidate as usize]));
                        if distance <= self.tolerance && best.is_none_or(|(d, _)| distance < d) {
                            best = Some((distance, candidate));
                        }
                    }
                }
            }
        }
        if let Some((_, id)) = best {
            return (id, false);
        }
        self.positions.push(p);
        let id = u32::try_from(self.positions.len() - 1)
            .expect("internal invariant: slice vertex count fits u32");
        self.buckets.entry(key).or_default().push(id);
        (id, true)
    }
}

/// Isoparametric field value at the point on tet edge `(a, b)` at parameter
/// `s` (contracts §2.1): the barycentric coordinates of the edge point are
/// `(1−s)·e_a + s·e_b` and the value is the quadratic Tet10 weighted sum of
/// the nodal field — the two corners and their mid-edge node carry all the
/// weight. `None` nodal data yields 0.
fn tet10_edge_value(
    nodal: Option<&[f64]>,
    conn: &[NodeIdx; 10],
    a: usize,
    b: usize,
    mid: usize,
    mid_slot: usize,
    s: f64,
) -> f64 {
    let Some(nodal) = nodal else {
        return 0.0;
    };
    debug_assert_eq!(mid_slot + 4, mid, "TET10_EDGES mid slots are 4..10");
    let mut l = [0.0; 4];
    l[a] = 1.0 - s;
    l[b] = s;
    let weights = tet10_weights(l);
    weights[a] * nodal[conn[a] as usize]
        + weights[b] * nodal[conn[b] as usize]
        + weights[mid_slot + 4] * nodal[conn[mid] as usize]
}

/// Quadratic Tet10 Lagrange shape functions at barycentrics `l` (contracts
/// §2.1 ordering: corners 0–3, mids of (0,1),(1,2),(0,2),(0,3),(1,3),(2,3)).
/// Mirrors `fema_fem::shape::tet10::n` (same pattern as `locate`).
fn tet10_weights(l: [f64; 4]) -> [f64; 10] {
    let [l0, l1, l2, l3] = l;
    [
        l0 * (2.0 * l0 - 1.0),
        l1 * (2.0 * l1 - 1.0),
        l2 * (2.0 * l2 - 1.0),
        l3 * (2.0 * l3 - 1.0),
        4.0 * l0 * l1,
        4.0 * l1 * l2,
        4.0 * l0 * l2,
        4.0 * l0 * l3,
        4.0 * l1 * l3,
        4.0 * l2 * l3,
    ]
}

#[cfg(test)]
mod tests {
    use approx::assert_abs_diff_eq;
    use approx::assert_relative_eq;
    use fema_core::math::{cross, norm};
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// Builds the unit box mesh with the given divisions (testkit M0-12).
    fn unit_box(divisions: [usize; 3]) -> Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Axis-aligned plane at `value` along `axis` with a +axis normal.
    fn axis_plane(axis: usize, value: f64) -> Plane {
        Plane {
            origin: std::array::from_fn(|a| if a == axis { value } else { 0.0 }),
            normal: std::array::from_fn(|a| if a == axis { 1.0 } else { 0.0 }),
        }
    }

    /// Nodal field holding the given component of each node position.
    fn nodal_coordinate(mesh: &Mesh, axis: usize) -> Vec<f64> {
        mesh.nodes.iter().map(|&x| x[axis]).collect()
    }

    /// Asserts every non-degenerate triangle is CCW along `n`.
    fn assert_ccw_along(slice: &SliceMesh, n: Vec3) {
        for t in &slice.triangles {
            let a = slice.positions[t[0] as usize];
            let b = slice.positions[t[1] as usize];
            let c = slice.positions[t[2] as usize];
            let normal = cross(sub(b, a), sub(c, a));
            assert!(
                dot(normal, n) > 0.0,
                "triangle {t:?} is not CCW along {n:?} (normal {normal:?})"
            );
        }
    }

    /// Asserts the slice contains no non-finite data.
    fn assert_finite(slice: &SliceMesh) {
        assert!(slice.positions.iter().all(point_is_finite));
        assert!(slice.values.iter().all(|v| v.is_finite()));
        assert!(
            slice
                .triangles
                .iter()
                .all(|t| t.iter().all(|&v| (v as usize) < slice.positions.len()))
        );
    }

    #[test]
    fn box_mid_z_slice_is_one_unit_square_of_eight_triangles() {
        // Unit box, one hex cell (6 Kuhn tets) cut at z = 0.5: 4 tets give one
        // triangle (0.125 each), 2 tets give a quad (0.25 each) → 8 triangles
        // of total area exactly 1 over 9 merged vertices (the six tets share
        // the center and edge crossings). Corner distances are ±0.5 (no node
        // corner on the plane → no nudge), so all coordinates here are exact
        // binary fractions and a 1e-12 absolute tolerance is generous.
        let mesh = unit_box([1, 1, 1]);
        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), None);

        assert_eq!(slice.triangles.len(), 8);
        assert_eq!(slice.positions.len(), 9); // merged into one connected surface
        assert_eq!(slice.values.len(), 9);
        assert!(slice.values.iter().all(|&v| v == 0.0)); // None → 0
        assert_relative_eq!(slice.area(), 1.0, epsilon = 1e-12);
        for p in &slice.positions {
            assert_abs_diff_eq!(p[2], 0.5, epsilon = 1e-12);
        }
        assert_ccw_along(&slice, [0.0, 0.0, 1.0]);
        assert_finite(&slice);
    }

    #[test]
    fn box_sliced_at_node_layer_plane_gives_full_cross_section() {
        // For the 2×2×2 unit box the plane z = 0.5 runs exactly through the
        // cell corner nodes of the middle node layer: the internal nudge
        // (1e-12 · √3 along +z) moves it just above, so the four upper cells
        // contribute their bottom-face triangles (2 per cell, the two lower
        // cells drop out) and the slice is still the full unit square with
        // the merged vertices snapped onto the 9 corner nodes of the layer.
        let mesh = unit_box([2, 2, 2]);
        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), None);

        assert_eq!(slice.triangles.len(), 8);
        assert_eq!(slice.positions.len(), 9);
        assert_relative_eq!(slice.area(), 1.0, epsilon = 1e-9); // nudge-level shifts
        for p in &slice.positions {
            assert_abs_diff_eq!(p[2], 0.5, epsilon = 1e-9);
        }
        assert_ccw_along(&slice, [0.0, 0.0, 1.0]);
        assert_finite(&slice);
    }

    #[test]
    fn linear_field_is_constant_on_its_level_plane() {
        // T = x sliced with x = 0.5: corner distances are ±0.5 (no corner on
        // the plane → no nudge), every crossing parameter is exactly 0.5 and
        // the quadratic weights reproduce the affine field exactly (1e-12).
        let mesh = unit_box([1, 1, 1]);
        let nodal = nodal_coordinate(&mesh, 0);
        let slice = slice_tet10(&mesh, &axis_plane(0, 0.5), Some(&nodal));

        assert_eq!(slice.values.len(), slice.positions.len());
        for &value in &slice.values {
            assert_abs_diff_eq!(value, 0.5, epsilon = 1e-12);
        }

        // T = 2x + 3y + z sliced with z = 0.5: the value at every vertex must
        // equal the affine field at the vertex position itself.
        let field: Vec<f64> = mesh
            .nodes
            .iter()
            .map(|&x| 2.0 * x[0] + 3.0 * x[1] + x[2])
            .collect();
        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), Some(&field));
        for (vertex, position) in slice.values.iter().zip(&slice.positions) {
            let expected = 2.0 * position[0] + 3.0 * position[1] + position[2];
            assert_abs_diff_eq!(*vertex, expected, epsilon = 1e-12);
        }
    }

    #[test]
    fn quadratic_field_uses_mid_edge_node_data() {
        // Single straight reference tet, T = x²: the isoparametric evaluation
        // reproduces quadratics along edges exactly (Lagrange through corner,
        // mid and corner), so all values on the x = 0.5 section are 0.25.
        let corners = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let mids: Vec<Vec3> = fema_core::topology::TET10_EDGES
            .iter()
            .map(|e| std::array::from_fn(|k| (corners[e[0]][k] + corners[e[1]][k]) / 2.0))
            .collect();
        let nodes = corners.into_iter().chain(mids).collect::<Vec<_>>();
        let mesh = Mesh {
            nodes,
            tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            tet_volume: vec![1],
            ..Mesh::default()
        };
        let nodal: Vec<f64> = mesh.nodes.iter().map(|x| x[0] * x[0]).collect();

        let slice = slice_tet10(&mesh, &axis_plane(0, 0.5), Some(&nodal));
        assert_eq!(slice.triangles.len(), 1);
        assert_relative_eq!(slice.area(), 0.125, epsilon = 1e-15); // right triangle, legs 0.5
        for &value in &slice.values {
            assert_abs_diff_eq!(value, 0.25, epsilon = 1e-12);
        }
    }

    #[test]
    fn tilted_plane_through_2x2x2_box_matches_analytic_hexagon_area() {
        // Unit box [0,1]³ with 2×2×2 divisions, plane x + y + z = 1.5 through
        // the box center: the section is a regular hexagon with side √½, area
        // (3√3/2)·s² = 3√3/4. Cell corners lie exactly on the plane, so the
        // internal nudge (1e-12 · √3 along the normal) is exercised; it
        // shifts the area by ~7e-12, hence the 1e-9 tolerance.
        let mesh = unit_box([2, 2, 2]);
        let plane = Plane {
            origin: [0.5, 0.5, 0.5],
            normal: [1.0, 1.0, 1.0],
        };
        let slice = slice_tet10(&mesh, &plane, None);

        assert_finite(&slice);
        assert!(slice.n_triangles() > 0);
        assert_relative_eq!(slice.area(), 0.75 * 3.0f64.sqrt(), epsilon = 1e-9);
        assert_ccw_along(&slice, [1.0, 1.0, 1.0]);
        // Every vertex lies on the (nudged) plane.
        for p in &slice.positions {
            let s = p[0] + p[1] + p[2];
            assert_abs_diff_eq!(s, 1.5, epsilon = 1e-8);
        }
        // Every triangle has strictly positive area: the corner-touching cell
        // below the plane contributes nothing, and the one with a corner
        // exactly on the nudged plane contributes only an ~1e-23 sliver.
        for t in &slice.triangles {
            let a = slice.positions[t[0] as usize];
            let b = slice.positions[t[1] as usize];
            let c = slice.positions[t[2] as usize];
            assert!(
                norm(cross(sub(b, a), sub(c, a))) > 0.0,
                "degenerate triangle"
            );
        }
    }

    #[test]
    fn empty_missed_and_degenerate_slices_are_empty() {
        let mesh = unit_box([1, 1, 1]);

        // Empty mesh.
        assert!(
            slice_tet10(&Mesh::default(), &axis_plane(2, 0.5), None)
                .triangles
                .is_empty()
        );
        // Plane far outside the bounding box (both sides).
        assert!(
            slice_tet10(&mesh, &axis_plane(2, 5.0), None)
                .triangles
                .is_empty()
        );
        assert!(
            slice_tet10(&mesh, &axis_plane(2, -5.0), None)
                .triangles
                .is_empty()
        );
        // Zero and non-finite normals.
        let degenerate = Plane {
            origin: [0.5, 0.5, 0.5],
            normal: [0.0, 0.0, 0.0],
        };
        assert!(slice_tet10(&mesh, &degenerate, None).triangles.is_empty());
        let infinite = Plane {
            origin: [0.5, 0.5, 0.5],
            normal: [f64::INFINITY, 0.0, 0.0],
        };
        assert!(slice_tet10(&mesh, &infinite, None).triangles.is_empty());
        // A plane coincident with the z = 1 top face is nudged outward
        // (+normal) and slices nothing — the documented tie-break.
        assert!(
            slice_tet10(&mesh, &axis_plane(2, 1.0), None)
                .triangles
                .is_empty()
        );
    }

    #[test]
    fn plane_through_bottom_face_nudges_into_the_box() {
        // Plane z = 0 coincident with the bottom face: nudged to z ≈ +1.7e-12,
        // so the box is cut and the section is the full unit square.
        let mesh = unit_box([1, 1, 1]);
        let slice = slice_tet10(&mesh, &axis_plane(2, 0.0), None);

        assert_finite(&slice);
        assert!(slice.n_triangles() > 0);
        assert_relative_eq!(slice.area(), 1.0, epsilon = 1e-9);
        for p in &slice.positions {
            assert_abs_diff_eq!(p[2], 0.0, epsilon = 1e-9);
        }
    }

    #[test]
    fn short_nodal_slice_is_treated_as_none() {
        // nodal shorter than the node array: values become 0, geometry is
        // unaffected, and nothing panics.
        let mesh = unit_box([1, 1, 1]);
        let nodal = nodal_coordinate(&mesh, 0);
        let full = slice_tet10(&mesh, &axis_plane(2, 0.5), Some(&nodal));
        let short = slice_tet10(&mesh, &axis_plane(2, 0.5), Some(&nodal[..nodal.len() - 1]));

        assert_eq!(short.positions, full.positions);
        assert_eq!(short.triangles, full.triangles);
        assert!(short.values.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn out_of_range_tet_node_is_skipped_without_panicking() {
        // Corrupt one tet's mid-edge node: that tet is skipped, the rest of
        // the slice survives. Tet 0 of the [1,1,1] Kuhn layout ([0,1,2,6])
        // contributes one 0.125 triangle.
        let mut mesh = unit_box([1, 1, 1]);
        mesh.tets[0][5] = mesh.nodes.len() as NodeIdx + 10;

        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), None);
        assert_eq!(slice.triangles.len(), 7);
        assert_relative_eq!(slice.area(), 0.875, epsilon = 1e-9);
        assert_finite(&slice);
    }

    #[test]
    fn non_finite_tet_corner_is_skipped_without_panicking() {
        // A NaN coordinate on a corner node shared by two tets: those two tets
        // are skipped, the rest of the slice survives. For the [1,1,1] Kuhn
        // layout the hex corner (1,0,0) belongs to one triangle tet (0.125)
        // and one quad tet (0.25), leaving 8 − 3 triangles of area 0.625.
        let mut mesh = unit_box([1, 1, 1]);
        mesh.nodes[mesh.tets[0][1] as usize][0] = f64::NAN;

        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), None);
        assert_eq!(slice.triangles.len(), 5);
        assert_relative_eq!(slice.area(), 0.625, epsilon = 1e-9);
        assert_finite(&slice);
    }

    #[test]
    fn non_finite_normal_is_robust_against_nan_distances() {
        // NaN node coordinates: distances are NaN, every corner classifies as
        // negative, and the slice stays empty instead of producing NaNs.
        let mut mesh = unit_box([1, 1, 1]);
        mesh.nodes[0][0] = f64::NAN;
        let slice = slice_tet10(&mesh, &axis_plane(2, 0.5), None);
        assert_finite(&slice);
    }

    #[test]
    fn unstructured_single_hex_slices_to_one_quad() {
        // One VTK hexahedron over the unit cube, cut at z = 0.5: one quad →
        // 2 triangles of total area 1 over 4 vertices.
        let m = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            connectivity: (0..8).collect(),
            offsets: vec![0, 8],
            cell_types: vec![12],
        };
        let slice = slice_unstructured(&m, &axis_plane(2, 0.5), None);

        assert_eq!(slice.triangles.len(), 2);
        assert_eq!(slice.positions.len(), 4);
        assert_relative_eq!(slice.area(), 1.0, epsilon = 1e-12); // exact dyadics
        assert_ccw_along(&slice, [0.0, 0.0, 1.0]);
        assert_finite(&slice);
    }

    #[test]
    fn unstructured_values_are_linearly_interpolated() {
        // Hex with point values T = x, cut at x = 0.5: every section value is
        // the exact linear interpolation 0.5.
        let m = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            connectivity: (0..8).collect(),
            offsets: vec![0, 8],
            cell_types: vec![12],
        };
        let values: Vec<f64> = m.points.iter().map(|p| p[0]).collect();
        let slice = slice_unstructured(&m, &axis_plane(0, 0.5), Some(&values));

        assert_eq!(slice.values.len(), slice.positions.len());
        for &value in &slice.values {
            assert_abs_diff_eq!(value, 0.5, epsilon = 1e-12);
        }
    }

    #[test]
    fn unstructured_wedge_pyramid_and_tet_slice_correctly() {
        // Wedge (triangular prism, bottom triangle area 0.5): the mid z
        // section is the same triangle, area 0.5, one triangle.
        let wedge = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            connectivity: (0..6).collect(),
            offsets: vec![0, 6],
            cell_types: vec![13],
        };
        let slice = slice_unstructured(&wedge, &axis_plane(2, 0.5), None);
        assert_eq!(slice.triangles.len(), 1);
        assert_relative_eq!(slice.area(), 0.5, epsilon = 1e-12);
        assert_ccw_along(&slice, [0.0, 0.0, 1.0]);

        // Pyramid (unit base, apex at height 1): the z = 0.5 section is the
        // base scaled by 0.5, area 0.25 → one quad → 2 triangles.
        let pyramid = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.5, 0.5, 1.0],
            ],
            connectivity: (0..5).collect(),
            offsets: vec![0, 5],
            cell_types: vec![14],
        };
        let slice = slice_unstructured(&pyramid, &axis_plane(2, 0.5), None);
        assert_eq!(slice.triangles.len(), 2);
        assert_relative_eq!(slice.area(), 0.25, epsilon = 1e-12);
        assert_ccw_along(&slice, [0.0, 0.0, 1.0]);

        // Tetra cell: plane cutting 3 edges gives one triangle.
        let tet = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            connectivity: (0..4).collect(),
            offsets: vec![0, 4],
            cell_types: vec![10],
        };
        let slice = slice_unstructured(&tet, &axis_plane(0, 0.5), None);
        assert_eq!(slice.triangles.len(), 1);
        assert_relative_eq!(slice.area(), 0.125, epsilon = 1e-12);
        assert_ccw_along(&slice, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn adjacent_cells_share_section_vertices() {
        // Two unit hexes stacked along x: the crossings on the shared face's
        // vertical edges merge, leaving 4 + 4 − 2 = 6 vertices and 4 triangles.
        let mut points = Vec::new();
        for offset in [0.0f64, 1.0] {
            points.extend(
                [
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 1.0],
                    [1.0, 1.0, 1.0],
                    [0.0, 1.0, 1.0],
                ]
                .iter()
                .map(|p| [p[0] + offset, p[1], p[2]]),
            );
        }
        let m = UnstructuredMesh {
            points,
            connectivity: (0..16).collect(),
            offsets: vec![0, 8, 16],
            cell_types: vec![12, 12],
        };
        let slice = slice_unstructured(&m, &axis_plane(2, 0.5), None);

        assert_eq!(slice.triangles.len(), 4);
        assert_eq!(slice.positions.len(), 6);
        assert_relative_eq!(slice.area(), 2.0, epsilon = 1e-12);
        assert_finite(&slice);
    }

    #[test]
    fn unsupported_and_broken_cells_are_skipped_without_panicking() {
        // A valid hex, a polygon (type 7) and a hex with an out-of-range
        // point: only the first hex is sliced; unsupported/broken cells are
        // counted and warned about.
        let m = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
                [5.0, 0.0, 0.0],
                [5.0, 1.0, 0.0],
                [5.0, 0.0, 1.0],
            ],
            connectivity: (0..8u32)
                .chain([8u32, 9, 10]) // polygon cell (unsupported type)
                .chain([0u32, 1, 2, 3, 4, 5, 6, 42]) // hex with out-of-range point
                .collect(),
            offsets: vec![0, 8, 11, 19],
            cell_types: vec![12, 7, 12],
        };

        // Plane above the whole bounding box: nothing is sliced.
        let slice = slice_unstructured(&m, &axis_plane(2, 2.0), None);
        assert!(slice.triangles.is_empty());

        // Plane y = 0.5 cuts the first hex into one quad (2 triangles); the
        // polygon and the broken hex contribute nothing.
        let slice = slice_unstructured(&m, &axis_plane(1, 0.5), None);
        assert_eq!(slice.triangles.len(), 2);
        assert_relative_eq!(slice.area(), 1.0, epsilon = 1e-12);
        assert_finite(&slice);
    }

    #[test]
    fn short_offsets_and_short_values_do_not_panic() {
        let m = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            connectivity: (0..4).collect(),
            // offsets too short: the second (declared) cell is dropped.
            offsets: vec![0, 4],
            cell_types: vec![12, 12],
        };
        let slice = slice_unstructured(&m, &axis_plane(2, 0.5), None);
        assert!(slice.triangles.is_empty());

        // point_values shorter than the points array: treated as absent.
        let m = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            connectivity: (0..8).collect(),
            offsets: vec![0, 8],
            cell_types: vec![12],
        };
        let slice = slice_unstructured(&m, &axis_plane(2, 0.5), Some(&[0.0; 3]));
        assert_eq!(slice.triangles.len(), 2);
        assert!(slice.values.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn empty_unstructured_inputs_yield_empty_slices() {
        let empty = UnstructuredMesh::default();
        assert!(
            slice_unstructured(&empty, &axis_plane(2, 0.5), None)
                .triangles
                .is_empty()
        );

        // Points but no cells.
        let m = UnstructuredMesh {
            points: vec![[0.0, 0.0, 0.0]],
            connectivity: vec![],
            offsets: vec![0],
            cell_types: vec![],
        };
        assert!(
            slice_unstructured(&m, &axis_plane(2, 0.5), None)
                .triangles
                .is_empty()
        );

        // Degenerate plane normal.
        let m = UnstructuredMesh {
            points: (0..8).map(|i| [i as f64, 0.0, 0.0]).collect(),
            connectivity: (0..8).collect(),
            offsets: vec![0, 8],
            cell_types: vec![12],
        };
        let plane = Plane {
            origin: [0.5, 0.5, 0.5],
            normal: [0.0, 0.0, 0.0],
        };
        assert!(slice_unstructured(&m, &plane, None).triangles.is_empty());
    }
}
