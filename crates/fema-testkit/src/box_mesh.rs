//! Pure-Rust structured Tet10 mesher for axis-aligned boxes (task M0-12).
//!
//! The mesher needs no external tools: tests, benchmarks and demos build a
//! CAD-tagged box mesh directly from a [`BoxMeshSpec`]. For mapped geometries
//! ([`map_nodes`]) every node — mid-edge nodes included — is displaced
//! isoparametrically, so mid-nodes stay exactly at the parametric edge
//! midpoints.
//!
//! # Construction
//!
//! Nodes live on a "double grid" of `(2nx+1)(2ny+1)(2nz+1)` points
//! (`divisions = [nx, ny, nz]`): hexahedral corner nodes sit at *even* grid
//! indices and the odd indices provide the Tet10 / Tri6 / Line3 mid-edge nodes
//! for free. Each grid cell is split into six tets with the Kuhn (Freudenthal)
//! subdivision along the main diagonal `v0 → v6`, which is conforming across
//! neighbouring cells because every Kuhn-tet edge midpoint falls on a
//! double-grid point (the corner offsets are 0 or 2 per axis). All tets are
//! emitted positively oriented and the mesh is finished with
//! [`Mesh::normalize`], so boundary Tri6 normals point outward.
//!
//! # Entity tagging (CAD-like, all tags ≥ 1)
//!
//! * **Volume:** tag `1`.
//! * **Faces** (see [`face`]): 1 = x-min, 2 = x-max, 3 = y-min, 4 = y-max,
//!   5 = z-min, 6 = z-max.
//! * **Curves 1–12** (Line3 elements oriented along the positive axis
//!   direction, `nx` / `ny` / `nz` segments per curve):
//!
//!   | tag | extent |
//!   |-----|--------|
//!   | 1   | (xmin, ymin, zmin) – (xmax, ymin, zmin) |
//!   | 2   | (xmax, ymin, zmin) – (xmax, ymax, zmin) |
//!   | 3   | (xmax, ymax, zmin) – (xmin, ymax, zmin) |
//!   | 4   | (xmin, ymax, zmin) – (xmin, ymin, zmin) |
//!   | 5–8 | the same ring at z = zmax |
//!   | 9   | (xmin, ymin, zmin) – (xmin, ymin, zmax) |
//!   | 10  | (xmax, ymin, zmin) – (xmax, ymin, zmax) |
//!   | 11  | (xmax, ymax, zmin) – (xmax, ymax, zmax) |
//!   | 12  | (xmin, ymax, zmin) – (xmin, ymax, zmax) |
//!
//! * **Vertices 1–8:** the bottom face counter-clockwise seen from +z starting
//!   at (xmin, ymin, zmin) — v1 = (xmin, ymin, zmin), v2 = (xmax, ymin, zmin),
//!   v3 = (xmax, ymax, zmin), v4 = (xmin, ymax, zmin) — then the matching
//!   corners of the top face, v5–v8.

use fema_core::ids::{EntityTag, NodeIdx, Vec3};
use fema_core::mesh::Mesh;
use fema_core::topology::{TET10_EDGES, TET10_FACES};

/// CAD face tags of an axis-aligned box, as used by [`box_mesh`].
pub mod face {
    /// The x = xmin face of the box.
    pub const XMIN: u32 = 1;
    /// The x = xmax face of the box.
    pub const XMAX: u32 = 2;
    /// The y = ymin face of the box.
    pub const YMIN: u32 = 3;
    /// The y = ymax face of the box.
    pub const YMAX: u32 = 4;
    /// The z = zmin face of the box.
    pub const ZMIN: u32 = 5;
    /// The z = zmax face of the box.
    pub const ZMAX: u32 = 6;
}

/// Volume entity tag assigned to the box interior.
const VOLUME_TAG: EntityTag = 1;

/// Bit of [`corner_face_mask`] for the x-min face.
const XMIN_BIT: u8 = 1 << (face::XMIN - 1);
/// Bit of [`corner_face_mask`] for the x-max face.
const XMAX_BIT: u8 = 1 << (face::XMAX - 1);
/// Bit of [`corner_face_mask`] for the y-min face.
const YMIN_BIT: u8 = 1 << (face::YMIN - 1);
/// Bit of [`corner_face_mask`] for the y-max face.
const YMAX_BIT: u8 = 1 << (face::YMAX - 1);
/// Bit of [`corner_face_mask`] for the z-min face.
const ZMIN_BIT: u8 = 1 << (face::ZMIN - 1);
/// Bit of [`corner_face_mask`] for the z-max face.
const ZMAX_BIT: u8 = 1 << (face::ZMAX - 1);

/// Hexahedron corner offsets on the double grid. Corner `w` has offset
/// `2 * bit(w, axis)` per axis (bit 0 = x, bit 1 = y, bit 2 = z), so corner
/// 6 at (2, 2, 2) is the far end of the main diagonal from corner 0.
const HEX_OFFSETS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [2, 0, 0],
    [2, 2, 0],
    [0, 2, 0],
    [0, 0, 2],
    [2, 0, 2],
    [2, 2, 2],
    [0, 2, 2],
];

/// Kuhn subdivision of one grid cell: six tets as hex-corner indices
/// `[v0, a, b, v6]`, ordered so that all six are positively oriented.
const KUHN_TETS: [[usize; 4]; 6] = [
    [0, 1, 2, 6],
    [0, 3, 7, 6],
    [0, 4, 5, 6],
    [0, 5, 1, 6],
    [0, 2, 3, 6],
    [0, 7, 4, 6],
];

/// Description of the box to mesh.
///
/// `divisions` is the number of grid cells along each axis; every direction
/// must have at least one division and `min` must be component-wise below
/// `max` (both violated specs panic).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxMeshSpec {
    /// Lower corner of the box [m].
    pub min: Vec3,
    /// Upper corner of the box [m].
    pub max: Vec3,
    /// Number of structured cells along the x, y and z axes.
    pub divisions: [usize; 3],
}

/// Builds a quadratic Tet10 mesh of an axis-aligned box.
///
/// See the [module documentation](self) for the construction and the
/// deterministic entity numbering. Panics if `spec.divisions` contains a zero
/// or `spec.min` is not component-wise below `spec.max`.
pub fn box_mesh(spec: &BoxMeshSpec) -> Mesh {
    let [nx, ny, nz] = spec.divisions;
    assert!(
        nx >= 1 && ny >= 1 && nz >= 1,
        "box_mesh: divisions must be at least 1 per axis, got {nx}x{ny}x{nz}"
    );
    for axis in 0..3 {
        assert!(
            spec.min[axis] < spec.max[axis],
            "box_mesh: min[{axis}] = {} must be below max[{axis}] = {}",
            spec.min[axis],
            spec.max[axis]
        );
    }

    let n = [nx, ny, nz];
    let steps = [2 * nx, 2 * ny, 2 * nz]; // double-grid divisions per axis

    // Double-grid node index and coordinates.
    let node = |p: [usize; 3]| -> NodeIdx {
        ((p[0] * (steps[1] + 1) + p[1]) * (steps[2] + 1) + p[2]) as NodeIdx
    };
    let coord = |axis: usize, s: usize| -> f64 {
        let t = s as f64 / steps[axis] as f64;
        spec.min[axis] + t * (spec.max[axis] - spec.min[axis])
    };

    let mut nodes = Vec::with_capacity((steps[0] + 1) * (steps[1] + 1) * (steps[2] + 1));
    for i in 0..=steps[0] {
        for j in 0..=steps[1] {
            for k in 0..=steps[2] {
                nodes.push([coord(0, i), coord(1, j), coord(2, k)]);
            }
        }
    }

    let n_tets = 6 * nx * ny * nz;
    let mut tets = Vec::with_capacity(n_tets);
    let tet_volume = vec![VOLUME_TAG; n_tets];
    let mut tris = Vec::new();
    let mut tri_face = Vec::new();

    for cx in 0..nx {
        for cy in 0..ny {
            for cz in 0..nz {
                let base = [2 * cx, 2 * cy, 2 * cz];
                for kuhn in KUHN_TETS {
                    // Double-grid indices of the four tet corners.
                    let g: [[usize; 3]; 4] =
                        kuhn.map(|w| std::array::from_fn(|a| base[a] + HEX_OFFSETS[w][a]));
                    let mut tet = [0u32; 10];
                    for (corner, p) in g.iter().enumerate() {
                        tet[corner] = node(*p);
                    }
                    // Mid-edge nodes: the average of two corner grid indices
                    // with 0/2 offsets is always an integer double-grid point.
                    for (slot, edge) in TET10_EDGES.iter().enumerate() {
                        let a = g[edge[0]];
                        let b = g[edge[1]];
                        tet[slot + 4] =
                            node([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2]);
                    }

                    // A tet face with all corners on the same box face is a
                    // boundary face; emit it with the (outward-oriented) local
                    // face ordering.
                    for local in TET10_FACES {
                        let mask = local[0..3]
                            .iter()
                            .fold(u8::MAX, |acc, &c| acc & corner_face_mask(g[c], steps));
                        if mask != 0 {
                            tris.push(std::array::from_fn(|i| tet[local[i]]));
                            tri_face.push(1 + mask.trailing_zeros());
                        }
                    }

                    tets.push(tet);
                }
            }
        }
    }

    // Line3 elements on the 12 box edges, grouped by curve tag.
    let mut lines = Vec::new();
    let mut line_curve = Vec::new();
    for edge in 0..12u32 {
        let (axis, fixed) = box_edge(edge as usize, n);
        for c in 0..n[axis] {
            let point = |along: usize| {
                let mut p = [0usize; 3];
                p[axis] = along;
                for (a, v) in fixed {
                    p[a] = v;
                }
                p
            };
            let p0 = point(2 * c);
            let p1 = point(2 * c + 2);
            let mid = point(2 * c + 1);
            lines.push([node(p0), node(p1), node(mid)]);
            line_curve.push(edge + 1);
        }
    }

    // Point elements on the 8 box corners, vertex tags 1–8.
    let corner_grid = [
        [0, 0, 0],
        [steps[0], 0, 0],
        [steps[0], steps[1], 0],
        [0, steps[1], 0],
        [0, 0, steps[2]],
        [steps[0], 0, steps[2]],
        [steps[0], steps[1], steps[2]],
        [0, steps[1], steps[2]],
    ];
    let points: Vec<NodeIdx> = corner_grid.iter().map(|p| node(*p)).collect();
    let point_vertex: Vec<EntityTag> = (1..=8).collect();

    let mut mesh = Mesh {
        nodes,
        tets,
        tet_volume,
        tris,
        tri_face,
        lines,
        line_curve,
        points,
        point_vertex,
        ..Mesh::default()
    };
    mesh.normalize()
        .expect("generated box mesh must normalize without errors");
    mesh
}

/// Applies `x' = f(x)` to all nodes (mid-nodes included) for mapped geometries.
///
/// Because mid-nodes sit at the parametric midpoints of their edges, a mapped
/// box mesh stays a valid isoparametric quadratic mesh of the mapped geometry.
pub fn map_nodes(mesh: &mut Mesh, f: impl Fn(Vec3) -> Vec3) {
    for node in &mut mesh.nodes {
        *node = f(*node);
    }
}

/// Returns the mask of box faces a double-grid point lies on.
///
/// Bit `t - 1` corresponds to face tag `t` ([`face`]). A grid point at a box
/// edge or corner lies on several faces at once.
fn corner_face_mask(p: [usize; 3], steps: [usize; 3]) -> u8 {
    let mut mask = 0;
    if p[0] == 0 {
        mask |= XMIN_BIT;
    }
    if p[0] == steps[0] {
        mask |= XMAX_BIT;
    }
    if p[1] == 0 {
        mask |= YMIN_BIT;
    }
    if p[1] == steps[1] {
        mask |= YMAX_BIT;
    }
    if p[2] == 0 {
        mask |= ZMIN_BIT;
    }
    if p[2] == steps[2] {
        mask |= ZMAX_BIT;
    }
    mask
}

/// Returns the axis and the fixed `(axis, grid value)` pairs of box edge
/// `edge` (0-based, i.e. curve tag − 1), following the numbering in the
/// [module documentation](self).
fn box_edge(edge: usize, n: [usize; 3]) -> (usize, [(usize, usize); 2]) {
    let (x, y, z) = (0, 1, 2);
    let (ex, ey, ez) = (2 * n[0], 2 * n[1], 2 * n[2]);
    match edge {
        0 => (x, [(y, 0), (z, 0)]),
        1 => (y, [(x, ex), (z, 0)]),
        2 => (x, [(y, ey), (z, 0)]),
        3 => (y, [(x, 0), (z, 0)]),
        4 => (x, [(y, 0), (z, ez)]),
        5 => (y, [(x, ex), (z, ez)]),
        6 => (x, [(y, ey), (z, ez)]),
        7 => (y, [(x, 0), (z, ez)]),
        8 => (z, [(x, 0), (y, 0)]),
        9 => (z, [(x, ex), (y, 0)]),
        10 => (z, [(x, ex), (y, ey)]),
        11 => (z, [(x, 0), (y, ey)]),
        _ => unreachable!("edge index out of 0..12"),
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use fema_core::ids::ElemIdx;
    use fema_core::math::{add, cross, dot, norm, sub};
    use fema_core::topology::TRI6_SUBTRIS;

    const UNIT_DIVISIONS_2_1_1: BoxMeshSpec = BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [2, 1, 1],
    };

    fn unit_box(divisions: [usize; 3]) -> Mesh {
        box_mesh(&UNIT_DIVISIONS_2_1_1.divisions_set(divisions))
    }

    impl BoxMeshSpec {
        fn divisions_set(mut self, divisions: [usize; 3]) -> Self {
            self.divisions = divisions;
            self
        }
    }

    /// Area of a Tri6 as the sum of its four linear sub-triangles.
    fn tri_area(mesh: &Mesh, t: usize) -> f64 {
        let tri = mesh.tris[t];
        TRI6_SUBTRIS
            .iter()
            .map(|s| {
                let a = mesh.nodes[tri[s[0]] as usize];
                let b = mesh.nodes[tri[s[1]] as usize];
                let c = mesh.nodes[tri[s[2]] as usize];
                norm(cross(sub(b, a), sub(c, a))) / 2.0
            })
            .sum()
    }

    fn face_area(spec: &BoxMeshSpec, tag: EntityTag) -> f64 {
        let size: [f64; 3] = std::array::from_fn(|i| spec.max[i] - spec.min[i]);
        match tag {
            face::XMIN | face::XMAX => size[1] * size[2],
            face::YMIN | face::YMAX => size[0] * size[2],
            face::ZMIN | face::ZMAX => size[0] * size[1],
            _ => unreachable!("invalid face tag {tag}"),
        }
    }

    #[test]
    fn two_one_one_divisions_produce_expected_counts() {
        let mesh = unit_box([2, 1, 1]);

        assert_eq!(mesh.n_nodes(), (2 * 2 + 1) * 3 * 3);
        assert_eq!(mesh.n_tets(), 12);
        assert_eq!(mesh.tet_volume, vec![1; 12]);
        // 2 triangles per boundary quad: x sides 1×1 quad each (2+2), y sides
        // 2×1 each (2 quads per side → 4+4), z sides likewise (4+4) = 20.
        assert_eq!(mesh.tris.len(), 20);
        assert_eq!(mesh.tri_face.len(), 20);
        // 4 segments per edge along x (tags 1, 3) and 1 per edge along y/z.
        assert_eq!(mesh.lines.len(), 4 * (2 + 1 + 1));
        assert_eq!(mesh.points.len(), 8);
        assert!(mesh.validate().is_ok());
    }

    #[test]
    fn corner_volumes_sum_to_box_volume() {
        for divisions in [[2, 1, 1], [1, 1, 1], [1, 2, 3]] {
            let spec = UNIT_DIVISIONS_2_1_1.divisions_set(divisions);
            let mesh = box_mesh(&spec);
            let volume: f64 = (0..mesh.n_tets())
                .map(|e| {
                    let v = mesh.tet_corner_volume(e as ElemIdx);
                    assert!(v > 0.0, "tet {e} is not positively oriented");
                    v
                })
                .sum();

            let expected: f64 = (0..3).map(|i| spec.max[i] - spec.min[i]).product();
            // Tets of one cell each have volume h_x h_y h_z / 6 and the sums
            // are exact products of small integers; 1e-12 relative is generous.
            assert_relative_eq!(volume, expected, max_relative = 1e-12);
        }
    }

    #[test]
    fn face_tri_areas_sum_to_face_areas() {
        let spec = BoxMeshSpec {
            min: [-1.0, 2.0, 0.5],
            max: [3.0, 2.5, 4.0],
            divisions: [2, 3, 1],
        };
        let mesh = box_mesh(&spec);

        for tag in face::XMIN..=face::ZMAX {
            let area: f64 = (0..mesh.tris.len())
                .filter(|t| mesh.tri_face[*t] == tag as EntityTag)
                .map(|t| tri_area(&mesh, t))
                .sum();
            assert_relative_eq!(area, face_area(&spec, tag), max_relative = 1e-12);
        }
    }

    #[test]
    fn tri_normals_point_outward() {
        let spec = BoxMeshSpec {
            min: [-1.0, -2.0, -3.0],
            max: [2.0, 1.0, 0.5],
            divisions: [2, 2, 2],
        };
        let mesh = box_mesh(&spec);
        let center = mesh.bbox().center();

        for tri in &mesh.tris {
            let x0 = mesh.nodes[tri[0] as usize];
            let x1 = mesh.nodes[tri[1] as usize];
            let x2 = mesh.nodes[tri[2] as usize];
            let normal = cross(sub(x1, x0), sub(x2, x0));
            let centroid = [
                (x0[0] + x1[0] + x2[0]) / 3.0,
                (x0[1] + x1[1] + x2[1]) / 3.0,
                (x0[2] + x1[2] + x2[2]) / 3.0,
            ];
            assert!(
                dot(normal, sub(centroid, center)) > 0.0,
                "triangle {tri:?} does not point outward"
            );
        }
    }

    #[test]
    fn tri_nodes_lie_on_their_face_plane() {
        let spec = BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [2.0, 1.5, 0.5],
            divisions: [2, 1, 3],
        };
        let mesh = box_mesh(&spec);

        for (tri, &tag) in mesh.tris.iter().zip(&mesh.tri_face) {
            let axis = match tag {
                face::XMIN | face::XMAX => 0,
                face::YMIN | face::YMAX => 1,
                face::ZMIN | face::ZMAX => 2,
                _ => unreachable!("invalid face tag {tag}"),
            };
            let plane = if matches!(tag, face::XMIN | face::YMIN | face::ZMIN) {
                spec.min[axis]
            } else {
                spec.max[axis]
            };
            for &node in tri {
                assert_relative_eq!(mesh.nodes[node as usize][axis], plane, epsilon = 1e-12,);
            }
        }
    }

    #[test]
    fn mid_nodes_are_at_edge_midpoints() {
        let mesh = unit_box([2, 2, 2]);

        // Tet10 mid-edge nodes.
        for tet in &mesh.tets {
            for edge in TET10_EDGES {
                let a = mesh.nodes[tet[edge[0]] as usize];
                let b = mesh.nodes[tet[edge[1]] as usize];
                let mid = mesh.nodes[tet[edge[2]] as usize];
                for axis in 0..3 {
                    assert_relative_eq!(mid[axis], (a[axis] + b[axis]) / 2.0);
                }
            }
        }

        // Line3 mid-nodes.
        for line in &mesh.lines {
            let a = mesh.nodes[line[0] as usize];
            let b = mesh.nodes[line[1] as usize];
            let mid = mesh.nodes[line[2] as usize];
            for axis in 0..3 {
                assert_relative_eq!(mid[axis], (a[axis] + b[axis]) / 2.0);
            }
        }
    }

    #[test]
    fn tags_follow_the_documented_numbering() {
        let mesh = unit_box([2, 1, 1]);

        assert_eq!(mesh.volume_tags(), vec![1]);
        assert_eq!(
            mesh.face_tags(),
            (face::XMIN..=face::ZMAX).collect::<Vec<_>>()
        );
        assert_eq!(mesh.curve_tags(), (1..=12).collect::<Vec<_>>());
        assert_eq!(mesh.vertex_tags(), (1..=8).collect::<Vec<_>>());

        // Per-curve segment counts: 4 curves along x get nx segments, 4 along
        // y get ny and the 4 vertical curves get nz.
        let [nx, ny, nz] = [2, 1, 1];
        let mut segments = [0usize; 13];
        for tag in &mesh.line_curve {
            segments[*tag as usize] += 1;
        }
        for (tag, count) in segments.iter().enumerate().skip(1) {
            let expected = match tag {
                1 | 3 | 5 | 7 => nx,
                2 | 4 | 6 | 8 => ny,
                9..=12 => nz,
                _ => unreachable!("invalid curve tag {tag}"),
            };
            assert_eq!(*count, expected, "curve {tag} segment count");
        }

        // Corner nodes sit at the tagged corners; check the first, an
        // intermediate and the last vertex.
        assert_eq!(mesh.nodes[mesh.points[0] as usize], [0.0, 0.0, 0.0]);
        assert_eq!(mesh.nodes[mesh.points[2] as usize], [1.0, 1.0, 0.0]);
        assert_eq!(mesh.nodes[mesh.points[7] as usize], [0.0, 1.0, 1.0]);
    }

    #[test]
    fn lines_are_on_the_box_surface() {
        let spec = BoxMeshSpec {
            min: [1.0, 2.0, 3.0],
            max: [2.0, 4.0, 6.0],
            divisions: [2, 3, 1],
        };
        let mesh = box_mesh(&spec);

        for (line, tag) in mesh.lines.iter().zip(&mesh.line_curve) {
            let (axis, fixed) = box_edge((*tag - 1) as usize, spec.divisions);
            for &node in line {
                for &(plane_axis, grid) in fixed.iter() {
                    let expected = spec.min[plane_axis]
                        + (spec.max[plane_axis] - spec.min[plane_axis]) * grid as f64
                            / (2 * spec.divisions[plane_axis]) as f64;
                    assert_relative_eq!(mesh.nodes[node as usize][plane_axis], expected);
                }
            }
            // Moving coordinate: mid-node halfway between the endpoints.
            assert_relative_eq!(
                mesh.nodes[line[2] as usize][axis],
                (mesh.nodes[line[0] as usize][axis] + mesh.nodes[line[1] as usize][axis]) / 2.0
            );
        }
    }

    #[test]
    fn map_nodes_applies_to_every_node() {
        let mut mesh = unit_box([2, 1, 1]);
        let original = mesh.nodes.clone();

        map_nodes(&mut mesh, |x| add(x, [1.0, 2.0, 3.0]));

        assert_eq!(mesh.nodes.len(), original.len());
        for (new, old) in mesh.nodes.iter().zip(&original) {
            assert_eq!(*new, add(*old, [1.0, 2.0, 3.0]));
        }
        assert_relative_eq!(
            mesh.bbox().min.as_slice(),
            [1.0, 2.0, 3.0].as_slice(),
            epsilon = 1e-15,
        );
        assert_relative_eq!(
            mesh.bbox().max.as_slice(),
            [2.0, 3.0, 4.0].as_slice(),
            epsilon = 1e-15,
        );
    }

    #[test]
    fn map_nodes_tracks_nonlinear_maps_isoparametrically() {
        let mut mesh = unit_box([2, 1, 1]);
        let original = mesh.nodes.clone();

        // f(x) = (x, y, z + x²): mid-nodes must equal f(edge midpoint).
        map_nodes(&mut mesh, |x| [x[0], x[1], x[2] + x[0] * x[0]]);

        for tet in &mesh.tets {
            for edge in TET10_EDGES {
                let a = original[tet[edge[0]] as usize];
                let b = original[tet[edge[1]] as usize];
                let mid = mesh.nodes[tet[edge[2]] as usize];
                let m = [
                    (a[0] + b[0]) / 2.0,
                    (a[1] + b[1]) / 2.0,
                    (a[2] + b[2]) / 2.0,
                ];
                assert_eq!(mid, [m[0], m[1], m[2] + m[0] * m[0]]);
            }
        }
        assert!(mesh.validate().is_ok());
    }

    #[test]
    #[should_panic(expected = "divisions must be at least 1")]
    fn zero_divisions_panic() {
        box_mesh(&UNIT_DIVISIONS_2_1_1.divisions_set([0, 1, 1]));
    }

    #[test]
    #[should_panic(expected = "must be below")]
    fn inverted_box_panic() {
        box_mesh(&BoxMeshSpec {
            min: [1.0, 0.0, 0.0],
            max: [0.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
    }
}
