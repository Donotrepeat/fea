//! Point location and probe interpolation — contracts §12.7, task M3-10.
//!
//! [`PointLocator`] indexes the mesh tets with a uniform grid over the mesh
//! AABB so that [`PointLocator::locate`] finds the tetrahedron containing a
//! point in roughly constant time. The located point is a [`ProbeLocation`]:
//! the tet index, the natural coordinates and the 10 interpolation weights
//! that turn a nodal field into a probe value via
//! [`ProbeLocation::evaluate`].
//!
//! # Natural-coordinate approximation
//!
//! Both the inside test and the interpolation weights are built on the
//! **linear corner tet** (nodes 0–3): the barycentric coordinates `L` solve
//! `x = Σ L_i·x_i` for the corner tet exactly (closed-form 3×3 Cramer solve),
//! and the Tet10 weights are the quadratic Lagrange shape functions evaluated
//! at those barycentrics. Consequences:
//!
//! * For straight-edged tets (mid-edge nodes at edge midpoints, the typical
//!   structured/testkit case) the corner tet *is* the isoparametric map, so
//!   the location is exact and any linear field is reproduced exactly.
//! * For curved Tet10 elements the natural coordinates are those of the
//!   linear corner map, not the exact inverse of the curved isoparametric
//!   map — a small (O(curvature)) approximation. It keeps `locate` cheap and
//!   robust, and quadratic shape functions reproduce linear fields exactly
//!   regardless of curvature.
//!
//! [`PointLocator`] is `Send + Sync` (asserted at compile time below) so a GUI
//! thread can share it freely. For repeated queries along a trajectory
//! (streamline integration, task M4-21) [`PointLocator::locate_from`] tests
//! the previously located tet first as a locality hint; a stale or invalid
//! hint always degrades to the plain grid search.

use fema_core::ids::{ElemIdx, NodeIdx, Vec3};
use fema_core::math::{cross, dot, sub};
use fema_core::mesh::Mesh;

/// Longest-axis cell count the grid aims for: the cell size is the mesh-box
/// diagonal divided by this number, so a cube mesh ends up with ~(64/√3)³ ≈
/// 50³ cells.
const TARGET_CELLS_PER_DIAGONAL: f64 = 64.0;

/// Upper bound on grid divisions per axis (guards degenerate / flat boxes).
const MAX_CELLS_PER_AXIS: u32 = 64;

/// A located probe point: the containing tet, its natural coordinates and the
/// 10 interpolation weights (contracts §12.7).
///
/// Natural coordinates follow contracts §2.1: `xi = [ξ, η, ζ]` with corner
/// barycentrics `L0 = 1−ξ−η−ζ, L1 = ξ, L2 = η, L3 = ζ`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProbeLocation {
    /// Index into [`Mesh::tets`] of the tet containing the point.
    pub tet: ElemIdx,
    /// Natural coordinates (ξ, η, ζ) of the point in `tet`.
    pub xi: [f64; 3],
    /// Interpolation weights of the 10 nodes of `tet` (contracts §2.1
    /// ordering). They sum to 1.
    pub weights: [f64; 10],
}

impl ProbeLocation {
    /// Interpolates a nodal field at the probe point:
    /// `Σ weights[i] · nodal[tet_node[i]]`.
    ///
    /// `nodal` is indexed by node id and must have at least `mesh.n_nodes()`
    /// entries (a shorter slice panics with an index-out-of-range — same
    /// precondition as [`fema_fem::gather`]).
    #[must_use]
    pub fn evaluate(&self, mesh: &Mesh, nodal: &[f64]) -> f64 {
        let conn = &mesh.tets[self.tet as usize];
        self.weights
            .iter()
            .zip(conn)
            .map(|(&w, &node)| w * nodal[node as usize])
            .sum()
    }
}

/// Uniform-grid acceleration structure for point location (contracts §12.7).
///
/// Build cost is O(n_tets). Every cell stores the tets whose *corner* AABB
/// overlaps it, so a `locate` query tests a handful of candidates instead of
/// the whole mesh.
#[derive(Debug, Clone)]
pub struct PointLocator {
    /// Lower corner of the mesh AABB (grid origin).
    origin: Vec3,
    /// Uniform cell edge length.
    h: f64,
    /// Cell counts per axis (each in `1..=MAX_CELLS_PER_AXIS`).
    n: [u32; 3],
    /// Candidate tets per cell, row-major over (x, y, z).
    cells: Vec<Vec<ElemIdx>>,
}

impl PointLocator {
    /// Builds the locator for `mesh`.
    ///
    /// The cell size is the mesh AABB diagonal divided by
    /// `TARGET_CELLS_PER_DIAGONAL` (~50³ cells for a cube mesh), clamped to at
    /// most [`MAX_CELLS_PER_AXIS`] divisions per axis. For an empty or
    /// degenerate mesh the locator stays valid but `locate` always returns
    /// `None`.
    #[must_use]
    pub fn new(mesh: &Mesh) -> Self {
        if mesh.tets.is_empty() {
            return Self {
                origin: [0.0; 3],
                h: 1.0,
                n: [1, 1, 1],
                cells: vec![Vec::new()],
            };
        }

        let bbox = mesh.bbox();
        let diagonal = bbox.diagonal();
        let h = if diagonal.is_finite() && diagonal > 0.0 {
            diagonal / TARGET_CELLS_PER_DIAGONAL
        } else {
            1.0
        };

        let size = bbox.size();
        // size[a] <= diagonal, so this is at most TARGET_CELLS_PER_DIAGONAL
        // per axis (the clamp only guards flat axes and float noise).
        let n: [u32; 3] =
            std::array::from_fn(|a| ((size[a] / h).ceil() as u32).clamp(1, MAX_CELLS_PER_AXIS));

        let n_cells = n[0] as usize * n[1] as usize * n[2] as usize;
        let mut cells = vec![Vec::new(); n_cells];

        // Cell index of a coordinate, clamped into the grid.
        let cell_coord =
            |x: f64, a: usize| -> u32 { (((x - bbox.min[a]) / h).floor() as u32).min(n[a] - 1) };

        for (e, conn) in mesh.tets.iter().enumerate() {
            // The inside test is the linear corner tet, so the corner AABB is
            // exactly the region a hit can come from.
            let mut bb = fema_core::math::Aabb::empty();
            for corner in &conn[..4] {
                bb.extend(mesh.nodes[*corner as usize]);
            }

            let lo: [u32; 3] = std::array::from_fn(|a| cell_coord(bb.min[a], a));
            let hi: [u32; 3] = std::array::from_fn(|a| cell_coord(bb.max[a], a));
            let e = e as ElemIdx;
            for i in lo[0]..=hi[0] {
                for j in lo[1]..=hi[1] {
                    for k in lo[2]..=hi[2] {
                        let idx =
                            (i as usize * n[1] as usize + j as usize) * n[2] as usize + k as usize;
                        cells[idx].push(e);
                    }
                }
            }
        }

        Self {
            origin: bbox.min,
            h,
            n,
            cells,
        }
    }

    /// The natural-coordinate slack `locate` should be given for on-boundary
    /// points: `1e-9 ×` the mesh AABB diagonal.
    #[must_use]
    pub fn default_tol(mesh: &Mesh) -> f64 {
        1e-9 * mesh.bbox().diagonal()
    }

    /// Finds the tet containing `p`, or `None` if no tet does.
    ///
    /// `tol` is the natural-coordinate slack of the inside test: a point whose
    /// four corner barycentrics are all `≥ −tol` counts as inside (use
    /// [`PointLocator::default_tol`] for a scale-appropriate value). Points on
    /// tet faces, edges or vertices locate within this tolerance; a point
    /// further than `tol` outside the mesh (in natural coordinates) returns
    /// `None` — there are no false positives across the mesh AABB.
    ///
    /// The grid cell of `p` is tested first, then the 6-adjacent cells. If
    /// several tets accept the point (faces shared by two tets, multi-volume
    /// meshes), the first candidate in grid order wins. When `locate` returns
    /// `None`, [`PointLocator::nearest_node`] is the caller-chosen fallback.
    pub fn locate(&self, mesh: &Mesh, p: Vec3, tol: f64) -> Option<ProbeLocation> {
        self.locate_from(mesh, p, tol, None)
    }

    /// [`PointLocator::locate`] with a locality hint: the tet with index
    /// `hint` (the tet found for a nearby point, e.g. the previous step of a
    /// streamline) is tested first, before the grid search. An invalid,
    /// out-of-range or simply wrong hint is ignored and the search falls back
    /// to the plain grid walk, so a stale hint can never produce a wrong or
    /// missed location — only a slightly slower one.
    ///
    /// Additive helper of task M4-21 (streamline integration); the existing
    /// [`PointLocator::locate`] API is unchanged.
    pub fn locate_from(
        &self,
        mesh: &Mesh,
        p: Vec3,
        tol: f64,
        hint: Option<ElemIdx>,
    ) -> Option<ProbeLocation> {
        if mesh.tets.is_empty() {
            return None;
        }

        if let Some(e) = hint
            && let Some(hit) = self.try_tet(mesh, e, p, tol)
        {
            return Some(hit);
        }

        let base = self.cell_of(p);
        if let Some(hit) = self.try_cell(mesh, base, p, tol) {
            return Some(hit);
        }
        // Miss: the 6-adjacent cells (points rounded across a cell boundary
        // or sitting on a face between two cells' candidate sets).
        for axis in 0..3 {
            for &delta in &[-1i32, 1] {
                let shifted = base[axis] as i64 + delta as i64;
                if shifted < 0 || shifted >= self.n[axis] as i64 {
                    continue;
                }
                let mut cell = base;
                cell[axis] = shifted as u32;
                if let Some(hit) = self.try_cell(mesh, cell, p, tol) {
                    return Some(hit);
                }
            }
        }
        None
    }

    /// Returns the mesh node closest to `p` (Euclidean distance), the
    /// documented fallback for `locate` misses.
    ///
    /// Ties resolve to the lowest node index. Panics if the mesh has no nodes.
    pub fn nearest_node(&self, mesh: &Mesh, p: Vec3) -> NodeIdx {
        let mut best = 0u32;
        let mut best_d2 = f64::INFINITY;
        for (i, &node) in mesh.nodes.iter().enumerate() {
            let d = sub(node, p);
            let d2 = dot(d, d);
            if d2 < best_d2 {
                best_d2 = d2;
                best = i as u32;
            }
        }
        best
    }

    /// Cell index containing `p`, clamped into the grid (NaN and out-of-range
    /// points clamp to a border cell; their candidate tests then fail).
    fn cell_of(&self, p: Vec3) -> [u32; 3] {
        std::array::from_fn(|a| {
            (((p[a] - self.origin[a]) / self.h).floor() as u32).min(self.n[a] - 1)
        })
    }

    /// Tests the candidate tets of one grid cell.
    fn try_cell(&self, mesh: &Mesh, cell: [u32; 3], p: Vec3, tol: f64) -> Option<ProbeLocation> {
        let idx = (cell[0] as usize * self.n[1] as usize + cell[1] as usize) * self.n[2] as usize
            + cell[2] as usize;
        let candidates = &self.cells[idx];
        for &e in candidates {
            if let Some(hit) = self.try_tet(mesh, e, p, tol) {
                return Some(hit);
            }
        }
        None
    }

    /// Tests a single tet. Out-of-range element ids yield `None` (never
    /// panics — a stale locality hint must stay harmless).
    fn try_tet(&self, mesh: &Mesh, e: ElemIdx, p: Vec3, tol: f64) -> Option<ProbeLocation> {
        let conn = mesh.tets.get(e as usize)?;
        let corners: [Vec3; 4] = std::array::from_fn(|i| mesh.nodes[conn[i] as usize]);
        let l = corner_barycentrics(corners, p)?;
        if l.iter().all(|&li| li >= -tol) {
            Some(ProbeLocation {
                tet: e,
                xi: [l[1], l[2], l[3]],
                weights: tet10_weights(l),
            })
        } else {
            None
        }
    }
}

// `locate`/`nearest_node` only read the mesh; the grid must stay shareable
// across GUI threads.
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    let _ = assert_send_sync::<PointLocator>;
    let _ = assert_send_sync::<ProbeLocation>;
};

/// Barycentric coordinates `[L0, L1, L2, L3]` of `p` in the linear tet spanned
/// by `corners` (closed-form Cramer solve of the 4×3 system, contracts §2.1).
/// Returns `None` for degenerate (zero-volume) tets. Works for both
/// orientations because the sign of the determinant cancels.
fn corner_barycentrics(corners: [Vec3; 4], p: Vec3) -> Option<[f64; 4]> {
    let e1 = sub(corners[1], corners[0]);
    let e2 = sub(corners[2], corners[0]);
    let e3 = sub(corners[3], corners[0]);
    let r = sub(p, corners[0]);

    let det = dot(cross(e1, e2), e3);
    if !det.is_finite() || det.abs() < 1e-300 {
        return None;
    }
    let inv = 1.0 / det;
    let l1 = dot(cross(r, e2), e3) * inv;
    let l2 = dot(cross(e1, r), e3) * inv;
    let l3 = dot(cross(e1, e2), r) * inv;
    let l0 = 1.0 - l1 - l2 - l3;
    Some([l0, l1, l2, l3])
}

/// Quadratic Tet10 Lagrange shape functions at corner barycentrics `l`
/// (contracts §2.1 node ordering: corners 0–3, mids of (0,1), (1,2), (0,2),
/// (0,3), (1,3), (2,3)).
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
    use approx::assert_relative_eq;
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// Builds the unit box mesh with the given divisions (testkit M0-12).
    fn unit_box(divisions: [usize; 3]) -> fema_core::mesh::Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Minimal xorshift64* PRNG so tests need no `rand` dependency.
    struct XorShift(u64);

    impl XorShift {
        fn next_u64(&mut self) -> u64 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            x
        }

        /// Uniform in [0, 1).
        fn unit(&mut self) -> f64 {
            (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
        }

        /// Uniform in `[lo, hi)`.
        fn range(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }
    }

    /// Nodal field holding the given component of each node position; for
    /// straight tets, `evaluate` of it reconstructs that coordinate exactly.
    fn nodal_coordinate(mesh: &Mesh, axis: usize) -> Vec<f64> {
        mesh.nodes.iter().map(|&x| x[axis]).collect()
    }

    #[test]
    fn locate_finds_hex_cell_centers_of_2x2x2_box() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        // 8 hex-cell centers: each must locate, and the interpolated
        // x/y/z nodal fields must reconstruct the point exactly (straight
        // tets ⇒ the isoparametric map is linear; 1e-12 is fp round-off).
        for cx in [0.25, 0.75] {
            for cy in [0.25, 0.75] {
                for cz in [0.25, 0.75] {
                    let p = [cx, cy, cz];
                    let hit = locator.locate(&mesh, p, tol);
                    let hit = hit.expect("cell center must locate");
                    for (axis, &expected) in p.iter().enumerate() {
                        let value = hit.evaluate(&mesh, &nodal_coordinate(&mesh, axis));
                        assert_relative_eq!(value, expected, epsilon = 1e-12);
                    }
                    // Weights form a partition of unity (quadratic Lagrange).
                    let sum: f64 = hit.weights.iter().sum();
                    assert_relative_eq!(sum, 1.0, epsilon = 1e-12);
                }
            }
        }
    }

    #[test]
    fn locate_natural_coords_match_tet10_isoparametric_map() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        let mut rng = XorShift(0x5EED_1234_ABCD_F00D);
        for _ in 0..64 {
            let p = [
                rng.range(0.0, 1.0),
                rng.range(0.0, 1.0),
                rng.range(0.0, 1.0),
            ];
            let hit = locator.locate(&mesh, p, tol).expect("interior point");
            let coords: [Vec3; 10] =
                std::array::from_fn(|i| mesh.nodes[mesh.tets[hit.tet as usize][i] as usize]);
            // Straight testkit tets: the linear corner map *is* the
            // isoparametric map, so x(xi) must equal p to fp round-off.
            let mapped = fema_fem::tet10_point(&coords, hit.xi)
                .expect("positive jacobian")
                .x;
            for (axis, &expected) in p.iter().enumerate() {
                assert_relative_eq!(mapped[axis], expected, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn locate_handles_face_centers_vertices_and_boundary_tolerance() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh); // 1e-9 · √3

        // Box face centers: on-boundary points on shared tet faces/edges.
        for p in [
            [0.0, 0.25, 0.25],
            [1.0, 0.75, 0.25],
            [0.25, 0.0, 0.75],
            [0.75, 1.0, 0.25],
            [0.25, 0.75, 0.0],
            [0.75, 0.25, 1.0],
        ] {
            let hit = locator
                .locate(&mesh, p, tol)
                .unwrap_or_else(|| panic!("face center {p:?} must locate within tol"));
            for (axis, &expected) in p.iter().enumerate() {
                let value = hit.evaluate(&mesh, &nodal_coordinate(&mesh, axis));
                assert_relative_eq!(value, expected, epsilon = 1e-12);
            }
        }

        // All 8 box vertices.
        for x in [0.0, 1.0] {
            for y in [0.0, 1.0] {
                for z in [0.0, 1.0] {
                    assert!(
                        locator.locate(&mesh, [x, y, z], tol).is_some(),
                        "vertex ({x}, {y}, {z}) must locate"
                    );
                }
            }
        }
    }

    #[test]
    fn locate_returns_none_outside_the_mesh() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        // Clearly outside, including through-border-cell clamping.
        for p in [
            [1.5, 0.5, 0.5],
            [-0.5, 0.5, 0.5],
            [0.5, -0.1, 0.1],
            [0.5, 0.5, 2.0],
            [1.1, 1.1, 1.1],
        ] {
            assert!(
                locator.locate(&mesh, p, tol).is_none(),
                "point {p:?} is outside the mesh"
            );
        }

        // 1e-6 outside the AABB: 3 orders of magnitude beyond the default
        // tol (1e-9·diag) — must NOT produce a false positive.
        for p in [
            [1.0 + 1e-6, 0.5, 0.5],
            [0.5, 0.5, -1e-6],
            [0.5, 1.0 + 1e-6, 1.0 + 1e-6],
        ] {
            assert!(
                locator.locate(&mesh, p, tol).is_none(),
                "point {p:?} 1e-6 outside the AABB must not locate"
            );
        }
    }

    #[test]
    fn evaluate_reproduces_linear_temperature_field_exactly() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        // T = 2x + 3y + z at every node. The quadratic weights reproduce
        // linear fields exactly (partition of unity reproduces linears),
        // so any located point evaluates to the exact value, 1e-12.
        let temperature: Vec<f64> = mesh
            .nodes
            .iter()
            .map(|&x| 2.0 * x[0] + 3.0 * x[1] + x[2])
            .collect();

        let mut rng = XorShift(0xDEAD_BEEF_CAFE_0001);
        let mut probed = 0;
        for _ in 0..500 {
            let p = [
                rng.range(0.0, 1.0),
                rng.range(0.0, 1.0),
                rng.range(0.0, 1.0),
            ];
            let Some(hit) = locator.locate(&mesh, p, tol) else {
                continue;
            };
            probed += 1;
            let expected = 2.0 * p[0] + 3.0 * p[1] + p[2];
            assert_relative_eq!(hit.evaluate(&mesh, &temperature), expected, epsilon = 1e-12);
        }
        assert!(
            probed > 400,
            "random interior points should mostly locate, got {probed}/500"
        );
    }

    #[test]
    fn nearest_node_matches_brute_force_on_1000_random_points() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);

        let mut rng = XorShift(0x00C0_FFEE_0000_0042);
        for _ in 0..1000 {
            // Range extends past the box so misses are covered too.
            let p = [
                rng.range(-0.2, 1.2),
                rng.range(-0.2, 1.2),
                rng.range(-0.2, 1.2),
            ];
            let got = locator.nearest_node(&mesh, p);

            // Brute force, same tie rule (lowest index wins on equal distance).
            let mut expected = 0u32;
            let mut best_d2 = f64::INFINITY;
            for (i, &node) in mesh.nodes.iter().enumerate() {
                let d = sub(node, p);
                let d2 = dot(d, d);
                if d2 < best_d2 {
                    best_d2 = d2;
                    expected = i as u32;
                }
            }
            assert_eq!(got, expected, "nearest node for p = {p:?}");
        }
    }

    #[test]
    fn multi_volume_mesh_locates_in_each_volume() {
        // Two disjoint unit boxes (separate volumes): any tet wins, and the
        // gap between them locates to nothing.
        let a = unit_box([2, 2, 2]);
        let b_mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [2.0, 0.0, 0.0],
            max: [3.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });

        let node_off = a.nodes.len() as NodeIdx;
        let mut mesh = a.clone();
        mesh.nodes.extend(b_mesh.nodes.iter().copied());
        mesh.tets
            .extend(b_mesh.tets.iter().map(|t| t.map(|n| n + node_off)));

        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        for p in [[0.5, 0.5, 0.5], [0.1, 0.9, 0.2]] {
            let hit = locator.locate(&mesh, p, tol).expect("point in volume A");
            for (axis, &expected) in p.iter().enumerate() {
                let value = hit.evaluate(&mesh, &nodal_coordinate(&mesh, axis));
                assert_relative_eq!(value, expected, epsilon = 1e-12);
            }
        }
        for p in [[2.5, 0.5, 0.5], [2.9, 0.1, 0.8]] {
            assert!(
                locator.locate(&mesh, p, tol).is_some(),
                "point {p:?} in volume B"
            );
        }
        // The gap between the volumes is empty space.
        assert!(locator.locate(&mesh, [1.5, 0.5, 0.5], tol).is_none());
    }

    #[test]
    fn empty_mesh_locates_nothing() {
        let mesh = fema_core::mesh::Mesh::default();
        let locator = PointLocator::new(&mesh);

        assert!(locator.locate(&mesh, [0.0, 0.0, 0.0], 1e-9).is_none());
    }

    #[test]
    fn locate_from_hint_hits_and_agrees_with_plain_locate() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);

        let p0 = [0.25, 0.25, 0.25];
        let hit0 = locator.locate(&mesh, p0, tol).expect("p0 inside");

        // The same point with its own result's tet as hint: identical location.
        assert_eq!(
            locator.locate_from(&mesh, p0, tol, Some(hit0.tet)),
            Some(hit0)
        );

        // A nearby point with the stale p0 tet as hint still locates correctly.
        let p1 = [0.3, 0.3, 0.3];
        let hit1 = locator
            .locate_from(&mesh, p1, tol, Some(hit0.tet))
            .expect("p1 inside");
        let value = hit1.evaluate(&mesh, &nodal_coordinate(&mesh, 0));
        assert_relative_eq!(value, 0.3, epsilon = 1e-12);

        // A deliberately wrong hint (a far-away point's tet) must not
        // change the outcome.
        let far = locator
            .locate(&mesh, [0.9, 0.9, 0.9], tol)
            .expect("far corner point inside");
        assert_eq!(
            locator.locate_from(&mesh, p0, tol, Some(far.tet)),
            Some(hit0)
        );

        // `None` hint behaves exactly like `locate`.
        assert_eq!(
            locator.locate_from(&mesh, p0, tol, None),
            locator.locate(&mesh, p0, tol)
        );
    }

    #[test]
    fn locate_from_ignores_out_of_range_hints_without_panicking() {
        let mesh = unit_box([2, 2, 2]);
        let locator = PointLocator::new(&mesh);
        let tol = PointLocator::default_tol(&mesh);
        let p = [0.25, 0.25, 0.25];
        let plain = locator.locate(&mesh, p, tol).expect("p inside");

        assert_eq!(
            locator.locate_from(&mesh, p, tol, Some(u32::MAX)),
            Some(plain)
        );
    }

    /// Perf smoke (acceptance: 100k-tet locator build < 1 s release). Skipped
    /// in debug builds — box_mesh + grid build exceed the ~5 s debug budget —
    /// run with `cargo test --release -p fema-post -- --ignored`.
    #[test]
    #[ignore = "perf smoke: run in release mode"]
    fn build_100k_tet_locator_under_one_second() {
        // 6 · 24 · 24 · 29 = 100,224 tets.
        let mesh = unit_box([24, 24, 29]);
        assert_eq!(mesh.n_tets(), 100_224);

        let start = std::time::Instant::now();
        let locator = PointLocator::new(&mesh);
        let elapsed = start.elapsed();
        assert!(
            elapsed.as_secs_f64() < 1.0,
            "locator build took {elapsed:?} (limit 1 s in release mode)"
        );

        // Sanity: the built locator actually works.
        let tol = PointLocator::default_tol(&mesh);
        assert!(locator.locate(&mesh, [0.5, 0.5, 0.5], tol).is_some());
        assert!(locator.locate(&mesh, [1.5, 0.5, 0.5], tol).is_none());
    }
}
