//! Distributing remote loads (RBE3-style) — task M2-08, decision D9.
//!
//! A case load `type = "remote"` with `coupling = "distributing"`
//! ([`LoadSpec::Remote`](fema_core::case::LoadSpec::Remote)) applies a total
//! force `F` [N] and a total moment `M_c` [N·m] *about the remote point*
//! `c`. Instead of coupling the group's nodes to virtual point DOFs (the
//! rigid RBE2 way, task M2-09), the load is spread over the group's faces as
//! an **equivalent linear traction**
//!
//! ```text
//! t(x) = F/A + (J⁻¹ M) × (x − s)
//! ```
//!
//! with `A` the total face area, `s` the area-weighted centroid of the face
//! patch and `J` the patch's area-inertia (polar second-moment) tensor about
//! `s`, `J_ij = ∫ (r² δ_ij − r_i r_j) dA` with `r = x − s`. All integrals run
//! over the *actual* (possibly non-planar) surface with the degree-4 Tri6
//! rule: `face_set_geometry` integrates the surface metric
//! `|∂x/∂ξ × ∂x/∂η|`, so `A` and `J` use the true surface measure and the
//! formulas hold verbatim on curved and bent patches.
//!
//! The moment is evaluated about the centroid, with the user's remote-point
//! moment transferred there (`M = M_c + (c − s) × F`). This makes the
//! distribution an *exact* equivalent system for every remote point:
//!
//! * `∫ t dA = F` — because `∫ (x − s) dA = 0` by definition of the centroid;
//! * `∫ (x − s) × t dA = M` — because
//!   `∫ (x−s) × ((J⁻¹M) × (x−s)) dA = J J⁻¹ M`;
//! * `∫ (x − c) × t dA = M_c` — by the moment-transformation identity
//!   between `s` and `c`.
//!
//! Evaluating the traction directly about the user's remote point —
//! `t = F/A + (J_c⁻¹ M_c) × (x − c)` with the parallel-axis-shifted tensor
//! `J_c = J + A(|d|² I − d dᵀ)`, `d = s − c` — does **not** equilibrate for
//! `c ≠ s`: the linear term picks up a spurious net force
//! `A (J_c⁻¹M_c) × (s − c)` (and the uniform term a spurious moment). The
//! parallel-axis identity itself is correct — it is how `J` about any point
//! can be recovered from `face_set_geometry`'s centroidal tensor — but the
//! traction must be built about the centroid with the transferred moment.
//!
//! The traction enters the load vector through the surface utilities of
//! M1-09: `f_i = ∫ N_i t dA` with the degree-4 Tri6 rule, which is exact for
//! the (linear traction × quadratic shape function) integrand. A degenerate
//! group (zero area, or an area-inertia tensor whose dimensionless
//! eigenvalue ratio `λ_min/λ_max < 1e-12` — a sliver- or line-like patch;
//! see [`is_degenerate_inertia`]) fails with
//! [`StructuralError::DegenerateRemoteGroup`]; a group spanning several
//! disjoint patches draws a `tracing::warn!` (legal, but usually a user
//! mistake). In dev builds the exact equilibrium of the accumulated nodal
//! loads is re-checked with `debug_assert` after every distributing load
//! (see `debug_assert_equilibrium` below).

use fema_core::fem_input::FemInput;
use fema_core::ids::{NodeIdx, Vec3};
use fema_core::math::{add, cross, dot, norm, scale, sub};
use fema_core::mesh::Mesh;
use fema_fem::integrate::{add_surface_vector_load, face_set_geometry};
use tracing::warn;

use crate::error::StructuralError;

/// Relative eigenvalue floor for the polar tensor `J` (task M2-08; fixed in
/// wave-10 review W10-2).
///
/// `J = ∫ (|r|² I − r rᵀ) dA` has units m⁴ (eigenvalues m⁴), and the
/// traction inverts `J`; its conditioning is the dimensionless, scale-free
/// eigenvalue ratio `λ_min/λ_max`. A ratio below `1e-12` means a condition
/// number above `1e12` (for an `b × h` rectangle this is an aspect ratio
/// `b/h ≈ 1e6`), i.e. numerically singular in `f64`. The old check
/// `det J < 1e-12·A³` compared L¹² against L⁶ and rejected any normal square
/// face smaller than ~0.031 m; even the dimensionless `det J / A⁶` is not a
/// sliver measure for a planar patch (`det J/A⁶ = (b²+h²)/(1728·b·h)` is
/// minimized by a square and *grows* with aspect ratio). The eigenvalue
/// ratio is scale-invariant and does reject thin patches.
const DEGENERATE_EIGEN_RATIO: f64 = 1.0e-12;

/// Traction of an equivalent linear RBE3 distribution (contracts §10,
/// decision D9) at position `x`:
///
/// ```text
/// t(x) = f / A + (J⁻¹ m) × (x − c)
/// ```
///
/// `face_area` is the total loaded area [m²], `inertia` the area-inertia
/// (polar second-moment) tensor `J` [m⁴], `f` the total force [N] and `m`
/// the moment [N·m] about the reference point `c` [m].
///
/// For the distribution to be an *exact* equivalent system
/// (`∫ t dA = f`, `∫ (x−c) × t dA = m`), `inertia` must be taken **about
/// `c`** and `m` must be the moment **about `c`**. The load assembly
/// (`add_distributing` below) guarantees this by evaluating the traction
/// about the patch centroid with the remote-point moment transferred there.
///
/// # Panics
///
/// Never in release builds. In debug builds a `debug_assert` fires when
/// `det J` is zero or non-finite: [`invert3`] then falls back to the zero
/// matrix, so the moment term is silently dropped and the traction becomes
/// `f / A` only. The internal caller (`add_distributing` below) screens its
/// tensors up front ([`StructuralError::DegenerateRemoteGroup`]) and never
/// trips the assert; direct callers of this public fn must screen their
/// tensors the same way.
#[must_use]
pub fn rbe3_traction(
    face_area: f64,
    inertia: [[f64; 3]; 3],
    f: Vec3,
    m: Vec3,
    x: Vec3,
    c: Vec3,
) -> Vec3 {
    let uniform = scale(f, 1.0 / face_area);
    let det = det3(inertia);
    debug_assert!(
        det.is_finite() && det != 0.0,
        "rbe3_traction: singular or non-finite inertia tensor (det J = {det}); \
         the moment term would be silently dropped — screen the tensor like \
         `add_distributing` does"
    );
    let spin = mat3_vec3(invert3(inertia), m);
    add(uniform, cross(spin, sub(x, c)))
}

/// Adds the nodal loads of one `remote` load with `coupling = "distributing"`
/// to the per-load scratch vector `f` (contracts §10; called from the
/// `Remote` arm of [`load_vector`](crate::loads::load_vector)).
///
/// # Errors
/// [`StructuralError::Group`] for an unknown load group;
/// [`StructuralError::DegenerateRemoteGroup`] when the group selects no
/// faces, has zero total area, or an area-inertia tensor whose smallest
/// eigenvalue is below `1e-12·λ_max` (a sliver- or line-like patch; a
/// bigger, better-shaped/meshed face group is needed).
pub(crate) fn add_distributing(
    input: &FemInput,
    index: usize,
    group: &str,
    point: Vec3,
    force: Vec3,
    moment: Vec3,
    f: &mut [f64],
) -> Result<(), StructuralError> {
    let mesh = input.mesh;
    let resolved = input.groups.get(group)?;
    if resolved.tris.is_empty() {
        return Err(degenerate(index, group));
    }

    // Area, centroid and area-inertia tensor — all integrated over the
    // actual surface (the surface metric), so bent and curved patches are
    // handled exactly by the same formulas.
    let geometry = face_set_geometry(mesh, &resolved.tris);
    let area = geometry.area;
    if !area.is_finite() || area <= 0.0 {
        return Err(degenerate(index, group));
    }
    let inertia = geometry.polar; // about the centroid (module docs)
    if is_degenerate_inertia(inertia) {
        return Err(degenerate(index, group));
    }

    // A group made of several disjoint patches is legal, but usually a user
    // mistake (e.g. two face tags selected at once): warn, don't stop.
    let patches = patch_components(mesh, &resolved.tris);
    if patches > 1 {
        warn!(
            load = index,
            group,
            patches,
            "remote load group spans multiple disjoint patches; the \
             distributing traction covers all of them (check the group \
             definition)"
        );
    }

    let centroid = geometry.centroid;
    // Moment of the load system about the patch centroid:
    // M = M_c + (c − s) × F (moment-transformation identity, module docs).
    let moment_at_centroid = add(moment, cross(sub(point, centroid), force));

    let traction = move |x: Vec3, _normal: Vec3| {
        rbe3_traction(area, inertia, force, moment_at_centroid, x, centroid)
    };
    add_surface_vector_load(mesh, &resolved.tris, &traction, f);

    // Exact-equilibrium self-check of the accumulated nodal loads (dev
    // builds only; compiles to nothing in release).
    #[cfg(debug_assertions)]
    debug_assert_equilibrium(
        mesh,
        &resolved.tris,
        area,
        inertia,
        force,
        moment_at_centroid,
        centroid,
        point,
        moment,
        f,
        index,
    );
    #[cfg(not(debug_assertions))]
    let _ = (point, moment);

    Ok(())
}

/// Builds the degenerate-group error for load `index` on group `group`.
fn degenerate(index: usize, group: &str) -> StructuralError {
    StructuralError::DegenerateRemoteGroup {
        load_index: index,
        group: group.to_owned(),
    }
}

/// Whether the polar tensor `J` is unusable for the RBE3 traction.
///
/// `J` is symmetric positive semi-definite (each integrand `|r|²I − rrᵀ` is
/// PSD); its smallest eigenvalue vanishes for a line-like patch and its
/// dimensionless ratio to the largest eigenvalue measures sliver-ness
/// independently of patch size. Reject non-finite tensors, non-positive
/// largest eigenvalue, zero/negative smallest eigenvalue, and
/// `λ_min < DEGENERATE_EIGEN_RATIO · λ_max`. `nalgebra`'s `SymmetricEigen`
/// computes the three eigenvalues of this tiny matrix exactly enough — the
/// threshold is twelve orders of magnitude above f64 round-off.
fn is_degenerate_inertia(inertia: [[f64; 3]; 3]) -> bool {
    use nalgebra::{Matrix3, SymmetricEigen};

    if inertia.iter().flatten().any(|value| !value.is_finite()) {
        return true;
    }
    let matrix = Matrix3::new(
        inertia[0][0],
        inertia[0][1],
        inertia[0][2],
        inertia[1][0],
        inertia[1][1],
        inertia[1][2],
        inertia[2][0],
        inertia[2][1],
        inertia[2][2],
    );
    let eigenvalues = SymmetricEigen::new(matrix).eigenvalues;
    let largest = eigenvalues
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let smallest = eigenvalues.iter().copied().fold(f64::INFINITY, f64::min);
    !(largest > 0.0 && smallest > 0.0 && smallest >= DEGENERATE_EIGEN_RATIO * largest)
}

/// Determinant of a 3×3 row-major matrix.
fn det3(j: [[f64; 3]; 3]) -> f64 {
    j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
        - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])
}

/// Closed-form (cofactor) inverse of a 3×3 row-major matrix, or `None` when
/// the determinant is zero or non-finite. The area-inertia tensors handed to
/// [`rbe3_traction`] are symmetric, so the asymmetry of the general formula
/// is never exercised with badly conditioned nonsymmetric input.
fn invert3(j: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = det3(j);
    if det == 0.0 || !det.is_finite() {
        // Only reachable through direct [`rbe3_traction`] calls with a
        // singular tensor; `add_distributing` screens its tensors up front.
        // The zero matrix keeps the arithmetic finite (t = f/A only).
        return [[0.0; 3]; 3];
    }
    [
        [
            (j[1][1] * j[2][2] - j[1][2] * j[2][1]) / det,
            (j[0][2] * j[2][1] - j[0][1] * j[2][2]) / det,
            (j[0][1] * j[1][2] - j[0][2] * j[1][1]) / det,
        ],
        [
            (j[1][2] * j[2][0] - j[1][0] * j[2][2]) / det,
            (j[0][0] * j[2][2] - j[0][2] * j[2][0]) / det,
            (j[0][2] * j[1][0] - j[0][0] * j[1][2]) / det,
        ],
        [
            (j[1][0] * j[2][1] - j[1][1] * j[2][0]) / det,
            (j[0][1] * j[2][0] - j[0][0] * j[2][1]) / det,
            (j[0][0] * j[1][1] - j[0][1] * j[1][0]) / det,
        ],
    ]
}

/// Product of a 3×3 row-major matrix with a vector.
fn mat3_vec3(j: [[f64; 3]; 3], v: Vec3) -> Vec3 {
    std::array::from_fn(|i| dot(j[i], v))
}

/// Number of connected components among `tris` — a small union-find over the
/// triangles' nodes (any shared node merges two triangles; on a conforming
/// surface mesh adjacent triangles share a full edge).
fn patch_components(mesh: &Mesh, tris: &[u32]) -> usize {
    let mut parent: Vec<usize> = (0..tris.len()).collect();
    // Path-halving find; `parent` shrinks towards the root on every walk.
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    // First triangle that used each node; a node reused by another triangle
    // merges the two (cheap O(nodes) pass, no neighbor lists needed).
    let mut owner: std::collections::HashMap<NodeIdx, usize> =
        std::collections::HashMap::with_capacity(6 * tris.len());
    for (i, &t) in tris.iter().enumerate() {
        for &node in &mesh.tris[t as usize] {
            match owner.entry(node) {
                std::collections::hash_map::Entry::Occupied(entry) => {
                    let (a, b) = (i, *entry.get());
                    let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                    if ra != rb {
                        parent[ra] = rb;
                    }
                }
                std::collections::hash_map::Entry::Vacant(entry) => {
                    entry.insert(i);
                }
            }
        }
    }
    (0..tris.len())
        .map(|i| find(&mut parent, i))
        .collect::<std::collections::HashSet<_>>()
        .len()
}

/// Dev-build self-check of the exact equilibrium identities (module docs):
/// the accumulated nodal loads of this load sum to `∫ t dA = F`, and the
/// traction integrated over the faces reproduces the remote-point moment
/// `∫ (x−c) × t dA = M_c`. Both are exact under the degree-4 Tri6 rule, so
/// any deviation is a bug; 1e-9 relative leaves headroom for f64 round-off
/// of the quadrature sums.
#[allow(clippy::too_many_arguments)] // self-check plumbing, not an API
#[cfg(debug_assertions)]
fn debug_assert_equilibrium(
    mesh: &Mesh,
    tris: &[u32],
    area: f64,
    inertia: [[f64; 3]; 3],
    force: Vec3,
    moment_at_centroid: Vec3,
    centroid: Vec3,
    point: Vec3,
    moment: Vec3,
    f: &[f64],
    index: usize,
) {
    use fema_fem::{gather, quadrature::tri6, tri6_point};

    // 1. Σ nodal forces (physical DOFs only) == F.
    let mut force_sum = [0.0; 3];
    for node in 0..mesh.n_nodes() {
        for c in 0..3 {
            force_sum[c] += f[3 * node + c];
        }
    }
    // Traction scale |t| ≈ |F|/A + |M|/(A·L) with L = √A a characteristic
    // patch size, so the force integral is ≈ |F| + |M|/L.
    let length = area.sqrt();
    let force_tol = 1.0e-9 * (norm(force) + norm(moment_at_centroid) / length);
    for c in 0..3 {
        debug_assert!(
            (force_sum[c] - force[c]).abs() <= force_tol,
            "load[{index}]: distributing remote load does not reproduce its \
             total force (component {c}: {} vs {})",
            force_sum[c],
            force[c]
        );
    }

    // 2. ∫ (x−c) × t dA == M_c, integrated with the same Tri6 rule.
    let rule = tri6();
    let mut moment_sum = [0.0; 3];
    for &t in tris {
        let coords = gather(&mesh.nodes, &mesh.tris[t as usize]);
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let quad = tri6_point(&coords, *xi);
            let traction =
                rbe3_traction(area, inertia, force, moment_at_centroid, quad.x, centroid);
            let arm = cross(sub(quad.x, point), traction);
            let da = w * quad.da;
            for c in 0..3 {
                moment_sum[c] += da * arm[c];
            }
        }
    }
    // Moment scale |M| + |F|·L.
    let moment_tol = 1.0e-9 * (norm(moment) + norm(force) * length);
    for c in 0..3 {
        debug_assert!(
            (moment_sum[c] - moment[c]).abs() <= moment_tol,
            "load[{index}]: distributing remote load does not reproduce its \
             moment about the remote point (component {c}: {} vs {})",
            moment_sum[c],
            moment[c]
        );
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_fem::{gather, quadrature::tri6, tri6_point};

    use super::*;

    /// A 2×2 square patch in the plane z = 0, centred on the origin, covered
    /// by two straight Tri6s sharing the diagonal (area 4 m²). Corner nodes
    /// 0–3 counterclockwise, mid-side nodes 4–8.
    fn square_patch_mesh() -> (Mesh, Vec<u32>) {
        let nodes: Vec<Vec3> = vec![
            [-1.0, -1.0, 0.0], // 0: corner (−1,−1)
            [1.0, -1.0, 0.0],  // 1: corner (+1,−1)
            [1.0, 1.0, 0.0],   // 2: corner (+1,+1)
            [-1.0, 1.0, 0.0],  // 3: corner (−1,+1)
            [0.0, -1.0, 0.0],  // 4: mid(0,1)
            [1.0, 0.0, 0.0],   // 5: mid(1,2)
            [0.0, 1.0, 0.0],   // 6: mid(2,3) = (0,+1)
            [-1.0, 0.0, 0.0],  // 7: mid(3,0)
            [0.0, 0.0, 0.0],   // 8: diagonal mid (shared by both tris)
        ];
        let mesh = Mesh {
            nodes,
            tris: vec![[0, 1, 2, 4, 5, 8], [0, 2, 3, 8, 6, 7]],
            tri_face: vec![1, 1],
            ..Mesh::default()
        };
        (mesh, vec![0, 1])
    }

    /// Area-inertia tensor of the 2×2 square patch about its centroid (the
    /// origin): J_xx = ∫(y²+z²) dA = ∫y² dA = 4/3, J_yy = 4/3,
    /// J_zz = ∫(x²+y²) dA = 8/3 (straight-sided flat patch, exact integrals).
    fn square_inertia() -> [[f64; 3]; 3] {
        [
            [4.0 / 3.0, 0.0, 0.0],
            [0.0, 4.0 / 3.0, 0.0],
            [0.0, 0.0, 8.0 / 3.0],
        ]
    }

    /// Numerically integrates `∫ t dA` and `∫ (x−p) × t dA` over `tris` with
    /// the degree-4 Tri6 rule (the traction itself is evaluated by
    /// [`rbe3_traction`] about `c` with moment `moment`).
    #[allow(clippy::too_many_arguments)] // test helper over a contract API
    fn integrate_totals(
        mesh: &Mesh,
        tris: &[u32],
        area: f64,
        inertia: [[f64; 3]; 3],
        force: Vec3,
        moment: Vec3,
        c: Vec3,
        p: Vec3,
    ) -> (Vec3, Vec3) {
        let rule = tri6();
        let mut force_integral = [0.0; 3];
        let mut moment_integral = [0.0; 3];
        for &t in tris {
            let coords = gather(&mesh.nodes, &mesh.tris[t as usize]);
            for (xi, &w) in rule.points.iter().zip(&rule.weights) {
                let quad = tri6_point(&coords, *xi);
                let traction = rbe3_traction(area, inertia, force, moment, quad.x, c);
                let arm = cross(sub(quad.x, p), traction);
                let da = w * quad.da;
                for k in 0..3 {
                    force_integral[k] += da * traction[k];
                    moment_integral[k] += da * arm[k];
                }
            }
        }
        (force_integral, moment_integral)
    }

    const TOL: f64 = 1.0e-12;

    #[test]
    fn traction_pure_force_is_uniform() {
        // t = f/A everywhere, independent of x and c.
        let t1 = rbe3_traction(
            2.0,
            square_inertia(),
            [0.0, 0.0, -10.0],
            [0.0; 3],
            [1.0, 2.0, 3.0],
            [9.0, 9.0, 9.0],
        );
        let t2 = rbe3_traction(
            2.0,
            square_inertia(),
            [0.0, 0.0, -10.0],
            [0.0; 3],
            [-4.0, 0.5, 1.0],
            [0.0; 3],
        );
        assert_relative_eq!(t1[2], -5.0, epsilon = TOL);
        assert_relative_eq!(t2[2], -5.0, epsilon = TOL);
        assert_relative_eq!(t1[0], 0.0, epsilon = TOL);
        assert_relative_eq!(t1[1], 0.0, epsilon = TOL);
        assert_relative_eq!(t2[0], 0.0, epsilon = TOL);
        assert_relative_eq!(t2[1], 0.0, epsilon = TOL);
    }

    #[test]
    fn traction_pure_moment_is_linear_and_integrates_to_zero_force() {
        // w = J⁻¹m with J = diag(4/3, 4/3, 8/3), m = (100, 40, −25):
        // w = (75, 30, −75/8). The traction is w × (x − c).
        let force = [0.0; 3];
        let moment = [100.0, 40.0, -25.0];
        let c = [0.0; 3];
        let w = mat3_vec3(invert3(square_inertia()), moment);
        assert_relative_eq!(w[0], 75.0, epsilon = TOL);
        assert_relative_eq!(w[1], 30.0, epsilon = TOL);
        assert_relative_eq!(w[2], -25.0 / (8.0 / 3.0), epsilon = TOL);

        let t = rbe3_traction(4.0, square_inertia(), force, moment, [1.0, 0.5, -0.25], c);
        let expected = cross(w, [1.0, 0.5, -0.25]);
        for k in 0..3 {
            assert_relative_eq!(t[k], expected[k], epsilon = TOL);
        }

        // Over the patch the linear traction integrates to zero net force
        // and exactly the applied moment about c (the patch centroid).
        let (mesh, tris) = square_patch_mesh();
        let (force_integral, moment_integral) =
            integrate_totals(&mesh, &tris, 4.0, square_inertia(), force, moment, c, c);
        for k in 0..3 {
            assert_relative_eq!(force_integral[k], 0.0, epsilon = 1.0e-9);
            assert_relative_eq!(moment_integral[k], moment[k], max_relative = 1.0e-9);
        }
    }

    #[test]
    fn traction_reproduces_force_and_moment_about_an_off_patch_point() {
        // General load: F ≠ 0, M_c about a remote point c off the patch.
        // The caller (add_distributing) transfers the moment to the centroid
        // and evaluates the traction there; with the transferred moment the
        // helper reproduces both totals exactly — about the *remote* point.
        let force = [3.0, -2.0, 5.0];
        let point = [10.0, -3.0, 4.0]; // remote point c
        let moment = [100.0, 40.0, -25.0];
        let centroid = [0.0; 3];
        // M about the centroid: M_c + (c − s) × F.
        let transferred = add(moment, cross(sub(point, centroid), force));

        let (mesh, tris) = square_patch_mesh();
        let (force_integral, moment_integral) = integrate_totals(
            &mesh,
            &tris,
            4.0,
            square_inertia(),
            force,
            transferred,
            centroid,
            point,
        );
        for k in 0..3 {
            assert_relative_eq!(force_integral[k], force[k], max_relative = 1.0e-9);
            assert_relative_eq!(moment_integral[k], moment[k], max_relative = 1.0e-9);
        }
    }
}
