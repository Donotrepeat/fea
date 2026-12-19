//! Surface and volume integration utilities — task M1-09.
//!
//! Consistent nodal load vectors from distributed load densities:
//!
//! * **Surface** (Tri6 face sets): `f_i = ∫ N_i t dA`, evaluated with the
//!   degree-4 [`tri6`] rule (contracts §9.1);
//! * **Volume** (Tet10 sets): `f_i = ∫ N_i b dV`, evaluated with the degree-5
//!   [`tet14`] rule (the mass / capacity rule, README decision D3);
//! * **Line** (Line3 sets): `f_i = ∫ N_i q dl` with 3-point Gauss on [−1, 1].
//!
//! Element/node ordering follows contracts §2.1. On a flat Tri6 with straight
//! mid-side nodes a uniform traction puts **zero** load on the three corner
//! nodes and `A/3 · t` on each mid-side node; on a straight Tet10 a uniform
//! body force puts `−V/20 · b` on each corner node and `V/5 · b` on each
//! mid-edge node (the negative corner loads are correct — quadratic shape
//! functions are negative near corners).
//!
//! Index lists are expected to be valid for the mesh (as produced by group
//! resolution over a validated mesh), exactly like the element loops
//! elsewhere in this crate. A tetrahedron whose isoparametric map has a
//! non-positive Jacobian determinant fails with
//! [`FemError::NegativeJacobian`] carrying the element index; the scalar
//! volume variant, whose signature cannot report an error, skips such an
//! element with a `tracing::warn!`.

use fema_core::ids::Vec3;
use fema_core::math::{dot, norm, sub};
use fema_core::mesh::Mesh;

use crate::error::FemError;
use crate::geometry::{gather, tet10_point, tet10_volume};
use crate::quadrature::{tet14, tri6};
use crate::shape::tri6::tri6_point;

/// Geometric properties of a set of Tri6 faces.
///
/// All integrals are evaluated with the degree-4 [`tri6`] quadrature rule
/// (contracts §9.1), which is exact for the polynomial integrands of
/// isoparametric Tri6 maps up to degree 4.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceSetGeometry {
    /// Total area `A = Σ ∫ dA` \[m²\].
    pub area: f64,
    /// Area-weighted centroid `c = ∫ x dA / A` \[m\].
    pub centroid: Vec3,
    /// Polar second-moment tensor about the centroid,
    /// `J = ∫ (|r|² I − r rᵀ) dA` with `r = x − c` \[m⁴\] (positive definite
    /// for any 2-D patch; it becomes singular only for a line-like patch).
    pub polar: [[f64; 3]; 3],
}

/// Area, area-weighted centroid and polar second-moment tensor of a set of
/// Tri6 faces (indices into `Mesh::tris`).
///
/// For an empty or fully degenerate (zero-area) face set all entries are 0.
pub fn face_set_geometry(mesh: &Mesh, tris: &[u32]) -> FaceSetGeometry {
    let rule = tri6();

    // Pass 1: area A and first moment m = ∫ x dA.
    let mut area = 0.0;
    let mut first_moment = [0.0; 3];
    for &t in tris {
        let coords = gather(&mesh.nodes, &mesh.tris[t as usize]);
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tri6_point(&coords, *xi);
            let da = w * point.da;
            area += da;
            for (m, x_k) in first_moment.iter_mut().zip(point.x) {
                *m += da * x_k;
            }
        }
    }

    if area == 0.0 {
        return FaceSetGeometry {
            area: 0.0,
            centroid: [0.0; 3],
            polar: [[0.0; 3]; 3],
        };
    }
    let centroid = [
        first_moment[0] / area,
        first_moment[1] / area,
        first_moment[2] / area,
    ];

    // Pass 2: polar tensor J = ∫ (|r|² I − r rᵀ) dA about the centroid.
    let mut polar = [[0.0; 3]; 3];
    for &t in tris {
        let coords = gather(&mesh.nodes, &mesh.tris[t as usize]);
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tri6_point(&coords, *xi);
            let r = sub(point.x, centroid);
            let da = w * point.da;
            let rr = dot(r, r);
            for a in 0..3 {
                for b in 0..3 {
                    let delta = if a == b { 1.0 } else { 0.0 };
                    polar[a][b] += da * (delta * rr - r[a] * r[b]);
                }
            }
        }
    }

    FaceSetGeometry {
        area,
        centroid,
        polar,
    }
}

/// Adds the consistent nodal load `f_i = ∫ N_i t dA` of a traction over a set
/// of Tri6 faces (indices into `Mesh::tris`) into `f`.
///
/// `f` holds 3 entries per node at `dof = 3*node + c` (structural DOF
/// numbering, contracts §9.3) and may be longer (virtual DOFs); contributions
/// are accumulated into the existing values.
///
/// `traction(x, n_out)` is evaluated at every quadrature point and returns
/// the traction vector \[Pa\]; `n_out` is the unit outward surface normal
/// (all zeros for a degenerate triangle).
pub fn add_surface_vector_load(
    mesh: &Mesh,
    tris: &[u32],
    traction: &(dyn Fn(Vec3, Vec3) -> Vec3 + Sync),
    f: &mut [f64],
) {
    let rule = tri6();
    for &t in tris {
        let conn = mesh.tris[t as usize];
        let coords = gather(&mesh.nodes, &conn);
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tri6_point(&coords, *xi);
            let t_vec = traction(point.x, point.normal);
            let da = w * point.da;
            for (i, &node) in conn.iter().enumerate() {
                let load = da * point.n[i];
                let dof = 3 * node as usize;
                for (c, &t_c) in t_vec.iter().enumerate() {
                    f[dof + c] += load * t_c;
                }
            }
        }
    }
}

/// Adds the consistent nodal load `f_i = ∫ N_i q dA` of a scalar surface
/// density over a set of Tri6 faces (indices into `Mesh::tris`) into `f`,
/// with one entry per node (`dof = node`).
///
/// `q(x)` is evaluated at every quadrature point and returns the load density
/// per unit area \[N/m² or W/m², depending on the analysis\]. Contributions
/// are accumulated into the existing values.
pub fn add_surface_scalar_load(
    mesh: &Mesh,
    tris: &[u32],
    q: &(dyn Fn(Vec3) -> f64 + Sync),
    f: &mut [f64],
) {
    let rule = tri6();
    for &t in tris {
        let conn = mesh.tris[t as usize];
        let coords = gather(&mesh.nodes, &conn);
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tri6_point(&coords, *xi);
            let da = w * point.da * q(point.x);
            for (i, &node) in conn.iter().enumerate() {
                f[node as usize] += da * point.n[i];
            }
        }
    }
}

/// Adds the consistent nodal load `f_i = ∫ N_i b dV` of a body force over a
/// set of Tet10 elements (indices into `Mesh::tets`) into `f`.
///
/// `f` holds 3 entries per node at `dof = 3*node + c` and may be longer
/// (virtual DOFs); contributions are accumulated into the existing values.
/// Integration uses the degree-5 [`tet14`] rule.
///
/// `b(e, x)` is evaluated at every quadrature point of element `e` and
/// returns the body force density \[N/m³\] (e.g. `ρ(e) · gravity`).
///
/// # Errors
///
/// [`FemError::NegativeJacobian`] carrying the element index when an element
/// cannot be integrated (non-positive Jacobian determinant). The failing
/// element contributes nothing; contributions of earlier elements remain in
/// `f`.
pub fn add_volume_vector_load(
    mesh: &Mesh,
    tets: &[u32],
    b: &(dyn Fn(u32, Vec3) -> Vec3 + Sync),
    f: &mut [f64],
) -> Result<(), FemError> {
    let rule = tet14();
    for &tet in tets {
        let conn = mesh.tets[tet as usize];
        let coords = gather(&mesh.nodes, &conn);
        // Element-local buffer so a failing element contributes nothing.
        let mut fe = [0.0; 30];
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tet10_point(&coords, *xi).map_err(|err| err.at_elem(tet))?;
            let b_vec = b(tet, point.x);
            let dv = w * point.det_j;
            for (i, &n_i) in point.n.iter().enumerate() {
                let load = dv * n_i;
                for (c, &b_c) in b_vec.iter().enumerate() {
                    fe[3 * i + c] += load * b_c;
                }
            }
        }
        for (i, &node) in conn.iter().enumerate() {
            let dof = 3 * node as usize;
            for c in 0..3 {
                f[dof + c] += fe[3 * i + c];
            }
        }
    }
    Ok(())
}

/// Adds the consistent nodal load `f_i = ∫ N_i q dV` of a scalar volume
/// density over a set of Tet10 elements (indices into `Mesh::tets`) into
/// `f`, with one entry per node (`dof = node`).
///
/// `q(e, x)` is evaluated at every quadrature point of element `e` and
/// returns the load density per unit volume \[W/m³, or N/m³ for thermal
/// source terms expressed per volume\]. Integration uses the degree-5
/// [`tet14`] rule.
///
/// This signature cannot report errors: a tetrahedron that fails to
/// integrate (non-positive Jacobian determinant) is skipped with a
/// `tracing::warn!` naming the element and contributes nothing. Vector loads
/// report the same condition as an error instead.
pub fn add_volume_scalar_load(
    mesh: &Mesh,
    tets: &[u32],
    q: &(dyn Fn(u32, Vec3) -> f64 + Sync),
    f: &mut [f64],
) {
    let rule = tet14();
    for &tet in tets {
        let conn = mesh.tets[tet as usize];
        let coords = gather(&mesh.nodes, &conn);
        // Element-local buffer so a skipped element contributes nothing.
        let mut fe = [0.0; 10];
        let mut skipped = false;
        for (xi, &w) in rule.points.iter().zip(&rule.weights) {
            match tet10_point(&coords, *xi) {
                Ok(point) => {
                    let dv = w * point.det_j * q(tet, point.x);
                    for (i, &n_i) in point.n.iter().enumerate() {
                        fe[i] += dv * n_i;
                    }
                }
                Err(err) => {
                    tracing::warn!("skipping tetrahedron {tet} in scalar volume load: {err}");
                    skipped = true;
                    break;
                }
            }
        }
        if skipped {
            continue;
        }
        for (i, &node) in conn.iter().enumerate() {
            f[node as usize] += fe[i];
        }
    }
}

/// Total volume of a set of Tet10 elements (indices into `Mesh::tets`),
/// integrated with the degree-5 [`tet14`] rule \[m³\].
///
/// # Errors
///
/// [`FemError::NegativeJacobian`] carrying the element index when an element
/// cannot be integrated (non-positive Jacobian determinant).
pub fn tets_volume(mesh: &Mesh, tets: &[u32]) -> Result<f64, FemError> {
    let mut volume = 0.0;
    for &tet in tets {
        let coords = gather(&mesh.nodes, &mesh.tets[tet as usize]);
        volume += tet10_volume(&coords).map_err(|err| err.at_elem(tet))?;
    }
    Ok(volume)
}

/// Three-point Gauss–Legendre abscissae on [−1, 1] (±√(3/5) and 0).
///
/// The canonical Line3 quadrature rule of the workspace: `add_line_vector_load`
/// integrates `dl` with it, and `fema-structural`'s `loads.rs` uses the same
/// rule for its `lines_total_length`, so a spread line force divided by that
/// length sums to *exactly* the total (both sides must share the rule).
pub const LINE3_GAUSS_POINTS: [f64; 3] = [-0.774_596_669_241_483_4, 0.0, 0.774_596_669_241_483_4];

/// Three-point Gauss–Legendre weights on [−1, 1] (5/9, 8/9, 5/9).
///
/// Shared with [`LINE3_GAUSS_POINTS`] by `fema-structural`'s `loads.rs`
/// (`lines_total_length`) for exact F/L force totals.
pub const LINE3_GAUSS_WEIGHTS: [f64; 3] = [5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0];

/// Line3 shape functions at `s ∈ [−1, 1]` (contracts §2.1 node order
/// `[end0 (s=−1), end1 (s=+1), mid (s=0)]`):
/// N0 = s(s−1)/2, N1 = s(s+1)/2, N2 = 1 − s².
fn line3_n(s: f64) -> [f64; 3] {
    [s * (s - 1.0) / 2.0, s * (s + 1.0) / 2.0, 1.0 - s * s]
}

/// Derivatives dN_i/ds of the Line3 shape functions at `s ∈ [−1, 1]`.
fn line3_dn(s: f64) -> [f64; 3] {
    [(2.0 * s - 1.0) / 2.0, (2.0 * s + 1.0) / 2.0, -2.0 * s]
}

/// Adds the consistent nodal load `f_i = ∫ N_i q dl` of a line load over a
/// set of Line3 elements (indices into `Mesh::lines`) into `f`.
///
/// `per_length` is the constant load per unit length \[N/m\]; integration
/// uses 3-point Gauss–Legendre on the natural coordinate `s ∈ [−1, 1]` with
/// the physical length element `dl = |dx/ds| ds`. `f` holds 3 entries per
/// node at `dof = 3*node + c` and may be longer (virtual DOFs); contributions
/// are accumulated into the existing values.
pub fn add_line_vector_load(mesh: &Mesh, lines: &[u32], per_length: Vec3, f: &mut [f64]) {
    for &l in lines {
        let conn = mesh.lines[l as usize];
        let coords = gather(&mesh.nodes, &conn);
        for (&s, &w) in LINE3_GAUSS_POINTS.iter().zip(&LINE3_GAUSS_WEIGHTS) {
            let shapes = line3_n(s);
            let dshapes = line3_dn(s);

            let mut dx_ds = [0.0; 3];
            for (i, &x_i) in coords.iter().enumerate() {
                for k in 0..3 {
                    dx_ds[k] += dshapes[i] * x_i[k];
                }
            }
            let dl = w * norm(dx_ds);

            for (i, &node) in conn.iter().enumerate() {
                let load = dl * shapes[i];
                let dof = 3 * node as usize;
                for (c, &q_c) in per_length.iter().enumerate() {
                    f[dof + c] += load * q_c;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::mesh::Mesh;
    use fema_core::topology::TET10_FLIP;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};

    use super::*;
    use crate::error::FemError;
    use crate::shape::tet10::NODE_NATURAL;

    /// Collects the indices of all tris carrying the face entity tag `tag`.
    fn tris_with_face(mesh: &Mesh, tag: u32) -> Vec<u32> {
        (0..mesh.tris.len() as u32)
            .filter(|&t| mesh.tri_face[t as usize] == tag)
            .collect()
    }

    /// A single flat Tri6 with area 1 m²: corners (0,0,0), (2,0,0), (0,1,0)
    /// with straight mid-side nodes; normal +z.
    fn single_tri_mesh() -> Mesh {
        let corners = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let mut nodes: Vec<Vec3> = corners.to_vec();
        let mut conn = [0u32; 6];
        for (i, _) in corners.iter().enumerate() {
            conn[i] = i as u32;
        }
        // Mid-edge nodes 3–5: mid(0,1), mid(1,2), mid(2,0) (contracts §2.1).
        for (m, &[a, b]) in [[0usize, 1], [1, 2], [2, 0]].iter().enumerate() {
            let mid = [
                0.5 * (corners[a][0] + corners[b][0]),
                0.5 * (corners[a][1] + corners[b][1]),
                0.5 * (corners[a][2] + corners[b][2]),
            ];
            conn[m + 3] = nodes.len() as u32;
            nodes.push(mid);
        }

        Mesh {
            nodes,
            tris: vec![conn],
            tri_face: vec![1],
            ..Mesh::default()
        }
    }

    /// A single straight Tet10: the reference element itself, V = 1/6 m³.
    fn single_tet_mesh() -> Mesh {
        Mesh {
            nodes: NODE_NATURAL.to_vec(),
            tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            ..Mesh::default()
        }
    }

    /// A single Line3 along x on [0, 1] m: end0 = (0,0,0), end1 = (1,0,0),
    /// mid = (0.5,0,0).
    fn single_line_mesh() -> Mesh {
        Mesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 0.0, 0.0]],
            lines: vec![[0, 1, 2]],
            ..Mesh::default()
        }
    }

    /// A mesh whose only face set is a unit square in the plane x = 0,
    /// covered by two straight Tri6s sharing the diagonal (area 1 m²,
    /// centroid at the origin).
    fn unit_square_face_mesh() -> (Mesh, Vec<u32>) {
        // 0–3: corners P1..P4 counterclockwise around the square; 4–8:
        // boundary/diagonal mid-side nodes.
        let nodes: Vec<Vec3> = vec![
            [0.0, -0.5, -0.5], // P1
            [0.0, 0.5, -0.5],  // P2
            [0.0, 0.5, 0.5],   // P3
            [0.0, -0.5, 0.5],  // P4
            [0.0, 0.0, -0.5],  // mid(P1,P2)
            [0.0, 0.5, 0.0],   // mid(P2,P3)
            [0.0, 0.0, 0.0],   // mid(P1,P3) (diagonal)
            [0.0, 0.0, 0.5],   // mid(P3,P4)
            [0.0, -0.5, 0.0],  // mid(P4,P1)
        ];
        // Both triangles ordered so the normal points in +x.
        let mesh = Mesh {
            nodes,
            tris: vec![[0, 1, 2, 4, 5, 6], [0, 2, 3, 6, 7, 8]],
            tri_face: vec![1, 1],
            ..Mesh::default()
        };
        (mesh, vec![0, 1])
    }

    const TOL: f64 = 1.0e-12;

    #[test]
    fn box_xmax_face_area_and_centroid() {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });
        let tris = tris_with_face(&mesh, face::XMAX);
        assert!(!tris.is_empty());

        let geometry = face_set_geometry(&mesh, &tris);

        // The XMAX face of the unit cube: A = 1 m², centroid (1, 0.5, 0.5).
        // The degree-4 rule integrates the constant area and linear first
        // moment exactly, so only summation round-off remains.
        assert_relative_eq!(geometry.area, 1.0, epsilon = TOL);
        for k in 0..3 {
            assert_relative_eq!(geometry.centroid[k], [1.0, 0.5, 0.5][k], epsilon = TOL);
        }
    }

    #[test]
    fn empty_face_set_has_zero_geometry() {
        let mesh = single_tri_mesh();
        let geometry = face_set_geometry(&mesh, &[]);
        assert_eq!(geometry.area, 0.0);
        assert_eq!(geometry.centroid, [0.0; 3]);
        assert_eq!(geometry.polar, [[0.0; 3]; 3]);
    }

    #[test]
    fn unit_square_face_polar_tensor() {
        let (mesh, tris) = unit_square_face_mesh();
        let geometry = face_set_geometry(&mesh, &tris);

        assert_relative_eq!(geometry.area, 1.0, epsilon = TOL);
        for k in 0..3 {
            assert_relative_eq!(geometry.centroid[k], 0.0, epsilon = TOL);
        }

        // Polar tensor of the unit square about its centroid: J_xx (normal
        // axis x) = ∫(y²+z²) dA = 1/12 + 1/12 = 1/6; J_yy = J_zz = ∫(x²+z²) =
        // 0 + 1/12 = 1/12; all products r_a r_b integrate to zero by
        // symmetry. The degree-4 rule integrates the quadratic integrand
        // exactly on these straight (affine) triangles.
        let expected = [
            [1.0 / 6.0, 0.0, 0.0],
            [0.0, 1.0 / 12.0, 0.0],
            [0.0, 0.0, 1.0 / 12.0],
        ];
        for a in 0..3 {
            for b in 0..3 {
                assert_relative_eq!(geometry.polar[a][b], expected[a][b], epsilon = 1.0e-13);
            }
        }
    }

    #[test]
    fn uniform_traction_on_box_face_sums_to_total_force() {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });
        let tris = tris_with_face(&mesh, face::XMAX);

        // Headroom for 6 virtual DOFs after the physical ones must stay
        // untouched.
        let mut f = vec![0.0; 3 * mesh.n_nodes() + 6];
        add_surface_vector_load(&mesh, &tris, &|_x, _n| [0.0, 0.0, -10.0], &mut f);

        let total: [f64; 3] =
            std::array::from_fn(|c| (0..mesh.n_nodes()).map(|n| f[3 * n + c]).sum());
        // Σ f = ∫ t dA = (0, 0, −10 N) over the 1 m² face.
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);
        assert_relative_eq!(total[2], -10.0, epsilon = TOL);

        // The virtual-DOF headroom stays at zero.
        assert!(f[3 * mesh.n_nodes()..].iter().all(|&v| v == 0.0));
    }

    #[test]
    fn single_tri_corner_loads_are_zero() {
        let mesh = single_tri_mesh();
        let mut f = vec![0.0; 3 * mesh.n_nodes()];

        add_surface_vector_load(&mesh, &[0], &|_x, _n| [0.0, 0.0, -10.0], &mut f);

        // Corner nodes 0–2 carry no load from a uniform traction on a flat
        // straight-sided tri (exact integral is zero; only quadrature
        // round-off remains, so an absolute 1e-14 tolerance is right).
        for node in 0..3 {
            for c in 0..3 {
                assert_relative_eq!(f[3 * node + c], 0.0, epsilon = 1.0e-14);
            }
        }
        // Each mid-side node carries A/3 · t with A = 1 m², t = (0,0,−10) Pa.
        for node in 3..6 {
            assert_relative_eq!(f[3 * node + 2], -10.0 / 3.0, epsilon = 1.0e-14);
            assert_relative_eq!(f[3 * node], 0.0, epsilon = 1.0e-14);
            assert_relative_eq!(f[3 * node + 1], 0.0, epsilon = 1.0e-14);
        }
        // Total force is still ∫ t dA = −10 N.
        let total: f64 = (0..mesh.n_nodes()).map(|n| f[3 * n + 2]).sum();
        assert_relative_eq!(total, -10.0, epsilon = TOL);
    }

    #[test]
    fn scalar_surface_load_integrates_quadratic_field() {
        let (mesh, tris) = unit_square_face_mesh();
        let mut f = vec![0.0; mesh.n_nodes()];

        add_surface_scalar_load(&mesh, &tris, &|x| x[1] * x[1], &mut f);

        // Σ f = ∫ y² dA over the unit square = 1/12; the degree-4 rule
        // integrates the quadratic integrand exactly.
        let total: f64 = f.iter().sum();
        assert_relative_eq!(total, 1.0 / 12.0, epsilon = TOL);
    }

    #[test]
    fn uniform_body_force_on_single_tet_load_pattern() {
        let mesh = single_tet_mesh();
        let mut f = vec![0.0; 3 * mesh.n_nodes()];

        add_volume_vector_load(&mesh, &[0], &|_e, _x| [0.0, 0.0, 5.0], &mut f)
            .expect("valid element");

        let volume = tets_volume(&mesh, &[0]).expect("valid element");
        assert_relative_eq!(volume, 1.0 / 6.0, epsilon = 1.0e-14);

        // Corners get −V/20 · b, mid-edge nodes get V/5 · b (negative corner
        // loads are correct for quadratic shape functions). tet14 integrates
        // the degree-2 integrand exactly on the affine element.
        for node in 0..4 {
            assert_relative_eq!(f[3 * node + 2], 5.0 * (-volume / 20.0), max_relative = TOL);
            assert_relative_eq!(f[3 * node], 0.0, epsilon = 1.0e-14);
            assert_relative_eq!(f[3 * node + 1], 0.0, epsilon = 1.0e-14);
        }
        for node in 4..10 {
            assert_relative_eq!(f[3 * node + 2], 5.0 * (volume / 5.0), max_relative = TOL);
        }
        // Total force is the body force times the volume: 5 N/m³ · 1/6 m³.
        let total: f64 = (0..mesh.n_nodes()).map(|n| f[3 * n + 2]).sum();
        assert_relative_eq!(total, 5.0 * volume, epsilon = TOL);
    }

    #[test]
    fn body_force_over_unit_cube_sums_to_weight() {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });
        let tets: Vec<u32> = (0..mesh.n_tets() as u32).collect();
        let rho_g = 2700.0 * 9.806_65; // ρ·g [N/m³]

        let mut f = vec![0.0; 3 * mesh.n_nodes()];
        add_volume_vector_load(&mesh, &tets, &|_e, _x| [0.0, 0.0, rho_g], &mut f)
            .expect("valid box mesh");

        // Σ f_z = ρg · V = ρg · 1 m³ (relative tolerance: the sum over all
        // nodes accumulates f64 round-off of order 1e-15 relative).
        let total: f64 = (0..mesh.n_nodes()).map(|n| f[3 * n + 2]).sum();
        assert_relative_eq!(total, rho_g, max_relative = TOL);

        let lateral: f64 = (0..mesh.n_nodes()).map(|n| f[3 * n] + f[3 * n + 1]).sum();
        assert_relative_eq!(lateral, 0.0, epsilon = TOL);
    }

    #[test]
    fn scalar_volume_load_matches_vector_pattern() {
        let mesh = single_tet_mesh();
        let mut f = vec![0.0; mesh.n_nodes()];

        add_volume_scalar_load(&mesh, &[0], &|_e, _x| 1.0, &mut f);

        let volume = tets_volume(&mesh, &[0]).expect("valid element");
        for &value in f.iter().take(4) {
            assert_relative_eq!(value, -volume / 20.0, max_relative = TOL);
        }
        for &value in f.iter().take(10).skip(4) {
            assert_relative_eq!(value, volume / 5.0, max_relative = TOL);
        }
        let total: f64 = f.iter().sum();
        assert_relative_eq!(total, volume, epsilon = TOL);
    }

    #[test]
    fn scalar_volume_load_skips_unintegratable_tet() {
        // Negatively oriented tet: the vector variant reports an error, the
        // scalar variant (which cannot) skips the element with a warning and
        // leaves `f` untouched.
        let mut mesh = single_tet_mesh();
        mesh.tets[0] = std::array::from_fn(|i| TET10_FLIP[i] as u32);

        let mut f = vec![0.0; 3 * mesh.n_nodes()];
        let err = add_volume_vector_load(&mesh, &[0], &|_e, _x| [1.0; 3], &mut f)
            .expect_err("inverted element must fail");
        assert!(
            matches!(err, FemError::NegativeJacobian { elem: Some(0), .. }),
            "unexpected error: {err:?}"
        );

        let mut f_scalar = vec![0.0; mesh.n_nodes()];
        add_volume_scalar_load(&mesh, &[0], &|_e, _x| 1.0, &mut f_scalar);
        assert!(f_scalar.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn tets_volume_of_unit_cube_is_one() {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });
        let tets: Vec<u32> = (0..mesh.n_tets() as u32).collect();
        let volume = tets_volume(&mesh, &tets).expect("valid box mesh");
        assert_relative_eq!(volume, 1.0, epsilon = TOL);
    }

    #[test]
    fn line_load_splits_by_line3_shape_integrals() {
        let mesh = single_line_mesh();
        let mut f = vec![0.0; 3 * mesh.n_nodes()];

        add_line_vector_load(&mesh, &[0], [0.0, 0.0, 12.0], &mut f);

        // ∫ N0 ds = ∫ N1 ds = 1/3, ∫ N2 ds = 4/3 on [−1,1]; with |dx/ds| = 1/2
        // the 1 m line carries: ends 12·(1/3)(1/2) = 2 N, mid 12·(4/3)(1/2) =
        // 8 N, all in z (dof = 3*node + 2). 3-point Gauss integrates the
        // quadratic shapes exactly.
        assert_relative_eq!(f[2], 2.0, epsilon = TOL); // end 0, z dof
        assert_relative_eq!(f[5], 2.0, epsilon = TOL); // end 1, z dof
        assert_relative_eq!(f[8], 8.0, epsilon = TOL); // mid, z dof
        let total: f64 = (0..3).map(|n| f[3 * n + 2]).sum();
        assert_relative_eq!(total, 12.0, epsilon = TOL);
        for i in [0usize, 1, 3, 4, 6, 7] {
            assert_relative_eq!(f[i], 0.0, epsilon = 1.0e-14);
        }
    }

    #[test]
    fn line_load_on_longer_line_scales_with_length() {
        // 2 m line: |dx/ds| = 1, so every entry doubles.
        let mesh = Mesh {
            nodes: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            lines: vec![[0, 1, 2]],
            ..Mesh::default()
        };
        let mut f = vec![0.0; 3 * mesh.n_nodes()];
        add_line_vector_load(&mesh, &[0], [3.0, 0.0, 0.0], &mut f);

        // |dx/ds| = 1 for the 2 m line, so ∫ N0 dl = 1/3, ∫ N2 dl = 4/3 and
        // the ends carry 3·1/3 = 1 N, the mid 3·4/3 = 4 N (total 6 N =
        // 3 N/m · 2 m).
        assert_relative_eq!(f[0], 1.0, epsilon = TOL); // end 0, x dof
        assert_relative_eq!(f[3], 1.0, epsilon = TOL); // end 1, x dof
        assert_relative_eq!(f[6], 4.0, epsilon = TOL); // mid, x dof
        let total: f64 = (0..3).map(|n| f[3 * n]).sum();
        assert_relative_eq!(total, 6.0, epsilon = TOL); // 3 N/m · 2 m
    }
}
