//! Stress and strain recovery to nodes — task M1-16 (contracts §10,
//! README decision D15).
//!
//! [`recover_stress_strain`] turns the solved nodal displacements into
//! averaged nodal stresses and strains:
//!
//! 1. per element and per `tet4` Gauss point, `ε = B·u_e` ([`b_matrix`],
//!    node-major element dofs, **engineering** shear) and `σ = D·ε` with the
//!    element's per-material `D` matrix (global axes) from the
//!    [`ElasticityTable`];
//! 2. extrapolate the four Gauss-point values to the four corners with the
//!    shared D15 matrix ([`gauss_to_nodes`], Gauss point `k` ↔ corner `k`);
//! 3. mid-edge nodes take the average of their edge-end corners
//!    ([`TET10_EDGES`] ordering, contracts §2.1) *within the element*;
//! 4. nodal values are the **unweighted mean over all elements sharing the
//!    node** (decision D15 — the thermal flux recovery uses element-volume
//!    weights instead, a deliberate difference between the two recipes).
//!
//! Additionally the **unaveraged** von Mises peak over all Gauss points is
//! tracked (with the element that carries it) — the nodal averaging smooths
//! peaks away, and decision D15 keeps the raw peak available alongside the
//! averaged field ([`fema_post::derived::von_mises`]).
//!
//! Nodes covered by no tetrahedron get zero stress/strain.

use fema_core::fem_input::FemInput;
use fema_core::ids::{ElemIdx, Vec3};
use fema_core::topology::TET10_EDGES;
use fema_fem::quadrature::tet4;
use fema_fem::{gather, gauss_to_nodes, tet10_point};
use nalgebra::SVector;
use rayon::prelude::*;

use fema_post::derived::von_mises;

use crate::bmatrix::b_matrix;
use crate::constitutive::{ElasticityTable, Voigt6};
use crate::error::StructuralError;

/// Recovered nodal stress and strain (contracts §10).
///
/// One entry per mesh node, in mesh-node order; stress in [Pa], strain
/// dimensionless. Both vectors are Voigt-ordered `[xx, yy, zz, xy, yz, xz]`;
/// the strain carries **engineering** shear (`γ = 2ε`, the `B·u_e` form) —
/// conversion to tensor shear happens in results packaging (task M1-27).
#[derive(Debug, Clone)]
pub struct NodalStressStrain {
    /// Nodal-averaged stress [Pa] (decision D15).
    pub stress: Vec<Voigt6>,
    /// Nodal-averaged strain with engineering shear (contracts §10).
    pub strain: Vec<Voigt6>,
    /// Unaveraged von Mises peak over all Gauss points: `(value [Pa],
    /// element index)` — the raw counterpart of the smoothed nodal field
    /// (decision D15).
    pub max_von_mises_gauss: (f64, ElemIdx),
}

/// Per-rayon-fold accumulator: unweighted nodal sums + element counts
/// (decision D15 averaging), the unaveraged von Mises peak over the
/// thread's Gauss points, and the first element error seen (if any).
struct Fold {
    stress: Vec<Voigt6>,
    strain: Vec<Voigt6>,
    counts: Vec<u32>,
    max_vm: (f64, ElemIdx),
    err: Option<StructuralError>,
}

impl Fold {
    fn new(n_nodes: usize) -> Self {
        Self {
            stress: vec![[0.0; 6]; n_nodes],
            strain: vec![[0.0; 6]; n_nodes],
            counts: vec![0; n_nodes],
            max_vm: (f64::NEG_INFINITY, 0),
            err: None,
        }
    }
}

/// Recovers averaged nodal stresses and strains from the displacement field
/// (contracts §10; recipe in the [module docs](self)).
///
/// # Arguments
///
/// * `input` — mesh + resolved materials (contracts §4.4).
/// * `table` — per-material `D` matrices in global axes (§10
///   [`ElasticityTable`]); indexed through the per-tet material table.
/// * `displacement` — nodal displacements [m], one `[u, v, w]` per mesh node.
///
/// # Errors
///
/// [`StructuralError::Invalid`] when `displacement.len() !=
/// mesh.n_nodes()` or when the elasticity table does not cover an element's
/// material index; [`StructuralError::Fem`] (`NegativeJacobian`, element
/// index attached) for degenerate/inverted elements.
pub fn recover_stress_strain(
    input: &FemInput,
    table: &ElasticityTable,
    displacement: &[Vec3],
) -> Result<NodalStressStrain, StructuralError> {
    let mesh = input.mesh;
    let n_nodes = mesh.n_nodes();
    if displacement.len() != n_nodes {
        return Err(StructuralError::Invalid(format!(
            "displacement has {} entries, expected {} (one [u, v, w] per mesh node)",
            displacement.len(),
            n_nodes
        )));
    }

    // Per-rayon-fold accumulator — see the module-level `Fold`.

    let fold = (0..mesh.n_tets())
        .into_par_iter()
        .fold(
            || Fold::new(n_nodes),
            |mut fold, e| {
                if fold.err.is_none() {
                    fold.err = recover_element(input, table, displacement, e, &mut fold).err();
                }
                fold
            },
        )
        .reduce(
            || Fold::new(n_nodes),
            |mut a, b| {
                for (((stress, stress_b), strain), strain_b) in a
                    .stress
                    .iter_mut()
                    .zip(&b.stress)
                    .zip(a.strain.iter_mut())
                    .zip(&b.strain)
                {
                    for (s, &v) in stress.iter_mut().zip(stress_b) {
                        *s += v;
                    }
                    for (s, &v) in strain.iter_mut().zip(strain_b) {
                        *s += v;
                    }
                }
                for (count, count_b) in a.counts.iter_mut().zip(&b.counts) {
                    *count += count_b;
                }
                a.max_vm = max_von_mises_pair(a.max_vm, b.max_vm);
                if a.err.is_none() {
                    a.err = b.err;
                }
                a
            },
        );

    if let Some(err) = fold.err {
        return Err(err);
    }

    // Unweighted mean over the elements sharing each node (decision D15);
    // nodes of no tetrahedron get zeros.
    let stress = averaged(fold.stress, &fold.counts);
    let strain = averaged(fold.strain, &fold.counts);
    // A mesh without tets has no Gauss points: report a zero peak rather
    // than the −∞ accumulator seed.
    let max_vm = if fold.max_vm.0 == f64::NEG_INFINITY {
        (0.0, 0)
    } else {
        fold.max_vm
    };

    Ok(NodalStressStrain {
        stress,
        strain,
        max_von_mises_gauss: max_vm,
    })
}

/// Divides each nodal sum by its element count (zero count keeps zeros).
fn averaged(sums: Vec<Voigt6>, counts: &[u32]) -> Vec<Voigt6> {
    sums.into_iter()
        .zip(counts)
        .map(|(sum, &count)| match count {
            0 => [0.0; 6],
            _ => sum.map(|v| v / f64::from(count)),
        })
        .collect()
}

/// Element-level stress/strain recovery: Gauss-point `ε = B·u_e`, `σ = D·ε`,
/// Gauss→corner extrapolation, mid-edge averaging, accumulation into `fold`,
/// and the element's von Mises peak over its Gauss points.
fn recover_element(
    input: &FemInput,
    table: &ElasticityTable,
    displacement: &[Vec3],
    e: usize,
    fold: &mut Fold,
) -> Result<(), StructuralError> {
    let mesh = input.mesh;
    let conn = &mesh.tets[e];

    let material_index = *input.materials.tet_material.get(e).ok_or_else(|| {
        StructuralError::Invalid(format!(
            "tetrahedron {e} has no resolved material (the materials table \
             covers {} tets, mesh has {})",
            input.materials.tet_material.len(),
            mesh.n_tets()
        ))
    })? as usize;
    let d = table.d.get(material_index).ok_or_else(|| {
        StructuralError::Invalid(format!(
            "tetrahedron {e} references material index {material_index}, but \
             the elasticity table has {} matrices",
            table.d.len()
        ))
    })?;

    let coords = gather(&mesh.nodes, conn);

    // Element displacement vector, node-major (B's dof order):
    // u_e = [u0x, u0y, u0z, u1x, …].
    let mut u_e = [0.0f64; 30];
    for (i, &node) in conn.iter().enumerate() {
        u_e[3 * i..3 * i + 3].copy_from_slice(&displacement[node as usize]);
    }

    // ε = B·u_e and σ = D·ε at the four tet4 Gauss points (engineering
    // shear); the unaveraged von Mises peak is tracked over all of them.
    let rule = tet4();
    let mut stress_gp = [[0.0f64; 6]; 4];
    let mut strain_gp = [[0.0f64; 6]; 4];
    let mut elem_max_vm = f64::NEG_INFINITY;
    for (g, xi) in rule.points.iter().enumerate() {
        let point = tet10_point(&coords, *xi).map_err(|err| err.at_elem(e as u32))?;
        let strain = b_matrix(&point.dndx) * SVector::<f64, 30>::from(u_e);
        let stress = d * strain;
        let strain: Voigt6 = *strain.as_ref();
        let stress: Voigt6 = *stress.as_ref();
        strain_gp[g] = strain;
        stress_gp[g] = stress;

        let vm = von_mises(&stress);
        if vm.is_nan() || vm > elem_max_vm {
            elem_max_vm = vm;
        }
    }

    // Gauss → corners (shared D15 matrix), then mid-edge nodes take the
    // average of their edge-end corners (contracts §2.1 edge table).
    let stress_corner = gauss_to_nodes(&stress_gp);
    let strain_corner = gauss_to_nodes(&strain_gp);
    let mut stress_node = [[0.0f64; 6]; 10];
    let mut strain_node = [[0.0f64; 6]; 10];
    stress_node[..4].copy_from_slice(&stress_corner);
    strain_node[..4].copy_from_slice(&strain_corner);
    for (slot, edge) in TET10_EDGES.iter().enumerate() {
        let [a, b, _mid] = *edge;
        for c in 0..6 {
            stress_node[slot + 4][c] = 0.5 * (stress_corner[a][c] + stress_corner[b][c]);
            strain_node[slot + 4][c] = 0.5 * (strain_corner[a][c] + strain_corner[b][c]);
        }
    }

    // Unweighted accumulation into the nodal sums (decision D15).
    for (i, &node) in conn.iter().enumerate() {
        let n = node as usize;
        fold.counts[n] += 1;
        for (s, &v) in fold.stress[n].iter_mut().zip(&stress_node[i]) {
            *s += v;
        }
        for (s, &v) in fold.strain[n].iter_mut().zip(&strain_node[i]) {
            *s += v;
        }
    }

    fold.max_vm = max_von_mises_pair(fold.max_vm, (elem_max_vm, e as u32));
    Ok(())
}

/// Deterministic max of two `(von Mises, element)` pairs: the larger value
/// wins, `NaN` wins over any finite value (invalid data must never be
/// reported as a finite peak), and exact ties break to the smaller element
/// index.
fn max_von_mises_pair(a: (f64, ElemIdx), b: (f64, ElemIdx)) -> (f64, ElemIdx) {
    if b.0.is_nan() && !a.0.is_nan() {
        return b;
    }
    if a.0.is_nan() {
        return a;
    }
    if b.0 > a.0 {
        return b;
    }
    if b.0 < a.0 {
        return a;
    }
    if b.1 < a.1 { b } else { a }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::resolve_materials;
    use fema_core::fem_input::FemInput;
    use fema_core::groups::resolve_groups;
    use fema_core::material::MaterialLibrary;
    use fema_core::mesh::Mesh;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
    use fema_testkit::cases::{isotropic_material, structural_case};

    use super::*;

    /// A thin box [0, L] × [0, 0.1] × [0, 0.1] with 2 cells along x:
    /// 45 nodes / 12 tets — enough to exercise mid-edge nodes, element
    /// sharing and the nodal average.
    fn box_input(l: f64) -> (FemInput<'static>, ElasticityTable) {
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [l, 0.1, 0.1],
            divisions: [2, 1, 1],
        })));
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &BTreeMap::new()).expect("empty group map resolves"),
        ));
        let case = Box::leak(Box::new(structural_case(
            "stress_recovery",
            BTreeMap::new(),
            vec![isotropic_material(
                "steel",
                Vec::new(),
                210.0e9,
                0.3,
                7850.0,
            )],
            Vec::new(),
            Vec::new(),
        )));
        let library = MaterialLibrary::empty();
        let materials = Box::leak(Box::new(
            resolve_materials(case, mesh, groups, &library).expect("all tets assigned"),
        ));
        let table = ElasticityTable::new(materials).expect("isotropic table");
        (FemInput::new(case, mesh, groups, materials), table)
    }

    /// Uniaxial patch-test displacement `u = (σ/E·x, −νσ/E·y, −νσ/E·z)`
    /// evaluated at every node.
    fn patch_displacement(input: &FemInput, sigma: f64, e_mod: f64, nu: f64) -> Vec<Vec3> {
        let (ax, ay) = (sigma / e_mod, -nu * sigma / e_mod);
        input
            .mesh
            .nodes
            .iter()
            .map(|&[x, y, z]| [ax * x, ay * y, ay * z])
            .collect()
    }

    /// **Uniaxial patch test** (acceptance criterion): the exact patch-test
    /// displacement on a box mesh must recover the uniaxial state at every
    /// node — `σ = (σ, 0, 0, 0, 0, 0)` and `ε_xx = σ/E` at 1e-8 relative.
    /// The tolerance is the stated acceptance bound; every element sees the
    /// constant strain exactly (linear field, straight elements), so the
    /// margin below 1e-8 comes from f64 round-off alone.
    #[test]
    fn uniaxial_patch_test_recovers_sigma_and_eps_xx() {
        const SIGMA: f64 = 1.0e6; // Pa
        const E_MOD: f64 = 210.0e9; // Pa
        const NU: f64 = 0.3;

        let (input, table) = box_input(0.01);
        let displacement = patch_displacement(&input, SIGMA, E_MOD, NU);
        let result =
            recover_stress_strain(&input, &table, &displacement).expect("patch test recovers");

        let eps_xx = SIGMA / E_MOD;
        for (node, stress) in result.stress.iter().enumerate() {
            assert_relative_eq!(stress[0], SIGMA, max_relative = 1.0e-8);
            for component in [1, 2, 3, 4, 5] {
                assert_relative_eq!(stress[component], 0.0, epsilon = SIGMA * 1.0e-8);
            }
            let strain = &result.strain[node];
            assert_relative_eq!(strain[0], eps_xx, max_relative = 1.0e-8);
            // Poisson contraction εyy = εzz = −νσ/E is part of the state.
            assert_relative_eq!(strain[1], -NU * eps_xx, max_relative = 1.0e-8);
            assert_relative_eq!(strain[2], -NU * eps_xx, max_relative = 1.0e-8);
            for component in [3, 4, 5] {
                assert_relative_eq!(strain[component], 0.0, epsilon = eps_xx * 1.0e-8);
            }
        }

        // The unaveraged Gauss peak of a uniaxial state is σ itself.
        assert_relative_eq!(result.max_von_mises_gauss.0, SIGMA, max_relative = 1.0e-8);
        assert!((result.max_von_mises_gauss.1 as usize) < input.mesh.n_tets());
    }

    /// **Extrapolation unit test** (acceptance criterion): the `tet4` Gauss
    /// values of the linear field `f(ξ,η,ζ) = 1 + 2ξ − η + 3ζ` must
    /// extrapolate to exactly `f` at the four corners. Exactness is the
    /// point of the test; the 1e-14 absolute bound only covers the
    /// f64 round-off of the four-term corner sums.
    #[test]
    fn linear_field_extrapolates_exactly_to_corners() {
        let f = |xi: [f64; 3]| 1.0 + 2.0 * xi[0] - xi[1] + 3.0 * xi[2];
        let rule = tet4();
        let gauss_values: [f64; 4] = rule
            .points
            .iter()
            .map(|&xi| f(xi))
            .collect::<Vec<_>>()
            .try_into()
            .expect("tet4 has 4 points");
        let corners = gauss_to_nodes::<1>(&gauss_values.map(|v| [v]));

        let corner_coords = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        for (corner, &value) in corner_coords.iter().zip(&corners) {
            assert_relative_eq!(value[0], f(*corner), epsilon = 1.0e-14);
        }
    }

    /// A quadratic displacement field `u = (k·x², 0, 0)` on straight
    /// elements has an FE strain `εxx = ∂u/∂x = 2k·x` that is linear in the
    /// geometry: every element's local nodal values (corners directly,
    /// mid-edges as edge averages of a linear field) equal `2k·x_node`
    /// exactly, and the nodal average of coincident values is that value —
    /// so the averaged nodal strain must be `2k·x_node` everywhere, at
    /// 1e-8 relative (the acceptance bound; the margin is f64 round-off
    /// of the extrapolation/averaging arithmetic). `σ = D·ε` for the
    /// uniaxial-strain state: σxx = (λ+2μ)·εxx with lateral stresses
    /// σyy = σzz = λ·εxx clamping εyy = εzz = 0.
    #[test]
    fn quadratic_field_recovers_nodal_strain_gradient() {
        const K: f64 = 0.5e-3; // u = k·x²  ⇒  εxx = 2k·x
        let (input, table) = box_input(0.01);
        let displacement: Vec<Vec3> = input
            .mesh
            .nodes
            .iter()
            .map(|&[x, _, _]| [K * x * x, 0.0, 0.0])
            .collect();

        let result =
            recover_stress_strain(&input, &table, &displacement).expect("quadratic recovery");

        let d = &table.d[0];
        let lambda = d[(0, 1)];
        let mu = d[(3, 3)];
        for (node, strain) in result.strain.iter().enumerate() {
            let x = input.mesh.nodes[node][0];
            assert_relative_eq!(strain[0], 2.0 * K * x, max_relative = 1.0e-8);
            for component in [1, 2, 3, 4, 5] {
                assert_relative_eq!(strain[component], 0.0, epsilon = K * 1.0e-8);
            }
            // σ = D·ε for the uniaxial-**strain** state (εyy = εzz = 0):
            // σxx = (λ + 2μ)·εxx and the lateral stresses σyy = σzz = λ·εxx
            // that clamp the lateral strain; shears zero. At x = 0 nodes
            // every expected component is exactly 0, so the relative bound
            // needs an absolute floor: the strain round-off (~1e-21) is
            // amplified by D (~1.6e11) to ~1e-10 Pa, far below the
            // (λ+2μ)·K·1e-8 floor used here.
            let stress = &result.stress[node];
            assert_relative_eq!(
                stress[0],
                (lambda + 2.0 * mu) * 2.0 * K * x,
                max_relative = 1.0e-8,
                epsilon = (lambda + 2.0 * mu) * K * 1.0e-8
            );
            for component in [1, 2] {
                assert_relative_eq!(
                    stress[component],
                    lambda * 2.0 * K * x,
                    max_relative = 1.0e-8,
                    epsilon = (lambda + 2.0 * mu) * K * 1.0e-8
                );
            }
            for component in [3, 4, 5] {
                assert_relative_eq!(
                    stress[component],
                    0.0,
                    epsilon = (lambda + 2.0 * mu) * K * 1.0e-8
                );
            }
        }
    }

    /// The parallel fold/reduce must agree with a serial reference computed
    /// with the same recipe (per element: B·u_e, D·ε, Gauss→corners,
    /// mid-edge averages, unweighted nodal accumulation). Tolerance 1e-12
    /// relative on O(1e6) stresses: f64 summation reordering over 12
    /// elements round-trips far below that.
    #[test]
    fn parallel_result_matches_serial_reference() {
        let (input, table) = box_input(0.01);
        // A non-uniform field so the element contributions actually differ.
        let displacement: Vec<Vec3> = input
            .mesh
            .nodes
            .iter()
            .map(|&[x, y, z]| [1.0e-4 * x, -0.5e-4 * y + 0.25e-4 * z, 0.75e-4 * z])
            .collect();

        let result = recover_stress_strain(&input, &table, &displacement)
            .expect("parallel recovery succeeds");

        // Serial reference, element by element.
        let mut stress_ref = vec![[0.0f64; 6]; input.mesh.n_nodes()];
        let mut strain_ref = vec![[0.0f64; 6]; input.mesh.n_nodes()];
        let mut counts = vec![0u32; input.mesh.n_nodes()];
        for conn in &input.mesh.tets {
            let coords = gather(&input.mesh.nodes, conn);
            let mut u_e = [0.0f64; 30];
            for (i, &node) in conn.iter().enumerate() {
                u_e[3 * i..3 * i + 3].copy_from_slice(&displacement[node as usize]);
            }
            let mut stress_gp = [[0.0f64; 6]; 4];
            let mut strain_gp = [[0.0f64; 6]; 4];
            for (g, xi) in tet4().points.iter().enumerate() {
                let point = tet10_point(&coords, *xi).expect("box element is valid");
                let strain = b_matrix(&point.dndx) * SVector::<f64, 30>::from(u_e);
                let stress = table.d[0] * strain;
                strain_gp[g] = *strain.as_ref();
                stress_gp[g] = *stress.as_ref();
            }
            let stress_corner = gauss_to_nodes(&stress_gp);
            let strain_corner = gauss_to_nodes(&strain_gp);
            let mut stress_node = [[0.0f64; 6]; 10];
            let mut strain_node = [[0.0f64; 6]; 10];
            stress_node[..4].copy_from_slice(&stress_corner);
            strain_node[..4].copy_from_slice(&strain_corner);
            for (slot, edge) in TET10_EDGES.iter().enumerate() {
                let [a, b, _] = *edge;
                for c in 0..6 {
                    stress_node[slot + 4][c] = 0.5 * (stress_corner[a][c] + stress_corner[b][c]);
                    strain_node[slot + 4][c] = 0.5 * (strain_corner[a][c] + strain_corner[b][c]);
                }
            }
            for (i, &node) in conn.iter().enumerate() {
                let n = node as usize;
                counts[n] += 1;
                for c in 0..6 {
                    stress_ref[n][c] += stress_node[i][c];
                    strain_ref[n][c] += strain_node[i][c];
                }
            }
        }

        for n in 0..input.mesh.n_nodes() {
            for c in 0..6 {
                assert_relative_eq!(
                    result.stress[n][c],
                    stress_ref[n][c] / f64::from(counts[n]),
                    max_relative = 1.0e-12
                );
                assert_relative_eq!(
                    result.strain[n][c],
                    strain_ref[n][c] / f64::from(counts[n]),
                    max_relative = 1.0e-12
                );
            }
        }
    }

    /// A displacement vector shorter than the node count is rejected with
    /// the documented message naming both lengths.
    #[test]
    fn wrong_displacement_length_is_rejected() {
        let (input, table) = box_input(0.01);
        let err =
            recover_stress_strain(&input, &table, &[[0.0; 3]; 3]).expect_err("length mismatch");
        match err {
            StructuralError::Invalid(message) => {
                assert!(
                    message.contains(&format!("expected {}", input.mesh.n_nodes()))
                        && message.contains("3 entries"),
                    "message must name both lengths: {message}"
                );
            }
            other => panic!("expected Invalid, got {other:?}"),
        }
    }

    /// An elasticity table that does not cover the elements' material
    /// indices (e.g. built for a different mesh) is rejected, naming the
    /// offending element.
    #[test]
    fn missing_elasticity_matrices_are_rejected() {
        let (input, _) = box_input(0.01);
        let empty_table = ElasticityTable { d: Vec::new() };
        let displacement = vec![[0.0; 3]; input.mesh.n_nodes()];
        let err = recover_stress_strain(&input, &empty_table, &displacement)
            .expect_err("no elasticity matrices");
        match err {
            StructuralError::Invalid(message) => {
                assert!(
                    message.contains("tetrahedron 0") && message.contains("material index 0"),
                    "message must name the element: {message}"
                );
            }
            other => panic!("expected Invalid, got {other:?}"),
        }
    }

    /// An inverted element is rejected through the shared `tet10_point`
    /// Jacobian check, with the element index attached. The one-tet mesh
    /// swaps corners 1 and 2 of a positive tet (with mid-edge nodes at the
    /// swapped corners' averages), so every quadrature point sees det J < 0.
    #[test]
    fn inverted_element_reports_negative_jacobian() {
        let (input, table) = box_input(0.01);

        let corners = [
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 0.0, 3.0],
        ];
        let mid_edges = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
        let mut coords = [[0.0; 3]; 10];
        coords[..4].copy_from_slice(&corners);
        for (edge, &[a, b]) in mid_edges.iter().enumerate() {
            for component in 0..3 {
                coords[edge + 4][component] = 0.5 * (corners[a][component] + corners[b][component]);
            }
        }

        let mesh = Mesh {
            nodes: coords.to_vec(),
            tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            tet_volume: vec![1],
            ..Mesh::default()
        };
        let inverted = Box::leak(Box::new(mesh));
        let inverted_input = FemInput::new(input.case, inverted, input.groups, input.materials);

        let displacement = vec![[0.0; 3]; inverted.n_nodes()];
        let err = recover_stress_strain(&inverted_input, &table, &displacement)
            .expect_err("inverted element");
        assert!(
            matches!(
                err,
                StructuralError::Fem(fema_fem::error::FemError::NegativeJacobian {
                    elem: Some(0),
                    ..
                })
            ),
            "expected NegativeJacobian on element 0, got {err:?}"
        );
    }

    /// A mesh without tetrahedra recovers zeros everywhere and reports a
    /// zero (not −∞) Gauss peak.
    #[test]
    fn empty_mesh_gives_zeros_and_zero_peak() {
        let (input, _) = box_input(0.01);
        let empty_mesh = Box::leak(Box::new(Mesh::default()));
        let empty_input = FemInput::new(input.case, empty_mesh, input.groups, input.materials);
        let table = ElasticityTable { d: Vec::new() };

        let result = recover_stress_strain(&empty_input, &table, &[]).expect("empty mesh");
        assert!(result.stress.is_empty() && result.strain.is_empty());
        assert_eq!(result.max_von_mises_gauss, (0.0, 0));
    }
}
