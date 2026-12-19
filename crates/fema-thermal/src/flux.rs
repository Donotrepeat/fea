//! Heat flux recovery — task M3-08 (contracts §11).
//!
//! [`recover_heat_flux`] turns the solved nodal temperatures into nodal
//! heat-flux vectors `q = −k·∇T` [W/m²], following the same recipe as the
//! structural stress recovery (task M1-16, README decision D15):
//!
//! 1. per element and per `tet4` Gauss point, evaluate `q_gp = −k·∇T`, where
//!    `∇T` comes from the [`tet10_point`] shape-function gradients and `k`
//!    from the [`ThermalModel::k_tensors`] table (already in GLOBAL axes,
//!    task M3-01's [`conductivity_tensor`](crate::conductivity_tensor));
//! 2. extrapolate the four Gauss-point values to the four corners with the
//!    exact 4×4 matrix of [`gauss_to_nodes`];
//! 3. mid-edge nodes take the average of their edge-end corners
//!    ([`TET10_EDGES`] ordering, contracts §2.1);
//! 4. nodal average weighted by element volume: `q_node = Σ_e V_e·q_e /
//!    Σ_e V_e` over the elements containing the node.
//!
//! On a straight-sided element the Tet10 temperature field is quadratic, so
//! `∇T` is *linear* in natural coordinates; the four non-coplanar Gauss
//! points determine that linear function uniquely, which makes the
//! extrapolation exact for linear fields. A 1D slab with `T(x)` linear
//! therefore recovers the analytic `q = −k·ΔT/L` at every node, constant
//! through the thickness — the classic recovery quality check (see the
//! tests below; the solver-integration checks belong to M3-06/M3-13).
//!
//! Nodes that belong to no tetrahedron (weight zero) get `q = 0`.
//!
//! Recovery is *not* exact at Neumann (flux/convection/radiation) boundaries:
//! the interpolated FE temperature field satisfies the flux BC only in the
//! integrated sense, so recovered `q·n` there wiggles around the imposed
//! value instead of matching it pointwise. That behaviour is measured by the
//! M3-06/M3-13 slab convection tests, not here.

use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::topology::TET10_EDGES;
use fema_fem::quadrature::tet4;
use fema_fem::{gather, gauss_to_nodes, tet10_point, tet10_volume};

use crate::error::ThermalError;
use crate::model::ThermalModel;

/// Recovers the nodal heat-flux vectors `q = −k·∇T` (contracts §11).
///
/// Per element, per `tet4` Gauss point: `q_gp = −k·∇T` with the gradient of
/// the temperature field from [`tet10_point`] and the element's conductivity
/// tensor (global axes) from [`ThermalModel::k_tensors`], indexed through the
/// per-tet material table. The Gauss-point values are extrapolated to the
/// corners (decision D15 recipe — see the [module docs](self)), mid-edge
/// nodes take the average of their edge-end corners, and nodal values are
/// averaged weighted by element volume.
///
/// # Arguments
///
/// * `input` — mesh + resolved materials (contracts §4.4).
/// * `model` — the thermal model carrying the per-material `k_tensors`.
/// * `t` — nodal temperatures [K], one entry per mesh node.
///
/// # Returns
///
/// One flux vector per mesh node, `q [W/m²]`. Nodes covered by no
/// tetrahedron get `q = [0, 0, 0]`.
///
/// # Errors
///
/// [`ThermalError::LengthMismatch`] when `t.len() != mesh.n_nodes()`;
/// [`ThermalError::MaterialTableIndex`] when the material table does not
/// cover element `e`; [`ThermalError::KTensorIndex`] when an element's
/// material index is outside `k_tensors`; [`ThermalError::Fem`]
/// (`NegativeJacobian`, element index attached) for degenerate/inverted
/// elements.
pub fn recover_heat_flux(
    input: &FemInput,
    model: &ThermalModel,
    t: &[f64],
) -> Result<Vec<Vec3>, ThermalError> {
    let mesh = input.mesh;
    if t.len() != mesh.n_nodes() {
        return Err(ThermalError::LengthMismatch {
            field: "temperature",
            expected: mesh.n_nodes(),
            got: t.len(),
        });
    }

    // Volume-weighted nodal accumulation: Σ_e V_e·q_e and Σ_e V_e.
    let n_nodes = mesh.n_nodes();
    let mut q_sum = vec![[0.0f64; 3]; n_nodes];
    let mut weight_sum = vec![0.0f64; n_nodes];

    for (e, conn) in mesh.tets.iter().enumerate() {
        // Guarded lookup: a material table built for a different (shorter)
        // mesh must produce a descriptive error, not an index-out-of-bounds
        // panic (same pattern as fema-structural's recovery/loads).
        let material = *input.materials.tet_material.get(e).ok_or({
            ThermalError::MaterialTableIndex {
                elem: e as u32,
                n_materials: input.materials.tet_material.len(),
            }
        })?;
        let tensor_index = material as usize;
        if tensor_index >= model.k_tensors.len() {
            return Err(ThermalError::KTensorIndex {
                elem: e as u32,
                material,
                n_tensors: model.k_tensors.len(),
            });
        }
        let k = &model.k_tensors[tensor_index];

        let coords = gather(&mesh.nodes, conn);

        // q_gp = −k·∇T at the four tet4 Gauss points.
        let rule = tet4();
        let mut q_gp = [[0.0f64; 3]; 4];
        for (g, xi) in rule.points.iter().enumerate() {
            let point = tet10_point(&coords, *xi).map_err(|err| err.at_elem(e as u32))?;

            // ∇T = Σ_i T_i ∇N_i, evaluated relative to the element's first
            // nodal temperature `t_ref`: ∇T = Σ_i (T_i − t_ref)·∇N_i +
            // t_ref·Σ_i ∇N_i, and the partition of unity makes Σ_i ∇N_i = 0
            // analytically. Dropping the last term loses only its round-off
            // (t_ref · ε·|∇N| — the same order the raw sum carries anyway)
            // but makes a uniform temperature field recover EXACTLY zero
            // flux: every difference is exactly 0, where the raw sum leaves
            // a ~k·T·|∇N|·ε residual (~1e-8 W/m² for k = 167 W/(m·K),
            // T = 300 K, 5 mm elements).
            let t_ref = t[conn[0] as usize];
            let mut grad_t = [0.0f64; 3];
            for (i, &node) in conn.iter().enumerate() {
                let dt = t[node as usize] - t_ref;
                for (a, &d_n_d_a) in point.dndx[i].iter().enumerate() {
                    grad_t[a] += d_n_d_a * dt;
                }
            }

            // q[a] = −Σ_b k[a][b]·∇T[b].
            for (a, k_row) in k.iter().enumerate() {
                q_gp[g][a] = -(0..3).map(|b| k_row[b] * grad_t[b]).sum::<f64>();
            }
        }

        // Gauss → corners through the shared D15 extrapolation matrix
        // (`fema_fem::gauss_to_nodes`, decision D15 recipe — see the
        // [module docs](self) and `fema_fem::extrapolate`).
        let q_corner = gauss_to_nodes(&q_gp);

        // Mid-edge nodes: average of their edge-end corners (contracts §2.1).
        let mut q_node = [[0.0f64; 3]; 10];
        q_node[..4].copy_from_slice(&q_corner);
        for (slot, edge) in TET10_EDGES.iter().enumerate() {
            let [a, b, _mid] = *edge;
            for component in 0..3 {
                q_node[slot + 4][component] =
                    0.5 * (q_corner[a][component] + q_corner[b][component]);
            }
        }

        // Element weight: the (tet14-ruled) element volume.
        let volume = tet10_volume(&coords).map_err(|err| err.at_elem(e as u32))?;

        for (i, &node) in conn.iter().enumerate() {
            let n = node as usize;
            weight_sum[n] += volume;
            for component in 0..3 {
                q_sum[n][component] += volume * q_node[i][component];
            }
        }
    }

    Ok((0..n_nodes)
        .map(|n| match weight_sum[n] {
            0.0 => [0.0; 3],
            w => std::array::from_fn(|c| q_sum[n][c] / w),
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::{ElementMaterials, resolve_materials};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::resolve_groups;
    use fema_core::material::{Conductivity, MaterialLibrary};
    use fema_core::mesh::Mesh;
    use fema_fem::dofmap::DofMapBuilder;
    use fema_fem::pattern::SparsityPattern;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
    use fema_testkit::cases::{conductor_material, thermal_steady_case};

    use super::*;
    use crate::conductivity::conductivity_tensor;

    /// A thin slab [0, L] × [0, 0.1] × [0, 0.1] with `divisions` cells along
    /// x: a `2×1×1` grid gives 45 nodes / 12 tets, enough to exercise
    /// element-to-element nodal averaging and mid-edge nodes.
    fn slab_mesh(thickness: f64) -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [thickness, 0.1, 0.1],
            divisions: [2, 1, 1],
        })
    }

    /// Bundles a mesh with a one-material thermal case into a [`FemInput`]
    /// and builds a [`ThermalModel`] whose `k_tensors` come from the real
    /// M3-01 [`conductivity_tensor`] path (per material, indexed through the
    /// per-tet material table). The dofmap/pattern are unused by recovery
    /// and left trivially sized, as in the bcs.rs tests.
    fn input_with(mesh: Mesh, conductivity: Conductivity) -> (FemInput<'static>, ThermalModel) {
        let mesh = Box::leak(Box::new(mesh));
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &BTreeMap::new()).expect("empty group map resolves"),
        ));
        let mut assignment = conductor_material("alu", Vec::new(), 1.0, 896.0, 2700.0);
        assignment.properties.conductivity = Some(conductivity);
        let case = Box::leak(Box::new(thermal_steady_case(
            "thermal_flux",
            BTreeMap::new(),
            vec![assignment],
            Vec::new(),
            Vec::new(),
        )));
        let library = MaterialLibrary::empty();
        let materials = Box::leak(Box::new(
            resolve_materials(case, mesh, groups, &library).expect("all tets assigned"),
        ));

        let k_tensors = materials
            .materials
            .iter()
            .map(conductivity_tensor)
            .collect::<Result<Vec<_>, _>>()
            .expect("material has conductivity");
        let model = ThermalModel {
            dofmap: DofMapBuilder::new(mesh.n_nodes())
                .build()
                .expect("all dofs free"),
            pattern: SparsityPattern {
                n: 0,
                col_ptr: vec![0],
                row_idx: Vec::new(),
            },
            k_tensors,
        };
        (FemInput::new(case, mesh, groups, materials), model)
    }

    /// The analytic 1D slab field `T(x) = T₀ + (T₁ − T₀)·x/L`, evaluated at
    /// every node (the box mesher puts mid-edge nodes at exact coordinates,
    /// so the linear evaluation is consistent with the geometry).
    fn linear_slab_temperature(mesh: &Mesh, t0: f64, t1: f64, thickness: f64) -> Vec<f64> {
        mesh.nodes
            .iter()
            .map(|[x, _, _]| t0 + (t1 - t0) * x / thickness)
            .collect()
    }

    /// Slab steady case (M3-06 fixture analogue): with `T` linear through
    /// the thickness, the recovered flux must equal the analytic
    /// `q = −k·ΔT/L` in ±x at *every* node — corners, mid-edge nodes and the
    /// volume-weighted nodal average alike — and be constant through the
    /// thickness (the classic recovery quality check). Recovery is exact
    /// here: on straight elements ∇T is linear, the Gauss→corner
    /// extrapolation reproduces linear fields exactly, and all element
    /// values coincide, so the tolerance only covers f64 round-off
    /// (~1e-10 absolute on values of order 1.7e6, i.e. relative ~1e-16,
    /// bounded generously at 1e-9 relative / 1e-6 absolute).
    #[test]
    fn linear_slab_recovers_analytic_flux_exactly() {
        const K: f64 = 167.0; // W/(m·K)
        const T0: f64 = 300.0; // K at x = 0
        const T1: f64 = 400.0; // K at x = L
        const THICKNESS: f64 = 0.01; // m
        let (input, model) = input_with(slab_mesh(THICKNESS), Conductivity::Isotropic(K));
        let t = linear_slab_temperature(input.mesh, T0, T1, THICKNESS);

        let q = recover_heat_flux(&input, &model, &t).expect("linear field recovers");

        let expected = -K * (T1 - T0) / THICKNESS; // W/m², q_x (heat flows −x)
        for (node, q_node) in q.iter().enumerate() {
            assert_relative_eq!(q_node[0], expected, max_relative = 1.0e-9, epsilon = 1.0e-6);
            for component in [1, 2] {
                assert_relative_eq!(q_node[component], 0.0, epsilon = 1.0e-6);
                assert!(
                    q_node[component].abs() <= 1.0e-6,
                    "node {node} component {component} = {}",
                    q_node[component]
                );
            }
        }
    }

    /// Sign check of the same slab with the gradient reversed: `T₁ < T₀`
    /// must flip the flux to +x with the same magnitude.
    #[test]
    fn reversed_gradient_flips_the_flux_direction() {
        const K: f64 = 167.0;
        const T0: f64 = 400.0;
        const T1: f64 = 300.0;
        const THICKNESS: f64 = 0.02;
        let (input, model) = input_with(slab_mesh(THICKNESS), Conductivity::Isotropic(K));
        let t = linear_slab_temperature(input.mesh, T0, T1, THICKNESS);

        let q = recover_heat_flux(&input, &model, &t).expect("linear field recovers");

        let expected = -K * (T1 - T0) / THICKNESS; // positive now
        for q_node in &q {
            assert_relative_eq!(q_node[0], expected, max_relative = 1.0e-9, epsilon = 1.0e-6);
        }
    }

    /// Orthotropic conductivity (material axes = global axes, M3-01 tensor
    /// path): with `k = diag(10, 1, 1)` and a gradient along x, only `k₁`
    /// may enter the recovered flux.
    #[test]
    fn orthotropic_tensor_enters_the_recovery() {
        const K1: f64 = 10.0;
        const T0: f64 = 300.0;
        const T1: f64 = 400.0;
        const THICKNESS: f64 = 0.01;
        let (input, model) = input_with(
            slab_mesh(THICKNESS),
            Conductivity::Orthotropic([K1, 1.0, 1.0]),
        );
        let t = linear_slab_temperature(input.mesh, T0, T1, THICKNESS);

        let q = recover_heat_flux(&input, &model, &t).expect("linear field recovers");

        let expected = -K1 * (T1 - T0) / THICKNESS;
        for q_node in &q {
            assert_relative_eq!(q_node[0], expected, max_relative = 1.0e-9, epsilon = 1.0e-6);
            assert_relative_eq!(q_node[1], 0.0, epsilon = 1.0e-6);
            assert_relative_eq!(q_node[2], 0.0, epsilon = 1.0e-6);
        }
    }

    /// Uniform temperature field: `∇T = 0`, so `q = 0` exactly at every
    /// node — bit-exact, because the gradient is evaluated relative to a
    /// reference nodal temperature (see `recover_heat_flux`), making every
    /// difference exactly 0. The 1e-12 acceptance bound is therefore met
    /// with infinite margin at the realistic fixture scale
    /// (k = 167 W/(m·K), T = 300 K).
    #[test]
    fn uniform_temperature_gives_zero_flux() {
        let (input, model) = input_with(slab_mesh(0.01), Conductivity::Isotropic(167.0));
        let t = vec![300.0; input.mesh.n_nodes()];

        let q = recover_heat_flux(&input, &model, &t).expect("uniform field recovers");

        for (node, q_node) in q.iter().enumerate() {
            for (component, &value) in q_node.iter().enumerate() {
                assert!(
                    value.abs() < 1.0e-12,
                    "node {node} component {component} = {value}",
                );
            }
        }
    }

    // The affine-exactness of the Gauss→corner extrapolation matrix is
    // tested against the shared helper itself in `fema_fem::extrapolate`
    // (moved there together with the matrix); the linear-slab recovery
    // tests above exercise the same property end-to-end through
    // `recover_heat_flux`.

    /// A temperature array shorter than the node count is rejected with the
    /// documented variant shape: `LengthMismatch { field: "temperature" }`
    /// naming both lengths.
    #[test]
    fn wrong_temperature_length_is_rejected() {
        let (input, model) = input_with(slab_mesh(0.01), Conductivity::Isotropic(167.0));

        let err = recover_heat_flux(&input, &model, &[300.0; 3]).expect_err("length mismatch");
        match &err {
            ThermalError::LengthMismatch {
                field,
                expected,
                got,
            } => {
                assert_eq!(*field, "temperature");
                assert_eq!(*expected, input.mesh.n_nodes());
                assert_eq!(*got, 3);
            }
            other => panic!("expected LengthMismatch, got {other:?}"),
        }
        assert_eq!(
            err.to_string(),
            format!(
                "temperature has 3 entries, expected {}",
                input.mesh.n_nodes()
            )
        );
    }

    /// A model whose `k_tensors` table does not cover the elements' material
    /// indices (e.g. built for a different mesh) is rejected, naming the
    /// first offending element.
    #[test]
    fn missing_k_tensors_are_rejected() {
        let (input, _) = input_with(slab_mesh(0.01), Conductivity::Isotropic(167.0));
        let t = vec![300.0; input.mesh.n_nodes()];
        let empty_model = ThermalModel {
            dofmap: DofMapBuilder::new(input.mesh.n_nodes())
                .build()
                .expect("all dofs free"),
            pattern: SparsityPattern {
                n: 0,
                col_ptr: vec![0],
                row_idx: Vec::new(),
            },
            k_tensors: Vec::new(),
        };

        let err = recover_heat_flux(&input, &empty_model, &t).expect_err("no conductivity tensors");
        match err {
            ThermalError::KTensorIndex {
                elem,
                material,
                n_tensors,
            } => {
                assert_eq!(elem, 0);
                assert_eq!(material, 0);
                assert_eq!(n_tensors, 0);
            }
            other => panic!("expected KTensorIndex, got {other:?}"),
        }
    }

    /// A `FemInput` whose material table does not cover the mesh (empty
    /// `tet_material`, e.g. the table was resolved against a different
    /// mesh) is rejected with a descriptive error naming the element and
    /// the table length — no index-out-of-bounds panic.
    #[test]
    fn material_table_shorter_than_the_mesh_is_rejected() {
        let (input, model) = input_with(slab_mesh(0.01), Conductivity::Isotropic(167.0));
        let t = vec![300.0; input.mesh.n_nodes()];
        let empty_materials = Box::leak(Box::new(ElementMaterials::new(
            input.materials.materials.clone(),
            Vec::new(),
        )));
        let uncovered = Box::leak(Box::new(FemInput::new(
            input.case,
            input.mesh,
            input.groups,
            empty_materials,
        )));

        let err = recover_heat_flux(uncovered, &model, &t).expect_err("no material table entries");
        match err {
            ThermalError::MaterialTableIndex { elem, n_materials } => {
                assert_eq!(elem, 0);
                assert_eq!(n_materials, 0);
            }
            other => panic!("expected MaterialTableIndex, got {other:?}"),
        }
        assert_eq!(
            err.to_string(),
            "the material table covers only 0 tet(s), so it does not cover element 0"
        );
    }

    /// An inverted element is rejected through the shared `tet10_point`
    /// Jacobian check, with the element index attached. The mesh is the
    /// M3-01 flipped-tet fixture (corners 1 and 2 swapped, mid-edge nodes at
    /// the swapped corners' averages): every quadrature point sees det J < 0.
    /// The one-tet mesh reuses the leaked case/groups/materials of the slab
    /// input; its single tet points at material 0, which `k_tensors` covers.
    #[test]
    fn inverted_element_reports_negative_jacobian() {
        let (input, model) = input_with(slab_mesh(0.01), Conductivity::Isotropic(167.0));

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

        let t = vec![300.0; inverted.n_nodes()];
        let err = recover_heat_flux(&inverted_input, &model, &t).expect_err("inverted element");
        assert!(
            matches!(
                err,
                ThermalError::Fem(fema_fem::error::FemError::NegativeJacobian {
                    elem: Some(0),
                    ..
                })
            ),
            "expected NegativeJacobian on element 0, got {err:?}"
        );
    }
}
