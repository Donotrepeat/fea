//! Thermal Dirichlet BCs and source/flux load vectors — task M3-03
//! (contracts §11).
//!
//! # Dirichlet (fixed temperature)
//!
//! `[[bc]] type = "temperature"` (contracts §5) prescribes the temperature of
//! every node of the BC's group through [`DofMapBuilder::prescribe`] at
//! `build_thermal_model` time ([`prescribe_fixed_temperature`]). Thermal DOF
//! numbering is `dof = node` (contracts §9.3): one DOF per node, no virtual
//! DOFs. Two BCs prescribing the *same* value at a node are fine (the builder
//! accepts consistent re-prescriptions); two BCs prescribing *different*
//! values fail with [`ThermalError::ConflictingBc`], naming both case
//! entries. Non-thermal BCs (structural, CFD) are ignored — case validation
//! has already rejected those that do not fit the analysis.
//!
//! # Loads and flux BCs (right-hand side only)
//!
//! [`thermal_loads`] builds the consistent nodal load vector of the pure
//! source terms; convection/radiation faces are *matrix* contributions
//! (tasks M3-04/M3-05) and are not part of this vector.
//!
//! * **`heat_flux`** — a `[[bc]]` entry in the case schema (contracts §5),
//!   integrated as a surface load `f_i = ∫ N_i q dA` over the group's Tri6
//!   faces with the degree-4 `tri6` rule. The scalar surface-load helper does
//!   not use the face normal, so the *sign of `q` carries the direction*:
//!   `flux > 0` means heat flowing INTO the body (contracts §11), which
//!   raises temperatures, so it enters the right-hand side **positively**
//!   (`flux < 0` is an outward flux, cooling the body).
//! * **`surface_heat`** — total power `P` [W] spread uniformly over the
//!   group: `q = P/A` with `A` the group's Tri6 area (same `tri6` rule), so
//!   `Σ f_i = P` up to round-off. A group with zero area cannot carry a total
//!   power and is an error naming the group. `P > 0` is into the body.
//! * **`volume_heat`** — volumetric source `q_v` [W/m³] on a volume group:
//!   `f_i = ∫ N_i q_v dV`, so `Σ f_i = q_v · V_group`. The shared volume-load
//!   helper integrates with the degree-5 `tet14` rule (the capacity rule,
//!   README decision D3) rather than the `tet4` rule named in the task text;
//!   on the affine elements a gmsh/Tet10 model is built from, both rules
//!   integrate the polynomial integrand exactly, and on curved elements
//!   `tet14` is the strictly more accurate choice consistent with
//!   [`crate::element_capacity`].
//!
//! # The natural boundary condition is insulated
//!
//! A face with **no** BC needs no contribution anywhere: the weak form of
//! the steady heat equation has no boundary term for an unclassified
//! surface, which is exactly `q_out = 0` — an insulated (zero-flux) face is
//! the *default*, not something to prescribe.
//!
//! # Vector length
//!
//! The returned vector is `model.dofmap.n_total()` long, which for the
//! thermal model equals the number of mesh nodes (one DOF per node, no
//! virtual DOFs); contributions are accumulated at `dof = node`. The model
//! must come from a [`DofMapBuilder`] sized to the same mesh as `input`.

use std::collections::BTreeMap;

use fema_core::case::{BcSpec, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::ResolvedGroup;
use fema_fem::dofmap::{DofMapBuilder, PRESCRIBED_VALUE_TOLERANCE};
use fema_fem::integrate::{add_surface_scalar_load, add_volume_scalar_load, face_set_geometry};
use tracing::{debug, info};

use crate::error::ThermalError;
use crate::model::{ThermalModel, thermal_face_owners};

// Maximum relative disagreement between two prescriptions of the same node
// that still count as *consistent*. Single source of truth:
// `fema_fem::dofmap::PRESCRIBED_VALUE_TOLERANCE` (the tolerance
// `DofMapBuilder::prescribe` itself uses, contracts §9.3) — imported, not
// duplicated, so the two checks cannot silently diverge.

/// Prescribes the case's `fixed temperature` BCs onto a [`DofMapBuilder`]
/// (contracts §11, task M3-03).
///
/// For every `[[bc]] type = "temperature"` entry, all nodes of the BC's group
/// (faces, edges, vertices or volumes) are prescribed to the BC's value with
/// the thermal DOF numbering `dof = node`. A builder whose physical DOF count
/// is not `mesh.n_nodes()` fails with a range error on first use.
/// Non-thermal BCs are skipped. Repeating the same value on a node is
/// accepted; conflicting values produce [`ThermalError::ConflictingBc`] with
/// the zero-based indices of the two offending `Case::bcs` entries (the first
/// one wins the node in the error report). Each BC is logged with its node
/// count.
///
/// # Errors
/// [`ThermalError::Group`] when a BC references an unknown group;
/// [`ThermalError::InvalidBc`] when a BC's group resolves to no nodes;
/// [`ThermalError::ConflictingBc`] when two BCs fix the same node to
/// different temperatures; [`ThermalError::Fem`] when the builder rejects a
/// prescription for another reason (e.g. a DOF-range mismatch).
pub fn prescribe_fixed_temperature(
    input: &FemInput,
    b: &mut DofMapBuilder,
) -> Result<(), ThermalError> {
    // Thermal DOF (= node) → (bc index, value) of the first BC that
    // prescribed it. First wins for conflict reporting, mirroring the
    // `SupportMap::owner` semantics of the structural supports.
    let mut first: BTreeMap<usize, (usize, f64)> = BTreeMap::new();

    for (index, bc) in input.case.bcs.iter().enumerate() {
        let BcSpec::Temperature { group, value } = bc else {
            continue;
        };

        let resolved = group_of(input, group, format!("bc[{index}].group"))?;
        if resolved.nodes.is_empty() {
            return Err(ThermalError::InvalidBc {
                group: group.clone(),
                reason: format!(
                    "bc[{index}] (temperature): group '{group}' resolves to no \
                     nodes; add faces, edges, vertices or volumes to the group \
                     definition"
                ),
            });
        }

        let mut count = 0_usize;
        for &node in &resolved.nodes {
            let dof = node as usize;
            if let Some(&(first_index, first_value)) = first.get(&dof) {
                let tolerance = PRESCRIBED_VALUE_TOLERANCE * 1.0_f64.max(value.abs());
                if (first_value - value).abs() > tolerance {
                    return Err(ThermalError::ConflictingBc {
                        node,
                        first: first_index,
                        second: index,
                    });
                }
            } else {
                first.insert(dof, (index, *value));
            }
            b.prescribe(dof, *value)?;
            count += 1;
        }
        info!(
            bc = index,
            group = %group,
            nodes = count,
            value_k = %value,
            "fixed temperature BC"
        );
    }

    Ok(())
}

/// Builds the consistent nodal load vector of the thermal source terms
/// (contracts §11): `heat_flux` BCs, `surface_heat` and `volume_heat` loads.
///
/// Convection and radiation BCs contribute *matrix* terms (tasks M3-04/05)
/// and are ignored here. The vector is zero-initialized, so a case with no
/// thermal loads returns all zeros — in particular, insulated faces need no
/// contribution (the natural BC is the default). A face claimed by an earlier
/// thermal BC in case order (overlapping BC groups are a validation error)
/// is ignored by later `heat_flux` BCs, matching the solver and heat-flow
/// first-applicable-BC-per-face rule. See the [module docs](self) for the
/// sign conventions and quadrature rules.
///
/// # Errors
/// [`ThermalError::Group`] when a BC/load references an unknown group;
/// [`ThermalError::InvalidBc`] when a `surface_heat` group has zero area (a
/// total power cannot be distributed over it).
pub fn thermal_loads(input: &FemInput, model: &ThermalModel) -> Result<Vec<f64>, ThermalError> {
    let mut f = vec![0.0; model.dofmap.n_total()];
    let mesh = input.mesh;
    let face_owners = if input
        .case
        .bcs
        .iter()
        .any(|bc| matches!(bc, BcSpec::HeatFlux { .. }))
    {
        Some(thermal_face_owners(input)?)
    } else {
        None
    };

    for (index, bc) in input.case.bcs.iter().enumerate() {
        let BcSpec::HeatFlux { group, flux } = bc else {
            continue;
        };
        let resolved = group_of(input, group, format!("bc[{index}].group"))?;
        let owned_tris: Vec<u32> = resolved
            .tris
            .iter()
            .copied()
            .filter(|tri| {
                face_owners
                    .as_ref()
                    .is_some_and(|owners| owners.get(tri) == Some(&index))
            })
            .collect();
        // `flux > 0` = INTO the body (contracts §11) ⇒ positive right-hand
        // side ⇒ raises temperatures. The scalar surface-load helper ignores
        // the face normal, so the sign of `flux` is the direction.
        add_surface_scalar_load(mesh, &owned_tris, &|_| *flux, &mut f);
        debug!(
            bc = index,
            group = %group,
            flux_w_m2 = %flux,
            faces = owned_tris.len(),
            "heat flux BC applied"
        );
    }

    for (index, load) in input.case.loads.iter().enumerate() {
        match load {
            LoadSpec::SurfaceHeat { group, power } => {
                let resolved = group_of(input, group, format!("load[{index}].group"))?;
                let area = face_set_geometry(mesh, &resolved.tris).area;
                if area == 0.0 {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: format!(
                            "load[{index}] (surface_heat): group '{group}' has \
                             zero area (it selects no faces or only degenerate \
                             ones); a total power cannot be distributed over it"
                        ),
                    });
                }
                let traction = power / area;
                add_surface_scalar_load(mesh, &resolved.tris, &|_| traction, &mut f);
                debug!(
                    load = index,
                    group = %group,
                    power_w = %power,
                    area_m2 = %area,
                    "surface heat load applied"
                );
            }
            LoadSpec::VolumeHeat {
                group,
                power_density,
            } => {
                let resolved = group_of(input, group, format!("load[{index}].group"))?;
                // tet14 rule (capacity rule, README decision D3); Σ f = q_v·V.
                add_volume_scalar_load(mesh, &resolved.tets, &|_, _| *power_density, &mut f);
                debug!(
                    load = index,
                    group = %group,
                    power_density_w_m3 = %power_density,
                    tets = resolved.tets.len(),
                    "volume heat load applied"
                );
            }
            _ => {}
        }
    }

    Ok(f)
}

/// Resolves a BC/load group reference, naming the case-file path on failure.
pub(crate) fn group_of<'a>(
    input: &FemInput<'a>,
    name: &str,
    path: String,
) -> Result<&'a ResolvedGroup, ThermalError> {
    input
        .groups
        .get(name)
        .map_err(|source| ThermalError::Group { path, source })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::ElementMaterials;
    use fema_core::case::{BcSpec, LoadSpec};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::mesh::Mesh;
    use fema_fem::dofmap::{DofKind, DofMapBuilder};
    use fema_fem::integrate::tets_volume;
    use fema_fem::pattern::SparsityPattern;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case, volume_group};

    use super::*;
    use crate::error::ThermalError;

    /// Unit box [0,1]³ with 2×2×2 cells: 125 nodes, volume 1 m³, every box
    /// face 1 m², faces 1–6 as in the testkit box mesher.
    fn unit_box() -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })
    }

    /// Bundles the unit box with a thermal case into a [`FemInput`].
    /// Materials are unused by the BC/load code, so the table stays empty.
    fn box_input(
        bcs: Vec<BcSpec>,
        loads: Vec<LoadSpec>,
        groups: &[(&str, GroupDef)],
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(unit_box()));
        let defs: BTreeMap<String, GroupDef> = groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "thermal_bcs",
            defs,
            vec![conductor_material("alu", Vec::new(), 167.0, 896.0, 2700.0)],
            bcs,
            loads,
        )));
        let materials = Box::leak(Box::new(ElementMaterials::default()));
        FemInput::new(case, mesh, groups, materials)
    }

    /// A thermal model with every nodal DOF free (no prescribed BCs), sized
    /// to the unit box (125 nodes → 125 DOFs, no virtual DOFs).
    fn free_model() -> ThermalModel {
        let dofmap = DofMapBuilder::new(125).build().expect("all dofs free");
        ThermalModel {
            dofmap,
            pattern: SparsityPattern {
                n: 0,
                col_ptr: vec![0],
                row_idx: Vec::new(),
            },
            k_tensors: Vec::new(),
        }
    }

    /// Total applied power: the sum of all load-vector entries.
    fn total(f: &[f64]) -> f64 {
        f.iter().sum()
    }

    /// Indices of all tris carrying the face entity tag `tag`.
    fn tris_with_face(mesh: &Mesh, tag: u32) -> Vec<u32> {
        (0..mesh.tris.len() as u32)
            .filter(|&t| mesh.tri_face[t as usize] == tag)
            .collect()
    }

    /// Mesh nodes strictly inside the unit box (not on any face).
    fn interior_nodes(mesh: &Mesh) -> Vec<usize> {
        (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n].iter().all(|&c| c > 0.0 && c < 1.0))
            .collect()
    }

    /// A uniform flux over one box face produces total power `q·A` and
    /// leaves every unloaded node at zero.
    #[test]
    fn uniform_flux_on_one_face_sums_to_flux_times_area() {
        const Q: f64 = 25.0; // W/m², into the body
        let input = box_input(
            vec![BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: Q,
            }],
            Vec::new(),
            &[("xmax", face_group(&[face::XMAX]))],
        );

        let f = thermal_loads(&input, &free_model()).expect("single flux BC");

        // Σ f = q·A = 25 W on the 1 m² face. All contributions are products
        // of the same quadrature weights, so round-off is a few ulp; the
        // acceptance criterion's 1e-9 is used as the (generous) bound.
        assert_relative_eq!(total(&f), Q, epsilon = 1.0e-9);

        // Nodes not on the loaded face carry nothing: an insulated (or
        // simply unclassified) face needs no contribution.
        let mesh = input.mesh;
        let xmax_nodes: std::collections::BTreeSet<usize> = tris_with_face(mesh, face::XMAX)
            .iter()
            .flat_map(|&t| mesh.tris[t as usize])
            .map(|n| n as usize)
            .collect();
        for node in interior_nodes(mesh) {
            assert!(
                !xmax_nodes.contains(&node),
                "interior node {node} must not sit on the loaded face"
            );
            assert_relative_eq!(f[node], 0.0, epsilon = 0.0);
        }
        // And the DOF numbering is thermal: f has one entry per node.
        assert_eq!(f.len(), mesh.n_nodes());
    }

    /// A negative flux leaves the body: the right-hand side flips sign
    /// (contracts §11, `flux > 0` = into the body).
    #[test]
    fn negative_flux_is_outflow() {
        const Q: f64 = -40.0; // W/m², out of the body
        let input = box_input(
            vec![BcSpec::HeatFlux {
                group: "zmin".to_owned(),
                flux: Q,
            }],
            Vec::new(),
            &[("zmin", face_group(&[face::ZMIN]))],
        );

        let f = thermal_loads(&input, &free_model()).expect("single flux BC");

        // Σ f = q·A = −40 W (the acceptance tolerance 1e-9 covers round-off).
        assert_relative_eq!(total(&f), Q, epsilon = 1.0e-9);
    }

    /// Overlapping `heat_flux` BCs on the same face follow the deterministic
    /// first-applicable-BC-per-face rule: only the first in case order
    /// contributes (validation rejects overlaps, but direct construction must
    /// still not double-count).
    #[test]
    fn overlapping_heat_flux_bcs_first_wins() {
        let make_input =
            |bcs: Vec<BcSpec>| box_input(bcs, Vec::new(), &[("xmax", face_group(&[face::XMAX]))]);

        let first = make_input(vec![
            BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: 25.0,
            },
            BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: 100.0,
            },
        ]);
        let f = thermal_loads(&first, &free_model()).expect("overlapping flux BCs");
        assert_relative_eq!(total(&f), 25.0, epsilon = 1.0e-9);

        // Reversing the case order flips which BC owns the face.
        let reversed = make_input(vec![
            BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: 100.0,
            },
            BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: 25.0,
            },
        ]);
        let f = thermal_loads(&reversed, &free_model()).expect("reordered flux BCs");
        assert_relative_eq!(total(&f), 100.0, epsilon = 1.0e-9);
    }

    /// Surface heat: total power P = 10 W over a 1 m² face → Σ f = 10 W.
    #[test]
    fn surface_heat_sums_to_total_power() {
        const P: f64 = 10.0; // W
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::SurfaceHeat {
                group: "ymax".to_owned(),
                power: P,
            }],
            &[("ymax", face_group(&[face::YMAX]))],
        );

        let f = thermal_loads(&input, &free_model()).expect("single surface heat load");

        // The uniform traction P/A is integrated with the same `tri6` rule
        // that produced A, so Σ f = (P/A)·A = P; only f64 round-off remains
        // (two different accumulation orders, a few ulp ⇒ 1e-12 relative).
        assert_relative_eq!(total(&f), P, max_relative = 1.0e-12);
    }

    /// Surface heat on a group with no faces (zero area) is an error naming
    /// the group.
    #[test]
    fn surface_heat_on_zero_area_group_errors() {
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::SurfaceHeat {
                group: "body".to_owned(),
                power: 10.0,
            }],
            &[("body", volume_group(&[1]))],
        );

        let error = thermal_loads(&input, &free_model()).expect_err("A = 0 must error");
        let message = error.to_string();
        assert!(
            message.contains("'body'") && message.contains("zero area"),
            "error must name the group and the zero area: {message}"
        );
    }

    /// Volume heat over the whole body: Σ f = q_v · V_total.
    #[test]
    fn volume_heat_sums_to_density_times_volume() {
        const Q_V: f64 = 1.0e6; // W/m³
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::VolumeHeat {
                group: "body".to_owned(),
                power_density: Q_V,
            }],
            &[("body", volume_group(&[1]))],
        );

        let f = thermal_loads(&input, &free_model()).expect("single volume heat load");

        let mesh = input.mesh;
        let tets: Vec<u32> = (0..mesh.n_tets() as u32).collect();
        let volume = tets_volume(mesh, &tets).expect("valid box mesh");

        // Σ f = q_v·V = 1e6 W · 1 m³. The tet14 rule integrates the
        // constant-density polynomial integrand exactly on the affine box
        // tets; the sum over 125 nodes carries f64 round-off of order
        // 1e-15 relative (acceptance bound 1e-9 is used).
        assert_relative_eq!(total(&f), Q_V * volume, max_relative = 1.0e-9);
    }

    /// All three source types together contribute independently.
    #[test]
    fn combined_sources_add_up() {
        const Q: f64 = 5.0; // W/m² on xmax (1 m²)
        const P: f64 = 10.0; // W on ymax
        const Q_V: f64 = 2000.0; // W/m³ over the 1 m³ body
        let input = box_input(
            vec![BcSpec::HeatFlux {
                group: "xmax".to_owned(),
                flux: Q,
            }],
            vec![
                LoadSpec::SurfaceHeat {
                    group: "ymax".to_owned(),
                    power: P,
                },
                LoadSpec::VolumeHeat {
                    group: "body".to_owned(),
                    power_density: Q_V,
                },
            ],
            &[
                ("xmax", face_group(&[face::XMAX])),
                ("ymax", face_group(&[face::YMAX])),
                ("body", volume_group(&[1])),
            ],
        );

        let f = thermal_loads(&input, &free_model()).expect("three sources");

        // Σ f = q·A + P + q_v·V = 5 + 10 + 2000 W (1e-9 bound as above).
        assert_relative_eq!(total(&f), Q + P + Q_V, epsilon = 1.0e-9);
    }

    /// No thermal sources → an all-zero vector of the right length.
    #[test]
    fn no_sources_give_a_zero_load_vector() {
        let input = box_input(
            vec![BcSpec::Temperature {
                group: "xmin".to_owned(),
                value: 300.0,
            }],
            Vec::new(),
            &[("xmin", face_group(&[face::XMIN]))],
        );

        let f = thermal_loads(&input, &free_model()).expect("no sources");
        assert_eq!(f.len(), 125);
        assert!(f.iter().all(|&v| v == 0.0));
    }

    /// A heat flux on a nonexistent group is an error naming the case path
    /// (`bc[0].group` — the case schema carries `heat_flux` under `[[bc]]`,
    /// contracts §5) with a "did you mean" hint.
    #[test]
    fn heat_flux_on_unknown_group_names_the_bc_path() {
        let input = box_input(
            vec![BcSpec::HeatFlux {
                group: "xmi".to_owned(),
                flux: 10.0,
            }],
            Vec::new(),
            &[("xmin", face_group(&[face::XMIN]))],
        );

        let error = thermal_loads(&input, &free_model()).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("bc[0].group")
                && message.contains("unknown group 'xmi'")
                && message.contains("did you mean 'xmin'"),
            "unexpected message: {message}"
        );
    }

    /// A surface heat load on a nonexistent group names `load[0].group`.
    #[test]
    fn surface_heat_on_unknown_group_names_the_load_path() {
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::SurfaceHeat {
                group: "yamx".to_owned(),
                power: 10.0,
            }],
            &[("ymax", face_group(&[face::YMAX]))],
        );

        let error = thermal_loads(&input, &free_model()).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("load[0].group") && message.contains("unknown group 'yamx'"),
            "unexpected message: {message}"
        );
    }

    /// A volume heat load on a nonexistent group names `load[0].group`.
    #[test]
    fn volume_heat_on_unknown_group_names_the_load_path() {
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::VolumeHeat {
                group: "bod".to_owned(),
                power_density: 1.0,
            }],
            &[("body", volume_group(&[1]))],
        );

        let error = thermal_loads(&input, &free_model()).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("load[0].group") && message.contains("unknown group 'bod'"),
            "unexpected message: {message}"
        );
    }

    /// `prescribe_fixed_temperature` prescribes every node of the BC's group
    /// with the thermal numbering `dof = node`.
    #[test]
    fn fixed_temperature_prescribes_group_nodes() {
        let input = box_input(
            vec![BcSpec::Temperature {
                group: "xmin".to_owned(),
                value: 300.0,
            }],
            Vec::new(),
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let mesh = input.mesh;
        let face_nodes: Vec<usize> = (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n][0] == 0.0)
            .collect();
        assert_eq!(face_nodes.len(), 25, "xmin face of a 2×2×2 box");

        let mut b = DofMapBuilder::new(mesh.n_nodes());
        prescribe_fixed_temperature(&input, &mut b).expect("single consistent BC");
        let map = b.build().expect("consistent prescriptions");

        assert_eq!(map.n_physical(), 125);
        assert_eq!(map.n_total(), 125, "thermal: one DOF per node");
        assert_eq!(map.prescribed_dofs().count(), 25);
        for &node in &face_nodes {
            assert_eq!(map.prescribed_value(node), Some(300.0));
            assert!(matches!(map.kind(node), DofKind::Prescribed(300.0)));
        }
        // The other 100 nodes stay free.
        let n_free = (0..125)
            .filter(|&d| matches!(map.kind(d), DofKind::Free(_)))
            .count();
        assert_eq!(n_free, 100);
    }

    /// Two fixed-temperature BCs agreeing on the same value are accepted.
    #[test]
    fn consistent_repeated_fixed_temperatures_are_accepted() {
        // Two groups selecting the same face, prescribed to the same value.
        let input = box_input(
            vec![
                BcSpec::Temperature {
                    group: "left_a".to_owned(),
                    value: 350.0,
                },
                BcSpec::Temperature {
                    group: "left_b".to_owned(),
                    value: 350.0,
                },
            ],
            Vec::new(),
            &[
                ("left_a", face_group(&[face::XMIN])),
                ("left_b", face_group(&[face::XMIN])),
            ],
        );

        let mut b = DofMapBuilder::new(input.mesh.n_nodes());
        prescribe_fixed_temperature(&input, &mut b).expect("equal prescriptions are consistent");
        let map = b.build().expect("consistent prescriptions");
        assert_eq!(map.prescribed_dofs().count(), 25);
    }

    /// Two fixed-temperature BCs with different values on a shared node fail
    /// with [`ThermalError::ConflictingBc`], naming both case entries.
    #[test]
    fn conflicting_fixed_temperatures_error_naming_both_bcs() {
        // Two groups selecting the same face, prescribed to different values.
        let input = box_input(
            vec![
                BcSpec::Temperature {
                    group: "left_a".to_owned(),
                    value: 300.0,
                },
                BcSpec::Temperature {
                    group: "left_b".to_owned(),
                    value: 350.0,
                },
            ],
            Vec::new(),
            &[
                ("left_a", face_group(&[face::XMIN])),
                ("left_b", face_group(&[face::XMIN])),
            ],
        );

        let mut b = DofMapBuilder::new(input.mesh.n_nodes());
        let error = prescribe_fixed_temperature(&input, &mut b).expect_err("conflicting values");
        let message = error.to_string();
        assert!(
            message.contains("bc[0]") && message.contains("bc[1]"),
            "error must name both case entries: {message}"
        );
        #[allow(irrefutable_let_patterns)]
        let ThermalError::ConflictingBc {
            node,
            first,
            second,
        } = error
        else {
            panic!("expected ThermalError::ConflictingBc, got {error:?}");
        };
        assert_eq!(first, 0);
        assert_eq!(second, 1);
        assert!(
            input.mesh.nodes[node as usize][0] == 0.0,
            "conflict must be reported at an xmin node"
        );
        // The builder must not have been left with a half-applied
        // prescription from the conflicting entry.
        let map = b.build().expect("builder untouched");
        assert_eq!(map.prescribed_value(node as usize), Some(300.0));
    }

    /// Non-thermal BCs (structural, CFD) are ignored by the thermal Dirichlet
    /// pass.
    #[test]
    fn non_thermal_bcs_are_ignored() {
        let input = box_input(
            vec![
                BcSpec::Fixed {
                    group: "xmin".to_owned(),
                },
                BcSpec::Convection {
                    group: "xmax".to_owned(),
                    h: 25.0,
                    ambient: 293.15,
                },
                BcSpec::Temperature {
                    group: "ymax".to_owned(),
                    value: 400.0,
                },
            ],
            Vec::new(),
            &[
                ("xmin", face_group(&[face::XMIN])),
                ("xmax", face_group(&[face::XMAX])),
                ("ymax", face_group(&[face::YMAX])),
            ],
        );

        let mut b = DofMapBuilder::new(input.mesh.n_nodes());
        prescribe_fixed_temperature(&input, &mut b).expect("only thermal BCs apply");
        let map = b.build().expect("consistent prescriptions");

        // Only the 25 ymax nodes are prescribed.
        assert_eq!(map.prescribed_dofs().count(), 25);
        let ymax_nodes: Vec<usize> = (0..125)
            .filter(|&n| input.mesh.nodes[n][1] == 1.0)
            .collect();
        for &node in &ymax_nodes {
            assert_eq!(map.prescribed_value(node), Some(400.0));
        }
    }

    /// A fixed-temperature BC on an unknown group names `bc[0].group`.
    #[test]
    fn fixed_temperature_on_unknown_group_names_the_path() {
        let input = box_input(
            vec![BcSpec::Temperature {
                group: "xmi".to_owned(),
                value: 300.0,
            }],
            Vec::new(),
            &[("xmin", face_group(&[face::XMIN]))],
        );

        let mut b = DofMapBuilder::new(input.mesh.n_nodes());
        let error = prescribe_fixed_temperature(&input, &mut b).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("bc[0].group") && message.contains("unknown group 'xmi'"),
            "unexpected message: {message}"
        );
    }

    /// The implicit group `all` can carry a volume heat source (every tet of
    /// the mesh).
    #[test]
    fn volume_heat_on_implicit_all_group() {
        let input = box_input(
            Vec::new(),
            vec![LoadSpec::VolumeHeat {
                group: "all".to_owned(),
                power_density: 500.0,
            }],
            &[],
        );

        let f = thermal_loads(&input, &free_model()).expect("implicit group resolves");
        assert_relative_eq!(total(&f), 500.0, max_relative = 1.0e-9);
    }
}
