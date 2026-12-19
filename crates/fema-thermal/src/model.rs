//! Thermal model container — contracts §11.
//!
//! [`ThermalModel`] bundles everything the steady/transient solvers (tasks
//! M3-06/M3-07) and the load assembly (task M3-03) need: the constraint-aware
//! DOF map, the sparsity pattern of the global conductance matrix, and the
//! per-element conductivity tensors. [`build_thermal_model`] populates it.
//!
//! # The sparsity pattern covers the boundary faces too
//!
//! Convection and radiation BCs contribute *face* matrices on the 6 nodes of
//! each Tri6 face (tasks M3-04/M3-05), so those node pairs must exist in the
//! sparsity pattern before the solver can scatter `K_face` and the Newton
//! tangent `J_rad`. [`build_thermal_model`] therefore builds the pattern
//! over the tets **plus** one pseudo-element per convection/radiation face
//! (its 6 face nodes), exactly like the element DOFs enter the pattern via
//! the `elem_dofs` callback of `SparsityPattern::build` (contracts §9.4).

//! # One thermal BC per face (first applicable wins)
//!
//! `fema-core` case validation rejects two thermal face BCs
//! (`temperature`, `heat_flux`, `convection`, `radiation`) that claim the
//! same boundary triangle (including distinct groups whose face tags
//! overlap). [`resolve_bc_faces`] nevertheless applies the same deterministic
//! rule on directly constructed or unvalidated inputs: the **first** BC entry
//! in `Case::bcs` order that resolves a triangle owns it, and later face BCs
//! ignore the already-claimed faces. [`thermal_face_owners`] is the shared
//! ownership map used by the solver face lists, the heat-flux loads and the
//! boundary heat-flow accounting, so residual, loads and reported flows stay
//! consistent (and balanced) even when groups overlap.

use std::collections::HashMap;

use fema_core::case::BcSpec;
use fema_core::fem_input::FemInput;
use fema_fem::dofmap::{DofMap, DofMapBuilder};
use fema_fem::pattern::SparsityPattern;
use tracing::info;

use crate::bcs::{group_of, prescribe_fixed_temperature};
use crate::conductivity::conductivity_tensor;
use crate::error::ThermalError;

/// The assembled-input state of a thermal analysis (contracts §11).
#[derive(Debug, Clone, PartialEq)]
pub struct ThermalModel {
    /// DOF map built from the case's fixed-temperature BCs (thermal DOF
    /// numbering: `dof = node`, contracts §9.3 — one DOF per node, no
    /// virtual DOFs).
    pub dofmap: DofMap,
    /// Sparsity pattern of the global conductance matrix (element DOFs are
    /// the 10 nodes of each tet plus the 6 nodes of each convection/radiation
    /// face).
    pub pattern: SparsityPattern,
    /// Conductivity tensor in global axes per element, indexed like the
    /// `materials` vector of `fema_core::assign::ElementMaterials`.
    pub k_tensors: Vec<[[f64; 3]; 3]>,
}

/// One mesh boundary face carrying a BC that contributes a *matrix* term:
/// convection (constant `K_face`) or radiation (nonlinear residual + tangent).
///
/// `tri` indexes `Mesh::tris`; `bc` is the zero-based index into `Case::bcs`
/// of the BC that produced the face (for error messages).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ResolvedFaceBc {
    /// Index into `Mesh::tris` of the boundary face.
    pub tri: u32,
    /// Zero-based index into `Case::bcs` of the owning BC entry.
    pub bc: usize,
    /// Which matrix-contributing BC the face carries.
    pub kind: FaceBcKind,
}

/// The matrix-contributing BC on one boundary face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum FaceBcKind {
    /// `q_out = h (T − T∞)`: constant face conductance `h ∫ N Nᵀ dA` and load
    /// `h T∞ ∫ N dA` (contracts §11).
    Convection {
        /// Film coefficient [W/(m²·K)].
        h: f64,
        /// Ambient temperature [K].
        t_amb: f64,
    },
    /// `q_out = ε σ (T⁴ − T_amb⁴)`: nonlinear residual + Newton tangent
    /// (task M3-05).
    Radiation {
        /// Emissivity in [0, 1] (BC value or the material's).
        eps: f64,
        /// Ambient temperature [K].
        t_amb: f64,
    },
}

/// Builds the thermal model of the case (contracts §11, task M3-06).
///
/// * **DOF map** — `DofMapBuilder::new(mesh.n_nodes())` (thermal DOF
///   numbering `dof = node`, one DOF per node, no virtual DOFs) with every
///   `[[bc]] type = "temperature"` node prescribed via
///   [`prescribe_fixed_temperature`].
/// * **Conductivity tensors** — [`conductivity_tensor`] of every case
///   material, in case order (indexed like `ElementMaterials::materials`).
/// * **Sparsity pattern** — over the tets (10 node DOFs each) plus one
///   pseudo-element per convection/radiation face (its 6 node DOFs), so the
///   face matrices of tasks M3-04/M3-05 have somewhere to scatter into.
///
/// Convection and radiation BCs are validated here (positive `h`,
/// emissivity in [0, 1] and resolvable — the BC value or the owning
/// tetrahedron's material `emissivity`), so a bad BC fails before any solve.
///
/// # Errors
/// [`ThermalError::MissingProperty`] when a case material has no
/// conductivity; [`ThermalError::InvalidOrientation`] for a broken
/// orthotropic orientation; [`ThermalError::ConflictingBc`] /
/// [`ThermalError::Group`] / [`ThermalError::InvalidBc`] from the
/// fixed-temperature prescription and the BC face scan; [`ThermalError::Fem`]
/// when the DOF map builder rejects a prescription.
pub fn build_thermal_model(input: &FemInput) -> Result<ThermalModel, ThermalError> {
    let mesh = input.mesh;

    // Conductivity tensor in global axes for every case material entry.
    let mut k_tensors = Vec::with_capacity(input.materials.materials.len());
    for resolved in &input.materials.materials {
        k_tensors.push(conductivity_tensor(resolved)?);
    }

    // Thermal DOF map: one DOF per node, prescribed by the temperature BCs.
    let mut builder = DofMapBuilder::new(mesh.n_nodes());
    prescribe_fixed_temperature(input, &mut builder)?;
    let dofmap = builder.build()?;

    // Boundary faces that contribute matrix terms (convection/radiation).
    let bc_faces = resolve_bc_faces(input)?;

    // Sparsity pattern: tets + one pseudo-element per BC face.
    let n_tets = mesh.n_tets();
    let n_faces = bc_faces.len();
    let pattern = SparsityPattern::build(&dofmap, n_tets + n_faces, &|e, dofs: &mut Vec<usize>| {
        if e < n_tets {
            dofs.extend(mesh.tets[e].iter().map(|&node| node as usize));
        } else {
            let face = &bc_faces[e - n_tets];
            dofs.extend(
                mesh.tris[face.tri as usize]
                    .iter()
                    .map(|&node| node as usize),
            );
        }
    });

    info!(
        n_nodes = mesh.n_nodes(),
        n_tets,
        n_bc_faces = n_faces,
        n_eq = dofmap.n_eq(),
        nnz = pattern.nnz(),
        "thermal model built"
    );

    Ok(ThermalModel {
        dofmap,
        pattern,
        k_tensors,
    })
}

/// The first thermal BC entry (index into `Case::bcs`) that claims each
/// boundary triangle.
///
/// All four thermal face-capable BCs participate (`temperature`,
/// `heat_flux`, `convection`, `radiation`), in case order; a face claimed by
/// an earlier BC is never reassigned to a later one. `temperature` groups may
/// also select volumes/edges/vertices: only their resolved *faces* claim
/// triangles here (the Dirichlet nodes are prescribed separately by
/// [`crate::prescribe_fixed_temperature`]).
///
/// # Errors
/// [`ThermalError::Group`] when a thermal BC references an unknown group;
/// [`ThermalError::InvalidBc`] is not raised here (BC parameters are
/// validated by the callers that assemble them).
pub(crate) fn thermal_face_owners(input: &FemInput) -> Result<HashMap<u32, usize>, ThermalError> {
    let mut owner = HashMap::new();
    for (index, bc) in input.case.bcs.iter().enumerate() {
        let group = match bc {
            BcSpec::Temperature { group, .. }
            | BcSpec::HeatFlux { group, .. }
            | BcSpec::Convection { group, .. }
            | BcSpec::Radiation { group, .. } => group,
            _ => continue,
        };
        let resolved = group_of(input, group, format!("bc[{index}].group"))?;
        for &tri in &resolved.tris {
            owner.entry(tri).or_insert(index);
        }
    }
    Ok(owner)
}

/// Collects the convection/radiation faces of the case's BCs, with each
/// face assigned to the first thermal BC claiming it (see
/// [`thermal_face_owners`]).
///
/// BC entries of other types are skipped. Every returned face carries its
/// validated BC parameters; the case-file path of a group reference is named
/// in errors (`bc[i].group`). A radiation BC without an explicit `emissivity`
/// resolves the material emissivity **per face** from the face's owning
/// tetrahedron, so one face group may span several materials.
pub(crate) fn resolve_bc_faces(input: &FemInput) -> Result<Vec<ResolvedFaceBc>, ThermalError> {
    let owners = thermal_face_owners(input)?;
    let mut faces = Vec::new();

    for (index, bc) in input.case.bcs.iter().enumerate() {
        match bc {
            BcSpec::Convection { group, h, ambient } => {
                let resolved = group_of(input, group, format!("bc[{index}].group"))?;
                if resolved.tris.is_empty() {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: format!(
                            "bc[{index}] (convection): group '{group}' resolves \
                             to no faces; convection needs a face group"
                        ),
                    });
                }
                if !h.is_finite() || *h <= 0.0 {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: "h must be positive".to_string(),
                    });
                }
                // Ambient temperatures are absolute kelvin (like every
                // temperature in a case): a value at or below 0 K is almost
                // always a Celsius/ Fahrenheit mix-up, which would produce
                // plausible-looking garbage instead of an error.
                if !ambient.is_finite() || *ambient <= 0.0 {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: format!(
                            "ambient = {ambient} K must be a positive absolute \
                             temperature (Celsius? use K = °C + 273.15)"
                        ),
                    });
                }
                for &tri in &resolved.tris {
                    if owners.get(&tri) != Some(&index) {
                        continue;
                    }
                    faces.push(ResolvedFaceBc {
                        tri,
                        bc: index,
                        kind: FaceBcKind::Convection {
                            h: *h,
                            t_amb: *ambient,
                        },
                    });
                }
            }
            BcSpec::Radiation {
                group,
                emissivity,
                ambient,
            } => {
                let resolved = group_of(input, group, format!("bc[{index}].group"))?;
                if resolved.tris.is_empty() {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: format!(
                            "bc[{index}] (radiation): group '{group}' resolves \
                             to no faces; radiation needs a face group"
                        ),
                    });
                }
                // An explicit BC emissivity is validated even if every face
                // is claimed by an earlier BC; the default material value is
                // resolved per owned face below.
                if let Some(eps) = emissivity {
                    validate_emissivity(group, *eps)?;
                }
                // Same absolute-kelvin rule as convection: T⁴ is sign-blind,
                // so a Celsius/Fahrenheit mix-up would run silently.
                if !ambient.is_finite() || *ambient <= 0.0 {
                    return Err(ThermalError::InvalidBc {
                        group: group.clone(),
                        reason: format!(
                            "ambient = {ambient} K must be a positive absolute \
                             temperature (Celsius? use K = °C + 273.15)"
                        ),
                    });
                }
                for &tri in &resolved.tris {
                    if owners.get(&tri) != Some(&index) {
                        continue;
                    }
                    let eps = radiation_face_emissivity(input, group, tri, *emissivity)?;
                    faces.push(ResolvedFaceBc {
                        tri,
                        bc: index,
                        kind: FaceBcKind::Radiation {
                            eps,
                            t_amb: *ambient,
                        },
                    });
                }
            }
            _ => {}
        }
    }

    Ok(faces)
}

/// Rejects an emissivity outside `[0, 1]` (including NaN/infinity) naming the
/// case-file group.
fn validate_emissivity(group: &str, eps: f64) -> Result<(), ThermalError> {
    if !eps.is_finite() || !(0.0..=1.0).contains(&eps) {
        return Err(ThermalError::InvalidBc {
            group: group.to_string(),
            reason: "emissivity must be in [0, 1]".to_string(),
        });
    }
    Ok(())
}

/// Effective emissivity of one radiation triangle: the explicit BC value
/// when present, otherwise the material emissivity of the triangle's owning
/// tetrahedron. Validated to lie in `[0, 1]`.
pub(crate) fn radiation_face_emissivity(
    input: &FemInput,
    group: &str,
    tri: u32,
    explicit: Option<f64>,
) -> Result<f64, ThermalError> {
    let eps = match explicit {
        Some(eps) => eps,
        None => face_material_emissivity(input, group, tri)?,
    };
    validate_emissivity(group, eps)?;
    Ok(eps)
}

/// The emissivity a radiation BC without an explicit `emissivity` inherits:
/// the `emissivity` of the material of the face's owning tetrahedron
/// (contracts §5: "ε defaults to material ε").
///
/// Called per face: a face group spanning several materials (e.g. a group of
/// faces on bodies of different materials) gets each face's own material
/// emissivity. The owner is `Mesh::tri_parent[tri]` — the same first-owning-tet
/// association used by boundary integration and traction assembly; the mesh
/// must be normalized/linked (`Mesh::normalize` fills `tri_parent`).
pub(crate) fn face_material_emissivity(
    input: &FemInput,
    group: &str,
    tri: u32,
) -> Result<f64, ThermalError> {
    let mesh = input.mesh;
    if mesh.tri_parent.len() != mesh.tris.len() {
        return Err(ThermalError::InvalidBc {
            group: group.to_string(),
            reason: format!(
                "the radiation BC gives no emissivity and the mesh boundary \
                 is not linked to its tetrahedra, so the material emissivity \
                 of tri {tri} cannot be resolved; link the boundary \
                 (Mesh::normalize) or set `emissivity` on bc"
            ),
        });
    }
    let parent = &mesh.tri_parent[tri as usize];
    let material_index = *input
        .materials
        .tet_material
        .get(parent.tet as usize)
        .ok_or_else(|| ThermalError::InvalidBc {
            group: group.to_string(),
            reason: format!(
                "the radiation BC gives no emissivity and the owning \
                 tetrahedron {} of tri {tri} has no resolved material",
                parent.tet
            ),
        })? as usize;
    let resolved = input
        .materials
        .materials
        .get(material_index)
        .ok_or_else(|| ThermalError::InvalidBc {
            group: group.to_string(),
            reason: format!(
                "the radiation BC gives no emissivity and the owning \
                 tetrahedron {} of tri {tri} references material index \
                 {material_index}, but only {} material(s) are resolved",
                parent.tet,
                input.materials.materials.len()
            ),
        })?;
    resolved
        .material
        .emissivity
        .ok_or_else(|| ThermalError::InvalidBc {
            group: group.to_string(),
            reason: format!(
                "emissivity must be given on the BC or as 'emissivity' on the \
             material '{}'",
                resolved.material.name
            ),
        })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::ElementMaterials;
    use fema_core::case::BcSpec;
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Conductivity, Material};
    use fema_fem::dofmap::DofKind;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case, volume_group};

    use super::*;
    use crate::error::ThermalError;

    /// Bundles the unit box with a thermal case and a single conducting
    /// material (`k`) into a [`FemInput`], with `tet_material = [0; n_tets]`.
    fn box_input(bcs: Vec<BcSpec>, k: f64) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })));
        let defs: BTreeMap<String, GroupDef> = BTreeMap::from([
            ("xmin".to_owned(), face_group(&[face::XMIN])),
            ("xmax".to_owned(), face_group(&[face::XMAX])),
        ]);
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "model_test",
            defs,
            vec![conductor_material("alu", Vec::new(), k, 896.0, 2700.0)],
            bcs,
            Vec::new(),
        )));
        let material = Material {
            name: "alu".to_owned(),
            description: None,
            density: Some(2700.0),
            elastic: None,
            yield_strength: None,
            ultimate_strength: None,
            conductivity: Some(Conductivity::Isotropic(k)),
            specific_heat: Some(896.0),
            emissivity: None,
        };
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![fema_core::assign::ResolvedMaterial {
                material,
                orientation: None,
                source: fema_core::material::MaterialSource::Inline,
                assignment_index: 0,
            }],
            tet_material: vec![0; mesh.n_tets()],
        }));
        FemInput::new(case, mesh, groups, materials)
    }

    #[test]
    fn builds_dofmap_pattern_and_k_tensors() {
        let input = box_input(
            vec![BcSpec::Temperature {
                group: "xmin".to_owned(),
                value: 300.0,
            }],
            167.0,
        );

        let model = build_thermal_model(&input).expect("valid single-material case");

        // k tensor: one entry per case material, isotropic diagonal.
        assert_eq!(model.k_tensors.len(), 1);
        assert_relative_eq!(model.k_tensors[0][0][0], 167.0);
        assert_relative_eq!(model.k_tensors[0][1][2], 0.0);

        // DOF map: one DOF per node; only the 25 xmin nodes are prescribed.
        assert_eq!(model.dofmap.n_physical(), input.mesh.n_nodes());
        assert_eq!(model.dofmap.n_total(), input.mesh.n_nodes());
        assert_eq!(model.dofmap.prescribed_dofs().count(), 25);
        for node in 0..input.mesh.n_nodes() {
            if input.mesh.nodes[node][0] == 0.0 {
                assert_eq!(model.dofmap.prescribed_value(node), Some(300.0));
            } else {
                assert!(matches!(model.dofmap.kind(node), DofKind::Free(_)));
            }
        }

        // Pattern: sized to n_eq, and every pair of free DOFs inside a tet is
        // coupled (with no BC faces in this case the tets are the only
        // pattern elements; prescribed DOFs contribute no equations).
        assert_eq!(model.pattern.n, model.dofmap.n_eq());
        let eq_of = |node: usize| match model.dofmap.kind(node) {
            DofKind::Free(equation) => Some(*equation as usize),
            DofKind::Prescribed(_) | DofKind::Linear(_) => None,
        };
        for tet in &input.mesh.tets {
            for &a in tet {
                for &b in tet {
                    if let (Some(ra), Some(cb)) = (eq_of(a as usize), eq_of(b as usize)) {
                        assert!(
                            model.pattern.find(ra, cb).is_some(),
                            "tets must couple free dofs ({ra},{cb})"
                        );
                    }
                }
            }
        }
    }

    /// The sparsity pattern includes the 6×6 couplings of convection/radiation
    /// faces (the face pseudo-elements of the `elem_dofs` callback).
    #[test]
    fn pattern_covers_bc_face_node_pairs() {
        let input = box_input(
            vec![BcSpec::Convection {
                group: "xmax".to_owned(),
                h: 10.0,
                ambient: 293.15,
            }],
            167.0,
        );

        let model = build_thermal_model(&input).expect("valid case");

        // Each Tri6 patch of the xmax boundary must couple *its own* 6 nodes
        // in the pattern (the face pseudo-element's 6×6 block) — patches are
        // per-triangle, so cross-patch pairs need no coupling.
        let xmax_tris: Vec<usize> = (0..input.mesh.tris.len())
            .filter(|&t| input.mesh.tri_face[t] == face::XMAX)
            .collect();
        assert_eq!(xmax_tris.len(), 8, "2×2 cells × 2 tris on the xmax face");
        for &t in &xmax_tris {
            for &a in &input.mesh.tris[t] {
                for &b in &input.mesh.tris[t] {
                    let (Some(ra), Some(cb)) = (
                        match model.dofmap.kind(a as usize) {
                            DofKind::Free(e) => Some(*e as usize),
                            _ => None,
                        },
                        match model.dofmap.kind(b as usize) {
                            DofKind::Free(e) => Some(*e as usize),
                            _ => None,
                        },
                    ) else {
                        continue;
                    };
                    assert!(
                        model.pattern.find(ra, cb).is_some(),
                        "face pseudo-elements must couple ({ra},{cb})"
                    );
                }
            }
        }
    }

    #[test]
    fn missing_conductivity_names_the_material() {
        let input = box_input(Vec::new(), 167.0);
        // Rebuild the input with a material table whose single entry has no
        // conductivity (thermal-only materials need `k`).
        let materials = Box::leak(Box::new(fema_core::assign::ElementMaterials {
            materials: vec![fema_core::assign::ResolvedMaterial {
                material: Material {
                    name: "insulator".to_owned(),
                    description: None,
                    density: Some(1000.0),
                    elastic: None,
                    yield_strength: None,
                    ultimate_strength: None,
                    conductivity: None,
                    specific_heat: Some(2000.0),
                    emissivity: None,
                },
                orientation: None,
                source: fema_core::material::MaterialSource::Inline,
                assignment_index: 0,
            }],
            tet_material: vec![0; input.mesh.n_tets()],
        }));
        let input = FemInput { materials, ..input };

        let error = build_thermal_model(&input).expect_err("no conductivity");
        let ThermalError::MissingProperty { material, property } = error else {
            panic!("expected ThermalError::MissingProperty, got {error:?}");
        };
        assert_eq!(material, "insulator");
        assert_eq!(property, "k");
    }

    #[test]
    fn convection_bc_on_empty_face_group_is_rejected() {
        let input = box_input(
            vec![BcSpec::Convection {
                group: "body".to_owned(),
                h: 10.0,
                ambient: 293.15,
            }],
            167.0,
        );
        // The test harness defines no 'body' group yet — add it as a volume
        // group, which resolves but selects no faces.
        let mesh = input.mesh;
        let defs = BTreeMap::from([("body".to_owned(), volume_group(&[1]))]);
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("volume tag 1 exists"),
        ));
        let input = FemInput { groups, ..input };

        let error = build_thermal_model(&input).expect_err("group has no faces");
        let message = error.to_string();
        assert!(
            message.contains("'body'") && message.contains("resolves to no faces"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn convection_with_non_positive_h_is_rejected() {
        let input = box_input(
            vec![BcSpec::Convection {
                group: "xmax".to_owned(),
                h: 0.0,
                ambient: 293.15,
            }],
            167.0,
        );

        let error = build_thermal_model(&input).expect_err("h = 0");
        let message = error.to_string();
        assert!(message.contains("h must be positive"), "{message}");
    }

    #[test]
    fn non_positive_ambient_temperatures_are_rejected() {
        // A Celsius mix-up (`ambient = -20`) must be an error, not
        // plausible-looking garbage: ambient temperatures are absolute K.
        let convection = box_input(
            vec![BcSpec::Convection {
                group: "xmax".to_owned(),
                h: 10.0,
                ambient: -20.0,
            }],
            167.0,
        );
        let message = build_thermal_model(&convection)
            .expect_err("ambient = -20 K")
            .to_string();
        assert!(
            message.contains("positive absolute temperature"),
            "unexpected message: {message}"
        );

        let radiation = box_input(
            vec![BcSpec::Radiation {
                group: "xmax".to_owned(),
                emissivity: Some(0.8),
                ambient: -20.0,
            }],
            167.0,
        );
        let message = build_thermal_model(&radiation)
            .expect_err("ambient = -20 K")
            .to_string();
        assert!(
            message.contains("positive absolute temperature"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn radiation_emissivity_defaults_to_the_material() {
        // Material carries emissivity = 0.5; the BC omits it.
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })));
        let defs: BTreeMap<String, GroupDef> =
            BTreeMap::from([("xmax".to_owned(), face_group(&[face::XMAX]))]);
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "emissivity_default",
            defs,
            Vec::new(),
            vec![BcSpec::Radiation {
                group: "xmax".to_owned(),
                emissivity: None,
                ambient: 300.0,
            }],
            Vec::new(),
        )));
        let material = Material {
            name: "steel".to_owned(),
            description: None,
            density: Some(7850.0),
            elastic: None,
            yield_strength: None,
            ultimate_strength: None,
            conductivity: Some(Conductivity::Isotropic(50.0)),
            specific_heat: Some(450.0),
            emissivity: Some(0.5),
        };
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![fema_core::assign::ResolvedMaterial {
                material,
                orientation: None,
                source: fema_core::material::MaterialSource::Inline,
                assignment_index: 0,
            }],
            tet_material: vec![0; mesh.n_tets()],
        }));
        let input = FemInput::new(case, mesh, groups, materials);

        let faces = resolve_bc_faces(&input).expect("material emissivity resolves");
        assert_eq!(faces.len(), 8, "2×2 cells × 2 tris on the xmax face");
        for resolved in &faces {
            assert!(matches!(
                resolved.kind,
                FaceBcKind::Radiation {
                    eps: 0.5,
                    t_amb: 300.0
                }
            ));
        }
    }

    #[test]
    fn radiation_emissivity_resolves_per_face_across_materials() {
        // Two cells along x with different materials: xmin faces belong to
        // the low-emissivity tet material (0.2), xmax faces to the high one
        // (0.8). One BC group spans both faces.
        fn emissive(name: &str, eps: f64, index: usize) -> fema_core::assign::ResolvedMaterial {
            fema_core::assign::ResolvedMaterial {
                material: Material {
                    name: name.to_owned(),
                    description: None,
                    density: Some(7850.0),
                    elastic: None,
                    yield_strength: None,
                    ultimate_strength: None,
                    conductivity: Some(Conductivity::Isotropic(50.0)),
                    specific_heat: Some(450.0),
                    emissivity: Some(eps),
                },
                orientation: None,
                source: fema_core::material::MaterialSource::Inline,
                assignment_index: index,
            }
        }
        let make_input = |emissivity: Option<f64>| -> FemInput<'static> {
            let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 1.0, 1.0],
                divisions: [2, 1, 1],
            })));
            let defs: BTreeMap<String, GroupDef> =
                BTreeMap::from([("both_x".to_owned(), face_group(&[face::XMIN, face::XMAX]))]);
            let groups = Box::leak(Box::new(
                resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
            ));
            let case = Box::leak(Box::new(thermal_steady_case(
                "emissivity_per_face",
                defs,
                Vec::new(),
                vec![BcSpec::Radiation {
                    group: "both_x".to_owned(),
                    emissivity,
                    ambient: 300.0,
                }],
                Vec::new(),
            )));
            // Tets whose four corners average to x < 1 belong to the left
            // cell (material 0), the rest to the right cell (material 1).
            let tet_material: Vec<u16> = (0..mesh.n_tets())
                .map(|e| {
                    let x: f64 = mesh.tets[e]
                        .iter()
                        .take(4)
                        .map(|&n| mesh.nodes[n as usize][0])
                        .sum::<f64>()
                        / 4.0;
                    if x < 1.0 { 0 } else { 1 }
                })
                .collect();
            let materials = Box::leak(Box::new(ElementMaterials {
                materials: vec![emissive("low", 0.2, 0), emissive("high", 0.8, 1)],
                tet_material,
            }));
            FemInput::new(case, mesh, groups, materials)
        };

        // Default material emissivity: each face carries its own tet's ε.
        let input = make_input(None);
        let faces = resolve_bc_faces(&input).expect("per-material emissivity resolves");
        assert!(!faces.is_empty());
        for face in &faces {
            let expected = if input.mesh.tri_face[face.tri as usize] == face::XMIN {
                0.2
            } else {
                assert_eq!(input.mesh.tri_face[face.tri as usize], face::XMAX);
                0.8
            };
            assert!(matches!(
                face.kind,
                FaceBcKind::Radiation { eps, t_amb: 300.0 }
                    if (eps - expected).abs() < 1.0e-15
            ));
        }
        let distinct: std::collections::BTreeSet<u64> = faces
            .iter()
            .map(|face| match face.kind {
                FaceBcKind::Radiation { eps, .. } => eps.to_bits(),
                FaceBcKind::Convection { .. } => unreachable!("radiation-only BCs"),
            })
            .collect();
        assert_eq!(distinct.len(), 2, "both material emissivities must appear");

        // Explicit BC emissivity overrides every face's material value.
        let input = make_input(Some(0.3));
        let faces = resolve_bc_faces(&input).expect("explicit emissivity resolves");
        assert!(!faces.is_empty());
        for face in &faces {
            assert!(matches!(
                face.kind,
                FaceBcKind::Radiation { eps, t_amb: 300.0 }
                    if (eps - 0.3).abs() < 1.0e-15
            ));
        }
    }

    #[test]
    fn radiation_without_emissivity_anywhere_names_the_group() {
        let input = box_input(
            vec![BcSpec::Radiation {
                group: "xmax".to_owned(),
                emissivity: None,
                ambient: 300.0,
            }],
            167.0,
        );

        let error = build_thermal_model(&input).expect_err("no emissivity source");
        let message = error.to_string();
        assert!(
            message.contains("'xmax'") && message.contains("emissivity"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn radiation_with_out_of_range_emissivity_is_rejected() {
        let input = box_input(
            vec![BcSpec::Radiation {
                group: "xmax".to_owned(),
                emissivity: Some(1.5),
                ambient: 300.0,
            }],
            167.0,
        );

        let error = build_thermal_model(&input).expect_err("ε > 1");
        let message = error.to_string();
        assert!(
            message.contains("emissivity must be in [0, 1]"),
            "{message}"
        );
    }
}
