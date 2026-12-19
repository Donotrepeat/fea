//! Boundary heat flow per group — task M3-09 (contracts §11).
//!
//! [`boundary_heat_flows`] answers "how many watts cross each boundary
//! group?" with one sign convention: **positive = leaving the body**
//! (contracts §11 [`GroupHeatFlow`]).
//!
//! # Contributions per boundary-condition type
//!
//! * `fixed_temperature` — reaction-style flow from the outflow residual
//!   assembled with `element_residual` (contracts §9.4): the conduction
//!   `K·T` over the tetrahedra, the convection terms `K_c·T − h T∞ ∫N dA`
//!   over convection faces, the radiation residuals `∫ N εσ(T⁴ − T_amb⁴) dA`
//!   over radiation faces, minus the applied loads (`thermal_loads`).
//!   Summed over the group's nodes, `watts = −Σ_nodes F_node`: at a
//!   prescribed node the outflow residual `F` is the heat flowing *into*
//!   the body, so leaving is its negative; nodes shared with a
//!   convection/radiation face carry those terms consistently, which makes
//!   the sum over all groups balance the applied power exactly.
//! * `heat_flux` — the applied surface flux: `q > 0` is INTO the body
//!   (contracts §11), so leaving = `−q·A` over the group's faces.
//! * `convection` — the face integral `∫ h (T − T∞) dA` with `T`
//!   interpolated from the nodal solution (degree-4 `tri6` rule, exact for
//!   the quadratic interpolation on flat faces).
//! * `radiation` — the face integral `∫ ε σ (T⁴ − T_amb⁴) dA` (same rule;
//!   `ε` from the BC value or the material of each face's owning tet, like
//!   the solver).
//!
//! One [`GroupHeatFlow`] is returned per thermal BC entry, in case order,
//! with `bc_type` = `"fixed_temperature"`, `"heat_flux"`, `"convection"` or
//! `"radiation"`. Non-thermal BCs (structural, CFD) are skipped.
//!
//! At a converged steady state the sum over all thermal BC groups equals
//! the total applied power (`volume_heat`, `surface_heat`):
//! `Σ_groups watts = Σ loads` — the energy-balance check.
//!
//! # Overlapping groups
//!
//! A face claimed by more than one thermal BC (a user error caught by case
//! validation) is assigned to the **first** BC entry in case order, so
//! nothing is counted twice; the solver face lists and heat-flux loads use
//! the same ownership map, so the reported flows still balance. Nodes
//! shared by several `fixed_temperature` BCs are likewise assigned to the
//! first; later entries report zero watts on already-claimed faces/nodes.

use std::collections::{HashMap, HashSet};

use fema_core::case::BcSpec;
use fema_core::constants::STEFAN_BOLTZMANN;
use fema_core::fem_input::FemInput;
use fema_core::mesh::Mesh;
use fema_fem::assembly::{ElementBuffer, element_residual};
use fema_fem::error::FemError;
use fema_fem::geometry::gather;
use fema_fem::integrate::face_set_geometry;
use fema_fem::quadrature::tri6;
use fema_fem::tri6_point;
use fema_post::summary::GroupHeatFlow;
use tracing::debug;

use crate::bcs::{group_of, thermal_loads};
use crate::convection::convection_face;
use crate::error::ThermalError;
use crate::model::{FaceBcKind, ThermalModel, radiation_face_emissivity, resolve_bc_faces};
use crate::radiation::{linearized_radiation_load, radiation_face};
use crate::steady::{push_row_major, push_tet_conductivity};

/// What a thermal BC contributes to the boundary heat-flow accounting.
enum ThermalBcKind {
    /// Prescribed temperature: reaction flow from the conduction residual.
    FixedTemperature,
    /// Applied surface flux density `q` [W/m²], positive into the body.
    HeatFlux(f64),
    /// Convection: film coefficient `h` [W/(m²·K)] and ambient `T∞` [K].
    Convection { h: f64, t_amb: f64 },
    /// Radiation: per-triangle emissivity (aligned with the entry's `tris`,
    /// resolved from the BC value or each face's owning-tet material) and
    /// ambient temperature [K].
    Radiation { eps: Vec<f64>, t_amb: f64 },
}

impl ThermalBcKind {
    /// The contracts §11 `bc_type` name.
    fn bc_type(&self) -> &'static str {
        match self {
            Self::FixedTemperature => "fixed_temperature",
            Self::HeatFlux(_) => "heat_flux",
            Self::Convection { .. } => "convection",
            Self::Radiation { .. } => "radiation",
        }
    }
}

/// One thermal BC entry resolved against the mesh, in case order.
struct ThermalBcEntry {
    group: String,
    tris: Vec<u32>,
    nodes: Vec<u32>,
    kind: ThermalBcKind,
}

/// Boundary heat flow [W] per thermal BC group (contracts §11).
///
/// `t` holds the nodal temperatures [K] (thermal DOF = node, length
/// `mesh.n_nodes()`). Positive `watts` = heat **leaving** the body. Returns
/// one [`GroupHeatFlow`] per thermal BC entry of the case, in case order.
///
/// # Errors
/// [`ThermalError::LengthMismatch`] when `t` has the wrong length;
/// [`ThermalError::Group`] / [`ThermalError::InvalidBc`] when a BC group
/// cannot be resolved (or a radiation BC without emissivity cannot inherit
/// the material value); [`ThermalError::Fem`] from the conductivity element
/// routine.
pub fn boundary_heat_flows(
    input: &FemInput,
    model: &ThermalModel,
    t: &[f64],
) -> Result<Vec<GroupHeatFlow>, ThermalError> {
    let mesh = input.mesh;
    if t.len() != mesh.n_nodes() {
        return Err(ThermalError::LengthMismatch {
            field: "temperature",
            expected: mesh.n_nodes(),
            got: t.len(),
        });
    }

    // ---- Resolve the thermal BCs in case order.
    let mut entries: Vec<ThermalBcEntry> = Vec::new();
    for (index, bc) in input.case.bcs.iter().enumerate() {
        let path = || format!("bc[{index}].group");
        match bc {
            BcSpec::Temperature { group, .. } => {
                let resolved = group_of(input, group, path())?;
                entries.push(ThermalBcEntry {
                    group: group.clone(),
                    tris: resolved.tris.clone(),
                    nodes: resolved.nodes.clone(),
                    kind: ThermalBcKind::FixedTemperature,
                });
            }
            BcSpec::HeatFlux { group, flux } => {
                let resolved = group_of(input, group, path())?;
                entries.push(ThermalBcEntry {
                    group: group.clone(),
                    tris: resolved.tris.clone(),
                    nodes: resolved.nodes.clone(),
                    kind: ThermalBcKind::HeatFlux(*flux),
                });
            }
            BcSpec::Convection { group, h, ambient } => {
                let resolved = group_of(input, group, path())?;
                entries.push(ThermalBcEntry {
                    group: group.clone(),
                    tris: resolved.tris.clone(),
                    nodes: resolved.nodes.clone(),
                    kind: ThermalBcKind::Convection {
                        h: *h,
                        t_amb: *ambient,
                    },
                });
            }
            BcSpec::Radiation {
                group,
                emissivity,
                ambient,
            } => {
                let resolved = group_of(input, group, path())?;
                let eps = resolved
                    .tris
                    .iter()
                    .map(|&tri| radiation_face_emissivity(input, group, tri, *emissivity))
                    .collect::<Result<Vec<_>, _>>()?;
                entries.push(ThermalBcEntry {
                    group: group.clone(),
                    tris: resolved.tris.clone(),
                    nodes: resolved.nodes.clone(),
                    kind: ThermalBcKind::Radiation {
                        eps,
                        t_amb: *ambient,
                    },
                });
            }
            _ => {}
        }
    }
    if entries.is_empty() {
        return Ok(Vec::new());
    }

    // ---- Face ownership: the first thermal BC covering a triangle owns it
    // (overlaps are a validation error; here nothing is double-counted).
    let mut owner: HashMap<u32, usize> = HashMap::new();
    for (entry_index, entry) in entries.iter().enumerate() {
        for &tri in &entry.tris {
            owner.entry(tri).or_insert(entry_index);
        }
    }

    // ---- Full steady outflow residual `F(T)` assembled once if any
    // fixed-temperature BC needs it: conduction over the tets, `K_c·T − f_c`
    // over convection faces, `r_rad(T)` over radiation faces, then minus the
    // applied loads (`thermal_loads`).
    let needs_reaction = entries
        .iter()
        .any(|entry| matches!(entry.kind, ThermalBcKind::FixedTemperature));
    let reaction: Option<Vec<f64>> = if needs_reaction {
        let bc_faces = resolve_bc_faces(input)?;
        let conv_faces: Vec<_> = bc_faces
            .iter()
            .filter(|face| matches!(face.kind, FaceBcKind::Convection { .. }))
            .collect();
        let rad_faces: Vec<_> = bc_faces
            .iter()
            .filter(|face| matches!(face.kind, FaceBcKind::Radiation { .. }))
            .collect();
        let n_tets = mesh.n_tets();
        let n_conv = conv_faces.len();
        let n_elems = n_tets + conv_faces.len() + rad_faces.len();
        let closure = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e < n_tets {
                return push_tet_conductivity(
                    e,
                    buf,
                    mesh,
                    &input.materials.tet_material,
                    &model.k_tensors,
                );
            }
            let face_index = e - n_tets;
            let face = if face_index < n_conv {
                &conv_faces[face_index]
            } else {
                &rad_faces[face_index - n_conv]
            };
            let conn = &mesh.tris[face.tri as usize];
            buf.dofs.extend(conn.iter().map(|&node| node as usize));
            match face.kind {
                FaceBcKind::Convection { h, t_amb } => {
                    let coords = gather(&mesh.nodes, conn);
                    let contrib = convection_face(&coords, h, t_amb);
                    push_row_major(buf, &contrib.k_face);
                    buf.fe.extend_from_slice(&contrib.f_face);
                }
                FaceBcKind::Radiation { eps, t_amb } => {
                    let coords = gather(&mesh.nodes, conn);
                    let t_nodes = conn.map(|node| t[node as usize]);
                    let (r_face, j_face) = radiation_face(&coords, &t_nodes, eps, t_amb);
                    // Element load `J·T − r_face`, so the assembled residual
                    // is `J·T − (J·T − r_face) = r_face` exactly.
                    push_row_major(buf, &j_face);
                    let fe = linearized_radiation_load(&t_nodes, &r_face, &j_face);
                    buf.fe.extend_from_slice(&fe);
                }
            }
            Ok(())
        };
        let mut residual =
            element_residual(mesh.n_nodes(), n_elems, &closure, t).map_err(ThermalError::from)?;
        let loads = thermal_loads(input, model)?;
        for (slot, &load) in residual.iter_mut().zip(&loads) {
            *slot -= load;
        }
        Some(residual)
    } else {
        None
    };

    // ---- Per-BC flow, in case order.
    let mut claimed_nodes: HashSet<u32> = HashSet::new();
    let mut flows = Vec::with_capacity(entries.len());
    for (entry_index, entry) in entries.iter().enumerate() {
        let owned_tris = || {
            entry
                .tris
                .iter()
                .copied()
                .filter(|tri| owner.get(tri) == Some(&entry_index))
        };

        let watts = match &entry.kind {
            ThermalBcKind::FixedTemperature => {
                let r = reaction
                    .as_ref()
                    .expect("the outflow residual is assembled for fixed-temperature BCs");
                let mut sum = 0.0;
                for &node in &entry.nodes {
                    if claimed_nodes.insert(node) {
                        sum += r[node as usize];
                    }
                }
                // Positive residual = heat entering the body at the
                // prescribed nodes; leaving is its negative.
                -sum
            }
            ThermalBcKind::HeatFlux(flux) => {
                let tris: Vec<u32> = owned_tris().collect();
                -*flux * face_set_geometry(mesh, &tris).area
            }
            ThermalBcKind::Convection { h, t_amb } => {
                let mut total = 0.0;
                for tri in owned_tris() {
                    total += face_t_integral(mesh, tri, t, |t_face| h * (t_face - t_amb));
                }
                total
            }
            ThermalBcKind::Radiation { eps, t_amb } => {
                let mut total = 0.0;
                for (&tri, &eps) in entry.tris.iter().zip(eps) {
                    if owner.get(&tri) != Some(&entry_index) {
                        continue;
                    }
                    total += face_t_integral(mesh, tri, t, |t_face| {
                        eps * STEFAN_BOLTZMANN * (t_face.powi(4) - t_amb.powi(4))
                    });
                }
                total
            }
        };

        debug!(
            bc = entry_index,
            group = %entry.group,
            bc_type = entry.kind.bc_type(),
            watts = %watts,
            "boundary heat flow"
        );
        flows.push(GroupHeatFlow {
            group: entry.group.clone(),
            bc_type: entry.kind.bc_type().to_owned(),
            watts,
        });
    }

    Ok(flows)
}

/// Integrates `f(T)` over one Tri6 face, `T` interpolated from its six
/// nodal temperatures with the degree-4 `tri6` rule (contracts §9.1).
fn face_t_integral(mesh: &Mesh, tri: u32, t: &[f64], f: impl Fn(f64) -> f64) -> f64 {
    let conn = &mesh.tris[tri as usize];
    let coords = gather(&mesh.nodes, conn);
    let t_nodes = conn.map(|node| t[node as usize]);
    let rule = tri6();
    let mut total = 0.0;
    for (point, &weight) in rule.points.iter().zip(&rule.weights) {
        let p = tri6_point(&coords, *point);
        let t_face: f64 = p.n.iter().zip(&t_nodes).map(|(n_i, t_i)| n_i * t_i).sum();
        total += weight * p.da * f(t_face);
    }
    total
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::{ElementMaterials, ResolvedMaterial};
    use fema_core::case::{BcSpec, LoadSpec};
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Conductivity, Material, MaterialSource};
    use fema_core::progress::RunContext;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case, volume_group};

    use super::*;
    use crate::solve_steady;

    /// A conducting material resolved for every tet.
    fn conducting(k: f64) -> ResolvedMaterial {
        ResolvedMaterial {
            material: Material {
                name: "steel".to_owned(),
                description: None,
                density: Some(7850.0),
                elastic: None,
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Isotropic(k)),
                specific_heat: Some(450.0),
                emissivity: None,
            },
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    /// Bundles a box mesh, groups, a `thermal.steady` case and a conducting
    /// material table into a [`FemInput`].
    fn thermal_input(
        spec: BoxMeshSpec,
        groups: &[(&str, GroupDef)],
        bcs: Vec<BcSpec>,
        loads: Vec<LoadSpec>,
        k: f64,
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(box_mesh(&spec)));
        let defs: BTreeMap<String, GroupDef> = groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "heat_flow_test",
            defs,
            vec![conductor_material("steel", Vec::new(), k, 450.0, 7850.0)],
            bcs,
            loads,
        )));
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![conducting(k)],
            tet_material: vec![0; mesh.n_tets()],
        }));
        FemInput::new(case, mesh, groups, materials)
    }

    /// Solves the steady case and returns `(t, flows)`.
    fn solve_and_measure(input: &FemInput) -> (Vec<f64>, Vec<GroupHeatFlow>) {
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(input, &ctx).expect("steady solve");
        let flows =
            boundary_heat_flows(input, &model, &solution.temperature).expect("boundary heat flows");
        (solution.temperature, flows)
    }

    /// Sum of the flows whose `bc_type` is `kind`.
    fn watts_of(flows: &[GroupHeatFlow], kind: &str) -> f64 {
        flows
            .iter()
            .filter(|flow| flow.bc_type == kind)
            .map(|flow| flow.watts)
            .sum()
    }

    /// Acceptance (1): slab with fixed temperatures on both faces + uniform
    /// volume heat — the flow out of the two faces sums to `Q·V` within
    /// 0.5 % and is split by position (the colder face removes more).
    #[test]
    fn slab_with_volume_heat_balances_and_splits_by_position() {
        const K: f64 = 50.0;
        // Strong enough generation that the interior maximum exceeds both
        // face temperatures (Q > 2·k·ΔT/L² = 1e6 W/m³), so both faces remove
        // heat; the colder face removes more (45 000 vs 155 000-like split).
        const Q: f64 = 2.0e6; // W/m³
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
            },
            &[
                ("hot_face", face_group(&[face::XMIN])),
                ("cold_face", face_group(&[face::XMAX])),
                ("body", volume_group(&[1])),
            ],
            vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 450.0,
                },
                BcSpec::Temperature {
                    group: "cold_face".to_owned(),
                    value: 350.0,
                },
            ],
            vec![LoadSpec::VolumeHeat {
                group: "body".to_owned(),
                power_density: Q,
            }],
            K,
        );
        let (_, flows) = solve_and_measure(&input);

        assert_eq!(flows.len(), 2, "one flow per thermal BC");
        assert_eq!(flows[0].group, "hot_face");
        assert_eq!(flows[1].group, "cold_face");
        assert!(flows.iter().all(|f| f.bc_type == "fixed_temperature"));

        let hot = flows[0].watts;
        let cold = flows[1].watts;
        // The volume is 0.1 m³, so Q·V = 200 000 W must leave the body
        // through the two faces (50 000 at the 450 K face, 150 000 at the
        // 350 K face for the exact quadratic profile).
        let generated = Q * 0.1;
        assert_relative_eq!(hot + cold, generated, max_relative = 0.005);
        assert!(
            hot > 0.0 && cold > hot,
            "both faces remove heat; the colder one removes more (hot {hot}, cold {cold})"
        );
    }

    /// Acceptance (2)+(4): a block heated through a fixed-temperature face
    /// and cooled by convection — convection watts = −fixed-T watts within
    /// 0.5 %, and a hot body losing heat to ambient has **positive**
    /// (leaving) convection watts.
    #[test]
    fn convection_equals_minus_fixed_temperature_flow() {
        const K: f64 = 50.0;
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
            },
            &[
                ("hot_face", face_group(&[face::XMIN])),
                ("open_face", face_group(&[face::XMAX])),
            ],
            vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 400.0,
                },
                BcSpec::Convection {
                    group: "open_face".to_owned(),
                    h: 100.0,
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            K,
        );
        let (_, flows) = solve_and_measure(&input);

        assert_eq!(flows.len(), 2);
        let fixed = watts_of(&flows, "fixed_temperature");
        let convection = watts_of(&flows, "convection");
        assert!(
            convection > 0.0,
            "hot body losing heat to ambient: convection watts must be positive (got {convection})"
        );
        assert!(
            fixed < 0.0,
            "the fixed-temperature face supplies heat: negative leaving (got {fixed})"
        );
        assert_relative_eq!(convection, -fixed, max_relative = 0.005);
    }

    /// Acceptance (3): radiation cooling case — the energy balance between
    /// the fixed-temperature and radiation groups holds within 1 %.
    #[test]
    fn radiation_balances_the_fixed_temperature_flow() {
        const K: f64 = 50.0;
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[
                ("hot_face", face_group(&[face::XMIN])),
                (
                    "free_faces",
                    face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
                ),
            ],
            vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 500.0,
                },
                BcSpec::Radiation {
                    group: "free_faces".to_owned(),
                    emissivity: Some(0.8),
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            K,
        );
        let (_, flows) = solve_and_measure(&input);

        let fixed = watts_of(&flows, "fixed_temperature");
        let radiation = watts_of(&flows, "radiation");
        assert!(radiation > 0.0, "radiation leaves the hot body");
        assert!(fixed < 0.0, "the fixed face supplies the heat");
        assert_relative_eq!(radiation, -fixed, max_relative = 0.01);
    }

    /// An applied heat flux (`q > 0` into the body) reports `−q·A` as the
    /// leaving flow, and a mixed case balances: flux + fixed-temperature
    /// flows sum to zero when there are no sources.
    #[test]
    fn heat_flux_is_reported_as_entering_negative_leaving() {
        const K: f64 = 50.0;
        const Q: f64 = 5.0e4; // W/m² into the body through the XMIN face
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
            },
            &[
                ("inlet", face_group(&[face::XMIN])),
                ("sink", face_group(&[face::XMAX])),
            ],
            vec![
                BcSpec::HeatFlux {
                    group: "inlet".to_owned(),
                    flux: Q,
                },
                BcSpec::Temperature {
                    group: "sink".to_owned(),
                    value: 350.0,
                },
            ],
            Vec::new(),
            K,
        );
        let (_, flows) = solve_and_measure(&input);

        assert_eq!(flows.len(), 2);
        let flux = flows
            .iter()
            .find(|f| f.bc_type == "heat_flux")
            .expect("flux entry");
        let fixed = flows
            .iter()
            .find(|f| f.bc_type == "fixed_temperature")
            .expect("fixed entry");
        // XMIN face area = 1 m², so the applied power is Q·1 = 50 000 W into
        // the body: leaving = −50 000 W.
        assert_relative_eq!(flux.watts, -Q, max_relative = 1.0e-12);
        assert_relative_eq!(fixed.watts, Q, max_relative = 0.005);
    }

    /// One entry per thermal BC in case order; non-thermal BCs are skipped;
    /// a wrong `t` length is rejected with the field name.
    #[test]
    fn entries_follow_case_order_and_skip_non_thermal_bcs() {
        const K: f64 = 50.0;
        let mut input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
            },
            &[
                ("hot_face", face_group(&[face::XMIN])),
                ("open_face", face_group(&[face::XMAX])),
            ],
            vec![
                BcSpec::Fixed {
                    group: "hot_face".to_owned(),
                },
                BcSpec::Convection {
                    group: "open_face".to_owned(),
                    h: 100.0,
                    ambient: 300.0,
                },
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 400.0,
                },
            ],
            Vec::new(),
            K,
        );
        // A structural BC in front of the thermal ones must not produce a
        // flow.
        let _ = &mut input;
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(&input, &ctx).expect("steady solve");
        let flows = boundary_heat_flows(&input, &model, &solution.temperature).expect("heat flows");
        assert_eq!(flows.len(), 2, "only the two thermal BCs");
        assert_eq!(flows[0].group, "open_face");
        assert_eq!(flows[0].bc_type, "convection");
        assert_eq!(flows[1].group, "hot_face");
        assert_eq!(flows[1].bc_type, "fixed_temperature");

        let err = boundary_heat_flows(&input, &model, &[300.0]).expect_err("wrong length");
        assert!(matches!(
            err,
            ThermalError::LengthMismatch {
                field: "temperature",
                ..
            }
        ));
    }

    /// A radiation BC group spanning two materials resolves each face's
    /// emissivity from its owning tet: the solver and the heat-flow face
    /// integrals agree per triangle and the fixed-temperature flow balances
    /// the radiation loss. An explicit BC emissivity overrides every face.
    #[test]
    fn mixed_material_radiation_group_resolves_per_face_and_balances() {
        fn material(name: &str, eps: f64, index: usize) -> ResolvedMaterial {
            ResolvedMaterial {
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
                source: MaterialSource::Inline,
                assignment_index: index,
            }
        }

        let make_input = |emissivity: Option<f64>| -> FemInput<'static> {
            let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 1.0, 1.0],
                divisions: [2, 1, 1],
            })));
            let defs: BTreeMap<String, GroupDef> = BTreeMap::from([
                ("hot_face".to_owned(), face_group(&[face::YMIN])),
                ("x_faces".to_owned(), face_group(&[face::XMIN, face::XMAX])),
            ]);
            let groups = Box::leak(Box::new(
                resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
            ));
            let bcs = vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 500.0,
                },
                BcSpec::Radiation {
                    group: "x_faces".to_owned(),
                    emissivity,
                    ambient: 300.0,
                },
            ];
            let case = Box::leak(Box::new(thermal_steady_case(
                "mixed_rad",
                defs,
                Vec::new(),
                bcs,
                Vec::new(),
            )));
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
                materials: vec![material("low", 0.2, 0), material("high", 0.8, 1)],
                tet_material,
            }));
            FemInput::new(case, mesh, groups, materials)
        };

        // Material emissivity: each face's own ε (0.2 on xmin, 0.8 on xmax).
        let input = make_input(None);
        let (_, flows) = solve_and_measure(&input);
        let fixed = watts_of(&flows, "fixed_temperature");
        let radiation = watts_of(&flows, "radiation");
        assert!(radiation > 0.0, "hot body radiates to ambient");
        assert!(
            fixed < 0.0,
            "the hot fixed face supplies the radiation loss"
        );
        assert_relative_eq!(radiation, -fixed, max_relative = 0.01);

        // Explicit BC emissivity overrides all faces with the same value.
        let input = make_input(Some(0.3));
        let faces = resolve_bc_faces(&input).expect("explicit emissivity resolves");
        assert!(!faces.is_empty());
        for face in &faces {
            assert!(matches!(
                face.kind,
                FaceBcKind::Radiation { eps, .. } if (eps - 0.3).abs() < 1.0e-15
            ));
        }
        let (_, flows) = solve_and_measure(&input);
        let fixed = watts_of(&flows, "fixed_temperature");
        let radiation = watts_of(&flows, "radiation");
        assert!(radiation > 0.0);
        assert!(fixed < 0.0);
        assert_relative_eq!(radiation, -fixed, max_relative = 0.01);
    }

    /// Overlapping convection + radiation on the same faces (validation
    /// rejects this; constructed directly here): the first BC in case order
    /// wins deterministically, the later radiation entry owns no faces, the
    /// solver stays linear and the reported flows still balance.
    #[test]
    fn overlapping_convection_and_radiation_first_bc_wins_and_balances() {
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[
                ("hot_face", face_group(&[face::XMIN])),
                (
                    "walls",
                    face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
                ),
            ],
            vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 500.0,
                },
                BcSpec::Convection {
                    group: "walls".to_owned(),
                    h: 100.0,
                    ambient: 300.0,
                },
                BcSpec::Radiation {
                    group: "walls".to_owned(),
                    emissivity: Some(0.8),
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            50.0,
        );

        // Only the convection BC (index 1) owns the wall faces.
        let faces = resolve_bc_faces(&input).expect("deduped BC faces");
        assert!(!faces.is_empty());
        assert!(
            faces
                .iter()
                .all(|face| face.bc == 1 && matches!(face.kind, FaceBcKind::Convection { .. })),
            "radiation on the overlapping group must contribute no faces"
        );

        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(&input, &ctx).expect("deduped steady solve");
        assert_eq!(
            solution.newton_iterations, 0,
            "with radiation fully overridden the solve stays linear"
        );
        let flows = boundary_heat_flows(&input, &model, &solution.temperature).expect("heat flows");
        assert_eq!(flows.len(), 3, "one entry per thermal BC entry");
        assert_eq!(flows[0].bc_type, "fixed_temperature");
        assert_eq!(flows[1].bc_type, "convection");
        assert_eq!(flows[2].bc_type, "radiation");
        assert_eq!(flows[2].watts, 0.0, "overlapped radiation owns no faces");
        assert!(flows[1].watts > 0.0, "convection leaves the hot body");
        assert_relative_eq!(flows[0].watts, -flows[1].watts, max_relative = 0.005);
    }
}
