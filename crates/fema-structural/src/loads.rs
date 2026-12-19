//! Structural loads: force, pressure, gravity — task M1-14 (contracts §10).
//!
//! [`load_vector`] assembles the consistent nodal load vector (length
//! `model.dofmap.n_total()`, structural DOF numbering `dof = 3·node + comp`
//! plus virtual DOFs) from the case's structural loads:
//!
//! * **`force { group, vector }`** — the *total* force [N], spread uniformly:
//!   by area over the group's faces (traction `t = F/A`), per length along
//!   the group's Line3s (`F/L`) for edge-only groups, or `F/n` at each point
//!   node for vertex-only groups. A group with faces, edges *and* vertices
//!   uses the first non-empty kind in that order (faces → edges → vertices).
//! * **`pressure { group, value }`** — [Pa]; positive pushes **into** the
//!   surface: `t = −p · n_out` (§5).
//! * **`gravity { vector }`** — acceleration [m/s²]; body force density
//!   `ρ·a` on every tetrahedron. A material without density fails with
//!   [`StructuralError::MissingProperty`].
//! * **`remote`** with `coupling = "distributing"` (RBE3-style, task M2-08)
//!   — an *equivalent linear traction* over the group's faces (decision D9):
//!   `t(x) = F/A + (J⁻¹M)×(x−s)` about the patch centroid `s`, which
//!   reproduces the total force `F` and the moment `M` about the remote
//!   point exactly. Degenerate groups (zero area or a singular area-inertia
//!   tensor) fail with [`StructuralError::DegenerateRemoteGroup`]; a group
//!   spanning several disjoint patches draws a `tracing::warn!`. See
//!   [`crate::rbe3`] for the derivation.
//! * **`remote`** with `coupling = "rigid"` (RBE2-style, task M2-09) — the
//!   group's nodes are tied to six virtual reference-point DOFs by
//!   `build_model`; here the total force `F` and moment `M_c` about the remote
//!   point are converted to equivalent nodal forces on the coupled nodes with
//!   the same rigid kinematics ([`crate::rbe2::rbe2_loads`]), so
//!   `DofMap::reduce_vector` maps them exactly onto the virtual DOFs (a pure
//!   moment has zero net force on the face). A degenerate group (fewer than
//!   three non-collinear nodes) fails with [`StructuralError::Invalid`].
//! * Thermal loads (`volume_heat`, `surface_heat`) are ignored here — the
//!   thermal solver handles them.
//!
//! Surface loads use the degree-4 Tri6 rule and volume loads the degree-5
//! tet14 rule via `fema_fem::integrate` (M1-09), so the sum of the nodal
//! forces of each load equals its total (force, `p·A`, or `ρ·a·V`).
//!
//! [`structural_mass`] computes Σρ·V over all tetrahedra (`None` when any
//! material lacks a density), e.g. for reporting or modal participation.

use fema_core::case::{Coupling, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::math::{norm, scale};
use fema_core::mesh::Mesh;
use fema_fem::integrate::{
    LINE3_GAUSS_POINTS, LINE3_GAUSS_WEIGHTS, add_line_vector_load, add_surface_vector_load,
    add_volume_vector_load, face_set_geometry,
};
use fema_fem::{gather, tet10_volume};
use tracing::debug;

use crate::constitutive::tet_material;
use crate::error::StructuralError;
use crate::model::StructuralModel;
use crate::rbe2;
use crate::rbe3;

/// Assembles the global nodal load vector of the case's structural loads
/// (contracts §10).
///
/// The vector has length `model.dofmap.n_total()`: the physical structural
/// DOFs (`dof = 3·node + comp`) followed by the virtual DOFs of remote
/// couplings (which no non-remote load ever touches). Loads accumulate in
/// case order; see the [module docs](self) for the per-load semantics and
/// sign conventions. Every applied load logs its total nodal force with
/// `debug!`.
///
/// # Errors
/// [`StructuralError::Group`] for an unknown load group;
/// [`StructuralError::Invalid`] when a load's group selects nothing the load
/// can act on (e.g. pressure on a face-free group, or a force group whose
/// faces have zero total area); [`StructuralError::MissingProperty`] when a
/// gravity load meets a material without density;
/// [`StructuralError::DegenerateRemoteGroup`] for a degenerate distributing
/// remote group; [`StructuralError::Invalid`] for a rigid remote group that
/// does not span the six rigid-body motions; [`StructuralError::Fem`] when a
/// tetrahedron cannot be integrated.
pub fn load_vector(input: &FemInput, model: &StructuralModel) -> Result<Vec<f64>, StructuralError> {
    let n_total = model.dofmap.n_total();
    let mut f = vec![0.0; n_total];
    // Scratch buffer for one load at a time, so the debug! totals are
    // per-load (the sum of that load's nodal forces), not cumulative.
    let mut contribution = vec![0.0; n_total];

    for (index, load) in input.case.loads.iter().enumerate() {
        contribution.fill(0.0);
        match load {
            LoadSpec::Force { group, vector } => {
                add_force(input, index, group, *vector, &mut contribution)?;
            }
            LoadSpec::Pressure { group, value } => {
                add_pressure(input, index, group, *value, &mut contribution)?;
            }
            LoadSpec::Gravity { vector } => {
                add_gravity(input, index, *vector, &mut contribution)?;
            }
            // Dispatch point for remote loads. `distributing` is the
            // RBE3-style equivalent linear traction (task M2-08, rbe3.rs);
            // `rigid` is the RBE2 master–slave coupling of task M2-09
            // (rbe2.rs / apply_rigid_couplings): equivalent nodal forces on
            // the coupled face nodes reduce onto the virtual reference DOFs.
            LoadSpec::Remote {
                group,
                point,
                force,
                moment,
                coupling,
            } => match coupling {
                Coupling::Distributing => {
                    rbe3::add_distributing(
                        input,
                        index,
                        group,
                        *point,
                        *force,
                        *moment,
                        &mut contribution,
                    )?;
                }
                Coupling::Rigid => {
                    let resolved = input.groups.get(group)?;
                    let nodal = rbe2::rbe2_loads(
                        &input.mesh.nodes,
                        &resolved.nodes,
                        *point,
                        *force,
                        *moment,
                    )
                    .map_err(|err| {
                        StructuralError::Invalid(format!(
                            "load[{index}] (remote, rigid, group '{group}'): {err}"
                        ))
                    })?;
                    for (&node, load) in resolved.nodes.iter().zip(&nodal) {
                        let base = 3 * node as usize;
                        for (c, value) in load.iter().enumerate() {
                            contribution[base + c] += value;
                        }
                    }
                }
            },
            // Thermal loads belong to the thermal solver.
            LoadSpec::VolumeHeat { .. } | LoadSpec::SurfaceHeat { .. } => continue,
        }

        let [fx, fy, fz] = nodal_total(&contribution, input.mesh.n_nodes());
        if let Some(group) = load.group() {
            debug!(
                load = index,
                kind = load.type_name(),
                group,
                fx,
                fy,
                fz,
                "structural load applied (total nodal force [N])"
            );
        } else {
            debug!(
                load = index,
                kind = load.type_name(),
                fx,
                fy,
                fz,
                "structural load applied (total nodal force [N])"
            );
        }

        for (f_i, contribution_i) in f.iter_mut().zip(&contribution) {
            *f_i += contribution_i;
        }
    }

    Ok(f)
}

/// Total structural mass Σρ·V over all tetrahedra [kg] (contracts §10).
///
/// Returns `Ok(None)` when any tetrahedron's material has no density (mass
/// is then not computable without guessing), and the mass otherwise.
/// Virtual DOFs and loads play no role: this is a pure mesh + material
/// quantity.
///
/// # Errors
/// [`StructuralError::Invalid`] when the material table does not cover every
/// tetrahedron (a resolved [`FemInput`] always does — this is defensive);
/// [`StructuralError::Fem`] when a tetrahedron cannot be integrated.
pub fn structural_mass(input: &FemInput) -> Result<Option<f64>, StructuralError> {
    let mesh = input.mesh;
    let mut mass = 0.0;
    for tet in 0..mesh.n_tets() {
        let (_, resolved) =
            tet_material(input.materials, tet).map_err(|err| err.into_structural())?;
        let Some(density) = resolved.material.density else {
            return Ok(None);
        };
        let coords = gather(&mesh.nodes, &mesh.tets[tet]);
        let volume = tet10_volume(&coords).map_err(|err| err.at_elem(tet as u32))?;
        mass += density * volume;
    }
    Ok(Some(mass))
}

/// Spreads a total force over a group: by area over faces, per length over
/// edges, or equally over point nodes (module docs).
fn add_force(
    input: &FemInput,
    index: usize,
    group: &str,
    force: Vec3,
    f: &mut [f64],
) -> Result<(), StructuralError> {
    let mesh = input.mesh;
    let resolved = input.groups.get(group)?;

    if !resolved.tris.is_empty() {
        // Total force spread uniformly by area: traction t = F/A [Pa].
        let area = face_set_geometry(mesh, &resolved.tris).area;
        require_area(index, "force", group, area)?;
        let traction = scale(force, 1.0 / area);
        add_surface_vector_load(mesh, &resolved.tris, &|_, _| traction, f);
    } else if !resolved.lines.is_empty() {
        // Edge-only group: spread per unit length, q = F/L [N/m].
        let length = lines_total_length(mesh, &resolved.lines);
        if length == 0.0 {
            return Err(StructuralError::Invalid(format!(
                "load[{index}] (force): group '{group}' selects {} edge(s) \
                 with zero total length (missing or degenerate); a total force \
                 cannot be spread over them",
                resolved.lines.len()
            )));
        }
        let per_length = scale(force, 1.0 / length);
        add_line_vector_load(mesh, &resolved.lines, per_length, f);
    } else if !resolved.points.is_empty() {
        // Vertex-only group: F/n applied at each point node.
        let share = scale(force, 1.0 / resolved.points.len() as f64);
        for &point in &resolved.points {
            let dof = 3 * mesh.points[point as usize] as usize;
            for (c, value) in share.iter().enumerate() {
                f[dof + c] += value;
            }
        }
    } else {
        return Err(StructuralError::Invalid(format!(
            "load[{index}] (force): group '{group}' selects no faces, edges or \
             vertices; a total force can only be spread over faces, edges or \
             point vertices"
        )));
    }
    Ok(())
}

/// Applies a pressure `t = −p·n_out` over a group's faces (positive `p`
/// pushes into the body, contracts §5).
fn add_pressure(
    input: &FemInput,
    index: usize,
    group: &str,
    pressure: f64,
    f: &mut [f64],
) -> Result<(), StructuralError> {
    let mesh = input.mesh;
    let resolved = input.groups.get(group)?;
    if resolved.tris.is_empty() {
        return Err(StructuralError::Invalid(format!(
            "load[{index}] (pressure): group '{group}' selects no faces; \
             pressure is a surface load and needs a face group"
        )));
    }
    let area = face_set_geometry(mesh, &resolved.tris).area;
    require_area(index, "pressure", group, area)?;
    add_surface_vector_load(mesh, &resolved.tris, &|_, n_out| scale(n_out, -pressure), f);
    Ok(())
}

/// Applies `ρ·a` as a body force density on every tetrahedron. Densities are
/// resolved up front (per element) because the integrator callback cannot
/// return errors.
fn add_gravity(
    input: &FemInput,
    index: usize,
    acceleration: Vec3,
    f: &mut [f64],
) -> Result<(), StructuralError> {
    let mesh = input.mesh;
    let mut densities = Vec::with_capacity(mesh.n_tets());
    for tet in 0..mesh.n_tets() {
        let (_, resolved) = tet_material(input.materials, tet)
            .map_err(|err| StructuralError::Invalid(format!("load[{index}] (gravity): {err}")))?;
        let Some(density) = resolved.material.density else {
            return Err(StructuralError::MissingProperty {
                material: resolved.material.name.clone(),
                property: "density",
                needed_for: "gravity load",
            });
        };
        densities.push(density);
    }

    let tets: Vec<u32> = (0..mesh.n_tets() as u32).collect();
    add_volume_vector_load(
        mesh,
        &tets,
        &|e, _| scale(acceleration, densities[e as usize]),
        f,
    )?;
    Ok(())
}

/// Fails with a case-path-naming error when a surface load's group has zero
/// total face area.
fn require_area(index: usize, kind: &str, group: &str, area: f64) -> Result<(), StructuralError> {
    if area > 0.0 {
        Ok(())
    } else {
        Err(StructuralError::Invalid(format!(
            "load[{index}] ({kind}): group '{group}' has zero total face area \
             (its faces are missing or degenerate); a total {kind} cannot be \
             spread over it"
        )))
    }
}

/// Sum of the nodal force components over the physical DOFs
/// (`dof = 3·node + c`, `c ∈ {x, y, z}`), i.e. `[Σf_x, Σf_y, Σf_z]`.
fn nodal_total(f: &[f64], n_nodes: usize) -> [f64; 3] {
    let mut total = [0.0; 3];
    for node in 0..n_nodes {
        for (c, entry) in total.iter_mut().enumerate() {
            *entry += f[3 * node + c];
        }
    }
    total
}

/// Total length [m] of a set of Line3 elements (indices into `Mesh::lines`),
/// integrated with the same 3-point Gauss–Legendre rule that
/// `fema_fem::integrate::add_line_vector_load` uses for `dl`. Dividing a
/// total force by *this* length therefore makes the spread forces sum to
/// exactly the total, even for curved edges.
fn lines_total_length(mesh: &Mesh, lines: &[u32]) -> f64 {
    // The Line3 quadrature rule is imported from fema-fem (single source,
    // `integrate::LINE3_GAUSS_*`), not duplicated: exact F/L force totals
    // require both sides to integrate with the same rule.
    let mut length = 0.0;
    for &line in lines {
        let coords = gather(&mesh.nodes, &mesh.lines[line as usize]);
        for (&s, &w) in LINE3_GAUSS_POINTS.iter().zip(&LINE3_GAUSS_WEIGHTS) {
            // dN_i/ds for Line3, node order [end0 (s=−1), end1 (s=+1), mid
            // (s=0)] (contracts §2.1).
            let dn = [(2.0 * s - 1.0) / 2.0, (2.0 * s + 1.0) / 2.0, -2.0 * s];
            let mut dx_ds = [0.0; 3];
            for (i, &x) in coords.iter().enumerate() {
                for (dx, x_k) in dx_ds.iter_mut().zip(x) {
                    *dx += dn[i] * x_k;
                }
            }
            length += w * norm(dx_ds);
        }
    }
    length
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::resolve_materials;
    use fema_core::case::schema::{Coupling, MaterialAssignment};
    use fema_core::case::{LoadSpec, LoadSpec as L};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{ElasticModel, MaterialLibrary, MaterialRecord};
    use fema_core::math::{cross, sub};
    use fema_core::mesh::Mesh;
    use fema_fem::dofmap::{DofKind, DofMapBuilder};
    use fema_fem::pattern::SparsityPattern;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, steel, structural_case, volume_group};

    use super::*;
    use crate::constitutive::ElasticityTable;
    use crate::model::build_model;
    use crate::supports::SupportMap;

    /// Unit box [0,1]³ with 2×2×2 cells: 125 nodes, 375 structural DOFs,
    /// volume 1 m³, every box face 1 m², 12 edges of 1 m, 8 corner points.
    fn unit_box_mesh() -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })
    }

    /// An inline isotropic material assignment without a density (valid for
    /// statics, but a gravity load needs the density).
    fn density_free_material() -> MaterialAssignment {
        MaterialAssignment {
            name: "density_free".to_owned(),
            groups: Vec::new(),
            orientation: None,
            properties: MaterialRecord {
                model: Some(ElasticModel::Isotropic),
                youngs_modulus: Some(1.0e6),
                poisson_ratio: Some(0.3),
                ..MaterialRecord::default()
            },
        }
    }

    /// Bundles the unit box with a structural case into a [`FemInput`].
    /// Materials are resolved through `resolve_materials` (inline
    /// definitions, empty library), so gravity sees real densities.
    fn box_input(
        loads: Vec<LoadSpec>,
        group_defs: &[(&str, GroupDef)],
        materials: Vec<MaterialAssignment>,
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(unit_box_mesh()));
        let defs: BTreeMap<String, GroupDef> = group_defs
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(structural_case(
            "loads",
            defs,
            materials,
            vec![],
            loads,
        )));
        let library = MaterialLibrary::empty();
        let resolved = Box::leak(Box::new(
            resolve_materials(case, mesh, groups, &library)
                .expect("inline materials resolve without a library"),
        ));
        FemInput::new(case, mesh, groups, resolved)
    }

    /// A structural model with all 375 physical DOFs free (optionally 6
    /// virtual DOFs appended, as remote couplings would add). `load_vector`
    /// only reads the DOF map, so the remaining fields stay empty.
    fn free_model(n_virtual: usize) -> StructuralModel {
        let mut builder = DofMapBuilder::new(3 * 125);
        builder.add_virtual(n_virtual);
        StructuralModel {
            dofmap: builder.build().expect("all dofs free"),
            pattern: SparsityPattern {
                n: 0,
                col_ptr: vec![0],
                row_idx: Vec::new(),
            },
            elasticity: ElasticityTable { d: Vec::new() },
            supports: SupportMap::default(),
            remote: Vec::new(),
        }
    }

    /// Sum of the nodal force components over all physical DOFs.
    fn total(f: &[f64]) -> [f64; 3] {
        nodal_total(f, 125)
    }

    /// All 12 box edges (curve tags 1–12 in the testkit box mesher).
    fn all_edges() -> GroupDef {
        GroupDef {
            faces: Vec::new(),
            volumes: Vec::new(),
            edges: (1..=12).collect(),
            vertices: Vec::new(),
        }
    }

    /// All 8 box corners (vertex tags 1–8 in the testkit box mesher).
    fn all_corners() -> GroupDef {
        GroupDef {
            faces: Vec::new(),
            volumes: Vec::new(),
            edges: Vec::new(),
            vertices: (1..=8).collect(),
        }
    }

    const TOL: f64 = 1.0e-10;

    #[test]
    fn force_on_zmax_sums_to_total_force() {
        let input = box_input(
            vec![L::Force {
                group: "zmax".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let model = free_model(0);
        let f = load_vector(&input, &model).expect("force on zmax");

        assert_eq!(f.len(), 3 * input.mesh.n_nodes());
        let total = total(&f);
        // F is the *total* force: Σ f_z = −500 N regardless of the face area;
        // 1e-10 absolute: f64 summation over 375 entries round-off.
        assert_relative_eq!(total[2], -500.0, epsilon = TOL);
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);
    }

    #[test]
    fn force_load_vector_covers_virtual_dofs() {
        let input = box_input(
            vec![L::Force {
                group: "zmax".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let model = free_model(6);
        let f = load_vector(&input, &model).expect("force on zmax");

        // Physical dofs + 6 virtual dofs of a remote coupling; the virtual
        // ones stay untouched by non-remote loads.
        assert_eq!(f.len(), 3 * input.mesh.n_nodes() + 6);
        assert!(f[3 * input.mesh.n_nodes()..].iter().all(|&v| v == 0.0));
        assert_relative_eq!(total(&f)[2], -500.0, epsilon = TOL);
    }

    #[test]
    fn pressure_on_zmax_pushes_into_the_body() {
        let input = box_input(
            vec![L::Pressure {
                group: "zmax".to_owned(),
                value: 1.0e5,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("pressure on zmax");

        // t = −p·n_out with n_out = (0,0,+1) on ZMAX: total (0, 0, −p·A) =
        // −1e5 N over the 1 m² face. Relative tolerance on the large
        // component (1e-10 rel ≫ f64 round-off of the quadrature sums);
        // the lateral sums cancel to round-off, absolute 1e-9.
        let total = total(&f);
        assert_relative_eq!(total[2], -1.0e5, max_relative = TOL);
        assert_relative_eq!(total[0], 0.0, epsilon = 1.0e-9);
        assert_relative_eq!(total[1], 0.0, epsilon = 1.0e-9);
    }

    #[test]
    fn pressure_on_xmin_pushes_along_plus_x() {
        let input = box_input(
            vec![L::Pressure {
                group: "xmin".to_owned(),
                value: 1.0e5,
            }],
            &[("xmin", face_group(&[face::XMIN]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("pressure on xmin");

        // n_out = (−1,0,0) on XMIN ⇒ t = −p·n_out = (+p, 0, 0): the load
        // pushes into the body along +x.
        let total = total(&f);
        assert_relative_eq!(total[0], 1.0e5, max_relative = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = 1.0e-9);
        assert_relative_eq!(total[2], 0.0, epsilon = 1.0e-9);
    }

    #[test]
    fn gravity_loads_the_body_weight() {
        let input = box_input(
            vec![L::Gravity {
                vector: [0.0, 0.0, -9.81],
            }],
            &[("body", volume_group(&[1]))],
            vec![steel(Vec::new())], // ρ = 7850 kg/m³
        );
        let f = load_vector(&input, &free_model(0)).expect("gravity");

        let total = total(&f);
        // Σ f = ρ·a·V = 7850 · (−9.81) · 1 m³; relative tolerance: the sum
        // over 375 nodal values accumulates f64 round-off.
        assert_relative_eq!(total[2], -7850.0 * 9.81, max_relative = TOL);
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);

        // The mass of the same model: Σρ·V = 7850 kg.
        let mass = structural_mass(&input).expect("mass computable");
        assert_relative_eq!(mass.expect("density present"), 7850.0, max_relative = TOL);
    }

    #[test]
    fn gravity_without_density_reports_missing_property() {
        let input = box_input(
            vec![L::Gravity {
                vector: [0.0, 0.0, -9.81],
            }],
            &[("body", volume_group(&[1]))],
            vec![density_free_material()],
        );
        let error = load_vector(&input, &free_model(0)).expect_err("no density");
        assert!(
            matches!(
                &error,
                StructuralError::MissingProperty {
                    needed_for: "gravity load",
                    ..
                }
            ),
            "unexpected error: {error:?}"
        );
        let message = error.to_string();
        assert!(
            message.contains("density_free")
                && message.contains("density")
                && message.contains("gravity load"),
            "error must name material, property and purpose: {message}"
        );
    }

    #[test]
    fn structural_mass_is_none_without_density() {
        let input = box_input(
            vec![],
            &[("body", volume_group(&[1]))],
            vec![density_free_material()],
        );
        assert_eq!(structural_mass(&input).expect("no error"), None);
    }

    #[test]
    fn remote_rigid_load_reduces_to_virtual_force_and_moment() {
        // Rigid coupling on ZMAX: build_model ties the face nodes to 6 virtual
        // DOFs; load_vector distributes F/M_c as equivalent nodal forces whose
        // resultant is F and moment M_c about the remote point, and
        // DofMap::reduce_vector maps them exactly onto the virtual DOFs.
        let point = [0.5, 0.5, 1.5];
        let force = [100.0, -20.0, 60.0];
        let moment = [10.0, -5.0, 20.0];
        let input = box_input(
            vec![L::Remote {
                group: "zmax".to_owned(),
                point,
                force,
                moment,
                coupling: Coupling::Rigid,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let model = build_model(&input, false).expect("rigid model builds");
        assert_eq!(model.remote.len(), 1);
        let coupling = &model.remote[0];
        assert_eq!(coupling.load_index, 0);
        assert_eq!(coupling.group, "zmax");
        assert_eq!(coupling.point, point);
        assert_eq!(coupling.first_virtual_dof, 3 * input.mesh.n_nodes());
        assert_eq!(model.dofmap.n_total(), 3 * input.mesh.n_nodes() + 6);

        let f = load_vector(&input, &model).expect("rigid remote load");
        // The vector carries nodal loads on physical face DOFs; the virtual
        // entries stay zero until reduce_vector lands them on the masters.
        assert!(f[3 * input.mesh.n_nodes()..].iter().all(|&v| v == 0.0));

        // Physical nodal sum = F (relative tolerance 1e-9: 6x6 kinematic
        // solve round-off on a unit box face).
        let total_force = total(&f);
        let force_scale = norm(force).max(1.0);
        for (c, &want) in force.iter().enumerate() {
            assert_relative_eq!(total_force[c], want, epsilon = 1e-9 * force_scale);
        }
        let about = nodal_moment(input.mesh, &f, point);
        let moment_scale = norm(moment).max(1.0);
        for (c, &want) in moment.iter().enumerate() {
            assert_relative_eq!(about[c], want, epsilon = 1e-9 * moment_scale);
        }

        // Reduced generalized loads on the six virtual equations = [F; M_c].
        let reduced = model.dofmap.reduce_vector(&f);
        let mut virtual_eqs = Vec::with_capacity(6);
        for k in 0..6 {
            match model.dofmap.kind(coupling.first_virtual_dof + k) {
                DofKind::Free(eq) => virtual_eqs.push(*eq as usize),
                other => panic!("virtual dof {k} must be free, got {other:?}"),
            }
        }
        let expected = [
            force[0], force[1], force[2], moment[0], moment[1], moment[2],
        ];
        for (k, &want) in expected.iter().enumerate() {
            assert_relative_eq!(
                reduced[virtual_eqs[k]],
                want,
                epsilon = 1e-9 * want.abs().max(force_scale.max(moment_scale))
            );
        }
    }

    #[test]
    fn remote_rigid_pure_moment_has_zero_net_force() {
        let point = [0.5, 0.5, 1.5];
        let moment = [100.0, -40.0, 25.0];
        let input = box_input(
            vec![L::Remote {
                group: "zmax".to_owned(),
                point,
                force: [0.0; 3],
                moment,
                coupling: Coupling::Rigid,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let model = build_model(&input, false).expect("rigid model builds");
        let f = load_vector(&input, &model).expect("rigid pure moment");

        // Net force on the face vanishes to round-off. Scale |M|/L with the
        // unit-box face length L = 1 m and 1e-9 relative tolerance.
        let scale = 1e-9 * norm(moment);
        let total_force = total(&f);
        for &value in &total_force {
            assert_relative_eq!(value, 0.0, epsilon = scale);
        }
        // The moment about the remote point is reproduced.
        let about = nodal_moment(input.mesh, &f, point);
        for (&value, &want) in about.iter().zip(&moment) {
            assert_relative_eq!(value, want, epsilon = 1e-9 * norm(moment));
        }
    }

    #[test]
    fn two_disjoint_rigid_couplings_get_distinct_virtual_dofs_and_loads() {
        let point_zmax = [0.5, 0.5, 1.5];
        let point_zmin = [0.5, 0.5, -0.5];
        let force_zmax = [80.0, -10.0, 30.0];
        let moment_zmax = [4.0, -8.0, 12.0];
        let force_zmin = [-20.0, 15.0, -45.0];
        let moment_zmin = [-6.0, 3.0, 9.0];
        let input = box_input(
            vec![
                L::Remote {
                    group: "zmax".to_owned(),
                    point: point_zmax,
                    force: force_zmax,
                    moment: moment_zmax,
                    coupling: Coupling::Rigid,
                },
                L::Remote {
                    group: "zmin".to_owned(),
                    point: point_zmin,
                    force: force_zmin,
                    moment: moment_zmin,
                    coupling: Coupling::Rigid,
                },
            ],
            &[
                ("zmax", face_group(&[face::ZMAX])),
                ("zmin", face_group(&[face::ZMIN])),
            ],
            vec![steel(Vec::new())],
        );
        let model = build_model(&input, false).expect("two rigid couplings build");
        assert_eq!(model.remote.len(), 2);
        let n_physical = 3 * input.mesh.n_nodes();
        assert_eq!(model.remote[0].first_virtual_dof, n_physical);
        assert_eq!(model.remote[1].first_virtual_dof, n_physical + 6);
        assert_eq!(model.dofmap.n_total(), n_physical + 12);

        let f = load_vector(&input, &model).expect("both rigid loads apply");
        let total_force = total(&f);
        for c in 0..3 {
            assert_relative_eq!(
                total_force[c],
                force_zmax[c] + force_zmin[c],
                epsilon = 1e-9 * 100.0
            );
        }

        // Each coupling's reduced generalized load matches its own F/M.
        let reduced = model.dofmap.reduce_vector(&f);
        for (coupling, force, moment) in [
            (&model.remote[0], force_zmax, moment_zmax),
            (&model.remote[1], force_zmin, moment_zmin),
        ] {
            let expected = [
                force[0], force[1], force[2], moment[0], moment[1], moment[2],
            ];
            for (k, &want) in expected.iter().enumerate() {
                let DofKind::Free(eq) = model.dofmap.kind(coupling.first_virtual_dof + k) else {
                    panic!(
                        "virtual dof {} must be free",
                        coupling.first_virtual_dof + k
                    );
                };
                assert_relative_eq!(
                    reduced[*eq as usize],
                    want,
                    epsilon = 1e-9 * want.abs().max(100.0)
                );
            }
        }
    }

    /// The four corner loads of the box's ZMAX face (z = 1, x/y at a box
    /// corner), as `[f_x, f_y, f_z]` slices of the load vector.
    fn zmax_corner_loads(mesh: &Mesh, f: &[f64]) -> Vec<[f64; 3]> {
        let at = |v: f64, target: f64| (v - target).abs() < 1.0e-9;
        let mut loads = Vec::new();
        for (node, x) in mesh.nodes.iter().enumerate() {
            if at(x[2], 1.0) && (at(x[0], 0.0) || at(x[0], 1.0)) && (at(x[1], 0.0) || at(x[1], 1.0))
            {
                loads.push([f[3 * node], f[3 * node + 1], f[3 * node + 2]]);
            }
        }
        assert_eq!(loads.len(), 4, "the box face has 4 corner nodes");
        loads
    }

    #[test]
    fn remote_distributing_pure_force_is_uniform_and_sums_to_total() {
        let input = box_input(
            vec![L::Remote {
                group: "zmax".to_owned(),
                point: [0.5, 0.5, 1.5],
                force: [0.0, 0.0, -500.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let model = free_model(6);
        let f = load_vector(&input, &model).expect("remote distributing pure force");

        // Vector spans the physical DOFs + the 6 virtual ones; the virtual
        // range stays untouched (a *distributing* coupling adds no virtual
        // DOFs — only the rigid RBE2 coupling of M2-09 does).
        assert_eq!(f.len(), 3 * input.mesh.n_nodes() + 6);
        assert!(f[3 * input.mesh.n_nodes()..].iter().all(|&v| v == 0.0));

        // The traction is uniform (t = F/A, since the remote point lies on
        // the face-normal axis through the centroid, so the transferred
        // moment (c−s)×F vanishes), and the nodal loads of the flat face
        // are symmetric: the 4 corner loads are equal (and zero on a flat
        // straight-sided face — quadratic shape functions integrate to zero
        // at corners; absolute 1e-12 leaves only quadrature round-off).
        let corners = zmax_corner_loads(input.mesh, &f);
        for corner in &corners {
            for (load, first) in corner.iter().zip(corners[0]) {
                assert_relative_eq!(*load, first, epsilon = 1.0e-12);
            }
        }
        for &load in &corners[0] {
            assert_relative_eq!(load, 0.0, epsilon = 1.0e-12);
        }

        // Σ nodal forces = ∫ t dA = F exactly (the degree-4 Tri6 rule
        // integrates the constant traction exactly; relative 1e-10 ≫ f64
        // round-off of the sums).
        let total = total(&f);
        assert_relative_eq!(total[2], -500.0, max_relative = 1.0e-10);
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);

        // The equivalent system reproduces the user's moment about the
        // remote point exactly — here M_c = 0 (a pure force through c has
        // no moment about c). Nodal moment sum over all nodes; absolute
        // epsilon 1e-9 · (|F|·|c−s|) covers the round-off of the ~500 N
        // nodal forces.
        let moment = nodal_moment(input.mesh, &f, [0.5, 0.5, 1.5]);
        for &value in &moment {
            assert_relative_eq!(value, 0.0, epsilon = 1.0e-9 * 250.0);
        }
    }

    #[test]
    fn remote_distributing_force_line_passes_through_the_remote_point() {
        // A lateral pure force at a remote point above the face: the
        // equivalent traction's resultant acts along the line through c
        // (moment about c = M_c = 0), which tilts the face load — the
        // RBE3 distributing behaviour. The face centroid is s = (0.5, 0.5,
        // 1), so the transferred moment is (c−s)×F = (0, 50, 0) N·m.
        let input = box_input(
            vec![L::Remote {
                group: "zmax".to_owned(),
                point: [0.5, 0.5, 1.5],
                force: [100.0, 0.0, 0.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("lateral remote force");

        // Resultant still F.
        let total = total(&f);
        assert_relative_eq!(total[0], 100.0, max_relative = 1.0e-10);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);
        assert_relative_eq!(total[2], 0.0, epsilon = TOL);

        // Moment about the remote point is zero (the force line passes
        // through c), while the moment about the face centroid is the
        // transferred (0, 50, 0) N·m.
        let about_point = nodal_moment(input.mesh, &f, [0.5, 0.5, 1.5]);
        for &value in &about_point {
            assert_relative_eq!(value, 0.0, epsilon = 1.0e-9 * 100.0);
        }
        let about_centroid = nodal_moment(input.mesh, &f, [0.5, 0.5, 1.0]);
        let expected = [0.0, 50.0, 0.0];
        for (value, want) in about_centroid.iter().zip(expected) {
            assert_relative_eq!(*value, want, epsilon = 1.0e-9 * 100.0);
        }
    }

    #[test]
    fn remote_distributing_pure_moment_has_zero_net_force_and_exact_moment() {
        let input = box_input(
            vec![L::Remote {
                group: "zmax".to_owned(),
                point: [0.5, 0.5, 1.5],
                force: [0.0; 3],
                moment: [100.0, 0.0, 0.0],
                coupling: Coupling::Distributing,
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("remote distributing pure moment");

        // Net force zero: the linear traction is built about the patch
        // centroid, so ∫ t dA = 0 to round-off. Scale |M|/L = 100 (L = √A =
        // 1), so 1e-9 relative of the scale = 1e-7 absolute.
        let total = total(&f);
        let scale = 1.0e-9 * 100.0;
        assert_relative_eq!(total[0], 0.0, epsilon = scale);
        assert_relative_eq!(total[1], 0.0, epsilon = scale);
        assert_relative_eq!(total[2], 0.0, epsilon = scale);

        // Moment integral about the remote point = M_c exactly (the
        // traction is the exact equivalent system; nodal moment sum on
        // straight elements equals the continuous integral). 1e-9 relative:
        // f64 round-off of the quadrature sums.
        let moment = nodal_moment(input.mesh, &f, [0.5, 0.5, 1.5]);
        let expected = [100.0, 0.0, 0.0];
        for (value, want) in moment.iter().zip(expected) {
            assert_relative_eq!(*value, want, epsilon = 1.0e-9 * 100.0);
        }
    }

    #[test]
    fn remote_distributing_bent_patch_still_equilibrates() {
        // Non-planar patch: two angled faces sharing an edge (XMAX + ZMAX
        // of the box). The formulas integrate over the actual surface, so
        // both equilibria still hold exactly.
        let input = box_input(
            vec![L::Remote {
                group: "bent".to_owned(),
                point: [2.0, -1.0, 0.5],
                force: [200.0, -100.0, 300.0],
                moment: [100.0, 0.0, -50.0],
                coupling: Coupling::Distributing,
            }],
            &[("bent", face_group(&[face::XMAX, face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("remote distributing bent patch");

        let force = [200.0, -100.0, 300.0];
        let moment = [100.0, 0.0, -50.0];
        let total = total(&f);
        for k in 0..3 {
            assert_relative_eq!(total[k], force[k], max_relative = 1.0e-9);
        }

        // Moment about the remote point, from the nodal loads (exact on
        // straight-sided patches). Absolute epsilon for the zero
        // components: 1e-9 · (|M| + |F|·L) with L = √A = √2.
        let moment_sum = nodal_moment(input.mesh, &f, [2.0, -1.0, 0.5]);
        let epsilon = 1.0e-9 * (norm(moment) + norm(force) * std::f64::consts::SQRT_2);
        for k in 0..3 {
            assert_relative_eq!(moment_sum[k], moment[k], epsilon = epsilon);
        }
    }

    #[test]
    fn remote_distributing_degenerate_group_is_rejected() {
        // (a) A group with no faces at all cannot carry a remote load.
        let input = box_input(
            vec![L::Remote {
                group: "edges".to_owned(),
                point: [0.5, 0.5, 1.5],
                force: [0.0, 0.0, -500.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
            &[("edges", all_edges())],
            vec![steel(Vec::new())],
        );
        let error = load_vector(&input, &free_model(0)).expect_err("no faces");
        assert!(
            matches!(
                &error,
                StructuralError::DegenerateRemoteGroup { load_index: 0, .. }
            ),
            "unexpected error: {error:?}"
        );
        let message = error.to_string();
        assert!(
            message.contains("load[0]") && message.contains("edges") && message.contains("bigger"),
            "error must name the load, group and remedy: {message}"
        );

        // (b) A zero-area face (all nodes coincide).
        let mut mesh = unit_box_mesh();
        mesh.tris.push([0; 6]);
        mesh.tri_face.push(7);
        let defs = BTreeMap::from([("flat".to_owned(), face_group(&[7]))]);
        let input = remote_input(mesh, defs);
        let error = load_vector(&input, &free_model(0)).expect_err("zero area");
        assert!(
            matches!(
                &error,
                StructuralError::DegenerateRemoteGroup { load_index: 0, .. }
            ),
            "unexpected error: {error:?}"
        );

        // (c) A sliver patch (aspect ratio 1e7): positive area but a
        // singular area-inertia tensor (dimensionless eigenvalue ratio
        // λ_min/λ_max ≈ 1e-14 < 1e-12, condition number > 1e12).
        let mut mesh = unit_box_mesh();
        let base = mesh.nodes.len() as u32;
        let height = 1.0e-7;
        mesh.nodes.extend([
            [0.0, 0.0, 0.0],           // corner p0
            [1.0, 0.0, 0.0],           // corner p1
            [0.5, height, 0.0],        // corner p2
            [0.5, 0.0, 0.0],           // mid(p0,p1)
            [0.75, height / 2.0, 0.0], // mid(p1,p2)
            [0.25, height / 2.0, 0.0], // mid(p2,p0)
        ]);
        mesh.tris
            .push([base, base + 1, base + 2, base + 3, base + 4, base + 5]);
        mesh.tri_face.push(7);
        let defs = BTreeMap::from([("sliver".to_owned(), face_group(&[7]))]);
        let input = remote_input(mesh, defs);
        let error = load_vector(&input, &free_model(0)).expect_err("singular inertia");
        assert!(
            matches!(
                &error,
                StructuralError::DegenerateRemoteGroup { load_index: 0, .. }
            ),
            "unexpected error: {error:?}"
        );
    }

    #[test]
    fn remote_distributing_accepts_small_normal_face() {
        // W10-2 regression: a normally shaped 0.02 m × 0.02 m face (two
        // 0.01 m cells per side) has J ~ 1.6e-7 m⁴ and det J ~ 1e-24 m¹².
        // The old `det J < 1e-12·A³` test compared L¹² with L⁶ and rejected
        // it; the scale-free eigenvalue ratio λ_min/λ_max = 1/2 must accept
        // it and produce the exact force and moment resultant.
        const SIDE: f64 = 0.02;
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [SIDE, SIDE, SIDE],
            divisions: [2, 2, 2],
        });
        let defs = BTreeMap::from([("zmax".to_owned(), face_group(&[face::ZMAX]))]);
        let input = remote_input(mesh, defs);
        let f = load_vector(&input, &free_model(0)).expect("small normal face is well-conditioned");

        let total_force = total(&f);
        assert_relative_eq!(total_force[0], 0.0, epsilon = 1.0e-9);
        assert_relative_eq!(total_force[1], 0.0, epsilon = 1.0e-9);
        assert_relative_eq!(total_force[2], -500.0, max_relative = 1.0e-10);

        // The remote point of `remote_input` is (0.5, 0.5, 1.5); the
        // equivalent system reproduces F and M_c = 0 about that point.
        let about_point = nodal_moment(input.mesh, &f, [0.5, 0.5, 1.5]);
        for value in about_point {
            // Scale |F|·|c − s| ≈ 500 × 1.5; 1e-9 relative round-off.
            assert_relative_eq!(value, 0.0, epsilon = 1.0e-9 * 750.0);
        }
    }

    #[test]
    fn remote_distributing_warns_on_disjoint_patches() {
        // ZMIN and ZMAX share no nodes: two disjoint patches in one group —
        // legal, but usually a user mistake → `tracing::warn!`.
        let input = box_input(
            vec![L::Remote {
                group: "both_z".to_owned(),
                point: [0.5, 0.5, 0.5],
                force: [0.0, 0.0, -500.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
            &[("both_z", face_group(&[face::ZMIN, face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let subscriber = CapturingSubscriber::default();
        let f = tracing::subscriber::with_default(subscriber.clone(), || {
            tracing::callsite::rebuild_interest_cache();
            load_vector(&input, &free_model(0)).expect("disjoint patches are legal")
        });

        // The load still applies in full.
        assert_relative_eq!(total(&f)[2], -500.0, max_relative = 1.0e-10);

        let logged = subscriber
            .logged
            .lock()
            .expect("captured events poisoned")
            .clone()
            .join("\n");
        assert!(
            logged.contains("disjoint patches") && logged.contains("both_z"),
            "the disjoint-patch warning must name the group: {logged}"
        );
    }

    #[test]
    fn remote_distributing_connected_bent_faces_do_not_warn() {
        // XMAX + ZMAX share an edge (one connected patch): no warning.
        let input = box_input(
            vec![L::Remote {
                group: "bent".to_owned(),
                point: [2.0, -1.0, 0.5],
                force: [0.0, 0.0, -500.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
            &[("bent", face_group(&[face::XMAX, face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let subscriber = CapturingSubscriber::default();
        let f = tracing::subscriber::with_default(subscriber.clone(), || {
            tracing::callsite::rebuild_interest_cache();
            load_vector(&input, &free_model(0)).expect("connected patch is legal")
        });
        assert_relative_eq!(total(&f)[2], -500.0, max_relative = 1.0e-10);

        let logged = subscriber
            .logged
            .lock()
            .expect("captured events poisoned")
            .clone()
            .join("\n");
        assert!(
            !logged.contains("disjoint patches"),
            "a connected patch must not warn: {logged}"
        );
    }

    /// A mesh + groups + one remote distributing load on group `group`,
    /// bundled into a [`FemInput`] (for the degenerate-mesh cases that need
    /// a hand-built mesh instead of the plain unit box).
    fn remote_input(mesh: Mesh, defs: BTreeMap<String, GroupDef>) -> FemInput<'static> {
        // `resolve_groups` always inserts the implicit `all` (tetrahedra
        // only, no faces); pick the first explicit face group, not `all`,
        // so the load really exercises the face geometry.
        let group = defs
            .keys()
            .find(|name| name.as_str() != "all")
            .expect("one explicit face group")
            .clone();
        let mesh = Box::leak(Box::new(mesh));
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("the hand-built tags exist"),
        ));
        let case = Box::leak(Box::new(structural_case(
            "remote",
            defs,
            vec![steel(Vec::new())],
            vec![],
            vec![L::Remote {
                group,
                point: [0.5, 0.5, 1.5],
                force: [0.0, 0.0, -500.0],
                moment: [0.0; 3],
                coupling: Coupling::Distributing,
            }],
        )));
        let library = MaterialLibrary::empty();
        let resolved = Box::leak(Box::new(
            resolve_materials(case, mesh, groups, &library)
                .expect("inline materials resolve without a library"),
        ));
        FemInput::new(case, mesh, groups, resolved)
    }

    /// Nodal moment sum `Σ (x_node − c) × f_node` of the load vector — on
    /// straight-sided (affine) elements this equals the continuous moment
    /// integral `∫ (x−c) × t dA` of the traction the loads came from.
    fn nodal_moment(mesh: &Mesh, f: &[f64], c: fema_core::ids::Vec3) -> [f64; 3] {
        let mut moment = [0.0; 3];
        for (node, x) in mesh.nodes.iter().enumerate() {
            let arm = sub(*x, c);
            let force = [f[3 * node], f[3 * node + 1], f[3 * node + 2]];
            let contribution = cross(arm, force);
            for (m, value) in moment.iter_mut().zip(contribution) {
                *m += value;
            }
        }
        moment
    }

    /// Subscriber that records the fields of every event it sees (adapted
    /// from `fema_core::progress`'s test helper) for `warn!` assertions.
    #[derive(Clone, Default)]
    struct CapturingSubscriber {
        /// One string per event, with all its fields.
        logged: std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    }

    impl tracing::Subscriber for CapturingSubscriber {
        fn enabled(&self, _metadata: &tracing::Metadata<'_>) -> bool {
            true
        }

        fn new_span(&self, _span: &tracing::span::Attributes<'_>) -> tracing::Id {
            tracing::Id::from_u64(1)
        }

        fn record(&self, _span: &tracing::Id, _values: &tracing::span::Record<'_>) {}

        fn record_follows_from(&self, _span: &tracing::Id, _follows: &tracing::Id) {}

        fn event(&self, event: &tracing::Event<'_>) {
            let mut visitor = FieldVisitor(String::new());
            event.record(&mut visitor);
            self.logged
                .lock()
                .expect("captured events poisoned")
                .push(visitor.0);
        }

        fn enter(&self, _span: &tracing::Id) {}

        fn exit(&self, _span: &tracing::Id) {}
    }

    /// Records every field of an event as `name=value` pairs.
    struct FieldVisitor(String);

    impl tracing::field::Visit for FieldVisitor {
        fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
            use std::fmt::Write;
            let _ = write!(self.0, "{}={:?} ", field.name(), value);
        }
    }

    #[test]
    fn force_on_edge_group_spreads_per_length() {
        let input = box_input(
            vec![L::Force {
                group: "edges".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("edges", all_edges())],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("force on edges");

        // 12 edges of 1 m each: q = F/L = −500/12 N/m along every Line3; the
        // nodal sums still add up to the total force.
        let total = total(&f);
        assert_relative_eq!(total[2], -500.0, epsilon = TOL);
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);
    }

    #[test]
    fn force_on_vertex_group_applies_at_point_nodes() {
        let input = box_input(
            vec![L::Force {
                group: "corners".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("corners", all_corners())],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("force on corners");

        // F/n = −500/8 N at each of the 8 corner point nodes.
        for &node in &input.mesh.points {
            assert_relative_eq!(f[3 * node as usize + 2], -500.0 / 8.0, epsilon = TOL);
            assert_relative_eq!(f[3 * node as usize], 0.0, epsilon = TOL);
        }
        let total = total(&f);
        assert_relative_eq!(total[2], -500.0, epsilon = TOL);
    }

    #[test]
    fn force_on_volume_only_group_is_rejected() {
        let input = box_input(
            vec![L::Force {
                group: "body".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("body", volume_group(&[1]))],
            vec![steel(Vec::new())],
        );
        let error = load_vector(&input, &free_model(0)).expect_err("volume-only group");
        let message = error.to_string();
        assert!(
            message.contains("load[0]") && message.contains("force") && message.contains("body"),
            "error must name the load and the group: {message}"
        );
    }

    #[test]
    fn pressure_on_face_free_group_is_rejected() {
        let input = box_input(
            vec![L::Pressure {
                group: "edges".to_owned(),
                value: 1.0e5,
            }],
            &[("edges", all_edges())],
            vec![steel(Vec::new())],
        );
        let error = load_vector(&input, &free_model(0)).expect_err("pressure needs faces");
        let message = error.to_string();
        assert!(
            message.contains("load[0]") && message.contains("no faces"),
            "error must name the load and explain: {message}"
        );
    }

    #[test]
    fn force_on_zero_area_face_group_is_rejected() {
        // The unit box plus one extra, fully degenerate tri (all nodes
        // coincide, face tag 7): its area is 0, so a total force cannot be
        // spread over it. The box tets keep the implicit `all` group
        // (materials) resolvable.
        let mut mesh = unit_box_mesh();
        mesh.tris.push([0; 6]);
        mesh.tri_face.push(7);
        let defs = BTreeMap::from([("flat".to_owned(), face_group(&[7]))]);
        let groups = resolve_groups(&mesh, &defs).expect("tag 1 exists");
        let case = structural_case(
            "degenerate",
            defs,
            vec![steel(Vec::new())],
            vec![],
            vec![L::Force {
                group: "flat".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
        );
        let library = MaterialLibrary::empty();
        let materials =
            resolve_materials(&case, &mesh, &groups, &library).expect("no tets to assign");
        let input = FemInput::new(&case, &mesh, &groups, &materials);

        let error = load_vector(&input, &free_model(0)).expect_err("zero area");
        let message = error.to_string();
        assert!(
            message.contains("load[0]") && message.contains("zero total face area"),
            "error must name the load and the zero area: {message}"
        );
    }

    #[test]
    fn unknown_load_group_suggests_the_closest_name() {
        let input = box_input(
            vec![L::Force {
                group: "zma".to_owned(),
                vector: [0.0, 0.0, -500.0],
            }],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let error = load_vector(&input, &free_model(0)).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("unknown group 'zma'") && message.contains("did you mean 'zmax'"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn multiple_loads_accumulate_and_thermal_loads_are_ignored() {
        let input = box_input(
            vec![
                L::Pressure {
                    group: "zmax".to_owned(),
                    value: 1.0e5,
                },
                L::Gravity {
                    vector: [0.0, 0.0, -9.81],
                },
                L::SurfaceHeat {
                    group: "zmax".to_owned(),
                    power: 1000.0,
                },
            ],
            &[("zmax", face_group(&[face::ZMAX]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("pressure + gravity");

        let total = total(&f);
        // Pressure (−1e5 N in z) plus the body weight (−7850·9.81 N in z).
        assert_relative_eq!(total[2], -1.0e5 - 7850.0 * 9.81, max_relative = TOL);
        assert_relative_eq!(total[0], 0.0, epsilon = TOL);
        assert_relative_eq!(total[1], 0.0, epsilon = TOL);
    }

    #[test]
    fn no_loads_give_a_zero_vector() {
        let input = box_input(
            vec![],
            &[("body", volume_group(&[1]))],
            vec![steel(Vec::new())],
        );
        let f = load_vector(&input, &free_model(0)).expect("no loads");
        assert_eq!(f.len(), 375);
        assert!(f.iter().all(|&v| v == 0.0));
        assert_relative_eq!(
            structural_mass(&input).expect("mass").expect("density"),
            7850.0,
            max_relative = TOL
        );
    }
}
