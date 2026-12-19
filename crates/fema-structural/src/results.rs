//! Structural results packaging — tasks M1-27 (static) and M2-05 (modal).
//!
//! [`static_result_set`] turns the outputs of the linear static pipeline
//! ([`StaticSolution`], [`NodalStressStrain`], reactions and an optional mesh
//! quality report) into a standard [`ResultSet`] with contracts §12.2 field
//! names and a [`StaticSummary`] (§12.3).
//!
//! [`modal_result_set`] turns a [`ModalSolution`] into a [`ResultSet`] with
//! one step per mode and a [`ModalSummary`] (§12.3), sharing the supplied
//! `Arc<Mesh>` and embedding explicit mesh and solver statistics;
//! [`modal_summary`] builds the modal summary separately with the same
//! validation. The modal fields are [`MODE_SHAPE`] (Node, 3) and
//! [`MODE_SHAPE_MAG`] (Node, 1), normalized for display so each mode's
//! maximum nodal magnitude is 1.
//!
//! The saved fields follow contracts §12.2:
//!
//! * `displacement` (Node, 3) and `displacement_magnitude` (Node, 1) [m],
//! * `stress` (Node, 6) [Pa, Voigt `[xx, yy, zz, xy, yz, xz]`],
//! * `strain` (Node, 6) with **tensor** shear (the engineering shear stored in
//!   [`NodalStressStrain::strain`] is halved),
//! * `von_mises` (Node, 1) [Pa],
//! * `principal_stress` (Node, 3) [Pa, descending `σ1 ≥ σ2 ≥ σ3`],
//! * `equivalent_strain` (Node, 1),
//! * `safety_factor` (Node, 1) when at least one adjacent material has a
//!   yield strength (the per-node minimum of `yield_m / σ_vm` over the
//!   adjacent tetrahedra's yield-bearing materials; nodes whose adjacent
//!   materials know no yield strength carry `NaN`),
//! * `material_id` (Element, 1) — index into the resolved material table,
//! * `element_quality` (Element, 1) when a
//!   [`MeshQualityReport`] is supplied.
//!
//! When no adjacent material has a yield strength the `safety_factor` field
//! is omitted entirely and [`StaticSummary::min_safety_factor`] is `None`
//! (so [`StaticSummary::pass`] is `None` too). Otherwise
//! `pass = Some(min_safety_factor >= case.output.min_safety_factor)`.

use std::sync::Arc;

use fema_core::case::AnalysisKind;
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::math::norm;
use fema_core::mesh::Mesh;
use fema_post::derived::{
    engineering_to_tensor_strain, equivalent_strain, extremum_max, principal, safety_factor,
    von_mises,
};
use fema_post::names::{
    DISPLACEMENT, DISPLACEMENT_MAG, ELEMENT_QUALITY, EQUIVALENT_STRAIN, MATERIAL_ID, MODE_SHAPE,
    MODE_SHAPE_MAG, PRINCIPAL_STRESS, SAFETY_FACTOR, STRAIN, STRESS, VON_MISES,
};
use fema_post::results::{Field, Location, ResultMesh, ResultSet, ResultStep};
use fema_post::summary::{
    Extremum, GroupReaction, MeshQualityReport, MeshStats, ModalSummary, ModeInfo, SolveStats,
    StaticSummary, Summary,
};

use crate::error::StructuralError;
use crate::loads::structural_mass;
use crate::modal::ModalSolution;
use crate::recovery::NodalStressStrain;
use crate::static_solve::StaticSolution;

/// Packages a solved linear static analysis into a [`ResultSet`]
/// (contracts §12.1–§12.3).
///
/// Produces one step (`id = "static"`, `label = "Static"`) carrying the
/// standard structural fields listed in the [module docs](self), and a
/// [`Summary::StructuralStatic`] summary. Extremum locations are the node
/// coordinates of `mesh`; `max_von_mises_gauss` comes from
/// [`NodalStressStrain::max_von_mises_gauss`]; `total_mass` comes from
/// [`structural_mass`] and the mesh statistics combine `mesh` with `quality`.
///
/// # Errors
/// * [`StructuralError::Invalid`] when `sol`, `ss`, or the material table do
///   not match `mesh` (wrong displacement/stress/strain length, wrong
///   per-element material count, or an element material index outside the
///   resolved material table).
/// * Errors of [`structural_mass`] (e.g. a degenerate tetrahedron with a
///   negative Jacobian naming the element).
pub fn static_result_set(
    input: &FemInput,
    mesh: Arc<Mesh>,
    sol: &StaticSolution,
    ss: &NodalStressStrain,
    reactions: Vec<GroupReaction>,
    quality: Option<&MeshQualityReport>,
) -> Result<ResultSet, StructuralError> {
    let n_nodes = mesh.n_nodes();
    let n_elements = mesh.n_tets();

    if sol.displacement.len() != n_nodes {
        return Err(StructuralError::Invalid(format!(
            "solution displacement has {} entries, expected {n_nodes} (one [u, v, w] per mesh node)",
            sol.displacement.len()
        )));
    }
    if ss.stress.len() != n_nodes {
        return Err(StructuralError::Invalid(format!(
            "stress recovery has {} nodal stress entries, expected {n_nodes}",
            ss.stress.len()
        )));
    }
    if ss.strain.len() != n_nodes {
        return Err(StructuralError::Invalid(format!(
            "stress recovery has {} nodal strain entries, expected {n_nodes}",
            ss.strain.len()
        )));
    }

    let tet_material = &input.materials.tet_material;
    if tet_material.len() != n_elements {
        return Err(StructuralError::Invalid(format!(
            "material table covers {} tetrahedra, but the mesh has {n_elements}",
            tet_material.len()
        )));
    }
    for (e, &material_index) in tet_material.iter().enumerate() {
        if usize::from(material_index) >= input.materials.materials.len() {
            return Err(StructuralError::Invalid(format!(
                "tetrahedron {e} references material index {material_index}, but the resolved \
                 material table has {} entries",
                input.materials.materials.len()
            )));
        }
    }

    let locations = &mesh.nodes;

    // ---- Nodal displacement and its magnitude.
    let displacement_field = Field::vector(DISPLACEMENT, Location::Node, &sol.displacement);
    let displacement_magnitude_values = displacement_field.magnitude();
    let max_displacement = extremum_max(&displacement_magnitude_values, locations);
    let displacement_magnitude = Field::scalar(
        DISPLACEMENT_MAG,
        Location::Node,
        displacement_magnitude_values,
    );

    // ---- Nodal stress: Voigt order [xx, yy, zz, xy, yz, xz], Pa.
    let stress_data = flatten_voigt(&ss.stress);
    let stress_field = Field {
        name: STRESS.to_owned(),
        location: Location::Node,
        components: 6,
        data: stress_data,
    };

    // ---- Nodal strain: convert engineering shear (stored in NodalStressStrain)
    // to tensor shear (contracts §12.2: ε_xy = γ_xy / 2).
    let mut strain_data = Vec::with_capacity(n_nodes * 6);
    for engineering in &ss.strain {
        strain_data.extend_from_slice(&engineering_to_tensor_strain(engineering));
    }
    let strain_field = Field {
        name: STRAIN.to_owned(),
        location: Location::Node,
        components: 6,
        data: strain_data,
    };

    // ---- Derived nodal quantities.
    let von_mises_values: Vec<f64> = ss.stress.iter().map(von_mises).collect();
    let max_von_mises = extremum_max(&von_mises_values, locations);
    let von_mises_field = Field::scalar(VON_MISES, Location::Node, von_mises_values.clone());

    let mut principal_data = Vec::with_capacity(n_nodes * 3);
    for stress in &ss.stress {
        principal_data.extend(principal(stress));
    }
    let principal_field = Field {
        name: PRINCIPAL_STRESS.to_owned(),
        location: Location::Node,
        components: 3,
        data: principal_data,
    };

    let equivalent_strain_values: Vec<f64> = ss.strain.iter().map(equivalent_strain).collect();
    let equivalent_strain_field =
        Field::scalar(EQUIVALENT_STRAIN, Location::Node, equivalent_strain_values);

    // ---- Safety factor per node: minimum over adjacent tets' yield-bearing
    // materials of yield_m / von Mises(node). Nodes with no adjacent
    // yield-bearing material get no safety factor.
    let mut node_safety: Vec<Option<f64>> = vec![None; n_nodes];
    for (e, &material_index) in tet_material.iter().enumerate() {
        let resolved = &input.materials.materials[usize::from(material_index)];
        let Some(yield_strength) = resolved.material.yield_strength else {
            continue;
        };
        for &node in &mesh.tets[e] {
            let n = node as usize;
            let Some(&stress) = ss.stress.get(n) else {
                return Err(StructuralError::Invalid(format!(
                    "tetrahedron {e} references node {node}, outside the {n_nodes}-node mesh"
                )));
            };
            let ratio = safety_factor(yield_strength, von_mises(&stress));
            node_safety[n] = Some(match node_safety[n] {
                Some(current) => current.min(ratio),
                None => ratio,
            });
        }
    }

    let has_safety_factor = node_safety.iter().any(Option::is_some);
    let safety_factor_field = has_safety_factor.then(|| {
        let data = node_safety
            .iter()
            .map(|value| value.unwrap_or(f64::NAN))
            .collect();
        Field::scalar(SAFETY_FACTOR, Location::Node, data)
    });

    let required_safety_factor = input.case.output.min_safety_factor;
    let min_safety_factor = min_extremum(&node_safety, locations);
    let pass = min_safety_factor
        .as_ref()
        .map(|extremum| extremum.value >= required_safety_factor);

    // ---- Element fields.
    let material_id_field = Field::scalar(
        MATERIAL_ID,
        Location::Element,
        tet_material
            .iter()
            .map(|&material_index| f64::from(material_index))
            .collect(),
    );
    let element_quality_field = quality.map(|_| {
        Field::scalar(
            ELEMENT_QUALITY,
            Location::Element,
            fema_mesh::element_quality(&mesh),
        )
    });

    let mut fields = Vec::with_capacity(if quality.is_some() { 10 } else { 9 });
    fields.push(displacement_field);
    fields.push(displacement_magnitude);
    fields.push(stress_field);
    fields.push(strain_field);
    fields.push(von_mises_field);
    fields.push(principal_field);
    fields.push(equivalent_strain_field);
    if let Some(safety) = safety_factor_field {
        fields.push(safety);
    }
    fields.push(material_id_field);
    if let Some(element_quality) = element_quality_field {
        fields.push(element_quality);
    }

    // ---- Summary.
    let total_mass = structural_mass(input)?;
    let mesh_stats = MeshStats {
        n_nodes,
        n_elements,
        min_quality: quality.map(|report| report.min_quality),
        avg_quality: quality.map(|report| report.avg_quality),
    };
    let summary = Summary::StructuralStatic(StaticSummary {
        max_displacement,
        max_von_mises,
        max_von_mises_gauss: ss.max_von_mises_gauss.0,
        min_safety_factor,
        required_safety_factor,
        pass,
        reactions,
        remote_points: sol.remote_points.clone(),
        total_mass,
        mesh: mesh_stats,
        solve: sol.stats.clone(),
    });

    Ok(ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(mesh),
        steps: vec![ResultStep {
            id: "static".to_owned(),
            label: "Static".to_owned(),
            time: None,
            frequency_hz: None,
            fields,
        }],
        summary,
    })
}

/// Packages a solved modal analysis into a [`ResultSet`] (contracts §10,
/// §12.1–§12.4; task M2-05).
///
/// Produces one [`ResultStep`] per mode:
/// * `id = "mode_001"` (1-based, zero-padded three digits),
/// * `label = "Mode 1 — 417.8 Hz"` (frequency to one decimal below 10⁴ Hz and
///   in `{:.3e}` scientific notation above 10⁴ Hz; rigid-body modes get a
///   `" (rigid)"` suffix),
/// * `time = None` and `frequency_hz = Some(f)`,
/// * fields [`MODE_SHAPE`] (Node, 3) and [`MODE_SHAPE_MAG`] (Node, 1).
///
/// Each mode shape is rescaled for display so its maximum nodal displacement
/// magnitude is exactly 1 (a zero mode shape stays all zeros). The raw
/// mass-normalized eigenvectors are deliberately not written to the fields:
/// their tiny values would make VTK colour ranges meaningless. The animation
/// slider rescales the display amplitude anyway.
///
/// Participation is **not** a result step; it lives in the
/// [`Summary::StructuralModal`] summary along with the supplied `mesh_stats`
/// and `solve` statistics. The supplied `mesh` is stored directly in
/// [`ResultMesh::Tet10`] without cloning. The step ids map directly to
/// `vtk/mode_001.vtu`, `vtk/mode_002.vtu`, … via
/// [`fema_post::vtu::write_result_set_vtk`] (contracts §12.4).
///
/// # Errors
/// * [`StructuralError::Invalid`] when the supplied mesh does not agree with
///   `input.mesh` or `mesh_stats` on node/tetrahedron counts.
/// * [`StructuralError::Invalid`] when the solution's parallel vectors
///   (`frequencies_hz`, `eigenvalues`, `modes`, `participation`, `rigid`) do
///   not all have the same mode count, or when a mode shape does not contain
///   one nodal displacement vector per mesh node.
pub fn modal_result_set(
    input: &FemInput,
    sol: &ModalSolution,
    mesh: Arc<Mesh>,
    mesh_stats: &MeshStats,
    solve: &SolveStats,
) -> Result<ResultSet, StructuralError> {
    let n_nodes = mesh.n_nodes();
    let n_elements = mesh.n_tets();

    if input.mesh.n_nodes() != n_nodes || input.mesh.n_tets() != n_elements {
        return Err(StructuralError::Invalid(format!(
            "supplied mesh has {n_nodes} nodes and {n_elements} tetrahedra, but the \
             analysis input mesh has {} nodes and {} tetrahedra",
            input.mesh.n_nodes(),
            input.mesh.n_tets()
        )));
    }
    if mesh_stats.n_nodes != n_nodes || mesh_stats.n_elements != n_elements {
        return Err(StructuralError::Invalid(format!(
            "mesh statistics report {} nodes and {} elements, but the supplied mesh has \
             {n_nodes} nodes and {n_elements} tetrahedra",
            mesh_stats.n_nodes, mesh_stats.n_elements
        )));
    }
    validate_modal_solution(sol, n_nodes)?;

    let steps = sol
        .frequencies_hz
        .iter()
        .zip(&sol.modes)
        .zip(&sol.rigid)
        .enumerate()
        .map(|(index, ((&frequency_hz, mode), &rigid))| {
            let mode_index = index + 1;
            let normalized = normalized_mode_shape(mode);

            let shape_field = Field::vector(MODE_SHAPE, Location::Node, &normalized);
            let magnitude_field =
                Field::scalar(MODE_SHAPE_MAG, Location::Node, shape_field.magnitude());

            ResultStep {
                id: format!("mode_{mode_index:03}"),
                label: mode_label(mode_index, frequency_hz, rigid),
                time: None,
                frequency_hz: Some(frequency_hz),
                fields: vec![shape_field, magnitude_field],
            }
        })
        .collect();

    let summary = modal_summary(sol, mesh_stats, solve)?;

    Ok(ResultSet {
        analysis: AnalysisKind::StructuralModal,
        mesh: ResultMesh::Tet10(mesh),
        steps,
        summary: Summary::StructuralModal(summary),
    })
}

/// Builds the [`ModalSummary`] of a modal analysis (contracts §12.3;
/// task M2-05).
///
/// `modes` contains one [`ModeInfo`] per entry of
/// [`ModalSolution::frequencies_hz`] with 1-based `index`, the natural
/// frequency [Hz], the rigid-body flag from [`ModalSolution::rigid`], and the
/// effective-mass participation from [`ModalSolution::participation`].
/// `total_mass` [kg] is copied from [`ModalSolution::total_mass`]; `mesh`
/// and `solve` are the supplied mesh and solver statistics.
///
/// # Errors
/// [`StructuralError::Invalid`] when the solution's parallel vectors
/// (`frequencies_hz`, `eigenvalues`, `modes`, `participation`, `rigid`) do
/// not all have the same mode count, or when a mode shape does not contain
/// one nodal displacement vector per node in `mesh_stats`.
pub fn modal_summary(
    sol: &ModalSolution,
    mesh_stats: &MeshStats,
    solve: &SolveStats,
) -> Result<ModalSummary, StructuralError> {
    validate_modal_solution(sol, mesh_stats.n_nodes)?;

    let modes = sol
        .frequencies_hz
        .iter()
        .zip(&sol.rigid)
        .zip(&sol.participation)
        .enumerate()
        .map(
            |(index, ((&frequency_hz, &rigid), participation))| ModeInfo {
                index: index + 1,
                frequency_hz,
                rigid,
                participation: participation.clone(),
            },
        )
        .collect();

    Ok(ModalSummary {
        modes,
        total_mass: sol.total_mass,
        mesh: mesh_stats.clone(),
        solve: solve.clone(),
    })
}

/// Validates that a [`ModalSolution`]'s per-mode vectors are internally
/// consistent and that every mode shape has one vector per mesh node.
fn validate_modal_solution(sol: &ModalSolution, n_nodes: usize) -> Result<(), StructuralError> {
    let mode_count = sol.frequencies_hz.len();

    if sol.eigenvalues.len() != mode_count {
        return Err(StructuralError::Invalid(format!(
            "modal solution has {} eigenvalues but {} frequencies (mode count {mode_count})",
            sol.eigenvalues.len(),
            mode_count
        )));
    }
    if sol.modes.len() != mode_count {
        return Err(StructuralError::Invalid(format!(
            "modal solution has {} mode shapes but {} frequencies (mode count {mode_count})",
            sol.modes.len(),
            mode_count
        )));
    }
    if sol.participation.len() != mode_count {
        return Err(StructuralError::Invalid(format!(
            "modal solution has {} participation entries but {} frequencies (mode count {mode_count})",
            sol.participation.len(),
            mode_count
        )));
    }
    if sol.rigid.len() != mode_count {
        return Err(StructuralError::Invalid(format!(
            "modal solution has {} rigid flags but {} frequencies (mode count {mode_count})",
            sol.rigid.len(),
            mode_count
        )));
    }

    for (index, mode) in sol.modes.iter().enumerate() {
        if mode.len() != n_nodes {
            return Err(StructuralError::Invalid(format!(
                "mode {} has {} nodal displacement vectors, expected {n_nodes} (one [u, v, w] per mesh node)",
                index + 1,
                mode.len()
            )));
        }
    }

    Ok(())
}

/// Formats the step label for mode `mode_index` (1-based) at `frequency_hz`.
fn mode_label(mode_index: usize, frequency_hz: f64, rigid: bool) -> String {
    let frequency = if frequency_hz > 1.0e4 {
        format!("{frequency_hz:.3e}")
    } else {
        format!("{frequency_hz:.1}")
    };
    let rigid_suffix = if rigid { " (rigid)" } else { "" };
    format!("Mode {mode_index} — {frequency} Hz{rigid_suffix}")
}

/// Rescales a mode shape so its maximum nodal magnitude is 1. Zero (or
/// non-finite-max) mode shapes are returned unchanged, avoiding `NaN`s from a
/// zero divisor.
fn normalized_mode_shape(mode: &[Vec3]) -> Vec<Vec3> {
    let max_magnitude = mode.iter().map(|&u| norm(u)).fold(0.0_f64, f64::max);
    if max_magnitude > 0.0 && max_magnitude.is_finite() {
        let inv = 1.0 / max_magnitude;
        mode.iter()
            .map(|u| [u[0] * inv, u[1] * inv, u[2] * inv])
            .collect()
    } else {
        mode.to_vec()
    }
}

/// Flattens per-node Voigt 6-vectors into entity-major field data.
fn flatten_voigt(values: &[[f64; 6]]) -> Vec<f64> {
    let mut data = Vec::with_capacity(values.len() * 6);
    for value in values {
        data.extend_from_slice(value);
    }
    data
}

/// Minimum over nodes with a safety factor, keeping the first node on ties
/// and preserving each node's index as the extremum entity.
fn min_extremum(values: &[Option<f64>], locations: &[[f64; 3]]) -> Option<Extremum> {
    let mut best: Option<(f64, usize)> = None;
    for (index, value) in values.iter().enumerate() {
        let Some(candidate) = *value else {
            continue;
        };
        let better = match best {
            None => true,
            Some((current, _)) => candidate < current,
        };
        if better {
            best = Some((candidate, index));
        }
    }
    best.map(|(value, index)| Extremum {
        value,
        location: locations.get(index).copied().unwrap_or([0.0; 3]),
        entity: index as u32,
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::resolve_materials;
    use fema_core::case::{BcSpec, Case, Dof, LoadSpec};
    use fema_core::groups::resolve_groups;
    use fema_core::material::MaterialLibrary;
    use fema_core::math::norm;
    use fema_core::progress::RunContext;
    use fema_post::summary::{ModeParticipation, SolveStats};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, isotropic_material, structural_case};

    use super::*;
    use crate::reactions::reactions;
    use crate::recover_stress_strain;
    use crate::solve_static;

    /// Bundles `case` and `mesh` into a resolved [`FemInput`] (inline
    /// material definitions, so an empty library suffices); the fixtures are
    /// leaked because tests live for the whole process.
    fn fem_input(case: &Case, mesh: &Mesh) -> FemInput<'static> {
        let groups = resolve_groups(mesh, &case.groups).expect("box mesh resolves all group tags");
        let library = MaterialLibrary::empty();
        let materials = resolve_materials(case, mesh, &groups, &library)
            .expect("testkit case materials resolve");
        FemInput::new(
            Box::leak(Box::new(case.clone())),
            Box::leak(Box::new(mesh.clone())),
            Box::leak(Box::new(groups)),
            Box::leak(Box::new(materials)),
        )
    }

    /// Uniaxial patch-test setup as in `tests/static_solve.rs`: box
    /// `[0, 1] × [0, 0.1] × [0, 0.1]`, 4 cells along x, E = 200 GPa, ν = 0.3,
    /// rollers on XMIN/YMIN/ZMIN and a total +x force of 1000 N on XMAX
    /// (σ = 1e5 Pa).
    fn uniaxial_input(yield_strength: Option<f64>) -> (Case, Mesh) {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 0.1, 0.1],
            divisions: [4, 1, 1],
        });
        let groups: BTreeMap<String, fema_core::groups::GroupDef> = [
            ("xmin", face_group(&[face::XMIN])),
            ("xmax", face_group(&[face::XMAX])),
            ("ymin", face_group(&[face::YMIN])),
            ("zmin", face_group(&[face::ZMIN])),
        ]
        .into_iter()
        .map(|(name, def)| (name.to_owned(), def))
        .collect();

        let mut material = isotropic_material("steel", Vec::new(), 200.0e9, 0.3, 7850.0);
        material.properties.yield_strength = yield_strength;
        let case = structural_case(
            "uniaxial_patch",
            groups,
            vec![material],
            vec![
                BcSpec::Pinned {
                    group: "xmin".to_owned(),
                    dofs: vec![Dof::X],
                },
                BcSpec::Pinned {
                    group: "ymin".to_owned(),
                    dofs: vec![Dof::Y],
                },
                BcSpec::Pinned {
                    group: "zmin".to_owned(),
                    dofs: vec![Dof::Z],
                },
            ],
            vec![LoadSpec::Force {
                group: "xmax".to_owned(),
                vector: [1000.0, 0.0, 0.0],
            }],
        );
        (case, mesh)
    }

    /// Solves the patch test and packages its outputs.
    fn package_uniaxial(
        yield_strength: Option<f64>,
        quality: Option<&MeshQualityReport>,
    ) -> (
        Case,
        Mesh,
        StaticSolution,
        NodalStressStrain,
        Vec<GroupReaction>,
        ResultSet,
    ) {
        let (case, mesh) = uniaxial_input(yield_strength);
        let input = fem_input(&case, &mesh);
        let ctx = RunContext::new_silent();
        let (model, sol) = solve_static(&input, &ctx).expect("patch test solves");
        let ss = recover_stress_strain(&input, &model.elasticity, &sol.displacement)
            .expect("patch test recovers");
        let rx = reactions(&input, &model, &sol).expect("patch test reactions");
        let result_set = static_result_set(
            &input,
            Arc::new(mesh.clone()),
            &sol,
            &ss,
            rx.clone(),
            quality,
        )
        .expect("patch test result set");
        (case, mesh, sol, ss, rx, result_set)
    }

    fn field<'a>(result_set: &'a ResultSet, name: &str) -> &'a Field {
        result_set.steps[0]
            .fields
            .iter()
            .find(|field| field.name == name)
            .unwrap_or_else(|| panic!("missing field '{name}'"))
    }

    /// **Uniaxial patch test** (acceptance criterion): σ = 1e5 Pa with
    /// material yield 250e6 Pa gives von Mises = 1e5 everywhere, safety
    /// factor = 2500 everywhere, `min_safety_factor = Some(2500)` and
    /// `pass = Some(true)` with the default required factor 1.0, a maximum
    /// displacement extremum on the XMAX face (x = 1), and all standard
    /// fields with the contracts §12.2 names/locations/components.
    #[test]
    fn uniaxial_patch_test_packages_standard_fields_and_summary() {
        const SIGMA: f64 = 1.0e5;
        const YIELD: f64 = 250.0e6;
        const REQUIRED_SF: f64 = 2500.0;
        // The patch-test solve is exact to solver precision; 1e-7 relative
        // leaves ample room for round-off while still catching a wrong
        // factor (e.g. an unhalved component or wrong modulus).
        const TOL: f64 = 1.0e-7;

        let (case, mesh, sol, ss, rx, rs) = package_uniaxial(Some(YIELD), None);
        let n_nodes = mesh.n_nodes();
        let n_tets = mesh.n_tets();

        assert_eq!(rs.analysis, AnalysisKind::StructuralStatic);
        match &rs.mesh {
            ResultMesh::Tet10(m) => {
                assert_eq!(m.n_nodes(), n_nodes);
                assert_eq!(m.n_tets(), n_tets);
                assert_eq!(m.nodes, mesh.nodes);
            }
            other => panic!("expected Tet10 mesh, got {other:?}"),
        }
        assert_eq!(rs.steps.len(), 1);
        let step = &rs.steps[0];
        assert_eq!(step.id, "static");
        assert_eq!(step.label, "Static");
        assert_eq!(step.time, None);
        assert_eq!(step.frequency_hz, None);

        // Standard fields, in contracts §12.2 order (no element_quality
        // because no quality report was supplied).
        let names: Vec<&str> = step.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                DISPLACEMENT,
                DISPLACEMENT_MAG,
                STRESS,
                STRAIN,
                VON_MISES,
                PRINCIPAL_STRESS,
                EQUIVALENT_STRAIN,
                SAFETY_FACTOR,
                MATERIAL_ID,
            ]
        );
        let expected_shapes = [
            (DISPLACEMENT, Location::Node, 3, n_nodes),
            (DISPLACEMENT_MAG, Location::Node, 1, n_nodes),
            (STRESS, Location::Node, 6, n_nodes),
            (STRAIN, Location::Node, 6, n_nodes),
            (VON_MISES, Location::Node, 1, n_nodes),
            (PRINCIPAL_STRESS, Location::Node, 3, n_nodes),
            (EQUIVALENT_STRAIN, Location::Node, 1, n_nodes),
            (SAFETY_FACTOR, Location::Node, 1, n_nodes),
            (MATERIAL_ID, Location::Element, 1, n_tets),
        ];
        for (name, location, components, entities) in expected_shapes {
            let field = field(&rs, name);
            assert_eq!(field.location, location, "{name}");
            assert_eq!(field.components, components, "{name}");
            assert_eq!(field.n_entities(), entities, "{name}");
        }

        // von Mises = σ everywhere, principal stress [σ, 0, 0], SF = 2500.
        let von_mises_field = field(&rs, VON_MISES);
        let safety_field = field(&rs, SAFETY_FACTOR);
        let principal_field = field(&rs, PRINCIPAL_STRESS);
        for node in 0..n_nodes {
            assert_relative_eq!(von_mises_field.get(node)[0], SIGMA, max_relative = TOL);
            assert_relative_eq!(safety_field.get(node)[0], YIELD / SIGMA, max_relative = TOL);
            assert_relative_eq!(principal_field.get(node)[0], SIGMA, max_relative = TOL);
            assert_relative_eq!(principal_field.get(node)[1], 0.0, epsilon = SIGMA * TOL);
            assert_relative_eq!(principal_field.get(node)[2], 0.0, epsilon = SIGMA * TOL);
        }

        // Strain tensor shear: for the uniaxial state γ = 0, so ε_xy = 0.
        // Absolute 1e-12 is far below the axial strain scale σ/E = 5e-7
        // while absorbing f64 solver/recovery round-off.
        let strain = field(&rs, STRAIN);
        for node in 0..n_nodes {
            for component in [3, 4, 5] {
                assert_relative_eq!(strain.get(node)[component], 0.0, epsilon = 1.0e-12);
            }
        }

        // material_id is the resolved material index 0 on every element.
        let material_id = field(&rs, MATERIAL_ID);
        assert!(material_id.data.iter().all(|&v| v == 0.0));

        // Summary.
        let Summary::StructuralStatic(summary) = &rs.summary else {
            panic!("expected StructuralStatic summary, got {:?}", rs.summary);
        };
        assert_relative_eq!(summary.max_von_mises.value, SIGMA, max_relative = TOL);
        assert_eq!(
            summary.max_von_mises.location,
            mesh.nodes[summary.max_von_mises.entity as usize]
        );
        assert_relative_eq!(summary.max_von_mises_gauss, SIGMA, max_relative = TOL);
        let min_sf = summary
            .min_safety_factor
            .as_ref()
            .expect("yield strength present");
        assert_relative_eq!(min_sf.value, REQUIRED_SF, max_relative = TOL);
        assert_eq!(min_sf.location, mesh.nodes[min_sf.entity as usize]);
        assert_eq!(summary.required_safety_factor, 1.0);
        assert_eq!(summary.pass, Some(true));
        assert_eq!(summary.reactions, rx);
        assert!(summary.remote_points.is_empty());
        assert_eq!(summary.solve, sol.stats);
        assert_eq!(summary.mesh.n_nodes, n_nodes);
        assert_eq!(summary.mesh.n_elements, n_tets);
        assert_eq!(summary.mesh.min_quality, None);
        assert_eq!(summary.mesh.avg_quality, None);
        let total_mass = summary.total_mass.expect("density present");
        // Volume = 1 × 0.1 × 0.1 = 0.01 m³, ρ = 7850 kg/m³.
        assert_relative_eq!(total_mass, 78.5, max_relative = 1.0e-9);
        assert_eq!(case.output.min_safety_factor, 1.0);
        assert_eq!(ss.stress.len(), n_nodes);
        assert!(summary.max_displacement.value > 0.0);

        // Max displacement extremum is on the XMAX face (x = 1).
        let max_disp = &summary.max_displacement;
        assert_eq!(max_disp.location, mesh.nodes[max_disp.entity as usize]);
        assert_relative_eq!(max_disp.location[0], 1.0, epsilon = 1.0e-12);
        assert_relative_eq!(
            max_disp.value,
            norm(sol.displacement[max_disp.entity as usize]),
            max_relative = 1.0e-12
        );
    }

    /// Acceptance: a material without yield strength produces no
    /// `safety_factor` field and `min_safety_factor: None` (with `pass: None`).
    #[test]
    fn material_without_yield_omits_safety_factor() {
        let (_case, _mesh, _sol, _ss, _rx, rs) = package_uniaxial(None, None);
        let Summary::StructuralStatic(summary) = &rs.summary else {
            panic!("expected StructuralStatic summary, got {:?}", rs.summary);
        };
        assert!(
            !rs.steps[0]
                .fields
                .iter()
                .any(|field| field.name == SAFETY_FACTOR),
            "no safety_factor field may be written without yield strength"
        );
        assert_eq!(summary.min_safety_factor, None);
        assert_eq!(summary.pass, None);
        assert_eq!(summary.required_safety_factor, 1.0);
        // The remaining standard fields are still present.
        for required in [
            DISPLACEMENT,
            DISPLACEMENT_MAG,
            STRESS,
            STRAIN,
            VON_MISES,
            PRINCIPAL_STRESS,
            EQUIVALENT_STRAIN,
            MATERIAL_ID,
        ] {
            assert!(
                rs.steps[0]
                    .fields
                    .iter()
                    .any(|field| field.name == required),
                "missing field {required}"
            );
        }
    }

    /// Synthetic packaging checks: a nonzero engineering shear `γ_xy` is
    /// stored as tensor shear `ε_xy = γ_xy / 2`, the optional
    /// `element_quality` field and mesh quality stats appear only when a
    /// [`MeshQualityReport`] is supplied, and all component values are
    /// passed through entity-major.
    #[test]
    fn strain_shear_is_halved_and_element_quality_is_optional() {
        let (case, mesh) = uniaxial_input(None);
        let input = fem_input(&case, &mesh);
        let n_nodes = mesh.n_nodes();

        let sol = StaticSolution {
            displacement: vec![[0.0; 3]; n_nodes],
            u_full: Vec::new(),
            remote_points: Vec::new(),
            stats: SolveStats::default(),
        };
        let stress = [10.0, 2.0, -1.0, 3.0, 4.0, 5.0];
        let engineering_strain = [0.01, -0.005, -0.005, 0.004, 0.002, 0.006];
        let ss = NodalStressStrain {
            stress: vec![stress; n_nodes],
            strain: vec![engineering_strain; n_nodes],
            max_von_mises_gauss: (11.5, 0),
        };

        let without_quality =
            static_result_set(&input, Arc::new(mesh.clone()), &sol, &ss, Vec::new(), None)
                .expect("result set without quality");
        assert!(
            !without_quality.steps[0]
                .fields
                .iter()
                .any(|field| field.name == ELEMENT_QUALITY),
            "element_quality must be omitted when no report is supplied"
        );
        let strain = field(&without_quality, STRAIN);
        for node in 0..n_nodes {
            let values = strain.get(node);
            assert_relative_eq!(values[0], engineering_strain[0], epsilon = 1e-15);
            assert_relative_eq!(values[1], engineering_strain[1], epsilon = 1e-15);
            assert_relative_eq!(values[2], engineering_strain[2], epsilon = 1e-15);
            // Tensor shear: engineering γ_xy, γ_yz, γ_xz halved.
            assert_relative_eq!(values[3], engineering_strain[3] / 2.0, epsilon = 1e-15);
            assert_relative_eq!(values[4], engineering_strain[4] / 2.0, epsilon = 1e-15);
            assert_relative_eq!(values[5], engineering_strain[5] / 2.0, epsilon = 1e-15);
        }
        let stress_field = field(&without_quality, STRESS);
        for node in 0..n_nodes {
            assert_eq!(stress_field.get(node), stress.as_slice());
        }
        let von_mises_field = field(&without_quality, VON_MISES);
        for node in 0..n_nodes {
            assert_relative_eq!(
                von_mises_field.get(node)[0],
                von_mises(&stress),
                max_relative = 1e-15
            );
        }
        let Summary::StructuralStatic(summary) = &without_quality.summary else {
            panic!("expected StructuralStatic summary");
        };
        assert_eq!(summary.mesh.min_quality, None);
        assert_eq!(summary.mesh.avg_quality, None);

        // With a quality report: field is present with the per-tet values
        // and the summary picks up min/avg quality.
        let report = fema_mesh::quality_report(&mesh);
        let with_quality = static_result_set(
            &input,
            Arc::new(mesh.clone()),
            &sol,
            &ss,
            Vec::new(),
            Some(&report),
        )
        .expect("result set with quality");
        let element_quality = field(&with_quality, ELEMENT_QUALITY);
        assert_eq!(element_quality.location, Location::Element);
        assert_eq!(element_quality.components, 1);
        assert_eq!(element_quality.n_entities(), mesh.n_tets());
        let expected = fema_mesh::element_quality(&mesh);
        for (actual, expected) in element_quality.data.iter().zip(&expected) {
            assert_relative_eq!(*actual, *expected, max_relative = 1e-15, epsilon = 1e-15);
        }
        let Summary::StructuralStatic(summary) = &with_quality.summary else {
            panic!("expected StructuralStatic summary");
        };
        assert_eq!(summary.mesh.min_quality, Some(report.min_quality));
        assert_eq!(summary.mesh.avg_quality, Some(report.avg_quality));
    }

    /// Mismatched solver outputs are rejected with a clear `Invalid` error
    /// instead of producing a malformed result set.
    #[test]
    fn mismatched_output_lengths_are_rejected() {
        let (case, mesh) = uniaxial_input(Some(250.0e6));
        let input = fem_input(&case, &mesh);
        let n_nodes = mesh.n_nodes();
        let sol = StaticSolution {
            displacement: vec![[0.0; 3]; n_nodes],
            u_full: Vec::new(),
            remote_points: Vec::new(),
            stats: SolveStats::default(),
        };
        let ss = NodalStressStrain {
            stress: vec![[0.0; 6]; n_nodes - 1],
            strain: vec![[0.0; 6]; n_nodes],
            max_von_mises_gauss: (0.0, 0),
        };
        let err = static_result_set(&input, Arc::new(mesh), &sol, &ss, Vec::new(), None)
            .expect_err("stress length mismatch");
        assert!(matches!(err, StructuralError::Invalid(_)), "got {err:?}");
        assert!(err.to_string().contains("nodal stress"), "{err}");
    }

    fn modal_solution(
        frequencies_hz: Vec<f64>,
        modes: Vec<Vec<Vec3>>,
        participation: Vec<ModeParticipation>,
        rigid: Vec<bool>,
    ) -> ModalSolution {
        let eigenvalues = frequencies_hz
            .iter()
            .map(|f| (2.0 * std::f64::consts::PI * f).powi(2))
            .collect();
        ModalSolution {
            frequencies_hz,
            eigenvalues,
            modes,
            participation,
            total_mass: 78.5,
            rigid,
        }
    }

    fn modal_participation(factor: Vec3, fraction: Vec3) -> ModeParticipation {
        ModeParticipation {
            factor,
            effective_mass: [fraction[0] * 78.5, fraction[1] * 78.5, fraction[2] * 78.5],
            fraction,
            cumulative: fraction,
        }
    }

    /// Acceptance: a 2-mode fixture produces `mode_001`/`mode_002` steps with
    /// the contract labels, `MODE_SHAPE`/`MODE_SHAPE_MAG` node fields of the
    /// right lengths, display-normalized shapes (max magnitude 1) and a
    /// modal summary carrying participation (not a result step).
    #[test]
    fn modal_result_set_packages_two_modes_with_normalized_shapes() {
        let (case, mesh) = uniaxial_input(None);
        let input = fem_input(&case, &mesh);
        let n_nodes = mesh.n_nodes();

        let mut mode_one = vec![[0.0; 3]; n_nodes];
        // Magnitude 5e-5 at node 0 (the raw mass-normalized scale): after
        // display normalization [3, 4, 0] → [0.6, 0.8, 0].
        mode_one[0] = [3.0e-5, 4.0e-5, 0.0];
        mode_one[1] = [0.0, 0.0, -2.5e-5];
        let mut mode_two = vec![[0.0; 3]; n_nodes];
        mode_two[0] = [0.0, 1.0e-6, 0.0];
        mode_two[n_nodes - 1] = [0.0, 0.0, 4.0e-6];

        let participation = vec![
            modal_participation([0.5, 0.0, 0.0], [0.25, 0.0, 0.0]),
            modal_participation([0.0, 0.25, 0.0], [0.0, 0.125, 0.0]),
        ];
        let sol = modal_solution(
            vec![417.8, 912.3],
            vec![mode_one, mode_two],
            participation.clone(),
            vec![false, false],
        );
        let mesh_stats = MeshStats {
            n_nodes,
            n_elements: mesh.n_tets(),
            min_quality: Some(0.4),
            avg_quality: Some(0.8),
        };
        let solve = SolveStats {
            n_dofs: 3 * n_nodes,
            n_eq: 18,
            nnz: 123,
            assemble_s: 0.1,
            factor_s: 0.2,
            solve_s: 0.3,
        };
        let mesh = Arc::new(mesh);

        let rs = modal_result_set(&input, &sol, Arc::clone(&mesh), &mesh_stats, &solve)
            .expect("modal result set");

        assert_eq!(rs.analysis, AnalysisKind::StructuralModal);
        match &rs.mesh {
            ResultMesh::Tet10(m) => {
                assert!(
                    Arc::ptr_eq(m, &mesh),
                    "the supplied Arc<Mesh> must be shared, not cloned"
                );
                assert_eq!(m.nodes, mesh.nodes);
            }
            other => panic!("expected Tet10 mesh, got {other:?}"),
        }
        assert_eq!(rs.steps.len(), 2);

        let expected_steps = [
            ("mode_001", "Mode 1 — 417.8 Hz", 417.8),
            ("mode_002", "Mode 2 — 912.3 Hz", 912.3),
        ];
        for (step, (id, label, frequency_hz)) in rs.steps.iter().zip(expected_steps) {
            assert_eq!(step.id, id);
            assert_eq!(step.label, label);
            assert_eq!(step.time, None);
            assert_eq!(step.frequency_hz, Some(frequency_hz));
            let names: Vec<&str> = step
                .fields
                .iter()
                .map(|field| field.name.as_str())
                .collect();
            assert_eq!(names, vec![MODE_SHAPE, MODE_SHAPE_MAG]);

            let shape = &step.fields[0];
            assert_eq!(shape.location, Location::Node);
            assert_eq!(shape.components, 3);
            assert_eq!(shape.data.len(), 3 * n_nodes);
            let magnitude = &step.fields[1];
            assert_eq!(magnitude.location, Location::Node);
            assert_eq!(magnitude.components, 1);
            assert_eq!(magnitude.data.len(), n_nodes);

            let max_magnitude = magnitude.data.iter().copied().fold(0.0_f64, f64::max);
            // Normalization is exact to round-off; 1e-12 relative tolerance.
            assert_relative_eq!(max_magnitude, 1.0, max_relative = 1.0e-12);
            assert_eq!(shape.magnitude(), magnitude.data);
        }

        // The raw tiny mass-normalized values are replaced by the normalized
        // display shape: mode 1 node 0 = [0.6, 0.8, 0], node 1 = [0, 0, -0.5].
        let shape = &rs.steps[0].fields[0];
        for (actual, expected) in shape.get(0).iter().zip([0.6, 0.8, 0.0]) {
            assert_relative_eq!(*actual, expected, epsilon = 1.0e-12);
        }
        for (actual, expected) in shape.get(1).iter().zip([0.0, 0.0, -0.5]) {
            assert_relative_eq!(*actual, expected, epsilon = 1.0e-12);
        }
        assert_relative_eq!(rs.steps[0].fields[1].get(0)[0], 1.0, epsilon = 1.0e-12);
        assert_relative_eq!(rs.steps[0].fields[1].get(1)[0], 0.5, epsilon = 1.0e-12);

        // Mode 2 peaks at the last node with magnitude 1; node 0 is 0.25.
        let mode_two_shape = &rs.steps[1].fields[0];
        for (actual, expected) in mode_two_shape.get(n_nodes - 1).iter().zip([0.0, 0.0, 1.0]) {
            assert_relative_eq!(*actual, expected, epsilon = 1.0e-12);
        }
        assert_relative_eq!(rs.steps[1].fields[1].get(0)[0], 0.25, epsilon = 1.0e-12);

        let Summary::StructuralModal(summary) = &rs.summary else {
            panic!("expected StructuralModal summary, got {:?}", rs.summary);
        };
        assert_eq!(summary.modes.len(), 2);
        assert_eq!(summary.modes[0].index, 1);
        assert_eq!(summary.modes[0].frequency_hz, 417.8);
        assert!(!summary.modes[0].rigid);
        assert_eq!(summary.modes[0].participation, participation[0]);
        assert_eq!(summary.modes[1].index, 2);
        assert_eq!(summary.modes[1].frequency_hz, 912.3);
        assert!(!summary.modes[1].rigid);
        assert_eq!(summary.modes[1].participation, participation[1]);
        assert_eq!(summary.total_mass, 78.5);
        assert_eq!(summary.mesh, mesh_stats);
        assert_eq!(summary.solve, solve);
    }

    /// Acceptance: `modal_summary` carries `ModeInfo` entries with
    /// participation, total mass, mesh stats and the supplied solve stats, and
    /// round-trips through `serde_json` as a tagged `Summary`.
    #[test]
    fn modal_summary_roundtrips_through_serde_json() {
        let (_case, mesh) = uniaxial_input(None);
        let n_nodes = mesh.n_nodes();
        let participation = vec![
            modal_participation([0.5, 0.0, 0.0], [0.25, 0.0, 0.0]),
            modal_participation([0.0, 0.25, 0.0], [0.0, 0.125, 0.0]),
        ];
        let sol = modal_solution(
            vec![0.0, 417.8],
            vec![vec![[0.0; 3]; n_nodes], vec![[1.0, 0.0, 0.0]; n_nodes]],
            participation.clone(),
            vec![true, false],
        );
        let mesh_stats = MeshStats {
            n_nodes,
            n_elements: mesh.n_tets(),
            min_quality: Some(0.5),
            avg_quality: Some(0.9),
        };
        let solve = SolveStats {
            n_dofs: 3 * n_nodes,
            n_eq: 18,
            nnz: 123,
            assemble_s: 0.1,
            factor_s: 0.2,
            solve_s: 0.3,
        };

        let summary = modal_summary(&sol, &mesh_stats, &solve).expect("modal summary");
        assert_eq!(summary.total_mass, 78.5);
        assert_eq!(summary.mesh, mesh_stats);
        assert_eq!(summary.solve, solve);
        assert_eq!(
            summary.modes,
            vec![
                ModeInfo {
                    index: 1,
                    frequency_hz: 0.0,
                    rigid: true,
                    participation: participation[0].clone(),
                },
                ModeInfo {
                    index: 2,
                    frequency_hz: 417.8,
                    rigid: false,
                    participation: participation[1].clone(),
                },
            ]
        );

        let wrapped = Summary::StructuralModal(summary.clone());
        let json = serde_json::to_string(&wrapped).expect("serialize modal summary");
        assert!(json.contains(r#""kind":"structural_modal""#), "{json}");
        assert!(json.contains(r#""participation""#), "{json}");
        let back: Summary = serde_json::from_str(&json).expect("deserialize modal summary");
        assert_eq!(back, wrapped);

        let direct_json = serde_json::to_string(&summary).expect("serialize ModalSummary");
        let direct_back: ModalSummary =
            serde_json::from_str(&direct_json).expect("deserialize ModalSummary");
        assert_eq!(direct_back, summary);
    }

    /// Rigid modes get the `" (rigid)"` label suffix, frequencies above 10⁴ Hz
    /// use scientific notation, and an all-zero mode shape is packaged as
    /// zeros without NaNs.
    #[test]
    fn mode_labels_mark_rigid_and_scientific_above_10khz() {
        let (case, mesh) = uniaxial_input(None);
        let input = fem_input(&case, &mesh);
        let n_nodes = mesh.n_nodes();
        let sol = modal_solution(
            vec![0.0, 12_500.0],
            vec![vec![[0.0; 3]; n_nodes], vec![[0.0, 0.0, 2.0]; n_nodes]],
            vec![ModeParticipation::default(); 2],
            vec![true, false],
        );
        let mesh_stats = MeshStats {
            n_nodes,
            n_elements: mesh.n_tets(),
            min_quality: None,
            avg_quality: None,
        };
        let solve = SolveStats {
            n_dofs: 3 * n_nodes,
            n_eq: 18,
            nnz: 123,
            assemble_s: 0.1,
            factor_s: 0.2,
            solve_s: 0.3,
        };

        let rs = modal_result_set(&input, &sol, Arc::new(mesh), &mesh_stats, &solve)
            .expect("modal result set");
        assert_eq!(rs.steps[0].label, "Mode 1 — 0.0 Hz (rigid)");
        assert_eq!(rs.steps[1].label, "Mode 2 — 1.250e4 Hz");
        // Exactly 10⁴ Hz is not "above" the threshold: one decimal.
        assert_eq!(mode_label(3, 10_000.0, false), "Mode 3 — 10000.0 Hz");

        // Zero mode shape stays zero (no division by zero / NaN).
        assert!(
            rs.steps[0]
                .fields
                .iter()
                .flat_map(|field| field.data.iter())
                .all(|&value| value == 0.0 && !value.is_nan())
        );
        // A nonzero mode with magnitude 2 everywhere is normalized to 1.
        assert!(
            rs.steps[1].fields[1]
                .data
                .iter()
                .all(|&value| (value - 1.0).abs() <= 1.0e-12)
        );
    }

    /// W11-2: inconsistent modal solution vectors, wrong per-mode node
    /// counts, and mismatched mesh statistics are rejected with clear
    /// `Invalid` errors instead of silently fabricating fallback values.
    #[test]
    fn modal_solution_and_mesh_stat_mismatches_are_rejected() {
        let (case, mesh) = uniaxial_input(None);
        let input = fem_input(&case, &mesh);
        let n_nodes = mesh.n_nodes();
        let base = modal_solution(
            vec![417.8, 912.3],
            vec![vec![[0.0; 3]; n_nodes]; 2],
            vec![
                modal_participation([0.5, 0.0, 0.0], [0.25, 0.0, 0.0]),
                modal_participation([0.0, 0.25, 0.0], [0.0, 0.125, 0.0]),
            ],
            vec![false, false],
        );
        let mesh_stats = MeshStats {
            n_nodes,
            n_elements: mesh.n_tets(),
            min_quality: Some(0.5),
            avg_quality: Some(0.9),
        };
        let solve = SolveStats {
            n_dofs: 3 * n_nodes,
            n_eq: 18,
            nnz: 123,
            assemble_s: 0.1,
            factor_s: 0.2,
            solve_s: 0.3,
        };

        let valid = modal_result_set(&input, &base, Arc::new(mesh.clone()), &mesh_stats, &solve);
        assert!(valid.is_ok(), "{valid:?}");

        let check_solution = |sol: &ModalSolution, what: &str, needle: &str| {
            let err = modal_result_set(&input, sol, Arc::new(mesh.clone()), &mesh_stats, &solve)
                .expect_err(what);
            assert!(
                matches!(&err, StructuralError::Invalid(_)),
                "{what}: got {err:?}"
            );
            assert!(err.to_string().contains(needle), "{what}: {err}");

            let err = modal_summary(sol, &mesh_stats, &solve).expect_err(what);
            assert!(
                matches!(&err, StructuralError::Invalid(_)),
                "{what}: got {err:?}"
            );
            assert!(err.to_string().contains(needle), "{what}: {err}");
        };

        let mut bad = base.clone();
        bad.eigenvalues.pop();
        check_solution(&bad, "eigenvalue count", "eigenvalues");

        let mut bad = base.clone();
        bad.modes.pop();
        check_solution(&bad, "mode shape count", "mode shapes");

        let mut bad = base.clone();
        bad.participation.pop();
        check_solution(&bad, "participation count", "participation");

        let mut bad = base.clone();
        bad.rigid.pop();
        check_solution(&bad, "rigid flag count", "rigid flags");

        let mut bad = base.clone();
        bad.modes[1].pop();
        check_solution(&bad, "mode node count", "mode 2");

        // Mesh statistics must describe the supplied mesh.
        let bad_stats = MeshStats {
            n_nodes: n_nodes - 1,
            ..mesh_stats.clone()
        };
        let err = modal_result_set(&input, &base, Arc::new(mesh.clone()), &bad_stats, &solve)
            .expect_err("mesh node statistics");
        assert!(matches!(&err, StructuralError::Invalid(_)), "{err:?}");
        assert!(err.to_string().contains("mesh statistics"), "{err}");

        let bad_stats = MeshStats {
            n_elements: mesh.n_tets() - 1,
            ..mesh_stats
        };
        let err = modal_result_set(&input, &base, Arc::new(mesh.clone()), &bad_stats, &solve)
            .expect_err("mesh element statistics");
        assert!(matches!(&err, StructuralError::Invalid(_)), "{err:?}");
        assert!(err.to_string().contains("mesh statistics"), "{err}");

        // The supplied Arc mesh must agree with the analysis input mesh.
        let other_mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 0.1, 0.1],
            divisions: [1, 1, 1],
        });
        let err = modal_result_set(&input, &base, Arc::new(other_mesh), &mesh_stats, &solve)
            .expect_err("mesh/input mismatch");
        assert!(matches!(&err, StructuralError::Invalid(_)), "{err:?}");
        assert!(err.to_string().contains("supplied mesh"), "{err}");
    }
}
