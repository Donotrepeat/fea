//! Thermal results packaging — task M3-11 (contracts §11, §12).
//!
//! Turns the solvers' [`SteadySolution`]/[`TransientSolution`] into a
//! [`ResultSet`] with a [`ThermalSummary`] and writes the thermal VTK time
//! series:
//!
//! * **Steady state** — one step `id = "final"`, label `"Steady state"`,
//!   fields `temperature` (node scalar, K) and `heat_flux` (node vector,
//!   W/m²). [`write_thermal_result_set_vtk`] writes it to
//!   `vtk/final.vtu` (contracts §12.4) and no PVD collection.
//! * **Transient** — one step per snapshot, with time-based step ids
//!   (`t_000010` for `t = 10 s`), label `"t = 10 s"` and `time` set, and the
//!   same `temperature` + `heat_flux` fields at each snapshot (the heat flux
//!   at the uniform `t = 0` state is zero). [`write_thermal_result_set_vtk`]
//!   writes `vtk/thermal_000000.vtu`, `vtk/thermal_000001.vtu`, … (snapshot
//!   order) plus the ParaView collection `vtk/thermal.pvd` referencing those
//!   files by their physical timesteps.
//! * **Summary** — [`ThermalSummary`] carries the maximum/minimum temperature
//!   [`Extremum`](fema_post::Extremum)s at the final state, the boundary
//!   [`GroupHeatFlow`]s at the final state, their net energy balance
//!   `energy_balance_w` [W] (sum of the group flows, positive = leaving the
//!   body; near zero at steady energy balance), the probe histories (transient:
//!   `ProbeHistory` built from the case probes and
//!   [`TransientSolution::probe_times`]/[`TransientSolution::probe_values`];
//!   never stored as fields), mesh counts and solver statistics.
//!
//! Probe values intentionally never become [`Field`]s: they live only in
//! `summary.json` via [`ProbeHistory`], as required by contracts §12.3.
//!
//! # PVD format
//!
//! The PVD file is the ParaView XML collection format:
//!
//! ```xml
//! <?xml version="1.0"?>
//! <VTKFile type="Collection" version="0.1">
//!   <Collection>
//!     <DataSet timestep="0" group="" part="0" file="thermal_000000.vtu"/>
//!   </Collection>
//! </VTKFile>
//! ```
//!
//! The task brief sketches the entries as `<DataSet t="…" file="…"/>`; the
//! actual ParaView attribute is `timestep` (not `t`), so that is what is
//! written here (with `part="0"` and an empty `group`, the standard
//! single-piece time-series entry). Paths are relative to `vtk/`, where the
//! PVD lives, so ParaView resolves them directly.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::Arc;

use fema_core::case::AnalysisKind;
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_post::VtkError;
use fema_post::derived::{extremum_max, extremum_min};
use fema_post::names::{HEAT_FLUX, TEMPERATURE};
use fema_post::results::{Field, Location, ResultMesh, ResultSet, ResultStep};
use fema_post::store::ResultsDir;
use fema_post::summary::{
    GroupHeatFlow, MeshStats, ProbeHistory, SolveStats, Summary, ThermalSummary,
};
use fema_post::vtu::{VtuEncoding, write_vtu_tet10};

use crate::error::ThermalError;
use crate::flux::recover_heat_flux;
use crate::heat_flow::boundary_heat_flows;
use crate::model::ThermalModel;
use crate::steady::SteadySolution;
use crate::transient::TransientSolution;

/// Packages a steady thermal solve into a [`ResultSet`] (contracts §11,
/// §12.1, §12.3; task M3-11).
///
/// One step `id = "final"`, label `"Steady state"`, with the nodal
/// `temperature` (node, 1 component, K) and recovered nodal `heat_flux`
/// (node, 3 components, W/m²) fields. The summary is [`Summary::Thermal`]
/// with `transient = false`, the temperature extrema and boundary heat flows
/// at the solved state, no probes, `newton_iterations = None` for the linear
/// path (or `Some(n)` when radiation required Newton iterations), the mesh
/// counts and [`SteadySolution::stats`].
///
/// # Errors
/// [`ThermalError::LengthMismatch`] when the solution temperature length does
/// not match the mesh; [`ThermalError::Group`] / [`ThermalError::InvalidBc`]
/// from the heat-flow accounting; [`ThermalError::Fem`] /
/// [`ThermalError::MaterialTableIndex`] / [`ThermalError::KTensorIndex`]
/// from heat-flux recovery.
pub fn steady_result_set(
    input: &FemInput,
    model: &ThermalModel,
    solution: &SteadySolution,
) -> Result<ResultSet, ThermalError> {
    let heat_flux = recover_heat_flux(input, model, &solution.temperature)?;
    let newton_iterations = (solution.newton_iterations > 0).then_some(solution.newton_iterations);
    let summary = thermal_summary(
        input,
        model,
        &solution.temperature,
        false,
        Vec::new(),
        newton_iterations,
        solution.stats.clone(),
    )?;

    let step = ResultStep {
        id: "final".to_owned(),
        label: "Steady state".to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![
            Field::scalar(TEMPERATURE, Location::Node, solution.temperature.clone()),
            Field::vector(HEAT_FLUX, Location::Node, &heat_flux),
        ],
    };

    Ok(ResultSet {
        analysis: AnalysisKind::ThermalSteady,
        mesh: ResultMesh::Tet10(Arc::new(input.mesh.clone())),
        steps: vec![step],
        summary: Summary::Thermal(summary),
    })
}

/// Packages a transient thermal solve into a [`ResultSet`] (contracts §11,
/// §12.1, §12.3; task M3-11).
///
/// One [`ResultStep`] per entry of [`TransientSolution::snapshot_times`]:
/// * `id` is time-derived, zero-padded to six whole-second digits
///   (`t_000000` for `t = 0 s`, `t_000010` for `t = 10 s`; fractional times
///   keep their fractional part so ids stay unique);
/// * `label` is `"t = <time> s"` (for example `"t = 10 s"`);
/// * `time` is `Some(t)`;
/// * fields are the snapshot's nodal `temperature` (node, 1 component, K)
///   and recovered nodal `heat_flux` (node, 3 components, W/m²).
///
/// The summary is [`Summary::Thermal`] with `transient = true`, temperature
/// extrema and boundary heat flows at [`TransientSolution::final_temperature`],
/// one [`ProbeHistory`] per probe (case name/point plus the solver's
/// `probe_times`/`probe_values`), `newton_iterations = None` (per-step Newton
/// rounds are not retained by [`TransientSolution`]), mesh counts and the
/// solver totals available from the model (the time loop's wall-clock timings
/// are not carried by [`TransientSolution`] in contracts §11, so the timing
/// fields are zero).
///
/// # Errors
/// [`ThermalError::LengthMismatch`] when `snapshots` and `snapshot_times`
/// differ in length, when `probe_values` does not have one history per
/// `case.probes` entry, when a probe history's length differs from
/// `probe_times`, or when a snapshot or the final temperature does not match
/// the mesh; [`ThermalError::Group`] / [`ThermalError::InvalidBc`] from the
/// heat-flow accounting and [`ThermalError::Fem`] /
/// [`ThermalError::MaterialTableIndex`] / [`ThermalError::KTensorIndex`]
/// from heat-flux recovery.
pub fn transient_result_set(
    input: &FemInput,
    model: &ThermalModel,
    solution: &TransientSolution,
) -> Result<ResultSet, ThermalError> {
    if solution.snapshots.len() != solution.snapshot_times.len() {
        return Err(ThermalError::LengthMismatch {
            field: "snapshots",
            expected: solution.snapshot_times.len(),
            got: solution.snapshots.len(),
        });
    }
    if solution.probe_values.len() != input.case.probes.len() {
        return Err(ThermalError::LengthMismatch {
            field: "probe_values",
            expected: input.case.probes.len(),
            got: solution.probe_values.len(),
        });
    }
    for values in &solution.probe_values {
        if values.len() != solution.probe_times.len() {
            return Err(ThermalError::LengthMismatch {
                field: "probe_values",
                expected: solution.probe_times.len(),
                got: values.len(),
            });
        }
    }

    let mut steps = Vec::with_capacity(solution.snapshot_times.len());
    for (time, temperature) in solution.snapshot_times.iter().zip(&solution.snapshots) {
        let heat_flux = recover_heat_flux(input, model, temperature)?;
        steps.push(ResultStep {
            id: time_step_id(*time),
            label: format!("t = {time} s"),
            time: Some(*time),
            frequency_hz: None,
            fields: vec![
                Field::scalar(TEMPERATURE, Location::Node, temperature.clone()),
                Field::vector(HEAT_FLUX, Location::Node, &heat_flux),
            ],
        });
    }

    let probes: Vec<ProbeHistory> = solution
        .probe_values
        .iter()
        .zip(&input.case.probes)
        .map(|(values, probe)| ProbeHistory {
            name: probe.name.clone(),
            point: probe.point,
            times: solution.probe_times.clone(),
            values: values.clone(),
        })
        .collect();

    let solve = transient_solve_stats(model);
    let summary = thermal_summary(
        input,
        model,
        &solution.final_temperature,
        true,
        probes,
        None,
        solve,
    )?;

    Ok(ResultSet {
        analysis: AnalysisKind::ThermalTransient,
        mesh: ResultMesh::Tet10(Arc::new(input.mesh.clone())),
        steps,
        summary: Summary::Thermal(summary),
    })
}

/// Builds the [`ThermalSummary`] of a thermal run from its final nodal
/// temperature field (contracts §12.3; task M3-11).
///
/// `temperature` is the final nodal state [K] (`SteadySolution::temperature`
/// or `TransientSolution::final_temperature`), `transient` distinguishes the
/// two analysis kinds, `probes` carries the `ProbeHistory` entries
/// (empty for steady state), `newton_iterations` is `None` for the linear
/// path / transient runs, and `solve` are the solver statistics. Maximum and
/// minimum temperature come from the M0-15 [`extremum_max`]/[`extremum_min`]
/// helpers; boundary heat flows are evaluated with [`boundary_heat_flows`]
/// at the same final state. `MeshStats` records the node and element counts
/// (quality metrics are not computed here and stay `None`).
///
/// # Errors
/// [`ThermalError::LengthMismatch`] when `temperature` has one entry per
/// mesh node is violated; every error of [`boundary_heat_flows`].
pub fn thermal_summary(
    input: &FemInput,
    model: &ThermalModel,
    temperature: &[f64],
    transient: bool,
    probes: Vec<ProbeHistory>,
    newton_iterations: Option<u32>,
    solve: SolveStats,
) -> Result<ThermalSummary, ThermalError> {
    let heat_flows: Vec<GroupHeatFlow> = boundary_heat_flows(input, model, temperature)?;
    let locations: &[Vec3] = &input.mesh.nodes;
    let max_temperature = extremum_max(temperature, locations);
    let min_temperature = extremum_min(temperature, locations);
    let mesh = MeshStats {
        n_nodes: input.mesh.n_nodes(),
        n_elements: input.mesh.n_tets(),
        min_quality: None,
        avg_quality: None,
    };
    let energy_balance_w = heat_flows.iter().map(|flow| flow.watts).sum();
    Ok(ThermalSummary {
        transient,
        max_temperature,
        min_temperature,
        heat_flows,
        energy_balance_w: Some(energy_balance_w),
        probes,
        newton_iterations,
        mesh,
        solve,
    })
}

/// Writes the VTK output of a thermal [`ResultSet`] into `dir`'s `vtk/`
/// subdirectory (contracts §12.4; task M3-11) and returns the relative paths
/// of all written files.
///
/// * **Steady** ([`AnalysisKind::ThermalSteady`]) — one step
///   (`id = "final"`), written to `vtk/final.vtu`; no `.pvd` file.
/// * **Transient** ([`AnalysisKind::ThermalTransient`]) — one file per
///   snapshot in order, `vtk/thermal_000000.vtu`, `vtk/thermal_000001.vtu`,
///   …, plus the ParaView collection `vtk/thermal.pvd`. Each `DataSet` entry
///   carries the step's physical `time` as `timestep` (falling back to the
///   snapshot index when `time` is `None`) and the sibling VTU file name.
///
/// The VTU files themselves are produced by the M1-19 writer
/// [`write_vtu_tet10`].
///
/// # Errors
/// [`VtkError::Format`] when the result set is not a thermal analysis, its
/// mesh is not `Tet10`, a field has an invalid location/length, or a steady
/// result set does not have exactly one step; [`VtkError::Io`] when an output
/// file cannot be written.
pub fn write_thermal_result_set_vtk(
    dir: &ResultsDir,
    rs: &ResultSet,
    encoding: VtuEncoding,
) -> Result<Vec<String>, VtkError> {
    let transient = match rs.analysis {
        AnalysisKind::ThermalSteady => false,
        AnalysisKind::ThermalTransient => true,
        other => {
            return Err(VtkError::Format(format!(
                "write_thermal_result_set_vtk expects a thermal analysis, got {:?}",
                other
            )));
        }
    };
    if !transient && rs.steps.len() != 1 {
        return Err(VtkError::Format(format!(
            "a steady thermal result set must have exactly one step, found {}",
            rs.steps.len()
        )));
    }
    let ResultMesh::Tet10(mesh) = &rs.mesh else {
        return Err(VtkError::Format(
            "thermal results require a Tet10 mesh".to_owned(),
        ));
    };

    let vtk_dir = dir.path("vtk");
    std::fs::create_dir_all(&vtk_dir).map_err(|e| VtkError::io(&vtk_dir, e))?;

    let mut written = Vec::new();
    let mut pvd_entries: Vec<(f64, String)> = Vec::with_capacity(rs.steps.len());
    for (index, step) in rs.steps.iter().enumerate() {
        let file_name = if transient {
            format!("thermal_{index:06}.vtu")
        } else {
            "final.vtu".to_owned()
        };
        let rel = format!("vtk/{file_name}");
        let path = dir.path(&rel);
        let (point_fields, cell_fields) = split_fields(&step.fields, &path)?;
        write_vtu_tet10(&path, mesh, &point_fields, &cell_fields, encoding)?;
        written.push(rel);
        if transient {
            pvd_entries.push((step.time.unwrap_or(index as f64), file_name));
        }
    }

    if transient {
        let rel = "vtk/thermal.pvd".to_owned();
        write_time_series_pvd(&dir.path(&rel), &pvd_entries)?;
        written.push(rel);
    }

    Ok(written)
}

/// Splits a step's fields into `(point_fields, cell_fields)` for the Tet10
/// VTU writer, rejecting a `Location::Cell` field for a thermal Tet10 result.
fn split_fields<'a>(
    fields: &'a [Field],
    path: &Path,
) -> Result<(Vec<&'a Field>, Vec<&'a Field>), VtkError> {
    let mut point_fields = Vec::new();
    let mut cell_fields = Vec::new();
    for field in fields {
        match field.location {
            Location::Node | Location::Point => point_fields.push(field),
            Location::Element => cell_fields.push(field),
            Location::Cell => {
                return Err(VtkError::format(
                    path,
                    format!(
                        "field \"{}\": location \"cell\" is not valid for a Tet10 mesh",
                        field.name
                    ),
                ));
            }
        }
    }
    Ok((point_fields, cell_fields))
}

/// Writes a ParaView `.pvd` collection of `(timestep, file_name)` entries.
///
/// Each entry is a single piece (`group="" part="0"`); `file_name` is a path
/// relative to the directory containing the `.pvd` file.
fn write_time_series_pvd(path: &Path, entries: &[(f64, String)]) -> Result<(), VtkError> {
    let file = File::create(path).map_err(|e| VtkError::io(path, e))?;
    let mut out = BufWriter::new(file);
    writeln!(out, r#"<?xml version="1.0"?>"#).map_err(|e| VtkError::io(path, e))?;
    writeln!(out, r#"<VTKFile type="Collection" version="0.1">"#)
        .map_err(|e| VtkError::io(path, e))?;
    writeln!(out, "  <Collection>").map_err(|e| VtkError::io(path, e))?;
    for (timestep, file_name) in entries {
        writeln!(
            out,
            "    <DataSet timestep=\"{timestep}\" group=\"\" part=\"0\" file=\"{}\"/>",
            escape_xml(file_name)
        )
        .map_err(|e| VtkError::io(path, e))?;
    }
    writeln!(out, "  </Collection>").map_err(|e| VtkError::io(path, e))?;
    writeln!(out, "</VTKFile>").map_err(|e| VtkError::io(path, e))?;
    out.flush().map_err(|e| VtkError::io(path, e))?;
    Ok(())
}

/// Escapes the five XML special characters for attribute values.
fn escape_xml(text: &str) -> String {
    let mut escaped = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => escaped.push_str("&amp;"),
            '<' => escaped.push_str("&lt;"),
            '>' => escaped.push_str("&gt;"),
            '"' => escaped.push_str("&quot;"),
            '\'' => escaped.push_str("&apos;"),
            _ => escaped.push(c),
        }
    }
    escaped
}

/// Solver statistics for a transient summary.
///
/// [`TransientSolution`] does not carry timings (contracts §11 keeps it
/// stat-free), so the equation/DOF/nnz counts come from the model and the
/// wall-clock buckets stay zero. The steady path uses
/// [`SteadySolution::stats`] verbatim.
fn transient_solve_stats(model: &ThermalModel) -> SolveStats {
    SolveStats {
        n_dofs: model.dofmap.n_physical(),
        n_eq: model.dofmap.n_eq(),
        nnz: model.pattern.nnz(),
        assemble_s: 0.0,
        factor_s: 0.0,
        solve_s: 0.0,
    }
}

/// Builds the transient step id from a snapshot time [s]: whole seconds are
/// zero-padded to six digits (`t_000000`, `t_000010`); fractional times keep
/// their fractional part (`t_000000.5`) so ids stay unique.
fn time_step_id(time: f64) -> String {
    let whole = time.round();
    if (0.0..1.0e6).contains(&time) && (time - whole).abs() <= 1.0e-9 {
        return format!("t_{:06}", whole as u64);
    }
    let formatted = format!("{time:.9}");
    let trimmed = formatted.trim_end_matches('0').trim_end_matches('.');
    match trimmed.split_once('.') {
        Some((int_part, frac_part)) => format!("t_{int_part:0>6}.{frac_part}"),
        None => format!("t_{trimmed:0>6}"),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::{ElementMaterials, ResolvedMaterial};
    use fema_core::case::{BcSpec, ProbeSpec, TimeScheme, TimeSpec};
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Conductivity, Material, MaterialSource};
    use fema_core::progress::RunContext;
    use fema_post::ResultsDir;
    use fema_post::{Summary, VtuEncoding};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{
        conductor_material, face_group, thermal_steady_case, thermal_transient_case,
    };
    use tempfile::TempDir;

    use super::*;
    use crate::{solve_steady, solve_transient};

    /// A conducting material resolved for every tet.
    fn conducting(k: f64, rho: f64, cp: f64) -> ResolvedMaterial {
        ResolvedMaterial {
            material: Material {
                name: "steel".to_owned(),
                description: None,
                density: Some(rho),
                elastic: None,
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Isotropic(k)),
                specific_heat: Some(cp),
                emissivity: None,
            },
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    fn group_defs(groups: &[(&str, GroupDef)]) -> BTreeMap<String, GroupDef> {
        groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect()
    }

    /// Solves a small steady box fixture: fixed hot/cold faces [K] on the
    /// x-min/x-max faces.
    fn steady_fixture() -> (FemInput<'static>, ThermalModel, SteadySolution) {
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [0.1, 0.1, 0.1],
            divisions: [1, 1, 1],
        })));
        let defs = group_defs(&[
            ("hot_face", face_group(&[face::XMIN])),
            ("cold_face", face_group(&[face::XMAX])),
        ]);
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "steady_fixture",
            defs,
            vec![conductor_material("steel", Vec::new(), 50.0, 450.0, 7850.0)],
            vec![
                BcSpec::Temperature {
                    group: "hot_face".to_owned(),
                    value: 400.0,
                },
                BcSpec::Temperature {
                    group: "cold_face".to_owned(),
                    value: 300.0,
                },
            ],
            Vec::new(),
        )));
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![conducting(50.0, 7850.0, 450.0)],
            tet_material: vec![0; mesh.n_tets()],
        }));
        let input = FemInput::new(case, mesh, groups, materials);
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(&input, &ctx).expect("steady fixture solves");
        (input, model, solution)
    }

    /// Solving a small transient box fixture: all faces convect to 300 K,
    /// `t_end = dt = 10 s`, two probes (`center`, `corner`).
    fn transient_fixture() -> (FemInput<'static>, ThermalModel, TransientSolution) {
        const K: f64 = 200.0; // W/(m·K)
        const RHO: f64 = 7850.0; // kg/m³
        const CP: f64 = 450.0; // J/(kg·K)
        const SIDE: f64 = 0.02; // m
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [SIDE; 3],
            divisions: [1, 1, 1],
        })));
        let defs = group_defs(&[(
            "walls",
            face_group(&[
                face::XMIN,
                face::XMAX,
                face::YMIN,
                face::YMAX,
                face::ZMIN,
                face::ZMAX,
            ]),
        )]);
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let time = TimeSpec {
            initial_temperature: Some(400.0),
            end: 10.0,
            step: 10.0,
            scheme: TimeScheme::BackwardEuler,
            output_times: Vec::new(),
            output_every: None,
            write_interval: None,
            max_courant: None,
        };
        let mut case = thermal_transient_case(
            "transient_fixture",
            time,
            defs,
            vec![conductor_material("steel", Vec::new(), K, CP, RHO)],
            vec![BcSpec::Convection {
                group: "walls".to_owned(),
                h: 10.0,
                ambient: 300.0,
            }],
            Vec::new(),
        );
        case.probes = vec![
            ProbeSpec {
                name: "center".to_owned(),
                point: [0.5 * SIDE; 3],
            },
            ProbeSpec {
                name: "corner".to_owned(),
                point: [0.0; 3],
            },
        ];
        let case = Box::leak(Box::new(case));
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![conducting(K, RHO, CP)],
            tet_material: vec![0; mesh.n_tets()],
        }));
        let input = FemInput::new(case, mesh, groups, materials);
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_transient(&input, &ctx).expect("transient fixture solves");
        (input, model, solution)
    }

    fn field<'a>(rs: &'a ResultSet, step: usize, name: &str) -> &'a Field {
        rs.steps[step]
            .fields
            .iter()
            .find(|field| field.name == name)
            .unwrap_or_else(|| panic!("step {step} must contain field '{name}'"))
    }

    fn assert_summary_shape(value: &serde_json::Value, transient: bool) {
        let object = value.as_object().expect("summary must be an object");
        let mut keys: Vec<&str> = object.keys().map(String::as_str).collect();
        keys.sort_unstable();
        assert_eq!(
            keys,
            vec![
                "energy_balance_w",
                "heat_flows",
                "kind",
                "max_temperature",
                "mesh",
                "min_temperature",
                "newton_iterations",
                "probes",
                "solve",
                "transient",
            ]
        );
        assert_eq!(object["kind"], "thermal");
        assert_eq!(object["transient"], transient);

        for extremum_name in ["max_temperature", "min_temperature"] {
            let extremum = object[extremum_name]
                .as_object()
                .unwrap_or_else(|| panic!("{extremum_name} must be an object"));
            let mut keys: Vec<&str> = extremum.keys().map(String::as_str).collect();
            keys.sort_unstable();
            assert_eq!(keys, vec!["entity", "location", "value"], "{extremum_name}");
        }

        let mesh = object["mesh"].as_object().expect("mesh object");
        let mut keys: Vec<&str> = mesh.keys().map(String::as_str).collect();
        keys.sort_unstable();
        assert_eq!(
            keys,
            vec!["avg_quality", "min_quality", "n_elements", "n_nodes"]
        );

        let solve = object["solve"].as_object().expect("solve object");
        let mut keys: Vec<&str> = solve.keys().map(String::as_str).collect();
        keys.sort_unstable();
        assert_eq!(
            keys,
            vec!["assemble_s", "factor_s", "n_dofs", "n_eq", "nnz", "solve_s"]
        );

        for flow in object["heat_flows"].as_array().expect("heat_flows array") {
            let flow = flow.as_object().expect("heat_flow object");
            let mut keys: Vec<&str> = flow.keys().map(String::as_str).collect();
            keys.sort_unstable();
            assert_eq!(keys, vec!["bc_type", "group", "watts"]);
        }

        for probe in object["probes"].as_array().expect("probes array") {
            let probe = probe.as_object().expect("probe object");
            let mut keys: Vec<&str> = probe.keys().map(String::as_str).collect();
            keys.sort_unstable();
            assert_eq!(keys, vec!["name", "point", "times", "values"]);
        }
    }

    /// Compares a thermal summary after the JSON round trip; the optional
    /// near-zero energy balance is allowed a floating-parse ulp tolerance.
    fn assert_summary_roundtrip(back: &Summary, original: &Summary) {
        let (Summary::Thermal(back), Summary::Thermal(original)) = (back, original) else {
            assert_eq!(back, original);
            return;
        };
        assert_eq!(back.transient, original.transient);
        assert_eq!(back.max_temperature, original.max_temperature);
        assert_eq!(back.min_temperature, original.min_temperature);
        assert_eq!(back.heat_flows, original.heat_flows);
        assert_eq!(back.probes, original.probes);
        assert_eq!(back.newton_iterations, original.newton_iterations);
        assert_eq!(back.mesh, original.mesh);
        assert_eq!(back.solve, original.solve);
        assert_eq!(
            back.energy_balance_w.is_some(),
            original.energy_balance_w.is_some()
        );
        if let (Some(back), Some(original)) = (back.energy_balance_w, original.energy_balance_w) {
            assert_relative_eq!(back, original, epsilon = 1.0e-12 * original.abs().max(1.0));
        }
    }

    fn assert_fields_equal(left: &[Field], right: &[Field]) {
        assert_eq!(left.len(), right.len());
        for (left, right) in left.iter().zip(right) {
            assert_eq!(left.name, right.name);
            assert_eq!(left.location, right.location);
            assert_eq!(left.components, right.components);
            assert_eq!(left.data.len(), right.data.len());
            for (a, b) in left.data.iter().zip(&right.data) {
                assert_relative_eq!(a, b, max_relative = 1.0e-12, epsilon = 1.0e-12);
            }
        }
    }

    #[test]
    fn steady_result_set_has_the_contract_fields_and_summary() {
        let (input, model, solution) = steady_fixture();
        let rs = steady_result_set(&input, &model, &solution).expect("package steady results");
        let n_nodes = input.mesh.n_nodes();

        assert_eq!(rs.analysis, AnalysisKind::ThermalSteady);
        assert_eq!(rs.steps.len(), 1);
        let step = &rs.steps[0];
        assert_eq!(step.id, "final");
        assert_eq!(step.label, "Steady state");
        assert_eq!(step.time, None);
        assert_eq!(step.frequency_hz, None);
        assert_eq!(step.fields.len(), 2);

        let temperature = field(&rs, 0, TEMPERATURE);
        assert_eq!(temperature.location, Location::Node);
        assert_eq!(temperature.components, 1);
        assert_eq!(temperature.data.len(), n_nodes);
        for (got, expected) in temperature.data.iter().zip(&solution.temperature) {
            assert_relative_eq!(got, expected, max_relative = 1.0e-12, epsilon = 1.0e-12);
        }

        let heat_flux = field(&rs, 0, HEAT_FLUX);
        assert_eq!(heat_flux.location, Location::Node);
        assert_eq!(heat_flux.components, 3);
        assert_eq!(heat_flux.data.len(), 3 * n_nodes);

        let Summary::Thermal(summary) = &rs.summary else {
            panic!("thermal result set must carry a thermal summary");
        };
        assert!(!summary.transient);
        assert_relative_eq!(
            summary.max_temperature.value,
            solution
                .temperature
                .iter()
                .copied()
                .fold(f64::NEG_INFINITY, f64::max),
            epsilon = 1.0e-12
        );
        assert_relative_eq!(
            summary.min_temperature.value,
            solution
                .temperature
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min),
            epsilon = 1.0e-12
        );
        assert_eq!(summary.heat_flows.len(), 2);
        let expected_balance: f64 = summary.heat_flows.iter().map(|flow| flow.watts).sum();
        let balance = summary
            .energy_balance_w
            .expect("steady summary carries a net energy balance");
        assert_relative_eq!(balance, expected_balance, epsilon = 1.0e-12);
        assert!(
            balance.abs() <= 1.0e-6 * expected_balance.abs().max(1.0),
            "steady boundary heat flows must balance: {balance} W"
        );
        assert!(summary.probes.is_empty(), "steady state has no probes");
        assert_eq!(summary.newton_iterations, None, "linear solve");
        assert_eq!(summary.mesh.n_nodes, n_nodes);
        assert_eq!(summary.mesh.n_elements, input.mesh.n_tets());
        assert_eq!(summary.mesh.min_quality, None);
        assert_eq!(summary.mesh.avg_quality, None);
        assert_eq!(summary.solve, solution.stats);

        let expected_flows = boundary_heat_flows(&input, &model, &solution.temperature)
            .expect("boundary heat flows");
        assert_eq!(summary.heat_flows, expected_flows);

        let temp_dir = TempDir::new().expect("tempdir");
        let dir = ResultsDir::create(&temp_dir.path().join("steady.results"))
            .expect("create results dir");
        dir.write_mesh(input.mesh).expect("write mesh");
        dir.write_result_set(&rs, "steady_fixture")
            .expect("write result set");
        let json: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(dir.path("summary.json")).expect("read summary"),
        )
        .expect("valid summary json");
        assert_summary_shape(&json, false);

        let back = dir.read_result_set().expect("read result set");
        assert_eq!(back.analysis, rs.analysis);
        assert_eq!(back.steps.len(), rs.steps.len());
        assert_eq!(back.steps[0].id, rs.steps[0].id);
        assert_eq!(back.steps[0].label, rs.steps[0].label);
        assert_fields_equal(&back.steps[0].fields, &rs.steps[0].fields);
        assert_summary_roundtrip(&back.summary, &rs.summary);

        let paths =
            write_thermal_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write steady VTK");
        assert_eq!(paths, vec!["vtk/final.vtu"]);
        assert!(dir.path("vtk/final.vtu").is_file());
        assert!(
            !dir.path("vtk/thermal.pvd").exists(),
            "steady output has no PVD collection"
        );
        let vtu = std::fs::read_to_string(dir.path("vtk/final.vtu")).expect("read final.vtu");
        assert!(vtu.contains(r#"Name="temperature""#));
        assert!(vtu.contains(r#"Name="heat_flux""#));
    }

    #[test]
    fn transient_result_set_has_snapshot_steps_probes_and_pvd() {
        let (input, model, solution) = transient_fixture();
        let rs =
            transient_result_set(&input, &model, &solution).expect("package transient results");
        let n_nodes = input.mesh.n_nodes();

        assert_eq!(rs.analysis, AnalysisKind::ThermalTransient);
        assert_eq!(rs.steps.len(), solution.snapshot_times.len());
        assert_eq!(rs.steps.len(), 2);
        assert_eq!(rs.steps[0].id, "t_000000");
        assert_eq!(rs.steps[0].label, "t = 0 s");
        assert_eq!(rs.steps[0].time, Some(0.0));
        assert_eq!(rs.steps[1].id, "t_000010");
        assert_eq!(rs.steps[1].label, "t = 10 s");
        assert_eq!(rs.steps[1].time, Some(10.0));

        for (index, step) in rs.steps.iter().enumerate() {
            assert_eq!(step.fields.len(), 2, "no probe fields");
            let names: Vec<&str> = step.fields.iter().map(|f| f.name.as_str()).collect();
            assert_eq!(names, vec![TEMPERATURE, HEAT_FLUX]);
            let temperature = field(&rs, index, TEMPERATURE);
            assert_eq!(temperature.location, Location::Node);
            assert_eq!(temperature.components, 1);
            assert_eq!(temperature.data.len(), n_nodes);
            for (got, expected) in temperature.data.iter().zip(&solution.snapshots[index]) {
                assert_relative_eq!(got, expected, max_relative = 1.0e-12, epsilon = 1.0e-12);
            }
            let heat_flux = field(&rs, index, HEAT_FLUX);
            assert_eq!(heat_flux.location, Location::Node);
            assert_eq!(heat_flux.components, 3);
            assert_eq!(heat_flux.data.len(), 3 * n_nodes);
        }
        // t = 0 is the uniform initial state: recovered heat flux is zero.
        assert!(
            field(&rs, 0, HEAT_FLUX)
                .data
                .iter()
                .all(|&q| q.abs() <= 1.5e-12)
        );

        let Summary::Thermal(summary) = &rs.summary else {
            panic!("thermal result set must carry a thermal summary");
        };
        assert!(summary.transient);
        assert_relative_eq!(
            summary.max_temperature.value,
            solution
                .final_temperature
                .iter()
                .copied()
                .fold(f64::NEG_INFINITY, f64::max),
            epsilon = 1.0e-12
        );
        assert_relative_eq!(
            summary.min_temperature.value,
            solution
                .final_temperature
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min),
            epsilon = 1.0e-12
        );
        assert_eq!(
            summary.heat_flows,
            boundary_heat_flows(&input, &model, &solution.final_temperature)
                .expect("final boundary heat flows")
        );
        let expected_balance: f64 = summary.heat_flows.iter().map(|flow| flow.watts).sum();
        assert_relative_eq!(
            summary
                .energy_balance_w
                .expect("transient summary carries a net energy balance"),
            expected_balance,
            epsilon = 1.0e-12
        );
        assert_eq!(summary.probes.len(), 2);
        assert_eq!(summary.probes[0].name, "center");
        assert_eq!(summary.probes[0].point, input.case.probes[0].point);
        assert_eq!(summary.probes[0].times, solution.probe_times);
        assert_eq!(summary.probes[0].values, solution.probe_values[0]);
        assert_eq!(summary.probes[1].name, "corner");
        assert_eq!(summary.probes[1].point, input.case.probes[1].point);
        assert_eq!(summary.probes[1].times, solution.probe_times);
        assert_eq!(summary.probes[1].values, solution.probe_values[1]);
        assert_eq!(summary.newton_iterations, None);
        assert_eq!(summary.mesh.n_nodes, n_nodes);
        assert_eq!(summary.mesh.n_elements, input.mesh.n_tets());
        assert_eq!(summary.solve.n_dofs, n_nodes);
        assert_eq!(summary.solve.n_eq, model.dofmap.n_eq());
        assert_eq!(summary.solve.nnz, model.pattern.nnz());

        let temp_dir = TempDir::new().expect("tempdir");
        let dir = ResultsDir::create(&temp_dir.path().join("transient.results"))
            .expect("create results dir");
        dir.write_mesh(input.mesh).expect("write mesh");
        dir.write_result_set(&rs, "transient_fixture")
            .expect("write result set");
        let json: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(dir.path("summary.json")).expect("read summary"),
        )
        .expect("valid summary json");
        assert_summary_shape(&json, true);

        let back = dir.read_result_set().expect("read result set");
        assert_eq!(back.analysis, rs.analysis);
        assert_eq!(back.steps.len(), rs.steps.len());
        for (back_step, orig_step) in back.steps.iter().zip(&rs.steps) {
            assert_eq!(back_step.id, orig_step.id);
            assert_eq!(back_step.label, orig_step.label);
            assert_eq!(back_step.time, orig_step.time);
            assert_eq!(back_step.frequency_hz, orig_step.frequency_hz);
            assert_fields_equal(&back_step.fields, &orig_step.fields);
        }
        assert_summary_roundtrip(&back.summary, &rs.summary);
        let Summary::Thermal(back_summary) = &back.summary else {
            panic!("thermal summary survives the round trip");
        };
        assert_eq!(back_summary.probes, summary.probes);

        let paths = write_thermal_result_set_vtk(&dir, &rs, VtuEncoding::Ascii)
            .expect("write transient VTK");
        assert_eq!(
            paths,
            vec![
                "vtk/thermal_000000.vtu",
                "vtk/thermal_000001.vtu",
                "vtk/thermal.pvd"
            ]
        );
        for file in ["thermal_000000.vtu", "thermal_000001.vtu"] {
            let text = std::fs::read_to_string(dir.path(&format!("vtk/{file}"))).expect("read VTU");
            assert!(text.contains(r#"Name="temperature""#));
            assert!(text.contains(r#"Name="heat_flux""#));
        }
        let pvd = std::fs::read_to_string(dir.path("vtk/thermal.pvd")).expect("read PVD");
        insta::assert_snapshot!(pvd);
    }

    #[test]
    fn time_step_ids_pad_whole_seconds_and_keep_fractions_unique() {
        assert_eq!(time_step_id(0.0), "t_000000");
        assert_eq!(time_step_id(10.412), "t_000010.412");
        assert_eq!(time_step_id(0.5), "t_000000.5");
    }

    /// Asserts a `LengthMismatch` names the offending array, both lengths and
    /// the same in its display message.
    fn assert_length_mismatch(
        err: &ThermalError,
        expected_field: &str,
        expected: usize,
        got: usize,
    ) {
        match err {
            ThermalError::LengthMismatch {
                field,
                expected: actual_expected,
                got: actual_got,
            } => {
                assert_eq!(*field, expected_field);
                assert_eq!(*actual_expected, expected);
                assert_eq!(*actual_got, got);
            }
            other => panic!("expected LengthMismatch, got {other:?}"),
        }
        assert_eq!(
            err.to_string(),
            format!("{expected_field} has {got} entries, expected {expected}")
        );
    }

    #[test]
    fn transient_result_set_rejects_mismatched_snapshots_and_probe_histories() {
        let (input, model, base) = transient_fixture();

        let mut extra_time = base.clone();
        extra_time.snapshot_times.push(20.0);
        let err = transient_result_set(&input, &model, &extra_time)
            .expect_err("snapshot_times longer than snapshots");
        assert_length_mismatch(
            &err,
            "snapshots",
            extra_time.snapshot_times.len(),
            extra_time.snapshots.len(),
        );

        let mut extra_snapshot = base.clone();
        extra_snapshot.snapshots.push(base.snapshots[0].clone());
        let err = transient_result_set(&input, &model, &extra_snapshot)
            .expect_err("snapshots longer than snapshot_times");
        assert_length_mismatch(
            &err,
            "snapshots",
            extra_snapshot.snapshot_times.len(),
            extra_snapshot.snapshots.len(),
        );

        let mut extra_probe = base.clone();
        extra_probe
            .probe_values
            .push(vec![300.0; base.probe_times.len()]);
        let err = transient_result_set(&input, &model, &extra_probe)
            .expect_err("probe_values longer than case.probes");
        assert_length_mismatch(
            &err,
            "probe_values",
            input.case.probes.len(),
            extra_probe.probe_values.len(),
        );

        let mut missing_probe = base.clone();
        missing_probe.probe_values.pop();
        let err = transient_result_set(&input, &model, &missing_probe)
            .expect_err("probe_values shorter than case.probes");
        assert_length_mismatch(
            &err,
            "probe_values",
            input.case.probes.len(),
            missing_probe.probe_values.len(),
        );

        let mut short_history = base.clone();
        short_history.probe_values[0].pop();
        let err = transient_result_set(&input, &model, &short_history)
            .expect_err("probe history shorter than probe_times");
        assert_length_mismatch(
            &err,
            "probe_values",
            short_history.probe_times.len(),
            short_history.probe_values[0].len(),
        );
    }
}
