//! Integration tests for the CFD results import (task M5-16, contracts §13):
//! hand-written sanitized fixture VTK + `.dat` files (consistent with the
//! M5-12/M5-13 fixtures) laid out like a finished run directory.
//!
//! Tolerances: all comparisons are against values computed with the same
//! double operations the import performs (a single `p × rho` multiply and
//! area-weighted sums of exact fixture numbers), so `1e-9`–`1e-12` absolute
//! tolerances leave room only for one f64 rounding step.

use std::fs;
use std::path::{Path, PathBuf};

use approx::assert_relative_eq;
use fema_cfd::log_parser::parse_solver_log;
use fema_cfd::properties::FluidProperties;
use fema_cfd::{
    CfdPlan, CfdRunInfo, PatchKind, PatchPlan, ResolvedReference, import_results, parse_check_mesh,
};
use fema_core::Aabb;
use fema_core::case::{AnalysisKind, TurbulenceModel};
use fema_post::results::{Location, ResultMesh};
use fema_post::summary::Summary;
use tempfile::TempDir;

// ---------------------------------------------------------------------------
// Fixtures & helpers
// ---------------------------------------------------------------------------

/// Reads a fixture file's text.
fn fixture(name: &str) -> String {
    let path = fixture_path(name);
    fs::read_to_string(path).unwrap_or_else(|error| panic!("{name}: {error}"))
}

/// The absolute path of a fixture file.
fn fixture_path(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
}

/// The resolved `air` preset (ρ = 1.2 kg/m³, task M5-07 values).
fn air() -> FluidProperties {
    FluidProperties {
        name: "air".to_owned(),
        rho: 1.2,
        nu: 1.516e-5,
        mu: 1.2 * 1.516e-5,
        cp: 1004.7,
        gamma: 1.4,
        r_specific: 287.058,
        pr: 0.71,
    }
}

/// One planned patch.
fn patch(name: &str, kind: PatchKind) -> PatchPlan {
    PatchPlan {
        name: name.to_owned(),
        kind,
        faces: Vec::new(),
        bc: None,
    }
}

/// An incompressible steady plan over the fixture patches.
fn plan(patches: Vec<PatchPlan>) -> CfdPlan {
    CfdPlan {
        solver: "simpleFoam",
        compressible: false,
        transient: false,
        flow_direction: [1.0, 0.0, 0.0],
        domain: Aabb {
            min: [-1.0, -1.0, -1.0],
            max: [3.0, 2.0, 2.0],
        },
        cells: [8, 4, 4],
        patches,
        fluid: air(),
        turbulence: TurbulenceModel::KOmegaSst,
        location_in_mesh: [1.0, 0.5, 0.5],
        reference: ResolvedReference {
            area: 1.0,
            length: 2.0,
            velocity: 10.0,
            center: [1.0, 0.5, 0.5],
            drag_dir: [1.0, 0.0, 0.0],
            lift_dir: [0.0, 0.0, 1.0],
            pitch_axis: [0.0, 1.0, 0.0],
            rho: 1.2,
            p_ref: 101_325.0,
        },
        processes: 1,
    }
}

/// Run info assembled from the existing M5-06/M5-11 fixtures (the shape
/// M5-15's `run_case` will produce).
fn run_info() -> CfdRunInfo {
    let log = parse_solver_log(&fixture("solver-log-simplefoam.txt"));
    let check_mesh =
        parse_check_mesh(&fixture("checkmesh-clean-v2312.txt")).expect("checkMesh fixture parses");
    CfdRunInfo {
        check_mesh,
        iterations: log.iterations,
        converged: true,
        residual_history: log.residual_history,
        final_time: "3".to_owned(),
    }
}

/// Copies one fixture `.dat` into `postProcessing/<subdir>/<dat_name>`.
fn write_dat(dir: &Path, subdir: &str, dat_name: &str, fixture_name: &str) {
    let path = dir.join("postProcessing").join(subdir);
    fs::create_dir_all(&path).expect("create postProcessing directory");
    fs::write(path.join(dat_name), fixture(fixture_name))
        .unwrap_or_else(|error| panic!("{fixture_name}: {error}"));
}

/// Writes the sanitized fixture run directory: foamToVTK volume + patch
/// files and the three function-object `.dat` files (copied from the M5-12
/// fixtures).
fn write_run_dir(tmp: &TempDir) -> PathBuf {
    let dir = tmp.path().join("case");
    let vtk_dir = dir.join("postProcessing/foamToVTK/0/pipe");
    fs::create_dir_all(&vtk_dir).expect("create foamToVTK directory");
    for name in [
        "box.vtk",
        "inlet.vtk",
        "outlet.vtk",
        "walls.vtk",
        "ignored.vtk",
    ] {
        fs::write(vtk_dir.join(name), fixture(name))
            .unwrap_or_else(|error| panic!("{name}: {error}"));
    }
    write_dat(&dir, "forces/0", "forces.dat", "forces-legacy.dat");
    write_dat(
        &dir,
        "forceCoeffs/0",
        "coefficients.dat",
        "coefficients.dat",
    );
    write_dat(&dir, "yPlus/0", "yPlus.dat", "yplus.dat");
    dir
}

/// The internal-flow plan patches: box inlet/outlet, cavity walls, and the
/// removable `background` box patch that marks an internal case (plan.rs:
/// a [`PatchKind::Background`] entry marks an internal flow case).
fn internal_patches() -> Vec<PatchPlan> {
    vec![
        patch("inlet", PatchKind::Inlet),
        patch("outlet", PatchKind::Outlet),
        patch("walls", PatchKind::Wall),
        patch("background", PatchKind::Background),
    ]
}

/// Writes the fixture run directory in real `foamToVTK -legacy` layout:
/// the volume as `VTK/<case>_<time>.vtk` and each patch as
/// `VTK/<patch>/<patch>_<time>.vtk` (the file stems are `<patch>_<time>`,
/// never the bare patch name).
fn write_real_foamtovtk_dir(tmp: &TempDir) -> PathBuf {
    let dir = tmp.path().join("case");
    let vtk_dir = dir.join("postProcessing/foamToVTK/0/pipe");
    fs::create_dir_all(&vtk_dir).expect("create foamToVTK directory");
    fs::write(vtk_dir.join("pipe_5.vtk"), fixture("box.vtk"))
        .unwrap_or_else(|error| panic!("box.vtk: {error}"));
    for patch in ["inlet", "outlet", "walls"] {
        let patch_dir = vtk_dir.join(patch);
        fs::create_dir_all(&patch_dir).expect("create patch directory");
        fs::write(
            patch_dir.join(format!("{patch}_5.vtk")),
            fixture(&format!("{patch}.vtk")),
        )
        .unwrap_or_else(|error| panic!("{patch}.vtk: {error}"));
    }
    write_dat(&dir, "forces/0", "forces.dat", "forces-legacy.dat");
    write_dat(
        &dir,
        "forceCoeffs/0",
        "coefficients.dat",
        "coefficients.dat",
    );
    write_dat(&dir, "yPlus/0", "yPlus.dat", "yplus.dat");
    dir
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// The full internal-flow import: field set, kinematic→Pa conversion,
/// area-weighted Δp, ForceResult consistency with forces.dat, coefficients,
/// y+, residual history and mesh stats.
#[test]
fn imports_internal_flow_results() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let info = run_info();
    let rs = import_results(&plan(internal_patches()), &dir, &info).expect("import");

    // Analysis kind and the single "final" step (steady v1: one step).
    assert_eq!(rs.analysis, AnalysisKind::CfdIncompressibleSteady);
    assert_eq!(rs.steps.len(), 1, "v1 imports the last time only");
    let step = &rs.steps[0];
    assert_eq!(step.id, "final");
    assert_eq!(step.label, "Final");
    assert_eq!(step.time, None);

    // Volume field set: the §12.2 CFD names survive (p, U, T), foamToVTK
    // bookkeeping fields (vtkValidPointMask, cellId) are dropped.
    let names: Vec<&str> = step
        .fields
        .iter()
        .map(|field| field.name.as_str())
        .collect();
    assert_eq!(names, vec!["p", "U", "T"]);
    let p = &step.fields[0];
    assert_eq!(p.location, Location::Point);
    assert_eq!(p.components, 1);
    // Kinematic p = 0, 10, …, 110 → ×ρ = 1.2 gives Pa (single multiply).
    for (index, value) in p.data.iter().enumerate() {
        assert_relative_eq!(*value, index as f64 * 10.0 * 1.2, max_relative = 1e-12);
    }
    assert_eq!(step.fields[1].components, 3, "U is a vector");
    assert_relative_eq!(step.fields[2].data[0], 293.0, epsilon = 1e-12); // T untouched

    // Mesh: volume cells + patches in plan order; the unreferenced patch
    // file (ignored.vtk) is dropped.
    let ResultMesh::Unstructured { internal, patches } = &rs.mesh else {
        panic!("CFD results carry an unstructured mesh");
    };
    assert_eq!(internal.n_cells(), 2);
    assert_eq!(internal.points.len(), 12);
    let patch_names: Vec<&str> = patches.iter().map(|patch| patch.name.as_str()).collect();
    assert_eq!(patch_names, vec!["inlet", "outlet", "walls"]);

    // Patch fields ride along (the GUI shows wall contours from them).
    let wall_fields: Vec<&str> = patches[2]
        .point_fields
        .iter()
        .map(|f| f.name.as_str())
        .collect();
    assert_eq!(wall_fields, vec!["yPlus", "wallShearStress"]);
    let inlet_p = &patches[0].point_fields[0];
    assert_eq!(inlet_p.name, "p");
    assert_relative_eq!(inlet_p.data[0], 100.0 * 1.2, max_relative = 1e-12); // patch p also Pa

    // Summary per contracts §12.3.
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_eq!(summary.solver, "simpleFoam");
    assert_eq!(summary.iterations, 3);
    assert!(summary.converged);

    // Final forces.dat row: total = pressure + viscous (legacy layout,
    // M5-12 fixture values).
    let force = summary.force.as_ref().expect("force from forces.dat");
    assert_relative_eq!(force.pressure[0], 1.04, epsilon = 1e-12);
    assert_relative_eq!(force.pressure[1], -0.002, epsilon = 1e-12);
    assert_relative_eq!(force.viscous[0], 0.00084, epsilon = 1e-12);
    assert_relative_eq!(
        force.total[0],
        force.pressure[0] + force.viscous[0],
        epsilon = 1e-12
    );
    assert_relative_eq!(force.total[1], -0.001998, epsilon = 1e-12);
    assert_relative_eq!(force.total[2], 0.0026 + 6e-07, epsilon = 1e-12);
    assert_relative_eq!(force.moment[0], 0.08242, epsilon = 1e-12);
    assert_relative_eq!(force.moment[1], -0.02406, epsilon = 1e-12);
    assert_relative_eq!(force.about[0], 0.5, epsilon = 1e-12);

    assert_relative_eq!(summary.drag_coefficient.unwrap(), 0.02468, epsilon = 1e-12);
    assert_relative_eq!(summary.lift_coefficient.unwrap(), -0.00246, epsilon = 1e-12);

    // Area-weighted patch averages (kinematic → Pa): inlet
    // (200·0.5 + 75·2)/2.5 = 100 → 120 Pa; outlet 60 → 72 Pa. A plain
    // (unweighted) face mean would give 137.5·1.2 − 72 = 93 Pa instead.
    assert_relative_eq!(summary.pressure_drop.unwrap(), 120.0 - 72.0, epsilon = 1e-9);

    assert_eq!(summary.y_plus.len(), 2);
    assert_eq!(summary.y_plus[0].patch, "body");
    assert_relative_eq!(summary.y_plus[0].average, 1.3, epsilon = 1e-12);
    assert_eq!(summary.y_plus[1].patch, "part");

    assert_eq!(summary.residual_history, info.residual_history);
    assert_eq!(summary.force_history.last().unwrap().1[0], force.total[0]);
    assert!(summary.check_mesh.is_some());
    assert_eq!(summary.mesh.n_nodes, 12);
    assert_eq!(summary.mesh.n_elements, 2);
}

/// Real `foamToVTK -legacy` writes patches as `VTK/<patch>/<patch>_<time>.vtk`
/// (stems are `<patch>_<time>`, never the bare patch name): the parent
/// directory must resolve the patch, or every patch would be silently
/// dropped and `pressure_drop` would be lost.
#[test]
fn imports_patches_from_real_foamtovtk_layout() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_real_foamtovtk_dir(&tmp);
    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");
    let ResultMesh::Unstructured { patches, .. } = &rs.mesh else {
        panic!("CFD results carry an unstructured mesh");
    };
    let patch_names: Vec<&str> = patches.iter().map(|patch| patch.name.as_str()).collect();
    assert_eq!(patch_names, vec!["inlet", "outlet", "walls"]);
    // The wall contours the GUI needs ride along, and the area-weighted
    // pressure drop is computed from the patches.
    let wall_fields: Vec<&str> = patches[2]
        .point_fields
        .iter()
        .map(|f| f.name.as_str())
        .collect();
    assert_eq!(wall_fields, vec!["yPlus", "wallShearStress"]);
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_relative_eq!(summary.pressure_drop.unwrap(), 120.0 - 72.0, epsilon = 1e-9);
}

/// `summary.json` shape per contracts §12.3: internally tagged `kind: "cfd"`
/// with every documented key present, and a serde round-trip.
#[test]
fn summary_json_matches_the_contracts_schema() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");

    let json = serde_json::to_value(&rs.summary).expect("summary serialization");
    let object = json.as_object().expect("summary is a JSON object");
    assert_eq!(object["kind"], "cfd");
    for key in [
        "solver",
        "iterations",
        "converged",
        "force",
        "drag_coefficient",
        "lift_coefficient",
        "pressure_drop",
        "y_plus",
        "residual_history",
        "force_history",
        "check_mesh",
        "mesh",
    ] {
        assert!(object.contains_key(key), "summary.json missing key '{key}'");
    }
    let force = object["force"].as_object().expect("force object");
    for key in ["total", "pressure", "viscous", "moment", "about"] {
        assert!(force.contains_key(key), "ForceResult missing key '{key}'");
    }
    let back: Summary = serde_json::from_value(json).expect("summary deserialization");
    assert_eq!(back, rs.summary);
}

/// External flow: `pressure_drop` stays `None` by design (v1 — the report
/// shows the force coefficients instead), while forces/coefficients still
/// import.
#[test]
fn external_flow_sets_pressure_drop_to_none() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let external = vec![
        patch("inlet", PatchKind::Inlet),
        patch("outlet", PatchKind::Outlet),
        patch("sides", PatchKind::Symmetry),
    ];
    let rs = import_results(&plan(external), &dir, &run_info()).expect("import");
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_eq!(
        summary.pressure_drop, None,
        "external flow v1: documented None"
    );
    assert!(summary.force.is_some());
    assert!(summary.drag_coefficient.is_some());
}

/// A missing patch file is not an error: the patch is skipped and the Δp
/// cannot be computed (None), everything else imports.
#[test]
fn missing_patch_file_is_not_an_error() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    fs::remove_file(dir.join("postProcessing/foamToVTK/0/pipe/outlet.vtk")).expect("remove outlet");
    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");

    let ResultMesh::Unstructured { patches, .. } = &rs.mesh else {
        panic!("CFD results carry an unstructured mesh");
    };
    let patch_names: Vec<&str> = patches.iter().map(|patch| patch.name.as_str()).collect();
    assert_eq!(patch_names, vec!["inlet", "walls"]);
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_eq!(summary.pressure_drop, None, "no outlet patch → no Δp");
    assert!(
        summary.force.is_some(),
        "the rest of the import is unaffected"
    );
}

/// Missing `.dat` files are not errors: force/coefficients/y+ fields go to
/// `None`/empty.
#[test]
fn missing_dat_files_yield_none_fields() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    fs::remove_file(dir.join("postProcessing/forces/0/forces.dat")).expect("remove forces");
    fs::remove_file(dir.join("postProcessing/forceCoeffs/0/coefficients.dat"))
        .expect("remove coefficients");
    fs::remove_file(dir.join("postProcessing/yPlus/0/yPlus.dat")).expect("remove yPlus");

    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_eq!(summary.force, None);
    assert!(summary.force_history.is_empty());
    assert_eq!(summary.drag_coefficient, None);
    assert_eq!(summary.lift_coefficient, None);
    assert!(summary.y_plus.is_empty());
    // The patch VTKs are still there, so Δp computes.
    assert!(summary.pressure_drop.is_some());
}

/// Some OpenFOAM versions spell the `forceCoeffs` output `coefficient.dat`;
/// the singular alias is imported when the plural file is absent.
#[test]
fn singular_coefficient_dat_alias_is_imported() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let plural = dir.join("postProcessing/forceCoeffs/0/coefficients.dat");
    let singular = dir.join("postProcessing/forceCoeffs/0/coefficient.dat");
    fs::rename(&plural, &singular).expect("rename to singular spelling");

    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    assert_relative_eq!(summary.drag_coefficient.unwrap(), 0.02468, epsilon = 1e-12);
    assert_relative_eq!(summary.lift_coefficient.unwrap(), -0.00246, epsilon = 1e-12);
}

/// The v2312 split output: `force.dat` supplies total/pressure/viscous and
/// `moment.dat`'s `total` vector fills the moment.
#[test]
fn split_force_and_moment_dat_merge() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let forces_dir = dir.join("postProcessing/forces/0");
    fs::remove_file(forces_dir.join("forces.dat")).expect("remove legacy forces.dat");
    fs::write(forces_dir.join("force.dat"), fixture("force-v2312.dat")).expect("write force.dat");
    fs::write(forces_dir.join("moment.dat"), fixture("moment-v2312.dat"))
        .expect("write moment.dat");

    let rs = import_results(&plan(internal_patches()), &dir, &run_info()).expect("import");
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    let force = summary
        .force
        .as_ref()
        .expect("force from force.dat + moment.dat");
    // force-v2312.dat final row.
    assert_relative_eq!(force.total[0], 1.04084, epsilon = 1e-12);
    assert_relative_eq!(force.total[2], 0.0052, epsilon = 1e-12);
    assert_relative_eq!(force.pressure[0], 1.04, epsilon = 1e-12);
    assert_relative_eq!(force.viscous[0], 0.00084, epsilon = 1e-12);
    // moment-v2312.dat final `total` vector.
    assert_relative_eq!(force.moment[0], 0.08242, epsilon = 1e-12);
    assert_relative_eq!(force.moment[1], -0.02406, epsilon = 1e-12);
    assert_relative_eq!(force.moment[2], 0.019648, epsilon = 1e-12);
}

/// Transient runs: the single step carries the final time and a
/// `"t = … s"` label.
#[test]
fn transient_step_carries_the_final_time() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let mut plan = plan(internal_patches());
    plan.transient = true;
    let mut info = run_info();
    info.final_time = "2.5".to_owned();

    let rs = import_results(&plan, &dir, &info).expect("import");
    assert_eq!(rs.analysis, AnalysisKind::CfdIncompressibleTransient);
    assert_eq!(rs.steps.len(), 1);
    assert_eq!(rs.steps[0].id, "final");
    assert_eq!(rs.steps[0].label, "t = 2.5 s");
    assert_relative_eq!(rs.steps[0].time.unwrap(), 2.5, epsilon = 1e-12);
}

/// Compressible runs store p in Pa already — no conversion, and the Δp is
/// computed from the raw values.
#[test]
fn compressible_pressure_is_not_converted() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    let mut plan = plan(internal_patches());
    plan.compressible = true;
    plan.solver = "rhoSimpleFoam";

    let rs = import_results(&plan, &dir, &run_info()).expect("import");
    assert_eq!(rs.analysis, AnalysisKind::CfdCompressibleSteady);
    let step = &rs.steps[0];
    let p = step
        .fields
        .iter()
        .find(|field| field.name == "p")
        .expect("p field");
    for (index, value) in p.data.iter().enumerate() {
        assert_relative_eq!(*value, index as f64 * 10.0, max_relative = 1e-12); // raw Pa
    }
    let Summary::Cfd(summary) = &rs.summary else {
        panic!("CFD results carry a CfdSummary");
    };
    // inlet 100 − outlet 60, no ×ρ.
    assert_relative_eq!(summary.pressure_drop.unwrap(), 40.0, epsilon = 1e-9);
}

/// Without any volume VTK the import is a clean error naming the directory.
#[test]
fn missing_volume_vtk_is_a_clean_error() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = write_run_dir(&tmp);
    fs::remove_file(dir.join("postProcessing/foamToVTK/0/pipe/box.vtk")).expect("remove box.vtk");
    let error =
        import_results(&plan(internal_patches()), &dir, &run_info()).expect_err("no volume mesh");
    let message = error.to_string();
    assert!(message.contains("volume VTK"), "got: {message}");
    assert!(
        message.contains(dir.display().to_string().as_str()),
        "error must name the run directory: {message}"
    );
}
