//! Elmer cross-check tests — task M3-20 (spec §13.2).
//!
//! Thermal benchmarks are solved with both fema and Elmer on the **same
//! mesh** (the exported mesh is the exact mesh fed to the fema solver):
//!
//! 1. **Steady 1D slab** with prescribed temperatures (`400 K` / `300 K`,
//!    `k = 50 W/(m·K)`) — the M3-13 geometry;
//! 2. **Steady pin fin with convection** (the M3-14 square-bar geometry,
//!    `L = 0.1 m`, `a = 0.004 m`, `k = 200`, `h = 50`, base `400 K`,
//!    ambient `300 K`);
//! 3. **Radiating heated block** (the M3-17 geometry, `ε = 0.8`,
//!    `T_amb = 300 K`, uniform volumetric generation) — **the M3-20
//!    optional radiation case**, kept unconditionally `#[ignore]`d pending
//!    a verified Elmer `Diffuse Gray` radiation setup against a real
//!    ElmerSolver run (see the M3-19 module note); the active fallback is
//!    case 4 below. It is opt-in via `cargo test --features test-elmer --
//!    --ignored`; remove the `#[ignore]` once a real Elmer installation
//!    confirms the radiation setup;
//! 4. **Transient lumped-capacitance cooling** (the M3-15 cube, all six
//!    faces convecting) — the active transient-conduction cross-check.
//!
//! Compared quantities: the nodal temperature extremes (`max` and `min`
//! temperature) with a **2 %** relative tolerance for cases 1, 2 and 4
//! (and 5 % for the ignored radiation case; radiation linearization
//! details differ between codes). Per-group heat flows are *not* compared:
//! the Elmer runner returns only nodal temperature fields (SaveScalars
//! boundary sums are not exported/parsed in v1), so this test intentionally
//! limits the cross-check to temperature extremes and notes that omission.
//! The fema side computes nodal extrema as well, so both sides use the same
//! definition.
//!
//! Gating follows `docs/README.md` "Conventions" → "External binaries":
//! without the `test-elmer` feature these tests are ignored; with the
//! feature enabled they call [`fema_testkit::require_tool`] first and fail
//! with the readable "Elmer not found ..." panic if Elmer is missing.
//!
//! `corrupted_sif_reports_an_elmer_error` deliberately corrupts the exported
//! SIF (an unknown `NotASolver` solver procedure) and asserts that `run_elmer`
//! returns a parsed error (`ElmerError::Log` carrying the `ERROR::` line(s), or
//! an exit-code `ElmerError::Process` failure whose diagnostic names the
//! unknown procedure — not an unrelated spawn/cancel/IO failure), covering
//! our error path (tightened per W10-14).

mod common;

use std::collections::BTreeMap;
use std::path::Path;

use common::{Fixture, relative_error};
use fema_core::Tool;
use fema_core::case::{BcSpec, LoadSpec, ProbeSpec, TimeScheme, TimeSpec};
use fema_core::process::ProcessError;
use fema_core::progress::RunContext;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{
    conductor_material, face_group, thermal_steady_case, thermal_transient_case, volume_group,
};
use fema_testkit::{require_tool, temp_dir};
use fema_thermal::solve_steady;
use fema_validation::{ElmerError, ElmerResult, run_elmer, write_elmer_mesh, write_sif};

/// Relative tolerance on temperature extremes for cases 1, 2 and 4.
const TEMP_TOL: f64 = 0.02;
/// Relative tolerance on temperature extremes for the (ignored) radiation case.
const RADIATION_TEMP_TOL: f64 = 0.05;

/// Writes the Elmer mesh and SIF into `dir`.
fn export_elmer(fixture: &Fixture, dir: &Path) {
    let input = fixture.input();
    write_elmer_mesh(&input, dir).expect("Elmer mesh export");
    write_sif(&input, dir).expect("Elmer SIF export");
}

/// Exports `fixture`, runs ElmerSolver, and returns the parsed result.
fn run_elmer_on(fixture: &Fixture, dir: &Path) -> ElmerResult {
    export_elmer(fixture, dir);
    let ctx = RunContext::new_silent();
    run_elmer(dir, &ctx).expect("ElmerSolver must run and produce a parseable VTU")
}

/// Maximum and minimum of a nodal temperature field.
fn extremes(temperature: &[f64]) -> (f64, f64) {
    let max = temperature
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let min = temperature.iter().copied().fold(f64::INFINITY, f64::min);
    (max, min)
}

/// Prints the side-by-side temperature-extreme table and asserts the stated
/// tolerance. `fields_compared` documents the omission of boundary flow
/// comparisons in the table header.
fn compare_temperature_extremes(
    label: &str,
    fixture: &Fixture,
    fema_temperature: &[f64],
    elmer: &ElmerResult,
    tol: f64,
) {
    assert_eq!(
        fema_temperature.len(),
        fixture.mesh.nodes.len(),
        "{label}: one fema temperature per mesh node"
    );
    assert_eq!(
        elmer.temperature.len(),
        fixture.mesh.nodes.len(),
        "{label}: Elmer must return one temperature per exported mesh node"
    );

    let (fema_max, fema_min) = extremes(fema_temperature);
    let (elmer_max, elmer_min) = extremes(&elmer.temperature);
    let max_err = relative_error(elmer_max, fema_max);
    let min_err = relative_error(elmer_min, fema_min);
    let field_max_abs = fema_temperature
        .iter()
        .zip(&elmer.temperature)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max);

    println!();
    println!(
        "== {label}: Elmer cross-check ({} nodes, {} tets, temperature fields only; \
         boundary heat-flow sums not exported) ==",
        fixture.mesh.nodes.len(),
        fixture.mesh.n_tets()
    );
    println!(
        "{:<18} {:>14} {:>14} {:>10}",
        "quantity", "fema [K]", "Elmer [K]", "rel err"
    );
    println!(
        "{:<18} {:>14.6} {:>14.6} {:>9.3} %",
        "max temperature",
        fema_max,
        elmer_max,
        100.0 * max_err
    );
    println!(
        "{:<18} {:>14.6} {:>14.6} {:>9.3} %",
        "min temperature",
        fema_min,
        elmer_min,
        100.0 * min_err
    );
    println!(
        "  max nodal |ΔT| = {field_max_abs:.6} K; Elmer output times = {:?}",
        elmer.times
    );

    assert!(
        max_err <= tol,
        "{label}: max temperature differs by {:.3} % (> {:.0} %): fema \
         {fema_max:.6} K vs Elmer {elmer_max:.6} K",
        100.0 * max_err,
        100.0 * tol
    );
    assert!(
        min_err <= tol,
        "{label}: min temperature differs by {:.3} % (> {:.0} %): fema \
         {fema_min:.6} K vs Elmer {elmer_min:.6} K",
        100.0 * min_err,
        100.0 * tol
    );
}

// ---------------------------------------------------------------------------
// shared thermal fixtures (mirroring M3-13, M3-14, M3-15, M3-17)
// ---------------------------------------------------------------------------

/// Case 1: steady 1D slab `[0, 0.1] × [0, 1] × [0, 1]`, `k = 50`,
/// `T = 400 K` on XMIN, `T = 300 K` on XMAX.
fn slab_fixture() -> Fixture {
    const L: f64 = 0.1;
    let groups = BTreeMap::from([
        ("left".to_owned(), face_group(&[face::XMIN])),
        ("right".to_owned(), face_group(&[face::XMAX])),
    ]);
    let case = thermal_steady_case(
        "elmer_slab",
        groups,
        vec![conductor_material("slab", Vec::new(), 50.0, 500.0, 7800.0)],
        vec![
            BcSpec::Temperature {
                group: "left".to_owned(),
                value: 400.0,
            },
            BcSpec::Temperature {
                group: "right".to_owned(),
                value: 300.0,
            },
        ],
        Vec::new(),
    );
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, 1.0, 1.0],
        divisions: [8, 1, 1],
    });
    Fixture::new(case, mesh)
}

/// Case 2: the M3-14 square fin `[0, 0.1] × [0, 0.004]²`, base fixed at
/// 400 K, convection on the four sides and tip (`h = 50`, `T∞ = 300`).
fn fin_fixture() -> Fixture {
    const L: f64 = 0.1;
    const A: f64 = 0.004;
    let groups = BTreeMap::from([
        ("base".to_owned(), face_group(&[face::XMIN])),
        (
            "exposed".to_owned(),
            face_group(&[face::YMIN, face::YMAX, face::ZMIN, face::ZMAX, face::XMAX]),
        ),
    ]);
    let case = thermal_steady_case(
        "elmer_fin",
        groups,
        vec![conductor_material("alu", Vec::new(), 200.0, 900.0, 2700.0)],
        vec![
            BcSpec::Temperature {
                group: "base".to_owned(),
                value: 400.0,
            },
            BcSpec::Convection {
                group: "exposed".to_owned(),
                h: 50.0,
                ambient: 300.0,
            },
        ],
        Vec::new(),
    );
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, A, A],
        divisions: [16, 1, 1],
    });
    Fixture::new(case, mesh)
}

/// Case 3 (ignored fallback): the M3-17 radiating block on a `[1,1,1]`-cell
/// cube with all six faces radiating (`ε = 0.8`, `T_amb = 300 K`) and
/// uniform volume generation `3e5 W/m³`.
fn radiation_fixture() -> Fixture {
    const A: f64 = 0.05;
    let groups = BTreeMap::from([
        (
            "walls".to_owned(),
            face_group(&[
                face::XMIN,
                face::XMAX,
                face::YMIN,
                face::YMAX,
                face::ZMIN,
                face::ZMAX,
            ]),
        ),
        ("body".to_owned(), volume_group(&[1])),
    ]);
    let mut material = conductor_material("block", Vec::new(), 200.0, 900.0, 2700.0);
    material.properties.emissivity = Some(0.8);
    let case = thermal_steady_case(
        "elmer_radiation",
        groups,
        vec![material],
        vec![BcSpec::Radiation {
            group: "walls".to_owned(),
            emissivity: Some(0.8),
            ambient: 300.0,
        }],
        vec![LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: 300_000.0,
        }],
    );
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [A, A, A],
        divisions: [1, 1, 1],
    });
    Fixture::new(case, mesh)
}

/// Case 4 fallback: the M3-15 lumped cube `a = 0.02 m` cooling by
/// convection (`h = 25`, `T∞ = 300 K`, all six faces) from 500 K with BE
/// `Δt = τ/20 = 26 s` to `2τ = 1040 s`.
fn lumped_fixture() -> Fixture {
    const A: f64 = 0.02;
    const TAU: f64 = 520.0;
    let groups = BTreeMap::from([(
        "all_faces".to_owned(),
        face_group(&[
            face::XMIN,
            face::XMAX,
            face::YMIN,
            face::YMAX,
            face::ZMIN,
            face::ZMAX,
        ]),
    )]);
    let time = TimeSpec {
        initial_temperature: Some(500.0),
        end: 2.0 * TAU,
        step: TAU / 20.0,
        scheme: TimeScheme::BackwardEuler,
        output_times: vec![2.0 * TAU],
        output_every: None,
        write_interval: None,
        max_courant: None,
    };
    let mut case = thermal_transient_case(
        "elmer_lumped",
        time,
        groups,
        vec![conductor_material("cube", Vec::new(), 50.0, 500.0, 7800.0)],
        vec![BcSpec::Convection {
            group: "all_faces".to_owned(),
            h: 25.0,
            ambient: 300.0,
        }],
        Vec::new(),
    );
    case.probes = vec![ProbeSpec {
        name: "center".to_owned(),
        point: [A / 2.0, A / 2.0, A / 2.0],
    }];
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [A, A, A],
        divisions: [1, 1, 1],
    });
    Fixture::new(case, mesh)
}

/// Non-gated sanity check: every cross-check fixture exports a complete
/// Elmer mesh + SIF without needing ElmerSolver installed. This catches
/// fixture/export regressions in the default (no external tool) test run.
#[test]
fn crosscheck_fixtures_export_elmer_inputs() {
    for (name, fixture) in [
        ("slab", slab_fixture()),
        ("fin", fin_fixture()),
        ("radiation", radiation_fixture()),
        ("lumped", lumped_fixture()),
    ] {
        let dir = temp_dir();
        export_elmer(&fixture, dir.path());
        for file in [
            "mesh.header",
            "mesh.nodes",
            "mesh.elements",
            "mesh.boundary",
            "case.sif",
        ] {
            let path = dir.path().join(file);
            assert!(
                path.is_file(),
                "{name}: exporter did not write {}",
                path.display()
            );
            assert!(
                std::fs::metadata(&path).expect("metadata").len() > 0,
                "{name}: exported {} is empty",
                path.display()
            );
        }
        let sif = std::fs::read_to_string(dir.path().join("case.sif")).expect("read case.sif");
        assert!(
            sif.contains("Procedure = \"HeatSolve\" \"HeatSolver\""),
            "{name}: SIF must carry the HeatSolve procedure"
        );
    }
}

// ---------------------------------------------------------------------------
// gated Elmer cross-check tests
// ---------------------------------------------------------------------------

#[test]
#[cfg_attr(
    not(feature = "test-elmer"),
    ignore = "requires ElmerSolver: enable feature test-elmer"
)]
fn slab_matches_elmer() {
    let _elmer = require_tool(Tool::Elmer);
    let fixture = slab_fixture();
    let ctx = RunContext::new_silent();
    let (_model, solution) = solve_steady(&fixture.input(), &ctx).expect("fema slab solve");
    let dir = temp_dir();
    let elmer = run_elmer_on(&fixture, dir.path());
    compare_temperature_extremes(
        "steady slab, fixed temperatures",
        &fixture,
        &solution.temperature,
        &elmer,
        TEMP_TOL,
    );
}

#[test]
#[cfg_attr(
    not(feature = "test-elmer"),
    ignore = "requires ElmerSolver: enable feature test-elmer"
)]
fn fin_matches_elmer() {
    let _elmer = require_tool(Tool::Elmer);
    let fixture = fin_fixture();
    let ctx = RunContext::new_silent();
    let (_model, solution) = solve_steady(&fixture.input(), &ctx).expect("fema fin solve");
    let dir = temp_dir();
    let elmer = run_elmer_on(&fixture, dir.path());
    compare_temperature_extremes(
        "pin fin, base fixed + side/tip convection",
        &fixture,
        &solution.temperature,
        &elmer,
        TEMP_TOL,
    );
}

#[test]
#[ignore = "M3-20 optional radiation case: pending verified Elmer gray-radiation setup \
            (no real ElmerSolver run yet); opt-in with --ignored; active fallback is \
            lumped_cooling_matches_elmer"]
fn radiating_block_matches_elmer() {
    let _elmer = require_tool(Tool::Elmer);
    let fixture = radiation_fixture();
    let ctx = RunContext::new_silent();
    let (_model, solution) = solve_steady(&fixture.input(), &ctx).expect("fema radiation solve");
    let dir = temp_dir();
    let elmer = run_elmer_on(&fixture, dir.path());
    compare_temperature_extremes(
        "radiating heated block (5 % radiation tolerance)",
        &fixture,
        &solution.temperature,
        &elmer,
        RADIATION_TEMP_TOL,
    );
}

#[test]
#[cfg_attr(
    not(feature = "test-elmer"),
    ignore = "requires ElmerSolver: enable feature test-elmer"
)]
fn lumped_cooling_matches_elmer() {
    let _elmer = require_tool(Tool::Elmer);
    let fixture = lumped_fixture();
    let ctx = RunContext::new_silent();
    let (_model, solution) =
        fema_thermal::solve_transient(&fixture.input(), &ctx).expect("fema lumped transient solve");
    let dir = temp_dir();
    let elmer = run_elmer_on(&fixture, dir.path());
    compare_temperature_extremes(
        "lumped-capacitance transient cooling",
        &fixture,
        &solution.final_temperature,
        &elmer,
        TEMP_TOL,
    );
}

// ---------------------------------------------------------------------------
// Corrupted SIF error-path coverage
// ---------------------------------------------------------------------------

#[test]
#[cfg_attr(
    not(feature = "test-elmer"),
    ignore = "requires ElmerSolver: enable feature test-elmer"
)]
fn corrupted_sif_reports_an_elmer_error() {
    let _elmer = require_tool(Tool::Elmer);
    let fixture = slab_fixture();
    let dir = temp_dir();
    export_elmer(&fixture, dir.path());

    let sif_path = dir.path().join("case.sif");
    let sif = std::fs::read_to_string(&sif_path).expect("read exported SIF");
    assert!(
        sif.contains("\"HeatSolver\""),
        "exported SIF must name the HeatSolve procedure"
    );
    let corrupted = sif.replacen("\"HeatSolver\"", "\"NotASolver\"", 1);
    assert_ne!(corrupted, sif, "corruption must change the SIF");
    std::fs::write(&sif_path, corrupted).expect("write corrupted SIF");

    let ctx = RunContext::new_silent();
    let err = run_elmer(dir.path(), &ctx)
        .expect_err("ElmerSolver must reject a SIF with an unknown solver procedure");
    println!("corrupted SIF produced Elmer error: {err}");

    // The solver log captures all stdout+stderr lines even when the runner
    // returns a Process error whose own tail only carries one stream.
    let solver_log =
        std::fs::read_to_string(dir.path().join("elmersolver.log")).unwrap_or_default();

    // W10-14: reject unrelated failures (spawn/cancel/IO) and require the
    // parsed Elmer diagnostic to name the bad SIF problem (the unknown
    // NotASolver procedure / an ERROR:: line from Elmer's loader).
    let diagnostic = match &err {
        ElmerError::Log { message, log_tail } => {
            assert!(
                message.contains("ERROR"),
                "ElmerError::Log must carry the parsed ERROR:: line(s), got: {message}"
            );
            format!("{message}\n{log_tail}\n{solver_log}")
        }
        ElmerError::Process(ProcessError::Failed { code, tail, .. }) => {
            assert!(
                code.is_some(),
                "expected an exit-code failure from ElmerSolver, got: {err}"
            );
            assert!(
                !tail.trim().is_empty() || !solver_log.trim().is_empty(),
                "ElmerSolver failed without any diagnostic output: {err}"
            );
            format!("{tail}\n{solver_log}")
        }
        other => panic!(
            "corrupted SIF must surface as a parsed Elmer Log error or an \
             exit-code Process failure (not spawn/cancel/IO), got {other:?}"
        ),
    };
    let lower = diagnostic.to_ascii_lowercase();
    let identifies_bad_procedure = lower.contains("notasolver")
        || lower.contains("procedure")
        || lower.contains("unknown solver")
        || lower.contains("could not find")
        || lower.contains("cannot find")
        || lower.contains("unable to find")
        || lower.contains("could not load")
        || lower.contains("failed to load");
    assert!(
        identifies_bad_procedure,
        "Elmer diagnostic must identify the unknown NotASolver procedure, got: {diagnostic}"
    );
}
