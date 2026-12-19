//! Case round-trip tests — task M0-08 acceptance criteria (contracts §5).
//!
//! For every documented example case: parse → write → parse must give an
//! equal `Case` (`assert_eq!`, exact — this includes the f64 fields, where
//! the required tolerance is *zero*, i.e. bit-identical round-trip, because
//! the writer must not lose user input precision). The written text must use
//! the documented layout: header comment, groups as one-line inline tables,
//! sections in the documented order, default sections skipped.

use std::path::Path;

use fema_core::MaterialRecord;
use fema_core::case::LoadedCase;
use fema_core::case::{Case, Coupling, LoadSpec};

const FIXTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures");

/// Parses a fixture, writes it back, re-parses the written text.
/// Panics (via `unwrap`) if any step fails; the round-trip equality itself
/// is asserted with `assert_eq!`.
fn roundtrip(name: &str) -> (Case, String, Case) {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join(name)).unwrap();
    let case = Case::from_toml_str(&text).unwrap();
    let written = case.to_toml_string().unwrap();
    let reparsed = Case::from_toml_str(&written).unwrap();
    (case, written, reparsed)
}

// --- fixture round-trips ---

#[test]
fn structural_fixture_round_trips() {
    let (case, written, reparsed) = roundtrip("structural.toml");
    assert_eq!(reparsed, case, "structural.toml must round-trip exactly");

    // Header comment on the first line.
    assert!(
        written.starts_with("# FEMA case file (SI units)\n"),
        "missing header comment: {written}"
    );

    // Groups are one-line inline tables (exact text from the fixture).
    assert!(
        written.contains("mount_holes = { faces = [12, 13] }"),
        "groups must render as inline tables: {written}"
    );
    assert!(written.contains("body = { volumes = [1] }"));

    // Sections appear in the documented order, each exactly once.
    let order = [
        "[case]",
        "[geometry]",
        "[mesh]",
        "[[mesh.refine]]",
        "[groups]",
        "[[material]]",
        "[[bc]]",
        "[[load]]",
        "[output]",
    ];
    let mut last = 0;
    for header in order {
        let at = written
            .find(header)
            .unwrap_or_else(|| panic!("expected section {header} in the written file: {written}"));
        assert!(at >= last, "section {header} is out of order: {written}");
        last = at;
    }

    // `[solver]` is default here and must be skipped; `[output]` is not
    // (report = ["html", "pdf"]) and must be written.
    assert!(!written.contains("[solver]"));
    assert!(written.contains("[output]"));
}

#[test]
fn thermal_fixture_round_trips() {
    let (case, written, reparsed) = roundtrip("thermal.toml");
    assert_eq!(reparsed, case, "thermal.toml must round-trip exactly");

    assert!(written.contains("[[probe]]"));
    assert!(written.contains("[time]"));
    // Both `[solver]` and `[output]` are default → skipped.
    assert!(!written.contains("[solver]"));
    assert!(!written.contains("[output]"));
}

#[test]
fn cfd_fixture_round_trips() {
    let (case, written, reparsed) = roundtrip("cfd.toml");
    assert_eq!(reparsed, case, "cfd.toml must round-trip exactly");

    // The nested CFD tables keep their dotted headers; `[solver]` is
    // non-default (iterations/processes) and is written.
    assert!(written.contains("[cfd.domain]"));
    assert!(written.contains("[cfd.mesh]"));
    assert!(written.contains("[solver]"));
    // No `[mesh]` section: the serde model skips the absent optional table.
    assert!(!written.contains("[mesh]"));
}

// --- writer layout ---

#[test]
fn minimal_case_omits_default_sections() {
    let case = Case::from_toml_str(
        "[case]\nname = \"m\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"x.step\"\n",
    )
    .unwrap();
    let written = case.to_toml_string().unwrap();
    assert!(written.contains("[case]"));
    assert!(written.contains("[geometry]"));
    assert!(!written.contains("[mesh]"));
    assert!(!written.contains("[groups]"));
    assert!(!written.contains("[[material]]"));
    assert!(!written.contains("[modal]"));
    assert!(!written.contains("[time]"));
    assert!(!written.contains("[solver]"));
    assert!(!written.contains("[output]"));
    // Still an equal case after re-parse.
    assert_eq!(Case::from_toml_str(&written).unwrap(), case);
}

#[test]
fn non_default_output_is_written() {
    let mut case = Case::from_toml_str(
        "[case]\nname = \"m\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"x.step\"\n",
    )
    .unwrap();
    case.output.vtk = false;
    let written = case.to_toml_string().unwrap();
    assert!(written.contains("[output]"));
    assert!(written.contains("vtk = false"));
    assert_eq!(Case::from_toml_str(&written).unwrap(), case);
}

#[test]
fn inline_material_definition_round_trips() {
    let text = "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n\
         [[material]]\nname = \"Inline\"\nmodel = \"isotropic\"\n\
         youngs_modulus = 210e9\npoisson_ratio = 0.3\ndensity = 7850.0\n";
    let case = Case::from_toml_str(text).unwrap();
    let written = case.to_toml_string().unwrap();
    let reparsed = Case::from_toml_str(&written).unwrap();
    assert_eq!(reparsed, case);
    // The flattened record keys survive; no `None` material keys are emitted.
    assert!(written.contains("name = \"Inline\""));
    assert!(written.contains("youngs_modulus = 210"));
    assert!(!written.contains("e1"));
    assert!(matches!(
        &reparsed.materials[0].properties,
        MaterialRecord {
            youngs_modulus: Some(210e9),
            ..
        }
    ));
}

#[test]
fn remote_load_defaults_round_trip() {
    // `force`/`moment`/`coupling` have serde defaults; a remote load without
    // them must serialize back to the same `LoadSpec`.
    let case = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n\
         [[load]]\ntype = \"remote\"\ngroup = \"g\"\npoint = [1.0, 2.0, 3.0]\n",
    )
    .unwrap();
    let written = case.to_toml_string().unwrap();
    let reparsed = Case::from_toml_str(&written).unwrap();
    assert_eq!(reparsed, case);
    assert!(matches!(
        &reparsed.loads[0],
        LoadSpec::Remote { coupling: Coupling::Distributing, force, moment, .. }
            if *force == [0.0; 3] && *moment == [0.0; 3]
    ));
}

// --- float round-trip ---

#[test]
fn awkward_floats_round_trip_bit_exactly() {
    // The tolerance here is exactly zero: after parse → write → parse every
    // f64 must be bit-identical (`to_bits`), because the writer must never
    // lose user precision. Chosen values stress the shortest-repr formatter:
    // non-representable decimals (0.1, 2/3), a denormal (5e-324), a very
    // small (1e-12) and a very large (f64::MAX/3, written in full decimal
    // expansion by Rust's Display without exponent notation) magnitude.
    let mut case = Case::from_toml_str(
        "[case]\nname = \"f\"\nanalysis = \"thermal.transient\"\n\
         [geometry]\nfile = \"g.stl\"\n\
         [mesh]\nsize = 0.1\n\
         [time]\nend = 1.0\nstep = 0.5\n",
    )
    .unwrap();
    case.geometry.stl_scale = Some(0.001);
    case.geometry.stl_feature_angle = Some(2.0 / 3.0);
    let mesh = case.mesh.as_mut().unwrap();
    mesh.min_size = Some(1.0e-12);
    let time = case.time.as_mut().unwrap();
    time.initial_temperature = Some(293.15);
    time.end = f64::MAX / 3.0;
    time.step = 5.0e-324; // smallest positive denormal
    time.write_interval = Some(1.0 / 7.0);
    case.output.min_safety_factor = 1.0e-30;
    case.solver.newton_tolerance = Some(6.022_140_76e23);

    let written = case.to_toml_string().unwrap();
    let reparsed = Case::from_toml_str(&written).unwrap();
    assert_eq!(reparsed, case, "round-trip must be exact");

    // Explicit bit checks (exactness is the point, so `assert_eq!` on the
    // f64s above is already the zero-tolerance check; `to_bits` makes the
    // intent explicit and guards against -0.0/+0.0 style subtleties).
    let rmesh = reparsed.mesh.as_ref().unwrap();
    assert_eq!(rmesh.min_size.unwrap().to_bits(), 1.0e-12f64.to_bits());
    let rtime = reparsed.time.as_ref().unwrap();
    assert_eq!(rtime.end.to_bits(), (f64::MAX / 3.0).to_bits());
    assert_eq!(rtime.step.to_bits(), 5.0e-324f64.to_bits());
    assert_eq!(
        rtime.write_interval.unwrap().to_bits(),
        (1.0f64 / 7.0).to_bits()
    );
    assert_eq!(
        reparsed.geometry.stl_feature_angle.unwrap().to_bits(),
        (2.0f64 / 3.0).to_bits()
    );
}

// --- save / load ---

#[test]
fn save_writes_a_file_that_reloads_to_the_same_case() {
    let (case, written, _) = roundtrip("structural.toml");
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("case.toml");

    case.save(&path).unwrap();
    assert_eq!(
        std::fs::read_to_string(&path).unwrap(),
        written,
        "save must write exactly what to_toml_string produces"
    );

    let loaded = LoadedCase::load(&path).unwrap();
    assert_eq!(loaded.case, case);

    // Atomic save must not leave temporary files behind.
    let leftovers: Vec<String> = std::fs::read_dir(dir.path())
        .unwrap()
        .filter_map(Result::ok)
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|name| name.ends_with(".tmp"))
        .collect();
    assert!(
        leftovers.is_empty(),
        "temporary files left behind: {leftovers:?}"
    );
}

#[test]
fn save_to_a_missing_directory_is_an_io_error() {
    let case = Case::from_toml_str(
        "[case]\nname = \"m\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"x.step\"\n",
    )
    .unwrap();
    let dir = tempfile::tempdir().unwrap();
    let err = case
        .save(&dir.path().join("nope").join("case.toml"))
        .unwrap_err();
    assert!(
        err.to_string().contains("io error"),
        "expected an io error, got: {err}"
    );
}
