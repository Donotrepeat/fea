//! Integration tests for `fema report` and report output from `fema run`
//! (task M2-17, wave 13 remediation).

use std::fs;
use std::path::{Path, PathBuf};

use assert_cmd::Command;
use predicates::prelude::*;
use tempfile::TempDir;

use fema_core::case::{MaterialAssignment, ReportFormat};
use fema_core::material::MaterialRecord;
use fema_geometry::write_msh_tet10;
use fema_post::ResultsDir;
use fema_testkit::cases::{report_case, report_case_mesh};

/// The binary under test, with `XDG_CONFIG_HOME` isolated to `config_root`.
fn fema(config_root: &Path) -> Command {
    let mut cmd = Command::cargo_bin("fema").expect("fema binary must be buildable");
    cmd.env("XDG_CONFIG_HOME", config_root);
    cmd
}

/// Writes `x.msh` (a 1 m unit cube) and `case.toml` for `case` into `dir`.
fn write_case_with(dir: &TempDir, case: fema_core::case::Case) -> PathBuf {
    let mesh = report_case_mesh();
    write_msh_tet10(&mesh, &dir.path().join("x.msh")).expect("write x.msh");
    let path = dir.path().join("case.toml");
    fs::write(&path, case.to_toml_string().expect("serialize case")).expect("write case.toml");
    path
}

/// Writes the shared PASS fixture (`report_case`) with `report` requested.
fn write_case(dir: &TempDir, name: &str, report: Vec<ReportFormat>) -> PathBuf {
    write_case_with(dir, report_case(name, report))
}

/// User material file defining `custom-alloy` (the
/// `<config>/fema/materials.toml` format from contracts §4.1).
const USER_MATERIALS: &str = r#"
[[material]]
name = "custom-alloy"
model = "isotropic"
youngs_modulus = 123.0e9
poisson_ratio = 0.31
density = 4321.0
yield_strength = 345.0e6
"#;

/// Writes `<config>/fema/materials.toml` defining `custom-alloy`.
fn write_config_materials(config: &TempDir) {
    let fema_dir = config.path().join("fema");
    fs::create_dir_all(&fema_dir).expect("create <config>/fema");
    fs::write(fema_dir.join("materials.toml"), USER_MATERIALS).expect("write materials.toml");
}

/// Writes a PASS case whose `[[material]]` references the library name
/// `custom-alloy` (only defined by the supplied config directory).
fn write_library_material_case(dir: &TempDir, name: &str) -> PathBuf {
    let mut case = report_case(name, vec![ReportFormat::Html]);
    case.materials = vec![MaterialAssignment {
        name: "custom-alloy".to_owned(),
        groups: Vec::new(),
        orientation: None,
        properties: MaterialRecord::default(),
    }];
    write_case_with(dir, case)
}

#[test]
fn run_writes_reports_and_fema_report_regenerates_offline() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(
        &dir,
        "cli-report",
        vec![ReportFormat::Html, ReportFormat::Pdf],
    );
    let results = dir.path().join("cli-report.results");

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement").and(predicates::str::contains("PASS")),
        );

    let html = results.join("report/report.html");
    let pdf = results.join("report/report.pdf");
    assert!(html.is_file(), "report.html must be written by fema run");
    #[cfg(feature = "pdf")]
    assert!(pdf.is_file(), "report.pdf must be written by fema run");
    #[cfg(not(feature = "pdf"))]
    assert!(
        !pdf.exists(),
        "report.pdf must be absent when built without the pdf feature"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    #[cfg(feature = "pdf")]
    assert_eq!(
        manifest.report_files,
        vec![
            "report/report.html".to_owned(),
            "report/report.pdf".to_owned()
        ]
    );
    #[cfg(not(feature = "pdf"))]
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);

    // Regeneration works offline: delete the input geometry and the whole
    // report directory, then let `fema report` rebuild the outputs without
    // touching any solver artifacts.
    fs::remove_file(dir.path().join("x.msh")).expect("remove x.msh");
    let summary_path = results.join("summary.json");
    let summary_before = fs::read(&summary_path).expect("read summary.json");
    let field_path = results.join("fields/static/von_mises.f64");
    let field_before = fs::read(&field_path).expect("read stored field");
    fs::remove_dir_all(results.join("report")).expect("remove report dir");

    let mut cmd = fema(dir.path());
    cmd.arg("report").arg(&results);
    #[cfg(feature = "pdf")]
    cmd.assert().success().stdout(
        predicates::str::contains("report.html").and(predicates::str::contains("report.pdf")),
    );
    #[cfg(not(feature = "pdf"))]
    cmd.assert()
        .success()
        .stdout(predicates::str::contains("report.html"));

    assert!(html.is_file(), "fema report must regenerate report.html");
    #[cfg(feature = "pdf")]
    assert!(pdf.is_file(), "fema report must regenerate report.pdf");
    #[cfg(not(feature = "pdf"))]
    assert!(
        !pdf.exists(),
        "fema report must not write report.pdf without the pdf feature"
    );
    assert!(
        results.join("report/images").is_dir(),
        "fema report must rewrite report/images/"
    );
    let html_text = fs::read_to_string(&html).expect("read regenerated report.html");
    assert!(
        html_text.contains("cli-report") && html_text.contains("steel"),
        "regenerated report must contain the case content"
    );
    assert_eq!(
        fs::read(&summary_path).expect("read summary.json"),
        summary_before,
        "summary.json must not change during fema report"
    );
    assert_eq!(
        fs::read(&field_path).expect("read stored field"),
        field_before,
        "stored fields must not be touched by fema report"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    #[cfg(feature = "pdf")]
    assert_eq!(
        manifest.report_files,
        vec![
            "report/report.html".to_owned(),
            "report/report.pdf".to_owned()
        ]
    );
    #[cfg(not(feature = "pdf"))]
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
}

#[cfg(not(feature = "pdf"))]
#[test]
fn run_with_pdf_without_feature_keeps_html_and_logs_partial_success() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(
        &dir,
        "cli-pdf-off",
        vec![ReportFormat::Html, ReportFormat::Pdf],
    );
    let results = dir.path().join("cli-pdf-off.results");

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .success()
        .stderr(
            predicates::str::contains("PDF report generation failed")
                .and(predicates::str::contains("built without pdf feature")),
        );

    let html = results.join("report/report.html");
    let pdf = results.join("report/report.pdf");
    assert!(html.is_file(), "report.html must be written");
    assert!(!pdf.exists(), "report.pdf must not be written without pdf");
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);

    let log = fs::read_to_string(results.join("logs/fema.log")).expect("read fema.log");
    assert!(
        log.contains("PDF report failed")
            && log.contains("partial success")
            && log.contains(&results.display().to_string()),
        "logs/fema.log must carry the PDF failure/partial-success note with the path:\n{log}"
    );

    // `fema report` also succeeds and prints the PDF-off note.
    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fema(dir.path())
        .arg("report")
        .arg(&results)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("report.html")
                .and(predicates::str::contains("PDF report was not generated")),
        );
    assert!(html.is_file());
    assert!(!pdf.exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
}

#[test]
fn run_no_report_skips_case_requested_reports() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "cli-no-report", vec![ReportFormat::Html]);

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .arg("--no-report")
        .assert()
        .success();

    let results = dir.path().join("cli-no-report.results");
    assert!(!results.join("report/report.html").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(manifest.report_files.is_empty());
}

#[test]
fn cli_report_with_empty_formats_is_a_successful_noop() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "cli-empty-report", Vec::new());
    let results = dir.path().join("cli-empty-report.results");

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .success();
    assert!(!results.join("report/report.html").exists());

    fema(dir.path())
        .arg("report")
        .arg(&results)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("No report formats requested")
                .and(predicates::str::contains("[output] report is empty")),
        )
        .stderr(predicates::str::contains("no report formats requested"));

    assert!(!results.join("report/report.html").exists());
    assert!(!results.join("report/report.pdf").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(manifest.report_files.is_empty());
}

#[test]
fn fail_verdict_report_run_and_regenerate_exit_zero_with_fail_badge() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("cli-fail-report", vec![ReportFormat::Html]);
    // Required safety factor far above the actual value forces FAIL.
    case.output.min_safety_factor = 1.0e12;
    let case_path = write_case_with(&dir, case);
    let results = dir.path().join("cli-fail-report.results");

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .success()
        .stdout(predicates::str::contains("FAIL"));

    let html = results.join("report/report.html");
    assert!(html.is_file(), "FAIL verdict must still write the report");
    let html_text = fs::read_to_string(&html).expect("read report.html");
    assert!(
        html_text.contains(r#"<span class="badge fail">fail</span>"#),
        "FAIL verdict must render the fail badge"
    );
    assert!(html_text.contains("cli-fail-report"));

    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fema(dir.path())
        .arg("report")
        .arg(&results)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("Report written")
                .and(predicates::str::contains("report.html")),
        );
    let html_text = fs::read_to_string(&html).expect("read regenerated report.html");
    assert!(
        html_text.contains(r#"<span class="badge fail">fail</span>"#),
        "regenerated FAIL report must keep the fail badge"
    );
}

#[test]
fn run_and_report_use_materials_from_config_dir() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_library_material_case(&dir, "cli-report-config");
    let results = dir.path().join("cli-report-config.results");
    let config = TempDir::new().expect("tempdir");
    write_config_materials(&config);
    let empty_xdg = TempDir::new().expect("tempdir");

    // Without --config (empty XDG config) the library material is unknown and
    // validation rejects the case before any results directory is created.
    fema(empty_xdg.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .failure()
        .code(2)
        .stderr(
            predicates::str::contains("unknown material")
                .and(predicates::str::contains("custom-alloy")),
        );
    assert!(!results.exists());

    // `fema --config DIR run` solves and reports with the user material.
    fema(empty_xdg.path())
        .arg("--config")
        .arg(config.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement").and(predicates::str::contains("PASS")),
        );
    let html = results.join("report/report.html");
    assert!(html.is_file());
    let html_text = fs::read_to_string(&html).expect("read report.html");
    assert!(
        html_text.contains("custom-alloy")
            && html_text.contains("user file")
            && html_text.contains("123 GPa"),
        "report from fema --config run must resolve the user material:\n{html_text}"
    );

    // `fema --config DIR report <results>` regenerates with the user material.
    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fema(empty_xdg.path())
        .arg("--config")
        .arg(config.path())
        .arg("report")
        .arg(&results)
        .assert()
        .success()
        .stdout(predicates::str::contains("report.html"));
    let html_text = fs::read_to_string(&html).expect("read regenerated report.html");
    assert!(
        html_text.contains("user file") && html_text.contains("123 GPa"),
        "fema --config report must resolve the user material:\n{html_text}"
    );

    // Without --config `fema report` still succeeds but the library name is
    // unknown (placeholder row), proving the config flag changes resolution.
    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fema(empty_xdg.path())
        .arg("report")
        .arg(&results)
        .assert()
        .success();
    let html_text = fs::read_to_string(&html).expect("read report.html without config");
    assert!(
        html_text.contains("custom-alloy") && html_text.contains("unknown"),
        "report without --config should fall back to the unknown row:\n{html_text}"
    );
    assert!(
        !html_text.contains("123 GPa"),
        "report without --config must not see the user material properties"
    );
}

#[test]
fn cli_report_fatal_error_names_results_dir_and_output_path() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("cli-report-error", vec![ReportFormat::Html]);
    case.output.images = false;
    let case_path = write_case_with(&dir, case);
    let results = dir.path().join("cli-report-error.results");

    fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .arg("--no-report")
        .assert()
        .success();

    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fs::write(results.join("report"), b"blocker").expect("write blocker");

    let results_display = results.display().to_string();
    fema(dir.path())
        .arg("report")
        .arg(&results)
        .assert()
        .failure()
        .code(1)
        .stderr(
            predicates::str::contains(results_display)
                .and(predicates::str::contains("report/report.html")),
        );
}
