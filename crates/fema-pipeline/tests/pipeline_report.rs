//! Integration tests for the report stage and `regenerate_report` (task
//! M2-17, wave 13 remediation).
//!
//! All tests run without gmsh: each case references a pre-meshed Tet10
//! `x.msh` written with `fema_geometry::write_msh_tet10` from the testkit box
//! mesher (decision D8). The shared case fixture lives in
//! `fema_testkit::cases::report_case` / `report_case_mesh`.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use fema_core::case::{MaterialAssignment, ReportFormat};
use fema_core::material::MaterialRecord;
use fema_core::progress::{ProgressEvent, ProgressSink, RunContext, Stage};
use fema_geometry::write_msh_tet10;
use fema_pipeline::{
    RunOptions, regenerate_report, regenerate_report_from_results, regenerate_report_with_config,
    run,
};
use fema_post::ResultsDir;
use fema_testkit::cases::{report_case, report_case_mesh};
use tempfile::TempDir;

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

/// Records every progress event forwarded to it (wrapped by the run's
/// `FileLogSink`).
#[derive(Default)]
struct RecordingSink(Mutex<Vec<ProgressEvent>>);

impl ProgressSink for RecordingSink {
    fn event(&self, ev: ProgressEvent) {
        self.0.lock().expect("recording sink poisoned").push(ev);
    }
}

/// Thread-safe byte buffer used as a `tracing_subscriber` writer.
#[derive(Clone, Default)]
struct SharedBuffer(Arc<Mutex<Vec<u8>>>);

impl SharedBuffer {
    fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().expect("buffer poisoned")).into_owned()
    }
}

struct SharedWriter(SharedBuffer);

impl Write for SharedWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0
            .0
            .lock()
            .expect("buffer poisoned")
            .extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl<'a> tracing_subscriber::fmt::MakeWriter<'a> for SharedBuffer {
    type Writer = SharedWriter;

    fn make_writer(&'a self) -> Self::Writer {
        SharedWriter(self.clone())
    }
}

/// Captures `tracing` error output emitted on the current thread while
/// running `f`.
fn capture_tracing_errors<T>(f: impl FnOnce() -> T) -> (T, String) {
    let buffer = SharedBuffer::default();
    let subscriber = tracing_subscriber::fmt()
        .with_writer(buffer.clone())
        .with_ansi(false)
        .with_max_level(tracing_subscriber::filter::LevelFilter::ERROR)
        .finish();
    let result = tracing::subscriber::with_default(subscriber, f);
    (result, buffer.text())
}

/// Finds at least one PNG file under `report/images/`.
fn report_images(dir: &Path) -> Vec<PathBuf> {
    let images_dir = dir.join("report").join("images");
    if !images_dir.is_dir() {
        return Vec::new();
    }
    fs::read_dir(&images_dir)
        .expect("read report/images")
        .filter_map(Result::ok)
        .map(|entry| entry.path())
        .filter(|path| path.extension().and_then(|ext| ext.to_str()) == Some("png"))
        .collect()
}

/// Extracts the most recent `StageFinished` summary for `Stage::Report`.
fn report_stage_summary(sink: &RecordingSink) -> String {
    let events = sink.0.lock().expect("recording sink poisoned");
    events
        .iter()
        .rev()
        .find_map(|event| match event {
            ProgressEvent::StageFinished {
                stage: Stage::Report,
                summary: Some(summary),
                ..
            } => Some(summary.clone()),
            _ => None,
        })
        .expect("the Report stage must finish with a summary note")
}

#[test]
#[cfg(feature = "pdf")]
fn run_with_html_and_pdf_writes_reports_images_and_manifest() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(
        &dir,
        "report-run",
        vec![ReportFormat::Html, ReportFormat::Pdf],
    );

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run with reports");

    let results = dir.path().join("report-run.results");
    assert_eq!(outcome.results_dir, results);
    assert!(
        outcome.summary.is_some(),
        "the analysis summary is returned"
    );

    let html_path = results.join("report/report.html");
    let pdf_path = results.join("report/report.pdf");
    assert!(html_path.is_file(), "{} must exist", html_path.display());
    assert!(pdf_path.is_file(), "{} must exist", pdf_path.display());
    let html = fs::read_to_string(&html_path).expect("read report.html");
    assert!(
        html.contains("data:image/png;base64,"),
        "rendered images must be attached to the HTML report"
    );
    let pdf = fs::read(&pdf_path).expect("read report.pdf");
    assert!(
        pdf.starts_with(b"%PDF-"),
        "the PDF report must start with the PDF header"
    );
    let images = report_images(&results);
    assert!(
        !images.is_empty(),
        "report images must be written under report/images/"
    );

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let manifest = results_dir.read_manifest().expect("read manifest");
    assert_eq!(
        manifest.report_files,
        vec![
            "report/report.html".to_owned(),
            "report/report.pdf".to_owned()
        ]
    );

    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    let write_results = stages
        .iter()
        .position(|&stage| stage == Stage::WriteResults)
        .expect("WriteResults recorded");
    let report = stages
        .iter()
        .position(|&stage| stage == Stage::Report)
        .expect("Report recorded");
    assert!(write_results < report, "Report must run after WriteResults");
}

#[test]
fn output_images_false_writes_no_report_images_or_embedded_images() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("report-no-images", vec![ReportFormat::Html]);
    case.output.images = false;
    let case_path = write_case_with(&dir, case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run with images disabled");
    assert!(outcome.summary.is_some());

    let results = dir.path().join("report-no-images.results");
    let html_path = results.join("report/report.html");
    assert!(html_path.is_file(), "report.html must still be written");
    let html = fs::read_to_string(&html_path).expect("read report.html");
    assert!(
        !html.contains("data:image/png;base64,"),
        "images=false must not embed data URIs"
    );
    assert!(
        !html.contains("<img"),
        "images=false must not emit <img> tags"
    );
    assert!(
        !results.join("report/images").exists(),
        "images=false must not create report/images/"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
    assert!(
        outcome
            .stage_times
            .iter()
            .any(|(stage, _)| *stage == Stage::Report),
        "the report stage must still run and succeed without images"
    );
}

#[test]
fn viewport_images_win_over_rasterized_images_in_path_order() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "report-viewport", vec![ReportFormat::Html]);
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run");

    let results = dir.path().join("report-viewport.results");
    let html_path = results.join("report/report.html");
    let initial = fs::read_to_string(&html_path).expect("read initial report.html");
    assert!(
        initial.contains("<figure>"),
        "the baseline report embeds rasterized images"
    );

    let images_dir = results.join("report/images");
    fs::create_dir_all(&images_dir).expect("create report/images");
    // Write out of order so path-order sorting is exercised.
    fs::write(images_dir.join("viewport_2.png"), b"second-viewport-png").expect("write 2");
    fs::write(images_dir.join("viewport_1.png"), b"first-viewport-png").expect("write 1");

    let regeneration = regenerate_report_from_results(&results, None, &RunContext::new_silent())
        .expect("regenerate report from stored case formats");
    assert_eq!(regeneration.formats, vec![ReportFormat::Html]);
    assert_eq!(regeneration.written, vec![html_path.clone()]);

    let html = fs::read_to_string(&html_path).expect("read regenerated report.html");
    assert_eq!(
        html.matches("<figure>").count(),
        2,
        "only the two viewport images must be embedded (rasterized images are replaced)"
    );
    let first = html
        .find("Viewport image (viewport_1.png)")
        .expect("viewport_1 caption missing");
    let second = html
        .find("Viewport image (viewport_2.png)")
        .expect("viewport_2 caption missing");
    assert!(
        first < second,
        "viewport images must be embedded in path order"
    );
    assert_eq!(
        fs::read(images_dir.join("viewport_1.png")).expect("viewport_1 preserved"),
        b"first-viewport-png"
    );
    assert_eq!(
        fs::read(images_dir.join("viewport_2.png")).expect("viewport_2 preserved"),
        b"second-viewport-png"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
}

#[test]
fn viewport_images_are_embedded_even_when_auto_images_are_disabled() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("report-viewport-explicit", vec![ReportFormat::Html]);
    case.output.images = false;
    let case_path = write_case_with(&dir, case);
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run");

    let results = dir.path().join("report-viewport-explicit.results");
    let images_dir = results.join("report/images");
    fs::create_dir_all(&images_dir).expect("create report/images");
    fs::write(images_dir.join("viewport_1.png"), b"explicit-viewport-png").expect("write viewport");

    regenerate_report(&results, &[ReportFormat::Html], &RunContext::new_silent())
        .expect("regenerate report");
    let html = fs::read_to_string(results.join("report/report.html")).expect("read report.html");
    assert_eq!(
        html.matches("<figure>").count(),
        1,
        "the explicit viewport image must be embedded despite images=false"
    );
    assert!(html.contains("Viewport image (viewport_1.png)"));
}

#[test]
fn run_report_override_replaces_case_formats() {
    // Case asks for PDF, override asks for HTML only → HTML only is written.
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "report-override-html", vec![ReportFormat::Pdf]);
    run(
        &case_path,
        &RunOptions {
            report: Some(vec![ReportFormat::Html]),
            ..RunOptions::default()
        },
        &RunContext::new_silent(),
    )
    .expect("run with HTML override");
    let results = dir.path().join("report-override-html.results");
    assert!(results.join("report/report.html").is_file());
    assert!(!results.join("report/report.pdf").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);

    // Case asks for HTML, override asks for PDF only → PDF only is written.
    #[cfg(feature = "pdf")]
    {
        let dir = TempDir::new().expect("tempdir");
        let case_path = write_case(&dir, "report-override-pdf", vec![ReportFormat::Html]);
        run(
            &case_path,
            &RunOptions {
                report: Some(vec![ReportFormat::Pdf]),
                ..RunOptions::default()
            },
            &RunContext::new_silent(),
        )
        .expect("run with PDF override");
        let results = dir.path().join("report-override-pdf.results");
        assert!(results.join("report/report.pdf").is_file());
        assert!(!results.join("report/report.html").exists());
        let manifest = ResultsDir::open(&results)
            .expect("open results dir")
            .read_manifest()
            .expect("read manifest");
        assert_eq!(manifest.report_files, vec!["report/report.pdf".to_owned()]);
    }
}

#[test]
fn regenerate_report_works_offline_without_touching_solve_artifacts() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "report-regen", vec![ReportFormat::Html]);
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run");

    let results = dir.path().join("report-regen.results");
    let summary_path = results.join("summary.json");
    let summary_before = fs::read(&summary_path).expect("read summary.json");
    let field_path = results.join("fields/static/von_mises.f64");
    let field_before = fs::read(&field_path).expect("read stored field");
    let html_path = results.join("report/report.html");

    // Regeneration must not need the original geometry file nor any solver.
    fs::remove_file(dir.path().join("x.msh")).expect("remove x.msh");
    fs::remove_dir_all(results.join("report")).expect("remove report dir");

    let written = regenerate_report(&results, &[ReportFormat::Html], &RunContext::new_silent())
        .expect("regenerate report offline");
    assert_eq!(written, vec![html_path.clone()]);
    assert!(html_path.is_file());
    let html = fs::read_to_string(&html_path).expect("read regenerated report.html");
    assert!(
        html.contains("report-regen") && html.contains("steel"),
        "regenerated report must carry the case content"
    );
    assert!(
        !report_images(&results).is_empty(),
        "report images must be regenerated offline"
    );

    assert_eq!(
        fs::read(&summary_path).expect("read summary.json"),
        summary_before,
        "summary.json must not be touched by report regeneration"
    );
    assert_eq!(
        fs::read(&field_path).expect("read stored field"),
        field_before,
        "stored result fields must not be touched"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
}

#[test]
fn empty_report_list_and_empty_override_skip_generation() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "report-skip-empty", Vec::new());
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run without reports");
    let results = dir.path().join("report-skip-empty.results");
    assert!(!results.join("report/report.html").exists());
    assert!(!results.join("report/report.pdf").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(manifest.report_files.is_empty());

    let override_dir = TempDir::new().expect("tempdir");
    let override_case = write_case(
        &override_dir,
        "report-skip-override",
        vec![ReportFormat::Html],
    );
    run(
        &override_case,
        &RunOptions {
            report: Some(Vec::new()),
            ..RunOptions::default()
        },
        &RunContext::new_silent(),
    )
    .expect("run with report override disabled");
    let override_results = override_dir.path().join("report-skip-override.results");
    assert!(!override_results.join("report/report.html").exists());
    let manifest = ResultsDir::open(&override_results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(manifest.report_files.is_empty());
}

#[test]
fn empty_report_formats_are_a_noop_with_summary_note() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, "report-empty-formats", Vec::new());
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run");
    let results = dir.path().join("report-empty-formats.results");

    let sink = Arc::new(RecordingSink::default());
    let ctx = RunContext {
        progress: sink.clone(),
        ..RunContext::new_silent()
    };
    let written =
        regenerate_report(&results, &[], &ctx).expect("empty format list must be a no-op");
    assert!(written.is_empty());
    assert_eq!(
        report_stage_summary(&sink),
        "no report formats requested",
        "the empty-format summary branch must be reachable"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(manifest.report_files.is_empty());
}

#[test]
fn regenerate_report_with_config_resolves_user_materials() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_library_material_case(&dir, "report-config");
    let results = dir.path().join("report-config.results");
    let config = TempDir::new().expect("tempdir");
    write_config_materials(&config);

    // The run stage threads RunOptions.config_dir into report generation.
    run(
        &case_path,
        &RunOptions {
            config_dir: Some(config.path().to_path_buf()),
            ..RunOptions::default()
        },
        &RunContext::new_silent(),
    )
    .expect("run with config dir");
    let html_path = results.join("report/report.html");
    let html = fs::read_to_string(&html_path).expect("read report.html");
    assert!(html.contains("custom-alloy"), "material name missing");
    assert!(html.contains("user file"), "user-file source missing");
    assert!(html.contains("123 GPa"), "user material E missing");

    // Offline regeneration with the same config resolves it again.
    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    let written = regenerate_report_with_config(
        &results,
        &[ReportFormat::Html],
        Some(config.path()),
        &RunContext::new_silent(),
    )
    .expect("regenerate with config dir");
    assert_eq!(written, vec![html_path.clone()]);
    let html = fs::read_to_string(&html_path).expect("read regenerated report.html");
    assert!(html.contains("user file") && html.contains("123 GPa"));

    // A config root without the material file falls back to the unknown row.
    let empty_config = TempDir::new().expect("tempdir");
    regenerate_report_with_config(
        &results,
        &[ReportFormat::Html],
        Some(empty_config.path()),
        &RunContext::new_silent(),
    )
    .expect("regenerate with empty config root");
    let html = fs::read_to_string(&html_path).expect("read report.html without user material");
    assert!(html.contains("custom-alloy"));
    assert!(
        html.contains("unknown"),
        "material should be unknown without the config file"
    );
    assert!(!html.contains("123 GPa"));
}

#[test]
fn fatal_html_error_names_results_dir_and_output_path() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("report-error-path", Vec::new());
    case.output.images = false;
    let case_path = write_case_with(&dir, case);
    run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run");
    let results = dir.path().join("report-error-path.results");

    // Replace the report directory with a regular file so create_dir_all
    // fails portably (no permissions/root assumptions).
    fs::remove_dir_all(results.join("report")).expect("remove report dir");
    fs::write(results.join("report"), b"blocker").expect("write blocker");

    let err = regenerate_report(&results, &[ReportFormat::Html], &RunContext::new_silent())
        .expect_err("blocked report directory must fail");
    let message = err.to_string();
    assert!(
        message.contains(&results.display().to_string()),
        "results directory missing from error: {message}"
    );
    assert!(
        message.contains("report/report.html"),
        "output path missing from error: {message}"
    );
}

#[test]
fn pdf_write_failure_is_non_fatal_and_logged() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(
        &dir,
        "report-pdf-fail",
        vec![ReportFormat::Html, ReportFormat::Pdf],
    );
    let results = dir.path().join("custom-results");
    // Force `write_pdf`'s final file write to fail by pre-creating the PDF
    // target as a directory; the results store never wipes `report/`.
    fs::create_dir_all(results.join("report/report.pdf")).expect("pre-create blocking directory");

    let sink = Arc::new(RecordingSink::default());
    let silent = RunContext::new_silent();
    let ctx = RunContext {
        progress: sink.clone(),
        ..silent
    };
    let (outcome, tracing_output) = capture_tracing_errors(|| {
        run(
            &case_path,
            &RunOptions {
                results_dir: Some(results.clone()),
                ..RunOptions::default()
            },
            &ctx,
        )
    });
    let outcome = outcome.expect("a PDF write failure must not fail the run");
    assert!(outcome.summary.is_some());

    assert!(
        results.join("report/report.html").is_file(),
        "the HTML report must be kept when PDF generation fails"
    );
    assert!(
        !results.join("report/report.pdf").is_file(),
        "no PDF file must be produced by the failing writer"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(
        manifest.report_files,
        vec!["report/report.html".to_owned()],
        "the manifest lists only the successfully written report file"
    );

    let results_display = results.display().to_string();
    let report_summary = report_stage_summary(&sink);
    assert!(
        report_summary.contains("partial success")
            && report_summary.contains("PDF report failed")
            && report_summary.contains("report/report.pdf under")
            && report_summary.contains(&results_display),
        "unexpected report stage summary: {report_summary}"
    );

    assert!(
        tracing_output.contains("PDF report generation failed")
            && tracing_output.contains(&results_display),
        "the failure must be logged through tracing::error! with the results path: {tracing_output}"
    );
    let log = fs::read_to_string(results.join("logs/fema.log")).expect("read fema.log");
    assert!(
        log.contains("PDF report failed")
            && log.contains("partial success")
            && log.contains(&results_display),
        "logs/fema.log must carry the partial-success summary note with the path:\n{log}"
    );
}

#[test]
fn pdf_only_failure_reports_nothing_written_not_partial_success() {
    let dir = TempDir::new().expect("tempdir");
    let mut case = report_case("report-pdf-only-fail", vec![ReportFormat::Pdf]);
    case.output.images = false;
    let case_path = write_case_with(&dir, case);
    let results = dir.path().join("custom-results");
    fs::create_dir_all(results.join("report/report.pdf")).expect("pre-create blocking directory");

    let sink = Arc::new(RecordingSink::default());
    let ctx = RunContext {
        progress: sink.clone(),
        ..RunContext::new_silent()
    };
    let (outcome, tracing_output) = capture_tracing_errors(|| {
        run(
            &case_path,
            &RunOptions {
                results_dir: Some(results.clone()),
                ..RunOptions::default()
            },
            &ctx,
        )
    });
    let outcome = outcome.expect("a PDF-only failure must not fail the run");
    assert!(outcome.summary.is_some());

    assert!(!results.join("report/report.html").exists());
    assert!(!results.join("report/report.pdf").is_file());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert!(
        manifest.report_files.is_empty(),
        "nothing must be listed when only the failed PDF was requested"
    );

    let results_display = results.display().to_string();
    let report_summary = report_stage_summary(&sink);
    assert!(
        report_summary.contains("nothing written")
            && report_summary.contains("PDF report failed")
            && report_summary.contains(&results_display)
            && !report_summary.contains("partial success"),
        "PDF-only failure must not claim partial success: {report_summary}"
    );
    assert!(
        tracing_output.contains("PDF report generation failed"),
        "failure must be logged: {tracing_output}"
    );
    let log = fs::read_to_string(results.join("logs/fema.log")).expect("read fema.log");
    assert!(
        log.contains("nothing written")
            && log.contains("PDF report failed")
            && !log.contains("partial success"),
        "logs/fema.log must carry the nothing-written note:\n{log}"
    );
}

#[test]
#[cfg(not(feature = "pdf"))]
fn pdf_feature_off_run_succeeds_logs_error_and_keeps_html() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(
        &dir,
        "report-pdf-feature-off",
        vec![ReportFormat::Html, ReportFormat::Pdf],
    );
    let (outcome, tracing_output) = capture_tracing_errors(|| {
        run(
            &case_path,
            &RunOptions::default(),
            &RunContext::new_silent(),
        )
    });
    let outcome = outcome.expect("a missing PDF feature must not fail the run");
    assert!(outcome.summary.is_some());

    let results = dir.path().join("report-pdf-feature-off.results");
    assert!(results.join("report/report.html").is_file());
    assert!(!results.join("report/report.pdf").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
    assert!(
        tracing_output.contains("PDF report generation failed")
            && tracing_output.contains("built without pdf feature"),
        "the feature-off PDF failure must be logged: {tracing_output}"
    );
}
