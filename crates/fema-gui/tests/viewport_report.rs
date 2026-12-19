//! Integration test for M4-25 `use_in_report`: writes viewport PNGs into a
//! real fixture results directory, regenerates the report and verifies the
//! embedded images, index increment and manifest update. No wgpu needed.

use std::fs;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use fema_core::case::ReportFormat;
use fema_core::progress::RunContext;
use fema_geometry::write_msh_tet10;
use fema_gui::export::use_in_report;
use fema_gui::state::AppState;
use fema_pipeline::{RunOptions, run};
use fema_post::ResultsDir;
use fema_testkit::cases::{report_case, report_case_mesh};
use tempfile::TempDir;

/// Encodes a 1×1 RGBA PNG with the given pixel (valid PNG bytes for the
/// report's base64 self-contained HTML).
fn tiny_png(rgba: [u8; 4]) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, 1, 1);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        writer.write_image_data(&rgba).expect("png image data");
    }
    out
}

/// Sorted file names in `dir`, or `None` when the directory does not exist.
fn dir_names(dir: &std::path::Path) -> Option<Vec<String>> {
    let entries = fs::read_dir(dir).ok()?;
    let mut names: Vec<String> = entries
        .map(|entry| {
            entry
                .expect("dir entry")
                .file_name()
                .to_string_lossy()
                .into_owned()
        })
        .collect();
    names.sort();
    Some(names)
}

/// Creates a solved fixture results directory from the shared testkit case
/// (pre-meshed unit cube, HTML report requested, automatic images disabled so
/// the test proves explicit viewport images are embedded regardless).
fn fixture_results() -> (TempDir, std::path::PathBuf, fema_core::case::Case) {
    let dir = TempDir::new().expect("tempdir");
    let mesh = report_case_mesh();
    write_msh_tet10(&mesh, &dir.path().join("x.msh")).expect("write x.msh");
    let mut case = report_case("gui-viewport-report", vec![ReportFormat::Html]);
    case.output.images = false;
    let case_path = dir.path().join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case")).expect("write case");
    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("fixture pipeline run");
    (dir, outcome.results_dir, case)
}

#[test]
fn use_in_report_writes_numbered_pngs_regenerates_report_and_updates_manifest() {
    let (_dir, results, case) = fixture_results();
    let mut state = AppState::for_tests();
    state.case = case;

    // The baseline report has no embedded images (`output.images = false`).
    let baseline = fs::read_to_string(results.join("report/report.html")).expect("read report");
    assert!(!baseline.contains("<figure>"));
    assert!(!baseline.contains("data:image/png;base64,"));

    let first_png = tiny_png([255, 0, 0, 255]);
    let first_report =
        use_in_report(&results, &first_png, &state).expect("first use_in_report must succeed");
    assert_eq!(
        first_report,
        results.join("report/report.html"),
        "the regenerated HTML report path is returned"
    );

    let first_image = results.join("report/images/viewport_1.png");
    assert_eq!(
        fs::read(&first_image).expect("viewport_1.png written"),
        first_png,
        "the PNG bytes must be written unchanged under report/images/viewport_1.png"
    );
    let html = fs::read_to_string(&first_report).expect("read regenerated report");
    assert_eq!(
        html.matches("<figure>").count(),
        1,
        "the explicit viewport image must be embedded despite images=false"
    );
    assert!(html.contains("Viewport image (viewport_1.png)"));
    assert!(
        html.contains(&format!(
            "data:image/png;base64,{}",
            BASE64.encode(&first_png)
        )),
        "HTML must embed the exact viewport PNG bytes"
    );
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(
        manifest.report_files,
        vec!["report/report.html".to_owned()],
        "report generation must update manifest.report_files"
    );

    // A second capture gets the next numeric index; both embed in path order.
    let second_png = tiny_png([0, 0, 255, 255]);
    let second_report =
        use_in_report(&results, &second_png, &state).expect("second use_in_report must succeed");
    assert_eq!(second_report, results.join("report/report.html"));
    assert_eq!(
        fs::read(results.join("report/images/viewport_2.png")).expect("viewport_2.png written"),
        second_png
    );
    assert_eq!(
        fs::read(&first_image).expect("viewport_1.png preserved"),
        first_png,
        "an existing viewport capture must never be overwritten"
    );
    let html = fs::read_to_string(&second_report).expect("read regenerated report");
    assert_eq!(html.matches("<figure>").count(), 2);
    let first_caption = html
        .find("Viewport image (viewport_1.png)")
        .expect("viewport_1 caption");
    let second_caption = html
        .find("Viewport image (viewport_2.png)")
        .expect("viewport_2 caption");
    assert!(
        first_caption < second_caption,
        "viewport images must be embedded in path order"
    );
    assert!(html.contains(&BASE64.encode(&first_png)));
    assert!(html.contains(&BASE64.encode(&second_png)));
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest");
    assert_eq!(manifest.report_files, vec!["report/report.html".to_owned()]);
}

/// W14-6: `ExportAction` is publicly reachable through `fema_gui::state`
/// (contracts §16), matching the crate-root and `export` re-exports.
#[test]
fn export_action_is_public_through_state_module() {
    let save: fema_gui::state::ExportAction = fema_gui::ExportAction::SaveImage;
    let use_in_report: fema_gui::state::ExportAction = fema_gui::export::ExportAction::UseInReport;
    assert_ne!(save, use_in_report);
    let mut state = AppState::for_tests();
    state.export_request = Some(fema_gui::state::ExportAction::UseInReport);
    assert_eq!(
        state.export_request,
        Some(fema_gui::export::ExportAction::UseInReport)
    );
}

/// W14-10: an empty `[output] report` list fails before writing anything, so
/// the report images directory is unchanged and no orphan viewport PNG is
/// left for later reports.
#[test]
fn use_in_report_with_empty_report_list_leaves_images_dir_unchanged() {
    let (_dir, results, mut case) = fixture_results();
    let mut state = AppState::for_tests();
    state.case = case.clone();

    // First capture succeeds and establishes an existing viewport image.
    let first_png = tiny_png([255, 0, 0, 255]);
    use_in_report(&results, &first_png, &state).expect("first use_in_report must succeed");
    let images_dir = results.join("report/images");
    let before = dir_names(&images_dir);
    assert_eq!(before, Some(vec!["viewport_1.png".to_owned()]));

    // Remove the report request from the stored case; the next call must fail
    // before writing viewport_2.png.
    case.output.report.clear();
    let case_path = results.join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case"))
        .expect("write stored case");
    let err = use_in_report(&results, &tiny_png([0, 255, 0, 255]), &state)
        .expect_err("empty report list must fail");
    assert!(
        err.to_string().contains("empty [output] report list"),
        "unexpected error: {err}"
    );
    assert_eq!(
        dir_names(&images_dir),
        before,
        "failed call must leave the images directory unchanged"
    );
    assert!(!images_dir.join("viewport_2.png").exists());
    assert_eq!(
        fs::read(images_dir.join("viewport_1.png")).expect("existing capture kept"),
        first_png
    );
}

/// W14-10: when regeneration fails after the viewport PNG was written, the
/// just-written PNG and newly created images directory are removed so the
/// failed call leaves the directory unchanged.
#[test]
fn use_in_report_removes_viewport_png_when_regeneration_fails() {
    let (_dir, results, case) = fixture_results();
    let mut state = AppState::for_tests();
    state.case = case;

    // Block HTML report writing with a directory at report/report.html.
    let report_dir = results.join("report");
    let html_path = report_dir.join("report.html");
    fs::remove_file(&html_path).expect("remove baseline report.html");
    fs::create_dir(&html_path).expect("create blocking report.html directory");
    let images_dir = report_dir.join("images");
    assert!(
        !images_dir.exists(),
        "fixture with output.images=false starts without report/images"
    );

    let err = use_in_report(&results, &tiny_png([1, 2, 3, 255]), &state)
        .expect_err("report write failure must fail");
    let message = err.to_string();
    assert!(
        message.contains("regenerating the report"),
        "error must name the failed report step: {message}"
    );
    assert!(
        !images_dir.join("viewport_1.png").exists(),
        "failed call must not leave an orphan viewport PNG"
    );
    assert!(
        !images_dir.exists(),
        "a newly created empty images directory must be removed on failure"
    );
}

#[test]
fn use_in_report_reports_invalid_inputs() {
    let (dir, _results, _case) = fixture_results();
    let state = AppState::for_tests();

    let err = use_in_report(&dir.path().join("gui-viewport-report.results"), &[], &state)
        .expect_err("empty PNG must fail");
    assert!(err.to_string().contains("empty viewport image"));

    let missing = dir.path().join("does-not-exist.results");
    let err = use_in_report(&missing, &tiny_png([1, 2, 3, 255]), &state)
        .expect_err("missing results dir must fail");
    let message = err.to_string();
    assert!(
        message.contains("does-not-exist.results"),
        "error must name the results dir: {message}"
    );
}

/// The "Use in report" action runs as a background `JobKind::Report` job:
/// the captured PNG is written and the report regenerated off the UI thread
/// (no pipeline re-run), with the completion recorded in the log panel.
#[test]
fn use_in_report_runs_as_a_background_job() {
    use std::time::{Duration, Instant};

    use fema_gui::jobs::{self, JobKind};

    let (_dir, results, case) = fixture_results();
    let mut state = AppState::for_tests();
    state.case = case;

    jobs::start_report_image(tiny_png([0, 128, 0, 255]), &results, &mut state)
        .expect("start the report-image job");
    assert!(state.jobs.is_busy(), "the job is active right after start");
    assert_eq!(state.jobs.kind, Some(JobKind::Report));

    // Drain events like the egui frame loop does until the job is done.
    let deadline = Instant::now() + Duration::from_secs(30);
    while state.jobs.is_busy() {
        jobs::poll(&mut state);
        assert!(
            Instant::now() < deadline,
            "report job did not finish in 30s"
        );
        std::thread::sleep(Duration::from_millis(2));
    }
    jobs::poll(&mut state);

    // The report was regenerated with the embedded viewport image.
    let html = fs::read_to_string(results.join("report/report.html")).expect("read report");
    assert_eq!(html.matches("<figure>").count(), 1, "one embedded figure");
    assert!(html.contains("data:image/png;base64,"));
    assert!(fs::read(results.join("report/images/viewport_1.png")).is_ok());

    // The completion is visible in the log panel, without a failure toast.
    assert!(
        state
            .log
            .iter()
            .any(|line| line.source == "report" && line.text.contains("regenerated report")),
        "the log must record the regenerated report: {:?}",
        state.log
    );
    assert!(
        state
            .log
            .iter()
            .any(|line| line.source == "jobs" && line.text.contains("Report job finished")),
        "the log must record the job completion: {:?}",
        state.log
    );
    assert!(
        state.jobs.toast.is_none(),
        "a successful job leaves no toast"
    );

    // The image-payload job regenerates in place: it installs no pipeline
    // outputs, so the (here unloaded) results are not touched.
    assert!(state.results.is_none());

    // An empty capture is refused up front without starting a job.
    let mut fresh = AppState::for_tests();
    let err = jobs::start_report_image(Vec::new(), &results, &mut fresh)
        .expect_err("empty PNG must be refused");
    assert!(err.contains("empty"));
    assert!(!fresh.jobs.is_busy(), "no job was started");
}
