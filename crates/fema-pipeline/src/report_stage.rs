//! Pipeline report stage — task M2-17 (contracts §14/§15).
//!
//! [`regenerate_report`] turns a completed results directory into the report
//! formats requested by the case (or by an explicit `fema report <dir>`
//! regeneration):
//!
//! 1. open the existing results directory and read the verbatim `case.toml`
//!    copy stored there by the run (contracts §12.4);
//! 2. build the presentation payload with
//!    [`fema_report::build_report_data_with_config`] (honoring the config
//!    root override for the user material file);
//! 3. collect report images: explicit viewport captures named
//!    `viewport_*.png` under `<results>/report/images/` (written by the GUI's
//!    "Use in report" action, M4-25) **win** — they are attached to
//!    [`ReportData::images`] in path order and replace the automatic
//!    rasterized images, even when `[output] images` is false. When no
//!    `viewport_*.png` file exists and `[output] images` is true (the
//!    default), load the stored [`fema_post::ResultSet`], render the contour
//!    images with [`fema_report::render_images`], write their PNGs under
//!    `report/images/` and attach them to [`ReportData::images`]. Existing
//!    files under `report/images/` are never deleted;
//! 4. write the requested HTML/PDF files and update `manifest.report_files`
//!    with the relative paths of the files that were produced.
//!
//! The pipeline run path (`run_loaded`) calls this same stage after a
//! successful `StopAfter::All` analysis and result write, honoring
//! [`RunOptions::report`](crate::RunOptions::report) as an override of
//! `[output] report`; [`report_formats`] centralizes that resolution.
//! [`regenerate_report_from_results`] is the single-load entry point used by
//! `fema report`: it reads `[output] report` from the stored `case.toml` and
//! reports the resolved formats back to the caller. An empty format list is
//! a successful no-op with a `"no report formats requested"` stage summary.
//!
//! # Paths and config
//!
//! [`regenerate_report_with_config`] and [`regenerate_report_from_results`]
//! take `config_dir: Option<&Path>` (the CLI's global `--config DIR`):
//! `Some(dir)` resolves material names against the built-ins overlaid with
//! `<dir>/fema/materials.toml`, while `None` uses the default XDG location.
//! [`regenerate_report`] delegates with `None`, preserving the contracts §15
//! signature.
//!
//! # PDF failures are non-fatal
//!
//! When a PDF was requested and [`fema_report::write_pdf`] fails — for
//! example because the crate was built without its `pdf` feature, or Typst
//! rejects/exports the document — the failure is logged with
//! [`tracing::error!`], any report files already written stay in place, the
//! manifest lists only the files that were actually produced, and the stage
//! finishes successfully. When at least one file was written the summary
//! says `"partial success: wrote …; PDF report failed …"`; when PDF was the
//! only requested format and nothing was written the summary says
//! `"nothing written: PDF report failed …"`. The run exit code stays `0` for
//! the caller; this matches the report stage's contract that a missing PDF
//! must not fail the whole analysis.
//!
//! Failures reading the results directory/case, rendering images or writing
//! the HTML report are surfaced as [`PipelineError`] (with `Stage::Report`)
//! and name the results directory/output path they occurred under.

use std::path::{Component, Path, PathBuf};

use fema_core::case::{Case, LoadedCase, ReportFormat};
use fema_core::progress::{RunContext, Stage};
use fema_post::ResultsDir;
use fema_report::{
    ImageOptions, ReportImage, build_report_data_with_config, render_images, write_html, write_pdf,
};

use crate::error::PipelineError;

/// Resolves the report format list for a case (pure helper, wave 13 W13-5).
///
/// `override_formats` (from [`RunOptions::report`](crate::RunOptions::report))
/// replaces `[output] report` when present — including an explicit empty list
/// (`--no-report`). Duplicate entries are deduplicated later by the report
/// stage while preserving first-seen order.
#[must_use]
pub fn report_formats(case: &Case, override_formats: Option<&[ReportFormat]>) -> Vec<ReportFormat> {
    match override_formats {
        Some(formats) => formats.to_vec(),
        None => case.output.report.clone(),
    }
}

/// Regenerates the report for an existing results directory (contracts §15).
///
/// `formats` is the list of report formats to write (duplicates are ignored,
/// order preserved). The case is read from `<results_dir>/case.toml`; no
/// solver or original geometry file is needed. Images are rendered when the
/// case's `[output] images` flag is true, written under `report/images/` and
/// attached to the report payload. Materials are resolved against the default
/// material library; use [`regenerate_report_with_config`] to honor a config
/// root override.
///
/// Returns the full paths of the report files that were successfully
/// written (HTML and/or PDF), in requested order. A failed PDF is logged
/// with [`tracing::error!`] and omitted from the returned list and from
/// `manifest.report_files`; the remaining formats still succeed.
///
/// # Errors
/// [`PipelineError::Stage`] with [`Stage::Report`] if the results directory
/// cannot be opened, the stored results cannot be read, report images cannot
/// be rendered/written, HTML rendering fails, or the manifest cannot be
/// updated. [`PipelineError::Case`] if `<results_dir>/case.toml` is missing
/// or cannot be parsed. Cancellation surfaces as [`PipelineError::Cancelled`].
pub fn regenerate_report(
    results_dir: &Path,
    formats: &[ReportFormat],
    ctx: &RunContext,
) -> Result<Vec<PathBuf>, PipelineError> {
    regenerate_report_with_config(results_dir, formats, None, ctx)
}

/// Config-aware variant of [`regenerate_report`] (additive, wave 13 W13-2).
///
/// `config_dir` is the config root (the CLI's global `--config DIR`):
/// `Some(dir)` loads the material library from the built-ins overlaid with
/// `<dir>/fema/materials.toml`; `None` uses the default XDG location
/// (`MaterialLibrary::load_default`).
///
/// # Errors
/// Same as [`regenerate_report`].
pub fn regenerate_report_with_config(
    results_dir: &Path,
    formats: &[ReportFormat],
    config_dir: Option<&Path>,
    ctx: &RunContext,
) -> Result<Vec<PathBuf>, PipelineError> {
    let outcome = run_report_stage(results_dir, ctx, || {
        let inputs = ReportInputs::load(results_dir)?;
        inputs.generate(formats, config_dir, ctx)
    })?;
    Ok(outcome.written)
}

/// Result of [`regenerate_report_from_results`] (additive, wave 13 W13-5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReportRegeneration {
    /// Deduplicated report formats resolved from the stored case's
    /// `[output] report`, in first-seen order. Empty when no report was
    /// requested (successful no-op).
    pub formats: Vec<ReportFormat>,
    /// Full paths of the report files successfully written, in requested
    /// order. Empty for a no-op or when PDF was the only requested format and
    /// failed.
    pub written: Vec<PathBuf>,
}

/// Regenerates the report using the formats stored in `<results_dir>/case.toml`
/// (`[output] report`), loading the results directory and case only once.
///
/// This is the entry point for `fema report`: it resolves the formats from
/// the stored case, passes `config_dir` to the material-library resolution
/// and returns both the resolved formats and the written paths so the CLI can
/// print the appropriate note. An empty `[output] report` is a successful
/// no-op with the `"no report formats requested"` stage summary.
///
/// # Errors
/// Same as [`regenerate_report_with_config`].
pub fn regenerate_report_from_results(
    results_dir: &Path,
    config_dir: Option<&Path>,
    ctx: &RunContext,
) -> Result<ReportRegeneration, PipelineError> {
    let outcome = run_report_stage(results_dir, ctx, || {
        let inputs = ReportInputs::load(results_dir)?;
        let formats = report_formats(&inputs.loaded.case, None);
        inputs.generate(&formats, config_dir, ctx)
    })?;
    Ok(ReportRegeneration {
        formats: outcome.requested,
        written: outcome.written,
    })
}

/// One report-stage execution's successful outputs plus any tolerated PDF
/// failure.
struct GeneratedReports {
    /// Deduplicated requested formats (empty means no-op).
    requested: Vec<ReportFormat>,
    /// Full paths of the HTML/PDF files actually written.
    written: Vec<PathBuf>,
    /// Error message of a failed PDF writer, if a PDF was requested and
    /// failed. Kept for the stage summary note; never propagated as an error.
    pdf_error: Option<String>,
}

impl GeneratedReports {
    /// One-line note reported in `StageFinished` (and written to
    /// `logs/fema.log` by the file-log sink).
    fn stage_summary(&self, results_dir: &Path) -> String {
        if self.requested.is_empty() {
            return "no report formats requested".to_owned();
        }
        let written: Vec<String> = self
            .written
            .iter()
            .map(|path| relative_path(results_dir, path))
            .collect();
        match (&self.pdf_error, written.is_empty()) {
            (Some(error), false) => {
                format!("partial success: wrote {}; {error}", written.join(", "))
            }
            (Some(error), true) => format!("nothing written: {error}"),
            (None, false) => format!("wrote {}", written.join(", ")),
            (None, true) => "no report files were written".to_owned(),
        }
    }
}

/// Runs the report stage inside a `Stage::Report` event wrapper so every exit
/// path gets a stage summary.
fn run_report_stage(
    results_dir: &Path,
    ctx: &RunContext,
    generate: impl FnOnce() -> Result<GeneratedReports, PipelineError>,
) -> Result<GeneratedReports, PipelineError> {
    ctx.check()?;
    ctx.stage_with_summary(Stage::Report, || {
        let outcome = generate();
        let summary = match &outcome {
            Ok(outcome) => Some(outcome.stage_summary(results_dir)),
            Err(err) => Some(format!("failed: {err}")),
        };
        (outcome, summary)
    })
}

/// The results directory and verbatim case loaded once from `case.toml`.
struct ReportInputs {
    results: ResultsDir,
    loaded: LoadedCase,
}

impl ReportInputs {
    /// Opens the results directory and loads its stored `case.toml`.
    fn load(results_dir: &Path) -> Result<Self, PipelineError> {
        let results = ResultsDir::open(results_dir).map_err(stage_error)?;
        let case_path = results.path("case.toml");
        let loaded = LoadedCase::load(&case_path)?;
        Ok(Self { results, loaded })
    }

    /// Builds the report payload and writes the requested formats.
    fn generate(
        self,
        formats: &[ReportFormat],
        config_dir: Option<&Path>,
        ctx: &RunContext,
    ) -> Result<GeneratedReports, PipelineError> {
        let requested = unique_formats(formats);
        if requested.is_empty() {
            return Ok(GeneratedReports {
                requested,
                written: Vec::new(),
                pdf_error: None,
            });
        }

        let results_dir = self.results.root.as_path();
        ctx.check()?;
        let mut data = build_report_data_with_config(&self.results, &self.loaded.case, config_dir)
            .map_err(|err| {
                stage_error(anyhow::anyhow!(
                    "building report data from {}: {err}",
                    results_dir.display()
                ))
            })?;

        // Explicit viewport captures (`viewport_*.png`, M4-25) win over the
        // automatic rasterized images: when present they are embedded in
        // path order and the rasterizer is skipped. They are still attached
        // when `[output] images` is false because the user explicitly chose
        // them for the report.
        let viewport_images = read_viewport_images(&self.results)?;
        if !viewport_images.is_empty() {
            data.images = viewport_images;
        } else if self.loaded.case.output.images {
            ctx.check()?;
            ctx.progress(Stage::Report, None, "rendering report images");
            let result_set = self.results.read_result_set().map_err(|err| {
                stage_error(anyhow::anyhow!(
                    "reading results from {}: {err}",
                    results_dir.display()
                ))
            })?;
            let images = render_images(&result_set, &ImageOptions::default()).map_err(|err| {
                stage_error(anyhow::anyhow!(
                    "rendering report images for {}: {err}",
                    results_dir.display()
                ))
            })?;
            write_report_images(&self.results, &images)?;
            data.images = images;
        }

        let mut generated = GeneratedReports {
            requested,
            written: Vec::new(),
            pdf_error: None,
        };
        for format in generated.requested.clone() {
            ctx.check()?;
            match format {
                ReportFormat::Html => {
                    let path = write_html(&data, results_dir).map_err(|err| {
                        stage_error(anyhow::anyhow!(
                            "writing report/report.html under {}: {err}",
                            results_dir.display()
                        ))
                    })?;
                    generated.written.push(path);
                }
                ReportFormat::Pdf => match write_pdf(&data, results_dir) {
                    Ok(path) => generated.written.push(path),
                    Err(err) => {
                        let pdf_path = results_dir.join("report").join("report.pdf");
                        tracing::error!(
                            results_dir = %results_dir.display(),
                            path = %pdf_path.display(),
                            error = %err,
                            "PDF report generation failed; continuing with remaining report formats"
                        );
                        generated.pdf_error = Some(format!(
                            "PDF report failed (report/report.pdf under {}): {err}",
                            results_dir.display()
                        ));
                    }
                },
            }
        }
        ctx.check()?;

        let report_files: Vec<String> = generated
            .written
            .iter()
            .map(|path| relative_path(results_dir, path))
            .collect();
        self.results
            .update_manifest(|manifest| manifest.report_files = report_files)
            .map_err(|err| {
                stage_error(anyhow::anyhow!(
                    "updating manifest.json under {}: {err}",
                    results_dir.display()
                ))
            })?;

        Ok(generated)
    }
}

/// Deduplicates requested formats while preserving their first-seen order.
fn unique_formats(formats: &[ReportFormat]) -> Vec<ReportFormat> {
    let mut unique = Vec::with_capacity(formats.len());
    for &format in formats {
        if !unique.contains(&format) {
            unique.push(format);
        }
    }
    unique
}

/// Wraps a report-stage error as [`PipelineError::Stage`] on
/// [`Stage::Report`].
fn stage_error(error: impl Into<anyhow::Error>) -> PipelineError {
    PipelineError::stage(Stage::Report, error)
}

/// Reads explicit viewport captures (`report/images/viewport_*.png`) in
/// path (file-name) order, attaching each as a [`ReportImage`].
///
/// The file selection matches the GUI's M4-25 naming convention: regular
/// files directly under `<results>/report/images/` whose names start with
/// `viewport_` and end with `.png`. A missing images directory yields an
/// empty list; read errors name the offending path and results directory.
fn read_viewport_images(results: &ResultsDir) -> Result<Vec<ReportImage>, PipelineError> {
    let images_dir = results.path("report/images");
    let entries = match std::fs::read_dir(&images_dir) {
        Ok(entries) => entries,
        Err(err)
            if matches!(
                err.kind(),
                std::io::ErrorKind::NotFound | std::io::ErrorKind::NotADirectory
            ) =>
        {
            return Ok(Vec::new());
        }
        Err(err) => {
            return Err(stage_error(anyhow::anyhow!(
                "reading report images directory {} under {}: {err}",
                images_dir.display(),
                results.root.display()
            )));
        }
    };
    let mut names = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|err| {
            stage_error(anyhow::anyhow!(
                "reading report images directory {} under {}: {err}",
                images_dir.display(),
                results.root.display()
            ))
        })?;
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with("viewport_") && name.ends_with(".png") && entry.path().is_file() {
            names.push(name);
        }
    }
    names.sort_by(|left, right| viewport_sort_key(left).cmp(&viewport_sort_key(right)));
    let mut images = Vec::with_capacity(names.len());
    for name in names {
        let path = images_dir.join(&name);
        let png = std::fs::read(&path).map_err(|err| {
            stage_error(anyhow::anyhow!(
                "reading viewport report image {} under {}: {err}",
                path.display(),
                results.root.display()
            ))
        })?;
        images.push(ReportImage {
            caption: format!("Viewport image ({name})"),
            file_name: format!("images/{name}"),
            png,
        });
    }
    Ok(images)
}

/// Natural sort key for `viewport_*.png` names: numeric indices compare in
/// capture order (`viewport_2.png` before `viewport_10.png`), while
/// non-numeric names fall back to lexicographic order after the numeric ones.
fn viewport_sort_key(name: &str) -> (u8, u64, &str) {
    let index = name
        .strip_prefix("viewport_")
        .and_then(|rest| rest.strip_suffix(".png"))
        .and_then(|stem| stem.parse::<u64>().ok());
    match index {
        Some(index) => (0, index, name),
        None => (1, 0, name),
    }
}

/// Writes rendered report images under `<results>/report/<file_name>`
/// (contracts §12.4: `report/images/*.png`). `file_name` comes from the
/// rasterizer as a report-relative path such as `images/static_von_mises.png`;
/// absolute or parent-traversing paths are rejected defensively.
fn write_report_images(results: &ResultsDir, images: &[ReportImage]) -> Result<(), PipelineError> {
    if images.is_empty() {
        return Ok(());
    }
    let report_dir = results.path("report");
    for image in images {
        let relative = Path::new(&image.file_name);
        if relative.is_absolute()
            || !relative
                .components()
                .all(|component| matches!(component, Component::Normal(_)))
        {
            return Err(stage_error(anyhow::anyhow!(
                "invalid report image path '{}' in results directory {}",
                image.file_name,
                results.root.display()
            )));
        }
        let path = report_dir.join(relative);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|err| {
                stage_error(anyhow::anyhow!(
                    "creating report image directory {}: {err}",
                    parent.display()
                ))
            })?;
        }
        std::fs::write(&path, &image.png).map_err(|err| {
            stage_error(anyhow::anyhow!(
                "writing report image {}: {err}",
                path.display()
            ))
        })?;
    }
    Ok(())
}

/// Formats `path` relative to `root` with forward slashes, falling back to
/// the path itself if it is not under `root`.
fn relative_path(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .replace('\\', "/")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unique_formats_deduplicates_preserving_first_seen_order() {
        use ReportFormat::{Html, Pdf};
        assert_eq!(
            unique_formats(&[Html, Pdf, Html, Pdf, Pdf]),
            vec![Html, Pdf]
        );
        assert_eq!(unique_formats(&[Pdf, Html, Pdf]), vec![Pdf, Html]);
        assert!(unique_formats(&[]).is_empty());
    }

    #[test]
    fn relative_path_strips_root_and_normalizes_separators() {
        assert_eq!(
            relative_path(
                Path::new("/results"),
                Path::new("/results/report/report.html")
            ),
            "report/report.html"
        );
        assert_eq!(
            relative_path(Path::new("/results"), Path::new("/results/a\\b.png")),
            "a/b.png"
        );
        assert_eq!(
            relative_path(Path::new("/results"), Path::new("/other/x.png")),
            "/other/x.png"
        );
    }

    #[test]
    fn read_viewport_images_reads_only_sorted_viewport_pngs() {
        let dir = tempfile::tempdir().expect("tempdir");
        let root = dir.path().join("case.results");
        let results = ResultsDir::create(&root).expect("create results dir");

        // No report/images directory yet: empty, not an error.
        let empty = read_viewport_images(&results).expect("missing images dir is empty");
        assert!(empty.is_empty());

        let images_dir = root.join("report/images");
        std::fs::create_dir_all(images_dir.join("viewport_dir.png")).expect("create dir");
        std::fs::write(images_dir.join("viewport_2.png"), b"two").expect("write 2");
        std::fs::write(images_dir.join("viewport_1.png"), b"one").expect("write 1");
        std::fs::write(images_dir.join("static_von_mises.png"), b"raster").expect("write raster");
        std::fs::write(images_dir.join("viewport_3.png.tmp"), b"tmp").expect("write tmp");

        let images = read_viewport_images(&results).expect("read viewport images");
        assert_eq!(images.len(), 2);
        assert_eq!(images[0].file_name, "images/viewport_1.png");
        assert_eq!(images[0].png, b"one");
        assert_eq!(images[0].caption, "Viewport image (viewport_1.png)");
        assert_eq!(images[1].file_name, "images/viewport_2.png");
        assert_eq!(images[1].png, b"two");
    }

    #[test]
    fn viewport_images_sort_numeric_indices_naturally() {
        let dir = tempfile::tempdir().expect("tempdir");
        let root = dir.path().join("case.results");
        let results = ResultsDir::create(&root).expect("create results dir");
        let images_dir = root.join("report/images");
        std::fs::create_dir_all(&images_dir).expect("create images dir");
        for name in [
            "viewport_10.png",
            "viewport_2.png",
            "viewport_1.png",
            "viewport_alpha.png",
            "viewport_11.png",
        ] {
            std::fs::write(images_dir.join(name), name.as_bytes()).expect("write image");
        }

        let images = read_viewport_images(&results).expect("read viewport images");
        let names: Vec<&str> = images
            .iter()
            .map(|image| image.file_name.as_str())
            .collect();
        assert_eq!(
            names,
            vec![
                "images/viewport_1.png",
                "images/viewport_2.png",
                "images/viewport_10.png",
                "images/viewport_11.png",
                "images/viewport_alpha.png",
            ]
        );
    }

    #[test]
    fn write_report_images_writes_valid_and_rejects_unsafe_paths() {
        let dir = tempfile::tempdir().expect("tempdir");
        let root = dir.path().join("case.results");
        let results = ResultsDir::create(&root).expect("create results dir");
        let valid = ReportImage {
            caption: "von Mises".to_owned(),
            file_name: "images/static_von_mises.png".to_owned(),
            png: b"png-bytes".to_vec(),
        };

        // No images is a no-op.
        write_report_images(&results, &[]).expect("empty images must succeed");

        write_report_images(&results, std::slice::from_ref(&valid)).expect("write image");
        let written = root.join("report/images/static_von_mises.png");
        assert_eq!(
            std::fs::read(&written).expect("read written image"),
            b"png-bytes"
        );

        for bad in ["../escape.png", "images/../../escape.png"] {
            let image = ReportImage {
                file_name: bad.to_owned(),
                ..valid.clone()
            };
            let err = write_report_images(&results, &[image]).expect_err("traversal must fail");
            let message = err.to_string();
            assert!(
                message.contains("invalid report image path"),
                "unexpected error: {message}"
            );
            assert!(message.contains(bad), "path missing from error: {message}");
            assert!(
                message.contains(&root.display().to_string()),
                "results dir missing from error: {message}"
            );
        }
        assert!(
            !root.join("escape.png").exists(),
            "traversal must not write outside report/"
        );

        let absolute = dir.path().join("absolute.png");
        let image = ReportImage {
            file_name: absolute.to_string_lossy().into_owned(),
            ..valid
        };
        let err = write_report_images(&results, &[image]).expect_err("absolute path must fail");
        assert!(
            err.to_string().contains("invalid report image path"),
            "unexpected error: {err}"
        );
        assert!(!absolute.exists(), "absolute path must not be written");
    }
}
