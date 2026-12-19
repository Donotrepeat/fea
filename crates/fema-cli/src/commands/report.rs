//! `fema report` — (re)generate a report for an existing results directory
//! (task M2-17).
//!
//! Reads the verbatim `case.toml` copy stored in the results directory,
//! takes the requested formats from `[output] report`, and delegates to
//! [`fema_pipeline::regenerate_report_from_results`] (which loads the results
//! directory and case once and resolves materials with the global
//! `--config DIR` override when given). No solver runs and the original
//! geometry file is not needed, so this works offline on an existing results
//! directory. A case with a failing safety-factor verdict still exits `0`
//! (the user decides what to do with it).

use std::path::Path;

use anyhow::Result;
use fema_core::case::ReportFormat;
use fema_core::progress::RunContext;

/// Args for `fema report`.
pub(crate) struct ReportArgs<'a> {
    /// Results directory (`<case-name>.results`).
    pub results_dir: &'a Path,
    /// Global `--config DIR` override for the material library config root.
    pub config: Option<&'a Path>,
    /// Run context (progress sink, cancellation and tool paths).
    pub ctx: &'a RunContext,
}

/// (Re)generates the report for `results_dir` and prints the written file
/// paths to stdout.
///
/// A failed PDF report is logged and tolerated (exit code remains `0`) just
/// like in the pipeline run path; only the successfully written files are
/// printed. An empty `[output] report` list is a successful no-op with an
/// explanatory note.
///
/// # Errors
/// A missing/invalid results directory or `case.toml`, or a fatal report
/// failure (for example an unwritable HTML report). `main` prints the error
/// chain and maps it to the contracts §15 exit codes.
pub(crate) fn run(args: ReportArgs<'_>) -> Result<i32> {
    let outcome =
        fema_pipeline::regenerate_report_from_results(args.results_dir, args.config, args.ctx)?;
    let formats = outcome.formats;
    let files = outcome.written;
    if formats.is_empty() {
        let case_path = args.results_dir.join("case.toml");
        println!(
            "No report formats requested in {} ([output] report is empty)",
            case_path.display()
        );
        return Ok(0);
    }

    if files.is_empty() {
        println!(
            "No report files were written for {}",
            args.results_dir.display()
        );
    } else {
        for file in &files {
            println!("Report written: {}", file.display());
        }
    }
    if formats.contains(&ReportFormat::Pdf)
        && !files
            .iter()
            .any(|path| path.extension().and_then(|ext| ext.to_str()) == Some("pdf"))
    {
        println!("PDF report was not generated; see the error above.");
    }
    Ok(0)
}
