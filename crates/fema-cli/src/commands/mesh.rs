//! `fema mesh` — mesh only and print the quality report (task M1-31).
//!
//! Delegates to [`fema_pipeline::run`] with [`StopAfter::Mesh`] and prints
//! the resulting [`MeshQualityReport`]: node/element counts, min/avg quality,
//! a 10-bin text histogram and any quality warnings (in yellow).
//!
//! For CFD analyses (task M5-18) the pipeline runs only `blockMesh` →
//! `surfaceFeatureExtract` → `snappyHexMesh -overwrite` → `checkMesh` in
//! `<results>/openfoam/` and returns no Tet10 quality report
//! (`RunOutcome::quality` is `None`), but stores the typed `checkMesh`
//! summary in `RunOutcome::check_mesh`. The command prints that
//! [`CheckMeshSummary`] directly and never re-reads/re-parses the log.

use std::path::Path;

use anyhow::Result;
use console::style;
use fema_core::progress::RunContext;
use fema_pipeline::{RunOutcome, StopAfter};
use fema_post::{CheckMeshSummary, MeshQualityReport};

/// Width in characters of the longest histogram bar.
const HISTOGRAM_BAR_WIDTH: usize = 40;

/// Arguments for `fema mesh`.
pub(crate) struct MeshArgs<'a> {
    /// Case file path.
    pub case: &'a Path,
    /// Global `--config DIR` override for the material library config root.
    pub config: Option<&'a Path>,
    /// Run context (progress sink, cancellation and tool paths).
    pub ctx: &'a RunContext,
}

/// Meshes `case` (stopping after the mesh stage) and prints the quality
/// report to stdout.
///
/// # Errors
/// Propagated from [`fema_pipeline::run`]; `main` prints the error chain and
/// maps it to the contracts §15 exit codes.
pub(crate) fn run(args: MeshArgs<'_>) -> Result<i32> {
    let opts = super::run::run_options(StopAfter::Mesh, None, None, false, args.config);
    let outcome = fema_pipeline::run(args.case, &opts, args.ctx)?;
    for line in outcome_lines(&outcome) {
        println!("{line}");
    }
    Ok(0)
}

/// Renders the mesh command output: the typed CFD `checkMesh` summary when
/// present (no log parsing), otherwise the FEM quality report.
fn outcome_lines(outcome: &RunOutcome) -> Vec<String> {
    if let Some(check_mesh) = &outcome.check_mesh {
        let log_path = outcome
            .results_dir
            .join("logs")
            .join("openfoam")
            .join("checkMesh.log");
        cfd_mesh_lines(check_mesh, &log_path)
    } else if let Some(quality) = &outcome.quality {
        quality_report_lines(quality)
    } else {
        vec![
            style("CFD mesh").bold().to_string(),
            format!(
                "  (no mesh summary available under {})",
                outcome.results_dir.display()
            ),
        ]
    }
}

/// Renders a parsed `checkMesh` summary as terminal lines (pure,
/// unit-testable).
fn cfd_mesh_lines(summary: &CheckMeshSummary, log_path: &Path) -> Vec<String> {
    let verdict = if summary.ok {
        style("Mesh OK").green().bold().to_string()
    } else {
        style(format!("{} failed mesh checks", summary.failed_checks))
            .red()
            .bold()
            .to_string()
    };
    vec![
        style("CFD mesh (checkMesh)").bold().to_string(),
        format!("  Cells: {}", summary.cells),
        format!("  Faces: {}", summary.faces),
        format!("  Points: {}", summary.points),
        format!(
            "  Max non-orthogonality: {:.4} deg",
            summary.max_non_orthogonality
        ),
        format!("  Max skewness: {:.4}", summary.max_skewness),
        format!("  Max aspect ratio: {:.4}", summary.max_aspect_ratio),
        format!("  Result: {verdict}"),
        format!("  Log: {}", log_path.display()),
    ]
}

/// Renders the quality report as terminal lines (pure, unit-testable).
fn quality_report_lines(quality: &MeshQualityReport) -> Vec<String> {
    let mut lines = vec![
        style("Mesh quality").bold().to_string(),
        format!("  Nodes: {}", quality.n_nodes),
        format!("  Elements: {} (Tet10)", quality.n_tets),
        format!("  Boundary triangles: {}", quality.n_boundary_tris),
        format!("  Min quality: {:.4}", quality.min_quality),
        format!("  Avg quality: {:.4}", quality.avg_quality),
        format!("  Min Jacobian ratio: {:.4}", quality.min_jacobian_ratio),
        format!("  Poor elements: {}", quality.n_poor),
        format!("  Inverted elements: {}", quality.n_inverted),
        "  Quality histogram:".to_owned(),
    ];

    let max_count = quality.histogram.iter().copied().max().unwrap_or(0);
    for (bin, &count) in quality.histogram.iter().enumerate() {
        let low = bin as f64 / 10.0;
        let high = (bin + 1) as f64 / 10.0;
        let interval = if bin == 9 {
            format!("[{low:.1}, {high:.1}]")
        } else {
            format!("[{low:.1}, {high:.1})")
        };
        let bar_width = if max_count == 0 {
            0
        } else {
            (count * HISTOGRAM_BAR_WIDTH).div_ceil(max_count)
        };
        lines.push(format!(
            "    {interval}  {count:>6}  {}",
            "#".repeat(bar_width)
        ));
    }

    for warning in &quality.warnings {
        lines.push(format!(
            "  {}",
            style(format!("warning: {warning}")).yellow()
        ));
    }

    lines
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;

    #[test]
    fn quality_report_lists_counts_histogram_and_warnings() {
        let report = MeshQualityReport {
            n_nodes: 10,
            n_tets: 1,
            n_boundary_tris: 4,
            min_quality: 0.8,
            avg_quality: 0.9,
            min_jacobian_ratio: 1.0,
            histogram: [0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
            n_poor: 0,
            n_inverted: 0,
            worst_elements: Vec::new(),
            warnings: vec!["test warning".to_owned()],
        };
        let lines = quality_report_lines(&report);
        let text = lines.join("\n");

        assert!(text.contains("Nodes: 10"), "{text}");
        assert!(text.contains("Elements: 1 (Tet10)"), "{text}");
        assert!(text.contains("Min quality: 0.8000"), "{text}");
        assert!(text.contains("Avg quality: 0.9000"), "{text}");
        assert!(text.contains("[0.0, 0.1)"), "{text}");
        assert!(text.contains("[0.9, 1.0]"), "{text}");
        assert!(text.contains("test warning"), "{text}");
        assert_eq!(
            lines
                .iter()
                .filter(|line| line.trim_start().starts_with('['))
                .count(),
            10,
            "the report must show all ten histogram bins"
        );
    }

    #[test]
    fn cfd_mesh_summary_lists_checkmesh_counts_metrics_and_verdict() {
        let summary = CheckMeshSummary {
            cells: 512,
            faces: 1600,
            points: 600,
            max_non_orthogonality: 12.5,
            max_skewness: 0.75,
            max_aspect_ratio: 4.0,
            ok: true,
            failed_checks: 0,
            messages: Vec::new(),
        };
        let text = cfd_mesh_lines(
            &summary,
            Path::new("/tmp/results/logs/openfoam/checkMesh.log"),
        )
        .join("\n");
        assert!(text.contains("CFD mesh (checkMesh)"), "{text}");
        assert!(text.contains("Cells: 512"), "{text}");
        assert!(text.contains("Faces: 1600"), "{text}");
        assert!(text.contains("Points: 600"), "{text}");
        assert!(
            text.contains("Max non-orthogonality: 12.5000 deg"),
            "{text}"
        );
        assert!(text.contains("Max skewness: 0.7500"), "{text}");
        assert!(text.contains("Max aspect ratio: 4.0000"), "{text}");
        assert!(text.contains("Result: Mesh OK"), "{text}");
        assert!(text.contains("checkMesh.log"), "{text}");

        let failed = CheckMeshSummary {
            ok: false,
            failed_checks: 2,
            ..summary
        };
        let text = cfd_mesh_lines(&failed, Path::new("checkMesh.log")).join("\n");
        assert!(text.contains("2 failed mesh checks"), "{text}");
    }

    #[test]
    fn outcome_lines_use_typed_check_mesh_without_reading_the_log() {
        let summary = CheckMeshSummary {
            cells: 64,
            faces: 208,
            points: 81,
            max_non_orthogonality: 5.0,
            max_skewness: 0.25,
            max_aspect_ratio: 2.0,
            ok: true,
            failed_checks: 0,
            messages: Vec::new(),
        };
        let missing_results = PathBuf::from("/nonexistent/typed-only.results");
        let outcome = RunOutcome {
            results_dir: missing_results.clone(),
            summary: None,
            quality: None,
            check_mesh: Some(summary),
            stage_times: Vec::new(),
        };
        assert!(
            !missing_results.exists(),
            "test must not rely on a readable checkMesh.log on disk"
        );
        let text = outcome_lines(&outcome).join("\n");
        assert!(text.contains("CFD mesh (checkMesh)"), "{text}");
        assert!(text.contains("Cells: 64"), "{text}");
        assert!(text.contains("Result: Mesh OK"), "{text}");
        assert!(
            text.contains(
                &missing_results
                    .join("logs/openfoam/checkMesh.log")
                    .display()
                    .to_string()
            ),
            "log path label missing: {text}"
        );
    }

    #[test]
    fn empty_histogram_renders_without_bars() {
        let report = MeshQualityReport {
            n_nodes: 0,
            n_tets: 0,
            n_boundary_tris: 0,
            min_quality: 0.0,
            avg_quality: 0.0,
            min_jacobian_ratio: 0.0,
            histogram: [0; 10],
            n_poor: 0,
            n_inverted: 0,
            worst_elements: Vec::new(),
            warnings: Vec::new(),
        };
        let text = quality_report_lines(&report).join("\n");
        assert!(
            !text.contains('#'),
            "empty mesh has no histogram bars: {text}"
        );
        assert!(text.contains("Elements: 0"), "{text}");
    }
}
