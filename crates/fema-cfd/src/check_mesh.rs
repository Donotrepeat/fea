//! checkMesh log parser — task M5-06.
//!
//! Parses OpenFOAM `checkMesh` output into [`CheckMeshSummary`]
//! (contracts §12.3, stored as `summary.check_mesh`).
//!
//! Recognized structure (v2312/v2406 wording):
//! - A "Mesh stats" block with `points:`, `faces:`, `cells:` counts (either
//!   one line — `Mesh stats: points: N faces: … cells: …` — or the modern
//!   indented multi-line block; "internal faces/points" entries are skipped
//!   because the bare stem is matched first in both layouts).
//! - Per-check lines `Max aspect ratio = …`, `Max skewness = …` and
//!   `Mesh non-orthogonality Max: …`; values may be decimal or scientific
//!   notation. A missing check line leaves the corresponding field at `0.0`
//!   (the contracts type has plain `f64` fields, not options).
//! - The final verdict: `Mesh OK.` on success or `Failed N mesh checks.`
//!   on failure. [`CheckMeshSummary::ok`] is true when the log contains
//!   "Mesh OK" or when no failed-check line is present (older formats that
//!   print no checks at all are still "ok" with zeroed metrics).

use std::sync::LazyLock;

use fema_post::CheckMeshSummary;
use regex::Regex;

use crate::error::CfdError;

/// Matches the "Mesh stats" header stem of any known checkMesh layout
/// (`Mesh stats` / `Mesh stats:`).
static MESH_STATS_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(?i)mesh\s+stats").expect("static regex compiles"));

/// Text after the stats block that ends it in every known layout: the
/// geometry checks start with "Checking geometry", older versions go
/// straight to the bounding box. Both never contain `points:/faces:/cells:`
/// counts before them.
const REGION_END_MARKERS: [&str; 2] = ["Checking geometry", "Overall domain bounding box"];

/// Matches `points: 98374` inside the stats block.
static POINTS_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"points:\s*(\d+)").expect("static regex compiles"));

/// Matches `faces: 275672` inside the stats block (first match is the total;
/// a later `internal faces:` entry is ignored).
static FACES_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"faces:\s*(\d+)").expect("static regex compiles"));

/// Matches `cells: 88267` inside the stats block.
static CELLS_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"cells:\s*(\d+)").expect("static regex compiles"));

/// Matches the per-check line `Max aspect ratio = 3.02` (value may be
/// decimal or scientific, and may be followed by `OK.` or a `--< WARNING`).
static ASPECT_RATIO_RE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"Max aspect ratio\s*=\s*([-+0-9.eE]+)").expect("static regex compiles")
});

/// Matches the per-check line `Max skewness = 1.23456`.
static SKEWNESS_RE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"Max skewness\s*=\s*([-+0-9.eE]+)").expect("static regex compiles")
});

/// Matches `Mesh non-orthogonality Max: 65.3185 average: …` (case-insensitive
/// stem to tolerate wording differences between versions).
static NON_ORTHO_RE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"(?i)non-orthogonality\s+Max:\s*([-+0-9.eE]+)").expect("static regex compiles")
});

/// Matches the failure verdict `Failed 2 mesh checks.` (also tolerates the
/// singular `Failed 1 mesh check.`).
static FAILED_CHECKS_RE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"Failed\s+(\d+)\s+mesh\s+checks?").expect("static regex compiles")
});

/// Substring of the success verdict.
const MESH_OK_MARKER: &str = "Mesh OK";

/// How many trailing non-empty log lines are kept verbatim in
/// [`CheckMeshSummary::messages`].
const MESSAGE_TAIL_LINES: usize = 8;

/// Extracts the "Mesh stats" block: from the header stem up to the first
/// end-of-stats marker (or the end of the log for formats that have none).
/// Returns `None` when the log has no stats header at all — the caller must
/// then fail with [`CfdError::NoMeshStats`].
fn mesh_stats_region(log: &str) -> Option<&str> {
    let header = MESH_STATS_RE.find(log)?;
    let rest = &log[header.end()..];
    let end = REGION_END_MARKERS
        .iter()
        .filter_map(|marker| rest.find(marker))
        .min()
        .map_or(rest.len(), |offset| header.end() + offset);
    Some(&log[header.start()..end])
}

/// First capture group of `re` parsed as `f64` (decimal or scientific), or
/// `None` when the line/value is missing or unparseable.
fn first_f64(re: &Regex, text: &str) -> Option<f64> {
    re.captures(text)?.get(1)?.as_str().parse::<f64>().ok()
}

/// First capture group of `re` parsed as `u64`, or `None`.
fn first_u64(re: &Regex, text: &str) -> Option<u64> {
    re.captures(text)?.get(1)?.as_str().parse::<u64>().ok()
}

/// The last [`MESSAGE_TAIL_LINES`] non-empty lines of the log, trimmed, with
/// the trailing `End` exit banner dropped (it is OpenFOAM boilerplate, not a
/// checkMesh message).
fn message_tail(log: &str) -> Vec<String> {
    let mut lines: Vec<String> = log
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .map(str::to_owned)
        .collect();
    let keep_from = lines.len().saturating_sub(MESSAGE_TAIL_LINES);
    lines.drain(..keep_from);
    if lines.last().is_some_and(|line| line == "End") {
        lines.pop();
    }
    lines
}

/// Parse `checkMesh` output into a [`CheckMeshSummary`] (contracts §12.3).
///
/// The verdict line is `Mesh OK.` on success or `Failed N mesh checks.` on
/// failure. A log whose stats block parses but that carries **no** verdict
/// line is treated as failed (with a `warn!`): unrecognized output drifting
/// from a future checkMesh version must fail conservatively, not pass — a
/// false-positive verdict is the worst failure direction for a mesh-quality
/// gate. Real output can never contain both verdicts — a log with "Mesh OK"
/// *and* "Failed N mesh checks" would be contradictory; if one is ever
/// seen, the "Mesh OK" arm wins (pinned by the `contradictory_verdicts_mesh_ok_wins`
/// test).
///
/// Errors with [`CfdError::NoMeshStats`] when the log contains no "Mesh
/// stats" block at all (i.e. it is not recognizable `checkMesh` output).
/// Individual checks missing from the log leave the corresponding metric
/// at `0.0` and do not affect [`CheckMeshSummary::ok`].
pub fn parse_check_mesh(log: &str) -> Result<CheckMeshSummary, CfdError> {
    let region = mesh_stats_region(log).ok_or(CfdError::NoMeshStats)?;
    let failed_checks = first_u64(&FAILED_CHECKS_RE, log).unwrap_or(0) as u32;
    let mesh_ok = log.contains(MESH_OK_MARKER);
    if !mesh_ok && failed_checks == 0 {
        tracing::warn!(
            "checkMesh log has no verdict line ('Mesh OK.' / 'Failed N mesh checks.') — \
             unrecognized checkMesh output is treated as a failed mesh check"
        );
    }
    Ok(CheckMeshSummary {
        cells: first_u64(&CELLS_RE, region).unwrap_or(0),
        faces: first_u64(&FACES_RE, region).unwrap_or(0),
        points: first_u64(&POINTS_RE, region).unwrap_or(0),
        max_non_orthogonality: first_f64(&NON_ORTHO_RE, log).unwrap_or(0.0),
        max_skewness: first_f64(&SKEWNESS_RE, log).unwrap_or(0.0),
        max_aspect_ratio: first_f64(&ASPECT_RATIO_RE, log).unwrap_or(0.0),
        ok: mesh_ok,
        failed_checks,
        messages: message_tail(log),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// "Mesh OK." verdict with all checks present.
    #[test]
    fn parses_clean_verdict_and_all_checks() {
        let log = "\
Time = 0
Mesh stats
    points:           98374
    internal points:  665
    faces:            275672
    internal faces:   249803
    cells:            88267
    faces per cell:   5.95

Overall domain bounding box (0 0 0) (2.27 0.184 0.184)

Checking geometry...
    Max aspect ratio = 3.02 OK.
    Mesh non-orthogonality Max: 65.3185 average: 8.95421
    Max skewness = 1.23456 OK.

Mesh OK.
End
";
        let summary = parse_check_mesh(log).expect("clean log parses");
        assert_eq!(summary.cells, 88267);
        assert_eq!(summary.faces, 275672);
        assert_eq!(summary.points, 98374);
        assert_relative_eq!(summary.max_aspect_ratio, 3.02, epsilon = 1e-12);
        assert_relative_eq!(summary.max_non_orthogonality, 65.3185, epsilon = 1e-12);
        assert_relative_eq!(summary.max_skewness, 1.23456, epsilon = 1e-12);
        assert!(summary.ok);
        assert_eq!(summary.failed_checks, 0);
        assert_eq!(
            summary.messages.last().map(String::as_str),
            Some("Mesh OK.")
        );
        assert!(
            !summary.messages.iter().any(|m| m == "End"),
            "the exit banner is not a message"
        );
    }

    /// The one-line "Mesh stats:" layout of older versions: internal counts
    /// must not shadow the totals.
    #[test]
    fn parses_one_line_stats_layout() {
        let log = "\
Time = 0
Mesh stats: points: 1200 faces: 3400 internal faces: 2600 cells: 900 faces per cell: 5.95
Overall domain bounding box (0 0 0) (1 1 1)
Failed 1 mesh check.
";
        let summary = parse_check_mesh(log).expect("one-line log parses");
        assert_eq!(summary.cells, 900);
        assert_eq!(summary.faces, 3400, "internal faces must not win");
        assert_eq!(summary.points, 1200);
        assert!(!summary.ok);
        assert_eq!(summary.failed_checks, 1);
    }

    /// Scientific-notation check values parse like plain decimals. The log
    /// carries no verdict line, so it is conservatively not ok.
    #[test]
    fn parses_scientific_notation_values() {
        let log = "\
Mesh stats: points: 10 faces: 20 cells: 5
Max aspect ratio = 4.31e+04
Mesh non-orthogonality Max: 8.72e+01
Max skewness = 4.1201
";
        let summary = parse_check_mesh(log).expect("parses");
        assert_relative_eq!(summary.max_aspect_ratio, 43100.0, epsilon = 1e-9);
        assert_relative_eq!(summary.max_non_orthogonality, 87.2, epsilon = 1e-12);
        assert_relative_eq!(summary.max_skewness, 4.1201, epsilon = 1e-12);
        assert!(!summary.ok, "no verdict line means no clean bill");
    }

    /// Missing metric checks leave zeros; a log with no verdict line at all
    /// is conservatively *not* ok (unrecognized output must not pass a
    /// mesh-quality gate silently).
    #[test]
    fn missing_checks_leave_zero_metrics_and_flag_no_verdict() {
        let log = "\
Time = 0
Mesh stats: points: 500 faces: 1200 cells: 300
Overall domain bounding box (0 0 0) (1 1 1)
";
        let summary = parse_check_mesh(log).expect("parses");
        assert_eq!(summary.cells, 300);
        assert_relative_eq!(summary.max_aspect_ratio, 0.0, epsilon = 0.0);
        assert_relative_eq!(summary.max_skewness, 0.0, epsilon = 0.0);
        assert_relative_eq!(summary.max_non_orthogonality, 0.0, epsilon = 0.0);
        assert!(!summary.ok, "no verdict line means no clean bill");
        assert_eq!(summary.failed_checks, 0);
    }

    /// Unparseable metric values are treated as missing, not fatal.
    #[test]
    fn unparseable_values_are_tolerated() {
        let log = "\
Mesh stats: points: 10 faces: 20 cells: 5
Max aspect ratio = ??
Mesh non-orthogonality Max: n/a
Mesh OK.
";
        let summary = parse_check_mesh(log).expect("parses");
        assert_relative_eq!(summary.max_aspect_ratio, 0.0, epsilon = 0.0);
        assert_relative_eq!(summary.max_non_orthogonality, 0.0, epsilon = 0.0);
        assert!(summary.ok);
    }

    /// A stats header with no counts at all still parses (zeros, flagged
    /// not-ok without a verdict), while a log without any stats header is
    /// an error.
    #[test]
    fn stats_header_is_required() {
        let header_only = parse_check_mesh("Mesh stats\n\nChecking geometry...\n").expect("parses");
        assert_eq!(header_only.cells, 0);
        assert_eq!(header_only.faces, 0);
        assert_eq!(header_only.points, 0);
        assert!(!header_only.ok, "no verdict line means no clean bill");

        assert!(matches!(
            parse_check_mesh("Create time\nCreate polyMesh for time = 0\nEnd\n"),
            Err(CfdError::NoMeshStats)
        ));
        assert!(matches!(parse_check_mesh(""), Err(CfdError::NoMeshStats)));
    }

    /// A log containing BOTH "Mesh OK" and "Failed N mesh checks" is
    /// contradictory and cannot occur in real checkMesh output; the test
    /// only pins the chosen semantics: the "Mesh OK" arm wins.
    #[test]
    fn contradictory_verdicts_mesh_ok_wins() {
        let log = "\
Mesh stats: points: 10 faces: 20 cells: 5
Failed 2 mesh checks.
Mesh OK.
";
        let summary = parse_check_mesh(log).expect("parses");
        assert!(summary.ok, "the 'Mesh OK' arm wins for contradictory logs");
        assert_eq!(summary.failed_checks, 2);
    }

    /// The message tail keeps at most the last few verbatim lines.
    #[test]
    fn messages_are_the_trimmed_log_tail() {
        let log = "\
Mesh stats: points: 10 faces: 20 cells: 5
    Mesh geometry OK.
    Coupled point location match (average 0) OK.
Mesh OK.
End
";
        let summary = parse_check_mesh(log).expect("parses");
        assert_eq!(
            summary.messages,
            vec![
                "Mesh stats: points: 10 faces: 20 cells: 5",
                "Mesh geometry OK.",
                "Coupled point location match (average 0) OK.",
                "Mesh OK.",
            ]
        );
    }
}
