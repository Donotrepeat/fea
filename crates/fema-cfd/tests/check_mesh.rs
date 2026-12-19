//! Integration tests for the `checkMesh` log parser (task M5-06), run over
//! the committed fixture logs in `tests/fixtures/`.

use approx::assert_relative_eq;
use fema_cfd::{CfdError, parse_check_mesh};

/// Read a fixture log from `tests/fixtures/`.
fn fixture(name: &str) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name);
    std::fs::read_to_string(path).expect("fixture readable")
}

/// Clean run (hand-sanitized real v2312 output): all counts and check values
/// must match the fixture exactly; decimal and plain values parse.
#[test]
fn parses_clean_v2312_log() {
    let summary =
        parse_check_mesh(&fixture("checkmesh-clean-v2312.txt")).expect("clean log parses");
    assert_eq!(summary.cells, 88267);
    assert_eq!(summary.faces, 275672);
    assert_eq!(summary.points, 98374);
    // Values are decimal literals straight from the fixture, so equality is
    // exact by construction; epsilon only documents the intent.
    assert_relative_eq!(summary.max_aspect_ratio, 3.02, epsilon = 1e-12);
    assert_relative_eq!(summary.max_non_orthogonality, 65.3185, epsilon = 1e-12);
    assert_relative_eq!(summary.max_skewness, 1.23456, epsilon = 1e-12);
    assert!(summary.ok, "clean run ends with 'Mesh OK.'");
    assert_eq!(summary.failed_checks, 0);
    // The verdict is the last captured message; the 'End' banner is dropped.
    assert_eq!(
        summary.messages.last().map(String::as_str),
        Some("Mesh OK.")
    );
    assert!(
        summary
            .messages
            .contains(&"Max skewness = 1.23456 OK.".to_owned())
    );
}

/// Failed-check run (synthesized per the v2312 format): scientific-notation
/// values (4.31e+04) and the `--< WARNING` suffixes must parse.
#[test]
fn parses_failed_check_log() {
    let summary =
        parse_check_mesh(&fixture("checkmesh-failed-v2312.txt")).expect("failed log parses");
    assert_eq!(summary.cells, 940);
    assert_eq!(summary.faces, 3480);
    assert_eq!(summary.points, 1250);
    // 4.31e+04 = 43100; relative tolerance because of the scientific form.
    assert_relative_eq!(summary.max_aspect_ratio, 43100.0, max_relative = 1e-12);
    assert_relative_eq!(summary.max_non_orthogonality, 87.2, epsilon = 1e-12);
    assert_relative_eq!(summary.max_skewness, 4.1201, epsilon = 1e-12);
    assert!(!summary.ok, "failed run ends with 'Failed N mesh checks.'");
    assert_eq!(summary.failed_checks, 2);
    assert_eq!(
        summary.messages.last().map(String::as_str),
        Some("Failed 2 mesh checks."),
    );
    assert!(
        summary
            .messages
            .iter()
            .any(|m| m.starts_with("Max skewness = 4.1201 <-- WARNING")),
        "warning lines are kept in messages: {:?}",
        summary.messages
    );
}

/// Logs without any "Mesh stats" block are rejected.
#[test]
fn garbage_input_is_an_error() {
    for garbage in [
        "",
        "total nonsense",
        "Create time\nCreate mesh for time = 0\nEnd\n",
    ] {
        assert!(
            matches!(parse_check_mesh(garbage), Err(CfdError::NoMeshStats)),
            "expected NoMeshStats for {garbage:?}"
        );
    }
    let err = parse_check_mesh("nonsense").expect_err("garbage must fail");
    assert!(
        err.to_string().contains("no 'Mesh stats' block"),
        "error says what is wrong: {err}"
    );
}

/// Older-format log (one-line "Mesh stats:", no check lines): counts parse
/// and metrics are absent (0.0 per the contracts type). With no verdict
/// line at all the run is conservatively *not* ok — unrecognized output
/// must not silently pass a mesh-quality gate.
#[test]
fn older_format_without_checks_is_flagged_not_ok() {
    let log = "\
Build  : 8e238d7c1c on Linux
Exec   : checkMesh

Create time

Create polyMesh for time = 0

Time = 0
Mesh stats: points: 1200 faces: 3400 internal faces: 2600 cells: 900 faces per cell: 5.95
Overall domain bounding box (0 0 0) (1 1 1)
Mesh has 3 geometrical (non-empty/wedge) directions (1 1 1)
";
    let summary = parse_check_mesh(log).expect("older log parses");
    assert_eq!(summary.cells, 900);
    assert_eq!(summary.faces, 3400, "internal faces must not win");
    assert_eq!(summary.points, 1200);
    assert_relative_eq!(summary.max_aspect_ratio, 0.0, epsilon = 0.0);
    assert_relative_eq!(summary.max_skewness, 0.0, epsilon = 0.0);
    assert_relative_eq!(summary.max_non_orthogonality, 0.0, epsilon = 0.0);
    assert!(!summary.ok, "no verdict line means no clean bill");
    assert_eq!(summary.failed_checks, 0);
}
