//! Integration tests for `fema gui` (task M4-26, assert_cmd).
//!
//! Only the display-free paths are tested here: `--help` and the
//! `--new` / case-argument conflict. Launching the real window needs a
//! display (verified manually per the task acceptance criteria), and a
//! display-less run fails at eframe init with exit 1 — before any case
//! parsing would matter, because the case is pre-opened *inside* the GUI
//! event loop. The failure-fallback itself (broken case → empty document +
//! log line) is unit-tested headlessly in fema-gui (`app.rs`).

use assert_cmd::Command;
use predicates::prelude::*;

/// The binary under test.
fn fema() -> Command {
    Command::cargo_bin("fema").expect("fema binary must be buildable")
}

/// `fema gui --help` must work without a display.
#[test]
fn gui_help_works_without_a_display() {
    fema().args(["gui", "--help"]).assert().success().stdout(
        predicates::str::contains("Launch the graphical user interface")
            .and(predicates::str::contains("--new"))
            .and(predicates::str::contains("empty document")),
    );
}

/// `--new` conflicts with a case argument (usage error, contracts §15 exit 2).
#[test]
fn new_conflicts_with_a_case_argument() {
    fema()
        .args(["gui", "--new", "case.toml"])
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("cannot be used with"));
}
