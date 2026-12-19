//! `fema gui` — launch the graphical user interface (task M4-26).
//!
//! The CLI links `fema-gui` behind the default cargo feature `gui` (README
//! layout decision), so headless builds with `--no-default-features` keep
//! the subcommand (help text unchanged) but refuse to start the window.
//! The CLI dependency on the GUI is kept light: only the
//! [`fema_gui::run_with`] entry function is called.

use std::path::Path;

use anyhow::Result;

/// Launches the GUI with an optional case file (`fema gui [case.toml]`).
///
/// `new` (`fema gui --new`) starts an empty document explicitly; it cannot
/// be combined with a case argument (clap rejects the combination, and this
/// implementation makes `--new` win defensively).
///
/// The case (if any) is opened *inside* the GUI at startup: load errors
/// become a log line in the GUI, not a CLI crash (contracts: "load errors →
/// dialog, not crash"). This function only fails when the native window
/// cannot be created — e.g. no display on a headless server — in which case
/// the error chain is printed with a hint pointing at `fema run` (exit 1).
///
/// # Errors
/// Propagated from [`fema_gui::run_with`], with a headless-work hint
/// appended to the chain.
#[cfg(feature = "gui")]
pub(crate) fn run(case: Option<&Path>, new: bool) -> Result<i32> {
    let case = if new { None } else { case };
    fema_gui::run_with(case).map_err(|err| {
        err.context("GUI requires a display; use `fema run <case.toml>` for headless work")
    })?;
    Ok(0)
}

/// Feature-off build (`--no-default-features`): the subcommand stays in the
/// CLI enum so scripts do not break, but prints a clear message and exits 1.
#[cfg(not(feature = "gui"))]
pub(crate) fn run(_case: Option<&Path>, _new: bool) -> Result<i32> {
    eprintln!(
        "{} gui: built without the gui feature (build with default features)",
        console::style("error:").red().bold()
    );
    Ok(1)
}
