//! Run options — contracts §15 (task M1-28).

use std::path::PathBuf;

use fema_core::case::ReportFormat;
use serde::{Deserialize, Serialize};

/// Where [`run`](crate::run) / [`run_loaded`](crate::run_loaded) should stop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopAfter {
    /// Load case + mesh stages; returns the mesh quality report.
    Mesh,
    /// Load case + mesh + analysis solve, without post-processing.
    Solve,
    /// The full pipeline including reports.
    #[default]
    All,
}

/// Options for a pipeline run (contracts §15).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunOptions {
    /// The stage to stop after ([`StopAfter::All`] by default).
    pub stop_after: StopAfter,
    /// Override of the default results directory
    /// `<case-dir>/<case-name>.results/`.
    pub results_dir: Option<PathBuf>,
    /// Override of `[solver] threads` for the FEM rayon pool
    /// (`None`/`0` = all cores).
    pub threads: Option<usize>,
    /// Override of `[output] report` (consumed by the report stage, M2-17).
    pub report: Option<Vec<ReportFormat>>,
    /// Config root for user materials (the CLI's global `--config DIR`):
    /// `Some(dir)` loads the built-ins overlaid with
    /// `<dir>/fema/materials.toml`; `None` uses the default XDG config
    /// location (`MaterialLibrary::load_default()`).
    pub config_dir: Option<PathBuf>,
}

impl Default for RunOptions {
    /// [`StopAfter::All`], every other field `None`.
    fn default() -> Self {
        Self {
            stop_after: StopAfter::All,
            results_dir: None,
            threads: None,
            report: None,
            config_dir: None,
        }
    }
}
