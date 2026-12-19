//! Analysis pipeline orchestration (contracts §15).

pub mod cfd;

pub mod check;

pub mod error;

pub mod logging;

pub mod mesh_stage;

pub mod options;

pub mod report_stage;

pub mod stages;

pub mod structural;

pub mod thermal;

pub use error::PipelineError;

pub use options::{RunOptions, StopAfter};

pub use report_stage::{
    ReportRegeneration, regenerate_report, regenerate_report_from_results,
    regenerate_report_with_config, report_formats,
};

pub use stages::{RunOutcome, run, run_loaded};
