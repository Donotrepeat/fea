//! `fema` binary entry point — task M1-30.
//!
//! Wires the clap CLI (`cli`), the terminal progress printer (`printer`) and
//! the commands (`commands`): tracing to stderr, Ctrl-C → [`CancelToken`]
//! cancellation (further presses only remind — the cancellation path is
//! bounded and kills the tool's process group), and the exit-code
//! mapping of contracts §15 (0 ok · 1 runtime failure · 2 usage/validation ·
//! 3 missing external tool · 130 cancelled).

mod cli;
mod commands;
mod printer;

use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use clap::Parser;
use fema_core::progress::{CancelToken, Cancelled, RunContext};
use tracing_subscriber::EnvFilter;

use crate::cli::{Cli, Command};

fn main() -> ExitCode {
    if std::env::var_os(fema_pipeline::worker::WORKER_ENV).is_some() {
        std::process::exit(fema_pipeline::worker::run_from_env());
    }
    let args = Cli::parse();

    // Tracing goes to stderr. The env-filter default is `warn`: user-visible
    // progress is printed by the ConsolePrinter, so a louder default would
    // only duplicate the stage marks (README: filter via FEMA_LOG).
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_env("FEMA_LOG").unwrap_or_else(|_| EnvFilter::new("warn")),
        )
        .with_writer(std::io::stderr)
        .init();

    // Ctrl-C: the first press cancels the run cooperatively. Further
    // presses only remind: the cancellation path is bounded
    // (`run_streaming` SIGTERMs the tool's whole process group and
    // SIGKILLs it after a 2 s grace), so a hard exit here would orphan a
    // multi-minute solver rather than end it.
    let cancel = CancelToken::new();
    let pressed = Arc::new(AtomicBool::new(false));
    {
        let cancel = cancel.clone();
        let pressed = Arc::clone(&pressed);
        let _ = ctrlc::set_handler(move || {
            if ctrl_c_pressed(&pressed) {
                eprintln!(
                    "fema: already cancelling — the external tool's process \
                     group is being terminated (SIGKILL within 2 s if it \
                     does not exit)"
                );
                return;
            }
            eprintln!("fema: cancelling…");
            cancel.cancel();
        });
    }

    let progress: Arc<dyn fema_core::progress::ProgressSink> =
        Arc::new(printer::ConsolePrinter::new(args.verbose, args.quiet));
    let ctx = RunContext {
        progress,
        cancel: cancel.clone(),
        // Tool detection honors the global `--config DIR` flag: the tool
        // path overrides are read from `<DIR>/fema/config.toml` instead of
        // `~/.config/fema/config.toml` (contracts §7).
        tools: commands::check::tool_paths(args.config.as_deref()),
    };

    let code = match &args.command {
        Command::Check { case } => commands::check::run(case, args.config.as_deref()),
        Command::Run {
            case,
            threads,
            results_dir,
            no_report,
        } => commands::run::run(commands::run::RunArgs {
            case,
            threads: *threads,
            results_dir: results_dir.as_deref(),
            no_report: *no_report,
            config: args.config.as_deref(),
            ctx: &ctx,
        }),
        Command::Mesh { case } => commands::mesh::run(commands::mesh::MeshArgs {
            case,
            config: args.config.as_deref(),
            ctx: &ctx,
        }),
        Command::Report { results_dir } => commands::report::run(commands::report::ReportArgs {
            results_dir,
            config: args.config.as_deref(),
            ctx: &ctx,
        }),
        Command::Materials { command } => commands::materials::run(command, args.config.as_deref()),
        Command::Gui { case, new } => commands::gui::run(case.as_deref(), *new),
    };

    let code = match code {
        Ok(code) => code,
        Err(err) => {
            // Print the whole error chain (what/where plus hints).
            eprintln!("{} {err:#}", console::style("error:").red().bold());
            exit_code(&err)
        }
    };

    // A fired cancellation always wins: the run was aborted, not failed.
    if cancel.is_cancelled() {
        return ExitCode::from(EXIT_CANCELLED as u8);
    }
    ExitCode::from(u8::try_from(code).unwrap_or(EXIT_FAILURE as u8))
}

/// Exit code: runtime/solver failure (contracts §15).
const EXIT_FAILURE: i32 = 1;
/// Exit code: cancelled by Ctrl-C (contracts §15).
const EXIT_CANCELLED: i32 = 130;

/// One Ctrl-C press handler decision: `true` on any press after the first
/// (prints the reminder that teardown is already in progress), `false` on
/// the first.
///
/// Pure so the repeat-press logic is unit-testable without real signals.
fn ctrl_c_pressed(pressed: &AtomicBool) -> bool {
    pressed.swap(true, Ordering::SeqCst)
}

/// Maps an error to the CLI exit code (contracts §15): cancelled → 130,
/// missing external tool → 3, usage/validation → 2, everything else → 1.
///
/// The whole error chain is inspected so a `PipelineError` (and the
/// `ToolError`/`CaseError`/`Cancelled` it wraps) still maps correctly even
/// when a command adds context around it. A `PipelineError::Stage` keeps
/// walking the chain for its underlying cause.
fn exit_code(err: &anyhow::Error) -> i32 {
    use fema_core::case::CaseError;
    use fema_core::material::MaterialError;
    use fema_core::tools::ToolError;
    use fema_pipeline::PipelineError;

    for cause in err.chain() {
        if cause.downcast_ref::<Cancelled>().is_some() {
            return EXIT_CANCELLED;
        }
        if let Some(pipeline) = cause.downcast_ref::<PipelineError>() {
            match pipeline {
                PipelineError::Case(_) | PipelineError::Validation(_) => return 2,
                PipelineError::Tool(_) => return 3,
                PipelineError::Cancelled(_) => return EXIT_CANCELLED,
                PipelineError::Stage { .. } => {}
            }
        }
        if cause.downcast_ref::<ToolError>().is_some() {
            return 3;
        }
        // Material problems come from the user's config/materials files, so
        // they are usage errors, not runtime failures.
        if cause.downcast_ref::<CaseError>().is_some()
            || cause.downcast_ref::<MaterialError>().is_some()
        {
            return 2;
        }
    }
    EXIT_FAILURE
}

#[cfg(test)]
mod tests {
    use super::*;
    use fema_core::case::CaseError;
    use fema_core::tools::ToolError;

    #[test]
    fn first_ctrl_c_cancels_second_exits() {
        let pressed = AtomicBool::new(false);
        assert!(!ctrl_c_pressed(&pressed), "the first press must not exit");
        assert!(ctrl_c_pressed(&pressed), "the second press must exit");
    }

    #[test]
    fn exit_codes_follow_contracts_15() {
        // Case/validation error → 2.
        let err = anyhow::Error::from(CaseError::Serialize("boom".to_owned()));
        assert_eq!(exit_code(&err), 2);

        // Wrapped parse error (chain, not top level) → 2.
        let err = anyhow::Error::from(CaseError::Serialize("boom".to_owned()))
            .context("failed to load case file");
        assert_eq!(exit_code(&err), 2);

        // Missing tool → 3.
        let err = anyhow::Error::from(ToolError::NotFound {
            tool: "Gmsh",
            key: "gmsh",
            env: "FEMA_GMSH",
        });
        assert_eq!(exit_code(&err), 3);

        // Cancelled → 130.
        let err: anyhow::Error = Cancelled.into();
        assert_eq!(exit_code(&err), 130);
        let err = anyhow::Error::from(Cancelled).context("mesh stage failed");
        assert_eq!(exit_code(&err), 130);

        // PipelineError variants map per contracts §15.
        let err = anyhow::Error::from(fema_pipeline::PipelineError::Case(CaseError::Serialize(
            "boom".to_owned(),
        )));
        assert_eq!(exit_code(&err), 2);
        let err = anyhow::Error::from(fema_pipeline::PipelineError::Validation(
            fema_core::case::ValidationReport::default(),
        ));
        assert_eq!(exit_code(&err), 2);
        let err = anyhow::Error::from(fema_pipeline::PipelineError::Tool(ToolError::NotFound {
            tool: "Gmsh",
            key: "gmsh",
            env: "FEMA_GMSH",
        }));
        assert_eq!(exit_code(&err), 3);
        let err = anyhow::Error::from(fema_pipeline::PipelineError::Cancelled(Cancelled));
        assert_eq!(exit_code(&err), 130);
        // A failing stage keeps walking its source chain (ToolError → 3).
        let err = anyhow::Error::from(fema_pipeline::PipelineError::Stage {
            stage: fema_core::progress::Stage::Mesh,
            source: anyhow::Error::from(ToolError::NotFound {
                tool: "Gmsh",
                key: "gmsh",
                env: "FEMA_GMSH",
            }),
        });
        assert_eq!(exit_code(&err), 3);

        // Anything else → 1.
        let err = anyhow::anyhow!("solver blew up");
        assert_eq!(exit_code(&err), 1);
    }

    #[test]
    fn exit_codes_fit_into_u8() {
        for code in [0, EXIT_FAILURE, 2, 3, EXIT_CANCELLED] {
            assert!(u8::try_from(code).is_ok(), "exit code {code} must fit u8");
        }
    }
}
