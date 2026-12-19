//! CLI command schema (clap) — task M1-30.
//!
//! Subcommand list per the spec: `run`, `mesh`, `check`, `report`,
//! `materials`, `gui`. The global `-v/--verbose` and `-q/--quiet` flags apply
//! to every subcommand and control the [`crate::printer::ConsolePrinter`].

use std::path::PathBuf;

use clap::{Parser, Subcommand};

/// fema — 3D finite element analysis (FEM) from the command line.
#[derive(Debug, Parser)]
#[command(name = "fema", version, about)]
pub struct Cli {
    /// Show every tool log line and detailed progress on stderr.
    #[arg(short, long, global = true)]
    pub verbose: bool,

    /// Suppress everything except errors.
    #[arg(short, long, global = true)]
    pub quiet: bool,

    /// Config directory to use instead of the default (the XDG config dir).
    /// The user material file is read from `<DIR>/fema/materials.toml`.
    #[arg(long, global = true, value_name = "DIR")]
    pub config: Option<PathBuf>,

    /// What to do.
    #[command(subcommand)]
    pub command: Command,
}

/// The available subcommands (spec CLI overview).
#[derive(Debug, Subcommand)]
pub enum Command {
    /// Mesh, solve and post-process a case.
    Run {
        /// Case file (`*.toml`).
        case: PathBuf,

        /// Override the solver thread count (at least 1; default: `[solver] threads`
        /// or all cores).
        #[arg(long, value_name = "N", value_parser = parse_threads)]
        threads: Option<usize>,

        /// Write results to DIR instead of `<case-name>.results/`.
        #[arg(long, value_name = "DIR")]
        results_dir: Option<PathBuf>,

        /// Skip report generation (overrides `[output] report`).
        #[arg(long)]
        no_report: bool,
    },
    /// Mesh only and print the mesh quality report.
    Mesh {
        /// Case file (`*.toml`).
        case: PathBuf,
    },
    /// Validate a case file and its dependencies (geometry, tools).
    Check {
        /// Case file (`*.toml`).
        case: PathBuf,
    },
    /// (Re)generate the report for a results directory.
    Report {
        /// Results directory (`<case-name>.results`).
        results_dir: PathBuf,
    },
    /// Inspect the material library.
    Materials {
        /// What to inspect.
        #[command(subcommand)]
        command: MaterialsCommand,
    },
    /// Launch the graphical user interface.
    Gui {
        /// Optional case file to open at startup. A case that fails to load
        /// opens as an empty document with the error in the GUI log panel.
        case: Option<PathBuf>,

        /// Start with a fresh, empty document. Cannot be combined with a
        /// case file argument.
        #[arg(long, conflicts_with = "case")]
        new: bool,
    },
}

/// The `fema materials` subcommands (task M2-11).
#[derive(Debug, Subcommand)]
pub enum MaterialsCommand {
    /// Print a table of every material: name, source, E, ν, ρ, yield.
    List,
    /// Print every property of one material and the source file it came from.
    Show {
        /// Material name, matched case-insensitively.
        name: String,
    },
}

/// Parses `--threads N`: a positive integer (the pipeline treats 0 as "all
/// cores", but the CLI asks for an explicit positive count).
fn parse_threads(raw: &str) -> Result<usize, String> {
    let threads: usize = raw
        .parse()
        .map_err(|_| format!("'{raw}' is not a positive integer"))?;
    if threads == 0 {
        return Err("threads must be at least 1".to_owned());
    }
    Ok(threads)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn run_options_parse_into_the_command() {
        let cli = Cli::try_parse_from([
            "fema",
            "run",
            "case.toml",
            "--threads",
            "4",
            "--results-dir",
            "out",
            "--no-report",
        ])
        .expect("valid run options");
        let Command::Run {
            case,
            threads,
            results_dir,
            no_report,
        } = cli.command
        else {
            panic!("expected the run subcommand");
        };
        assert_eq!(case, PathBuf::from("case.toml"));
        assert_eq!(threads, Some(4));
        assert_eq!(results_dir, Some(PathBuf::from("out")));
        assert!(no_report);
    }

    #[test]
    fn run_defaults_have_no_overrides() {
        let cli = Cli::try_parse_from(["fema", "run", "case.toml"]).expect("default run");
        let Command::Run {
            threads,
            results_dir,
            no_report,
            ..
        } = cli.command
        else {
            panic!("expected the run subcommand");
        };
        assert_eq!(threads, None);
        assert_eq!(results_dir, None);
        assert!(!no_report);
    }

    #[test]
    fn zero_threads_are_rejected() {
        let result = Cli::try_parse_from(["fema", "run", "case.toml", "--threads", "0"]);
        assert!(result.is_err(), "--threads 0 must be a usage error");
    }
}
