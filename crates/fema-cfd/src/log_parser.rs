//! Solver log parser — task M5-11.
//!
//! Parses OpenFOAM solver output (`simpleFoam`, `pimpleFoam`, …) into the
//! residual/iteration history of `CfdRunInfo` (contracts §13).
//!
//! Recognized structure:
//! - `Time = 123` lines start a new solver iteration (one per SIMPLE
//!   iteration / PIMPLE time step).
//! - Per field-component equation lines like
//!   `smoothSolver:  Solving for Ux, Initial residual = 1.234e-05, Final
//!   residual = 5.6e-07, No Iterations 3`.
//! - `--> FOAM FATAL …` blocks are captured as [`SolverLog::fatal`]. Only the
//!   FIRST fatal block is retained: it is the root cause, and a later block
//!   (if the solver manages to report one) must not overwrite it.
//!
//! The parser is infallible: garbage lines are ignored without error, so a
//! bad log yields an empty history (and possibly a `fatal` message).

use std::sync::LazyLock;

use regex::Regex;

/// Regex matching a time/iteration header: `Time = 123`.
static TIME_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^\s*Time\s*=\s*(\S+)").expect("static regex compiles"));

/// Regex matching the head of a solver equation line, e.g.
/// `smoothSolver:  Solving for Ux, Initial residual = 1.234e-05, …`.
/// Captures the field component (`Ux`, `p`, `k`, `omega`, …) and the initial
/// residual value.
static SOLVE_RE: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(r"Solving for\s+(\w+),\s+Initial residual\s*=\s*([^\s,]+)")
        .expect("static regex compiles")
});

/// Substring that starts an OpenFOAM fatal error block
/// (`--> FOAM FATAL IO ERROR` / `--> FOAM FATAL ERROR`).
const FATAL_MARKER: &str = "FOAM FATAL";

/// Live residual callback: `(iteration, [(field component, initial residual)])`.
/// Called with the possibly partial record of the current iteration as new
/// field residuals arrive.
pub type ResidualCallback<'a> = dyn FnMut(u64, &[(String, f64)]) + 'a;

/// Shared parsing state for batch and streaming use.
#[derive(Debug, Default)]
struct Inner {
    iterations: u64,
    history: Vec<(u64, Vec<(String, f64)>)>,
    current: Vec<(String, f64)>,
    fatal: Option<String>,
    /// Set once a *second* fatal block was seen: the first block is kept and
    /// nothing more is collected, so a later failure cannot overwrite the
    /// original one.
    fatal_closed: bool,
}

impl Inner {
    fn feed(&mut self, line: &str, on_residual: &mut ResidualCallback<'_>) {
        if line.contains(FATAL_MARKER) {
            if self.fatal.is_none() {
                // From the marker on, the solver is dead: collect the log tail.
                self.fatal = Some(line.trim_end().to_owned());
            } else {
                // A later fatal block never replaces the first one.
                self.fatal_closed = true;
            }
            return;
        }
        if self.fatal_closed {
            return;
        }
        if let Some(fatal) = self.fatal.as_mut() {
            fatal.push('\n');
            fatal.push_str(line.trim_end());
            return;
        }
        if TIME_RE.is_match(line) {
            // A new time/iteration header closes the previous record.
            self.finish_current();
            self.iterations += 1;
            return;
        }
        let Some(cap) = SOLVE_RE.captures(line) else {
            return; // garbage / unrelated line — ignored
        };
        let field = &cap[1];
        // PIMPLE solves each field once per outer corrector; keep only the
        // first initial residual of each field per time step.
        if self.current.iter().any(|(f, _)| f == field) {
            return;
        }
        if let Ok(value) = cap[2].parse::<f64>() {
            self.current.push((field.to_owned(), value));
            on_residual(self.iterations, &self.current);
        }
    }

    /// Close the current iteration record (if it has any residuals).
    fn finish_current(&mut self) {
        if !self.current.is_empty() {
            self.history
                .push((self.iterations, std::mem::take(&mut self.current)));
        }
    }
}

/// Parsed OpenFOAM solver log (contracts §13 residual/iteration history).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SolverLog {
    /// Number of solver iterations seen (one per `Time = N` line; for steady
    /// runs this equals the final time value: simpleFoam time == iteration).
    pub iterations: u64,
    /// One entry per iteration in which equations were solved:
    /// `(iteration, [(field component, initial residual)])` — e.g.
    /// `(1, [("Ux", 0.5), ("Uy", 0.4), ("p", 0.99)])`. Iteration numbers are
    /// 1-based and equal the `Time =` value for steady runs. PIMPLE outer
    /// correctors solve fields repeatedly per step; only the first initial
    /// residual of each field per step is recorded.
    pub residual_history: Vec<(u64, Vec<(String, f64)>)>,
    /// Text of the first `FOAM FATAL` error block, if the solver reported a
    /// fatal error.
    ///
    /// The text starts with the first fatal block and continues with the log
    /// lines that follow it (the log tail) up to — but excluding — any later
    /// `FOAM FATAL` block: the first block is the root cause and is never
    /// overwritten by a later one.
    pub fatal: Option<String>,
}

/// Stateful incremental parser for live runs: the runner (M5-15) feeds solver
/// output lines as they arrive from `run_streaming` and passes each new
/// residual to `RunContext` as a `ProgressEvent::Residuals`.
#[derive(Debug, Default)]
pub struct StreamingLogParser {
    inner: Inner,
}

impl StreamingLogParser {
    /// New empty parser.
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one output line. Whenever the line adds a new field residual to
    /// the current iteration, `on_residual` is called with the (possibly
    /// partial) record for that iteration, so the GUI/CLI can show live
    /// residuals (contracts §13 step 3).
    pub fn feed(&mut self, line: &str, on_residual: &mut ResidualCallback<'_>) {
        self.inner.feed(line, on_residual);
    }

    /// Finish parsing and return the collected log.
    pub fn finish(self) -> SolverLog {
        let mut inner = self.inner;
        inner.finish_current();
        SolverLog {
            iterations: inner.iterations,
            residual_history: inner.history,
            fatal: inner
                .fatal
                .map(|f| f.trim().to_owned())
                .filter(|f| !f.is_empty()),
        }
    }
}

/// Parse a complete solver log. Infallible: garbage lines are ignored without
/// error, so a bad log yields an empty history (and possibly `fatal`).
pub fn parse_solver_log(text: &str) -> SolverLog {
    parse_solver_log_streaming(text.lines(), &mut |_, _| {})
}

/// Parse an iterator of log lines, calling `on_residual` every time a new
/// field residual is appended to an iteration (used live by the runner,
/// contracts §13 step 3).
pub fn parse_solver_log_streaming<'a>(
    lines: impl IntoIterator<Item = &'a str>,
    on_residual: &mut ResidualCallback<'_>,
) -> SolverLog {
    let mut parser = StreamingLogParser::new();
    for line in lines {
        parser.feed(line, on_residual);
    }
    parser.finish()
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// Exact parse comparisons: both sides are the same decimal literal fed
    /// through `f64::from_str`, so equality is exact by construction.
    macro_rules! assert_res {
        ($a:expr, $b:expr) => {
            assert_relative_eq!($a, $b, max_relative = 0.0)
        };
    }

    fn fixture(name: &str) -> String {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures")
            .join(name);
        std::fs::read_to_string(path).expect("fixture readable")
    }

    #[test]
    fn parses_simplefoam_steady_history() {
        let log = parse_solver_log(&fixture("solver-log-simplefoam.txt"));
        // Steady simpleFoam: one Time = N per SIMPLE iteration, time == iteration.
        assert_eq!(log.iterations, 3);
        assert_eq!(log.residual_history.len(), 3);
        assert_eq!(log.residual_history[0].0, 1);
        assert_eq!(log.residual_history[1].0, 2);
        assert_eq!(log.residual_history[2].0, 3);

        let first = &log.residual_history[0].1;
        assert_eq!(first.len(), 6, "step 1 solves Ux,Uy,Uz,p,k,epsilon");
        assert_eq!(first[0].0, "Ux");
        assert_res!(first[0].1, 0.523);
        assert_eq!(first[3].0, "p");
        assert_res!(first[3].1, 0.991);

        // Turbulence equations appear in every step of this run.
        let last = &log.residual_history[2].1;
        assert_eq!(last.len(), 6);
        assert_eq!(last[3].0, "p");
        assert_res!(last[3].1, 9.87e-3);
        assert_eq!(last[4].0, "k");
        assert_res!(last[4].1, 4.21e-3);
        assert_eq!(last[5].0, "epsilon");
        assert_res!(last[5].1, 3.90e-3);
        assert!(log.fatal.is_none());
    }

    #[test]
    fn parses_pimplefoam_first_initial_residual_per_field() {
        let log = parse_solver_log(&fixture("solver-log-pimplefoam.txt"));
        // Two Time = entries (transient times 0 and 0.002), each with two
        // PIMPLE outer correctors.
        assert_eq!(log.iterations, 2);
        assert_eq!(log.residual_history.len(), 2);
        assert_eq!(log.residual_history[0].0, 1);

        let step1 = &log.residual_history[0].1;
        assert_eq!(
            step1.iter().map(|(f, _)| f.as_str()).collect::<Vec<_>>(),
            ["Ux", "Uy", "Uz", "p", "k", "omega"]
        );
        // First outer-corrector initial residuals, not the second ones.
        assert_res!(step1[0].1, 0.0042);
        assert_res!(step1[3].1, 0.0875);
        assert_res!(step1[5].1, 0.0017);

        let step2 = &log.residual_history[1].1;
        assert_res!(step2[0].1, 0.0008);
        assert_res!(step2[3].1, 0.0043);
        assert!(log.fatal.is_none());
    }

    #[test]
    fn extracts_fatal_block_with_log_tail() {
        let log = parse_solver_log(&fixture("solver-log-fatal.txt"));
        assert_eq!(log.iterations, 1);
        assert_eq!(log.residual_history.len(), 1);
        let fatal = log.fatal.expect("fatal block captured");
        assert!(fatal.starts_with("--> FOAM FATAL IO ERROR"), "{fatal}");
        assert!(fatal.contains("Cannot find \"solver\" entry"));
        assert!(fatal.contains("FOAM exiting"), "tail of the log is kept");
    }

    /// A later `FOAM FATAL` block must not overwrite the original failure.
    #[test]
    fn first_fatal_block_is_retained_when_a_second_one_appears() {
        let text = "\
Time = 1

smoothSolver:  Solving for Ux, Initial residual = 0.5, Final residual = 1.00e-02, No Iterations 5

--> FOAM FATAL IO ERROR (file: /tmp/case/system/fvSolution)
Cannot find \"solver\" entry in \"solvers\" sub-dictionary

FOAM exiting

--> FOAM FATAL ERROR:
second, later failure
";
        let log = parse_solver_log(text);
        let fatal = log.fatal.expect("fatal block captured");
        assert!(
            fatal.starts_with("--> FOAM FATAL IO ERROR"),
            "the first block must be kept: {fatal}"
        );
        assert!(
            fatal.contains("Cannot find \"solver\" entry"),
            "the first block's message must be kept: {fatal}"
        );
        assert!(
            fatal.contains("FOAM exiting"),
            "the first block's tail must be kept: {fatal}"
        );
        assert!(
            !fatal.contains("second, later failure"),
            "a later fatal block must not replace the first one: {fatal}"
        );
    }

    #[test]
    fn garbage_lines_are_ignored() {
        let log = parse_solver_log("random noise\nBuild : 123\nCourant Number mean: 0.5\n");
        assert_eq!(log, SolverLog::default());
    }

    #[test]
    fn late_turbulence_fields_extend_the_record() {
        // k only starts being solved at the second step; each entry records
        // what was solved in that step.
        let text = "\
Time = 1
smoothSolver:  Solving for Ux, Initial residual = 0.1, Final residual = 0.01, No Iterations 3
GAMG:  Solving for p, Initial residual = 0.2, Final residual = 0.02, No Iterations 2

Time = 2
smoothSolver:  Solving for Ux, Initial residual = 0.05, Final residual = 0.005, No Iterations 3
GAMG:  Solving for p, Initial residual = 0.02, Final residual = 0.002, No Iterations 2
smoothSolver:  Solving for k, Initial residual = 0.3, Final residual = 0.03, No Iterations 1
";
        let log = parse_solver_log(text);
        assert_eq!(log.residual_history[0].1.len(), 2);
        assert_eq!(
            log.residual_history[1]
                .1
                .iter()
                .map(|(f, _)| f.as_str())
                .collect::<Vec<_>>(),
            ["Ux", "p", "k"]
        );
        assert_res!(log.residual_history[1].1[2].1, 0.3);
    }

    #[test]
    fn non_numeric_residual_values_are_kept_or_skipped_safely() {
        // `nan` parses as f64::NAN; a garbage value is ignored without error.
        let text = "\
Time = 1
smoothSolver:  Solving for p, Initial residual = nan, Final residual = nan, No Iterations 1
";
        let log = parse_solver_log(text);
        assert_eq!(log.residual_history.len(), 1);
        assert_eq!(log.residual_history[0].1.len(), 1);
        assert!(log.residual_history[0].1[0].1.is_nan());

        let text_bad = "\
Time = 1
smoothSolver:  Solving for p, Initial residual = ??, Final residual = ??, No Iterations 1
";
        let log_bad = parse_solver_log(text_bad);
        assert_eq!(
            log_bad.residual_history.len(),
            0,
            "unparseable value dropped"
        );
    }

    #[test]
    fn streaming_feed_matches_batch_and_emits_live_updates() {
        let text = fixture("solver-log-pimplefoam.txt");

        let batch = parse_solver_log(&text);

        let mut parser = StreamingLogParser::new();
        let mut emissions: Vec<(u64, usize)> = Vec::new();
        for line in text.lines() {
            parser.feed(line, &mut |iter, values| {
                emissions.push((iter, values.len()));
            });
        }
        let streamed = parser.finish();

        assert_eq!(streamed, batch);
        // Live updates: each iteration's record is emitted once per field,
        // growing 1..=6 entries; the last emission closes iteration 2.
        assert_eq!(emissions.last().copied(), Some((2, 6)));
        for iter in 1..=2 {
            let updates: Vec<_> = emissions.iter().filter(|(i, _)| *i == iter).collect();
            assert_eq!(updates.len(), 6, "one emission per solved field");
            assert_eq!(updates[0], &(iter, 1));
            assert_eq!(updates[1], &(iter, 2));
            assert_eq!(updates[5], &(iter, 6));
        }
    }

    #[test]
    fn streaming_finishes_last_record_without_trailing_time_line() {
        // Log truncated right after the residual lines (live kill).
        let text = "\
Time = 1
smoothSolver:  Solving for Ux, Initial residual = 0.1, Final residual = 0.01, No Iterations 3
";
        let log = parse_solver_log(text);
        assert_eq!(log.iterations, 1);
        assert_eq!(log.residual_history.len(), 1);
        assert_eq!(log.residual_history[0].0, 1);
        assert_eq!(log.residual_history[0].1.len(), 1);
    }
}
