//! `fema run` — full pipeline (mesh + solve + post-process) and key-results
//! summary (task M1-31).
//!
//! Delegates to [`fema_pipeline::run`] with [`StopAfter::All`], then prints
//! a human-readable summary via [`print_summary`] covering every
//! [`Summary`] variant: static, modal, thermal and CFD.

use std::path::Path;

use anyhow::Result;
use console::style;
use fema_core::constants::ZERO_CELSIUS;
use fema_core::progress::RunContext;
use fema_pipeline::{RunOptions, StopAfter};
use fema_post::{CfdSummary, ModalSummary, StaticSummary, Summary, ThermalSummary};

/// Arguments for `fema run`.
pub(crate) struct RunArgs<'a> {
    /// Case file path.
    pub case: &'a Path,
    /// Override of `[solver] threads` (`None` = the case/default setting).
    pub threads: Option<usize>,
    /// Override of the default `<case-name>.results/` directory.
    pub results_dir: Option<&'a Path>,
    /// Disable report generation (`--no-report`).
    pub no_report: bool,
    /// Global `--config DIR` override for the material library config root.
    pub config: Option<&'a Path>,
    /// Run context (progress sink, cancellation and tool paths).
    pub ctx: &'a RunContext,
}

/// Maps the CLI options and global `--config DIR` to pipeline [`RunOptions`]
/// (pure, unit-testable).
///
/// `--config DIR` names the config root: the pipeline loads
/// `<DIR>/fema/materials.toml` over the built-ins when it is set, matching
/// `fema check` and `fema materials`.
pub(crate) fn run_options(
    stop_after: StopAfter,
    threads: Option<usize>,
    results_dir: Option<&Path>,
    no_report: bool,
    config_dir: Option<&Path>,
) -> RunOptions {
    RunOptions {
        stop_after,
        results_dir: results_dir.map(Path::to_path_buf),
        threads,
        // `--no-report` overrides `[output] report` with an empty format
        // list; the report stage (M2-17) consumes this override.
        report: no_report.then(Vec::new),
        config_dir: config_dir.map(Path::to_path_buf),
    }
}

/// Runs the full pipeline for `case` and prints the key-results summary.
///
/// A failed static safety-factor verdict (`FAIL`) is still a successful run:
/// it is printed prominently but the command exits with code `0`.
///
/// # Errors
/// Propagated from [`fema_pipeline::run`]; `main` prints the error chain and
/// maps it to the contracts §15 exit codes.
pub(crate) fn run(args: RunArgs<'_>) -> Result<i32> {
    let opts = run_options(
        StopAfter::All,
        args.threads,
        args.results_dir,
        args.no_report,
        args.config,
    );
    let outcome = fema_pipeline::run(args.case, &opts, args.ctx)?;
    match &outcome.summary {
        Some(summary) => print_summary(summary),
        None => println!("no analysis summary was produced"),
    }
    println!("Results directory: {}", outcome.results_dir.display());
    Ok(0)
}

/// Prints a human-readable key-results summary of `s` to stdout.
///
/// Covers every [`Summary`] variant:
/// * static: max displacement [mm], max von Mises [MPa], min safety factor
///   with PASS/FAIL and the reactions table,
/// * modal: mode table (index, Hz, effective-mass fractions x/y/z [%]),
/// * thermal: max/min temperature [K and °C], heat flows table and probe
///   final values,
/// * CFD: iterations/converged, force, Cd, Cl, Δp and the y+ range.
///
/// A `FAIL` static verdict is printed prominently (red bold) but is not an
/// error: the run still succeeds.
pub fn print_summary(s: &Summary) {
    for line in summary_lines(s) {
        println!("{line}");
    }
}

/// Renders a summary as terminal lines (pure, unit-testable).
fn summary_lines(s: &Summary) -> Vec<String> {
    match s {
        Summary::StructuralStatic(static_summary) => static_lines(static_summary),
        Summary::StructuralModal(modal) => modal_lines(modal),
        Summary::Thermal(thermal) => thermal_lines(thermal),
        Summary::Cfd(cfd) => cfd_lines(cfd),
    }
}

/// Static key results, verdict and reactions table.
fn static_lines(s: &StaticSummary) -> Vec<String> {
    let mut lines = vec![
        style("Structural static").bold().to_string(),
        format!(
            "  max displacement: {:.6} mm at ({}, {}, {}) m (node {})",
            s.max_displacement.value * 1.0e3,
            format_number(s.max_displacement.location[0]),
            format_number(s.max_displacement.location[1]),
            format_number(s.max_displacement.location[2]),
            s.max_displacement.entity,
        ),
        format!(
            "  max von Mises: {} MPa (nodal), {} MPa (unaveraged peak)",
            format_number(s.max_von_mises.value / 1.0e6),
            format_number(s.max_von_mises_gauss / 1.0e6),
        ),
    ];

    if let Some(total_mass) = s.total_mass {
        lines.push(format!("  total mass: {} kg", format_number(total_mass)));
    }

    let safety_factor = s
        .min_safety_factor
        .as_ref()
        .map_or_else(|| "n/a".to_owned(), |sf| format_number(sf.value));
    match &s.min_safety_factor {
        Some(sf) => lines.push(format!(
            "  min safety factor: {} at ({}, {}, {}) m (node {}), required {}",
            format_number(sf.value),
            format_number(sf.location[0]),
            format_number(sf.location[1]),
            format_number(sf.location[2]),
            sf.entity,
            format_number(s.required_safety_factor),
        )),
        None => lines.push("  min safety factor: n/a (no yield strength)".to_owned()),
    }

    match s.pass {
        Some(true) => lines.push(format!(
            "  {}",
            style(format!(
                "verdict: PASS (min safety factor {safety_factor} >= required {})",
                format_number(s.required_safety_factor)
            ))
            .green()
            .bold()
        )),
        Some(false) => lines.push(format!(
            "  {}",
            style(format!(
                "verdict: FAIL (min safety factor {safety_factor} < required {})",
                format_number(s.required_safety_factor)
            ))
            .red()
            .bold()
        )),
        None => lines.push("  verdict: not evaluated (no yield strength)".to_owned()),
    }

    if s.reactions.is_empty() {
        lines.push("  reactions: (none)".to_owned());
    } else {
        lines.push("  reactions (moments about each group's node centroid):".to_owned());
        lines.push(format!(
            "    {:<16} {:>14} {:>14} {:>14} {:>14} {:>14} {:>14}  {:<26}",
            "group", "Fx [N]", "Fy [N]", "Fz [N]", "Mx [N·m]", "My [N·m]", "Mz [N·m]", "about [m]"
        ));
        for reaction in &s.reactions {
            lines.push(format!(
                "    {:<16} {:>14} {:>14} {:>14} {:>14} {:>14} {:>14}  {}",
                reaction.group,
                format_number(reaction.force[0]),
                format_number(reaction.force[1]),
                format_number(reaction.force[2]),
                format_number(reaction.moment[0]),
                format_number(reaction.moment[1]),
                format_number(reaction.moment[2]),
                format_vector(reaction.about),
            ));
        }
    }

    if !s.remote_points.is_empty() {
        lines.push("  remote points:".to_owned());
        lines.push(format!(
            "    {:<6} {:>28} {:>28} {:>28}",
            "load", "point [m]", "displacement [m]", "rotation [rad]"
        ));
        for point in &s.remote_points {
            lines.push(format!(
                "    {:<6} {:>28} {:>28} {:>28}",
                point.load_index + 1,
                format_vector(point.point),
                format_vector(point.displacement),
                format_vector(point.rotation),
            ));
        }
    }

    lines
}

/// Modal mode table (index, Hz, effective-mass fractions).
fn modal_lines(s: &ModalSummary) -> Vec<String> {
    let mut lines = vec![
        style("Structural modal").bold().to_string(),
        format!(
            "  modes: {}, total mass: {} kg",
            s.modes.len(),
            format_number(s.total_mass)
        ),
    ];

    if s.modes.is_empty() {
        lines.push("  (no modes)".to_owned());
        return lines;
    }

    lines.push(format!(
        "  {:>5}  {:>14}  {:<5}  {:>16}  {:>16}  {:>16}",
        "index", "frequency [Hz]", "rigid", "eff. mass x [%]", "eff. mass y [%]", "eff. mass z [%]"
    ));
    for mode in &s.modes {
        lines.push(format!(
            "  {:>5}  {:>14}  {:<5}  {:>16}  {:>16}  {:>16}",
            mode.index,
            format_number(mode.frequency_hz),
            if mode.rigid { "yes" } else { "no" },
            format_number(mode.participation.fraction[0] * 100.0),
            format_number(mode.participation.fraction[1] * 100.0),
            format_number(mode.participation.fraction[2] * 100.0),
        ));
    }
    lines
}

/// Thermal key results, heat flows table and probe final values.
fn thermal_lines(s: &ThermalSummary) -> Vec<String> {
    let kind = if s.transient { "transient" } else { "steady" };
    let mut lines = vec![
        style(format!("Thermal ({kind})")).bold().to_string(),
        format!(
            "  max temperature: {:.3} K ({:.3} °C) at ({}, {}, {}) m (node {})",
            s.max_temperature.value,
            s.max_temperature.value - ZERO_CELSIUS,
            format_number(s.max_temperature.location[0]),
            format_number(s.max_temperature.location[1]),
            format_number(s.max_temperature.location[2]),
            s.max_temperature.entity,
        ),
        format!(
            "  min temperature: {:.3} K ({:.3} °C) at ({}, {}, {}) m (node {})",
            s.min_temperature.value,
            s.min_temperature.value - ZERO_CELSIUS,
            format_number(s.min_temperature.location[0]),
            format_number(s.min_temperature.location[1]),
            format_number(s.min_temperature.location[2]),
            s.min_temperature.entity,
        ),
    ];

    if let Some(iterations) = s.newton_iterations {
        lines.push(format!("  newton iterations: {iterations}"));
    }

    if let Some(balance) = s.energy_balance_w {
        lines.push(format!(
            "  energy balance: {} W (positive = leaving the body)",
            format_number(balance)
        ));
    }

    if s.heat_flows.is_empty() {
        lines.push("  heat flows: (none)".to_owned());
    } else {
        lines.push("  heat flows (positive = leaving the body):".to_owned());
        lines.push(format!(
            "    {:<16} {:<16} {:>16}",
            "group", "bc type", "Q [W]"
        ));
        for flow in &s.heat_flows {
            lines.push(format!(
                "    {:<16} {:<16} {:>16}",
                flow.group,
                flow.bc_type,
                format_number(flow.watts),
            ));
        }
    }

    if s.probes.is_empty() {
        lines.push("  probes: (none)".to_owned());
    } else {
        lines.push("  probes (final values):".to_owned());
        for probe in &s.probes {
            match (probe.times.last(), probe.values.last()) {
                (Some(time), Some(value)) => lines.push(format!(
                    "    {:<16} t = {} s  T = {:.3} K ({:.3} °C)  at ({}, {}, {}) m",
                    probe.name,
                    format_number(*time),
                    value,
                    value - ZERO_CELSIUS,
                    format_number(probe.point[0]),
                    format_number(probe.point[1]),
                    format_number(probe.point[2]),
                )),
                _ => lines.push(format!("    {:<16} T = n/a", probe.name)),
            }
        }
    }

    lines
}

/// CFD key results, force and y+ statistics.
fn cfd_lines(s: &CfdSummary) -> Vec<String> {
    let mut lines = vec![
        style(format!("CFD ({})", s.solver)).bold().to_string(),
        format!("  iterations: {}", s.iterations),
        format!("  converged: {}", if s.converged { "yes" } else { "no" }),
    ];

    match &s.force {
        Some(force) => {
            lines.push(format!(
                "  force: total ({}, {}, {}) N",
                format_number(force.total[0]),
                format_number(force.total[1]),
                format_number(force.total[2]),
            ));
            lines.push(format!(
                "         pressure ({}, {}, {}) N, viscous ({}, {}, {}) N",
                format_number(force.pressure[0]),
                format_number(force.pressure[1]),
                format_number(force.pressure[2]),
                format_number(force.viscous[0]),
                format_number(force.viscous[1]),
                format_number(force.viscous[2]),
            ));
        }
        None => lines.push("  force: n/a".to_owned()),
    }

    let optional_number =
        |value: Option<f64>| value.map_or_else(|| "n/a".to_owned(), format_number);
    lines.push(format!("  Cd: {}", optional_number(s.drag_coefficient)));
    lines.push(format!("  Cl: {}", optional_number(s.lift_coefficient)));
    lines.push(format!(
        "  pressure drop (Δp): {} Pa",
        optional_number(s.pressure_drop)
    ));

    if s.y_plus.is_empty() {
        lines.push("  y+ range: n/a".to_owned());
    } else {
        lines.push("  y+ range:".to_owned());
        for y_plus in &s.y_plus {
            lines.push(format!(
                "    {}: {} .. {} (average {})",
                y_plus.patch,
                format_number(y_plus.min),
                format_number(y_plus.max),
                format_number(y_plus.average),
            ));
        }
    }

    lines
}

/// Formats a scalar compactly: four decimals in the common range, scientific
/// notation for very small or very large magnitudes.
fn format_number(value: f64) -> String {
    if !value.is_finite() {
        return value.to_string();
    }
    let magnitude = value.abs();
    if magnitude != 0.0 && !(1.0e-3..1.0e7).contains(&magnitude) {
        format!("{value:.4e}")
    } else {
        format!("{value:.4}")
    }
}

/// Formats a 3-vector as `(x, y, z)`.
fn format_vector(v: [f64; 3]) -> String {
    format!(
        "({}, {}, {})",
        format_number(v[0]),
        format_number(v[1]),
        format_number(v[2]),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use fema_post::{
        Extremum, ForceResult, GroupHeatFlow, GroupReaction, ModeInfo, ModeParticipation,
        ProbeHistory, YPlusStats,
    };

    fn extremum(value: f64) -> Extremum {
        Extremum {
            value,
            location: [1.0, 0.0, 0.0],
            entity: 5,
        }
    }

    fn render(summary: &Summary) -> String {
        summary_lines(summary).join("\n")
    }

    #[test]
    fn static_summary_prints_units_verdict_and_reactions() {
        let passing = Summary::StructuralStatic(StaticSummary {
            max_displacement: extremum(5.0e-7),
            max_von_mises: extremum(1.0e5),
            max_von_mises_gauss: 1.1e5,
            min_safety_factor: Some(extremum(2500.0)),
            required_safety_factor: 1.5,
            pass: Some(true),
            reactions: vec![GroupReaction {
                group: "xmin".to_owned(),
                force: [-0.4, 0.0, 0.0],
                moment: [0.0, 0.0, 0.0],
                about: [0.25, 0.5, -0.1],
            }],
            ..StaticSummary::default()
        });
        let text = render(&passing);
        assert!(text.contains("max displacement"), "{text}");
        assert!(text.contains("0.000500 mm"), "{text}");
        assert!(text.contains("max von Mises"), "{text}");
        assert!(text.contains("MPa"), "{text}");
        assert!(text.contains("min safety factor"), "{text}");
        assert!(text.contains("verdict: PASS"), "{text}");
        assert!(text.contains("Fx [N]"), "{text}");
        assert!(text.contains("xmin"), "{text}");
        assert!(
            text.contains("moments about each group's node centroid"),
            "{text}"
        );
        assert!(text.contains("about [m]"), "{text}");
        assert!(
            text.contains("(0.2500, 0.5000, -0.1000)"),
            "the reaction's moment reference point must be printed: {text}"
        );

        let failing = Summary::StructuralStatic(StaticSummary {
            min_safety_factor: Some(extremum(0.5)),
            required_safety_factor: 1.5,
            pass: Some(false),
            ..StaticSummary::default()
        });
        let text = render(&failing);
        assert!(text.contains("verdict: FAIL"), "{text}");
        assert!(text.contains("0.5000"), "{text}");
        assert!(text.contains("1.5000"), "{text}");
    }

    #[test]
    fn modal_summary_prints_mode_table_and_effective_mass_percent() {
        let summary = Summary::StructuralModal(ModalSummary {
            modes: vec![ModeInfo {
                index: 1,
                frequency_hz: 417.8,
                rigid: false,
                participation: ModeParticipation {
                    fraction: [0.25, 0.5, 0.75],
                    ..ModeParticipation::default()
                },
            }],
            total_mass: 12.0,
            ..ModalSummary::default()
        });
        let text = render(&summary);
        assert!(text.contains("index"), "{text}");
        assert!(text.contains("frequency [Hz]"), "{text}");
        assert!(text.contains("417.8000"), "{text}");
        assert!(text.contains("eff. mass x [%]"), "{text}");
        assert!(text.contains("25.0000"), "{text}");
        assert!(text.contains("50.0000"), "{text}");
        assert!(text.contains("75.0000"), "{text}");
        assert!(text.contains("total mass: 12.0000 kg"), "{text}");
    }

    #[test]
    fn thermal_summary_prints_kelvin_celsius_flows_and_probe() {
        let summary = Summary::Thermal(ThermalSummary {
            transient: true,
            max_temperature: extremum(ZERO_CELSIUS + 80.0),
            min_temperature: extremum(ZERO_CELSIUS + 25.0),
            heat_flows: vec![GroupHeatFlow {
                group: "cold".to_owned(),
                bc_type: "convection".to_owned(),
                watts: 12.5,
            }],
            energy_balance_w: Some(0.0),
            probes: vec![ProbeHistory {
                name: "tip".to_owned(),
                point: [0.5, 0.0, 0.0],
                times: vec![0.0, 10.0],
                values: vec![300.0, 330.0],
            }],
            ..ThermalSummary::default()
        });
        let text = render(&summary);
        assert!(text.contains("Thermal (transient)"), "{text}");
        assert!(text.contains("353.150 K (80.000 °C)"), "{text}");
        assert!(text.contains("298.150 K (25.000 °C)"), "{text}");
        assert!(text.contains("cold"), "{text}");
        assert!(text.contains("convection"), "{text}");
        assert!(text.contains("12.5000"), "{text}");
        assert!(
            text.contains("energy balance: 0.0000 W"),
            "energy balance row missing: {text}"
        );
        assert!(text.contains("tip"), "{text}");
        assert!(text.contains("t = 10.0000 s"), "{text}");
        assert!(text.contains("330.000 K (56.850 °C)"), "{text}");
    }

    #[test]
    fn cfd_summary_prints_flow_results_and_y_plus_range() {
        let summary = Summary::Cfd(CfdSummary {
            solver: "simpleFoam".to_owned(),
            iterations: 250,
            converged: true,
            force: Some(ForceResult {
                total: [1.0, 0.0, -2.0],
                pressure: [0.5, 0.0, -1.5],
                viscous: [0.5, 0.0, -0.5],
                moment: [0.0; 3],
                about: [0.0; 3],
            }),
            drag_coefficient: Some(0.31),
            lift_coefficient: Some(0.02),
            pressure_drop: Some(12.5),
            y_plus: vec![YPlusStats {
                patch: "walls".to_owned(),
                min: 0.5,
                max: 30.0,
                average: 5.0,
            }],
            ..CfdSummary::default()
        });
        let text = render(&summary);
        assert!(text.contains("CFD (simpleFoam)"), "{text}");
        assert!(text.contains("iterations: 250"), "{text}");
        assert!(text.contains("converged: yes"), "{text}");
        assert!(text.contains("total (1.0000, 0.0000, -2.0000) N"), "{text}");
        assert!(text.contains("Cd: 0.3100"), "{text}");
        assert!(text.contains("Cl: 0.0200"), "{text}");
        assert!(text.contains("pressure drop (Δp): 12.5000 Pa"), "{text}");
        assert!(text.contains("walls: 0.5000 .. 30.0000"), "{text}");
        assert!(text.contains("average 5.0000"), "{text}");
    }

    #[test]
    fn run_options_forward_cli_overrides() {
        let opts = run_options(
            StopAfter::All,
            Some(4),
            Some(Path::new("out")),
            true,
            Some(Path::new("/tmp/fema-config")),
        );
        assert_eq!(opts.stop_after, StopAfter::All);
        assert_eq!(opts.threads, Some(4));
        assert_eq!(opts.results_dir.as_deref(), Some(Path::new("out")));
        assert_eq!(opts.report, Some(Vec::new()));
        assert_eq!(
            opts.config_dir.as_deref(),
            Some(Path::new("/tmp/fema-config"))
        );
    }

    #[test]
    fn run_options_default_to_no_overrides() {
        let opts = run_options(StopAfter::Mesh, None, None, false, None);
        assert_eq!(opts.stop_after, StopAfter::Mesh);
        assert_eq!(opts.threads, None);
        assert!(opts.results_dir.is_none());
        assert!(
            opts.report.is_none(),
            "without --no-report the case's [output] report list applies"
        );
        assert!(opts.config_dir.is_none());
    }

    #[test]
    fn optional_summary_values_render_as_not_available() {
        let static_text = render(&Summary::StructuralStatic(StaticSummary::default()));
        assert!(
            static_text.contains("min safety factor: n/a"),
            "{static_text}"
        );
        assert!(static_text.contains("not evaluated"), "{static_text}");

        let cfd_text = render(&Summary::Cfd(CfdSummary::default()));
        assert!(cfd_text.contains("force: n/a"), "{cfd_text}");
        assert!(cfd_text.contains("Cd: n/a"), "{cfd_text}");
        assert!(cfd_text.contains("Cl: n/a"), "{cfd_text}");
        assert!(
            cfd_text.contains("pressure drop (Δp): n/a Pa"),
            "{cfd_text}"
        );
        assert!(cfd_text.contains("y+ range: n/a"), "{cfd_text}");
    }
}
