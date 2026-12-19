//! Probe time-history & convergence plots — task M4-23.
//!
//! Three [`egui_plot`] plots fed from the loaded result summary
//! (contracts §12.3, [`fema_post::summary`]):
//!
//! * [`probe_plot`] — one line per `[[probe]]` (`ProbeHistory`: time on x,
//!   temperature on y), with per-probe on/off checkboxes (the `visible`
//!   set is caller-owned — seeded by [`crate::results_view::load_results`]
//!   with all probe names when results load) and egui_plot's built-in
//!   hover readout of the values.
//! * [`residual_plot`] — one line per residual field across iterations
//!   (e.g. `Ux`, `p`), with a log-y toggle (default on).
//! * [`force_plot`] — drag/lift force components (`Fx`, `Fy`, `Fz`) of
//!   `CfdSummary::force_history` versus time.
//!
//! The plot functions are free-standing (like the panels, contracts §16)
//! so the CFD panel (M5-19) can reuse them. Rendering itself is manual
//! (not covered by tests); everything below marked "pure" is covered by
//! unit tests. The one egui-state behaviour that *is* headlessly tested is
//! the residual log-y default (see the
//! `residual_log_y_defaults_on_and_stays_user_owned` test: egui's `Context`
//! can run without a backend).
//!
//! # egui version pairing
//!
//! `egui_plot`'s version numbering lags egui by one release: **egui_plot
//! 0.38 is the release that depends on egui ^0.37** (verified against its
//! Cargo metadata), matching the egui 0.37 that fema-gui uses via
//! `eframe` 0.37 (both pinned workspace-wide in the root `Cargo.toml`;
//! egui_plot 0.37 depends on egui 0.36 and would drag a second egui
//! version into the graph). Note that egui_plot 0.38 has **no native
//! log-axis transform**: for the residual log scale we plot `log10(y)`
//! and format the axis back to `1e…` — see [`log_transform_y`] and the
//! `residual_plot` axis formatter.

use std::collections::BTreeSet;
use std::collections::hash_map::DefaultHasher;
use std::hash::Hasher as _;

use egui::{Color32, RichText, Ui};
use egui_plot::{Legend, Line, Plot, PlotUi, Points};
use fema_core::ids::Vec3;
use fema_post::summary::ProbeHistory;

// ---------------------------------------------------------------------------
// Pure helpers (no egui state; covered by unit tests)
// ---------------------------------------------------------------------------

/// Maximum number of plotted points per series (egui performance cap).
/// Longer histories are stride-decimated by [`downsample`].
pub const MAX_PLOT_POINTS: usize = 5000;

/// Floor for the residual log axis: residuals ≤ 0 are clamped to this
/// value (`log10` of it is −30) so the log axis stays well-defined.
/// Residuals are normally strictly positive; zero/negative values only
/// occur for pathological or non-converged iterations.
pub const LOG_FLOOR: f64 = 1e-30;

/// Deterministic series palette (the same 12 Tableau-10-plus-two colors as
/// [`GROUP_PALETTE`](crate::scene::GROUP_PALETTE), as `Color32`).
/// [`series_color`] hashes the series name into this palette.
pub const SERIES_PALETTE: [Color32; 12] = [
    Color32::from_rgb(31, 119, 180),  // blue
    Color32::from_rgb(255, 127, 14),  // orange
    Color32::from_rgb(44, 160, 44),   // green
    Color32::from_rgb(214, 39, 40),   // red
    Color32::from_rgb(148, 103, 189), // purple
    Color32::from_rgb(140, 86, 75),   // brown
    Color32::from_rgb(227, 119, 194), // pink
    Color32::from_rgb(127, 127, 127), // grey
    Color32::from_rgb(188, 189, 34),  // olive
    Color32::from_rgb(23, 190, 207),  // cyan
    Color32::from_rgb(0, 109, 109),   // dark teal
    Color32::from_rgb(170, 60, 114),  // magenta
];

/// Stable line color for a series name: the name is hashed into
/// [`SERIES_PALETTE`] (same approach as the group palette in
/// `scene.rs`, keyed by name instead of index). The hash uses
/// `DefaultHasher::new()` (fixed zero keys), so a given name maps to the
/// same color for the lifetime of the GUI — and, in practice, across
/// runs. A std change of the default hasher algorithm would merely
/// reshuffle the colors, never break anything.
#[must_use]
pub fn series_color(name: &str) -> Color32 {
    let mut hasher = DefaultHasher::new();
    hasher.write(name.as_bytes());
    let index = hasher.finish() as usize % SERIES_PALETTE.len();
    SERIES_PALETTE[index]
}

/// Stride decimation of a series down to at most `cap` points,
/// **preserving the first and the last point** (a straight stride over
/// `0..cap` could otherwise miss the final value of a time history).
///
/// * `cap == 0` → empty; `cap == 1` → only the first point (both first
///   and last cannot be kept under a one-point budget);
/// * `cap >= points.len()` → the input unchanged;
/// * otherwise exactly `cap` points: indices `0, stride, 2·stride, …`
///   with `stride = (len−1)/(cap−1)`, followed by the final point.
#[must_use]
pub fn downsample<T: Clone>(points: &[T], cap: usize) -> Vec<T> {
    if cap == 0 || points.is_empty() {
        return Vec::new();
    }
    if cap >= points.len() {
        return points.to_vec();
    }
    if cap == 1 {
        return vec![points[0].clone()];
    }
    let stride = (points.len() - 1) / (cap - 1);
    let mut out = Vec::with_capacity(cap);
    for i in 0..cap - 1 {
        out.push(points[i * stride].clone());
    }
    out.push(points[points.len() - 1].clone());
    out
}

/// Toggles the visibility of probe `name` in the `visible` set: inserts it
/// when absent, removes it when present.
pub fn toggle_probe(visible: &mut BTreeSet<String>, name: &str) {
    if !visible.remove(name) {
        visible.insert(name.to_owned());
    }
}

/// `true` when the residual history has at least one finite residual:
/// an empty history or one whose iterations carry no residuals at all
/// has nothing to plot ("no data" placeholder branch).
#[must_use]
pub fn has_data(history: &[(u64, Vec<(String, f64)>)]) -> bool {
    history
        .iter()
        .any(|(_, residuals)| residuals.iter().any(|(_, value)| value.is_finite()))
}

/// `true` when at least one probe carries a usable time/value history
/// (a steady-state summary has a single sample per probe, which
/// [`probe_plot`] still draws — as a marker point; W8-8).
#[must_use]
pub fn has_probe_data(probes: &[ProbeHistory]) -> bool {
    probes
        .iter()
        .any(|probe| !probe.times.is_empty() && !probe.values.is_empty())
}

/// `true` when the force history has at least one finite row (the "no
/// data" placeholder branch of [`force_plot`]).
#[must_use]
pub fn force_history_has_data(history: &[(f64, Vec3)]) -> bool {
    history
        .iter()
        .any(|(_, force)| force.iter().any(|component| component.is_finite()))
}

/// `true` when any residual is zero or negative — these need clamping to
/// [`LOG_FLOOR`] on the log axis (a note is shown when this happens).
#[must_use]
pub fn residuals_have_non_positive(history: &[(u64, Vec<(String, f64)>)]) -> bool {
    history.iter().any(|(_, residuals)| {
        residuals
            .iter()
            .any(|(_, value)| value.is_finite() && *value <= 0.0)
    })
}

/// One plottable series: its name and `(x, y)` points.
pub type PlotSeries = (String, Vec<[f64; 2]>);

/// Builds the residual series from a `CfdSummary::residual_history`
/// (contracts §12.3): one series per residual field in **first-seen
/// order** (so the OpenFOAM log order `Ux, Uy, Uz, p, …` is preserved).
/// Non-finite residuals (OpenFOAM prints `nan` for crashed equations)
/// are skipped; each series is downsampled to [`MAX_PLOT_POINTS`].
#[must_use]
pub fn residual_series(history: &[(u64, Vec<(String, f64)>)]) -> Vec<PlotSeries> {
    let mut order: Vec<String> = Vec::new();
    let mut points: Vec<Vec<[f64; 2]>> = Vec::new();
    for (iteration, residuals) in history {
        for (name, value) in residuals {
            if !value.is_finite() {
                continue;
            }
            match order.iter().position(|existing| existing == name) {
                Some(index) => points[index].push([*iteration as f64, *value]),
                None => {
                    order.push(name.clone());
                    points.push(vec![[*iteration as f64, *value]]);
                }
            }
        }
    }
    order
        .into_iter()
        .zip(points)
        .map(|(name, pts)| (name, downsample(&pts, MAX_PLOT_POINTS)))
        .collect()
}

/// Builds the force series from a `CfdSummary::force_history`
/// (contracts §12.3, `(time [s], total force [N])` rows): three series
/// `Fx` / `Fy` / `Fz` (drag / lateral / lift for the OpenFOAM flow-axis
/// convention — see [`force_plot`]). Non-finite components are skipped;
/// each series is downsampled to [`MAX_PLOT_POINTS`].
#[must_use]
pub fn force_series(history: &[(f64, Vec3)]) -> Vec<PlotSeries> {
    const COMPONENTS: [&str; 3] = ["Fx", "Fy", "Fz"];
    let mut columns: [Vec<[f64; 2]>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    for (time, force) in history {
        for (column, &value) in columns.iter_mut().zip(force.iter()) {
            if value.is_finite() {
                column.push([*time, value]);
            }
        }
    }
    COMPONENTS
        .into_iter()
        .zip(columns)
        .map(|(name, pts)| (name.to_owned(), downsample(&pts, MAX_PLOT_POINTS)))
        .collect()
}

/// Builds the `(time, temperature)` points of one probe history,
/// downsampled to [`MAX_PLOT_POINTS`].
#[must_use]
pub fn probe_series(probe: &ProbeHistory) -> Vec<[f64; 2]> {
    let points: Vec<[f64; 2]> = probe
        .times
        .iter()
        .zip(probe.values.iter())
        .map(|(time, value)| [*time, *value])
        .collect();
    downsample(&points, MAX_PLOT_POINTS)
}

/// Maps the y values of a series through `log10` for the residual log
/// axis (egui_plot 0.38 has no native log-axis transform). Values ≤ 0
/// are clamped to [`LOG_FLOOR`] first — the caller notes the clamping
/// ([`residuals_have_non_positive`]) so the visual distortion is not
/// silent. Input series must contain no NaN (guaranteed by
/// [`residual_series`]).
#[must_use]
pub fn log_transform_y(points: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    points
        .into_iter()
        .map(|[x, y]| [x, y.max(LOG_FLOOR).log10()])
        .collect()
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// The "no data" placeholder used by all three plots.
fn no_data(ui: &mut Ui, what: &str) {
    ui.label(
        RichText::new(format!("no {what} in this summary"))
            .weak()
            .small(),
    );
}

/// Heading line shared by the three plots (small, tree-sidebar friendly).
fn section_title(ui: &mut Ui, title: &str) {
    ui.add_space(4.0);
    ui.separator();
    ui.label(RichText::new(title).strong());
    ui.add_space(2.0);
}

/// Weak footnote line (units / conventions notes).
fn footnote(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).weak().small());
}

/// Adds one named series to a plot: a `Line` normally, and a marker
/// [`Points`] item when the series holds **exactly one** point — egui_plot
/// draws no geometry for a one-point line, so a single-sample history
/// would otherwise render nothing (W8-8).
fn add_series(plot_ui: &mut PlotUi, name: &str, points: Vec<[f64; 2]>, color: Color32) {
    if points.len() == 1 {
        plot_ui.points(
            Points::new(name.to_owned(), points)
                .color(color)
                .radius(3.0)
                .filled(true),
        );
    } else {
        plot_ui.line(Line::new(name.to_owned(), points).color(color));
    }
}

/// Probe time-history plot (transient thermal, contracts §12.3
/// `ThermalSummary::probes`): time on x, temperature on y, one line per
/// probe, colored by [`series_color`] with egui_plot's legend and
/// built-in hover readout. A single-sample history (steady-state summary)
/// is drawn as a marker point instead of a line (W8-8 — egui_plot draws
/// no geometry for a one-point line). The caller-owned `visible` set holds
/// the probe names currently shown (seeded with all probe names by
/// [`crate::results_view::load_results`]); a checkbox per probe toggles
/// it on/off.
pub fn probe_plot(ui: &mut Ui, probes: &[ProbeHistory], visible: &mut BTreeSet<String>) {
    section_title(ui, "Probe histories");
    if !has_probe_data(probes) {
        no_data(ui, "probe data");
        return;
    }

    // Visibility checkboxes; `toggle_probe` flips the caller-owned set.
    for name in probes.iter().map(|probe| probe.name.as_str()) {
        let mut shown = visible.contains(name);
        if ui.checkbox(&mut shown, name).changed() {
            toggle_probe(visible, name);
        }
    }

    Plot::new("fema_probe_plot")
        .legend(Legend::default())
        .x_axis_label("time [s]")
        .y_axis_label("T [K]")
        .height(180.0)
        .show(ui, |plot_ui| {
            for probe in probes {
                if !visible.contains(probe.name.as_str()) {
                    continue;
                }
                let points = probe_series(probe);
                add_series(plot_ui, &probe.name, points, series_color(&probe.name));
            }
        });
    footnote(ui, "temperature at the [[probe]] points vs. time");
}

/// Residual convergence plot (CFD, contracts §12.3
/// `CfdSummary::residual_history`): one line per residual field across
/// iterations, colored by [`series_color`], with a log-y toggle
/// (default on, kept in egui's per-frame temp memory — the plot
/// signature deliberately carries no app state). On a log axis the
/// values are plotted as `log10` (see [`log_transform_y`]) with the
/// axis labels rendered back as `1e…`; non-positive residuals are
/// clamped to [`LOG_FLOOR`] with a visible note.
pub fn residual_plot(ui: &mut Ui, history: &[(u64, Vec<(String, f64)>)]) {
    section_title(ui, "Residual convergence");
    if !has_data(history) {
        no_data(ui, "residual history");
        return;
    }

    // The log-y toggle is per-plot UI state kept in egui's frame-temp
    // memory (keyed by a fixed Id so both results panels share it). The
    // default is **on** (module docs): the first frame seeds `true`
    // insert-if-absent; afterwards the user's checkbox choice persists.
    // The checkbox is *not* driven inside `data_mut` — UI code re-locks the
    // egui context and would deadlock — so the value is copied out, toggled
    // in place and written back only on change (same pattern as the
    // "every N" DragValue in the analysis panel).
    let log_id = egui::Id::unique("fema_residual_log_y");
    let ctx = ui.ctx().clone();
    let mut log = ctx.data_mut(|data| *data.get_temp_mut_or_insert_with(log_id, || true));
    if ui.checkbox(&mut log, "log y").changed() {
        ctx.data_mut(|data| data.insert_temp(log_id, log));
    }

    let series = residual_series(history);
    let mut plot = Plot::new("fema_residual_plot")
        .legend(Legend::default())
        .x_axis_label("iteration")
        .y_axis_label(if log { "residual (log10)" } else { "residual" })
        .height(180.0);
    if log {
        // The data is now `log10(residual)`; label the axis back in `1e…`
        // (sign-padded exponent so negative decades always carry the `-`;
        // the decade rounding is accepted — the hover readout is exact).
        plot = plot.y_axis_formatter(|mark, _range| format!("1e{:+.0}", mark.value));
    }
    plot.show(ui, |plot_ui| {
        for (name, points) in &series {
            let points = if log {
                log_transform_y(points.clone())
            } else {
                points.clone()
            };
            add_series(plot_ui, name, points, series_color(name));
        }
    });
    if log && residuals_have_non_positive(history) {
        footnote(
            ui,
            "non-positive residuals clamped to 1e-30 for the log axis",
        );
    }
}

/// Force history plot (CFD, contracts §12.3 `CfdSummary::force_history`):
/// the total force components over time. Series names are the stored
/// components `Fx` / `Fy` / `Fz`; the note states the drag/lift mapping
/// (OpenFOAM forceCoeffs convention: flow along +x, lift reference
/// direction +z per the case `[cfd.reference]` defaults).
pub fn force_plot(ui: &mut Ui, history: &[(f64, Vec3)]) {
    section_title(ui, "Force history");
    if !force_history_has_data(history) {
        no_data(ui, "force history");
        return;
    }

    let series = force_series(history);
    Plot::new("fema_force_plot")
        .legend(Legend::default())
        .x_axis_label("time [s]")
        .y_axis_label("force [N]")
        .height(180.0)
        .show(ui, |plot_ui| {
            for (name, points) in &series {
                add_series(plot_ui, name, points.clone(), series_color(name));
            }
        });
    footnote(
        ui,
        "drag = Fx, lift = Fz with the default +x-flow/+z-lift convention \
         ([cfd.reference])",
    );
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    /// A probe history with `n` samples, values 0.0, 1.0, …, (n−1); time
    /// steps of 0.5 s (exact in binary floating point).
    fn probe_history(name: &str, n: usize) -> ProbeHistory {
        ProbeHistory {
            name: name.to_owned(),
            point: [0.0, 0.0, 0.0],
            times: (0..n).map(|i| f64::from(i as u32) * 0.5).collect(),
            values: (0..n).map(|i| f64::from(i as u32)).collect(),
        }
    }

    /// A residual history with `n` iterations, two fields each.
    fn residual_history(n: usize) -> Vec<(u64, Vec<(String, f64)>)> {
        (1u64..=n as u64)
            .map(|i| {
                (
                    i,
                    vec![
                        ("Ux".to_owned(), 0.5 / i as f64),
                        ("p".to_owned(), 0.99 / i as f64),
                    ],
                )
            })
            .collect()
    }

    #[test]
    fn downsample_passthrough_when_short_or_equal() {
        let points: Vec<usize> = (0..7).collect();
        assert_eq!(downsample(&points, 7), points, "len == cap: unchanged");
        assert_eq!(downsample(&points, 100), points, "cap above len");
        assert_eq!(
            downsample::<usize>(&[], 5),
            Vec::<usize>::new(),
            "empty input"
        );
        // cap 0: nothing requested, nothing returned.
        assert_eq!(downsample(&points, 0), Vec::<usize>::new());
        // cap 1 cannot keep both ends; the first point is kept.
        assert_eq!(downsample(&points, 1), vec![0]);
    }

    #[test]
    fn downsample_preserves_first_last_and_cap() {
        let points: Vec<usize> = (0..20_000).collect();
        let capped = downsample(&points, MAX_PLOT_POINTS);
        assert!(capped.len() <= MAX_PLOT_POINTS, "count must be capped");
        assert_eq!(
            capped.len(),
            MAX_PLOT_POINTS,
            "a full-length stride fills the cap"
        );
        assert_eq!(capped[0], 0, "first point preserved");
        assert_eq!(
            capped[capped.len() - 1],
            points[points.len() - 1],
            "last point preserved"
        );

        // A cap that does not divide the length evenly still ends at the
        // last point.
        let capped = downsample(&points, 37);
        assert_eq!(capped.len(), 37);
        assert_eq!(capped[0], 0);
        assert_eq!(capped[36], 19_999);
        // Stride decimation: interior points are in increasing input order.
        assert!(capped.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn downsample_two_points_keeps_both_ends() {
        let points = vec![7.0, 8.0, 9.0, 10.0];
        let capped = downsample(&points, 2);
        assert_eq!(capped, vec![7.0, 10.0]);
    }

    #[test]
    fn toggle_probe_flips_membership() {
        let mut visible = BTreeSet::new();
        toggle_probe(&mut visible, "inlet");
        assert!(visible.contains("inlet"), "absent → present (visible)");
        toggle_probe(&mut visible, "inlet");
        assert!(!visible.contains("inlet"), "present → absent (hidden)");
        // Toggling is idempotent per call, not per state.
        toggle_probe(&mut visible, "inlet");
        assert!(visible.contains("inlet"));
    }

    #[test]
    fn series_color_is_stable_per_name() {
        assert_eq!(series_color("p"), series_color("p"));
        assert_eq!(series_color("Ux"), series_color("Ux"));
        // Different names may collide (palette is finite) but the two
        // common residual fields do not in this palette.
        assert_ne!(series_color("Ux"), series_color("p"));
        // Colors are opaque.
        assert_eq!(series_color("anything").a(), 255);
    }

    #[test]
    fn has_data_detects_empty_and_nonempty_histories() {
        assert!(!has_data(&[]), "empty history = no data");
        assert!(
            !has_data(&[(1, vec![]), (2, vec![])]),
            "iterations without residuals = no data"
        );
        assert!(has_data(&[(1, vec![("p".to_owned(), 0.5)])]));
        // A NaN-only history is no usable data either.
        assert!(!has_data(&[(1, vec![("p".to_owned(), f64::NAN)])]));
    }

    #[test]
    fn has_probe_data_and_force_history_has_data() {
        assert!(!has_probe_data(&[]));
        // A probe with an empty history is placeholder material.
        assert!(!has_probe_data(&[ProbeHistory::default()]));
        assert!(has_probe_data(&[probe_history("T1", 3)]));

        assert!(!force_history_has_data(&[]));
        assert!(!force_history_has_data(&[(
            0.0,
            [f64::NAN, f64::NAN, f64::NAN]
        )]));
        assert!(force_history_has_data(&[(0.0, [1.0, 0.0, 0.0])]));
    }

    #[test]
    fn residual_series_groups_by_field_in_first_seen_order() {
        let history = vec![
            (1, vec![("Ux".to_owned(), 0.5), ("p".to_owned(), 0.9)]),
            (2, vec![("p".to_owned(), 0.5), ("Ux".to_owned(), 0.1)]),
        ];
        let series = residual_series(&history);
        assert_eq!(
            series
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>(),
            vec!["Ux", "p"],
            "first-seen order, not alphabetical"
        );
        let (_, ux) = &series[0];
        assert_eq!(ux, &vec![[1.0, 0.5], [2.0, 0.1]]);
        let (_, p) = &series[1];
        assert_eq!(p, &vec![[1.0, 0.9], [2.0, 0.5]]);
    }

    #[test]
    fn residual_series_skips_nan_and_caps_points() {
        let mut history = residual_history(60_000);
        history[0].1.push(("broken".to_owned(), f64::NAN));
        let series = residual_series(&history);
        assert_eq!(series.len(), 2, "the NaN-only field is dropped entirely");
        for (name, points) in &series {
            assert!(points.len() <= MAX_PLOT_POINTS, "{name} must be capped");
        }
        // The downsampled series keeps the first and last iteration.
        let (_, ux) = &series[0];
        assert_eq!(ux[0][0], 1.0, "first iteration preserved");
        assert_eq!(ux[ux.len() - 1][0], 60_000.0, "last iteration preserved");
    }

    #[test]
    fn force_series_names_components() {
        let history = vec![(0.0, [1.0, 2.0, 3.0]), (0.5, [4.0, 5.0, 6.0])];
        let series = force_series(&history);
        assert_eq!(
            series
                .iter()
                .map(|(name, _)| name.as_str())
                .collect::<Vec<_>>(),
            vec!["Fx", "Fy", "Fz"]
        );
        assert_eq!(series[0].1, vec![[0.0, 1.0], [0.5, 4.0]]);
        assert_eq!(series[2].1, vec![[0.0, 3.0], [0.5, 6.0]]);
    }

    #[test]
    fn probe_series_pairs_times_with_values() {
        let probe = probe_history("T1", 4);
        assert_eq!(
            probe_series(&probe),
            vec![[0.0, 0.0], [0.5, 1.0], [1.0, 2.0], [1.5, 3.0]]
        );
        // Downsampled long histories keep the first and last pair.
        let long = probe_history("T2", 60_000);
        let points = probe_series(&long);
        assert!(points.len() <= MAX_PLOT_POINTS);
        assert_eq!(points[0], [0.0, 0.0]);
        assert_eq!(points[points.len() - 1], [29_999.5, 59_999.0]);
    }

    /// Log transform: positive values map to `log10`, non-positive ones
    /// are clamped to [`LOG_FLOOR`] (log10 = −30) instead of producing
    /// NaN/−inf.
    #[test]
    fn log_transform_y_clamps_non_positive_values() {
        let transformed = log_transform_y(vec![[0.0, 1e-3], [1.0, 0.0], [2.0, -1e-6]]);
        assert_relative_eq!(transformed[0][1], -3.0, epsilon = 1e-12);
        // 0 clamps to the floor:
        assert_relative_eq!(transformed[1][1], LOG_FLOOR.log10(), epsilon = 1e-12);
        // negative clamps to the floor:
        assert_relative_eq!(transformed[2][1], LOG_FLOOR.log10(), epsilon = 1e-12);
        // x is untouched.
        assert_relative_eq!(transformed[2][0], 2.0, epsilon = 1e-12);
        // A positive sequence stays strictly decreasing in magnitude space.
        let residuals = log_transform_y(vec![[0.0, 1.0], [1.0, 0.1], [2.0, 0.01]]);
        assert!(residuals.windows(2).all(|w| w[0][1] > w[1][1]));
    }

    /// W8-3: the residual log-y toggle defaults to **on** on the first
    /// frame and keeps the user's choice afterwards. Headless egui run (no
    /// backend needed): the toggle is egui temp state seeded by
    /// `residual_plot` itself, so the pure-helper tests cannot cover it.
    #[test]
    fn residual_log_y_defaults_on_and_stays_user_owned() {
        let ctx = egui::Context::default();
        let history = residual_history(3);
        let log_id = egui::Id::unique("fema_residual_log_y");
        let frame = || {
            ctx.run_ui(Default::default(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| residual_plot(ui, &history));
            })
        };

        let mut out = frame();
        out.textures_delta.clear();
        assert_eq!(
            ctx.data_mut(|data| data.get_temp::<bool>(log_id)),
            Some(true),
            "the first frame seeds the documented default (log on)"
        );

        // A user toggle-off (stored temp value) survives the next frame.
        ctx.data_mut(|data| data.insert_temp(log_id, false));
        let mut out = frame();
        out.textures_delta.clear();
        assert_eq!(
            ctx.data_mut(|data| data.get_temp::<bool>(log_id)),
            Some(false),
            "the user's off choice is kept"
        );
    }

    #[test]
    fn residuals_have_non_positive_flags_zero_and_negative() {
        assert!(!residuals_have_non_positive(&residual_history(3)));
        assert!(residuals_have_non_positive(&[(
            1,
            vec![("p".to_owned(), 0.0)]
        )]));
        assert!(residuals_have_non_positive(&[(
            1,
            vec![("p".to_owned(), -1e-9)]
        )]));
        // NaN residuals are ignored (they are skipped when plotting).
        assert!(!residuals_have_non_positive(&[(
            1,
            vec![("p".to_owned(), f64::NAN)]
        )]));
    }

    /// Silence-alias test removed; fixtures above construct `ProbeHistory`
    /// directly (the contract type lives in `fema_post::summary`).
    #[test]
    fn residual_series_first_seen_order_with_duplicate_fields_is_stable() {
        // The same field repeated within one iteration row is appended to
        // the same series (no duplicate series is created).
        let history = vec![(1, vec![("p".to_owned(), 0.5), ("p".to_owned(), 0.7)])];
        let series = residual_series(&history);
        assert_eq!(series.len(), 1);
        assert_eq!(series[0].1, vec![[1.0, 0.5], [1.0, 0.7]]);
    }
}
