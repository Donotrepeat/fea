//! Progress and log panel — task M4-16.
//!
//! The bottom panel shows the running background job (kind, progress line and
//! bar, busy spinner, Cancel button), a transient toast for refused/failed
//! jobs, and the bounded [`AppState::log`] history (cap
//! [`MAX_LOG_LINES`](crate::state::MAX_LOG_LINES) = 5000 lines):
//!
//! * lines are level-colored (error red, warning yellow, info default, debug
//!   weak) with `[level] source: text` formatting;
//! * an **Auto-scroll** checkbox controls whether the scroll area sticks to
//!   the newest line ([`AppState::log_auto_scroll`]);
//! * a **Copy** button puts the whole ring buffer on the clipboard in the
//!   same plain-text format.

use std::collections::VecDeque;

use egui::Ui;

use fema_core::progress::LogLevel;

use crate::state::{AppState, LogLine};

/// Renders the log panel: an always-visible header strip (toggle, validation
/// chip, active job with Cancel, toast) and the bounded log history when the
/// drawer is open.
pub fn show(ui: &mut Ui, state: &mut AppState) {
    let crate::state::AppState {
        validation,
        jobs,
        log,
        log_auto_scroll,
        log_open,
        ..
    } = state;

    ui.horizontal(|ui| {
        let toggle = if *log_open { "Hide log" } else { "Show log" };
        if ui
            .small_button(toggle)
            .on_hover_text("Toggle the log history drawer.")
            .clicked()
        {
            *log_open = !*log_open;
        }
        ui.strong("Log");
        let chip = crate::panels::validation::chip_text(validation.as_ref());
        let (errors, warnings) = validation
            .as_ref()
            .map_or((0, 0), crate::panels::validation::counts);
        let mut label = egui::RichText::new(chip).small();
        if errors > 0 {
            label = label.color(egui::Color32::RED);
        } else if warnings > 0 {
            label = label.color(egui::Color32::YELLOW);
        } else if validation.is_some() {
            label = label.color(egui::Color32::GREEN);
        }
        ui.label(label);

        if let Some(kind) = jobs.kind {
            ui.separator();
            ui.spinner();
            let progress = jobs.progress.as_ref().map_or_else(
                || format!("{} job", kind.label()),
                |(message, fraction)| {
                    format!("{} — {message} ({:.0}%)", kind.label(), fraction * 100.0)
                },
            );
            ui.label(progress);
            let cancelling = jobs.cancel.is_cancelled();
            let button = if cancelling {
                egui::Button::new("Cancelling...")
            } else {
                egui::Button::new("Cancel")
            };
            if ui.add_enabled(!cancelling, button).clicked() {
                jobs.cancel();
            }
        }
        if let Some(toast) = jobs.toast.as_deref() {
            ui.colored_label(egui::Color32::YELLOW, format!("⚠ {toast}"));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if *log_open {
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(format_log(log));
                }
                ui.checkbox(log_auto_scroll, "Auto-scroll");
            }
        });
    });

    if *log_open {
        if jobs.is_busy()
            && let Some((message, fraction)) = &jobs.progress
        {
            ui.horizontal(|ui| {
                ui.label(message);
                ui.add(
                    egui::ProgressBar::new(fraction.clamp(0.0, 1.0))
                        .desired_width(140.0)
                        .show_percentage(),
                );
            });
        }

        if let Some(toast) = jobs.toast.clone() {
            ui.horizontal(|ui| {
                ui.colored_label(egui::Color32::YELLOW, format!("⚠ {toast}"));
                if ui.small_button("Dismiss").clicked() {
                    jobs.toast = None;
                }
            });
        }

        ui.separator();
        egui::ScrollArea::vertical()
            .auto_shrink(false)
            .stick_to_bottom(*log_auto_scroll)
            .show(ui, |ui| {
                ui.set_max_width(ui.available_width());
                ui.with_layout(egui::Layout::top_down(egui::Align::LEFT), |ui| {
                    for line in log.iter() {
                        ui.label(line_text(line));
                    }
                });
            });
    }
}

/// Formats the log history as plain text for the Copy button (one
/// `[level] source: text` line per entry, oldest first).
#[must_use]
pub fn format_log(log: &VecDeque<LogLine>) -> String {
    log.iter()
        .map(|line| {
            format!(
                "[{}] {}: {}",
                level_label(line.level),
                line.source,
                line.text
            )
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// Short lower-case name of a log level.
fn level_label(level: LogLevel) -> &'static str {
    match level {
        LogLevel::Debug => "debug",
        LogLevel::Info => "info",
        LogLevel::Warn => "warn",
        LogLevel::Error => "error",
    }
}

/// Level-colored text for one log-panel line.
fn line_text(line: &LogLine) -> egui::RichText {
    let text = egui::RichText::new(format!(
        "[{}] {}: {}",
        level_label(line.level),
        line.source,
        line.text
    ));
    match line.level {
        LogLevel::Error => text.color(egui::Color32::RED),
        LogLevel::Warn => text.color(egui::Color32::YELLOW),
        LogLevel::Info => text,
        LogLevel::Debug => text.weak(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{AppState, MAX_LOG_LINES};

    #[test]
    fn log_ring_buffer_caps_at_5000_lines_in_order() {
        assert_eq!(MAX_LOG_LINES, 5000);
        let mut state = AppState::for_tests();
        for i in 0..(MAX_LOG_LINES + 7) {
            state.push_log(LogLevel::Info, "test", format!("line {i}"));
        }
        assert_eq!(state.log.len(), MAX_LOG_LINES);
        assert_eq!(state.log.front().expect("non-empty").text, "line 7");
        assert_eq!(
            state.log.back().expect("non-empty").text,
            format!("line {}", MAX_LOG_LINES + 6)
        );
        assert!(state.log_auto_scroll, "auto-scroll defaults to on");
    }

    #[test]
    fn log_drawer_stays_collapsed_until_an_error_is_logged() {
        let mut state = AppState::for_tests();
        assert!(!state.log_open);
        state.push_log(LogLevel::Warn, "test", "careful");
        assert!(!state.log_open, "warnings keep the drawer collapsed");
        state.push_log(LogLevel::Error, "test", "boom");
        assert!(state.log_open, "errors expand the log drawer automatically");
    }

    #[test]
    fn format_log_includes_level_source_and_text_in_order() {
        let mut state = AppState::for_tests();
        state.push_log(LogLevel::Warn, "gmsh", "mesh warning");
        state.push_log(LogLevel::Error, "solver", "failed");
        state.push_log(LogLevel::Debug, "app", "detail");
        let copied = format_log(&state.log);
        let lines: Vec<&str> = copied.lines().collect();
        assert_eq!(
            lines,
            vec![
                "[warn] gmsh: mesh warning",
                "[error] solver: failed",
                "[debug] app: detail",
            ]
        );
    }

    #[test]
    fn line_text_colors_errors_and_warnings() {
        let error = LogLine {
            level: LogLevel::Error,
            source: "solver".to_owned(),
            text: "boom".to_owned(),
        };
        assert_eq!(line_text(&error).color_override(), Some(egui::Color32::RED));
        let warn = LogLine {
            level: LogLevel::Warn,
            source: "gmsh".to_owned(),
            text: "careful".to_owned(),
        };
        assert_eq!(
            line_text(&warn).color_override(),
            Some(egui::Color32::YELLOW)
        );
    }
}
