//! Shared small egui widgets and validation-path helpers for the property
//! panels.
//!
//! Panels are stateless free functions (contracts §16); these crate-private
//! helpers keep diagnostic path filtering and the common numeric/combo
//! building blocks in one place instead of copy-pasting them into the
//! materials, analysis and BC/load panels.

use egui::Ui;
use egui::emath::Numeric;

use fema_core::case::{Diagnostic, Severity, ValidationReport};

/// Parses the entry index of a diagnostic path like `material[2].groups[0]`
/// within `section` (`"material"`, `"bc"`, `"load"`, …).
pub(crate) fn entry_index(path: &str, section: &str) -> Option<usize> {
    let rest = path.strip_prefix(section)?.strip_prefix('[')?;
    let end = rest.find(']')?;
    rest[..end].parse::<usize>().ok()
}

/// `true` when `path` addresses entry `index` of `section`: exact
/// `"[section][index]"` or starting with `"[section][index]."`.
pub(crate) fn path_is_entry(path: &str, section: &str, index: usize) -> bool {
    entry_index(path, section) == Some(index)
}

/// The diagnostics of a validation report that belong to entry `index` of
/// `section` (`section[i]` or `section[i].…` paths).
pub(crate) fn entry_diagnostics<'a>(
    report: &'a ValidationReport,
    section: &str,
    index: usize,
) -> Vec<&'a Diagnostic> {
    report
        .diagnostics
        .iter()
        .filter(|diagnostic| path_is_entry(&diagnostic.path, section, index))
        .collect()
}

/// Section-level diagnostics (bare `section` / `section.*` paths with no
/// entry index, e.g. "temperature field is not determined").
pub(crate) fn section_diagnostics<'a>(
    report: &'a ValidationReport,
    section: &str,
) -> Vec<&'a Diagnostic> {
    report
        .diagnostics
        .iter()
        .filter(|diagnostic| {
            diagnostic.path == section
                || diagnostic
                    .path
                    .strip_prefix(section)
                    .is_some_and(|rest| rest.starts_with('.'))
        })
        .collect()
}

/// One inline diagnostic line: severity icon + message.
pub(crate) fn diagnostic_line(ui: &mut Ui, severity: Severity, message: &str) {
    let (icon, color) = match severity {
        Severity::Error => ("✗", egui::Color32::RED),
        Severity::Warning => ("⚠", egui::Color32::YELLOW),
    };
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(color, icon);
        ui.label(message);
    });
}

/// One inline error line (red).
pub(crate) fn inline_error(ui: &mut Ui, message: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(egui::Color32::RED, "✗");
        ui.colored_label(egui::Color32::LIGHT_RED, message);
    });
}

/// A dropdown over `(value, label)` options with an explicit egui id.
/// Returns the newly selected value once, `None` otherwise.
pub(crate) fn combo<T: Copy + PartialEq>(
    ui: &mut Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    current: T,
    options: &[(T, &str)],
) -> Option<T> {
    let selected = options
        .iter()
        .find(|(value, _)| *value == current)
        .map_or("", |(_, label)| label);
    let mut picked = None;
    egui::ComboBox::from_id_salt(id)
        .width((ui.available_width() - 8.0).clamp(80.0, 200.0))
        .truncate()
        .selected_text(selected)
        .show_ui(ui, |ui| {
            for (value, label) in options {
                if ui.selectable_label(*value == current, *label).clicked() {
                    picked = Some(*value);
                }
            }
        });
    picked
}

/// One [`egui::DragValue`] bound to `value`, with a drag speed and an SI
/// unit suffix. Returns whether the value changed.
pub(crate) fn drag<T: Numeric>(ui: &mut Ui, value: &mut T, speed: f64, unit: &str) -> bool {
    let mut drag = egui::DragValue::new(value).speed(speed);
    if !unit.is_empty() {
        drag = drag.suffix(format!(" {unit}"));
    }
    ui.add(drag).changed()
}

/// Three [`egui::DragValue`]s for the x/y/z components of one vector.
pub(crate) fn drag_vec3(ui: &mut Ui, vector: &mut [f64; 3], speed: f64, unit: &str) -> bool {
    let mut changed = false;
    for component in vector {
        changed |= drag(ui, component, speed, unit);
    }
    changed
}

/// Edits one `Option<T>` numeric field in place: a [`egui::DragValue`] when
/// set (plus a ✕ clear button), a ＋ button with a documented default when
/// unset. `clear_hover` and `set_noun` keep each panel's existing tooltip
/// wording (e.g. "property" vs "optional value").
pub(crate) fn optional_drag<T: Numeric>(
    ui: &mut Ui,
    value: &mut Option<T>,
    default: T,
    speed: f64,
    unit: &str,
    clear_hover: &str,
    set_noun: &str,
) -> bool {
    let mut edited = false;
    if let Some(current) = value.as_mut() {
        edited |= drag(ui, current, speed, unit);
        if ui.small_button("✕").on_hover_text(clear_hover).clicked() {
            *value = None;
            edited = true;
        }
    } else if ui
        .button("＋")
        .on_hover_text(format!(
            "Set this {set_noun} (default: {} {unit}).",
            default.to_f64()
        ))
        .clicked()
    {
        *value = Some(default);
        edited = true;
    }
    edited
}

/// Collects all text shapes from an egui frame (test helper).
#[cfg(test)]
pub(crate) fn collect_texts(shape: &egui::Shape, out: &mut Vec<String>) {
    match shape {
        egui::Shape::Text(text) => out.push(text.galley.text().to_owned()),
        egui::Shape::Vec(shapes) => {
            for shape in shapes {
                collect_texts(shape, out);
            }
        }
        _ => {}
    }
}

/// Renders one panel frame headlessly and returns its text shapes (test
/// helper shared by the property-host and BC/load panel tests).
#[cfg(test)]
pub(crate) fn render_texts(
    state: &mut crate::state::AppState,
    width: f32,
    height: f32,
    show: impl Fn(&mut Ui, &mut crate::state::AppState),
) -> Vec<String> {
    let ctx = egui::Context::default();
    ctx.set_fonts(egui::FontDefinitions::empty());
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(width, height),
        )),
        ..Default::default()
    };
    let output = ctx.run_ui(input, |ui| {
        egui::CentralPanel::default().show(ui, |ui| show(ui, state));
    });
    let mut texts = Vec::new();
    for clipped in &output.shapes {
        collect_texts(&clipped.shape, &mut texts);
    }
    output.drop_without_applying_deltas();
    texts
}
