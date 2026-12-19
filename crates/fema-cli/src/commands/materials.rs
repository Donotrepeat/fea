//! `fema materials` — inspect the material library (task M2-11).
//!
//! The library shown is the one every run uses (contracts §4.2): the
//! built-ins overlaid with the user material file
//! `~/.config/fema/materials.toml`, or `<--config DIR>/fema/materials.toml`
//! when the global `--config` flag is given.
//!
//! `list` prints an aligned table (name, source, E, ν, ρ, yield);
//! `show <name>` prints every property plus the source file. Exit codes
//! (contracts §15): `0` ok, `2` for an unknown material name or a broken
//! user file (`MaterialError` → usage error, printed by `main`).

use std::path::{Path, PathBuf};

use anyhow::Result;
use console::style;
use fema_core::material::{Conductivity, Elastic, MaterialError, MaterialLibrary, MaterialSource};

use crate::cli::MaterialsCommand;

/// Runs `materials list` or `materials show <name>`, printing to stdout.
///
/// Returns the exit code (`0` on success); errors are propagated to `main`,
/// which prints the error chain and maps `MaterialError` to exit code 2.
pub(crate) fn run(command: &MaterialsCommand, config: Option<&Path>) -> Result<i32> {
    match command {
        MaterialsCommand::List => list(config),
        MaterialsCommand::Show { name } => show(name, config),
    }
}

/// `fema materials list`: the aligned table of every material.
fn list(config: Option<&Path>) -> Result<i32> {
    let library = load_library(config)?;
    let rows = list_rows(&library);
    println!("{}", render_table(HEADERS, &rows));
    Ok(0)
}

/// `fema materials show <name>`: every property plus the source file.
///
/// An unknown name is a [`MaterialError::Unknown`] (with a "did you mean"
/// suggestion), which `main` maps to exit code 2.
fn show(name: &str, config: Option<&Path>) -> Result<i32> {
    let library = load_library(config)?;
    match show_text(&library, name, user_file_path(config).as_deref()) {
        Ok(text) => {
            println!("{text}");
            Ok(0)
        }
        Err(err) => Err(err.into()),
    }
}

/// The material library for this invocation: the built-ins overlaid with the
/// user file under `config` (when given) or at the default location.
fn load_library(config: Option<&Path>) -> Result<MaterialLibrary> {
    let library = match config {
        Some(dir) => MaterialLibrary::load_user(Some(dir)),
        None => MaterialLibrary::load_default(),
    }?;
    Ok(library)
}

/// Path of the user material file for this invocation, for the `show` output.
fn user_file_path(config: Option<&Path>) -> Option<PathBuf> {
    match config {
        Some(dir) => Some(dir.join("fema").join("materials.toml")),
        None => MaterialLibrary::user_file_path(),
    }
}

// --- `materials list` table --------------------------------------------------

/// Table headers of `materials list`, in column order.
const HEADERS: [&str; 6] = ["name", "source", "E", "ν", "ρ", "yield"];

/// Builds one table row per material, in alphabetical order: name, source
/// label, E, ν, ρ and yield strength (each `—` when absent).
fn list_rows(library: &MaterialLibrary) -> Vec<[String; 6]> {
    library
        .names()
        .iter()
        .map(|name| {
            let material = library
                .get(name)
                .expect("names() only returns stored materials");
            let source = match library
                .source(name)
                .expect("names() only returns stored materials")
            {
                MaterialSource::BuiltIn => "built-in",
                MaterialSource::User => "user file",
                MaterialSource::Inline => "inline",
            };
            let (e, nu) = match &material.elastic {
                Some(Elastic::Isotropic {
                    youngs_modulus,
                    poisson_ratio,
                }) => (format_pa(*youngs_modulus), format_value(*poisson_ratio)),
                Some(Elastic::Orthotropic { .. }) => ("orthotropic".to_owned(), "—".to_owned()),
                None => ("—".to_owned(), "—".to_owned()),
            };
            [
                name.clone(),
                source.to_owned(),
                e,
                nu,
                material
                    .density
                    .map(|d| format_scaled(d, "kg/m³"))
                    .unwrap_or_else(|| "—".to_owned()),
                material
                    .yield_strength
                    .map(format_pa)
                    .unwrap_or_else(|| "—".to_owned()),
            ]
        })
        .collect()
}

// --- `materials show` listing ------------------------------------------------

/// Builds the full property listing for one material: a heading with the
/// material name, then every field plus the source label (with the file
/// path when there is one).
///
/// Errors with [`MaterialError::Unknown`] (carrying a "did you mean"
/// suggestion) when `name` matches no material.
fn show_text(
    library: &MaterialLibrary,
    name: &str,
    user_file: Option<&Path>,
) -> Result<String, MaterialError> {
    let Some(material) = library.get(name) else {
        return Err(MaterialError::Unknown {
            name: name.to_owned(),
            suggestion: library.suggest(name),
        });
    };

    let mut fields: Vec<(String, String)> = Vec::new();
    if let Some(description) = &material.description {
        fields.push(("description".to_owned(), description.clone()));
    }
    fields.push((
        "source".to_owned(),
        source_text(
            library.source(name).expect("checked by the get() above"),
            user_file,
        ),
    ));
    match &material.elastic {
        Some(Elastic::Isotropic {
            youngs_modulus,
            poisson_ratio,
        }) => {
            fields.push(("model".to_owned(), "isotropic".to_owned()));
            fields.push(("E".to_owned(), format_pa(*youngs_modulus)));
            fields.push(("ν".to_owned(), format_value(*poisson_ratio)));
        }
        Some(Elastic::Orthotropic {
            e1,
            e2,
            e3,
            g12,
            g23,
            g13,
            nu12,
            nu23,
            nu13,
        }) => {
            fields.push(("model".to_owned(), "orthotropic".to_owned()));
            for (key, value) in [
                ("E1", *e1),
                ("E2", *e2),
                ("E3", *e3),
                ("G12", *g12),
                ("G23", *g23),
                ("G13", *g13),
            ] {
                fields.push((key.to_owned(), format_pa(value)));
            }
            for (key, value) in [("ν12", *nu12), ("ν23", *nu23), ("ν13", *nu13)] {
                fields.push((key.to_owned(), format_value(value)));
            }
        }
        None => {
            fields.push(("model".to_owned(), "—".to_owned()));
        }
    }
    if let Some(density) = material.density {
        fields.push(("density".to_owned(), format_scaled(density, "kg/m³")));
    }
    if let Some(yield_) = material.yield_strength {
        fields.push(("yield strength".to_owned(), format_pa(yield_)));
    }
    if let Some(ultimate) = material.ultimate_strength {
        fields.push(("ultimate strength".to_owned(), format_pa(ultimate)));
    }
    match &material.conductivity {
        Some(Conductivity::Isotropic(k)) => {
            fields.push(("conductivity".to_owned(), format_scaled(*k, "W/(m·K)")));
        }
        Some(Conductivity::Orthotropic(k)) => {
            fields.push((
                "conductivity".to_owned(),
                format!(
                    "[{}, {}, {}] W/(m·K)",
                    format_value(k[0]),
                    format_value(k[1]),
                    format_value(k[2])
                ),
            ));
        }
        None => {}
    }
    if let Some(specific_heat) = material.specific_heat {
        fields.push((
            "specific heat".to_owned(),
            format_scaled(specific_heat, "J/(kg·K)"),
        ));
    }
    if let Some(emissivity) = material.emissivity {
        fields.push(("emissivity".to_owned(), format_value(emissivity)));
    }

    Ok(render_fields(&material.name, &fields))
}

/// Human label for where a material came from, with the source file path
/// where there is one.
fn source_text(source: MaterialSource, user_file: Option<&Path>) -> String {
    match source {
        MaterialSource::BuiltIn => "built-in (builtin_materials.toml)".to_owned(),
        MaterialSource::User => match user_file {
            Some(path) => format!("user file ({})", path.display()),
            None => "user file".to_owned(),
        },
        MaterialSource::Inline => "inline".to_owned(),
    }
}

// --- rendering & formatting helpers -----------------------------------------

/// Renders `fields` under a bold heading: `  key  value` lines with the key
/// column padded to the widest key.
fn render_fields(name: &str, fields: &[(String, String)]) -> String {
    let width = fields
        .iter()
        .map(|(key, _)| key.chars().count())
        .max()
        .unwrap_or(0);
    let mut lines = vec![style(name).bold().to_string()];
    for (key, value) in fields {
        lines.push(format!(
            "  {}  {value}",
            style(format!("{key:<width$}")).dim()
        ));
    }
    lines.join("\n")
}

/// Renders an aligned plain-text table: a dimmed header row and one row per
/// entry, two spaces between the widest cell of each column (no trailing
/// spaces).
fn render_table<const N: usize>(headers: [&str; N], rows: &[[String; N]]) -> String {
    let widths: [usize; N] = std::array::from_fn(|col| {
        headers[col].chars().count().max(
            rows.iter()
                .map(|row| row[col].chars().count())
                .max()
                .unwrap_or(0),
        )
    });
    let mut lines = Vec::with_capacity(rows.len() + 1);
    // The header is styled *before* padding so the trailing spaces of the
    // last column stay plain (and trimmable) even with colors enabled.
    lines.push(
        headers
            .iter()
            .enumerate()
            .map(|(col, header)| {
                format!(
                    "{}{}",
                    style(header).dim(),
                    " ".repeat(widths[col].saturating_sub(header.chars().count()))
                )
            })
            .collect::<Vec<_>>()
            .join("  ")
            .trim_end()
            .to_owned(),
    );
    for row in rows {
        lines.push(
            row.iter()
                .enumerate()
                .map(|(col, cell)| pad(cell, widths[col]))
                .collect::<Vec<_>>()
                .join("  ")
                .trim_end()
                .to_owned(),
        );
    }
    lines.join("\n")
}

/// `text` padded with trailing spaces to `width`.
fn pad(text: &str, width: usize) -> String {
    format!(
        "{text}{}",
        " ".repeat(width.saturating_sub(text.chars().count()))
    )
}

/// SI-prefix ladder for pressures and moduli (largest first).
const PA_UNITS: [(f64, &str); 4] = [(1e9, "GPa"), (1e6, "MPa"), (1e3, "kPa"), (1.0, "Pa")];

/// Formats a pressure or modulus with the largest fitting SI prefix:
/// `210e9 → "210 GPa"`, `350e6 → "350 MPa"`.
fn format_pa(pa: f64) -> String {
    if !pa.is_finite() {
        return "—".to_owned();
    }
    for &(factor, unit) in &PA_UNITS {
        if pa.abs() >= factor {
            return format_scaled(pa / factor, unit);
        }
    }
    format_scaled(pa, "Pa")
}

/// Formats a value with a unit, up to 4 significant digits.
fn format_scaled(v: f64, unit: &str) -> String {
    format!("{} {unit}", format_value(v))
}

/// Formats a bare number with up to 4 significant digits, trailing zeros
/// trimmed (`0.33 → "0.33"`, `7850 → "7850"`); `—` for non-finite values.
fn format_value(v: f64) -> String {
    if !v.is_finite() {
        return "—".to_owned();
    }
    if v == 0.0 {
        return "0".to_owned();
    }
    let decimals = (3.0 - v.abs().log10().floor()).clamp(0.0, 15.0) as usize;
    let mut text = format!("{v:.decimals$}");
    if text.contains('.') {
        while text.ends_with('0') {
            text.pop();
        }
        if text.ends_with('.') {
            text.pop();
        }
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use fema_core::material::Material;

    #[test]
    fn formats_si_values() {
        assert_eq!(format_pa(210e9), "210 GPa");
        assert_eq!(format_pa(350e6), "350 MPa");
        assert_eq!(format_pa(45e3), "45 kPa");
        assert_eq!(format_pa(1e9), "1 GPa");
        assert_eq!(format_pa(0.0), "0 Pa");
        assert_eq!(format_scaled(7850.0, "kg/m³"), "7850 kg/m³");
        assert_eq!(format_value(0.33), "0.33");
        assert_eq!(format_value(0.3), "0.3");
        assert_eq!(format_value(f64::NAN), "—");
    }

    #[test]
    fn table_lists_builtins_with_sources() {
        let library = MaterialLibrary::load_user(None).unwrap();
        let text = render_table(HEADERS, &list_rows(&library));
        let mut lines = text.lines();

        // The header row comes first and is column-aligned.
        let header = lines.next().unwrap();
        assert!(
            header.contains("name") && header.contains("source") && header.contains("yield"),
            "header row must name the columns: {header}"
        );

        // Steel and StainlessSteel304 are alphabetical neighbors.
        assert!(
            text.contains("Steel") && text.contains("built-in"),
            "the table must list Steel as built-in:\n{text}"
        );
        assert!(text.contains("StainlessSteel304"));
    }

    #[test]
    fn table_lists_user_materials_with_their_source() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material {
                name: "MysteryGoo".to_owned(),
                description: None,
                density: None,
                elastic: Some(Elastic::Isotropic {
                    youngs_modulus: 1e6,
                    poisson_ratio: 0.49,
                }),
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Isotropic(0.5)),
                specific_heat: None,
                emissivity: None,
            },
            MaterialSource::User,
        );

        let text = render_table(HEADERS, &list_rows(&library));
        assert!(
            text.contains("MysteryGoo") && text.contains("user file"),
            "user materials must be labelled 'user file':\n{text}"
        );
        assert!(text.contains("1 MPa"), "1e6 Pa must read 1 MPa:\n{text}");
    }

    #[test]
    fn show_lists_every_field_and_the_source() {
        let library = MaterialLibrary::load_user(None).unwrap();
        let text = show_text(&library, "Steel", None).unwrap();
        for field in [
            "description",
            "source",
            "built-in",
            "isotropic",
            "E",
            "ν",
            "density",
            "yield strength",
            "ultimate strength",
            "conductivity",
            "specific heat",
            "emissivity",
        ] {
            assert!(text.contains(field), "show must list '{field}':\n{text}");
        }
        assert!(
            text.contains("210 GPa"),
            "E must be human-formatted:\n{text}"
        );
    }

    #[test]
    fn show_lists_orthotropic_fields() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material {
                name: "CFRP".to_owned(),
                description: None,
                density: None,
                elastic: Some(Elastic::Orthotropic {
                    e1: 150e9,
                    e2: 10e9,
                    e3: 10e9,
                    g12: 5e9,
                    g23: 3e9,
                    g13: 5e9,
                    nu12: 0.3,
                    nu23: 0.3,
                    nu13: 0.3,
                }),
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Orthotropic([4.0, 2.0, 2.0])),
                specific_heat: None,
                emissivity: None,
            },
            MaterialSource::Inline,
        );

        let text = show_text(&library, "CFRP", None).unwrap();
        for field in ["orthotropic", "E1", "E2", "E3", "G12", "G23", "G13", "ν12"] {
            assert!(text.contains(field), "show must list '{field}':\n{text}");
        }
        assert!(
            text.contains("inline"),
            "inline materials say 'inline':\n{text}"
        );
    }

    #[test]
    fn show_unknown_name_suggests_the_closest_material() {
        let library = MaterialLibrary::load_user(None).unwrap();
        let err = show_text(&library, "Stel", None).unwrap_err();
        assert!(
            matches!(&err, MaterialError::Unknown { suggestion, .. } if suggestion.as_deref() == Some("Steel")),
            "expected a suggestion for 'Stel', got {err:?}"
        );
        assert!(err.to_string().contains("did you mean"));
    }

    #[test]
    fn source_text_carries_the_user_file_path() {
        assert_eq!(
            source_text(
                MaterialSource::User,
                Some(Path::new("/tmp/cfg/fema/materials.toml"))
            ),
            "user file (/tmp/cfg/fema/materials.toml)"
        );
        assert_eq!(source_text(MaterialSource::User, None), "user file");
        assert_eq!(
            source_text(MaterialSource::BuiltIn, None),
            "built-in (builtin_materials.toml)"
        );
    }
}
