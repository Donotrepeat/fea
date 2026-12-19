//! PDF report writer — task M2-16 (contracts §14, decision D5).
//!
//! [`write_pdf`] renders the same [`ReportData`] as [`crate::write_html`]
//! into `<out_dir>/report/report.pdf` through **Typst as a library**:
//!
//! 1. the compile-time-embedded minijinja template [`TEMPLATE`]
//!    (`report.typ.j2`) produces the Typst source;
//! 2. the source is compiled with [`typst_as_lib::TypstEngine`], using the
//!    fonts embedded at compile time via the `typst-kit-embed-fonts` feature
//!    (no runtime font dependency — system font search stays off, so output
//!    is identical on every machine);
//! 3. [`typst_pdf::pdf`] exports the laid-out pages.
//!
//! The intermediate Typst source is **kept** next to the PDF as
//! `<out_dir>/report/report.typ` (like `report/report.html`). It is small,
//! human-readable, and makes bug reports reproducible: running `typst
//! compile report.typ` re-renders the same document.
//!
//! # Rust-first rendering
//!
//! As in the HTML writer, the template receives pre-formatted strings only
//! and contains just loops, `if`s and the `#table` helpers in its preamble.
//! Because the whole document source is generated text, every interpolated
//! value is escaped **once, here in Rust** ([`typ_escape`]) — user strings
//! can never inject Typst markup (`#code`, `$math$`, `@refs`, emphasis, …).
//!
//! # Feature gating
//!
//! Everything Typst-related sits behind the crate's `pdf` cargo feature
//! (default on). Without it [`write_pdf`] returns
//! [`ReportError::Unavailable`]; `write_html` is unaffected.

use std::path::{Path, PathBuf};

use crate::error::ReportError;
use crate::model::ReportData;

/// Writes the PDF report to `<out_dir>/report/report.pdf` (contracts §14)
/// and returns its full path. Also writes the intermediate Typst source
/// `report/report.typ` next to it (kept on purpose — see the module docs).
///
/// All images in [`ReportData::images`] are embedded from their in-memory
/// PNG bytes; no external files are read or referenced.
///
/// # Errors
///
/// [`ReportError::Io`] if the `report/` directory cannot be created or a
/// file cannot be written; [`ReportError::Template`] if template rendering
/// fails (an internal invariant); [`ReportError::Typst`] if Typst rejects
/// the generated source or PDF export fails.
#[cfg(feature = "pdf")]
pub fn write_pdf(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError> {
    let typ = render_typ(data)?;

    let dir = out_dir.join("report");
    std::fs::create_dir_all(&dir).map_err(|source| ReportError::io(&dir, source))?;
    let typ_path = dir.join("report.typ");
    std::fs::write(&typ_path, &typ).map_err(|source| ReportError::io(&typ_path, source))?;
    let pdf_path = dir.join("report.pdf");

    // Fonts: the typst-assets set embedded at compile time (Libertinus
    // Serif, New Computer Modern, DejaVu Sans Mono). System font search is
    // off on purpose: the report must render identically everywhere.
    let builder = typst_as_lib::TypstEngine::builder().search_fonts_with(
        typst_as_lib::typst_kit_options::TypstKitFontOptions::new()
            .include_system_fonts(false)
            .include_embedded_fonts(true),
    );

    // Images: registered as in-memory binaries under fixed names the
    // template references (`img-0.png`, …). The report image file names are
    // pipeline provenance only and never become Typst paths.
    let builder = if data.images.is_empty() {
        builder
    } else {
        let binaries: Vec<(String, Vec<u8>)> = data
            .images
            .iter()
            .enumerate()
            .map(|(i, image)| (format!("img-{i}.png"), image.png.clone()))
            .collect();
        builder.with_static_file_resolver(
            binaries
                .iter()
                .map(|(name, bytes)| (name.as_str(), bytes.as_slice()))
                .collect::<Vec<_>>(),
        )
    };

    let engine = builder.main_file(typ.as_str()).build();
    let warned = engine.compile::<typst_layout::PagedDocument>();
    for warning in &warned.warnings {
        tracing::warn!("typst report warning: {}", warning.message);
    }
    let doc = warned.output.map_err(|err| {
        let message = match &err {
            typst_as_lib::TypstAsLibError::TypstSource(diags) => {
                diagnostics_text(diags.iter().map(|d| d.message.clone()))
            }
            other => other.to_string(),
        };
        ReportError::Typst(message)
    })?;

    let bytes = typst_pdf::pdf(&doc, &typst_pdf::PdfOptions::default()).map_err(|diags| {
        ReportError::Typst(diagnostics_text(diags.iter().map(|d| d.message.clone())))
    })?;

    std::fs::write(&pdf_path, bytes).map_err(|source| ReportError::io(&pdf_path, source))?;
    Ok(pdf_path)
}

/// Feature-off stub (contracts §14: `write_pdf` is behind the `pdf` cargo
/// feature, default on). Builds without any Typst dependency.
#[cfg(not(feature = "pdf"))]
pub fn write_pdf(_data: &ReportData, _out_dir: &Path) -> Result<PathBuf, ReportError> {
    Err(ReportError::Unavailable("built without pdf feature"))
}

/// The Typst report template, embedded at compile time.
#[cfg(feature = "pdf")]
const TEMPLATE: &str = include_str!("templates/report.typ.j2");

/// Template name used with [`minijinja::Environment::add_template`]. The
/// `.typ` extension selects no minijinja auto-escaping (the callback pins it
/// explicitly); escaping happened in Rust instead.
#[cfg(feature = "pdf")]
const TEMPLATE_NAME: &str = "report.typ";

/// Renders [`ReportData`] into the Typst source string.
#[cfg(feature = "pdf")]
fn render_typ(data: &ReportData) -> Result<String, ReportError> {
    use minijinja::{AutoEscape, Environment};

    let mut env = Environment::new();
    // No auto-escaping: every user string was already escaped in Rust
    // (typ_escape) while building the context.
    env.set_auto_escape_callback(|_| AutoEscape::None);
    env.add_template(TEMPLATE_NAME, TEMPLATE)?;
    let template = env.get_template(TEMPLATE_NAME)?;
    Ok(template.render(TypstData::new(data))?)
}

/// Escapes Typst markup special characters in a user-provided string so it
/// is safe to interpolate into generated `.typ` source (which is parsed as
/// Typst *markup*, not code).
///
/// Escaped: `\` (the escape character itself), `#` (code/rule switch),
/// `$` (math), `@` (references), `_` / `*` (emphasis/strong), `~` (shorthand
/// for a non-breaking space), `"` (smart quotes) and `[` / `]` (content
/// blocks — also keeps `Fx [N]`-style headers from nesting blocks), plus
/// `` ` `` (raw/code spans), `%` (comment-like hazard), `<` / `>` (labels)
/// and `/` (term lists and `//` comments).
///
/// Values are interpolated at the *start* of Typst content blocks
/// (`([{{ row.value }}], …)`), where markup shorthands are active even
/// though the value is not at the start of a line: `- `/`+ `/`= ` start
/// list/heading items and `1.`/`1)` start enum items. The leading marker
/// character of such values is escaped so the value is always text.
#[cfg(feature = "pdf")]
fn typ_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    // Leading-position hazards, single pass: a leading `-`/`+`/`=` starts a
    // list/heading item; a leading digit run followed by `.` or `)` (at the
    // position right after the run) starts an enum item.
    let n_digits = s.chars().take_while(char::is_ascii_digit).count();
    for (pos, c) in s.chars().enumerate() {
        let leading_marker = (pos == 0 && matches!(c, '-' | '+' | '='))
            || (n_digits > 0 && pos == n_digits && matches!(c, '.' | ')'));
        let special = matches!(
            c,
            '\\' | '#'
                | '$'
                | '@'
                | '_'
                | '*'
                | '~'
                | '"'
                | '['
                | ']'
                | '`'
                | '%'
                | '<'
                | '>'
                | '/'
        );
        if leading_marker || special {
            out.push('\\');
        }
        out.push(c);
    }
    out
}

/// Joins Typst diagnostic messages into one [`ReportError`] message.
#[cfg(feature = "pdf")]
fn diagnostics_text<I: std::fmt::Display>(messages: impl IntoIterator<Item = I>) -> String {
    let joined = messages
        .into_iter()
        .map(|m| m.to_string())
        .collect::<Vec<_>>();
    if joined.is_empty() {
        "unknown Typst error".to_owned()
    } else {
        joined.join("; ")
    }
}

#[cfg(feature = "pdf")]
use crate::html::{mesh_rows, quality_rows};
#[cfg(feature = "pdf")]
use crate::model::{KeyResult, KeyValueRow, MaterialRow, ReportTable};

/// One report image for the template: the (escaped) caption plus the fixed
/// in-memory file name the PNG bytes were registered under.
#[cfg(feature = "pdf")]
#[derive(serde::Serialize)]
struct TypstImage {
    caption: String,
    file: String,
}

/// One material row for the template (all cells escaped).
#[cfg(feature = "pdf")]
#[derive(serde::Serialize)]
struct TypstMaterial {
    name: String,
    source: String,
    groups: String,
    youngs_modulus: String,
    poisson_ratio: String,
    density: String,
    yield_strength: String,
    conductivity: String,
    properties: Vec<KeyValueRow>,
}

/// One key result for the template (all cells escaped); `status` is fema's
/// fixed `"pass"`/`"fail"` vocabulary (or absent).
#[cfg(feature = "pdf")]
#[derive(serde::Serialize)]
struct TypstKeyResult {
    label: String,
    value: String,
    status: Option<String>,
}

/// One detail table for the template (title, columns and cells escaped).
#[cfg(feature = "pdf")]
#[derive(serde::Serialize)]
struct TypstTable {
    title: String,
    columns: Vec<String>,
    rows: Vec<Vec<String>>,
}

/// The template context: everything pre-escaped and pre-formatted, ready to
/// place. This is the Typst counterpart of the HTML writer's `HtmlData`.
#[cfg(feature = "pdf")]
#[derive(serde::Serialize)]
struct TypstData {
    title: String,
    case_name: String,
    analysis: String,
    analysis_label: String,
    generated_utc: String,
    fema_version: String,
    geometry_file: String,
    mesh: Vec<KeyValueRow>,
    quality: Vec<KeyValueRow>,
    quality_warnings: Vec<String>,
    materials: Vec<TypstMaterial>,
    bcs: Vec<KeyValueRow>,
    loads: Vec<KeyValueRow>,
    key_results: Vec<TypstKeyResult>,
    tables: Vec<TypstTable>,
    images: Vec<TypstImage>,
    verdict: Option<String>,
}

#[cfg(feature = "pdf")]
impl TypstData {
    /// Builds the escaped template context from [`ReportData`].
    fn new(data: &ReportData) -> Self {
        let material = |m: &MaterialRow| TypstMaterial {
            name: typ_escape(&m.name),
            source: typ_escape(&m.source),
            groups: typ_escape(&m.groups),
            youngs_modulus: typ_escape(&m.youngs_modulus),
            poisson_ratio: typ_escape(&m.poisson_ratio),
            density: typ_escape(&m.density),
            yield_strength: typ_escape(&m.yield_strength),
            conductivity: typ_escape(&m.conductivity),
            properties: m
                .properties
                .iter()
                .map(|p| KeyValueRow {
                    key: typ_escape(&p.key),
                    value: typ_escape(&p.value),
                })
                .collect(),
        };
        let key_result = |r: &KeyResult| TypstKeyResult {
            label: typ_escape(&r.label),
            value: typ_escape(&r.value),
            status: r.status.map(|s| s.as_str().to_owned()),
        };
        let table = |t: &ReportTable| TypstTable {
            title: typ_escape(&t.title),
            columns: t.columns.iter().map(|c| typ_escape(c)).collect(),
            rows: t
                .rows
                .iter()
                .map(|row| row.iter().map(|cell| typ_escape(cell)).collect())
                .collect(),
        };

        Self {
            title: typ_escape(&data.title),
            case_name: typ_escape(&data.case_name),
            analysis: typ_escape(&data.analysis),
            analysis_label: typ_escape(&data.analysis_label),
            generated_utc: typ_escape(&data.generated_utc),
            fema_version: typ_escape(&data.fema_version),
            geometry_file: typ_escape(&data.geometry_file),
            mesh: mesh_rows(data.mesh.as_ref())
                .into_iter()
                .map(|r| KeyValueRow {
                    key: typ_escape(&r.key),
                    value: typ_escape(&r.value),
                })
                .collect(),
            quality: quality_rows(data.quality.as_ref())
                .into_iter()
                .map(|r| KeyValueRow {
                    key: typ_escape(&r.key),
                    value: typ_escape(&r.value),
                })
                .collect(),
            quality_warnings: data
                .quality
                .as_ref()
                .map(|q| q.warnings.iter().map(|w| typ_escape(w)).collect())
                .unwrap_or_default(),
            materials: data.materials.iter().map(material).collect(),
            bcs: data
                .bcs
                .iter()
                .map(|r| KeyValueRow {
                    key: typ_escape(&r.key),
                    value: typ_escape(&r.value),
                })
                .collect(),
            loads: data
                .loads
                .iter()
                .map(|r| KeyValueRow {
                    key: typ_escape(&r.key),
                    value: typ_escape(&r.value),
                })
                .collect(),
            key_results: data.key_results.iter().map(key_result).collect(),
            tables: data.tables.iter().map(table).collect(),
            images: data
                .images
                .iter()
                .enumerate()
                .map(|(i, image)| TypstImage {
                    caption: typ_escape(&image.caption),
                    file: format!("img-{i}.png"),
                })
                .collect(),
            verdict: data.verdict.map(|v| v.as_str().to_owned()),
        }
    }
}

#[cfg(test)]
#[cfg(feature = "pdf")]
mod tests {
    use super::*;
    use crate::model::Verdict;
    use crate::raster::ReportImage;
    use fema_post::MeshQualityReport;
    use fema_post::MeshStats;

    /// A tiny deterministic 8×8 RGB PNG encoded with the `png` crate.
    fn tiny_png() -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, 8, 8);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("png header");
            writer
                .write_image_data(&[128u8; 8 * 8 * 3])
                .expect("png data");
        }
        out
    }

    /// A deterministic fixture [`ReportData`] with one image and a long
    /// convergence-history detail table. The table is long enough to push
    /// the layout onto a second A4 page even at the top of the document.
    fn fixture_data() -> ReportData {
        let rows: Vec<Vec<String>> = (1..=60)
            .map(|i| {
                vec![
                    i.to_string(),
                    format!("{:.3e}", i as f64 * 1.234e-7),
                    format!("{:.4}", 0.5 + i as f64 * 0.001),
                ]
            })
            .collect();
        ReportData {
            title: "bracket — Structural static".to_owned(),
            case_name: "bracket".to_owned(),
            analysis: "structural.static".to_owned(),
            analysis_label: "Structural static".to_owned(),
            generated_utc: "2026-01-01T00:00:00+00:00".to_owned(),
            fema_version: "0.1.0".to_owned(),
            geometry_file: "bracket.step".to_owned(),
            mesh: Some(MeshStats {
                n_nodes: 12_345,
                n_elements: 45_678,
                min_quality: Some(0.6),
                avg_quality: Some(0.85),
            }),
            quality: Some(MeshQualityReport {
                n_nodes: 12_345,
                n_tets: 45_678,
                n_boundary_tris: 2_468,
                min_quality: 0.4,
                avg_quality: 0.8,
                min_jacobian_ratio: 0.9,
                histogram: [0; 10],
                n_poor: 0,
                n_inverted: 0,
                worst_elements: Vec::new(),
                warnings: vec!["all qualities fine".to_owned()],
            }),
            materials: vec![crate::MaterialRow {
                name: "steel".to_owned(),
                source: "inline".to_owned(),
                groups: "all".to_owned(),
                youngs_modulus: "210 GPa".to_owned(),
                poisson_ratio: "0.3".to_owned(),
                density: "7850 kg/m³".to_owned(),
                yield_strength: "250 MPa".to_owned(),
                conductivity: "—".to_owned(),
                properties: vec![KeyValueRow {
                    key: "Ultimate strength".to_owned(),
                    value: "400 MPa".to_owned(),
                }],
            }],
            bcs: vec![KeyValueRow {
                key: "Fixed support".to_owned(),
                value: "mount_holes (2 faces)".to_owned(),
            }],
            loads: vec![KeyValueRow {
                key: "Force".to_owned(),
                value: "top_face: (0, 0, \u{2212}500) N".to_owned(),
            }],
            key_results: vec![
                KeyResult {
                    label: "Max displacement".to_owned(),
                    value: "0.01234 mm".to_owned(),
                    status: None,
                },
                KeyResult {
                    label: "Min safety factor".to_owned(),
                    value: "3.125".to_owned(),
                    status: Some(Verdict::Pass),
                },
            ],
            tables: vec![ReportTable {
                title: "Newton convergence history".to_owned(),
                columns: vec![
                    "iteration".to_owned(),
                    "residual [Pa]".to_owned(),
                    "damping".to_owned(),
                ],
                rows,
            }],
            images: vec![ReportImage {
                caption: "von Mises [Pa] — static".to_owned(),
                file_name: "images/static_von_mises.png".to_owned(),
                png: tiny_png(),
            }],
            verdict: Some(Verdict::Pass),
        }
    }

    /// Writes `data` into a temp dir, returning (pdf bytes, typ source,
    /// pdf path, tempdir — keep alive until everything was read).
    fn write_fixture() -> (Vec<u8>, String, PathBuf, tempfile::TempDir) {
        let data = fixture_data();
        let dir = tempfile::tempdir().expect("tempdir");
        let pdf_path = write_pdf(&data, dir.path()).expect("write pdf");
        let pdf = std::fs::read(&pdf_path).expect("read pdf");
        let typ = std::fs::read_to_string(dir.path().join("report").join("report.typ"))
            .expect("read typ");
        (pdf, typ, pdf_path, dir)
    }

    /// Counts `/Type/Page` objects (excluding `/Type/Pages`) by scanning
    /// the raw PDF bytes — the minimal strings-like page count the task
    /// prescribes.
    fn count_pages(pdf: &[u8]) -> usize {
        let needle_pages = b"/Type/Pages";
        let needle_page = b"/Type/Page";
        let mut pages = 0;
        let mut start = 0;
        while let Some(pos) = find(pdf, needle_page, start) {
            if find(pdf, needle_pages, pos) != Some(pos) {
                pages += 1;
            }
            start = pos + needle_page.len();
        }
        pages
    }

    /// First occurrence of `needle` in `haystack` at or after `from`.
    fn find(haystack: &[u8], needle: &[u8], from: usize) -> Option<usize> {
        if from >= haystack.len() {
            return None;
        }
        haystack[from..]
            .windows(needle.len())
            .position(|w| w == needle)
            .map(|p| p + from)
    }

    #[test]
    fn typ_escape_covers_the_special_characters() {
        assert_eq!(typ_escape("plain"), "plain");
        assert_eq!(typ_escape("a#b"), "a\\#b");
        assert_eq!(typ_escape("x$y"), "x\\$y");
        assert_eq!(typ_escape("u@v"), "u\\@v");
        assert_eq!(typ_escape("mount_holes"), "mount\\_holes");
        assert_eq!(typ_escape("a*b"), "a\\*b");
        assert_eq!(typ_escape("a~b"), "a\\~b");
        assert_eq!(typ_escape(r#"a"b"#), "a\\\"b");
        assert_eq!(typ_escape("Fx [N]"), "Fx \\[N\\]");
        assert_eq!(typ_escape(r"a\b"), "a\\\\b");
        assert_eq!(typ_escape("a`b"), "a\\`b");
        // Comment/label hazards, escaped wherever they appear.
        assert_eq!(typ_escape("a%b"), "a\\%b");
        assert_eq!(typ_escape("<label>"), "\\<label\\>");
        assert_eq!(typ_escape("a/b"), "a\\/b");
    }

    #[test]
    fn typ_escape_neutralizes_leading_markup_shorthands() {
        // Values land at the start of Typst content blocks, where these
        // would otherwise start list / heading / enum items.
        assert_eq!(typ_escape("- front"), "\\- front");
        assert_eq!(typ_escape("+ front"), "\\+ front");
        assert_eq!(typ_escape("= front"), "\\= front");
        assert_eq!(typ_escape("1. front"), "1\\. front");
        assert_eq!(typ_escape("12) front"), "12\\) front");
        // Values that merely *contain* digits or start with digits but no
        // enum terminator stay untouched.
        assert_eq!(typ_escape("1.5 mm"), "1\\.5 mm");
        assert_eq!(typ_escape("12 mm"), "12 mm");
        assert_eq!(typ_escape("step 2. done"), "step 2. done");
        assert_eq!(typ_escape(""), "");
    }

    #[test]
    fn writes_pdf_and_keeps_the_typ_intermediate() {
        let (_pdf, _typ, pdf_path, dir) = write_fixture();
        assert_eq!(pdf_path, dir.path().join("report").join("report.pdf"));
        assert!(pdf_path.is_file());
        let typ_path = dir.path().join("report").join("report.typ");
        assert!(typ_path.is_file(), "typ intermediate must be kept");
    }

    #[test]
    fn pdf_starts_with_header_is_sizable_and_has_two_pages() {
        let (pdf, _typ, _path, _dir) = write_fixture();
        assert!(
            pdf.starts_with(b"%PDF-"),
            "PDF must start with the %PDF- header"
        );
        assert!(
            pdf.len() > 20_000,
            "PDF with embedded fonts should exceed 20 KB, got {} bytes",
            pdf.len()
        );
        let pages = count_pages(&pdf);
        assert!(
            pages >= 2,
            "fixture must spill onto a second page, counted {pages}"
        );
    }

    #[test]
    fn typ_intermediate_is_escaped_and_readable() {
        let (_pdf, typ, _path, _dir) = write_fixture();
        // Escaped fixture content: underscores, brackets and the em dash
        // survive; no unescaped `#` from user data (fixture has none).
        assert!(typ.contains("bracket — Structural static"));
        assert!(typ.contains("mount\\_holes"));
        assert!(typ.contains("residual \\[Pa\\]"));
        // The template's own code is present.
        assert!(typ.contains("#let kv-table"));
        assert!(typ.contains("set page("));
        // Images referenced by fixed names.
        assert!(typ.contains("image(\"img-0.png\""));
        // The image bytes are not inlined into the source.
        assert!(!typ.contains("IDAT"));
    }

    #[test]
    fn report_data_with_markdown_like_name_cannot_inject_markup() {
        let mut data = fixture_data();
        data.case_name = "evil#page(numbering: none)".to_owned();
        data.tables[0].title = "x $y$ *strong* @ref [link]".to_owned();
        // Leading markup shorthands: a group name like `-front` at the start
        // of a content block would start a list item; `1.` an enum item;
        // `<x>` a label (silently disappearing); `%%`/`//` comment-like
        // sequences.
        data.geometry_file = "= heading.step".to_owned();
        data.bcs[0].key = "1. fixed support".to_owned();
        data.loads[0].value = "- top_face: (0, 0, \u{2212}500) N".to_owned();
        data.materials[0].name = "<label>".to_owned();
        data.materials[0].groups = "%%comment".to_owned();
        data.images[0].caption = "//comment".to_owned();
        let dir = tempfile::tempdir().expect("tempdir");
        // Must not fail compilation (injection would likely produce a Typst
        // error or silently change the layout).
        let path = write_pdf(&data, dir.path()).expect("write pdf");
        assert!(path.is_file());
        let typ = std::fs::read_to_string(dir.path().join("report").join("report.typ"))
            .expect("read typ");
        assert!(
            typ.contains("evil\\#page(numbering: none)"),
            "user `#` must be escaped in the source"
        );
        assert!(
            typ.contains("x \\$y\\$ \\*strong\\* \\@ref \\[link\\]"),
            "user markup must be escaped in the source"
        );
        assert!(
            typ.contains("\\= heading.step")
                && typ.contains("1\\. fixed support")
                && typ.contains("\\- top\\_face"),
            "leading list/enum/heading markers must be escaped in the source"
        );
        assert!(
            typ.contains("\\<label\\>")
                && typ.contains("\\%\\%comment")
                && typ.contains("\\/\\/comment"),
            "labels and comment-like sequences must be escaped in the source"
        );
    }
}

#[cfg(test)]
#[cfg(not(feature = "pdf"))]
mod tests {
    use super::*;
    use crate::model::ReportData;

    #[test]
    fn write_pdf_is_unavailable_without_the_feature() {
        let data = ReportData {
            title: String::new(),
            case_name: String::new(),
            analysis: String::new(),
            analysis_label: String::new(),
            generated_utc: String::new(),
            fema_version: String::new(),
            geometry_file: String::new(),
            mesh: None,
            quality: None,
            materials: Vec::new(),
            bcs: Vec::new(),
            loads: Vec::new(),
            key_results: Vec::new(),
            tables: Vec::new(),
            images: Vec::new(),
            verdict: None,
        };
        let dir = tempfile::tempdir().expect("tempdir");
        let err = write_pdf(&data, dir.path()).expect_err("must be unavailable");
        assert!(
            err.to_string().contains("built without pdf feature"),
            "unexpected message: {err}"
        );
        assert!(
            !dir.path().join("report").exists(),
            "no report directory may be created"
        );
    }
}
