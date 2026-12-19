//! HTML report writer — task M2-15 (contracts §14).
//!
//! [`write_html`] renders [`ReportData`] through the compile-time-embedded
//! minijinja template [`TEMPLATE`] into a **self-contained**
//! `report/report.html` inside the results directory (contracts §14/§12.4):
//!
//! * every [`ReportImage`] is inlined as a base64 `data:image/png;base64,…`
//!   URI — no external files are written or referenced;
//! * the stylesheet is inline in the template (system fonts, table styling,
//!   green/red pass/fail badges) and print-friendly (`@media print` rules);
//! * there is no JavaScript.
//!
//! # Rust-first rendering
//!
//! The template receives **pre-formatted strings only** and contains just
//! loops and `if`s — all formatting (numbers, units, data URIs, mesh/quality
//! key-value rows) is prepared here in Rust. Everything is escaped:
//! minijinja auto-escaping is on because the template is registered under an
//! `.html` name, so captions or names containing HTML metacharacters cannot
//! inject markup.
//!
//! # Section order
//!
//! Sections appear in the [`ReportData`] field order: header, mesh, mesh
//! quality, materials, boundary conditions, loads, key results (with
//! pass/fail badges), the overall verdict badge, detail tables and images.
//! Empty sections are skipped by the template's `if`s.
//!
//! # Size guard
//!
//! Because images are inlined, the HTML can grow large; the total size is
//! capped with a [`tracing::warn!`] above [`MAX_HTML_BYTES`] (50 MB), not an
//! error — the report is still written.

use std::path::{Path, PathBuf};

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use fema_post::{MeshQualityReport, MeshStats};
use minijinja::{AutoEscape, Environment};
use serde::Serialize;

use crate::error::ReportError;
use crate::model::{KeyResult, KeyValueRow, MaterialRow, ReportData, ReportTable, Verdict};
use crate::raster::ReportImage;

/// The HTML report template, embedded at compile time (no runtime path
/// resolution). Registered under the name `report.html`, which makes
/// minijinja's default auto-escape callback select HTML escaping.
const TEMPLATE: &str = include_str!("templates/report.html.j2");

/// Template name used with [`Environment::add_template`].
const TEMPLATE_NAME: &str = "report.html";

/// Total rendered size above which a warning is emitted (50 MB). Inline
/// base64 images are the usual cause.
const MAX_HTML_BYTES: usize = 50 * 1024 * 1024;

/// Writes the self-contained HTML report to `<out_dir>/report/report.html`
/// (contracts §14; the `report/` directory layout is defined in §12.4) and
/// returns its full path.
///
/// All images in [`ReportData::images`] are inlined as base64 `data:` URIs;
/// no other files are written. The report is deterministic for a given
/// [`ReportData`] (the template only prints what it is given).
///
/// # Errors
///
/// [`ReportError::Io`] if the `report/` directory cannot be created or the
/// file cannot be written; [`ReportError::Template`] if rendering fails
/// (an internal invariant — the template is embedded at compile time).
pub fn write_html(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError> {
    let mut env = Environment::new();
    // Escape everything: every interpolated value is HTML-escaped, so case
    // names, captions and table cells cannot inject markup.
    env.set_auto_escape_callback(|_| AutoEscape::Html);
    env.add_template(TEMPLATE_NAME, TEMPLATE)?;
    let template = env.get_template(TEMPLATE_NAME)?;

    let html = template.render(HtmlData::new(data))?;

    if html.len() > MAX_HTML_BYTES {
        tracing::warn!(
            "HTML report is {:.1} MB (images are inlined as base64); \
             consider fewer result images or smaller image sizes",
            html.len() as f64 / (1024.0 * 1024.0)
        );
    }

    let path = out_dir.join("report").join("report.html");
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|source| ReportError::io(parent, source))?;
    }
    std::fs::write(&path, html).map_err(|source| ReportError::io(&path, source))?;
    Ok(path)
}

/// One inlined image for the template: the PNG bytes replaced by their
/// base64 `data:` URI (the `file_name` stays available as provenance).
#[derive(Serialize)]
struct HtmlImage<'a> {
    caption: &'a str,
    file_name: &'a str,
    /// `data:image/png;base64,…` URI of [`ReportImage::png`].
    data_uri: String,
}

/// The template context: everything pre-formatted, ready to print.
///
/// [`ReportData::images`] is intentionally **not** passed through as-is —
/// the raw PNG byte arrays would be serialized into the template context
/// unused; they become [`HtmlImage::data_uri`] strings instead.
#[derive(Serialize)]
struct HtmlData<'a> {
    title: &'a str,
    case_name: &'a str,
    analysis: &'a str,
    analysis_label: &'a str,
    generated_utc: &'a str,
    fema_version: &'a str,
    geometry_file: &'a str,
    /// Formatted mesh statistics; empty when absent.
    mesh: Vec<KeyValueRow>,
    /// Formatted mesh quality statistics; empty when absent.
    quality: Vec<KeyValueRow>,
    quality_warnings: Vec<&'a str>,
    materials: &'a [MaterialRow],
    bcs: &'a [KeyValueRow],
    loads: &'a [KeyValueRow],
    key_results: &'a [KeyResult],
    tables: &'a [ReportTable],
    images: Vec<HtmlImage<'a>>,
    /// `Some` serializes as `"pass"` / `"fail"`; the template branches on it.
    verdict: Option<Verdict>,
}

impl<'a> HtmlData<'a> {
    /// Prepares the template context from [`ReportData`]: inlines the images
    /// as data URIs and formats the mesh/quality statistics into rows.
    fn new(data: &'a ReportData) -> Self {
        Self {
            title: &data.title,
            case_name: &data.case_name,
            analysis: &data.analysis,
            analysis_label: &data.analysis_label,
            generated_utc: &data.generated_utc,
            fema_version: &data.fema_version,
            geometry_file: &data.geometry_file,
            mesh: mesh_rows(data.mesh.as_ref()),
            quality: quality_rows(data.quality.as_ref()),
            quality_warnings: data
                .quality
                .as_ref()
                .map(|q| q.warnings.iter().map(String::as_str).collect())
                .unwrap_or_default(),
            materials: &data.materials,
            bcs: &data.bcs,
            loads: &data.loads,
            key_results: &data.key_results,
            tables: &data.tables,
            images: data
                .images
                .iter()
                .map(|image| HtmlImage {
                    caption: &image.caption,
                    file_name: &image.file_name,
                    data_uri: data_uri(image),
                })
                .collect(),
            verdict: data.verdict,
        }
    }
}

/// `data:image/png;base64,…` URI of an image's PNG bytes.
fn data_uri(image: &ReportImage) -> String {
    format!("data:image/png;base64,{}", BASE64.encode(&image.png))
}

/// A `key`/`value` presentation row.
fn row(key: &str, value: String) -> KeyValueRow {
    KeyValueRow {
        key: key.to_owned(),
        value,
    }
}

/// Mesh statistics as key/value rows (counts plain, qualities trimmed).
/// Shared with the PDF writer (`pdf.rs`), which formats the same rows.
pub(crate) fn mesh_rows(stats: Option<&MeshStats>) -> Vec<KeyValueRow> {
    let Some(s) = stats else {
        return Vec::new();
    };
    vec![
        row("Nodes", s.n_nodes.to_string()),
        row("Elements", s.n_elements.to_string()),
        row("Min element quality", opt_quality(s.min_quality)),
        row("Average element quality", opt_quality(s.avg_quality)),
    ]
}

/// Mesh quality report as key/value rows.
/// Shared with the PDF writer (`pdf.rs`), which formats the same rows.
pub(crate) fn quality_rows(q: Option<&MeshQualityReport>) -> Vec<KeyValueRow> {
    let Some(q) = q else {
        return Vec::new();
    };
    vec![
        row("Nodes", q.n_nodes.to_string()),
        row("Elements (Tet10)", q.n_tets.to_string()),
        row("Boundary triangles", q.n_boundary_tris.to_string()),
        row("Min element quality", fmt_quality(q.min_quality)),
        row("Average element quality", fmt_quality(q.avg_quality)),
        row("Min Jacobian ratio", fmt_quality(q.min_jacobian_ratio)),
        row("Poor elements", q.n_poor.to_string()),
        row("Inverted elements", q.n_inverted.to_string()),
    ]
}

/// Formats a quality fraction with up to three decimals, trailing zeros
/// trimmed (`0.85` → `"0.85"`); `"—"` for non-finite values.
fn fmt_quality(v: f64) -> String {
    if !v.is_finite() {
        return "—".to_owned();
    }
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_owned()
}

/// [`fmt_quality`] for an optional value; `"—"` when absent.
fn opt_quality(v: Option<f64>) -> String {
    v.map(fmt_quality).unwrap_or_else(|| "—".to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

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

    /// A deterministic fixture [`ReportData`] (fixed timestamp, one reaction
    /// table, a passing safety factor). `with_image` attaches one 8×8 PNG.
    fn fixture_data(with_image: bool) -> ReportData {
        ReportData {
            title: "bracket — Structural static".to_owned(),
            case_name: "bracket".to_owned(),
            analysis: "structural.static".to_owned(),
            analysis_label: "Structural static".to_owned(),
            generated_utc: "2026-01-01T00:00:00+00:00".to_owned(),
            fema_version: "0.1.0".to_owned(),
            geometry_file: "bracket.step".to_owned(),
            mesh: Some(MeshStats {
                n_nodes: 12,
                n_elements: 14,
                min_quality: Some(0.6),
                avg_quality: Some(0.85),
            }),
            quality: None,
            materials: vec![MaterialRow {
                name: "steel".to_owned(),
                source: "inline".to_owned(),
                groups: "all".to_owned(),
                youngs_modulus: "210 GPa".to_owned(),
                poisson_ratio: "0.3".to_owned(),
                density: "7850 kg/m³".to_owned(),
                yield_strength: "250 MPa".to_owned(),
                conductivity: "—".to_owned(),
                properties: Vec::new(),
            }],
            bcs: vec![KeyValueRow {
                key: "Fixed support".to_owned(),
                value: "mount_holes".to_owned(),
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
                title: "Reaction forces and moments".to_owned(),
                columns: vec![
                    "group".to_owned(),
                    "Fx [N]".to_owned(),
                    "Fy [N]".to_owned(),
                    "Fz [N]".to_owned(),
                    "Mx [N·m]".to_owned(),
                    "My [N·m]".to_owned(),
                    "Mz [N·m]".to_owned(),
                ],
                rows: vec![vec![
                    "mount_holes".to_owned(),
                    "0".to_owned(),
                    "0".to_owned(),
                    "500".to_owned(),
                    "0".to_owned(),
                    "0".to_owned(),
                    "0".to_owned(),
                ]],
            }],
            images: if with_image {
                vec![ReportImage {
                    caption: "von Mises [Pa] — static".to_owned(),
                    file_name: "images/static_von_mises.png".to_owned(),
                    png: tiny_png(),
                }]
            } else {
                Vec::new()
            },
            verdict: Some(Verdict::Pass),
        }
    }

    /// Writes `data` into a temp dir and returns the rendered HTML plus the
    /// path `write_html` returned.
    fn render(data: &ReportData) -> (String, std::path::PathBuf) {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = write_html(data, dir.path()).expect("write html");
        let html = std::fs::read_to_string(&path).expect("read html");
        // Keep the dir alive until the file was read.
        dir.close().expect("close tempdir");
        (html, path)
    }

    /// Number of opening tags `<tag>` / `<tag …>` in `html`.
    fn opens(html: &str, tag: &str) -> usize {
        html.matches(&format!("<{tag}>")).count() + html.matches(&format!("<{tag} ")).count()
    }

    /// Asserts that every counted tag has equally many closing tags.
    fn assert_balanced(html: &str) {
        for tag in [
            "html",
            "head",
            "body",
            "header",
            "footer",
            "section",
            "table",
            "thead",
            "tbody",
            "tr",
            "th",
            "td",
            "h1",
            "h2",
            "p",
            "span",
            "figure",
            "figcaption",
            "code",
            "strong",
        ] {
            let closing = html.matches(&format!("</{tag}>")).count();
            assert_eq!(
                opens(html, tag),
                closing,
                "unbalanced <{tag}> tags ({opening} open vs {closing} close)",
                opening = opens(html, tag)
            );
        }
    }

    #[test]
    fn writes_report_html_under_out_dir() {
        let data = fixture_data(true);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = write_html(&data, dir.path()).expect("write html");
        assert_eq!(path, dir.path().join("report").join("report.html"));
        assert!(path.is_file(), "report file must exist at {path:?}");
    }

    #[test]
    fn write_html_error_names_the_output_path() {
        let data = fixture_data(false);
        let dir = tempfile::tempdir().expect("tempdir");
        // A file where the `report` directory must be created makes
        // create_dir_all fail portably (no permission/root assumptions).
        let blocker = dir.path().join("report");
        std::fs::write(&blocker, b"not a directory").expect("write blocker");
        let err = write_html(&data, dir.path()).expect_err("blocked report dir must fail");
        let message = err.to_string();
        assert!(
            message.contains(&blocker.display().to_string()),
            "error must name the blocked report directory: {message}"
        );
    }

    #[test]
    fn html_contains_case_name_image_badges_and_reactions() {
        let data = fixture_data(true);
        let (html, _) = render(&data);
        assert_balanced(&html);

        // Everything before the (single) data URI must carry the textual
        // content: base64 payloads can coincidentally contain any letters,
        // so content assertions check the pre-image part of the document.
        let head = html
            .split("data:image/png;base64,")
            .next()
            .expect("split always yields a first part");
        assert!(head.contains("bracket"), "case name missing");
        assert!(head.contains("Min safety factor"), "key result missing");
        assert!(
            head.contains(r#"<span class="badge pass">pass</span>"#),
            "pass badge missing"
        );
        assert!(
            head.contains(">mount_holes<") && head.contains(">500<"),
            "reactions table rows missing"
        );
        assert!(
            head.contains("2026-01-01T00:00:00+00:00"),
            "timestamp missing"
        );

        // One image, inlined as a base64 data URI.
        assert_eq!(html.matches("data:image/png;base64,").count(), 1);
        assert_eq!(opens(&html, "img"), 1);
    }

    #[test]
    fn html_is_self_contained_and_script_free() {
        let data = fixture_data(true);
        let (html, _) = render(&data);
        assert!(!html.contains("<script"), "no JavaScript allowed");
        assert!(!html.contains("<link"), "no external stylesheets allowed");
        assert!(
            !html.contains(r#"src="images/"#),
            "no external image references allowed"
        );
        // The stylesheet is inline.
        assert!(html.contains("<style>"), "inline CSS missing");
    }

    #[test]
    fn html_escapes_user_data() {
        let mut data = fixture_data(false);
        data.case_name = "evi<bracket<script>".to_owned();
        let (html, _) = render(&data);
        assert!(
            html.contains("evi&lt;bracket&lt;script&gt;"),
            "must be escaped"
        );
        assert!(!html.contains("<script>"), "raw markup must not survive");
    }

    #[test]
    fn empty_report_renders_without_optional_sections() {
        let data = fixture_data(false);
        let (html, _) = render(&data);
        assert_balanced(&html);
        assert_eq!(opens(&html, "img"), 0, "no images in the fixture");
        assert!(
            !html.contains("Boundary heat flows"),
            "detail tables of other kinds must not appear"
        );
    }

    #[test]
    fn fail_verdict_gets_fail_badge() {
        let mut data = fixture_data(false);
        data.verdict = Some(Verdict::Fail);
        data.key_results[1].status = Some(Verdict::Fail);
        let (html, _) = render(&data);
        let head = html.split("data:image/png;base64,").next().unwrap();
        assert!(head.contains(r#"<span class="badge fail">fail</span>"#));
        assert!(!head.contains(r#"class="badge pass""#));
    }

    /// Minimal deterministic report → insta snapshot (no timestamps of its
    /// own: the fixture carries a fixed `generated_utc`; the 8×8 PNG encodes
    /// deterministically).
    #[test]
    fn minimal_report_snapshot() {
        let data = fixture_data(true);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = write_html(&data, dir.path()).expect("write html");
        let html = std::fs::read_to_string(&path).expect("read html");
        dir.close().expect("close tempdir");
        insta::assert_snapshot!(html);
    }

    /// Quality values are formatted in Rust (three decimals, trailing zeros
    /// trimmed), never computed in the template.
    #[test]
    fn quality_rows_are_formatted() {
        assert_eq!(fmt_quality(0.85), "0.85");
        assert_eq!(fmt_quality(0.4), "0.4");
        assert_eq!(fmt_quality(f64::NAN), "—");
        assert_eq!(opt_quality(None), "—");
        assert_eq!(opt_quality(Some(0.12345)), "0.123");
    }
}
