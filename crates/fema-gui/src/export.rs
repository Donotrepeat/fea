//! Viewport and report export — task M4-25.
//!
//! The GUI renders its 3D scene into an offscreen wgpu texture. This module
//! produces clean PNG captures and feeds them into report generation:
//!
//! * [`capture_viewport`] asks the renderer for a **fresh overlay-free**
//!   render of the current scene ([`Renderer::capture_image`]) and encodes it
//!   as an RGBA8 PNG using the `png` crate;
//! * [`capture_viewport_with_watermark`] is the same capture with an optional
//!   case-name + date watermark drawn at the bottom-left in a built-in 5×7
//!   bitmap font (the same style as the M2-13 report rasterizer's legend
//!   font, extended to ASCII letters);
//! * [`use_in_report`] validates the stored case/report request first, then
//!   writes a PNG to `<results>/report/images/viewport_<n>.png` (1-based,
//!   monotonically increasing so existing captures are never overwritten) and
//!   regenerates the report with
//!   [`fema_pipeline::regenerate_report_from_results`]. The report stage reads
//!   explicit `viewport_*.png` files in path order and lets them win over
//!   automatically rasterized contour images (see
//!   `fema_pipeline::report_stage`). A failed `use_in_report` call leaves the
//!   report images directory unchanged (any just-written viewport PNG — and a
//!   newly created empty images directory — is removed).
//!
//! # Overlays are not included
//!
//! Captures render once with the renderer's overlay-free capture flags
//! ([`crate::render::OverlayFlags::capture`]):
//!
//! * egui-drawn overlays — the view cube, the contour legend and the "no 3D
//!   viewport" placeholder — are outside the offscreen texture and therefore
//!   never part of the image;
//! * renderer overlay layers — the hovered-face highlight, the selected-face
//!   highlight (the renderer switches to the scene's selection-neutral
//!   `capture_colors` buffer) and colored line overlays (vector glyphs,
//!   streamlines and the undeformed original wireframe) — are suppressed for
//!   the capture render only. The capture targets a temporary offscreen
//!   target from the last render's camera/view/size, so it never reads a
//!   stale `last_image` frame and never mutates the interactive viewport's
//!   texture, flags or scene buffers.
//!
//! Mesh edges remain part of the 3D view when `view.show_edges` is enabled
//! (they are a display setting, not an interactive overlay).
//!
//! # Row order (no vertical flip)
//!
//! The renderer's readback already produces rows in top-down order and
//! stores them that way in `egui::ColorImage` (documented as "row by row,
//! from top to bottom"), which is also the PNG convention. The viewport shown
//! on screen and the exported PNG therefore have the same orientation; no
//! vertical flip is applied (flipping would turn the exported image upside
//! down relative to the viewport).
//!
//! # Manual smoke checklist (GPU / dialog paths not covered by default tests)
//!
//! The automated capture test is gated behind the `test-wgpu` feature; the
//! native save dialog and the interactive export actions are covered by this
//! manual checklist:
//!
//! 1. Launch the GUI, open a case with results loaded, and select **Results**
//!    in the model tree so the Results property panel (with **Export image…**
//!    and **Use in report**) is visible.
//! 2. Hover a face, select another face so both highlights are visible, enable
//!    vectors/streamlines or **show original**, then rotate the viewport,
//!    click **Export image…**, accept the save dialog and open the PNG. It
//!    must match the 3D view (not upside down), must not contain the view
//!    cube or the contour legend, and must show neither the hover/selection
//!    highlights nor the colored vector/streamline/wireframe overlay lines.
//!    Dismiss the export and confirm the on-screen viewport still shows the
//!    normal interactive overlays unchanged.
//! 3. Enable **Watermark (case name + date)**, export again and verify the
//!    case name and UTC date appear at the bottom-left in the bitmap font.
//! 4. Click **Use in report**. Verify `report/images/viewport_1.png` exists,
//!    the log shows the regenerated report path, and the HTML/PDF report
//!    embeds the viewport image. Click again: `viewport_2.png` is created and
//!    the report embeds both images in path order.
//! 5. Click **Use in report** on a results directory whose stored case has an
//!    empty `[output] report` list (or with a read-only/failing report target):
//!    the app logs a clear error and `report/images/` contains no new
//!    `viewport_*.png` file.
//! 6. Click **Use in report** without loaded results (button is disabled) or
//!    on a machine without a GPU renderer: the app logs a clear error without
//!    crashing.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use fema_core::LoadedCase;
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_pipeline::ReportRegeneration;
use fema_post::ResultsDir;
use tracing::warn;

use crate::render::Renderer;
use crate::state::AppState;

/// Pending viewport export action requested by the Results panel and handled
/// by the app shell after the current frame has rendered (M4-25).
///
/// Publicly re-exported as [`crate::state::ExportAction`] (contracts §16),
/// as well as at the crate root and in [`crate::export`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportAction {
    /// Open a save dialog and write the current viewport as a PNG.
    SaveImage,
    /// Write the viewport PNG into `<results>/report/images/` and regenerate
    /// the report.
    UseInReport,
}

/// Captures the current viewport as an overlay-free PNG (no watermark).
///
/// The renderer performs a fresh capture render of the currently uploaded
/// scene with hover/selection highlights and colored line overlays
/// suppressed (see [`Renderer::capture_image`]), so the result never contains
/// a stale frame or interactive overlays. The returned bytes are a complete
/// RGBA8 PNG encoded with the `png` crate. Rows keep the renderer's top-down
/// order (the same orientation the viewport displays on screen).
///
/// # Errors
/// Returns an error when the renderer has not produced a frame yet (no
/// capture camera/view size is available), when the GPU capture render or
/// readback fails, when the frame is empty, or when PNG encoding fails.
pub fn capture_viewport(renderer: &Renderer) -> Result<Vec<u8>, anyhow::Error> {
    capture_viewport_with_watermark(renderer, None)
}

/// Captures the current viewport as an overlay-free PNG, optionally drawing
/// `watermark` at the bottom-left in a built-in 5×7 bitmap font (M4-25).
///
/// `watermark` is plain text (the GUI passes `<case name>  <YYYY-MM-DD>`);
/// lowercase ASCII is rendered uppercase, unsupported characters become `?`,
/// and text too long for the image is truncated. `None` or an empty string
/// produces the same clean capture as [`capture_viewport`].
///
/// # Errors
/// Same as [`capture_viewport`].
pub fn capture_viewport_with_watermark(
    renderer: &Renderer,
    watermark: Option<&str>,
) -> Result<Vec<u8>, anyhow::Error> {
    let image = renderer.capture_image()?;
    let width = u32::try_from(image.size[0])
        .map_err(|_| anyhow::anyhow!("viewport width {} exceeds u32", image.size[0]))?;
    let height = u32::try_from(image.size[1])
        .map_err(|_| anyhow::anyhow!("viewport height {} exceeds u32", image.size[1]))?;
    if width == 0 || height == 0 {
        anyhow::bail!(
            "the viewport image is empty ({width}×{height}); resize the window and try again"
        );
    }
    let mut rgba = rgba_bytes_from_color_image(&image);
    if let Some(text) = watermark
        && !text.is_empty()
    {
        draw_watermark_rgba(&mut rgba, width, height, text);
    }
    encode_rgba_png(width, height, &rgba)
}

/// Writes `png` into `<results_dir>/report/images/viewport_<n>.png` (1-based,
/// next unused numeric index) and regenerates the report from the formats in
/// the stored `case.toml`.
///
/// The stored case is validated and its `[output] report` list checked
/// **before** anything is written under `report/images/`, so a missing or
/// invalid `case.toml` and an empty report list fail without touching the
/// images directory. If writing the PNG or regenerating the report fails
/// afterwards, the just-written viewport PNG (and a newly created empty
/// `report/images/` directory) is removed: a failed call leaves the images
/// directory unchanged, so no orphan `viewport_<n>.png` appears in a later
/// report.
///
/// The report stage scans `report/images/viewport_*.png`, embeds them in path
/// order and updates `manifest.report_files`; see
/// [`fema_pipeline::regenerate_report_from_results`]. The regenerated report
/// path is returned: `report/report.html` when it was written, otherwise the
/// first report file produced (for example a PDF-only case). Tolerated PDF
/// failures are handled by the report stage: as long as another requested
/// report format was written (for example `report.html`), the viewport image
/// is kept and the generated report path is returned.
///
/// `state` supplies the tool paths used by the silent [`RunContext`] (the
/// report stage does not invoke external tools, but building a context
/// without probing the host keeps the function hermetic).
///
/// # Errors
/// Returns an error if `png` is empty, `results_dir` cannot be opened, the
/// stored `case.toml` is missing/invalid, `[output] report` is empty, the
/// image directory/file cannot be created or written, report regeneration
/// fails, or the report stage produced no report file. On any failure after
/// the PNG was written, the viewport PNG (and a newly created images
/// directory) is cleaned up.
pub fn use_in_report(
    results_dir: &Path,
    png: &[u8],
    state: &AppState,
) -> Result<PathBuf, anyhow::Error> {
    // The synchronous path stays silent and uncancellable (it runs to
    // completion inside one call); the background Report job passes its own
    // sink and cancellation token through [`use_in_report_with_context`].
    let ctx = RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: state.tools.clone(),
    };
    use_in_report_with_context(results_dir, png, &ctx)
}

/// [`use_in_report`] with an explicit [`RunContext`]: the background
/// `JobKind::Report` job ("Use in report", M4-25) runs this on its worker
/// thread with the job system's progress sink and cancellation token, so the
/// (potentially slow, Typst-rendering) report stage streams progress into
/// the log panel and cancels cooperatively instead of freezing the UI.
///
/// # Errors
/// Same as [`use_in_report`].
pub fn use_in_report_with_context(
    results_dir: &Path,
    png: &[u8],
    ctx: &RunContext,
) -> Result<PathBuf, anyhow::Error> {
    if png.is_empty() {
        anyhow::bail!(
            "refusing to write an empty viewport image into report under {}",
            results_dir.display()
        );
    }
    let results = ResultsDir::open(results_dir).map_err(|err| {
        anyhow::anyhow!("opening results directory {}: {err}", results_dir.display())
    })?;
    let case_path = results.path("case.toml");
    let stored = LoadedCase::load(&case_path).map_err(|err| {
        anyhow::anyhow!(
            "reading stored case {} for report regeneration: {err}",
            case_path.display()
        )
    })?;
    let formats = fema_pipeline::report_formats(&stored.case, None);
    if formats.is_empty() {
        anyhow::bail!(
            "refusing to write a viewport image for '{}': the stored case {} has an \
             empty [output] report list",
            stored.case.case.name,
            case_path.display()
        );
    }

    let images_dir = results.path("report/images");
    let images_dir_existed = images_dir.exists();
    let mut written_path: Option<PathBuf> = None;
    let outcome = (|| -> Result<PathBuf, anyhow::Error> {
        std::fs::create_dir_all(&images_dir).map_err(|err| {
            anyhow::anyhow!(
                "creating report image directory {}: {err}",
                images_dir.display()
            )
        })?;
        let index = next_viewport_index(&images_dir).map_err(|err| {
            anyhow::anyhow!(
                "finding the next viewport image name in {}: {err}",
                images_dir.display()
            )
        })?;
        let path = images_dir.join(format!("viewport_{index}.png"));
        written_path = Some(path.clone());
        std::fs::write(&path, png)
            .map_err(|err| anyhow::anyhow!("writing viewport image {}: {err}", path.display()))?;

        let ReportRegeneration { formats, written } =
            fema_pipeline::regenerate_report_from_results(results_dir, None, ctx).map_err(
                |err| {
                    anyhow::anyhow!(
                        "regenerating the report for '{}' under {} failed (viewport image {} was not kept): {err}",
                        stored.case.case.name,
                        results_dir.display(),
                        path.display()
                    )
                },
            )?;
        if let Some(html) = written
            .iter()
            .find(|path| path.file_name().and_then(|name| name.to_str()) == Some("report.html"))
        {
            return Ok(html.clone());
        }
        if let Some(first) = written.first() {
            return Ok(first.clone());
        }
        if formats.is_empty() {
            anyhow::bail!(
                "no report was regenerated: the stored case {} has an empty \
                 [output] report list",
                case_path.display()
            );
        }
        anyhow::bail!(
            "the report stage wrote no report files for '{}' under {} \
             (viewport image {} was not kept)",
            stored.case.case.name,
            results_dir.display(),
            path.display()
        );
    })();
    if outcome.is_err() {
        cleanup_failed_viewport_write(written_path.as_deref(), &images_dir, images_dir_existed);
    }
    outcome
}

/// Removes a viewport PNG written by a failed [`use_in_report`] call and, if
/// this call created `images_dir`, removes the now-empty directory so a failed
/// call leaves the report images directory unchanged. Cleanup failures are
/// logged and do not mask the original error.
fn cleanup_failed_viewport_write(path: Option<&Path>, images_dir: &Path, images_dir_existed: bool) {
    if let Some(path) = path
        && let Err(err) = std::fs::remove_file(path)
        && err.kind() != std::io::ErrorKind::NotFound
    {
        warn!(
            path = %path.display(),
            error = %err,
            "failed to remove viewport image after a failed report action"
        );
    }
    if !images_dir_existed
        && let Err(err) = std::fs::remove_dir(images_dir)
        && !matches!(
            err.kind(),
            std::io::ErrorKind::NotFound | std::io::ErrorKind::DirectoryNotEmpty
        )
    {
        warn!(
            path = %images_dir.display(),
            error = %err,
            "failed to remove newly created report image directory after a failed report action"
        );
    }
}

/// Builds the default save-dialog file name for a viewport export
/// (`<sanitized-case-name>_viewport.png`, or `viewport.png` when the case name
/// has no ASCII alphanumerics).
pub(crate) fn default_png_file_name(case_name: &str) -> String {
    let mut stem = String::new();
    for ch in case_name.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '-' | '_') {
            stem.push(ch);
        } else {
            stem.push('_');
        }
    }
    let trimmed = stem.trim_matches('_');
    if trimmed.is_empty() {
        "viewport.png".to_owned()
    } else {
        format!("{trimmed}_viewport.png")
    }
}

/// Converts an `egui::ColorImage` into tightly packed RGBA8 bytes in the
/// image's top-down row order.
fn rgba_bytes_from_color_image(image: &egui::ColorImage) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(image.pixels.len() * 4);
    for pixel in &image.pixels {
        bytes.extend_from_slice(&pixel.to_array());
    }
    bytes
}

/// Encodes top-down RGBA8 bytes as an 8-bit RGBA PNG.
fn encode_rgba_png(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>, anyhow::Error> {
    if width == 0 || height == 0 {
        anyhow::bail!("cannot encode an empty {width}×{height} PNG");
    }
    let expected = usize::try_from(width)
        .ok()
        .and_then(|w| usize::try_from(height).ok().and_then(|h| w.checked_mul(h)))
        .and_then(|pixels| pixels.checked_mul(4));
    if expected != Some(rgba.len()) {
        anyhow::bail!(
            "invalid RGBA buffer for {width}×{height} image: got {} bytes",
            rgba.len()
        );
    }
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|err| anyhow::anyhow!("encoding viewport PNG header: {err}"))?;
        writer
            .write_image_data(rgba)
            .map_err(|err| anyhow::anyhow!("encoding viewport PNG data: {err}"))?;
    }
    Ok(out)
}

/// Finds the next 1-based numeric `viewport_<n>.png` index in `images_dir`.
/// Non-matching names (including `viewport_foo.png`) are ignored; a missing
/// directory yields `1`.
fn next_viewport_index(images_dir: &Path) -> std::io::Result<u64> {
    let entries = match std::fs::read_dir(images_dir) {
        Ok(entries) => entries,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(1),
        Err(err) => return Err(err),
    };
    let mut max = 0_u64;
    for entry in entries {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        let Some(number) = name
            .strip_prefix("viewport_")
            .and_then(|rest| rest.strip_suffix(".png"))
        else {
            continue;
        };
        if number.is_empty() || !number.bytes().all(|byte| byte.is_ascii_digit()) {
            continue;
        }
        if let Ok(value) = number.parse::<u64>() {
            max = max.max(value);
        }
    }
    max.checked_add(1).ok_or_else(|| {
        std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "viewport image index overflow",
        )
    })
}

/// Blends one RGB pixel with `color` at `alpha` (0..=255), setting the pixel
/// opaque. Out-of-bounds coordinates are ignored.
fn blend_pixel(
    rgba: &mut [u8],
    width: u32,
    height: u32,
    x: u32,
    y: u32,
    color: [u8; 3],
    alpha: u8,
) {
    if x >= width || y >= height {
        return;
    }
    let offset = (y as usize * width as usize + x as usize) * 4;
    let Some(pixel) = rgba.get_mut(offset..offset + 4) else {
        return;
    };
    let a = u16::from(alpha);
    let inverse = 255 - a;
    for (channel, &target) in color.iter().enumerate() {
        let blended = (u16::from(pixel[channel]) * inverse + u16::from(target) * a + 127) / 255;
        pixel[channel] = blended as u8;
    }
    pixel[3] = 255;
}

/// Draws `text` at the bottom-left of an RGBA8 image using a 5×7 bitmap font
/// (uppercase ASCII letters, digits and common punctuation) over a dark
/// semi-transparent backing box. Text is truncated to fit the image width;
/// images smaller than one glyph are left untouched.
fn draw_watermark_rgba(rgba: &mut [u8], width: u32, height: u32, text: &str) {
    if width == 0 || height == 0 || text.is_empty() {
        return;
    }
    let expected = usize::try_from(width)
        .ok()
        .and_then(|w| usize::try_from(height).ok().and_then(|h| w.checked_mul(h)))
        .and_then(|pixels| pixels.checked_mul(4));
    if expected != Some(rgba.len()) {
        return;
    }
    let scale = if height >= 360 {
        3
    } else if height >= 180 {
        2
    } else {
        1
    };
    let pad = 2 * scale;
    let advance = 6 * scale;
    let max_chars = width.saturating_sub(2 * pad) / advance;
    let max_chars = usize::try_from(max_chars).unwrap_or(usize::MAX);
    let chars: Vec<char> = text.chars().take(max_chars).collect();
    if chars.is_empty() {
        return;
    }
    let text_width = (chars.len() as u32) * advance - scale;
    let box_width = (text_width + 2 * pad).min(width);
    let box_height = (7 * scale + 2 * pad).min(height);
    let x0 = pad.min(width.saturating_sub(box_width));
    let y0 = height.saturating_sub(box_height + pad);
    for y in y0..y0 + box_height {
        for x in x0..x0 + box_width {
            blend_pixel(rgba, width, height, x, y, [24, 27, 34], 170);
        }
    }
    let mut x = x0 + pad;
    let y = y0 + pad;
    for ch in chars {
        let rows = glyph(ch)
            .or_else(|| glyph(ch.to_ascii_uppercase()))
            .or_else(|| glyph('?'))
            .unwrap_or([0; 7]);
        for (row, &bits) in rows.iter().enumerate() {
            for col in 0..5_u32 {
                if bits & (1 << (4 - col)) != 0 {
                    for dy in 0..scale {
                        for dx in 0..scale {
                            blend_pixel(
                                rgba,
                                width,
                                height,
                                x + col * scale + dx,
                                y + row as u32 * scale + dy,
                                [244, 246, 250],
                                255,
                            );
                        }
                    }
                }
            }
        }
        x += advance;
    }
}

/// 5×7 bitmap font rows (bit 4 = leftmost column): uppercase ASCII letters,
/// digits and punctuation, in the same style as the M2-13 report legend font.
fn glyph(ch: char) -> Option<[u8; 7]> {
    Some(match ch {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1E, 0x01, 0x0E, 0x01, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        ' ' => [0, 0, 0, 0, 0, 0, 0],
        '.' => [0, 0, 0, 0, 0, 0x0C, 0x0C],
        ',' => [0, 0, 0, 0, 0x0C, 0x04, 0x08],
        '-' => [0, 0, 0, 0x1F, 0, 0, 0],
        '_' => [0, 0, 0, 0, 0, 0, 0x1F],
        '+' => [0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        ':' => [0, 0x0C, 0x0C, 0, 0x0C, 0x0C, 0],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '\'' => [0x04, 0x04, 0x08, 0, 0, 0, 0],
        '?' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0, 0x04],
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    /// Decodes an RGBA8 PNG back into `(width, height, rgba)`.
    fn decode_rgba(png_bytes: &[u8]) -> (u32, u32, Vec<u8>) {
        let decoder = png::Decoder::new(Cursor::new(png_bytes));
        let mut reader = decoder.read_info().expect("valid png header");
        let mut buf = vec![0; reader.output_buffer_size().expect("buffer size")];
        let info = reader.next_frame(&mut buf).expect("valid png frame");
        assert_eq!(info.color_type, png::ColorType::Rgba);
        assert_eq!(info.bit_depth, png::BitDepth::Eight);
        buf.truncate(info.line_size * info.height as usize);
        (info.width, info.height, buf)
    }

    #[test]
    fn png_encoding_preserves_top_down_rgba_row_order() {
        // 2×2 image: red/green in the top row, blue/white in the bottom row.
        let image = egui::ColorImage::new(
            [2, 2],
            vec![
                egui::Color32::from_rgb(255, 0, 0),
                egui::Color32::from_rgb(0, 255, 0),
                egui::Color32::from_rgb(0, 0, 255),
                egui::Color32::from_rgb(255, 255, 255),
            ],
        );
        let rgba = rgba_bytes_from_color_image(&image);
        assert_eq!(
            rgba,
            vec![
                255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255
            ]
        );
        let png_bytes = encode_rgba_png(2, 2, &rgba).expect("encode png");
        assert_eq!(
            &png_bytes[..8],
            [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A],
            "PNG signature"
        );
        let (width, height, decoded) = decode_rgba(&png_bytes);
        assert_eq!((width, height), (2, 2));
        assert_eq!(
            decoded, rgba,
            "top-down rows must be preserved (no vertical flip)"
        );
    }

    #[test]
    fn png_encoding_rejects_invalid_buffers_and_empty_images() {
        let err = encode_rgba_png(2, 2, &[0; 3]).expect_err("short buffer must fail");
        assert!(err.to_string().contains("invalid RGBA buffer"));
        let err = encode_rgba_png(0, 2, &[]).expect_err("zero width must fail");
        assert!(err.to_string().contains("empty"));
    }

    #[test]
    fn watermark_draws_only_bottom_left_and_handles_tiny_images() {
        let width = 260_u32;
        let height = 60_u32;
        let mut rgba = vec![255_u8; (width * height * 4) as usize];
        draw_watermark_rgba(&mut rgba, width, height, "bracket 2026-12-19");
        let white = [255_u8, 255, 255, 255];
        let mut changed = 0;
        let mut min_x = u32::MAX;
        let mut max_x = 0;
        let mut min_y = u32::MAX;
        let mut max_y = 0;
        for y in 0..height {
            for x in 0..width {
                let offset = (y * width + x) as usize * 4;
                if rgba[offset..offset + 4] != white {
                    changed += 1;
                    min_x = min_x.min(x);
                    max_x = max_x.max(x);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y);
                }
            }
        }
        assert!(changed > 100, "watermark must draw pixels, got {changed}");
        assert!(min_x <= 4, "watermark starts at the left edge: {min_x}");
        assert!(max_x < 150, "watermark stays in the left part: {max_x}");
        assert!(
            min_y > height / 2,
            "watermark sits in the bottom half: {min_y}"
        );
        assert!(max_y < height, "watermark stays inside the image: {max_y}");

        // Tiny images and mismatched buffers are left untouched (no panic).
        let mut tiny = vec![255_u8; 4 * 4 * 4];
        draw_watermark_rgba(&mut tiny, 4, 4, "case");
        assert!(tiny.iter().all(|&byte| byte == 255));
        let mut wrong = vec![255_u8; 7];
        draw_watermark_rgba(&mut wrong, 10, 10, "case");
        assert!(wrong.iter().all(|&byte| byte == 255));
    }

    #[test]
    fn next_viewport_index_uses_highest_numeric_suffix_plus_one() {
        let dir = tempfile::tempdir().expect("tempdir");
        assert_eq!(next_viewport_index(dir.path()).expect("missing is 1"), 1);
        std::fs::write(dir.path().join("viewport_1.png"), b"a").expect("write");
        std::fs::write(dir.path().join("viewport_7.png"), b"b").expect("write");
        std::fs::write(dir.path().join("viewport_foo.png"), b"c").expect("write");
        std::fs::write(dir.path().join("viewport_9.png.tmp"), b"d").expect("write");
        std::fs::write(dir.path().join("other_99.png"), b"e").expect("write");
        assert_eq!(next_viewport_index(dir.path()).expect("next is 8"), 8);
    }

    #[test]
    fn default_png_file_name_sanitizes_case_names() {
        assert_eq!(default_png_file_name("bracket"), "bracket_viewport.png");
        assert_eq!(
            default_png_file_name("Bracket v2/rev A"),
            "Bracket_v2_rev_A_viewport.png"
        );
        assert_eq!(default_png_file_name("  /  "), "viewport.png");
    }

    #[test]
    fn export_action_values_are_distinct() {
        assert_ne!(ExportAction::SaveImage, ExportAction::UseInReport);
    }

    /// A camera-facing quad in the YZ plane at x = 0 (CCW from +X), colored
    /// red, for the GPU capture smoke test.
    #[cfg(feature = "test-wgpu")]
    fn quad_scene() -> crate::render::SceneData {
        use crate::render::SceneData;
        let positions = vec![
            [0.0, -1.0, -1.0],
            [0.0, 1.0, -1.0],
            [0.0, 1.0, 1.0],
            [0.0, -1.0, 1.0],
        ];
        let indices = vec![0, 1, 2, 0, 2, 3];
        let normals = crate::render::smooth_normals(&positions, &indices);
        SceneData {
            positions,
            normals,
            colors: vec![[1.0, 0.0, 0.0]; 4],
            capture_colors: None,
            indices,
            line_positions: Vec::new(),
            line_indices: Vec::new(),
            line_color: [0.0, 0.0, 0.0],
            face_ranges: std::collections::BTreeMap::new(),
            bounds: fema_core::math::Aabb {
                min: [0.0, -1.0, -1.0],
                max: [0.0, 1.0, 1.0],
            },
        }
    }

    /// GPU smoke test: render a red quad offscreen, capture it as PNG and
    /// verify the signature, dimensions, non-flat pixels and watermark.
    ///
    /// Gated behind `--features test-wgpu` (off by default): needs a working
    /// wgpu backend. On Mesa/llvmpipe run with `WGPU_BACKEND=gl`.
    #[test]
    #[cfg(feature = "test-wgpu")]
    fn capture_viewport_encodes_rendered_frame_as_png() {
        use crate::camera::Camera;
        use crate::render::RendererArgs;
        use crate::state::ViewSettings;

        let args = match std::env::var("WGPU_BACKEND").as_deref() {
            Ok("gl") | Ok("gles") => RendererArgs::gl(),
            Ok("vulkan") => RendererArgs::with_backends(eframe::egui_wgpu::wgpu::Backends::VULKAN),
            _ => RendererArgs::default(),
        };
        let mut renderer = Renderer::new(args).unwrap_or_else(|err| {
            panic!("test-wgpu needs a working wgpu backend (try WGPU_BACKEND=gl): {err}")
        });
        renderer.upload(&quad_scene());
        let ctx = egui::Context::default();
        let camera = Camera {
            target: glam::Vec3::ZERO,
            distance: 3.0,
            azimuth: 0.0,
            elevation: 0.0,
            ..Camera::default()
        };
        let view = ViewSettings::default();
        let size = [64_u32, 64];
        renderer
            .render(&ctx, &camera, &view, size)
            .expect("offscreen render must succeed");

        let png_bytes = capture_viewport(&renderer).expect("capture renderer frame");
        let (width, height, rgba) = decode_rgba(&png_bytes);
        assert_eq!((width, height), (64, 64));
        let background = [
            (crate::render::BACKGROUND[0] * 255.0) as u8,
            (crate::render::BACKGROUND[1] * 255.0) as u8,
            (crate::render::BACKGROUND[2] * 255.0) as u8,
        ];
        let red = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[0] > 120 && px[0] > 2 * px[1] && px[0] > 2 * px[2])
            .count();
        assert!(red > 100, "the red quad must be visible, got {red} pixels");
        let non_background = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[0].abs_diff(background[0]) > 8 || px[1].abs_diff(background[1]) > 8)
            .count();
        assert!(non_background > 100);

        let watermarked = capture_viewport_with_watermark(&renderer, Some("case 2026-12-19"))
            .expect("watermarked capture");
        assert_ne!(
            watermarked, png_bytes,
            "watermark must change the exported image bytes"
        );
        let (_, _, marked_rgba) = decode_rgba(&watermarked);
        assert_ne!(marked_rgba, rgba);
    }

    /// GPU test for W14-4/M4-25: `capture_viewport` performs a fresh render
    /// with overlay flags (no hover/selection/colored-line overlays), sees
    /// scene uploads made after the last interactive render, and leaves the
    /// interactive renderer state (last image, overlays) untouched.
    #[test]
    #[cfg(feature = "test-wgpu")]
    fn capture_viewport_suppresses_overlays_and_refreshes_scene() {
        use crate::camera::Camera;
        use crate::glyphs::GlyphData;
        use crate::render::{HoverOverlay, MeshVertex, RendererArgs};
        use crate::state::ViewSettings;

        let args = match std::env::var("WGPU_BACKEND").as_deref() {
            Ok("gl") | Ok("gles") => RendererArgs::gl(),
            Ok("vulkan") => RendererArgs::with_backends(eframe::egui_wgpu::wgpu::Backends::VULKAN),
            _ => RendererArgs::default(),
        };
        let mut renderer = Renderer::new(args).unwrap_or_else(|err| {
            panic!("test-wgpu needs a working wgpu backend (try WGPU_BACKEND=gl): {err}")
        });

        let mut scene = quad_scene();
        scene.colors = vec![[1.0, 0.0, 0.0]; 4];
        scene.capture_colors = Some(vec![[0.0, 1.0, 0.0]; 4]);
        renderer.upload(&scene);

        // Blue hover overlay slightly in front of the quad (visible in normal renders).
        let hover_vertices: Vec<MeshVertex> = scene
            .positions
            .iter()
            .zip(&scene.normals)
            .map(|(&position, &normal)| MeshVertex {
                position: [position[0] + 0.02, position[1], position[2]],
                normal,
                color: [0.0, 0.0, 1.0],
            })
            .collect();
        let hover = HoverOverlay {
            face: 1,
            vertices: hover_vertices,
            indices: scene.indices.clone(),
        };
        renderer.set_hover(Some(&hover));

        // Blue colored line overlay across the quad.
        let overlay_lines = GlyphData {
            line_vertices: vec![
                [0.04, -0.8, -0.8],
                [0.04, 0.8, 0.8],
                [0.04, -0.8, 0.8],
                [0.04, 0.8, -0.8],
            ],
            colors: vec![[0, 0, 255]; 4],
            indices: vec![0, 1, 2, 3],
        };
        renderer.set_overlay_lines(Some(&overlay_lines));

        let ctx = egui::Context::default();
        let camera = Camera {
            target: glam::Vec3::ZERO,
            distance: 3.0,
            azimuth: 0.0,
            elevation: 0.0,
            ..Camera::default()
        };
        let view = ViewSettings::default();
        let size = [64_u32, 64];
        renderer
            .render(&ctx, &camera, &view, size)
            .expect("interactive render must succeed");
        let last_normal = renderer.last_image().expect("last image").clone();
        let normal_rgba: Vec<u8> = last_normal
            .pixels
            .iter()
            .flat_map(egui::Color32::to_array)
            .collect();
        let blue = |rgba: &[u8]| {
            rgba.as_chunks::<4>()
                .0
                .iter()
                .filter(|px| px[2] > 120 && px[2] > 2 * px[0] && px[2] > 2 * px[1])
                .count()
        };
        assert!(
            blue(&normal_rgba) > 100,
            "interactive render must show the blue hover/line overlays"
        );

        // Fresh capture: selection-neutral green quad, no blue overlays.
        let png_bytes = capture_viewport(&renderer).expect("overlay-free capture");
        let (_, _, captured) = decode_rgba(&png_bytes);
        let green = captured
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[1] > 120 && px[1] > 2 * px[0] && px[1] > 2 * px[2])
            .count();
        assert!(
            green > 100,
            "capture must use selection-neutral capture colors, got {green} green pixels"
        );
        assert_eq!(
            blue(&captured),
            0,
            "capture must not contain hover or colored line overlays"
        );
        assert_eq!(
            renderer.last_image().expect("last image").pixels,
            last_normal.pixels,
            "capture must not overwrite the interactive last_image"
        );

        // Upload a new scene without an intervening interactive render: the
        // capture must re-render the current buffers (magenta neutral colors)
        // rather than returning the stale last_image.
        let mut refreshed = scene;
        refreshed.capture_colors = Some(vec![[1.0, 0.0, 1.0]; 4]);
        renderer.upload(&refreshed);
        let png_bytes = capture_viewport(&renderer).expect("fresh capture after upload");
        let (_, _, captured) = decode_rgba(&png_bytes);
        let magenta = captured
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[0] > 100 && px[2] > 100 && px[0] > 2 * px[1] && px[2] > 2 * px[1])
            .count();
        assert!(
            magenta > 100,
            "capture must re-render the current scene, got {magenta} magenta pixels"
        );
        assert_eq!(
            blue(&captured),
            0,
            "refreshed capture must still suppress overlays"
        );

        // The next interactive render still draws the preserved overlays.
        renderer
            .render(&ctx, &camera, &view, size)
            .expect("interactive render after captures");
        let after_rgba: Vec<u8> = renderer
            .last_image()
            .expect("last image")
            .pixels
            .iter()
            .flat_map(egui::Color32::to_array)
            .collect();
        assert!(
            blue(&after_rgba) > 100,
            "capture must not permanently disable the interactive overlays"
        );
    }

    #[test]
    fn use_in_report_rejects_empty_png_and_missing_results_dir() {
        let state = AppState::for_tests();
        let dir = tempfile::tempdir().expect("tempdir");
        let err = use_in_report(dir.path(), &[], &state).expect_err("empty png must fail");
        assert!(err.to_string().contains("empty viewport image"));

        let missing = dir.path().join("missing.results");
        let err = use_in_report(&missing, b"png", &state).expect_err("missing dir must fail");
        let message = err.to_string();
        assert!(
            message.contains("missing.results"),
            "unexpected error: {message}"
        );
    }
}
