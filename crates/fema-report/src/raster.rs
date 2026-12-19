//! Software report rasterizer — task M2-13 (contracts §14, decision D6).
//!
//! [`render_images`] renders contour plots of result fields onto the skin of
//! the result mesh as PNG images: a small deterministic CPU rasterizer
//! (painter of one, z-buffered, orthographic) with per-vertex barycentric
//! color interpolation, headlight shading and a color legend with tick labels
//! drawn with a built-in 5×7 bitmap font. No GPU, no text crates, fully
//! headless: the same [`ResultSet`] and [`ImageOptions`] always produce
//! byte-identical PNGs.
//!
//! # Image layout
//!
//! One [`ReportImage`] per (step × chosen field): the selected views
//! ([`VIEW_ISO`], [`VIEW_X_FRONT`], [`VIEW_Z_TOP`]) are laid out side by side
//! as equal-width panels filling `width − legend` pixels, and a vertical
//! color legend (colormap bar + 10 ticks with min/max labels) occupies the
//! right edge. Background is white.
//!
//! # Field and step selection
//!
//! * structural static — [`fema_post::VON_MISES`] on the **last** step;
//! * structural modal — [`fema_post::MODE_SHAPE`] magnitude for **each** mode;
//! * thermal — [`fema_post::TEMPERATURE`] per snapshot, capped at
//!   [`MAX_SNAPSHOTS`] images evenly spaced over the steps;
//! * CFD — [`fema_post::PRESSURE`] and [`fema_post::VELOCITY`] per step,
//!   steps likewise capped at [`MAX_SNAPSHOTS`].
//!
//! Steps without the selected field are skipped silently; a result set with
//! no usable fields yields **zero** images, never an error and never a panic.
//!
//! # Deformation
//!
//! When a nodal displacement-like field exists ([`fema_post::DISPLACEMENT`]
//! for static, [`fema_post::MODE_SHAPE`] for modal), a second image per
//! (step × field) is rendered on the deformed skin `x + s·u`.
//! [`ImageOptions::deformed_scale`] sets the literal scale factor; `None`
//! picks an automatic scale that deforms the model by 10 % of its bounding
//! box diagonal at maximum displacement.
//!
//! # Camera convention (shared with the GUI, decision D6)
//!
//! All cameras are **orthographic**, orbiting `target` = center of the
//! (possibly deformed) skin bounding box. A view is fully described by the
//! unit direction `dir` from the target toward the eye plus an `up` vector,
//! with the look-at basis `forward = −dir`, `right = normalize(forward ×
//! up)`, `true_up = right × forward` (gluLookAt convention). Screen right is
//! `right`, screen up is `true_up` (screen *y* grows downward). The fit
//! radius is `0.5 · bbox_diagonal · 1.15` mapped onto the smaller panel
//! dimension:
//!
//! | view          | dir            | up |
//! |---------------|----------------|----|
//! | [`VIEW_ISO`]  | `(+1,+1,+1)/√3` | `+z` |
//! | [`VIEW_X_FRONT`] | `(+1,0,0)`  | `+z` |
//! | [`VIEW_Z_TOP`]   | `(0,0,+1)`  | `+y` |
//!
//! The GUI (task M4-02/03) must use the same table. `fema-report` cannot
//! depend on `fema-gui`, so this ~30-line orbit convention is duplicated
//! here by design.

use fema_core::case::{AnalysisKind, Physics};
use fema_core::ids::{NodeIdx, Vec3};
use fema_core::math::{Aabb, add, cross, dot, norm, normalize, scale, sub};
use fema_post::results::{Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch};
use fema_post::viz::{ColorScale, Colormap, SkinMesh};
use fema_post::{DISPLACEMENT, MODE_SHAPE, PRESSURE, TEMPERATURE, VELOCITY, VON_MISES};
use serde::{Deserialize, Serialize};

use crate::error::ReportError;

/// Maximum number of result snapshots rendered for thermal and CFD analyses
/// (evenly spaced over the available steps).
pub const MAX_SNAPSHOTS: usize = 6;

/// Bit of [`ImageOptions::views`]: front-top-right isometric view
/// (eye direction `(+1, +1, +1)/√3`, up `+z`).
pub const VIEW_ISO: u32 = 1 << 0;
/// Bit of [`ImageOptions::views`]: front view looking along `+x`
/// (eye direction `(+1, 0, 0)`, up `+z`; the visible face is `x_max`).
pub const VIEW_X_FRONT: u32 = 1 << 1;
/// Bit of [`ImageOptions::views`]: top view (eye direction `(0, 0, +1)`,
/// up `+y`; the visible face is `z_max`).
pub const VIEW_Z_TOP: u32 = 1 << 2;
/// All three preset views.
pub const VIEW_ALL: u32 = VIEW_ISO | VIEW_X_FRONT | VIEW_Z_TOP;

/// Extra margin around the fitted model (fraction of the half diagonal).
const FIT_MARGIN: f64 = 1.15;

/// Options for [`render_images`] (contracts §14).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImageOptions {
    /// Image width in pixels (default 960, 4:3 with the default height).
    pub width: u32,
    /// Image height in pixels (default 720).
    pub height: u32,
    /// Colormap for the contour and the legend (default Viridis).
    pub colormap: Colormap,
    /// Bitfield of views to render side by side: [`VIEW_ISO`],
    /// [`VIEW_X_FRONT`], [`VIEW_Z_TOP`]; `0` means "all views".
    pub views: u32,
    /// Deformation scale factor for the deformed image variant. `Some(s)`
    /// uses the literal factor, `None` picks an automatic scale that shows
    /// the largest displacement as 10 % of the bounding box diagonal.
    pub deformed_scale: Option<f64>,
}

impl Default for ImageOptions {
    fn default() -> Self {
        Self {
            width: 960,
            height: 720,
            colormap: Colormap::Viridis,
            views: VIEW_ALL,
            deformed_scale: None,
        }
    }
}

/// One rendered PNG image for the report (contracts §14).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReportImage {
    /// Human-readable caption, e.g. `"von Mises [Pa] — static (deformed ×1.7)"`.
    pub caption: String,
    /// File name relative to the report directory, e.g.
    /// `"images/static_von_mises.png"`.
    pub file_name: String,
    /// Complete PNG file contents (encoded with the `png` crate).
    pub png: Vec<u8>,
}

/// Renders contour images of result fields on the skin mesh (contracts §14).
///
/// See the [module documentation](self) for the image layout, field/step
/// selection, camera convention and determinism guarantees. Empty or
/// degenerate result sets produce `Ok(vec![])` — no images, no error, no
/// panic.
///
/// # Errors
///
/// [`ReportError::Invalid`] if `width`/`height` are zero or the image is too
/// small to hold the color legend; [`ReportError::Png`] if PNG encoding
/// fails.
pub fn render_images(rs: &ResultSet, opts: &ImageOptions) -> Result<Vec<ReportImage>, ReportError> {
    if opts.width == 0 || opts.height == 0 {
        return Err(ReportError::Invalid(format!(
            "image size {}x{} is empty",
            opts.width, opts.height
        )));
    }
    let views = resolve_views(opts.views);
    let mut images = Vec::new();
    match &rs.mesh {
        ResultMesh::Tet10(mesh) => {
            let skin = fema_post::extract_skin(mesh);
            for (step_index, field_name) in select_targets(rs) {
                render_tet_target(rs, &skin, step_index, field_name, opts, &views, &mut images)?;
            }
        }
        ResultMesh::Unstructured { patches, .. } => {
            for (step_index, field_name) in select_targets(rs) {
                render_unstructured_target(
                    rs,
                    patches,
                    step_index,
                    field_name,
                    opts,
                    &views,
                    &mut images,
                )?;
            }
        }
    }
    Ok(images)
}

/// Renders one (step, field) target on a Tet10 skin, plus its deformed
/// variant when a displacement-like field is present.
#[allow(clippy::too_many_arguments)]
fn render_tet_target(
    rs: &ResultSet,
    skin: &SkinMesh,
    step_index: usize,
    field_name: &'static str,
    opts: &ImageOptions,
    views: &[CameraPreset],
    images: &mut Vec<ReportImage>,
) -> Result<(), ReportError> {
    let Some(step) = rs.steps.get(step_index) else {
        return Ok(());
    };
    let Some(field) = step.fields.iter().find(|f| f.name == field_name) else {
        return Ok(());
    };
    let Some(values) = skin_vertex_values(field, skin) else {
        return Ok(());
    };
    let mut surface = Surface {
        positions: skin.positions.clone(),
        triangles: skin.triangles.clone(),
        tri_values: Vec::new(),
        vertex_values: values,
    };
    if surface.triangles.is_empty() {
        return Ok(());
    }
    render_target(images, &surface, field_name, step, opts, views, None)?;

    // Deformed variant: displace the skin by a nodal displacement field.
    let Some(deform) = step.fields.iter().find(|f| {
        f.location == Location::Node
            && f.components == 3
            && (f.name == DISPLACEMENT || f.name == MODE_SHAPE)
    }) else {
        return Ok(());
    };
    let Some(factor) = deformed_scale(deform, opts.deformed_scale, &skin.positions) else {
        return Ok(());
    };
    surface.positions = deformed_positions(&skin.node_of_vertex, &skin.positions, deform, factor);
    render_target(
        images,
        &surface,
        field_name,
        step,
        opts,
        views,
        Some(factor),
    )
}

/// Renders one (step, field) target on an unstructured (CFD) patch surface.
fn render_unstructured_target(
    rs: &ResultSet,
    patches: &[SurfacePatch],
    step_index: usize,
    field_name: &'static str,
    opts: &ImageOptions,
    views: &[CameraPreset],
    images: &mut Vec<ReportImage>,
) -> Result<(), ReportError> {
    let Some(step) = rs.steps.get(step_index) else {
        return Ok(());
    };
    let Some(surface) = unstructured_surface(patches, field_name) else {
        return Ok(());
    };
    render_target(images, &surface, field_name, step, opts, views, None)
}

/// Renders one contour image and appends it to `images`.
fn render_target(
    images: &mut Vec<ReportImage>,
    surface: &Surface,
    field_name: &'static str,
    step: &ResultStep,
    opts: &ImageOptions,
    views: &[CameraPreset],
    deformed: Option<f64>,
) -> Result<(), ReportError> {
    let (min, max) = surface_value_range(surface);
    let cs = color_scale(min, max, opts.colormap);
    let frame = render_frame(surface, &cs, views, opts)?;
    let png = encode_png(opts.width, opts.height, &frame)?;
    images.push(ReportImage {
        caption: caption(field_name, &step.label, deformed),
        file_name: image_file_name(&step.id, field_name, deformed.is_some()),
        png,
    });
    Ok(())
}

// ---------------------------------------------------------------------------
// Target selection
// ---------------------------------------------------------------------------

/// Chooses the (step index, field name) pairs to render for the analysis
/// kind (see the module documentation).
fn select_targets(rs: &ResultSet) -> Vec<(usize, &'static str)> {
    let n = rs.steps.len();
    match rs.analysis.physics() {
        Physics::Structural => {
            if rs.analysis == AnalysisKind::StructuralStatic {
                if n > 0 {
                    vec![(n - 1, VON_MISES)]
                } else {
                    Vec::new()
                }
            } else {
                (0..n).map(|i| (i, MODE_SHAPE)).collect()
            }
        }
        Physics::Thermal => even_indices(n, MAX_SNAPSHOTS)
            .into_iter()
            .map(|i| (i, TEMPERATURE))
            .collect(),
        Physics::Cfd => even_indices(n, MAX_SNAPSHOTS)
            .into_iter()
            .flat_map(|i| [(i, PRESSURE), (i, VELOCITY)])
            .collect(),
    }
}

/// `cap` evenly spaced indices in `[0, n)` including both ends; all indices
/// when `n <= cap`.
fn even_indices(n: usize, cap: usize) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    if n <= cap {
        return (0..n).collect();
    }
    let last = cap.max(2) - 1;
    (0..cap).map(|i| i * (n - 1) / last).collect()
}

// ---------------------------------------------------------------------------
// Surfaces (geometry + values)
// ---------------------------------------------------------------------------

/// Flat triangle soup ready for rasterization.
struct Surface {
    /// Vertex positions (already deformed when rendering the deformed
    /// variant).
    positions: Vec<Vec3>,
    /// Linear triangles, oriented outward (positive winding in world space).
    triangles: Vec<[u32; 3]>,
    /// Per-triangle constant value (cell data); `NaN` where absent, in which
    /// case the per-vertex values of the triangle corners are used.
    tri_values: Vec<f64>,
    /// Per-vertex values (nodal data); `NaN` where unknown.
    vertex_values: Vec<f64>,
}

/// Value of one entity in `field`: the scalar itself for 1-component fields,
/// the Euclidean magnitude otherwise; `NaN` for out-of-range entities.
fn entity_value(field: &Field, entity: usize) -> f64 {
    let comps = field.components.max(1);
    let start = match entity.checked_mul(comps) {
        Some(s) => s,
        None => return f64::NAN,
    };
    let end = match start.checked_add(comps) {
        Some(e) => e,
        None => return f64::NAN,
    };
    let Some(chunk) = field.data.get(start..end) else {
        return f64::NAN;
    };
    if comps == 1 {
        chunk[0]
    } else {
        chunk.iter().map(|v| v * v).sum::<f64>().sqrt()
    }
}

/// 3-component vector of one entity; `NaN` components when unavailable.
fn entity_vec(field: &Field, entity: usize) -> Vec3 {
    let comps = field.components.max(1);
    let start = match entity.checked_mul(comps) {
        Some(s) => s,
        None => return [f64::NAN; 3],
    };
    let end = match start.checked_add(comps) {
        Some(e) => e,
        None => return [f64::NAN; 3],
    };
    match field.data.get(start..end) {
        Some(chunk) if chunk.len() == 3 => [chunk[0], chunk[1], chunk[2]],
        _ => [f64::NAN; 3],
    }
}

/// Per-vertex contour values over the skin vertices of a nodal field.
fn skin_vertex_values(field: &Field, skin: &SkinMesh) -> Option<Vec<f64>> {
    if field.location != Location::Node {
        return None;
    }
    Some(
        skin.node_of_vertex
            .iter()
            .map(|&n| entity_value(field, n as usize))
            .collect(),
    )
}

/// Skin positions displaced by `scale · u(node)` using the nodal field
/// `deform` (3 components); unknown displacements produce `NaN` positions,
/// which simply drop their triangles from the render.
fn deformed_positions(
    node_of_vertex: &[NodeIdx],
    base: &[Vec3],
    deform: &Field,
    factor: f64,
) -> Vec<Vec3> {
    node_of_vertex
        .iter()
        .enumerate()
        .map(|(vertex, &node)| {
            add(
                base[vertex],
                fema_core::math::scale(entity_vec(deform, node as usize), factor),
            )
        })
        .collect()
}

/// Deformation scale factor: the literal `ImageOptions::deformed_scale`, or
/// an automatic factor showing the largest displacement as 10 % of the
/// bounding box diagonal. `None` when no meaningful scale exists.
fn deformed_scale(deform: &Field, requested: Option<f64>, positions: &[Vec3]) -> Option<f64> {
    match requested {
        Some(s) if s.is_finite() => Some(s),
        Some(_) => None,
        None => {
            let max_u = deform.range(None).1;
            if !max_u.is_finite() || max_u <= 0.0 {
                return None;
            }
            let aabb = Aabb::from_points(positions.iter());
            let diagonal = aabb.diagonal();
            if !diagonal.is_finite() || diagonal <= 0.0 {
                return None;
            }
            Some(0.1 * diagonal / max_u)
        }
    }
}

/// Builds the combined patch surface for one CFD field. Cell fields
/// ([`fema_post::PRESSURE`]) become per-triangle flat values, point fields
/// ([`fema_post::VELOCITY`]) per-vertex values. Returns `None` when no patch
/// carries the field (or nothing is triangulable) — no image is rendered.
fn unstructured_surface(patches: &[SurfacePatch], field_name: &str) -> Option<Surface> {
    let mut surface = Surface {
        positions: Vec::new(),
        triangles: Vec::new(),
        tri_values: Vec::new(),
        vertex_values: Vec::new(),
    };
    let mut found = false;
    for patch in patches {
        let base = surface.positions.len() as u32;
        surface.positions.extend(patch.mesh.points.iter().copied());
        let point_field = patch.point_fields.iter().find(|f| f.name == field_name);
        let cell_field = patch.cell_fields.iter().find(|f| f.name == field_name);
        found |= point_field.is_some() || cell_field.is_some();
        for point in 0..patch.mesh.points.len() {
            let value = point_field
                .map(|f| entity_value(f, point))
                .unwrap_or(f64::NAN);
            surface.vertex_values.push(value);
        }
        for cell in 0..patch.mesh.cell_types.len() {
            let (Some(&start), Some(&end)) = (
                patch.mesh.offsets.get(cell),
                patch.mesh.offsets.get(cell + 1),
            ) else {
                continue;
            };
            let (start, end) = (start as usize, end as usize);
            if start > end || end > patch.mesh.connectivity.len() {
                continue;
            }
            let conn = &patch.mesh.connectivity[start..end];
            if conn.len() < 3 {
                continue;
            }
            // VTK types: 5 triangle, 9 quad, anything else fan-triangulated.
            let fan: Vec<[usize; 3]> = match patch.mesh.cell_types[cell] {
                5 => vec![[0, 1, 2]],
                9 => vec![[0, 1, 2], [0, 2, 3]],
                _ => (1..conn.len() - 1).map(|k| [0, k, k + 1]).collect(),
            };
            let value = cell_field
                .map(|f| entity_value(f, cell))
                .unwrap_or(f64::NAN);
            for slots in fan {
                let (Some(&a), Some(&b), Some(&c)) =
                    (conn.get(slots[0]), conn.get(slots[1]), conn.get(slots[2]))
                else {
                    continue;
                };
                surface.triangles.push([
                    base.saturating_add(a),
                    base.saturating_add(b),
                    base.saturating_add(c),
                ]);
                surface.tri_values.push(value);
            }
        }
    }
    (found && !surface.triangles.is_empty()).then_some(surface)
}

/// `(min, max)` over the values actually used by the rasterizer (finite
/// per-triangle values, else the finite corner vertex values). `min > max`
/// when nothing is finite.
fn surface_value_range(surface: &Surface) -> (f64, f64) {
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut include = |v: f64| {
        if v.is_finite() {
            min = min.min(v);
            max = max.max(v);
        }
    };
    for (t, tri) in surface.triangles.iter().enumerate() {
        match surface.tri_values.get(t).copied() {
            Some(v) if v.is_finite() => include(v),
            _ => {
                for &vertex in tri {
                    include(
                        surface
                            .vertex_values
                            .get(vertex as usize)
                            .copied()
                            .unwrap_or(f64::NAN),
                    );
                }
            }
        }
    }
    (min, max)
}

/// Builds the [`ColorScale`] for the image. A degenerate range (`max == min`,
/// or no finite value) uses a mid color: the scale is synthesized symmetric
/// around the constant value so the interpolation lands at `t = 0.5`.
fn color_scale(min: f64, max: f64, colormap: Colormap) -> ColorScale {
    if !(min.is_finite() && max.is_finite()) || max <= min {
        let mid = if min.is_finite() { min } else { 0.0 };
        let offset = (mid.abs() * 0.5).max(0.5);
        ColorScale {
            min: mid - offset,
            max: mid + offset,
            colormap,
            bands: None,
        }
    } else {
        ColorScale {
            min,
            max,
            colormap,
            bands: None,
        }
    }
}

// ---------------------------------------------------------------------------
// Cameras & panels
// ---------------------------------------------------------------------------

/// A fixed preset camera: unit direction `dir` from the target toward the
/// eye plus the `up` vector (see the module camera convention).
#[derive(Debug, Clone, Copy)]
struct CameraPreset {
    dir: Vec3,
    up: Vec3,
}

/// Resolves the `views` bitfield into presets in fixed order; an empty or
/// unknown mask means "all views".
fn resolve_views(bits: u32) -> Vec<CameraPreset> {
    let mask = match bits & VIEW_ALL {
        0 => VIEW_ALL,
        m => m,
    };
    let mut out = Vec::new();
    if mask & VIEW_ISO != 0 {
        out.push(CameraPreset {
            dir: normalize([1.0, 1.0, 1.0]).unwrap_or([1.0, 0.0, 0.0]),
            up: [0.0, 0.0, 1.0],
        });
    }
    if mask & VIEW_X_FRONT != 0 {
        out.push(CameraPreset {
            dir: [1.0, 0.0, 0.0],
            up: [0.0, 0.0, 1.0],
        });
    }
    if mask & VIEW_Z_TOP != 0 {
        out.push(CameraPreset {
            dir: [0.0, 0.0, 1.0],
            up: [0.0, 1.0, 0.0],
        });
    }
    out
}

/// One side-by-side view rectangle inside the frame.
#[derive(Debug, Clone, Copy)]
struct Panel {
    /// First pixel column of the panel.
    x0: u32,
    /// Panel width in pixels.
    w: u32,
    /// Panel height in pixels (always the full frame height).
    h: u32,
}

/// Splits `total_w` into `n` panels; the last one absorbs the remainder.
fn split_panels(total_w: u32, h: u32, n: usize) -> Vec<Panel> {
    let n = n.max(1);
    let base = total_w / n as u32;
    let mut x0 = 0;
    (0..n)
        .map(|i| {
            let w = if i + 1 == n { total_w - x0 } else { base };
            let panel = Panel { x0, w, h };
            x0 += w;
            panel
        })
        .collect()
}

/// `(target, fit radius)` for the camera orbit: center of the bounding box
/// and `0.5 · diagonal · FIT_MARGIN`. Degenerate geometry falls back to a
/// unit sphere around the origin.
fn fit_camera(positions: &[Vec3]) -> (Vec3, f64) {
    let aabb = Aabb::from_points(positions.iter());
    let diagonal = aabb.diagonal();
    if positions.is_empty() || !diagonal.is_finite() || diagonal <= 0.0 {
        ([0.0, 0.0, 0.0], 1.0)
    } else {
        (aabb.center(), 0.5 * diagonal * FIT_MARGIN)
    }
}

// ---------------------------------------------------------------------------
// Rasterizer
// ---------------------------------------------------------------------------

/// Renders the complete frame: white background, view panels, color legend.
fn render_frame(
    surface: &Surface,
    cs: &ColorScale,
    views: &[CameraPreset],
    opts: &ImageOptions,
) -> Result<Vec<u8>, ReportError> {
    let legend = LegendLayout::new(opts.width, opts.height)?;
    let mut frame = vec![255u8; (opts.width as usize) * (opts.height as usize) * 3];
    let (target, radius) = fit_camera(&surface.positions);
    let panels = split_panels(opts.width - legend.total_w, opts.height, views.len());
    let panel_pixels = (opts.height as usize) * (opts.width - legend.total_w) as usize;
    let mut zbuf = vec![f64::NEG_INFINITY; panel_pixels.max(1)];
    for (panel, view) in panels.into_iter().zip(views) {
        zbuf.fill(f64::NEG_INFINITY);
        rasterize_panel(
            &mut frame, opts.width, panel, *view, surface, cs, target, radius, &mut zbuf,
        );
    }
    draw_legend(&mut frame, opts.width, &legend, cs);
    Ok(frame)
}

/// Rasterizes one panel: backface-culled, z-buffered triangles with
/// barycentric value interpolation and headlight shading.
#[allow(clippy::too_many_arguments)]
fn rasterize_panel(
    frame: &mut [u8],
    width: u32,
    panel: Panel,
    view: CameraPreset,
    surface: &Surface,
    cs: &ColorScale,
    target: Vec3,
    radius: f64,
    zbuf: &mut [f64],
) {
    let dir = normalize(view.dir).unwrap_or([0.0, 0.0, 1.0]);
    let forward = scale(dir, -1.0);
    let right = normalize(cross(forward, view.up)).unwrap_or([1.0, 0.0, 0.0]);
    let upv = cross(right, forward);
    let pixels_per_unit = f64::from(panel.w.min(panel.h)) / (2.0 * radius.max(f64::MIN_POSITIVE));
    let cx = f64::from(panel.x0) + f64::from(panel.w) * 0.5;
    let cy = f64::from(panel.h) * 0.5;

    for (tri_index, tri) in surface.triangles.iter().enumerate() {
        // Gather world-space corners; triangles with invalid vertices are skipped.
        let mut p = [[0.0f64; 3]; 3];
        let mut valid = true;
        for (k, &vertex) in tri.iter().enumerate() {
            match surface.positions.get(vertex as usize) {
                Some(pos) => p[k] = *pos,
                None => {
                    valid = false;
                    break;
                }
            }
        }
        if !valid {
            continue;
        }
        // Outward normal + backface culling (skin triangles point outward).
        let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        let n_len = norm(n);
        if !n_len.is_finite() || n_len < 1e-300 {
            continue;
        }
        let unit_n = scale(n, 1.0 / n_len);
        let facing = dot(unit_n, dir);
        if facing <= 0.0 {
            continue;
        }
        // Headlight shading: dot(n, view)·0.3 + 0.7, clamped to [0.7, 1.0].
        let shade = 0.7 + 0.3 * facing;
        let flat = surface
            .tri_values
            .get(tri_index)
            .copied()
            .filter(|v| v.is_finite());
        let values = match flat {
            Some(v) => [v; 3],
            None => std::array::from_fn(|k| {
                surface
                    .vertex_values
                    .get(tri[k] as usize)
                    .copied()
                    .unwrap_or(f64::NAN)
            }),
        };
        // Orthographic projection into the panel (screen y grows downward).
        let mut s = [[0.0f64; 3]; 3]; // sx, sy, depth
        let mut finite = true;
        for k in 0..3 {
            let rel = sub(p[k], target);
            let sx = cx + dot(rel, right) * pixels_per_unit;
            let sy = cy - dot(rel, upv) * pixels_per_unit;
            let depth = dot(rel, dir);
            s[k] = [sx, sy, depth];
            finite &= sx.is_finite() && sy.is_finite() && depth.is_finite();
        }
        if !finite {
            continue;
        }
        fill_triangle(frame, width, panel, s, values, shade, cs, zbuf);
    }
}

/// Scanline-free barycentric triangle fill with a per-panel z-buffer.
#[allow(clippy::too_many_arguments)]
fn fill_triangle(
    frame: &mut [u8],
    width: u32,
    panel: Panel,
    mut s: [[f64; 3]; 3],
    mut values: [f64; 3],
    shade: f64,
    cs: &ColorScale,
    zbuf: &mut [f64],
) {
    let mut area =
        (s[1][0] - s[0][0]) * (s[2][1] - s[0][1]) - (s[1][1] - s[0][1]) * (s[2][0] - s[0][0]);
    if area < 0.0 {
        s.swap(1, 2);
        values.swap(1, 2);
        area = -area;
    }
    if area == 0.0 || !area.is_finite() {
        return;
    }
    let inv_area = 1.0 / area;
    let x_lo = panel.x0 as i64;
    let x_hi = (panel.x0 + panel.w) as i64;
    let y_lo = 0;
    let y_hi = panel.h as i64;
    let x_min = (s[0][0].min(s[1][0]).min(s[2][0]).floor() as i64).clamp(x_lo, x_hi);
    let x_max = (s[0][0].max(s[1][0]).max(s[2][0]).ceil() as i64).clamp(x_lo, x_hi);
    let y_min = (s[0][1].min(s[1][1]).min(s[2][1]).floor() as i64).clamp(y_lo, y_hi);
    let y_max = (s[0][1].max(s[1][1]).max(s[2][1]).ceil() as i64).clamp(y_lo, y_hi);

    for y in y_min..y_max {
        let py = y as f64 + 0.5;
        let row = y as usize * panel.w as usize;
        for x in x_min..x_max {
            let px = x as f64 + 0.5;
            // Barycentric weights (edge functions), all >= 0 inside.
            let w0 = (s[2][0] - s[1][0]) * (py - s[1][1]) - (s[2][1] - s[1][1]) * (px - s[1][0]);
            let w1 = (s[0][0] - s[2][0]) * (py - s[2][1]) - (s[0][1] - s[2][1]) * (px - s[2][0]);
            let w2 = (s[1][0] - s[0][0]) * (py - s[0][1]) - (s[1][1] - s[0][1]) * (px - s[0][0]);
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let depth = (w0 * s[0][2] + w1 * s[1][2] + w2 * s[2][2]) * inv_area;
            let index = row + (x as usize - panel.x0 as usize);
            if !depth.is_finite() || depth <= zbuf[index] {
                continue;
            }
            zbuf[index] = depth;
            let value = (w0 * values[0] + w1 * values[1] + w2 * values[2]) * inv_area;
            let base = match value {
                v if v.is_finite() => cs.color(v),
                _ => cs.colormap.sample(0.5), // non-finite value → mid color
            };
            let offset = (y as usize * width as usize + x as usize) * 3;
            for (c, channel) in base.iter().enumerate() {
                frame[offset + c] = (f64::from(*channel) * shade + 0.5) as u8;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Legend & bitmap font
// ---------------------------------------------------------------------------

/// Layout of the vertical color legend on the right edge of the image.
struct LegendLayout {
    /// Total width reserved for the legend (bar + padding + labels).
    total_w: u32,
    /// Legend start column (from the right edge).
    x0: u32,
    /// Colormap bar width.
    bar_w: u32,
    /// First label column.
    label_x: u32,
    /// Top of the bar.
    y0: u32,
    /// Bar height.
    bar_h: u32,
    /// Font scale factor (1 or 2).
    font_scale: u32,
}

impl LegendLayout {
    /// Computes the legend layout; the image must be large enough to keep a
    /// usable panel next to the legend.
    fn new(width: u32, height: u32) -> Result<Self, ReportError> {
        let font_scale = 1 + u32::from(height >= 240);
        let bar_w = 4 * font_scale;
        let pad = 3 * font_scale;
        let label_w = 42 * font_scale; // 7 characters at 6 px advance per scale
        let total_w = bar_w + pad + label_w + pad;
        if width < total_w + 32 || height < 16 * font_scale + 8 {
            return Err(ReportError::Invalid(format!(
                "image size {width}x{height} is too small for the color legend (needs {total_w}+32 x {})",
                16 * font_scale + 8
            )));
        }
        Ok(Self {
            total_w,
            x0: width - total_w,
            bar_w,
            label_x: width - total_w + bar_w + pad,
            y0: 8 * font_scale,
            bar_h: height - 16 * font_scale,
            font_scale,
        })
    }
}

/// Draws the colormap bar and the tick labels.
fn draw_legend(frame: &mut [u8], width: u32, legend: &LegendLayout, cs: &ColorScale) {
    let height = (frame.len() / 3 / width.max(1) as usize) as u32;
    for y in legend.y0..legend.y0 + legend.bar_h {
        let t = 1.0 - f64::from(y - legend.y0) / f64::from(legend.bar_h);
        let c = cs.colormap.sample(t as f32);
        for x in legend.x0..legend.x0 + legend.bar_w {
            put_pixel(frame, width, x, y, c);
        }
    }
    let ticks = cs.ticks(10);
    let n = ticks.len().saturating_sub(1).max(1);
    // At most one label per (7 px glyph + 3 px gap)·scale vertical slot.
    let line_h = 10 * legend.font_scale;
    let max_labels = (legend.bar_h / line_h.max(1)) as usize;
    let step = match max_labels {
        0 => n,
        slots => n.div_ceil(slots),
    };
    for i in (0..=n).step_by(step) {
        draw_tick(frame, width, height, legend, i as u32, n as u32, &ticks[i]);
    }
    if !n.is_multiple_of(step) {
        draw_tick(frame, width, height, legend, n as u32, n as u32, &ticks[n]);
    }
}

/// Draws one tick mark and its value label at `i / n` of the bar height.
#[allow(clippy::too_many_arguments)]
fn draw_tick(
    frame: &mut [u8],
    width: u32,
    height: u32,
    legend: &LegendLayout,
    i: u32,
    n: u32,
    value: &f64,
) {
    if n == 0 || height == 0 {
        return;
    }
    let t = f64::from(i) / f64::from(n);
    let y = legend.y0 + ((1.0 - t) * f64::from(legend.bar_h - 1)).round() as u32;
    if y >= height {
        return;
    }
    let mark = [64u8, 64, 64];
    for k in 0..2 * legend.font_scale {
        put_pixel(frame, width, legend.x0.saturating_sub(k + 1), y, mark);
    }
    let text = format_value(*value);
    let ty = y.saturating_sub(3 * legend.font_scale);
    draw_text(
        frame,
        width,
        legend.label_x,
        ty,
        &text,
        legend.font_scale,
        [32, 32, 32],
    );
}

/// Writes one pixel (bounds-checked).
fn put_pixel(frame: &mut [u8], width: u32, x: u32, y: u32, c: [u8; 3]) {
    let height = frame.len() / 3 / width.max(1) as usize;
    if x >= width || y as usize >= height {
        return;
    }
    let offset = (y as usize * width as usize + x as usize) * 3;
    frame[offset..offset + 3].copy_from_slice(&c);
}

/// 5×7 bitmap font rows (bit 4 = leftmost column) for the legend digits.
fn glyph(ch: char) -> Option<[u8; 7]> {
    Some(match ch {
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
        '.' => [0, 0, 0, 0, 0, 0x0C, 0x0C],
        '-' => [0, 0, 0, 0x1F, 0, 0, 0],
        '+' => [0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0],
        'e' => [0, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0],
        _ => return None,
    })
}

/// Draws `text` with the built-in 5×7 bitmap font, scaled by `font_scale`.
fn draw_text(
    frame: &mut [u8],
    width: u32,
    mut x: u32,
    y: u32,
    text: &str,
    font_scale: u32,
    color: [u8; 3],
) {
    for ch in text.chars() {
        if let Some(rows) = glyph(ch) {
            for (row, &bits) in rows.iter().enumerate() {
                for col in 0..5u32 {
                    if bits & (1 << (4 - col)) != 0 {
                        for dy in 0..font_scale {
                            for dx in 0..font_scale {
                                put_pixel(
                                    frame,
                                    width,
                                    x + col * font_scale + dx,
                                    y + row as u32 * font_scale + dy,
                                    color,
                                );
                            }
                        }
                    }
                }
            }
        }
        x += 6 * font_scale; // 5 px glyph + 1 px advance
    }
}

/// Formats a value compactly for the legend: plain decimal with up to four
/// significant digits inside `[1e-2, 1e5)`, `x.xxey` scientific notation
/// otherwise. Always fits the 7-character label slot.
fn format_value(v: f64) -> String {
    if !v.is_finite() {
        return "0".to_owned();
    }
    if v == 0.0 {
        return "0".to_owned();
    }
    let magnitude = v.abs();
    if (1e-2..1e5).contains(&magnitude) {
        let decimals = (4.0 - 1.0 - magnitude.log10().floor()).clamp(0.0, 6.0) as usize;
        trim_number(format!("{v:.decimals$}"))
    } else {
        trim_number(format!("{v:.2e}"))
    }
}

/// Removes trailing zeros and a trailing decimal point from a formatted
/// number.
fn trim_number(s: String) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    } else {
        s
    }
}

// ---------------------------------------------------------------------------
// Captions, file names, PNG encoding
// ---------------------------------------------------------------------------

/// Human-readable field label.
fn field_label(field_name: &str) -> String {
    match field_name {
        VON_MISES => "von Mises".to_owned(),
        TEMPERATURE => "Temperature".to_owned(),
        MODE_SHAPE => "Mode shape".to_owned(),
        PRESSURE => "Pressure".to_owned(),
        VELOCITY => "Velocity magnitude".to_owned(),
        other => other.to_owned(),
    }
}

/// Unit of the field values (empty when dimensionless or unknown).
fn field_unit(field_name: &str) -> &'static str {
    match field_name {
        VON_MISES | PRESSURE => "Pa",
        TEMPERATURE => "K",
        VELOCITY => "m/s",
        _ => "",
    }
}

/// Builds the image caption.
fn caption(field_name: &str, step_label: &str, deformed: Option<f64>) -> String {
    let mut text = field_label(field_name);
    let unit = field_unit(field_name);
    if !unit.is_empty() {
        text.push_str(&format!(" [{unit}]"));
    }
    text.push_str(" — ");
    text.push_str(step_label);
    if let Some(factor) = deformed {
        text.push_str(&format!(" (deformed ×{})", format_value(factor)));
    }
    text
}

/// Restricts a step id to `[A-Za-z0-9_.-]` for use in a file name.
fn sanitize_id(id: &str) -> String {
    id.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// File name (relative to the report directory) of one image.
fn image_file_name(step_id: &str, field_name: &str, deformed: bool) -> String {
    format!(
        "images/{}_{}{}.png",
        sanitize_id(step_id),
        sanitize_id(field_name),
        if deformed { "_deformed" } else { "" }
    )
}

/// Encodes an RGB8 frame as a PNG (deterministic: same frame → same bytes).
fn encode_png(width: u32, height: u32, frame: &[u8]) -> Result<Vec<u8>, ReportError> {
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header()?;
        writer.write_image_data(frame)?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;
    use std::sync::Arc;

    use fema_core::mesh::Mesh;
    use fema_post::results::{Location, ResultMesh, ResultStep, SurfacePatch, UnstructuredMesh};
    use fema_post::summary::{CfdSummary, ModalSummary, StaticSummary, Summary, ThermalSummary};
    use fema_post::{PRESSURE, VELOCITY};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};

    use super::*;

    /// Unit box mesh (1 division per axis).
    fn unit_box() -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        })
    }

    /// Nodal scalar field `x + y + z`.
    fn linear_field(name: &'static str, mesh: &Mesh) -> Field {
        Field::scalar(
            name,
            Location::Node,
            mesh.nodes.iter().map(|p| p[0] + p[1] + p[2]).collect(),
        )
    }

    /// Constant nodal scalar field.
    fn constant_field(name: &'static str, mesh: &Mesh, value: f64) -> Field {
        Field::scalar(name, Location::Node, vec![value; mesh.nodes.len()])
    }

    /// Nodal 3-component field from per-node vectors.
    fn vector_field(name: &'static str, mesh: &Mesh, f: impl Fn(Vec3) -> Vec3) -> Field {
        Field::vector(
            name,
            Location::Node,
            &mesh.nodes.iter().copied().map(f).collect::<Vec<_>>(),
        )
    }

    fn result_set(analysis: AnalysisKind, mesh: Mesh, steps: Vec<ResultStep>) -> ResultSet {
        ResultSet {
            analysis,
            mesh: ResultMesh::Tet10(Arc::new(mesh)),
            steps,
            summary: Summary::StructuralStatic(StaticSummary::default()),
        }
    }

    /// Decodes a rendered PNG back into `(width, height, rgb)`.
    fn decode(png: &[u8]) -> (u32, u32, Vec<u8>) {
        let decoder = png::Decoder::new(Cursor::new(png));
        let mut reader = decoder.read_info().expect("valid png header");
        let mut buf = vec![0; reader.output_buffer_size().expect("buffer size")];
        let info = reader.next_frame(&mut buf).expect("valid png frame");
        buf.truncate(info.line_size * info.height as usize);
        (info.width, info.height, buf)
    }

    /// Reads one pixel of a decoded RGB buffer.
    fn pixel(rgb: &[u8], width: u32, x: u32, y: u32) -> [u8; 3] {
        let offset = ((y * width + x) * 3) as usize;
        [rgb[offset], rgb[offset + 1], rgb[offset + 2]]
    }

    /// `true` when the pixel is (near) the white background.
    fn is_white(c: [u8; 3]) -> bool {
        c[0] > 240 && c[1] > 240 && c[2] > 240
    }

    #[test]
    fn static_box_renders_valid_png() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field(VON_MISES, &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let opts = ImageOptions {
            colormap: Colormap::Turbo,
            ..ImageOptions::default()
        };
        let images = render_images(&rs, &opts).expect("render");
        assert_eq!(images.len(), 1);
        assert_eq!(images[0].file_name, "images/static_von_mises.png");
        assert_eq!(images[0].caption, "von Mises [Pa] — static");

        let (width, height, rgb) = decode(&images[0].png);
        assert_eq!((width, height), (960, 720));

        // Corner pixels are background (white).
        for (x, y) in [
            (0, 0),
            (width - 1, 0),
            (0, height - 1),
            (width - 1, height - 1),
        ] {
            assert!(
                is_white(pixel(&rgb, width, x, y)),
                "corner ({x},{y}) not white"
            );
        }
        // The image center is on the mesh (middle panel = x-front view).
        assert!(
            !is_white(pixel(&rgb, width, width / 2, height / 2)),
            "center pixel is background"
        );
        // A warm pixel (high values) appears near the panel centers: the
        // near corner of the box carries x + y + z = 3.
        let warm = (0..rgb.len())
            .step_by(3)
            .any(|i| rgb[i] >= 80 && rgb[i + 1] <= 60 && rgb[i + 2] <= 40);
        assert!(warm, "no warm (high-value) pixel found");
    }

    #[test]
    fn render_is_deterministic() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field(VON_MISES, &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let opts = ImageOptions::default();
        let a = render_images(&rs, &opts).expect("render a");
        let b = render_images(&rs, &opts).expect("render b");
        assert_eq!(a.len(), b.len());
        assert_eq!(
            a[0].png, b[0].png,
            "same input must give byte-identical PNG"
        );
    }

    #[test]
    fn degenerate_range_uses_mid_color() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![constant_field(VON_MISES, &mesh, 7.0)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let opts = ImageOptions {
            colormap: Colormap::Turbo,
            views: VIEW_X_FRONT, // exactly one face visible, facing = 1 → shade 1.0
            ..ImageOptions::default()
        };
        let images = render_images(&rs, &opts).expect("render");
        assert_eq!(images.len(), 1);
        let (_, _, rgb) = decode(&images[0].png);
        // The single x-front view shows one full flat face at shade 1.0, so
        // well over 100k pixels carry the exact mid color.
        let expected = Colormap::Turbo.sample(0.5);
        let count = rgb
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|c| **c == expected)
            .count();
        assert!(count >= 100_000, "flat field → mid color ({count} px)");
    }

    #[test]
    fn empty_result_set_renders_no_images() {
        let rs = result_set(AnalysisKind::StructuralStatic, unit_box(), Vec::new());
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert!(images.is_empty());

        // Steps without the selected field are skipped, too.
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field("unrelated", &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert!(images.is_empty());
    }

    #[test]
    fn modal_renders_one_image_per_mode_plus_deformed() {
        let mesh = unit_box();
        let steps: Vec<ResultStep> = (0..3)
            .map(|mode| ResultStep {
                id: format!("mode_{:03}", mode + 1),
                label: format!("Mode {} — 42.0 Hz", mode + 1),
                time: None,
                frequency_hz: Some(42.0),
                fields: vec![vector_field(MODE_SHAPE, &mesh, |p| [p[0], 0.0, 0.0])],
            })
            .collect();
        let mut rs = result_set(AnalysisKind::StructuralModal, mesh, steps);
        rs.summary = Summary::StructuralModal(ModalSummary::default());
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert_eq!(images.len(), 6, "3 modes × (contour + deformed)");
        assert_eq!(images[0].file_name, "images/mode_001_mode_shape.png");
        assert_eq!(
            images[1].file_name,
            "images/mode_001_mode_shape_deformed.png"
        );
        assert!(images[1].caption.contains("deformed"));
        assert!(
            images[5]
                .file_name
                .ends_with("mode_003_mode_shape_deformed.png")
        );
    }

    #[test]
    fn static_deformed_variant_uses_displacement() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![
                linear_field(VON_MISES, &mesh),
                // u = 0.1·x → the deformed box becomes a trapezoid.
                vector_field(DISPLACEMENT, &mesh, |p| [0.1 * p[0], 0.0, 0.0]),
            ],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert_eq!(images.len(), 2, "undeformed + deformed");
        assert!(images[1].file_name.ends_with("_deformed.png"));
        // Non-uniform displacement changes the image.
        assert_ne!(images[0].png, images[1].png);
    }

    #[test]
    fn explicit_deformed_scale_is_respected() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![
                linear_field(VON_MISES, &mesh),
                vector_field(DISPLACEMENT, &mesh, |p| [0.1 * p[0], 0.0, 0.0]),
            ],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let opts = ImageOptions {
            deformed_scale: Some(2.5),
            ..ImageOptions::default()
        };
        let images = render_images(&rs, &opts).expect("render");
        assert_eq!(images.len(), 2);
        assert!(
            images[1].caption.contains("×2.5"),
            "caption must show the literal scale: {}",
            images[1].caption
        );
    }

    #[test]
    fn thermal_caps_six_snapshots() {
        let mesh = unit_box();
        let steps: Vec<ResultStep> = (0..20)
            .map(|t| ResultStep {
                id: format!("t_{t:06}"),
                label: format!("t = {t} s"),
                time: Some(f64::from(t)),
                frequency_hz: None,
                fields: vec![linear_field(TEMPERATURE, &mesh)],
            })
            .collect();
        let mut rs = result_set(AnalysisKind::ThermalTransient, mesh, steps);
        rs.summary = Summary::Thermal(ThermalSummary::default());
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert_eq!(images.len(), 6, "capped at MAX_SNAPSHOTS");
        assert_eq!(images[0].file_name, "images/t_000000_temperature.png");
        assert_eq!(images[5].file_name, "images/t_000019_temperature.png");
    }

    #[test]
    fn cfd_renders_pressure_and_velocity_from_patches() {
        // One square patch with 2 triangles, cell pressure + point velocity.
        let patch = SurfacePatch {
            name: "outlet".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.0, 1.0, 0.0],
                ],
                connectivity: vec![0, 1, 2, 0, 2, 3],
                offsets: vec![0, 3, 6],
                cell_types: vec![5, 5],
            },
            point_fields: vec![Field::scalar(
                VELOCITY,
                Location::Point,
                vec![1.0, 0.0, 0.0, 2.0, 0.0, 0.0, 3.0, 0.0, 0.0, 4.0, 0.0, 0.0],
            )],
            cell_fields: vec![Field::scalar(PRESSURE, Location::Cell, vec![100.0, 200.0])],
        };
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: Vec::new(),
        };
        let rs = ResultSet {
            analysis: AnalysisKind::CfdIncompressibleSteady,
            mesh: ResultMesh::Unstructured {
                internal: Arc::new(UnstructuredMesh::default()),
                patches: vec![patch],
            },
            steps: vec![step],
            summary: Summary::Cfd(CfdSummary::default()),
        };
        let images = render_images(&rs, &ImageOptions::default()).expect("render");
        assert_eq!(images.len(), 2, "pressure + velocity");
        assert_eq!(images[0].file_name, "images/static_p.png");
        assert_eq!(images[1].file_name, "images/static_U.png");
        assert!(images[0].caption.contains("Pressure [Pa]"));
        assert!(images[1].caption.contains("Velocity magnitude [m/s]"));
        let (_, _, rgb) = decode(&images[0].png);
        // Pressure is cell data → flat triangles, and something is drawn.
        assert!(
            !rgb.iter().all(|&c| c == 255),
            "pressure image is not empty"
        );
    }

    #[test]
    fn too_small_images_are_rejected() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field(VON_MISES, &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        for (width, height) in [(0, 720), (960, 0)] {
            let opts = ImageOptions {
                width,
                height,
                ..ImageOptions::default()
            };
            assert!(render_images(&rs, &opts).is_err(), "{width}x{height}");
        }
        // Still no panic for a 40×20 image that fits the legend check.
        let opts = ImageOptions {
            width: 40,
            height: 20,
            ..ImageOptions::default()
        };
        assert!(render_images(&rs, &opts).is_err());
    }

    #[test]
    fn views_bitfield_selects_panel_count() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field(VON_MISES, &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        for (views, expected) in [
            (VIEW_ISO, 1),
            (VIEW_X_FRONT | VIEW_Z_TOP, 1),
            (VIEW_ALL, 1),
            (0, 1), // 0 means all views, still one image per (step, field)
        ] {
            let opts = ImageOptions {
                views,
                ..ImageOptions::default()
            };
            let images = render_images(&rs, &opts).expect("render");
            assert_eq!(images.len(), expected, "views = {views:#b}");
        }
        // But the number of panels differs: with a single view the model is
        // much larger on screen. Compare the drawn area fraction.
        let drawn_fraction = |views: u32| -> f64 {
            let opts = ImageOptions {
                views,
                ..ImageOptions::default()
            };
            let images = render_images(&rs, &opts).expect("render");
            let (_, _, rgb) = decode(&images[0].png);
            let n = rgb.len() / 3;
            rgb.as_chunks::<3>()
                .0
                .iter()
                .filter(|c| !is_white(**c))
                .count() as f64
                / n as f64
        };
        let single = drawn_fraction(VIEW_X_FRONT);
        let three = drawn_fraction(VIEW_ALL);
        assert!(
            single > three * 1.5,
            "single view should fill much more of the frame: {single} vs {three}"
        );
    }

    #[test]
    fn format_value_covers_legend_cases() {
        assert_eq!(format_value(0.0), "0");
        assert_eq!(format_value(1234.0), "1234");
        assert_eq!(format_value(12.345), "12.35");
        assert_eq!(format_value(0.0123), "0.0123");
        assert_eq!(format_value(123456.0), "1.23e5");
        assert_eq!(format_value(-0.00025), "-2.50e-4");
        assert_eq!(format_value(f64::INFINITY), "0");
        assert_eq!(format_value(f64::NAN), "0");
    }

    #[test]
    fn glyphs_exist_for_all_font_characters() {
        for ch in "0123456789.e-+".chars() {
            assert!(glyph(ch).is_some(), "missing glyph '{ch}'");
        }
        assert!(glyph('x').is_none());
    }

    /// Samples a rendered image on a coarse grid as text (for the snapshot).
    fn sample_grid(png: &[u8], cols: usize, rows: usize) -> String {
        let (width, height, rgb) = decode(png);
        let mut out = String::new();
        for r in 0..rows {
            for c in 0..cols {
                let x = ((c as u32 + 1) * width / (cols as u32 + 1)).min(width - 1);
                let y = ((r as u32 + 1) * height / (rows as u32 + 1)).min(height - 1);
                let p = pixel(&rgb, width, x, y);
                if c > 0 {
                    out.push(' ');
                }
                out.push_str(&format!("{:02x}{:02x}{:02x}", p[0], p[1], p[2]));
            }
            out.push('\n');
        }
        out
    }

    #[test]
    fn small_render_snapshot() {
        let mesh = unit_box();
        let step = ResultStep {
            id: "static".to_owned(),
            label: "static".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![linear_field(VON_MISES, &mesh)],
        };
        let rs = result_set(AnalysisKind::StructuralStatic, mesh, vec![step]);
        let opts = ImageOptions {
            width: 256,
            height: 192,
            colormap: Colormap::Turbo,
            ..ImageOptions::default()
        };
        let images = render_images(&rs, &opts).expect("render");
        assert_eq!(images.len(), 1);
        let (w, h, _rgb) = decode(&images[0].png);
        assert_eq!((w, h), (256, 192));
        insta::assert_snapshot!(sample_grid(&images[0].png, 10, 6));
    }
}
