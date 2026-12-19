//! GUI rendering — task M4-03 (decision D16).
//!
//! The 3D scene is rendered into an **offscreen wgpu texture** (color +
//! depth, 4× MSAA, resolved) which is displayed as a plain egui image in the
//! central panel. All wgpu code of the workspace lives in
//! [`renderer`]; the panels and `app.rs` only use the
//! [`Viewport`] facade (and the GPU-free [`SceneData`] / [`UploadTracker`]
//! parts of this module).
//!
//! # The `SceneData` contract (filled by task M4-04)
//!
//! [`SceneData`] is the *single* shape the renderer accepts. Task M4-04
//! (`build_scene` in `scene.rs`) must produce it:
//!
//! * `positions`/`normals`/`colors`: per-vertex `f32` arrays of **equal
//!   length** (`normals` may contain zero vectors for degenerate faces;
//!   `colors` are sRGB components in 0..1, computed from nodal values with a
//!   `fema_post` [`ColorScale`] — see [`colors_from_nodal`]),
//! * `indices`: flat triangle list (`3 × n_triangles` entries, all <
//!   `positions.len()`),
//! * `line_positions`/`line_indices`: the mesh edges as a flat line list
//!   (`2 × n_segments` entries), drawn 1 px in `line_color`,
//! * `face_ranges`: per-face triangle indices (face tag → indices into the
//!   triangle list), filled by task M4-04's `build_scene` for selection /
//!   group bookkeeping; the constructors here leave it empty,
//! * `bounds`: the `f64` scene AABB in model units (used for camera fit and
//!   later for picking).
//!
//! Uploading happens once per [`crate::state::AppState::scene_version`]
//! bump (contracts §16); [`Viewport::upload`] skips duplicates through
//! [`UploadTracker`]. Scene changes include *step/field selections*
//! (`results_view::select_step` / `select_field` bump `scene_version` via
//! [`AppState::touch_scene`](crate::state::AppState::touch_scene)): the
//! contour scene is built from the selected step and field, so a selection
//! without a bump would leave a stale viewport.

pub mod renderer;

use std::collections::BTreeMap;

use fema_core::ids::{EntityTag, NodeIdx};
use fema_core::math::Aabb;
use fema_post::viz::{ColorScale, SkinMesh};
use tracing::{debug, warn};

use crate::camera::Camera;
use crate::glyphs::GlyphData;
use crate::state::ViewSettings;

pub use renderer::{LineVertex, MeshVertex, OverlayFlags, Renderer, RendererArgs};

/// Viewport background color (sRGB components; the clear value of the
/// offscreen color target).
pub const BACKGROUND: [f32; 3] = [0.94, 0.94, 0.95];

/// Neutral fallback vertex color for scenes without a value field.
const DEFAULT_COLOR: [f32; 3] = [0.63, 0.66, 0.71];

/// A CPU-side renderable scene (contracts §16; built by task M4-04 — see the
/// module documentation for the exact contract).
#[derive(Debug, Clone, PartialEq)]
pub struct SceneData {
    /// Vertex positions in model units (meters), parallel to `normals` and
    /// `colors`.
    pub positions: Vec<[f32; 3]>,
    /// Per-vertex smooth normals (unit length; zero for degenerate faces).
    pub normals: Vec<[f32; 3]>,
    /// Per-vertex colors (sRGB components 0..1), parallel to `positions`.
    pub colors: Vec<[f32; 3]>,
    /// Optional selection-neutral per-vertex colors for overlay-free viewport
    /// captures (M4-25, additive). When `Some`, it is parallel to `colors`
    /// and carries the same group/quality/contour colors without the selected
    /// face highlight; the renderer uses it for capture renders that suppress
    /// selection overlays. `None` means no selection highlight is present (or
    /// the scene was built outside the selection-aware scene builder).
    pub capture_colors: Option<Vec<[f32; 3]>>,
    /// Flat triangle list: `indices[3k..3k+3]` index one triangle CCW.
    pub indices: Vec<u32>,
    /// Vertex positions of the edge lines (mesh edges), parallel list of
    /// points referenced by `line_indices`.
    pub line_positions: Vec<[f32; 3]>,
    /// Flat line list: `line_indices[2k..2k+2]` index one segment.
    pub line_indices: Vec<u32>,
    /// Line color (sRGB components 0..1).
    pub line_color: [f32; 3],
    /// Per-face triangle ranges (additive, task M4-04): face tag → the
    /// indices of that face's triangles in the flat `indices` triangle list
    /// (`0..` triangle count, *not* vertex indices). Filled by
    /// `scene::build_scene`; the constructors leave it empty.
    pub face_ranges: BTreeMap<EntityTag, Vec<u32>>,
    /// Scene AABB in model units (`f64`); empty when the scene has no points.
    pub bounds: Aabb,
}

impl SceneData {
    /// An empty scene (nothing is drawn; the viewport shows the background).
    #[must_use]
    pub fn empty() -> Self {
        Self {
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            capture_colors: None,
            indices: Vec::new(),
            line_positions: Vec::new(),
            line_indices: Vec::new(),
            line_color: [0.1, 0.1, 0.1],
            face_ranges: BTreeMap::new(),
            bounds: Aabb::empty(),
        }
    }

    /// Whether all indices are in range and the parallel vertex arrays have
    /// equal length. Checked (debug-asserted) before upload.
    #[must_use]
    pub fn is_consistent(&self) -> bool {
        let n_vertices = self.positions.len();
        self.normals.len() == n_vertices
            && self.colors.len() == n_vertices
            && self
                .capture_colors
                .as_ref()
                .is_none_or(|colors| colors.len() == n_vertices)
            && self.indices.len().is_multiple_of(3)
            && self.indices.iter().all(|&i| (i as usize) < n_vertices)
            && self.line_indices.len().is_multiple_of(2)
            && self
                .line_indices
                .iter()
                .all(|&i| (i as usize) < self.line_positions.len())
    }

    /// Builds a scene from a boundary [`SkinMesh`] (task M2-12) with neutral
    /// fallback colors; see [`SceneData::from_skin_with_values`] for the
    /// result-contour variant.
    ///
    /// Normals are smooth per-vertex (area-weighted average of the adjacent
    /// triangle normals, [`smooth_normals`]); the bounds are the skin's.
    #[must_use]
    pub fn from_skin(skin: &SkinMesh) -> Self {
        Self::from_skin_with_values(skin, None, None)
    }

    /// Builds a scene from a boundary [`SkinMesh`], coloring each skin vertex
    /// from the nodal value of its mesh node through `scale` (sRGB bytes
    /// scaled to 0..1). When `values`/`scale` are `None`, neutral fallback
    /// colors are used instead.
    #[must_use]
    pub fn from_skin_with_values(
        skin: &SkinMesh,
        values: Option<&[f64]>,
        scale: Option<&ColorScale>,
    ) -> Self {
        let colors = match (values, scale) {
            (Some(values), Some(scale)) => colors_from_nodal(values, &skin.node_of_vertex, scale),
            _ => vec![DEFAULT_COLOR; skin.positions.len()],
        };
        let positions: Vec<[f32; 3]> = skin
            .positions
            .iter()
            .map(|&p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();
        let indices: Vec<u32> = skin.triangles.iter().flatten().copied().collect();
        let normals = smooth_normals(&positions, &indices);
        Self {
            bounds: Aabb::from_points(&skin.positions),
            line_positions: Vec::new(),
            line_indices: Vec::new(),
            line_color: [0.1, 0.1, 0.1],
            face_ranges: BTreeMap::new(),
            positions,
            normals,
            colors,
            capture_colors: None,
            indices,
        }
    }
}

/// The hovered-face overlay data (task M4-05, additive to M4-03): the
/// hovered face's triangles expanded into the renderer's vertex format with
/// their scene colors brightened by
/// [`scene::HOVER_BRIGHTEN`](crate::scene::HOVER_BRIGHTEN), drawn as a second
/// small draw over the mesh (see `renderer.rs`).
///
/// Why an overlay instead of recoloring the scene: a hover change must not
/// rebuild or re-upload the scene (contracts §16 `scene_version`), and a
/// per-face uniform can't work per-triangle. A second draw of just that
/// face's triangles is the simplest correct option — tiny upload, exact
/// per-triangle colors, occlusion preserved by the depth test.
#[derive(Debug, Clone, PartialEq)]
pub struct HoverOverlay {
    /// The hovered face tag (bookkeeping; callers key their caches on it).
    pub face: EntityTag,
    /// Expanded vertices of the face's triangles (brightened colors).
    pub vertices: Vec<MeshVertex>,
    /// Flat index list over `vertices`, three per triangle.
    pub indices: Vec<u32>,
}

/// Builds the hover overlay for `face` from the scene's `face_ranges`.
/// `None` when the face is unknown to the scene or has no triangles (the
/// renderer then draws without an overlay).
///
/// The scene colors are reused and brightened, so the highlight matches the
/// pre-M4-05 recoloring behavior (hover over a grouped face brightens the
/// group color). Selected faces are excluded by the *call site*
/// (`app.rs`), because the selection color must not be brightened.
#[must_use]
pub fn hover_overlay(scene: &SceneData, face: EntityTag) -> Option<HoverOverlay> {
    let triangles = scene.face_ranges.get(&face)?;
    if triangles.is_empty() {
        return None;
    }
    let mut overlay = HoverOverlay {
        face,
        vertices: Vec::with_capacity(triangles.len() * 3),
        indices: Vec::with_capacity(triangles.len() * 3),
    };
    for &t in triangles {
        // SceneData's flat layout: triangle t occupies vertices 3t..3t+3 of
        // `indices` and `positions` (per-triangle expansion in `scene.rs`).
        let base = t as usize * 3;
        // A triangle index outside the flat list means an inconsistent
        // scene: produce no overlay instead of panicking.
        let corners = scene.indices.get(base..base + 3)?;
        let start = overlay.vertices.len() as u32;
        for &vertex in corners {
            let v = vertex as usize;
            let &position = scene.positions.get(v)?;
            let &normal = scene.normals.get(v)?;
            let &color = scene.colors.get(v)?;
            overlay.vertices.push(MeshVertex {
                position,
                normal,
                color: crate::scene::brighten(color),
            });
        }
        overlay.indices.extend([start, start + 1, start + 2]);
    }
    Some(overlay)
}

/// Computes smooth per-vertex normals over a flat triangle list: the
/// (unnormalized, area-weighted) triangle normals are accumulated per vertex
/// and the sums are normalized; degenerate faces contribute nothing and
/// keep their vertices' normal at zero.
#[must_use]
pub fn smooth_normals(positions: &[[f32; 3]], indices: &[u32]) -> Vec<[f32; 3]> {
    let mut normals = vec![[0.0_f32; 3]; positions.len()];
    for [i0, i1, i2] in indices.as_chunks::<3>().0 {
        let corners = [*i0, *i1, *i2];
        if corners.iter().any(|&i| (i as usize) >= positions.len()) {
            continue; // malformed input: skip instead of panicking
        }
        let [a, b, c] = corners.map(|i| positions[i as usize]);
        let u = glam::Vec3::from_array(b) - glam::Vec3::from_array(a);
        let v = glam::Vec3::from_array(c) - glam::Vec3::from_array(a);
        // |u × v| / 2 is the triangle area, so the raw cross products weight
        // each face normal exactly by its area.
        let n = u.cross(v);
        for i in corners {
            let idx = i as usize;
            let acc = glam::Vec3::from_array(normals[idx]);
            normals[idx] = (acc + n).to_array();
        }
    }
    normals
        .iter_mut()
        .for_each(|n| *n = glam::Vec3::from_array(*n).normalize_or_zero().to_array());
    normals
}

/// Colors skin vertices from nodal values: `node_of_vertex[v]` selects the
/// value for skin vertex `v`, which `scale` maps through the colormap to
/// sRGB bytes returned as `f32` components in 0..1. Nodes without a value
/// map to the low end of the scale.
#[must_use]
pub fn colors_from_nodal(
    values: &[f64],
    node_of_vertex: &[NodeIdx],
    scale: &ColorScale,
) -> Vec<[f32; 3]> {
    node_of_vertex
        .iter()
        .map(|&node| {
            let value = values.get(node as usize).copied().unwrap_or(scale.min);
            let [r, g, b] = scale.color(value);
            [r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0]
        })
        .collect()
}

/// Tracks which `scene_version` has been uploaded to the GPU so duplicate
/// uploads are skipped (contracts §16: upload once per `scene_version`
/// bump). Pure CPU state — unit-tested without a GPU.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct UploadTracker {
    /// `scene_version` of the last (attempted) upload.
    last_version: Option<u64>,
    /// Number of uploads performed (the mock counter of the tests).
    pub uploads: u64,
}

impl UploadTracker {
    /// An empty tracker: the first request always uploads.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns whether the scene with `scene_version` must be uploaded
    /// (first request or a changed version) and records the attempt.
    pub fn needs_upload(&mut self, scene_version: u64) -> bool {
        if self.last_version == Some(scene_version) {
            debug!(scene_version, "scene already uploaded; skipping");
            return false;
        }
        self.last_version = Some(scene_version);
        self.uploads += 1;
        true
    }

    /// Forces the next request to upload again (after a renderer rebuild,
    /// where the GPU buffers were lost).
    pub fn invalidate(&mut self) {
        self.last_version = None;
    }

    /// Records `scene_version` as already represented without a fresh upload
    /// (e.g. an in-place vertex-color update consumed an external version
    /// bump), so the next matching [`Viewport::upload`] is skipped.
    pub fn record_version(&mut self, scene_version: u64) {
        self.last_version = Some(scene_version);
    }
}

/// What makes a frame worth re-rendering: camera, view settings and viewport
/// size (plus `Viewport::needs_redraw` for scene uploads and rebuilds).
///
/// Extending `ViewSettings` automatically extends this signature; later
/// tasks (animation clocks etc.) add their own dirty triggers by calling
/// [`Viewport::request_redraw`].
#[derive(Debug, Clone, PartialEq)]
struct RenderSignature {
    view: ViewSettings,
    size: [u32; 2],
}

/// Facade between the GUI app and the offscreen wgpu [`Renderer`].
///
/// Owns the renderer (created lazily on the first frame), the
/// [`UploadTracker`] and the re-render bookkeeping: GPU work only happens
/// when camera / view settings / size changed, when a scene was uploaded, or
/// after a renderer rebuild; otherwise the last egui texture is reused and
/// egui repaints cheaply.
pub struct Viewport {
    args: RendererArgs,
    renderer: Option<Renderer>,
    /// Set when adapter/device creation failed: no retries, placeholder panel.
    creation_failed: bool,
    tracker: UploadTracker,
    /// Scene waiting for a renderer (created later or rebuilt).
    pending_scene: Option<SceneData>,
    /// Hover overlay waiting for a renderer (task M4-05): the last overlay
    /// passed to [`Viewport::set_hover`], re-applied whenever the renderer
    /// is (re)created, exactly like `pending_scene`.
    pending_hover: Option<HoverOverlay>,
    /// Colored line overlay waiting for a renderer / currently uploaded
    /// (M4-20/M4-22 glyphs, streamlines, original wireframe).
    pending_overlay_lines: Option<GlyphData>,
    /// `(key, has_overlay)` of the last [`Viewport::set_overlay_lines`] call
    /// so unchanged overlays are not re-uploaded.
    overlay_key: Option<(u64, bool)>,
    /// Which `(scene_version, hovered face)` the current `pending_hover`
    /// mirrors — the gate that keeps per-frame hover queries from causing
    /// GPU work (idempotent for unchanged hover state).
    hover: Option<(u64, Option<EntityTag>)>,
    needs_redraw: bool,
    /// Number of in-place vertex-color updates applied (M4-18 fast path).
    color_updates: u64,
    /// Number of in-place vertex-position updates applied (M4-19 fast path).
    position_updates: u64,
    /// Signature and texture id of the last completed render.
    last: Option<(RenderSignature, egui::TextureId)>,
}

impl Viewport {
    /// An empty viewport without a renderer; the renderer is created on the
    /// first [`Viewport::render`] call.
    #[must_use]
    pub fn new() -> Self {
        Self {
            args: RendererArgs::default(),
            renderer: None,
            creation_failed: false,
            tracker: UploadTracker::new(),
            pending_scene: None,
            pending_hover: None,
            pending_overlay_lines: None,
            overlay_key: None,
            hover: None,
            needs_redraw: true,
            color_updates: 0,
            position_updates: 0,
            last: None,
        }
    }

    /// A viewport that tries the given adapter arguments first.
    #[must_use]
    pub fn with_args(args: RendererArgs) -> Self {
        Self {
            args,
            ..Self::new()
        }
    }

    /// Uploads the scene for `scene_version` (contracts §16): skipped when
    /// that version is already uploaded. When no renderer exists yet the
    /// scene is kept and uploaded as soon as one is available.
    pub fn upload(&mut self, scene_version: u64, scene: &SceneData) {
        if !self.tracker.needs_upload(scene_version) {
            return;
        }
        debug!(
            scene_version,
            triangles = scene.indices.len() / 3,
            "scene upload queued"
        );
        self.pending_scene = Some(scene.clone());
        self.needs_redraw = true;
        if let Some(renderer) = &mut self.renderer {
            renderer.upload(scene);
        }
    }

    /// Uploads the hovered-face overlay for `scene_version` (task M4-05,
    /// additive to M4-03): a hover change requests a re-render but does **not**
    /// touch the scene upload path — the overlay is a separate small buffer.
    ///
    /// Skipped (no GPU work, no redraw request) when both `scene_version`
    /// and the hovered face are unchanged since the last call, so calling
    /// this every frame with an unchanged hover is free. When the renderer
    /// does not exist yet, the overlay is kept (`pending_hover`) and applied
    /// as soon as one is created.
    pub fn set_hover(&mut self, scene_version: u64, overlay: Option<HoverOverlay>) {
        let face = overlay.as_ref().map(|o| o.face);
        if self
            .hover
            .as_ref()
            .is_some_and(|(v, f)| *v == scene_version && *f == face)
        {
            return;
        }
        self.hover = Some((scene_version, face));
        debug!(scene_version, face = ?face, "hover overlay updated");
        self.pending_hover = overlay;
        self.needs_redraw = true;
        if let Some(renderer) = &mut self.renderer {
            renderer.set_hover(self.pending_hover.as_ref());
        }
    }

    /// Uploads (or clears) the colored line overlay for `key` (M4-20/M4-22):
    /// vector glyphs, streamlines and/or the undeformed wireframe. Skipped
    /// when `(key, has_overlay)` matches the previous call so an unchanged
    /// overlay costs no GPU work; `key` should change whenever the overlay
    /// content changes.
    pub fn set_overlay_lines(&mut self, key: u64, glyphs: Option<&GlyphData>) {
        let has_overlay = glyphs.is_some_and(|glyphs| !glyphs.is_empty());
        if self.overlay_key == Some((key, has_overlay)) {
            return;
        }
        self.overlay_key = Some((key, has_overlay));
        self.pending_overlay_lines = if has_overlay { glyphs.cloned() } else { None };
        self.needs_redraw = true;
        if let Some(renderer) = &mut self.renderer {
            renderer.set_overlay_lines(self.pending_overlay_lines.as_ref());
        }
    }

    /// The hovered face of the last [`Viewport::set_hover`] call (CPU-side
    /// bookkeeping; used by tests and the app's idempotence checks).
    #[must_use]
    pub fn hover_face(&self) -> Option<EntityTag> {
        self.hover.as_ref().and_then(|(_, face)| *face)
    }

    /// Replaces only the scene mesh's per-vertex colors (M4-18 contour fast
    /// path): the renderer's color buffer is rewritten in place without
    /// re-uploading geometry/indices, the pending scene copy is kept in sync
    /// for a later renderer rebuild, and a redraw is requested.
    ///
    /// The scene upload counter ([`Viewport::uploads`]) is not incremented;
    /// the number of successful color updates is tracked by
    /// [`Viewport::color_updates`]. The hover overlay cache is invalidated so
    /// its brightened colors refresh from the new scene colors.
    ///
    /// Returns whether the colors were applied to the pending scene or the
    /// GPU buffer.
    pub fn update_colors(&mut self, colors: &[[f32; 3]]) -> bool {
        self.update_colors_with_capture(colors, None)
    }

    /// [`Viewport::update_colors`] with optional selection-neutral colors for
    /// overlay-free captures (M4-25): `capture_colors` replaces the pending
    /// scene's and renderer's capture color buffer (or clears it when `None`).
    /// Both slices must match the scene vertex count.
    pub fn update_colors_with_capture(
        &mut self,
        colors: &[[f32; 3]],
        capture_colors: Option<&[[f32; 3]]>,
    ) -> bool {
        if capture_colors.is_some_and(|capture| capture.len() != colors.len()) {
            warn!(
                vertices = colors.len(),
                capture_vertices = capture_colors.map_or(0, |capture| capture.len()),
                "vertex color update has mismatched capture colors; keeping the uploaded colors"
            );
            return false;
        }
        let mut updated = false;
        if let Some(scene) = &mut self.pending_scene
            && scene.colors.len() == colors.len()
        {
            scene.colors.clone_from_slice(colors);
            scene.capture_colors = capture_colors.map(|capture| capture.to_vec());
            updated = true;
        }
        if let Some(renderer) = &mut self.renderer {
            updated |= renderer.update_vertex_colors_with_capture(colors, capture_colors);
        }
        if updated {
            self.color_updates += 1;
            self.hover = None;
            self.needs_redraw = true;
        } else {
            warn!(
                vertices = colors.len(),
                "vertex color update skipped: no uploaded mesh of matching size"
            );
        }
        updated
    }

    /// [`Viewport::update_colors`] for an externally bumped `scene_version`
    /// (M4-18 fast path): when the colors were applied, records `scene_version`
    /// in the upload tracker so the next [`Viewport::upload`] for that
    /// version does not re-upload the unchanged geometry.
    pub fn update_colors_for_version(&mut self, scene_version: u64, colors: &[[f32; 3]]) -> bool {
        self.update_colors_for_version_with_capture(scene_version, colors, None)
    }

    /// [`Viewport::update_colors_for_version`] with optional selection-neutral
    /// capture colors (M4-25).
    pub fn update_colors_for_version_with_capture(
        &mut self,
        scene_version: u64,
        colors: &[[f32; 3]],
        capture_colors: Option<&[[f32; 3]]>,
    ) -> bool {
        let updated = self.update_colors_with_capture(colors, capture_colors);
        if updated {
            self.tracker.record_version(scene_version);
        }
        updated
    }

    /// Number of in-place vertex-color updates applied so far (M4-18 fast
    /// path counter; CPU-side test hook).
    #[must_use]
    pub fn color_updates(&self) -> u64 {
        self.color_updates
    }

    /// Replaces only the scene mesh's vertex positions, normals and
    /// edge-line positions (M4-19 animation fast path): the renderer's
    /// geometry/line vertex buffers are rewritten in place without
    /// re-uploading colors/indices, the pending scene copy is kept in sync
    /// for a later renderer rebuild, and a redraw is requested. Everything
    /// else in `scene` (colors, indices, face ranges, bounds) is ignored —
    /// the caller guarantees it is unchanged.
    ///
    /// Like [`Viewport::update_colors_for_version`], `scene_version` is
    /// recorded in the upload tracker when the update applied, so the next
    /// [`Viewport::upload`] for that version does not re-upload. The scene
    /// upload counter ([`Viewport::uploads`]) is not incremented; the
    /// number of successful updates is tracked by
    /// [`Viewport::position_updates`]. The hover overlay cache is
    /// invalidated so the overlay rebuilds from the new positions.
    ///
    /// Returns whether the positions were applied to the pending scene or
    /// the GPU buffers.
    pub fn update_positions_for_version(&mut self, scene_version: u64, scene: &SceneData) -> bool {
        let mut updated = false;
        if let Some(pending) = &mut self.pending_scene
            && pending.positions.len() == scene.positions.len()
            && pending.normals.len() == scene.normals.len()
            && pending.line_positions.len() == scene.line_positions.len()
        {
            pending.positions.clone_from_slice(&scene.positions);
            pending.normals.clone_from_slice(&scene.normals);
            pending
                .line_positions
                .clone_from_slice(&scene.line_positions);
            updated = true;
        }
        if let Some(renderer) = &mut self.renderer {
            updated |= renderer.update_vertex_positions(
                &scene.positions,
                &scene.normals,
                &scene.line_positions,
            );
        }
        if updated {
            self.position_updates += 1;
            self.hover = None;
            self.needs_redraw = true;
            self.tracker.record_version(scene_version);
        } else {
            warn!(
                vertices = scene.positions.len(),
                "vertex position update skipped: no uploaded mesh of matching size"
            );
        }
        updated
    }

    /// Number of in-place vertex-position updates applied so far (M4-19
    /// fast path counter; CPU-side test hook).
    #[must_use]
    pub fn position_updates(&self) -> u64 {
        self.position_updates
    }

    /// Requests a re-render on the next frame (for dirty flags outside the
    /// [`RenderSignature`], e.g. animation clocks).
    pub fn request_redraw(&mut self) {
        self.needs_redraw = true;
    }

    /// Number of scene uploads performed so far (additive, task M4-04: the
    /// rebuild-policy call-site tests use it as a CPU-side counter).
    #[must_use]
    pub fn uploads(&self) -> u64 {
        self.tracker.uploads
    }

    /// Renders (or reuses) the viewport image and returns the egui texture
    /// id to draw.
    ///
    /// `size` is the central panel's size in *physical* pixels; degenerate
    /// (zero) sizes are skipped and the previous texture is returned.
    ///
    /// Camera / view settings / size changes re-render; `egui::TextureId`
    /// resolution otherwise costs nothing. On a GPU error the renderer is
    /// rebuilt once and the frame retried (documented single retry); if that
    /// also fails, the viewport is disabled (placeholder panel) — no panic.
    pub fn render(
        &mut self,
        ctx: &egui::Context,
        camera: &Camera,
        view: &ViewSettings,
        size: [u32; 2],
    ) -> Option<egui::TextureId> {
        if size[0] == 0 || size[1] == 0 {
            return self.texture_id();
        }
        if self.renderer.is_none() && !self.creation_failed {
            self.create_renderer();
        }

        let signature = RenderSignature {
            view: view.clone(),
            size,
        };
        if !self.needs_redraw
            && self
                .last
                .as_ref()
                .is_some_and(|(last, _)| last == &signature)
        {
            return self.texture_id();
        }

        let id = match self
            .renderer
            .as_mut()
            .map(|r| r.render(ctx, camera, view, size))
        {
            Some(Some(id)) => Some(id),
            // The renderer existed but errored: rebuild once and retry.
            Some(None) => {
                self.rebuild();
                self.renderer
                    .as_mut()
                    .and_then(|r| r.render(ctx, camera, view, size))
            }
            // No renderer (creation failed): placeholder, no retries.
            None => None,
        };
        let id = id?;
        self.needs_redraw = false;
        self.last = Some((signature, id));
        Some(id)
    }

    /// The egui texture id of the last rendered frame, if any.
    #[must_use]
    pub fn texture_id(&self) -> Option<egui::TextureId> {
        self.renderer.as_ref().and_then(Renderer::texture_id)
    }

    /// The underlying offscreen renderer, if one has been created (M4-25
    /// viewport export uses this for a fresh overlay-free capture render).
    #[must_use]
    pub fn renderer(&self) -> Option<&Renderer> {
        self.renderer.as_ref()
    }

    /// Creates the renderer; a failure disables the viewport for good
    /// (logged once — graceful degradation without a GPU).
    fn create_renderer(&mut self) {
        match Renderer::new(self.args) {
            Ok(mut renderer) => {
                if let Some(scene) = &self.pending_scene {
                    renderer.upload(scene);
                }
                renderer.set_hover(self.pending_hover.as_ref());
                renderer.set_overlay_lines(self.pending_overlay_lines.as_ref());
                self.renderer = Some(renderer);
            }
            Err(err) => {
                tracing::warn!(
                    error = %err,
                    "no usable GPU adapter; the 3D viewport stays disabled"
                );
                self.creation_failed = true;
            }
        }
    }

    /// Drops and re-creates the renderer (device loss): logs, re-uploads the
    /// pending scene and re-renders on the next call. The tracker is
    /// invalidated so the next [`Viewport::upload`] really uploads again.
    fn rebuild(&mut self) {
        warn!("rebuilding the offscreen renderer after a GPU error");
        self.tracker.invalidate();
        self.last = None;
        match Renderer::new(self.args) {
            Ok(mut renderer) => {
                if let Some(scene) = &self.pending_scene {
                    renderer.upload(scene);
                }
                renderer.set_hover(self.pending_hover.as_ref());
                renderer.set_overlay_lines(self.pending_overlay_lines.as_ref());
                self.renderer = Some(renderer);
            }
            Err(err) => {
                warn!(error = %err, "renderer rebuild failed; the 3D viewport is disabled");
                self.renderer = None;
                self.creation_failed = true;
            }
        }
    }
}

impl Default for Viewport {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_post::viz::Colormap;
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// A grayscale value scale over [0, 100].
    fn gray_scale() -> ColorScale {
        ColorScale {
            min: 0.0,
            max: 100.0,
            colormap: Colormap::Grayscale,
            bands: None,
        }
    }

    #[test]
    fn smooth_normals_of_axis_aligned_quad_point_out() {
        // A quad in the z = 0 plane, two CCW triangles.
        let positions = vec![
            [0.0_f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let indices = vec![0_u32, 1, 2, 0, 2, 3];

        let normals = smooth_normals(&positions, &indices);

        assert_eq!(normals.len(), 4);
        for normal in &normals {
            assert_relative_eq!(normal[0], 0.0, epsilon = 1.0e-6);
            assert_relative_eq!(normal[1], 0.0, epsilon = 1.0e-6);
            assert_relative_eq!(normal[2], 1.0, epsilon = 1.0e-6);
        }
    }

    #[test]
    fn smooth_normals_survive_degenerate_triangles() {
        // One good triangle + one zero-area triangle sharing a vertex.
        let positions = vec![[0.0_f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let indices = vec![0_u32, 1, 2, 0, 1, 1];

        let normals = smooth_normals(&positions, &indices);

        assert_eq!(normals.len(), 3);
        assert_relative_eq!(normals[0][2], 1.0, epsilon = 1.0e-6);
        assert_relative_eq!(normals[2][2], 1.0, epsilon = 1.0e-6);
        let length = (normals[1][0] * normals[1][0]
            + normals[1][1] * normals[1][1]
            + normals[1][2] * normals[1][2])
            .sqrt();
        assert_relative_eq!(length, 1.0, epsilon = 1.0e-6);
    }

    #[test]
    fn smooth_normals_ignores_out_of_range_indices() {
        let positions = vec![[0.0_f32, 0.0, 0.0]];
        let indices = vec![0_u32, 7, 8];

        let normals = smooth_normals(&positions, &indices);

        assert_eq!(normals.len(), 1);
        assert_eq!(normals[0], [0.0; 3]);
    }

    #[test]
    fn colors_from_nodal_map_values_through_the_scale() {
        // Grayscale: value 0 -> black, 100 -> white, 50 -> mid grey.
        let values = [0.0_f64, 100.0, 50.0];
        let nodes = [0_u32, 1, 2, 99]; // node 99 has no value -> low end

        let colors = colors_from_nodal(&values, &nodes, &gray_scale());

        assert_eq!(colors.len(), 4);
        assert_relative_eq!(colors[0][0], 0.0, epsilon = 1.0 / 255.0);
        assert_relative_eq!(colors[1][0], 1.0, epsilon = 1.0 / 255.0);
        // 128/255 with a relative epsilon of one grey level.
        assert_relative_eq!(colors[2][0], 128.0 / 255.0, epsilon = 1.0 / 255.0);
        assert_relative_eq!(colors[3][0], 0.0, epsilon = 1.0 / 255.0);
        for color in &colors {
            assert_relative_eq!(color[0], color[1], epsilon = 1.0e-6);
            assert_relative_eq!(color[1], color[2], epsilon = 1.0e-6);
        }
    }

    #[test]
    fn scene_from_skin_matches_the_skin_and_colors_the_vertices() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let skin = fema_post::viz::extract_skin(&mesh);

        // Nodal value = 100 * x coordinate, grayscale scale.
        let values: Vec<f64> = mesh.nodes.iter().map(|node| 100.0 * node[0]).collect();
        let scene = SceneData::from_skin_with_values(&skin, Some(&values), Some(&gray_scale()));

        assert_eq!(scene.positions.len(), skin.positions.len());
        assert_eq!(scene.colors.len(), skin.positions.len());
        assert_eq!(scene.normals.len(), skin.positions.len());
        assert_eq!(
            scene.indices,
            skin.triangles.iter().flatten().copied().collect::<Vec<_>>()
        );
        assert_eq!(scene.indices.len(), skin.triangles.len() * 3);
        assert!(scene.is_consistent());
        assert!(scene.line_positions.is_empty(), "M4-04 adds the edges");

        // Colors: vertices at x = 0 are black, at x = 1 white, in between grey.
        for (position, color) in scene.positions.iter().zip(&scene.colors) {
            let expected = position[0].clamp(0.0, 1.0);
            assert_relative_eq!(color[0], expected, epsilon = 1.0 / 255.0);
            assert_relative_eq!(color[1], expected, epsilon = 1.0 / 255.0);
            assert_relative_eq!(color[2], expected, epsilon = 1.0 / 255.0);
        }

        // Normals: unit length (or zero) everywhere.
        for normal in &scene.normals {
            let length =
                (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
            assert!(
                length < 1.0e-5 || (length - 1.0).abs() < 1.0e-5,
                "normal {normal:?}"
            );
        }

        // Bounds match the unit box.
        assert_relative_eq!(scene.bounds.min[0], 0.0, epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.max[0], 1.0, epsilon = 1.0e-12);

        // The neutral variant colors everything with the fallback color.
        let neutral = SceneData::from_skin(&skin);
        assert!(neutral.colors.iter().all(|c| *c == [0.63, 0.66, 0.71]));
        assert_eq!(neutral.positions, scene.positions);
    }

    #[test]
    fn inconsistent_scenes_are_detected() {
        let mut scene = SceneData::empty();
        scene.positions = vec![[0.0; 3]; 2];
        scene.normals = vec![[0.0; 3]; 2];
        scene.colors = vec![[0.0; 3]; 2];
        scene.indices = vec![0, 1, 2]; // 2 is out of range
        assert!(!scene.is_consistent());
        scene.indices = vec![0, 1, 0];
        assert!(scene.is_consistent());
        scene.normals.pop();
        assert!(!scene.is_consistent(), "parallel arrays must match");
    }

    #[test]
    fn upload_tracker_skips_repeated_versions_and_counts() {
        let mut tracker = UploadTracker::new();
        assert_eq!(tracker.uploads, 0);

        assert!(tracker.needs_upload(0), "first upload always happens");
        assert_eq!(tracker.uploads, 1);
        assert!(!tracker.needs_upload(0), "same version is skipped");
        assert_eq!(tracker.uploads, 1, "skips are not counted as uploads");
        assert!(tracker.needs_upload(1), "a bump uploads again");
        assert_eq!(tracker.uploads, 2);
        assert!(!tracker.needs_upload(1));

        tracker.invalidate();
        assert!(tracker.needs_upload(1), "invalidation re-uploads");
        assert_eq!(tracker.uploads, 3);
    }

    /// Task M4-05: the hover overlay is tracked per `(scene_version, face)`.
    /// Unchanged hover state is idempotent (no redraw churn); a scene
    /// version bump re-applies the overlay even for the same face id; the
    /// overlay for a face unknown to the scene (`hover_overlay` → None)
    /// clears it.
    #[test]
    fn set_hover_is_versioned_and_idempotent() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let data = crate::scene::build_scene(
            Some(&mesh),
            None,
            &crate::state::Selection::default(),
            &std::collections::BTreeMap::new(),
        );
        let known = *data.face_ranges.keys().next().expect("the skin has faces");
        let overlay = hover_overlay(&data, known).expect("overlay for a known face");
        assert_eq!(overlay.face, known);
        assert_eq!(overlay.indices.len() % 3, 0);
        // Brightened colors differ from the scene's base colors.
        assert_ne!(
            overlay.vertices[0].color, data.colors[overlay.indices[0] as usize],
            "the overlay must brighten the scene color"
        );

        let mut viewport = Viewport::new();
        viewport.set_hover(5, Some(overlay.clone()));
        assert_eq!(viewport.hover_face(), Some(known));
        assert!(viewport.pending_hover.is_some());

        // Same (version, face): idempotent, the stored overlay is untouched.
        let pending_before = viewport.pending_hover.clone();
        viewport.set_hover(5, Some(overlay));
        assert_eq!(viewport.pending_hover, pending_before);

        // Different version: re-applied (geometry may have changed).
        viewport.set_hover(6, hover_overlay(&data, known));
        assert_eq!(viewport.hover_face(), Some(known));

        // Unknown face: clears.
        viewport.set_hover(6, None);
        assert_eq!(viewport.hover_face(), None);
        assert!(viewport.pending_hover.is_none());
    }

    /// W10-4: the colored-line overlay cache keys on `(key, has_overlay)`;
    /// the same key/presence is skipped, while a new key (e.g. result reload)
    /// re-uploads even when both overlays are non-empty.
    #[test]
    fn overlay_lines_reupload_when_key_changes_even_with_same_presence() {
        let glyphs = GlyphData {
            line_vertices: vec![[0.0; 3]; 2],
            indices: vec![0, 1],
            colors: vec![[1, 2, 3]; 2],
        };
        let mut viewport = Viewport::new();
        viewport.set_overlay_lines(1, Some(&glyphs));
        assert_eq!(viewport.pending_overlay_lines, Some(glyphs.clone()));
        viewport.needs_redraw = false;
        viewport.set_overlay_lines(1, Some(&glyphs));
        assert!(
            !viewport.needs_redraw,
            "unchanged key/presence skips the upload"
        );

        let other = GlyphData {
            line_vertices: vec![[0.0; 3]; 4],
            indices: vec![0, 1, 2, 3],
            colors: vec![[4, 5, 6]; 4],
        };
        viewport.set_overlay_lines(2, Some(&other));
        assert!(viewport.needs_redraw, "a new key re-uploads the overlay");
        assert_eq!(viewport.pending_overlay_lines, Some(other));

        viewport.needs_redraw = false;
        viewport.set_overlay_lines(3, None);
        assert!(viewport.needs_redraw, "a new key can clear the overlay");
        assert!(viewport.pending_overlay_lines.is_none());
    }

    /// Task M4-18: the fast color-only path updates the pending scene's
    /// colors and requests a redraw without incrementing the full scene
    /// upload counter; a mismatched length is rejected cleanly.
    #[test]
    fn update_colors_is_fast_and_keeps_pending_scene_in_sync() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let skin = fema_post::viz::extract_skin(&mesh);
        let data = SceneData::from_skin(&skin);

        let mut viewport = Viewport::new();
        viewport.upload(4, &data);
        assert_eq!(viewport.uploads(), 1);
        assert_eq!(viewport.color_updates(), 0);

        let mut colors = data.colors.clone();
        colors.fill([0.25, 0.5, 0.75]);
        viewport.update_colors(&colors);
        assert_eq!(viewport.uploads(), 1, "color update does not upload scene");
        assert_eq!(viewport.color_updates(), 1);
        assert!(viewport.needs_redraw);
        assert_eq!(
            viewport
                .pending_scene
                .as_ref()
                .expect("pending scene kept")
                .colors,
            colors
        );

        // Wrong length: ignored (no counter bump, pending scene unchanged).
        viewport.update_colors(&[[0.0; 3]]);
        assert_eq!(viewport.color_updates(), 1);
        assert_eq!(
            viewport
                .pending_scene
                .as_ref()
                .expect("pending scene kept")
                .colors,
            colors
        );

        // A versioned color update consumes an external scene_version bump:
        // the matching later upload is skipped.
        assert!(viewport.update_colors_for_version(5, &colors));
        let updated_scene = viewport.pending_scene.clone().expect("pending scene kept");
        viewport.upload(5, &updated_scene);
        assert_eq!(viewport.uploads(), 1, "recorded version skips full upload");
        assert_eq!(viewport.color_updates(), 2);
    }

    /// M4-25: the capture-aware color fast path keeps the pending scene's
    /// selection-neutral capture colors in sync, rejects mismatched lengths
    /// without changing state, and can clear the capture buffer again.
    #[test]
    fn update_colors_with_capture_syncs_pending_capture_colors() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let skin = fema_post::viz::extract_skin(&mesh);
        let data = SceneData::from_skin(&skin);

        let mut viewport = Viewport::new();
        viewport.upload(1, &data);
        let mut colors = data.colors.clone();
        colors.fill([1.0, 0.0, 0.0]);
        let capture = vec![[0.0, 1.0, 0.0]; colors.len()];

        assert!(viewport.update_colors_for_version_with_capture(2, &colors, Some(&capture)));
        let scene = viewport.pending_scene.as_ref().expect("pending scene");
        assert_eq!(scene.colors, colors);
        assert_eq!(scene.capture_colors.as_deref(), Some(capture.as_slice()));

        // Mismatched capture colors are rejected before mutating anything.
        assert!(!viewport.update_colors_with_capture(&colors, Some(&capture[..1])));
        assert_eq!(
            viewport
                .pending_scene
                .as_ref()
                .expect("pending scene")
                .capture_colors
                .as_deref(),
            Some(capture.as_slice())
        );

        assert!(viewport.update_colors_with_capture(&colors, None));
        assert!(
            viewport
                .pending_scene
                .as_ref()
                .expect("pending scene")
                .capture_colors
                .is_none()
        );
        assert_eq!(viewport.color_updates(), 2);
    }

    /// M4-19: the positions-only fast path rewrites the pending scene's
    /// positions/normals/line positions in place, requests a redraw without
    /// incrementing the full scene upload counter, consumes the external
    /// scene_version bump (the matching later upload is skipped) and
    /// rejects a mismatched length cleanly.
    #[test]
    fn update_positions_is_fast_and_keeps_pending_scene_in_sync() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let skin = fema_post::viz::extract_skin(&mesh);
        let data = SceneData::from_skin(&skin);

        let mut viewport = Viewport::new();
        viewport.upload(4, &data);
        assert_eq!(viewport.uploads(), 1);
        assert_eq!(viewport.position_updates(), 0);

        // A deformed copy: same structure, moved positions (and moved edge
        // lines), recomputed normals.
        let mut moved = data.clone();
        for position in &mut moved.positions {
            position[0] += 0.25;
        }
        for position in &mut moved.line_positions {
            position[1] += 0.25;
        }
        moved.normals = smooth_normals(&moved.positions, &moved.indices);

        assert!(viewport.update_positions_for_version(5, &moved));
        assert_eq!(
            viewport.uploads(),
            1,
            "position update does not upload scene"
        );
        assert_eq!(viewport.position_updates(), 1);
        assert!(viewport.needs_redraw);
        let pending = viewport.pending_scene.as_ref().expect("pending scene kept");
        assert_eq!(pending.positions, moved.positions);
        assert_eq!(pending.normals, moved.normals);
        assert_eq!(pending.line_positions, moved.line_positions);
        // Everything the fast path must not touch stays as uploaded.
        assert_eq!(pending.colors, data.colors);
        assert_eq!(pending.indices, data.indices);

        // The version was recorded: the matching later upload is skipped.
        viewport.upload(5, &moved);
        assert_eq!(viewport.uploads(), 1, "recorded version skips full upload");

        // Wrong length: ignored (no counter bump, pending scene unchanged).
        let mut short = moved.clone();
        short.positions.pop();
        short.normals.pop();
        assert!(!viewport.update_positions_for_version(6, &short));
        assert_eq!(viewport.position_updates(), 1);
        assert_eq!(
            viewport
                .pending_scene
                .as_ref()
                .expect("pending scene kept")
                .positions,
            moved.positions
        );
    }
}
