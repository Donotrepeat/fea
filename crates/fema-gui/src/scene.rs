//! Scene mesh construction from geometry / mesh + selection — task M4-04.
//!
//! [`build_scene`] turns the current [`GeometryModel`] / [`Mesh`] plus the
//! [`Selection`] and named groups into the [`SceneData`] the offscreen
//! renderer accepts (M4-03). It is pure CPU: wgpu upload is the call site's
//! job (`Viewport::upload`), picking is M4-05.
//!
//! # Sources of triangles
//!
//! * a [`Mesh`] exists → [`extract_skin`] (task M2-12): the external boundary
//!   skin, each boundary Tri6 split into 4 linear triangles;
//! * otherwise a [`GeometryModel`] → its display triangulation
//!   (`GeoFace::positions`/`triangles`, task M1-23) rebuilt as a skin-like
//!   [`SkinMesh`] ([`skin_from_geometry`], `tri_face` = the CAD face id);
//! * neither → [`SceneData::empty`] (the viewport shows the background, the
//!   M4-03 behaviour).
//!
//! # Colors (per triangle)
//!
//! Base light grey; faces in a named group get their group's color from the
//! deterministic [`GROUP_PALETTE`] (the k-th group in `BTreeMap` name order
//! uses `GROUP_PALETTE[k % 12]`; a face in several groups keeps the **first**
//! group's color); selected faces get [`SELECTED_FACE_COLOR`] (strongest).
//!
//! The **hovered** face is *not* colored here (M4-05 refactor of the M4-04
//! policy): the hover highlight is an overlay pass in the renderer
//! (`render::hover_overlay`, which reuses [`brighten`]), so a hover change
//! neither rebuilds nor re-uploads the scene — `build_scene`/`finish_scene`
//! treat `Selection::hovered_face` as scene-invisible.
//!
//! Colors are *per triangle*: the skin's triangles are expanded into
//! per-triangle vertex triples (flat vertex layout), so a face recolor can
//! never bleed into neighbouring faces across shared skin vertices. Normals
//! stay the smooth per-vertex normals of the shared-vertex skin (computed by
//! [`SceneData::from_skin`]) copied onto the expanded vertices, so shading is
//! smooth while colors are exact.
//!
//! Deformed shapes / contours are separate render paths (M4-18/19): they call
//! this builder with plain coordinates and transform positions afterwards.
//!
//! # Cache split (W8-11)
//!
//! [`build_scene`] is split into the mesh-identity part ([`scene_base`]:
//! `extract_skin` + smooth normals + edge lines — the expensive O(mesh)
//! work) and the selection part ([`finish_scene`]: per-face colors + the
//! flat vertex expansion). `app.rs` caches a [`SceneBase`] keyed by mesh
//! identity (`Arc::ptr_eq` on the `Arc<Mesh>`/`Arc<GeometryModel>`
//! sources), so a hover transition only recomputes colors instead of
//! re-extracting the skin. The per-face color *attribute* refinement
//! (updating only the changed face's color in place, avoiding the full
//! flat expansion per hover) is deferred as future work: the cached split
//! already removes the O(mesh) extraction, and the expansion is cache-
//! friendly to rebuild.

use std::collections::{BTreeMap, HashMap};

use fema_core::Mesh;
use fema_core::groups::GroupDef;
use fema_core::ids::{EntityTag, Vec3};
use fema_geometry::GeometryModel;
use fema_post::results::{ResultMesh, SurfacePatch, UnstructuredMesh};
use fema_post::viz::{
    SkinMesh, extract_skin, remap_skin_to_internal_points, skin_from_unstructured,
};
use fema_post::{ColorScale, Colormap};

use crate::render::SceneData;
use crate::state::{Selection, ViewSettings};

/// Deterministic group palette (12 distinguishable sRGB colors, Tableau-10
/// plus two). `GROUP_PALETTE[k]` colors the k-th named group (name order).
pub const GROUP_PALETTE: [[u8; 3]; 12] = [
    [31, 119, 180],  // blue
    [255, 127, 14],  // orange
    [44, 160, 44],   // green
    [214, 39, 40],   // red
    [148, 103, 189], // purple
    [140, 86, 75],   // brown
    [227, 119, 194], // pink
    [127, 127, 127], // grey
    [188, 189, 34],  // olive
    [23, 190, 207],  // cyan
    [0, 109, 109],   // dark teal
    [170, 60, 114],  // magenta
];

/// Base face color for triangles outside every group (light grey).
pub const BASE_FACE_COLOR: [f32; 3] = [0.8, 0.8, 0.8];

/// Highlight color of selected faces (orange).
pub const SELECTED_FACE_COLOR: [f32; 3] = [1.0, 0.6, 0.0];

/// Brightening factor the hover overlay applies to the hovered face's
/// color (M4-05; the scene colors themselves stay hover-neutral).
pub const HOVER_BRIGHTEN: f32 = 1.25;

/// Edge line color (dark, subtle — same default as M4-03).
pub const EDGE_LINE_COLOR: [f32; 3] = [0.1, 0.1, 0.1];

/// The identity-dependent, expensive part of a scene build (W8-11): the
/// boundary skin, the shared-vertex base scene and the edge-line data. It
/// depends only on the `mesh`/`geometry` sources — never on the selection,
/// groups or view settings — so the call site (`app.rs` `SceneState`) caches
/// it keyed by mesh identity and a hover/selection transition only pays for
/// the per-triangle color expansion of [`finish_scene`].
pub struct SceneBase {
    /// The boundary skin the scene is built from; `tri_face` keys the
    /// per-face colors of [`finish_scene`].
    pub skin: SkinMesh,
    /// Shared-vertex base scene from M4-03: smooth per-vertex normals, flat
    /// indices, bounds. Its `colors` are unused (per-triangle colors are
    /// computed in [`finish_scene`]) and left empty.
    pub base: SceneData,
    /// Edge lines of the skin as a flat line list (task M4-09): the full
    /// wireframe (every skin edge) when the skin has fewer than
    /// [`FULL_WIREFRAME_MAX_TRIS`] triangles, otherwise only the feature
    /// edges (CAD-face boundaries). **Always emitted** (W8-10): the renderer
    /// gates their display on `view.show_edges` (`renderer.rs`), so the
    /// scene cache must not be keyed by the flag.
    pub lines: (Vec<[f32; 3]>, Vec<u32>),
    /// Per-tet element quality with its CoolWarm scale (task M4-09); `None`
    /// for geometry-only scenes (no mesh).
    pub quality: Option<QualityField>,
}

/// Full-wireframe edge limit (task M4-09): meshes with fewer linear skin
/// triangles draw every skin edge; larger meshes draw only feature edges.
pub const FULL_WIREFRAME_MAX_TRIS: usize = 50_000;

/// Per-tet element-quality values and the CoolWarm scale derived from their
/// range (task M4-09).
#[derive(Debug, Clone)]
pub struct QualityField {
    /// `fema_mesh::element_quality` per tetrahedron of the mesh.
    pub per_tet: Vec<f64>,
    /// CoolWarm color scale spanning the mesh's quality range (degenerate
    /// ranges map everything to the low end, per `ColorScale::color`).
    pub scale: ColorScale,
}

/// Builds the mesh-identity part of a scene: skin extraction, smooth
/// normals and edge lines. `None` when there is no source or the skin is
/// empty ([`finish_scene`] of it would be [`SceneData::empty`]).
#[must_use]
pub fn scene_base(mesh: Option<&Mesh>, geometry: Option<&GeometryModel>) -> Option<SceneBase> {
    let skin = match (mesh, geometry) {
        (Some(mesh), _) => extract_skin(mesh),
        (None, Some(geometry)) => skin_from_geometry(geometry),
        (None, None) => return None,
    };
    let quality = mesh.map(quality_field);
    let mut base = scene_base_from_skin(skin)?;
    base.quality = quality;
    Some(base)
}

/// Builds a [`SceneBase`] from an unstructured CFD boundary patch list
/// (M5-19 additive extension of M4-04): the patch polygons are
/// fan-triangulated by [`fema_post::viz::skin_from_unstructured`] and each
/// triangle carries `tri_face = patch index + 1`.
///
/// Without an internal volume mesh this helper cannot remap
/// `node_of_vertex`, so the returned skin keeps skin-local vertex ids. Use
/// [`scene_base_from_unstructured_with_internal`] or
/// [`scene_base_from_result_mesh`] whenever the skin will feed CFD `Point`
/// field lookup (contours/glyphs); scene face coloring only needs `tri_face`.
#[must_use]
pub fn scene_base_from_unstructured(patches: &[SurfacePatch]) -> Option<SceneBase> {
    scene_base_from_skin(skin_from_unstructured(patches))
}

/// Like [`scene_base_from_unstructured`], additionally remapping the skin
/// vertices onto global volume point ids via
/// [`fema_post::viz::remap_skin_to_internal_points`] so CFD `Point` fields
/// (`U`, `T`, …) index correctly (W10-9).
#[must_use]
pub fn scene_base_from_unstructured_with_internal(
    patches: &[SurfacePatch],
    internal: &UnstructuredMesh,
) -> Option<SceneBase> {
    let mut skin = skin_from_unstructured(patches);
    remap_skin_to_internal_points(&mut skin, internal);
    scene_base_from_skin(skin)
}

/// Builds a [`SceneBase`] from any [`ResultMesh`] (M5-19 additive extension
/// of M4-04): Tet10 meshes use [`extract_skin`]; unstructured CFD meshes use
/// [`skin_from_unstructured`] over their boundary patches and remap the skin
/// vertices onto global volume point ids for CFD field lookup (W10-9).
#[must_use]
pub fn scene_base_from_result_mesh(mesh: &ResultMesh) -> Option<SceneBase> {
    match mesh {
        ResultMesh::Tet10(mesh) => scene_base_from_skin(extract_skin(mesh)),
        ResultMesh::Unstructured { internal, patches } => {
            let mut skin = skin_from_unstructured(patches);
            remap_skin_to_internal_points(&mut skin, internal);
            scene_base_from_skin(skin)
        }
    }
}

/// Group definitions for an unstructured patch skin (M5-19): patch `i` gets
/// the synthetic group name `patches[i].name` with face tag `i + 1`, exactly
/// the `tri_face` tags produced by `skin_from_unstructured`. Passing this
/// map to [`finish_scene_with_view`] colors every boundary patch with the
/// deterministic [`GROUP_PALETTE`] instead of a single base grey.
///
/// Duplicate patch names (not expected from a plan) are merged; later
/// patches append their tags to the existing group.
#[must_use]
pub fn unstructured_patch_groups(patches: &[SurfacePatch]) -> BTreeMap<String, GroupDef> {
    let mut groups: BTreeMap<String, GroupDef> = BTreeMap::new();
    for (index, patch) in patches.iter().enumerate() {
        let tag = EntityTag::try_from(index + 1).unwrap_or(EntityTag::MAX);
        groups
            .entry(patch.name.clone())
            .or_default()
            .faces
            .push(tag);
    }
    groups
}

/// Builds a [`SceneBase`] directly from an existing boundary [`SkinMesh`]
/// (task M4-18: results contours color the loaded results skin without
/// re-extracting it from a mesh). `None` for an empty skin.
#[must_use]
pub fn scene_base_from_skin(skin: SkinMesh) -> Option<SceneBase> {
    if skin.triangles.is_empty() {
        return None;
    }

    // Shared-vertex base scene from M4-03: smooth per-vertex normals, flat
    // indices, bounds. Its neutral fallback colors are never read (the
    // per-triangle colors are computed in `finish_scene`), so they are
    // dropped to keep the cached base free of dead data.
    let mut base = SceneData::from_skin(&skin);
    base.colors = Vec::new();
    let lines = edge_lines_for(&skin);
    Some(SceneBase {
        skin,
        base,
        lines,
        quality: None,
    })
}

/// Per-triangle vertex colors for a contour plot on `skin` (task M4-18):
/// skin vertex colors from [`contour_colors`](crate::panels::results::contour_colors)
/// expanded onto the flat per-triangle scene layout (triangle `t` =
/// vertices `3t..3t+3`), sRGB bytes scaled to `f32` 0..1. Selected faces keep
/// the selection highlight; missing vertex colors fall back to the base grey.
#[must_use]
pub fn contour_scene_colors(
    skin: &SkinMesh,
    vertex_colors: &[[u8; 3]],
    selected_faces: &std::collections::BTreeSet<EntityTag>,
) -> Vec<[f32; 3]> {
    let mut colors = Vec::with_capacity(skin.triangles.len() * 3);
    for (t, triangle) in skin.triangles.iter().enumerate() {
        let selected = skin
            .tri_face
            .get(t)
            .is_some_and(|tag| selected_faces.contains(tag));
        for &vertex in triangle {
            let color = if selected {
                SELECTED_FACE_COLOR
            } else {
                vertex_colors
                    .get(vertex as usize)
                    .copied()
                    .map_or(BASE_FACE_COLOR, srgb_to_f32)
            };
            colors.push(color);
        }
    }
    colors
}

/// Builds the per-tet [`QualityField`] of a mesh: `element_quality` values
/// and a CoolWarm scale spanning their finite range (0..1 fallback when no
/// finite value exists).
fn quality_field(mesh: &Mesh) -> QualityField {
    let per_tet = fema_mesh::element_quality(mesh);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &q in &per_tet {
        if q.is_finite() {
            lo = lo.min(q);
            hi = hi.max(q);
        }
    }
    if !lo.is_finite() || !hi.is_finite() {
        lo = 0.0;
        hi = 1.0;
    }
    QualityField {
        per_tet,
        scale: ColorScale {
            min: lo,
            max: hi,
            colormap: Colormap::CoolWarm,
            bands: None,
        },
    }
}

/// Colors + expands a [`SceneBase`] into the final per-triangle scene for
/// the current selection and groups. Cheap relative to [`scene_base`]: no
/// skin re-extraction and no normal recomputation — only the per-face
/// color map and the flat vertex expansion.
///
/// Colors are *per triangle* (see the module docs); the expansion copies
/// the cached base's shared-vertex positions/normals onto the expanded
/// vertices, so shading stays smooth while colors are exact.
#[must_use]
pub fn finish_scene(
    base: &SceneBase,
    selection: &Selection,
    groups: &BTreeMap<String, GroupDef>,
) -> SceneData {
    finish_scene_with_view(base, selection, groups, &ViewSettings::default())
}

/// [`finish_scene`] honoring the view settings: with `view.show_quality`
/// the triangles are colored by their parent tet's element quality
/// (CoolWarm over the mesh quality range, task M4-09) instead of the
/// group/base colors; selected faces keep their selection highlight.
#[must_use]
pub fn finish_scene_with_view(
    base: &SceneBase,
    selection: &Selection,
    groups: &BTreeMap<String, GroupDef>,
    view: &ViewSettings,
) -> SceneData {
    let skin = &base.skin;
    let colors = face_colors(skin, groups);

    // Task M4-09: element-quality colors (parent tet per skin triangle).
    let quality_colors: Option<Vec<[f32; 3]>> = if view.show_quality {
        base.quality.as_ref().map(|quality| {
            (0..skin.triangles.len())
                .map(|t| {
                    let parent = skin.tri_parent_tet.get(t).copied().unwrap_or(u32::MAX) as usize;
                    match quality.per_tet.get(parent) {
                        Some(&value) => srgb_to_f32(quality.scale.color(value)),
                        None => BASE_FACE_COLOR,
                    }
                })
                .collect()
        })
    } else {
        None
    };

    // Per-triangle vertex expansion: exact per-face colors, smooth normals.
    let mut positions = Vec::with_capacity(skin.triangles.len() * 3);
    let mut normals = Vec::with_capacity(skin.triangles.len() * 3);
    let mut out_colors = Vec::with_capacity(skin.triangles.len() * 3);
    // M4-25: selection-neutral colors for overlay-free captures, only when
    // a selection highlight is actually baked into `out_colors`.
    let mut capture_colors =
        (!selection.faces.is_empty()).then(|| Vec::with_capacity(skin.triangles.len() * 3));
    let mut indices = Vec::with_capacity(skin.triangles.len() * 3);
    let mut face_ranges: BTreeMap<EntityTag, Vec<u32>> = BTreeMap::new();
    for (t, triangle) in skin.triangles.iter().enumerate() {
        let tag = skin.tri_face[t];
        let base_color = if let Some(quality_colors) = &quality_colors {
            quality_colors[t]
        } else {
            colors[&tag]
        };
        let color = if selection.faces.contains(&tag) {
            SELECTED_FACE_COLOR
        } else {
            base_color
        };
        for &vertex in triangle {
            positions.push(base.base.positions[vertex as usize]);
            normals.push(base.base.normals[vertex as usize]);
            out_colors.push(color);
            if let Some(capture) = &mut capture_colors {
                capture.push(base_color);
            }
        }
        let first = (t * 3) as u32;
        indices.extend([first, first + 1, first + 2]);
        face_ranges
            .entry(skin.tri_face[t])
            .or_default()
            .push(t as u32);
    }

    SceneData {
        positions,
        normals,
        colors: out_colors,
        capture_colors,
        indices,
        line_positions: base.lines.0.clone(),
        line_indices: base.lines.1.clone(),
        line_color: EDGE_LINE_COLOR,
        face_ranges,
        bounds: base.base.bounds,
    }
}

/// Builds the renderable scene from the current model + selection.
///
/// Triangles come from the mesh's boundary skin when a `mesh` exists,
/// otherwise from the geometry's display triangulation; with neither source
/// the scene is empty. `groups` is the case's named groups (`Case::groups`,
/// concrete `BTreeMap<String, GroupDef>`). The edge lines are always
/// emitted (W8-10): the renderer gates their display on
/// `view.show_edges`, so `build_scene` deliberately takes no view settings.
///
/// Performance (W8-11): on hot paths (hover transitions) prefer the
/// cached split — [`scene_base`] once per mesh identity, then
/// [`finish_scene`] per selection change; [`build_scene`] is the uncached
/// convenience path. Scene rebuilds happen on `scene_version` bumps and
/// selection changes — the call site (`app.rs`) caches the built scene.
#[must_use]
pub fn build_scene(
    mesh: Option<&Mesh>,
    geometry: Option<&GeometryModel>,
    selection: &Selection,
    groups: &BTreeMap<String, GroupDef>,
) -> SceneData {
    build_scene_with_view(mesh, geometry, selection, groups, &ViewSettings::default())
}

/// [`build_scene`] honoring the view settings (task M4-09 quality view).
#[must_use]
pub fn build_scene_with_view(
    mesh: Option<&Mesh>,
    geometry: Option<&GeometryModel>,
    selection: &Selection,
    groups: &BTreeMap<String, GroupDef>,
    view: &ViewSettings,
) -> SceneData {
    match scene_base(mesh, geometry) {
        Some(base) => finish_scene_with_view(&base, selection, groups, view),
        None => SceneData::empty(),
    }
}

/// Builds a skin-like [`SkinMesh`] from a [`GeometryModel`]'s display
/// triangulation: the face triangles with global vertex offsets, `tri_face`
/// = the CAD face id. There are no mesh nodes behind the geometry, so
/// `node_of_vertex` is the identity and `tri_parent_tet` the "none" sentinel
/// (`u32::MAX`) — neither is read by [`build_scene`].
#[must_use]
pub fn skin_from_geometry(geometry: &GeometryModel) -> SkinMesh {
    let mut skin = SkinMesh {
        node_of_vertex: Vec::new(),
        positions: Vec::new(),
        triangles: Vec::new(),
        tri_face: Vec::new(),
        tri_parent_tet: Vec::new(),
    };
    for face in &geometry.faces {
        let offset = skin.positions.len() as u32;
        skin.positions.extend(face.positions.iter().copied());
        skin.node_of_vertex
            .extend(offset..offset + face.positions.len() as u32);
        for triangle in &face.triangles {
            skin.triangles.push([
                offset + triangle[0],
                offset + triangle[1],
                offset + triangle[2],
            ]);
            skin.tri_face.push(face.id);
            skin.tri_parent_tet.push(u32::MAX);
        }
    }
    skin
}

/// Base per-face colors: base grey or group palette color (first group in
/// name order wins), *without* the selection highlight. [`finish_scene_with_view`]
/// applies the selection color separately per vertex and keeps these neutral
/// colors as the capture variant (M4-25). Hovered faces are not colored here —
/// the renderer's hover overlay (`render::hover_overlay`) highlights them
/// (M4-05 refactor of the M4-04 policy). Computed once per distinct face tag
/// on the skin.
fn face_colors(
    skin: &SkinMesh,
    groups: &BTreeMap<String, GroupDef>,
) -> BTreeMap<EntityTag, [f32; 3]> {
    // Palette index of each grouped face; the first group in name order wins.
    let mut palette_of: BTreeMap<EntityTag, usize> = BTreeMap::new();
    for (index, definition) in groups.values().enumerate() {
        for &tag in &definition.faces {
            palette_of.entry(tag).or_insert(index % GROUP_PALETTE.len());
        }
    }

    let mut colors = BTreeMap::new();
    for &tag in &skin.tri_face {
        if colors.contains_key(&tag) {
            continue;
        }
        let color = palette_of
            .get(&tag)
            .map_or(BASE_FACE_COLOR, |&k| srgb_to_f32(GROUP_PALETTE[k]));
        colors.insert(tag, color);
    }
    colors
}

/// Picks the edge-line set for `skin` (task M4-09): full wireframe when the
/// skin has fewer than [`FULL_WIREFRAME_MAX_TRIS`] triangles, feature edges
/// otherwise.
fn edge_lines_for(skin: &SkinMesh) -> (Vec<[f32; 3]>, Vec<u32>) {
    if skin.triangles.len() < FULL_WIREFRAME_MAX_TRIS {
        wireframe_edges(skin)
    } else {
        feature_edges(skin)
    }
}

/// The **feature edges** of a skin: unique linear-triangle edges whose two
/// adjacent triangles carry different CAD face tags (the face boundaries),
/// plus open-boundary edges (only one adjacent triangle). This is the
/// default edge set for large meshes (task M4-09).
#[must_use]
pub fn feature_edges(skin: &SkinMesh) -> (Vec<[f32; 3]>, Vec<u32>) {
    skin_edge_lines(skin, false)
}

/// Every unique edge of the skin's linear triangles (the full wireframe,
/// task M4-09).
#[must_use]
pub fn wireframe_edges(skin: &SkinMesh) -> (Vec<[f32; 3]>, Vec<u32>) {
    skin_edge_lines(skin, true)
}

/// Unique edges of the skin triangles as a flat line list; with
/// `full_wireframe = false` only feature edges (different adjacent face
/// tags, or open boundary edges with a single adjacent triangle).
fn skin_edge_lines(skin: &SkinMesh, full_wireframe: bool) -> (Vec<[f32; 3]>, Vec<u32>) {
    struct EdgeInfo {
        face: EntityTag,
        count: u32,
        feature: bool,
    }
    let mut map: HashMap<[u32; 2], EdgeInfo> = HashMap::with_capacity(skin.triangles.len() * 2);
    let mut order: Vec<[u32; 2]> = Vec::with_capacity(skin.triangles.len() * 2);
    for (t, triangle) in skin.triangles.iter().enumerate() {
        let face = skin.tri_face.get(t).copied().unwrap_or(0);
        for i in 0..3 {
            let (a, b) = (triangle[i], triangle[(i + 1) % 3]);
            let key = if a < b { [a, b] } else { [b, a] };
            match map.get_mut(&key) {
                None => {
                    map.insert(
                        key,
                        EdgeInfo {
                            face,
                            count: 1,
                            feature: false,
                        },
                    );
                    order.push(key);
                }
                Some(info) => {
                    info.count += 1;
                    if info.face != face {
                        info.feature = true;
                    }
                }
            }
        }
    }

    let mut line_positions = Vec::new();
    let mut line_indices = Vec::new();
    for key in order {
        let Some(info) = map.get(&key) else {
            continue;
        };
        let is_feature = info.feature || info.count == 1;
        if !full_wireframe && !is_feature {
            continue;
        }
        let (Some(&pa), Some(&pb)) = (
            skin.positions.get(key[0] as usize),
            skin.positions.get(key[1] as usize),
        ) else {
            continue; // malformed skin: skip instead of panicking
        };
        let first = line_positions.len() as u32;
        line_positions.push(f32_point(pa));
        line_positions.push(f32_point(pb));
        line_indices.extend([first, first + 1]);
    }
    (line_positions, line_indices)
}

/// Converts an sRGB byte triple to `f32` components in 0..1.
fn srgb_to_f32([r, g, b]: [u8; 3]) -> [f32; 3] {
    [
        f32::from(r) / 255.0,
        f32::from(g) / 255.0,
        f32::from(b) / 255.0,
    ]
}

/// Brightens a color by [`HOVER_BRIGHTEN`], clamped to white. Used by the
/// renderer's hover overlay (`render::hover_overlay`, M4-05) so the hover
/// highlight matches the pre-refactor M4-04 visuals.
pub fn brighten(color: [f32; 3]) -> [f32; 3] {
    color.map(|c| (c * HOVER_BRIGHTEN).min(1.0))
}

/// f64 model point → f32 render point.
fn f32_point(p: Vec3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// Displacement amplitude factor for a deformation phase (M4-19).
///
/// `phase == 0.0` is the static deformation sentinel (factor `1.0`, i.e.
/// `x' = x + s·u`); any other phase is the sine animation factor
/// `sin(phase)`, giving the `−1..=1` envelope for mode shapes.
#[must_use]
pub fn deformation_factor(phase: f64) -> f64 {
    if phase == 0.0 { 1.0 } else { phase.sin() }
}

/// Applies a uniform deformation factor `scale * factor` to nodal
/// displacements: `x' = x + scale·factor·u` (M4-19).
///
/// `base` and `u` are parallel per-vertex arrays; missing displacement entries
/// are treated as zero. The static shape uses `factor = 1.0`; animation uses
/// `factor = sin(2π·f·t)` to oscillate between the ± envelopes.
#[must_use]
pub fn deformed_positions_with_factor(
    base: &[Vec3],
    u: &[Vec3],
    scale: f64,
    factor: f64,
) -> Vec<Vec3> {
    let s = if scale.is_finite() && factor.is_finite() {
        scale * factor
    } else {
        0.0
    };
    base.iter()
        .enumerate()
        .map(|(index, &x)| {
            let d = u.get(index).copied().unwrap_or([0.0; 3]);
            [x[0] + s * d[0], x[1] + s * d[1], x[2] + s * d[2]]
        })
        .collect()
}

/// Deformed positions helper (contracts task M4-19 interface):
/// `base` positions, nodal displacements `u`, scale factor and `phase`.
///
/// `phase == 0.0` returns the static displaced shape `x + scale·u`; any other
/// phase uses the mode-animation sine factor `sin(phase)` so the envelope is
/// `±scale·u`.
#[must_use]
pub fn deformed_positions(base: &[Vec3], u: &[Vec3], scale: f64, phase: f64) -> Vec<Vec3> {
    deformed_positions_with_factor(base, u, scale, deformation_factor(phase))
}

/// Maximum displacement magnitude over `u` (ignores non-finite entries).
#[must_use]
pub fn max_displacement(u: &[Vec3]) -> f64 {
    u.iter()
        .map(|&d| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt())
        .filter(|magnitude| magnitude.is_finite())
        .fold(0.0_f64, f64::max)
}

/// Auto deformation scale from a model diagonal and max displacement:
/// `0.05 · diagonal / max|u|` (5% of the model diagonal at the peak), or
/// `1.0` when either quantity is degenerate.
#[must_use]
pub fn auto_deform_scale_for(diagonal: f64, max_u: f64) -> f64 {
    if !diagonal.is_finite() || diagonal <= 0.0 || !max_u.is_finite() || max_u <= 0.0 {
        return 1.0;
    }
    0.05 * diagonal / max_u
}

/// Auto deformation scale for `base` positions and displacement field `u`
/// (M4-19 "auto" button): 5% of the model diagonal divided by `max|u|`.
#[must_use]
pub fn auto_deform_scale(base: &[Vec3], u: &[Vec3]) -> f64 {
    let diagonal = fema_core::math::Aabb::from_points(base).diagonal();
    auto_deform_scale_for(diagonal, max_displacement(u))
}

/// Applies deformed skin-vertex positions to a flat per-triangle scene built
/// from `skin` (M4-19): the scene's positions/normals are expanded in
/// `skin.triangles` order (as produced by [`finish_scene_with_view`]) and its
/// edge-line positions are mapped back to the same skin vertices.
///
/// The scene bounds stay unchanged (the undeformed model bounds drive the
/// camera fit); callers clipping with a section plane do so afterwards.
pub fn apply_deformation_to_scene(data: &mut SceneData, skin: &SkinMesh, deformed: &[Vec3]) {
    if deformed.len() != skin.positions.len() {
        return;
    }
    let shared_positions: Vec<[f32; 3]> = deformed.iter().map(|&p| f32_point(p)).collect();
    let shared_indices: Vec<u32> = skin.triangles.iter().flatten().copied().collect();
    let shared_normals = crate::render::smooth_normals(&shared_positions, &shared_indices);

    let mut vertex_lookup: HashMap<[u32; 3], u32> = HashMap::with_capacity(skin.positions.len());
    for (vertex, &position) in skin.positions.iter().enumerate() {
        let p = f32_point(position);
        vertex_lookup
            .entry([p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
            .or_insert(vertex as u32);
    }

    for (triangle_index, triangle) in skin.triangles.iter().enumerate() {
        for (corner, &vertex) in triangle.iter().enumerate() {
            let scene_index = triangle_index * 3 + corner;
            if let Some(slot) = data.positions.get_mut(scene_index) {
                *slot = shared_positions[vertex as usize];
            }
            if let Some(slot) = data.normals.get_mut(scene_index) {
                *slot = shared_normals[vertex as usize];
            }
        }
    }
    for line_point in &mut data.line_positions {
        let key = [
            line_point[0].to_bits(),
            line_point[1].to_bits(),
            line_point[2].to_bits(),
        ];
        if let Some(&vertex) = vertex_lookup.get(&key) {
            *line_point = shared_positions[vertex as usize];
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use approx::assert_relative_eq;
    use fema_core::groups::GroupDef;
    use fema_core::math::Aabb;
    use fema_geometry::model::GeoFace;
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// The unit box mesh with the given divisions.
    fn unit_box(divisions: [usize; 3]) -> fema_core::mesh::Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Face tags of one box side, as `GroupDef`.
    fn group_of_faces(faces: &[EntityTag]) -> BTreeMap<String, GroupDef> {
        BTreeMap::from([(
            "grp".to_owned(),
            GroupDef {
                faces: faces.to_vec(),
                ..GroupDef::default()
            },
        )])
    }

    /// The color of triangle `t` (all three vertices must agree).
    fn triangle_color(scene: &SceneData, t: usize) -> [f32; 3] {
        let slice = &scene.colors[t * 3..t * 3 + 3];
        assert_eq!(slice[0], slice[1], "per-triangle colors must be constant");
        assert_eq!(slice[1], slice[2], "per-triangle colors must be constant");
        slice[0]
    }

    #[test]
    fn scene_triangle_count_matches_the_skin() {
        let mesh = unit_box([2, 1, 1]);
        let skin = extract_skin(&mesh);
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());

        assert_eq!(scene.indices.len() / 3, skin.triangles.len());
        assert_eq!(scene.positions.len(), skin.triangles.len() * 3);
        assert_eq!(scene.normals.len(), skin.triangles.len() * 3);
        assert_eq!(scene.colors.len(), skin.triangles.len() * 3);
        assert!(scene.is_consistent());

        // Triangle ranges cover every triangle exactly once, keyed by face.
        let mut total = 0;
        for range in scene.face_ranges.values() {
            total += range.len();
            assert!(range.iter().all(|&t| (t as usize) < skin.triangles.len()));
        }
        assert_eq!(total, skin.triangles.len());
    }

    #[test]
    fn group_assignment_recolors_exactly_that_face() {
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);
        let plain = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());

        // Group the face with tag 1: its triangles take GROUP_PALETTE[0],
        // every other triangle keeps the base color.
        let groups = group_of_faces(&[1]);
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &groups);

        let expected = srgb_to_f32(GROUP_PALETTE[0]);
        let mut recolored = 0;
        for (t, &tag) in skin.tri_face.iter().enumerate() {
            let color = triangle_color(&scene, t);
            if tag == 1 {
                assert_eq!(color, expected, "grouped face triangle {t}");
                recolored += 1;
            } else {
                assert_eq!(color, BASE_FACE_COLOR, "ungrouped face triangle {t}");
                assert_eq!(
                    color,
                    triangle_color(&plain, t),
                    "must match the ungrouped scene"
                );
            }
        }
        assert!(recolored > 0, "face tag 1 must exist on the skin");
        assert_eq!(scene.face_ranges.get(&1).map_or(0, Vec::len), recolored);
    }

    #[test]
    fn face_in_two_groups_keeps_the_first_groups_color() {
        let mesh = unit_box([1, 1, 1]);
        let groups = BTreeMap::from([
            (
                "aaa".to_owned(),
                GroupDef {
                    faces: vec![1],
                    ..GroupDef::default()
                },
            ),
            (
                "bbb".to_owned(),
                GroupDef {
                    faces: vec![1],
                    ..GroupDef::default()
                },
            ),
        ]);
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &groups);

        // "aaa" sorts before "bbb", so its palette color (index 0) wins.
        for &t in &scene.face_ranges[&1] {
            assert_eq!(
                triangle_color(&scene, t as usize),
                srgb_to_f32(GROUP_PALETTE[0])
            );
        }
    }

    /// M4-05 refactor of the M4-04 hover policy: `build_scene` colors are
    /// hover-neutral — `Selection::hovered_face` must not change any scene
    /// color, because the renderer's hover overlay highlights the hovered
    /// face instead (a hover change must not rebuild/re-upload the scene).
    #[test]
    fn hovered_face_is_scene_invisible() {
        let mesh = unit_box([2, 2, 2]);
        let plain = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());

        let hovered = extract_skin(&mesh)
            .tri_face
            .iter()
            .copied()
            .max()
            .expect("skin has faces");
        let selection = Selection {
            faces: BTreeSet::new(),
            hovered_face: Some(hovered),
        };
        let hovered_scene = build_scene(Some(&mesh), None, &selection, &BTreeMap::new());

        assert_eq!(hovered_scene, plain, "hover must not change scene colors");
    }

    #[test]
    fn scene_bounds_match_the_mesh_aabb() {
        let mesh = unit_box([3, 2, 1]);
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());

        let mesh_bounds = Aabb::from_points(mesh.nodes.iter());
        assert_relative_eq!(scene.bounds.min[0], mesh_bounds.min[0], epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.min[1], mesh_bounds.min[1], epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.min[2], mesh_bounds.min[2], epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.max[0], mesh_bounds.max[0], epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.max[1], mesh_bounds.max[1], epsilon = 1.0e-12);
        assert_relative_eq!(scene.bounds.max[2], mesh_bounds.max[2], epsilon = 1.0e-12);
    }

    #[test]
    fn selecting_two_faces_marks_two_ranges() {
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);
        let selection = Selection {
            faces: BTreeSet::from([1, 3]),
            hovered_face: None,
        };
        let scene = build_scene(Some(&mesh), None, &selection, &BTreeMap::new());

        // Exactly two face ranges carry the selection highlight.
        let selected: BTreeSet<EntityTag> = scene
            .face_ranges
            .iter()
            .filter(|(_, range)| {
                range
                    .first()
                    .is_some_and(|&t| triangle_color(&scene, t as usize) == SELECTED_FACE_COLOR)
            })
            .map(|(tag, _)| *tag)
            .collect();
        assert_eq!(selected, BTreeSet::from([1, 3]), "2 selected faces marked");
        assert!(scene.face_ranges.contains_key(&1) && scene.face_ranges.contains_key(&3));
        // Every triangle of a selected face is highlighted.
        for (t, &tag) in skin.tri_face.iter().enumerate() {
            if selection.faces.contains(&tag) {
                assert_eq!(triangle_color(&scene, t), SELECTED_FACE_COLOR);
            }
        }
    }

    /// M4-25: a selected scene carries selection-neutral capture colors in
    /// addition to its highlighted display colors, so captures can omit the
    /// selection highlight without rebuilding the scene.
    #[test]
    fn selected_scene_carries_selection_neutral_capture_colors() {
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);
        let selection = Selection {
            faces: BTreeSet::from([1, 3]),
            hovered_face: None,
        };
        let plain = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());
        let scene = build_scene(Some(&mesh), None, &selection, &BTreeMap::new());
        assert!(
            plain.capture_colors.is_none(),
            "no selection -> no separate capture colors"
        );
        let capture = scene
            .capture_colors
            .as_ref()
            .expect("selected scene carries capture colors");
        assert_eq!(capture.len(), scene.colors.len());
        assert!(scene.is_consistent());
        for (t, &tag) in skin.tri_face.iter().enumerate() {
            let display = triangle_color(&scene, t);
            let neutral = capture[t * 3];
            assert_eq!(capture[t * 3 + 1], neutral);
            assert_eq!(capture[t * 3 + 2], neutral);
            if selection.faces.contains(&tag) {
                assert_eq!(display, SELECTED_FACE_COLOR);
                assert_ne!(
                    neutral, SELECTED_FACE_COLOR,
                    "selected face must not keep the highlight in capture colors"
                );
            } else {
                assert_eq!(display, neutral);
            }
            assert_eq!(
                neutral,
                triangle_color(&plain, t),
                "capture colors equal the unselected scene colors"
            );
        }
    }

    #[test]
    fn geometry_only_scene_uses_the_display_triangulation() {
        let geometry = GeometryModel {
            source: std::path::PathBuf::from("box.step"),
            bbox: Aabb {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 0.0],
            },
            faces: vec![GeoFace {
                id: 7,
                area: 1.0,
                positions: vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.0, 1.0, 0.0],
                ],
                triangles: vec![[0, 1, 2], [0, 2, 3]],
                adjacent_volumes: Vec::new(),
            }],
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        };

        let scene = build_scene(
            None,
            Some(&geometry),
            &Selection::default(),
            &BTreeMap::new(),
        );

        assert_eq!(scene.indices.len() / 3, 2, "the face's two triangles");
        assert_eq!(
            scene.face_ranges.keys().copied().collect::<Vec<_>>(),
            vec![7]
        );
        assert_eq!(scene.face_ranges[&7], vec![0, 1]);
        assert!(scene.colors.iter().all(|c| *c == BASE_FACE_COLOR));
        assert!(scene.is_consistent());

        // Geometry edges come from the face triangles: a quad triangulated
        // into two triangles has 5 unique edges (4 sides + the diagonal).
        assert_eq!(scene.line_indices.len() / 2, 5);
    }

    #[test]
    fn mesh_takes_precedence_over_geometry() {
        let mesh = unit_box([1, 1, 1]);
        let skin = extract_skin(&mesh);
        let geometry = GeometryModel {
            source: std::path::PathBuf::from("box.step"),
            bbox: Aabb::empty(),
            faces: Vec::new(),
            volumes: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
        };
        let scene = build_scene(
            Some(&mesh),
            Some(&geometry),
            &Selection::default(),
            &BTreeMap::new(),
        );
        assert_eq!(scene.indices.len() / 3, skin.triangles.len());
    }

    #[test]
    fn no_sources_yield_the_empty_scene() {
        let scene = build_scene(None, None, &Selection::default(), &BTreeMap::new());
        assert_eq!(scene, SceneData::empty());
        assert!(scene.face_ranges.is_empty());
    }

    /// W8-10: `build_scene` emits the edge-line data **always** — the
    /// renderer gates the draw on `view.show_edges` (`renderer.rs`), so the
    /// scene cache must not be keyed by that flag (a toggle without
    /// `touch_scene` would otherwise show stale/empty lines).
    #[test]
    fn edge_lines_are_always_emitted_and_the_renderer_gates_display() {
        let mesh = unit_box([1, 1, 1]);
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());
        assert!(!scene.line_indices.is_empty());
        assert!(!scene.line_positions.is_empty());
        assert_eq!(scene.line_color, EDGE_LINE_COLOR);

        // Task M4-09: a small mesh (skin triangles < FULL_WIREFRAME_MAX_TRIS)
        // gets the full wireframe of its linear skin triangles. For the unit
        // box [1,1,1]: every face has 2 Tri6 split into 8 linear triangles
        // over 9 vertices, 16 edges per face; the 24 half-edge segments of
        // the 12 box edges are shared between two faces → 6·16 − 24 = 72
        // unique skin edges.
        let skin = scene_base(Some(&mesh), None).expect("base exists").skin;
        assert_eq!(
            scene.line_indices.len() / 2,
            72,
            "box [1,1,1] wireframe edges"
        );
        // Feature edges (CAD-face borders): only the box edges, split at
        // their mid-side vertices: 12 edges × 2 segments = 24.
        let (_, feature_indices) = feature_edges(&skin);
        assert_eq!(feature_indices.len() / 2, 24, "box feature edges");

        // The cached-split path produces the same line data.
        let base = scene_base(Some(&mesh), None).expect("base exists");
        let finished = finish_scene(&base, &Selection::default(), &BTreeMap::new());
        assert_eq!(finished.line_positions, scene.line_positions);
        assert_eq!(finished.line_indices, scene.line_indices);

        // The mesh's line endpoints are skin vertices.
        let skin_points: BTreeSet<[u64; 3]> = skin
            .positions
            .iter()
            .map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()])
            .collect();
        for point in &scene.line_positions {
            let p: [f64; 3] = point.map(f64::from);
            assert!(skin_points.contains(&[p[0].to_bits(), p[1].to_bits(), p[2].to_bits()]));
        }
    }

    /// Task M4-09: a large skin (> FULL_WIREFRAME_MAX_TRIS triangles) draws
    /// only the feature edges: the grid lines between quad cells (the cell
    /// diagonals are internal to their face tag and dropped).
    #[test]
    fn large_skin_uses_feature_edges_only() {
        let n = 224_usize; // 224×224 quads × 2 = 100 352 triangles
        let skin = grid_skin(n);
        assert!(skin.triangles.len() > FULL_WIREFRAME_MAX_TRIS);
        let (full_pos, full_idx) = wireframe_edges(&skin);
        let (feat_pos, feat_idx) = feature_edges(&skin);
        let (chosen_pos, chosen_idx) = edge_lines_for(&skin);
        assert!(feat_idx.len() < full_idx.len());
        assert_eq!(chosen_idx, feat_idx, "large skins choose the feature edges");
        assert_eq!(chosen_pos, feat_pos);
        assert!(!full_pos.is_empty());

        // An open grid has boundary edges (only one adjacent triangle): for
        // one face tag overall (all triangles share tag 0), the feature set
        // is exactly the grid outline: 4·n segments.
        let mut uniform = skin.clone();
        uniform.tri_face = vec![0; uniform.triangles.len()];
        let (_, outline_idx) = feature_edges(&uniform);
        assert_eq!(outline_idx.len() / 2, 4 * n, "open grid outline segments");
    }

    /// Builds an `n × n` quad grid skin (2n² triangles, every triangle its
    /// own face tag) in the z = 0 plane.
    fn grid_skin(n: usize) -> SkinMesh {
        let mut m = SkinMesh {
            node_of_vertex: Vec::new(),
            positions: Vec::new(),
            triangles: Vec::new(),
            tri_face: Vec::new(),
            tri_parent_tet: Vec::new(),
        };
        let side = n + 1;
        for j in 0..side {
            for i in 0..side {
                m.positions.push([i as f64, j as f64, 0.0]);
            }
        }
        let idx = |i: usize, j: usize| (j * side + i) as u32;
        let mut tag = 0_u32;
        for j in 0..n {
            for i in 0..n {
                let (a, b, c, d) = (idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
                // Both triangles of one quad cell share its face tag, so the
                // internal diagonal is not a feature edge.
                for tri in [[a, b, c], [a, c, d]] {
                    m.triangles.push(tri);
                    m.tri_face.push(tag);
                    m.tri_parent_tet.push(u32::MAX);
                }
                tag += 1;
            }
        }
        m
    }

    /// Task M4-09: with `view.show_quality` each triangle is colored by its
    /// parent tet's element quality via the CoolWarm scale over the mesh's
    /// quality range; without it the group/base colors stay.
    #[test]
    fn quality_view_colors_triangles_by_parent_tet_quality() {
        // A box [2,2,2] alone has congruent Kuhn-split tets (all the same
        // quality); shift the central node to give the tets around it a
        // range of qualities.
        let mut mesh = unit_box([2, 2, 2]);
        let center = mesh
            .nodes
            .iter()
            .position(|p| {
                (p[0] - 0.5).abs() < 1.0e-12
                    && (p[1] - 0.5).abs() < 1.0e-12
                    && (p[2] - 0.5).abs() < 1.0e-12
            })
            .expect("box [2,2,2] has a node at its center");
        mesh.nodes[center][0] += 0.12;
        let skin = extract_skin(&mesh);
        let base = scene_base(Some(&mesh), None).expect("base");
        let quality = base.quality.as_ref().expect("mesh has quality");
        let per_tet = fema_mesh::element_quality(&mesh);
        assert_eq!(quality.per_tet, per_tet);
        let lo = per_tet.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = per_tet.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert_eq!(quality.scale.min, lo);
        assert_eq!(quality.scale.max, hi);
        assert_eq!(quality.scale.colormap, Colormap::CoolWarm);

        let view = ViewSettings {
            show_quality: true,
            ..ViewSettings::default()
        };
        let scene = finish_scene_with_view(&base, &Selection::default(), &BTreeMap::new(), &view);
        assert_eq!(scene.indices.len() / 3, skin.triangles.len());

        let scale = ColorScale {
            min: lo,
            max: hi,
            colormap: Colormap::CoolWarm,
            bands: None,
        };
        let mut distinct = BTreeSet::new();
        for (t, &parent) in skin.tri_parent_tet.iter().enumerate() {
            let expected = srgb_to_f32(scale.color(per_tet[parent as usize]));
            let actual = triangle_color(&scene, t);
            for (a, e) in actual.iter().zip(expected) {
                assert!(
                    (a - e).abs() < 1.0e-6,
                    "tri {t}: {actual:?} vs {expected:?}"
                );
            }
            distinct.insert(actual[0].to_bits());
        }
        assert!(distinct.len() > 1, "the box has varied tet quality");

        // Default view: quality coloring off → plain colors (all base grey).
        let plain = finish_scene(&base, &Selection::default(), &BTreeMap::new());
        assert_eq!(triangle_color(&plain, 0), BASE_FACE_COLOR);
    }

    /// Task M4-18: contour colors expand per skin vertex onto the flat
    /// per-triangle scene layout; selected faces keep the highlight.
    #[test]
    fn contour_scene_colors_expand_triangles_and_highlight_selection() {
        let skin = grid_skin(2);
        // Per-vertex grayscale bytes varying with x coordinate.
        let vertex_colors: Vec<[u8; 3]> = skin
            .positions
            .iter()
            .map(|p| {
                let value = (p[0] * 100.0).round() as u8;
                [value, value, value]
            })
            .collect();
        let selected = BTreeSet::from([0]);
        let colors = contour_scene_colors(&skin, &vertex_colors, &selected);
        assert_eq!(colors.len(), skin.triangles.len() * 3);
        for (t, triangle) in skin.triangles.iter().enumerate() {
            let selected_face = skin.tri_face[t] == 0;
            for (corner, &vertex) in triangle.iter().enumerate() {
                let actual = colors[t * 3 + corner];
                if selected_face {
                    assert_eq!(actual, SELECTED_FACE_COLOR);
                } else {
                    let expected = f32::from(vertex_colors[vertex as usize][0]) / 255.0;
                    assert!((actual[0] - expected).abs() < 1.0e-6);
                }
            }
        }
    }

    /// Perf smoke (release, ignored in debug): edge extraction on a 100k-tri
    /// skin completes in under 100 ms.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "release timing smoke")]
    fn edge_extraction_100k_triangles_is_fast() {
        let skin = grid_skin(224);
        assert!(skin.triangles.len() > 100_000);
        let start = std::time::Instant::now();
        let (pos, idx) = wireframe_edges(&skin);
        let elapsed = start.elapsed();
        assert!(!idx.is_empty() && !pos.is_empty());
        assert!(
            elapsed.as_secs_f64() < 0.1,
            "wireframe_edges on {} tris took {elapsed:?} (limit 100 ms)",
            skin.triangles.len()
        );
        let start = std::time::Instant::now();
        let (_, idx) = feature_edges(&skin);
        let elapsed = start.elapsed();
        assert!(!idx.is_empty());
        assert!(
            elapsed.as_secs_f64() < 0.1,
            "feature_edges on {} tris took {elapsed:?} (limit 100 ms)",
            skin.triangles.len()
        );
    }

    #[test]
    fn deformed_positions_apply_uniform_offset_and_phase_envelope() {
        let base = vec![[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]];
        let u = vec![[0.01, -0.02, 0.03]; 2];
        // Phase 0 is the static displacement sentinel: x + scale * u.
        let static_shape = deformed_positions(&base, &u, 5.0, 0.0);
        for (got, expected) in static_shape
            .iter()
            .zip([[0.05, -0.10, 0.15], [1.05, 1.90, 3.15]])
        {
            for axis in 0..3 {
                assert_relative_eq!(got[axis], expected[axis], epsilon = 1e-12);
            }
        }
        // Sine animation envelope: +1 at π/2, −1 at 3π/2.
        let plus = deformed_positions(&base, &u, 1.0, std::f64::consts::FRAC_PI_2);
        let minus = deformed_positions(&base, &u, 1.0, 3.0 * std::f64::consts::FRAC_PI_2);
        assert_relative_eq!(plus[0][0], 0.01, epsilon = 1e-12);
        assert_relative_eq!(minus[0][0], -0.01, epsilon = 1e-12);
        assert_relative_eq!(plus[1][1], 1.98, epsilon = 1e-12);
        assert_relative_eq!(minus[1][1], 2.02, epsilon = 1e-12);
    }

    #[test]
    fn auto_deform_scale_matches_five_percent_diagonal_over_max_u() {
        // A unit-diagonal fixture: diagonal 1.0, max|u| = 0.01 -> scale 5.
        assert_relative_eq!(auto_deform_scale_for(1.0, 0.01), 5.0, epsilon = 1e-12);
        let base = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        // Diagonal of the unit cube/tetra corner box is √3; use a line of
        // length 1 along x for the exact diagonal-1 fixture too.
        let diagonal = fema_core::math::Aabb::from_points(&base).diagonal();
        assert_relative_eq!(diagonal, 3.0_f64.sqrt(), epsilon = 1e-12);
        let u = vec![[0.01, 0.0, 0.0]; 4];
        assert_relative_eq!(
            auto_deform_scale(&base, &u),
            0.05 * 3.0_f64.sqrt() / 0.01,
            epsilon = 1e-12
        );
        let unit_line = vec![[0.0; 3], [1.0, 0.0, 0.0]];
        assert_relative_eq!(auto_deform_scale(&unit_line, &u[..2]), 5.0, epsilon = 1e-12);
        // Degenerate inputs fall back to 1.0.
        assert_eq!(auto_deform_scale(&unit_line, &[[0.0; 3], [0.0; 3]]), 1.0);
        assert_eq!(auto_deform_scale(&[], &[]), 1.0);
    }

    #[test]
    fn apply_deformation_transforms_scene_positions_and_lines() {
        let mesh = unit_box([1, 1, 1]);
        let base = scene_base(Some(&mesh), None).expect("base");
        let mut scene = finish_scene(&base, &Selection::default(), &BTreeMap::new());
        let skin = base.skin.clone();
        let deformed: Vec<Vec3> = skin
            .positions
            .iter()
            .map(|p| [p[0], p[1], p[2] + 0.5])
            .collect();
        apply_deformation_to_scene(&mut scene, &skin, &deformed);
        assert!(scene.is_consistent());
        for (index, position) in scene.positions.iter().enumerate() {
            let vertex = skin.triangles[index / 3][index % 3] as usize;
            let expected = f32_point(deformed[vertex]);
            for axis in 0..3 {
                assert_relative_eq!(
                    f64::from(position[axis]),
                    f64::from(expected[axis]),
                    epsilon = 1e-6
                );
            }
        }
        let deformed_f32: Vec<[f32; 3]> = deformed.iter().map(|&p| f32_point(p)).collect();
        for line_point in &scene.line_positions {
            assert!(
                deformed_f32.iter().any(|candidate| {
                    candidate
                        .iter()
                        .zip(line_point)
                        .all(|(a, b)| (*a - *b).abs() < 1e-6)
                }),
                "wireframe line point {line_point:?} moved with the deformation"
            );
        }
    }

    /// M5-19 acceptance: an unstructured patch skin builds a scene whose
    /// face ranges and colors are keyed by patch index (patch coloring).
    #[test]
    fn unstructured_patch_skin_scene_colors_each_patch() {
        let tri_patch = |name: &str, points: Vec<Vec3>| SurfacePatch {
            name: name.to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points,
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let patches = vec![
            tri_patch(
                "inlet",
                vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            ),
            tri_patch(
                "walls",
                vec![[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            ),
        ];
        let base = scene_base_from_unstructured(&patches).expect("non-empty patch skin");
        assert_eq!(base.skin.triangles.len(), 2);
        let groups = unstructured_patch_groups(&patches);
        assert_eq!(groups["inlet"].faces, vec![1]);
        assert_eq!(groups["walls"].faces, vec![2]);
        let scene = finish_scene_with_view(
            &base,
            &Selection::default(),
            &groups,
            &ViewSettings::default(),
        );
        assert!(scene.is_consistent());
        assert_eq!(scene.positions.len(), 6);
        assert!(scene.face_ranges.contains_key(&1));
        assert!(scene.face_ranges.contains_key(&2));
        assert_ne!(
            scene.colors[0], scene.colors[3],
            "the two patches get distinct palette colors"
        );

        // W10-9: the ResultMesh wrapper remaps skin vertices onto global
        // volume point ids (patch order differs from volume point order here).
        let internal = fema_post::results::UnstructuredMesh {
            points: vec![
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ],
            connectivity: vec![0, 1, 2, 0, 2, 3],
            offsets: vec![0, 3, 6],
            cell_types: vec![5, 5],
        };
        let remapped = scene_base_from_unstructured_with_internal(&patches, &internal)
            .expect("non-empty patch skin");
        assert_eq!(
            remapped.skin.node_of_vertex,
            vec![1, 0, 2, 0, 3, 2],
            "scene_base_from_unstructured_with_internal remaps by coordinates"
        );
        let result_mesh = ResultMesh::Unstructured {
            internal: std::sync::Arc::new(internal),
            patches: patches.clone(),
        };
        let from_result = scene_base_from_result_mesh(&result_mesh).expect("scene base");
        assert_eq!(from_result.skin.triangles.len(), 2);
        assert_eq!(
            from_result.skin.node_of_vertex,
            vec![1, 0, 2, 0, 3, 2],
            "scene_base_from_result_mesh remaps for CFD Point-field lookup"
        );
        let from_source = crate::streamlines_view::StreamlineSource::face_skin(&result_mesh)
            .expect("unstructured face skin");
        assert_eq!(
            from_source.node_of_vertex,
            vec![1, 0, 2, 0, 3, 2],
            "StreamlineSource::face_skin remaps global volume point ids"
        );
    }

    /// W10-9: unmatched patch points map to u32::MAX (safe sentinel) and
    /// glyph building skips them instead of mis-indexing a Point field.
    #[test]
    fn unmatched_remap_vertices_are_safe_for_glyphs() {
        let patch = SurfacePatch {
            name: "walls".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 2.0, 2.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let internal = fema_post::results::UnstructuredMesh {
            points: vec![[1.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            connectivity: vec![0, 1],
            offsets: vec![0, 2],
            cell_types: vec![5],
        };
        let result_mesh = ResultMesh::Unstructured {
            internal: std::sync::Arc::new(internal),
            patches: vec![patch],
        };
        let base = scene_base_from_result_mesh(&result_mesh).expect("scene base");
        assert_eq!(base.skin.node_of_vertex, vec![1, 0, u32::MAX]);
        let field = fema_post::results::Field::vector(
            fema_post::names::VELOCITY,
            fema_post::results::Location::Point,
            &[[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        );
        let glyphs = crate::glyphs::build_glyphs(
            &field,
            &base.skin,
            &crate::state::VectorSettings::default(),
        );
        assert_eq!(
            glyphs.line_vertices.len(),
            2 * 6,
            "only the two mapped vertices emit arrows; u32::MAX is skipped"
        );
        assert_eq!(glyphs.colors.len(), glyphs.line_vertices.len());
    }
}
