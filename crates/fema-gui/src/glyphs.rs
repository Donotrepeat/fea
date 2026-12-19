//! Vector glyph plots — task M4-20.
//!
//! [`build_glyphs`] samples a 3-component nodal [`Field`] on the boundary skin
//! [`SkinMesh`] (uniform vertex stride capped at [`MAX_GLYPHS`] arrows) and
//! produces line-list arrow geometry: a shaft from tail to head plus two short
//! head strokes at ±25° in the plane spanned by the vector and a stable
//! perpendicular. Arrow length is proportional to `scale · |v| / max|v|`
//! (normalized by the field maximum and a fraction of the skin diagonal);
//! color is either a solid accent or the magnitude colormap.
//!
//! The output shape [`GlyphData`] is shared with the streamline renderer
//! (M4-22), which hands it to the colored line overlay in the renderer.

use egui::Ui;

use fema_core::ids::Vec3;
use fema_core::math::{Aabb, add, cross, norm, normalize, scale as vscale};
use fema_post::names;
use fema_post::results::{Field, Location};
use fema_post::viz::{ColorScale, Colormap, SkinMesh};

use crate::state::{AppState, VectorColorMode, VectorSettings};

/// Maximum number of arrows drawn by [`build_glyphs`] (task M4-20 cap).
pub const MAX_GLYPHS: usize = 2000;

/// Maximum arrow length as a fraction of the skin bounding-box diagonal
/// (at `|v| = max|v|`, multiplied by [`VectorSettings::scale`]).
pub const GLYPH_LENGTH_FRACTION: f64 = 0.05;

/// Arrowhead stroke length relative to the shaft length.
const HEAD_STROKE_FRACTION: f64 = 0.28;

/// Arrowhead half-angle [radians] (25° from the shaft direction).
const HEAD_HALF_ANGLE: f64 = 25.0_f64.to_radians();

/// Solid accent color used with [`VectorColorMode::Solid`].
pub const VECTOR_ACCENT: [u8; 3] = [255, 127, 14];

/// Line geometry and per-vertex colors produced by the glyph/streamline
/// builders. `colors` is parallel to `line_vertices`; `indices` index a
/// `LineList` (`2` indices per segment).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GlyphData {
    /// Line vertex positions in model units [m].
    pub line_vertices: Vec<[f32; 3]>,
    /// Flat line-list index buffer (`2 · n_segments` entries).
    pub indices: Vec<u32>,
    /// Per-vertex sRGB colors, parallel to [`GlyphData::line_vertices`].
    pub colors: Vec<[u8; 3]>,
}

impl GlyphData {
    /// `true` when there are no line segments to draw.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty() || self.line_vertices.is_empty()
    }

    /// Appends another glyph buffer in place, offsetting its indices.
    pub fn append(&mut self, other: &GlyphData) {
        let base = self.line_vertices.len() as u32;
        self.line_vertices.extend_from_slice(&other.line_vertices);
        if other.colors.len() == other.line_vertices.len() {
            self.colors.extend_from_slice(&other.colors);
        } else {
            self.colors.extend(std::iter::repeat_n(
                [255, 255, 255],
                other.line_vertices.len(),
            ));
        }
        self.indices
            .extend(other.indices.iter().map(|&index| index + base));
    }
}

/// Combines several [`GlyphData`] buffers into one line-list upload.
#[must_use]
pub fn merge_glyph_data(parts: &[GlyphData]) -> GlyphData {
    let mut merged = GlyphData::default();
    for part in parts {
        merged.append(part);
    }
    merged
}

/// Uniform sampling stride for `n_vertices` skin vertices aiming for at most
/// `density` arrows, hard-capped at [`MAX_GLYPHS`]. `density == 0` is treated
/// as one arrow.
#[must_use]
pub fn glyph_stride(n_vertices: usize, density: usize) -> usize {
    let target = density.clamp(1, MAX_GLYPHS);
    if n_vertices <= target {
        1
    } else {
        n_vertices.div_ceil(target).max(1)
    }
}

/// Skin vertex indices sampled by [`build_glyphs`] for `n_vertices` and
/// `density`: `0, stride, 2·stride, …` with at most [`MAX_GLYPHS`] entries.
pub fn sampled_vertex_indices(n_vertices: usize, density: usize) -> Vec<usize> {
    let stride = glyph_stride(n_vertices, density);
    (0..n_vertices).step_by(stride).collect()
}

/// Stable unit perpendicular to unit vector `direction`: cross product with
/// the axis least aligned with `direction` (the smallest absolute component),
/// so the cross product is never near zero.
#[must_use]
fn stable_perpendicular(direction: Vec3) -> Vec3 {
    let mut axis = [0.0_f64; 3];
    let mut least = 0_usize;
    for (index, component) in direction.iter().enumerate() {
        if component.abs() < direction[least].abs() {
            least = index;
        }
    }
    axis[least] = 1.0;
    let perpendicular = cross(direction, axis);
    normalize(perpendicular).unwrap_or([1.0, 0.0, 0.0])
}

/// Builds arrow glyph geometry for a 3-component nodal `field` on `skin`.
///
/// Missing/non-nodal/malformed fields or a zero vector field yield an empty
/// [`GlyphData`]. Zero-length vectors and unmatched `u32::MAX` skin vertices
/// (failed unstructured remap, W10-9) are skipped; every arrow consumes 6
/// vertices (tail/head shaft pair + two head stroke pairs) and 6 indices.
/// `colors` is parallel to `line_vertices`.
#[must_use]
pub fn build_glyphs(field: &Field, skin: &SkinMesh, settings: &VectorSettings) -> GlyphData {
    if field.components != 3
        || !matches!(field.location, Location::Node | Location::Point)
        || field.data.len() < field.components
    {
        return GlyphData::default();
    }
    let (min_mag, max_mag) = field.range(None);
    if !max_mag.is_finite() || max_mag <= 0.0 {
        return GlyphData::default();
    }
    let diagonal = Aabb::from_points(&skin.positions).diagonal();
    let diagonal = if diagonal.is_finite() && diagonal > 0.0 {
        diagonal
    } else {
        1.0
    };
    let max_length = settings.scale * GLYPH_LENGTH_FRACTION * diagonal;
    if !max_length.is_finite() || max_length <= 0.0 {
        return GlyphData::default();
    }
    let color_scale = ColorScale {
        min: min_mag,
        max: max_mag,
        colormap: settings.colormap,
        bands: None,
    };

    let n_vertices = skin.positions.len().min(skin.node_of_vertex.len());
    let n_entities = field.n_entities();
    let mut data = GlyphData::default();
    for vertex_index in sampled_vertex_indices(n_vertices, settings.density) {
        let Some(&node) = skin.node_of_vertex.get(vertex_index) else {
            continue;
        };
        // W10-9: unmatched remapped vertices are u32::MAX; skip them instead
        // of indexing far outside the field.
        if node == u32::MAX || node as usize >= n_entities {
            continue;
        }
        let values = field.get(node as usize);
        if values.len() != 3 {
            continue;
        }
        let vector = [values[0], values[1], values[2]];
        if !vector.iter().all(|value| value.is_finite()) {
            continue;
        }
        let magnitude = norm(vector);
        if !magnitude.is_finite() || magnitude <= 0.0 {
            continue; // zero-length vectors are skipped
        }
        let Some(direction) = normalize(vector) else {
            continue;
        };
        let length = max_length * (magnitude / max_mag);
        if !length.is_finite() || length <= 0.0 {
            continue;
        }
        let tail = skin.positions[vertex_index];
        let head = add(tail, vscale(direction, length));
        let perpendicular = stable_perpendicular(direction);
        let (sin_a, cos_a) = HEAD_HALF_ANGLE.sin_cos();
        let back = vscale(direction, -1.0);
        let stroke_a =
            normalize(add(vscale(back, cos_a), vscale(perpendicular, sin_a))).unwrap_or(back);
        let stroke_b =
            normalize(add(vscale(back, cos_a), vscale(perpendicular, -sin_a))).unwrap_or(back);
        let head_length = length * HEAD_STROKE_FRACTION;
        let end_a = add(head, vscale(stroke_a, head_length));
        let end_b = add(head, vscale(stroke_b, head_length));

        let color = match settings.color_mode {
            VectorColorMode::Solid => VECTOR_ACCENT,
            VectorColorMode::Magnitude => color_scale.color(magnitude),
        };
        let base = data.line_vertices.len() as u32;
        for point in [tail, head, head, end_a, head, end_b] {
            data.line_vertices.push(to_f32(point));
            data.colors.push(color);
        }
        data.indices
            .extend([base, base + 1, base + 2, base + 3, base + 4, base + 5]);
    }
    data
}

/// f64 model vector → f32 render vector.
fn to_f32(p: Vec3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// Fields of the current result step that can be drawn as vector glyphs:
/// nodal/point fields with exactly 3 components.
#[must_use]
pub fn vector_field_list(state: &AppState) -> Vec<String> {
    let Some(results) = state.results.as_ref() else {
        return Vec::new();
    };
    let Some(step) = results.set.steps.get(results.step) else {
        return Vec::new();
    };
    step.fields
        .iter()
        .filter(|field| is_vector_field(field))
        .map(|field| field.name.clone())
        .collect()
}

/// Whether `field` is a 3-component field defined on mesh nodes/points (the
/// only fields vector glyphs and streamline integration can sample).
fn is_vector_field(field: &Field) -> bool {
    field.components == 3 && matches!(field.location, Location::Node | Location::Point)
}

/// Selects the 3-component nodal/point field a vector-based plot should use
/// from `fields`: `requested` when present and suitable, else the preferred
/// standard vector field order (`U`, heat flux, displacement, mode shape,
/// wall shear stress), else the first suitable field. Shared by the vector
/// glyph and streamline selectors (W10-13) so their fallback order cannot
/// drift apart.
pub(crate) fn select_vector_field<'a>(
    fields: &'a [Field],
    requested: Option<&str>,
) -> Option<&'a Field> {
    if let Some(name) = requested
        && let Some(field) = fields
            .iter()
            .find(|field| field.name == name && is_vector_field(field))
    {
        return Some(field);
    }
    for name in [
        names::VELOCITY,
        names::HEAT_FLUX,
        names::DISPLACEMENT,
        names::MODE_SHAPE,
        names::WALL_SHEAR_STRESS,
    ] {
        if let Some(field) = fields
            .iter()
            .find(|field| field.name == name && is_vector_field(field))
        {
            return Some(field);
        }
    }
    fields.iter().find(|field| is_vector_field(field))
}

/// The field a vector plot should use: `settings.field` when present in the
/// current step, else the first suitable vector field (preferring velocity,
/// heat flux and displacement in that order).
pub fn active_vector_field(state: &AppState) -> Option<&Field> {
    let results = state.results.as_ref()?;
    let settings = state.view.vectors.as_ref()?;
    let step = results.set.steps.get(results.step)?;
    select_vector_field(&step.fields, settings.field.as_deref())
}

/// Vector glyph geometry for the active state, or `None` when vectors are off
/// or no suitable field/skin exists.
#[must_use]
pub fn active_vector_glyphs(state: &AppState) -> Option<GlyphData> {
    let settings = state.view.vectors.as_ref()?;
    let results = state.results.as_ref()?;
    let field = active_vector_field(state)?;
    let glyphs = build_glyphs(field, &results.skin, settings);
    (!glyphs.is_empty()).then_some(glyphs)
}

/// Vector plot controls shown in the results panel (M4-20).
pub fn show_controls(ui: &mut Ui, state: &mut AppState) {
    if state.results.is_none() {
        return;
    }
    ui.add_space(4.0);
    ui.separator();
    let mut enabled = state.view.vectors.is_some();
    let mut changed = false;
    if ui.checkbox(&mut enabled, "Vector glyphs").changed() {
        if enabled {
            state.view.vectors = Some(VectorSettings::default());
        } else {
            state.view.vectors = None;
        }
        changed = true;
    }
    if !enabled {
        if changed {
            state.touch_scene();
        }
        return;
    }

    let fields = vector_field_list(state);
    let Some(settings) = state.view.vectors.as_mut() else {
        return;
    };
    ui.horizontal(|ui| {
        ui.label("Field");
        let current = settings
            .field
            .clone()
            .unwrap_or_else(|| fields.first().cloned().unwrap_or_else(|| "—".to_owned()));
        egui::ComboBox::from_id_salt("fema_vector_field")
            .selected_text(current)
            .show_ui(ui, |ui| {
                if fields.is_empty() {
                    ui.label(egui::RichText::new("no 3-component fields").weak().small());
                }
                for name in &fields {
                    if ui
                        .selectable_label(settings.field.as_deref() == Some(name), name)
                        .clicked()
                    {
                        settings.field = Some(name.clone());
                        changed = true;
                    }
                }
            });
    });
    ui.horizontal(|ui| {
        ui.label("Density");
        let mut density = settings.density;
        if ui
            .add(egui::DragValue::new(&mut density).range(1..=MAX_GLYPHS))
            .on_hover_text("Target arrow count (capped at 2000).")
            .changed()
        {
            settings.density = density;
            changed = true;
        }
    });
    ui.horizontal(|ui| {
        ui.label("Scale");
        let mut scale = settings.scale;
        if ui
            .add(
                egui::DragValue::new(&mut scale)
                    .speed(0.05)
                    .range(0.0..=100.0),
            )
            .changed()
        {
            settings.scale = scale;
            changed = true;
        }
    });
    let mut color_mode = settings.color_mode;
    egui::ComboBox::from_id_salt("fema_vector_color_mode")
        .selected_text(match color_mode {
            VectorColorMode::Solid => "solid",
            VectorColorMode::Magnitude => "magnitude",
        })
        .show_ui(ui, |ui| {
            if ui
                .selectable_label(color_mode == VectorColorMode::Solid, "solid")
                .clicked()
            {
                color_mode = VectorColorMode::Solid;
            }
            if ui
                .selectable_label(color_mode == VectorColorMode::Magnitude, "magnitude")
                .clicked()
            {
                color_mode = VectorColorMode::Magnitude;
            }
        });
    if color_mode != settings.color_mode {
        settings.color_mode = color_mode;
        changed = true;
    }
    if settings.color_mode == VectorColorMode::Magnitude {
        let mut colormap = settings.colormap;
        egui::ComboBox::from_id_salt("fema_vector_colormap")
            .selected_text(crate::panels::results::colormap_label(colormap))
            .show_ui(ui, |ui| {
                for &option in Colormap::all() {
                    if ui
                        .selectable_label(
                            option == colormap,
                            crate::panels::results::colormap_label(option),
                        )
                        .clicked()
                    {
                        colormap = option;
                    }
                }
            });
        if colormap != settings.colormap {
            settings.colormap = colormap;
            changed = true;
        }
    }
    if changed {
        state.touch_scene();
    }
}

/// Test-only helper: checks a vector against the stable perpendicular rule
/// and returns `(direction, perpendicular)`.
#[cfg(test)]
#[must_use]
fn debug_basis(vector: Vec3) -> Option<(Vec3, Vec3)> {
    let direction = normalize(vector)?;
    Some((direction, stable_perpendicular(direction)))
}

/// Test-only helper: determinant `dot(cross(a, b), c)` for the arrowhead
/// plane test.
#[cfg(test)]
#[must_use]
fn triple_product(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    fema_core::math::dot(cross(a, b), c)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::math::{dot, norm, sub};

    use super::*;

    fn plane_skin() -> SkinMesh {
        // Four vertices in the z = 0 plane, two triangles.
        SkinMesh {
            node_of_vertex: vec![0, 1, 2, 3],
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            triangles: vec![[0, 1, 2], [0, 2, 3]],
            tri_face: vec![1, 1],
            tri_parent_tet: vec![0, 0],
        }
    }

    fn uniform_field(n: usize, v: Vec3) -> Field {
        Field::vector("U", Location::Node, &vec![v; n])
    }

    #[test]
    fn uniform_field_yields_equal_parallel_arrows_with_expected_count() {
        let skin = plane_skin();
        let field = uniform_field(4, [2.0, 0.0, 0.0]);
        let settings = VectorSettings {
            density: 2,
            ..VectorSettings::default()
        };
        let data = build_glyphs(&field, &skin, &settings);
        let expected_count = sampled_vertex_indices(4, 2).len();
        assert_eq!(expected_count, 2);
        assert_eq!(data.line_vertices.len(), expected_count * 6);
        assert_eq!(data.indices.len(), expected_count * 6);
        assert_eq!(data.colors.len(), data.line_vertices.len());
        assert!(data.colors.iter().all(|&c| c == VECTOR_ACCENT));

        // Every shaft (first two vertices of each 6-vertex arrow block) has
        // the same direction (+X) and length.
        let mut lengths = Vec::new();
        for arrow in 0..expected_count {
            let tail = data.line_vertices[arrow * 6];
            let head = data.line_vertices[arrow * 6 + 1];
            let shaft = [
                f64::from(head[0] - tail[0]),
                f64::from(head[1] - tail[1]),
                f64::from(head[2] - tail[2]),
            ];
            assert_relative_eq!(shaft[1], 0.0, epsilon = 1e-6);
            assert_relative_eq!(shaft[2], 0.0, epsilon = 1e-6);
            assert!(shaft[0] > 0.0);
            lengths.push(norm(shaft));
        }
        for length in &lengths {
            assert_relative_eq!(*length, lengths[0], epsilon = 1e-6);
        }
    }

    #[test]
    fn stride_caps_arrow_count_at_2000() {
        let n = 100_000_usize;
        let indices = sampled_vertex_indices(n, 10_000);
        assert!(indices.len() <= MAX_GLYPHS, "{} arrows", indices.len());
        assert!(indices.len() > 1000, "still samples densely");
        assert!(glyph_stride(n, 0) >= 1);
        assert_eq!(sampled_vertex_indices(100, 10_000).len(), 100);
        assert_eq!(sampled_vertex_indices(100, 10).len(), 10);
    }

    #[test]
    fn zero_field_yields_empty_glyphs() {
        let skin = plane_skin();
        let field = uniform_field(4, [0.0, 0.0, 0.0]);
        assert!(
            build_glyphs(&field, &skin, &VectorSettings::default()).is_empty(),
            "zero field has no arrows"
        );
    }

    #[test]
    fn zero_vectors_are_skipped_within_a_nonzero_field() {
        let skin = plane_skin();
        let field = Field::vector(
            "U",
            Location::Node,
            &[
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
            ],
        );
        let data = build_glyphs(
            &field,
            &skin,
            &VectorSettings {
                density: 100,
                ..VectorSettings::default()
            },
        );
        assert_eq!(data.line_vertices.len(), 2 * 6);
    }

    #[test]
    fn arrow_head_strokes_lie_in_the_vector_plane() {
        let skin = plane_skin();
        let field = uniform_field(4, [1.0, 2.0, 3.0]);
        let data = build_glyphs(
            &field,
            &skin,
            &VectorSettings {
                density: 10,
                ..VectorSettings::default()
            },
        );
        let (direction, perpendicular) = debug_basis([1.0, 2.0, 3.0]).expect("basis");
        let normal = cross(direction, perpendicular);
        // Every arrow: head stroke endpoints minus head must be perpendicular
        // to the plane normal (determinant test with the plane basis).
        for arrow in 0..4 {
            let block = &data.line_vertices[arrow * 6..arrow * 6 + 6];
            let head = [
                f64::from(block[1][0]),
                f64::from(block[1][1]),
                f64::from(block[1][2]),
            ];
            for endpoint in [block[3], block[5]] {
                let end = [
                    f64::from(endpoint[0]),
                    f64::from(endpoint[1]),
                    f64::from(endpoint[2]),
                ];
                let d = sub(end, head);
                let out_of_plane = dot(normal, d);
                assert_relative_eq!(out_of_plane, 0.0, epsilon = 1e-5);
                assert_relative_eq!(
                    triple_product(direction, perpendicular, d),
                    0.0,
                    epsilon = 1e-5
                );
                assert!(norm(d) > 0.0, "head stroke has positive length");
            }
        }
    }

    #[test]
    fn magnitude_coloring_uses_the_field_range() {
        let skin = plane_skin();
        let field = Field::vector(
            "U",
            Location::Node,
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [4.0, 0.0, 0.0],
            ],
        );
        let data = build_glyphs(
            &field,
            &skin,
            &VectorSettings {
                density: 100,
                color_mode: VectorColorMode::Magnitude,
                colormap: Colormap::Grayscale,
                ..VectorSettings::default()
            },
        );
        // Three nonzero arrows; grayscale colors are ordered by magnitude.
        assert_eq!(data.line_vertices.len(), 3 * 6);
        let c1 = data.colors[0][0];
        let c2 = data.colors[6][0];
        let c3 = data.colors[12][0];
        assert!(c1 < c2 && c2 < c3, "magnitude order: {c1} {c2} {c3}");
    }

    /// M5-19: vector glyphs work on an unstructured patch skin for a CFD
    /// Point `U` field (the skin vertex -> point mapping is used verbatim).
    #[test]
    fn unstructured_point_velocity_builds_glyphs() {
        let patch = fema_post::results::SurfacePatch {
            name: "inlet".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let skin = fema_post::viz::skin_from_unstructured(std::slice::from_ref(&patch));
        let field = Field::vector(
            names::VELOCITY,
            Location::Point,
            &[[1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        );
        let data = build_glyphs(
            &field,
            &skin,
            &VectorSettings {
                density: 10,
                ..VectorSettings::default()
            },
        );
        assert_eq!(data.line_vertices.len(), 3 * 6, "one arrow per patch point");
        assert!(data.colors.iter().all(|&color| color == VECTOR_ACCENT));
    }

    #[test]
    fn merge_offsets_indices() {
        let a = GlyphData {
            line_vertices: vec![[0.0; 3]; 2],
            indices: vec![0, 1],
            colors: vec![[1, 2, 3]; 2],
        };
        let b = GlyphData {
            line_vertices: vec![[1.0; 3]; 2],
            indices: vec![0, 1],
            colors: vec![[4, 5, 6]; 2],
        };
        let merged = merge_glyph_data(&[a, b]);
        assert_eq!(merged.indices, vec![0, 1, 2, 3]);
        assert_eq!(merged.line_vertices.len(), 4);
        assert_eq!(merged.colors.len(), 4);
    }
}
