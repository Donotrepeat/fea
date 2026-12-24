//! Section planes — task M4-08 (contracts §16 `ViewSettings::section`).
//!
//! [`apply_section`] clips a CPU [`SceneData`] against one plane: everything
//! on the **negative** side of the plane (the side the normal points away
//! from) is removed, cutting the triangles that cross the plane with
//! Sutherland–Hodgman clipping and interpolating positions, normals and
//! colors at the cut. The clipped scene keeps the flat per-triangle vertex
//! layout of [`crate::scene::finish_scene`] (triangle `t` = vertices
//! `3t..3t+3`), with `face_ranges` rebuilt for the surviving triangles so
//! the hover overlay and picking stay consistent.
//!
//! Edge lines are clipped segment-wise too; the scene bounds are left
//! unchanged (the model AABB the section sliders and camera fit use).
//!
//! # Picking and the cut
//!
//! `app.rs` rebuilds the [`crate::picking::FacePicker`] from the clipped
//! scene and also passes the same plane as the picker's [`ClipPlane`], so
//! triangles behind the plane can never be hit.
//!
//! # Controls
//!
//! [`show_controls`] is the small sidebar form: an enable checkbox, origin
//! sliders as fractions of the model bounds, normal presets (±X/±Y/±Z) and
//! a flip button. Any change bumps `scene_version` (`touch_scene`) so the
//! viewport rebuilds. The optional interior cut surface (`slice_tet10`
//! contour, M4-18) is not drawn here.

use std::collections::BTreeMap;

use fema_core::ids::{EntityTag, Vec3};
use fema_core::math::Aabb;

use crate::render::SceneData;
use crate::state::{AppState, SectionPlane};

/// A vertex with the attributes the clipping interpolates.
#[derive(Debug, Clone, Copy)]
struct ClipVertex {
    position: [f32; 3],
    normal: [f32; 3],
    color: [f32; 3],
    /// Optional selection-neutral capture color (M4-25); clipped in parallel
    /// with `color` when the scene carries `capture_colors`.
    capture_color: Option<[f32; 3]>,
}

/// Normalizes `normal`; `None` when it is zero-length or non-finite (an
/// invalid plane leaves the scene unchanged).
#[must_use]
pub fn unit_normal(normal: Vec3) -> Option<Vec3> {
    let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if !len.is_finite() || len <= 0.0 {
        return None;
    }
    Some([normal[0] / len, normal[1] / len, normal[2] / len])
}

/// Flips a plane normal (keeps the other half of the model).
#[must_use]
pub fn flip_normal(normal: Vec3) -> Vec3 {
    [-normal[0], -normal[1], -normal[2]]
}

/// Whether the bounds describe a finite, non-inverted box.
fn bounds_valid(bounds: &Aabb) -> bool {
    bounds
        .min
        .iter()
        .zip(&bounds.max)
        .all(|(lo, hi)| lo.is_finite() && hi.is_finite() && lo <= hi)
}

/// The default section plane for a model with the given bounds: centered,
/// normal `+Z`, enabled.
#[must_use]
pub fn default_section(bounds: &Aabb) -> SectionPlane {
    let center = if bounds_valid(bounds) {
        bounds.center()
    } else {
        [0.0, 0.0, 0.0]
    };
    SectionPlane {
        origin: center,
        normal: [0.0, 0.0, 1.0],
        enabled: true,
    }
}

/// Fraction of `origin[axis]` between the bounds' minimum (0) and maximum
/// (1); 0 when the extent along that axis is degenerate.
#[must_use]
pub fn origin_fraction(bounds: &Aabb, origin: Vec3, axis: usize) -> f64 {
    if !bounds_valid(bounds) {
        return 0.0;
    }
    let extent = bounds.max[axis] - bounds.min[axis];
    if extent.abs() <= 1.0e-30 {
        0.0
    } else {
        ((origin[axis] - bounds.min[axis]) / extent).clamp(0.0, 1.0)
    }
}

/// Sets `origin[axis]` from a 0..1 fraction of the bounds.
pub fn set_origin_fraction(bounds: &Aabb, origin: &mut Vec3, axis: usize, fraction: f64) {
    if !bounds_valid(bounds) {
        return;
    }
    let fraction = if fraction.is_finite() {
        fraction.clamp(0.0, 1.0)
    } else {
        0.0
    };
    origin[axis] = bounds.min[axis] + fraction * (bounds.max[axis] - bounds.min[axis]);
}

/// The model AABB used for the section controls: the mesh nodes when a mesh
/// is loaded, else the geometry bbox, else the unit box.
#[must_use]
pub fn model_bounds(state: &AppState) -> Aabb {
    if let Some(mesh) = state.mesh.as_deref()
        && !mesh.nodes.is_empty()
    {
        return Aabb::from_points(mesh.nodes.iter());
    }
    if let Some(geometry) = state.geometry.as_deref() {
        return geometry.bbox;
    }
    Aabb {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
    }
}

/// Clips `scene` against `plane`: triangles (and edge-line segments) on the
/// plane's negative side are removed, crossing ones are cut (Sutherland–
/// Hodgman) with interpolated normals and colors.
///
/// A disabled plane (`enabled = false`), no plane, or a zero-length normal
/// leaves `scene` unchanged. `bounds` scales the numerical tolerances
/// (degenerate output triangles are dropped; cut vertices are projected
/// exactly onto the plane before the `f32` cast).
pub fn apply_section(scene: &mut SceneData, plane: &Option<SectionPlane>, bounds: &Aabb) {
    let Some(section) = plane.as_ref().filter(|s| s.enabled) else {
        return;
    };
    let Some(normal) = unit_normal(section.normal) else {
        return;
    };
    let origin = section.origin;
    let extent = if bounds_valid(bounds) {
        bounds.diagonal().max(1.0e-30)
    } else {
        1.0
    };

    // Signed distance of a position to the plane: positive = kept side.
    let distance = |position: [f32; 3]| -> f64 {
        let p = [
            position[0] as f64 - origin[0],
            position[1] as f64 - origin[1],
            position[2] as f64 - origin[2],
        ];
        p[0] * normal[0] + p[1] * normal[1] + p[2] * normal[2]
    };

    // Triangle -> face tag (from the pre-clip face ranges).
    let n_tris = scene.indices.len() / 3;
    let mut tri_tag: Vec<Option<EntityTag>> = vec![None; n_tris];
    for (&tag, tris) in &scene.face_ranges {
        for &t in tris {
            if let Some(slot) = tri_tag.get_mut(t as usize) {
                *slot = Some(tag);
            }
        }
    }

    // ---- Clip the triangles.
    let capture_colors = scene
        .capture_colors
        .as_ref()
        .filter(|colors| colors.len() == scene.colors.len());
    let mut out_capture_colors = capture_colors.map(|_| Vec::new());
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut colors: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    let mut face_ranges: BTreeMap<EntityTag, Vec<u32>> = BTreeMap::new();
    // Degenerate-area guard: |cross|² below this is treated as zero area.
    let min_area2 = (1.0e-12 * extent * extent).powi(2);

    for t in 0..n_tris {
        let Some(corners) = scene.indices.get(3 * t..3 * t + 3) else {
            continue;
        };
        let mut verts: [ClipVertex; 3] = [ClipVertex {
            position: [0.0; 3],
            normal: [0.0; 3],
            color: [0.0; 3],
            capture_color: None,
        }; 3];
        let mut valid = true;
        for (slot, &corner) in verts.iter_mut().zip(corners) {
            let v = corner as usize;
            let (Some(&position), Some(&normal), Some(&color)) = (
                scene.positions.get(v),
                scene.normals.get(v),
                scene.colors.get(v),
            ) else {
                valid = false;
                break;
            };
            *slot = ClipVertex {
                position,
                normal,
                color,
                capture_color: capture_colors.and_then(|colors| colors.get(v).copied()),
            };
        }
        if !valid {
            continue;
        }
        let polygon = clip_polygon(&verts, &distance);
        if polygon.len() < 3 {
            continue;
        }
        for k in 1..polygon.len() - 1 {
            let tri = [polygon[0], polygon[k], polygon[k + 1]];
            // Drop zero-area slivers (e.g. a triangle touching the plane at
            // a single vertex produces a degenerate fan piece).
            let [a, b, c] = tri.map(|v| v.position);
            let u = [
                (b[0] - a[0]) as f64,
                (b[1] - a[1]) as f64,
                (b[2] - a[2]) as f64,
            ];
            let w = [
                (c[0] - a[0]) as f64,
                (c[1] - a[1]) as f64,
                (c[2] - a[2]) as f64,
            ];
            let cross = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let area2 = cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2];
            if !area2.is_finite() || area2 <= min_area2 {
                continue;
            }
            let new_tri = (indices.len() / 3) as u32;
            for v in tri {
                let base = positions.len() as u32;
                positions.push(v.position);
                normals.push(v.normal);
                colors.push(v.color);
                if let Some(capture) = &mut out_capture_colors {
                    capture.push(v.capture_color.unwrap_or([0.0; 3]));
                }
                indices.push(base);
            }
            if let Some(tag) = tri_tag.get(t).copied().flatten() {
                face_ranges.entry(tag).or_default().push(new_tri);
            }
        }
    }

    // ---- Clip the edge-line segments.
    let mut line_positions: Vec<[f32; 3]> = Vec::new();
    let mut line_indices: Vec<u32> = Vec::new();
    for seg in scene.line_indices.as_chunks::<2>().0 {
        let (Some(&pa), Some(&pb)) = (
            scene.line_positions.get(seg[0] as usize),
            scene.line_positions.get(seg[1] as usize),
        ) else {
            continue;
        };
        clip_segment(pa, pb, &distance, &mut line_positions, &mut line_indices);
    }

    scene.positions = positions;
    scene.normals = normals;
    scene.colors = colors;
    scene.capture_colors = out_capture_colors;
    scene.indices = indices;
    scene.face_ranges = face_ranges;
    scene.line_positions = line_positions;
    scene.line_indices = line_indices;
    // `bounds` stays the model AABB (sliders, camera fit).
}

/// Sutherland–Hodgman clip of one convex polygon to the half-space
/// `distance >= 0`, interpolating attributes at the cut.
fn clip_polygon(input: &[ClipVertex], distance: &impl Fn([f32; 3]) -> f64) -> Vec<ClipVertex> {
    let mut out = Vec::with_capacity(input.len() + 1);
    for i in 0..input.len() {
        let cur = input[i];
        let next = input[(i + 1) % input.len()];
        let d_cur = distance(cur.position);
        let d_next = distance(next.position);
        let cur_in = d_cur >= 0.0;
        let next_in = d_next >= 0.0;
        if cur_in {
            out.push(cur);
        }
        if cur_in != next_in {
            let t = (d_cur / (d_cur - d_next)).clamp(0.0, 1.0);
            out.push(interpolate(cur, next, t));
        }
    }
    out
}

/// Attribute interpolation at parameter `t` between `a` and `b`. The
/// position is computed in `f64` (the intersection lies on the plane up to
/// `f64` roundoff; the `f32` cast adds at most half an ulp, well inside the
/// 1e-6 acceptance tolerance for model-scale coordinates). Normals are
/// linearly blended and renormalized; colors are linearly blended.
fn interpolate(a: ClipVertex, b: ClipVertex, t: f64) -> ClipVertex {
    let mut position = [0.0_f64; 3];
    for (out, (&pa, &pb)) in position.iter_mut().zip(a.position.iter().zip(&b.position)) {
        let pa = pa as f64;
        let pb = pb as f64;
        *out = pa + t * (pb - pa);
    }

    let mut normal = [0.0_f32; 3];
    for (out, (&na, &nb)) in normal.iter_mut().zip(a.normal.iter().zip(&b.normal)) {
        let na = na as f64;
        let nb = nb as f64;
        *out = (na + t * (nb - na)) as f32;
    }
    let nl = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if nl > 1.0e-12 && nl.is_finite() {
        for slot in &mut normal {
            *slot /= nl;
        }
    }
    let mut color = [0.0_f32; 3];
    for (out, (&ca, &cb)) in color.iter_mut().zip(a.color.iter().zip(&b.color)) {
        let ca = ca as f64;
        let cb = cb as f64;
        *out = (ca + t * (cb - ca)) as f32;
    }
    let capture_color = a.capture_color.zip(b.capture_color).map(|(ca, cb)| {
        let mut blended = [0.0_f32; 3];
        for (out, (&ca, &cb)) in blended.iter_mut().zip(ca.iter().zip(&cb)) {
            let ca = ca as f64;
            let cb = cb as f64;
            *out = (ca + t * (cb - ca)) as f32;
        }
        blended
    });
    ClipVertex {
        position: [position[0] as f32, position[1] as f32, position[2] as f32],
        normal,
        color,
        capture_color,
    }
}

/// Clips one line segment against the half-space; appends the kept part
/// (possibly split into the inside endpoint + the cut point).
fn clip_segment(
    pa: [f32; 3],
    pb: [f32; 3],
    distance: &impl Fn([f32; 3]) -> f64,
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<u32>,
) {
    let da = distance(pa);
    let db = distance(pb);
    let a_in = da >= 0.0;
    let b_in = db >= 0.0;
    match (a_in, b_in) {
        (false, false) => {}
        (true, true) => {
            let base = positions.len() as u32;
            positions.push(pa);
            positions.push(pb);
            indices.extend([base, base + 1]);
        }
        _ => {
            let t = (da / (da - db)).clamp(0.0, 1.0);
            let mut cut = [0.0_f32; 3];
            for (out, (&a, &b)) in cut.iter_mut().zip(pa.iter().zip(&pb)) {
                let a = a as f64;
                let b = b as f64;
                *out = (a + t * (b - a)) as f32;
            }
            let base = positions.len() as u32;
            if a_in {
                positions.push(pa);
                positions.push(cut);
            } else {
                positions.push(cut);
                positions.push(pb);
            }
            indices.extend([base, base + 1]);
        }
    }
}

/// The section-plane controls (small sidebar form, task M4-08).
///
/// Enable checkbox, origin sliders (0..1 fractions of the model bounds) and
/// normal presets (±X/±Y/±Z) plus a flip button. Every change calls
/// [`AppState::touch_scene`] so the viewport rebuilds (and the picker picks
/// up the clipped scene).
pub fn show_controls(ui: &mut egui::Ui, state: &mut AppState) {
    ui.heading("Section plane");
    let bounds = model_bounds(state);
    let mut changed = false;

    let mut enabled = state.view.section.as_ref().is_some_and(|s| s.enabled);
    if ui.checkbox(&mut enabled, "Enable section plane").changed() {
        match state.view.section.as_mut() {
            Some(section) => section.enabled = enabled,
            None if enabled => state.view.section = Some(default_section(&bounds)),
            None => {}
        }
        changed = true;
    }

    if let Some(section) = state.view.section.as_mut()
        && section.enabled
    {
        ui.add_space(4.0);
        ui.label("Origin (fraction of model bounds)");
        for (axis, label) in ["x", "y", "z"].iter().enumerate() {
            let mut fraction = origin_fraction(&bounds, section.origin, axis);
            if ui
                .add(
                    egui::Slider::new(&mut fraction, 0.0..=1.0)
                        .text(format!("origin {label} [{:.4} m]", section.origin[axis])),
                )
                .changed()
            {
                set_origin_fraction(&bounds, &mut section.origin, axis, fraction);
                changed = true;
            }
        }

        ui.add_space(4.0);
        ui.label("Normal");
        ui.horizontal(|ui| {
            for (label, normal) in [
                ("+X", [1.0, 0.0, 0.0]),
                ("−X", [-1.0, 0.0, 0.0]),
                ("+Y", [0.0, 1.0, 0.0]),
                ("−Y", [0.0, -1.0, 0.0]),
            ] {
                if ui.button(label).clicked() {
                    section.normal = normal;
                    changed = true;
                }
            }
        });
        ui.horizontal(|ui| {
            for (label, normal) in [("+Z", [0.0, 0.0, 1.0]), ("−Z", [0.0, 0.0, -1.0])] {
                if ui.button(label).clicked() {
                    section.normal = normal;
                    changed = true;
                }
            }
            if ui.button("Flip").clicked() {
                section.normal = flip_normal(section.normal);
                changed = true;
            }
        });
        let n = section.normal;
        ui.label(format!("normal = ({:.2}, {:.2}, {:.2})", n[0], n[1], n[2]));
    }

    if changed {
        state.touch_scene();
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};

    use super::*;
    use crate::picking::FacePicker;
    use crate::scene::build_scene;
    use crate::state::Selection;

    fn unit_box_scene() -> (SceneData, Aabb) {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let scene = build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new());
        let bounds = scene.bounds;
        (scene, bounds)
    }

    fn z_mid_section() -> SectionPlane {
        SectionPlane {
            origin: [0.5, 0.5, 0.5],
            normal: [0.0, 0.0, 1.0],
            enabled: true,
        }
    }

    /// A box with a z-mid section keeps only triangles on the positive side
    /// (z ≥ 0.5), all cut vertices lie on the plane (1e-6), face_ranges stay
    /// consistent, and the cut produces new triangles.
    #[test]
    fn z_mid_section_keeps_only_the_positive_side_with_vertices_on_the_plane() {
        let (mut scene, bounds) = unit_box_scene();
        let before = scene.indices.len() / 3;
        apply_section(&mut scene, &Some(z_mid_section()), &bounds);

        let after = scene.indices.len() / 3;
        assert!(after > 0, "the kept half has triangles");
        assert!(after < before, "the negative half was removed");
        assert_eq!(scene.positions.len(), after * 3, "flat per-triangle layout");
        assert_eq!(scene.colors.len(), after * 3);

        let mut on_plane = 0_usize;
        for tri in scene.indices.as_chunks::<3>().0 {
            for &i in tri {
                let z = scene.positions[i as usize][2] as f64;
                assert!(
                    z >= 0.5 - 1.0e-6,
                    "a kept vertex lies on the negative side: z = {z}"
                );
                if (z - 0.5).abs() < 1.0e-6 {
                    on_plane += 1;
                }
            }
        }
        assert!(
            on_plane > 0,
            "cut boundary vertices must lie on the section plane"
        );

        // Every output triangle belongs to exactly one face range.
        let total_in_ranges: usize = scene.face_ranges.values().map(Vec::len).sum();
        assert_eq!(total_in_ranges, after);
        assert!(!scene.face_ranges.contains_key(&face::ZMIN));
        assert!(scene.face_ranges.contains_key(&face::ZMAX));

        // Edge lines are clipped too: all remaining line vertices are on the
        // kept side.
        for p in &scene.line_positions {
            assert!((p[2] as f64) >= 0.5 - 1.0e-6);
        }
    }

    /// M4-25: section clipping keeps the optional selection-neutral capture
    /// colors parallel to the clipped display colors, without the highlight.
    #[test]
    fn section_clips_capture_colors_in_parallel() {
        use std::collections::BTreeSet;

        use crate::scene::SELECTED_FACE_COLOR;

        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let selection = Selection {
            faces: BTreeSet::from([face::ZMAX]),
            hovered_face: None,
        };
        let mut scene = build_scene(Some(&mesh), None, &selection, &BTreeMap::new());
        let bounds = scene.bounds;
        assert!(scene.capture_colors.is_some());
        apply_section(&mut scene, &Some(z_mid_section()), &bounds);
        let capture = scene
            .capture_colors
            .as_ref()
            .expect("capture colors remain after clipping");
        assert_eq!(capture.len(), scene.colors.len());
        assert_eq!(capture.len(), scene.positions.len());
        assert!(scene.is_consistent());
        assert!(
            scene.colors.contains(&SELECTED_FACE_COLOR),
            "the kept selected top face stays highlighted on screen"
        );
        assert!(
            capture.iter().all(|&color| color != SELECTED_FACE_COLOR),
            "capture colors must not carry the selection highlight"
        );
    }

    /// Disabled plane, no plane and a zero normal leave the scene unchanged.
    #[test]
    fn disabled_or_invalid_section_is_a_no_op() {
        let (scene, bounds) = unit_box_scene();

        let mut disabled = scene.clone();
        let mut plane = z_mid_section();
        plane.enabled = false;
        apply_section(&mut disabled, &Some(plane), &bounds);
        assert_eq!(disabled, scene, "disabled section → scene unchanged");

        let mut none = scene.clone();
        apply_section(&mut none, &None, &bounds);
        assert_eq!(none, scene, "no section → scene unchanged");

        let mut zero = scene.clone();
        let zero_normal = SectionPlane {
            origin: [0.5, 0.5, 0.5],
            normal: [0.0, 0.0, 0.0],
            enabled: true,
        };
        apply_section(&mut zero, &Some(zero_normal), &bounds);
        assert_eq!(zero, scene, "zero normal → scene unchanged");
    }

    /// Flipping the normal keeps the opposite half.
    #[test]
    fn flipped_normal_keeps_the_negative_side() {
        let (mut scene, bounds) = unit_box_scene();
        let mut plane = z_mid_section();
        plane.normal = flip_normal(plane.normal);
        apply_section(&mut scene, &Some(plane), &bounds);
        assert!(!scene.indices.is_empty());
        for &i in &scene.indices {
            let z = scene.positions[i as usize][2] as f64;
            assert!(
                z <= 0.5 + 1.0e-6,
                "kept vertex on the positive side: z = {z}"
            );
        }
        assert!(scene.face_ranges.contains_key(&face::ZMIN));
        assert!(!scene.face_ranges.contains_key(&face::ZMAX));
    }

    /// The picker built from the clipped scene ignores culled faces: a ray
    /// from below the cut reaches the top face from inside, not the removed
    /// bottom face.
    #[test]
    fn picker_ignores_culled_faces() {
        let (mut scene, bounds) = unit_box_scene();
        apply_section(&mut scene, &Some(z_mid_section()), &bounds);
        let picker = FacePicker::new(&scene);
        assert!(!picker.is_empty());

        let clip = crate::picking::ClipPlane::from_section(&z_mid_section());
        // Ray from far below the box traveling +z through the center.
        let origin = glam::Vec3::new(0.5, 0.5, -1.0);
        let dir = glam::Vec3::new(0.0, 0.0, 1.0);
        for clip_arg in [None, clip] {
            let hit = picker.pick((origin, dir), clip_arg);
            let (face, t, point) = hit.expect("the top face is still hit from inside");
            assert_eq!(face, face::ZMAX, "bottom face ZMIN was culled");
            assert_relative_eq!(t, 2.0, epsilon = 1.0e-4,);
            assert_relative_eq!(point.z, 1.0, epsilon = 1.0e-4);
        }
    }

    /// Normal presets axe unit vectors; origin fractions map between the
    /// bounds and the plane origin.
    #[test]
    fn helpers_unit_normal_and_fractions() {
        let bounds = Aabb {
            min: [0.0, 0.0, 0.0],
            max: [2.0, 4.0, 6.0],
        };
        let fraction = origin_fraction(&bounds, [1.0, 2.0, 3.0], 1);
        assert_relative_eq!(fraction, 0.5, epsilon = 1.0e-12);
        let mut origin = [0.0; 3];
        set_origin_fraction(&bounds, &mut origin, 2, 0.25);
        assert_relative_eq!(origin[2], 1.5, epsilon = 1.0e-12);

        let section = default_section(&bounds);
        assert!(section.enabled);
        assert_relative_eq!(section.origin[0], 1.0, epsilon = 1.0e-12);
        assert_relative_eq!(section.origin[2], 3.0, epsilon = 1.0e-12);
        assert_eq!(section.normal, [0.0, 0.0, 1.0]);

        let u = unit_normal([0.0, 3.0, 4.0]).expect("non-zero");
        assert_relative_eq!(u[1], 0.6, epsilon = 1.0e-12);
        assert_relative_eq!(u[2], 0.8, epsilon = 1.0e-12);
        assert!(unit_normal([0.0, 0.0, 0.0]).is_none());
    }
}
