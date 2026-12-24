//! Interactive view cube overlay — task M4-06 (spec §11).
//!
//! A small unit cube drawn in the viewport's top-right corner with the
//! current camera orientation, labelled per face. Clicking a face animates
//! the camera to that face's canonical view.
//!
//! # Conventions (consistent with [`crate::camera`], +Z up)
//!
//! * The cube is the unit cube around the origin (corners at ±0.5). It is
//!   drawn with a *fixed* virtual cube camera (orientation = the real
//!   camera's azimuth/elevation, fixed viewing distance and FOV), so the
//!   widget keeps a constant visual size regardless of zoom. The projected
//!   cube is then scaled/translated to fit the widget with a small margin.
//! * Face labels: `+X`, `-X`, `+Y`, `-Y`, `TOP`, `BOTTOM`, where
//!   `TOP` = +Z and `BOTTOM` = −Z (the +Z-up analogue of "top"/"bottom").
//! * Axis colours: X red, Y green, Z blue; each face label is drawn in its
//!   axis colour (see [`AXIS_COLOR_X`], [`AXIS_COLOR_Y`], [`AXIS_COLOR_Z`]).
//! * Canonical views per face (eye direction that makes the face frontmost):
//!   `+X` → azimuth 0, elevation 0; `-X` → azimuth π; `+Y` → azimuth π/2;
//!   `-Y` → azimuth −π/2; `TOP` → elevation [`crate::camera::MAX_ELEVATION`]
//!   (clamped 89.9°, azimuth 0); `BOTTOM` → −[`crate::camera::MAX_ELEVATION`],
//!   azimuth 0. For the pole views the turntable azimuth is degenerate, so a
//!   fixed azimuth of 0 keeps the animation targets deterministic.
//! * Frontmost face = the face with the **largest projected area** (under
//!   the fixed perspective, the near face always projects strictly larger
//!   than its hidden opposite). Clicks are only accepted when the pointer is
//!   inside a projected face polygon — the overlay never steals scroll or
//!   drag events from the viewport.
//!
//! The pure math ([`CubeProjection`], [`project_cube`], [`frontmost_face`],
//! [`face_at`], [`point_in_polygon`], [`polygon_area`], [`cubic_ease`],
//! [`CameraAnim`], [`CubeFace`]) is egui-free and unit-tested without a GUI;
//! only [`draw`] touches egui.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Vec2, Vec3, Vec4Swizzles};

use crate::camera::{Camera, MAX_ELEVATION};

/// Duration of a view-cube camera animation [s].
pub const ANIM_DURATION: f32 = 0.25;

/// Fixed viewing distance of the virtual cube camera (cube half-diagonal
/// ≈ 0.87, so this gives a mild, zoom-independent perspective) [model units].
const CUBE_VIEW_DISTANCE: f32 = 3.0;

/// Vertical field of view of the virtual cube camera [radians].
const CUBE_FOV_Y: f32 = 45.0_f32.to_radians();

/// Fraction of the widget side kept free as a border around the projected
/// cube.
const FIT_MARGIN_FRACTION: f32 = 0.10;

/// Minimum widget side length; smaller panels do not draw the overlay [px].
const MIN_WIDGET_SIDE: f32 = 56.0;

/// Widget side as a fraction of the viewport's smaller dimension, clamped to
/// [`MIN_WIDGET_SIDE`]..[`MAX_WIDGET_SIDE`] [px].
const WIDGET_SIDE_FRACTION: f32 = 0.18;
/// Maximum widget side length [px].
const MAX_WIDGET_SIDE: f32 = 120.0;
/// Distance between the widget and the viewport edges [px].
const WIDGET_MARGIN: f32 = 8.0;

/// Fill brightness of a face exactly facing the eye, 0..1.
const SHADE_AMBIENT: f32 = 0.55;

/// Axis colour convention: X red (sRGB).
pub const AXIS_COLOR_X: egui::Color32 = egui::Color32::from_rgb(204, 62, 62);
/// Axis colour convention: Y green (sRGB).
pub const AXIS_COLOR_Y: egui::Color32 = egui::Color32::from_rgb(76, 175, 80);
/// Axis colour convention: Z blue (sRGB).
pub const AXIS_COLOR_Z: egui::Color32 = egui::Color32::from_rgb(66, 133, 244);
/// Base fill brightness of a fully lit face (grey, sRGB).
const FACE_BASE_GRAY: u8 = 205;
/// Cube edge stroke colour (sRGB grey).
const EDGE_COLOR: egui::Color32 = egui::Color32::from_gray(70);

/// The six faces of the view cube.
///
/// Declaration order defines [`CubeFace::index`]; the constant
/// [`FACES`] lists them all.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CubeFace {
    /// Face facing +X.
    PosX,
    /// Face facing −X.
    NegX,
    /// Face facing +Y.
    PosY,
    /// Face facing −Y.
    NegY,
    /// Face facing +Z ("TOP" in the +Z-up convention).
    PosZ,
    /// Face facing −Z ("BOTTOM" in the +Z-up convention).
    NegZ,
}

/// All six faces, in [`CubeFace`] declaration order.
pub const FACES: [CubeFace; 6] = [
    CubeFace::PosX,
    CubeFace::NegX,
    CubeFace::PosY,
    CubeFace::NegY,
    CubeFace::PosZ,
    CubeFace::NegZ,
];

/// Unit-cube corner positions, indexed by bit pattern: bit 0 = +X, bit 1 =
/// +Y, bit 2 = +Z (corner 7 = (0.5, 0.5, 0.5)).
const CORNER_POSITIONS: [Vec3; 8] = [
    Vec3::new(-0.5, -0.5, -0.5),
    Vec3::new(0.5, -0.5, -0.5),
    Vec3::new(-0.5, 0.5, -0.5),
    Vec3::new(0.5, 0.5, -0.5),
    Vec3::new(-0.5, -0.5, 0.5),
    Vec3::new(0.5, -0.5, 0.5),
    Vec3::new(-0.5, 0.5, 0.5),
    Vec3::new(0.5, 0.5, 0.5),
];

/// Per-face corner indices into [`CORNER_POSITIONS`], wound so that
/// `cross(c1 − c0, c2 − c0)` equals the outward face normal (unit-tested).
const FACE_CORNER_INDICES: [[usize; 4]; 6] = [
    [1, 3, 7, 5], // PosX
    [0, 4, 6, 2], // NegX
    [2, 6, 7, 3], // PosY
    [0, 1, 5, 4], // NegY
    [4, 5, 7, 6], // PosZ
    [0, 2, 3, 1], // NegZ
];

impl CubeFace {
    /// Index into the face-indexed arrays of [`CubeProjection`] and the
    /// [`FACES`] / [`FACE_CORNER_INDICES`] tables.
    #[must_use]
    pub fn index(self) -> usize {
        self as usize
    }

    /// Outward unit normal of the face in world space.
    #[must_use]
    pub fn normal(self) -> Vec3 {
        match self {
            CubeFace::PosX => Vec3::X,
            CubeFace::NegX => Vec3::NEG_X,
            CubeFace::PosY => Vec3::Y,
            CubeFace::NegY => Vec3::NEG_Y,
            CubeFace::PosZ => Vec3::Z,
            CubeFace::NegZ => Vec3::NEG_Z,
        }
    }

    /// Face label drawn at the face centre (ASCII `-` for the minus sign).
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            CubeFace::PosX => "+X",
            CubeFace::NegX => "-X",
            CubeFace::PosY => "+Y",
            CubeFace::NegY => "-Y",
            CubeFace::PosZ => "TOP",
            CubeFace::NegZ => "BOTTOM",
        }
    }

    /// Axis colour of the face label (X red, Y green, Z blue; TOP/BOTTOM = Z).
    #[must_use]
    pub fn label_color(self) -> egui::Color32 {
        match self {
            CubeFace::PosX | CubeFace::NegX => AXIS_COLOR_X,
            CubeFace::PosY | CubeFace::NegY => AXIS_COLOR_Y,
            CubeFace::PosZ | CubeFace::NegZ => AXIS_COLOR_Z,
        }
    }

    /// Canonical `(azimuth, elevation)` [radians] of the camera orientation
    /// that shows this face frontmost. Side faces are viewed from their
    /// axis; the pole views use elevation ±[`MAX_ELEVATION`] (just under the
    /// pole, keeping the turntable up vector defined) and azimuth 0.
    #[must_use]
    pub fn canonical_view(self) -> (f32, f32) {
        match self {
            CubeFace::PosX => (0.0, 0.0),
            CubeFace::NegX => (PI, 0.0),
            CubeFace::PosY => (FRAC_PI_2, 0.0),
            CubeFace::NegY => (-FRAC_PI_2, 0.0),
            CubeFace::PosZ => (0.0, MAX_ELEVATION),
            CubeFace::NegZ => (0.0, -MAX_ELEVATION),
        }
    }

    /// The animation target camera for this face: `base`'s target, distance
    /// and field of view are kept; only azimuth/elevation change.
    #[must_use]
    pub fn canonical_camera(self, base: &Camera) -> Camera {
        let (azimuth, elevation) = self.canonical_view();
        Camera {
            target: base.target,
            distance: base.distance,
            azimuth,
            elevation,
            fov_y: base.fov_y,
        }
    }
}

/// Camera animation between two orientations, driven by the app.
///
/// The app owns the current animation, advances `t` with the frame time
/// ([`CameraAnim::advance`]), applies [`CameraAnim::current`] to the camera
/// before rendering and drops the animation once [`CameraAnim::is_done`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraAnim {
    /// Camera at the start of the animation (`t = 0`).
    pub from: Camera,
    /// Camera at the end of the animation (`t = 1`, returned exactly).
    pub to: Camera,
    /// Progress in 0..1 (linear; the easing is applied in
    /// [`CameraAnim::current`]).
    pub t: f32,
}

impl CameraAnim {
    /// Starts an animation from `from` towards `to` at `t = 0`.
    ///
    /// The target's elevation is clamped to ±[`MAX_ELEVATION`] here, so a
    /// finished animation always leaves the camera inside the turntable's
    /// elevation range (the target returned at `t = 1` is this clamped
    /// camera).
    #[must_use]
    pub fn new(from: Camera, to: Camera) -> Self {
        let mut to = to;
        to.elevation = to.elevation.clamp(-MAX_ELEVATION, MAX_ELEVATION);
        Self { from, to, t: 0.0 }
    }

    /// Cubic ease-in-out: slow start, slow end, monotone in 0..1, with
    /// `ease(0) = 0` and `ease(1) = 1`.
    #[must_use]
    pub fn ease(t: f32) -> f32 {
        let t = t.clamp(0.0, 1.0);
        if t < 0.5 {
            4.0 * t * t * t
        } else {
            1.0 - (-2.0 * t + 2.0).powi(3) / 2.0
        }
    }

    /// Advances the animation by `dt` seconds; the progress saturates at 1.
    /// Non-positive or non-finite `dt` is ignored.
    pub fn advance(&mut self, dt: f32) {
        if dt.is_finite() && dt > 0.0 {
            self.t = (self.t + dt / ANIM_DURATION).min(1.0);
        }
    }

    /// Whether the animation has reached `t = 1`.
    #[must_use]
    pub fn is_done(&self) -> bool {
        self.t >= 1.0
    }

    /// The interpolated camera at the current progress.
    ///
    /// Target, distance and FOV lerp linearly (after easing), elevation is
    /// clamped to ±[`MAX_ELEVATION`], and azimuth takes the shortest path
    /// around the pole (see [`wrap_angle`]). At `t ≥ 1` the target camera is
    /// returned **exactly**, so an animation always lands on its goal.
    #[must_use]
    pub fn current(&self) -> Camera {
        if self.t >= 1.0 {
            return self.to;
        }
        let e = Self::ease(self.t);
        let delta_azimuth = wrap_angle(self.to.azimuth - self.from.azimuth);
        Camera {
            target: self.from.target.lerp(self.to.target, e),
            distance: self.from.distance + e * (self.to.distance - self.from.distance),
            azimuth: wrap_angle(self.from.azimuth + e * delta_azimuth),
            elevation: (self.from.elevation + e * (self.to.elevation - self.from.elevation))
                .clamp(-MAX_ELEVATION, MAX_ELEVATION),
            fov_y: self.from.fov_y + e * (self.to.fov_y - self.from.fov_y),
        }
    }
}

/// Wraps an angle [radians] into −π..π, so azimuth deltas take the shortest
/// path around the pole (e.g. 350° → 10° becomes +20°, not −340°).
#[must_use]
pub fn wrap_angle(angle: f32) -> f32 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// A projected unit cube in widget-local pixel coordinates, ready for
/// drawing and hit-testing.
///
/// Widget-local means: origin at the widget's top-left, +Y down, the same
/// convention egui uses, but as plain [`glam::Vec2`] so the pure helpers stay
/// egui-free.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CubeProjection {
    /// Projected corner positions ([`CORNER_POSITIONS`] indexing).
    pub corners: [Vec2; 8],
    /// Projected face-centre positions (label anchors), per [`FACES`].
    pub centers: [Vec2; 6],
    /// Distance in front of the eye of each face centre [model units];
    /// **smaller = closer to the eye**.
    pub depths: [f32; 6],
    /// Headlight shade of each face in 0..1 (1 = facing the eye directly).
    pub shades: [f32; 6],
}

impl CubeProjection {
    /// The projected polygon (4 widget-local corners) of a face.
    #[must_use]
    pub fn face_polygon(&self, face: CubeFace) -> [Vec2; 4] {
        FACE_CORNER_INDICES[face.index()].map(|i| self.corners[i])
    }

    /// The projected face-centre position (label anchor) of a face.
    #[must_use]
    pub fn face_center(&self, face: CubeFace) -> Vec2 {
        self.centers[face.index()]
    }
}

/// Projects the unit cube for `camera`'s orientation into widget-local
/// pixel coordinates of a `size`-sized widget (origin = top-left, +Y down).
///
/// A fixed virtual cube camera (see the module docs) provides a
/// zoom-independent perspective; the projected cube is then uniformly
/// scaled/translated to fit the widget with a small margin.
#[must_use]
pub fn project_cube(size: Vec2, camera: &Camera) -> CubeProjection {
    // Clamp the pole elevation exactly like the real camera so the fixed
    // look-at up vector (+Z) stays defined even for a hand-set camera.
    let cube_camera = Camera {
        target: Vec3::ZERO,
        distance: CUBE_VIEW_DISTANCE,
        azimuth: camera.azimuth,
        elevation: camera.elevation.clamp(-MAX_ELEVATION, MAX_ELEVATION),
        fov_y: CUBE_FOV_Y,
    };
    let aspect = if size.x.is_finite() && size.y.is_finite() && size.x > 0.0 && size.y > 0.0 {
        size.x / size.y
    } else {
        1.0
    };
    let view = cube_camera.view_matrix();
    let view_projection = cube_camera.projection(aspect) * view;
    let forward = (cube_camera.target - cube_camera.eye()).normalize_or_zero();

    // World-space face centres (mean of the face corners) for depth/shading.
    let world_face_centers: [Vec3; 6] = FACES.map(|face| {
        FACE_CORNER_INDICES[face.index()]
            .iter()
            .map(|&i| CORNER_POSITIONS[i])
            .sum::<Vec3>()
            / 4.0
    });

    // NDC → widget-local pixels (NDC +Y up, screen +Y down).
    let mut corners = [Vec2::ZERO; 8];
    for (corner, &position) in corners.iter_mut().zip(&CORNER_POSITIONS) {
        let clip = view_projection * position.extend(1.0);
        // The cube sits in front of the fixed camera, so `clip.w > 0`; a
        // zero guard keeps the division total for degenerate inputs.
        let w = if clip.w != 0.0 { clip.w } else { 1.0 };
        let ndc = clip.xy() / w;
        *corner = Vec2::new(0.5 * (ndc.x + 1.0) * size.x, 0.5 * (1.0 - ndc.y) * size.y);
    }

    // Fit the projected cube into the widget with a margin.
    let mut min = corners[0];
    let mut max = corners[0];
    for &c in &corners[1..] {
        min = min.min(c);
        max = max.max(c);
    }
    let available = (size * (1.0 - 2.0 * FIT_MARGIN_FRACTION)).max(Vec2::ONE);
    let bbox_size = max - min;
    let scale = if bbox_size.x > f32::EPSILON && bbox_size.y > f32::EPSILON {
        (available.x / bbox_size.x).min(available.y / bbox_size.y)
    } else {
        1.0
    };
    let widget_center = 0.5 * size;
    let bbox_center = 0.5 * (min + max);
    for corner in &mut corners {
        *corner = widget_center + (*corner - bbox_center) * scale;
    }

    let centers: [Vec2; 6] = FACES.map(|face| {
        let corners = FACE_CORNER_INDICES[face.index()].map(|i| corners[i]);
        corners.iter().sum::<Vec2>() / 4.0
    });
    // In right-handed view space points in front of the camera have a
    // negative view-space Z; negate it into a positive "distance in front
    // of the eye", where a smaller value means closer.
    let depths: [f32; 6] = world_face_centers.map(|center| -view.transform_point3(center).z);
    let shades: [f32; 6] = FACES.map(|face| {
        let facing = face.normal().dot(-forward).max(0.0);
        SHADE_AMBIENT + (1.0 - SHADE_AMBIENT) * facing
    });

    CubeProjection {
        corners,
        centers,
        depths,
        shades,
    }
}

/// The frontmost face of a projection: the one with the **largest projected
/// area**. Under the fixed perspective of [`project_cube`] the near face of
/// a pair of opposite faces always projects strictly larger than the hidden
/// one, so the maximum is unique for any real camera orientation.
#[must_use]
pub fn frontmost_face(projection: &CubeProjection) -> CubeFace {
    FACES
        .into_iter()
        .reduce(|best, face| {
            if polygon_area(projection.face_polygon(face).as_slice())
                > polygon_area(projection.face_polygon(best).as_slice())
            {
                face
            } else {
                best
            }
        })
        .expect("FACES is never empty")
}

/// The face to activate for a click at widget-local `position`: among the
/// faces whose projected polygon contains the position, the **nearest** one
/// (smallest depth). `None` when the position is outside the cube
/// silhouette, i.e. outside every face polygon.
#[must_use]
pub fn face_at(projection: &CubeProjection, position: Vec2) -> Option<CubeFace> {
    FACES
        .into_iter()
        .filter(|face| point_in_polygon(position, &projection.face_polygon(*face)))
        .reduce(|best, face| {
            if projection.depths[face.index()] < projection.depths[best.index()] {
                face
            } else {
                best
            }
        })
}

/// Unsigned polygon area by the shoelace formula [px²]. Works for convex and
/// mildly non-convex simple polygons in any winding order.
#[must_use]
pub fn polygon_area(polygon: &[Vec2]) -> f32 {
    let mut area = 0.0;
    let mut previous = polygon.len().wrapping_sub(1);
    for (i, &p) in polygon.iter().enumerate() {
        let q = polygon[previous];
        area += (q.x + p.x) * (q.y - p.y);
        previous = i;
    }
    (area * 0.5).abs()
}

/// Even-odd point-in-polygon test (ray casting). Points exactly on an edge
/// classify either way — irrelevant for clicks, where a one-pixel ambiguity
/// does not matter.
#[must_use]
pub fn point_in_polygon(point: Vec2, polygon: &[Vec2]) -> bool {
    if polygon.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut previous = polygon.len() - 1;
    for (i, &p) in polygon.iter().enumerate() {
        let q = polygon[previous];
        // `(p.y > point.y) != (q.y > point.y)` guarantees `p.y != q.y`, so
        // the division below is safe.
        if (p.y > point.y) != (q.y > point.y) {
            let x_at = q.x + (point.y - q.y) * (p.x - q.x) / (p.y - q.y);
            if point.x < x_at {
                inside = !inside;
            }
        }
        previous = i;
    }
    inside
}

/// Draws the view cube overlay in `viewport_rect`'s top-right corner and
/// returns the animation a click requested (the app stores and drives it).
///
/// `camera` is the current viewport camera; `anim` is the animation
/// currently in flight (context only — a new click replaces it). The overlay
/// only reacts to primary clicks inside a projected face polygon; scroll,
/// drag and keyboard events are left to the viewport.
pub fn draw(
    ui: &mut egui::Ui,
    camera: &Camera,
    anim: &mut Option<CameraAnim>,
    viewport_rect: egui::Rect,
) -> Option<CameraAnim> {
    let area = viewport_rect;
    let side = (WIDGET_SIDE_FRACTION * area.width().min(area.height()))
        .clamp(MIN_WIDGET_SIDE, MAX_WIDGET_SIDE);
    if area.width() < side + 2.0 * WIDGET_MARGIN || area.height() < side + 2.0 * WIDGET_MARGIN {
        return None; // panel too small for the overlay
    }
    let rect = egui::Rect::from_min_size(
        egui::pos2(
            area.right() - WIDGET_MARGIN - side,
            area.top() + WIDGET_MARGIN,
        ),
        egui::vec2(side, side),
    );
    let origin = Vec2::new(rect.left(), rect.top());
    let size = Vec2::new(side, side);
    let projection = project_cube(size, camera);

    let painter = ui.painter();
    // Paint far faces first so near faces (and their labels) cover them.
    let mut order: [usize; 6] = std::array::from_fn(|i| i);
    order.sort_by(|&a, &b| projection.depths[b].total_cmp(&projection.depths[a]));
    for face in order.map(|i| FACES[i]) {
        let polygon = projection.face_polygon(face);
        let points: Vec<egui::Pos2> = polygon
            .iter()
            .map(|p| egui::pos2(origin.x + p.x, origin.y + p.y))
            .collect();
        let shade = projection.shades[face.index()];
        let fill = egui::Color32::from_gray((FACE_BASE_GRAY as f32 * shade) as u8);
        painter.add(egui::Shape::convex_polygon(
            points,
            fill,
            egui::Stroke::new(1.0, EDGE_COLOR),
        ));
        let center = projection.face_center(face);
        painter.text(
            egui::pos2(origin.x + center.x, origin.y + center.y),
            egui::Align2::CENTER_CENTER,
            face.label(),
            egui::FontId::proportional(0.13 * side),
            face.label_color(),
        );
    }

    // Invisible widget covering the cube area; only primary clicks inside
    // the projected face polygons are consumed (never scroll or drags).
    let response = ui.allocate_rect(rect, egui::Sense::click());
    if let Some(pointer) = response.interact_pointer_pos() {
        let local = Vec2::new(pointer.x - rect.left(), pointer.y - rect.top());
        if response.hovered() && face_at(&projection, local).is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
    }
    if response.clicked()
        && let Some(pointer) = response.interact_pointer_pos()
    {
        let local = Vec2::new(pointer.x - rect.left(), pointer.y - rect.top());
        if let Some(face) = face_at(&projection, local) {
            // A click always restarts from the current camera (which is
            // the animated camera while an animation is in flight), so
            // the motion stays continuous — except when the same target
            // is already animating, which must not restart the motion.
            let target = face.canonical_camera(camera);
            if !anim.as_ref().is_some_and(|running| running.to == target) {
                return Some(CameraAnim::new(*camera, target));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use approx::assert_relative_eq;

    use super::*;

    /// A 200 × 200 px widget at the origin, as used by the pure tests.
    ///
    /// The projection is widget-local, so the origin is implicit: the widget
    /// spans (0, 0)..(200, 200).
    const WIDGET: f32 = 200.0;

    fn project_canonical(face: CubeFace) -> CubeProjection {
        let camera = face.canonical_camera(&Camera::default());
        project_cube(Vec2::splat(WIDGET), &camera)
    }

    #[test]
    fn face_corner_windings_match_outward_normals() {
        for face in FACES {
            let indices = FACE_CORNER_INDICES[face.index()];
            let a = CORNER_POSITIONS[indices[0]];
            let b = CORNER_POSITIONS[indices[1]];
            let c = CORNER_POSITIONS[indices[2]];
            // Unit-cube geometry: exact cross product up to f32 round-off.
            let normal = (b - a).cross(c - a).normalize();
            assert_relative_eq!(normal.dot(face.normal()), 1.0, epsilon = 1.0e-6);
        }
    }

    /// The acceptance criterion: for each canonical view the requested face
    /// is frontmost, i.e. it has the largest projected area. The fixed
    /// perspective guarantees the near face projects strictly larger than
    /// its hidden opposite, so no tolerance is needed (pure ordering test).
    #[test]
    fn canonical_views_make_requested_face_frontmost() {
        for face in FACES {
            let projection = project_canonical(face);
            assert_eq!(
                frontmost_face(&projection),
                face,
                "face {face:?} must be frontmost in its canonical view"
            );
        }
    }

    #[test]
    fn canonical_views_respect_elevation_clamping() {
        // The pole views must stay just under ±90° so the turntable up
        // vector remains defined; 1e-7 distinguishes them from FRAC_PI_2.
        assert_relative_eq!(
            CubeFace::PosZ.canonical_view().1,
            MAX_ELEVATION,
            epsilon = 1.0e-7
        );
        assert_relative_eq!(
            CubeFace::NegZ.canonical_view().1,
            -MAX_ELEVATION,
            epsilon = 1.0e-7
        );
        // Const assertion: MAX_ELEVATION must stay strictly under the pole.
        const { assert!(MAX_ELEVATION < FRAC_PI_2 - 1.0e-6) };
        for face in [
            CubeFace::PosX,
            CubeFace::NegX,
            CubeFace::PosY,
            CubeFace::NegY,
        ] {
            assert_relative_eq!(face.canonical_view().1, 0.0, epsilon = 1.0e-7);
        }
    }

    #[test]
    fn projection_fits_inside_widget_and_front_face_is_centered() {
        let projection = project_canonical(CubeFace::PosX);
        // The fit step must keep every corner inside the widget (with a
        // small epsilon for f32 round-off in the scale/translate step).
        for corner in &projection.corners {
            assert!(
                corner.x >= -1.0e-3 && corner.x <= WIDGET + 1.0e-3,
                "{corner:?}"
            );
            assert!(
                corner.y >= -1.0e-3 && corner.y <= WIDGET + 1.0e-3,
                "{corner:?}"
            );
        }
        // The front face centre projects onto the widget centre: it is the
        // silhouette centre for a head-on view. 1e-3 px absorbs f32 noise;
        // anything larger would skew the labels.
        assert_relative_eq!(
            projection.face_center(CubeFace::PosX).x,
            0.5 * WIDGET,
            epsilon = 1.0e-3
        );
        assert_relative_eq!(
            projection.face_center(CubeFace::PosX).y,
            0.5 * WIDGET,
            epsilon = 1.0e-3
        );
        // And it is the nearest face, as a cross-check of the depth array.
        let nearest = FACES
            .into_iter()
            .reduce(|best, face| {
                if projection.depths[face.index()] < projection.depths[best.index()] {
                    face
                } else {
                    best
                }
            })
            .expect("FACES is never empty");
        assert_eq!(nearest, CubeFace::PosX);
    }

    #[test]
    fn face_at_picks_nearest_containing_face() {
        let projection = project_canonical(CubeFace::PosX);
        let center = Vec2::splat(0.5 * WIDGET);
        assert_eq!(face_at(&projection, center), Some(CubeFace::PosX));
        // Clicks outside the silhouette hit nothing.
        assert_eq!(face_at(&projection, Vec2::new(-1.0, -1.0)), None);
        assert_eq!(face_at(&projection, Vec2::splat(WIDGET + 5.0)), None);
    }

    #[test]
    fn anim_hits_target_exactly_at_t_1() {
        // 350° → 10° exercises the shortest-angle wrap; the other fields
        // differ too so the test covers every lerped component.
        let from = Camera {
            target: Vec3::new(1.0, 2.0, 3.0),
            distance: 4.0,
            azimuth: 350.0_f32.to_radians(),
            elevation: 30.0_f32.to_radians(),
            fov_y: 50.0_f32.to_radians(),
        };
        let to = Camera {
            target: Vec3::new(1.5, 2.0, 3.5),
            distance: 2.0,
            azimuth: 10.0_f32.to_radians(),
            elevation: -20.0_f32.to_radians(),
            fov_y: 40.0_f32.to_radians(),
        };
        let mut anim = CameraAnim::new(from, to);
        assert!(!anim.is_done(), "fresh animation is not done");
        anim.advance(ANIM_DURATION);
        assert!(anim.is_done(), "one full advance finishes the animation");

        let current = anim.current();
        // At t = 1 the target is returned exactly; the 1e-6 tolerance allows
        // only f32 round-off and matches the task acceptance criterion.
        assert_relative_eq!(current.azimuth, to.azimuth, epsilon = 1.0e-6);
        assert_relative_eq!(current.elevation, to.elevation, epsilon = 1.0e-6);
        assert_relative_eq!(current.distance, to.distance, epsilon = 1.0e-6);
        assert_relative_eq!(current.fov_y, to.fov_y, epsilon = 1.0e-6);
        assert_relative_eq!(current.target.x, to.target.x, epsilon = 1.0e-6);
        assert_relative_eq!(current.target.y, to.target.y, epsilon = 1.0e-6);
        assert_relative_eq!(current.target.z, to.target.z, epsilon = 1.0e-6);
    }

    #[test]
    fn anim_azimuth_takes_shortest_path() {
        // 350° → 10° must go +20°, so the midpoint is 0° (= 360°).
        let from = Camera {
            azimuth: 350.0_f32.to_radians(),
            ..Camera::default()
        };
        let to = Camera {
            azimuth: 10.0_f32.to_radians(),
            ..Camera::default()
        };
        let mut anim = CameraAnim::new(from, to);
        anim.t = 0.5; // ease(0.5) = 0.5, exactly the midpoint
        let current = anim.current();
        // 1e-6 covers f32 round-off of the 2π-scale intermediate sums.
        assert_relative_eq!(current.azimuth, 0.0, epsilon = 1.0e-6);

        // And the mirrored animation 10° → 350° must go −20° (through 0°).
        let mut reversed = CameraAnim::new(to, from);
        reversed.t = 0.5;
        assert_relative_eq!(reversed.current().azimuth, 0.0, epsilon = 1.0e-6);
    }

    #[test]
    fn cubic_ease_is_monotonic_and_bounded() {
        assert_relative_eq!(CameraAnim::ease(0.0), 0.0, epsilon = 1.0e-7);
        assert_relative_eq!(CameraAnim::ease(1.0), 1.0, epsilon = 1.0e-7);
        // Out-of-range inputs clamp to the endpoints.
        assert_relative_eq!(CameraAnim::ease(-2.0), 0.0, epsilon = 1.0e-7);
        assert_relative_eq!(CameraAnim::ease(2.0), 1.0, epsilon = 1.0e-7);
        // Monotone non-decreasing across samples; every value in 0..1.
        let mut previous = CameraAnim::ease(0.0);
        for step in 1..=20 {
            let value = CameraAnim::ease(step as f32 / 20.0);
            assert!(value >= previous, "ease must not decrease at step {step}");
            assert!((0.0..=1.0).contains(&value), "ease out of range: {value}");
            previous = value;
        }
    }

    /// The elevation clamp: the animation target is clamped at construction
    /// (so the finished camera stays inside the turntable range) and every
    /// interpolated elevation stays inside it too. Tolerance 1e-7 because
    /// the clamp is exact except for f32 round-off.
    #[test]
    fn anim_interpolation_respects_elevation_clamping() {
        let from = Camera {
            elevation: 0.0,
            ..Camera::default()
        };
        // 2 rad ≈ 114.6°, well above the 89.9° clamp; −2 rad below it.
        let mut anim = CameraAnim::new(
            from,
            Camera {
                elevation: 2.0,
                ..Camera::default()
            },
        );
        assert_relative_eq!(anim.to.elevation, MAX_ELEVATION, epsilon = 1.0e-7);
        for t in [0.3, 0.6, 0.9] {
            anim.t = t;
            let elevation = anim.current().elevation;
            assert!(elevation <= MAX_ELEVATION + 1.0e-7, "t = {t}: {elevation}");
            assert!(elevation >= -MAX_ELEVATION - 1.0e-7, "t = {t}: {elevation}");
            assert!(elevation < FRAC_PI_2, "t = {t}: clamped below the pole");
        }
        let down = CameraAnim::new(
            from,
            Camera {
                elevation: -2.0,
                ..Camera::default()
            },
        );
        assert_relative_eq!(down.to.elevation, -MAX_ELEVATION, epsilon = 1.0e-7);
    }

    #[test]
    fn advance_saturates_and_ignores_bad_deltas() {
        let mut anim = CameraAnim::new(Camera::default(), Camera::default());
        anim.advance(-0.1);
        assert_relative_eq!(anim.t, 0.0, epsilon = 1.0e-7); // negative dt ignored
        anim.advance(f32::NAN);
        assert_relative_eq!(anim.t, 0.0, epsilon = 1.0e-7); // NaN dt ignored
        anim.advance(ANIM_DURATION * 10.0);
        assert_relative_eq!(anim.t, 1.0, epsilon = 1.0e-7); // t saturates at 1
        assert!(anim.is_done());
    }

    #[test]
    fn polygon_area_matches_known_shapes() {
        let square = [
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        // Axis-aligned geometry: exact up to f32 round-off.
        assert_relative_eq!(polygon_area(&square), 4.0, epsilon = 1.0e-6);
        // Reversed winding must give the same area.
        assert_relative_eq!(
            polygon_area(&square.iter().rev().copied().collect::<Vec<_>>()),
            4.0,
            epsilon = 1.0e-6
        );
        let triangle = [
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(0.0, 1.0),
        ];
        assert_relative_eq!(polygon_area(&triangle), 0.5, epsilon = 1.0e-6);
        assert_eq!(polygon_area(&[]), 0.0);
    }

    #[test]
    fn point_in_polygon_classifies_correctly() {
        let square = [
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        assert!(point_in_polygon(Vec2::new(1.0, 1.0), &square));
        assert!(point_in_polygon(Vec2::new(0.5, 1.9), &square));
        assert!(!point_in_polygon(Vec2::new(2.5, 1.0), &square));
        assert!(!point_in_polygon(Vec2::new(1.0, -0.1), &square));
        assert!(!point_in_polygon(Vec2::new(1.0, 2.1), &square));
        // Degenerate polygons contain nothing.
        assert!(!point_in_polygon(Vec2::ONE, &[]));
        assert!(!point_in_polygon(Vec2::ONE, &[Vec2::ZERO, Vec2::ONE]));
    }

    #[test]
    fn wrap_angle_normalizes_into_half_open_range() {
        assert_relative_eq!(
            wrap_angle(350.0_f32.to_radians() - 10.0_f32.to_radians()),
            -20.0_f32.to_radians(),
            epsilon = 1.0e-6
        );
        assert_relative_eq!(
            wrap_angle(10.0_f32.to_radians() - 350.0_f32.to_radians()),
            20.0_f32.to_radians(),
            epsilon = 1.0e-6
        );
        assert_relative_eq!(wrap_angle(0.0), 0.0, epsilon = 1.0e-7);
        assert_relative_eq!(wrap_angle(TAU), 0.0, epsilon = 1.0e-6);
        assert!(wrap_angle(PI).abs() <= PI + 1.0e-6);
    }

    /// Labels and colours are wired consistently: the two pole faces carry
    /// the Z colour and the axis faces their own.
    #[test]
    fn labels_and_colors_match_the_documented_convention() {
        assert_eq!(CubeFace::PosZ.label(), "TOP");
        assert_eq!(CubeFace::NegZ.label(), "BOTTOM");
        assert_eq!(CubeFace::PosZ.label_color(), AXIS_COLOR_Z);
        assert_eq!(CubeFace::PosX.label_color(), AXIS_COLOR_X);
        assert_eq!(CubeFace::NegY.label_color(), AXIS_COLOR_Y);
        assert_eq!(FACES.len(), FACE_CORNER_INDICES.len());
    }
}
