//! Turntable camera math.
//!
//! Shared camera conventions for `fema-gui` and `fema-report`: world space is
//! right-handed with **+Z up**; azimuth is measured from +X towards +Y and
//! elevation from the XY plane towards +Z. View space is right-handed, NDC +Y
//! points up, and the wgpu clip-space depth range is 0..1. Screen coordinates
//! are pixels from the viewport's top-left corner, so screen +Y points down.

use fema_core::math::Aabb;
use glam::{Mat4, Vec2, Vec3, camera};

const MIN_DISTANCE: f32 = 1.0e-4;
const ORBIT_RADIANS_PER_PIXEL: f32 = 0.01;

/// Largest allowed elevation, just under the +Z pole so the turntable up
/// vector stays defined (±89.9°). Shared with the view cube (task M4-06),
/// whose canonical top/bottom views must respect the same clamp.
pub const MAX_ELEVATION: f32 = 89.9_f32.to_radians();
const FIT_MARGIN: f32 = 1.1;
/// View directions whose horizontal component falls below this are treated as
/// looking straight up or down, where `forward × Z` is degenerate.
const POLE_AXIS_EPSILON: f32 = 1.0e-12;

/// Returns whether `viewport` has positive, finite extents in both axes.
fn is_usable_viewport(viewport: Vec2) -> bool {
    viewport.is_finite() && viewport.x > 0.0 && viewport.y > 0.0
}

/// A right-handed turntable camera with +Z as its up axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    /// Point at the center of the view, in model units.
    pub target: Vec3,
    /// Distance from the target to the eye, in model units.
    pub distance: f32,
    /// Azimuth from +X towards +Y [radians].
    pub azimuth: f32,
    /// Elevation above the XY plane [radians], clamped to ±89.9° by [`Camera::orbit`].
    pub elevation: f32,
    /// Vertical field of view [radians].
    pub fov_y: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            distance: 3.0,
            azimuth: 0.0,
            elevation: 0.0,
            fov_y: 45.0_f32.to_radians(),
        }
    }
}

impl Camera {
    /// Returns the eye position in world space.
    pub fn eye(&self) -> Vec3 {
        let (sin_elevation, cos_elevation) = self.elevation.sin_cos();
        let (sin_azimuth, cos_azimuth) = self.azimuth.sin_cos();
        self.target
            + self.distance
                * Vec3::new(
                    cos_elevation * cos_azimuth,
                    cos_elevation * sin_azimuth,
                    sin_elevation,
                )
    }

    /// Returns the right-handed world-to-view matrix.
    pub fn view_matrix(&self) -> Mat4 {
        camera::rh::view::look_at_mat4(self.eye(), self.target, Vec3::Z)
    }

    /// Returns a perspective matrix with wgpu's 0..1 clip-space depth range.
    ///
    /// The near and far planes scale with the camera distance, which is set
    /// from the model size by [`Camera::fit`]. `aspect` is viewport width / height.
    pub fn projection(&self, aspect: f32) -> Mat4 {
        let (near, far) = self.clip_distances();
        camera::rh::proj::directx::perspective(self.fov_y, aspect, near, far)
    }

    /// Orbits the camera in response to a screen-space drag in pixels.
    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.azimuth += dx * ORBIT_RADIANS_PER_PIXEL;
        self.elevation =
            (self.elevation + dy * ORBIT_RADIANS_PER_PIXEL).clamp(-MAX_ELEVATION, MAX_ELEVATION);
    }

    /// Pans the target in the view plane in response to a drag in pixels.
    ///
    /// `viewport` is the viewport size in pixels. One pixel of vertical drag
    /// moves the target by the world-space height of one pixel at the target.
    ///
    /// A non-finite or non-positive viewport is ignored: the target is left
    /// unchanged. When the view direction is (nearly) parallel to the +Z up
    /// axis, [`Camera::pan`] falls back to the horizontal direction implied
    /// by the azimuth so panning stays defined at the poles.
    pub fn pan(&mut self, dx: f32, dy: f32, viewport: Vec2) {
        if !is_usable_viewport(viewport) {
            return;
        }
        let (right, up, _) = self.view_basis();
        let world_per_pixel = 2.0 * self.distance * (0.5 * self.fov_y).tan() / viewport.y;
        self.target += (-dx * right + dy * up) * world_per_pixel;
    }

    /// Zooms exponentially by `factor`, keeping the distance positive.
    ///
    /// For example, `zoom(0.5_f32.ln())` halves the distance and
    /// `zoom(2.0_f32.ln())` doubles it.
    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance * factor.exp()).max(MIN_DISTANCE);
    }

    /// Centers the camera on `bounds` and fits its bounding sphere with a 10% margin.
    ///
    /// This assumes a square viewport (aspect ratio 1). For non-square
    /// viewports use [`Camera::fit_with_aspect`], which also fits the
    /// horizontal field of view.
    pub fn fit(&mut self, bounds: &Aabb) {
        self.fit_with_aspect(bounds, 1.0);
    }

    /// Centers the camera on `bounds` and fits its bounding sphere with a 10%
    /// margin, accounting for the viewport aspect ratio.
    ///
    /// `aspect` is viewport width / height. For portrait viewports
    /// (`aspect < 1.0`) the horizontal field of view is narrower than the
    /// vertical one, so the distance is chosen to fit the horizontal extent
    /// too; otherwise the model would be clipped left and right. A
    /// non-finite or non-positive `aspect` is treated as 1.0.
    pub fn fit_with_aspect(&mut self, bounds: &Aabb, aspect: f32) {
        // An empty Aabb has infinite, inverted bounds and no meaningful center.
        if !bounds
            .min
            .iter()
            .chain(bounds.max.iter())
            .all(|v| v.is_finite())
            || (0..3).any(|i| bounds.min[i] > bounds.max[i])
        {
            return;
        }

        let aspect = if aspect.is_finite() && aspect > 0.0 {
            aspect
        } else {
            1.0
        };
        let center = bounds.center();
        self.target = Vec3::new(center[0] as f32, center[1] as f32, center[2] as f32);
        let radius = 0.5 * bounds.diagonal() as f32;
        let half_fov_y = (0.5 * self.fov_y).tan();
        let half_fov = half_fov_y.min(aspect * half_fov_y);
        self.distance = (FIT_MARGIN * radius / half_fov).max(MIN_DISTANCE);
    }

    /// Returns the world-space `(origin, direction)` ray through a screen point.
    ///
    /// The origin is the eye, the direction is normalized, and `screen` and
    /// `viewport` are measured in pixels from the viewport's top-left corner.
    /// The only exception is a degenerate camera whose eye coincides with its
    /// target, where the direction may be zero.
    ///
    /// A non-finite screen point or a non-finite or non-positive viewport
    /// yields the center ray: the eye and the view direction. When the view
    /// direction is (nearly) parallel to the +Z up axis, the view basis falls
    /// back to the horizontal direction implied by the azimuth so the ray
    /// stays defined at the poles.
    pub fn ray_through(&self, screen: Vec2, viewport: Vec2) -> (Vec3, Vec3) {
        if !screen.is_finite() || !is_usable_viewport(viewport) {
            let (_, _, forward) = self.view_basis();
            return (self.eye(), forward);
        }
        let ndc = Vec2::new(
            2.0 * screen.x / viewport.x - 1.0,
            1.0 - 2.0 * screen.y / viewport.y,
        );
        let origin = self.eye();
        let (right, up, forward) = self.view_basis();
        let half_height = (0.5 * self.fov_y).tan();
        let direction = (forward
            + right * (ndc.x * viewport.x / viewport.y * half_height)
            + up * (ndc.y * half_height))
            .normalize_or_zero();
        (origin, direction)
    }

    /// Returns the view-space `(right, up, forward)` basis vectors.
    ///
    /// All three are unit length and mutually orthogonal, except that
    /// `forward` is zero when the eye coincides with the target. Because
    /// `forward × Z` vanishes when looking straight up or down, the basis
    /// falls back to the horizontal direction implied by the azimuth there,
    /// keeping pan and unprojection finite at the poles.
    fn view_basis(&self) -> (Vec3, Vec3, Vec3) {
        let forward = (self.target - self.eye()).normalize_or_zero();
        let axis = forward.cross(Vec3::Z);
        let right = if axis.length_squared() > POLE_AXIS_EPSILON {
            axis.normalize()
        } else {
            let (sin_azimuth, cos_azimuth) = self.azimuth.sin_cos();
            Vec3::new(sin_azimuth, -cos_azimuth, 0.0)
        };
        let up = right.cross(forward);
        (right, up, forward)
    }

    fn clip_distances(&self) -> (f32, f32) {
        let scale = self.distance.abs().max(MIN_DISTANCE);
        let near = scale * 0.001;
        let far = scale * 1_000.0;
        (near, far)
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use glam::Vec4;
    use std::f32::consts::FRAC_PI_2;

    use super::*;

    #[test]
    fn fit_unit_box_uses_bounding_sphere_and_margin() {
        let mut camera = Camera::default();
        let bounds = Aabb {
            min: [-0.5; 3],
            max: [0.5; 3],
        };

        camera.fit(&bounds);

        let expected = FIT_MARGIN * 0.5 * 3.0_f32.sqrt() / (0.5 * camera.fov_y).tan();
        // Both values use the same f32 operations; 1e-6 allows a few ulps.
        assert_relative_eq!(camera.distance, expected, max_relative = 1.0e-6);
        assert_relative_eq!(camera.target.length(), 0.0, epsilon = f32::EPSILON);
    }

    #[test]
    fn center_ray_passes_through_target() {
        let camera = Camera {
            azimuth: 0.7,
            elevation: 0.4,
            ..Camera::default()
        };
        let viewport = Vec2::new(800.0, 600.0);

        let (origin, direction) = camera.ray_through(0.5 * viewport, viewport);
        let hit = origin + camera.distance * direction;

        // Unprojection and normalization are f32 operations; 1e-5 model units
        // is comfortably above their round-off at this unit-scale scene.
        assert_relative_eq!(hit.x, 0.0, epsilon = 1.0e-5);
        assert_relative_eq!(hit.y, 0.0, epsilon = 1.0e-5);
        assert_relative_eq!(hit.z, 0.0, epsilon = 1.0e-5);
    }

    #[test]
    fn pan_then_back_round_trips_target_after_orbit() {
        let mut camera = Camera::default();
        camera.orbit(31.0, 17.0);
        let original = camera.target;
        let viewport = Vec2::new(1024.0, 768.0);
        camera.pan(37.0, -21.0, viewport);
        assert!(camera.target.distance(original) > 1.0e-3);

        camera.pan(-37.0, 21.0, viewport);

        // The two drags use identical f32 calculations in opposite directions;
        // 1e-5 allows accumulated round-off as required by the task.
        assert_relative_eq!(camera.target.x, original.x, epsilon = 1.0e-5);
        assert_relative_eq!(camera.target.y, original.y, epsilon = 1.0e-5);
        assert_relative_eq!(camera.target.z, original.z, epsilon = 1.0e-5);
    }

    #[test]
    fn exponential_zoom_can_halve_distance() {
        let mut camera = Camera {
            distance: 4.0,
            ..Camera::default()
        };
        camera.zoom(0.5_f32.ln());

        // exp(ln(0.5)) is accurate to f32 round-off, so a relative 1e-6 suffices.
        assert_relative_eq!(camera.distance, 2.0, max_relative = 1.0e-6);
    }

    #[test]
    fn view_and_projection_matrices_are_invertible() {
        let camera = Camera {
            azimuth: -0.3,
            elevation: 0.8,
            ..Camera::default()
        };
        let view = camera.view_matrix();
        let projection = camera.projection(16.0 / 9.0);

        // These well-conditioned matrices have determinants far from zero;
        // 1e-6 distinguishes them from singularity without demanding exactness.
        assert!(view.determinant().abs() > 1.0e-6);
        assert!(projection.determinant().abs() > 1.0e-6);
    }

    #[test]
    fn projection_uses_positive_near_plane_and_zero_to_one_depth() {
        let camera = Camera::default();
        let (near, far) = camera.clip_distances();
        assert!(near > 0.0);
        assert!(far > near);

        let view_projection = camera.projection(1.0) * camera.view_matrix();
        let forward = (camera.target - camera.eye()).normalize();
        let project_depth = |distance: f32| {
            let clip: Vec4 = view_projection * (camera.eye() + distance * forward).extend(1.0);
            clip.z / clip.w
        };

        // At the exact clip planes the expected values are 0 and 1; f32 matrix
        // arithmetic requires only a small absolute tolerance.
        assert_relative_eq!(project_depth(near), 0.0, epsilon = 1.0e-6);
        assert_relative_eq!(project_depth(far), 1.0, epsilon = 1.0e-6);
    }

    #[test]
    fn orbit_does_not_flip_over_poles() {
        let mut camera = Camera::default();
        camera.orbit(0.0, 100_000.0);
        assert_relative_eq!(camera.elevation, MAX_ELEVATION, epsilon = f32::EPSILON);
        camera.orbit(0.0, -200_000.0);
        assert_relative_eq!(camera.elevation, -MAX_ELEVATION, epsilon = f32::EPSILON);
    }

    /// Projects a world point with this camera and returns its NDC position.
    fn ndc_of(camera: &Camera, aspect: f32, point: Vec3) -> Vec2 {
        let view_projection = camera.projection(aspect) * camera.view_matrix();
        let clip = view_projection * point.extend(1.0);
        Vec2::new(clip.x / clip.w, clip.y / clip.w)
    }

    #[test]
    fn fit_with_aspect_keeps_unit_cube_inside_portrait_viewport() {
        let mut camera = Camera::default();
        let bounds = Aabb {
            min: [-0.5; 3],
            max: [0.5; 3],
        };
        let aspect = 600.0 / 900.0;

        camera.fit_with_aspect(&bounds, aspect);

        for &x in &[-0.5_f32, 0.5] {
            for &y in &[-0.5_f32, 0.5] {
                for &z in &[-0.5_f32, 0.5] {
                    let ndc = ndc_of(&camera, aspect, Vec3::new(x, y, z));
                    assert!(
                        ndc.x.abs() <= 1.0,
                        "corner ({x}, {y}, {z}) clips horizontally: ndc.x = {}",
                        ndc.x
                    );
                    assert!(
                        ndc.y.abs() <= 1.0,
                        "corner ({x}, {y}, {z}) clips vertically: ndc.y = {}",
                        ndc.y
                    );
                }
            }
        }
    }

    #[test]
    fn fit_with_aspect_keeps_unit_cube_inside_landscape_viewport() {
        let mut camera = Camera::default();
        let bounds = Aabb {
            min: [-0.5; 3],
            max: [0.5; 3],
        };
        let aspect = 900.0 / 600.0;

        camera.fit_with_aspect(&bounds, aspect);

        for &x in &[-0.5_f32, 0.5] {
            for &y in &[-0.5_f32, 0.5] {
                for &z in &[-0.5_f32, 0.5] {
                    let ndc = ndc_of(&camera, aspect, Vec3::new(x, y, z));
                    assert!(ndc.x.abs() <= 1.0, "ndc.x = {}", ndc.x);
                    assert!(ndc.y.abs() <= 1.0, "ndc.y = {}", ndc.y);
                }
            }
        }

        // For landscape viewports the vertical FOV is the binding constraint,
        // so the distance matches the aspect-unaware fit.
        let mut unaware = Camera::default();
        unaware.fit(&bounds);
        assert_relative_eq!(camera.distance, unaware.distance, max_relative = 1.0e-6);
    }

    #[test]
    fn fit_with_aspect_fits_tighter_in_portrait_than_square() {
        let mut portrait = Camera::default();
        let mut square = Camera::default();
        let bounds = Aabb {
            min: [-0.5; 3],
            max: [0.5; 3],
        };

        portrait.fit_with_aspect(&bounds, 600.0 / 900.0);
        square.fit(&bounds);

        assert!(
            portrait.distance > square.distance,
            "portrait fit must move the camera back to respect the narrower \
             horizontal FOV: {} vs {}",
            portrait.distance,
            square.distance
        );
    }

    #[test]
    fn fit_with_aspect_treats_invalid_aspect_as_square() {
        let mut camera = Camera::default();
        let bounds = Aabb {
            min: [-0.5; 3],
            max: [0.5; 3],
        };

        camera.fit_with_aspect(&bounds, f32::NAN);
        let expected = FIT_MARGIN * 0.5 * 3.0_f32.sqrt() / (0.5 * camera.fov_y).tan();
        assert_relative_eq!(camera.distance, expected, max_relative = 1.0e-6);
    }

    #[test]
    fn pan_ignores_degenerate_viewport() {
        let mut camera = Camera::default();
        let original = camera.target;

        for viewport in [
            Vec2::ZERO,
            Vec2::new(0.0, 600.0),
            Vec2::new(800.0, -1.0),
            Vec2::new(f32::NAN, 600.0),
            Vec2::new(800.0, f32::INFINITY),
        ] {
            camera.pan(30.0, -40.0, viewport);
            assert_eq!(
                camera.target, original,
                "viewport {viewport:?} moved the target"
            );
            assert!(camera.target.is_finite());
        }
    }

    #[test]
    fn pan_stays_finite_at_poles() {
        for elevation in [FRAC_PI_2, -FRAC_PI_2] {
            let mut camera = Camera {
                elevation,
                ..Camera::default()
            };

            camera.pan(30.0, -20.0, Vec2::new(800.0, 600.0));

            assert!(
                camera.target.is_finite(),
                "elevation {elevation} poisoned the target"
            );
            assert!(
                camera.target.length() > 0.0,
                "elevation {elevation} turned pan into a no-op"
            );
        }
    }

    #[test]
    fn ray_through_stays_finite_at_poles() {
        let viewport = Vec2::new(800.0, 600.0);
        for elevation in [FRAC_PI_2, -FRAC_PI_2] {
            let camera = Camera {
                elevation,
                ..Camera::default()
            };
            for screen in [
                0.5 * viewport,
                Vec2::new(0.0, 0.0),
                Vec2::new(viewport.x, viewport.y),
            ] {
                let (origin, direction) = camera.ray_through(screen, viewport);
                assert!(
                    origin.is_finite(),
                    "elevation {elevation}: origin is not finite"
                );
                assert!(
                    direction.is_finite(),
                    "elevation {elevation}, screen {screen:?}: direction is not finite"
                );
                assert_relative_eq!(direction.length(), 1.0, epsilon = 1.0e-5);
            }
        }
    }

    #[test]
    fn ray_through_falls_back_to_center_ray_on_degenerate_viewport() {
        let camera = Camera {
            azimuth: 0.7,
            elevation: 0.4,
            ..Camera::default()
        };
        let forward = (camera.target - camera.eye()).normalize();

        for viewport in [
            Vec2::ZERO,
            Vec2::new(-800.0, 600.0),
            Vec2::new(f32::NAN, 600.0),
        ] {
            let (origin, direction) = camera.ray_through(Vec2::new(123.0, 45.0), viewport);
            assert_eq!(origin, camera.eye());
            assert_relative_eq!(direction.x, forward.x, epsilon = 1.0e-6);
            assert_relative_eq!(direction.y, forward.y, epsilon = 1.0e-6);
            assert_relative_eq!(direction.z, forward.z, epsilon = 1.0e-6);
        }
    }

    #[test]
    fn pan_and_ray_through_stay_finite_when_eye_coincides_with_target() {
        let mut camera = Camera {
            distance: 0.0,
            ..Camera::default()
        };

        camera.pan(30.0, -20.0, Vec2::new(800.0, 600.0));
        assert_eq!(camera.target, Vec3::ZERO);

        let (origin, direction) =
            camera.ray_through(Vec2::new(100.0, 200.0), Vec2::new(800.0, 600.0));
        assert_eq!(origin, camera.eye());
        assert!(direction.is_finite(), "direction is not finite");
        assert_relative_eq!(direction.length(), 1.0, epsilon = 1.0e-5);
    }
}
