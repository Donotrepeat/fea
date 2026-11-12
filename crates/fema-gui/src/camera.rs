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
const MAX_ELEVATION: f32 = 89.9_f32.to_radians();
const FIT_MARGIN: f32 = 1.1;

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
    pub fn pan(&mut self, dx: f32, dy: f32, viewport: Vec2) {
        let forward = (self.target - self.eye()).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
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
    pub fn fit(&mut self, bounds: &Aabb) {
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

        let center = bounds.center();
        self.target = Vec3::new(center[0] as f32, center[1] as f32, center[2] as f32);
        let radius = 0.5 * bounds.diagonal() as f32;
        self.distance = (FIT_MARGIN * radius / (0.5 * self.fov_y).tan()).max(MIN_DISTANCE);
    }

    /// Returns the world-space `(origin, direction)` ray through a screen point.
    ///
    /// The origin is the eye, the direction is normalized, and `screen` and
    /// `viewport` are measured in pixels from the viewport's top-left corner.
    pub fn ray_through(&self, screen: Vec2, viewport: Vec2) -> (Vec3, Vec3) {
        let ndc = Vec2::new(
            2.0 * screen.x / viewport.x - 1.0,
            1.0 - 2.0 * screen.y / viewport.y,
        );
        let origin = self.eye();
        let forward = (self.target - origin).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let half_height = (0.5 * self.fov_y).tan();
        let direction = (forward
            + right * (ndc.x * viewport.x / viewport.y * half_height)
            + up * (ndc.y * half_height))
            .normalize();
        (origin, direction)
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
}
