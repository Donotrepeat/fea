//! Small vector-math helpers and axis-aligned bounding boxes.

use serde::{Deserialize, Serialize};

use crate::ids::Vec3;

/// Returns the component-wise sum of `a` and `b`.
#[inline]
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// Returns the component-wise difference `a - b`.
#[inline]
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Returns `a` multiplied by the scalar `s`.
#[inline]
pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// Returns the dot product of `a` and `b`.
#[inline]
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Returns the right-handed cross product of `a` and `b`.
#[inline]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Returns the Euclidean norm of `a`.
#[inline]
pub fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// Returns a unit vector in the direction of `a`, or `None` if its norm is less than `1e-300`.
#[inline]
pub fn normalize(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n >= 1e-300).then(|| scale(a, 1.0 / n))
}

/// An axis-aligned bounding box.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb {
    /// Minimum corner.
    pub min: Vec3,
    /// Maximum corner.
    pub max: Vec3,
}

impl Aabb {
    /// Returns an empty box with an inverted, infinite extent.
    #[inline]
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    /// Returns the smallest box containing all points in `pts`.
    #[inline]
    pub fn from_points<'a>(pts: impl IntoIterator<Item = &'a Vec3>) -> Self {
        let mut bbox = Self::empty();
        for &point in pts {
            bbox.extend(point);
        }
        bbox
    }

    /// Expands the box to contain `p`.
    #[inline]
    pub fn extend(&mut self, p: Vec3) {
        for (i, &coordinate) in p.iter().enumerate() {
            self.min[i] = self.min[i].min(coordinate);
            self.max[i] = self.max[i].max(coordinate);
        }
    }

    /// Returns the side lengths of the box.
    #[inline]
    pub fn size(&self) -> Vec3 {
        sub(self.max, self.min)
    }

    /// Returns the midpoint of the box.
    #[inline]
    pub fn center(&self) -> Vec3 {
        scale(add(self.min, self.max), 0.5)
    }

    /// Returns the length of the box's diagonal, or zero for an empty box.
    #[inline]
    pub fn diagonal(&self) -> f64 {
        if (0..3).any(|i| self.min[i] > self.max[i]) {
            0.0
        } else {
            norm(self.size())
        }
    }

    /// Returns whether `p` lies in the box, expanded by `tol` on every side.
    #[inline]
    pub fn contains(&self, p: Vec3, tol: f64) -> bool {
        (0..3).all(|i| p[i] >= self.min[i] - tol && p[i] <= self.max[i] + tol)
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    #[test]
    fn vector_operations() {
        assert_eq!(add([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]), [5.0, 7.0, 9.0]);
        assert_eq!(sub([4.0, 5.0, 6.0], [1.0, 2.0, 3.0]), [3.0; 3]);
        assert_eq!(scale([1.0, -2.0, 3.0], 2.0), [2.0, -4.0, 6.0]);
        assert_eq!(cross([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);

        // These values are exact in binary floating-point, so no tolerance is needed.
        assert_eq!(dot([1.0, 2.0, 3.0], [4.0, -5.0, 6.0]), 12.0);
        assert_eq!(norm([3.0, 4.0, 0.0]), 5.0);
    }

    #[test]
    fn normalization_rejects_zero_and_near_zero_vectors() {
        assert_eq!(normalize([0.0; 3]), None);
        assert_eq!(normalize([1e-301, 0.0, 0.0]), None);

        let unit = normalize([3.0, 4.0, 0.0]).expect("nonzero vector must normalize");
        // The operations are short and well-scaled; a few ulps are sufficient.
        assert_relative_eq!(unit[0], 0.6, epsilon = 4.0 * f64::EPSILON);
        assert_relative_eq!(unit[1], 0.8, epsilon = 4.0 * f64::EPSILON);
        assert_relative_eq!(unit[2], 0.0, epsilon = f64::EPSILON);
    }

    #[test]
    fn bounding_box_of_unit_cube() {
        let points = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
            [1.0, 1.0, 1.0],
        ];
        let bbox = Aabb::from_points(&points);

        assert_eq!(bbox.min, [0.0; 3]);
        assert_eq!(bbox.max, [1.0; 3]);
        assert_eq!(bbox.size(), [1.0; 3]);
        assert_eq!(bbox.center(), [0.5; 3]);
        // Allow 1e-15 absolute error for the square root as required by the contract.
        assert_relative_eq!(bbox.diagonal(), 3.0_f64.sqrt(), epsilon = 1e-15);
    }

    #[test]
    fn empty_box_has_zero_diagonal() {
        let bbox = Aabb::empty();
        assert_eq!(bbox.min, [f64::INFINITY; 3]);
        assert_eq!(bbox.max, [f64::NEG_INFINITY; 3]);
        assert_eq!(bbox.diagonal(), 0.0);
        assert_eq!(Aabb::from_points(&[]).diagonal(), 0.0);
    }

    #[test]
    fn containment_honors_tolerance() {
        let bbox = Aabb::from_points(&[[0.0; 3], [1.0; 3]]);
        assert!(bbox.contains([0.0, 0.5, 1.0], 0.0));
        assert!(bbox.contains([-1e-8, 0.5, 1.0 + 1e-8], 1e-8));
        assert!(!bbox.contains([-1e-8, 0.5, 1.0 + 1e-8], 0.5e-8));
        assert!(!bbox.contains([0.05, 0.5, 0.5], -0.1));
    }
}
