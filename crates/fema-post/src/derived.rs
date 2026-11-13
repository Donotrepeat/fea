//! Derived stress, strain, and field-extremum quantities.

use fema_core::ids::Vec3;

use crate::summary::Extremum;

/// Symmetric tensor components in Voigt order `[xx, yy, zz, xy, yz, xz]`.
pub type Voigt6 = [f64; 6];

/// Computes the von Mises equivalent stress from tensor shear components [Pa].
///
/// Non-finite input propagates: a tensor containing `NaN` yields `NaN` and an
/// infinite component yields `inf`, so invalid (for example diverged) results
/// are never reported as a finite, falsely stress-free value.
pub fn von_mises(s: &Voigt6) -> f64 {
    let normal = 0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2));
    let shear = 3.0 * (s[3].powi(2) + s[4].powi(2) + s[5].powi(2));
    // The sum of squares is non-negative for finite input, so the square root
    // is well defined. Clamping to zero would hide `NaN` (`f64::NAN.max(0.0)`
    // is `0.0`), so no clamp is applied.
    (normal + shear).sqrt()
}

/// Computes principal stresses in descending order from tensor shear components [Pa].
pub fn principal(s: &Voigt6) -> [f64; 3] {
    let p1 = s[3].powi(2) + s[4].powi(2) + s[5].powi(2);
    if p1 == 0.0 {
        let mut diagonal = [s[0], s[1], s[2]];
        diagonal.sort_by(|a, b| b.total_cmp(a));
        return diagonal;
    }

    let q = (s[0] + s[1] + s[2]) / 3.0;
    let p2 = (s[0] - q).powi(2) + (s[1] - q).powi(2) + (s[2] - q).powi(2) + 2.0 * p1;
    let p = (p2 / 6.0).sqrt();

    let b00 = (s[0] - q) / p;
    let b11 = (s[1] - q) / p;
    let b22 = (s[2] - q) / p;
    let b01 = s[3] / p;
    let b12 = s[4] / p;
    let b02 = s[5] / p;
    let det_b = b00 * (b11 * b22 - b12 * b12) - b01 * (b01 * b22 - b12 * b02)
        + b02 * (b01 * b12 - b11 * b02);
    let r = (det_b / 2.0).clamp(-1.0, 1.0);
    let phi = r.acos() / 3.0;

    let eig1 = q + 2.0 * p * phi.cos();
    let eig3 = q + 2.0 * p * (phi + 2.0 * std::f64::consts::PI / 3.0).cos();
    let eig2 = 3.0 * q - eig1 - eig3;
    [eig1, eig2, eig3]
}

/// Converts engineering shear strain to tensor shear strain by halving indices 3–5.
pub fn engineering_to_tensor_strain(e: &Voigt6) -> Voigt6 {
    [e[0], e[1], e[2], e[3] / 2.0, e[4] / 2.0, e[5] / 2.0]
}

/// Computes equivalent strain `sqrt(2/3 * e_dev : e_dev)` from engineering Voigt strain.
///
/// Non-finite input propagates: a strain tensor containing `NaN` yields `NaN`
/// instead of a finite (and falsely strain-free) value.
pub fn equivalent_strain(e_eng: &Voigt6) -> f64 {
    let e = engineering_to_tensor_strain(e_eng);
    let mean = (e[0] + e[1] + e[2]) / 3.0;
    let deviator_norm_squared = (e[0] - mean).powi(2)
        + (e[1] - mean).powi(2)
        + (e[2] - mean).powi(2)
        + 2.0 * (e[3].powi(2) + e[4].powi(2) + e[5].powi(2));
    // The sum of squares is non-negative for finite input, so the square root
    // is well defined. Clamping to zero would hide `NaN` (`f64::NAN.max(0.0)`
    // is `0.0`), so no clamp is applied.
    (2.0 / 3.0 * deviator_norm_squared).sqrt()
}

/// Largest safety factor reported by [`safety_factor`].
///
/// Ratios above this cap are reported as this value, which keeps results
/// finite (and serialisable) while still meaning "infinitely safe".
pub const MAX_SAFETY_FACTOR: f64 = 1e6;

/// Computes yield strength divided by von Mises stress, capped at
/// [`MAX_SAFETY_FACTOR`].
///
/// The result is invalid (`NaN`) whenever the inputs are invalid, so that
/// invalid data can never be mistaken for a safe structure:
///
/// * a `NaN` or infinite yield strength or von Mises stress yields `NaN`,
/// * a negative yield strength or a negative von Mises stress yields `NaN`
///   (both are physically meaningless),
/// * a zero von Mises stress with a positive yield strength yields the cap
///   [`MAX_SAFETY_FACTOR`] ("infinitely safe"),
/// * a zero von Mises stress with a zero yield strength yields `NaN`, since
///   `0 / 0` is undefined.
///
/// A zero yield strength with a non-zero stress yields `0.0` (no capacity).
pub fn safety_factor(yield_strength: f64, von_mises: f64) -> f64 {
    if !yield_strength.is_finite() || !von_mises.is_finite() {
        return f64::NAN;
    }
    if yield_strength < 0.0 || von_mises < 0.0 {
        return f64::NAN;
    }
    if von_mises == 0.0 {
        return if yield_strength > 0.0 {
            MAX_SAFETY_FACTOR
        } else {
            f64::NAN
        };
    }
    (yield_strength / von_mises).min(MAX_SAFETY_FACTOR)
}

/// Finds the maximum value, its location, and its zero-based entity index.
///
/// An empty slice produces a zero-valued extremum. Missing locations are represented
/// by the origin; excess locations are ignored.
pub fn extremum_max(values: &[f64], locations: &[Vec3]) -> Extremum {
    extremum(values, locations, |a, b| a > b)
}

/// Finds the minimum value, its location, and its zero-based entity index.
///
/// An empty slice produces a zero-valued extremum. Missing locations are represented
/// by the origin; excess locations are ignored.
pub fn extremum_min(values: &[f64], locations: &[Vec3]) -> Extremum {
    extremum(values, locations, |a, b| a < b)
}

fn extremum(values: &[f64], locations: &[Vec3], is_better: impl Fn(f64, f64) -> bool) -> Extremum {
    let Some((&first, rest)) = values.split_first() else {
        return Extremum {
            value: 0.0,
            location: [0.0; 3],
            entity: 0,
        };
    };

    let mut index = 0;
    let mut value = first;
    for (offset, &candidate) in rest.iter().enumerate() {
        if is_better(candidate, value) {
            index = offset + 1;
            value = candidate;
        }
    }

    Extremum {
        value,
        location: locations.get(index).copied().unwrap_or([0.0; 3]),
        entity: index as u32,
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use nalgebra::{Matrix3, SymmetricEigen};

    use super::*;

    #[test]
    fn uniaxial_stress() {
        let stress = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        // Exact analytical cases; 1e-12 accommodates only floating-point round-off.
        assert_relative_eq!(von_mises(&stress), 100.0, epsilon = 1e-12);
        assert_relative_eq!(
            principal(&stress).as_slice(),
            [100.0, 0.0, 0.0].as_slice(),
            epsilon = 1e-12
        );
    }

    #[test]
    fn pure_shear_stress() {
        let stress = [0.0, 0.0, 0.0, 50.0, 0.0, 0.0];
        // Exact analytical cases; 1e-12 accommodates only floating-point round-off.
        assert_relative_eq!(von_mises(&stress), 50.0 * 3.0_f64.sqrt(), epsilon = 1e-12);
        assert_relative_eq!(
            principal(&stress).as_slice(),
            [50.0, 0.0, -50.0].as_slice(),
            epsilon = 1e-12
        );
    }

    #[test]
    fn hydrostatic_stress() {
        let stress = [-7.0, -7.0, -7.0, 0.0, 0.0, 0.0];
        // These values are exact for the diagonal and hydrostatic formulas.
        assert_relative_eq!(von_mises(&stress), 0.0, epsilon = 1e-12);
        assert_relative_eq!(
            principal(&stress).as_slice(),
            [-7.0; 3].as_slice(),
            epsilon = 1e-12
        );
    }

    #[test]
    fn principal_matches_nalgebra_for_random_tensors() {
        let mut state = 0x4d59_5df4_d0f3_3173_u64;
        let mut random = move || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            (state >> 11) as f64 / (1_u64 << 53) as f64 * 200.0 - 100.0
        };

        for _ in 0..100 {
            let stress = [random(), random(), random(), random(), random(), random()];
            let matrix = Matrix3::new(
                stress[0], stress[3], stress[5], stress[3], stress[1], stress[4], stress[5],
                stress[4], stress[2],
            );
            let eigenvalues = SymmetricEigen::new(matrix).eigenvalues;
            let mut expected = [eigenvalues[0], eigenvalues[1], eigenvalues[2]];
            expected.sort_by(|a, b| b.total_cmp(a));
            let actual = principal(&stress);

            // The contract requires 1e-9 relative agreement; the small absolute
            // tolerance also covers eigenvalues that happen to be close to zero.
            for i in 0..3 {
                assert_relative_eq!(actual[i], expected[i], max_relative = 1e-9, epsilon = 1e-9);
            }
        }
    }

    #[test]
    fn engineering_shear_is_halved() {
        let engineering = [1.0, 2.0, 3.0, 4.0, 6.0, 8.0];
        // Halving these exactly representable values introduces no approximation.
        assert_eq!(
            engineering_to_tensor_strain(&engineering),
            [1.0, 2.0, 3.0, 2.0, 3.0, 4.0]
        );
    }

    #[test]
    fn incompressible_uniaxial_equivalent_strain() {
        let strain = [0.02, -0.01, -0.01, 0.0, 0.0, 0.0];
        // Exact analytical result; 1e-12 relative tolerance covers round-off.
        assert_relative_eq!(equivalent_strain(&strain), 0.02, max_relative = 1e-12);
    }

    #[test]
    fn equivalent_strain_includes_tensor_shear_twice() {
        let strain = [0.0, 0.0, 0.0, 0.04, 0.0, 0.0];
        let expected = (2.0 / 3.0 * 2.0 * 0.02_f64.powi(2)).sqrt();
        // Independent tensor-norm calculation; 1e-12 covers arithmetic round-off.
        assert_relative_eq!(equivalent_strain(&strain), expected, max_relative = 1e-12);
    }

    #[test]
    fn safety_factor_is_capped_for_zero_and_small_stress() {
        assert_eq!(safety_factor(250e6, 0.0), MAX_SAFETY_FACTOR);
        assert_eq!(safety_factor(250e6, 1.0), MAX_SAFETY_FACTOR);
        // This quotient is exact in binary floating point.
        assert_eq!(safety_factor(250e6, 125e6), 2.0);
    }

    #[test]
    fn von_mises_propagates_nan_instead_of_reporting_zero() {
        // A diverged solve must not look stress-free.
        let nan_stress = [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(von_mises(&nan_stress).is_nan());

        // NaN in a shear component propagates as well.
        let nan_shear = [0.0, 0.0, 0.0, f64::NAN, 0.0, 0.0];
        assert!(von_mises(&nan_shear).is_nan());

        // Infinite input stays infinite rather than being clamped.
        let infinite = [f64::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(von_mises(&infinite).is_infinite());
    }

    #[test]
    fn equivalent_strain_propagates_nan_instead_of_reporting_zero() {
        let nan_strain = [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(equivalent_strain(&nan_strain).is_nan());

        let nan_shear = [0.0, 0.0, 0.0, f64::NAN, 0.0, 0.0];
        assert!(equivalent_strain(&nan_shear).is_nan());

        let infinite = [f64::INFINITY, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(!equivalent_strain(&infinite).is_finite());
    }

    #[test]
    fn finite_stress_and_strain_results_are_unchanged() {
        // Guards against the NaN fix changing the finite results.
        let stress = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_relative_eq!(von_mises(&stress), 100.0, epsilon = 1e-12);

        let pure_shear = [0.0, 0.0, 0.0, 50.0, 0.0, 0.0];
        assert_relative_eq!(
            von_mises(&pure_shear),
            50.0 * 3.0_f64.sqrt(),
            epsilon = 1e-12
        );

        let strain = [0.02, -0.01, -0.01, 0.0, 0.0, 0.0];
        assert_relative_eq!(equivalent_strain(&strain), 0.02, max_relative = 1e-12);
    }

    #[test]
    fn safety_factor_reports_nan_for_invalid_input() {
        // Invalid data must never be reported as "infinitely safe".
        assert!(safety_factor(250e6, f64::NAN).is_nan());
        assert!(safety_factor(f64::NAN, 125e6).is_nan());
        assert!(safety_factor(f64::NAN, f64::NAN).is_nan());
        assert!(safety_factor(f64::INFINITY, 125e6).is_nan());
        assert!(safety_factor(250e6, f64::INFINITY).is_nan());
        // Negative input is physically meaningless.
        assert!(safety_factor(-1.0, 125e6).is_nan());
        assert!(safety_factor(250e6, -1.0).is_nan());
    }

    #[test]
    fn safety_factor_handles_zero_stress_and_zero_yield() {
        // Zero stress with a positive yield strength is infinitely safe; the
        // finite cap keeps the value serialisable.
        assert_eq!(safety_factor(250e6, 0.0), MAX_SAFETY_FACTOR);
        assert_eq!(safety_factor(250e6, 0.0), 1e6);
        // 0 / 0 is undefined.
        assert!(safety_factor(0.0, 0.0).is_nan());
        // No yield strength at all under stress: no capacity.
        assert_eq!(safety_factor(0.0, 125e6), 0.0);
    }

    #[test]
    fn extrema_keep_value_location_and_entity() {
        let values = [2.0, -1.0, 5.0, -3.0];
        let locations = [[0.0; 3], [1.0; 3], [2.0; 3], [3.0; 3]];
        let max = extremum_max(&values, &locations);
        let min = extremum_min(&values, &locations);

        assert_eq!(max.value, 5.0);
        assert_eq!(max.location, [2.0; 3]);
        assert_eq!(max.entity, 2);
        assert_eq!(min.value, -3.0);
        assert_eq!(min.location, [3.0; 3]);
        assert_eq!(min.entity, 3);
    }
}
