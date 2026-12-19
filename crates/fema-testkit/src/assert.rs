//! Test assertions with formatted failure messages (task M0-14).
//!
//! The helpers here mirror `approx`'s relative comparison but panic with a
//! message that names *what* was checked, both values and the tolerance —
//! essential context when a benchmark with dozens of assertions fails inside
//! a CI log.

/// Asserts that `actual` matches `expected` within a relative tolerance,
/// panicking with a formatted message carrying the `what` context otherwise.
///
/// The relative error is `|actual − expected| / max(|actual|, |expected|)`,
/// which is symmetric and degrades gracefully for `expected == 0` (an
/// absolute comparison). NaN inputs never pass.
///
/// # Panics
///
/// When the relative error exceeds `rel_tol`, with the check name, both
/// values, the measured relative error and the tolerance in the message.
#[track_caller]
pub fn assert_rel(actual: f64, expected: f64, rel_tol: f64, what: &str) {
    let scale = expected.abs().max(actual.abs());
    let diff = (actual - expected).abs();
    let rel = if scale == 0.0 { diff } else { diff / scale };
    assert!(
        rel <= rel_tol,
        "{what}: expected {expected}, got {actual} \
         (relative error {rel:.3e} > tolerance {rel_tol:.3e})"
    );
}

#[cfg(test)]
mod tests {
    use super::assert_rel;

    #[test]
    fn passes_within_tolerance() {
        assert_rel(
            9.5238e-4,
            9.523_809_523_809_524e-4,
            1.0e-4,
            "tip deflection",
        );
        assert_rel(0.0, 0.0, 1.0e-12, "both zero");
        assert_rel(16.0, 15.0, 1.0, "way inside a loose tolerance");
    }

    #[test]
    #[should_panic(expected = "tip deflection: expected")]
    fn panics_outside_tolerance_with_context() {
        assert_rel(1.1e-3, 9.523_8e-4, 1.0e-4, "tip deflection");
    }

    #[test]
    #[should_panic(expected = "got NaN")]
    fn nan_never_passes() {
        assert_rel(f64::NAN, 1.0, 1.0e-3, "stiffness");
    }

    #[test]
    #[should_panic(expected = "expected inf")]
    fn infinite_expected_never_passes_against_finite() {
        assert_rel(1.0, f64::INFINITY, 1.0e-3, "rate");
    }
}
