//! Convergence-rate helpers for mesh-refinement benchmarks (task M0-14).
//!
//! Benchmarks run on ≥ 3 mesh refinements; the observed order of accuracy
//! between two refinements is
//!
//! ```text
//! p = ln(e1/e2) / ln(h1/h2)
//! ```
//!
//! where `h1 > h2` are two mesh sizes and `e1 > e2` the matching error norms.

/// Observed convergence rates between successive refinements.
///
/// Given parallel slices of mesh sizes `h` (arbitrary direction, typically
/// decreasing) and error norms `err` measured on the same meshes, returns
/// `h.len() − 1` rates `p_i = ln(err[i]/err[i+1]) / ln(h[i]/h[i+1])`.
///
/// # Panics
///
/// When `h` and `err` have different lengths (there is one error per mesh).
#[must_use]
pub fn observed_rates(h: &[f64], err: &[f64]) -> Vec<f64> {
    assert_eq!(
        h.len(),
        err.len(),
        "observed_rates: {} mesh sizes but {} errors",
        h.len(),
        err.len()
    );
    h.windows(2)
        .zip(err.windows(2))
        .map(|(hp, ep)| (ep[0] / ep[1]).ln() / (hp[0] / hp[1]).ln())
        .collect()
}

/// Asserts that errors decrease strictly with refinement and that every
/// observed rate is at least `min_rate`, panicking with the `what` context
/// otherwise.
///
/// This is the standard gate for benchmark tests: an error norm that grows or
/// stalls (non-converged, under-resolved or buggy) and a rate below the
/// expected order both mean the solver under test is broken.
///
/// # Panics
///
/// * when any `err[i+1] >= err[i]` (errors must strictly decrease), or
/// * when any observed rate is below `min_rate`.
pub fn assert_convergence(h: &[f64], err: &[f64], min_rate: f64, what: &str) {
    for (i, pair) in err.windows(2).enumerate() {
        assert!(
            pair[1] < pair[0],
            "{what}: errors are not strictly decreasing with refinement \
             (err[{i}] = {}, err[{}] = {})",
            pair[0],
            i + 1,
            pair[1]
        );
    }
    for (i, rate) in observed_rates(h, err).iter().enumerate() {
        assert!(
            *rate >= min_rate,
            "{what}: observed convergence rate {rate:.3} between refinements \
             {i} and {} is below the required {min_rate:.3} \
             (h = {h:?}, err = {err:?})",
            i + 1
        );
    }
}

#[cfg(test)]
mod tests {
    use super::{assert_convergence, observed_rates};

    #[test]
    fn two_refinements_give_one_exact_rate() {
        // ln(1e-2/2.5e-3) / ln(0.1/0.05) = ln 4 / ln 2 = 2 exactly.
        let rates = observed_rates(&[0.1, 0.05], &[1.0e-2, 2.5e-3]);
        assert_eq!(rates.len(), 1);
        assert_eq!(rates[0], 2.0);
    }

    #[test]
    fn three_refinements_give_two_rates() {
        let rates = observed_rates(&[0.2, 0.1, 0.05], &[1.0e-2, 2.5e-3, 6.25e-4]);
        assert_eq!(rates.len(), 2);
        for rate in rates {
            assert!((rate - 2.0).abs() < 1.0e-12);
        }
    }

    #[test]
    fn single_point_has_no_rate() {
        assert!(observed_rates(&[0.1], &[1.0e-2]).is_empty());
    }

    #[test]
    #[should_panic(expected = "2 mesh sizes but 3 errors")]
    fn length_mismatch_panics() {
        let _ = observed_rates(&[0.2, 0.1], &[1.0e-2, 2.5e-3, 6.25e-4]);
    }

    #[test]
    fn convergence_gate_accepts_second_order() {
        assert_convergence(
            &[0.2, 0.1, 0.05],
            &[1.0e-2, 2.5e-3, 6.25e-4],
            1.9,
            "tip deflection",
        );
    }

    #[test]
    #[should_panic(expected = "not strictly decreasing")]
    fn convergence_gate_rejects_stalling_errors() {
        assert_convergence(
            &[0.2, 0.1, 0.05],
            &[1.0e-2, 3.0e-3, 3.0e-3],
            1.0,
            "tip deflection",
        );
    }

    #[test]
    #[should_panic(expected = "below the required")]
    fn convergence_gate_rejects_low_rate() {
        assert_convergence(&[0.2, 0.1], &[1.0e-2, 5.0e-3], 1.5, "tip deflection");
    }
}
