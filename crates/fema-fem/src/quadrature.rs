//! Quadrature rules on the reference tetrahedron and triangle.

/// A quadrature rule with points in natural simplex coordinates.
#[derive(Debug, Clone)]
pub struct QuadRule<const D: usize> {
    /// Natural coordinates of the quadrature points.
    pub points: Vec<[f64; D]>,
    /// Quadrature weights, including the reference simplex measure.
    pub weights: Vec<f64>,
}

/// Four-point, degree-2 tetrahedron rule for stiffness and conductivity.
///
/// Point `k` is adjacent to reference-tetrahedron node `k`.
pub fn tet4() -> QuadRule<3> {
    let a = 0.585_410_196_624_968_5;
    let b = 0.138_196_601_125_010_5;

    QuadRule {
        points: vec![[b, b, b], [a, b, b], [b, a, b], [b, b, a]],
        weights: vec![1.0 / 24.0; 4],
    }
}

/// Fourteen-point, degree-5 Walkington tetrahedron rule for mass and capacity.
pub fn tet14() -> QuadRule<3> {
    let a1 = 0.310_885_919_263_300_6;
    let a2 = 0.092_735_250_310_891_22;
    let b = 0.045_503_704_125_649_65;
    let c1 = 1.0 - 3.0 * a1;
    let c2 = 1.0 - 3.0 * a2;
    let d = 0.5 - b;

    let volume_coordinates = [
        [c1, a1, a1, a1],
        [a1, c1, a1, a1],
        [a1, a1, c1, a1],
        [a1, a1, a1, c1],
        [c2, a2, a2, a2],
        [a2, c2, a2, a2],
        [a2, a2, c2, a2],
        [a2, a2, a2, c2],
        [b, b, d, d],
        [b, d, b, d],
        [b, d, d, b],
        [d, b, b, d],
        [d, b, d, b],
        [d, d, b, b],
    ];
    let points = volume_coordinates
        .iter()
        .map(|l| [l[1], l[2], l[3]])
        .collect();

    let w1 = 0.112_687_925_718_015_85 / 6.0;
    let w2 = 0.073_493_043_116_361_96 / 6.0;
    let wb = 0.042_546_020_777_081_466 / 6.0;
    let mut weights = vec![w1; 4];
    weights.extend([w2; 4]);
    weights.extend([wb; 6]);

    QuadRule { points, weights }
}

/// Three-point, degree-2 triangle rule.
pub fn tri3() -> QuadRule<2> {
    QuadRule {
        points: vec![
            [1.0 / 6.0, 1.0 / 6.0],
            [2.0 / 3.0, 1.0 / 6.0],
            [1.0 / 6.0, 2.0 / 3.0],
        ],
        weights: vec![1.0 / 6.0; 3],
    }
}

/// Six-point, degree-4 Dunavant triangle rule for surface integrals.
pub fn tri6() -> QuadRule<2> {
    let a = 0.445_948_490_915_965;
    let b = 0.091_576_213_509_771;

    QuadRule {
        points: vec![
            [a, a],
            [a, 1.0 - 2.0 * a],
            [1.0 - 2.0 * a, a],
            [b, b],
            [b, 1.0 - 2.0 * b],
            [1.0 - 2.0 * b, b],
        ],
        weights: vec![
            0.223_381_589_678_011 / 2.0,
            0.223_381_589_678_011 / 2.0,
            0.223_381_589_678_011 / 2.0,
            0.109_951_743_655_322 / 2.0,
            0.109_951_743_655_322 / 2.0,
            0.109_951_743_655_322 / 2.0,
        ],
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    // The rules' published coefficients are rounded, so 1e-14 relative allows
    // coefficient round-off while still checking every exactness degree.
    const EXACTNESS_TOLERANCE: f64 = 1.0e-14;

    fn factorial(n: u32) -> f64 {
        (1..=n).product::<u32>() as f64
    }

    fn integrate_tet(rule: &QuadRule<3>, i: u32, j: u32, k: u32) -> f64 {
        rule.points
            .iter()
            .zip(&rule.weights)
            .map(|(p, w)| w * p[0].powi(i as i32) * p[1].powi(j as i32) * p[2].powi(k as i32))
            .sum()
    }

    fn integrate_tri(rule: &QuadRule<2>, i: u32, j: u32) -> f64 {
        rule.points
            .iter()
            .zip(&rule.weights)
            .map(|(p, w)| w * p[0].powi(i as i32) * p[1].powi(j as i32))
            .sum()
    }

    fn check_tet_exactness(rule: &QuadRule<3>, max_degree: u32) {
        for degree in 0..=max_degree {
            for i in 0..=degree {
                for j in 0..=(degree - i) {
                    let k = degree - i - j;
                    let exact = factorial(i) * factorial(j) * factorial(k) / factorial(degree + 3);
                    assert_relative_eq!(
                        integrate_tet(rule, i, j, k),
                        exact,
                        max_relative = EXACTNESS_TOLERANCE
                    );
                }
            }
        }
    }

    fn check_tri_exactness(rule: &QuadRule<2>, max_degree: u32) {
        for degree in 0..=max_degree {
            for i in 0..=degree {
                let j = degree - i;
                let exact = factorial(i) * factorial(j) / factorial(degree + 2);
                assert_relative_eq!(
                    integrate_tri(rule, i, j),
                    exact,
                    max_relative = EXACTNESS_TOLERANCE
                );
            }
        }
    }

    #[test]
    fn weight_sums_match_reference_measures() {
        // Absolute tolerances are appropriate for these dimensionless sums.
        assert_relative_eq!(
            tet4().weights.iter().sum::<f64>(),
            1.0 / 6.0,
            epsilon = 1.0e-15
        );
        assert_relative_eq!(
            tet14().weights.iter().sum::<f64>(),
            1.0 / 6.0,
            epsilon = 1.0e-15
        );
        assert_relative_eq!(
            tri3().weights.iter().sum::<f64>(),
            1.0 / 2.0,
            epsilon = 1.0e-15
        );
        assert_relative_eq!(
            tri6().weights.iter().sum::<f64>(),
            1.0 / 2.0,
            epsilon = 1.0e-15
        );
    }

    #[test]
    fn rules_have_their_advertised_polynomial_exactness() {
        check_tet_exactness(&tet4(), 2);
        check_tet_exactness(&tet14(), 5);
        check_tri_exactness(&tri3(), 2);
        check_tri_exactness(&tri6(), 4);
    }

    #[test]
    fn tet4_points_follow_node_order() {
        let a = (5.0 + 3.0 * 5.0_f64.sqrt()) / 20.0;
        let b = (5.0 - 5.0_f64.sqrt()) / 20.0;
        let rule = tet4();
        let expected = [[b, b, b], [a, b, b], [b, a, b], [b, b, a]];

        for (actual, expected) in rule.points.iter().zip(expected) {
            for (&actual, expected) in actual.iter().zip(expected) {
                // These are two evaluations of the same published constants.
                assert_relative_eq!(actual, expected, epsilon = 1.0e-15);
            }
        }
    }

    #[test]
    fn all_points_are_inside_their_reference_simplex() {
        for rule in [tet4(), tet14()] {
            for point in rule.points {
                assert!(point.iter().all(|coordinate| *coordinate >= 0.0));
                assert!(point.iter().sum::<f64>() <= 1.0);
            }
        }
        for rule in [tri3(), tri6()] {
            for point in rule.points {
                assert!(point.iter().all(|coordinate| *coordinate >= 0.0));
                assert!(point.iter().sum::<f64>() <= 1.0);
            }
        }
    }
}
