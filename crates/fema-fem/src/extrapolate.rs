//! Gauss-point → node extrapolation — the shared decision-D15 recipe.
//!
//! **Additive contracts change** (contracts §9): this module adds the public
//! helper [`gauss_to_nodes`] used by both consumers of the D15 recovery
//! recipe — structural stress/strain recovery (`fema-structural::recovery`,
//! task M1-16) and thermal heat-flux recovery (`fema-thermal::flux`, task
//! M3-08) — so the 4×4 extrapolation matrix lives in exactly one place.
//!
//! The 4-point tetrahedron rule (`tet4`, contracts §9.1) places Gauss point
//! `g` adjacent to reference corner `g` (`p₀ = (b,b,b)`, `p₁ = (a,b,b)`,
//! `p₂ = (b,a,b)`, `p₃ = (b,b,a)` with `a = (5+3√5)/20`, `b = (5−√5)/20`).
//! Four non-coplanar points determine the unique affine function through
//! them, and evaluating it at the corners gives the extrapolation matrix
//! `M = C·G⁻¹` (rows = corners, columns = Gauss points), which for this rule
//! is symmetric:
//!
//! ```text
//!           ⎡  D   −t   −t   −t ⎤        D = (1 + 3√5)/4 ≈ 1.9270509831
//!   M   =   ⎢ −t    D   −t   −t ⎥        t = (√5 − 1)/4   ≈ 0.3090169944
//!           ⎢ −t   −t    D   −t ⎥
//!           ⎣ −t   −t   −t    D ⎦
//! ```
//!
//! Row sums are 1 — constant fields are reproduced exactly — and because the
//! affine fit is exact, every linear field is reproduced exactly at the
//! corners (verified in the tests).

/// Diagonal coefficient of the tet4 Gauss→corner extrapolation matrix:
/// `D = (1 + 3√5)/4` (the Gauss point sits "under" its corner).
const EXTRAP_DIAG: f64 = 1.927_050_983_124_842_4;
/// Off-diagonal coefficient of the tet4 Gauss→corner extrapolation matrix:
/// `−t = −(√5 − 1)/4` (negative — the extrapolation smooths, it does not
/// amplify).
const EXTRAP_OFF: f64 = -0.309_016_994_374_947_45;

/// Extrapolates the four `tet4` Gauss-point values to the four tet corners.
///
/// `gauss[g]` is the value vector at Gauss point `g` (Gauss point `g` ↔
/// reference corner `g`, contracts §9.1); the result holds the extrapolated
/// value vector at corner `g`:
///
/// ```text
/// corner_i = D·g_i − t·Σ_{k≠i} g_k,   D = (1+3√5)/4,  t = (√5−1)/4
/// ```
///
/// The map is component-wise: `N` is the number of components carried per
/// point (`N = 1` scalars, `N = 3` flux vectors, `N = 6` Voigt stress/strain
/// vectors, …). Constant and linear fields are reproduced exactly (see the
/// [module docs](self)).
#[must_use]
pub fn gauss_to_nodes<const N: usize>(gauss: &[[f64; N]; 4]) -> [[f64; N]; 4] {
    let mut out = [[0.0; N]; 4];
    for (corner, out_i) in out.iter_mut().enumerate() {
        for (g, value) in gauss.iter().enumerate() {
            let coefficient = if g == corner { EXTRAP_DIAG } else { EXTRAP_OFF };
            for (o, &v) in out_i.iter_mut().zip(value) {
                *o += coefficient * v;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    /// Constant fields are reproduced exactly at every corner: each row of
    /// the extrapolation matrix sums to 1 (D − 3t = 1). Bit-exact is not
    /// guaranteed for the f64 sum, so the tolerance 1e-15 relative covers
    /// the row-sum round-off only.
    #[test]
    fn constant_fields_are_reproduced() {
        let values = [[2.5], [2.5], [2.5], [2.5]];
        let recovered = gauss_to_nodes(&values);
        for value in &recovered {
            assert_relative_eq!(value[0], 2.5, max_relative = 1.0e-15);
        }
    }

    /// The extrapolation matrix reproduces affine functions exactly: values
    /// sampled at the four Gauss points of `f(ξ,η,ζ) = α + βξ + γη + δζ`
    /// must come back as `f` evaluated at the four corners. Tolerance
    /// 1e-14 absolute — coefficient round-off only.
    #[test]
    fn extrapolation_reproduces_affine_fields_exactly() {
        let a = (5.0 + 3.0 * 5.0_f64.sqrt()) / 20.0;
        let b = (5.0 - 5.0_f64.sqrt()) / 20.0;
        let gauss_points = [[b, b, b], [a, b, b], [b, a, b], [b, b, a]];
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];

        // Three different affine fields (including a strongly tilted one).
        for &alpha in &[-2.0, 0.0, 7.5] {
            for &beta in &[-3.0, 0.5, 11.0] {
                for &gamma in &[0.0, 1.25] {
                    for &delta in &[0.0, -0.75] {
                        let f = |p: [f64; 3]| alpha + beta * p[0] + gamma * p[1] + delta * p[2];
                        let values = gauss_points.map(&f).map(|v| [v]);
                        let recovered = gauss_to_nodes::<1>(&values);
                        for (corner, &expected) in corners.iter().zip(&recovered) {
                            assert_relative_eq!(expected[0], f(*corner), epsilon = 1.0e-14);
                        }
                    }
                }
            }
        }
    }

    /// The map is component-wise: a 3-component vector field extrapolates to
    /// the same result as extrapolating each scalar component separately.
    /// Exactness here is trivial (same arithmetic per component), so plain
    /// equality holds.
    #[test]
    fn vector_field_extrapolates_component_wise() {
        let vec_field = [
            [1.0, -2.0, 0.5],
            [2.0, 0.0, 1.5],
            [3.0, 4.0, -0.25],
            [4.0, 1.0, 2.0],
        ];
        let recovered = gauss_to_nodes(&vec_field);
        for component in 0..3 {
            let scalars = std::array::from_fn(|g| vec_field[g][component]).map(|v| [v]);
            let scalar_result = gauss_to_nodes::<1>(&scalars);
            for (corner, expected) in scalar_result.iter().zip(&recovered) {
                assert_relative_eq!(expected[component], corner[0], epsilon = 0.0);
            }
        }
    }
}
