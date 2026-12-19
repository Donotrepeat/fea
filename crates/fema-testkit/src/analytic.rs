//! Closed-form solutions of the benchmark problems (task M0-14).
//!
//! Every function here is the exact analytic answer of a classic benchmark
//! (cantilever, thick cylinder, plate, fin, lumped cooling) in SI units, so
//! FEM results can be compared against a value computed independently of the
//! solver. All formulas are the standard strength-of-materials / heat-transfer
//! results; see each function's documentation for its assumptions.
//!
//! Angles are radians where they appear (they do not, in this set); stresses
//! are signed (tension positive), temperatures in kelvin.

use fema_core::constants::STEFAN_BOLTZMANN;

/// Euler–Bernoulli cantilever tip deflection under an end load.
///
/// δ = P·L³ / (3·E·I), with `P` the tip load [N], `L` the length [m],
/// `E` Young's modulus [Pa] and `I` the second moment of area [m⁴].
///
/// Shear deformation and beam own weight are neglected (slender-beam
/// assumption), so this is the exact target for linear FEM up to shear
/// locking / discretization error.
#[must_use]
pub fn cantilever_tip_deflection(p: f64, l: f64, e: f64, i: f64) -> f64 {
    p * l * l * l / (3.0 * e * i)
}

/// Timoshenko shear (transverse-shear) contribution to a cantilever's tip
/// deflection.
///
/// δ_s = P·L / (κ·G·A), with `P` the tip load [N], `L` the length [m],
/// `G` the shear modulus [Pa], `A` the cross-section area [m²] and `κ` the
/// shear-correction factor (rectangle: 5/6, circle: 0.9).
#[must_use]
pub fn timoshenko_shear_deflection(p: f64, l: f64, g: f64, a: f64, kappa: f64) -> f64 {
    p * l / (kappa * g * a)
}

/// Bending stress at distance `x` from the fixed end of a loaded cantilever.
///
/// σ = P·(L−x)·c / I, with `P` the tip load [N], `L` the length [m], `x` the
/// station from the fixed end [m], `c` the outer-fibre distance from the
/// neutral axis [m] and `I` the second moment of area [m⁴]. Maximum
/// (fixed-end) value follows from `x = 0`.
#[must_use]
pub fn cantilever_bending_stress(p: f64, l: f64, x: f64, c: f64, i: f64) -> f64 {
    p * (l - x) * c / i
}

/// Lamé stresses of a thick-walled cylinder under internal pressure.
///
/// Returns `(σr, σθ)` at radius `r` for internal pressure `p` [Pa] on a
/// cylinder with inner radius `ri` and outer radius `ro` [m] (open ends, no
/// axial stress): with
///
/// * `A = p·ri² / (ro² − ri²)`
/// * `B = p·ri²·ro² / (ro² − ri²)`
///
/// the stresses are `σr = A − B/r²` (compression, negative) and
/// `σθ = A + B/r²` (hoop tension). The peak hoop stress is at `r = ri`.
#[must_use]
pub fn lame_stresses(p: f64, ri: f64, ro: f64, r: f64) -> (f64, f64) {
    let denom = ro * ro - ri * ri;
    let a = p * ri * ri / denom;
    let b = p * ri * ri * ro * ro / denom;
    let b_over_r2 = b / (r * r);
    (a - b_over_r2, a + b_over_r2)
}

/// Radial displacement of a thick-walled cylinder under internal pressure,
/// plane-strain ends (closed ends, εz = 0).
///
/// u(r) = (1+ν)·p·ri² / (E·(ro²−ri²)) · [ (1−2ν)·r + ro²/r ], with `p` the
/// internal pressure [Pa], `E` Young's modulus [Pa] and `ν` Poisson's ratio.
#[must_use]
pub fn lame_radial_displacement_plane_strain(
    p: f64,
    ri: f64,
    ro: f64,
    r: f64,
    e: f64,
    nu: f64,
) -> f64 {
    let denom = ro * ro - ri * ri;
    let factor = (1.0 + nu) * p * ri * ri / (e * denom);
    factor * ((1.0 - 2.0 * nu) * r + ro * ro / r)
}

/// Euler–Bernoulli cantilever natural frequencies.
///
/// For each non-dimensional root `βL` in `beta_l` (the eigenvalues of the
/// clamped-free beam equation, e.g. 1.875104069, 4.694091133,
/// 7.854757438 for the first three modes) returns
///
/// f_n = (β_n·L)² / (2π·L²) · √(E·I / (ρ·A)) [Hz],
///
/// with `L` the length [m], `E` Young's modulus [Pa], `I` the second moment
/// of area [m⁴], `ρ` the density [kg/m³] and `A` the cross-section area [m²].
/// Shear deformation and rotary inertia are neglected (slender-beam
/// assumption).
#[must_use]
pub fn cantilever_frequencies(
    beta_l: &[f64],
    l: f64,
    e: f64,
    i: f64,
    rho: f64,
    a: f64,
) -> Vec<f64> {
    let stiffness = (e * i / (rho * a)).sqrt();
    beta_l
        .iter()
        .map(|&beta| beta * beta / (2.0 * std::f64::consts::PI * l * l) * stiffness)
        .collect()
}

/// Simply supported rectangular plate natural frequency.
///
/// f_mn = (π/2)·[(m/a)² + (n/b)²]·√(D / (ρ·h)) [Hz], with mode indices `m`,
/// `n ≥ 1`, plate sides `a`, `b` [m], `D = E·h³ / (12·(1−ν²))` the flexural
/// rigidity [N·m], `ρ` the density [kg/m³] and `h` the thickness [m]. This is
/// the exact Kirchhoff-plate result (no rotary inertia, no shear
/// flexibility).
// 8 arguments are fixed by the shared contract signature (docs/contracts.md).
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn ss_plate_frequency(
    m: u32,
    n: u32,
    a: f64,
    b: f64,
    e: f64,
    nu: f64,
    rho: f64,
    h: f64,
) -> f64 {
    let d = e * h * h * h / (12.0 * (1.0 - nu * nu));
    let mode = (f64::from(m) / a).powi(2) + (f64::from(n) / b).powi(2);
    std::f64::consts::FRAC_PI_2 * mode * (d / (rho * h)).sqrt()
}

/// Heat transfer and tip temperature of a straight fin with an adiabatic tip.
///
/// Returns `(q, θ(L)/θb)` for a cylindrical fin of diameter `D` [m] and
/// length `L` [m], conductivity `k` [W/(m·K)], convection coefficient `h`
/// [W/(m²·K)] and base excess temperature `θb = Tb − T∞` [K]:
///
/// * `m = √(4h / (k·D))`
/// * `q = √(h·π·D·k·π·D²/4) · θb · tanh(m·L)` — total heat flow [W]
/// * `θ(L)/θb = 1 / cosh(m·L)` — tip excess-temperature ratio
///
/// (The `π·D` perimeter and `π·D²/4` area cancel into the classic
/// `√(h·P·k·A)` form.) Uniform `h`, 1-D conduction, no tip losses.
#[must_use]
pub fn fin_adiabatic_tip(h: f64, k: f64, d: f64, l: f64, theta_b: f64) -> (f64, f64) {
    let m = (4.0 * h / (k * d)).sqrt();
    let q = (h * std::f64::consts::PI * d * k * std::f64::consts::PI * d * d / 4.0).sqrt()
        * theta_b
        * (m * l).tanh();
    let tip_ratio = 1.0 / (m * l).cosh();
    (q, tip_ratio)
}

/// Lumped-capacitance cooling curve.
///
/// T(t) = T∞ + (Ti − T∞)·exp(−t/τ), with `Ti` the initial temperature [K],
/// `T∞` the ambient temperature [K], `τ` the thermal time constant
/// (ρ·V·c / (h·A)) [s] and `t` the elapsed time [s]. Valid when the Biot
/// number is small (uniform body temperature).
#[must_use]
pub fn lumped_capacitance(t_i: f64, t_inf: f64, tau: f64, t: f64) -> f64 {
    t_inf + (t_i - t_inf) * (-t / tau).exp()
}

/// Surface temperature of a semi-infinite solid after a sudden step to `Ts`.
///
/// T(x, t) = Ts + (Ti − Ts)·erf(x / (2·√(α·t))), with `Ts` the imposed
/// surface temperature [K], `Ti` the initial solid temperature [K], `α` the
/// thermal diffusivity [m²/s], `x` the depth [m] and `t` the elapsed time [s]
/// (`t > 0`).
#[must_use]
pub fn semi_infinite(t_s: f64, t_i: f64, alpha: f64, x: f64, t: f64) -> f64 {
    t_s + (t_i - t_s) * libm::erf(x / (2.0 * (alpha * t).sqrt()))
}

/// Equilibrium temperature of a small body radiating to a large ambient
/// enclosure.
///
/// T = (T_amb⁴ + Q / (ε·σ·A))^{1/4}, with `Q` the absorbed power [W], `ε` the
/// emissivity in [0, 1], `A` the radiating area [m²], `T_amb` the enclosure
/// temperature [K] and σ the Stefan–Boltzmann constant. Steady state,
/// gray-body, no conduction/convection.
#[must_use]
pub fn radiation_equilibrium_temperature(q: f64, eps: f64, area: f64, t_amb: f64) -> f64 {
    (t_amb.powi(4) + q / (eps * STEFAN_BOLTZMANN * area)).powf(0.25)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::{
        cantilever_bending_stress, cantilever_frequencies, cantilever_tip_deflection,
        fin_adiabatic_tip, lame_radial_displacement_plane_strain, lame_stresses,
        lumped_capacitance, radiation_equilibrium_temperature, semi_infinite, ss_plate_frequency,
        timoshenko_shear_deflection,
    };
    use crate::assert::assert_rel;

    /// Bending stiffness of the acceptance-criteria rectangular section
    /// b = h = 0.02 m: I = b·h³/12.
    fn square_section_i(b: f64) -> f64 {
        b * b * b * b / 12.0
    }

    #[test]
    fn cantilever_deflection_matches_the_acceptance_value() {
        // δ = P·L³/(3·E·I) = 1000·0.2³ / (3·210e9·(0.02⁴/12)) = 9.52380…e-4.
        let delta = cantilever_tip_deflection(1000.0, 0.2, 210.0e9, square_section_i(0.02));
        assert_rel(delta, 9.5238e-4, 1.0e-4, "cantilever tip deflection");
    }

    #[test]
    fn timoshenko_shear_deflection_is_pl_over_kappa_g_a() {
        // 1000·0.5 / (1.2·26e9·0.004) = 500 / 1.248e8 = 4.00641…e-6.
        let delta = timoshenko_shear_deflection(1000.0, 0.5, 26.0e9, 0.004, 1.2);
        assert_rel(delta, 500.0 / 1.248e8, 1.0e-12, "shear deflection");
    }

    #[test]
    fn bending_stress_is_zero_at_the_tip_and_max_at_the_clamp() {
        let (p, l, c, i) = (1000.0, 0.2, 0.01, square_section_i(0.02));
        assert_rel(
            cantilever_bending_stress(p, l, l, c, i),
            0.0,
            0.0,
            "tip stress",
        );
        // σ(0) = P·L·c/I = 1000·0.2·0.01/1.333…e-8 = 1.5e7 Pa.
        assert_rel(
            cantilever_bending_stress(p, l, 0.0, c, i),
            p * l * c / i,
            1.0e-12,
            "clamp bending stress",
        );
    }

    #[test]
    fn lame_hoop_stress_at_the_bore_matches_the_acceptance_value() {
        // σθ(ri) = p·(ri² + ro²)/(ro² − ri²) = 10e6·(0.0025+0.01)/0.0075
        //        = 16.6667e6 Pa.
        let (_sigma_r, sigma_theta) = lame_stresses(10.0e6, 0.05, 0.1, 0.05);
        assert_rel(sigma_theta, 16.667e6, 1.0e-4, "Lamé hoop stress at ri");
    }

    #[test]
    fn lame_radial_stress_at_the_bore_equals_minus_the_pressure() {
        let (sigma_r, _) = lame_stresses(10.0e6, 0.05, 0.1, 0.05);
        assert_rel(sigma_r, -10.0e6, 1.0e-12, "Lamé radial stress at ri");
    }

    #[test]
    fn lame_radial_stress_vanishes_at_the_outer_radius() {
        let (sigma_r, _) = lame_stresses(10.0e6, 0.05, 0.1, 0.1);
        // Analytically exactly zero; the subtraction of two ~1e7 Pa terms
        // leaves O(p·ε) cancellation noise, so compare absolutely.
        assert!(
            sigma_r.abs() < 1.0e-6,
            "Lamé radial stress at ro: {sigma_r}"
        );
    }

    #[test]
    fn lame_displacement_is_positive_and_matches_an_independent_form() {
        // Same formula rearranged (distribute the factor over both terms), an
        // algebraically equivalent but differently-written expression.
        let (p, ri, ro, e, nu) = (10.0e6, 0.05, 0.1, 210.0e9, 0.3);
        let u_inner = lame_radial_displacement_plane_strain(p, ri, ro, ri, e, nu);
        let rearranged = (1.0 + nu) * p * ri * ri * ((1.0 - 2.0 * nu) * ri + ro * ro / ri)
            / (e * (ro * ro - ri * ri));
        assert_rel(u_inner, rearranged, 1.0e-12, "Lamé displacement at ri");
        assert!(u_inner > 0.0, "internal pressure must expand the bore");
        let u_outer = lame_radial_displacement_plane_strain(p, ri, ro, ro, e, nu);
        assert!(u_outer > 0.0 && u_outer < u_inner, "u must decay with r");
    }

    #[test]
    fn cantilever_first_frequency_matches_the_acceptance_value() {
        // Steel beam, L = 0.4 m, 20×20 mm² section, β1L = 1.875104069:
        // f1 ≈ 104.4 Hz.
        let area = 0.02 * 0.02;
        let i = square_section_i(0.02);
        let frequencies = cantilever_frequencies(
            &[1.875_104_069, 4.694_091_133, 7.854_757_438],
            0.4,
            210.0e9,
            i,
            7850.0,
            area,
        );
        assert_eq!(frequencies.len(), 3);
        assert_rel(frequencies[0], 104.4, 0.005, "cantilever first frequency");
    }

    #[test]
    fn cantilever_higher_modes_follow_the_beta_ratio() {
        // f2/f1 = (β2/β1)² exactly in the Euler–Bernoulli model.
        let betas = [1.875_104_069, 4.694_091_133];
        let frequencies =
            cantilever_frequencies(&betas, 0.4, 210.0e9, square_section_i(0.02), 7850.0, 4.0e-4);
        let ratio = (betas[1] / betas[0]).powi(2);
        assert_relative_eq!(frequencies[1] / frequencies[0], ratio, epsilon = 1.0e-12);
    }

    #[test]
    fn ss_plate_frequency_matches_a_hand_computed_value() {
        // m = n = 1, a = b = 1, h = 0.01, steel: D = 210e9·1e-6/10.92
        // = 19230.769, √(D/(ρh)) = 15.6518, f = π·15.6518 = 49.166 Hz.
        let f = ss_plate_frequency(1, 1, 1.0, 1.0, 210.0e9, 0.3, 7850.0, 0.01);
        assert_rel(f, 49.166, 1.0e-3, "SS plate (1,1) frequency");
    }

    #[test]
    fn ss_plate_frequency_scales_with_the_mode_indices() {
        // Halving a doubles the (m/a)² term: f(2,1,a,b) = f(1,1,2a,b).
        let f21 = ss_plate_frequency(2, 1, 1.0, 1.0, 210.0e9, 0.3, 7850.0, 0.01);
        let f11_half = ss_plate_frequency(1, 1, 0.5, 1.0, 210.0e9, 0.3, 7850.0, 0.01);
        assert_rel(f21, f11_half, 1.0e-12, "plate mode scaling");
    }

    #[test]
    fn fin_matches_the_acceptance_values() {
        let (q, tip_ratio) = fin_adiabatic_tip(25.0, 200.0, 0.01, 0.1, 80.0);
        assert_rel(q, 5.410, 1.0e-3, "fin heat flow");
        assert_rel(tip_ratio, 0.7933, 1.0e-3, "fin tip temperature ratio");
    }

    #[test]
    fn lumped_capacitance_decays_toward_ambient() {
        // τ = t = 10 s: exactly one e-fold below the initial excess.
        let t = lumped_capacitance(500.0, 300.0, 10.0, 10.0);
        assert_rel(
            t,
            300.0 + 200.0 * (-1.0_f64).exp(),
            1.0e-12,
            "lumped cooling",
        );
        assert_rel(
            lumped_capacitance(500.0, 300.0, 10.0, 0.0),
            500.0,
            0.0,
            "t = 0",
        );
    }

    #[test]
    fn semi_infinite_matches_a_known_erf_argument() {
        // x/(2√(αt)) = 0.5 exactly (α = x², t = 1), erf(0.5) = 0.5204999.
        let t = semi_infinite(100.0, 300.0, 1.0e-4, 0.01, 1.0);
        assert_rel(
            t,
            100.0 + 200.0 * 0.520_499_849_8,
            1.0e-6,
            "semi-infinite surface",
        );
    }

    #[test]
    fn semi_infinite_limits_are_the_two_temperatures() {
        // x = 0 is the imposed surface temperature; deep inside stays initial.
        assert_rel(
            semi_infinite(100.0, 300.0, 1.0e-5, 0.0, 60.0),
            100.0,
            0.0,
            "surface",
        );
        assert_rel(
            semi_infinite(100.0, 300.0, 1.0e-5, 1.0e3, 60.0),
            300.0,
            1.0e-9,
            "depth",
        );
    }

    #[test]
    fn radiation_temperature_matches_the_acceptance_value() {
        let t = radiation_equilibrium_temperature(10.0, 0.9, 0.015, 293.15);
        assert!((t - 378.1).abs() <= 0.2, "equilibrium temperature {t} K");
    }

    #[test]
    fn radiation_temperature_reduces_to_ambient_without_power() {
        assert_rel(
            radiation_equilibrium_temperature(0.0, 0.9, 0.015, 293.15),
            293.15,
            1.0e-12,
            "no load",
        );
    }
}
