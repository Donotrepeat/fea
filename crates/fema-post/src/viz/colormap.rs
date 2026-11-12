//! Colormaps and color scales — task M2-12.
//!
//! Implements contracts §12.6: [`Colormap`] with the four canonical palettes
//! and [`ColorScale`] mapping a value range onto them.
//!
//! Sources:
//! * **Turbo** — the canonical 256-entry sRGB byte look-up table published by
//!   Google (Anton Mikhailov, "turbo_colormap.c", Apache-2.0).
//! * **Viridis** — the degree-7 minimax polynomial fit of the canonical
//!   256-entry matplotlib table by betaveros ("How is viridis defined?",
//!   CC0), which minimizes the maximum linear-RGB distance.
//! * **CoolWarm** — Kenneth Moreland's "Diverging Color Maps for Scientific
//!   Visualization" cool-warm control-point table (33 points, piecewise
//!   linear), matching VTK's "Cool to Warm" at both ends.
//! * **Grayscale** — the plain perceptual linear ramp.

use serde::{Deserialize, Serialize};

/// Turbo sRGB byte look-up table (256 entries), from Google's
/// `turbo_colormap.c` verbatim.
const TURBO: [[u8; 3]; 256] = [
    [48, 18, 59],
    [50, 21, 67],
    [51, 24, 74],
    [52, 27, 81],
    [53, 30, 88],
    [54, 33, 95],
    [55, 36, 102],
    [56, 39, 109],
    [57, 42, 115],
    [58, 45, 121],
    [59, 47, 128],
    [60, 50, 134],
    [61, 53, 139],
    [62, 56, 145],
    [63, 59, 151],
    [63, 62, 156],
    [64, 64, 162],
    [65, 67, 167],
    [65, 70, 172],
    [66, 73, 177],
    [66, 75, 181],
    [67, 78, 186],
    [68, 81, 191],
    [68, 84, 195],
    [68, 86, 199],
    [69, 89, 203],
    [69, 92, 207],
    [69, 94, 211],
    [70, 97, 214],
    [70, 100, 218],
    [70, 102, 221],
    [70, 105, 224],
    [70, 107, 227],
    [71, 110, 230],
    [71, 113, 233],
    [71, 115, 235],
    [71, 118, 238],
    [71, 120, 240],
    [71, 123, 242],
    [70, 125, 244],
    [70, 128, 246],
    [70, 130, 248],
    [70, 133, 250],
    [70, 135, 251],
    [69, 138, 252],
    [69, 140, 253],
    [68, 143, 254],
    [67, 145, 254],
    [66, 148, 255],
    [65, 150, 255],
    [64, 153, 255],
    [62, 155, 254],
    [61, 158, 254],
    [59, 160, 253],
    [58, 163, 252],
    [56, 165, 251],
    [55, 168, 250],
    [53, 171, 248],
    [51, 173, 247],
    [49, 175, 245],
    [47, 178, 244],
    [46, 180, 242],
    [44, 183, 240],
    [42, 185, 238],
    [40, 188, 235],
    [39, 190, 233],
    [37, 192, 231],
    [35, 195, 228],
    [34, 197, 226],
    [32, 199, 223],
    [31, 201, 221],
    [30, 203, 218],
    [28, 205, 216],
    [27, 208, 213],
    [26, 210, 210],
    [26, 212, 208],
    [25, 213, 205],
    [24, 215, 202],
    [24, 217, 200],
    [24, 219, 197],
    [24, 221, 194],
    [24, 222, 192],
    [24, 224, 189],
    [25, 226, 187],
    [25, 227, 185],
    [26, 228, 182],
    [28, 230, 180],
    [29, 231, 178],
    [31, 233, 175],
    [32, 234, 172],
    [34, 235, 170],
    [37, 236, 167],
    [39, 238, 164],
    [42, 239, 161],
    [44, 240, 158],
    [47, 241, 155],
    [50, 242, 152],
    [53, 243, 148],
    [56, 244, 145],
    [60, 245, 142],
    [63, 246, 138],
    [67, 247, 135],
    [70, 248, 132],
    [74, 248, 128],
    [78, 249, 125],
    [82, 250, 122],
    [85, 250, 118],
    [89, 251, 115],
    [93, 252, 111],
    [97, 252, 108],
    [101, 253, 105],
    [105, 253, 102],
    [109, 254, 98],
    [113, 254, 95],
    [117, 254, 92],
    [121, 254, 89],
    [125, 255, 86],
    [128, 255, 83],
    [132, 255, 81],
    [136, 255, 78],
    [139, 255, 75],
    [143, 255, 73],
    [146, 255, 71],
    [150, 254, 68],
    [153, 254, 66],
    [156, 254, 64],
    [159, 253, 63],
    [161, 253, 61],
    [164, 252, 60],
    [167, 252, 58],
    [169, 251, 57],
    [172, 251, 56],
    [175, 250, 55],
    [177, 249, 54],
    [180, 248, 54],
    [183, 247, 53],
    [185, 246, 53],
    [188, 245, 52],
    [190, 244, 52],
    [193, 243, 52],
    [195, 241, 52],
    [198, 240, 52],
    [200, 239, 52],
    [203, 237, 52],
    [205, 236, 52],
    [208, 234, 52],
    [210, 233, 53],
    [212, 231, 53],
    [215, 229, 53],
    [217, 228, 54],
    [219, 226, 54],
    [221, 224, 55],
    [223, 223, 55],
    [225, 221, 55],
    [227, 219, 56],
    [229, 217, 56],
    [231, 215, 57],
    [233, 213, 57],
    [235, 211, 57],
    [236, 209, 58],
    [238, 207, 58],
    [239, 205, 58],
    [241, 203, 58],
    [242, 201, 58],
    [244, 199, 58],
    [245, 197, 58],
    [246, 195, 58],
    [247, 193, 58],
    [248, 190, 57],
    [249, 188, 57],
    [250, 186, 57],
    [251, 184, 56],
    [251, 182, 55],
    [252, 179, 54],
    [252, 177, 54],
    [253, 174, 53],
    [253, 172, 52],
    [254, 169, 51],
    [254, 167, 50],
    [254, 164, 49],
    [254, 161, 48],
    [254, 158, 47],
    [254, 155, 45],
    [254, 153, 44],
    [254, 150, 43],
    [254, 147, 42],
    [254, 144, 41],
    [253, 141, 39],
    [253, 138, 38],
    [252, 135, 37],
    [252, 132, 35],
    [251, 129, 34],
    [251, 126, 33],
    [250, 123, 31],
    [249, 120, 30],
    [249, 117, 29],
    [248, 114, 28],
    [247, 111, 26],
    [246, 108, 25],
    [245, 105, 24],
    [244, 102, 23],
    [243, 99, 21],
    [242, 96, 20],
    [241, 93, 19],
    [240, 91, 18],
    [239, 88, 17],
    [237, 85, 16],
    [236, 83, 15],
    [235, 80, 14],
    [234, 78, 13],
    [232, 75, 12],
    [231, 73, 12],
    [229, 71, 11],
    [228, 69, 10],
    [226, 67, 10],
    [225, 65, 9],
    [223, 63, 8],
    [221, 61, 8],
    [220, 59, 7],
    [218, 57, 7],
    [216, 55, 6],
    [214, 53, 6],
    [212, 51, 5],
    [210, 49, 5],
    [208, 47, 5],
    [206, 45, 4],
    [204, 43, 4],
    [202, 42, 4],
    [200, 40, 3],
    [197, 38, 3],
    [195, 37, 3],
    [193, 35, 2],
    [190, 33, 2],
    [188, 32, 2],
    [185, 30, 2],
    [183, 29, 2],
    [180, 27, 1],
    [178, 26, 1],
    [175, 24, 1],
    [172, 23, 1],
    [169, 22, 1],
    [167, 20, 1],
    [164, 19, 1],
    [161, 18, 1],
    [158, 16, 1],
    [155, 15, 1],
    [152, 14, 1],
    [149, 13, 1],
    [146, 11, 1],
    [142, 10, 1],
    [139, 9, 2],
    [136, 8, 2],
    [133, 7, 2],
    [129, 6, 2],
    [126, 5, 2],
    [122, 4, 3],
];

/// CoolWarm control points (Moreland, 33 samples of `CoolWarmFloat33.csv`).
const COOL_WARM: [(f64, [f64; 3]); 33] = [
    (0.0, [0.2298057, 0.298717966, 0.753683153]),
    (0.03125, [0.26623388, 0.353094838, 0.801466763]),
    (0.0625, [0.30386891, 0.406535296, 0.84495867]),
    (0.09375, [0.342804478, 0.458757618, 0.883725899]),
    (0.125, [0.38301334, 0.50941904, 0.917387822]),
    (0.15625, [0.424369608, 0.558148092, 0.945619588]),
    (0.1875, [0.46666708, 0.604562568, 0.968154911]),
    (0.21875, [0.509635204, 0.648280772, 0.98478814]),
    (0.25, [0.552953156, 0.688929332, 0.995375608]),
    (0.28125, [0.596262162, 0.726149107, 0.999836203]),
    (0.3125, [0.639176211, 0.759599947, 0.998151185]),
    (0.34375, [0.681291281, 0.788964712, 0.990363227]),
    (0.375, [0.722193294, 0.813952739, 0.976574709]),
    (0.40625, [0.761464949, 0.834302879, 0.956945269]),
    (0.4375, [0.798691636, 0.849786142, 0.931688648]),
    (0.46875, [0.833466556, 0.860207984, 0.901068838]),
    (0.5, [0.865395197, 0.86541021, 0.865395561]),
    (0.53125, [0.897787179, 0.848937047, 0.820880546]),
    (0.5625, [0.924127593, 0.827384882, 0.774508472]),
    (0.59375, [0.944468518, 0.800927443, 0.726736146]),
    (0.625, [0.958852946, 0.769767752, 0.678007945]),
    (0.65625, [0.96732803, 0.734132809, 0.628751763]),
    (0.6875, [0.969954137, 0.694266682, 0.579375448]),
    (0.71875, [0.966811177, 0.650421156, 0.530263762]),
    (0.75, [0.958003065, 0.602842431, 0.481775914]),
    (0.78125, [0.943660866, 0.551750968, 0.434243684]),
    (0.8125, [0.923944917, 0.49730856, 0.387970225]),
    (0.84375, [0.89904617, 0.439559467, 0.343229596]),
    (0.875, [0.869186849, 0.378313092, 0.300267182]),
    (0.90625, [0.834620542, 0.312874446, 0.259301199]),
    (0.9375, [0.795631745, 0.24128379, 0.220525627]),
    (0.96875, [0.752534934, 0.157246067, 0.184115123]),
    (1.0, [0.705673158, 0.01555616, 0.150232812]),
];

/// Degree-7 minimax polynomial coefficients (highest degree first) fitting
/// each Viridis sRGB channel (betaveros fit of the canonical 256-entry table).
const VIRIDIS_R: [f64; 8] = [
    42.3473, -148.6685, 194.9250, -119.0426, 37.8497, -7.2161, 0.5286, 0.2707,
];
const VIRIDIS_G: [f64; 8] = [
    4.8916, -12.2295, 9.1748, -1.3875, -0.2732, -0.7410, 1.4669, 0.0041,
];
const VIRIDIS_B: [f64; 8] = [
    22.6620, -56.3548, 54.0592, -29.8980, 13.5239, -6.0311, 1.8471, 0.3253,
];

/// A named color map (contracts §12.6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Colormap {
    /// matplotlib Viridis (polynomial approximation).
    Viridis,
    /// Google Turbo (256-entry look-up table).
    Turbo,
    /// Moreland diverging blue-white-red.
    CoolWarm,
    /// Plain grayscale ramp.
    Grayscale,
}

impl Colormap {
    /// Samples the colormap at `t` in [0, 1] (clamped), as sRGB bytes.
    ///
    /// `sample(0.0)` and `sample(1.0)` return the exact ramp endpoints.
    pub fn sample(&self, t: f32) -> [u8; 3] {
        // `f64::clamp` propagates NaN, so treat it as the low end explicitly.
        let t = match f64::from(t) {
            t if t.is_nan() => 0.0,
            t => t.clamp(0.0, 1.0),
        };
        match self {
            Colormap::Viridis => {
                let channel = |c: &[f64; 8]| {
                    // Horner evaluation, highest degree first.
                    let mut v = 0.0;
                    for &coefficient in c {
                        v = v * t + coefficient;
                    }
                    to_byte(v)
                };
                [
                    channel(&VIRIDIS_R),
                    channel(&VIRIDIS_G),
                    channel(&VIRIDIS_B),
                ]
            }
            Colormap::Turbo => {
                let index = (t * 255.0).round();
                TURBO[index as usize]
            }
            Colormap::CoolWarm => {
                // Piecewise-linear interpolation between control points.
                let upper = COOL_WARM
                    .iter()
                    .position(|&(s, _)| t <= s)
                    .unwrap_or(COOL_WARM.len() - 1)
                    .max(1);
                let (s0, c0) = COOL_WARM[upper - 1];
                let (s1, c1) = COOL_WARM[upper];
                let f = if s1 > s0 { (t - s0) / (s1 - s0) } else { 0.0 };
                std::array::from_fn(|i| to_byte(c0[i] + f * (c1[i] - c0[i])))
            }
            Colormap::Grayscale => {
                let g = to_byte(t);
                [g, g, g]
            }
        }
    }

    /// All colormaps in canonical order.
    pub fn all() -> &'static [Colormap] {
        &[
            Colormap::Viridis,
            Colormap::Turbo,
            Colormap::CoolWarm,
            Colormap::Grayscale,
        ]
    }
}

/// Converts an sRGB scalar in [0, 1] to a byte (clamped, rounded half away
/// from zero).
fn to_byte(v: f64) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

/// Maps a value range onto a [`Colormap`] (contracts §12.6).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColorScale {
    /// Value mapped to the low end of the colormap.
    pub min: f64,
    /// Value mapped to the high end of the colormap.
    pub max: f64,
    /// The colormap to sample.
    pub colormap: Colormap,
    /// Optional discrete banding: when set to `b >= 2`, `t` is quantized to
    /// `b` band edges (`floor(t·b)/(b−1)`); `b <= 1` is treated as continuous.
    pub bands: Option<u32>,
}

impl ColorScale {
    /// Colors `v`: clamped to `[min, max]`, normalized to `t` in [0, 1]
    /// (optionally quantized into `bands`), then sampled from the colormap.
    ///
    /// A degenerate range (`max <= min`) maps everything to the low end.
    pub fn color(&self, v: f64) -> [u8; 3] {
        let span = self.max - self.min;
        let t = if span > 0.0 {
            ((v - self.min) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let t = match self.bands {
            Some(bands) if bands >= 2 => {
                let b = f64::from(bands);
                (b * t).floor() / (b - 1.0)
            }
            _ => t,
        };
        self.colormap.sample(t as f32)
    }

    /// Returns `n + 1` "nice" tick values spanning `[min, max]`: evenly
    /// spaced, with interior values rounded to a 1-2-5-style decimal
    /// precision derived from the step size, and the endpoints exact.
    ///
    /// `n == 0` yields `[min]`; a degenerate range yields `n + 1` copies of
    /// `min`.
    pub fn ticks(&self, n: usize) -> Vec<f64> {
        let span = self.max - self.min;
        if n == 0 {
            return vec![self.min];
        }
        if span.is_nan() || span <= 0.0 {
            return vec![self.min; n + 1];
        }
        let step = nice_step(span / n as f64);
        // Enough decimals to keep the rounded values distinct and monotonic:
        // the step's own precision, plus room for the actual spacing.
        let step_decimals = (-step.log10().floor()).max(0.0);
        let spacing_decimals = (2.0 * n as f64 / span).log10().ceil().max(0.0);
        let decimals = step_decimals.max(spacing_decimals) as usize;
        let factor = 10_f64.powi(decimals as i32);
        (0..=n)
            .map(|i| {
                if i == 0 {
                    self.min
                } else if i == n {
                    self.max
                } else {
                    let v = self.min + span * i as f64 / n as f64;
                    (v * factor).round() / factor
                }
            })
            .collect()
    }
}

/// Rounds a raw step size to the nearest value of the 1-2-5 ladder
/// `{1, 2, 5} × 10^k`.
fn nice_step(raw: f64) -> f64 {
    if raw.is_nan() || raw <= 0.0 {
        return 1.0;
    }
    let magnitude = 10_f64.powi(raw.log10().floor() as i32);
    let norm = raw / magnitude;
    let mantissa = if norm < 1.5 {
        1.0
    } else if norm < 3.5 {
        2.0
    } else if norm < 7.5 {
        5.0
    } else {
        10.0
    };
    mantissa * magnitude
}

#[cfg(test)]
mod tests {
    use approx::assert_abs_diff_eq;

    use super::*;

    /// Maximum per-channel change between consecutive samples on [0, 1].
    fn max_step(colormap: Colormap) -> i32 {
        let steps = 255;
        (0..steps)
            .map(|i| {
                let a = colormap.sample(i as f32 / steps as f32);
                let b = colormap.sample((i + 1) as f32 / steps as f32);
                b.iter()
                    .zip(a)
                    .map(|(x, y)| (i32::from(*x) - i32::from(y)).abs())
                    .max()
                    .unwrap_or(0)
            })
            .max()
            .unwrap_or(0)
    }

    #[test]
    fn viridis_endpoints_match_canonical_values() {
        // Canonical matplotlib endpoints: (68, 1, 84) and (253, 231, 37).
        let low = Colormap::Viridis.sample(0.0);
        assert!(
            low.iter()
                .zip([68u8, 1, 84])
                .all(|(a, b)| a.abs_diff(b) <= 3)
        );
        let high = Colormap::Viridis.sample(1.0);
        assert!(
            high.iter()
                .zip([253u8, 231, 37])
                .all(|(a, b)| a.abs_diff(b) <= 3)
        );

        // Midpoint of the canonical table is (33, 144, 140).
        let mid = Colormap::Viridis.sample(0.5);
        assert!(
            mid.iter()
                .zip([33u8, 144, 140])
                .all(|(a, b)| a.abs_diff(b) <= 4)
        );
    }

    #[test]
    fn turbo_sample_matches_committed_table() {
        for (i, expected) in TURBO.iter().enumerate() {
            let t = i as f32 / 255.0;
            assert_eq!(Colormap::Turbo.sample(t), *expected, "t = {t}");
        }
    }

    #[test]
    fn turbo_table_endpoints_match_published_floats() {
        // Published float table (turbo_colormap.c), first and last entries:
        // [0.18995, 0.07176, 0.23217] and [0.47960, 0.01583, 0.01055].
        let first = [0.18995_f64, 0.07176, 0.23217].map(|v| (v * 255.0).round() as u8);
        let last = [0.47960_f64, 0.01583, 0.01055].map(|v| (v * 255.0).round() as u8);
        assert_eq!(TURBO[0], first);
        assert_eq!(TURBO[255], last);
        assert_eq!(Colormap::Turbo.sample(0.0), [48, 18, 59]);
        assert_eq!(Colormap::Turbo.sample(1.0), [122, 4, 3]);
    }

    #[test]
    fn coolwarm_is_blue_white_red_with_neutral_grey_middle() {
        assert_eq!(Colormap::CoolWarm.sample(0.0), [59, 76, 192]);
        assert_eq!(Colormap::CoolWarm.sample(1.0), [180, 4, 38]);
        let mid = Colormap::CoolWarm.sample(0.5);
        assert!(
            mid.iter().all(|c| c.abs_diff(mid[0]) <= 1),
            "not neutral: {mid:?}"
        );
        assert_eq!(mid[0], 221);
    }

    #[test]
    fn grayscale_is_linear() {
        for i in 0..=255 {
            let g = Colormap::Grayscale.sample(i as f32 / 255.0);
            assert_eq!(g, [i as u8; 3]);
        }
    }

    #[test]
    fn channels_change_smoothly() {
        // The Turbo table itself jumps up to 8 between adjacent entries; allow
        // interpolation slack on top of that.
        for &colormap in Colormap::all() {
            assert!(max_step(colormap) <= 16, "{colormap:?} is not smooth");
        }
    }

    #[test]
    fn viridis_channels_are_monotone() {
        // Red and green of viridis increase monotonically; blue is unimodal.
        let steps = 255;
        for i in 0..steps {
            let a = Colormap::Viridis.sample(i as f32 / steps as f32);
            let b = Colormap::Viridis.sample((i + 1) as f32 / steps as f32);
            let (a, b) = (a.map(i32::from), b.map(i32::from));
            assert!(
                b[0] + 1 >= a[0] && b[1] + 1 >= a[1],
                "dip at step {i}: {a:?} -> {b:?}"
            );
        }
    }

    #[test]
    fn sample_clamps_out_of_range_t() {
        for &colormap in Colormap::all() {
            assert_eq!(colormap.sample(-1.0), colormap.sample(0.0));
            assert_eq!(colormap.sample(2.0), colormap.sample(1.0));
            assert_eq!(colormap.sample(f32::NAN), colormap.sample(0.0));
        }
    }

    #[test]
    fn all_lists_every_variant() {
        assert_eq!(Colormap::all().len(), 4);
        assert!(Colormap::all().contains(&Colormap::Viridis));
        assert!(Colormap::all().contains(&Colormap::Turbo));
        assert!(Colormap::all().contains(&Colormap::CoolWarm));
        assert!(Colormap::all().contains(&Colormap::Grayscale));
    }

    #[test]
    fn colorscale_maps_and_clamps() {
        let scale = ColorScale {
            min: 0.0,
            max: 100.0,
            colormap: Colormap::Grayscale,
            bands: None,
        };
        assert_eq!(scale.color(0.0), [0, 0, 0]);
        assert_eq!(scale.color(100.0), [255, 255, 255]);
        assert_eq!(scale.color(50.0), [128, 128, 128]);
        assert_eq!(scale.color(-10.0), [0, 0, 0]);
        assert_eq!(scale.color(110.0), [255, 255, 255]);
    }

    #[test]
    fn colorscale_bands_quantize() {
        let scale = ColorScale {
            min: 0.0,
            max: 1.0,
            colormap: Colormap::Grayscale,
            bands: Some(4),
        };
        // Band edges at t = 0, 1/3, 2/3, 1 (grey values 0, 85, 170, 255).
        assert_eq!(scale.color(0.2), scale.color(0.0));
        assert_eq!(scale.color(0.4), scale.color(1.0 / 3.0));
        assert_eq!(scale.color(0.7), scale.color(2.0 / 3.0));
        assert_eq!(scale.color(1.0), [255, 255, 255]);
    }

    #[test]
    fn colorscale_degenerate_range_maps_to_low_end() {
        let scale = ColorScale {
            min: 1.0,
            max: 1.0,
            colormap: Colormap::Grayscale,
            bands: None,
        };
        assert_eq!(scale.color(0.0), [0, 0, 0]);
        assert_eq!(scale.color(5.0), [0, 0, 0]);
    }

    #[test]
    fn ticks_span_the_range_with_n_plus_one_values() {
        for &(min, max) in &[(0.0, 1.0), (-2.5, 3.7), (1200.0, 1250.0), (1e-4, 2e-4)] {
            for n in 1..=8usize {
                let scale = ColorScale {
                    min,
                    max,
                    colormap: Colormap::Viridis,
                    bands: None,
                };
                let ticks = scale.ticks(n);
                assert_eq!(ticks.len(), n + 1, "n = {n}, range [{min}, {max}]");
                assert_abs_diff_eq!(ticks[0], min, epsilon = 1e-12);
                assert_abs_diff_eq!(ticks[n], max, epsilon = 1e-12);
                for pair in ticks.windows(2) {
                    assert!(pair[0] < pair[1], "not increasing: {ticks:?}");
                }
            }
        }
    }

    #[test]
    fn ticks_round_to_nice_values() {
        let scale = ColorScale {
            min: 0.0,
            max: 1.0,
            colormap: Colormap::Viridis,
            bands: None,
        };
        // Raw step 0.25 rounds to the 2-of-1-2-5 ladder step 0.2 (decimals 1),
        // so interior values land on one decimal.
        let ticks = scale.ticks(4);
        assert_abs_diff_eq!(
            ticks.as_slice(),
            [0.0, 0.3, 0.5, 0.8, 1.0].as_slice(),
            epsilon = 1e-9
        );
    }

    #[test]
    fn ticks_handle_trivial_inputs() {
        let scale = ColorScale {
            min: 2.0,
            max: 2.0,
            colormap: Colormap::Viridis,
            bands: None,
        };
        assert_eq!(scale.ticks(3), vec![2.0; 4]);
        assert_eq!(scale.ticks(0), vec![2.0]);
        let ramp = ColorScale {
            min: 0.0,
            max: 1.0,
            colormap: Colormap::Viridis,
            bands: None,
        };
        assert_eq!(ramp.ticks(0), vec![0.0]);
    }

    #[test]
    fn colormap_serializes_round_trip() {
        let value = serde_json::to_string(&Colormap::CoolWarm).expect("serialize");
        assert_eq!(value, "\"CoolWarm\"");
        let back: Colormap = serde_json::from_str(&value).expect("deserialize");
        assert_eq!(back, Colormap::CoolWarm);
    }
}
