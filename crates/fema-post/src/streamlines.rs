//! Streamline integration through nodal vector fields — task M4-21.
//!
//! [`integrate`] traces streamlines through a nodal [`Vec3`] field (CFD
//! velocity [m/s], heat flux [W/m²], …) on a quadratic Tet10 mesh
//! (contracts §2.2); [`integrate_unstructured`] does the same on the linear
//! [`UnstructuredMesh`] used for CFD results (contracts §12.1). Both share
//! the RK2 midpoint integrator behind the [`VelField`] trait.
//!
//! # Algorithm
//!
//! From the current point `p` with velocity `v(p)` a step of length
//! `h = step_rel · (local element size)` is taken along the velocity using
//! the **RK2 midpoint** rule in the isoparametric domain: the direction is
//! re-evaluated at the midpoint `p + h/2 · v(p)/|v(p)|`. Steps are
//! arc-length steps (`h` is a length, not a time), so `step_rel` is a
//! dimensionless resolution control relative to the local mesh size.
//! Integration stops when
//!
//! * the next step would leave the domain — the exit point is refined by
//!   bisection along the last chord ([`EXIT_BISECTION_STEPS`] iterations),
//!   which makes the final point step-size independent to far below 1e-6;
//! * the speed drops below [`STAGNATION_EPS_REL`] · ‖v‖_max (stagnation);
//! * `max_steps` is reached;
//! * the trajectory returns to an already-visited cell that is not the
//!   current one — a closed loop: the polyline is capped and marked with
//!   [`Streamline::closed`].
//!
//! `both_directions = true` additionally integrates **backwards** (velocity
//! negated) from the seed and prepends the reversed backward polyline
//! (the duplicated seed point is dropped). If the forward part already
//! closed a loop, the backward pass is skipped: it would only retrace the
//! loop.
//!
//! # Field implementations
//!
//! * [`Tet10VelField`] — exact isoparametric interpolation of the nodal
//!   field inside the located tet. Point location uses the M3-10
//!   [`crate::locate::PointLocator`]; the previously located tet is passed
//!   back as a locality hint through [`VelField::sample_hinted`] (the
//!   additive "last tet cache" hooks of task M4-21 — stateless, so the
//!   locator stays `Send + Sync`). Element size = longest corner edge of
//!   the current tet.
//! * [`UnstructuredVelField`] — v1 visualization approximation for the
//!   linear cells of contracts §2.3 (tet4/hex8/wedge6/pyramid5/…): the
//!   velocity of the **nearest mesh point** is used, found with a uniform
//!   grid over the points and an expanding-ring search. No cell geometry is
//!   evaluated, so the sampled field is piecewise constant on the Voronoi
//!   cells of the point cloud and the integration domain is the points'
//!   bounding box rather than the exact cell boundaries. Accurate enough
//!   for streamline visualization; the characteristic element size is the
//!   point-cloud bounding-box diagonal / 50.
//!
//! Seeds outside the domain produce an **empty** streamline (no error). A
//! velocity slice shorter than the node/point count makes samples that
//! reference the missing entries behave as outside the domain.

use std::collections::HashSet;

use fema_core::ids::Vec3;
use fema_core::math::{Aabb, add, dot, norm, normalize, scale, sub};
use fema_core::mesh::Mesh;
use serde::{Deserialize, Serialize};

use crate::locate::PointLocator;
use crate::results::UnstructuredMesh;

/// Stagnation threshold relative to the peak speed: integration stops when
/// the speed falls below `STAGNATION_EPS_REL · ‖v‖_max`.
pub const STAGNATION_EPS_REL: f64 = 1e-6;

/// Bisection iterations used to refine the point where a streamline leaves
/// the domain (the bracket shrinks by 2⁻⁶⁰, far below any visualization
/// tolerance).
const EXIT_BISECTION_STEPS: u32 = 60;

/// Grid density for the nearest-point grid of [`UnstructuredVelField`]
/// (mirrors `locate.rs`): the cell size is the point-cloud diagonal divided
/// by this number.
const GRID_TARGET_CELLS_PER_DIAGONAL: f64 = 64.0;

/// Upper bound on grid divisions per axis of the nearest-point grid (guards
/// degenerate / flat boxes; mirrors `locate.rs`).
const GRID_MAX_CELLS_PER_AXIS: u32 = 64;

/// Settings for streamline integration (task M4-21; the GUI keeps its own
/// `StreamlineSettings`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StreamlineSettingsPost {
    /// Hard cap on RK2 steps per direction; the streamline is truncated
    /// (without [`Streamline::closed`]) when the cap is reached.
    pub max_steps: usize,
    /// Step length `h` as a fraction of the local element size (dimensionless).
    /// `≤ 0` stops after the seed point.
    pub step_rel: f64,
    /// Also integrate backwards from the seed and prepend the reversed
    /// backward polyline.
    pub both_directions: bool,
}

impl Default for StreamlineSettingsPost {
    fn default() -> Self {
        Self {
            max_steps: 1000,
            step_rel: 0.3,
            both_directions: false,
        }
    }
}

/// One integrated streamline: polyline points with per-point values.
///
/// `values[i]` is the velocity magnitude [m/s] at `points[i]`, intended for
/// coloring; a color scalar (e.g. pressure) is mapped by the caller.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Streamline {
    /// Polyline points [m], in integration order (seed first, unless both
    /// directions merged a longer upstream part in front of it).
    pub points: Vec<Vec3>,
    /// Velocity magnitude [m/s] at each point (same length as [`Streamline::points`]).
    pub values: Vec<f64>,
    /// `true` when the trajectory returned to an already-visited cell
    /// (closed loop) and was capped there. Additive field, omitted from
    /// serialization when false.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub closed: bool,
}

/// One sampled state of a velocity field along a streamline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelSample {
    /// Velocity at the sample point [m/s].
    pub velocity: Vec3,
    /// Identifier of the containing cell, used for closed-loop detection.
    /// For [`Tet10VelField`] this is the tet index, for
    /// [`UnstructuredVelField`] the nearest point id.
    pub cell: u64,
    /// Local characteristic element size [m] used for the step length.
    pub size: f64,
}

/// A velocity field streamlines can be integrated through (task M4-21).
///
/// Implementations are provided for the Tet10 mesh of contracts §2.2
/// ([`Tet10VelField`]) and for the linear unstructured CFD mesh of
/// contracts §12.1 ([`UnstructuredVelField`]); custom fields (e.g. an
/// analytic test field) can implement this trait directly.
pub trait VelField {
    /// Samples the field at `p` [m], with the cell id returned by the
    /// previous sample on the same trajectory as a locality `hint` (the
    /// Tet10 implementation tests that tet first; other implementations may
    /// ignore it). Returns `None` when `p` is outside the field's domain.
    fn sample_hinted(&self, p: Vec3, hint: Option<u64>) -> Option<VelSample>;

    /// Convenience wrapper for [`VelField::sample_hinted`] without a hint.
    fn sample(&self, p: Vec3) -> Option<VelSample> {
        self.sample_hinted(p, None)
    }

    /// Peak speed ‖v‖_max [m/s] over the field's nodal values; non-finite
    /// values are ignored. Used for the relative stagnation threshold.
    fn peak_speed(&self) -> f64;
}

/// Nodal [`Vec3`] velocity field on a quadratic Tet10 mesh, sampled by exact
/// isoparametric interpolation inside the located tet (M3-10 point locator).
pub struct Tet10VelField<'a> {
    mesh: &'a Mesh,
    /// Nodal velocity [m/s], indexed by node id.
    velocity: &'a [Vec3],
    locator: PointLocator,
    /// Mesh AABB diagonal [m] (fallback length scale for degenerate tets).
    diag: f64,
}

impl<'a> Tet10VelField<'a> {
    /// Builds the field over `mesh`; `velocity` is the nodal field [m/s]
    /// (length = node count; shorter slices make the missing nodes sample
    /// as outside the domain).
    #[must_use]
    pub fn new(mesh: &'a Mesh, velocity: &'a [Vec3]) -> Self {
        let diag = mesh.bbox().diagonal();
        Self {
            mesh,
            velocity,
            locator: PointLocator::new(mesh),
            diag,
        }
    }
}

impl VelField for Tet10VelField<'_> {
    fn sample_hinted(&self, p: Vec3, hint: Option<u64>) -> Option<VelSample> {
        let hint = hint.and_then(|c| u32::try_from(c).ok());
        let hit =
            self.locator
                .locate_from(self.mesh, p, PointLocator::default_tol(self.mesh), hint)?;
        let conn = self.mesh.tets.get(hit.tet as usize)?;

        // Exact isoparametric interpolation of the nodal vector field.
        let mut velocity = [0.0; 3];
        for (&weight, &node) in hit.weights.iter().zip(conn) {
            let nodal = *self.velocity.get(node as usize)?;
            velocity = add(velocity, scale(nodal, weight));
        }

        // Step length scale: longest corner edge of the current tet; a
        // degenerate tet falls back to 1 % of the mesh diagonal so that the
        // integrator can still make progress.
        let corners: [Vec3; 4] = std::array::from_fn(|i| self.mesh.nodes[conn[i] as usize]);
        let mut size = 0.0_f64;
        for (a, b) in [(0usize, 1usize), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
            size = size.max(norm(sub(corners[a], corners[b])));
        }
        if !size.is_finite() || size <= 0.0 {
            size = 0.01 * self.diag;
        }

        Some(VelSample {
            velocity,
            cell: u64::from(hit.tet),
            size,
        })
    }

    fn peak_speed(&self) -> f64 {
        max_magnitude(self.velocity)
    }
}

/// Nodal [`Vec3`] velocity field on an [`UnstructuredMesh`] (contracts
/// §12.1), sampled by nearest-point lookup (v1 visualization approximation,
/// see the [module documentation](self)).
pub struct UnstructuredVelField<'a> {
    points: &'a [Vec3],
    /// Nodal velocity [m/s], indexed by point id.
    velocity: &'a [Vec3],
    grid: PointGrid,
    /// Domain of the approximation: the points' bounding box.
    bbox: Aabb,
    /// Containment slack for [`Aabb::contains`].
    tol: f64,
    /// Characteristic element size [m] (bbox diagonal / 50).
    size: f64,
}

impl<'a> UnstructuredVelField<'a> {
    /// Builds the field over `mesh`; `velocity` is the point data [m/s]
    /// (length = point count; shorter slices make the missing points sample
    /// as outside the domain).
    #[must_use]
    pub fn new(mesh: &'a UnstructuredMesh, velocity: &'a [Vec3]) -> Self {
        let bbox = Aabb::from_points(&mesh.points[..]);
        let diagonal = bbox.diagonal();
        let size = if diagonal.is_finite() && diagonal > 0.0 {
            diagonal / 50.0
        } else {
            1.0
        };
        Self {
            points: &mesh.points,
            velocity,
            grid: PointGrid::new(&mesh.points),
            bbox,
            tol: 1e-9 * diagonal,
            size,
        }
    }
}

impl VelField for UnstructuredVelField<'_> {
    fn sample_hinted(&self, p: Vec3, _hint: Option<u64>) -> Option<VelSample> {
        // The approximation's domain is the point-cloud bounding box.
        if !self.bbox.contains(p, self.tol) {
            return None;
        }
        let node = self.grid.nearest(self.points, p)?;
        let velocity = *self.velocity.get(node as usize)?;
        Some(VelSample {
            velocity,
            cell: u64::from(node),
            size: self.size,
        })
    }

    fn peak_speed(&self) -> f64 {
        max_magnitude(self.velocity)
    }
}

/// Peak speed over a nodal field: max |v|, ignoring non-finite values.
fn max_magnitude(velocity: &[Vec3]) -> f64 {
    velocity.iter().map(|&v| norm(v)).fold(0.0, f64::max)
}

/// Uniform grid over points for nearest-point queries (local copy of the
/// grid structure of `locate.rs`, specialized to point ids instead of tets).
struct PointGrid {
    /// Lower corner of the point-cloud AABB (grid origin).
    origin: Vec3,
    /// Uniform cell edge length.
    h: f64,
    /// Cell counts per axis (each in `1..=GRID_MAX_CELLS_PER_AXIS`).
    n: [u32; 3],
    /// Point ids per cell, row-major over (x, y, z).
    cells: Vec<Vec<u32>>,
}

impl PointGrid {
    /// Indexes `points` into a uniform grid over their bounding box.
    fn new(points: &[Vec3]) -> Self {
        if points.is_empty() {
            return Self {
                origin: [0.0; 3],
                h: 1.0,
                n: [1, 1, 1],
                cells: vec![Vec::new()],
            };
        }

        let bbox = Aabb::from_points(points);
        let diagonal = bbox.diagonal();
        let h = if diagonal.is_finite() && diagonal > 0.0 {
            diagonal / GRID_TARGET_CELLS_PER_DIAGONAL
        } else {
            1.0
        };
        let size = bbox.size();
        let n: [u32; 3] = std::array::from_fn(|a| {
            ((size[a] / h).ceil() as u32).clamp(1, GRID_MAX_CELLS_PER_AXIS)
        });

        let mut cells = vec![Vec::new(); n[0] as usize * n[1] as usize * n[2] as usize];
        for (i, &point) in points.iter().enumerate() {
            let c: [u32; 3] = std::array::from_fn(|a| {
                (((point[a] - bbox.min[a]) / h).floor() as u32).min(n[a] - 1)
            });
            let idx =
                (c[0] as usize * n[1] as usize + c[1] as usize) * n[2] as usize + c[2] as usize;
            cells[idx].push(i as u32);
        }

        Self {
            origin: bbox.min,
            h,
            n,
            cells,
        }
    }

    /// Nearest point to `p` (Euclidean, lowest id wins ties), or `None` for
    /// an empty point set. Expanding-ring grid search: shells around the
    /// cell of `p` are scanned until the best distance can no longer be
    /// improved from further shells.
    fn nearest(&self, points: &[Vec3], p: Vec3) -> Option<u32> {
        if points.is_empty() {
            return None;
        }

        let base: [i64; 3] = std::array::from_fn(|a| {
            let c = (((p[a] - self.origin[a]) / self.h).floor() as u32).min(self.n[a] - 1);
            i64::from(c)
        });
        let shell_max = (0..3)
            .map(|a| (i64::from(self.n[a]) - 1 - base[a]).max(base[a]))
            .max()
            .unwrap_or(0);

        let mut best: Option<(u32, f64)> = None;
        for shell in 0..=shell_max {
            // No cell at Chebyshev offset ≥ shell can beat the current best:
            // its points are at least (shell − 1)·h away.
            if shell >= 1
                && let Some((_, best_d2)) = best
                && (shell - 1) as f64 * self.h >= best_d2.sqrt()
            {
                break;
            }
            for cx in (base[0] - shell)..=(base[0] + shell) {
                if cx < 0 || cx >= i64::from(self.n[0]) {
                    continue;
                }
                for cy in (base[1] - shell)..=(base[1] + shell) {
                    if cy < 0 || cy >= i64::from(self.n[1]) {
                        continue;
                    }
                    for cz in (base[2] - shell)..=(base[2] + shell) {
                        if cz < 0 || cz >= i64::from(self.n[2]) {
                            continue;
                        }
                        let chebyshev = (cx - base[0])
                            .abs()
                            .max((cy - base[1]).abs())
                            .max((cz - base[2]).abs());
                        if chebyshev != shell {
                            continue;
                        }
                        let idx = (cx as usize * self.n[1] as usize + cy as usize)
                            * self.n[2] as usize
                            + cz as usize;
                        for &node in &self.cells[idx] {
                            let d = sub(points[node as usize], p);
                            let d2 = dot(d, d);
                            // Strictly closer wins; exact ties keep the
                            // lowest id (same rule as locate.rs).
                            let better = match best {
                                None => true,
                                Some((id, best_d2)) => d2 < best_d2 || (d2 == best_d2 && node < id),
                            };
                            if better {
                                best = Some((node, d2));
                            }
                        }
                    }
                }
            }
        }
        best.map(|(id, _)| id)
    }
}

/// Integrates streamlines through the nodal `velocity` field [m/s] of the
/// Tet10 `mesh` (contracts §2.2), one output per seed.
///
/// Seeds outside the mesh yield empty streamlines. See the
/// [module documentation](self) for the algorithm and its termination
/// criteria.
#[must_use]
pub fn integrate(
    mesh: &Mesh,
    velocity: &[Vec3],
    seeds: &[Vec3],
    opts: &StreamlineSettingsPost,
) -> Vec<Streamline> {
    let field = Tet10VelField::new(mesh, velocity);
    integrate_with(&field, seeds, opts)
}

/// Integrates streamlines through the point-data `velocity` field [m/s] of
/// the linear `mesh` (contracts §12.1), one output per seed.
///
/// Uses the nearest-point approximation of [`UnstructuredVelField`] — see
/// the [module documentation](self).
#[must_use]
pub fn integrate_unstructured(
    mesh: &UnstructuredMesh,
    velocity: &[Vec3],
    seeds: &[Vec3],
    opts: &StreamlineSettingsPost,
) -> Vec<Streamline> {
    let field = UnstructuredVelField::new(mesh, velocity);
    integrate_with(&field, seeds, opts)
}

/// Integrates streamlines through an arbitrary [`VelField`], one output per
/// seed (shared core of [`integrate`] and [`integrate_unstructured`]).
#[must_use]
pub fn integrate_with(
    field: &dyn VelField,
    seeds: &[Vec3],
    opts: &StreamlineSettingsPost,
) -> Vec<Streamline> {
    let vmax = field.peak_speed();
    if !vmax.is_finite() || vmax <= 0.0 {
        // No motion anywhere: every streamline is empty.
        return seeds.iter().map(|_| Streamline::default()).collect();
    }

    let streamlines: Vec<Streamline> = seeds
        .iter()
        .map(|&seed| {
            let forward = integrate_one(field, seed, opts, vmax, 1.0);
            if !opts.both_directions || forward.closed || forward.points.is_empty() {
                return forward;
            }
            let backward = integrate_one(field, seed, opts, vmax, -1.0);
            merge_forward_backward(forward, backward)
        })
        .collect();

    let non_empty = streamlines.iter().filter(|s| !s.points.is_empty()).count();
    tracing::debug!(
        seeds = seeds.len(),
        non_empty,
        "streamline integration finished"
    );
    streamlines
}

/// Prepends the reversed backward polyline (ending at the seed) to the
/// forward polyline, dropping the duplicated seed point.
fn merge_forward_backward(forward: Streamline, backward: Streamline) -> Streamline {
    if backward.points.is_empty() {
        return forward;
    }
    let mut points = backward.points;
    points.reverse();
    let mut values = backward.values;
    values.reverse();
    // backward always starts at the seed, so after reversing its last point
    // is the seed — exactly forward.points[0], which is dropped here.
    points.extend_from_slice(&forward.points[1..]);
    values.extend_from_slice(&forward.values[1..]);
    Streamline {
        points,
        values,
        closed: backward.closed,
    }
}

/// Integrates one streamline from `seed`, in the direction `sign`·v
/// (`sign = 1` forward, `−1` backward).
fn integrate_one(
    field: &dyn VelField,
    seed: Vec3,
    opts: &StreamlineSettingsPost,
    vmax: f64,
    sign: f64,
) -> Streamline {
    let mut points = Vec::new();
    let mut values = Vec::new();
    let mut closed = false;

    let Some(mut current) = field.sample_hinted(seed, None) else {
        return Streamline {
            points,
            values,
            closed,
        };
    };
    let mut magnitude = norm(current.velocity);
    if !magnitude.is_finite() || magnitude < STAGNATION_EPS_REL * vmax {
        // Stagnating (or non-finite) seed: nothing to trace.
        return Streamline {
            points,
            values,
            closed,
        };
    }

    let mut visited: HashSet<u64> = HashSet::new();
    visited.insert(current.cell);

    let mut p = seed;
    points.push(p);
    values.push(magnitude);

    for _ in 0..opts.max_steps {
        let Some(direction) = normalize(scale(current.velocity, sign)) else {
            break;
        };
        let h = opts.step_rel * current.size;
        if !h.is_finite() || h <= 0.0 {
            break;
        }

        // RK2 midpoint: re-evaluate the direction at the half step. If the
        // midpoint already left the domain, fall back to the start
        // direction (the outgoing step is refined by bisection below).
        let midpoint = add(p, scale(direction, 0.5 * h));
        let stepped = match field.sample_hinted(midpoint, Some(current.cell)) {
            Some(mid) => normalize(scale(mid.velocity, sign)).unwrap_or(direction),
            None => direction,
        };
        let next = add(p, scale(stepped, h));

        match field.sample_hinted(next, Some(current.cell)) {
            None => {
                // Leaves the domain: refine the exit point by bisection so
                // the final point is step-size independent.
                points.push(bisect_exit(field, p, next, Some(current.cell)));
                values.push(magnitude);
                break;
            }
            Some(sample) => {
                let looped = sample.cell != current.cell && !visited.insert(sample.cell);
                p = next;
                current = sample;
                magnitude = norm(current.velocity);
                points.push(p);
                values.push(magnitude);
                if looped {
                    // Returned to a previously visited cell: closed loop,
                    // cap and mark.
                    closed = true;
                    break;
                }
                if !magnitude.is_finite() || magnitude < STAGNATION_EPS_REL * vmax {
                    break;
                }
            }
        }
    }

    Streamline {
        points,
        values,
        closed,
    }
}

/// Bisects the chord `inside → outside` (the first sample of `inside` must
/// succeed, of `outside` must fail) down to [`EXIT_BISECTION_STEPS`]
/// iterations and returns the last inside point — the refined domain-exit
/// point.
fn bisect_exit(field: &dyn VelField, inside: Vec3, outside: Vec3, hint: Option<u64>) -> Vec3 {
    let mut lo = inside;
    let mut hi = outside;
    for _ in 0..EXIT_BISECTION_STEPS {
        let mid = scale(add(lo, hi), 0.5);
        if field.sample_hinted(mid, hint).is_some() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// Unit box Tet10 mesh with the given divisions (testkit M0-12).
    fn unit_box(divisions: [usize; 3]) -> Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Constant axial velocity field (1, 0, 0) [m/s] on every node.
    fn axial_velocity(mesh: &Mesh) -> Vec<Vec3> {
        vec![[1.0, 0.0, 0.0]; mesh.n_nodes()]
    }

    /// Swirl field v = (−y, x, 0)·r with r = √(x² + y²), evaluated at the
    /// nodes (rotation about the axis x = y = 0.5).
    fn swirl_velocity(mesh: &Mesh) -> Vec<Vec3> {
        mesh.nodes
            .iter()
            .map(|&x| {
                let r = (x[0] * x[0] + x[1] * x[1]).sqrt();
                [(-x[1]) * r, x[0] * r, 0.0]
            })
            .collect()
    }

    #[test]
    fn axial_flow_is_a_straight_x_line_exiting_at_the_far_end() {
        let mesh = unit_box([4, 4, 4]);
        let velocity = axial_velocity(&mesh);
        let seed = [0.1, 0.25, 0.7];

        // Two very different step sizes: the run with h = 0.5·(√3/4) needs
        // ~5 steps, the h/5 run ~25. RK2 is exact for the constant field,
        // so the paths must coincide and both must exit at x = 1 within
        // 1e-6 (exit bisection converges to ~1e-9 · mesh size).
        for step_rel in [0.5, 0.1] {
            let opts = StreamlineSettingsPost {
                max_steps: 200,
                step_rel,
                both_directions: false,
            };
            let lines = integrate(&mesh, &velocity, &[seed], &opts);
            assert_eq!(lines.len(), 1);
            let line = &lines[0];
            assert!(!line.closed);
            assert!(line.points.len() > 2, "streamline must have progressed");

            // Straight x-line: y and z are untouched exactly (the direction
            // is exactly (1, 0, 0), so only x coordinates ever change).
            for &p in &line.points {
                assert_relative_eq!(p[1], seed[1], epsilon = 1e-12);
                assert_relative_eq!(p[2], seed[2], epsilon = 1e-12);
            }
            // Monotone progression, exit at the far end.
            for w in line.points.windows(2) {
                assert!(w[0][0] < w[1][0], "x must strictly increase: {w:?}");
            }
            let exit = line.points.last().expect("non-empty streamline");
            assert_relative_eq!(exit[0], 1.0, epsilon = 1e-6);

            // Values are the velocity magnitude (1 m/s everywhere; the
            // weighted nodal sum reproduces it to fp round-off).
            for &v in &line.values {
                assert_relative_eq!(v, 1.0, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn axial_flow_exit_point_is_step_independent() {
        let mesh = unit_box([4, 4, 4]);
        let velocity = axial_velocity(&mesh);
        let seed = [0.05, 0.4, 0.6];

        let mut exits = Vec::new();
        for step_rel in [0.6, 0.31, 0.07, 0.013] {
            let opts = StreamlineSettingsPost {
                max_steps: 5000,
                step_rel,
                both_directions: false,
            };
            let line = &integrate(&mesh, &velocity, &[seed], &opts)[0];
            exits.push(line.points.last().expect("non-empty")[0]);
        }
        // All step sizes must find the same domain exit (x = 1) within 1e-6.
        for &x in &exits {
            assert_relative_eq!(x, 1.0, epsilon = 1e-6);
        }
    }

    #[test]
    fn closed_swirl_loop_is_detected_and_marked() {
        // Box centered on the origin so that the swirl field (−y, x, 0)·r —
        // rotation about the z axis through (0, 0) — circles the box center
        // and a full loop fits inside the mesh.
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [-1.0, -1.0, -1.0],
            max: [1.0, 1.0, 1.0],
            divisions: [4, 4, 4],
        });
        let velocity = swirl_velocity(&mesh);
        let seed = [0.3, 0.2, 0.5]; // radius √0.13 ≈ 0.36 around the z axis

        let opts = StreamlineSettingsPost {
            max_steps: 500,
            step_rel: 0.2,
            both_directions: false,
        };
        let line = &integrate(&mesh, &velocity, &[seed], &opts)[0];

        // The circular trajectory must be detected as a closed loop (capped
        // before the step cap) ...
        assert!(line.closed, "swirl streamline must be marked closed");
        assert!(
            line.points.len() < opts.max_steps + 2,
            "loop must cap before max_steps, got {} points",
            line.points.len()
        );
        // ... stay exactly in the seed plane (nodal v_z = 0 ⇒ u_z = 0), ...
        for &p in &line.points {
            assert_relative_eq!(p[2], seed[2], epsilon = 1e-12);
        }
        // ... and stay near the seed radius (the RK2 midpoint polygon drifts
        // outward only at O(h⁴) per step; bounded well below the box half
        // width 1 for the handful of loops traced here).
        for &p in &line.points {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(
                (0.25..0.55).contains(&r),
                "radius drifted out of bounds: {r} at {p:?}"
            );
        }
    }

    #[test]
    fn backward_integration_mirrors_forward_and_merges_at_the_seed() {
        let mesh = unit_box([4, 4, 4]);
        let velocity = axial_velocity(&mesh);
        let seed = [0.7, 0.5, 0.5];
        let opts = StreamlineSettingsPost {
            max_steps: 200,
            step_rel: 0.25,
            both_directions: false,
        };

        // Forward-only reference from the seed.
        let forward_only = &integrate(&mesh, &velocity, &[seed], &opts)[0];

        let mut both = opts;
        both.both_directions = true;
        let merged = &integrate(&mesh, &velocity, &[seed], &both)[0];

        // The forward part of the merged line is exactly the forward-only
        // polyline (same deterministic integration), so the merged line is
        // backward part + seed + forward tail.
        let tail = &merged.points[merged.points.len() - forward_only.points.len() + 1..];
        assert_eq!(tail.len(), forward_only.points.len() - 1);
        for (got, expected) in tail.iter().zip(&forward_only.points[1..]) {
            for axis in 0..3 {
                assert_relative_eq!(got[axis], expected[axis], epsilon = 1e-12);
            }
        }

        // The merged line runs from the x = 0 boundary through the seed to
        // the x = 1 boundary, strictly monotone in x.
        let first = merged.points.first().expect("non-empty");
        let last = merged.points.last().expect("non-empty");
        assert_relative_eq!(first[0], 0.0, epsilon = 1e-6);
        assert_relative_eq!(last[0], 1.0, epsilon = 1e-6);
        for w in merged.points.windows(2) {
            assert!(
                w[0][0] < w[1][0],
                "x must strictly increase through the merge: {w:?}"
            );
        }
        for &p in &merged.points {
            assert_relative_eq!(p[1], seed[1], epsilon = 1e-12);
            assert_relative_eq!(p[2], seed[2], epsilon = 1e-12);
        }

        // The seed appears exactly once (duplicate dropped at the merge).
        let seed_hits = merged
            .points
            .iter()
            .filter(|&&p| norm(sub(p, seed)) < 1e-9)
            .count();
        assert_eq!(
            seed_hits, 1,
            "seed must appear exactly once in the merged line"
        );
    }

    #[test]
    fn seed_outside_the_mesh_yields_an_empty_streamline() {
        let mesh = unit_box([2, 2, 2]);
        let velocity = axial_velocity(&mesh);

        for both in [false, true] {
            let opts = StreamlineSettingsPost {
                max_steps: 100,
                step_rel: 0.3,
                both_directions: both,
            };
            let lines = integrate(
                &mesh,
                &velocity,
                &[[2.0, 2.0, 2.0], [-0.5, 0.5, 0.5]],
                &opts,
            );
            assert_eq!(lines.len(), 2);
            for line in &lines {
                assert!(line.points.is_empty());
                assert!(line.values.is_empty());
                assert!(!line.closed);
            }
        }
    }

    #[test]
    fn zero_velocity_field_yields_empty_streamlines() {
        let mesh = unit_box([2, 2, 2]);
        let velocity = vec![[0.0; 3]; mesh.n_nodes()];
        let opts = StreamlineSettingsPost {
            max_steps: 100,
            step_rel: 0.3,
            both_directions: false,
        };
        let lines = integrate(&mesh, &velocity, &[[0.5, 0.5, 0.5]], &opts);
        assert_eq!(lines.len(), 1);
        assert!(lines[0].points.is_empty());
    }

    #[test]
    fn velocity_slice_shorter_than_the_node_count_samples_as_outside() {
        let mesh = unit_box([2, 2, 2]);
        // Only node 0 has data; every tet references nodes ≥ 1 somewhere, so
        // every sample fails and the streamline stays empty.
        let velocity = vec![[1.0, 0.0, 0.0]];
        let opts = StreamlineSettingsPost {
            max_steps: 100,
            step_rel: 0.3,
            both_directions: false,
        };
        let lines = integrate(&mesh, &velocity, &[[0.5, 0.5, 0.5]], &opts);
        assert!(lines[0].points.is_empty());
    }

    #[test]
    fn stagnation_terminates_before_the_far_end() {
        let mesh = unit_box([4, 4, 4]);
        // Axial flow with a dead zone: v = (max(0, 0.5 − x), 0, 0). The flow
        // points +x and vanishes beyond the x = 0.5 plane, where every node
        // has v = 0, so the interpolated speed is exactly 0 there
        // (‖v‖_max = 0.5 at x = 0).
        let velocity: Vec<Vec3> = mesh
            .nodes
            .iter()
            .map(|&x| [(0.5 - x[0]).max(0.0), 0.0, 0.0])
            .collect();
        let seed = [0.2, 0.5, 0.5];
        let opts = StreamlineSettingsPost {
            max_steps: 10_000,
            step_rel: 0.3,
            both_directions: false,
        };
        let line = &integrate(&mesh, &velocity, &[seed], &opts)[0];

        assert!(!line.closed, "stagnation is not a closed loop");
        assert!(
            line.points.len() < opts.max_steps,
            "stagnation must terminate before the step cap"
        );
        // The line ends inside the dead zone (x > 0.5), far from the x = 1
        // face, with the speed below the 1e-6 · ‖v‖_max threshold.
        let last = line.points.last().expect("non-empty streamline");
        assert!(
            last[0] > 0.5 && last[0] < 1.0,
            "stagnation must terminate in the dead zone, got {}",
            last[0]
        );
        assert!(
            *line.values.last().expect("values follow points") < 1e-6 * 0.5,
            "final speed must be below the stagnation threshold"
        );
        for w in line.points.windows(2) {
            assert!(w[0][0] < w[1][0]);
        }
    }

    #[test]
    fn streamline_serialization_round_trips_and_omits_default_closed() {
        let open = Streamline {
            points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            values: vec![1.0, 2.0],
            closed: false,
        };
        let json = serde_json::to_string(&open).expect("serialize");
        assert!(
            !json.contains("closed"),
            "default closed must be omitted: {json}"
        );
        let back: Streamline = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, open);

        let closed = Streamline {
            closed: true,
            ..open.clone()
        };
        let json = serde_json::to_string(&closed).expect("serialize");
        assert!(
            json.contains("closed"),
            "true closed must serialize: {json}"
        );
        let back: Streamline = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, closed);
    }

    /// Two hex8 cells forming a 1 × 1 × 1 pipe along x (VTK cell type 12,
    /// bottom quad 0–3, top quad 4–7 of each cell).
    fn hex_pipe_mesh() -> UnstructuredMesh {
        let hex = |x0: f64, x1: f64, base: u32| -> ([Vec3; 8], [u32; 8]) {
            let points = [
                [x0, 0.0, 0.0],
                [x1, 0.0, 0.0],
                [x1, 1.0, 0.0],
                [x0, 1.0, 0.0],
                [x0, 0.0, 1.0],
                [x1, 0.0, 1.0],
                [x1, 1.0, 1.0],
                [x0, 1.0, 1.0],
            ];
            (points, std::array::from_fn(|i| base + i as u32))
        };
        let (points_a, conn_a) = hex(0.0, 0.5, 0);
        let (points_b, conn_b) = hex(0.5, 1.0, 8);
        UnstructuredMesh {
            points: points_a.into_iter().chain(points_b).collect(),
            connectivity: conn_a.into_iter().chain(conn_b).collect(),
            offsets: vec![0, 8, 16],
            cell_types: vec![12, 12],
        }
    }

    #[test]
    fn unstructured_hex_pipe_path_is_plausible_and_monotone_in_x() {
        let mesh = hex_pipe_mesh();
        let velocity = vec![[1.0, 0.0, 0.0]; mesh.points.len()];
        let opts = StreamlineSettingsPost {
            max_steps: 5000,
            step_rel: 0.5,
            both_directions: false,
        };
        let lines = integrate_unstructured(&mesh, &velocity, &[[0.1, 0.5, 0.5]], &opts);

        assert_eq!(lines.len(), 1);
        let line = &lines[0];
        assert!(!line.closed);
        assert!(
            line.points.len() > 10,
            "expected a traced path, got {line:?}"
        );

        // Monotone x progression along the pipe axis; y and z stay at the
        // seed values exactly (piecewise-constant nearest-point field of
        // (1, 0, 0) has an exactly axial direction).
        for w in line.points.windows(2) {
            assert!(w[0][0] < w[1][0], "x must strictly increase: {w:?}");
            assert_relative_eq!(w[1][1], 0.5, epsilon = 1e-12);
            assert_relative_eq!(w[1][2], 0.5, epsilon = 1e-12);
        }
        // The path leaves at the far end of the pipe (bounding-box exit).
        let exit = line.points.last().expect("non-empty streamline");
        assert_relative_eq!(exit[0], 1.0, epsilon = 1e-6);
    }

    #[test]
    fn unstructured_seed_outside_the_bounding_box_yields_empty_streamline() {
        let mesh = hex_pipe_mesh();
        let velocity = vec![[1.0, 0.0, 0.0]; mesh.points.len()];
        let opts = StreamlineSettingsPost {
            max_steps: 100,
            step_rel: 0.3,
            both_directions: false,
        };
        let lines = integrate_unstructured(&mesh, &velocity, &[[1.5, 0.5, 0.5]], &opts);
        assert!(lines[0].points.is_empty());
        assert!(!lines[0].closed);
    }

    #[test]
    fn point_grid_nearest_matches_brute_force() {
        let mesh = unit_box([2, 2, 2]);
        let grid = PointGrid::new(&mesh.nodes);

        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            ((seed >> 11) as f64) / (1u64 << 53) as f64
        };
        for _ in 0..500 {
            let p = [next() * 1.2 - 0.1, next() * 1.2 - 0.1, next() * 1.2 - 0.1];
            let got = grid.nearest(&mesh.nodes, p).expect("non-empty point set");

            // Brute force with the same tie rule (lowest id wins).
            let mut expected = 0u32;
            let mut best_d2 = f64::INFINITY;
            for (i, &node) in mesh.nodes.iter().enumerate() {
                let d = sub(node, p);
                let d2 = dot(d, d);
                if d2 < best_d2 {
                    best_d2 = d2;
                    expected = i as u32;
                }
            }
            assert_eq!(got, expected, "nearest point for p = {p:?}");
        }
    }

    #[test]
    fn empty_point_grid_and_empty_field_are_safe() {
        let grid = PointGrid::new(&[]);
        assert_eq!(grid.nearest(&[], [0.5, 0.5, 0.5]), None);

        let mesh = UnstructuredMesh::default();
        let field = UnstructuredVelField::new(&mesh, &[]);
        assert_eq!(field.sample([0.0, 0.0, 0.0]), None);
        assert_eq!(field.peak_speed(), 0.0);
    }
}
