//! Shift-invert Lanczos generalized eigensolver — task M2-02 (contracts §9.5).
//!
//! Solves the generalized symmetric eigenproblem
//!
//! ```text
//! K φ = λ M φ
//! ```
//!
//! for the [`EigenOptions::n_modes`] eigenvalues closest above
//! [`EigenOptions::shift`], where `K` is the stiffness matrix and `M` the
//! mass matrix (both symmetric, stored as [`SpMat`]). No sparse eigensolver
//! exists in `faer` (decision D2), so this module implements shift-invert
//! Lanczos directly.
//!
//! # Units
//!
//! Eigenvalues are angular frequencies squared, `λ = ω²` [rad²/s²]; a
//! frequency in Hz is `f = √λ / (2π)`.
//!
//! # Method
//!
//! With the shift σ the matrix `S = K − σM` is factorized **once** and
//! reused for every Lanczos step, which applies `A = S⁻¹ M` to a vector
//! through one triangular solve: `w = A v` means solving `S w = M v`.
//! `A` is self-adjoint in the M inner product `(x, y)_M = xᵀ M y`
//! (`M A = M S⁻¹ M` is symmetric), so the Lanczos recurrence with an
//! M-orthonormal basis (vᵢᵀ M vⱼ = δᵢⱼ) produces a symmetric tridiagonal
//! projection `T`. Each Ritz value θ of `T` maps back to an eigenvalue
//! `λ = σ + 1/θ` of the original problem, and each Ritz vector transforms
//! back as `φ = V s` with the columns of `V` the Lanczos basis vectors.
//!
//! # M-orthonormality convention
//!
//! Returned eigenvectors satisfy `φᵢᵀ M φⱼ = δᵢⱼ` (mass-normalized modes),
//! so a modal expansion uses no mass-matrix scaling factors. Every basis
//! vector is fully reorthogonalized (classical Gram–Schmidt, twice) against
//! **all** previous basis vectors in the M inner product, which keeps
//! `Vᵀ M V = I` to roundoff and makes `φᵢᵀ M φⱼ ≈ δᵢⱼ` for returned modes.
//!
//! # Breakdown and invariant subspaces
//!
//! If the residual M-norm β of a Lanczos step vanishes relative to the
//! step's `‖A v‖_M`, the Krylov space has closed: the current basis spans a
//! (numerically) invariant subspace. The iteration then restarts with a
//! fresh deterministic random vector M-orthogonal to the basis; the zero β
//! reconnects the `T` blocks, which stay block diagonal. This captures
//! eigenvalues of multiplicity greater than one, one eigenvector direction
//! per restart. When the M-orthogonal complement is exhausted the iteration
//! stops and either reports the converged modes or
//! [`EigenError::NotConverged`].
//!
//! # Factorization strategy (contracts §9.5)
//!
//! `S = K − σM` is factorized with sparse Cholesky when σ lies below the
//! smallest eigenvalue (S positive definite). If Cholesky reports
//! non-positive pivots, it is retried once with σ×100; if that also fails,
//! sparse LU factorizes the indefinite `S` at the original shift.
//!
//! # Convergence
//!
//! A returned mode must satisfy the relative residual
//! `‖Kφ − λMφ‖₂ / max(‖Kφ‖₂, |λ|·‖Mφ‖₂) < tolerance` (a mode with a
//! vanishing denominator, e.g. a rigid-body mode λ = 0 with K φ = 0, counts
//! as converged). The iteration stops when all returned modes meet the
//! tolerance or the subspace is exhausted, and reports
//! [`EigenError::NotConverged`] with the number of converged modes otherwise.

use fema_core::{CancelToken, Cancelled};
use nalgebra::{DMatrix, SymmetricEigen};
use thiserror::Error;
use tracing::debug;

use crate::pattern::SpMat;
use crate::solver::{FactorKind, MemoryInfo, SolverError, SparseFactor, solve_memory_budget};

/// Relative residual tolerance used when [`EigenOptions::tolerance`] is zero
/// (contracts §9.5).
const DEFAULT_TOLERANCE: f64 = 1e-8;

/// A Lanczos residual M-norm below `BREAKDOWN_REL² × ‖A v‖²_M` is treated as
/// zero: the Krylov space closed and the basis spans an invariant subspace.
const BREAKDOWN_REL: f64 = 1e-11;

/// Ritz values with `|θ| ≤ RITZ_FLOOR × max|θ|` map to eigenvalues far above
/// the spectrum (λ = σ + 1/θ explodes); they are numerical junk and are
/// never selected.
const RITZ_FLOOR: f64 = 1e-13;

/// Restart vectors whose post-orthogonalization M-norm² is below
/// `RESTART_FLOOR × raw M-norm²` are rejected: the M-orthogonal complement
/// is numerically exhausted.
const RESTART_FLOOR: f64 = 1e-14;

/// Options for [`shift_invert_lanczos`] (contracts §9.5).
#[derive(Debug, Clone)]
pub struct EigenOptions {
    /// Number of eigenmodes to compute: the eigenvalues closest above
    /// [`EigenOptions::shift`].
    pub n_modes: usize,
    /// Shift σ in λ = ω² units [rad²/s²]. Must lie below the wanted
    /// eigenvalues; the default driver (M2-03) uses σ = −(2π·1 Hz)².
    pub shift: f64,
    /// Relative residual tolerance for the returned modes. Zero (or
    /// negative) selects the default `1e-8`.
    pub tolerance: f64,
    /// Maximum Lanczos subspace dimension (size of `T`). Defaults to
    /// `max(4·n_modes, 32)`, capped at the problem size.
    pub max_subspace: Option<usize>,
    /// Seed for the deterministic (xoshiro256**) start vector. Different
    /// seeds shift the start vector; results are otherwise identical up to
    /// roundoff.
    pub seed: u64,
    /// Explicit direct-factor memory cap [MiB] (`[solver] max_memory_mb`);
    /// `None` uses the automatic available-memory budget.
    pub max_memory_mb: Option<u64>,
}

/// Converged eigenpairs of the generalized problem (contracts §9.5).
#[derive(Debug, Clone)]
pub struct EigenResult {
    /// λ = ω² [rad²/s²], ascending, the requested modes closest above the
    /// shift.
    pub eigenvalues: Vec<f64>,
    /// Eigenvectors, one per eigenvalue, M-orthonormal: `φᵢᵀ M φⱼ = δᵢⱼ`
    /// (mass-normalized modes).
    pub eigenvectors: Vec<Vec<f64>>,
    /// Relative residuals `‖Kφ − λMφ‖ / max(‖Kφ‖, |λ|·‖Mφ‖)`, one per mode,
    /// all below the tolerance.
    pub residuals: Vec<f64>,
    /// Number of Lanczos steps performed (each step adds one α to `T`,
    /// restart steps included).
    pub lanczos_steps: usize,
}

/// Errors from [`shift_invert_lanczos`] (contracts §9.5).
#[derive(Debug, Error)]
pub enum EigenError {
    /// The subspace was exhausted before `wanted` modes reached the
    /// tolerance; `got` modes did converge. Also returned when more modes
    /// are requested than exist at or above the shift.
    #[error(
        "only {got} of {wanted} requested eigenmodes converged before the \
         subspace was exhausted"
    )]
    NotConverged {
        /// Number of modes that met the tolerance.
        got: usize,
        /// Number of modes requested.
        wanted: usize,
    },
    /// Factorizing `K − σM` (Cholesky retry or LU fallback included) failed.
    #[error(transparent)]
    Factor(#[from] SolverError),
    /// The run was cancelled through the [`CancelToken`] (contracts §6).
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
    /// The problem cannot be iterated on: shape mismatch, singular M, a
    /// start vector with zero M-norm, or another structural obstruction.
    #[error("Lanczos breakdown: {0}")]
    Breakdown(String),
}

/// Problem context shared by the iteration and the Ritz checks.
struct EigenCtx<'a> {
    k: &'a SpMat,
    m: &'a SpMat,
    n: usize,
    /// Requested shift: returned eigenvalues must lie above this.
    shift: f64,
    /// Shift actually used for the factorization (σ, or the σ×100 Cholesky
    /// retry): Ritz values transform back as λ = σ_eff + 1/θ.
    shift_eff: f64,
    n_modes: usize,
    tol: f64,
    /// Frobenius norm `‖K‖_F`, the reference scale of the roundoff floor in
    /// [`residual`] (rigid-body modes have `Kφ` at roundoff level).
    k_fro: f64,
}

/// Outcome of a Ritz check on the current tridiagonal `T`.
enum RitzOutcome {
    /// Every requested mode converged; the iteration can stop.
    Converged(EigenResult),
    /// Not converged yet; `got` modes currently meet the tolerance.
    NotYet {
        /// Converged-mode count for the most recent candidate set.
        got: usize,
    },
}

/// Solves `K φ = λ M φ` for the [`EigenOptions::n_modes`] eigenvalues
/// closest above [`EigenOptions::shift`] with shift-invert Lanczos
/// (contracts §9.5).
///
/// See the [module documentation](self) for the method, the
/// M-orthonormality convention, the factorization strategy, and the
/// convergence criterion.
///
/// # Errors
///
/// * [`EigenError::NotConverged`] — the subspace was exhausted before the
///   requested modes converged (including "more modes requested than exist
///   above the shift").
/// * [`EigenError::Factor`] — factorizing `K − σM` failed.
/// * [`EigenError::Cancelled`] — the token was cancelled.
/// * [`EigenError::Breakdown`] — the problem is structurally unusable
///   (shape mismatch, singular M, zero-M-norm start vector, …).
pub fn shift_invert_lanczos(
    k: &SpMat,
    m: &SpMat,
    opts: &EigenOptions,
    cancel: &CancelToken,
) -> Result<EigenResult, EigenError> {
    cancel.check().map_err(EigenError::Cancelled)?;

    let n = k.nrows();
    if k.ncols() != n || m.nrows() != n || m.ncols() != n {
        return Err(EigenError::Breakdown(format!(
            "K and M must be square matrices of the same size, \
             got K {}×{} and M {}×{}",
            k.nrows(),
            k.ncols(),
            m.nrows(),
            m.ncols()
        )));
    }
    if n == 0 {
        return Err(EigenError::Breakdown("matrices are empty".to_string()));
    }
    if opts.n_modes == 0 {
        return Err(EigenError::Breakdown(
            "n_modes must be at least 1".to_string(),
        ));
    }
    if opts.n_modes > n {
        return Err(EigenError::NotConverged {
            got: 0,
            wanted: opts.n_modes,
        });
    }
    let n_modes = opts.n_modes;

    let tol = if opts.tolerance > 0.0 {
        opts.tolerance
    } else {
        DEFAULT_TOLERANCE
    };
    let max_subspace = opts
        .max_subspace
        .unwrap_or_else(|| (4 * n_modes).max(32))
        .min(n)
        .max(n_modes);

    // Factor S = K − σM once; every Lanczos step reuses it for its
    // triangular solve. Cholesky for SPD, retry σ×100 on non-positive
    // pivots, then LU for the indefinite case (contracts §9.5).
    let s0 = shifted(k, m, opts.shift)?;
    let mem_info = MemoryInfo::read();
    let budget = solve_memory_budget(opts.max_memory_mb, mem_info.as_ref());
    let (factor, shift_eff) =
        match SparseFactor::factorize_checked(&s0, FactorKind::Spd, budget.as_ref()) {
            Ok(f) => (f, opts.shift),
            Err(SolverError::NotPositiveDefinite) => {
                // The σ×100 retry is only useful for σ < 0: for σ ≥ 0 the
                // Cholesky failure means σ ≥ λ_min(K, M), so 100σ ≥ σ ≥ λ_min
                // cannot succeed — it would only waste another sparse build +
                // factorization before falling back to LU.
                let sigma_retry = if opts.shift < 0.0 {
                    debug!("K − σM is not SPD; retrying Cholesky with σ×100, then LU");
                    let sigma_retry = opts.shift * 100.0;
                    if sigma_retry.is_finite() && sigma_retry != opts.shift {
                        match SparseFactor::factorize_checked(
                            &shifted(k, m, sigma_retry)?,
                            FactorKind::Spd,
                            budget.as_ref(),
                        ) {
                            Ok(f) => Some(f),
                            Err(SolverError::NotPositiveDefinite) => None,
                            Err(err) => return Err(err.into()),
                        }
                    } else {
                        None
                    }
                } else {
                    debug!("K − σM is not SPD and σ >= 0 (σ >= λ_min); falling back to LU");
                    None
                };
                match sigma_retry {
                    Some(f) => (f, opts.shift * 100.0),
                    None => (
                        SparseFactor::factorize(&s0, FactorKind::General)?,
                        opts.shift,
                    ),
                }
            }
            Err(e) => return Err(e.into()),
        };
    debug!(
        n,
        n_modes,
        ?max_subspace,
        tol,
        "shift-invert Lanczos starting"
    );

    let k_fro = k.val().iter().map(|&v| v * v).sum::<f64>().sqrt();
    let ctx = EigenCtx {
        k,
        m,
        n,
        shift: opts.shift,
        shift_eff,
        n_modes,
        tol,
        k_fro,
    };

    // Deterministic random start vector, normalized to M-norm 1. The cached
    // M-image avoids recomputing M·v for every inner product.
    let mut rng = Xoshiro256::new(opts.seed);
    let mut v0: Vec<f64> = (0..n).map(|_| rng.uniform()).collect();
    let mut mv0 = spmv(m, &v0);
    let nrm = dot(&v0, &mv0).sqrt();
    if !is_pos(nrm) {
        return Err(EigenError::Breakdown(
            "start vector has zero M-norm (is M singular?)".to_string(),
        ));
    }
    for x in v0.iter_mut() {
        *x /= nrm;
    }
    for x in mv0.iter_mut() {
        *x /= nrm;
    }

    // Lanczos state: basis vectors with cached M-images, tridiagonal
    // coefficients α (diagonal) and β (off-diagonal; β_i couples v_i and
    // v_{i+1}, a 0 marks a restart boundary between blocks).
    let mut basis: Vec<Vec<f64>> = vec![v0];
    let mut mbasis: Vec<Vec<f64>> = vec![mv0];
    let mut alphas: Vec<f64> = Vec::new();
    let mut betas: Vec<f64> = Vec::new();
    // Converged count from the most recent Ritz check, reported if the
    // subspace runs out before all requested modes converge.
    let mut last_got = 0usize;

    // One step per loop turn, processing basis vector v_j. Every step pushes
    // exactly one α, so the invariant `basis.len() == alphas.len() + 1`
    // holds while the iteration continues.
    let mut j = 0usize;
    loop {
        if j >= max_subspace {
            break;
        }
        cancel.check().map_err(EigenError::Cancelled)?;

        // w = A v_j = S⁻¹ (M v_j): one triangular solve per step.
        let mut w = mbasis[j].clone();
        factor.solve_in_place(&mut w);

        // α_j = (v_j, A v_j)_M = (M v_j)ᵀ w, computed before the projection.
        let alpha = dot(&mbasis[j], &w);

        // Scale of A v_j in the M norm, reference for the breakdown test.
        let mw_raw = spmv(m, &w);
        let norm_raw = dot(&w, &mw_raw).sqrt().abs();

        // Full reorthogonalization (CGS2) against every basis vector in the
        // M inner product: each pass removes the components (v_i, w)_M for
        // all i ≤ j, which also performs the classical α_j v_j and
        // β_{j−1} v_{j−1} subtractions and restores orthogonality lost to
        // roundoff.
        for _ in 0..2 {
            for i in 0..basis.len() {
                let c = dot(&mbasis[i], &w);
                if c != 0.0 {
                    for (wi, vi) in w.iter_mut().zip(&basis[i]) {
                        *wi -= c * vi;
                    }
                }
            }
        }

        let mut mw = spmv(m, &w);
        let beta2 = dot(&w, &mw);

        if !is_pos(beta2) || beta2 <= BREAKDOWN_REL * BREAKDOWN_REL * norm_raw * norm_raw {
            // β_j = 0: the Krylov space closed, the basis spans an invariant
            // subspace and the T block just completed is exact over it.
            alphas.push(alpha);
            match ritz_check(&ctx, &basis, &alphas, &betas) {
                RitzOutcome::Converged(res) => return Ok(res),
                RitzOutcome::NotYet { got } => last_got = got,
            }
            // Restart with a fresh M-orthogonal vector so eigenvalues of
            // multiplicity > 1 still yield one direction per restart.
            if basis.len() < n
                && let Some((vn, mvn)) = restart_vector(m, &basis, &mbasis, &mut rng)
            {
                basis.push(vn);
                mbasis.push(mvn);
                betas.push(0.0); // block separator: T stays block diagonal
                j += 1;
                continue;
            }
            // The M-orthogonal complement is exhausted: this is everything
            // the spectrum above the shift has to offer.
            return Err(EigenError::NotConverged {
                got: last_got,
                wanted: n_modes,
            });
        }

        let beta = beta2.sqrt();
        alphas.push(alpha);
        betas.push(beta);
        for x in w.iter_mut() {
            *x /= beta;
        }
        for x in mw.iter_mut() {
            *x /= beta;
        }
        basis.push(w);
        mbasis.push(mw);

        // Ritz check on the projected problem. Dense eigen-decompositions of
        // T would otherwise dominate the step cost, so once comfortably past
        // n_modes they run every 8th step (and always at the subspace cap,
        // which is the final check before NotConverged).
        let m_dim = alphas.len();
        if m_dim >= n_modes
            && (m_dim == max_subspace || m_dim - n_modes < 8 || (m_dim - n_modes).is_multiple_of(8))
        {
            match ritz_check(&ctx, &basis, &alphas, &betas) {
                RitzOutcome::Converged(res) => return Ok(res),
                RitzOutcome::NotYet { got } => last_got = got,
            }
        }
        j += 1;
    }

    // Subspace cap reached; the check at m_dim == max_subspace already ran.
    Err(EigenError::NotConverged {
        got: last_got,
        wanted: n_modes,
    })
}

/// Builds `S = K − σM` through faer's sparse binary subtraction (union
/// pattern; the symbolic structures of `K` and `M` need not match).
fn shifted(k: &SpMat, m: &SpMat, sigma: f64) -> Result<SpMat, SolverError> {
    let mut ms = m.clone();
    for v in ms.val_mut() {
        *v *= sigma;
    }
    faer::sparse::ops::sub(k.as_ref(), ms.as_ref())
        .map_err(|e| SolverError::Other(format!("failed to form K − σM: {e}")))
}

/// Computes `y = A·x` for a canonical CSC matrix, without aliasing.
fn spmv(a: &SpMat, x: &[f64]) -> Vec<f64> {
    debug_assert_eq!(a.ncols(), x.len());
    let mut y = vec![0.0; a.nrows()];
    for (col, &xj) in x.iter().enumerate() {
        if xj == 0.0 {
            continue;
        }
        let cols = a.col_ptr();
        for p in cols[col]..cols[col + 1] {
            y[a.row_idx()[p]] += a.val()[p] * xj;
        }
    }
    y
}

/// Euclidean dot product of two equally long slices.
fn dot(x: &[f64], y: &[f64]) -> f64 {
    debug_assert_eq!(x.len(), y.len());
    x.iter().zip(y).map(|(a, b)| a * b).sum()
}

/// Euclidean 2-norm.
fn norm2(x: &[f64]) -> f64 {
    dot(x, x).sqrt()
}

/// True when `x` is finite and strictly positive; rejects NaN and ∞, which
/// all count as "not a usable norm" in the guards below.
fn is_pos(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

/// Relative residual `‖Kφ − λMφ‖ / max(‖Kφ‖, |λ|·‖Mφ‖)` with all norms
/// Euclidean. A numerical null pair — both `‖Kφ‖` and `|λ|·‖Mφ‖` at the
/// roundoff level `~eps·‖K‖_F·‖φ‖` (e.g. a rigid-body mode with λ ≈ 0 and
/// `Kφ` = cancellation noise) — counts as converged (residual 0): the ratio
/// would otherwise be O(1) for a perfectly legitimate rigid mode.
fn residual(k: &SpMat, phi: &[f64], mphi: &[f64], lam: f64, k_fro: f64) -> f64 {
    let kphi = spmv(k, phi);
    let num2 = kphi
        .iter()
        .zip(mphi)
        .map(|(a, b)| {
            let r = a - lam * b;
            r * r
        })
        .sum::<f64>();
    let den = norm2(&kphi).max(lam.abs() * norm2(mphi));
    // Roundoff floor: computing `Kφ` for a null vector cancels to noise of
    // order eps·‖K‖_F·‖φ‖; a generous multiple covers accumulation.
    let floor = 1024.0 * f64::EPSILON * k_fro * norm2(phi);
    if den <= floor { 0.0 } else { num2.sqrt() / den }
}

/// Checks the Ritz pairs of the current tridiagonal `T` against the
/// convergence criterion. Runs the small dense eigen-decomposition with
/// `nalgebra::SymmetricEigen`, transforms candidates back to the original
/// problem, M-normalizes them, and measures true residuals.
fn ritz_check(
    ctx: &EigenCtx<'_>,
    basis: &[Vec<f64>],
    alphas: &[f64],
    betas: &[f64],
) -> RitzOutcome {
    let m_dim = alphas.len();
    if m_dim < ctx.n_modes {
        return RitzOutcome::NotYet { got: 0 };
    }

    // Dense tridiagonal T (block diagonal across restarts).
    let mut t = DMatrix::zeros(m_dim, m_dim);
    for (i, &a) in alphas.iter().enumerate() {
        t[(i, i)] = a;
    }
    for i in 0..m_dim - 1 {
        let b = betas[i];
        t[(i, i + 1)] = b;
        t[(i + 1, i)] = b;
    }
    let eig = SymmetricEigen::new(t);

    // Largest |θ|, reference for the junk floor.
    let mut theta_max = 0.0f64;
    for th in eig.eigenvalues.iter() {
        theta_max = theta_max.max(th.abs());
    }
    if theta_max == 0.0 {
        return RitzOutcome::NotYet { got: 0 };
    }

    // θ → λ = σ_eff + 1/θ; keep candidates above the requested shift,
    // closest first. λ = σ_eff + 1/θ is finite and above the shift exactly
    // when θ is positive and (for σ_eff < shift) bounded away from the
    // σ-eff boundary; the junk floor discards numerically zero θ.
    let mut cands: Vec<(f64, usize)> = eig
        .eigenvalues
        .iter()
        .enumerate()
        .filter(|(_, th)| th.abs() > RITZ_FLOOR * theta_max)
        .map(|(i, th)| (ctx.shift_eff + 1.0 / th, i))
        .filter(|(lam, _)| lam.is_finite() && *lam > ctx.shift)
        .collect();
    cands.sort_by(|a, b| a.0.total_cmp(&b.0));
    cands.truncate(ctx.n_modes);

    // Transform back (φ = V·s), M-normalize to φᵀMφ = 1, measure true
    // residuals. The zip clamps to the s length (m_dim), which is always
    // ≤ basis.len().
    let mut got = 0usize;
    let mut eigenvalues = Vec::with_capacity(cands.len());
    let mut eigenvectors = Vec::with_capacity(cands.len());
    let mut residuals = Vec::with_capacity(cands.len());
    for (lam, idx) in cands {
        let mut phi = vec![0.0; ctx.n];
        for (vi, &si) in basis.iter().zip(eig.eigenvectors.column(idx).iter()) {
            if si != 0.0 {
                for (p, &v) in phi.iter_mut().zip(vi) {
                    *p += si * v;
                }
            }
        }
        let mut mphi = spmv(ctx.m, &phi);
        let mm = dot(&phi, &mphi);
        if !is_pos(mm) {
            continue; // lost M-orthogonality; not a usable mode
        }
        let scale = mm.sqrt();
        for p in phi.iter_mut() {
            *p /= scale;
        }
        for p in mphi.iter_mut() {
            *p /= scale;
        }
        let res = residual(ctx.k, &phi, &mphi, lam, ctx.k_fro);
        if res < ctx.tol {
            got += 1;
        }
        eigenvalues.push(lam);
        eigenvectors.push(phi);
        residuals.push(res);
    }

    if got == ctx.n_modes {
        RitzOutcome::Converged(EigenResult {
            eigenvalues,
            eigenvectors,
            residuals,
            lanczos_steps: m_dim,
        })
    } else {
        RitzOutcome::NotYet { got }
    }
}

/// Draws a fresh deterministic random vector, M-orthogonalizes it (CGS2)
/// against `basis`, and M-normalizes it together with its M-image. Returns
/// `None` when the M-orthogonal complement is numerically exhausted.
fn restart_vector(
    m: &SpMat,
    basis: &[Vec<f64>],
    mbasis: &[Vec<f64>],
    rng: &mut Xoshiro256,
) -> Option<(Vec<f64>, Vec<f64>)> {
    let n = m.nrows();
    let mut v: Vec<f64> = (0..n).map(|_| rng.uniform()).collect();
    let mv_raw = spmv(m, &v);
    let raw2 = dot(&v, &mv_raw);
    if !is_pos(raw2) {
        return None;
    }
    for _ in 0..2 {
        for (vi, mvi) in basis.iter().zip(mbasis) {
            let c = dot(mvi, &v);
            if c != 0.0 {
                for (x, b) in v.iter_mut().zip(vi) {
                    *x -= c * b;
                }
            }
        }
    }
    let mut mv = spmv(m, &v);
    let nm2 = dot(&v, &mv);
    if !is_pos(nm2) || nm2 <= RESTART_FLOOR * raw2 {
        return None; // complement exhausted
    }
    let nm = nm2.sqrt();
    for x in v.iter_mut() {
        *x /= nm;
    }
    for x in mv.iter_mut() {
        *x /= nm;
    }
    Some((v, mv))
}

/// xoshiro256** PRNG (reference stream, seeded through splitmix64) so the
/// start vector is deterministic without a `rand` dependency.
struct Xoshiro256 {
    s: [u64; 4],
}

impl Xoshiro256 {
    fn new(seed: u64) -> Self {
        let mut state = seed;
        let mut next = move || {
            state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = state;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        };
        Self {
            s: [next(), next(), next(), next()],
        }
    }

    fn next_u64(&mut self) -> u64 {
        let result = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        result
    }

    /// Uniform sample in [-1, 1).
    fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64) * 2.0 - 1.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use faer::sparse::Triplet;

    /// Builds a square CSC matrix from `(row, col, value)` triplets
    /// (all entries unique, as in the `solver.rs` test fixtures).
    fn spmat(n: usize, entries: &[(usize, usize, f64)]) -> SpMat {
        let triplets: Vec<_> = entries
            .iter()
            .map(|&(row, col, val)| Triplet::new(row, col, val))
            .collect();
        SpMat::try_new_from_triplets(n, n, &triplets).expect("triplets are valid")
    }

    /// Fixed-fixed mass-spring chain: `K = tridiag(−k, 2k, −k)`,
    /// `M = diag(m)` on `n` dofs. Its exact spectrum is
    /// `λ_j = (4k/m)·sin²(jπ/(2(N+1)))`, j = 1..N, so test tolerances can be
    /// stated against a closed form rather than a reference solver.
    fn chain(n: usize, k: f64, m: f64) -> (SpMat, SpMat) {
        let mut ke = Vec::new();
        for i in 0..n {
            ke.push((i, i, 2.0 * k));
            if i > 0 {
                ke.push((i, i - 1, -k));
            }
            if i + 1 < n {
                ke.push((i, i + 1, -k));
            }
        }
        let me: Vec<_> = (0..n).map(|i| (i, i, m)).collect();
        (spmat(n, &ke), spmat(n, &me))
    }

    /// Exact chain eigenvalue `λ_j = (4k/m)·sin²(jπ/(2(N+1)))`, 1-based j.
    fn chain_eigenvalue(j: usize, n: usize, k: f64, m: f64) -> f64 {
        4.0 * k / m
            * (std::f64::consts::PI * (j as f64) / (2.0 * (n + 1) as f64))
                .sin()
                .powi(2)
    }

    fn opts(
        n_modes: usize,
        shift: f64,
        tolerance: f64,
        max_subspace: Option<usize>,
    ) -> EigenOptions {
        EigenOptions {
            n_modes,
            shift,
            tolerance,
            max_subspace,
            seed: 42,
            max_memory_mb: None,
        }
    }

    /// Asserts φᵢᵀ M φⱼ = δᵢⱼ within `1e-10` for the returned modes.
    fn assert_m_orthonormal(m: &SpMat, vectors: &[Vec<f64>]) {
        for (i, phi_i) in vectors.iter().enumerate() {
            for (j, phi_j) in vectors.iter().enumerate() {
                let v = dot(phi_i, &spmv(m, phi_j));
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (v - expected).abs() < 1e-10,
                    "φ{i}ᵀMφ{j} = {v}, expected {expected}"
                );
            }
        }
    }

    #[test]
    fn chain_50_matches_closed_form() {
        let (k, m) = chain(50, 10.0, 2.0);
        // max_subspace = n = 50 makes T exact over the full spectrum, so the
        // closed-form check holds to roundoff — far inside the required
        // 1e-6 relative frequency agreement.
        let res = shift_invert_lanczos(&k, &m, &opts(5, 0.0, 0.0, Some(50)), &CancelToken::new())
            .expect("chain problem converges");
        assert_eq!(res.eigenvalues.len(), 5);
        for (i, &lam) in res.eigenvalues.iter().enumerate() {
            assert_relative_eq!(
                lam,
                chain_eigenvalue(i + 1, 50, 10.0, 2.0),
                max_relative = 1e-6
            );
        }
        // Ascending eigenvalues.
        for w in res.eigenvalues.windows(2) {
            assert!(w[0] < w[1], "eigenvalues not ascending: {:?}", w);
        }
        // Every residual below the (default) tolerance 1e-8; with the full
        // subspace they are roundoff-sized.
        assert!(res.residuals.iter().all(|&r| r < 1e-8));
        assert!(res.lanczos_steps > 0);
        assert_m_orthonormal(&m, &res.eigenvectors);
    }

    #[test]
    fn chain_12_with_default_options() {
        let (k, m) = chain(12, 1.0, 1.0);
        // Default max_subspace = max(4·3, 32) = 32, capped at n = 12: the
        // full space, so T is exact. Default tolerance 1e-8.
        let res = shift_invert_lanczos(&k, &m, &opts(3, 0.0, 0.0, None), &CancelToken::new())
            .expect("chain problem converges");
        assert_eq!(res.eigenvalues.len(), 3);
        for (i, &lam) in res.eigenvalues.iter().enumerate() {
            assert_relative_eq!(
                lam,
                chain_eigenvalue(i + 1, 12, 1.0, 1.0),
                max_relative = 1e-6
            );
        }
        assert_m_orthonormal(&m, &res.eigenvectors);
    }

    #[test]
    fn shift_between_eigenvalues_returns_the_one_above() {
        // N = 2 chain: λ₁ = 4·sin²(π/6) = 1, λ₂ = 4·sin²(π/3) = 3. A shift
        // of 2 sits between them; K − 2M is indefinite, so this exercises
        // the Cholesky-retry-then-LU fallback of the factorization strategy.
        let (k, m) = chain(2, 1.0, 1.0);
        let res = shift_invert_lanczos(&k, &m, &opts(1, 2.0, 1e-10, None), &CancelToken::new())
            .expect("two-mode problem converges");
        assert_eq!(res.eigenvalues.len(), 1);
        assert_relative_eq!(res.eigenvalues[0], 3.0, max_relative = 1e-10);
        assert!(res.residuals[0] < 1e-10);
        assert_m_orthonormal(&m, &res.eigenvectors);
    }

    #[test]
    fn requesting_more_modes_than_exist_is_a_clean_error() {
        let (k, m) = chain(2, 1.0, 1.0);
        let err = shift_invert_lanczos(&k, &m, &opts(3, 0.0, 0.0, None), &CancelToken::new())
            .unwrap_err();
        assert!(matches!(
            err,
            EigenError::NotConverged { got: 0, wanted: 3 }
        ));
    }

    #[test]
    fn requesting_more_modes_above_shift_than_exist_is_a_clean_error() {
        // Both eigenvalues (1, 3) are known; only λ₂ = 3 lies above shift 2,
        // so asking for 2 modes reports exactly one converged.
        let (k, m) = chain(2, 1.0, 1.0);
        let err = shift_invert_lanczos(&k, &m, &opts(2, 2.0, 1e-10, None), &CancelToken::new())
            .unwrap_err();
        assert!(matches!(
            err,
            EigenError::NotConverged { got: 1, wanted: 2 }
        ));
    }

    #[test]
    fn repeated_eigenvalue_yields_all_directions() {
        // K = M = I: every eigenvalue is 1 with multiplicity n. Plain
        // Lanczos breaks down after a single direction; the restart logic
        // must recover all three M-orthogonal eigenvectors.
        let n = 3;
        let ident: Vec<_> = (0..n).map(|i| (i, i, 1.0)).collect();
        let (k, m) = (spmat(n, &ident), spmat(n, &ident));
        let res = shift_invert_lanczos(&k, &m, &opts(3, 0.0, 1e-10, None), &CancelToken::new())
            .expect("identity problem converges");
        assert_eq!(res.eigenvalues.len(), 3);
        for &lam in &res.eigenvalues {
            assert_relative_eq!(lam, 1.0, max_relative = 1e-10);
        }
        assert!(res.residuals.iter().all(|&r| r < 1e-10));
        assert_m_orthonormal(&m, &res.eigenvectors);
    }

    #[test]
    fn pre_cancelled_token_returns_cancelled() {
        let (k, m) = chain(4, 1.0, 1.0);
        let cancel = CancelToken::new();
        cancel.cancel();
        let err = shift_invert_lanczos(&k, &m, &opts(2, 0.0, 0.0, None), &cancel).unwrap_err();
        assert!(matches!(err, EigenError::Cancelled(_)));
    }

    #[test]
    fn rng_is_deterministic_and_well_spread() {
        let mut a = Xoshiro256::new(7);
        let mut b = Xoshiro256::new(7);
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
        let mut c = Xoshiro256::new(8);
        for _ in 0..1000 {
            let u = c.uniform();
            assert!((-1.0..1.0).contains(&u));
        }
    }
}
