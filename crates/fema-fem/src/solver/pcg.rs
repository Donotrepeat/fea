//! Jacobi-preconditioned conjugate gradient for SPD sparse systems.
//!
//! A memory-light iterative alternative to sparse Cholesky for large
//! systems. The matrix is only read (one parallel SpMV per iteration) and
//! the solver keeps five length-`n` vectors plus the diagonal.

use fema_core::{CancelToken, Cancelled};

use crate::assembly::spmv_symmetric_parallel;
use crate::pattern::SpMat;

use super::SolverError;

/// Default relative residual tolerance.
pub const DEFAULT_PCG_TOLERANCE: f64 = 1e-8;
/// Default maximum PCG iterations.
pub const DEFAULT_PCG_MAX_ITERATIONS: u32 = 5000;

/// Iterative (PCG) solver options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PcgOptions {
    /// Relative residual tolerance `‖r‖₂ / ‖b‖₂`.
    pub tolerance: f64,
    /// Maximum number of iterations.
    pub max_iterations: u32,
}

impl Default for PcgOptions {
    fn default() -> Self {
        Self {
            tolerance: DEFAULT_PCG_TOLERANCE,
            max_iterations: DEFAULT_PCG_MAX_ITERATIONS,
        }
    }
}

/// Outcome statistics of a PCG solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PcgStats {
    /// Iterations performed.
    pub iterations: u64,
    /// Final relative residual `‖b − A x‖₂ / ‖b‖₂`.
    pub residual: f64,
    /// Whether the tolerance was reached.
    pub converged: bool,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Extracts positive diagonals of `a` for Jacobi preconditioning.
fn jacobi_diagonal(a: &SpMat) -> Result<Vec<f64>, SolverError> {
    let n = a.nrows();
    let (symbolic, values) = a.parts();
    let col_ptr = symbolic.col_ptr();
    let row_idx = symbolic.row_idx();
    let mut diag = vec![0.0_f64; n];
    for col in 0..n {
        let range = col_ptr[col]..col_ptr[col + 1];
        let rows = &row_idx[range.clone()];
        let pos = rows
            .binary_search(&col)
            .map_err(|_| SolverError::Other(format!("missing diagonal at row/column {col}")))?;
        let value = values[range.start + pos];
        if !value.is_finite() || value <= 0.0 {
            return Err(SolverError::NotPositiveDefinite);
        }
        diag[col] = value;
    }
    Ok(diag)
}

/// Solves `A x = b` for SPD `A` with Jacobi-preconditioned CG.
///
/// `on_iteration` is invoked after each iteration with `(iteration, relative
/// residual)`. Cancellation is checked every iteration and returned as
/// [`SolverError::Cancelled`].
///
/// # Errors
/// * [`SolverError::NotPositiveDefinite`] when a diagonal is non-positive or
///   the search direction curvature `pᵀAp` is non-positive.
/// * [`SolverError::Cancelled`] when `cancel` fires.
/// * [`SolverError::NotConverged`] when `max_iterations` is reached before
///   the tolerance.
pub fn pcg_solve(
    a: &SpMat,
    b: &[f64],
    opts: &PcgOptions,
    cancel: &CancelToken,
    on_iteration: &mut dyn FnMut(u64, f64),
) -> Result<(Vec<f64>, PcgStats), SolverError> {
    let n = a.nrows();
    if a.ncols() != n || b.len() != n {
        return Err(SolverError::Other(format!(
            "shape mismatch: matrix {}×{}, rhs {}",
            a.nrows(),
            a.ncols(),
            b.len()
        )));
    }
    let tolerance = if opts.tolerance.is_finite() && opts.tolerance > 0.0 {
        opts.tolerance
    } else {
        DEFAULT_PCG_TOLERANCE
    };
    let max_iterations = opts.max_iterations.max(1);

    let mut x = vec![0.0_f64; n];
    let b_norm = dot(b, b).sqrt();
    if b_norm == 0.0 {
        return Ok((
            x,
            PcgStats {
                iterations: 0,
                residual: 0.0,
                converged: true,
            },
        ));
    }

    let diag = jacobi_diagonal(a)?;
    let mut r = b.to_vec();
    let mut z = vec![0.0_f64; n];
    for i in 0..n {
        z[i] = r[i] / diag[i];
    }
    let mut p = z.clone();
    let mut q = vec![0.0_f64; n];
    let mut rho = dot(&r, &z);
    let mut rel = 1.0_f64;

    for iteration in 1..=u64::from(max_iterations) {
        if cancel.is_cancelled() {
            return Err(SolverError::Cancelled(Cancelled));
        }
        spmv_symmetric_parallel(a, &p, &mut q);
        let pap = dot(&p, &q);
        if !pap.is_finite() || pap <= 0.0 {
            return Err(SolverError::NotPositiveDefinite);
        }
        let alpha = rho / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * q[i];
        }
        let r_norm = dot(&r, &r).sqrt();
        rel = r_norm / b_norm;
        on_iteration(iteration, rel);
        if rel <= tolerance {
            // Recompute the true residual to guard against drift.
            spmv_symmetric_parallel(a, &x, &mut q);
            let true_r: Vec<f64> = b.iter().zip(&q).map(|(bi, qi)| bi - qi).collect();
            let true_rel = dot(&true_r, &true_r).sqrt() / b_norm;
            if true_rel <= tolerance {
                return Ok((
                    x,
                    PcgStats {
                        iterations: iteration,
                        residual: true_rel,
                        converged: true,
                    },
                ));
            }
            // Residual drift prevented reaching the tolerance: restart CG
            // from the current iterate with the true residual.
            r = true_r;
            for i in 0..n {
                z[i] = r[i] / diag[i];
            }
            p.copy_from_slice(&z);
            rho = dot(&r, &z);
            rel = true_rel;
            continue;
        }
        for i in 0..n {
            z[i] = r[i] / diag[i];
        }
        let rho_new = dot(&r, &z);
        if !rho_new.is_finite() || rho == 0.0 {
            return Err(SolverError::NotPositiveDefinite);
        }
        let beta = rho_new / rho;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rho = rho_new;
    }

    Err(SolverError::NotConverged {
        iterations: u64::from(max_iterations),
        residual: rel,
    })
}

#[cfg(test)]
mod tests {
    use faer::sparse::Triplet;

    use super::*;

    fn poisson(n: usize) -> SpMat {
        let mut triplets: Vec<Triplet<usize, usize, f64>> = Vec::new();
        for i in 0..n {
            triplets.push(Triplet::new(i, i, 2.0));
            if i > 0 {
                triplets.push(Triplet::new(i, i - 1, -1.0));
                triplets.push(Triplet::new(i - 1, i, -1.0));
            }
        }
        SpMat::try_new_from_triplets(n, n, &triplets).expect("valid triplets")
    }

    #[test]
    fn pcg_matches_poisson_solution() {
        let n = 50;
        let a = poisson(n);
        let b = vec![1.0; n];
        let cancel = CancelToken::new();
        let (x, stats) = pcg_solve(
            &a,
            &b,
            &PcgOptions {
                tolerance: 1e-12,
                max_iterations: 2000,
            },
            &cancel,
            &mut |_, _| {},
        )
        .expect("PCG solves SPD Poisson");
        assert!(stats.converged);
        for (i, &xi) in x.iter().enumerate() {
            let expected = (i + 1) as f64 * (n - i) as f64 / 2.0;
            assert!((xi - expected).abs() <= 1e-6 * expected.abs().max(1.0));
        }
    }

    #[test]
    fn pcg_zero_rhs_returns_zero() {
        let a = poisson(10);
        let cancel = CancelToken::new();
        let (x, stats) = pcg_solve(
            &a,
            &[0.0; 10],
            &PcgOptions::default(),
            &cancel,
            &mut |_, _| {},
        )
        .expect("zero rhs");
        assert!(x.iter().all(|&v| v == 0.0));
        assert_eq!(stats.iterations, 0);
    }

    #[test]
    fn pcg_detects_indefinite_matrix() {
        let a = SpMat::try_new_from_triplets(
            2,
            2,
            &[Triplet::new(0, 0, -1.0), Triplet::new(1, 1, 1.0)],
        )
        .expect("matrix");
        let cancel = CancelToken::new();
        let err = pcg_solve(
            &a,
            &[1.0, 1.0],
            &PcgOptions::default(),
            &cancel,
            &mut |_, _| {},
        )
        .unwrap_err();
        assert!(matches!(err, SolverError::NotPositiveDefinite));
    }

    #[test]
    fn pcg_reports_not_converged() {
        let n = 100;
        let a = poisson(n);
        let cancel = CancelToken::new();
        let err = pcg_solve(
            &a,
            &vec![1.0; n],
            &PcgOptions {
                tolerance: 1e-15,
                max_iterations: 1,
            },
            &cancel,
            &mut |_, _| {},
        )
        .unwrap_err();
        assert!(matches!(err, SolverError::NotConverged { .. }));
    }

    #[test]
    fn pcg_cancels() {
        let n = 50;
        let a = poisson(n);
        let cancel = CancelToken::new();
        cancel.cancel();
        let err = pcg_solve(
            &a,
            &vec![1.0; n],
            &PcgOptions::default(),
            &cancel,
            &mut |_, _| {},
        )
        .unwrap_err();
        assert!(matches!(err, SolverError::Cancelled(_)));
    }
}
