//! Sparse linear solver wrapper — task M1-08.
//!
//! Thin, form-validated wrapper around faer's sparse direct solvers
//! (contracts §9.5):
//!
//! * `FactorKind::Spd` — sparse Cholesky `LLᵀ` with AMD fill-reducing ordering
//!   (`SparseColMat::sp_cholesky(Side::Lower)`).
//! * `FactorKind::General` — sparse LU with partial pivoting
//!   (`SparseColMat::sp_lu`).
//!
//! Both factorizations own their symbolic structure, so a single
//! [`SparseFactor`] can be reused for many solves of the same matrix.
//!
//! On top of the raw factorization this module provides a direct-factor
//! memory estimate ([`estimate_spd_factor_memory`]), a machine budget
//! ([`solve_memory_budget`]), and the SPD method selector
//! [`solve_spd_system`] that chooses between direct Cholesky and
//! Jacobi-preconditioned CG ([`pcg_solve`]) according to `[solver] method`
//! and the budget.

mod memory;
mod pcg;

use std::time::Instant;

use faer::sparse::linalg::solvers::{Llt, Lu};
// faer keeps the public solve trait in the dense `linalg::solvers` module; the
// sparse factor types implement it through `SolveCore`.
use faer::linalg::solvers::Solve;
use faer::{MatMut, Side};
use fema_core::CancelToken;
use fema_core::case::{SolverMethod, SolverSpec};
use thiserror::Error;
use tracing::debug;

use crate::pattern::SpMat;

pub use memory::{
    FactorMemoryEstimate, MemoryBudget, MemoryInfo, estimate_spd_factor_memory, solve_memory_budget,
};
pub use pcg::{DEFAULT_PCG_MAX_ITERATIONS, DEFAULT_PCG_TOLERANCE, PcgOptions, PcgStats, pcg_solve};

/// Which kind of factorization to build for a sparse linear system.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FactorKind {
    /// Symmetric positive definite matrix: sparse Cholesky (`LLᵀ`, AMD ordering).
    Spd,
    /// Square, not necessarily symmetric matrix: sparse LU with partial pivoting.
    General,
}

/// Errors from sparse factorization and solving.
#[derive(Debug, Error)]
pub enum SolverError {
    /// Cholesky failed on a non-positive pivot of `A`.
    #[error(
        "matrix is not positive definite (model is probably insufficiently \
         constrained: rigid-body motion possible)"
    )]
    NotPositiveDefinite,
    /// The matrix is singular (rank deficient).
    #[error("matrix is singular")]
    Singular,
    /// The direct factorization is estimated to need more memory than the
    /// configured/automatic budget.
    #[error(
        "direct sparse solve needs about {needed_gib:.2} GiB ({l_nnz} factor \
         non-zeros), but the memory budget is {budget_gib:.2} GiB; {hint}"
    )]
    MemoryBudget {
        /// Estimated peak allocation for the factor [bytes].
        needed_bytes: u64,
        /// Effective budget [bytes].
        budget_bytes: u64,
        /// Estimated `nnz(L)`.
        l_nnz: u64,
        /// Estimated size in GiB (for display).
        needed_gib: f64,
        /// Effective budget in GiB (for display).
        budget_gib: f64,
        /// User-facing remediation hint.
        hint: String,
    },
    /// The iterative solver did not reach the requested tolerance within the
    /// iteration limit.
    #[error(
        "PCG did not converge in {iterations} iteration(s) (last relative \
         residual {residual:.3e}); increase [solver] pcg_max_iterations or \
         [solver] pcg_tolerance"
    )]
    NotConverged {
        /// Iterations performed.
        iterations: u64,
        /// Last relative residual.
        residual: f64,
    },
    /// The run was cancelled.
    #[error(transparent)]
    Cancelled(#[from] fema_core::Cancelled),
    /// Any other factorization failure (allocation failure, bad shape, …).
    #[error("factorization failed: {0}")]
    Other(String),
}

impl SolverError {
    /// Maps a sparse-Cholesky failure to a [`SolverError`].
    fn from_llt(err: faer::sparse::linalg::LltError) -> Self {
        match err {
            faer::sparse::linalg::LltError::Numeric(_) => SolverError::NotPositiveDefinite,
            faer::sparse::linalg::LltError::Generic(e) => {
                SolverError::Other(format!("sparse Cholesky failed: {e}"))
            }
        }
    }

    /// Maps a sparse-LU failure to a [`SolverError`].
    fn from_lu(err: faer::sparse::linalg::LuError) -> Self {
        match err {
            faer::sparse::linalg::LuError::SymbolicSingular { index } => {
                debug!("singular pivot at column {index} during sparse LU factorization");
                SolverError::Singular
            }
            faer::sparse::linalg::LuError::Generic(e) => {
                SolverError::Other(format!("sparse LU failed: {e}"))
            }
        }
    }
}

/// The concrete faer factorization held by a [`SparseFactor`].
#[derive(Debug, Clone)]
enum Factor {
    /// Sparse Cholesky factor.
    Llt(Llt<usize, f64>),
    /// Sparse LU factor (boxed: faer's `Lu` is far larger than `Llt`).
    Lu(Box<Lu<usize, f64>>),
}

/// A factorized sparse matrix ready for repeated in-place solves.
///
/// Created with [`SparseFactor::factorize`]; the factorization is `O(nnz)`-ish
/// for SPD and includes the AMD fill-reducing ordering for Cholesky.
#[derive(Debug, Clone)]
pub struct SparseFactor {
    n: usize,
    inner: Factor,
}

impl SparseFactor {
    /// Factorizes `a`.
    ///
    /// * [`FactorKind::Spd`] — sparse Cholesky on the lower half
    ///   (`Side::Lower`); returns [`SolverError::NotPositiveDefinite`] when a
    ///   non-positive pivot is encountered.
    /// * [`FactorKind::General`] — sparse LU with partial pivoting; returns
    ///   [`SolverError::Singular`] when the matrix is rank deficient.
    pub fn factorize(a: &SpMat, kind: FactorKind) -> Result<Self, SolverError> {
        if a.nrows() != a.ncols() {
            return Err(SolverError::Other(format!(
                "matrix must be square, but is {}×{}",
                a.nrows(),
                a.ncols()
            )));
        }

        let nnz = a.val().len();
        let t0 = Instant::now();
        let inner = match kind {
            FactorKind::Spd => {
                Factor::Llt(a.sp_cholesky(Side::Lower).map_err(SolverError::from_llt)?)
            }
            FactorKind::General => Factor::Lu(Box::new(a.sp_lu().map_err(SolverError::from_lu)?)),
        };
        debug!(
            kind = ?kind,
            n = a.nrows(),
            nnz,
            duration_us = t0.elapsed().as_micros() as u64,
            "sparse factorization done"
        );
        Ok(Self {
            inner,
            n: a.nrows(),
        })
    }

    /// Factorizes `a` after checking an SPD factor's estimated memory against
    /// `budget` (when supplied).
    ///
    /// Production call sites should prefer this over [`SparseFactor::factorize`]
    /// so an oversized direct solve fails fast with
    /// [`SolverError::MemoryBudget`] instead of exhausting machine memory.
    pub fn factorize_checked(
        a: &SpMat,
        kind: FactorKind,
        budget: Option<&MemoryBudget>,
    ) -> Result<Self, SolverError> {
        if kind == FactorKind::Spd
            && let Some(budget) = budget
        {
            let estimate = estimate_spd_factor_memory(a)?;
            if estimate.estimated_bytes > budget.limit_bytes {
                return Err(memory_budget_error(a, estimate, budget));
            }
        }
        Self::factorize(a, kind)
    }

    /// The factorization kind this factor was built with.
    pub fn kind(&self) -> FactorKind {
        match self.inner {
            Factor::Llt(_) => FactorKind::Spd,
            Factor::Lu(_) => FactorKind::General,
        }
    }

    /// Dimension of the factorized system (same as the matrix order).
    pub fn n(&self) -> usize {
        self.n
    }

    /// Solves `A x = b` in place: on return `b` holds the solution `x`.
    ///
    /// Panics if `b.len() != self.n()` — a stretched `b` is a programming
    /// error, not runtime data.
    pub fn solve_in_place(&self, b: &mut [f64]) {
        assert_eq!(
            b.len(),
            self.n,
            "right-hand side has wrong length: expected {}, got {}",
            self.n,
            b.len()
        );
        self.solve_columns(MatMut::from_column_major_slice_mut(b, self.n, 1));
    }

    /// Solves `A x_k = cols[k]` for each column `k` in place.
    ///
    /// Panics if any column has length other than `self.n()`.
    pub fn solve_many_in_place(&self, cols: &mut [Vec<f64>]) {
        for (k, col) in cols.iter_mut().enumerate() {
            assert_eq!(
                col.len(),
                self.n,
                "right-hand side column {k} has wrong length: expected {}, got {}",
                self.n,
                col.len()
            );
        }
        for col in cols.iter_mut() {
            let n = self.n;
            let view = MatMut::from_column_major_slice_mut(col, n, 1);
            self.solve_columns(view);
        }
    }

    /// Runs the faer triangular solve on one right-hand-side block.
    fn solve_columns(&self, rhs: MatMut<'_, f64>) {
        match &self.inner {
            Factor::Llt(f) => Solve::solve_in_place(f, rhs),
            Factor::Lu(f) => Solve::solve_in_place(&**f, rhs),
        }
    }
}

fn memory_budget_error(
    _a: &SpMat,
    estimate: FactorMemoryEstimate,
    budget: &MemoryBudget,
) -> SolverError {
    const GIB: f64 = 1024.0 * 1024.0 * 1024.0;
    SolverError::MemoryBudget {
        needed_bytes: estimate.estimated_bytes,
        budget_bytes: budget.limit_bytes,
        l_nnz: estimate.l_nnz,
        needed_gib: estimate.estimated_bytes as f64 / GIB,
        budget_gib: budget.limit_bytes as f64 / GIB,
        hint: "reduce the mesh size, raise [solver] max_memory_mb, or switch \
               [solver] method to \"pcg\""
            .to_owned(),
    }
}

/// Which linear-solve method was actually used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinearMethod {
    /// Direct sparse Cholesky factorization.
    Direct,
    /// Jacobi-preconditioned conjugate gradient.
    Pcg,
}

impl LinearMethod {
    /// Lower-case label for logs.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Direct => "direct",
            Self::Pcg => "pcg",
        }
    }
}

/// Options for [`solve_spd_system`], built from `[solver]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpdSolveOptions {
    /// `auto`, `direct` or `pcg`.
    pub method: SolverMethod,
    /// Explicit direct-factor memory cap [MiB], if any.
    pub max_memory_mb: Option<u64>,
    /// PCG parameters.
    pub pcg: PcgOptions,
}

impl Default for SpdSolveOptions {
    fn default() -> Self {
        Self {
            method: SolverMethod::Auto,
            max_memory_mb: None,
            pcg: PcgOptions::default(),
        }
    }
}

impl SpdSolveOptions {
    /// Reads the SPD linear-solver knobs from a case `[solver]` table.
    #[must_use]
    pub fn from_solver_spec(spec: &SolverSpec) -> Self {
        Self {
            method: spec.method.unwrap_or_default(),
            max_memory_mb: spec.max_memory_mb,
            pcg: PcgOptions {
                tolerance: spec.pcg_tolerance.unwrap_or(DEFAULT_PCG_TOLERANCE),
                max_iterations: spec
                    .pcg_max_iterations
                    .unwrap_or(DEFAULT_PCG_MAX_ITERATIONS),
            },
        }
    }
}

/// Resolved method choice and diagnostics for an SPD system.
#[derive(Debug, Clone, Copy)]
pub struct SpdSolvePlan {
    /// Chosen method.
    pub method: LinearMethod,
    /// Estimated direct-factor memory.
    pub factor_estimate: FactorMemoryEstimate,
    /// Effective memory budget, when known.
    pub budget: Option<MemoryBudget>,
}

/// Resolves `auto`/`direct`/`pcg` against the direct-factor memory estimate.
///
/// # Errors
/// [`SolverError::MemoryBudget`] when `method = direct` and the estimate
/// exceeds the budget, or an estimator failure.
pub fn plan_spd_solve(a: &SpMat, opts: &SpdSolveOptions) -> Result<SpdSolvePlan, SolverError> {
    let factor_estimate = estimate_spd_factor_memory(a)?;
    let info = MemoryInfo::read();
    let budget = solve_memory_budget(opts.max_memory_mb, info.as_ref());
    let over_budget = budget.is_some_and(|b| factor_estimate.estimated_bytes > b.limit_bytes);
    let method = match opts.method {
        SolverMethod::Pcg => LinearMethod::Pcg,
        SolverMethod::Direct => {
            if over_budget {
                let budget = budget.expect("over_budget implies a budget");
                return Err(memory_budget_error(a, factor_estimate, &budget));
            }
            LinearMethod::Direct
        }
        SolverMethod::Auto => {
            if over_budget {
                LinearMethod::Pcg
            } else {
                LinearMethod::Direct
            }
        }
    };
    Ok(SpdSolvePlan {
        method,
        factor_estimate,
        budget,
    })
}

/// Result of an SPD solve including method-selection diagnostics.
#[derive(Debug, Clone)]
pub struct SpdSolveOutcome {
    /// Solution vector `x`.
    pub solution: Vec<f64>,
    /// Method actually used.
    pub method_used: LinearMethod,
    /// Direct-factor memory estimate (computed for both methods).
    pub factor_estimate: FactorMemoryEstimate,
    /// Effective memory budget, when one could be determined.
    pub budget: Option<MemoryBudget>,
    /// PCG iteration statistics when PCG ran.
    pub pcg_stats: Option<PcgStats>,
}

/// Solves an SPD system `A x = b`, selecting direct Cholesky or PCG according
/// to `opts` and the memory budget.
///
/// `on_pcg_iteration` is called after each PCG iteration with `(iteration,
/// relative residual)`.
///
/// # Errors
/// * [`SolverError::MemoryBudget`] when `method = direct` and the factor
///   estimate exceeds the budget.
/// * [`SolverError::NotPositiveDefinite`] from either solver.
/// * [`SolverError::NotConverged`] when PCG exhausts its iteration budget.
/// * [`SolverError::Cancelled`] when `cancel` fires during PCG.
pub fn solve_spd_system(
    a: &SpMat,
    b: Vec<f64>,
    opts: &SpdSolveOptions,
    cancel: &CancelToken,
    on_pcg_iteration: &mut dyn FnMut(u64, f64),
) -> Result<SpdSolveOutcome, SolverError> {
    let plan = plan_spd_solve(a, opts)?;
    solve_spd_with_plan(a, b, opts, plan, cancel, on_pcg_iteration)
}

/// Solves `A x = b` using an already-resolved [`SpdSolvePlan`] (avoids
/// repeating the symbolic memory estimate when the caller already logged it).
///
/// # Errors
/// See [`solve_spd_system`].
pub fn solve_spd_with_plan(
    a: &SpMat,
    mut b: Vec<f64>,
    opts: &SpdSolveOptions,
    plan: SpdSolvePlan,
    cancel: &CancelToken,
    on_pcg_iteration: &mut dyn FnMut(u64, f64),
) -> Result<SpdSolveOutcome, SolverError> {
    if a.nrows() != a.ncols() || b.len() != a.nrows() {
        return Err(SolverError::Other(format!(
            "shape mismatch: matrix {}×{}, rhs {}",
            a.nrows(),
            a.ncols(),
            b.len()
        )));
    }
    if plan.method == LinearMethod::Pcg {
        let (solution, stats) = pcg_solve(a, &b, &opts.pcg, cancel, on_pcg_iteration)?;
        return Ok(SpdSolveOutcome {
            solution,
            method_used: LinearMethod::Pcg,
            factor_estimate: plan.factor_estimate,
            budget: plan.budget,
            pcg_stats: Some(stats),
        });
    }

    if let Some(budget) = plan.budget.as_ref()
        && plan.factor_estimate.estimated_bytes > budget.limit_bytes
    {
        return Err(memory_budget_error(a, plan.factor_estimate, budget));
    }
    let factor = SparseFactor::factorize(a, FactorKind::Spd)?;
    factor.solve_in_place(&mut b);
    Ok(SpdSolveOutcome {
        solution: b,
        method_used: LinearMethod::Direct,
        factor_estimate: plan.factor_estimate,
        budget: plan.budget,
        pcg_stats: None,
    })
}

/// A square linear operator `y = A · x`, used where only its action on a
/// vector is required (e.g. iterative methods and eigensolvers).
pub trait LinearOperator: Sync {
    /// Dimension of the operator (it acts on vectors of this length).
    fn n(&self) -> usize;

    /// Computes `y = A · x`, overwriting `y`.
    ///
    /// `x` and `y` must both have length [`LinearOperator::n`].
    fn apply(&self, x: &[f64], y: &mut [f64]);
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use faer::sparse::Triplet;

    /// Builds a square CSC matrix from `(row, col, value)` triplets.
    fn spmat(n: usize, entries: &[(usize, usize, f64)]) -> SpMat {
        let triplets: Vec<_> = entries
            .iter()
            .map(|&(row, col, val)| Triplet::new(row, col, val))
            .collect();
        SpMat::try_new_from_triplets(n, n, &triplets).expect("triplets are valid")
    }

    /// Full-storage tridiagonal discrete 1D Laplacian (n×n, 2 on the diagonal,
    /// −1 on both sub- and super-diagonal).
    fn poisson(n: usize) -> SpMat {
        let mut entries = Vec::new();
        for i in 0..n {
            entries.push((i, i, 2.0));
            if i > 0 {
                entries.push((i, i - 1, -1.0));
            }
            if i + 1 < n {
                entries.push((i, i + 1, -1.0));
            }
        }
        spmat(n, &entries)
    }

    /// Discrete solution of `A u = 1` for the tridiagonal Laplacian:
    /// `u_i = i·(n+1−i)/2` for 1-based `i`, i.e. `u_i = (i+1)(n−i)/2` 0-based.
    fn poisson_solution(i: usize, n: usize) -> f64 {
        (i + 1) as f64 * (n - i) as f64 / 2.0
    }

    #[test]
    fn spd_poisson_matches_analytic_solution() {
        let n = 100;
        let a = poisson(n);
        let factor = SparseFactor::factorize(&a, FactorKind::Spd).expect("Poisson matrix is SPD");
        assert_eq!(factor.kind(), FactorKind::Spd);
        assert_eq!(factor.n(), n);

        let mut b = vec![1.0_f64; n];
        factor.solve_in_place(&mut b);
        for (i, x) in b.iter().enumerate() {
            // Tolerance 1e-10: analytic discrete solution, well above f64
            // roundoff (values ≤ 1275).
            assert_relative_eq!(x, &poisson_solution(i, n), max_relative = 1e-10);
        }
    }

    #[test]
    fn spd_failure_gives_not_positive_definite() {
        // Eigenvalues 3 and −1: the indefinite [[1, 2], [2, 1]] matrix.
        let a = spmat(2, &[(0, 0, 1.0), (0, 1, 2.0), (1, 0, 2.0), (1, 1, 1.0)]);
        let err = SparseFactor::factorize(&a, FactorKind::Spd).unwrap_err();
        assert!(matches!(err, SolverError::NotPositiveDefinite));
    }

    #[test]
    fn general_nonsymmetric_solves() {
        let a = spmat(
            3,
            &[
                (0, 0, 4.0),
                (0, 1, 1.0),
                (0, 2, 2.0),
                (1, 0, 3.0),
                (1, 1, 5.0),
                (1, 2, 1.0),
                (2, 0, 1.0),
                (2, 1, 6.0),
                (2, 2, 3.0),
            ],
        );
        let factor = SparseFactor::factorize(&a, FactorKind::General).expect("matrix nonsingular");
        assert_eq!(factor.kind(), FactorKind::General);
        assert_eq!(factor.n(), 3);

        let b = [1.0, 2.0, 3.0];
        let mut x = b;
        factor.solve_in_place(&mut x);

        // Verify A·x == b directly (det(A) = 54, so solutions are O(1)).
        // Tolerance 1e-10: direct solve residual check.
        let rows = [[4.0, 1.0, 2.0], [3.0, 5.0, 1.0], [1.0, 6.0, 3.0]];
        for (row, bi) in rows.iter().zip(&b) {
            let ax: f64 = row.iter().zip(&x).map(|(a, x)| a * x).sum();
            assert_relative_eq!(ax, bi, max_relative = 1e-10);
        }
    }

    #[test]
    fn singular_matrix_is_reported_by_general() {
        // Column 1 is all zeros → rank deficient.
        let a = spmat(
            3,
            &[
                (0, 0, 1.0),
                (0, 2, 2.0),
                (1, 0, 1.0),
                (2, 0, 0.0),
                (2, 2, 3.0),
            ],
        );
        let err = SparseFactor::factorize(&a, FactorKind::General).unwrap_err();
        assert!(matches!(err, SolverError::Singular));
    }

    #[test]
    fn solve_many_in_place_solves_each_column() {
        let n = 100;
        let factor = SparseFactor::factorize(&poisson(n), FactorKind::Spd).expect("SPD");
        // Two independent Poisson right-hand sides: the analytic solutions are
        // u = 1 and u = 2 (u_i scaled by the RHS width), since A⁻¹ is linear.
        let mut cols = vec![vec![1.0; n], vec![2.0; n]];
        factor.solve_many_in_place(&mut cols);

        for (width, col) in [1.0, 2.0].iter().zip(&cols) {
            for (i, x) in col.iter().enumerate() {
                // Tolerance 1e-10: linearity of A⁻¹, scaled RHS gives scaled
                // solution.
                assert_relative_eq!(x, &(width * poisson_solution(i, n)), max_relative = 1e-10);
            }
        }
    }
}
