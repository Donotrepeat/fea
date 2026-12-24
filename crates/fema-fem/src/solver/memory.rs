//! Direct-solve memory estimation and machine memory budgets.
//!
//! Sparse Cholesky fill-in for large 3D meshes can dwarf the assembled
//! matrix. [`estimate_spd_factor_memory`] computes the symbolic fill count
//! (`nnz(L)`) with AMD ordering **without** materialising `L` (only the
//! elimination tree and column counts are allocated), then converts that to
//! an estimated peak allocation for faer's numeric factor.
//!
//! [`solve_memory_budget`] turns `/proc/meminfo` (or an explicit
//! `[solver] max_memory_mb`) into a conservative budget so a doomed direct
//! solve is refused with a clear message instead of exhausting memory.

use faer::dyn_stack::{MemBuffer, MemStack};
use faer::sparse::SymbolicSparseColMatRef;
use faer::sparse::linalg::amd;
use faer::sparse::linalg::cholesky::simplicial;

use crate::pattern::SpMat;

use super::SolverError;

/// Safety margin applied on top of the raw factor size estimate.
const ESTIMATE_MARGIN: f64 = 0.15;
/// Fixed overhead for scratch buffers / permutations / supernode metadata.
const ESTIMATE_FIXED_BYTES: u64 = 64 * 1024 * 1024;
/// Fraction of currently available RAM a direct solve may target by default.
const AUTO_AVAILABLE_FRACTION: f64 = 0.70;

/// Estimated memory required by a sparse Cholesky factorization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FactorMemoryEstimate {
    /// Number of non-zeros in the Cholesky factor `L`.
    pub l_nnz: u64,
    /// Estimated peak additional memory [bytes], including the symbolic
    /// structure, numeric values, workspace and a safety margin.
    pub estimated_bytes: u64,
}

/// Machine memory snapshot used for automatic budgets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemoryInfo {
    /// Total physical RAM [bytes].
    pub total_bytes: u64,
    /// Currently available physical RAM [bytes] (`MemAvailable`), excluding
    /// swap on purpose: heavy swapping causes desktop-wide pressure stalls.
    pub available_bytes: u64,
    /// Total swap [bytes].
    pub swap_total_bytes: u64,
    /// Free swap [bytes].
    pub swap_free_bytes: u64,
}

impl MemoryInfo {
    /// Reads `/proc/meminfo`; returns `None` when unavailable or unparsable.
    #[must_use]
    pub fn read() -> Option<Self> {
        let text = std::fs::read_to_string("/proc/meminfo").ok()?;
        Self::parse_meminfo(&text)
    }

    /// Parses `/proc/meminfo` text (values are in kB).
    #[must_use]
    pub fn parse_meminfo(text: &str) -> Option<Self> {
        let mut total = None;
        let mut available = None;
        let mut swap_total = 0u64;
        let mut swap_free = 0u64;
        for line in text.lines() {
            let mut parts = line.split_whitespace();
            let Some(key) = parts.next() else { continue };
            let Some(value) = parts.next() else { continue };
            let Ok(kb) = value.parse::<u64>() else {
                continue;
            };
            let bytes = kb.saturating_mul(1024);
            match key {
                "MemTotal:" => total = Some(bytes),
                "MemAvailable:" => available = Some(bytes),
                "SwapTotal:" => swap_total = bytes,
                "SwapFree:" => swap_free = bytes,
                _ => {}
            }
        }
        Some(Self {
            total_bytes: total?,
            available_bytes: available?,
            swap_total_bytes: swap_total,
            swap_free_bytes: swap_free,
        })
    }
}

/// Effective memory budget for one direct factorization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemoryBudget {
    /// Maximum estimated bytes allowed for the factor.
    pub limit_bytes: u64,
    /// Machine available memory that informed the budget, when known.
    pub available_bytes: Option<u64>,
}

/// Computes the effective budget: the smaller of the user's explicit
/// `max_memory_mb` and 70 % of currently available RAM.
#[must_use]
pub fn solve_memory_budget(
    config_limit_mb: Option<u64>,
    info: Option<&MemoryInfo>,
) -> Option<MemoryBudget> {
    let config = config_limit_mb.map(|mb| mb.saturating_mul(1024 * 1024));
    let auto = info.map(|m| {
        (m.available_bytes as f64 * AUTO_AVAILABLE_FRACTION).clamp(0.0, u64::MAX as f64) as u64
    });
    let limit = match (config, auto) {
        (Some(c), Some(a)) => Some(c.min(a)),
        (Some(c), None) => Some(c),
        (None, Some(a)) => Some(a),
        (None, None) => None,
    }?;
    Some(MemoryBudget {
        limit_bytes: limit,
        available_bytes: info.map(|m| m.available_bytes),
    })
}

/// Estimates the peak memory of an SPD sparse Cholesky factorization of `a`
/// using AMD ordering, without materialising the factor pattern.
///
/// The matrix is assumed to store the full symmetric pattern (both
/// triangles), matching [`SpMat`] produced by the assembler.
///
/// # Errors
/// [`SolverError::Other`] if the ordering/symbolic analysis fails or an
/// internal index overflows; [`SolverError::MemoryBudget`]-style allocation
/// failures are reported as [`SolverError::Other`] here.
pub fn estimate_spd_factor_memory(a: &SpMat) -> Result<FactorMemoryEstimate, SolverError> {
    let n = a.nrows();
    if n == 0 {
        return Ok(FactorMemoryEstimate {
            l_nnz: 0,
            estimated_bytes: 0,
        });
    }
    if a.ncols() != n {
        return Err(SolverError::Other(format!(
            "matrix must be square, but is {}×{}",
            a.nrows(),
            a.ncols()
        )));
    }
    let symbolic = a.symbolic();
    let a_nnz = symbolic.compute_nnz();

    // AMD ordering on the original pattern (same order faer's
    // `factorize_symbolic_cholesky` computes).
    let mut perm = vec![0usize; n];
    let mut perm_inv = vec![0usize; n];
    {
        let req = amd::order_maybe_unsorted_scratch::<usize>(n, a_nnz);
        let mut mem = MemBuffer::try_new(req)
            .map_err(|_| SolverError::Other("out of memory during AMD ordering".to_owned()))?;
        amd::order_maybe_unsorted(
            &mut perm,
            &mut perm_inv,
            symbolic,
            amd::Control::default(),
            MemStack::new(&mut mem),
        )
        .map_err(|err| SolverError::Other(format!("AMD ordering failed: {err}")))?;
    }

    // Build the permuted strict-lower symbolic pattern (row < column) that
    // faer's `prefactorize_symbolic_cholesky` expects. We take each
    // undirected edge from the original full symmetric pattern once.
    let mut counts = vec![0usize; n];
    let (orig_col_ptr, orig_row_idx) = (symbolic.col_ptr(), symbolic.row_idx());
    for old_j in 0..n {
        for &old_i in &orig_row_idx[orig_col_ptr[old_j]..orig_col_ptr[old_j + 1]] {
            if old_i >= old_j {
                continue;
            }
            let ni = perm_inv[old_i];
            let nj = perm_inv[old_j];
            counts[ni.max(nj)] += 1;
        }
    }
    let mut col_ptr = vec![0usize; n + 1];
    for j in 0..n {
        col_ptr[j + 1] = col_ptr[j]
            .checked_add(counts[j])
            .ok_or_else(|| SolverError::Other("symbolic pattern index overflow".to_owned()))?;
    }
    let nnz = col_ptr[n];
    let mut row_idx = vec![0usize; nnz];
    let mut cursor = col_ptr[..n].to_vec();
    for old_j in 0..n {
        for &old_i in &orig_row_idx[orig_col_ptr[old_j]..orig_col_ptr[old_j + 1]] {
            if old_i >= old_j {
                continue;
            }
            let ni = perm_inv[old_i];
            let nj = perm_inv[old_j];
            let (lo, hi) = if ni < nj { (ni, nj) } else { (nj, ni) };
            row_idx[cursor[hi]] = lo;
            cursor[hi] += 1;
        }
    }
    drop(cursor);
    drop(counts);
    for j in 0..n {
        row_idx[col_ptr[j]..col_ptr[j + 1]].sort_unstable();
    }

    let mut etree = vec![0isize; n];
    let mut col_counts = vec![0usize; n];
    let permuted = SymbolicSparseColMatRef::new_checked(n, n, &col_ptr, None, &row_idx);
    {
        let req = simplicial::prefactorize_symbolic_cholesky_scratch::<usize>(n, nnz);
        let mut mem = MemBuffer::try_new(req).map_err(|_| {
            SolverError::Other("out of memory during symbolic Cholesky analysis".to_owned())
        })?;
        let _ = simplicial::prefactorize_symbolic_cholesky(
            &mut etree,
            &mut col_counts,
            permuted,
            MemStack::new(&mut mem),
        );
    }
    drop(etree);
    drop(row_idx);
    drop(col_ptr);
    let l_nnz = col_counts
        .iter()
        .try_fold(0u64, |acc, &c| acc.checked_add(c as u64))
        .ok_or_else(|| SolverError::Other("Cholesky fill count overflow".to_owned()))?;

    // faer stores both the symbolic row indices (usize = 8 bytes/entry) and
    // the numeric values (f64 = 8 bytes/entry), plus metadata and scratch.
    let raw = l_nnz
        .checked_mul(16)
        .and_then(|v| v.checked_add((n as u64).saturating_mul(16)))
        .and_then(|v| v.checked_add(ESTIMATE_FIXED_BYTES))
        .ok_or_else(|| SolverError::Other("Cholesky memory estimate overflow".to_owned()))?;
    let estimated_bytes = raw + (raw as f64 * ESTIMATE_MARGIN).ceil() as u64;
    Ok(FactorMemoryEstimate {
        l_nnz,
        estimated_bytes,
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
    fn parses_meminfo() {
        let text = "MemTotal:       16384000 kB\nMemAvailable:    8000000 kB\nSwapTotal:      16384000 kB\nSwapFree:        4000000 kB\n";
        let info = MemoryInfo::parse_meminfo(text).expect("parse");
        assert_eq!(info.total_bytes, 16_384_000 * 1024);
        assert_eq!(info.available_bytes, 8_000_000 * 1024);
        assert_eq!(info.swap_total_bytes, 16_384_000 * 1024);
        assert_eq!(info.swap_free_bytes, 4_000_000 * 1024);
    }

    #[test]
    fn budget_takes_minimum_of_config_and_available() {
        let info = MemoryInfo {
            total_bytes: 16 * 1024 * 1024 * 1024,
            available_bytes: 10 * 1024 * 1024 * 1024,
            swap_total_bytes: 0,
            swap_free_bytes: 0,
        };
        let auto = solve_memory_budget(None, Some(&info)).expect("auto budget");
        assert_eq!(auto.limit_bytes, 7 * 1024 * 1024 * 1024);
        let capped = solve_memory_budget(Some(1024), Some(&info)).expect("capped");
        assert_eq!(capped.limit_bytes, 1024 * 1024 * 1024);
        let config_only = solve_memory_budget(Some(512), None).expect("config");
        assert_eq!(config_only.limit_bytes, 512 * 1024 * 1024);
        assert!(solve_memory_budget(None, None).is_none());
    }

    #[test]
    fn estimates_poisson_fill_accurately() {
        let n = 100;
        let estimate = estimate_spd_factor_memory(&poisson(n)).expect("estimate");
        // A tridiagonal matrix is a tree: no fill, nnz(L) == 2n - 1.
        assert_eq!(estimate.l_nnz, (2 * n - 1) as u64);
        assert!(estimate.estimated_bytes > estimate.l_nnz * 16);
    }

    #[test]
    fn estimate_matches_faer_symbolic_fill_on_2d_grid() {
        use faer::Side;
        use faer::sparse::linalg::cholesky::{
            CholeskySymbolicParams, SymmetricOrdering, factorize_symbolic_cholesky,
        };

        let n = 12usize;
        let idx = |i: usize, j: usize| j * n + i;
        let mut triplets: Vec<Triplet<usize, usize, f64>> = Vec::new();
        for j in 0..n {
            for i in 0..n {
                let c = idx(i, j);
                triplets.push(Triplet::new(c, c, 4.0));
                if i > 0 {
                    triplets.push(Triplet::new(c, idx(i - 1, j), -1.0));
                    triplets.push(Triplet::new(idx(i - 1, j), c, -1.0));
                }
                if j > 0 {
                    triplets.push(Triplet::new(c, idx(i, j - 1), -1.0));
                    triplets.push(Triplet::new(idx(i, j - 1), c, -1.0));
                }
            }
        }
        let a = SpMat::try_new_from_triplets(n * n, n * n, &triplets).expect("grid matrix");
        let estimate = estimate_spd_factor_memory(&a).expect("estimate");
        let symbolic = factorize_symbolic_cholesky(
            a.symbolic(),
            Side::Lower,
            SymmetricOrdering::Amd,
            CholeskySymbolicParams::default(),
        )
        .expect("faer symbolic");
        assert_eq!(estimate.l_nnz, symbolic.len_val() as u64);
    }
}
