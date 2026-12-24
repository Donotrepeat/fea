//! Parallel numeric assembly — task M1-07 (contracts §9.4).
//!
//! Given the [`SparsityPattern`](crate::pattern::SparsityPattern) from task
//! M1-06, [`assemble`] computes the system matrix and right-hand side in
//! equation space. Element dofs are expanded through [`DofMap::terms`]
//! (`(equations, coefficients)` pairs), so every term pair of the local dofs
//! i, j scatters
//!
//! ```text
//! K[eq_p, eq_q] += c_p·c_q·ke_ij
//! ```
//!
//! into the pattern, and the right-hand side picks up both the element load
//! and the *lifting* term that moves non-zero prescribed values to the right
//! side:
//!
//! ```text
//! rhs[eq_p] += c_p·(fe_i − Σ_{j prescribed} ke_ij·u_j)
//! ```
//!
//! Both scatter targets are `f64` slots summed by many threads, so values
//! live in `AtomicU64` cells holding the f64 bit pattern, updated with a
//! compare-and-swap add loop (no `unsafe`, see [`atomic_add_f64`]). Element
//! work is distributed with rayon over chunks of 1024 element indices; the
//! [`CancelToken`] is checked once per chunk.
//!
//! [`element_residual`] recomputes `r = Σ_e ke·u_e − fe` in the
//! physical/virtual dof space (no [`DofMap`]) for reaction and heat-flow
//! extraction, and [`spmv`] is a serial CSC matrix-vector product.

use std::sync::atomic::{AtomicU64, Ordering};

use fema_core::CancelToken;
use rayon::prelude::*;

use crate::dofmap::DofMap;
use crate::error::FemError;
use crate::pattern::{SpMat, SparsityPattern};

/// Number of elements handled per rayon work item.
///
/// Large enough that the per-chunk bookkeeping (one buffer init, one
/// cancellation check) is negligible; small enough for responsive
/// cancellation (a few ms of typical element work per chunk).
const ELEMENT_CHUNK: usize = 1024;

/// Scratch buffers for one element during assembly (contracts §9.4).
///
/// The element routine fills all three for its element; the assembler clears
/// the buffer before every call, so routines may append freely.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ElementBuffer {
    /// Physical/virtual dofs of the element, in the order matching `ke`.
    pub dofs: Vec<usize>,
    /// Element stiffness matrix, row-major n×n with `n = dofs.len()`.
    pub ke: Vec<f64>,
    /// Element load vector, length `n` (may stay empty, meaning all zero).
    pub fe: Vec<f64>,
}

impl ElementBuffer {
    /// Creates an empty buffer.
    pub fn new() -> Self {
        Self::default()
    }

    /// Empties all three buffers so the next element can fill them.
    pub fn clear(&mut self) {
        self.dofs.clear();
        self.ke.clear();
        self.fe.clear();
    }
}

/// Assembled system: sparse matrix and right-hand side, both in equation
/// space (contracts §9.4). The right-hand side includes the lifting of
/// prescribed values (−K_ep·u_p).
#[derive(Debug, Clone)]
pub struct AssembledSystem {
    /// Sparse system matrix (full storage, both triangles).
    pub matrix: SpMat,
    /// Right-hand side in equation space, length `dofmap.n_eq()`.
    pub rhs: Vec<f64>,
}

/// Atomically adds `v` to the f64 stored as bits in `slot`.
///
/// A f64 add is not atomic, so the value is CAS-added through its bit
/// pattern: load the current bits, compute the new sum, and swap it in; on a
/// lost race the loop retries with the freshest bits. Relaxed ordering
/// suffices — the slots are independent and the final values are only read
/// after the rayon join.
fn atomic_add_f64(slot: &AtomicU64, v: f64) {
    let mut cur = slot.load(Ordering::Relaxed);
    loop {
        let new = (f64::from_bits(cur) + v).to_bits();
        match slot.compare_exchange_weak(cur, new, Ordering::Relaxed, Ordering::Relaxed) {
            Ok(_) => break,
            Err(actual) => cur = actual,
        }
    }
}

/// Validates the buffer an element routine just filled.
///
/// Panics on a shape mismatch: the element routine owns its buffer layout,
/// so a wrong `ke`/`fe` length is a programming error, not runtime data.
fn check_element_buffer(e: usize, buf: &ElementBuffer) -> usize {
    let n = buf.dofs.len();
    assert!(
        buf.ke.len() == n * n,
        "element {e} produced {} stiffness entries, but its {n} dofs need \
         {n}² = {} (row-major n×n)",
        buf.ke.len(),
        n * n
    );
    assert!(
        buf.fe.is_empty() || buf.fe.len() == n,
        "element {e} produced {} load entries, but its {n} dofs need 0 \
         (all-zero) or {n}",
        buf.fe.len()
    );
    n
}

/// Parallel numeric assembly into the precomputed pattern (contracts §9.4).
///
/// `elem(e, buf)` fills `buf.dofs`, `buf.ke` (row-major n×n) and `buf.fe`
/// for element `e`; the assembler clears the buffer before every call. The
/// dofs are expanded through `dofmap` (prescribed dofs drop out, linear dofs
/// contribute their masters' equations), matching
/// [`SparsityPattern::build`]: an entry absent from the pattern with a
/// non-zero contribution panics, because pattern and element expansion are
/// built from the same dof lists.
///
/// `cancel` is checked on entry and once per 1024-element chunk; a cancelled
/// token aborts with [`FemError::Cancelled`].
///
/// # Panics
///
/// Panics if an element produces a `ke`/`fe` buffer whose shape does not
/// match its `dofs`, or scatters a non-zero term into an equation pair that
/// is missing from `pattern`.
pub fn assemble(
    pattern: &SparsityPattern,
    dofmap: &DofMap,
    n_elems: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync),
    cancel: &CancelToken,
) -> Result<AssembledSystem, FemError> {
    cancel.check()?;
    assert_eq!(
        pattern.n,
        dofmap.n_eq(),
        "pattern has {} equations but the DofMap has {}",
        pattern.n,
        dofmap.n_eq()
    );

    // Matrix values and rhs contributions are summed by racing threads, so
    // they live in atomic f64 bit slots.
    let values: Vec<AtomicU64> = (0..pattern.nnz()).map(|_| AtomicU64::new(0)).collect();
    let rhs: Vec<AtomicU64> = (0..dofmap.n_eq()).map(|_| AtomicU64::new(0)).collect();

    let indices: Vec<usize> = (0..n_elems).collect();
    indices.par_chunks(ELEMENT_CHUNK).try_for_each_init(
        ElementBuffer::new,
        |buf, chunk| -> Result<(), FemError> {
            cancel.check()?;
            for &e in chunk {
                assemble_element(buf, pattern, dofmap, e, elem, &values, &rhs)?;
            }
            Ok(())
        },
    )?;

    let values: Vec<f64> = values
        .into_iter()
        .map(|slot| f64::from_bits(slot.into_inner()))
        .collect();
    let rhs: Vec<f64> = rhs
        .into_iter()
        .map(|slot| f64::from_bits(slot.into_inner()))
        .collect();

    // faer 0.24: build the symbolic structure from the pattern parts, then
    // attach the numeric values.
    let symbolic = faer::sparse::SymbolicSparseColMat::new_checked(
        pattern.n,
        pattern.n,
        pattern.col_ptr.clone(),
        None,
        pattern.row_idx.clone(),
    );
    let matrix = faer::sparse::SparseColMat::new(symbolic, values);

    Ok(AssembledSystem { matrix, rhs })
}

/// Scatters one element's stiffness and load into the atomic slots.
fn assemble_element(
    buf: &mut ElementBuffer,
    pattern: &SparsityPattern,
    dofmap: &DofMap,
    e: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync),
    values: &[AtomicU64],
    rhs: &[AtomicU64],
) -> Result<(), FemError> {
    buf.clear();
    elem(e, buf)?;
    let n = check_element_buffer(e, buf);
    if n == 0 {
        return Ok(());
    }

    // Expanded equation terms and prescribed values of the local dofs.
    let mut eq_terms: Vec<(&[u32], &[f64])> = Vec::with_capacity(n);
    let mut prescribed: Vec<Option<f64>> = Vec::with_capacity(n);
    for &dof in &buf.dofs {
        eq_terms.push(dofmap.terms(dof));
        prescribed.push(dofmap.prescribed_value(dof));
    }

    // Stiffness: K[eq_p, eq_q] += c_p·c_q·ke_ij for every term pair of the
    // local dofs i, j.
    for (i, ke_row) in buf.ke.chunks_exact(n).enumerate() {
        let (eqs_i, coefs_i) = eq_terms[i];
        for (j, &ke_ij) in ke_row.iter().enumerate() {
            if ke_ij == 0.0 {
                continue;
            }
            let (eqs_j, coefs_j) = eq_terms[j];
            for (&eq_p, &c_p) in eqs_i.iter().zip(coefs_i) {
                for (&eq_q, &c_q) in eqs_j.iter().zip(coefs_j) {
                    let slot = match pattern.find(eq_p as usize, eq_q as usize) {
                        Some(slot) => slot,
                        None => panic!(
                            "element {e} scatters a non-zero stiffness term at \
                             equations ({eq_p}, {eq_q}) that is absent from the \
                             sparsity pattern"
                        ),
                    };
                    atomic_add_f64(&values[slot], c_p * c_q * ke_ij);
                }
            }
        }
    }

    // RHS: rhs[eq_p] += c_p·(fe_i − Σ_{j prescribed} ke_ij·u_j). The
    // prescribed-dof sum is the lifting term that moves non-zero prescribed
    // values to the right-hand side.
    for (i, ke_row) in buf.ke.chunks_exact(n).enumerate() {
        let mut contribution = buf.fe.get(i).copied().unwrap_or(0.0);
        for (&ke_ij, u_j) in ke_row.iter().zip(&prescribed) {
            if let Some(u_j) = u_j {
                contribution -= ke_ij * u_j;
            }
        }
        if contribution == 0.0 {
            continue;
        }
        let (eqs_i, coefs_i) = eq_terms[i];
        for (&eq_p, &c_p) in eqs_i.iter().zip(coefs_i) {
            atomic_add_f64(&rhs[eq_p as usize], c_p * contribution);
        }
    }
    Ok(())
}

/// `r = Σ_e ke·u_e − fe` in the physical/virtual dof space (contracts §9.4).
///
/// Element dofs are used **directly** (no [`DofMap`]): `u` has length
/// `n_total` and every dof id indexes it. Used for reaction and heat-flow
/// extraction at prescribed dofs. The element routine fills the same
/// [`ElementBuffer`] as [`assemble`]; the buffer is cleared before every
/// call.
///
/// # Panics
///
/// Panics if `u.len() != n_total`, if an element produces a `ke`/`fe` buffer
/// whose shape does not match its `dofs`, or pushes a dof outside `n_total`.
pub fn element_residual(
    n_total: usize,
    n_elems: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync),
    u: &[f64],
) -> Result<Vec<f64>, FemError> {
    assert_eq!(
        u.len(),
        n_total,
        "solution vector has wrong length: expected {n_total} (n_total), got {}",
        u.len()
    );

    // Per-rayon-fold accumulator: partial residual, a reusable element
    // buffer, and the first element error seen (if any).
    struct Fold {
        r: Vec<f64>,
        buf: ElementBuffer,
        err: Option<FemError>,
    }
    impl Fold {
        fn new(n_total: usize) -> Self {
            Self {
                r: vec![0.0; n_total],
                buf: ElementBuffer::new(),
                err: None,
            }
        }
    }

    let fold = (0..n_elems)
        .into_par_iter()
        .fold(
            || Fold::new(n_total),
            |mut fold, e| {
                if fold.err.is_none() {
                    fold.err =
                        residual_element(n_total, e, elem, u, &mut fold.r, &mut fold.buf).err();
                }
                fold
            },
        )
        .reduce(
            || Fold::new(n_total),
            |mut a, b| {
                for (x, y) in a.r.iter_mut().zip(&b.r) {
                    *x += *y;
                }
                if a.err.is_none() {
                    a.err = b.err;
                }
                a
            },
        );

    match fold.err {
        Some(err) => Err(err),
        None => Ok(fold.r),
    }
}

/// Accumulates one element's residual contribution `ke·u_e − fe`.
fn residual_element(
    n_total: usize,
    e: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync),
    u: &[f64],
    r: &mut [f64],
    buf: &mut ElementBuffer,
) -> Result<(), FemError> {
    buf.clear();
    elem(e, buf)?;
    let n = check_element_buffer(e, buf);
    if n == 0 {
        return Ok(());
    }
    for &dof in &buf.dofs {
        assert!(
            dof < n_total,
            "element {e} pushed dof {dof} outside the residual vector ({n_total} dofs)"
        );
    }

    // r_i += Σ_j ke_ij·u_j − fe_i, with physical/virtual dof ids directly.
    for (i, ke_row) in buf.ke.chunks_exact(n).enumerate() {
        let mut r_i = -buf.fe.get(i).copied().unwrap_or(0.0);
        for (&dof_j, &ke_ij) in buf.dofs.iter().zip(ke_row) {
            if ke_ij != 0.0 {
                r_i += ke_ij * u[dof_j];
            }
        }
        r[buf.dofs[i]] += r_i;
    }
    Ok(())
}

/// `y = A·x` for an assembled matrix (contracts §9.4): serial CSC loop.
///
/// `y` is zeroed first, so it may be reused across calls.
///
/// # Panics
///
/// Panics if `x.len() != a.ncols()` or `y.len() != a.nrows()` — stretched
/// vectors are programming errors, not runtime data.
pub fn spmv(a: &SpMat, x: &[f64], y: &mut [f64]) {
    assert_eq!(
        x.len(),
        a.ncols(),
        "x has wrong length: expected {} (matrix columns), got {}",
        a.ncols(),
        x.len()
    );
    assert_eq!(
        y.len(),
        a.nrows(),
        "y has wrong length: expected {} (matrix rows), got {}",
        a.nrows(),
        y.len()
    );
    y.fill(0.0);
    let (symbolic, values) = a.parts();
    let col_ptr = symbolic.col_ptr();
    let row_idx = symbolic.row_idx();
    for (col, x_j) in x.iter().enumerate() {
        for k in col_ptr[col]..col_ptr[col + 1] {
            y[row_idx[k]] += values[k] * x_j;
        }
    }
}

/// Row-parallel sparse matrix-vector product for a **symmetric** matrix.
///
/// The assembled FEM matrices store the full symmetric pattern, so the CSC
/// column arrays are also a valid CSR row representation (row `i` equals
/// column `i`). Each output entry is therefore computed independently with
/// no atomics. Falls back to [`spmv`] for small matrices.
pub fn spmv_symmetric_parallel(a: &SpMat, x: &[f64], y: &mut [f64]) {
    assert_eq!(
        x.len(),
        a.ncols(),
        "x has wrong length: expected {} (matrix columns), got {}",
        a.ncols(),
        x.len()
    );
    assert_eq!(
        y.len(),
        a.nrows(),
        "y has wrong length: expected {} (matrix rows), got {}",
        a.nrows(),
        y.len()
    );
    let n = a.nrows();
    if n < 4096 {
        spmv(a, x, y);
        return;
    }
    let (symbolic, values) = a.parts();
    let col_ptr = symbolic.col_ptr();
    let row_idx = symbolic.row_idx();
    y.par_iter_mut().enumerate().for_each(|(row, slot)| {
        let mut sum = 0.0_f64;
        for k in col_ptr[row]..col_ptr[row + 1] {
            sum += values[k] * x[row_idx[k]];
        }
        *slot = sum;
    });
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use crate::dofmap::DofMapBuilder;
    use crate::solver::{FactorKind, SparseFactor};

    /// A 1D bar of 3 two-node elements (k = 1 each): element e connects
    /// physical dofs [e, e+1].
    const BAR_ELEMENTS: [&[usize]; 3] = [&[0, 1], &[1, 2], &[2, 3]];

    /// All-free DofMap over `n_physical` dofs.
    fn free_map(n_physical: usize) -> DofMap {
        DofMapBuilder::new(n_physical).build().unwrap()
    }

    /// Bar DofMap over 4 dofs with dof 0 prescribed to `prescribed0`.
    fn bar_dofmap(prescribed0: Option<f64>) -> DofMap {
        let mut builder = DofMapBuilder::new(4);
        if let Some(value) = prescribed0 {
            builder.prescribe(0, value).unwrap();
        }
        builder.build().unwrap()
    }

    /// Bar sparsity pattern (element dofs expanded through the DofMap).
    fn bar_pattern(map: &DofMap) -> SparsityPattern {
        SparsityPattern::build(map, 3, &|e, buf: &mut Vec<usize>| {
            buf.extend_from_slice(BAR_ELEMENTS[e])
        })
    }

    /// Bar element: ke = [[1, −1], [−1, 1]], unit force at the last node.
    fn bar_elem(e: usize, buf: &mut ElementBuffer) -> Result<(), FemError> {
        buf.dofs.extend_from_slice(BAR_ELEMENTS[e]);
        buf.ke.extend_from_slice(&[1.0, -1.0, -1.0, 1.0]);
        if e == 2 {
            buf.fe.extend_from_slice(&[0.0, 1.0]);
        }
        Ok(())
    }

    /// Assembles the bar with dof 0 prescribed to `prescribed0`.
    fn bar_system(prescribed0: f64) -> AssembledSystem {
        let map = bar_dofmap(Some(prescribed0));
        let pattern = bar_pattern(&map);
        let cancel = CancelToken::new();
        assemble(&pattern, &map, 3, &bar_elem, &cancel).unwrap()
    }

    /// Dense n×n view of a sparse matrix.
    fn dense(a: &SpMat) -> Vec<Vec<f64>> {
        let (symbolic, values) = a.parts();
        let col_ptr = symbolic.col_ptr();
        let row_idx = symbolic.row_idx();
        let mut out = vec![vec![0.0; a.ncols()]; a.nrows()];
        for (col, column) in col_ptr.iter().enumerate().take(a.ncols()) {
            for k in *column..col_ptr[col + 1] {
                out[row_idx[k]][col] = values[k];
            }
        }
        out
    }

    /// The assembled 3×3 bar matrix [[2, −1, 0], [−1, 2, −1], [0, −1, 1]].
    ///
    /// Tolerance 1e-14: every entry is a sum of ±1 terms, exact in f64.
    #[test]
    fn bar_assembles_expected_matrix() {
        let system = bar_system(0.0);
        let expected = [[2.0, -1.0, 0.0], [-1.0, 2.0, -1.0], [0.0, -1.0, 1.0]];
        let k = dense(&system.matrix);
        for (row, expected_row) in k.iter().zip(expected) {
            for (value, expected_value) in row.iter().zip(expected_row) {
                assert_relative_eq!(value, &expected_value, epsilon = 1e-14);
            }
        }
        assert_eq!(system.matrix.nrows(), 3);
        assert_eq!(system.matrix.ncols(), 3);
    }

    /// rhs = [0, 0, 1] with dof 0 prescribed to 0: only the end load lifts.
    #[test]
    fn bar_rhs_with_zero_prescription() {
        let system = bar_system(0.0);
        assert_relative_eq!(
            system.rhs.as_slice(),
            [0.0, 0.0, 1.0].as_slice(),
            epsilon = 1e-14
        );
    }

    /// With dof 0 prescribed to 1.0, rhs[0] gets +1 (lifting −ke₁₀·u₀).
    #[test]
    fn lifting_moves_nonzero_prescribed_value_to_rhs() {
        let system = bar_system(1.0);
        assert_relative_eq!(
            system.rhs.as_slice(),
            [1.0, 0.0, 1.0].as_slice(),
            epsilon = 1e-14
        );
        // The matrix itself is unchanged by the prescription.
        let expected = [[2.0, -1.0, 0.0], [-1.0, 2.0, -1.0], [0.0, -1.0, 1.0]];
        let k = dense(&system.matrix);
        for (row, expected_row) in k.iter().zip(expected) {
            for (value, expected_value) in row.iter().zip(expected_row) {
                assert_relative_eq!(value, &expected_value, epsilon = 1e-14);
            }
        }
    }

    /// 10 000 elements scatter duplicate random contributions into the same
    /// 6 equations; the parallel result must match a serial dense reference
    /// to 1e-12 (absolute: values are O(0.01), sums are O(1), reorder
    /// roundoff is ~1e-14).
    #[test]
    fn ten_thousand_duplicate_contributions_match_serial_reference() {
        const N: usize = 6;
        const N_ELEMS: usize = 10_000;

        let map = free_map(N);
        let pattern =
            SparsityPattern::build(&map, N_ELEMS, &|_e, buf: &mut Vec<usize>| buf.extend(0..N));

        // Deterministic LCG values in ±0.01.
        struct Lcg(u64);
        impl Lcg {
            fn next_f64(&mut self) -> f64 {
                self.0 = self
                    .0
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                ((self.0 >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.02
            }
        }
        let mut rng = Lcg(0x243F_6A88_85A3_08D3);
        let mut keys: Vec<[f64; N * N]> = Vec::with_capacity(N_ELEMS);
        let mut loads: Vec<[f64; N]> = Vec::with_capacity(N_ELEMS);
        for _ in 0..N_ELEMS {
            let mut ke = [0.0; N * N];
            for value in &mut ke {
                *value = rng.next_f64();
            }
            let mut fe = [0.0; N];
            for value in &mut fe {
                *value = rng.next_f64();
            }
            keys.push(ke);
            loads.push(fe);
        }

        let elem = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            buf.dofs.extend(0..N);
            buf.ke.extend_from_slice(&keys[e]);
            buf.fe.extend_from_slice(&loads[e]);
            Ok(())
        };

        let cancel = CancelToken::new();
        let system = assemble(&pattern, &map, N_ELEMS, &elem, &cancel).unwrap();

        // Serial reference in the same equation space (all dofs free, so
        // equation = dof and every coefficient is 1).
        let mut reference_k = vec![0.0; N * N];
        let mut reference_rhs = vec![0.0; N];
        for e in 0..N_ELEMS {
            for (entry, &value) in reference_k.iter_mut().zip(&keys[e]) {
                *entry += value;
            }
            for (entry, &value) in reference_rhs.iter_mut().zip(&loads[e]) {
                *entry += value;
            }
        }

        let k = dense(&system.matrix);
        for row in 0..N {
            for col in 0..N {
                assert_relative_eq!(k[row][col], reference_k[row * N + col], epsilon = 1e-12);
            }
        }
        assert_relative_eq!(
            system.rhs.as_slice(),
            reference_rhs.as_slice(),
            epsilon = 1e-12
        );
    }

    /// Elements may vary in size and may leave `fe` empty (all-zero load);
    /// the buffer must be fully reset between elements.
    #[test]
    fn elements_with_varying_sizes_and_empty_fe() {
        let map = free_map(3);
        let lists: [&[usize]; 2] = [&[0, 1], &[0, 1, 2]];
        let pattern = SparsityPattern::build(&map, 2, &|e, buf: &mut Vec<usize>| {
            buf.extend_from_slice(lists[e])
        });
        let elem = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            buf.dofs.extend_from_slice(lists[e]);
            match e {
                0 => {
                    // fe stays empty on purpose.
                    buf.ke.extend_from_slice(&[1.0, -1.0, -1.0, 2.0]);
                }
                _ => {
                    buf.ke
                        .extend_from_slice(&[1.0, -2.0, 0.0, -2.0, 4.0, -1.0, 0.0, -1.0, 3.0]);
                    buf.fe.extend_from_slice(&[0.0, 1.0, -0.5]);
                }
            }
            Ok(())
        };

        let cancel = CancelToken::new();
        let system = assemble(&pattern, &map, 2, &elem, &cancel).unwrap();

        // Serial reference: element 0 is ke0 = [[1, −1], [−1, 2]] on dofs
        // [0, 1], element 1 is a 3×3 on dofs [0, 1, 2].
        let expected = [[2.0, -3.0, 0.0], [-3.0, 6.0, -1.0], [0.0, -1.0, 3.0]];
        let k = dense(&system.matrix);
        for (row, expected_row) in k.iter().zip(expected) {
            for (value, expected_value) in row.iter().zip(expected_row) {
                assert_relative_eq!(value, &expected_value, epsilon = 1e-14);
            }
        }
        assert_relative_eq!(
            system.rhs.as_slice(),
            [0.0, 1.0, -0.5].as_slice(),
            epsilon = 1e-14
        );
    }

    /// Solving the assembled bar and computing `element_residual` at the
    /// solution gives ≈0 at the free dofs and the reaction −1 at dof 0.
    #[test]
    fn element_residual_recovers_reaction_at_prescribed_dof() {
        let system = bar_system(0.0);

        // u = [0, 1, 2, 3]: the linear bar under a unit end load.
        let factor = SparseFactor::factorize(&system.matrix, FactorKind::Spd)
            .expect("the bar matrix is SPD");
        let mut x = system.rhs.clone();
        factor.solve_in_place(&mut x);
        let map = bar_dofmap(Some(0.0));
        let u = map.expand(&x);
        // Tolerance 1e-12: direct solve of an exactly representable system.
        assert_relative_eq!(
            u.as_slice(),
            [0.0, 1.0, 2.0, 3.0].as_slice(),
            epsilon = 1e-12
        );

        let residual = element_residual(4, 3, &bar_elem, &u).unwrap();
        // dof 0 carries the reaction (−1), the free dofs are in equilibrium.
        assert_relative_eq!(
            residual.as_slice(),
            [-1.0, 0.0, 0.0, 0.0].as_slice(),
            epsilon = 1e-12
        );
    }

    /// `element_residual` works on the total (physical + virtual) dof space
    /// without a DofMap: an element may push a virtual dof id directly.
    #[test]
    fn element_residual_uses_total_dof_space() {
        let elem = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            assert_eq!(e, 0);
            buf.dofs.extend_from_slice(&[4, 2]);
            buf.ke.extend_from_slice(&[2.0, -1.0, -1.0, 3.0]);
            buf.fe.extend_from_slice(&[0.5, 0.0]);
            Ok(())
        };
        let u = vec![0.0, 0.0, 1.0, 0.0, 2.0];
        let residual = element_residual(5, 1, &elem, &u).unwrap();
        // dof 4: 2·u₄ − u₂ − fe = 4 − 1 − 0.5 = 2.5
        // dof 2: −u₄ + 3·u₂ − 0  = −2 + 3 = 1
        // Exact one-step float arithmetic: tolerance 1e-15.
        assert_relative_eq!(
            residual.as_slice(),
            [0.0, 0.0, 1.0, 0.0, 2.5].as_slice(),
            epsilon = 1e-15
        );
    }

    /// A cancelled token aborts assembly with `FemError::Cancelled`.
    #[test]
    fn cancelled_token_aborts_assembly() {
        let map = bar_dofmap(Some(0.0));
        let pattern = bar_pattern(&map);
        let cancel = CancelToken::new();
        cancel.cancel();
        let error = assemble(&pattern, &map, 3, &bar_elem, &cancel).unwrap_err();
        assert!(matches!(error, FemError::Cancelled(_)));
    }

    /// Errors returned by the element routine propagate out of both
    /// assembly and residual computation.
    #[test]
    fn element_errors_propagate() {
        let map = bar_dofmap(Some(0.0));
        let pattern = bar_pattern(&map);
        let elem = |e: usize, _buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e == 2 {
                Err(FemError::NegativeJacobian {
                    elem: Some(2),
                    det: -1.0,
                })
            } else {
                Ok(())
            }
        };

        let cancel = CancelToken::new();
        let error = assemble(&pattern, &map, 3, &elem, &cancel).unwrap_err();
        assert!(matches!(
            error,
            FemError::NegativeJacobian { elem: Some(2), .. }
        ));

        let error = element_residual(4, 3, &elem, &[0.0; 4]).unwrap_err();
        assert!(matches!(
            error,
            FemError::NegativeJacobian { elem: Some(2), .. }
        ));
    }

    /// `spmv` zeroes `y` first and computes y = A·x exactly like the CSC
    /// reference loop.
    #[test]
    fn spmv_matches_dense_reference() {
        let system = bar_system(0.0);
        let x = [1.0, 2.0, 3.0];
        let mut y = vec![f64::NAN; 3]; // pre-filled: must be zeroed first
        spmv(&system.matrix, &x, &mut y);
        // K·x = [2−2, −1+4−3, −2+3]: exact in f64, tolerance 1e-14.
        assert_relative_eq!(y.as_slice(), [0.0, 0.0, 1.0].as_slice(), epsilon = 1e-14);
    }

    /// `spmv` rejects stretched vectors (programming error, not runtime
    /// data), consistent with the rest of the module's shape asserts.
    #[test]
    #[should_panic(expected = "x has wrong length")]
    fn spmv_rejects_wrong_x_length() {
        let system = bar_system(0.0);
        let mut y = vec![0.0; 3];
        spmv(&system.matrix, &[1.0, 2.0], &mut y);
    }

    /// The row-parallel symmetric product (used by PCG for large systems)
    /// matches the serial CSC reference on a matrix above its parallel
    /// threshold.
    #[test]
    fn spmv_symmetric_parallel_matches_serial() {
        let n = 5000usize;
        let mut triplets: Vec<faer::sparse::Triplet<usize, usize, f64>> = Vec::new();
        for i in 0..n {
            triplets.push(faer::sparse::Triplet::new(i, i, 2.0));
            if i > 0 {
                triplets.push(faer::sparse::Triplet::new(i, i - 1, -1.0));
                triplets.push(faer::sparse::Triplet::new(i - 1, i, -1.0));
            }
        }
        let a = SpMat::try_new_from_triplets(n, n, &triplets).expect("tridiagonal matrix");
        let x: Vec<f64> = (0..n).map(|i| (i as f64 * 0.37).sin()).collect();
        let mut y_serial = vec![0.0; n];
        let mut y_parallel = vec![0.0; n];
        spmv(&a, &x, &mut y_serial);
        spmv_symmetric_parallel(&a, &x, &mut y_parallel);
        for (serial, parallel) in y_serial.iter().zip(&y_parallel) {
            assert_relative_eq!(serial, parallel, epsilon = 1e-12);
        }
    }
}
