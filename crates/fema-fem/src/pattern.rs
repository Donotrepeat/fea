//! Sparsity pattern builder — task M1-06 (contracts §9.4).
//!
//! [`SparsityPattern::build`] computes the full (both triangles) CSC pattern in
//! equation space for a set of elements. Element dofs are expanded through
//! [`DofMap::terms`], so prescribed dofs drop out and linear dofs contribute
//! their masters' equations.
//!
//! Memory matters at FEM scale (≈1e5–1e6 tets), so no global list of
//! `(row, col)` pairs is ever materialized: a first pass builds an
//! eq → elements incidence in CSR form, and a second pass gathers each
//! column's rows from the elements touching it, deduplicating with a
//! per-thread marker array.

use std::cell::RefCell;
use std::sync::atomic::{AtomicU64, Ordering};

use rayon::prelude::*;

use crate::dofmap::DofMap;

/// Assembled sparse matrix in compressed column storage (CSC), fully stored.
pub type SpMat = faer::sparse::SparseColMat<usize, f64>;

/// Marker value meaning "equation not yet seen in the current column".
///
/// Valid column indices are strictly below [`u32::MAX`] (asserted in
/// [`SparsityPattern::build`]), so no column ever collides with the sentinel.
const UNMARKED: u32 = u32::MAX;

/// Per-thread scratch reused across the columns one rayon worker processes.
struct ColumnScratch {
    /// Id of the [`SparsityPattern::build`] call the marker belongs to.
    build_id: u64,
    /// `marker[eq]` = last column id in which `eq` was seen (or [`UNMARKED`]).
    marker: Vec<u32>,
}

thread_local! {
    static COLUMN_SCRATCH: RefCell<ColumnScratch> = const {
        RefCell::new(ColumnScratch {
            build_id: 0,
            marker: Vec::new(),
        })
    };
}

/// Monotonic id handed out to every `build` call so a fresh call never sees
/// marker values left over by a previous one.
static NEXT_BUILD_ID: AtomicU64 = AtomicU64::new(1);

/// Column-compressed sparsity pattern of the assembled system (contracts §9.4).
///
/// The pattern is the *full* (both triangles) pattern: entry `(row, col)` is
/// present exactly when some element couples equation `row` with equation
/// `col`, which makes the pattern symmetric. Rows of a column are sorted
/// ascending, so `row_idx[col_ptr[col]..col_ptr[col + 1]]` is sorted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SparsityPattern {
    /// Number of equations (number of columns and rows).
    pub n: usize,
    /// Column offsets, length `n + 1`; `col_ptr[0] == 0`.
    pub col_ptr: Vec<usize>,
    /// Sorted row indices, column-major. Length == [`SparsityPattern::nnz`].
    pub row_idx: Vec<usize>,
}

impl SparsityPattern {
    /// Builds the pattern for `n_elems` elements whose dofs are produced by
    /// `elem_dofs(e, buf)` (the element pushes its physical/virtual dofs into
    /// `buf`).
    ///
    /// Element dofs are expanded through [`DofMap::terms`]: prescribed dofs
    /// contribute nothing and linear dofs contribute their masters'
    /// equations, so the pattern lives entirely in equation space.
    ///
    /// # Panics
    ///
    /// Panics if an element pushes a dof outside `dofmap.n_total()`, or if
    /// the sizes involved exceed `u32::MAX` (equation markers and element
    /// incidence entries are stored as `u32`).
    pub fn build(
        dofmap: &DofMap,
        n_elems: usize,
        elem_dofs: &(dyn Fn(usize, &mut Vec<usize>) + Sync),
    ) -> Self {
        let n = dofmap.n_eq();
        assert!(
            n <= u32::MAX as usize,
            "too many equations ({n}) for the u32 column markers"
        );
        assert!(
            n_elems <= u32::MAX as usize,
            "too many elements ({n_elems}) for the u32 incidence storage"
        );
        let n_total = dofmap.n_total();

        // ---- Pass 1: per-element expanded, deduplicated equation lists, and
        // the eq -> elements incidence in CSR form.
        let mut elem_ptrs = Vec::with_capacity(n_elems + 1);
        let mut elem_eqs: Vec<u32> = Vec::new();
        let mut col_elem_count = vec![0_usize; n];
        let mut dof_buf: Vec<usize> = Vec::new();
        let mut eq_buf: Vec<u32> = Vec::new();
        elem_ptrs.push(0);
        for e in 0..n_elems {
            dof_buf.clear();
            elem_dofs(e, &mut dof_buf);
            eq_buf.clear();
            for &dof in &dof_buf {
                assert!(
                    dof < n_total,
                    "element {e} pushed dof {dof} outside the DofMap ({n_total} dofs)"
                );
                let (equations, _) = dofmap.terms(dof);
                eq_buf.extend_from_slice(equations);
            }
            eq_buf.sort_unstable();
            eq_buf.dedup();
            for &eq in &eq_buf {
                col_elem_count[eq as usize] += 1;
            }
            elem_eqs.extend_from_slice(&eq_buf);
            elem_ptrs.push(elem_eqs.len());
        }
        drop(dof_buf);

        // Prefix sum: eq -> first slot in the flat incidence list.
        let mut col_elem_ptr = Vec::with_capacity(n + 1);
        let mut acc = 0_usize;
        for &count in &col_elem_count {
            col_elem_ptr.push(acc);
            acc += count;
        }
        col_elem_ptr.push(acc);
        drop(col_elem_count);

        // Fill: for each element, append it to every equation it touches.
        let mut col_elem_flat = vec![0_u32; acc];
        let mut cursor = col_elem_ptr.clone();
        for e in 0..n_elems {
            let e32 = e as u32;
            for &eq in &elem_eqs[elem_ptrs[e]..elem_ptrs[e + 1]] {
                let c = eq as usize;
                col_elem_flat[cursor[c]] = e32;
                cursor[c] += 1;
            }
        }
        drop(cursor);

        // ---- Pass 2: gather each column's rows from the elements touching
        // it, one marker per rayon worker thread, in parallel over columns.
        let build_id = NEXT_BUILD_ID.fetch_add(1, Ordering::Relaxed);
        let row_lists: Vec<Vec<u32>> = (0..n)
            .into_par_iter()
            .map(|c| {
                COLUMN_SCRATCH.with_borrow_mut(|scratch| {
                    if scratch.build_id != build_id {
                        scratch.marker = vec![UNMARKED; n];
                        scratch.build_id = build_id;
                    }
                    let marker = &mut scratch.marker;
                    let mut rows = Vec::new();
                    for &element in &col_elem_flat[col_elem_ptr[c]..col_elem_ptr[c + 1]] {
                        for &eq in
                            &elem_eqs[elem_ptrs[element as usize]..elem_ptrs[element as usize + 1]]
                        {
                            let slot = &mut marker[eq as usize];
                            if *slot != c as u32 {
                                *slot = c as u32;
                                rows.push(eq);
                            }
                        }
                    }
                    rows.sort_unstable();
                    rows
                })
            })
            .collect();

        // Concatenate the columns into the CSC arrays.
        let nnz = row_lists.iter().map(Vec::len).sum();
        let mut col_ptr = Vec::with_capacity(n + 1);
        let mut row_idx = Vec::with_capacity(nnz);
        col_ptr.push(0);
        for rows in row_lists {
            row_idx.extend(rows.into_iter().map(|r| r as usize));
            col_ptr.push(row_idx.len());
        }

        Self {
            n,
            col_ptr,
            row_idx,
        }
    }

    /// Number of stored entries (both triangles included).
    pub fn nnz(&self) -> usize {
        self.row_idx.len()
    }

    /// Index of entry `(row, col)` in the value array, or `None` when absent.
    ///
    /// Binary search inside the sorted row range of `col`.
    pub fn find(&self, row: usize, col: usize) -> Option<usize> {
        if col >= self.n {
            return None;
        }
        let range = self.col_ptr[col]..self.col_ptr[col + 1];
        self.row_idx[range.clone()]
            .binary_search(&row)
            .ok()
            .map(|position| range.start + position)
    }
}

#[cfg(test)]
mod tests {
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};

    use super::*;
    use crate::dofmap::DofMapBuilder;

    /// Builds an all-free `DofMap` over `n_physical` dofs.
    fn free_map(n_physical: usize) -> DofMap {
        DofMapBuilder::new(n_physical).build().unwrap()
    }

    /// `elem_dofs` closure for a fixed list of element dof lists.
    fn dof_lists<'a>(lists: &'a [&'a [usize]]) -> impl Fn(usize, &mut Vec<usize>) + Sync + 'a {
        move |e, buf: &mut Vec<usize>| buf.extend_from_slice(lists[e])
    }

    /// Column `c` of `pattern` as a slice of rows.
    fn column(pattern: &SparsityPattern, c: usize) -> &[usize] {
        &pattern.row_idx[pattern.col_ptr[c]..pattern.col_ptr[c + 1]]
    }

    #[test]
    fn two_elements_sharing_a_dof() {
        let map = free_map(3);
        let lists: [&[usize]; 2] = [&[0, 1], &[1, 2]];
        let pattern = SparsityPattern::build(&map, 2, &dof_lists(&lists));

        assert_eq!(pattern.n, 3);
        assert_eq!(pattern.col_ptr, vec![0, 2, 5, 7]);
        assert_eq!(pattern.row_idx, vec![0, 1, 0, 1, 2, 1, 2]);
        assert_eq!(pattern.nnz(), 7);
        assert_eq!(pattern.find(0, 1), Some(2));
        assert_eq!(pattern.find(2, 1), Some(4));
        assert_eq!(pattern.find(1, 2), Some(5));
        assert_eq!(pattern.find(2, 0), None);
        assert_eq!(pattern.find(0, 3), None);
    }

    #[test]
    fn prescribed_dof_is_absent() {
        let mut builder = DofMapBuilder::new(3);
        builder.prescribe(1, 0.0).unwrap();
        let map = builder.build().unwrap();
        assert_eq!(map.n_eq(), 2);

        let lists: [&[usize]; 2] = [&[0, 1], &[1, 2]];
        let pattern = SparsityPattern::build(&map, 2, &dof_lists(&lists));

        // dof 1 is prescribed: element 0 only contributes eq 0, element 1
        // only eq 1; there is no coupling between them.
        assert_eq!(pattern.n, 2);
        assert_eq!(pattern.col_ptr, vec![0, 1, 2]);
        assert_eq!(pattern.row_idx, vec![0, 1]);
        assert_eq!(pattern.find(1, 0), None);
    }

    #[test]
    fn linear_dof_adds_its_virtual_master() {
        let mut builder = DofMapBuilder::new(3);
        let virtual_dof = builder.add_virtual(1);
        assert_eq!(virtual_dof, 3);
        builder.tie(2, vec![(virtual_dof, 2.0)]).unwrap();
        let map = builder.build().unwrap();
        assert_eq!(map.n_total(), 4);
        assert_eq!(map.n_eq(), 3); // dofs 0, 1 and the virtual dof 3

        // The linear dof 2 itself is not an equation; element dofs expand to
        // the masters' equations, pulling the virtual eq into the pattern.
        let lists: [&[usize]; 2] = [&[0, 2], &[1, 2]];
        let pattern = SparsityPattern::build(&map, 2, &dof_lists(&lists));

        assert_eq!(pattern.n, 3);
        assert_eq!(pattern.col_ptr, vec![0, 2, 4, 7]);
        assert_eq!(pattern.row_idx, vec![0, 2, 1, 2, 0, 1, 2]);
        assert_eq!(pattern.find(2, 1), Some(3));
        assert_eq!(pattern.find(2, 2), Some(6));
    }

    #[test]
    fn no_elements_gives_empty_columns() {
        let map = free_map(2);
        let pattern = SparsityPattern::build(&map, 0, &dof_lists(&[]));
        assert_eq!(pattern.n, 2);
        assert_eq!(pattern.col_ptr, vec![0, 0, 0]);
        assert_eq!(pattern.row_idx, Vec::<usize>::new());
        assert_eq!(pattern.nnz(), 0);
        assert_eq!(pattern.find(0, 0), None);

        let lists: [&[usize]; 1] = [&[]];
        let pattern = SparsityPattern::build(&map, 1, &dof_lists(&lists));
        assert_eq!(pattern.col_ptr, vec![0, 0, 0]);
    }

    #[test]
    #[should_panic(expected = "outside the DofMap")]
    fn rejects_out_of_range_dofs() {
        let map = free_map(2);
        let lists: [&[usize]; 1] = [&[0, 5]];
        SparsityPattern::build(&map, 1, &dof_lists(&lists));
    }

    /// Box mesh [2,2,2] with 3 dofs/node: pattern must be symmetric with the
    /// diagonal present for every equation.
    #[test]
    fn box_mesh_pattern_is_symmetric_with_diagonal() {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [2.0, 2.0, 2.0],
            divisions: [2, 2, 2],
        });
        let n_physical = 3 * mesh.n_nodes();
        let map = free_map(n_physical);

        let tets = mesh.tets.clone();
        let elem_dofs = move |e: usize, buf: &mut Vec<usize>| {
            for &node in &tets[e] {
                for comp in 0..3 {
                    buf.push(3 * node as usize + comp);
                }
            }
        };
        let pattern = SparsityPattern::build(&map, mesh.n_tets(), &elem_dofs);

        assert_eq!(pattern.n, n_physical);
        assert_eq!(pattern.col_ptr.len(), pattern.n + 1);
        assert_eq!(pattern.col_ptr[0], 0);

        // Every equation is on the diagonal, rows sorted, and the pattern is
        // symmetric: (r, c) present  <=>  (c, r) present.
        for c in 0..pattern.n {
            let rows = column(&pattern, c);
            assert!(rows.windows(2).all(|w| w[0] < w[1]), "column {c} unsorted");
            assert_eq!(
                pattern.find(c, c),
                Some(pattern.col_ptr[c] + rows.binary_search(&c).unwrap())
            );
            for &r in rows {
                assert!(pattern.find(r, c).is_some());
                assert!(pattern.find(c, r).is_some(), "missing ({c}, {r})");
                assert!(r < pattern.n);
            }
        }
        assert!(pattern.nnz() > pattern.n);
    }

    /// The pattern is the same regardless of how many threads gather columns
    /// (guards the per-thread marker bookkeeping).
    #[test]
    fn repeated_and_threaded_builds_agree() {
        let lists: [&[usize]; 2] = [&[0, 1], &[1, 2]];
        let expected = SparsityPattern::build(&free_map(3), 2, &dof_lists(&lists));
        for _ in 0..20 {
            let pattern = SparsityPattern::build(&free_map(3), 2, &dof_lists(&lists));
            assert_eq!(pattern, expected);
        }
    }
}
