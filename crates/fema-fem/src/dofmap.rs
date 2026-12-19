//! Constraint-aware degree-of-freedom numbering and vector transformations.

use crate::error::FemError;

/// Maximum relative disagreement between two prescriptions of the same DOF
/// that still count as *consistent* (contracts §9.3), scaled by
/// `max(1, |value|)` at the use site. Single source of truth: consumers that
/// mirror the same semantics (e.g. `fema-thermal`'s conflicting fixed
/// temperature check, task M3-03) import this constant instead of holding
/// their own copy, so the thresholds cannot silently diverge.
pub const PRESCRIBED_VALUE_TOLERANCE: f64 = 1.0e-12;

/// The constraint state of a degree of freedom.
#[derive(Debug, Clone, PartialEq)]
pub enum DofKind {
    /// A free DOF, containing its equation number.
    Free(u32),
    /// A DOF with a known prescribed value.
    Prescribed(f64),
    /// A linear combination of free equations, storing `(equation, coefficient)` pairs.
    Linear(Vec<(u32, f64)>),
}

/// Maps physical and virtual DOFs to and from the reduced equation space.
#[derive(Debug, Clone, PartialEq)]
pub struct DofMap {
    kinds: Vec<DofKind>,
    n_eq: usize,
    n_physical: usize,
    term_ptr: Vec<usize>,
    term_eq: Vec<u32>,
    term_coef: Vec<f64>,
}

impl DofMap {
    /// Returns the number of free equations.
    pub fn n_eq(&self) -> usize {
        self.n_eq
    }

    /// Returns the number of physical DOFs, excluding appended virtual DOFs.
    pub fn n_physical(&self) -> usize {
        self.n_physical
    }

    /// Returns the total number of physical and virtual DOFs.
    pub fn n_total(&self) -> usize {
        self.kinds.len()
    }

    /// Returns the constraint state of `dof`.
    pub fn kind(&self, dof: usize) -> &DofKind {
        &self.kinds[dof]
    }

    /// Returns the equation numbers and coefficients used to expand `dof`.
    ///
    /// Free DOFs return one term with coefficient 1, prescribed DOFs return no
    /// terms, and linear DOFs return their masters' equations and coefficients.
    pub fn terms(&self, dof: usize) -> (&[u32], &[f64]) {
        let range = self.term_ptr[dof]..self.term_ptr[dof + 1];
        (&self.term_eq[range.clone()], &self.term_coef[range])
    }

    /// Returns the known value of a prescribed DOF, or `None` otherwise.
    pub fn prescribed_value(&self, dof: usize) -> Option<f64> {
        match self.kind(dof) {
            DofKind::Prescribed(value) => Some(*value),
            DofKind::Free(_) | DofKind::Linear(_) => None,
        }
    }

    /// Maps a physical/virtual-space vector to equation space.
    ///
    /// Contributions from linear DOFs are multiplied by their coefficients;
    /// prescribed DOFs are dropped.
    ///
    /// Panics if `f.len() != self.n_total()` — a stretched or truncated load
    /// vector is a programming error, not runtime data. Truncation in
    /// particular would silently drop loads on virtual DOFs.
    pub fn reduce_vector(&self, f: &[f64]) -> Vec<f64> {
        assert_eq!(
            f.len(),
            self.n_total(),
            "load vector has wrong length: expected {}, got {}",
            self.n_total(),
            f.len()
        );
        let mut f_eq = vec![0.0; self.n_eq];
        for (dof, &value) in f.iter().enumerate() {
            let (equations, coefficients) = self.terms(dof);
            for (&equation, &coefficient) in equations.iter().zip(coefficients) {
                f_eq[equation as usize] += coefficient * value;
            }
        }
        f_eq
    }

    /// Expands an equation-space solution to all physical and virtual DOFs.
    pub fn expand(&self, x_eq: &[f64]) -> Vec<f64> {
        (0..self.n_total())
            .map(|dof| match self.kind(dof) {
                DofKind::Prescribed(value) => *value,
                DofKind::Free(_) | DofKind::Linear(_) => {
                    let (equations, coefficients) = self.terms(dof);
                    equations
                        .iter()
                        .zip(coefficients)
                        .map(|(&equation, &coefficient)| coefficient * x_eq[equation as usize])
                        .sum()
                }
            })
            .collect()
    }

    /// Iterates over all prescribed DOFs and their values in increasing DOF order.
    pub fn prescribed_dofs(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.kinds
            .iter()
            .enumerate()
            .filter_map(|(dof, kind)| match kind {
                DofKind::Prescribed(value) => Some((dof, *value)),
                DofKind::Free(_) | DofKind::Linear(_) => None,
            })
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Pending {
    Unset,
    Prescribed(f64),
    Tied(Vec<(usize, f64)>),
}

/// Builder for a [`DofMap`] with prescribed values and linear constraints.
#[derive(Debug, Clone, PartialEq)]
pub struct DofMapBuilder {
    pending: Vec<Pending>,
    n_physical: usize,
    // Number of linear constraints that use each DOF as a master. This lets us
    // reject a later constraint that would turn that master into a non-free DOF.
    master_use_count: Vec<usize>,
}

impl DofMapBuilder {
    /// Creates a builder with `n_physical` initially free physical DOFs.
    pub fn new(n_physical: usize) -> Self {
        Self {
            pending: vec![Pending::Unset; n_physical],
            n_physical,
            master_use_count: vec![0; n_physical],
        }
    }

    /// Appends `count` free virtual DOFs and returns the first virtual DOF id.
    pub fn add_virtual(&mut self, count: usize) -> usize {
        let first = self.pending.len();
        self.pending
            .extend(std::iter::repeat_n(Pending::Unset, count));
        self.master_use_count.extend(std::iter::repeat_n(0, count));
        first
    }

    /// Prescribes a physical DOF to `value`.
    ///
    /// Repeating the same prescription is allowed within a relative tolerance
    /// of `1e-12`. Conflicting prescriptions and overlaps with linear
    /// constraints return [`FemError::DofConflict`].
    pub fn prescribe(&mut self, dof: usize, value: f64) -> Result<(), FemError> {
        self.check_physical_dof(dof)?;
        match self.pending[dof] {
            Pending::Prescribed(previous) => {
                let tolerance = PRESCRIBED_VALUE_TOLERANCE * 1.0_f64.max(value.abs());
                if (previous - value).abs() <= tolerance {
                    Ok(())
                } else {
                    Err(FemError::DofConflict(format!(
                        "dof {dof} prescribed twice with different values ({previous} and {value})"
                    )))
                }
            }
            Pending::Tied(_) => Err(FemError::DofConflict(format!(
                "dof {dof} is both tied and prescribed; remove the overlapping support/coupling"
            ))),
            Pending::Unset => {
                if self.master_use_count[dof] != 0 {
                    return Err(FemError::DofConflict(format!(
                        "dof {dof} is a master of a linear constraint and cannot be prescribed; remove the overlapping support/coupling"
                    )));
                }
                self.pending[dof] = Pending::Prescribed(value);
                Ok(())
            }
        }
    }

    /// Makes a physical DOF a linear combination of free master DOFs.
    ///
    /// Chained constraints, prescribed masters, and overlaps with prescribed
    /// values are rejected. Virtual DOFs may be masters but must remain free.
    /// An empty master list is rejected: it would silently constrain the DOF
    /// to zero without appearing in [`DofMap::prescribed_dofs`].
    pub fn tie(&mut self, dof: usize, terms: Vec<(usize, f64)>) -> Result<(), FemError> {
        self.check_physical_dof(dof)?;
        if terms.is_empty() {
            return Err(FemError::DofConflict(format!(
                "dof {dof} cannot be tied to an empty master list; a linear constraint needs at least one master dof"
            )));
        }
        match self.pending[dof] {
            Pending::Prescribed(_) => {
                return Err(FemError::DofConflict(format!(
                    "dof {dof} is both prescribed and tied; remove the overlapping support/coupling"
                )));
            }
            Pending::Tied(_) => {
                return Err(FemError::DofConflict(format!(
                    "dof {dof} is tied more than once; remove the overlapping coupling"
                )));
            }
            Pending::Unset => {}
        }
        if self.master_use_count[dof] != 0 {
            return Err(FemError::DofConflict(format!(
                "dof {dof} is already a master of a linear constraint and cannot be tied; chained constraints are not supported in v1"
            )));
        }

        for &(master, _) in &terms {
            self.check_dof(master)?;
            if master == dof {
                return Err(FemError::DofConflict(format!(
                    "dof {dof} cannot be its own master; chained constraints are not supported in v1"
                )));
            }
            match self.pending[master] {
                Pending::Unset => {}
                Pending::Prescribed(_) => {
                    return Err(FemError::DofConflict(format!(
                        "master dof {master} of dof {dof} is prescribed; masters must be free"
                    )));
                }
                Pending::Tied(_) => {
                    return Err(FemError::DofConflict(format!(
                        "master dof {master} of dof {dof} is tied; chained constraints are not supported in v1"
                    )));
                }
            }
        }

        for &(master, _) in &terms {
            self.master_use_count[master] += 1;
        }
        self.pending[dof] = Pending::Tied(terms);
        Ok(())
    }

    /// Builds the map, numbering free DOFs in increasing physical-then-virtual order.
    pub fn build(self) -> Result<DofMap, FemError> {
        let mut equations = Vec::with_capacity(self.pending.len());
        let mut n_eq = 0_usize;
        for pending in &self.pending {
            match pending {
                Pending::Unset => {
                    let equation = u32::try_from(n_eq).map_err(|_| {
                        FemError::DofConflict(
                            "too many free DOFs: equation numbers exceed u32::MAX".to_owned(),
                        )
                    })?;
                    equations.push(Some(equation));
                    n_eq += 1;
                }
                Pending::Prescribed(_) | Pending::Tied(_) => equations.push(None),
            }
        }

        let mut kinds = Vec::with_capacity(self.pending.len());
        for (dof, pending) in self.pending.into_iter().enumerate() {
            let kind = match pending {
                Pending::Unset => DofKind::Free(
                    equations[dof].expect("an unset DOF was assigned an equation number"),
                ),
                Pending::Prescribed(value) => DofKind::Prescribed(value),
                Pending::Tied(terms) => {
                    let mut linear = Vec::with_capacity(terms.len());
                    for (master, coefficient) in terms {
                        let equation =
                            equations.get(master).copied().flatten().ok_or_else(|| {
                                FemError::DofConflict(format!(
                                    "master dof {master} of dof {dof} is not a valid free DOF"
                                ))
                            })?;
                        linear.push((equation, coefficient));
                    }
                    DofKind::Linear(linear)
                }
            };
            kinds.push(kind);
        }

        let mut term_ptr = Vec::with_capacity(kinds.len() + 1);
        let mut term_eq = Vec::new();
        let mut term_coef = Vec::new();
        term_ptr.push(0);
        for kind in &kinds {
            match kind {
                DofKind::Free(equation) => {
                    term_eq.push(*equation);
                    term_coef.push(1.0);
                }
                DofKind::Prescribed(_) => {}
                DofKind::Linear(terms) => {
                    for &(equation, coefficient) in terms {
                        term_eq.push(equation);
                        term_coef.push(coefficient);
                    }
                }
            }
            term_ptr.push(term_eq.len());
        }

        Ok(DofMap {
            kinds,
            n_eq,
            n_physical: self.n_physical,
            term_ptr,
            term_eq,
            term_coef,
        })
    }

    fn check_dof(&self, dof: usize) -> Result<(), FemError> {
        if dof < self.pending.len() {
            Ok(())
        } else {
            Err(FemError::DofConflict(format!(
                "dof {dof} is out of range for {} total DOFs",
                self.pending.len()
            )))
        }
    }

    fn check_physical_dof(&self, dof: usize) -> Result<(), FemError> {
        self.check_dof(dof)?;
        if dof < self.n_physical {
            Ok(())
        } else {
            Err(FemError::DofConflict(format!(
                "virtual dof {dof} must remain free; remove the overlapping support/coupling"
            )))
        }
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    #[test]
    fn numbers_expands_and_reduces_constrained_dofs() {
        let mut builder = DofMapBuilder::new(5);
        builder.prescribe(1, 0.5).unwrap();
        builder.tie(3, vec![(4, 2.0)]).unwrap();
        let map = builder.build().unwrap();

        assert_eq!(map.n_eq(), 3);
        assert_eq!(map.n_physical(), 5);
        assert_eq!(map.n_total(), 5);
        assert_eq!(map.kind(0), &DofKind::Free(0));
        assert_eq!(map.kind(2), &DofKind::Free(1));
        assert_eq!(map.kind(4), &DofKind::Free(2));
        assert_eq!(map.kind(3), &DofKind::Linear(vec![(2, 2.0)]));
        assert_eq!(map.terms(3), (&[2][..], &[2.0][..]));
        assert_eq!(map.terms(1), (&[][..], &[][..]));
        assert_eq!(map.prescribed_value(1), Some(0.5));
        assert_eq!(map.prescribed_dofs().collect::<Vec<_>>(), vec![(1, 0.5)]);

        // These values need at most one multiplication and one addition, so
        // 1e-15 absolute tolerance covers floating-point round-off.
        let expanded = map.expand(&[1.0, 2.0, 3.0]);
        assert_relative_eq!(
            expanded.as_slice(),
            [1.0, 0.5, 2.0, 6.0, 3.0].as_slice(),
            epsilon = 1.0e-15
        );
        let reduced = map.reduce_vector(&[1.0; 5]);
        assert_relative_eq!(
            reduced.as_slice(),
            [1.0, 1.0, 3.0].as_slice(),
            epsilon = 1.0e-15
        );
    }

    #[test]
    fn appends_virtual_dofs_after_free_physical_dofs() {
        let mut builder = DofMapBuilder::new(3);
        assert_eq!(builder.add_virtual(2), 3);
        let map = builder.build().unwrap();

        assert_eq!(map.n_physical(), 3);
        assert_eq!(map.n_total(), 5);
        assert_eq!(map.n_eq(), 5);
        assert_eq!(map.kind(3), &DofKind::Free(3));
        assert_eq!(map.kind(4), &DofKind::Free(4));
    }

    #[test]
    fn accepts_only_consistent_repeated_prescriptions() {
        let mut builder = DofMapBuilder::new(1);
        builder.prescribe(0, 2.0).unwrap();
        builder.prescribe(0, 2.0 + 1.0e-13).unwrap();
        let error = builder.prescribe(0, 2.001).unwrap_err();
        assert!(matches!(error, FemError::DofConflict(_)));
        assert_eq!(
            error.to_string(),
            "dof 0 prescribed twice with different values (2 and 2.001)"
        );
    }

    #[test]
    fn rejects_support_and_coupling_overlaps() {
        let mut builder = DofMapBuilder::new(2);
        builder.prescribe(0, 0.0).unwrap();
        let error = builder.tie(0, vec![(1, 1.0)]).unwrap_err();
        assert!(
            error
                .to_string()
                .contains("remove the overlapping support/coupling")
        );

        let mut builder = DofMapBuilder::new(2);
        builder.tie(0, vec![(1, 1.0)]).unwrap();
        let error = builder.prescribe(0, 0.0).unwrap_err();
        assert!(
            error
                .to_string()
                .contains("remove the overlapping support/coupling")
        );
    }

    #[test]
    fn rejects_non_free_masters_and_chains_in_either_order() {
        let mut builder = DofMapBuilder::new(3);
        builder.prescribe(1, 0.0).unwrap();
        assert!(builder.tie(0, vec![(1, 1.0)]).is_err());

        let mut builder = DofMapBuilder::new(3);
        builder.tie(1, vec![(2, 1.0)]).unwrap();
        assert!(builder.tie(0, vec![(1, 1.0)]).is_err());

        let mut builder = DofMapBuilder::new(3);
        builder.tie(0, vec![(1, 1.0)]).unwrap();
        assert!(builder.prescribe(1, 0.0).is_err());
        assert!(builder.tie(1, vec![(2, 1.0)]).is_err());
        assert!(DofMapBuilder::new(2).tie(0, vec![(0, 1.0)]).is_err());
    }

    #[test]
    fn virtual_dofs_remain_free() {
        let mut builder = DofMapBuilder::new(1);
        builder.add_virtual(1);
        assert!(builder.prescribe(1, 0.0).is_err());
        assert!(builder.tie(1, vec![(0, 1.0)]).is_err());
        builder.tie(0, vec![(1, 2.0)]).unwrap();
        assert_eq!(builder.build().unwrap().kind(1), &DofKind::Free(0));
    }

    #[test]
    fn rejects_empty_master_list_in_tie() {
        let mut builder = DofMapBuilder::new(2);
        let error = builder.tie(0, vec![]).unwrap_err();
        assert!(matches!(error, FemError::DofConflict(_)));
        assert!(
            error
                .to_string()
                .contains("cannot be tied to an empty master list"),
            "unexpected error message: {error}"
        );

        // The rejected tie must not have constrained the DOF to zero.
        let map = builder.build().unwrap();
        assert_eq!(map.kind(0), &DofKind::Free(0));
        assert_eq!(map.prescribed_dofs().count(), 0);
    }

    #[test]
    #[should_panic(expected = "load vector has wrong length: expected 5, got 3")]
    fn rejects_short_load_vector() {
        let mut builder = DofMapBuilder::new(2);
        builder.add_virtual(3);
        let map = builder.build().unwrap();
        assert_eq!(map.n_total(), 5);
        map.reduce_vector(&[1.0, 2.0, 3.0]);
    }

    #[test]
    #[should_panic(expected = "load vector has wrong length: expected 5, got 6")]
    fn rejects_long_load_vector() {
        let mut builder = DofMapBuilder::new(2);
        builder.add_virtual(3);
        let map = builder.build().unwrap();
        assert_eq!(map.n_total(), 5);
        map.reduce_vector(&[1.0; 6]);
    }
}
