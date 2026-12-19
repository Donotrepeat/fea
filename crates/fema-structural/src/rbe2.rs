//! Rigid remote coupling (RBE2-style) — task M2-09, decision D9.
//!
//! A case load `type = "remote"` with `coupling = "rigid"` couples every node
//! of its face group to **six virtual DOFs** at the reference point `c`:
//! three translations `u₀` [m] followed by three rotations `θ` [rad]. The
//! virtual DOFs are appended after the physical ones by
//! [`DofMapBuilder::add_virtual`] (contracts §9.3) and the reference-point
//! motion is the rigid-body field
//!
//! ```text
//! u(x) = u₀ + θ × (x − c)
//! ```
//!
//! For every face node `n` at `x_n` with `r = x_n − c` and every component
//! `i ∈ {x, y, z}`, [`add_rbe2`] ties the physical DOF `3·n + i` to the six
//! virtual masters:
//!
//! ```text
//! u_i = u₀_i + Σ_k θ_k · (e_k × r)_i
//! ```
//!
//! so `u_i` is a [`DofKind::Linear`](fema_fem::dofmap::DofKind::Linear)
//! combination of the virtual translations/rotations (contracts §9.3). The
//! elimination is exact: [`DofMap`](fema_fem::dofmap::DofMap) expands linear
//! DOFs during assembly and reduces nodal loads onto the masters, no Lagrange
//! multipliers or penalty are needed, the reduced stiffness stays symmetric
//! positive definite and sparse Cholesky still applies. A face node that is
//! already prescribed by a support (or tied by another rigid coupling) makes
//! `DofMapBuilder::tie` fail; `build_model` reports that as
//! [`StructuralError::RbeConflict`](crate::StructuralError::RbeConflict)
//! naming the load and node.
//!
//! **Load application.** The consistent nodal loads for a total force `F` [N]
//! and a total moment `M_c` [N·m] about `c` are distributed over the coupled
//! nodes with the *same kinematics*: writing the `3N × 6` tie matrix as `B`
//! (rows `[I₃, C_n]` with `C_n·θ = θ × r_n`), [`rbe2_loads`] returns
//! `f = B q` with `q = (BᵀB)⁻¹ [F; M_c]`, the minimum-norm linear nodal force
//! field with the prescribed resultant. Hence `Bᵀ f = [F; M_c]` exactly:
//!
//! * `Σ f_n = F` (a pure moment gives zero net force on the face);
//! * `Σ r_n × f_n = M_c` about the remote point;
//! * reducing `f` through the `DofMap` (`reduce_vector`) puts exactly
//!   `[F; M_c]` on the six virtual DOFs, so the solved virtual translations
//!   and rotations are the reference point's displacement and rotation.
//!
//! After the solve, `solve_static` reports those virtual DOFs as
//! [`RemotePointResult`](fema_post::summary::RemotePointResult) (contracts
//! §10). The distributing RBE3 coupling of task M2-08 is unrelated and lives
//! in [`crate::rbe3`].

use fema_core::ids::{NodeIdx, Vec3};
use fema_core::math::sub;
use fema_fem::dofmap::DofMapBuilder;
use fema_fem::error::FemError;
use nalgebra::{SMatrix, SVector};

/// Number of virtual DOFs per rigid remote coupling (3 translations + 3
/// rotations, in that order).
const RBE2_DOFS: usize = 6;

/// Rotation coefficients: component `component` of `θ × r` as a linear
/// combination of `θ = [θ_x, θ_y, θ_z]`.
fn rotation_coefficients(component: usize, r: Vec3) -> [f64; 3] {
    match component {
        0 => [0.0, r[2], -r[1]],
        1 => [-r[2], 0.0, r[0]],
        2 => [r[1], -r[0], 0.0],
        _ => unreachable!("structural component index is in 0..3"),
    }
}

/// One row (3 translation masters + 3 rotation masters) of the kinematic tie
/// matrix for component `component` of a node at `r = x − c`.
fn kinematics_row(component: usize, r: Vec3) -> [f64; RBE2_DOFS] {
    let mut row = [0.0; RBE2_DOFS];
    row[component] = 1.0;
    row[3..RBE2_DOFS].copy_from_slice(&rotation_coefficients(component, r));
    row
}

/// Adds a single node's three kinematic tie rows to the Gram matrix `BᵀB`.
fn accumulate_gram(gram: &mut SMatrix<f64, RBE2_DOFS, RBE2_DOFS>, r: Vec3) {
    for component in 0..3 {
        let row = kinematics_row(component, r);
        for i in 0..RBE2_DOFS {
            for j in 0..RBE2_DOFS {
                gram[(i, j)] += row[i] * row[j];
            }
        }
    }
}

/// Message used by both [`add_rbe2_at`] and [`rbe2_loads`] when the coupled
/// nodes do not span all six rigid-body motions.
const DEGENERATE_NODES: &str = "rigid remote coupling group is degenerate: its \
     nodes do not span all six rigid-body motions (need at least three \
     non-collinear nodes)";

/// Adds a rigid (RBE2) remote coupling to `builder` (task M2-09).
///
/// Appends six virtual DOFs to `builder` (in order `u0_x, u0_y, u0_z, θ_x,
/// θ_y, θ_z`) and ties all three translation components of every node in
/// `face_nodes` to them with the rigid kinematics
/// `u(x) = u0 + θ × (x − point)`. `nodes` are the mesh node coordinates
/// indexed by the [`NodeIdx`] values in `face_nodes`; `point` is the remote
/// reference point [m].
///
/// Returns the id of the first virtual DOF (`u0_x`); the remaining five are
/// `first + 1 .. first + 6`.
///
/// # Errors
/// * [`FemError::DofConflict`] when a tied DOF is already prescribed by a
///   support or tied by another coupling (propagated from
///   [`DofMapBuilder::tie`]); `build_model` maps this to
///   [`StructuralError::RbeConflict`](crate::StructuralError::RbeConflict)
///   with the offending load and node.
/// * [`FemError::InvalidInput`] when `face_nodes` is empty, does not span all
///   six rigid-body motions (fewer than three non-collinear nodes), or names
///   a node outside `nodes`.
pub fn add_rbe2(
    builder: &mut DofMapBuilder,
    nodes: &[Vec3],
    face_nodes: &[NodeIdx],
    point: Vec3,
) -> Result<usize, FemError> {
    add_rbe2_at(builder, nodes, face_nodes, point).map_err(|(_, error)| error)
}

/// Internal form of [`add_rbe2`] that keeps the offending node index for the
/// [`StructuralError::RbeConflict`](crate::StructuralError::RbeConflict)
/// mapping in `build_model`.
pub(crate) fn add_rbe2_at(
    builder: &mut DofMapBuilder,
    nodes: &[Vec3],
    face_nodes: &[NodeIdx],
    point: Vec3,
) -> Result<usize, (Option<NodeIdx>, FemError)> {
    if face_nodes.is_empty() {
        return Err((
            None,
            FemError::InvalidInput(
                "rigid remote coupling requires at least three non-collinear face nodes, got none"
                    .to_owned(),
            ),
        ));
    }

    // Validate node indices and degeneracy before mutating the builder so a
    // failed setup leaves the DOF map untouched.
    let mut arms = Vec::with_capacity(face_nodes.len());
    let mut gram = SMatrix::<f64, RBE2_DOFS, RBE2_DOFS>::zeros();
    for &node in face_nodes {
        let x = nodes.get(node as usize).ok_or_else(|| {
            (
                Some(node),
                FemError::InvalidInput(format!(
                    "rigid remote coupling references node {node}, but the mesh has only {} nodes",
                    nodes.len()
                )),
            )
        })?;
        let r = sub(*x, point);
        accumulate_gram(&mut gram, r);
        arms.push(r);
    }
    if gram.cholesky().is_none() {
        return Err((None, FemError::InvalidInput(DEGENERATE_NODES.to_owned())));
    }

    let first_virtual_dof = builder.add_virtual(RBE2_DOFS);
    for (&node, r) in face_nodes.iter().zip(arms) {
        for component in 0..3 {
            let dof = 3 * node as usize + component;
            let mut terms = Vec::with_capacity(4);
            terms.push((first_virtual_dof + component, 1.0));
            for (k, coef) in rotation_coefficients(component, r).into_iter().enumerate() {
                if coef != 0.0 {
                    terms.push((first_virtual_dof + 3 + k, coef));
                }
            }
            builder
                .tie(dof, terms)
                .map_err(|error| (Some(node), error))?;
        }
    }
    Ok(first_virtual_dof)
}

/// Equivalent nodal forces of a rigid (RBE2) remote load (task M2-09).
///
/// Distributes a total force `force` [N] and total moment `moment` [N·m]
/// about the remote reference point `point` [m] over the coupled nodes
/// `face_nodes` (coordinates in `nodes`) with the same rigid kinematics as
/// [`add_rbe2`]: the returned vector has one `[f_x, f_y, f_z]` [N] entry per
/// `face_nodes` element, and the linear nodal force field satisfies
///
/// * `Σ f_n = force` (so a pure moment gives zero net force on the face),
/// * `Σ (x_n − point) × f_n = moment`.
///
/// When these nodal loads are reduced through the coupling's [`DofMap`] they
/// become exactly `[force; moment]` on the six virtual reference-point DOFs.
///
/// # Errors
/// * [`FemError::InvalidInput`] when `face_nodes` is empty, names a node
///   outside `nodes`, or is degenerate (the nodes do not span all six
///   rigid-body motions — fewer than three non-collinear nodes).
///
/// [`DofMap`]: fema_fem::dofmap::DofMap
pub fn rbe2_loads(
    nodes: &[Vec3],
    face_nodes: &[NodeIdx],
    point: Vec3,
    force: Vec3,
    moment: Vec3,
) -> Result<Vec<Vec3>, FemError> {
    if face_nodes.is_empty() {
        return Err(FemError::InvalidInput(
            "rigid remote load requires at least three non-collinear face nodes, got none"
                .to_owned(),
        ));
    }

    // Kinematic arms r_n = x_n − c and the Gram matrix BᵀB of the tie matrix.
    let mut arms = Vec::with_capacity(face_nodes.len());
    let mut gram = SMatrix::<f64, RBE2_DOFS, RBE2_DOFS>::zeros();
    for &node in face_nodes {
        let x = nodes.get(node as usize).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "rigid remote load references node {node}, but the mesh has only {} nodes",
                nodes.len()
            ))
        })?;
        let r = sub(*x, point);
        accumulate_gram(&mut gram, r);
        arms.push(r);
    }

    // BᵀB is symmetric positive semi-definite; it is positive definite iff
    // the coupled nodes span all six rigid-body motions. Cholesky detects a
    // degenerate node set before inverting.
    if gram.cholesky().is_none() {
        return Err(FemError::InvalidInput(DEGENERATE_NODES.to_owned()));
    }
    let rhs =
        SVector::<f64, RBE2_DOFS>::from_fn(|i, _| if i < 3 { force[i] } else { moment[i - 3] });
    let inverse = gram.try_inverse().ok_or_else(|| {
        FemError::InvalidInput(
            "rigid remote coupling group is degenerate: singular kinematic matrix".to_owned(),
        )
    })?;
    let q = inverse * rhs;
    if !q.iter().all(|value| value.is_finite()) {
        return Err(FemError::InvalidInput(
            "rigid remote load produced non-finite equivalent nodal forces".to_owned(),
        ));
    }

    // f_n = B_n q = q_u + q_θ × r_n (row dot products of the tie matrix).
    let loads = arms
        .iter()
        .map(|&r| {
            let mut load = [0.0; 3];
            for (component, slot) in load.iter_mut().enumerate() {
                let row = kinematics_row(component, r);
                *slot = (0..RBE2_DOFS).map(|k| row[k] * q[k]).sum();
            }
            load
        })
        .collect();
    Ok(loads)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::ids::Vec3;
    use fema_core::math::{add, cross, norm, sub};
    use fema_fem::dofmap::{DofKind, DofMapBuilder};

    use super::*;

    /// Four non-coplanar? No — four coplanar square corners on z = 0 (a flat
    /// face still spans all six rigid motions).
    fn square_nodes() -> Vec<Vec3> {
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
    }

    const FACE: [NodeIdx; 4] = [0, 1, 2, 3];

    #[test]
    fn ties_encode_rigid_kinematics() {
        let nodes = square_nodes();
        let point = [0.25, -0.5, 1.5];
        let mut builder = DofMapBuilder::new(3 * nodes.len());
        let first = add_rbe2(&mut builder, &nodes, &FACE, point).expect("ties succeed");
        assert_eq!(first, 3 * nodes.len());
        let map = builder.build().expect("dof map builds");
        assert_eq!(map.n_physical(), 12);
        assert_eq!(map.n_total(), 18);
        // Every physical translation is tied to the virtual reference DOFs,
        // so the reduced equation space consists of the six virtual DOFs.
        assert_eq!(map.n_eq(), 6);

        // Choose a rigid motion at the reference point and feed it into the
        // virtual equations; expand must reproduce u0 + θ × r at every node.
        // Tolerances 1e-14 absolute: the expansion is a handful of f64
        // multiplies/adds on coordinates of order 1.
        let u0 = [0.1, -0.2, 0.3];
        let theta = [0.4, -0.5, 0.7];
        let mut x_eq = vec![0.0; map.n_eq()];
        let virtual_values = [u0[0], u0[1], u0[2], theta[0], theta[1], theta[2]];
        for (k, value) in virtual_values.into_iter().enumerate() {
            match map.kind(first + k) {
                DofKind::Free(eq) => x_eq[*eq as usize] = value,
                other => panic!("virtual dof {} must be free, got {other:?}", first + k),
            }
        }
        let expanded = map.expand(&x_eq);
        for (node, x) in nodes.iter().enumerate() {
            let expected = add(u0, cross(theta, sub(*x, point)));
            for component in 0..3 {
                assert_relative_eq!(
                    expanded[3 * node + component],
                    expected[component],
                    epsilon = 1e-14
                );
            }
        }
    }

    #[test]
    fn loads_reproduce_force_and_moment_about_off_point() {
        let nodes = square_nodes();
        let point = [0.3, -0.2, 1.5];
        let force = [120.0, -30.0, 75.0];
        let moment = [10.0, -20.0, 30.0];
        let loads = rbe2_loads(&nodes, &FACE, point, force, moment).expect("loads");

        let mut total_force = [0.0; 3];
        let mut total_moment = [0.0; 3];
        for (node, load) in FACE.iter().zip(&loads) {
            for c in 0..3 {
                total_force[c] += load[c];
            }
            let about = cross(sub(nodes[*node as usize], point), *load);
            for c in 0..3 {
                total_moment[c] += about[c];
            }
        }
        let force_scale = norm(force).max(1.0);
        let moment_scale = norm(moment).max(1.0);
        for c in 0..3 {
            assert_relative_eq!(total_force[c], force[c], epsilon = 1e-11 * force_scale);
            assert_relative_eq!(total_moment[c], moment[c], epsilon = 1e-11 * moment_scale);
        }
    }

    #[test]
    fn pure_moment_has_zero_net_force() {
        let nodes = square_nodes();
        let point = [0.3, -0.2, 1.5];
        let moment = [100.0, -40.0, 25.0];
        let loads = rbe2_loads(&nodes, &FACE, point, [0.0; 3], moment).expect("loads");

        let mut total_force = [0.0; 3];
        let mut total_moment = [0.0; 3];
        for (node, load) in FACE.iter().zip(&loads) {
            for c in 0..3 {
                total_force[c] += load[c];
            }
            let about = cross(sub(nodes[*node as usize], point), *load);
            for c in 0..3 {
                total_moment[c] += about[c];
            }
        }
        let force_scale = norm(moment) / 1.0;
        for c in 0..3 {
            assert_relative_eq!(total_force[c], 0.0, epsilon = 1e-11 * force_scale);
            assert_relative_eq!(total_moment[c], moment[c], epsilon = 1e-11 * norm(moment));
        }
    }

    #[test]
    fn reduced_nodal_loads_equal_virtual_generalized_loads() {
        let nodes = square_nodes();
        let point = [0.3, -0.2, 1.5];
        let force = [120.0, -30.0, 75.0];
        let moment = [10.0, -20.0, 30.0];
        let mut builder = DofMapBuilder::new(3 * nodes.len());
        let first = add_rbe2(&mut builder, &nodes, &FACE, point).expect("ties succeed");
        let map = builder.build().expect("dof map builds");

        let loads = rbe2_loads(&nodes, &FACE, point, force, moment).expect("loads");
        let mut f = vec![0.0; map.n_total()];
        for (node, load) in FACE.iter().zip(&loads) {
            for c in 0..3 {
                f[3 * *node as usize + c] += load[c];
            }
        }
        let reduced = map.reduce_vector(&f);
        for (k, expected) in force.into_iter().chain(moment).enumerate() {
            match map.kind(first + k) {
                DofKind::Free(eq) => assert_relative_eq!(
                    reduced[*eq as usize],
                    expected,
                    epsilon = 1e-10 * expected.abs().max(1.0)
                ),
                other => panic!("virtual dof {} must be free, got {other:?}", first + k),
            }
        }
    }

    #[test]
    fn prescribed_or_duplicate_tie_is_rejected() {
        let nodes = square_nodes();
        let point = [0.0, 0.0, 1.0];

        // Prescribed face node -> DofConflict.
        let mut builder = DofMapBuilder::new(3 * nodes.len());
        builder.prescribe(0, 0.0).expect("prescribe");
        let error = add_rbe2(&mut builder, &nodes, &FACE, point).expect_err("conflict");
        assert!(matches!(error, FemError::DofConflict(_)), "got {error:?}");

        // Double tie -> DofConflict.
        let mut builder = DofMapBuilder::new(3 * nodes.len());
        add_rbe2(&mut builder, &nodes, &FACE, point).expect("first coupling");
        let error = add_rbe2(&mut builder, &nodes, &FACE, point).expect_err("double tie");
        assert!(matches!(error, FemError::DofConflict(_)), "got {error:?}");
    }

    #[test]
    fn add_rbe2_rejects_empty_and_degenerate_groups_before_mutating() {
        let nodes = square_nodes();

        let mut builder = DofMapBuilder::new(3 * nodes.len());
        let err = add_rbe2(&mut builder, &nodes, &[], [0.0; 3]).expect_err("empty group");
        assert!(
            matches!(err, FemError::InvalidInput(ref msg) if msg.contains("non-collinear")),
            "got {err:?}"
        );

        // Two nodes do not span all six rigid-body motions.
        let mut builder = DofMapBuilder::new(3 * nodes.len());
        let err = add_rbe2(&mut builder, &nodes, &[0, 1], [0.0; 3]).expect_err("two nodes");
        assert!(
            matches!(err, FemError::InvalidInput(ref msg) if msg.contains("degenerate")),
            "got {err:?}"
        );

        // Three collinear nodes also leave rotations about their line free.
        let collinear = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let mut builder = DofMapBuilder::new(3 * collinear.len());
        let err =
            add_rbe2(&mut builder, &collinear, &[0, 1, 2], [0.0; 3]).expect_err("collinear nodes");
        assert!(
            matches!(err, FemError::InvalidInput(ref msg) if msg.contains("degenerate")),
            "got {err:?}"
        );
    }

    #[test]
    fn degenerate_group_load_is_rejected() {
        // A single node does not span the three rotations.
        let nodes = square_nodes();
        let error = rbe2_loads(&nodes, &[0], [0.0; 3], [1.0, 0.0, 0.0], [0.0; 3])
            .expect_err("single node is degenerate");
        assert!(matches!(error, FemError::InvalidInput(_)), "got {error:?}");
    }
}
