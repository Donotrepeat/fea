//! Reaction forces and moments — task M1-17 (contracts §10).
//!
//! [`reactions`] recovers the support reactions of a solved linear static
//! analysis from the **residual** `r = Σ_e K_e·u_e − f_ext` over the physical
//! translation DOFs (`dof = 3·node + comp`, contracts §9.3):
//!
//! 1. `Σ_e K_e·u_e` is accumulated with [`fema_fem::element_residual`] using
//!    the same stiffness-only element routine as the static solve (`fe` stays
//!    empty, so the residual is the stiffness action alone),
//! 2. the consistent nodal load vector `f_ext` (recomputed with
//!    [`load_vector`] — the contracts signature of `reactions` carries no
//!    load vector) is subtracted DOF by DOF,
//! 3. at a **free** DOF the residual vanishes (`K·u = f_ext`); at a
//!    **prescribed** (supported) DOF it equals the force the support exerts
//!    **on the body**: a body pulled with +1000 N at XMAX sees −1000 N from
//!    the XMIN support (verified by the patch test below). The
//!    prescribed-value lifting of the assembler makes the support force show
//!    up here — no extra bookkeeping is needed.
//!
//! For each support BC `i` (a `Case::bcs` index; only `Fixed`/`Pinned` own
//! DOFs — M1-13 semantics) the residual entries with
//! `model.supports.owner[dof] == Some(i)` are summed per node into a per-node
//! reaction force `R_n` (only the components that BC constrains). Every BC
//! that owns at least one DOF produces one [`GroupReaction`], in BC order:
//!
//! * `force` — `Σ R_n` [N],
//! * `moment` — `Σ (x_n − c) × R_n` [N·m] about the group's node centroid
//!   `c`, reported in [`GroupReaction::about`],
//! * `group` — the BC's group name.
//!
//! Virtual DOFs (RBE2 remote points, task M2-09) are never element DOFs, so
//! the residual is zero there and no reaction is reported for them (remote
//! point reactions are M2-09's remote point results).
//!
//! As a self-check the global force-equilibrium ratio
//! `|ΣR + ΣF_ext| / max(|ΣF_ext|, ε)` is logged with `info!`; a value above
//! 1e-6 emits a `warn!`. A model built without supports (`build_model(input,
//! false)`) owns no DOFs, reports no reactions and therefore always trips
//! that warning — correctly, because unsupported loads cannot balance.

use std::collections::BTreeMap;

use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::math::{add, cross, norm, sub};
use fema_core::mesh::Mesh;
use fema_fem::error::FemError;
use fema_fem::{ElementBuffer, element_residual, gather};
use fema_post::summary::GroupReaction;
use tracing::{info, warn};

use crate::constitutive::tet_elasticity;
use crate::error::StructuralError;
use crate::loads::load_vector;
use crate::model::StructuralModel;
use crate::static_solve::StaticSolution;
use crate::stiffness::element_stiffness;

/// Force-equilibrium ratio above which [`reactions`] warns (task M1-17).
const EQUILIBRIUM_WARN_RATIO: f64 = 1.0e-6;

/// Denominator floor [N] of the equilibrium ratio, which keeps the ratio
/// finite (and small) when the case carries no external load.
const EQUILIBRIUM_FLOOR_N: f64 = 1.0e-12;

/// Recovers the support reaction forces and moments of a solved static
/// analysis (contracts §10).
///
/// Returns one [`GroupReaction`] per support BC that owns at least one DOF,
/// in BC (`Case::bcs`) order — see the [module docs](self) for the residual
/// formula, the sign convention (the reported force acts **on the body**)
/// and the moment reference point. The global force-equilibrium ratio is
/// logged; a ratio above 1e-6 warns (module docs).
///
/// # Errors
/// * [`StructuralError::Invalid`] when `sol` does not belong to `model` (its
///   DOF vector has the wrong length), a support owner index is not a valid
///   BC index, or a support group resolves to no nodes (no centroid).
/// * [`StructuralError::Group`] when a support's group name is unknown.
/// * [`StructuralError::Fem`] from [`load_vector`] (unknown load group,
///   degenerate loads) and from [`fema_fem::element_residual`] (e.g. a
///   negative Jacobian naming the element).
pub fn reactions(
    input: &FemInput,
    model: &StructuralModel,
    sol: &StaticSolution,
) -> Result<Vec<GroupReaction>, StructuralError> {
    let n_physical = model.dofmap.n_physical();
    let n_total = model.dofmap.n_total();
    if sol.u_full.len() != n_total {
        return Err(StructuralError::Invalid(format!(
            "the solution vector has {} entries, but the model has {n_total} \
             dofs (physical + virtual); pass the StaticSolution of this model",
            sol.u_full.len()
        )));
    }

    // External load vector, recomputed (the contracts §10 signature of
    // `reactions` has no load-vector parameter; `load_vector` is
    // deterministic, so this is exactly the vector the solve used).
    let f_ext = load_vector(input, model)?;

    // Residual Σ_e K_e·u_e over the physical/virtual DOFs: the element
    // routine fills the stiffness only (`fe` stays empty), mirroring the
    // element routine of `static_solve::assemble_stiffness`.
    let tets = &input.mesh.tets;
    let nodes = &input.mesh.nodes;
    let element = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
        let tet = &tets[e];
        let coords = gather(nodes, tet);

        let d =
            tet_elasticity(input.materials, &model.elasticity, e).map_err(|err| err.into_fem())?;

        let ke = element_stiffness(&coords, d).map_err(|err| err.at_elem(e as u32))?;

        // Node-major translation DOFs of the element (contracts §10); `fe`
        // stays empty so the residual accumulates the stiffness action only.
        for &node in tet {
            let base = 3 * node as usize;
            buf.dofs.extend(base..base + 3);
        }
        // nalgebra storage is column-major; the buffer expects row-major.
        buf.ke.reserve(ke.len());
        for row in ke.row_iter() {
            buf.ke.extend(row.iter().copied());
        }
        Ok(())
    };
    let mut residual = element_residual(n_total, input.mesh.n_tets(), &element, &sol.u_full)?;
    // r = K·u − f_ext: at free DOFs r ≈ 0, at supported DOFs r is the
    // reaction force the support exerts on the body (module docs).
    for (r, f) in residual.iter_mut().zip(&f_ext) {
        *r -= f;
    }

    // Per support BC and per node: sum the residual entries of the DOFs the
    // BC owns (owner semantics of task M1-13: the first BC wins; only
    // structural BCs own DOFs). DOFs the BC does not own contribute nothing.
    let mut per_bc: BTreeMap<u16, BTreeMap<u32, [f64; 3]>> = BTreeMap::new();
    for (dof, owner) in model.supports.owner.iter().enumerate() {
        let Some(bc) = owner else { continue };
        let slot = per_bc
            .entry(*bc)
            .or_default()
            .entry((dof / 3) as u32)
            .or_default();
        slot[dof % 3] += residual[dof];
    }

    let mut sum_reaction: Vec3 = [0.0; 3];
    let mut out = Vec::with_capacity(per_bc.len());
    for (index, owned) in per_bc {
        let bc = input.case.bcs.get(index as usize).ok_or_else(|| {
            StructuralError::Invalid(format!(
                "support ownership names bc[{index}], but the case has only \
                 {} bcs",
                input.case.bcs.len()
            ))
        })?;
        // Structural BCs always carry a group (build_supports skips the
        // others, so they never own a DOF).
        let group = bc.group().unwrap_or_default().to_owned();
        let resolved = input.groups.get(&group)?;
        let about = node_centroid(input.mesh, &resolved.nodes, index, &group)?;

        let mut force: Vec3 = [0.0; 3];
        let mut moment: Vec3 = [0.0; 3];
        for (&node, node_force) in &owned {
            for (f, r) in force.iter_mut().zip(node_force) {
                *f += r;
            }
            let arm = sub(input.mesh.nodes[node as usize], about);
            for (m, value) in moment.iter_mut().zip(cross(arm, *node_force)) {
                *m += value;
            }
        }
        for (sum, f) in sum_reaction.iter_mut().zip(force) {
            *sum += f;
        }
        out.push(GroupReaction {
            group,
            force,
            moment,
            about,
        });
    }

    // Global force-equilibrium check over the physical DOFs (virtual DOFs
    // carry no non-remote loads).
    let mut sum_external: Vec3 = [0.0; 3];
    for (i, &f) in f_ext.iter().take(n_physical).enumerate() {
        sum_external[i % 3] += f;
    }
    let ratio = equilibrium_ratio(sum_reaction, sum_external);
    log_equilibrium(ratio, sum_reaction, sum_external);

    Ok(out)
}

/// Node centroid `c` of a group's nodes (the moment reference point,
/// contracts §10).
///
/// # Errors
/// [`StructuralError::Invalid`] when the group resolves to no nodes (an
/// empty group cannot define the reference point); `build_supports` already
/// rejects such groups, so this is defensive.
fn node_centroid(
    mesh: &Mesh,
    nodes: &[u32],
    bc_index: u16,
    group: &str,
) -> Result<Vec3, StructuralError> {
    if nodes.is_empty() {
        return Err(StructuralError::Invalid(format!(
            "bc[{bc_index}] (support group '{group}'): the group resolves to \
             no nodes, so the reaction moment has no reference point"
        )));
    }
    let mut centroid: Vec3 = [0.0; 3];
    for &node in nodes {
        let x = mesh.nodes[node as usize];
        for (c, x_i) in centroid.iter_mut().zip(x) {
            *c += x_i;
        }
    }
    let n = nodes.len() as f64;
    Ok(centroid.map(|value| value / n))
}

/// Global force-equilibrium ratio `|ΣR + ΣF_ext| / max(|ΣF_ext|, ε)`
/// (task M1-17): 0 means the reactions balance the external loads exactly.
fn equilibrium_ratio(sum_reactions: Vec3, sum_external: Vec3) -> f64 {
    let unbalanced = norm(add(sum_reactions, sum_external));
    let denominator = norm(sum_external).max(EQUILIBRIUM_FLOOR_N);
    unbalanced / denominator
}

/// Logs the equilibrium ratio (`info!`) and warns above the threshold
/// (task M1-17).
fn log_equilibrium(ratio: f64, sum_reactions: Vec3, sum_external: Vec3) {
    info!(
        ratio,
        "global force-equilibrium ratio of the reaction forces"
    );
    if ratio > EQUILIBRIUM_WARN_RATIO {
        warn!(
            ratio,
            sum_reactions = ?sum_reactions,
            sum_external = ?sum_external,
            "global force equilibrium violated: the reaction forces do not \
             balance the external loads (relative error above the 1e-6 \
             threshold); check the supports and loads of the case"
        );
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::resolve_materials;
    use fema_core::case::{BcSpec, Case, Dof, LoadSpec};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::resolve_groups;
    use fema_core::material::MaterialLibrary;
    use fema_core::math::{add, norm};
    use fema_core::mesh::Mesh;
    use fema_core::progress::RunContext;
    use fema_post::summary::SolveStats;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, isotropic_material, structural_case};

    use super::*;
    use crate::loads::load_vector;
    use crate::model::build_model;
    use crate::solve_static;

    /// Bundles `case` and `mesh` into a resolved [`FemInput`] (inline
    /// material definitions, so an empty library suffices). The resolved
    /// groups and materials are leaked: test fixtures live for the whole
    /// process.
    fn fem_input(case: &Case, mesh: &Mesh) -> FemInput<'static> {
        let groups = resolve_groups(mesh, &case.groups).expect("box mesh resolves all group tags");
        let library = MaterialLibrary::empty();
        let materials = resolve_materials(case, mesh, &groups, &library)
            .expect("testkit case materials resolve");
        FemInput::new(
            Box::leak(Box::new(case.clone())),
            Box::leak(Box::new(mesh.clone())),
            Box::leak(Box::new(groups)),
            Box::leak(Box::new(materials)),
        )
    }

    /// The uniaxial patch-test setup (as in `tests/static_solve.rs`): box
    /// [0,1]×[0,0.1]×[0,0.1] with 4 cells along x, E = 200 GPa, ν = 0.3;
    /// x pinned on XMIN, y pinned on YMIN, z pinned on ZMIN (rollers), and a
    /// total force of (1000, 0, 0) N on XMAX.
    fn uniaxial_input() -> (Case, Mesh) {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 0.1, 0.1],
            divisions: [4, 1, 1],
        });
        let groups: BTreeMap<String, fema_core::groups::GroupDef> = [
            ("xmin", face_group(&[face::XMIN])),
            ("xmax", face_group(&[face::XMAX])),
            ("ymin", face_group(&[face::YMIN])),
            ("zmin", face_group(&[face::ZMIN])),
        ]
        .into_iter()
        .map(|(name, def)| (name.to_owned(), def))
        .collect();

        let case = structural_case(
            "uniaxial_patch",
            groups,
            vec![isotropic_material(
                "steel",
                Vec::new(),
                200.0e9,
                0.3,
                7850.0,
            )],
            vec![
                BcSpec::Pinned {
                    group: "xmin".to_owned(),
                    dofs: vec![Dof::X],
                },
                BcSpec::Pinned {
                    group: "ymin".to_owned(),
                    dofs: vec![Dof::Y],
                },
                BcSpec::Pinned {
                    group: "zmin".to_owned(),
                    dofs: vec![Dof::Z],
                },
            ],
            vec![LoadSpec::Force {
                group: "xmax".to_owned(),
                vector: [1000.0, 0.0, 0.0],
            }],
        );
        (case, mesh)
    }

    /// The cantilever setup (acceptance criterion): box
    /// [0,0.2]×[0,0.02]×[0,0.02] with 8 cells along x, fixed on XMIN, and a
    /// total force of (0, 0, −100) N on XMAX.
    fn cantilever_input() -> (Case, Mesh) {
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [0.2, 0.02, 0.02],
            divisions: [8, 1, 1],
        });
        let groups: BTreeMap<String, fema_core::groups::GroupDef> = [
            ("xmin", face_group(&[face::XMIN])),
            ("xmax", face_group(&[face::XMAX])),
        ]
        .into_iter()
        .map(|(name, def)| (name.to_owned(), def))
        .collect();

        let case = structural_case(
            "cantilever",
            groups,
            vec![isotropic_material(
                "steel",
                Vec::new(),
                200.0e9,
                0.3,
                7850.0,
            )],
            vec![BcSpec::Fixed {
                group: "xmin".to_owned(),
            }],
            vec![LoadSpec::Force {
                group: "xmax".to_owned(),
                vector: [0.0, 0.0, -100.0],
            }],
        );
        (case, mesh)
    }

    /// Force-equilibrium ratio of a solved model, recomputed from the public
    /// pieces (the returned reactions and `load_vector`) the same way
    /// `reactions` does internally.
    fn equilibrium_of(input: &FemInput, model: &StructuralModel, rx: &[GroupReaction]) -> f64 {
        let f_ext = load_vector(input, model).expect("load vector recomputes");
        let mut sum_external: Vec3 = [0.0; 3];
        for (i, &f) in f_ext.iter().take(model.dofmap.n_physical()).enumerate() {
            sum_external[i % 3] += f;
        }
        let mut sum_reactions: Vec3 = [0.0; 3];
        for reaction in rx {
            for (sum, f) in sum_reactions.iter_mut().zip(reaction.force) {
                *sum += f;
            }
        }
        let unbalanced = norm(add(sum_reactions, sum_external));
        unbalanced / norm(sum_external).max(EQUILIBRIUM_FLOOR_N)
    }

    /// **Uniaxial patch test** (acceptance criterion): the XMIN support
    /// reaction force is exactly −1000 N in x — the support pulls back on
    /// the body against the +1000 N load — and the lateral rollers carry no
    /// force (the exact uniaxial solution has σ_yy = σ_zz = 0). The global
    /// equilibrium ratio stays below 1e-8 and no equilibrium warning fires.
    #[test]
    fn uniaxial_patch_test_reaction_is_minus_load() {
        let (case, mesh) = uniaxial_input();
        let input = fem_input(&case, &mesh);
        let ctx = RunContext::new_silent();

        let (model, solution) = solve_static(&input, &ctx).expect("patch test solves");
        let subscriber = CapturingSubscriber::default();
        let rx = tracing::subscriber::with_default(subscriber.clone(), || {
            tracing::callsite::rebuild_interest_cache();
            reactions(&input, &model, &solution).expect("patch test reactions")
        });

        // One entry per support BC, in BC order: xmin (bc 0), ymin (bc 1),
        // zmin (bc 2). The thermal-bc index shift is covered by M1-13.
        assert_eq!(rx.len(), 3);

        let xmin = &rx[0];
        assert_eq!(xmin.group, "xmin");
        // The XMIN face is pinned in x only, so only the x component can
        // carry force; 1e-8 relative (acceptance criterion) ≫ solver
        // round-off.
        assert_relative_eq!(xmin.force[0], -1000.0, max_relative = 1.0e-8);
        assert_eq!(xmin.force[1], 0.0, "y is not owned by bc[0]");
        assert_eq!(xmin.force[2], 0.0, "z is not owned by bc[0]");
        // Centroid of the 9 XMIN face nodes.
        assert_relative_eq!(
            xmin.about.as_slice(),
            [0.0, 0.05, 0.05].as_slice(),
            epsilon = 1e-12
        );
        // The exact patch-test solution has zero traction on the y = 0 and
        // z = 0 planes, so no moment is needed; absolute 1e-9 N·m leaves
        // only solver round-off.
        for value in &xmin.moment {
            assert_relative_eq!(*value, 0.0, epsilon = 1.0e-9);
        }

        // The y and z rollers carry (nearly) no force: the exact solution
        // satisfies their constraints, so their reactions vanish to
        // round-off; absolute 1e-6 N ≫ solver round-off, ≪ 1000 N.
        assert_relative_eq!(rx[1].force[1], 0.0, epsilon = 1.0e-6);
        assert_relative_eq!(rx[2].force[2], 0.0, epsilon = 1.0e-6);

        // Global equilibrium (acceptance criterion): < 1e-8.
        let ratio = equilibrium_of(&input, &model, &rx);
        assert!(ratio < 1.0e-8, "equilibrium ratio {ratio} must be < 1e-8");
        let logged = subscriber.logged.lock().expect("not poisoned").join("\n");
        assert!(
            !logged.contains("equilibrium violated"),
            "a balanced model must not warn: {logged}"
        );
    }

    /// **Cantilever** (acceptance criterion): fixed at XMIN, −100 N in z at
    /// XMAX. The reaction force is (0, 0, +100) and the reaction moment
    /// about y is −100·0.2 = −20 N·m about the face centroid (the sign: the
    /// load's moment about the centroid is +20, so the reaction moment is
    /// its negative — 2% relative tolerance per the acceptance criterion).
    /// The equilibrium ratio stays below 1e-8.
    #[test]
    fn cantilever_reaction_force_and_moment() {
        let (case, mesh) = cantilever_input();
        let input = fem_input(&case, &mesh);
        let ctx = RunContext::new_silent();

        let (model, solution) = solve_static(&input, &ctx).expect("cantilever solves");
        let rx = reactions(&input, &model, &solution).expect("cantilever reactions");

        assert_eq!(rx.len(), 1, "one fixed support");
        let fixed = &rx[0];
        assert_eq!(fixed.group, "xmin");
        // Force balance: the support pushes back with +100 N in z; the axial
        // (x) and lateral (y) reactions are self-equilibrated and cancel.
        // 1e-8 relative on the 100 N component (acceptance level), absolute
        // 1e-6 N for the cancelled components (≪ the O(kN) nodal axial
        // forces that cancel, ≫ solver round-off).
        assert_relative_eq!(fixed.force[2], 100.0, max_relative = 1.0e-8);
        assert_relative_eq!(fixed.force[0], 0.0, epsilon = 1.0e-6);
        assert_relative_eq!(fixed.force[1], 0.0, epsilon = 1.0e-6);

        // Moment about the centroid of the 9 fixed-face nodes, (0, 0.01,
        // 0.01): M_y = −F·L = −20 N·m, carried by the antisymmetric axial
        // reaction stresses. 2% relative (acceptance criterion).
        assert_relative_eq!(
            fixed.about.as_slice(),
            [0.0, 0.01, 0.01].as_slice(),
            epsilon = 1e-12
        );
        assert_relative_eq!(fixed.moment[1], -20.0, max_relative = 0.02);
        // The load has no moment about the centroid in x or z, so neither
        // has the reaction system (global moment equilibrium).
        assert_relative_eq!(fixed.moment[0], 0.0, epsilon = 1.0e-9);
        assert_relative_eq!(fixed.moment[2], 0.0, epsilon = 1.0e-9);

        // Global equilibrium (acceptance criterion): < 1e-8.
        let ratio = equilibrium_of(&input, &model, &rx);
        assert!(ratio < 1.0e-8, "equilibrium ratio {ratio} must be < 1e-8");
    }

    /// A model built without supports owns no DOFs: no reactions are
    /// reported and the unbalanced loads trip the equilibrium warning.
    #[test]
    fn unsupported_loads_report_no_reactions_and_warn() {
        let (case, mesh) = uniaxial_input();
        let input = fem_input(&case, &mesh);
        let model = build_model(&input, false).expect("free-free model builds");

        let n_nodes = input.mesh.n_nodes();
        let solution = StaticSolution {
            displacement: vec![[0.0; 3]; n_nodes],
            u_full: vec![0.0; model.dofmap.n_total()],
            remote_points: Vec::new(),
            stats: SolveStats::default(),
        };

        let subscriber = CapturingSubscriber::default();
        let rx = tracing::subscriber::with_default(subscriber.clone(), || {
            tracing::callsite::rebuild_interest_cache();
            reactions(&input, &model, &solution).expect("no owned dofs, no reactions")
        });

        assert!(rx.is_empty(), "no support owns a DOF");
        let logged = subscriber.logged.lock().expect("not poisoned").join("\n");
        assert!(
            logged.contains("equilibrium violated"),
            "unbalanced loads must warn: {logged}"
        );
    }

    /// The equilibrium ratio is scale-free and 0 for a balanced system; the
    /// 1e-12 N floor keeps it finite (and 0) for a load-free case.
    #[test]
    fn equilibrium_ratio_math() {
        // Exact balance → 0.
        assert_relative_eq!(
            equilibrium_ratio([-100.0, 0.0, 0.0], [100.0, 0.0, 0.0]),
            0.0,
            epsilon = 1e-15
        );
        // 1 N out of 100 N out of balance → 0.01, regardless of the sign.
        assert_relative_eq!(
            equilibrium_ratio([-99.0, 0.0, 0.0], [100.0, 0.0, 0.0]),
            0.01,
            epsilon = 1e-15
        );
        assert_relative_eq!(
            equilibrium_ratio([-101.0, 0.0, 0.0], [100.0, 0.0, 0.0]),
            0.01,
            epsilon = 1e-15
        );
        // The balance is measured on the vector norm, not per component:
        // ΣR = (−80, −60, 0), ΣF_ext = (100, 0, 0) leaves (20, −60, 0)
        // unbalanced, |·| = √4000 → ratio √4000/100.
        assert_relative_eq!(
            equilibrium_ratio([-80.0, -60.0, 0.0], [100.0, 0.0, 0.0]),
            4000.0_f64.sqrt() / 100.0,
            epsilon = 1e-12
        );
        // No loads and no reactions → 0 (the floor absorbs the zero
        // denominator).
        assert_relative_eq!(equilibrium_ratio([0.0; 3], [0.0; 3]), 0.0, epsilon = 0.0);
    }

    /// A solution vector whose length does not match the model's DOF count
    /// is rejected with a message naming both lengths.
    #[test]
    fn mismatched_solution_length_is_rejected() {
        let (case, mesh) = uniaxial_input();
        let input = fem_input(&case, &mesh);
        let model = build_model(&input, true).expect("model builds");

        let solution = StaticSolution {
            displacement: Vec::new(),
            u_full: vec![0.0; model.dofmap.n_total() - 1],
            remote_points: Vec::new(),
            stats: SolveStats::default(),
        };
        let error = reactions(&input, &model, &solution).expect_err("length mismatch");
        let message = error.to_string();
        assert!(
            message.contains("solution vector") && message.contains("dofs"),
            "error must name the mismatch: {message}"
        );
    }

    /// Subscriber that records the fields of every event it sees (adapted
    /// from the `loads` module tests) for `warn!` assertions.
    #[derive(Clone, Default)]
    struct CapturingSubscriber {
        /// One string per event, with all its fields.
        logged: std::sync::Arc<std::sync::Mutex<Vec<String>>>,
    }

    impl tracing::Subscriber for CapturingSubscriber {
        fn enabled(&self, _metadata: &tracing::Metadata<'_>) -> bool {
            true
        }

        fn new_span(&self, _span: &tracing::span::Attributes<'_>) -> tracing::Id {
            tracing::Id::from_u64(1)
        }

        fn record(&self, _span: &tracing::Id, _values: &tracing::span::Record<'_>) {}

        fn record_follows_from(&self, _span: &tracing::Id, _follows: &tracing::Id) {}

        fn event(&self, event: &tracing::Event<'_>) {
            let mut visitor = FieldVisitor(String::new());
            event.record(&mut visitor);
            self.logged
                .lock()
                .expect("captured events poisoned")
                .push(visitor.0);
        }

        fn enter(&self, _span: &tracing::Id) {}

        fn exit(&self, _span: &tracing::Id) {}
    }

    /// Records every field of an event as `name=value` pairs.
    struct FieldVisitor(String);

    impl tracing::field::Visit for FieldVisitor {
        fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
            use std::fmt::Write;
            let _ = write!(self.0, "{}={:?} ", field.name(), value);
        }
    }
}
