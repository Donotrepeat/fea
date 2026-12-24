//! Modal analysis driver — tasks M2-03 (contracts §10) and M2-18.
//!
//! [`solve_modal_with_stats`] runs the structural free-vibration pipeline:
//!
//! 1. **Build** the structural model ([`build_model`]): with supports
//!    (`Fixed`/`Pinned`) unless `[modal] free_free = true`, which builds
//!    without supports so the rigid-body modes appear at ≈ 0 Hz.
//! 2. **Assemble K** ([`element_stiffness`] of each tet's material `D`) and
//!    **M** ([`element_mass`] with each tet's material density), both into
//!    the same equation-space sparsity pattern. Model build, density check,
//!    `K` and `M` share one `Assemble` stage — the same wall-time scope
//!    `solve_static` reports in `SolveStats::assemble_s`.
//! 3. **Eigen** ([`shift_invert_lanczos`]): solve `K φ = λ M φ` for the
//!    requested number of modes; frequencies `f = √λ/(2π)`, mode shapes
//!    mass-normalized and expanded to per-node vectors; effective mass
//!    participation ([`participation`], task M2-04) and total mass.
//!    The shift-invert factorization runs inside the Lanczos call, so its
//!    time is folded into `SolveStats::solve_s` and `SolveStats::factor_s`
//!    remains `0.0` (there is no separate factorization hook in the
//!    eigensolver). Expansion/participation run in a second `Solve` stage
//!    with the `"participation"` progress message and cooperative
//!    cancellation checks.
//!
//! [`solve_modal`] is the original solution-only entry point; it delegates
//! to [`solve_modal_with_stats`] and discards the statistics.
//!
//! Shift: default `σ = −(2π·1 Hz)²` so the modes start from the rigid-body
//! end of the spectrum; `[modal] shift_hz` overrides it with
//! `σ = (2π·shift_hz)²` (contracts §9.5). Number of modes from
//! `[modal] modes` (default 6), tolerance from `[modal] tolerance`
//! (default 1e-8).
//!
//! Rigid-body modes are kept and flagged in [`ModalSolution::rigid`]:
//! `f < max(0.1 Hz, 1e-3·f_first_elastic)` where `f_first_elastic` is the
//! smallest frequency above 1 Hz (fallback: 3 × 0.1 Hz = 0.3 Hz).

use std::f64::consts::PI;
use std::time::Instant;

use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::progress::{RunContext, Stage};
use fema_fem::eigen::{EigenError, EigenOptions};
use fema_fem::{ElementBuffer, assemble, gather, shift_invert_lanczos};
use fema_post::summary::{ModeParticipation, SolveStats};
use tracing::{info, warn};

use crate::constitutive::tet_material;
use crate::error::StructuralError;
use crate::mass::element_mass;
use crate::model::{StructuralModel, build_model};
use crate::participation::participation_with_cancel;
use crate::static_solve::{assemble_stiffness, cancel_through_fem};

/// Default mode count when the case has no `[modal] modes`.
const DEFAULT_MODES: usize = 6;
/// Default eigen residual tolerance (contracts §5 `[modal]`).
const DEFAULT_TOLERANCE: f64 = 1.0e-8;
/// Eigen residual above which a warning is logged.
const RESIDUAL_WARN: f64 = 1.0e-6;

/// Result of a modal analysis (contracts §10).
#[derive(Debug, Clone)]
pub struct ModalSolution {
    /// Natural frequencies [Hz], ascending.
    pub frequencies_hz: Vec<f64>,
    /// Eigenvalues `λ = ω²` [rad²/s²], ascending (raw eigensolver output;
    /// small negative values are possible for rigid-body modes).
    pub eigenvalues: Vec<f64>,
    /// Mass-normalized mode shapes, per mode per mesh node (`φᵀMφ = 1`).
    pub modes: Vec<Vec<Vec3>>,
    /// Effective mass participation per mode (task M2-04).
    pub participation: Vec<ModeParticipation>,
    /// Total translational mass [kg] (`rᵀ M r`).
    pub total_mass: f64,
    /// Whether each mode is a rigid-body mode:
    /// `f < max(0.1 Hz, 1e-3·f_first_elastic)` (fallback 0.3 Hz).
    pub rigid: Vec<bool>,
}

/// Solves the case's modal analysis and returns the solution only
/// (contracts §10).
///
/// Delegates to [`solve_modal_with_stats`] and discards the [`SolveStats`];
/// the progress stages, cancellation behavior and results are identical.
///
/// # Errors
/// See [`solve_modal_with_stats`].
pub fn solve_modal(input: &FemInput, ctx: &RunContext) -> Result<ModalSolution, StructuralError> {
    solve_modal_with_stats(input, ctx).map(|(solution, _)| solution)
}

/// Solves the case's modal analysis and returns the solution together with
/// real [`SolveStats`] from the single model build (contracts §10, additive
/// wave-12 entry point for pipeline `ModalSummary::solve`).
///
/// Reports one `Assemble` stage covering the model build, density check and
/// assembly of `K` and `M` (progress messages `"assemble K"` and
/// `"assemble M"`), an eigen `Solve` stage per shift-invert attempt
/// (progress message `"eigen"`), and a final `Solve` stage for post-solve
/// expansion and effective-mass participation (progress message
/// `"participation"`). Cancellation is checked on entry, during assembly,
/// inside the Lanczos iteration, between modes and inside the participation
/// element loop.
///
/// `SolveStats::assemble_s` matches [`solve_static`](crate::solve_static)'s
/// scope (model build + matrix assembly). `SolveStats::solve_s` is the wall
/// time of the shift-invert Lanczos solve(s), including every retry and the
/// internal eigen factorization; there is no separate factorization hook in
/// the eigensolver, so `SolveStats::factor_s` stays `0.0` (documented fold).
///
/// # Errors
/// * [`StructuralError::MissingDensity`] when a resolved material has no
///   density (needed for the mass matrix).
/// * [`StructuralError::Eigen`] for an [`EigenError`] from the eigensolver
///   (e.g. `NotConverged` when no modes could be found).
/// * [`StructuralError::Cancelled`] when the context's token fires.
/// * Errors of [`build_model`] and the element assembly (e.g. a negative
///   Jacobian naming the element).
pub fn solve_modal_with_stats(
    input: &FemInput,
    ctx: &RunContext,
) -> Result<(ModalSolution, SolveStats), StructuralError> {
    ctx.check()?;

    let spec = input.case.modal.as_ref();
    let n_modes = spec.map(|s| s.modes).unwrap_or(DEFAULT_MODES);
    let tolerance = spec.map(|s| s.tolerance).unwrap_or(DEFAULT_TOLERANCE);
    let shift = match spec.and_then(|s| s.shift_hz) {
        Some(hz) => (2.0 * PI * hz).powi(2),
        None => -(2.0 * PI).powi(2),
    };
    let free_free = spec.is_some_and(|s| s.free_free);

    let mut stats = SolveStats::default();

    // ---- Assemble: model build + density check + K and M (same wall-time
    // scope as `solve_static`'s `assemble_s`).
    let assemble_start = Instant::now();
    let (model, k, m) = ctx.stage(Stage::Assemble, || -> Result<_, StructuralError> {
        let model = build_model(input, !free_free)?;
        check_densities(input)?;

        ctx.progress(Stage::Assemble, None, "assemble K");
        let k = assemble_stiffness(input, &model, &ctx.cancel)?.matrix;

        ctx.progress(Stage::Assemble, None, "assemble M");
        let m = assemble_mass(input, &model, &ctx.cancel)?.matrix;

        Ok((model, k, m))
    })?;
    stats.assemble_s = assemble_start.elapsed().as_secs_f64();

    // ---- Solve the generalized eigenproblem.
    let n_eq = model.dofmap.n_eq();
    let effective_modes = n_modes.min(n_eq);
    if effective_modes == 0 {
        return Err(StructuralError::Eigen(EigenError::NotConverged {
            got: 0,
            wanted: n_modes,
        }));
    }
    let opts_base = EigenOptions {
        n_modes: effective_modes,
        shift,
        tolerance,
        max_subspace: None,
        seed: 1,
        max_memory_mb: input.case.solver.max_memory_mb,
    };

    // A request with the default (negative) shift first; on convergence
    // failure (the tiny default shift can make K − σM ill-conditioned for
    // free-free models, where λ_min = 0), retry with a more negative shift.
    // Any shift below the rigid-body modes selects the same lowest
    // eigenvalues, while a larger |σ| improves the conditioning.
    let solve_start = Instant::now();
    let mut shift_try = shift;
    let mut attempts = 0_u32;
    let eigen = loop {
        let opts = EigenOptions {
            shift: shift_try,
            ..opts_base.clone()
        };
        let outcome = ctx.stage(
            Stage::Solve,
            || -> Result<fema_fem::EigenResult, StructuralError> {
                if attempts == 0 {
                    ctx.progress(Stage::Solve, None, "eigen");
                }
                shift_invert_lanczos(&k, &m, &opts, &ctx.cancel).map_err(StructuralError::from)
            },
        );
        match outcome {
            Ok(result) => break result,
            Err(StructuralError::Eigen(EigenError::NotConverged { got, wanted }))
                if shift_try < 0.0 && attempts < 6 =>
            {
                attempts += 1;
                shift_try *= 100.0;
                tracing::debug!(
                    shift = %shift_try,
                    got,
                    wanted,
                    "eigen solve did not converge at the default shift; retrying with a larger |shift|"
                );
            }
            Err(err) => return Err(err),
        }
    };
    stats.solve_s = solve_start.elapsed().as_secs_f64();
    // The eigen factorization happens inside `shift_invert_lanczos`, so its
    // time is folded into `solve_s`; there is no separate factor timer.

    let lanczos_steps = eigen.lanczos_steps;

    // ---- Post-solve: residuals, frequencies, expanded modes, rigidity flags,
    // total mass and effective-mass participation. Reported as a `Solve` stage
    // (part of the modal solve, not pipeline post-processing) so the work is
    // visible in `RunOutcome::stage_times` and cancellation-aware.
    let solution = ctx.stage(
        Stage::Solve,
        || -> Result<ModalSolution, StructuralError> {
            ctx.progress(Stage::Solve, None, "participation");
            ctx.check()?;

            for (index, &residual) in eigen.residuals.iter().enumerate() {
                if residual > RESIDUAL_WARN {
                    warn!(
                        mode = index + 1,
                        residual = %residual,
                        "modal eigenmode residual exceeds {RESIDUAL_WARN:e}"
                    );
                }
                // Poll between modes so cancellation is honoured promptly.
                ctx.check()?;
            }

            // Frequencies, expanded modes, rigidity flags.
            let frequencies_hz: Vec<f64> = eigen
                .eigenvalues
                .iter()
                .map(|&lambda| {
                    if lambda > 0.0 {
                        lambda.sqrt() / (2.0 * PI)
                    } else {
                        // Small negative eigenvalues belong to rigid-body modes.
                        0.0
                    }
                })
                .collect();

            let physical = model.dofmap.n_physical();
            let modes: Vec<Vec<Vec3>> = eigen
                .eigenvectors
                .iter()
                .map(|phi| {
                    let full = model.dofmap.expand(phi);
                    full[..physical]
                        .as_chunks::<3>()
                        .0
                        .iter()
                        .map(|u| [u[0], u[1], u[2]])
                        .collect()
                })
                .collect();
            ctx.check()?;

            let f_first_elastic = frequencies_hz
                .iter()
                .copied()
                .filter(|&f| f > 1.0)
                .fold(f64::INFINITY, f64::min);
            let rigid_bound = if f_first_elastic.is_finite() {
                0.1_f64.max(1.0e-3 * f_first_elastic)
            } else {
                // Fallback: 3 × the 0.1 Hz bound.
                0.3
            };
            let rigid: Vec<bool> = frequencies_hz.iter().map(|&f| f < rigid_bound).collect();

            // Total mass and participation (M2-04); participation polls the
            // cancellation token once per element and per mode.
            let total_mass = crate::loads::structural_mass(input)?.unwrap_or(0.0);
            let participation =
                participation_with_cancel(input, &modes, total_mass, Some(&ctx.cancel))?;

            info!(
                n_modes = frequencies_hz.len(),
                first_hz = frequencies_hz.first().copied().unwrap_or(0.0),
                rigid_modes = rigid.iter().filter(|&&r| r).count(),
                lanczos_steps,
                total_mass_kg = %total_mass,
                "modal analysis finished"
            );

            Ok(ModalSolution {
                frequencies_hz,
                eigenvalues: eigen.eigenvalues.clone(),
                modes,
                participation,
                total_mass,
                rigid,
            })
        },
    )?;

    stats.n_dofs = model.dofmap.n_physical();
    stats.n_eq = model.dofmap.n_eq();
    stats.nnz = model.pattern.nnz();

    Ok((solution, stats))
}

/// Checks that every resolved material carries a density (needed for the
/// mass matrix) and reports [`StructuralError::MissingDensity`] otherwise.
fn check_densities(input: &FemInput) -> Result<(), StructuralError> {
    for resolved in &input.materials.materials {
        if resolved.material.density.is_none() {
            return Err(StructuralError::MissingDensity {
                material: resolved.material.name.clone(),
            });
        }
    }
    Ok(())
}

/// Assembles the global consistent mass matrix from the Tet10 element mass
/// matrices (contracts §9.4/§10) into the same pattern as `K`.
fn assemble_mass(
    input: &FemInput,
    model: &StructuralModel,
    cancel: &fema_core::CancelToken,
) -> Result<fema_fem::AssembledSystem, StructuralError> {
    let tets = &input.mesh.tets;
    let nodes = &input.mesh.nodes;

    let element = |e: usize, buf: &mut ElementBuffer| -> Result<(), fema_fem::error::FemError> {
        let tet = &tets[e];
        let coords = gather(nodes, tet);
        let (_, resolved) = tet_material(input.materials, e).map_err(|err| err.into_fem())?;
        let Some(rho) = resolved.material.density else {
            return Err(fema_fem::error::FemError::InvalidInput(format!(
                "material '{}' has no density (required for modal analysis)",
                resolved.material.name
            )));
        };

        let me = element_mass(&coords, rho).map_err(|err| err.at_elem(e as u32))?;
        for &node in tet {
            let base = 3 * node as usize;
            buf.dofs.extend(base..base + 3);
        }
        // nalgebra storage is column-major; assembly expects row-major.
        buf.ke.reserve(me.len());
        for row in me.row_iter() {
            buf.ke.extend(row.iter().copied());
        }
        Ok(())
    };

    assemble(
        &model.pattern,
        &model.dofmap,
        input.mesh.n_tets(),
        &element,
        cancel,
    )
    .map_err(cancel_through_fem)
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::{ElementMaterials, ResolvedMaterial};
    use fema_core::case::BcSpec;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Elastic, Material, MaterialSource};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, modal_case, steel};

    use super::*;

    /// A cantilever/rod box along x with a steel material.
    fn box_input(
        min: [f64; 3],
        max: [f64; 3],
        divisions: [usize; 3],
        bcs: Vec<BcSpec>,
        n_modes: usize,
        free_free: bool,
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(box_mesh(&BoxMeshSpec {
            min,
            max,
            divisions,
        })));
        let defs: BTreeMap<String, GroupDef> =
            [("fixed".to_owned(), face_group(&[face::XMIN]))].into();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("groups resolve"),
        ));
        let case = Box::leak(Box::new(modal_case(
            "modal_test",
            defs,
            vec![steel(Vec::new())],
            bcs,
        )));
        if let Some(modal) = case.modal.as_mut() {
            modal.modes = n_modes;
            modal.free_free = free_free;
        }
        let resolved = ResolvedMaterial {
            material: Material {
                name: "steel".to_owned(),
                description: None,
                density: Some(7850.0),
                elastic: Some(Elastic::Isotropic {
                    youngs_modulus: 210.0e9,
                    poisson_ratio: 0.3,
                }),
                yield_strength: None,
                ultimate_strength: None,
                conductivity: None,
                specific_heat: None,
                emissivity: None,
            },
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        };
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![resolved],
            tet_material: vec![0; mesh.n_tets()],
        }));
        FemInput::new(case, mesh, groups, materials)
    }

    /// Frequencies [Hz] of the modes whose translational displacement energy
    /// is > 80 % axial (u_x), in ascending order. Slender-rod lowest modes are
    /// bending/torsion, so the axial acceptance checks select these modes by
    /// shape rather than by index.
    fn axial_frequencies(sol: &ModalSolution) -> Vec<f64> {
        sol.modes
            .iter()
            .zip(&sol.frequencies_hz)
            .filter(|(mode, _)| {
                let mut ux = 0.0;
                let mut total = 0.0;
                for u in mode.iter() {
                    ux += u[0] * u[0];
                    total += u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
                }
                total > 0.0 && ux > 0.8 * total
            })
            .map(|(_, &f)| f)
            .collect()
    }

    /// Acceptance: fixed-free rod (1×1×4 cells along x, L = 0.2 m, 10×10 mm
    /// section) — axial natural frequencies match bar theory
    /// `f_n = (2n−1)/(2L)·√(E/ρ)` within 5 %. The lowest modes of this
    /// slender rod are bending/torsion, so the axial modes are picked out by
    /// their shape (u_x dominates).
    #[test]
    fn fixed_free_rod_frequencies_match_bar_theory() {
        let input = box_input(
            [0.0, 0.0, 0.0],
            [0.2, 0.01, 0.01],
            [4, 1, 1],
            vec![BcSpec::Fixed {
                group: "fixed".to_owned(),
            }],
            24,
            false,
        );
        let ctx = RunContext::new_silent();
        let sol = solve_modal(&input, &ctx).expect("modal solve");

        let axial = axial_frequencies(&sol);
        assert!(
            axial.len() >= 2,
            "expected at least two axial-dominated modes among 24, got {axial:?}"
        );

        // Bar theory axial frequencies: f_n = (2n−1)/(4L)·√(E/ρ).
        let c = (210.0e9_f64 / 7850.0).sqrt();
        let l = 0.2;
        for n in 1..=2 {
            let f_theory = (2 * n - 1) as f64 / (4.0 * l) * c;
            let fe = axial[n - 1];
            assert!(
                (fe - f_theory).abs() / f_theory < 0.05,
                "axial mode {n}: FE {fe} Hz vs bar theory {f_theory} Hz"
            );
        }
        // The first axial mode has maximum displacement at the free end.
        let mode1 = &sol.modes[0];
        let n_nodes = input.mesh.n_nodes();
        let (free_max, max_node) = mode1
            .iter()
            .enumerate()
            .map(|(i, u)| ((u[0].powi(2) + u[1].powi(2) + u[2].powi(2)).sqrt(), i))
            .fold(
                (0.0, 0),
                |(m, mi), (v, i)| if v > m { (v, i) } else { (m, mi) },
            );
        assert!(free_max > 0.0);
        assert_relative_eq!(input.mesh.nodes[max_node][0], 0.2, epsilon = 1.0e-12);
        assert_eq!(mode1.len(), n_nodes);
        // No rigid modes on a supported cantilever.
        assert!(sol.rigid.iter().all(|&r| !r));
    }

    /// Acceptance (M2-03 coarse case): the task's "2 Tet10 elements (built
    /// with `fema-testkit::box_mesh`, 1×1×2 cells)" rod must match bar theory
    /// within 10 %. The testkit box's Kuhn subdivision emits 6 Tet10 per cell
    /// (12 tets here), so this is the closest coarse mesh `box_mesh` can
    /// produce for a prismatic rod — two non-degenerate tetrahedra cannot fill
    /// a rectangular bar. The finer 1×1×4 (4-cell) case above is checked
    /// within 5 %.
    #[test]
    fn coarse_two_cell_rod_frequencies_within_ten_percent() {
        let input = box_input(
            [0.0, 0.0, 0.0],
            [0.2, 0.01, 0.01],
            [2, 1, 1],
            vec![BcSpec::Fixed {
                group: "fixed".to_owned(),
            }],
            24,
            false,
        );
        assert_eq!(
            input.mesh.n_tets(),
            12,
            "box_mesh 1×1×2 cells = 12 Kuhn Tet10 elements"
        );
        let ctx = RunContext::new_silent();
        let sol = solve_modal(&input, &ctx).expect("coarse modal solve");

        let axial = axial_frequencies(&sol);
        assert!(
            !axial.is_empty(),
            "expected an axial-dominated mode among 24, got none"
        );
        let f_theory = (210.0e9_f64 / 7850.0).sqrt() / (4.0 * 0.2);
        let fe = axial[0];
        assert!(
            (fe - f_theory).abs() / f_theory < 0.10,
            "coarse first axial mode: FE {fe} Hz vs bar theory {f_theory} Hz"
        );
        // The lowest elastic mode shape peaks at the free end x = L.
        let mode1 = &sol.modes[0];
        let (free_max, max_node) = mode1
            .iter()
            .enumerate()
            .map(|(i, u)| ((u[0].powi(2) + u[1].powi(2) + u[2].powi(2)).sqrt(), i))
            .fold(
                (0.0, 0),
                |(m, mi), (v, i)| if v > m { (v, i) } else { (m, mi) },
            );
        assert!(free_max > 0.0);
        assert_relative_eq!(input.mesh.nodes[max_node][0], 0.2, epsilon = 1.0e-12);
    }

    /// Free-free box: the first rigid-body modes sit near 0 Hz and are
    /// flagged `rigid`.
    #[test]
    fn free_free_box_has_rigid_modes() {
        let input = box_input(
            [0.0, 0.0, 0.0],
            [0.2, 0.02, 0.02],
            [4, 1, 1],
            Vec::new(),
            8,
            true,
        );
        let ctx = RunContext::new_silent();
        let sol = solve_modal(&input, &ctx).expect("free-free modal solve");
        // 6 rigid body modes (3 translations + 3 rotations) at ~0 Hz.
        let rigid_count = sol.rigid.iter().filter(|&&r| r).count();
        assert!(
            (6..=8).contains(&rigid_count),
            "expected ~6 rigid modes, flagged {rigid_count}: {:?}",
            sol.frequencies_hz
        );
        assert!(
            sol.frequencies_hz[0] < 0.1,
            "first rigid frequency {}",
            sol.frequencies_hz[0]
        );
        // Some elastic modes are positive and not rigid.
        assert!(sol.frequencies_hz.iter().any(|&f| f > 1.0));
    }

    /// `solve_modal_with_stats` reports real model sizes/timings from the
    /// single model build and emits an `Assemble` stage, an eigen `Solve`
    /// stage and a post-solve participation `Solve` stage.
    #[test]
    fn solve_modal_with_stats_reports_real_stats_and_participation_stage() {
        use std::sync::{Arc, mpsc};

        use fema_core::progress::{ChannelSink, ProgressEvent};

        let input = box_input(
            [0.0, 0.0, 0.0],
            [0.2, 0.01, 0.01],
            [2, 1, 1],
            vec![BcSpec::Fixed {
                group: "fixed".to_owned(),
            }],
            3,
            false,
        );
        let (tx, rx) = mpsc::channel();
        let ctx = RunContext {
            progress: Arc::new(ChannelSink(tx)),
            ..RunContext::new_silent()
        };
        let (sol, stats) = solve_modal_with_stats(&input, &ctx).expect("modal solve with stats");
        assert_eq!(sol.frequencies_hz.len(), 3);
        assert_eq!(stats.n_dofs, 3 * input.mesh.n_nodes());
        assert!(stats.n_eq > 0 && stats.n_eq < stats.n_dofs);
        assert!(stats.nnz > 0);
        // Wall-clock timings over real model build/assembly and Lanczos work
        // are strictly positive (Instant nanosecond resolution); the eigen
        // factorization is folded into solve_s so factor_s stays 0.0.
        assert!(
            stats.assemble_s.is_finite() && stats.assemble_s > 0.0,
            "assemble_s must be measured: {}",
            stats.assemble_s
        );
        assert!(
            stats.solve_s.is_finite() && stats.solve_s > 0.0,
            "solve_s must be measured: {}",
            stats.solve_s
        );
        assert_eq!(stats.factor_s, 0.0);

        let events: Vec<ProgressEvent> = rx.try_iter().collect();
        let assemble_finished = events
            .iter()
            .filter(|event| {
                matches!(
                    event,
                    ProgressEvent::StageFinished {
                        stage: Stage::Assemble,
                        ..
                    }
                )
            })
            .count();
        assert_eq!(
            assemble_finished, 1,
            "one Assemble stage must cover model build + K + M: {events:?}"
        );
        let solve_finished = events
            .iter()
            .filter(|event| {
                matches!(
                    event,
                    ProgressEvent::StageFinished {
                        stage: Stage::Solve,
                        ..
                    }
                )
            })
            .count();
        assert!(
            solve_finished >= 2,
            "expected eigen + participation Solve stages, got {solve_finished}: {events:?}"
        );
        assert!(
            events.iter().any(|event| matches!(
                event,
                ProgressEvent::StageProgress { stage: Stage::Solve, message, .. }
                    if message == "participation"
            )),
            "missing participation progress event: {events:?}"
        );
    }

    /// Missing density → clean error naming the material.
    #[test]
    fn missing_density_names_the_material() {
        let mut input = box_input(
            [0.0, 0.0, 0.0],
            [0.2, 0.01, 0.01],
            [2, 1, 1],
            vec![BcSpec::Fixed {
                group: "fixed".to_owned(),
            }],
            3,
            false,
        );
        let mut materials: Vec<ResolvedMaterial> = input.materials.materials.clone();
        materials[0].material.density = None;
        let stripped = ElementMaterials {
            materials,
            tet_material: input.materials.tet_material.clone(),
        };
        input.materials = &stripped;
        let ctx = RunContext::new_silent();
        let err = solve_modal(&input, &ctx).expect_err("missing density");
        assert!(
            matches!(err, StructuralError::MissingDensity { ref material } if material == "steel"),
            "got {err:?}"
        );
        assert!(err.to_string().contains("steel"));
    }
}
