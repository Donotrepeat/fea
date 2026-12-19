//! Remote-moment cantilever benchmark — task M2-23.
//!
//! A steel cantilever box `L = 0.2` m, `b = h = 0.02` m (testkit scale,
//! `L/b = 10`; fixed on XMIN, `E = 210` GPa, `ν = 0.3`) carries a pure
//! bending moment `M = (0, +10, 0)` N·m about the y axis at its free end
//! (XMAX), applied through:
//!
//! 1. a **distributing** (RBE3-style) remote load (M2-08), and
//! 2. a **rigid** (RBE2-style) remote coupling (M2-09).
//!
//! Bending is in the x–z plane, so `I = b·h³/12`, `c = h/2`. Euler–Bernoulli
//! beam theory for a cantilever under a pure end moment gives the centroid
//! tip deflection magnitude `w = M·L²/(2·E·I)` and root bending stress
//! magnitude `σ = M·c/I`.
//!
//! Acceptance:
//!
//! * both couplings agree with beam theory within 3 % on tip deflection and
//!   root bending stress (four layers through the thickness at minimum; the
//!   normal 0.02 m-scale end face is accepted by the dimensionless RBE3
//!   inertia-tensor degeneracy check — wave-10 review W10-2 fixed the old
//!   dimensionally-wrong threshold that had forced an enlarged 0.05 m face),
//! * the two couplings agree with each other within 2 %,
//! * a remote force at an offset point `c = (L+d, b/2, h/2)` (equivalent to
//!   the face-centroid force plus moment `M_y = F_z·d`) matches the
//!   superposition of the pure force and pure moment solutions within 3 %,
//! * fixed-end reactions balance the applied force and moment within 1e-6
//!   relative (a load-vector check independent of discretization),
//! * a three-refinement series for the distributing coupling shows the
//!   deflection error against beam theory decreasing with refinement.
//!
//! Sign convention: the distributed traction for `M_y > 0` is
//! `σ_xx = M_y·z'/I` on the x = L face (tension at z > h/2), which bends the
//! cantilever toward −z; the reported deflection magnitude is positive.

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case, Coupling, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::ids::Vec3;
use fema_core::material::MaterialLibrary;
use fema_core::math::{cross, norm, sub};
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_structural::{
    GroupReaction, NodalStressStrain, StaticSolution, StructuralModel, reactions,
    recover_stress_strain, solve_static,
};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, steel, structural_case};
use fema_testkit::convergence::assert_convergence;

/// Beam length [m] (testkit-scale cantilever, L/b = 10).
const L: f64 = 0.2;
/// Cross-section width along y [m].
const B: f64 = 0.02;
/// Cross-section height along z [m] (bending direction).
const H: f64 = 0.02;
/// Applied pure moment magnitude about y [N·m].
const M: f64 = 10.0;
/// Applied force magnitude for the superposition check [N].
const P: f64 = 1000.0;
/// Offset of the remote point beyond the free-end face [m].
const OFFSET: f64 = 0.01;
/// Young's modulus [Pa].
const E: f64 = 210.0e9;
/// Second moment of area about y `I = b·h³/12` [m⁴].
const I: f64 = B * H * H * H / 12.0;
/// Outer-fibre distance `c = h/2` [m].
const C: f64 = H / 2.0;
/// Relative tolerance against beam theory.
const THEORY_TOL: f64 = 0.03;
/// Relative tolerance between the two couplings.
const COUPLING_TOL: f64 = 0.02;
/// Relative tolerance for the exact load/reaction balance.
const BALANCE_TOL: f64 = 1.0e-6;

/// Beam-theory tip deflection under pure end moment [m].
fn tip_theory() -> f64 {
    M * L * L / (2.0 * E * I)
}

/// Beam-theory root bending stress magnitude [Pa].
fn stress_theory() -> f64 {
    M * C / I
}

/// Case + mesh + resolved groups/materials kept alive together for [`FemInput`].
struct Fixture {
    case: Case,
    mesh: Mesh,
    groups: ResolvedGroups,
    materials: ElementMaterials,
}

impl Fixture {
    fn new(case: Case, mesh: Mesh) -> Self {
        let groups = resolve_groups(&mesh, &case.groups).expect("box groups must resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline steel must resolve");
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }

    fn input(&self) -> FemInput<'_> {
        FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
    }

    fn solve(
        &self,
    ) -> (
        StructuralModel,
        StaticSolution,
        NodalStressStrain,
        Vec<GroupReaction>,
    ) {
        let input = self.input();
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_static(&input, &ctx).expect("cantilever static solve");
        let stress = recover_stress_strain(&input, &model.elasticity, &solution.displacement)
            .expect("stress recovery");
        let reactions = reactions(&input, &model, &solution).expect("support reactions");
        (model, solution, stress, reactions)
    }
}

/// Surface node coordinates of the free-end face centroid [m].
fn tip_center() -> Vec3 {
    [L, B / 2.0, H / 2.0]
}

/// Builds the cantilever mesh `[0, L] × [0, B] × [0, H]` with `divisions`.
fn cantilever_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, B, H],
        divisions,
    })
}

/// Cantilever case with one remote load on the XMAX face.
fn remote_case(coupling: Coupling, point: Vec3, force: Vec3, moment: Vec3) -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    structural_case(
        "remote_moment_cantilever",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Remote {
            group: "tip".to_owned(),
            point,
            force,
            moment,
            coupling,
        }],
    )
}

/// Mean z displacement over the nodes of the free-end face XMAX [m].
fn tip_deflection(solution: &StaticSolution, mesh: &Mesh) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| (p[0] - L).abs() < 1.0e-12)
        .map(|(node, _)| solution.displacement[node][2])
        .fold((0.0, 0_usize), |(s, c), uz| (s + uz, c + 1));
    assert!(count > 0, "no XMAX face nodes found");
    sum / count as f64
}

/// Mean nodal `σxx` at a station `x` on the top (`z = H`) and bottom
/// (`z = 0`) fibres [Pa], returned as `0.5 * (top − bottom)` so a uniform
/// axial offset cancels.
fn bending_stress_at(stress: &NodalStressStrain, mesh: &Mesh, x: f64) -> f64 {
    let mean_at = |z: f64| {
        let (sum, count) = mesh
            .nodes
            .iter()
            .enumerate()
            .filter(|&(_, &p)| (p[0] - x).abs() < 1.0e-12 && (p[2] - z).abs() < 1.0e-12)
            .map(|(node, _)| stress.stress[node][0])
            .fold((0.0, 0_usize), |(s, c), sx| (s + sx, c + 1));
        assert!(count > 0, "no nodes at x = {x}, z = {z}");
        sum / count as f64
    };
    0.5 * (mean_at(H) - mean_at(0.0))
}

/// Root-region bending stress: evaluated at `x = L/4` (a quarter-span
/// interior cross-section) where the 3D clamped-face boundary layer has
/// decayed. A pure end moment gives a constant internal bending moment along
/// the beam, so this equals the beam-theory root stress `M·c/I`.
fn root_bending_stress(stress: &NodalStressStrain, mesh: &Mesh) -> f64 {
    bending_stress_at(stress, mesh, L / 4.0)
}

/// Asserts reaction force and moment about the clamp centroid balance the
/// applied remote force/moment at `point` within [`BALANCE_TOL`] relative.
fn assert_reaction_balance(
    rx: &[GroupReaction],
    point: Vec3,
    force: Vec3,
    moment: Vec3,
    what: &str,
) {
    assert_eq!(rx.len(), 1, "{what}: exactly one fixed support");
    let reaction = &rx[0];
    let applied_moment = fema_core::math::add(moment, cross(sub(point, reaction.about), force));
    let expected_force = force.map(|v| -v);
    let expected_moment = applied_moment.map(|v| -v);

    let force_scale = norm(force).max(norm(moment) / L).max(1.0);
    let force_err = norm(sub(reaction.force, expected_force));
    assert!(
        force_err <= BALANCE_TOL * force_scale,
        "{what}: reaction force {:?} does not balance applied force {:?} \
         (error {force_err:.3e} > {BALANCE_TOL:.0e} × {force_scale:.3e})",
        reaction.force,
        expected_force
    );

    let moment_scale = norm(applied_moment).max(norm(force) * L).max(1.0);
    let moment_err = norm(sub(reaction.moment, expected_moment));
    assert!(
        moment_err <= BALANCE_TOL * moment_scale,
        "{what}: reaction moment {:?} does not balance applied moment {:?} \
         about the clamp centroid (error {moment_err:.3e} > {BALANCE_TOL:.0e} \
         × {moment_scale:.3e})",
        reaction.moment,
        expected_moment
    );
}

/// Relative difference of two scalars against the larger magnitude.
fn rel_diff(a: f64, b: f64) -> f64 {
    (a - b).abs() / a.abs().max(b.abs()).max(f64::MIN_POSITIVE)
}

/// **Remote moment on a cantilever** (acceptance criterion M2-23).
///
/// Runs the distributing and rigid couplings on the same 4-layer-through-
/// thickness testkit-scale box mesh (`0.2 × 0.02 × 0.02` m, `L/b = 10`),
/// compares both with Euler–Bernoulli beam theory and with each other,
/// checks force+moment superposition (an offset point load) for both
/// couplings, checks exact reaction balance, and runs a three-refinement
/// convergence study for the distributing case.
#[test]
fn remote_moment_cantilever_matches_beam_theory() {
    // Four cells through the thickness (z), enough for bending.
    let main_divisions = [8, 2, 4];
    let main_mesh = cantilever_mesh(main_divisions);
    let reference_w = tip_theory();
    let reference_sigma = stress_theory();
    println!(
        "beam theory: w = M L²/(2 E I) = {reference_w:.6e} m, \
         σ = M c/I = {reference_sigma:.6e} Pa"
    );

    let mut main_results: Vec<(&str, f64, f64)> = Vec::new();
    for (name, coupling) in [
        ("distributing", Coupling::Distributing),
        ("rigid", Coupling::Rigid),
    ] {
        let fixture = Fixture::new(
            remote_case(coupling, tip_center(), [0.0; 3], [0.0, M, 0.0]),
            main_mesh.clone(),
        );
        let (_model, solution, stress, rx) = fixture.solve();
        let signed_w = tip_deflection(&solution, &fixture.mesh);
        let w = signed_w.abs();
        let sigma = root_bending_stress(&stress, &fixture.mesh).abs();
        println!(
            "{name:>12}: signed tip = {signed_w:+.6e} m, |w| = {w:.6e} m \
             ({:+.2} %), root |σxx| = {sigma:.6e} Pa ({:+.2} %), \
             reaction moment = {:?}",
            100.0 * (w - reference_w) / reference_w,
            100.0 * (sigma - reference_sigma) / reference_sigma,
            rx[0].moment,
        );

        assert_reaction_balance(
            &rx,
            tip_center(),
            [0.0; 3],
            [0.0, M, 0.0],
            &format!("{name} pure moment"),
        );
        assert!(
            rel_diff(w, reference_w) <= THEORY_TOL,
            "{name}: tip deflection {w:.6e} off beam theory {reference_w:.6e} \
             by {:.2} % (> 3 %)",
            100.0 * rel_diff(w, reference_w)
        );
        assert!(
            rel_diff(sigma, reference_sigma) <= THEORY_TOL,
            "{name}: root bending stress {sigma:.6e} off beam theory \
             {reference_sigma:.6e} by {:.2} % (> 3 %)",
            100.0 * rel_diff(sigma, reference_sigma)
        );
        main_results.push((name, signed_w, sigma));
    }

    // The two couplings agree with each other within 2 %.
    let w_dist = main_results[0].1.abs();
    let sigma_dist = main_results[0].2;
    let w_rigid = main_results[1].1.abs();
    let sigma_rigid = main_results[1].2;
    assert!(
        rel_diff(w_dist, w_rigid) <= COUPLING_TOL,
        "distributing and rigid tip deflections differ by {:.2} % (> 2 %): \
         {w_dist:.6e} vs {w_rigid:.6e}",
        100.0 * rel_diff(w_dist, w_rigid)
    );
    assert!(
        rel_diff(sigma_dist, sigma_rigid) <= COUPLING_TOL,
        "distributing and rigid root stresses differ by {:.2} % (> 2 %): \
         {sigma_dist:.6e} vs {sigma_rigid:.6e}",
        100.0 * rel_diff(sigma_dist, sigma_rigid)
    );

    // Force + moment superposition via an offset point load: a force
    // F = (0,0,-P) at (L+d, b/2, h/2) is equivalent to F at the face centroid
    // plus a moment M_y = d·P (same value M when d = OFFSET). Both couplings
    // must reproduce the sum of the separate pure-force and pure-moment tips.
    let moment_equiv = [0.0, OFFSET * P, 0.0];
    assert!(
        rel_diff(moment_equiv[1], M) < 1.0e-12,
        "test setup: offset moment must equal M"
    );
    let mut offset_point = tip_center();
    offset_point[0] += OFFSET;
    for (index, (name, coupling)) in [
        ("distributing", Coupling::Distributing),
        ("rigid", Coupling::Rigid),
    ]
    .into_iter()
    .enumerate()
    {
        let force_fixture = Fixture::new(
            remote_case(coupling, tip_center(), [0.0, 0.0, -P], [0.0; 3]),
            main_mesh.clone(),
        );
        let (_, force_solution, _, _) = force_fixture.solve();
        let force_sol = tip_deflection(&force_solution, &force_fixture.mesh);
        // The main pure-moment run used M = d·P at the face centroid: reuse
        // its signed tip deflection as the moment part of the superposition.
        let moment_sol = main_results[index].1;
        let combined_fixture = Fixture::new(
            remote_case(coupling, offset_point, [0.0, 0.0, -P], [0.0; 3]),
            main_mesh.clone(),
        );
        let (_model, combined_solution, _stress, rx) = combined_fixture.solve();
        let combined = tip_deflection(&combined_solution, &combined_fixture.mesh);
        let superposed = force_sol + moment_sol;
        println!(
            "{name:>12}: offset-point tip = {combined:.6e} m, \
             pure-F+pure-M superposition = {superposed:.6e} m, \
             difference = {:.2} %",
            100.0 * rel_diff(combined, superposed)
        );
        assert!(
            rel_diff(combined, superposed) <= THEORY_TOL,
            "{name}: force+moment superposition mismatch {:.2} % (> 3 %): \
             {combined:.6e} vs {superposed:.6e}",
            100.0 * rel_diff(combined, superposed)
        );
        assert_reaction_balance(
            &rx,
            offset_point,
            [0.0, 0.0, -P],
            [0.0; 3],
            &format!("{name} offset point load"),
        );
    }

    // Three-refinement convergence series for the distributing coupling. The
    // error is the relative tip-deflection error against beam theory; every
    // mesh keeps at least four cells through the thickness.
    let series = [[4, 2, 4], [8, 2, 4], [12, 3, 6]];
    let mut hs = Vec::with_capacity(series.len());
    let mut errors = Vec::with_capacity(series.len());
    for divisions in series {
        let w = if divisions == main_divisions {
            w_dist
        } else {
            let mesh = cantilever_mesh(divisions);
            let fixture = Fixture::new(
                remote_case(
                    Coupling::Distributing,
                    tip_center(),
                    [0.0; 3],
                    [0.0, M, 0.0],
                ),
                mesh,
            );
            let (_, solution, _, _) = fixture.solve();
            tip_deflection(&solution, &fixture.mesh).abs()
        };
        let error = rel_diff(w, reference_w);
        println!(
            "convergence {:>2}x{:x}x{:x}: h = {:.5} m, w = {w:.6e} m, \
             error = {:.3} %",
            divisions[0],
            divisions[1],
            divisions[2],
            L / divisions[0] as f64,
            100.0 * error,
        );
        hs.push(L / divisions[0] as f64);
        errors.push(error);
    }
    assert!(
        errors.last().is_some_and(|&e| e <= THEORY_TOL),
        "finest distributing-mesh tip error {:.2} % exceeds 3 %",
        100.0 * errors.last().copied().unwrap_or(f64::NAN)
    );
    assert_convergence(
        &hs,
        &errors,
        0.5,
        "distributing remote-moment tip-deflection error",
    );
}
