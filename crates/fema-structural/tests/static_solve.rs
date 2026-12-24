//! Integration tests for the linear static solve driver — task M1-15.
//!
//! * **Uniaxial patch test** (exact for Tet10): a slender box in uniaxial
//!   tension; the Tet10 elements represent the exact linear solution field,
//!   so the discrete solution must match the analytic one to solver
//!   precision.
//! * An unconstrained model reports `StructuralError::Unconstrained`.
//! * A cancelled token reports `StructuralError::Cancelled`.

use std::collections::BTreeMap;

use approx::assert_relative_eq;
use fema_core::assign::resolve_materials;
use fema_core::case::{BcSpec, Case, Dof, LoadSpec, SolverMethod};
use fema_core::fem_input::FemInput;
use fema_core::groups::resolve_groups;
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_structural::{StructuralError, solve_static};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};

/// Bundles `case` and `mesh` into a resolved [`FemInput`] (inline material
/// definitions, so an empty library suffices). The resolved groups and
/// materials are leaked: test fixtures live for the whole process.
fn fem_input(case: &Case, mesh: &Mesh) -> FemInput<'static> {
    let groups = resolve_groups(mesh, &case.groups).expect("box mesh resolves all group tags");
    let library = MaterialLibrary::empty();
    let materials =
        resolve_materials(case, mesh, &groups, &library).expect("testkit case materials resolve");
    FemInput::new(
        Box::leak(Box::new(case.clone())),
        Box::leak(Box::new(mesh.clone())),
        Box::leak(Box::new(groups)),
        Box::leak(Box::new(materials)),
    )
}

/// The uniaxial patch-test setup: box [0,1]×[0,0.1]×[0,0.1] with 4 cells
/// along x, E = 200 GPa, ν = 0.3; x pinned on XMIN, y pinned on YMIN, z
/// pinned on ZMIN (rollers), and a total force of (1000, 0, 0) N on XMAX.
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

/// Uniaxial patch test (exact for Tet10).
///
/// σ = F/A = 1000 N / (0.1·0.1 m²) = 1e5 Pa, so u_x(x) = σ·x/E and
/// u_x at x = 1 is exactly 5e-7 m. Lateral contraction u_y = −ν·σ·y/E.
/// Tolerances: 1e-9 relative for u_x (direct solve of a small
/// well-conditioned system; error is O(κ·ε) ≈ 1e-13), and 1e-9 absolute
/// for u_y (magnitudes up to 1.5e-8).
#[test]
fn uniaxial_patch_test_is_exact() {
    let (case, mesh) = uniaxial_input();
    let input = fem_input(&case, &mesh);
    let ctx = RunContext::new_silent();

    let (model, solution) = solve_static(&input, &ctx).expect("patch test solves");
    let area = 0.1_f64 * 0.1;
    let sigma = 1000.0 / area; // [Pa]
    let e_modulus = 200.0e9;
    let nu = 0.3;

    // u_x at x = 1 on every XMAX node.
    for (node, u) in solution.displacement.iter().enumerate() {
        if (mesh.nodes[node][0] - 1.0).abs() < 1e-12 {
            assert_relative_eq!(u[0], sigma / e_modulus, max_relative = 1e-9);
        }
    }
    // u_y = −ν·σ·y / E at every node.
    for (node, u) in solution.displacement.iter().enumerate() {
        let expected = -nu * sigma * mesh.nodes[node][1] / e_modulus;
        assert_relative_eq!(u[1], expected, epsilon = 1e-9);
    }

    // Sanity: the stats reflect the mesh and the supports.
    assert_eq!(solution.displacement.len(), mesh.n_nodes());
    assert_eq!(solution.stats.n_dofs, 3 * mesh.n_nodes());
    assert_eq!(
        solution.stats.n_eq,
        3 * mesh.n_nodes() - model.dofmap.prescribed_dofs().count()
    );
    assert!(solution.stats.assemble_s >= 0.0);
    assert!(solution.stats.factor_s >= 0.0);
    assert!(solution.stats.solve_s >= 0.0);
}

/// A model without any supports can move as a rigid body: Cholesky fails
/// and the driver reports `Unconstrained` with the rigid-body hint.
#[test]
fn unconstrained_model_is_reported() {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 0.1, 0.1],
        divisions: [4, 1, 1],
    });
    let groups: BTreeMap<String, fema_core::groups::GroupDef> =
        [("xmax", face_group(&[face::XMAX]))]
            .into_iter()
            .map(|(name, def)| (name.to_owned(), def))
            .collect();
    let case = structural_case(
        "unconstrained",
        groups,
        vec![isotropic_material(
            "steel",
            Vec::new(),
            200.0e9,
            0.3,
            7850.0,
        )],
        vec![],
        vec![LoadSpec::Force {
            group: "xmax".to_owned(),
            vector: [1000.0, 0.0, 0.0],
        }],
    );
    let input = fem_input(&case, &mesh);
    let ctx = RunContext::new_silent();

    let error = solve_static(&input, &ctx).expect_err("no supports: rigid-body motion");
    match error {
        StructuralError::Unconstrained(message) => {
            assert!(
                message.contains("rigid body"),
                "hint must mention rigid-body motion: {message}"
            );
        }
        other => panic!("expected Unconstrained, got: {other}"),
    }
}

/// A cancelled token aborts the solve with `StructuralError::Cancelled`.
#[test]
fn cancelled_token_aborts_the_solve() {
    let (case, mesh) = uniaxial_input();
    let input = fem_input(&case, &mesh);
    let ctx = RunContext::new_silent();
    ctx.cancel();

    let error = solve_static(&input, &ctx).expect_err("cancelled before the solve");
    assert!(
        matches!(error, StructuralError::Cancelled(_)),
        "expected Cancelled, got: {error}"
    );
}

/// PCG produces the same patch-test displacement field as direct Cholesky.
#[test]
fn pcg_solver_matches_direct_patch_test() {
    let (mut case, mesh) = uniaxial_input();
    let direct_case = case.clone();
    let direct_input = fem_input(&direct_case, &mesh);
    let ctx = RunContext::new_silent();
    let (_, direct) = solve_static(&direct_input, &ctx).expect("direct solves");

    case.solver.method = Some(SolverMethod::Pcg);
    case.solver.pcg_tolerance = Some(1.0e-12);
    case.solver.pcg_max_iterations = Some(5000);
    let input = fem_input(&case, &mesh);
    let (_, pcg) = solve_static(&input, &ctx).expect("PCG solves");
    assert_eq!(pcg.stats.n_eq, direct.stats.n_eq);
    assert_eq!(pcg.stats.factor_s, 0.0, "PCG has no factorization time");
    for (a, b) in pcg.displacement.iter().zip(&direct.displacement) {
        for axis in 0..3 {
            assert_relative_eq!(a[axis], b[axis], epsilon = 1.0e-11, max_relative = 1.0e-6);
        }
    }
}

/// `auto` picks PCG when the explicit memory budget is smaller than the
/// direct-factor estimate, and still matches the direct solution.
#[test]
fn auto_falls_back_to_pcg_when_budget_is_small() {
    let (mut case, mesh) = uniaxial_input();
    let direct_case = case.clone();
    let direct_input = fem_input(&direct_case, &mesh);
    let ctx = RunContext::new_silent();
    let (_, direct) = solve_static(&direct_input, &ctx).expect("direct solves");

    case.solver.method = None; // auto
    case.solver.max_memory_mb = Some(1);
    case.solver.pcg_tolerance = Some(1.0e-12);
    case.solver.pcg_max_iterations = Some(5000);
    let input = fem_input(&case, &mesh);
    let (_, auto) = solve_static(&input, &ctx).expect("auto falls back to PCG");
    assert_eq!(auto.stats.factor_s, 0.0, "auto selected PCG");
    assert!(auto.stats.solve_s > 0.0);
    for (a, b) in auto.displacement.iter().zip(&direct.displacement) {
        for axis in 0..3 {
            assert_relative_eq!(a[axis], b[axis], epsilon = 1.0e-11, max_relative = 1.0e-6);
        }
    }
}

/// Explicit `direct` refuses a solve whose factor estimate exceeds the
/// budget with a clear memory-budget error.
#[test]
fn direct_with_small_budget_is_refused() {
    let (mut case, mesh) = uniaxial_input();
    case.solver.method = Some(SolverMethod::Direct);
    case.solver.max_memory_mb = Some(1);
    let input = fem_input(&case, &mesh);
    let ctx = RunContext::new_silent();
    let err = solve_static(&input, &ctx).expect_err("budget too small for direct");
    match err {
        StructuralError::Solver(fema_fem::SolverError::MemoryBudget { .. }) => {}
        other => panic!("expected MemoryBudget, got {other:?}"),
    }
}
