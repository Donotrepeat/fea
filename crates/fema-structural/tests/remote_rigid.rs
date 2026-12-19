//! Integration tests for rigid (RBE2) remote loads — task M2-09.

use std::collections::BTreeMap;

use approx::assert_relative_eq;
use fema_core::assign::{ElementMaterials, resolve_materials};
use fema_core::case::{BcSpec, Case, Coupling, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroup, ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::math::{add, cross, norm, sub};
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_structural::{StructuralError, build_model, reactions, solve_static};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};

/// Bundles `case` and `mesh` into a resolved [`FemInput`] (inline material
/// definitions, so an empty library suffices). Fixtures live for the whole
/// process in these tests.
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

/// Cantilever box with XMIN fixed and a rigid remote coupling on XMAX.
fn cantilever_input(point: [f64; 3], force: [f64; 3], moment: [f64; 3]) -> (Case, Mesh) {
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
        "rigid_cantilever",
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
        vec![LoadSpec::Remote {
            group: "xmax".to_owned(),
            point,
            force,
            moment,
            coupling: Coupling::Rigid,
        }],
    );
    (case, mesh)
}

/// Rigid coupling on the free-end face of a cantilever under an offset
/// point load and a point moment:
///
/// * the support reactions balance the applied force and the applied moment
///   (`ΣM = 0` about the support centroid within 1e-8 of the applied moment),
/// * every coupled face node moves exactly as `u₀ + θ × (x − c)` with the
///   reference-point displacement/rotation reported by `StaticSolution`,
/// * the reference-point result comes from the six virtual DOFs.
#[test]
fn cantilever_rigid_coupling_reactions_and_kinematics() {
    let point = [0.25, 0.03, 0.04]; // beyond and off the free-end face
    let force = [20.0, -30.0, -100.0];
    let moment = [10.0, -5.0, 20.0];
    let (case, mesh) = cantilever_input(point, force, moment);
    let input = fem_input(&case, &mesh);
    let ctx = RunContext::new_silent();

    let (model, solution) = solve_static(&input, &ctx).expect("rigid cantilever solves");
    // Sparse Cholesky (FactorKind::Spd) succeeded inside solve_static: the
    // master–slave elimination preserved SPD.
    assert_eq!(model.remote.len(), 1);
    let coupling = &model.remote[0];
    assert_eq!(coupling.load_index, 0);
    assert_eq!(coupling.first_virtual_dof, 3 * mesh.n_nodes());
    assert_eq!(model.dofmap.n_total(), 3 * mesh.n_nodes() + 6);

    // Remote point result from the virtual DOFs.
    assert_eq!(solution.remote_points.len(), 1);
    let remote = &solution.remote_points[0];
    assert_eq!(remote.load_index, 0);
    assert_eq!(remote.point, point);
    let base = coupling.first_virtual_dof;
    for c in 0..3 {
        assert_relative_eq!(
            remote.displacement[c],
            solution.u_full[base + c],
            epsilon = 1e-15
        );
        assert_relative_eq!(
            remote.rotation[c],
            solution.u_full[base + 3 + c],
            epsilon = 1e-15
        );
    }
    // The offset load produces a clearly visible rotation.
    assert!(
        norm(remote.rotation) > 1e-5,
        "rotation should be macroscopic, got {:?}",
        remote.rotation
    );

    // Every face node follows the rigid motion u0 + θ × r within 1e-10 m.
    let xmax = input.groups.get("xmax").expect("xmax group");
    for &node in &xmax.nodes {
        let r = sub(mesh.nodes[node as usize], point);
        let predicted = add(remote.displacement, cross(remote.rotation, r));
        let actual = solution.displacement[node as usize];
        for c in 0..3 {
            assert_relative_eq!(actual[c], predicted[c], epsilon = 1e-10);
        }
    }

    // Support reactions: force equilibrium and moment equilibrium about the
    // support group centroid (within 1e-8 of the applied moment scale).
    let rx = reactions(&input, &model, &solution).expect("reactions");
    assert_eq!(rx.len(), 1);
    let fixed = &rx[0];
    assert_eq!(fixed.group, "xmin");

    let force_residual = add(fixed.force, force);
    assert!(
        norm(force_residual) <= 1e-8 * norm(force).max(1.0),
        "reaction force {:?} does not balance applied force {:?} (residual {:?})",
        fixed.force,
        force,
        force_residual
    );

    // Applied moment transferred to the reaction reference point `about`.
    let applied_about = add(moment, cross(sub(point, fixed.about), force));
    let moment_residual = add(fixed.moment, applied_about);
    assert!(
        norm(moment_residual) <= 1e-8 * norm(applied_about).max(1.0),
        "reaction moment {:?} does not balance applied moment {:?} about {:?} \
         (residual {:?})",
        fixed.moment,
        applied_about,
        fixed.about,
        moment_residual
    );
}

/// A face node that is both prescribed by a support and tied by a rigid load
/// fails with `RbeConflict`, naming the load and the node.
#[test]
fn rigid_coupling_on_supported_face_reports_conflict() {
    let (case, mesh) = cantilever_input([0.2, 0.01, 0.01], [0.0, 0.0, -10.0], [0.0; 3]);
    // Replace the XMIN support with a fixed XMAX support so the rigid load
    // conflicts with the support on the same face.
    let mut case = case;
    case.bcs = vec![BcSpec::Fixed {
        group: "xmax".to_owned(),
    }];
    let input = fem_input(&case, &mesh);

    let error = build_model(&input, true).expect_err("fixed face cannot be tied");
    match error {
        StructuralError::RbeConflict { load_index, node } => {
            assert_eq!(load_index, 0);
            let xmax = input.groups.get("xmax").expect("xmax group");
            assert!(
                xmax.nodes.contains(&node),
                "conflict node {node} must belong to the rigid load group"
            );
            let message = StructuralError::RbeConflict { load_index, node }.to_string();
            assert!(
                message.contains("load[0]")
                    && message.contains(&format!("node {node}"))
                    && message.contains("remove the overlapping"),
                "error must name the load, node and remedy: {message}"
            );
        }
        other => panic!("expected RbeConflict, got: {other}"),
    }
}

/// Two rigid remote loads on overlapping face groups conflict at the second
/// load (a slave DOF cannot be tied twice), naming that load and node.
#[test]
fn overlapping_rigid_couplings_report_second_load_conflict() {
    let (case, mesh) = cantilever_input([0.2, 0.01, 0.01], [0.0, 0.0, -10.0], [0.0; 3]);
    let mut case = case;
    case.loads.push(match &case.loads[0] {
        LoadSpec::Remote {
            group,
            point,
            force,
            moment,
            coupling,
        } => LoadSpec::Remote {
            group: group.clone(),
            point: *point,
            force: *force,
            moment: *moment,
            coupling: *coupling,
        },
        _ => unreachable!("fixture load is remote"),
    });
    let input = fem_input(&case, &mesh);

    let error = build_model(&input, true).expect_err("overlapping ties conflict");
    match error {
        StructuralError::RbeConflict { load_index, node } => {
            assert_eq!(load_index, 1);
            let xmax = input.groups.get("xmax").expect("xmax group");
            assert_eq!(node, xmax.nodes[0]);
        }
        other => panic!("expected RbeConflict, got: {other}"),
    }
}
/// W9-7: a rigid load whose group is not defined still names `load[0]` and the
/// group in the error, not just a bare FEM input error.
#[test]
fn rigid_coupling_unknown_group_names_load_and_group() {
    let (mut case, mesh) = cantilever_input([0.2, 0.01, 0.01], [0.0; 3], [0.0; 3]);
    let LoadSpec::Remote { group, .. } = &mut case.loads[0] else {
        unreachable!("fixture load is remote");
    };
    *group = "missing".to_owned();
    let input = fem_input(&case, &mesh);

    let error = build_model(&input, false).expect_err("unknown rigid group");
    assert!(
        matches!(
            error,
            StructuralError::Fem(fema_fem::error::FemError::InvalidInput(_))
        ),
        "expected contextual InvalidInput, got {error:?}"
    );
    let message = error.to_string();
    assert!(
        message.contains("load[0]")
            && message.contains("missing")
            && message.contains("unknown group"),
        "error must name the load and group: {message}"
    );
}

/// W9-7: a group that resolves to no nodes is rejected with load/group
/// context and the non-collinearity requirement (the same check covers
/// degenerate collinear groups).
#[test]
fn rigid_coupling_empty_group_names_load_and_group() {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.01, 0.01],
        divisions: [2, 1, 1],
    });
    let case = structural_case(
        "rigid_empty_group",
        BTreeMap::new(),
        Vec::new(),
        Vec::new(),
        vec![LoadSpec::Remote {
            group: "empty".to_owned(),
            point: [0.2, 0.005, 0.005],
            force: [0.0, 0.0, -10.0],
            moment: [0.0; 3],
            coupling: Coupling::Rigid,
        }],
    );
    let groups = ResolvedGroups {
        groups: BTreeMap::from([("empty".to_owned(), ResolvedGroup::default())]),
    };
    let materials = ElementMaterials::default();
    let input = FemInput::new(&case, &mesh, &groups, &materials);

    let error = build_model(&input, false).expect_err("empty rigid group");
    assert!(
        matches!(
            error,
            StructuralError::Fem(fema_fem::error::FemError::InvalidInput(_))
        ),
        "expected contextual InvalidInput, got {error:?}"
    );
    let message = error.to_string();
    assert!(
        message.contains("load[0]")
            && message.contains("empty")
            && message.contains("non-collinear"),
        "error must name the load, group and requirement: {message}"
    );
}
