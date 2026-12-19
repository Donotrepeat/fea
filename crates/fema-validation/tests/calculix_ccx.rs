//! CalculiX cross-check runs for the `.inp` exporter and `.dat` runner
//! (tasks M2-19 / M2-20).
//!
//! These tests need the `ccx` binary; they are gated behind the
//! `test-calculix` cargo feature and abort with a readable message when the
//! tool is missing (see `docs/README.md`, "Conventions" → "External
//! binaries"). Without the feature they compile and are ignored.
//!
//! The single-tet model is a **single C3D10 tetrahedron** with the four
//! corner nodes clamped and a uniform pressure on one face. It validates the
//! two mapping decisions of the exporter empirically:
//!
//! 1. `single_tet_pressure_reaction_matches_p_times_area` — the summed
//!    reaction force on the clamped corners equals `−p·A·n̂` (magnitude
//!    `p·A = 0.5·p` here): this pins down the `P<local_face + 1>` = ccx `S<i>`
//!    face mapping *and* the pressure sign (+p, see the `calculix` module
//!    docs — a wrong S# or a wrongly negated value would flip or move the
//!    resultant).
//! 2. `single_tet_displacements_match_our_solver` — the ccx displacement
//!    field (parsed through [`fema_validation::run_calculix`]) equals
//!    `fema_structural::solve_static` node-by-node: this validates the C3D10
//!    mid-side node ordering (our §2.1 order, written unpermuted; a permuted
//!    mid-node role would change the element stiffness and disagree visibly).
//!    Both solvers use the 4-point (tet4) stiffness quadrature ccx documents
//!    for C3D10, so the discrete systems are identical and the comparison is
//!    tight.
//!
//! `cantilever_deck_runs_and_parses` (M2-20) checks the full runner/parser
//! path on a cantilever box: ccx runs the deck written by `write_inp`, and
//! `run_calculix` returns finite displacements and 4 integration-point
//! stresses per element. The 2 % solver comparison is task M2-21's
//! cross-check, not repeated here.

mod common;

use std::collections::BTreeMap;
use std::path::Path;

use common::{Fixture, parse_force_block};
use fema_core::case::{BcSpec, Case, LoadSpec};
use fema_core::groups::GroupDef;
use fema_core::ids::Vec3;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_core::tools::Tool;
use fema_core::topology::TET10_EDGES;
use fema_testkit::cases::{face_group, steel, structural_case};
use fema_validation::{CalculixResult, run_calculix, write_inp};

/// ccx is unit-free; the deck uses SI values directly.
const PRESSURE: f64 = 100_000.0;
/// The loaded face (corners 0,1,2 of the reference tet) has area 0.5 m².
const FACE_AREA: f64 = 0.5;

/// A single positively oriented reference tet: corners (0,0,0), (1,0,0),
/// (0,1,0), (0,0,1), mid-side nodes at the exact edge midpoints, the loaded
/// face (corners 0,1,2 = the z = 0 plane, ccx S1) as CAD face tag 2, the four
/// corners as vertex tag 1 (the clamp group).
fn single_tet_mesh() -> Mesh {
    let corners: [Vec3; 4] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let mut nodes: Vec<Vec3> = corners.to_vec();
    for &[a, b, _mid] in TET10_EDGES.iter() {
        nodes.push([
            (nodes[a][0] + nodes[b][0]) / 2.0,
            (nodes[a][1] + nodes[b][1]) / 2.0,
            (nodes[a][2] + nodes[b][2]) / 2.0,
        ]);
    }
    let mut mesh = Mesh {
        nodes,
        tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
        tet_volume: vec![1],
        points: vec![0, 1, 2, 3],
        point_vertex: vec![1, 1, 1, 1],
        ..Mesh::default()
    };
    mesh.tris.push([0, 2, 1, 6, 5, 4]); // face 0 (corners 0,1,2) = ccx S1
    mesh.tri_face.push(2);
    mesh.link_boundary()
        .expect("the tri matches tetrahedron face 0");
    mesh
}

fn single_tet_case() -> Case {
    structural_case(
        "ccx_single_tet",
        BTreeMap::from([
            (
                "fixed".to_owned(),
                GroupDef {
                    faces: Vec::new(),
                    volumes: Vec::new(),
                    edges: Vec::new(),
                    vertices: vec![1],
                },
            ),
            ("loaded".to_owned(), face_group(&[2])),
        ]),
        vec![steel(vec![])],
        vec![BcSpec::Fixed {
            group: "fixed".to_owned(),
        }],
        vec![LoadSpec::Pressure {
            group: "loaded".to_owned(),
            value: PRESSURE,
        }],
    )
}

/// The cantilever box `[0, 0.2] × [0, 0.02] × [0, 0.02]` clamped on XMIN,
/// with a downward tip force on XMAX (the M1-32 cantilever geometry).
fn cantilever_case() -> Case {
    use fema_testkit::box_mesh::face;
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    structural_case(
        "ccx_cantilever",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -1000.0],
        }],
    )
}

fn cantilever_mesh() -> Mesh {
    fema_testkit::box_mesh::box_mesh(&fema_testkit::box_mesh::BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.02, 0.02],
        divisions: [2, 1, 1],
    })
}

/// Writes the deck into `dir` as `job.inp`, runs ccx through
/// [`fema_validation::run_calculix`], and returns the parsed result plus the
/// raw `.dat` text (for reaction-force assertions).
fn run_ccx(fixture: &Fixture, dir: &Path) -> (CalculixResult, String) {
    // Abort with the readable "CalculiX not found ..." message when the tool
    // is missing (the feature alone is not enough).
    let _ccx = fema_testkit::require_tool(Tool::CalculiX);
    let deck_path = dir.join("job.inp");
    write_inp(&fixture.input(), &deck_path).expect("deck export");

    let ctx = RunContext::new_silent();
    let result = run_calculix(&deck_path, &ctx).expect("ccx must run and its .dat must parse");

    let dat_path = dir.join("job.dat");
    let dat = std::fs::read_to_string(&dat_path)
        .unwrap_or_else(|e| panic!("ccx wrote no job.dat next to {}: {e}", dat_path.display()));
    tracing::info!(
        "ccx cross-check run: record the tested ccx version in the calculix module docs"
    );
    (result, dat)
}

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn single_tet_pressure_reaction_matches_p_times_area() {
    let fixture = Fixture::new(single_tet_case(), single_tet_mesh());
    let dir = fema_testkit::temp_dir();
    let (_result, dat) = run_ccx(&fixture, dir.path());

    let reactions = parse_force_block(&dat);
    assert!(!reactions.is_empty(), "no reaction block in:\n{dat}");

    // Positive pressure pushes INTO the body (+z here): the reaction on the
    // clamped corners is −p·A·ẑ. The componentwise check also verifies the
    // pressure acts normal to the face (no x/y resultant).
    let (mut rx, mut ry, mut rz) = (0.0, 0.0, 0.0);
    for values in reactions.values() {
        // ccx prints RF as fx, fy, fz.
        rx += values.first().copied().unwrap_or(0.0);
        ry += values.get(1).copied().unwrap_or(0.0);
        rz += values.get(2).copied().unwrap_or(0.0);
    }
    let expected = -PRESSURE * FACE_AREA;
    // Tolerance: the reactions come out of a well-conditioned single-element
    // solve; 1e-6 relative of p·A is far above double-precision rounding.
    approx::assert_relative_eq!(rz, expected, max_relative = 1e-6);
    approx::assert_relative_eq!(rx, 0.0, epsilon = 1e-6 * PRESSURE * FACE_AREA);
    approx::assert_relative_eq!(ry, 0.0, epsilon = 1e-6 * PRESSURE * FACE_AREA);
}

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn single_tet_displacements_match_our_solver() {
    let fixture = Fixture::new(single_tet_case(), single_tet_mesh());
    let dir = fema_testkit::temp_dir();
    let (result, _dat) = run_ccx(&fixture, dir.path());

    assert!(
        !result.displacement.is_empty(),
        "no displacement block in the .dat file"
    );

    let ctx = RunContext::new_silent();
    let (_model, solution) =
        fema_structural::solve_static(&fixture.input(), &ctx).expect("our solver must solve");
    let ours = &solution.displacement;

    assert_eq!(
        result.displacement.len(),
        ours.len(),
        "one displacement row per node"
    );
    let u_max = ours
        .iter()
        .map(|u| fema_core::math::norm(*u))
        .fold(0.0_f64, f64::max);
    // Both solvers use the same discrete system (4-point C3D10 quadrature,
    // identical loads and supports), so the solutions agree to solver
    // precision; 1e-6 relative plus a 1e-9·u_max absolute floor covers the
    // direct vs. iterative solve differences.
    for (node, expected) in ours.iter().enumerate() {
        let actual = result.displacement[node];
        for (axis, &value) in actual.iter().enumerate() {
            approx::assert_relative_eq!(
                value,
                expected[axis],
                epsilon = 1e-9 * u_max,
                max_relative = 1e-6
            );
        }
    }
}

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn cantilever_deck_runs_and_parses() {
    let _ccx = fema_testkit::require_tool(Tool::CalculiX);
    let fixture = Fixture::new(cantilever_case(), cantilever_mesh());
    let dir = fema_testkit::temp_dir();
    let deck_path = dir.path().join("cantilever.inp");
    write_inp(&fixture.input(), &deck_path).expect("cantilever deck export");

    let ctx = RunContext::new_silent();
    let result = run_calculix(&deck_path, &ctx).expect("cantilever ccx run must succeed");

    // Parsed result shape and finiteness (the 2 % solver cross-check is M2-21).
    assert_eq!(
        result.displacement.len(),
        fixture.mesh.nodes.len(),
        "one displacement vector per node"
    );
    assert!(
        result
            .displacement
            .iter()
            .flatten()
            .all(|value| value.is_finite()),
        "all displacements are finite"
    );
    let max_tip = fixture
        .mesh
        .nodes
        .iter()
        .zip(&result.displacement)
        .filter(|(p, _)| (p[0] - 0.2).abs() < 1e-12)
        .map(|(_, u)| fema_core::math::norm(*u))
        .fold(0.0_f64, f64::max);
    assert!(
        max_tip.is_finite() && max_tip > 0.0,
        "loaded tip must displace finitely: {max_tip}"
    );

    assert_eq!(
        result.stress_gp.len(),
        fixture.mesh.tets.len() * 4,
        "C3D10 has 4 integration points per element"
    );
    assert_eq!(result.gp_elems.len(), result.stress_gp.len());
    assert!(
        result
            .stress_gp
            .iter()
            .flatten()
            .all(|value| value.is_finite()),
        "all integration-point stresses are finite"
    );
    assert!(
        result
            .gp_elems
            .iter()
            .all(|&elem| (1..=fixture.mesh.tets.len() as u32).contains(&elem)),
        "gp_elems are 1-based element ids of the mesh"
    );
}
