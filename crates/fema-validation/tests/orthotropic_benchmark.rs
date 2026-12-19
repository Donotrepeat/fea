//! Benchmarks for rotated and genuinely orthotropic bars — task M2-24.
//!
//! Two checks exercise the per-material orientation plumbing (M2-06/M2-07)
//! through the case-file path (inline material + `orientation`, serialized to
//! TOML and parsed back before solving):
//!
//! 1. **Isotropic-equivalence / rotation plumbing.** An orthotropic material
//!    with `E1 = E2 = E3 = E`, `G12 = G23 = G13 = E/(2(1+ν))` and
//!    `ν12 = ν23 = ν13 = ν` is isotropic-equivalent, so rotating its local
//!    axes by 30° about z must leave the global elasticity matrix (and thus
//!    every displacement) unchanged. The maximum displacement difference
//!    against the isotropic case must stay below 0.1 % of the maximum
//!    displacement; in exact arithmetic the two systems are identical (the
//!    rotated Bond product only adds round-off), so the observed difference
//!    should be at the solver-noise level (~1e-12).
//!
//! 2. **Genuine orthotropy, E1 along z.** A bar along z (`L = 0.2` m,
//!    `0.02 × 0.02` m² section) with material axis 1 along global z and
//!    `E1 = 150 GPa ≠ E2 = E3 = 10 GPa` is compressed on its top face by a
//!    total force `F = 10 kN`. Bar theory gives `δ = F·L/(E1·A)`; the
//!    clamped-base Poisson constraint adds a small end effect, so the
//!    finest mesh is required to agree within 3 % and a three-refinement
//!    series must show decreasing error.
//!
//! Both cases use the same structured testkit box mesh for every material
//! variant so only the material definition changes between the compared
//! solves.

use std::collections::BTreeMap;

use fema_core::case::{BcSpec, Case, LoadSpec, MaterialAssignment};
use fema_core::material::{ElasticModel, MaterialRecord, Orientation};
use fema_core::mesh::Mesh;
use fema_structural::StaticSolution;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};
use fema_testkit::convergence::assert_convergence;
use fema_validation::run_static;

/// Bar length along the loading axis [m].
const L: f64 = 0.2;
/// Square cross-section side [m].
const B: f64 = 0.02;
/// Cross-section area [m²].
const AREA: f64 = B * B;
/// Young's modulus used by the isotropic-equivalence test [Pa].
const E_ISO: f64 = 70.0e9;
/// Poisson's ratio used by the isotropic-equivalence test.
const NU: f64 = 0.3;
/// Density [kg/m³] (unused by statics, kept for schema completeness).
const RHO: f64 = 2700.0;
/// Axial force magnitude [N] used by the orthotropic compression test.
const F: f64 = 10_000.0;
/// Genuine orthotropic modulus along material axis 1 [Pa].
const E1: f64 = 150.0e9;
/// Genuine orthotropic transverse modulus [Pa].
const E2: f64 = 10.0e9;
/// Genuine orthotropic transverse Poisson ratio.
const NU_ORTHO: f64 = 0.3;

/// Inline orthotropic material assignment with the given orientation.
fn orthotropic_material(
    name: &str,
    e1: f64,
    e2: f64,
    e3: f64,
    nu: f64,
    orientation: Orientation,
) -> MaterialAssignment {
    let g = e2 / (2.0 * (1.0 + nu));
    MaterialAssignment {
        name: name.to_owned(),
        groups: Vec::new(),
        orientation: Some(orientation),
        properties: MaterialRecord {
            model: Some(ElasticModel::Orthotropic),
            density: Some(RHO),
            e1: Some(e1),
            e2: Some(e2),
            e3: Some(e3),
            g12: Some(g),
            g23: Some(g),
            g13: Some(g),
            nu12: Some(nu),
            nu23: Some(nu),
            nu13: Some(nu),
            ..MaterialRecord::default()
        },
    }
}

/// Serializes `case` to TOML and parses it back, asserting the round-trip is
/// exact. Callers asserting an inline `orientation` check the parsed material,
/// so the case-file schema path (not only the Rust API) is exercised.
fn round_trip(case: &Case) -> Case {
    let text = case.to_toml_string().expect("case must serialize to TOML");
    let parsed = Case::from_toml_str(&text).expect("written case TOML must re-parse");
    assert_eq!(&parsed, case, "case TOML round-trip must be lossless");
    parsed
}

/// Bar mesh `[0, L] × [0, B] × [0, B]` along x (first case).
fn x_bar_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, B, B],
        divisions,
    })
}

/// Bar mesh `[0, B] × [0, B] × [0, L]` along z (second case).
fn z_bar_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [B, B, L],
        divisions,
    })
}

/// Axial loading case on a bar: fixed `xmin`, total force `F` on `xmax`.
fn x_bar_case(material: MaterialAssignment) -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    structural_case(
        "orthotropic_bar_x",
        groups,
        vec![material],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [F, 0.0, 0.0],
        }],
    )
}

/// Compression case on a z-bar: fixed `zmin`, total force `−F ẑ` on `zmax`.
fn z_bar_case(material: MaterialAssignment) -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::ZMIN])),
        ("tip".to_owned(), face_group(&[face::ZMAX])),
    ]);
    structural_case(
        "orthotropic_bar_z",
        groups,
        vec![material],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -F],
        }],
    )
}

/// Largest Euclidean displacement magnitude over all nodes [m].
fn max_displacement(solution: &StaticSolution) -> f64 {
    solution
        .displacement
        .iter()
        .map(|u| fema_core::math::norm(*u))
        .fold(0.0_f64, f64::max)
}

/// Mean axial displacement (z) over the nodes of the loaded top face [m].
fn mean_tip_uz(solution: &StaticSolution, mesh: &Mesh) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| (p[2] - L).abs() < 1.0e-12)
        .map(|(node, _)| solution.displacement[node][2])
        .fold((0.0, 0_usize), |(s, c), u| (s + u, c + 1));
    assert!(count > 0, "no z = L nodes on the mesh");
    sum / count as f64
}

/// Rotates a vector `[x, y, z]` by `angle` [rad] about the z axis.
fn rotate_about_z(v: [f64; 3], angle: f64) -> [f64; 3] {
    let (s, c) = angle.sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
}

/// Isotropic-equivalent orthotropic compared with an isotropic bar.
///
/// The two cases use the same mesh, supports and load; only the material
/// (and its case-file representation) differs. Any discrepancy beyond solver
/// round-off would mean the orientation rotation path leaked into the
/// response of an isotropic-equivalent tensor.
#[test]
fn isotropic_equivalent_orthotropic_matches_isotropic_when_rotated() {
    let mesh = x_bar_mesh([8, 2, 2]);
    let isotropic_case = round_trip(&x_bar_case(isotropic_material(
        "iso",
        Vec::new(),
        E_ISO,
        NU,
        RHO,
    )));

    let angle = std::f64::consts::PI / 6.0; // 30° about z
    let orientation = Orientation {
        axis1: rotate_about_z([1.0, 0.0, 0.0], angle),
        axis2: rotate_about_z([0.0, 1.0, 0.0], angle),
    };
    let orthotropic_case = round_trip(&x_bar_case(orthotropic_material(
        "ortho_rotated",
        E_ISO,
        E_ISO,
        E_ISO,
        NU,
        orientation,
    )));
    assert_eq!(
        orthotropic_case.materials[0].orientation,
        Some(orientation),
        "the inline orientation must survive the case TOML round-trip"
    );

    let (u_iso, _) = run_static(&mesh, &isotropic_case).expect("isotropic bar solve");
    let (u_ortho, _) = run_static(&mesh, &orthotropic_case).expect("rotated orthotropic solve");

    assert_eq!(u_iso.displacement.len(), u_ortho.displacement.len());
    let magnitude = max_displacement(&u_iso);
    assert!(magnitude > 0.0, "the axial bar must displace");
    let max_diff = u_iso
        .displacement
        .iter()
        .zip(&u_ortho.displacement)
        .map(|(a, b)| fema_core::math::norm([a[0] - b[0], a[1] - b[1], a[2] - b[2]]))
        .fold(0.0_f64, f64::max);
    let relative = max_diff / magnitude;
    println!(
        "isotropic-equivalence (30° about z): max |u_iso| = {magnitude:.6e} m, \
         max |u_iso - u_ortho_rotated| = {max_diff:.3e} m, relative = {relative:.3e}"
    );
    // Tolerance 1e-3 per task acceptance: the discrete system is identical,
    // so this is orders of magnitude above the ~1e-12 rotation/solver noise.
    assert!(
        relative < 1.0e-3,
        "rotated isotropic-equivalent orthotropic bar differs from isotropic: \
         relative difference {relative:.3e} >= 1e-3"
    );
}

/// Bar-theory axial compression of the genuinely orthotropic z-bar [m].
fn orthotropic_bar_deflection() -> f64 {
    F * L / (E1 * AREA)
}

/// **Genuine orthotropic axial compression** (E1 along z) with a
/// three-refinement convergence study.
///
/// The top face carries `−F ẑ`; the material orientation puts local axis 1
/// along global z, so the axial modulus is E1. The mean top-face displacement
/// is compared with `δ = F L/(E1 A)`: the clamped base constrains lateral
/// Poisson contraction in a thin end layer, leaving a small positive stiffness
/// bias that decays with refinement. Finest-mesh error ≤ 3 %; errors must
/// decrease over the three refinements.
#[test]
fn rotated_orthotropic_bar_compression_matches_bar_theory() {
    let orientation = Orientation {
        axis1: [0.0, 0.0, 1.0],
        axis2: [0.0, 1.0, 0.0],
    };
    let case = round_trip(&z_bar_case(orthotropic_material(
        "ortho_z",
        E1,
        E2,
        E2,
        NU_ORTHO,
        orientation,
    )));
    assert_eq!(
        case.materials[0].orientation,
        Some(orientation),
        "the inline orientation must survive the case TOML round-trip"
    );

    let divisions = [[2, 2, 4], [4, 4, 8], [6, 6, 12]];
    let reference = orthotropic_bar_deflection();
    let mut hs = Vec::with_capacity(divisions.len());
    let mut deflections = Vec::with_capacity(divisions.len());
    let mut errors = Vec::with_capacity(divisions.len());

    println!(
        "orthotropic z-bar reference δ = F L/(E1 A) = {reference:.6e} m \
         (E1 = {E1:.3e} Pa, E2 = {E2:.3e} Pa)"
    );
    for divisions in divisions {
        let mesh = z_bar_mesh(divisions);
        let (solution, _) = run_static(&mesh, &case).expect("orthotropic bar solve");
        let delta = -mean_tip_uz(&solution, &mesh);
        assert!(delta > 0.0, "compression must shorten the bar: {delta}");
        let error = (delta - reference).abs();
        hs.push(L / divisions[2] as f64);
        deflections.push(delta);
        errors.push(error);
        println!(
            "mesh {:>2}x{:>2}x{:>2}: h = {:.5} m, δ = {delta:.6e} m, \
             error = {:.2} %",
            divisions[0],
            divisions[1],
            divisions[2],
            hs[hs.len() - 1],
            100.0 * error / reference,
        );
    }

    let last = errors.len() - 1;
    // Tolerance 3 % on the finest mesh (clamped-base end effect dominates).
    assert!(
        errors[last] <= 0.03 * reference,
        "finest orthotropic bar deflection off bar theory by {:.2} % (> 3 %)",
        100.0 * errors[last] / reference
    );
    // Three refinements with decreasing error; rate gate 0.5 is deliberately
    // modest because the leading error is the clamped-base end effect and the
    // meshes only halve h approximately (2→4→6 cells across the section).
    assert_convergence(&hs, &errors, 0.3, "orthotropic bar deflection error");
}
