//! Orthotropic material orientation plumbing — task M2-07.
//!
//! `ElasticityTable::new` must turn each resolved material into a global-axes
//! `D`: isotropic directly, orthotropic via `orthotropic_d` rotated by the
//! material's `Orientation` (`R` rows = local axes in global coordinates).
//! The static driver indexes `table.d[tet_material[e]]`, so a two-material
//! bar (isotropic + orthotropic) and a rotated orthotropic bar are checked
//! against bar theory.

use std::collections::BTreeMap;

use fema_core::assign::{ElementMaterials, ResolvedMaterial};
use fema_core::case::{BcSpec, Case, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::resolve_groups;
use fema_core::material::{Elastic, Material, MaterialSource, Orientation};
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_structural::constitutive::{ElasticityTable, isotropic_d, orthotropic_d, rotate_d};
use fema_structural::solve_static;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, steel, structural_case};

/// Steel-like constants for the reference material.
const E: f64 = 210.0e9;
const NU: f64 = 0.3;
const RHO: f64 = 7850.0;

fn iso_card(name: &str) -> ResolvedMaterial {
    ResolvedMaterial {
        material: Material {
            name: name.to_owned(),
            description: None,
            density: Some(RHO),
            elastic: Some(Elastic::Isotropic {
                youngs_modulus: E,
                poisson_ratio: NU,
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
    }
}

fn ortho_card(
    name: &str,
    e1: f64,
    e2: f64,
    e3: f64,
    orientation: Option<Orientation>,
) -> ResolvedMaterial {
    let g = e2 / (2.0 * (1.0 + NU));
    ResolvedMaterial {
        material: Material {
            name: name.to_owned(),
            description: None,
            density: Some(RHO),
            elastic: Some(Elastic::Orthotropic {
                e1,
                e2,
                e3,
                g12: g,
                g23: e3 / (2.0 * (1.0 + NU)),
                g13: g,
                nu12: NU,
                nu23: NU,
                nu13: NU,
            }),
            yield_strength: None,
            ultimate_strength: None,
            conductivity: None,
            specific_heat: None,
            emissivity: None,
        },
        orientation,
        source: MaterialSource::Inline,
        assignment_index: 0,
    }
}

/// A box bar with a `fixed` face on the minimum side and a `loaded` face on
/// the maximum side; the load is a total force vector.
fn bar_case(
    bar_min: [f64; 3],
    bar_max: [f64; 3],
    fixed_face: u32,
    loaded_face: u32,
    force: [f64; 3],
) -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[fixed_face])),
        ("tip".to_owned(), face_group(&[loaded_face])),
    ]);
    let _ = (bar_min, bar_max);
    structural_case(
        "orientation_bar",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: force,
        }],
    )
}

fn mean_tip_displacement(
    mesh: &Mesh,
    case: &Case,
    materials: &ElementMaterials,
    axis: usize,
    tip_coord: f64,
) -> f64 {
    let groups = resolve_groups(mesh, &case.groups).expect("groups resolve");
    let input = FemInput::new(case, mesh, &groups, materials);
    let ctx = RunContext::new_silent();
    let (_, sol) = solve_static(&input, &ctx).expect("static solve");
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| (p[axis] - tip_coord).abs() < 1.0e-12)
        .map(|(node, _)| sol.displacement[node][axis])
        .fold((0.0, 0_usize), |(s, c), u| (s + u, c + 1));
    assert!(count > 0, "no tip nodes");
    sum / count as f64
}

/// Acceptance (1): an orthotropic card whose E/G/ν values match an
/// isotropic material reproduces `isotropic_d` exactly (also after any
/// rotation) — the rotation plumbing must leave it invariant.
#[test]
fn matching_orthotropic_values_reproduce_isotropic_d() {
    let ortho = ortho_card(
        "iso-like",
        E,
        E,
        E,
        Some(Orientation {
            axis1: [1.0, 2.0, 3.0],
            axis2: [-2.0, 1.0, 0.5],
        }),
    );
    let table = ElasticityTable::new(&ElementMaterials {
        materials: vec![ortho.clone()],
        tet_material: vec![0],
    })
    .expect("orthotropic table");
    let d_iso = isotropic_d(E, NU);
    for i in 0..6 {
        for j in 0..6 {
            // Absolute floor 1e-12·E covers the compliance-inversion noise on
            // the zero entries; 1e-9 relative covers the nonzero ones.
            let tol = 1.0e-12 * E + 1.0e-9 * d_iso[(i, j)].abs();
            assert!(
                (table.d[0][(i, j)] - d_iso[(i, j)]).abs() <= tol,
                "D[{i},{j}] = {} vs isotropic {}",
                table.d[0][(i, j)],
                d_iso[(i, j)]
            );
        }
    }

    // Rotate an anisotropic orthotropic card by hand: D_global = rotate_d
    // (the table must apply the orientation given by rows = local axes).
    let aniso = ortho_card("aniso", 100.0e9, 210.0e9, 150.0e9, None);
    let Elastic::Orthotropic { .. } = aniso.material.elastic.as_ref().unwrap() else {
        unreachable!();
    };
    let local = orthotropic_d(aniso.material.elastic.as_ref().unwrap()).expect("local D");
    let orientation = Orientation {
        axis1: [0.0, 0.0, 1.0],
        axis2: [1.0, 0.0, 0.0],
    };
    let expected = rotate_d(&local, &orientation.rotation().expect("valid axes"));
    let rotated = ortho_card("aniso", 100.0e9, 210.0e9, 150.0e9, Some(orientation));
    let table = ElasticityTable::new(&ElementMaterials {
        materials: vec![rotated],
        tet_material: vec![0],
    })
    .expect("rotated table");
    for i in 0..6 {
        for j in 0..6 {
            assert!(
                (table.d[0][(i, j)] - expected[(i, j)]).abs() <= 1.0e-9 * 210.0e9,
                "D[{i},{j}] = {} vs rotate_d {}",
                table.d[0][(i, j)],
                expected[(i, j)]
            );
        }
    }
}

/// Acceptance (2): two-material bar (element set 0 isotropic steel, element
/// set 1 orthotropic with E1 ∥ x matching steel) under an axial x load gives
/// the same tip displacement as the all-isotropic equivalent and matches bar
/// theory `F·L/(E·A)` within 2 % on the coarse mesh.
#[test]
fn two_material_bar_matches_isotropic_and_bar_theory() {
    let length = 0.2;
    let area = 0.01 * 0.01;
    let force = 1000.0;
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [length, 0.01, 0.01],
        divisions: [4, 1, 1],
    });
    let case = bar_case(
        [0.0; 3],
        [length, 0.01, 0.01],
        face::XMIN,
        face::XMAX,
        [force, 0.0, 0.0],
    );

    // Element assignment: tet centroid x < L/2 → isotropic, else orthotropic
    // (E1 along x, same E/ν/G as steel so D == isotropic).
    let tet_material: Vec<u16> = mesh
        .tets
        .iter()
        .map(|tet| {
            let cx = tet.iter().map(|&n| mesh.nodes[n as usize][0]).sum::<f64>() / 10.0;
            if cx < length / 2.0 { 0 } else { 1 }
        })
        .collect();
    let materials = ElementMaterials {
        materials: vec![
            iso_card("steel"),
            ortho_card(
                "ortho_x",
                E,
                E,
                E,
                Some(Orientation {
                    axis1: [1.0, 0.0, 0.0],
                    axis2: [0.0, 1.0, 0.0],
                }),
            ),
        ],
        tet_material: tet_material.clone(),
    };
    let u_mixed = mean_tip_displacement(&mesh, &case, &materials, 0, length);

    let iso_only = ElementMaterials {
        materials: vec![iso_card("steel")],
        tet_material: vec![0; mesh.n_tets()],
    };
    let u_iso = mean_tip_displacement(&mesh, &case, &iso_only, 0, length);
    assert!(
        (u_mixed - u_iso).abs() <= 1.0e-9 * u_iso.abs(),
        "mixed material bar {u_mixed} vs all-isotropic {u_iso}"
    );

    // Bar theory: δ = F·L/(E·A).
    let bar = force * length / (E * area);
    assert!(
        (u_mixed - bar).abs() <= 0.02 * bar,
        "FE tip displacement {u_mixed} vs bar theory {bar} ({:.2} % error)",
        100.0 * (u_mixed - bar).abs() / bar
    );
}

/// Acceptance (3): an orthotropic bar stretched along z with E1 ∥ z has its
/// axial stiffness governed by E1; rotating the material to E1 ∥ x makes
/// the same bar much stiffer (E3 = 210 GPa vs E1 = 100 GPa).
#[test]
fn rotated_orientation_along_z_uses_e1_for_a_z_bar() {
    let length = 0.2;
    let area = 0.01 * 0.01;
    let force = 1000.0;
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.01, 0.01, length],
        divisions: [1, 1, 8],
    });
    let case = bar_case(
        [0.0; 3],
        [0.01, 0.01, length],
        face::ZMIN,
        face::ZMAX,
        [0.0, 0.0, force],
    );

    // E1 = 100 GPa along z (local axis 1 = global z), E2 = E3 = 210 GPa.
    let rotated = ortho_card(
        "ortho_z",
        100.0e9,
        210.0e9,
        210.0e9,
        Some(Orientation {
            axis1: [0.0, 0.0, 1.0],
            axis2: [1.0, 0.0, 0.0],
        }),
    );
    let materials = ElementMaterials {
        materials: vec![rotated],
        tet_material: vec![0; mesh.n_tets()],
    };
    let u_rotated = mean_tip_displacement(&mesh, &case, &materials, 2, length);

    // Bar theory with E1: δ = F·L/(E1·A) = 2e-5 m.
    let bar = force * length / (100.0e9 * area);
    assert!(
        (u_rotated - bar).abs() <= 0.02 * bar,
        "rotated bar tip displacement {u_rotated} vs E1 bar theory {bar}"
    );

    // The same material without an orientation (E1 along global x) is much
    // stiffer in z (E3 = 210 GPa): displacement ≈ F·L/(E3·A) ≈ 9.52e-6 m.
    let unrotated = ortho_card("ortho_x", 100.0e9, 210.0e9, 210.0e9, None);
    let materials = ElementMaterials {
        materials: vec![unrotated],
        tet_material: vec![0; mesh.n_tets()],
    };
    let u_unrotated = mean_tip_displacement(&mesh, &case, &materials, 2, length);
    assert!(
        u_rotated > 1.8 * u_unrotated,
        "rotated (E1 ∥ z) displacement {u_rotated} must exceed unrotated {u_unrotated}"
    );
}

/// An invalid orientation (parallel axes) is reported cleanly, not panicked.
#[test]
fn degenerate_orientation_is_an_error() {
    let bad = ortho_card(
        "bad_axes",
        100.0e9,
        210.0e9,
        210.0e9,
        Some(Orientation {
            axis1: [1.0, 0.0, 0.0],
            axis2: [2.0, 0.0, 0.0],
        }),
    );
    let err = ElasticityTable::new(&ElementMaterials {
        materials: vec![bad],
        tet_material: vec![0],
    })
    .expect_err("parallel orientation axes must fail");
    let msg = err.to_string();
    assert!(msg.contains("bad_axes"), "names the material: {msg}");
    assert!(
        msg.contains("axis2") || msg.contains("orientation"),
        "explains the bad axes: {msg}"
    );
}
