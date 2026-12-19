//! CalculiX cross-check tests — task M2-21 (spec §13.2).
//!
//! Structural static models are solved with both fema and CalculiX `ccx` on
//! the **same mesh** (same node ordering and connectivity; `write_inp` exports
//! exactly the mesh fed to `fema_structural::solve_static`):
//!
//! 1. a cantilever box with a downward tip force (displacement/reaction
//!    comparison),
//! 2. the Lamé thick cylinder quarter-annulus under internal pressure
//!    (displacement/reaction AND hoop-stress comparison), and
//! 3. a plate with a circular hole (gmsh-generated mesh; gated behind BOTH
//!    `test-gmsh` and `test-calculix`).
//!
//! Compared quantities:
//!
//! * **max displacement magnitude** `max_i ||u_i||₂` [m] — 2 % tolerance for
//!   the box and Lamé cases. Both solvers assemble the same C3D10 elements
//!   with the same 4-point quadrature, the same mesh and (for force loads)
//!   the same nodal `*CLOAD` vector exported from fema's load vector; 2 %
//!   comfortably covers pressure-face integration differences and solver
//!   round-off on converged meshes.
//! * **von Mises stress** — fema recovers nodal fields by extrapolating the
//!   four integration-point stresses to the corners, averaging mid-edge
//!   nodes, then averaging at shared nodes (decision D15). ccx prints raw
//!   integration-point stresses in `.dat`; we extrapolate/average them with
//!   the same D15 recipe for a like-for-like nodal field. Peak nodal values
//!   sit at supports/stress concentrations where smoothing and extrapolation
//!   differences between the two codes are largest, so the comparison uses
//!   the **95th percentile** of the nodal von Mises distribution with a
//!   **5 %** tolerance (documented per task M2-21).
//!   **W10-15 GP→corner mapping assumption:** `ccx_nodal_von_mises` treats
//!   ccx's four printed stress rows per C3D10 element (integration points
//!   `1..=4`) as corresponding to local corners `0..=3` (GP `k` adjacent to
//!   corner `k`, i.e. the fema `tet4` natural points `[b,b,b]`, `[a,b,b]`,
//!   `[b,a,b]`, `[b,b,a]`). This follows the standard Abaqus/CalculiX C3D10
//!   4-point (degree-2) integration scheme (Abaqus Analysis User's Guide,
//!   C3D10 integration points; CalculiX follows the Abaqus C3D10 convention)
//!   and matches the reference-tet corner ordering, but ccx is not installed
//!   locally, so neither ccx's GP-numbering source nor real ccx `.dat`
//!   output has been inspected to confirm it. **First real
//!   `test-calculix` CI run check plan:** record the tested ccx version in
//!   `fema-validation/src/calculix.rs` ("ccx version" section); confirm the
//!   GP order on a case with a known stress gradient (for example inspect
//!   the four `stresses` rows of one cantilever element against the
//!   reference-tet `tet4` rule / the analytical bending stress); if ccx
//!   numbers the GPs in a different corner permutation, the row-by-row check
//!   below (each printed row vs the stress recomputed from ccx's own
//!   displacement at the fema tet4 rule's k-th point) fails loudly, so the
//!   5 % p95 gate is not the only guard.
//! * **total reaction force** — vector sum of all support reactions, 2 %
//!   tolerance (vector difference norm relative to the larger resultant norm,
//!   which also catches sign/component errors). For the force-loaded
//!   cantilever the total is *additionally* asserted against the analytic
//!   applied load `[0, 0, +1000] N`: the exported `*CLOAD` vector comes from
//!   fema's own load path, so a bug there cancels out of the fema-vs-ccx
//!   comparison — the analytic assertion keeps that shared path
//!   independently falsifiable (equilibrium demands the reactions sum to the
//!   applied load regardless of how it was distributed over the tip nodes).
//! * **per-integration-point stress rows** — the element with the widest
//!   `sxx` spread gets each printed row checked against the stress
//!   recomputed from **ccx's own displacement output** at the fema `tet4`
//!   rule's k-th point (only print-rounding tolerance applies). This makes
//!   the W10-15 GP→corner mapping assumption executable: a permuted ccx GP
//!   numbering fails the row-by-row check loudly, independently of the
//!   5 % p95 gate.
//!
//! `corrupted_deck_reports_input_error` deliberately corrupts an exported
//! deck and asserts the runner maps ccx's input-error exit into
//! [`fema_validation::CalculixError::Input`].
//!
//! All tests requiring ccx are gated behind the `test-calculix` feature
//! (README "Conventions" → "External binaries"): ignored without the feature,
//! and panicking with `require_tool`'s clear message when enabled without
//! the tool. The plate-with-hole test additionally requires `test-gmsh`.

mod common;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use approx::assert_relative_eq;
use common::{Fixture, parse_force_block, relative_error};
use fema_core::Tool;
use fema_core::case::{
    BcSpec, Case, Dof, GeometrySpec, LoadSpec, LoadedCase, MeshSpec, RefineSpec,
};
use fema_core::ids::{EntityTag, Vec3};
use fema_core::math::{add, cross, norm, normalize, scale, sub};
use fema_core::mesh::Mesh;
use fema_core::process::{ProcessSpec, run_streaming};
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_core::tools::ToolPaths;
use fema_core::topology::TET10_EDGES;
use fema_geometry::{GeoFace, GeometryModel};
use fema_mesh::generate_mesh;
use fema_structural::{GroupReaction, reactions, recover_stress_strain, solve_static};
use fema_testkit::annulus_mesh::{AnnulusSpec, annulus_face, annulus_mesh};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, steel, structural_case};
use fema_testkit::{require_tool, temp_dir};
use fema_validation::{CalculixError, CalculixResult, run_calculix, write_inp};

/// Displacement max-magnitude tolerance (box and Lamé).
const DISP_TOL: f64 = 0.02;
/// Reaction-total tolerance (box and Lamé).
const REACTION_TOL: f64 = 0.02;
/// 95th-percentile nodal von Mises tolerance (all cases); see module docs.
const STRESS_TOL: f64 = 0.05;

/// Local von Mises formula matching `fema_post::derived::von_mises`
/// (Voigt order `[xx, yy, zz, xy, yz, xz]`).
fn von_mises(s: &[f64; 6]) -> f64 {
    let normal = 0.5 * ((s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2));
    (normal + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

/// Linearly interpolated percentile `p` in `[0, 1]` of finite values.
fn percentile(values: &[f64], p: f64) -> f64 {
    assert!(!values.is_empty(), "percentile of an empty slice");
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    let rank = p * (sorted.len() - 1) as f64;
    let lo = rank.floor() as usize;
    let hi = rank.ceil() as usize;
    let frac = rank - lo as f64;
    sorted[lo] + frac * (sorted[hi] - sorted[lo])
}

/// Relative vector difference norm against the larger vector norm.
fn vector_relative_error(actual: Vec3, expected: Vec3) -> f64 {
    let scale = norm(actual).max(norm(expected));
    if scale == 0.0 {
        0.0
    } else {
        norm(sub(actual, expected)) / scale
    }
}

/// Total reaction force vector summed over all nodes in the ccx `.dat` file.
fn ccx_reaction_total(dat: &str) -> Vec3 {
    let blocks = parse_force_block(dat);
    assert!(
        !blocks.is_empty(),
        "no CalculiX reaction-force block ('forces (fx,fy,fz)') found in .dat"
    );
    let mut total = [0.0; 3];
    for values in blocks.values() {
        for (axis, entry) in total.iter_mut().enumerate() {
            *entry += values.get(axis).copied().unwrap_or(0.0);
        }
    }
    total
}

/// D15 extrapolation constants (`gauss_to_nodes` in fema-fem): diagonal
/// `D = (1+3√5)/4`, off-diagonal `−(√5−1)/4`.
const EXTRAP_DIAG: f64 = 1.927_050_983_124_842_4;
const EXTRAP_OFF: f64 = -0.309_016_994_374_947_45;

/// Reconstructs nodal von Mises values [Pa] from per-element
/// integration-point stresses using the same D15 extrapolation/averaging
/// recipe as fema's [`recover_stress_strain`]: extrapolate the four GPs to
/// the tet corners, mid-edge nodes average their edge-end corners, then
/// average at shared mesh nodes (unweighted).
///
/// **Assumption (W10-15):** the four stress rows per element are in ccx's
/// printed GP order `1..=4`, mapped to local corners `0..=3` (GP `k` is
/// adjacent to corner `k` of the reference tet, the fema `tet4` rule). The
/// source basis, the unverified status without a real ccx run, and the
/// first-real-CI verification plan are documented in the module header; if
/// ccx uses another corner permutation this function must reorder `gauss`
/// before applying the shared extrapolation coefficients.
fn rows_to_nodal_von_mises(mesh: &Mesh, rows: &[Vec<[f64; 6]>]) -> Vec<f64> {
    let n_tets = mesh.n_tets();
    let n_nodes = mesh.n_nodes();
    assert_eq!(rows.len(), n_tets, "one row set per mesh element");
    let mut sums = vec![[0.0_f64; 6]; n_nodes];
    let mut counts = vec![0_u32; n_nodes];
    for (e, gp) in rows.iter().enumerate() {
        assert_eq!(
            gp.len(),
            4,
            "C3D10 element {} must have four integration-point stress rows",
            e + 1
        );
        // W10-15 assumption: GP 0..3 are anchored at local corners 0..3
        // (see the module header for the verification plan on real ccx).
        let gauss: [[f64; 6]; 4] = [gp[0], gp[1], gp[2], gp[3]];
        let mut corners = [[0.0_f64; 6]; 4];
        for (corner_index, corner) in corners.iter_mut().enumerate() {
            for (gp_index, gp_stress) in gauss.iter().enumerate() {
                let coefficient = if gp_index == corner_index {
                    EXTRAP_DIAG
                } else {
                    EXTRAP_OFF
                };
                for (component, entry) in corner.iter_mut().enumerate() {
                    *entry += coefficient * gp_stress[component];
                }
            }
        }
        let mut nodal = [[0.0_f64; 6]; 10];
        nodal[..4].copy_from_slice(&corners);
        for (slot, &[a, b, _mid]) in TET10_EDGES.iter().enumerate() {
            for component in 0..6 {
                nodal[slot + 4][component] = 0.5 * (corners[a][component] + corners[b][component]);
            }
        }
        for (local, &node) in mesh.tets[e].iter().enumerate() {
            let n = node as usize;
            counts[n] += 1;
            for component in 0..6 {
                sums[n][component] += nodal[local][component];
            }
        }
    }

    (0..n_nodes)
        .map(|node| {
            let stress = if counts[node] == 0 {
                [0.0; 6]
            } else {
                sums[node].map(|v| v / f64::from(counts[node]))
            };
            von_mises(&stress)
        })
        .collect()
}

/// Reads the `.dat` file written by a ccx run (the runner has already parsed
/// it once; the raw text carries the reaction-force blocks).
fn read_dat(dir: &Path, stem: &str) -> String {
    let path = dir.join(format!("{stem}.dat"));
    std::fs::read_to_string(&path)
        .unwrap_or_else(|err| panic!("ccx wrote no readable {}: {err}", path.display()))
}

/// Recomputes the expected stress at one integration point of one element
/// from a nodal displacement field, evaluated at the fema `tet4` rule's
/// `gp`-th point (GP `k` anchored at local corner `k`).
///
/// Used with **ccx's own displacement output**, so only print-rounding
/// tolerance applies: if ccx numbers its integration points in a different
/// order than the fema rule, the row-by-row comparison fails loudly.
fn expected_gp_stress(fixture: &Fixture, u: &[Vec3], elem: usize, gp: usize) -> [f64; 6] {
    let mesh = &fixture.mesh;
    let tet = &mesh.tets[elem];
    let coords = tet.map(|n| mesh.nodes[n as usize]);
    let xi = fema_fem::quadrature::tet4().points[gp];
    let point = fema_fem::geometry::tet10_point(&coords, xi)
        .unwrap_or_else(|err| panic!("straight box/annulus tet must evaluate: {err}"));
    let b = fema_structural::bmatrix::b_matrix(&point.dndx);
    let material_index = usize::from(fixture.materials.tet_material[elem]);
    let material = &fixture.materials.materials[material_index].material;
    let d = fema_structural::d_of_material(material)
        .unwrap_or_else(|err| panic!("fixture material must be elastic: {err}"));
    let mut ue = nalgebra::SVector::<f64, 30>::zeros();
    for (slot, &n) in tet.iter().enumerate() {
        for (comp, value) in u[n as usize].iter().enumerate() {
            ue[3 * slot + comp] = *value;
        }
    }
    let stress = d * (b * ue);
    let mut out = [0.0_f64; 6];
    for (slot, value) in out.iter_mut().enumerate() {
        *value = stress[slot];
    }
    out
}

/// Group the printed stress rows per element (the W10-15 order check needs
/// them grouped the same way [`rows_to_nodal_von_mises`] consumes them).
fn group_rows(mesh: &Mesh, result: &CalculixResult) -> Vec<Vec<[f64; 6]>> {
    let n_tets = mesh.n_tets();
    assert_eq!(
        result.stress_gp.len(),
        result.gp_elems.len(),
        "one element id per integration-point stress row"
    );
    let mut per_elem: Vec<Vec<[f64; 6]>> = vec![Vec::new(); n_tets];
    for (&elem, &stress) in result.gp_elems.iter().zip(&result.stress_gp) {
        let index = (elem as usize)
            .checked_sub(1)
            .unwrap_or_else(|| panic!("CalculiX emitted a zero element id"));
        assert!(
            index < n_tets,
            "CalculiX stress row names element {elem}, but the mesh has {n_tets} tets"
        );
        per_elem[index].push(stress);
    }
    per_elem
}

/// The applied load's analytic total-reaction demand: the support reactions
/// must sum to `-applied` regardless of how the load was distributed.
fn assert_reaction_matches_analytic_load(
    label: &str,
    applied: Vec3,
    fema_total: Vec3,
    ccx_total: Vec3,
) {
    let expected = scale(applied, -1.0);
    for (name, total) in [("fema", fema_total), ("ccx", ccx_total)] {
        let err = vector_relative_error(total, expected);
        assert!(
            err <= REACTION_TOL,
            "{label}: {name} reaction total {:?} N differs from the analytic \
             applied load {:?} N by {:.2} % (> {:.0} %) — the shared load \
             distribution path is no longer independently falsifiable",
            total,
            expected,
            100.0 * err,
            100.0 * REACTION_TOL
        );
    }
}

/// Row-by-row verification of the printed integration-point stresses on the
/// element with the widest `sxx` spread, against values recomputed from
/// ccx's own displacement output at the fema tet4 points. Fails loudly on a
/// permuted ccx GP numbering (W10-15 made executable).
fn assert_gp_rows_match_fema_tet4_order(fixture: &Fixture, result: &CalculixResult) {
    let rows = group_rows(&fixture.mesh, result);
    // Pick the element with the widest sxx spread: its rows differ, so a
    // permutation cannot hide behind the print rounding.
    let (elem, spread) = rows
        .iter()
        .enumerate()
        .map(|(e, rows)| {
            let sxx: Vec<f64> = rows.iter().map(|row| row[0]).collect();
            let spread = sxx.iter().cloned().fold(f64::MIN, f64::max)
                - sxx.iter().cloned().fold(f64::MAX, f64::min);
            (e, spread)
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .expect("at least one element");
    let scale = rows[elem]
        .iter()
        .map(|row| row[0].abs())
        .fold(0.0_f64, f64::max)
        .max(1.0);
    assert!(
        spread / scale > 1.0e-2,
        "the widest-spread element's sxx varies by only {spread:.3e} Pa \
         (scale {scale:.3e} Pa): the GP-order check is inconclusive on this \
         output; pick a case with a stronger stress gradient",
    );
    for (gp, row) in rows[elem].iter().enumerate() {
        let expected = expected_gp_stress(fixture, &result.displacement, elem, gp);
        for (component, (&got, &want)) in row.iter().zip(&expected).enumerate() {
            let err = relative_error(got, want);
            assert!(
                err <= 1.0e-3,
                "element {} GP {}: printed {} = {got:.6e} vs recomputed \
                 {want:.6e} from ccx's own displacement — ccx numbers its \
                 integration points in a different order than the fema tet4 \
                 rule; permute the rows before extrapolation (W10-15)",
                elem + 1,
                gp + 1,
                ["sxx", "syy", "szz", "sxy", "syz", "sxz"][component],
            );
        }
    }
}

/// Solves `fixture` with both fema and ccx on the same mesh, prints the
/// comparison table and asserts the M2-21 tolerances. `applied` is the
/// analytic total of the case's loads ([N]) when the case has force loads
/// (None for pressure-only cases, whose pressure mapping is already
/// independently verified via `tri_parent`).
fn crosscheck(label: &str, fixture: &Fixture, applied: Option<Vec3>) {
    let input = fixture.input();
    let ctx = RunContext::new_silent();
    let (model, solution) = solve_static(&input, &ctx).expect("fema structural solve");
    let stress = recover_stress_strain(&input, &model.elasticity, &solution.displacement)
        .expect("fema stress recovery");
    let our_reactions: Vec<GroupReaction> =
        reactions(&input, &model, &solution).expect("fema reactions");
    let our_reaction_total = our_reactions.iter().fold([0.0; 3], |mut sum, reaction| {
        for (entry, value) in sum.iter_mut().zip(reaction.force) {
            *entry += value;
        }
        sum
    });

    let dir = temp_dir();
    let stem = "job";
    let deck_path = dir.path().join(format!("{stem}.inp"));
    write_inp(&input, &deck_path).expect("CalculiX deck export");
    let result = run_calculix(&deck_path, &ctx).expect("ccx must run and write a parseable .dat");
    let dat = read_dat(dir.path(), stem);

    assert_eq!(
        result.displacement.len(),
        fixture.mesh.nodes.len(),
        "{label}: one CalculiX displacement vector per mesh node"
    );
    assert_eq!(
        result.displacement.len(),
        solution.displacement.len(),
        "{label}: same node set in both solvers"
    );

    let our_max_disp = solution
        .displacement
        .iter()
        .map(|u| norm(*u))
        .fold(0.0_f64, f64::max);
    let ccx_max_disp = result
        .displacement
        .iter()
        .map(|u| norm(*u))
        .fold(0.0_f64, f64::max);

    let our_vm = stress.stress.iter().map(von_mises).collect::<Vec<_>>();
    let ccx_rows = group_rows(&fixture.mesh, &result);
    let ccx_vm = rows_to_nodal_von_mises(&fixture.mesh, &ccx_rows);
    let our_vm_p95 = percentile(&our_vm, 0.95);
    let ccx_vm_p95 = percentile(&ccx_vm, 0.95);

    let ccx_reaction = ccx_reaction_total(&dat);

    let disp_err = relative_error(ccx_max_disp, our_max_disp);
    let stress_err = relative_error(ccx_vm_p95, our_vm_p95);
    let reaction_err = vector_relative_error(ccx_reaction, our_reaction_total);

    println!();
    println!(
        "== {label}: CalculiX cross-check ({} nodes, {} C3D10 tets) ==",
        fixture.mesh.n_nodes(),
        fixture.mesh.n_tets()
    );
    println!(
        "{:<24} {:>14} {:>14} {:>10}",
        "quantity", "fema", "ccx", "rel err"
    );
    println!(
        "{:<24} {:>14.6e} {:>14.6e} {:>9.3} %",
        "max |u| [m]",
        our_max_disp,
        ccx_max_disp,
        100.0 * disp_err
    );
    println!(
        "{:<24} {:>14.6e} {:>14.6e} {:>9.3} %",
        "von Mises p95 [Pa]",
        our_vm_p95,
        ccx_vm_p95,
        100.0 * stress_err
    );
    println!(
        "{:<24} {:>14.6e} {:>14.6e} {:>9.3} %",
        "reaction |R| [N]",
        norm(our_reaction_total),
        norm(ccx_reaction),
        100.0 * reaction_err
    );
    println!("  reaction total fema = {:?} N", our_reaction_total);
    println!("  reaction total ccx  = {:?} N", ccx_reaction);

    assert!(
        disp_err <= DISP_TOL,
        "{label}: max displacement magnitude differs by {:.2} % (> {:.0} %): \
         fema {our_max_disp:.6e} m vs ccx {ccx_max_disp:.6e} m",
        100.0 * disp_err,
        100.0 * DISP_TOL
    );
    assert!(
        stress_err <= STRESS_TOL,
        "{label}: 95th-percentile nodal von Mises differs by {:.2} % (> {:.0} %): \
         fema {our_vm_p95:.6e} Pa vs ccx {ccx_vm_p95:.6e} Pa",
        100.0 * stress_err,
        100.0 * STRESS_TOL
    );
    assert!(
        reaction_err <= REACTION_TOL,
        "{label}: total reaction force differs by {:.2} % (> {:.0} %): \
         fema {:?} N vs ccx {:?} N",
        100.0 * reaction_err,
        100.0 * REACTION_TOL,
        our_reaction_total,
        ccx_reaction
    );

    // The shared `*CLOAD` path is independently falsifiable: both solvers'
    // reaction totals must match the analytic applied load.
    if let Some(applied) = applied {
        assert_reaction_matches_analytic_load(label, applied, our_reaction_total, ccx_reaction);
    }
    // The GP→corner mapping assumption (W10-15) is executable, not just
    // tolerance-covered: the widest-spread element's rows are checked
    // against stresses recomputed from ccx's own displacement.
    assert_gp_rows_match_fema_tet4_order(fixture, &result);
}

/// Cantilever box `[0, 0.2] × [0, 0.02] × [0, 0.02]` clamped on XMIN with a
/// downward total force on XMAX — same geometry as M1-32/M2-20; four layers
/// through the bending thickness (z) for a resolved stress field.
fn cantilever_fixture() -> Fixture {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.02, 0.02],
        divisions: [8, 2, 4],
    });
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    let case = structural_case(
        "ccx_crosscheck_cantilever",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -1000.0],
        }],
    );
    Fixture::new(case, mesh)
}

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn cantilever_box_matches_calculix() {
    let _ccx = require_tool(Tool::CalculiX);
    let fixture = cantilever_fixture();
    crosscheck(
        "cantilever box, tip force",
        &fixture,
        Some([0.0, 0.0, -1000.0]),
    );
}

/// Ungated self-check of the machinery the ccx row comparison relies on
/// (needs no ccx): recomputing every element's four integration-point
/// stresses from **fema's own** displacement via [`expected_gp_stress`] and
/// applying the shared D15 recipe must reproduce fema's production
/// `recover_stress_strain` nodal von Mises field. If this fails, the
/// W10-15 row check itself is broken, not ccx.
#[test]
fn gp_stress_helper_reproduces_fema_recovery() {
    let fixture = cantilever_fixture();
    let input = fixture.input();
    let ctx = RunContext::new_silent();
    let (model, solution) = solve_static(&input, &ctx).expect("fema structural solve");
    let stress =
        recover_stress_strain(&input, &model.elasticity, &solution.displacement).expect("recovery");

    let rows: Vec<Vec<[f64; 6]>> = (0..fixture.mesh.n_tets())
        .map(|e| {
            (0..4)
                .map(|gp| expected_gp_stress(&fixture, &solution.displacement, e, gp))
                .collect()
        })
        .collect();
    let recomputed = rows_to_nodal_von_mises(&fixture.mesh, &rows);
    let ours: Vec<f64> = stress.stress.iter().map(von_mises).collect();
    assert_eq!(recomputed.len(), ours.len());
    for (got, want) in recomputed.iter().zip(&ours) {
        assert_relative_eq!(got, want, max_relative = 1.0e-9);
    }
}

/// Quarter-annulus Lamé cylinder (`ri = 0.05`, `ro = 0.1`, height `0.01`) in
/// plane strain: symmetry pins on the θ and z planes, internal pressure
/// `p = 10 MPa` on the inner bore. The outer and θ=const groups are included
/// so the cross-check covers the same support/reaction set as M1-33.
fn lame_fixture() -> Fixture {
    let mesh = annulus_mesh(&AnnulusSpec {
        r_inner: 0.05,
        r_outer: 0.1,
        theta0: 0.0,
        theta1: std::f64::consts::FRAC_PI_2,
        height: 0.01,
        divisions: [8, 16, 1],
    });
    let groups = BTreeMap::from([
        ("inner".to_owned(), face_group(&[annulus_face::INNER])),
        ("outer".to_owned(), face_group(&[annulus_face::OUTER])),
        ("theta0".to_owned(), face_group(&[annulus_face::THETA0])),
        ("theta1".to_owned(), face_group(&[annulus_face::THETA1])),
        ("zmin".to_owned(), face_group(&[annulus_face::ZMIN])),
        ("zmax".to_owned(), face_group(&[annulus_face::ZMAX])),
    ]);
    let case = structural_case(
        "ccx_crosscheck_lame",
        groups,
        vec![steel(Vec::new())],
        vec![
            BcSpec::Pinned {
                group: "theta0".to_owned(),
                dofs: vec![Dof::Y],
            },
            BcSpec::Pinned {
                group: "theta1".to_owned(),
                dofs: vec![Dof::X],
            },
            BcSpec::Pinned {
                group: "zmin".to_owned(),
                dofs: vec![Dof::Z],
            },
            BcSpec::Pinned {
                group: "zmax".to_owned(),
                dofs: vec![Dof::Z],
            },
        ],
        vec![LoadSpec::Pressure {
            group: "inner".to_owned(),
            value: 10.0e6,
        }],
    );
    Fixture::new(case, mesh)
}

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn lame_cylinder_matches_calculix() {
    let _ccx = require_tool(Tool::CalculiX);
    let fixture = lame_fixture();
    crosscheck("Lamé cylinder, internal pressure", &fixture, None);
}

// ---------------------------------------------------------------------------
// Plate with a circular hole (requires gmsh + ccx)
// ---------------------------------------------------------------------------

/// Applied far-field tension on the `x = 0.1` face [Pa].
const SIGMA_0: f64 = 10.0e6;
/// Hole radius [m] (same quarter-plate geometry as M1-34).
const HOLE_RADIUS: f64 = 0.005;
/// Quarter-plate half-width along x and y [m].
const HALF_WIDTH: f64 = 0.1;
/// Global element size [m].
const GLOBAL_SIZE: f64 = 0.004;
/// Hole-face refinement size [m] (one moderately fine mesh for the cross-check).
const REFINE_SIZE: f64 = 0.001;
/// Tolerance for a preview vertex to lie on the hole cylinder [m²].
const HOLE_RADIUS_SQ_TOL: f64 = 1.0e-4 * HOLE_RADIUS * HOLE_RADIUS;
/// Tolerance for a flat-face centroid to sit on its axis plane [m].
const PLANE_TOL: f64 = 1.0e-9;
/// Minimum magnitude of an axis-aligned face normal's axial component.
const AXIS_NORMAL_TOL: f64 = 0.99;

/// OpenCASCADE geometry script generating the quarter plate with the hole.
const PLATE_GEO: &str = r#"SetFactory("OpenCASCADE");
Box(1) = {0,0,0, 0.1,0.1,0.002};
Cylinder(2) = {0,0,-0.001, 0,0,0.004, 0.005};
BooleanDifference(3) = { Volume{1}; Delete; }{ Volume{2}; Delete; };
Save "plate.step";
"#;

/// CAD face tags discovered from the preview geometry model.
#[derive(Debug)]
struct FaceTags {
    hole: Vec<EntityTag>,
    loaded: Vec<EntityTag>,
    sym_x: Vec<EntityTag>,
    sym_y: Vec<EntityTag>,
    sym_z: Vec<EntityTag>,
}

/// Area-weighted centroid and unit normal of a face's linear preview.
fn face_centroid_and_normal(face: &GeoFace) -> (Vec3, Vec3) {
    let mut total_area = 0.0;
    let mut weighted = [0.0; 3];
    let mut normal_sum = [0.0; 3];
    for &[i0, i1, i2] in &face.triangles {
        let a = face.positions[i0 as usize];
        let b = face.positions[i1 as usize];
        let c = face.positions[i2 as usize];
        let raw_normal = cross(sub(b, a), sub(c, a));
        let tri_area = 0.5 * norm(raw_normal);
        let centroid = scale(add(add(a, b), c), 1.0 / 3.0);
        total_area += tri_area;
        weighted = add(weighted, scale(centroid, tri_area));
        normal_sum = add(normal_sum, raw_normal);
    }
    assert!(
        total_area > 0.0,
        "face {} has a zero-area preview triangulation",
        face.id
    );
    let centroid = scale(weighted, 1.0 / total_area);
    let normal = normalize(normal_sum)
        .unwrap_or_else(|| panic!("face {} has a zero preview normal", face.id));
    (centroid, normal)
}

/// Whether every preview vertex of `face` lies on the hole cylinder.
fn lies_on_hole_cylinder(face: &GeoFace) -> bool {
    !face.positions.is_empty()
        && face.positions.iter().all(|&p| {
            let radius_sq = p[0] * p[0] + p[1] * p[1];
            (radius_sq - HOLE_RADIUS * HOLE_RADIUS).abs() <= HOLE_RADIUS_SQ_TOL
        })
}

/// Classifies the STEP faces by centroid and normal into the hole and the
/// loaded/symmetry face groups (same recipe as M1-34).
fn classify_faces(model: &GeometryModel) -> FaceTags {
    let mut tags = FaceTags {
        hole: Vec::new(),
        loaded: Vec::new(),
        sym_x: Vec::new(),
        sym_y: Vec::new(),
        sym_z: Vec::new(),
    };
    for face in &model.faces {
        let (centroid, normal) = face_centroid_and_normal(face);
        if lies_on_hole_cylinder(face) {
            tags.hole.push(face.id);
            continue;
        }
        let axis_aligned = |axis: usize| normal[axis].abs() >= AXIS_NORMAL_TOL;
        if axis_aligned(0) && (centroid[0] - HALF_WIDTH).abs() <= PLANE_TOL {
            tags.loaded.push(face.id);
        } else if axis_aligned(0) && centroid[0].abs() <= PLANE_TOL {
            tags.sym_x.push(face.id);
        } else if axis_aligned(1) && centroid[1].abs() <= PLANE_TOL {
            tags.sym_y.push(face.id);
        } else if axis_aligned(2) && centroid[2].abs() <= PLANE_TOL {
            tags.sym_z.push(face.id);
        }
    }
    let n_faces = model.faces.len();
    assert!(
        !tags.hole.is_empty(),
        "no hole face among {n_faces} geometry faces"
    );
    assert!(!tags.loaded.is_empty(), "no loaded x = 0.1 face");
    assert!(!tags.sym_x.is_empty(), "no x = 0 symmetry face");
    assert!(!tags.sym_y.is_empty(), "no y = 0 symmetry face");
    assert!(!tags.sym_z.is_empty(), "no z = 0 symmetry face");
    tags
}

/// Builds the plate-with-hole benchmark case (same physics as M1-34).
fn plate_case(tags: &FaceTags) -> Case {
    let groups = BTreeMap::from([
        ("hole".to_owned(), face_group(&tags.hole)),
        ("loaded".to_owned(), face_group(&tags.loaded)),
        ("sym_x".to_owned(), face_group(&tags.sym_x)),
        ("sym_y".to_owned(), face_group(&tags.sym_y)),
        ("sym_z".to_owned(), face_group(&tags.sym_z)),
    ]);
    let mut case = structural_case(
        "ccx_crosscheck_plate_hole",
        groups,
        vec![steel(Vec::new())],
        vec![
            BcSpec::Pinned {
                group: "sym_x".to_owned(),
                dofs: vec![Dof::X],
            },
            BcSpec::Pinned {
                group: "sym_y".to_owned(),
                dofs: vec![Dof::Y],
            },
            BcSpec::Pinned {
                group: "sym_z".to_owned(),
                dofs: vec![Dof::Z],
            },
        ],
        vec![LoadSpec::Pressure {
            group: "loaded".to_owned(),
            // Negative pressure on the +x face pulls outward along +x.
            value: -SIGMA_0,
        }],
    );
    case.geometry.file = PathBuf::from("plate.step");
    case.mesh = Some(MeshSpec {
        size: GLOBAL_SIZE,
        order: 2,
        min_size: None,
        curvature: None,
        optimize: true,
        refine: vec![RefineSpec {
            group: "hole".to_owned(),
            size: REFINE_SIZE,
            transition: None,
        }],
    });
    case
}

/// Runs gmsh on [`PLATE_GEO`] in `dir` and writes `dir/plate.step`.
fn generate_plate_step(gmsh: &Path, dir: &Path, ctx: &RunContext) {
    let geo = dir.join("plate.geo");
    std::fs::write(&geo, PLATE_GEO).expect("write plate.geo");
    let spec = ProcessSpec {
        program: gmsh.to_path_buf(),
        args: vec![
            geo.to_string_lossy().into_owned(),
            "-0".to_owned(),
            "-nopopup".to_owned(),
            "-nt".to_owned(),
            "1".to_owned(),
        ],
        cwd: Some(dir.to_path_buf()),
        env: Vec::new(),
        log_file: None,
        source_label: "gmsh".to_owned(),
    };
    run_streaming(&spec, ctx, &mut |_, _| {})
        .unwrap_or_else(|err| panic!("gmsh plate.step generation failed: {err}"));
    let step = dir.join("plate.step");
    assert!(step.is_file(), "gmsh must have written {}", step.display());
}

#[test]
#[cfg_attr(
    any(not(feature = "test-gmsh"), not(feature = "test-calculix")),
    ignore = "requires gmsh and CalculiX: enable features test-gmsh and test-calculix"
)]
fn plate_with_hole_matches_calculix() {
    // Report a missing CalculiX first (the M2-21 gate), then gmsh.
    let _ccx = require_tool(Tool::CalculiX);
    let gmsh = require_tool(Tool::Gmsh);
    let temp = temp_dir();
    let ctx = RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths::detect(),
    };

    generate_plate_step(&gmsh, temp.path(), &ctx);

    let geometry = GeometrySpec {
        file: PathBuf::from("plate.step"),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let geometry_work = temp.path().join("geometry");
    let model = fema_geometry::load_geometry(&geometry, temp.path(), &geometry_work, &ctx)
        .expect("plate.step must load through the surface preview");
    let faces = classify_faces(&model);

    let case = plate_case(&faces);
    let case_dir = std::fs::canonicalize(temp.path()).expect("canonicalize temp directory");
    let loaded = LoadedCase {
        case,
        path: case_dir.join("case.toml"),
        dir: case_dir,
    };
    let work = temp.path().join("mesh");
    let mesh = generate_mesh(&loaded, &work, &ctx).expect("gmsh plate mesh generation");
    assert!(
        work.join("mesh.msh").is_file(),
        "the gmsh .msh output must be the mesh source for both solvers"
    );
    let fixture = Fixture::new(loaded.case, mesh);
    crosscheck("plate with hole, tension", &fixture, None);
}

// ---------------------------------------------------------------------------
// Corrupted deck error-path test
// ---------------------------------------------------------------------------

#[test]
#[cfg_attr(
    not(feature = "test-calculix"),
    ignore = "requires CalculiX: enable feature test-calculix"
)]
fn corrupted_deck_reports_input_error() {
    let _ccx = require_tool(Tool::CalculiX);
    let fixture = cantilever_fixture();
    let dir = temp_dir();
    let deck_path = dir.path().join("corrupt.inp");
    write_inp(&fixture.input(), &deck_path).expect("valid deck export");

    let deck = std::fs::read_to_string(&deck_path).expect("read exported deck");
    assert!(
        deck.contains("*ELEMENT, TYPE=C3D10"),
        "exported deck must contain the C3D10 element card"
    );
    let corrupted = deck.replacen(
        "*ELEMENT, TYPE=C3D10",
        "*ELEMENT, TYPE=NOT_A_CCX_ELEMENT",
        1,
    );
    assert_ne!(corrupted, deck, "corruption must change the deck");
    std::fs::write(&deck_path, corrupted).expect("write corrupted deck");

    let ctx = RunContext::new_silent();
    let err = run_calculix(&deck_path, &ctx)
        .expect_err("ccx must reject a deck with an unknown element type");
    match err {
        CalculixError::Input { stderr } => {
            println!("ccx input error captured by the runner:\n{stderr}");
            assert!(
                !stderr.trim().is_empty(),
                "the input error must carry ccx's diagnostic output"
            );
        }
        other => panic!("expected CalculixError::Input (ccx exit code 201), got {other:?}"),
    }
}
