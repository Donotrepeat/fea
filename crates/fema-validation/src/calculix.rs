//! CalculiX `.inp` exporter, runner & `.dat` parser — tasks M2-19 / M2-20.
//!
//! Exports a *structural static* [`FemInput`] as a single CalculiX input deck
//! ([`write_inp`]) for cross-checks against ccx (spec §13.2), runs ccx on that
//! deck ([`run_calculix`]) through `fema_core::process` (contracts §7), and
//! parses the requested displacement and integration-point stress blocks from
//! the `.dat` file. The deck is written in Abaqus-style free format that ccx
//! reads directly: `*NODE` (1-based ids), `*ELEMENT, TYPE=C3D10`,
//! `*NSET`/`*ELSET` per group, `*MATERIAL` / `*ELASTIC` / `*DENSITY`,
//! `*SOLID SECTION`, `*BOUNDARY` per support, and one `*STEP` with `*STATIC`,
//! the loads and the output requests.
//!
//! # Format notes (verified sources)
//!
//! **Element type & node ordering (C3D10).** CalculiX follows the Abaqus
//! C3D10 convention: corner nodes 1–4, then the mid-side nodes of the edges
//! (1-2), (2-3), (3-1), (1-4), (2-4), (3-4) as local nodes 5–10 (ccx user's
//! manual, "Ten-node tetrahedral element (C3D10)", Figure 59 — the standard
//! Abaqus tetrahedron numbering). That is *exactly* our internal Tet10 order
//! (contracts §2.1: mid nodes 4–9 sit on the edges 01, 12, 02, 03, 13, 23 —
//! see [`fema_core::topology::TET10_EDGES`]), so the exporter writes the
//! connectivity **unpermuted**. Gmsh's Tet10 ordering is the odd one out (its
//! last two mid-side nodes are swapped — see
//! [`fema_core::topology::GMSH_TET10_TO_FEMA`]); the deck is *not* in Gmsh
//! order. The mapping is validated empirically by the `test-calculix` gated
//! test `single_tet_displacements_match_our_solver` (ccx displacements are
//! compared node-by-node against `fema_structural::solve_static`; a permuted
//! mid-node role would disagree visibly).
//!
//! **Face identifiers (S1–S4).** CalculiX numbers the faces of a tetrahedron
//! (ccx user's manual, *DLOAD* / "facial distributed loading", Figure 112;
//! cross-checked against FreeCAD's `FemMesh::getccxVolumesByFace`):
//!
//! | ccx face | corner nodes (1-based) | missing corner |
//! |---|---|---|
//! | S1 | 1-2-3 | 4 |
//! | S2 | 1-4-2 | 3 |
//! | S3 | 2-4-3 | 1 |
//! | S4 | 3-4-1 | 2 |
//!
//! That is exactly the mapping documented on
//! [`fema_core::topology::TET10_FACES`]: our local face 0 (opposite 0-based
//! node 3) is S1, face 1 → S2, face 2 → S3, face 3 → S4. A pressure load
//! therefore exports as `P<local_face + 1>` on the parent element recorded in
//! `Mesh::tri_parent`. Validated empirically by the `test-calculix` gated
//! test `single_tet_pressure_reaction_matches_p_times_area` (the reaction on
//! the clamped corners must equal `−p·A·n̂`, which pins down which physical
//! face received the pressure).
//!
//! **Pressure sign.** The ccx manual states for the `Px` face-load labels:
//! "for pressure loading the magnitude of the load is positive, for tension
//! loading it is negative" — a positive `P` acts *into* the element
//! (compressive), along the inward normal (all four face node orderings above
//! wind their right-hand normal into the tetrahedron). Our positive pressure
//! (contracts §5) pushes INTO the surface: traction `t = −p·n_out` with
//! `n_out` the outward normal of the body. For a boundary face of a solid,
//! "into the body" and "into the owning element" are the same direction, so
//! **the pressure value is exported unchanged (`+p`)**. (The task text
//! guessed `−p`; both premises it cites — "ccx P is compressive on the
//! element" and "we define positive pressure pushing on the face" — lead to
//! the same sign, and the gated reaction test plus the M2-20/M2-21
//! cross-checks would catch a flipped sign.)
//!
//! **Units.** ccx is unit-free; our SI values (m, Pa, N, kg/m³, m/s²) pass
//! through unchanged.
//!
//! **Gravity.** Exported as a `*DLOAD` line with label `GRAV`:
//! `magnitude, dir_x, dir_y, dir_z` with magnitude |a| and a normalized
//! direction (ccx manual example: `*DLOAD Eall,GRAV,9810.,0.,0.,-1.`).
//! Gravity therefore needs a `*DENSITY` on every material that owns tets;
//! the exporter rejects the deck otherwise (the same condition
//! `fema_structural::load_vector` enforces for its nodal gravity).
//!
//! **Concentrated loads.** A `force` load carries a *total* force distributed
//! uniformly by area over the group's faces (contracts §5, M1-14). ccx
//! `*CLOAD` needs per-node forces, so the exporter builds a copy of the case
//! in which every non-force load is replaced by an inert thermal dummy (which
//! `load_vector` skips) and extracts the per-node forces from
//! `fema_structural::load_vector` — the nodal representation of exactly the
//! F/A distribution our solver uses. Load positions are preserved by the
//! substitution, so error messages keep naming the right `load[i]`.
//!
//! **Remote loads.** Not exported in v1 cross-checks: ccx has no direct RBE3
//! equivalent, and the equivalent loads of a distributing/rigid coupling
//! could differ from fema's linear-traction (M2-08) / master-slave (M2-09)
//! model. The deck carries a comment naming each skipped remote load and a
//! warning is logged.
//!
//! **Interface faces.** `Mesh::tri_parent` picks the first tetrahedron found
//! for interface (interior) triangles; pressure there acts one-sided on that
//! element in the exported deck, mirroring `link_boundary`'s tie-break. Two
//! pressure loads must not target the same element face (ccx *DLOAD lines
//! within a step replace each other instead of adding): the exporter rejects
//! such a case so the deck never silently disagrees with `load_vector`.
//!
//! **Materials.** Isotropic materials export as `*ELASTIC, TYPE=ISO` with
//! `E, ν`. Orthotropic materials export as `*ELASTIC, TYPE=ORTHO` with the
//! Abaqus/ccx data order `E1, E2, E3, ν12, ν13, ν23, G12, G13, G23` (our
//! compliance convention §4.2 matches Abaqus': `ε_j = −ν_ij·ε_i` under
//! uniaxial stress along axis i, i.e. `S12 = −ν12/E1`). A material
//! `orientation` (M2-07) exports as an `*ORIENTATION` card (local x-axis
//! point + a point in the local x–y plane, from `Orientation::rotation`
//! rows) referenced from `*SOLID SECTION`. **These two paths are pending
//! verification against a real ccx run** (M2-20/M2-21); the orthotropic
//! solver itself is still task M2-06, so cross-checks can only exercise the
//! isotropic path until then.
//!
//! # Output requests
//!
//! The step emits `*NODE FILE` U and `*EL FILE` S (the ASCII `.frd` result
//! file), plus `.dat` requests: `*NODE PRINT, NSET=Nall` U (nodal
//! displacements), `*EL PRINT, ELSET=Eall` S (stress at the integration
//! points), and `*NODE PRINT, NSET=<support>` RF (reaction forces) over every
//! support node set. All node/element set names are generated by the exporter
//! (`Nall`, `Eall`, support names), so the parser does not need to resolve
//! user-supplied set names.
//!
//! # Runner & `.dat` parser
//!
//! [`run_calculix`] runs `ccx <job>` (job = input file stem without `.inp`) in
//! the deck's directory through `fema_core::process::run_streaming` with
//! `Tool::CalculiX` from [`RunContext::tools`], streaming the solver output
//! as log events, appending it to `<job>.ccx.log`, and wrapping the run in
//! the `Stage::Solve` stage. Failures map as follows: missing tool →
//! [`CalculixError::Tool`], cancellation/spawn error/non-zero exit (other
//! than 201) → [`CalculixError::Process`], **exit code 201** (ccx's input
//! error convention) → [`CalculixError::Input`] carrying the captured stderr
//! lines (stdout tail when stderr is empty), no `<job>.dat` after a clean
//! exit → [`CalculixError::MissingOutput`], malformed `.dat` →
//! [`CalculixError::DatParse`].
//!
//! The `.dat` format was verified against ccx 2.x source (`printout.f`,
//! `printoutint.f`, `printoutnode.f`): each output block announces itself with
//! a header line such as
//!
//! ```text
//!  displacements (vx,vy,vz) for set NALL and time  0.1000000E+01
//!  stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01
//!  forces (fx,fy,fz) for set CLAMP and time  0.1000000E+01
//! ```
//!
//! followed by a blank line and whitespace-separated data rows. The parser
//! identifies blocks by their header keywords (never by line position),
//! reads the column names from the parenthesised header list, and ignores
//! `forces`/`total force` blocks (reaction-force checks parse those
//! separately). Stress columns are mapped by header keyword into **fema Voigt
//! order** `[xx, yy, zz, xy, yz, xz]`: ccx prints
//! `sxx,syy,szz,sxy,sxz,syz`, so the last two shear components are swapped
//! relative to the header. The integration-point order is kept exactly as ccx
//! prints it (element order, integration point 1..=4 within each C3D10
//! element); [`CalculixResult::gp_elems`] carries the 1-based element id of
//! each stress row so callers (the M2-21 cross-checks) can average per
//! element. Displacement rows are indexed by 1-based node id (the exported
//! deck's node ids are 1..=n contiguous, so `displacement[node - 1]`
//! corresponds to `Mesh::nodes[node - 1]`).
//!
//! `tests/fixtures/calculix_static.dat` is a committed `.dat` fixture for one
//! static cantilever job (45-node 2×1×1 box mesh, 12 C3D10 elements). It is
//! **format-accurate but not a recorded ccx run** (ccx is not installed in
//! this task's environment): the displacement values are a hand-computed
//! Euler–Bernoulli cantilever field on the beam `[0,0.2]×[0,0.02]×[0,0.02]`
//! (steel, tip load −1000 N in z), and the stress rows are synthetic distinct
//! values varying linearly with element and integration-point number so the
//! column/row mapping is unambiguous. The first real `test-calculix` run
//! (M2-21) must replace or confirm it against actual ccx output.
//!
//! Modal decks (`*FREQUENCY`) remain future work (out of scope for v1).
//!
//! # ccx version
//!
//! The format above was checked against the CalculiX 2.x user's manual
//! (G. Dhondt) and ccx 2.x source (`printout.f`, `printoutint.f`,
//! `printoutnode.f`) in November 2026; no ccx run happened in this task (ccx
//! is not installed locally). **Tested ccx version: none yet** (ccx absent
//! locally; first real `test-calculix` CI run must record it here and in
//! `write_inp`'s deck header comment).
//!
//! Pending first-real-ccx empirical checks (M2-21 / M2-25):
//!
//! 1. Record the installed ccx version (`ccx --version` / log banner) and
//!    confirm the deck/parser against it, including the committed
//!    `tests/fixtures/calculix_static.dat` fixture (W9-11).
//! 2. Confirm the C3D10 integration-point ordering printed in `.dat`
//!    (GP `1..=4` adjacent to local corners `0..=3`, matching fema's
//!    `tet4` rule; see `calculix_crosscheck.rs` W10-15): check one element's
//!    four stress rows against a known linear/bending gradient; if ccx
//!    permutes the GPs, reorder them in `ccx_nodal_von_mises`.
//! 3. Confirm the orthotropic `*ELASTIC, TYPE=ORTHO` / `*ORIENTATION`
//!    cards when the orthotropic cross-check path is exercised against ccx.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use fema_core::Tool;
use fema_core::case::{AnalysisKind, BcSpec, Dof, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::material::Elastic;
use fema_core::math::{norm, scale};
use fema_core::mesh::Mesh;
use fema_core::process::{ProcessError, ProcessSpec, StreamKind, run_streaming};
use fema_core::progress::{RunContext, Stage};
use fema_structural::{StructuralError, build_model, load_vector};

use crate::error::CalculixError;

/// Data entries per `*NSET`/`*ELSET` line (Abaqus/ccx allow 16; 8 keeps the
/// lines comfortably inside ccx's 132-column input limit).
const SET_IDS_PER_LINE: usize = 8;

/// `writeln!` into a `String` inside a `Result<_, CalculixError>` function:
/// `fmt::Write` on `String` can never fail, so the impossible error is
/// discarded and `Ok(())` is returned for the surrounding `?`.
macro_rules! w {
    ($dst:expr) => {{
        let _ = writeln!($dst);
        Ok::<(), CalculixError>(())
    }};
    ($dst:expr, $($arg:tt)*) => {{
        let _ = writeln!($dst, $($arg)*);
        Ok::<(), CalculixError>(())
    }};
}

/// Writes the CalculiX input deck for `input` to `path`, creating parent
/// directories as needed. See the [module documentation](self) for the exact
/// deck contents and conventions.
///
/// # Errors
/// [`CalculixError::InvalidCase`] when the analysis is not
/// `structural.static`, the mesh carries no tetrahedra, a node coordinate or
/// load value is not finite, a BC/load group is unknown or empty, boundary
/// faces are not linked to their tetrahedra, two pressure loads target the
/// same element face, or a gravity load meets a material without density;
/// [`CalculixError::Unsupported`] for the documented v1 limitations;
/// [`CalculixError::Io`] when the file cannot be written.
pub fn write_inp(input: &FemInput, path: &Path) -> Result<(), CalculixError> {
    if let Some(dir) = path.parent()
        && !dir.as_os_str().is_empty()
    {
        std::fs::create_dir_all(dir).map_err(|source| CalculixError::Io {
            path: dir.display().to_string(),
            source,
        })?;
    }
    let deck = inp_text(input)?;
    std::fs::write(path, deck).map_err(|source| CalculixError::Io {
        path: path.display().to_string(),
        source,
    })?;
    tracing::debug!("wrote {}", path.display());
    Ok(())
}

/// Renders the deck text (shared by [`write_inp`] and the snapshot test).
fn inp_text(input: &FemInput<'_>) -> Result<String, CalculixError> {
    let mesh = input.mesh;
    match input.case.case.analysis {
        AnalysisKind::StructuralStatic => {}
        AnalysisKind::StructuralModal => {
            return Err(CalculixError::Unsupported(
                "structural.modal decks (*FREQUENCY) are not exported in v1; \
                 only structural.static cross-checks are planned"
                    .to_owned(),
            ));
        }
        other => {
            return Err(CalculixError::InvalidCase {
                path: "[case].analysis".to_owned(),
                reason: format!(
                    "the CalculiX export needs structural.static, got '{}'",
                    other.as_str()
                ),
            });
        }
    }
    if mesh.tets.is_empty() {
        return Err(CalculixError::InvalidCase {
            path: "mesh".to_owned(),
            reason: "the mesh has no tetrahedra; nothing to export for CalculiX".to_owned(),
        });
    }
    for (i, &[x, y, z]) in mesh.nodes.iter().enumerate() {
        for (axis, value) in [x, y, z].into_iter().enumerate() {
            if !value.is_finite() {
                return Err(CalculixError::InvalidCase {
                    path: "mesh".to_owned(),
                    reason: format!("node {} has a non-finite coordinate (axis {axis})", i + 1),
                });
            }
        }
    }

    // One `used` set for every exported set name (review W8-15a). We could
    // not verify online whether ccx keeps `*NSET` and `*ELSET` names in one
    // shared namespace or two separate ones — the first real `test-calculix`
    // run settles it. Sharing this set is safe under both behaviors: a group
    // and a material with the same name then never export the same set name
    // (`steel` / `steel_2`), and identical names across the two kinds (the
    // usual case) are unaffected. `*MATERIAL`/`*ORIENTATION` names keep
    // their own namespace (`used_materials` in `material_plan`).
    let mut used_set_names = BTreeSet::new();
    let supports = support_plan(input, &mut used_set_names)?;
    let materials = material_plan(input, &mut used_set_names)?;
    let loads = load_plan(input)?;

    let mut text = String::new();
    write_header(input, &mut text)?;
    write_nodes(mesh, &mut text)?;
    write_elements(mesh, &mut text)?;
    write_support_sets(&supports, &mut text)?;
    write_materials(input, &materials, &mut text)?;
    write_boundary(&supports, &mut text)?;
    write_step(input, &loads, &supports, &mut text)?;
    Ok(text)
}

// ---------------------------------------------------------------------------
// deck sections
// ---------------------------------------------------------------------------

/// Deck header comments (sign conventions, ordering, tested ccx version).
fn write_header(input: &FemInput<'_>, text: &mut String) -> Result<(), CalculixError> {
    w!(
        text,
        "** CalculiX input deck generated by fema for case '{}'.",
        input.case.case.name
    )?;
    w!(
        text,
        "** Analysis: {}. Units are SI (m, kg, s, N, Pa): ccx is unit-free and",
        input.case.case.analysis.as_str()
    )?;
    w!(text, "** the fema values pass through unchanged.")?;
    w!(
        text,
        "** Pressure sign: fema positive p pushes INTO the surface; ccx positive P"
    )?;
    w!(
        text,
        "** acts INTO the element — the value is exported unchanged (+p)."
    )?;
    w!(
        text,
        "** Node/element ids are 1-based; C3D10 in fema's internal (Abaqus) Tet10"
    )?;
    w!(
        text,
        "** order; face P<i> = local face i-1 = ccx S<i> (S1=1-2-3, S2=1-4-2,"
    )?;
    w!(
        text,
        "** S3=2-4-3, S4=3-4-1, corners numbered from node 1)."
    )?;
    w!(
        text,
        "** ccx version tested: recorded by the M2-20/M2-21 cross-check runs."
    )?;
    w!(text)
}

/// `*NODE` block: 1-based ids in mesh order, `NSET=Nall` covering every node.
fn write_nodes(mesh: &Mesh, text: &mut String) -> Result<(), CalculixError> {
    w!(text, "*NODE, NSET=Nall")?;
    for (i, &[x, y, z]) in mesh.nodes.iter().enumerate() {
        w!(text, "{}, {}, {}, {}", i + 1, num(x), num(y), num(z))?;
    }
    w!(text)
}

/// `*ELEMENT` block: one `C3D10` line per tet, connectivity unpermuted (see
/// the module docs — our §2.1 order *is* the Abaqus/CalculiX C3D10 order).
fn write_elements(mesh: &Mesh, text: &mut String) -> Result<(), CalculixError> {
    w!(text, "*ELEMENT, TYPE=C3D10, ELSET=Eall")?;
    for (e, tet) in mesh.tets.iter().enumerate() {
        w!(
            text,
            "{}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}",
            e + 1,
            tet[0] + 1,
            tet[1] + 1,
            tet[2] + 1,
            tet[3] + 1,
            tet[4] + 1,
            tet[5] + 1,
            tet[6] + 1,
            tet[7] + 1,
            tet[8] + 1,
            tet[9] + 1
        )?;
    }
    w!(text)
}

/// `*NSET` blocks of the supports, [`SET_IDS_PER_LINE`] ids per line.
fn write_support_sets(supports: &[SupportNset], text: &mut String) -> Result<(), CalculixError> {
    for support in supports {
        w!(
            text,
            "** support bc[{}] ({} on '{}')",
            support.bc,
            support.kind,
            support.group
        )?;
        w!(text, "*NSET, NSET={}", support.name)?;
        write_id_block(&support.nodes, text)?;
        w!(text)?;
    }
    Ok(())
}

/// `*ELSET` blocks (one per material assignment that owns tets) and the
/// `*MATERIAL` / `*ELASTIC` / `*DENSITY` / `*ORIENTATION` /
/// `*SOLID SECTION` sections. Assignments without tets get a comment,
/// mirroring the Elmer export.
fn write_materials(
    input: &FemInput<'_>,
    materials: &[MaterialSet],
    text: &mut String,
) -> Result<(), CalculixError> {
    let used: BTreeSet<usize> = materials.iter().map(|m| m.index).collect();
    for (m, resolved) in input.materials.materials.iter().enumerate() {
        if !used.contains(&m) {
            w!(
                text,
                "** material '{}' (material[{m}]) owns no tetrahedra; skipped",
                resolved.material.name
            )?;
        }
    }
    w!(text)?;

    for material in materials {
        let resolved = &input.materials.materials[material.index];
        w!(text, "*ELSET, ELSET={}", material.elset_name)?;
        write_id_block(&material.elements, text)?;

        if let Some(name) = &material.orientation_name {
            // Untested against a real ccx run (see the module docs).
            let rot = resolved
                .orientation
                .expect("an orientation name implies an orientation")
                .rotation()
                .expect("validated by material_plan");
            w!(text, "*ORIENTATION, NAME={name}")?;
            w!(
                text,
                "{}, {}, {}, {}, {}, {}",
                num(rot[0][0]),
                num(rot[0][1]),
                num(rot[0][2]),
                num(rot[1][0]),
                num(rot[1][1]),
                num(rot[1][2])
            )?;
        }

        let path = format!("material[{}]", material.index);
        w!(text, "*MATERIAL, NAME={}", material.material_name)?;
        match &resolved.material.elastic {
            Some(Elastic::Isotropic {
                youngs_modulus,
                poisson_ratio,
            }) => {
                req_finite(*youngs_modulus, &path)?;
                req_finite(*poisson_ratio, &path)?;
                w!(text, "*ELASTIC, TYPE=ISO")?;
                w!(text, "{}, {}", num(*youngs_modulus), num(*poisson_ratio))?;
            }
            Some(Elastic::Orthotropic {
                e1,
                e2,
                e3,
                g12,
                g23,
                g13,
                nu12,
                nu23,
                nu13,
            }) => {
                // Untested against a real ccx run (see the module docs).
                // Abaqus/ccx data order: E1, E2, E3, ν12, ν13, ν23,
                // G12, G13, G23. Our §4.2 compliance convention matches
                // Abaqus' (S12 = −ν12/E1), so the ratios pass through as-is.
                for (prop, value) in [
                    ("e1", *e1),
                    ("e2", *e2),
                    ("e3", *e3),
                    ("g12", *g12),
                    ("g23", *g23),
                    ("g13", *g13),
                    ("nu12", *nu12),
                    ("nu23", *nu23),
                    ("nu13", *nu13),
                ] {
                    req_finite(value, &format!("{path}.{prop}"))?;
                }
                w!(text, "*ELASTIC, TYPE=ORTHO")?;
                w!(
                    text,
                    "{}, {}, {}, {}, {}, {}, {}, {}, {}",
                    num(*e1),
                    num(*e2),
                    num(*e3),
                    num(*nu12),
                    num(*nu13),
                    num(*nu23),
                    num(*g12),
                    num(*g13),
                    num(*g23)
                )?;
            }
            None => {
                return Err(CalculixError::InvalidCase {
                    path,
                    reason: format!(
                        "material '{}' has no elastic model, which the structural \
                         export needs",
                        resolved.material.name
                    ),
                });
            }
        }
        match resolved.material.density {
            Some(density) => {
                req_finite(density, &path)?;
                w!(text, "*DENSITY")?;
                w!(text, "{}", num(density))?;
            }
            None => {
                w!(text, "** no density in the case file")?;
            }
        }
        if let Some(name) = &material.orientation_name {
            w!(
                text,
                "*SOLID SECTION, ELSET={}, MATERIAL={}, ORIENTATION={name}",
                material.elset_name,
                material.material_name
            )?;
        } else {
            w!(
                text,
                "*SOLID SECTION, ELSET={}, MATERIAL={}",
                material.elset_name,
                material.material_name
            )?;
        }
        w!(text)?;
    }
    Ok(())
}

/// `*BOUNDARY` lines: `fixed` → DOFs 1–3 on the set, `pinned` → one line per
/// listed component. Written outside the step (permanent BCs).
fn write_boundary(supports: &[SupportNset], text: &mut String) -> Result<(), CalculixError> {
    let mut lines = Vec::new();
    for support in supports {
        if support.fixed {
            lines.push(format!("{}, 1, 3", support.name));
        } else {
            for dof in &support.dofs {
                lines.push(format!("{}, {dof}, {dof}", support.name));
            }
        }
    }
    if !lines.is_empty() {
        w!(text, "*BOUNDARY")?;
        for line in lines {
            w!(text, "{line}")?;
        }
        w!(text)?;
    }
    Ok(())
}

/// The `*STEP` block: `*STATIC`, the `*DLOAD` (pressure per element face +
/// GRAV) and `*CLOAD` (nodal force) loads, and the output requests.
fn write_step(
    input: &FemInput<'_>,
    loads: &LoadPlan,
    supports: &[SupportNset],
    text: &mut String,
) -> Result<(), CalculixError> {
    w!(text, "*STEP")?;
    w!(text, "*STATIC")?;

    // Remote loads are not exported in v1 (see the module docs).
    for &index in &loads.remote {
        if let LoadSpec::Remote { group, .. } = &input.case.loads[index] {
            w!(
                text,
                "** load[{index}] (remote, group '{group}'): not exported — ccx has no \
                 direct RBE3; equivalent loads could differ from fema's coupling (v1)"
            )?;
        }
    }

    if !loads.pressure.is_empty() || !loads.gravity.is_empty() {
        w!(text, "*DLOAD")?;
        for (element, face, value) in &loads.pressure {
            w!(text, "{}, P{face}, {}", element, num(*value))?;
        }
        for (magnitude, direction) in &loads.gravity {
            w!(
                text,
                "Eall, GRAV, {}, {}, {}, {}",
                num(*magnitude),
                num(direction[0]),
                num(direction[1]),
                num(direction[2])
            )?;
        }
        w!(text)?;
    }

    if !loads.cload.is_empty() {
        w!(text, "*CLOAD")?;
        for (node, dof, value) in &loads.cload {
            w!(text, "{}, {dof}, {}", node, num(*value))?;
        }
        w!(text)?;
    }

    w!(text, "*NODE FILE")?;
    w!(text, "U")?;
    w!(text, "*EL FILE")?;
    w!(text, "S")?;
    w!(text, "*NODE PRINT, NSET=Nall")?;
    w!(text, "U")?;
    w!(text, "*EL PRINT, ELSET=Eall")?;
    w!(text, "S")?;
    for support in supports {
        w!(text, "*NODE PRINT, NSET={}", support.name)?;
        w!(text, "RF")?;
    }
    w!(text, "*END STEP")?;
    Ok(())
}

// ---------------------------------------------------------------------------
// planners
// ---------------------------------------------------------------------------

/// One support BC's node set and the DOFs its `*BOUNDARY` lines prescribe.
struct SupportNset {
    /// Sanitized, unique ccx set name (from the BC's group name).
    name: String,
    /// 1-based node ids of the group, sorted.
    nodes: Vec<u32>,
    /// `true` for `fixed` (all 3 DOFs), `false` for `pinned`.
    fixed: bool,
    /// 1-based DOF numbers (1 = x, 2 = y, 3 = z) for `pinned` BCs.
    dofs: Vec<u8>,
    /// Zero-based case index of the BC (for comments).
    bc: usize,
    /// Original group name (for comments).
    group: String,
    /// `bc.type_name()` (for comments).
    kind: &'static str,
}

/// One material assignment's element set and `*MATERIAL` section.
struct MaterialSet {
    /// Zero-based index into `ElementMaterials::materials`.
    index: usize,
    /// Sanitized, unique ccx material name (`*MATERIAL, NAME=`).
    material_name: String,
    /// Sanitized, unique ccx element-set name (the assignment's tets).
    elset_name: String,
    /// 1-based element ids owned by this assignment, sorted.
    elements: Vec<u32>,
    /// Sanitized `*ORIENTATION` name, when the assignment carries one that
    /// the deck must reference (`*SOLID SECTION, ORIENTATION=`).
    orientation_name: Option<String>,
}

/// Everything about the loads the deck needs, gathered up front.
struct LoadPlan {
    /// `(element 1-based, ccx face 1..=4, pressure [Pa])` per pressure load.
    pressure: Vec<(u32, u8, f64)>,
    /// `(magnitude, unit direction)` per gravity load.
    gravity: Vec<(f64, Vec3)>,
    /// `(1-based node, 1-based DOF, force [N])` entries of all force loads.
    cload: Vec<(u32, u8, f64)>,
    /// Case positions of skipped `remote` loads (for the deck comments).
    remote: Vec<usize>,
}

/// Resolves a named group, mapping
/// [`fema_core::groups::GroupError::Unknown`] (the only error
/// `ResolvedGroups::get` raises after a successful resolution).
fn group_of<'a>(
    input: &'a FemInput<'_>,
    name: &str,
    path: &str,
) -> Result<&'a fema_core::groups::ResolvedGroup, CalculixError> {
    input.groups.get(name).map_err(|e| match e {
        fema_core::groups::GroupError::Unknown { name, suggestion } => {
            CalculixError::UnknownGroup {
                path: path.to_owned(),
                name,
                suggestion,
            }
        }
        other => CalculixError::InvalidCase {
            path: path.to_owned(),
            reason: other.to_string(),
        },
    })
}

/// Maps a structural error from the reused `fema_structural` helpers onto the
/// export error type. Unknown groups are already rejected with proper case
/// paths before these helpers run, so their own `load[i]`-carrying messages
/// stay intact inside `reason`.
fn structural_error(err: StructuralError) -> CalculixError {
    CalculixError::InvalidCase {
        path: "load (force export)".to_owned(),
        reason: err.to_string(),
    }
}

/// Rejects a face-group load (pressure) whose group selects no faces.
fn require_faces(
    input: &FemInput<'_>,
    name: &str,
    path: &str,
    count: usize,
) -> Result<(), CalculixError> {
    if count == 0 {
        let resolved = group_of(input, name, path)?;
        let hint = if resolved.tets.is_empty() && resolved.tris.is_empty() {
            " (the group is empty in the mesh)"
        } else {
            " (the group selects no such entities)"
        };
        return Err(CalculixError::InvalidCase {
            path: path.to_owned(),
            reason: format!("group '{name}' has no faces for the pressure load{hint}"),
        });
    }
    Ok(())
}

/// Builds the support node sets (contracts §10 semantics, mirroring
/// `fema_structural::build_supports`: `fixed` = all 3 components, `pinned` =
/// the listed components; non-structural BCs are skipped). `used` is the
/// shared set-name registry (see `inp_text`).
fn support_plan(
    input: &FemInput<'_>,
    used: &mut BTreeSet<String>,
) -> Result<Vec<SupportNset>, CalculixError> {
    let mut supports = Vec::new();
    for (i, bc) in input.case.bcs.iter().enumerate() {
        let (group, kind, components): (&str, &'static str, &[Dof]) = match bc {
            BcSpec::Fixed { group } => (group, "fixed", &[Dof::X, Dof::Y, Dof::Z]),
            BcSpec::Pinned { group, dofs } => (group, "pinned", dofs),
            _ => {
                tracing::debug!(
                    bc = i,
                    kind = bc.type_name(),
                    "non-structural bc skipped by the CalculiX export"
                );
                continue;
            }
        };
        let resolved = group_of(input, group, &format!("bc[{i}].group"))?;
        if resolved.nodes.is_empty() {
            return Err(CalculixError::InvalidCase {
                path: format!("bc[{i}].group"),
                reason: format!(
                    "group '{group}' resolves to no nodes; a support needs nodes \
                     (add faces, edges, vertices or volumes to the group definition)"
                ),
            });
        }
        supports.push(SupportNset {
            name: unique_name(group, used),
            nodes: resolved.nodes.iter().map(|&n| n + 1).collect(),
            fixed: matches!(bc, BcSpec::Fixed { .. }),
            dofs: components.iter().map(|d| dof_number(*d)).collect(),
            bc: i,
            group: group.to_owned(),
            kind,
        });
    }
    Ok(supports)
}

/// Maps a case-file DOF selector to its 1-based ccx DOF number (1 = x,
/// 2 = y, 3 = z).
fn dof_number(component: Dof) -> u8 {
    match component {
        Dof::X => 1,
        Dof::Y => 2,
        Dof::Z => 3,
    }
}

/// Builds the material element sets: one `*ELSET` (and later one `*SOLID
/// SECTION`) per case material assignment that owns at least one tet.
/// `used_set_names` is the shared NSET/ELSET registry (see `inp_text`);
/// material and orientation names use their own `used_materials` namespace.
fn material_plan(
    input: &FemInput<'_>,
    used_set_names: &mut BTreeSet<String>,
) -> Result<Vec<MaterialSet>, CalculixError> {
    if input.materials.materials.is_empty() {
        return Err(CalculixError::InvalidCase {
            path: "mesh".to_owned(),
            reason: "no materials resolved; a structural model needs at least one".to_owned(),
        });
    }
    let mut used_materials: BTreeSet<String> = BTreeSet::new();
    let mut plan = Vec::new();
    for (m, resolved) in input.materials.materials.iter().enumerate() {
        let elements: Vec<u32> = input
            .materials
            .tet_material
            .iter()
            .enumerate()
            .filter(|&(_, &mat)| mat as usize == m)
            .map(|(e, _)| e as u32 + 1)
            .collect();
        if elements.is_empty() {
            continue; // commented out in the deck by write_materials
        }
        let orientation_name = match (&resolved.material.elastic, resolved.orientation) {
            (Some(Elastic::Orthotropic { .. }), Some(orientation)) => {
                // Rows of `rotation()` are the local axes in global
                // coordinates; the ccx/Abaqus *ORIENTATION data line wants
                // the local x-axis point and a point in the local x–y
                // plane.
                let rot = orientation
                    .rotation()
                    .map_err(|e| CalculixError::InvalidCase {
                        path: format!("material[{m}].orientation"),
                        reason: e.to_string(),
                    })?;
                if !rot.iter().flatten().all(|v| v.is_finite()) {
                    return Err(CalculixError::InvalidCase {
                        path: format!("material[{m}].orientation"),
                        reason: "orientation axes must be finite".to_owned(),
                    });
                }
                Some(unique_name(
                    &format!("{}_orientation", resolved.material.name),
                    &mut used_materials,
                ))
            }
            _ => None,
        };
        plan.push(MaterialSet {
            index: m,
            material_name: unique_name(&resolved.material.name, &mut used_materials),
            elset_name: unique_name(&resolved.material.name, used_set_names),
            elements,
            orientation_name,
        });
    }
    Ok(plan)
}

/// Gathers everything the step needs from the case's loads.
fn load_plan(input: &FemInput<'_>) -> Result<LoadPlan, CalculixError> {
    let mesh = input.mesh;
    let mut pressure = Vec::new();
    let mut claimed_faces: BTreeMap<(u32, u8), usize> = BTreeMap::new();
    let mut gravity = Vec::new();
    let mut has_force = false;
    let mut remote = Vec::new();

    for (i, load) in input.case.loads.iter().enumerate() {
        match load {
            LoadSpec::Pressure { group, value } => {
                let path = format!("load[{i}].group");
                let resolved = group_of(input, group, &path)?;
                require_faces(input, group, &path, resolved.tris.len())?;
                req_finite(*value, &format!("load[{i}].value"))?;
                if mesh.tri_parent.len() != mesh.tris.len() {
                    return Err(CalculixError::InvalidCase {
                        path: "mesh".to_owned(),
                        reason: "boundary faces are not linked to their parent \
                                 tetrahedra (run Mesh::normalize/link_boundary)"
                            .to_owned(),
                    });
                }
                let mut load_faces: BTreeSet<(u32, u8)> = BTreeSet::new();
                for &tri in &resolved.tris {
                    let parent = mesh.tri_parent[tri as usize];
                    let face = parent.local_face + 1; // ccx S# = local face + 1
                    let key = (parent.tet + 1, face);
                    // Two Tri6s of the same tetrahedron face (a CAD face
                    // split into two boundary triangles) coalesce into one
                    // line; a *second load* on the same face is the error.
                    if load_faces.insert(key) {
                        if let Some(previous) = claimed_faces.insert(key, i) {
                            return Err(CalculixError::InvalidCase {
                                path: format!("load[{i}].group"),
                                reason: format!(
                                    "pressure loads {previous} and {i} target the element \
                                     face ({}, P{face}); ccx *DLOAD lines within a step \
                                     replace each other instead of adding, so merge the \
                                     pressure loads into one (v1)",
                                    key.0
                                ),
                            });
                        }
                        pressure.push((key.0, face, *value));
                    }
                }
            }
            LoadSpec::Gravity { vector } => {
                req_finite_vec(*vector, &format!("load[{i}].vector"))?;
                let magnitude = norm(*vector);
                if magnitude <= 0.0 {
                    return Err(CalculixError::InvalidCase {
                        path: format!("load[{i}].vector"),
                        reason: "the gravity acceleration must be non-zero (ccx GRAV \
                                 exports a magnitude and a unit direction)"
                            .to_owned(),
                    });
                }
                // Every material owning tets needs a density for GRAV.
                for (m, resolved) in input.materials.materials.iter().enumerate() {
                    if resolved.material.density.is_none()
                        && input
                            .materials
                            .tet_material
                            .iter()
                            .any(|&mat| mat as usize == m)
                    {
                        return Err(CalculixError::InvalidCase {
                            path: format!("material[{m}].density"),
                            reason: format!(
                                "material '{}' has no density, which the ccx GRAV \
                                 gravity export needs",
                                resolved.material.name
                            ),
                        });
                    }
                }
                gravity.push((magnitude, scale(*vector, 1.0 / magnitude)));
            }
            LoadSpec::Force { group, vector } => {
                req_finite_vec(*vector, &format!("load[{i}].vector"))?;
                group_of(input, group, &format!("load[{i}].group"))?;
                has_force = true;
            }
            LoadSpec::Remote { group, .. } => {
                tracing::warn!(
                    load = i,
                    group = %group,
                    "remote load skipped by the CalculiX export (ccx has no direct \
                     RBE3; equivalent loads could differ)"
                );
                remote.push(i);
            }
            // Thermal loads belong to the thermal solver (Elmer export).
            LoadSpec::VolumeHeat { .. } | LoadSpec::SurfaceHeat { .. } => {}
        }
    }

    let cload = if has_force {
        force_cloads(input)?
    } else {
        Vec::new()
    };

    Ok(LoadPlan {
        pressure,
        gravity,
        cload,
        remote,
    })
}

/// Per-node `*CLOAD` entries of the case's `force` loads (module docs):
/// `load_vector` on a case copy in which every non-force load became an inert
/// thermal dummy (skipped by `load_vector`, original load positions kept).
fn force_cloads(input: &FemInput<'_>) -> Result<Vec<(u32, u8, f64)>, CalculixError> {
    let mut filtered = input.case.clone();
    for load in &mut filtered.loads {
        if !matches!(load, LoadSpec::Force { .. }) {
            let group = load.group().unwrap_or("fema_skipped_load").to_owned();
            *load = LoadSpec::VolumeHeat {
                group,
                power_density: 0.0,
            };
        }
    }
    let filtered_input = FemInput::new(&filtered, input.mesh, input.groups, input.materials);
    let model = build_model(&filtered_input, false).map_err(structural_error)?;
    let f = load_vector(&filtered_input, &model).map_err(structural_error)?;

    // The filtered case has no remote loads, so the vector holds exactly 3
    // entries per node (anything else would be a virtual DOF whose force has
    // no representation in the deck).
    let (per_node, tail) = f.as_chunks::<3>();
    if !tail.is_empty() {
        return Err(CalculixError::InvalidCase {
            path: "load (force export)".to_owned(),
            reason: format!(
                "the load vector has {} virtual-DOF entries, but remote loads \
                 are not exported (v1)",
                tail.len()
            ),
        });
    }

    // Drop floating-point dust below 1e-12 of the largest nodal force: the
    // consistent Tri6 distribution gives the straight-face corner nodes
    // analytically-zero loads that come out as ~1e-14·F rounding noise.
    let scale = per_node
        .iter()
        .flat_map(|components| components.iter())
        .fold(0.0_f64, |m, v| m.max(v.abs()));
    let dust = 1.0e-12 * scale;

    let mut entries = Vec::new();
    for (node, components) in per_node.iter().enumerate() {
        for (c, &value) in components.iter().enumerate() {
            if value.abs() > dust {
                entries.push((node as u32 + 1, c as u8 + 1, value));
            }
        }
    }
    Ok(entries)
}

// ---------------------------------------------------------------------------
// small helpers
// ---------------------------------------------------------------------------

/// Writes `<a, b, ...>` lines with [`SET_IDS_PER_LINE`] ids each; every line
/// but the last carries a trailing comma (Abaqus continuation style).
fn write_id_block(ids: &[u32], text: &mut String) -> Result<(), CalculixError> {
    let chunks: Vec<&[u32]> = ids.chunks(SET_IDS_PER_LINE).collect();
    for (i, chunk) in chunks.iter().enumerate() {
        let line = chunk
            .iter()
            .map(|v| v.to_string())
            .collect::<Vec<_>>()
            .join(", ");
        if i + 1 < chunks.len() {
            w!(text, "{line},")?;
        } else {
            w!(text, "{line}")?;
        }
    }
    Ok(())
}

/// Formats a float for the deck: shortest round-trip representation, always
/// with a decimal point or exponent (`7850.0`, not `7850`). Fortran
/// list-directed input (what ccx uses) accepts the `e` exponent notation.
fn num(v: f64) -> String {
    format!("{v:?}")
}

/// Rejects non-finite physical values with a case-path tag.
fn req_finite(v: f64, path: &str) -> Result<(), CalculixError> {
    if !v.is_finite() {
        return Err(CalculixError::InvalidCase {
            path: path.to_owned(),
            reason: "value must be finite".to_owned(),
        });
    }
    Ok(())
}

/// [`req_finite`] for all three components of a vector.
fn req_finite_vec(v: Vec3, path: &str) -> Result<(), CalculixError> {
    for (axis, value) in v.iter().enumerate() {
        req_finite(*value, &format!("{path}[{axis}]"))?;
    }
    Ok(())
}

/// Maps a group/material name to a valid ccx set/material name: every
/// character outside `[A-Za-z0-9_]` becomes `_` (the same shape as
/// `fema_cfd`'s solid-name sanitization), a leading digit or an empty result
/// gets an `f` prefix (ccx/Abaqus set names must start with a letter), and
/// collisions get a `_2`, `_3`, ... suffix so every emitted name is unique
/// within the namespace its caller passes: `*NSET` and `*ELSET` names share
/// one registry (see `inp_text`), `*MATERIAL`/`*ORIENTATION` names another.
fn unique_name(name: &str, used: &mut BTreeSet<String>) -> String {
    let mut cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty()
        || !cleaned
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_alphabetic())
    {
        cleaned.insert(0, 'f');
    }
    let mut candidate = cleaned.clone();
    let mut n = 1;
    while used.contains(&candidate) {
        n += 1;
        candidate = format!("{cleaned}_{n}");
    }
    used.insert(candidate.clone());
    candidate
}

// ---------------------------------------------------------------------------
// runner & .dat parser (task M2-20)
// ---------------------------------------------------------------------------

/// Last ccx stderr lines kept for [`CalculixError::Input`].
const STDERR_TAIL_LINES: usize = 50;

/// Result of a [`run_calculix`] run, parsed from the ccx `.dat` file.
#[derive(Debug, Clone, PartialEq)]
pub struct CalculixResult {
    /// Nodal displacement [m] (`[ux, uy, uz]`) for node ids `1..=n`, indexed
    /// by `node_id - 1` (parallel to the exported mesh node order).
    pub displacement: Vec<Vec3>,
    /// Stress tensor [Pa] at each integration point, in the raw order ccx
    /// printed (element order, integration points 1..=4 within each C3D10),
    /// in fema Voigt order `[xx, yy, zz, xy, yz, xz]`.
    pub stress_gp: Vec<[f64; 6]>,
    /// 1-based element id of the matching row of [`Self::stress_gp`] (same
    /// length and order).
    pub gp_elems: Vec<u32>,
}

/// Runs `ccx <job>` (where `<job>` is the stem of `inp`) in the directory of
/// `inp`, then parses the displacement and integration-point stress blocks
/// written to `<job>.dat`.
///
/// The process is launched through `fema_core::process::run_streaming` with
/// the `Tool::CalculiX` path from `ctx.tools` (contracts §7), streams the
/// solver output as log events, appends it to `<job>.ccx.log`, and runs under
/// the `Stage::Solve` stage. `inp` must be the deck written by [`write_inp`]
/// (or an equivalent deck with `*NODE PRINT, NSET=Nall` / `U` and
/// `*EL PRINT, ELSET=...` / `S` requests); the file stem is passed to ccx.
///
/// # Errors
/// * [`CalculixError::InvalidCase`] when `inp` does not exist or has no
///   usable file stem.
/// * [`CalculixError::Tool`] when ccx is not installed/configured.
/// * [`CalculixError::Input`] when ccx exits with code 201 (input error),
///   carrying the stderr output.
/// * [`CalculixError::Process`] for spawn failures, cancellation, and other
///   non-zero exit codes.
/// * [`CalculixError::MissingOutput`] when ccx succeeds but writes no
///   `<job>.dat` (a stale `.dat` from an earlier run is removed first).
/// * [`CalculixError::RemoveOutput`] when a stale `<job>.dat` cannot be
///   removed.
/// * [`CalculixError::Read`] / [`CalculixError::DatParse`] when the `.dat`
///   file cannot be read or does not contain parseable displacement/stress
///   blocks.
pub fn run_calculix(inp: &Path, ctx: &RunContext) -> Result<CalculixResult, CalculixError> {
    ctx.stage(Stage::Solve, || run_calculix_inner(inp, ctx))
}

/// Body of [`run_calculix`] (the stage wrapper stays tiny).
fn run_calculix_inner(inp: &Path, ctx: &RunContext) -> Result<CalculixResult, CalculixError> {
    if !inp.is_file() {
        return Err(CalculixError::InvalidCase {
            path: inp.display().to_string(),
            reason: "the CalculiX input deck does not exist; write it with write_inp first"
                .to_owned(),
        });
    }
    let stem = inp
        .file_stem()
        .and_then(|stem| stem.to_str())
        .filter(|stem| !stem.is_empty())
        .ok_or_else(|| CalculixError::InvalidCase {
            path: inp.display().to_string(),
            reason: "the input deck path has no usable file stem (ccx takes the job name \
                     without the .inp extension)"
                .to_owned(),
        })?;
    let cwd: PathBuf = inp
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .map_or_else(|| PathBuf::from("."), Path::to_path_buf);
    let dat_path = cwd.join(format!("{stem}.dat"));
    let log_path = cwd.join(format!("{stem}.ccx.log"));

    let program = ctx.tools.require(Tool::CalculiX)?.to_path_buf();
    // A stale .dat from an earlier run must not be mistaken for this run's
    // output if ccx exits cleanly without writing one.
    if dat_path.exists() {
        std::fs::remove_file(&dat_path).map_err(|source| CalculixError::RemoveOutput {
            path: dat_path.display().to_string(),
            source,
        })?;
    }
    let spec = ProcessSpec {
        program,
        args: vec![stem.to_owned()],
        cwd: Some(cwd),
        env: Vec::new(),
        log_file: Some(log_path),
        source_label: "ccx".to_owned(),
    };

    ctx.progress(Stage::Solve, None, format!("running CalculiX ccx {stem}"));

    let mut stderr_tail: VecDeque<String> = VecDeque::with_capacity(STDERR_TAIL_LINES);
    let outcome = run_streaming(&spec, ctx, &mut |kind, line| {
        if kind == StreamKind::Stderr {
            if stderr_tail.len() == STDERR_TAIL_LINES {
                stderr_tail.pop_front();
            }
            stderr_tail.push_back(line.to_owned());
        }
    });
    if let Err(err) = outcome {
        return match err {
            // ccx uses exit code 201 for input errors; surface stderr (or the
            // process runner's tail, which falls back to stdout when stderr is
            // empty).
            ProcessError::Failed {
                code: Some(201),
                tail,
                ..
            } => {
                let stderr = if stderr_tail.is_empty() {
                    tail
                } else {
                    stderr_tail.into_iter().collect::<Vec<_>>().join("\n")
                };
                Err(CalculixError::Input { stderr })
            }
            other => Err(CalculixError::Process(other)),
        };
    }

    if !dat_path.is_file() {
        return Err(CalculixError::MissingOutput {
            path: dat_path.display().to_string(),
            reason: "ccx exited successfully but wrote no .dat file; check that the deck \
                     carries *NODE PRINT and *EL PRINT blocks"
                .to_owned(),
        });
    }
    let text = std::fs::read_to_string(&dat_path).map_err(|source| CalculixError::Read {
        path: dat_path.display().to_string(),
        source,
    })?;
    let result = parse_dat(&text, &dat_path)?;
    tracing::debug!(
        displacements = result.displacement.len(),
        stress_points = result.stress_gp.len(),
        "parsed CalculiX .dat output from {}",
        dat_path.display()
    );
    ctx.progress(
        Stage::Solve,
        Some(1.0),
        format!(
            "parsed {} nodal displacements and {} integration-point stresses from {}",
            result.displacement.len(),
            result.stress_gp.len(),
            dat_path.display()
        ),
    );
    Ok(result)
}

/// Error helper naming the `.dat` path.
fn dat_parse_error(path: &Path, message: impl Into<String>) -> CalculixError {
    CalculixError::DatParse {
        path: path.display().to_string(),
        message: message.into(),
    }
}

/// State of the `.dat` block currently being read.
enum DatBlock {
    /// Header not of interest (e.g. `forces (fx,fy,fz)`) or framing lines.
    Ignore,
    /// Parsing a `displacements (vx,vy,vz)` block.
    Displacement {
        /// Data token index of `vx`, `vy`, `vz` (token 0 is the node id, so
        /// these are label index + 1).
        columns: [usize; 3],
        /// 1-based node id -> displacement [m].
        entries: BTreeMap<u32, Vec3>,
    },
    /// Parsing a `stresses (elem, integ.pnt., ...)` block.
    Stress {
        /// Token indices of element id, integration-point number and stress
        /// components from the header labels.
        columns: StressColumns,
        /// Stress rows in the order printed: `(stress, element id)`.
        entries: Vec<([f64; 6], u32)>,
    },
}

/// Column positions read from a stress block header.
struct StressColumns {
    /// Data token index of the element id (`elem`).
    elem: usize,
    /// Data token index of the integration-point number (`integ.pnt.`).
    gp: usize,
    /// Data token index for each canonical Voigt slot
    /// `[xx, yy, zz, xy, yz, xz]`.
    slots: [usize; 6],
}

/// Canonical fema Voigt slot (contracts §10 order `[xx, yy, zz, xy, yz, xz]`)
/// of a ccx/Abaqus stress column label.
fn stress_slot(label: &str) -> Option<usize> {
    match label {
        "sxx" | "xx" => Some(0),
        "syy" | "yy" => Some(1),
        "szz" | "zz" => Some(2),
        "sxy" | "xy" => Some(3),
        "syz" | "yz" | "szy" => Some(4),
        "sxz" | "xz" | "szx" | "zx" => Some(5),
        _ => None,
    }
}

/// Extracts the comma-separated, lower-cased labels inside the first
/// parenthesised list of a header line.
fn header_labels(header: &str) -> Option<Vec<String>> {
    let open = header.find('(')?;
    let close = header[open + 1..].find(')')? + open + 1;
    Some(
        header[open + 1..close]
            .split(',')
            .map(|label| label.trim().to_ascii_lowercase())
            .collect(),
    )
}

/// Parses a displacement block header's `(vx,vy,vz)` column list into data
/// token indices (node id is token 0).
fn displacement_columns(
    header: &str,
    line_no: usize,
    path: &Path,
) -> Result<[usize; 3], CalculixError> {
    let labels = header_labels(header).ok_or_else(|| {
        dat_parse_error(
            path,
            format!(
                "line {line_no}: displacement header has no parenthesised column list: \"{header}\""
            ),
        )
    })?;
    let mut slots = [usize::MAX; 3];
    for (index, label) in labels.iter().enumerate() {
        let slot = match label.as_str() {
            "vx" => 0,
            "vy" => 1,
            "vz" => 2,
            other => {
                return Err(dat_parse_error(
                    path,
                    format!(
                        "line {line_no}: unsupported displacement column '{other}' in \
                         header (expected vx,vy,vz)"
                    ),
                ));
            }
        };
        if slots[slot] != usize::MAX {
            return Err(dat_parse_error(
                path,
                format!("line {line_no}: duplicate displacement column '{label}' in header"),
            ));
        }
        slots[slot] = index + 1; // token 0 is the 1-based node id
    }
    let names = ["vx", "vy", "vz"];
    for (slot, name) in names.iter().enumerate() {
        if slots[slot] == usize::MAX {
            return Err(dat_parse_error(
                path,
                format!("line {line_no}: displacement header is missing column '{name}'"),
            ));
        }
    }
    Ok(slots)
}

/// Parses a stress block header's `(elem, integ.pnt., sxx, ...)` column list.
fn stress_columns(
    header: &str,
    line_no: usize,
    path: &Path,
) -> Result<StressColumns, CalculixError> {
    let labels = header_labels(header).ok_or_else(|| {
        dat_parse_error(
            path,
            format!("line {line_no}: stress header has no parenthesised column list: \"{header}\""),
        )
    })?;
    let mut elem = None;
    let mut gp = None;
    let mut slots = [usize::MAX; 6];
    for (index, label) in labels.iter().enumerate() {
        if label.starts_with("elem") {
            if elem.replace(index).is_some() {
                return Err(dat_parse_error(
                    path,
                    format!("line {line_no}: duplicate element column '{label}' in stress header"),
                ));
            }
        } else if label.starts_with("integ") || label == "gp" {
            if gp.replace(index).is_some() {
                return Err(dat_parse_error(
                    path,
                    format!(
                        "line {line_no}: duplicate integration-point column '{label}' in \
                         stress header"
                    ),
                ));
            }
        } else if let Some(slot) = stress_slot(label) {
            if slots[slot] != usize::MAX {
                return Err(dat_parse_error(
                    path,
                    format!("line {line_no}: duplicate stress column '{label}' in header"),
                ));
            }
            slots[slot] = index;
        } else {
            return Err(dat_parse_error(
                path,
                format!(
                    "line {line_no}: unknown stress column label '{label}' in header \
                     (expected elem, integ.pnt. and sxx/syy/szz/sxy/sxz/syz)"
                ),
            ));
        }
    }
    let elem = elem.ok_or_else(|| {
        dat_parse_error(
            path,
            format!("line {line_no}: stress header is missing the 'elem' column"),
        )
    })?;
    let gp = gp.ok_or_else(|| {
        dat_parse_error(
            path,
            format!("line {line_no}: stress header is missing the 'integ.pnt.' column"),
        )
    })?;
    let names = ["sxx", "syy", "szz", "sxy", "syz", "sxz"];
    for (slot, name) in names.iter().enumerate() {
        if slots[slot] == usize::MAX {
            return Err(dat_parse_error(
                path,
                format!("line {line_no}: stress header is missing column '{name}'"),
            ));
        }
    }
    Ok(StressColumns { elem, gp, slots })
}

/// Closes the current block, keeping its rows as the latest block of that
/// kind (a later increment/step replaces an earlier one).
fn close_dat_block(
    block: &mut DatBlock,
    last_disp: &mut Option<BTreeMap<u32, Vec3>>,
    last_stress: &mut Option<(Vec<[f64; 6]>, Vec<u32>)>,
) {
    match std::mem::replace(block, DatBlock::Ignore) {
        DatBlock::Ignore => {}
        DatBlock::Displacement { entries, .. } => *last_disp = Some(entries),
        DatBlock::Stress { entries, .. } => {
            let (stresses, elems): (Vec<[f64; 6]>, Vec<u32>) = entries.into_iter().unzip();
            *last_stress = Some((stresses, elems));
        }
    }
}

/// Parses one finite floating-point token, naming the line on failure.
fn parse_dat_float(
    token: &str,
    line_no: usize,
    path: &Path,
    what: &str,
) -> Result<f64, CalculixError> {
    let value = token.parse::<f64>().map_err(|e| {
        dat_parse_error(
            path,
            format!("line {line_no}: {what} '{token}' is not a number: {e}"),
        )
    })?;
    if !value.is_finite() {
        return Err(dat_parse_error(
            path,
            format!("line {line_no}: {what} '{token}' is not finite"),
        ));
    }
    Ok(value)
}

/// Parses one unsigned-integer token, naming the line on failure.
fn parse_dat_id(
    token: &str,
    line_no: usize,
    path: &Path,
    what: &str,
) -> Result<u32, CalculixError> {
    token.parse::<u32>().map_err(|e| {
        dat_parse_error(
            path,
            format!("line {line_no}: {what} '{token}' is not a positive integer: {e}"),
        )
    })
}

/// Parses ccx `.dat` text into a [`CalculixResult`].
///
/// Blocks are recognised by header keywords (`displacements`, `stresses`,
/// other `... for set ... and time ...` headers are ignored); columns are
/// mapped by the header labels. Blank lines and framing lines (`S T E P`,
/// `INCREMENT`) are skipped. If multiple blocks of one kind appear (multiple
/// increments), the last one wins.
fn parse_dat(text: &str, path: &Path) -> Result<CalculixResult, CalculixError> {
    let mut block = DatBlock::Ignore;
    let mut last_disp: Option<BTreeMap<u32, Vec3>> = None;
    let mut last_stress: Option<(Vec<[f64; 6]>, Vec<u32>)> = None;

    for (line_index, raw) in text.lines().enumerate() {
        let line_no = line_index + 1;
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            continue;
        }
        let lower = trimmed.to_ascii_lowercase();

        // Block header line: all ccx print blocks end with
        // " for set <NAME> and time <TIME>".
        if lower.contains(" for set ") && lower.contains(" and time ") {
            close_dat_block(&mut block, &mut last_disp, &mut last_stress);
            if lower.starts_with("displacements") {
                let columns = displacement_columns(trimmed, line_no, path)?;
                block = DatBlock::Displacement {
                    columns,
                    entries: BTreeMap::new(),
                };
            } else if lower.starts_with("stresses") {
                let columns = stress_columns(trimmed, line_no, path)?;
                block = DatBlock::Stress {
                    columns,
                    entries: Vec::new(),
                };
            } else {
                block = DatBlock::Ignore;
            }
            continue;
        }

        // Ignore non-data lines (framing like "S T E P 1" or "INCREMENT 1"),
        // closing an active block so following text is not misread as data.
        let tokens: Vec<&str> = trimmed.split_whitespace().collect();
        let is_data = match &block {
            DatBlock::Ignore => false,
            DatBlock::Displacement { .. } => tokens
                .first()
                .and_then(|token| token.parse::<u32>().ok())
                .is_some(),
            DatBlock::Stress { columns, .. } => tokens
                .get(columns.elem)
                .and_then(|token| token.parse::<u32>().ok())
                .is_some(),
        };
        if !is_data {
            close_dat_block(&mut block, &mut last_disp, &mut last_stress);
            continue;
        }

        match &mut block {
            DatBlock::Ignore => {}
            DatBlock::Displacement { columns, entries } => {
                let node_id = parse_dat_id(tokens[0], line_no, path, "node id")?;
                if node_id == 0 {
                    return Err(dat_parse_error(
                        path,
                        format!("line {line_no}: node ids are 1-based, got 0"),
                    ));
                }
                let mut values = [0.0_f64; 3];
                for (axis, &column) in columns.iter().enumerate() {
                    let token = tokens.get(column).ok_or_else(|| {
                        dat_parse_error(
                            path,
                            format!(
                                "line {line_no}: displacement row has {} columns, expected at \
                                 least {} (node id plus vx, vy, vz)",
                                tokens.len(),
                                column + 1
                            ),
                        )
                    })?;
                    values[axis] = parse_dat_float(token, line_no, path, "displacement component")?;
                }
                if entries.insert(node_id, values).is_some() {
                    return Err(dat_parse_error(
                        path,
                        format!("line {line_no}: duplicate displacement row for node {node_id}"),
                    ));
                }
            }
            DatBlock::Stress { columns, entries } => {
                let elem = parse_dat_id(tokens[columns.elem], line_no, path, "element id")?;
                if elem == 0 {
                    return Err(dat_parse_error(
                        path,
                        format!("line {line_no}: element ids are 1-based, got 0"),
                    ));
                }
                let gp = parse_dat_id(
                    tokens[columns.gp],
                    line_no,
                    path,
                    "integration-point number",
                )?;
                if gp == 0 {
                    return Err(dat_parse_error(
                        path,
                        format!("line {line_no}: integration-point numbers are 1-based, got 0"),
                    ));
                }
                let mut stress = [0.0_f64; 6];
                for (slot, &column) in columns.slots.iter().enumerate() {
                    let token = tokens.get(column).ok_or_else(|| {
                        dat_parse_error(
                            path,
                            format!(
                                "line {line_no}: stress row has {} columns, expected at least \
                                 {} for the header columns",
                                tokens.len(),
                                column + 1
                            ),
                        )
                    })?;
                    stress[slot] = parse_dat_float(token, line_no, path, "stress component")?;
                }
                entries.push((stress, elem));
            }
        }
    }
    close_dat_block(&mut block, &mut last_disp, &mut last_stress);

    let disp_entries = last_disp.ok_or_else(|| {
        dat_parse_error(
            path,
            "no displacement block found (expected 'displacements (vx,vy,vz) for set ...'; \
             the deck needs *NODE PRINT, NSET=Nall / U)"
                .to_owned(),
        )
    })?;
    if disp_entries.is_empty() {
        return Err(dat_parse_error(
            path,
            "the displacement block has no data rows".to_owned(),
        ));
    }
    let max_id = disp_entries
        .keys()
        .next_back()
        .copied()
        .ok_or_else(|| dat_parse_error(path, "the displacement block has no nodes"))?;
    let mut displacement: Vec<Vec3> = Vec::with_capacity(max_id as usize);
    for node_id in 1..=max_id {
        let value = disp_entries.get(&node_id).copied().ok_or_else(|| {
            dat_parse_error(
                path,
                format!(
                    "displacement block is missing node {node_id}; expected contiguous node \
                     ids 1..={max_id} (NSET=Nall covers every node)"
                ),
            )
        })?;
        displacement.push(value);
    }

    let (stress_gp, gp_elems) = last_stress.ok_or_else(|| {
        dat_parse_error(
            path,
            "no stress block found (expected 'stresses (elem, integ.pnt., ...) for set ...'; \
             the deck needs *EL PRINT, ELSET=... / S)"
                .to_owned(),
        )
    })?;
    if stress_gp.is_empty() {
        return Err(dat_parse_error(
            path,
            "the stress block has no data rows".to_owned(),
        ));
    }

    Ok(CalculixResult {
        displacement,
        stress_gp,
        gp_elems,
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::assign::ElementMaterials;
    use fema_core::case::{Case, Coupling, MaterialAssignment};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, ResolvedGroups, resolve_groups};
    use fema_core::ids::EntityTag;
    use fema_core::material::{ElasticModel, MaterialLibrary, MaterialRecord};
    use fema_core::mesh::Mesh;
    use fema_core::topology::{TET10_EDGES, TET10_FACES};
    use fema_testkit::box_mesh::{self, BoxMeshSpec, face};
    use fema_testkit::cases::{face_group, steel, structural_case, volume_group};

    use super::*;

    /// Groups of a unit box: clamp = x-min, pins = z-min, tip = x-max,
    /// body = the volume.
    fn box_groups() -> BTreeMap<String, GroupDef> {
        let grp = |tags: &[EntityTag]| face_group(tags);
        BTreeMap::from([
            ("clamp".to_owned(), grp(&[face::XMIN])),
            ("pins".to_owned(), grp(&[face::ZMIN])),
            ("tip".to_owned(), grp(&[face::XMAX])),
            ("body".to_owned(), volume_group(&[1])),
        ])
    }

    /// Structural box case exercising all three load kinds and both support
    /// kinds on a 2×1×1-cell unit box (45 nodes, 12 tets, 20 boundary tris).
    fn box_case() -> Case {
        structural_case(
            "ccx_box",
            box_groups(),
            vec![steel(vec![])],
            vec![
                BcSpec::Fixed {
                    group: "clamp".to_owned(),
                },
                BcSpec::Pinned {
                    group: "pins".to_owned(),
                    dofs: vec![Dof::Z],
                },
            ],
            vec![
                LoadSpec::Force {
                    group: "tip".to_owned(),
                    vector: [1000.0, 0.0, 2000.0],
                },
                LoadSpec::Pressure {
                    group: "tip".to_owned(),
                    value: 100000.0,
                },
                LoadSpec::Gravity {
                    vector: [0.0, 0.0, -9.80665],
                },
            ],
        )
    }

    /// Case + mesh + resolved groups/materials, kept alive together so a
    /// [`FemInput`] can borrow from all of them.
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
                    .expect("inline materials must resolve");
            Self {
                case,
                mesh,
                groups,
                materials,
            }
        }

        /// [`FemInput`] over a defensively empty material table (used for
        /// cases the analysis-kind check rejects before any material access).
        fn input_without_materials(case: Case, mesh: Mesh) -> FemInput<'static> {
            let case = Box::leak(Box::new(case));
            let mesh = Box::leak(Box::new(mesh));
            let groups = Box::leak(Box::new(
                resolve_groups(mesh, &case.groups).expect("groups must resolve"),
            ));
            let materials = Box::leak(Box::new(ElementMaterials::default()));
            FemInput::new(case, mesh, groups, materials)
        }

        fn input(&self) -> FemInput<'_> {
            FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
        }
    }

    fn box_input() -> (Case, Mesh) {
        (
            box_case(),
            box_mesh::box_mesh(&BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
                divisions: [2, 1, 1],
            }),
        )
    }

    fn unit_box() -> Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        })
    }

    const BOX_NODES: usize = 45;
    const BOX_TETS: usize = 12;

    /// Counts the data lines between two keyword headers of the deck (blank
    /// lines and comments are skipped, so `starts` and `ends` may name any
    /// keywords that bracket the section).
    fn count_section(deck: &str, starts: &str, ends: &str) -> usize {
        let mut lines = deck.lines().skip_while(|l| !l.starts_with(starts));
        assert!(
            lines.next().is_some(),
            "deck has no section starting with {starts}"
        );
        lines
            .take_while(|l| !l.starts_with(ends))
            .filter(|l| !l.trim().is_empty() && !l.starts_with("**"))
            .count()
    }

    #[test]
    fn deck_snapshot() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("box deck must render");
        insta::assert_snapshot!(deck);
    }

    #[test]
    fn deck_counts_match_the_mesh() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");
        assert_eq!(
            count_section(&deck, "*NODE", "*ELEMENT"),
            BOX_NODES,
            "*NODE data lines"
        );
        assert_eq!(
            count_section(&deck, "*ELEMENT", "*NSET"),
            BOX_TETS,
            "*ELEMENT data lines"
        );
    }

    /// The `*DLOAD` pressure lines must pair every group tri with the
    /// `P<local_face + 1>` of its `tri_parent` element — the S# mapping.
    /// Tri6s of the same tetrahedron face coalesce into one line.
    #[test]
    fn pressure_dload_lines_match_tri_parent_faces() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let input = fixture.input();
        let deck = inp_text(&input).expect("deck");

        let tip = input.groups.get("tip").expect("tip group");
        let mut expected: Vec<String> = tip
            .tris
            .iter()
            .map(|&tri| {
                let parent = input.mesh.tri_parent[tri as usize];
                format!("{}, P{}, 100000.0", parent.tet + 1, parent.local_face + 1)
            })
            .collect();
        expected.sort();
        expected.dedup();

        let dload = deck
            .split("*DLOAD")
            .nth(1)
            .expect("*DLOAD section")
            .split("*CLOAD")
            .next()
            .expect("up to the next load card");
        let mut found: Vec<String> = dload
            .lines()
            .filter(|l| l.contains(", P"))
            .map(str::trim)
            .map(str::to_owned)
            .collect();
        found.sort();

        assert_eq!(found, expected, "every group face got its S# line");
        assert!(!found.is_empty(), "the tip face is loaded");
    }

    #[test]
    fn gravity_exports_grav_dload() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");
        assert!(
            deck.contains("Eall, GRAV, 9.80665, 0.0, 0.0, -1.0"),
            "|a| and the normalized direction: {deck}"
        );
    }

    /// The `*CLOAD` entries are the nodal representation of the force loads:
    /// their per-component sums equal the case's total force vectors.
    #[test]
    fn cload_sums_to_the_total_force() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");

        let section = deck
            .split("*CLOAD")
            .nth(1)
            .expect("*CLOAD section")
            .split("*NODE FILE")
            .next()
            .expect("up to the output requests");
        let mut sums = [0.0f64; 3];
        for line in section.lines() {
            let tokens: Vec<&str> = line.split(',').map(str::trim).collect();
            if tokens.len() != 3 {
                continue;
            }
            let Ok(_node) = tokens[0].parse::<u32>() else {
                continue;
            };
            let Ok(dof) = tokens[1].parse::<usize>() else {
                continue;
            };
            let Ok(value) = tokens[2].parse::<f64>() else {
                continue;
            };
            sums[dof - 1] += value;
        }
        // The consistent load vector sums to the total force to quadrature
        // precision (∫ Σ N_i dA = A exactly); 1e-9 relative is far above the
        // double-precision sum of 6 quadrature points per tri.
        assert_relative_eq!(sums[0], 1000.0, max_relative = 1e-9);
        assert_relative_eq!(sums[1], 0.0, epsilon = 1e-9);
        assert_relative_eq!(sums[2], 2000.0, max_relative = 1e-9);
    }

    #[test]
    fn boundary_lines_cover_both_support_kinds() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");
        assert!(deck.contains("*BOUNDARY"));
        assert!(deck.contains("clamp, 1, 3"), "fixed: all three DOFs");
        assert!(deck.contains("pins, 3, 3"), "pinned z only");
        assert!(!deck.contains("pins, 1, 1"), "x stays free");
        assert!(!deck.contains("pins, 2, 2"), "y stays free");
    }

    #[test]
    fn remote_load_is_commented_out() {
        let (mut case, mesh) = box_input();
        case.loads.push(LoadSpec::Remote {
            group: "tip".to_owned(),
            point: [2.0, 0.0, 0.0],
            force: [0.0, 0.0, 100.0],
            moment: [0.0; 3],
            coupling: Coupling::Distributing,
        });
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck with remote load");
        assert!(
            deck.contains(
                "** load[3] (remote, group 'tip'): not exported — ccx has no direct RBE3"
            ),
            "remote loads are documented as skipped: {deck}"
        );
        // The other loads are still exported.
        assert!(deck.contains("*CLOAD"));
        assert!(deck.contains("Eall, GRAV"));
    }

    #[test]
    fn unknown_group_in_bc_and_load_names_the_case_path() {
        let mesh = unit_box();

        let mut case = box_case();
        case.bcs[0] = BcSpec::Fixed {
            group: "clam".to_owned(),
        };
        let err =
            inp_text(&Fixture::new(case, mesh.clone()).input()).expect_err("unknown bc group");
        let msg = err.to_string();
        assert!(msg.contains("bc[0].group"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'clamp'?"), "unexpected: {msg}");

        let mut case = box_case();
        case.loads[1] = LoadSpec::Pressure {
            group: "ti".to_owned(),
            value: 1.0,
        };
        let err = inp_text(&Fixture::new(case, mesh).input()).expect_err("unknown load group");
        let msg = err.to_string();
        assert!(msg.contains("load[1].group"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'tip'?"), "unexpected: {msg}");
    }

    #[test]
    fn modal_analysis_is_rejected() {
        let case = fema_testkit::cases::modal_case(
            "ccx_modal",
            box_groups(),
            vec![steel(vec![])],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
        );
        let err = inp_text(&Fixture::new(case, unit_box()).input()).expect_err("modal deck");
        assert!(matches!(err, CalculixError::Unsupported(_)), "{err:?}");
        assert!(err.to_string().contains("structural.modal"));
    }

    #[test]
    fn non_structural_analysis_is_rejected() {
        let case = fema_testkit::cases::thermal_steady_case(
            "ccx_thermal",
            box_groups(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        // The case has no materials, so the fixture borrows an empty table;
        // the analysis check rejects the deck before any material access.
        let input = Fixture::input_without_materials(case, unit_box());
        let err = inp_text(&input).expect_err("thermal deck");
        let msg = err.to_string();
        assert!(msg.contains("[case].analysis"), "unexpected: {msg}");
        assert!(msg.contains("structural.static"), "unexpected: {msg}");
    }

    /// GRAV needs a `*DENSITY` on every material owning tets.
    #[test]
    fn gravity_without_density_is_rejected() {
        let (mut case, mesh) = box_input();
        case.materials[0].properties.density = None;
        let err = inp_text(&Fixture::new(case, mesh).input()).expect_err("no density");
        let msg = err.to_string();
        assert!(msg.contains("material[0].density"), "unexpected: {msg}");
    }

    /// A force load without gravity must still export without density.
    #[test]
    fn force_without_density_exports() {
        let (mut case, mesh) = box_input();
        case.materials[0].properties.density = None;
        case.loads.pop(); // drop the gravity load
        let deck = inp_text(&Fixture::new(case, mesh).input()).expect("deck");
        assert!(deck.contains("** no density in the case file"));
        assert!(deck.contains("*CLOAD"));
        assert!(!deck.contains("GRAV"));
    }

    /// ccx *DLOAD lines within a step replace each other on the same element
    /// face, so two pressure loads on one group must be rejected.
    #[test]
    fn duplicate_pressure_faces_are_rejected() {
        let (mut case, mesh) = box_input();
        case.loads.push(LoadSpec::Pressure {
            group: "tip".to_owned(),
            value: 50000.0,
        });
        let err = inp_text(&Fixture::new(case, mesh).input()).expect_err("duplicate pressure");
        let msg = err.to_string();
        assert!(msg.contains("replace each other"), "unexpected: {msg}");
        assert!(msg.contains("load[3].group"), "unexpected: {msg}");
    }

    #[test]
    fn set_and_material_names_are_sanitized() {
        let mut groups = box_groups();
        groups.insert("top-face 2".to_owned(), face_group(&[face::YMAX]));
        let mut case = structural_case(
            "ccx_names",
            groups,
            vec![steel(vec![])],
            vec![BcSpec::Fixed {
                group: "top-face 2".to_owned(),
            }],
            Vec::new(),
        );
        case.materials[0].name = "Al 6061-T6".to_owned();
        let fixture = Fixture::new(case, unit_box());
        let deck = inp_text(&fixture.input()).expect("deck");
        assert!(deck.contains("*NSET, NSET=top_face_2"), "{deck}");
        assert!(deck.contains("*MATERIAL, NAME=Al_6061_T6"), "{deck}");
        assert!(deck.contains("*ELSET, ELSET=Al_6061_T6"), "{deck}");
        assert!(
            deck.contains("*SOLID SECTION, ELSET=Al_6061_T6, MATERIAL=Al_6061_T6"),
            "{deck}"
        );
    }

    /// Two BCs on the same group get distinct node-set names.
    #[test]
    fn duplicate_nset_names_get_suffixes() {
        let (mut case, mesh) = box_input();
        case.bcs.push(BcSpec::Pinned {
            group: "clamp".to_owned(),
            dofs: vec![Dof::Y],
        });
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");
        assert!(deck.contains("*NSET, NSET=clamp"), "{deck}");
        assert!(deck.contains("*NSET, NSET=clamp_2"), "{deck}");
    }

    /// A support group and a material sharing one name must not export the
    /// same set name: NSET and ELSET names are planned against a single
    /// shared registry (see `inp_text`), so the second user gets a `_2`
    /// suffix — safe whether ccx keeps one shared set-name namespace or two.
    #[test]
    fn group_and_material_with_one_name_get_distinct_set_names() {
        let (mut case, mesh) = box_input();
        case.materials[0].name = "clamp".to_owned();
        let fixture = Fixture::new(case, mesh);
        let deck = inp_text(&fixture.input()).expect("deck");
        assert!(deck.contains("*NSET, NSET=clamp\n"), "{deck}");
        assert!(deck.contains("*ELSET, ELSET=clamp_2\n"), "{deck}");
        assert!(!deck.contains("*ELSET, ELSET=clamp\n"), "{deck}");
    }

    /// Orthotropic materials export the Abaqus/ccx ORTHO data order
    /// (E1, E2, E3, ν12, ν13, ν23, G12, G13, G23) and an orientation card is
    /// emitted when the assignment carries one.
    #[test]
    fn orthotropic_material_exports_type_ortho_and_orientation() {
        let material = MaterialAssignment {
            name: "CFRP".to_owned(),
            groups: Vec::new(),
            orientation: Some(fema_core::material::Orientation {
                axis1: [1.0, 0.0, 0.0],
                axis2: [0.0, 0.0, 1.0],
            }),
            properties: MaterialRecord {
                model: Some(ElasticModel::Orthotropic),
                e1: Some(100.0e9),
                e2: Some(20.0e9),
                e3: Some(10.0e9),
                g12: Some(5.0e9),
                g23: Some(3.0e9),
                g13: Some(4.0e9),
                nu12: Some(0.3),
                nu23: Some(0.4),
                nu13: Some(0.2),
                ..MaterialRecord::default()
            },
        };
        let case = structural_case(
            "ccx_ortho",
            box_groups(),
            vec![material],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
            Vec::new(),
        );
        let fixture = Fixture::new(case, unit_box());
        let deck = inp_text(&fixture.input()).expect("deck");
        let expected = format!(
            "{}, {}, {}, {}, {}, {}, {}, {}, {}",
            num(100.0e9),
            num(20.0e9),
            num(10.0e9),
            num(0.3),
            num(0.2),
            num(0.4),
            num(5.0e9),
            num(4.0e9),
            num(3.0e9)
        );
        assert!(deck.contains("*ELASTIC, TYPE=ORTHO"), "{deck}");
        assert!(deck.contains(&expected), "ortho data order: {deck}");
        // e1 = (1,0,0), e2 = (0,0,1) → the *ORIENTATION data line.
        assert!(
            deck.contains("*ORIENTATION, NAME=CFRP_orientation"),
            "{deck}"
        );
        assert!(deck.contains("1.0, 0.0, 0.0, 0.0, 0.0, 1.0"), "{deck}");
        assert!(
            deck.contains(
                "*SOLID SECTION, ELSET=CFRP, MATERIAL=CFRP, ORIENTATION=CFRP_orientation"
            ),
            "{deck}"
        );
    }

    #[test]
    fn write_inp_writes_the_deck_file() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("sub").join("job.inp");
        write_inp(&fixture.input(), &path).expect("deck export");
        let written = std::fs::read_to_string(&path).expect("deck file");
        assert_eq!(written, inp_text(&fixture.input()).expect("deck"));
    }

    #[test]
    fn empty_mesh_is_rejected() {
        let (case, mut mesh) = box_input();
        // Resolve against the full mesh first (groups reference its tags),
        // then empty the mesh so `inp_text` hits the no-tetrahedra check.
        let groups = resolve_groups(&mesh, &case.groups).expect("box groups must resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline materials must resolve");
        mesh.tets.clear();
        mesh.tet_volume.clear();
        let input = FemInput::new(&case, &mesh, &groups, &materials);
        let err = inp_text(&input).expect_err("empty mesh");
        assert!(err.to_string().contains("no tetrahedra"), "{err}");
    }

    /// A hand-built single C3D10 (the gated ccx tests use the same
    /// construction): the pressure must land on the group's tri, whose
    /// `tri_parent` local face maps to ccx S1 for the reference tet.
    #[test]
    fn single_tet_pressure_targets_s1() {
        let mesh = single_tet_mesh();
        let case = single_tet_case(100000.0);
        let fixture = Fixture::new(case, mesh);
        let input = fixture.input();
        let resolved = group_of(&input, "loaded", "load[0].group").expect("loaded group");
        let tri = resolved.tris[0] as usize;
        let parent = input.mesh.tri_parent[tri];
        assert_eq!(parent.tet, 0);
        // Face 0 = corners (0,1,2) = ccx face 1 (1-2-3).
        assert_eq!(parent.local_face, 0);
        assert_eq!(TET10_FACES[0], [0, 2, 1, 6, 5, 4]);
        let deck = inp_text(&input).expect("deck");
        assert!(deck.contains("1, P1, 100000.0"), "{deck}");
    }

    /// Reference tet: corners (0,0,0), (1,0,0), (0,1,0), (0,0,1) — positively
    /// oriented, mid-side nodes at the exact edge midpoints; the loaded face
    /// (corners 0,1,2, the z = 0 plane, area 0.5 m²) is exported as a CAD
    /// face with tag 2, the four corners as vertex tag 1.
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
        // The face to pressurize (corners 0,1,2 = ccx S1) as a CAD face.
        mesh.tris.push([0, 2, 1, 6, 5, 4]);
        mesh.tri_face.push(2);
        mesh.link_boundary().expect("the tri matches tet face 0");
        mesh
    }

    fn single_tet_case(pressure: f64) -> Case {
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
                value: pressure,
            }],
        )
    }

    #[test]
    fn unique_names_are_sanitized_and_unique() {
        let mut used = BTreeSet::new();
        assert_eq!(
            unique_name("fixed_mount_holes", &mut used),
            "fixed_mount_holes"
        );
        assert_eq!(unique_name("top-face 2", &mut used), "top_face_2");
        assert_eq!(unique_name("2nd face", &mut used), "f2nd_face");
        assert_eq!(unique_name("", &mut used), "f");
        assert_eq!(unique_name("a:b", &mut used), "a_b");
        assert_eq!(unique_name("a:b", &mut used), "a_b_2");
    }

    // --------------------------------------------------------------- M2-20 ---

    /// Committed static-job fixture (format-accurate ccx `.dat`, see module
    /// docs): 45-node beam mesh, 12 C3D10 elements × 4 GPs, displacement and
    /// stress blocks plus two `forces` reaction blocks.
    const DAT_FIXTURE: &str = include_str!("../tests/fixtures/calculix_static.dat");

    #[test]
    fn static_dat_fixture_parses() {
        let path = Path::new("tests/fixtures/calculix_static.dat");
        let result = parse_dat(DAT_FIXTURE, path).expect("fixture must parse");

        // 45-node beam mesh; node ids 1..=45 indexed 0-based.
        assert_eq!(result.displacement.len(), 45);
        for (node, u) in result.displacement.iter().enumerate() {
            assert!(
                u.iter().all(|v| v.is_finite()),
                "node {} displacement is not finite: {u:?}",
                node + 1
            );
        }
        // x = 0 clamp nodes (1..=9) are zero.
        for u in &result.displacement[..9] {
            approx::assert_relative_eq!(u[0], 0.0, epsilon = 1e-12);
            approx::assert_relative_eq!(u[1], 0.0, epsilon = 1e-12);
            approx::assert_relative_eq!(u[2], 0.0, epsilon = 1e-12);
        }
        // Hand-computed Euler–Bernoulli cantilever field (module docs):
        // node 43 is (x=L, y=B, z=0) and node 45 is (x=L, y=B, z=H/2).
        // δ = P L³/(3 E I) = −9.52381e−4 m; u_x = −z·dw/dx at the top
        // fibre = +1.428571e−4 m. Fixture rounded to 7 significant digits.
        let tip_axis = result.displacement[42];
        approx::assert_relative_eq!(tip_axis[2], -9.523809523809523e-4, max_relative = 1e-6);
        approx::assert_relative_eq!(tip_axis[0], 0.0, epsilon = 1e-12);
        let tip_top = result.displacement[44];
        approx::assert_relative_eq!(tip_top[0], 1.4285714285714286e-4, max_relative = 1e-6);
        approx::assert_relative_eq!(tip_top[2], -9.523809523809523e-4, max_relative = 1e-6);

        // 12 elements × 4 integration points, raw ccx order (4 rows per
        // element, element ids 1..=12).
        assert_eq!(result.stress_gp.len(), 48);
        assert_eq!(result.gp_elems.len(), 48);
        for (index, (&elem, stress)) in result.gp_elems.iter().zip(&result.stress_gp).enumerate() {
            assert_eq!(elem as usize, index / 4 + 1, "element order at row {index}");
            assert!(
                stress.iter().all(|v| v.is_finite()),
                "row {index} stress is not finite: {stress:?}"
            );
        }

        // Fixture header prints actual ccx order sxx,syy,szz,sxy,sxz,syz;
        // the parser returns fema Voigt [xx,yy,zz,xy,yz,xz]:
        // row 1 of element 1: sxx=1.01e6, syy=-2.02e6, szz=3.07e6,
        // sxy=1.001e3, sxz=2.01e3, syz=3.1e3.
        assert_eq!(
            result.stress_gp[0],
            [1.01e6, -2.02e6, 3.07e6, 1.001e3, 3.1e3, 2.01e3]
        );
        // Last GP (g = 4) of element 12: sxx=1.204e7, syy=-2.408e7,
        // szz=4.08e6, sxy=1.2004e4, sxz=2.404e4, syz=3.64e4.
        assert_eq!(
            result.stress_gp[47],
            [1.204e7, -2.408e7, 4.08e6, 1.2004e4, 3.64e4, 2.404e4]
        );
    }

    /// Stress column labels decide the mapping (not positions), including the
    /// task-text order `sxy,syz,szx` and a shuffled header.
    #[test]
    fn stress_columns_follow_header_labels() {
        let path = Path::new("inline.dat");

        let task_order = "\
 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 2.0 3.0
         2  4.0 5.0 6.0

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,syz,szx) for set EALL and time  0.1000000E+01

         1   1  10.0 20.0 30.0 40.0 50.0 60.0
";
        let result = parse_dat(task_order, path).expect("task-order header");
        assert_eq!(result.stress_gp, vec![[10.0, 20.0, 30.0, 40.0, 50.0, 60.0]]);
        assert_eq!(result.gp_elems, vec![1]);
        assert_eq!(result.displacement, vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);

        let shuffled = "\
 stresses (elem, integ.pnt.,szx,sxy,sxx,syz,szz,syy) for set EALL and time  0.1000000E+01

         1   1  60.0 40.0 10.0 50.0 30.0 20.0

 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 2.0 3.0
";
        let result = parse_dat(shuffled, path).expect("shuffled header");
        assert_eq!(result.stress_gp, vec![[10.0, 20.0, 30.0, 40.0, 50.0, 60.0]]);
    }

    #[test]
    fn last_increment_block_wins() {
        let dat = "\
 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 1.0 1.0

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01

         1   1  1.0 1.0 1.0 1.0 1.0 1.0

                        S T E P       2

                                INCREMENT     2

 displacements (vx,vy,vz) for set NALL and time  0.2000000E+01

         1  2.0 2.0 2.0

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.2000000E+01

         1   1  2.0 2.0 2.0 2.0 2.0 2.0
";
        let result = parse_dat(dat, Path::new("inline.dat")).expect("two increments");
        assert_eq!(result.displacement, vec![[2.0, 2.0, 2.0]]);
        assert_eq!(result.stress_gp, vec![[2.0; 6]]);
    }

    #[test]
    fn missing_blocks_and_malformed_rows_are_reported() {
        let path = Path::new("broken.dat");
        let no_stress = "\
 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 2.0 3.0
";
        let err = parse_dat(no_stress, path).expect_err("no stress block");
        let msg = err.to_string();
        assert!(msg.contains("no stress block"), "unexpected: {msg}");
        assert!(msg.contains("broken.dat"), "unexpected: {msg}");

        let no_disp = "\
 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01

         1   1  1.0 2.0 3.0 4.0 5.0 6.0
";
        let err = parse_dat(no_disp, path).expect_err("no displacement block");
        assert!(
            err.to_string().contains("no displacement block"),
            "unexpected: {err}"
        );

        let short_stress = "\
 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 2.0 3.0

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01

         1   1  1.0 2.0
";
        let err = parse_dat(short_stress, path).expect_err("short stress row");
        let msg = err.to_string();
        assert!(msg.contains("line 7"), "line number: {msg}");
        assert!(msg.contains("expected at least"), "unexpected: {msg}");

        let gap = "\
 displacements (vx,vy,vz) for set NALL and time  0.1000000E+01

         1  1.0 2.0 3.0
         3  4.0 5.0 6.0

 stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) for set EALL and time  0.1000000E+01

         1   1  1.0 2.0 3.0 4.0 5.0 6.0
";
        let err = parse_dat(gap, path).expect_err("missing node 2");
        assert!(
            err.to_string().contains("missing node 2"),
            "unexpected: {err}"
        );
    }

    /// Executable stub script with fixed body.
    fn stub_calculix(script: &Path, body: &str) -> PathBuf {
        let text = format!("#!/bin/sh\n{body}\n");
        std::fs::write(script, &text).expect("write stub script");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut perm = std::fs::metadata(script)
                .expect("stub metadata")
                .permissions();
            perm.set_mode(0o755);
            std::fs::set_permissions(script, perm).expect("stub chmod");
        }
        script.to_path_buf()
    }

    /// `RunContext` with the stub configured as CalculiX.
    fn stub_calculix_ctx(program: &Path) -> RunContext {
        use fema_core::progress::{CancelToken, NullSink};
        RunContext {
            progress: std::sync::Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: fema_core::tools::ToolPaths {
                calculix: Some(program.to_path_buf()),
                ..fema_core::tools::ToolPaths::default()
            },
        }
    }

    #[test]
    fn ccx_exit_201_surfaces_stderr_as_input_error() {
        let dir = tempfile::tempdir().expect("tempdir");
        let inp = dir.path().join("job.inp");
        std::fs::write(&inp, "*NODE\n").expect("write deck");
        let script = stub_calculix(
            &dir.path().join("ccx-stub.sh"),
            "echo '*ERROR in readinput: unknown keyword' >&2\nexit 201",
        );
        let err =
            run_calculix(&inp, &stub_calculix_ctx(&script)).expect_err("input error must fail");
        match err {
            CalculixError::Input { stderr } => {
                assert!(
                    stderr.contains("*ERROR in readinput: unknown keyword"),
                    "stderr not surfaced: {stderr}"
                );
            }
            other => panic!("unexpected error: {other}"),
        }
    }

    #[test]
    fn ccx_other_nonzero_exit_is_a_process_error() {
        let dir = tempfile::tempdir().expect("tempdir");
        let inp = dir.path().join("job.inp");
        std::fs::write(&inp, "*NODE\n").expect("write deck");
        let script = stub_calculix(
            &dir.path().join("ccx-stub.sh"),
            "echo 'solver crashed' >&2\nexit 2",
        );
        let err = run_calculix(&inp, &stub_calculix_ctx(&script)).expect_err("exit 2 must fail");
        assert!(
            matches!(err, CalculixError::Process(_)),
            "unexpected: {err}"
        );
        assert!(err.to_string().contains("code Some(2)"), "{err}");
    }

    #[test]
    fn missing_dat_after_clean_exit_is_reported() {
        let dir = tempfile::tempdir().expect("tempdir");
        let inp = dir.path().join("job.inp");
        std::fs::write(&inp, "*NODE\n").expect("write deck");
        // Pre-existing output from an earlier run must not be parsed as this
        // run's result.
        std::fs::write(dir.path().join("job.dat"), DAT_FIXTURE).expect("stale dat");
        let script = stub_calculix(&dir.path().join("ccx-stub.sh"), "exit 0");
        let err = run_calculix(&inp, &stub_calculix_ctx(&script)).expect_err("missing dat");
        match err {
            CalculixError::MissingOutput { path, reason } => {
                assert!(path.ends_with("job.dat"), "{path}");
                assert!(reason.contains(".dat"), "{reason}");
            }
            other => panic!("unexpected error: {other}"),
        }
    }

    #[test]
    fn stub_ccx_run_parses_the_dat_written_next_to_the_deck() {
        let dir = tempfile::tempdir().expect("tempdir");
        let inp = dir.path().join("job.inp");
        std::fs::write(&inp, "*NODE\n").expect("write deck");
        let fixture = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests")
            .join("fixtures")
            .join("calculix_static.dat");
        let script = stub_calculix(
            &dir.path().join("ccx-stub.sh"),
            &format!("cp '{}' \"$1.dat\"", fixture.display()),
        );
        let result = run_calculix(&inp, &stub_calculix_ctx(&script)).expect("stub run must parse");
        assert_eq!(result.displacement.len(), 45);
        assert_eq!(result.stress_gp.len(), 48);
        assert_eq!(result.gp_elems.len(), 48);
        assert!(
            dir.path().join("job.ccx.log").is_file(),
            "ccx output log is written next to the deck"
        );
    }

    #[test]
    fn missing_ccx_is_reported_as_tool_error() {
        use fema_core::progress::{CancelToken, NullSink};
        let dir = tempfile::tempdir().expect("tempdir");
        let inp = dir.path().join("job.inp");
        std::fs::write(&inp, "*NODE\n").expect("write deck");
        let ctx = RunContext {
            progress: std::sync::Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: fema_core::tools::ToolPaths::default(),
        };
        let err = run_calculix(&inp, &ctx).expect_err("ccx must be required first");
        assert!(matches!(err, CalculixError::Tool(_)), "unexpected: {err}");
        assert!(err.to_string().contains("CalculiX not found"), "{err}");
    }

    #[test]
    fn missing_deck_is_an_invalid_case_error() {
        let dir = tempfile::tempdir().expect("tempdir");
        let missing = dir.path().join("nope.inp");
        let ctx = RunContext::new_silent();
        let err = run_calculix(&missing, &ctx).expect_err("missing deck");
        assert!(
            matches!(err, CalculixError::InvalidCase { .. }),
            "unexpected: {err}"
        );
        assert!(err.to_string().contains("does not exist"), "{err}");
    }
}
