//! Elmer mesh & SIF exporter — task M3-18.
//!
//! Exports a thermal [`FemInput`] as an ElmerSolver input: a mesh directory
//! ([`write_elmer_mesh`]) plus a solver input file ([`write_sif`]). Writing
//! both into the *same* directory yields a runnable Elmer case (`case.sif`
//! references the mesh via `Mesh DB "." "mesh"`).
//!
//! # Format notes (verified sources)
//!
//! Mesh format, verified against Elmer's own reader/writer
//! `fem/src/MeshIO.F90` (`ReadHeaderFile` / `WriteMeshToDisk2`,
//! ElmerCSC/elmerfem@devel, fetched 2026-11) and cross-checked against a real
//! ElmerGrid-written `mesh.header` (AltElmer/ElmerGrid `tests/serial/blocks`):
//!
//! * `mesh.header` — line 1: `<n_nodes> <n_bulk_elements> <n_boundary_elements>`;
//!   line 2: number of element types; then one line per type,
//!   `<element_code> <count>`, element codes in ascending order.
//! * `mesh.nodes` — `<id> -1 <x> <y> <z>`, 1-based ids. The second field is
//!   read but ignored by Elmer (ElmerGrid writes `-1`).
//! * `mesh.elements` — `<id> <body_id> <type> <n1> ... <nN>`, 1-based element
//!   ids. Body id = the Elmer body (one per material / volume-heat load here).
//! * `mesh.boundary` — `<id> <bc_number> <parent1> <parent2> <type> <n1> ...
//!   <nN>`; `parent1`/`parent2` are bulk element ids (`0` = no parent, the
//!   normal case for exterior surfaces). `bc_number = 0` means "no boundary
//!   condition" → Elmer's default insulated (zero-flux) boundary.
//!
//! Element type codes (verified against `fem/src/elements.def`, the file
//! Elmer loads its element definitions from — NOT the 504/506 the task text
//! guessed): **510** = 10-node tetrahedron, **306** = 6-node triangle. The
//! codes are `family × 100 + nodes` (5xx = tetrahedra, 3xx = triangles).
//!
//! Node ordering (verified from the `510`/`306` definitions in
//! `elements.def`, whose natural coordinates pin every mid-edge/mid-face
//! node): Elmer's Tet10 and Tri6 ordering is **identical** to ours
//! (contracts §2.1: "internal ordering = VTK / CalculiX / Elmer ordering";
//! note Gmsh's Tet10 differs — the last two mid-nodes are swapped, see
//! `GMSH_TET10_TO_FEMA`). No permutation is applied. Elmer's reference
//! tetrahedron has corners (0,0,0), (1,0,0), (0,1,0), (0,0,1) — the same
//! positive-orientation reference as contracts §2.1, and `Mesh::normalize()`
//! guarantees positive orientation, so no flips are needed either.
//!
//! Sign conventions (verified against `fem/src/modules/HeatSolve.F90` and the
//! Elmer Models Manual, heat-equation chapter): Elmer's flux-type heat BCs
//! take the form `−k∂T/∂n = α(T − T_ext) + ...` with `n` the *outward* normal
//! (`NormalVector(..., .TRUE.)` turns the normal outward via
//! `CheckNormalDirection`), and `Heat Flux` contributes `F = k∇T·n_out` —
//! i.e. the physical outflow is `q·n_out = −F`. **So Elmer's `Heat Flux` is
//! positive INTO the domain, exactly like our `BcSpec::HeatFlux.flux`
//! (contracts §5: "positive = INTO the body") — the value is copied as-is.**
//! Convection `−k∂T/∂n = h(T − T_ext)` and diffuse-gray radiation
//! `−k∂T/∂n = εσ(T⁴ − T_ext⁴)` (outflow when the body is hotter) likewise
//! match our §11 conventions.
//!
//! # SIF mapping
//!
//! * `Simulation` — `thermal.steady` → `Simulation Type = Steady state`;
//!   `thermal.transient` → `Simulation Type = Transient` with
//!   `Timestep Intervals` / `Timestep Sizes` from `[time]` (intervals =
//!   `end / step` rounded) and `Timestepping Method` from
//!   `TimeSpec::scheme` (`backward_euler` → `BDF`/`BDF Order = 1`,
//!   `crank_nicolson` → `Crank-Nicolson`; both are verified spellings from
//!   the Elmer manuals).
//! * Bodies — one Elmer body per material assignment (tets carry
//!   `material_index + 1`), plus one extra body per `volume_heat` load (its
//!   `Body Force` carries `Heat Source = q_v`). A `volume_heat` group must
//!   map to tets of a single material and must not overlap another
//!   `volume_heat` load (v1 limitation; see [`ElmerError::Unsupported`]).
//!   Materials with no tets, and `Body Force` sections of non-`volume_heat`
//!   loads, are omitted. Structural/CFD BCs still *own* their BC number so
//!   the `mesh.boundary` ↔ SIF numbering stays consistent, but their sections
//!   carry no thermal keys.
//! * Boundary condition numbering — BC number `i` = 1-based position in
//!   `case.bcs`, and every `surface_heat` load continues the numbering with
//!   `n_bcs + (1-based position in case.loads)`. Each boundary Tri6 gets the
//!   number of the *first* BC/load (in case order) whose group contains it;
//!   boundary faces covered by nothing get `0` (insulated). A `surface_heat`
//!   load of `power` [W] over a group of total area `A` [m²] (summed from the
//!   group's Tri6 faces, linear sub-triangles) becomes
//!   `Heat Flux = power / A`.
//! * Materials — `Heat Conductivity` as a scalar for isotropic materials, or
//!   as a 3×3 tensor `Heat Conductivity(3,3) = <9 values, row-major>` (the
//!   SIF tensor syntax used by the official Elmer course material) computed
//!   with `fema_thermal::conductivity_tensor` — i.e. material axes rotated
//!   into global coordinates for oriented orthotropic materials.
//!   `Density` and `Heat Capacity` (the keyword Elmer's `HeatSolve` reads for
//!   ρ·cₚ; the manuals' `Specific Heat` alias is *not* read by the solver)
//!   are emitted when the material provides them; they are required for the
//!   transient export and merely commented out when missing in a steady one.
//!   `Emissivity` is emitted when set (it is the fallback for `Radiation` BCs
//!   that do not carry their own emissivity).
//! * Radiation — BC key `Radiation = Diffuse Gray` with `Emissivity` and
//!   `External Temperature`. The task text's `Radiation Model = Diffuse Gray`
//!   is *not* what `HeatSolve` reads from a BC section: the solver looks up
//!   the BC keyword `Radiation` (verified in `HeatSolve.F90` and the
//!   `radiation2d_spectral` test case), so that is what we write.
//!
//! # Runner & output parsing (task M3-19)
//!
//! [`run_elmer`] executes `ElmerSolver case.sif` serially (no `mpiexec`) in
//! `case_dir` — the directory [`write_elmer_mesh`] and [`write_sif`]
//! populated — through `fema_core::process::run_streaming` (streamed
//! `ProgressEvent::Log` lines, log file, cancellation). Failures:
//!
//! * tool missing → [`ElmerError::Tool`]; spawn / non-zero exit / cancel →
//!   [`ElmerError::Process`],
//! * **any `ERROR::` line in the log fails the run even with exit code 0**
//!   (verified from real ElmerSolver logs: Elmer prints `ERROR:: <Caller>:
//!   <message>` and can still exit via `STOP 1`-style paths) →
//!   [`ElmerError::Log`] with the log tail, like fema-geometry's gmsh
//!   classifier,
//! * no usable `.vtu` output afterwards → [`ElmerError::MissingOutput`],
//! * an unreadable/mismatched output → [`ElmerError::VtuParse`].
//!
//! The SIF (written by [`write_sif`]) gains a passive `Solver 2` section that
//! requests Elmer's VTK output, verified against Elmer's own
//! `ResultOutputSolve` module and its test SIF `fem/tests/ResultOutputBCs/
//! case.sif` (ElmerCSC/elmerfem@devel, fetched 2026-11):
//!
//! * `Equation = "ResultOutput"`,
//!   `Procedure = "ResultOutputSolve" "ResultOutputSolver"` — the passive
//!   postprocessing solver; it runs via `Exec Solver = After Timestep`
//!   without being listed in a body's `Active Solvers` (the cited test SIF
//!   does exactly this),
//! * `Output File Name = "case"` + `Output Format = String "vtu"` +
//!   `Binary Output = True` — produces `case_t0001.vtu`, `case_t0002.vtu`,
//!   ... (serial: no partition suffix; the `_t<4-digit file index>` suffix is
//!   verified in `VtuFileNaming`; the file index is a save counter).
//!   Binary VTU is *appended raw*: `format="appended"` `DataArray`s over an
//!   `<AppendedData encoding="raw">` region with `UInt32 LE` byte-count
//!   block headers (see [`crate::vtu_reader`]) — NOT inline base64.
//! * `Vtu Time Collection = True` (transient only) — makes Elmer append a
//!   `case.pvd` collection whose `timestep="..."` attributes carry the
//!   physical time of each file; the keyword is verified in
//!   `VtuOutputSolver.F90` (`GetLogical 'Vtu Time Collection'`) but not yet
//!   exercised by a real run — **pending verification by the first
//!   `test-elmer` run**; if a version ignores it, the runner falls back to
//!   file-index ordering (below).
//!
//! [`ElmerResult`] carries the nodal `temperature` of the **last** output
//! step in **our exported mesh order** (the cross-checks index it against
//! `Mesh::nodes`). The VTU values arrive in Elmer's internal node order;
//! `run_elmer` reads our `mesh.nodes` coordinates from `case_dir` and maps
//! VTU points to our nodes by coordinate (quantized to 9 significant digits,
//! so binary output matches exactly and ASCII output within its written
//! precision). For our identity-ordered export Elmer's serial VTU order
//! matches ours and the map is the identity — the committed fixture and the
//! first real run pin this; a non-identity order is mapped through the
//! coordinate table and reported. Physical times come from the `.pvd` when
//! present; otherwise (steady state, or a version without `Vtu Time
//! Collection`) from the `_t<index>` file numbering: a single file →
//! `times = [0.0]`, several files → `index * dt` with `dt` parsed from the
//! `Timestep Sizes = <dt>` line of `case.sif` (fixed-step exports only;
//! documented fallback).
//!
//! # Elmer version
//!
//! The format above was cross-checked against ElmerCSC/elmerfem@devel source
//! (MeshIO.F90, elements.def, modules/HeatSolve.F90,
//! modules/ResultOutputSolve/{ResultOutputSolver,VtuOutputSolver}.F90, the
//! `ResultOutputBCs` test SIF and real solver logs from Elmer issue reports)
//! in November 2026; no ElmerSolver run happened in this task. M3-19's
//! `test-elmer` gated test and the M3-20 cross-checks must confirm the
//! exported case against the installed ElmerSolver version — including the
//! `Heat Conductivity(3,3)` tensor syntax, the `BDF`/`Crank-Nicolson`
//! timestepping spellings, the `Result Output` solver section and the
//! `Vtu Time Collection` key — and record the tested version here.

use std::collections::{BTreeSet, HashMap, VecDeque};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use fema_core::Tool;
use fema_core::case::{AnalysisKind, BcSpec, LoadSpec, TimeScheme, TimeSpec};
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::material::Conductivity;
use fema_core::math::{cross, norm, sub};
use fema_core::mesh::Mesh;
use fema_core::process::{ProcessSpec, run_streaming};
use fema_core::progress::{RunContext, Stage};
use fema_core::topology::{TET10_FACES, TRI6_SUBTRIS};
use fema_thermal::conductivity_tensor;

use crate::error::ElmerError;
use crate::vtu_reader::read_vtu;

/// Elmer element code of a 10-node tetrahedron (verified: `elements.def`).
const ELMER_TET10: u32 = 510;
/// Elmer element code of a 6-node triangle (verified: `elements.def`).
const ELMER_TRI6: u32 = 306;
/// Stefan–Boltzmann constant [W/(m²·K⁴)] for the SIF `Constants` section.
const STEFAN_BOLTZMANN_SIF: f64 = 5.670_374_419e-8;

/// `writeln!` into a `String` inside a `Result<_, ElmerError>` function:
/// `fmt::Write` on `String` can never fail, so the impossible error is
/// discarded and `Ok(())` is returned for the surrounding `?`.
macro_rules! w {
    ($dst:expr) => {{
        let _ = writeln!($dst);
        Ok::<(), ElmerError>(())
    }};
    ($dst:expr, $($arg:tt)*) => {{
        let _ = writeln!($dst, $($arg)*);
        Ok::<(), ElmerError>(())
    }};
}

/// Writes the four Elmer mesh files (`mesh.header`, `mesh.nodes`,
/// `mesh.elements`, `mesh.boundary`) into `dir`, creating the directory if
/// needed. See the [module documentation](self) for the exact file format.
///
/// # Errors
/// [`ElmerError::InvalidCase`] when the mesh carries no tetrahedra, a node
/// coordinate is not finite, or a boundary triangle matches no tetrahedron
/// face; [`ElmerError::Io`] when a file cannot be written.
pub fn write_elmer_mesh(input: &FemInput, dir: &Path) -> Result<(), ElmerError> {
    std::fs::create_dir_all(dir).map_err(|source| ElmerError::Io {
        path: dir.display().to_string(),
        source,
    })?;

    let mesh = input.mesh;
    if mesh.tets.is_empty() {
        return Err(ElmerError::InvalidCase {
            path: "mesh".to_owned(),
            reason: "the mesh has no tetrahedra; nothing to export for Elmer".to_owned(),
        });
    }

    let parents = tri_parents(mesh)?;

    let files: [(&str, String); 4] = [
        ("mesh.header", header_text(mesh)),
        ("mesh.nodes", nodes_text(mesh)?),
        ("mesh.elements", elements_text(input)?),
        ("mesh.boundary", boundary_text(input, &parents)?),
    ];
    for (name, content) in files {
        let path = dir.join(name);
        std::fs::write(&path, content).map_err(|source| ElmerError::Io {
            path: path.display().to_string(),
            source,
        })?;
        tracing::debug!("wrote {}", path.display());
    }
    Ok(())
}

/// Writes `case.sif` — the ElmerSolver input file for the thermal model —
/// into `dir`, creating the directory if needed. The SIF references the mesh
/// written by [`write_elmer_mesh`] as `Mesh DB "." "mesh"`, so both functions
/// must target the same directory to produce a runnable Elmer case.
///
/// # Errors
/// [`ElmerError::UnknownGroup`] when a BC/load group is not defined;
/// [`ElmerError::InvalidCase`] for missing transient inputs, non-finite
/// values, empty or multi-material `volume_heat` groups, or a BC group
/// without surfaces; [`ElmerError::Unsupported`] for the documented v1
/// limitations; [`ElmerError::Io`] when the file cannot be written.
pub fn write_sif(input: &FemInput, dir: &Path) -> Result<(), ElmerError> {
    let sif = sif_text(input)?;
    std::fs::create_dir_all(dir).map_err(|source| ElmerError::Io {
        path: dir.display().to_string(),
        source,
    })?;
    let path = dir.join("case.sif");
    std::fs::write(&path, sif).map_err(|source| ElmerError::Io {
        path: path.display().to_string(),
        source,
    })?;
    tracing::debug!("wrote {}", path.display());
    Ok(())
}

// ---------------------------------------------------------------------------
// mesh files
// ---------------------------------------------------------------------------

/// `mesh.header`: counts, type count, then `<code> <count>` lines ascending.
fn header_text(mesh: &Mesh) -> String {
    let mut types = Vec::new();
    if !mesh.tris.is_empty() {
        types.push((ELMER_TRI6, mesh.tris.len()));
    }
    types.push((ELMER_TET10, mesh.tets.len()));

    let mut text = String::new();
    let _ = writeln!(
        text,
        "{} {} {}",
        mesh.nodes.len(),
        mesh.tets.len(),
        mesh.tris.len()
    );
    let _ = writeln!(text, "{}", types.len());
    for (code, count) in types {
        let _ = writeln!(text, "{code} {count}");
    }
    text
}

/// `mesh.nodes`: `<id> -1 <x> <y> <z>`, 1-based ids in mesh order.
fn nodes_text(mesh: &Mesh) -> Result<String, ElmerError> {
    let mut text = String::new();
    for (i, &[x, y, z]) in mesh.nodes.iter().enumerate() {
        for (axis, value) in [x, y, z].into_iter().enumerate() {
            if !value.is_finite() {
                return Err(ElmerError::InvalidCase {
                    path: "mesh".to_owned(),
                    reason: format!("node {} has a non-finite coordinate (axis {axis})", i + 1),
                });
            }
        }
        let _ = writeln!(text, "{} -1 {} {} {}", i + 1, x, y, z);
    }
    Ok(text)
}

/// `mesh.elements`: `<id> <body_id> <type> <nodes...>`.
///
/// Body id = material index + 1, except tets claimed by a `volume_heat` load,
/// which get their own body (see [`body_plan`]).
fn elements_text(input: &FemInput) -> Result<String, ElmerError> {
    let bodies = body_plan(input)?;
    let mut text = String::new();
    for (e, tet) in input.mesh.tets.iter().enumerate() {
        let _ = write!(text, "{} {} {ELMER_TET10}", e + 1, bodies.tet_body[e]);
        for &node in tet {
            let _ = write!(text, " {}", node + 1);
        }
        let _ = writeln!(text);
    }
    Ok(text)
}

/// `mesh.boundary`: `<id> <bc> <parent1> <parent2> <type> <nodes...>`.
///
/// Every `Mesh::tris` face is exported; faces covered by no BC or
/// `surface_heat` load get BC number `0` (Elmer's insulated default).
fn boundary_text(input: &FemInput, parents: &[[u32; 2]]) -> Result<String, ElmerError> {
    let numbers = bc_plan(input)?;
    let mut text = String::new();
    for (t, tri) in input.mesh.tris.iter().enumerate() {
        let [p1, p2] = parents[t];
        let _ = write!(
            text,
            "{} {} {} {} {ELMER_TRI6}",
            t + 1,
            numbers.tri_bc[t],
            p1,
            p2
        );
        for &node in tri {
            let _ = write!(text, " {}", node + 1);
        }
        let _ = writeln!(text);
    }
    Ok(text)
}

/// Parent bulk elements (1-based ids) of every boundary triangle.
///
/// Matched by the triangles' three *corner* nodes against every tetrahedron's
/// four corner faces ([`TET10_FACES`]); `parent2 = 0` for exterior faces,
/// interior interface faces get both parents (ascending).
fn tri_parents(mesh: &Mesh) -> Result<Vec<[u32; 2]>, ElmerError> {
    let mut face_map: HashMap<[u32; 3], Vec<u32>> = HashMap::new();
    for (e, tet) in mesh.tets.iter().enumerate() {
        for face in TET10_FACES {
            let mut key = [tet[face[0]], tet[face[1]], tet[face[2]]];
            key.sort_unstable();
            face_map.entry(key).or_default().push(e as u32 + 1);
        }
    }

    mesh.tris
        .iter()
        .enumerate()
        .map(|(t, tri)| {
            let mut key = [tri[0], tri[1], tri[2]];
            key.sort_unstable();
            let mut found = face_map.get(&key).cloned().unwrap_or_default();
            found.sort_unstable();
            found.dedup();
            match found.len() {
                0 => Err(ElmerError::InvalidCase {
                    path: "mesh".to_owned(),
                    reason: format!(
                        "boundary triangle {} (face tag {}) does not match any tetrahedron face",
                        t + 1,
                        mesh.tri_face.get(t).copied().unwrap_or_default()
                    ),
                }),
                1..=2 => Ok([found[0], found.get(1).copied().unwrap_or(0)]),
                _ => Err(ElmerError::InvalidCase {
                    path: "mesh".to_owned(),
                    reason: format!("boundary triangle {t} has more than two parent tetrahedra"),
                }),
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// shared SIF planning
// ---------------------------------------------------------------------------

/// Body numbering for the mesh and the SIF (see the module documentation).
struct BodyPlan {
    /// Elmer body id (1-based) of every tet: material index + 1, overridden by
    /// one body per `volume_heat` load.
    tet_body: Vec<u32>,
    /// Material index (0-based) claimed by each `volume_heat` load position.
    load_materials: Vec<Option<u16>>,
}

/// Total material count of the input (never zero after `resolve_materials`).
fn n_materials(input: &FemInput) -> Result<usize, ElmerError> {
    let n = input.materials.materials.len();
    if n == 0 {
        return Err(ElmerError::InvalidCase {
            path: "mesh".to_owned(),
            reason: "no materials resolved; a thermal model needs at least one".to_owned(),
        });
    }
    Ok(n)
}

/// Resolves a named group, mapping [`fema_core::groups::GroupError::Unknown`]
/// (the only error `ResolvedGroups::get` raises after a successful resolution).
fn group<'a>(
    input: &'a FemInput<'_>,
    name: &str,
    path: &str,
) -> Result<&'a fema_core::groups::ResolvedGroup, ElmerError> {
    input.groups.get(name).map_err(|e| match e {
        fema_core::groups::GroupError::Unknown { name, suggestion } => ElmerError::UnknownGroup {
            path: path.to_owned(),
            name,
            suggestion,
        },
        other => ElmerError::InvalidCase {
            path: path.to_owned(),
            reason: other.to_string(),
        },
    })
}

/// Rejects a group that selects no entity of the expected kind.
fn require_entities(
    input: &FemInput<'_>,
    name: &str,
    path: &str,
    kind: &str,
    count: usize,
) -> Result<(), ElmerError> {
    if count == 0 {
        let resolved = group(input, name, path)?;
        let hint = if resolved.tets.is_empty() && resolved.tris.is_empty() {
            " (the group is empty in the mesh)"
        } else {
            " (the group selects no such entities)"
        };
        return Err(ElmerError::InvalidCase {
            path: path.to_owned(),
            reason: format!("group '{name}' has no {kind} for the Elmer export{hint}"),
        });
    }
    Ok(())
}

/// Builds the body plan: one body per material plus one per `volume_heat`
/// load, with the documented v1 restrictions.
fn body_plan(input: &FemInput<'_>) -> Result<BodyPlan, ElmerError> {
    let n_mats = n_materials(input)?;
    let mut tet_body: Vec<u32> = input
        .materials
        .tet_material
        .iter()
        .map(|&m| u32::from(m) + 1)
        .collect();

    // `claimed[t]` = Some(load position) once a volume-heat load owns tet t.
    let mut claimed: Vec<Option<usize>> = vec![None; input.mesh.tets.len()];
    let mut load_materials: Vec<Option<u16>> = Vec::new();

    for (l, load) in input.case.loads.iter().enumerate() {
        let LoadSpec::VolumeHeat { group: name, .. } = load else {
            continue;
        };
        // Case index (0-based, like every other fema error path) — the SIF
        // `Body Force` section number below is the 1-based Elmer numbering.
        let path = format!("load[{l}]");
        let resolved = group(input, name, &path)?;
        require_entities(input, name, &path, "volumes", resolved.tets.len())?;

        let mut material: Option<u16> = None;
        for &tet in &resolved.tets {
            let t = tet as usize;
            if let Some(prev) = claimed[t] {
                return Err(ElmerError::Unsupported(format!(
                    "volume-heat loads {prev} and {l} overlap on tetrahedron {t}; \
                     give each volume-heat load its own volume group (v1)"
                )));
            }
            claimed[t] = Some(l);
            let mat = input.materials.tet_material[t];
            if let Some(prev) = material
                && prev != mat
            {
                return Err(ElmerError::Unsupported(format!(
                    "volume-heat load {l} (group '{name}') spans multiple materials; \
                     split it into one load per material group (v1)"
                )));
            }
            material = Some(mat);
            tet_body[t] = (n_mats + l + 1) as u32;
        }
        load_materials.resize(l + 1, None);
        load_materials[l] = material;
    }

    Ok(BodyPlan {
        tet_body,
        load_materials,
    })
}

/// BC numbering for the mesh and the SIF (see the module documentation).
struct BcPlan {
    /// BC number (1-based; `0` = none) of every boundary triangle.
    tri_bc: Vec<u32>,
    /// BC number of each `surface_heat` load position, if it is one.
    surface_heat_numbers: Vec<Option<u32>>,
}

/// Assigns BC numbers: every case BC owns number `i+1` (1-based), and every
/// `surface_heat` load continues after them. Boundary triangles take the
/// number of the first BC/load (case order) whose group contains them.
fn bc_plan(input: &FemInput<'_>) -> Result<BcPlan, ElmerError> {
    let n_bcs = input.case.bcs.len();
    let mut tri_bc: Vec<u32> = vec![0; input.mesh.tris.len()];

    let assign =
        |spec: &BcSpec, number: u32, path: &str, tri_bc: &mut Vec<u32>| -> Result<(), ElmerError> {
            let Some(name) = spec.group() else {
                return Ok(());
            };
            let resolved = group(input, name, path)?;
            for &tri in &resolved.tris {
                if tri_bc[tri as usize] == 0 {
                    tri_bc[tri as usize] = number;
                }
            }
            Ok(())
        };

    for (i, bc) in input.case.bcs.iter().enumerate() {
        // BC *number* is the 1-based Elmer `Boundary Condition` section
        // number; the error path uses the 0-based case index, like the rest
        // of fema.
        assign(bc, i as u32 + 1, &format!("bc[{i}].group"), &mut tri_bc)?;
    }

    let mut surface_heat_numbers: Vec<Option<u32>> = Vec::with_capacity(input.case.loads.len());
    let mut next = n_bcs as u32;
    for (l, load) in input.case.loads.iter().enumerate() {
        if let LoadSpec::SurfaceHeat { group: name, .. } = load {
            next += 1;
            let path = format!("load[{l}].group");
            let resolved = group(input, name, &path)?;
            require_entities(input, name, &path, "faces", resolved.tris.len())?;
            for &tri in &resolved.tris {
                if tri_bc[tri as usize] == 0 {
                    tri_bc[tri as usize] = next;
                }
            }
            surface_heat_numbers.resize(l + 1, None);
            surface_heat_numbers[l] = Some(next);
        } else {
            surface_heat_numbers.resize(l + 1, None);
        }
    }

    Ok(BcPlan {
        tri_bc,
        surface_heat_numbers,
    })
}

// ---------------------------------------------------------------------------
// SIF
// ---------------------------------------------------------------------------

/// Renders the SIF text (also used by the snapshot test).
fn sif_text(input: &FemInput<'_>) -> Result<String, ElmerError> {
    let bodies = body_plan(input)?;
    let bcs = bc_plan(input)?;
    let n_mats = n_materials(input)?;
    let mut text = String::new();
    w!(
        text,
        "! ElmerSolver input generated by fema for case '{}'.",
        input.case.case.name
    )?;
    w!(
        text,
        "! Heat fluxes are positive INTO the domain (matches the fema case schema)."
    )?;
    w!(text, "Check Keywords Warn")?;
    w!(text, "Header")?;
    w!(text, "  Mesh DB \".\" \"mesh\"")?;
    w!(text, "  Include Path \"\"")?;
    w!(text, "  Results Directory \"\"")?;
    w!(text, "End")?;
    w!(text)?;

    simulation_section(input, &mut text)?;
    constants_section(&mut text)?;
    solver_section(input, &mut text)?;
    result_output_section(input, &mut text)?;

    // Bodies that own at least one tet, ascending. Body ids 1..=n_mats are
    // plain material bodies; higher ids belong to `volume_heat` loads.
    let mut used = BTreeSet::new();
    for &b in &bodies.tet_body {
        used.insert(b);
    }
    let mut body_forces_used = vec![false; input.case.loads.len()];
    for &b in &used {
        w!(text, "Body {b}")?;
        if (b as usize) <= n_mats {
            let mat = &input.materials.materials[b as usize - 1];
            w!(text, "  Name = \"{}\"", mat.material.name)?;
            w!(text, "  Equation = 1")?;
            w!(text, "  Material = {b}")?;
        } else {
            let l = b as usize - n_mats - 1;
            let LoadSpec::VolumeHeat { group: name, .. } = &input.case.loads[l] else {
                unreachable!("body beyond the materials belongs to a volume-heat load");
            };
            w!(text, "  Name = \"volume_heat {name}\"")?;
            w!(text, "  Equation = 1")?;
            w!(
                text,
                "  Material = {}",
                bodies.load_materials[l]
                    .map(|m| u32::from(m) + 1)
                    .unwrap_or(1)
            )?;
            // `Body Force` numbering follows the load's 0-based case
            // position + 1, so it can be non-consecutive (e.g. a
            // surface_heat load at position 0 followed by a volume_heat at
            // position 1 yields `Body Force 2` without a `Body Force 1`).
            // Gaps are tolerated by Elmer (ModelDescription.F90 sizes its
            // arrays by the max section number); M3-19's real-solver run
            // re-confirms.
            w!(text, "  Body Force = {}", l + 1)?;
            body_forces_used[l] = true;
        }
        w!(text, "End")?;
        w!(text)?;
    }

    w!(text, "Equation 1")?;
    w!(text, "  Name = \"Heat\"")?;
    w!(text, "  Active Solvers = 1")?;
    w!(text, "End")?;
    w!(text)?;

    for (l, load) in input.case.loads.iter().enumerate() {
        if !body_forces_used[l] {
            continue;
        }
        let LoadSpec::VolumeHeat {
            group: name,
            power_density,
        } = load
        else {
            unreachable!("body force only for volume-heat loads");
        };
        req_finite(*power_density, &format!("load[{l}].power_density"))?;
        // Same numbering as the `Body Force = …` key above: section number =
        // load's case position + 1; non-consecutive numbers (gaps) are fine
        // for Elmer (ModelDescription.F90 array sizing; M3-19 re-confirms).
        w!(text, "Body Force {}", l + 1)?;
        w!(text, "  Name = \"volume_heat {name}\"")?;
        w!(text, "  Heat Source = {}", num(*power_density))?;
        w!(text, "End")?;
        w!(text)?;
    }

    material_sections(input, &mut text)?;

    if let Some(time) = transient_time(input)? {
        let t0 = time.initial_temperature.expect("checked by transient_time");
        w!(text, "Initial Condition 1")?;
        w!(text, "  Temperature = {}", num(t0))?;
        w!(text, "End")?;
        w!(text)?;
    }

    bc_sections(input, &bcs, &mut text)?;
    Ok(text)
}

/// `Simulation` section: steady vs. transient with the `[time]` table.
fn simulation_section(input: &FemInput<'_>, text: &mut String) -> Result<(), ElmerError> {
    w!(text, "Simulation")?;
    w!(text, "  Max Output Level = 4")?;
    w!(text, "  Coordinate System = Cartesian")?;
    match input.case.case.analysis {
        AnalysisKind::ThermalSteady => {
            w!(text, "  Simulation Type = Steady state")?;
            w!(text, "  Steady State Max Iterations = 1")?;
        }
        AnalysisKind::ThermalTransient => {
            let time = transient_time(input)?.expect("checked above for transient");
            let intervals = (time.end / time.step).round();
            if !(1.0..).contains(&intervals) {
                return Err(ElmerError::InvalidCase {
                    path: "[time]".to_owned(),
                    reason: format!(
                        "end = {} must be at least one step of {} s",
                        num(time.end),
                        num(time.step)
                    ),
                });
            }
            if (intervals - time.end / time.step).abs() > 1.0e-6 {
                tracing::warn!(
                    "[time] end = {} s is not an exact multiple of step = {} s; \
                     exporting {} steps",
                    num(time.end),
                    num(time.step),
                    intervals
                );
            }
            w!(text, "  Simulation Type = Transient")?;
            w!(text, "  Timestep Intervals = {}", intervals as u64)?;
            w!(text, "  Timestep Sizes = {}", num(time.step))?;
            match time.scheme {
                TimeScheme::BackwardEuler => {
                    w!(text, "  Timestepping Method = BDF")?;
                    w!(text, "  BDF Order = 1")?;
                }
                TimeScheme::CrankNicolson => {
                    w!(text, "  Timestepping Method = Crank-Nicolson")?;
                }
            }
        }
        other => {
            return Err(ElmerError::InvalidCase {
                path: "[case].analysis".to_owned(),
                reason: format!(
                    "Elmer thermal export needs thermal.steady or thermal.transient, got '{}'",
                    other.as_str()
                ),
            });
        }
    }
    w!(text, "  Output Intervals = 1")?;
    w!(text, "End")?;
    w!(text)?;
    Ok(())
}

/// The `[time]` table for a transient export (`None` for steady analyses).
fn transient_time<'a>(input: &'a FemInput<'_>) -> Result<Option<&'a TimeSpec>, ElmerError> {
    match input.case.case.analysis {
        AnalysisKind::ThermalTransient => {
            let Some(time) = &input.case.time else {
                return Err(ElmerError::InvalidCase {
                    path: "[time]".to_owned(),
                    reason: "thermal.transient requires a [time] table for the Elmer export"
                        .to_owned(),
                });
            };
            if time.initial_temperature.is_none() {
                return Err(ElmerError::InvalidCase {
                    path: "[time].initial_temperature".to_owned(),
                    reason: "thermal.transient requires an initial temperature \
                             for the Elmer export"
                        .to_owned(),
                });
            }
            req_finite(time.end, "[time].end")?;
            req_finite(time.step, "[time].step")?;
            if time.step <= 0.0 {
                return Err(ElmerError::InvalidCase {
                    path: "[time].step".to_owned(),
                    reason: "the time step must be positive".to_owned(),
                });
            }
            Ok(Some(time))
        }
        _ => Ok(None),
    }
}

/// `Constants` section (the Stefan–Boltzmann constant for `Diffuse Gray`).
fn constants_section(text: &mut String) -> Result<(), ElmerError> {
    w!(text, "Constants")?;
    w!(text, "  Stefan Boltzmann = {STEFAN_BOLTZMANN_SIF:e}")?;
    w!(text, "End")?;
    w!(text)?;
    Ok(())
}

/// `Solver 1` — the heat equation solver with conservative defaults
/// (iterative BiCGStab + ILU0; the M3-20 cross-checks may tune these).
fn solver_section(input: &FemInput<'_>, text: &mut String) -> Result<(), ElmerError> {
    let solver = &input.case.solver;
    let max_newton = solver.max_newton_iterations.unwrap_or(30);
    let newton_tol = solver.newton_tolerance.unwrap_or(1.0e-8);
    w!(text, "Solver 1")?;
    w!(text, "  Equation = Heat Equation")?;
    w!(text, "  Procedure = \"HeatSolve\" \"HeatSolver\"")?;
    w!(text, "  Variable = Temperature")?;
    w!(text, "  Steady State Convergence Tolerance = 1.0e-8")?;
    w!(text, "  Nonlinear System Max Iterations = {max_newton}")?;
    w!(
        text,
        "  Nonlinear System Convergence Tolerance = {:.3e}",
        newton_tol
    )?;
    w!(text, "  Linear System Solver = Iterative")?;
    w!(text, "  Linear System Iterative Method = BiCGStab")?;
    w!(text, "  Linear System Preconditioning = ILU0")?;
    w!(text, "  Linear System Convergence Tolerance = 1.0e-9")?;
    w!(text, "  Linear System Max Iterations = 1000")?;
    w!(text, "  Post File = case.vtu")?;
    w!(text, "End")?;
    w!(text)?;
    Ok(())
}

/// File-name prefix of the VTU output, written by
/// [`result_output_section`] as `Output File Name = "case"` and consumed by
/// [`run_elmer`]'s output discovery. Must stay in sync with the SIF.
const OUTPUT_PREFIX: &str = "case";

/// `Solver 2` — the passive `ResultOutput` postprocessing solver that writes
/// the VTU files [`run_elmer`][`crate::run_elmer`] parses.
///
/// Verified against Elmer's `fem/tests/ResultOutputBCs/case.sif` and
/// `VtuOutputSolver.F90` (see the module documentation): the solver runs via
/// `Exec Solver = After Timestep` without being listed in any body's
/// `Active Solvers`. Serial output is `<prefix>_t0001.vtu`, ...; transient
/// runs additionally get a `<prefix>.pvd` time collection (from
/// `Vtu Time Collection = True`, pending the first real-run verification).
fn result_output_section(input: &FemInput<'_>, text: &mut String) -> Result<(), ElmerError> {
    let transient = input.case.case.analysis.is_transient();
    w!(text, "Solver 2")?;
    w!(text, "  Exec Solver = After Timestep")?;
    w!(text, "  Equation = \"ResultOutput\"")?;
    w!(
        text,
        "  Procedure = \"ResultOutputSolve\" \"ResultOutputSolver\""
    )?;
    w!(text, "  Output File Name = \"{OUTPUT_PREFIX}\"")?;
    w!(text, "  Output Format = String \"vtu\"")?;
    w!(text, "  Binary Output = True")?;
    if transient {
        // Verified in VtuOutputSolver.F90 (GetLogical 'Vtu Time Collection');
        // a version that ignores it loses only the .pvd times (the runner
        // falls back to the file-index ordering) — M3-19's first real run
        // re-confirms.
        w!(text, "  Vtu Time Collection = True")?;
    }
    w!(text, "End")?;
    w!(text)?;
    Ok(())
}

/// `Material` sections: conductivity (scalar or rotated 3×3 tensor), density,
/// `Heat Capacity` (the keyword `HeatSolve` reads for ρ·cₚ) and emissivity.
fn material_sections(input: &FemInput<'_>, text: &mut String) -> Result<(), ElmerError> {
    let n_mats = n_materials(input)?;
    let transient = input.case.case.analysis.is_transient();
    for (m, resolved) in input.materials.materials.iter().take(n_mats).enumerate() {
        let material = &resolved.material;
        w!(text, "Material {}", m + 1)?;
        w!(text, "  Name = \"{}\"", material.name)?;

        // Case index (0-based); the `Material {m + 1}` section number above
        // is Elmer's 1-based numbering.
        let path = format!("material[{m}]");
        // Errors with a `ThermalError::MissingProperty` naming the material.
        let k = conductivity_tensor(resolved).map_err(|e| ElmerError::InvalidCase {
            path: path.clone(),
            reason: e.to_string(),
        })?;
        for row in k.iter().flatten() {
            req_finite(*row, &path)?;
        }
        match &material.conductivity {
            Some(Conductivity::Isotropic(k)) => {
                w!(text, "  Heat Conductivity = {}", num(*k))?;
            }
            Some(Conductivity::Orthotropic(_)) => w!(
                text,
                "  Heat Conductivity(3,3) = {} {} {} {} {} {} {} {} {}",
                num(k[0][0]),
                num(k[0][1]),
                num(k[0][2]),
                num(k[1][0]),
                num(k[1][1]),
                num(k[1][2]),
                num(k[2][0]),
                num(k[2][1]),
                num(k[2][2])
            )?,
            None => unreachable!("conductivity_tensor errors when conductivity is missing"),
        }

        match material.density {
            Some(density) => {
                req_finite(density, &path)?;
                w!(text, "  Density = {}", num(density))?;
            }
            None if transient => {
                return Err(ElmerError::InvalidCase {
                    path,
                    reason: format!(
                        "material '{}' has no density, which the transient export needs",
                        material.name
                    ),
                });
            }
            None => {
                w!(
                    text,
                    "  ! Density not set in the case file (unused in a steady export)"
                )?;
            }
        }

        match material.specific_heat {
            Some(cp) => {
                req_finite(cp, &path)?;
                w!(text, "  Heat Capacity = {}", num(cp))?;
            }
            None if transient => {
                return Err(ElmerError::InvalidCase {
                    path,
                    reason: format!(
                        "material '{}' has no specific_heat, which the transient export needs",
                        material.name
                    ),
                });
            }
            None => {
                w!(
                    text,
                    "  ! Heat Capacity not set in the case file (unused in a steady export)"
                )?;
            }
        }

        if let Some(e) = material.emissivity {
            req_finite(e, &path)?;
            w!(text, "  Emissivity = {}", num(e))?;
        }
        w!(text, "End")?;
        w!(text)?;
    }
    Ok(())
}

/// `Boundary Condition` sections: one per case BC (in order) plus one per
/// `surface_heat` load. Non-thermal BCs own their number but carry no keys.
fn bc_sections(input: &FemInput<'_>, plan: &BcPlan, text: &mut String) -> Result<(), ElmerError> {
    let has_material_emissivity = input
        .materials
        .materials
        .iter()
        .any(|r| r.material.emissivity.is_some());

    for (i, bc) in input.case.bcs.iter().enumerate() {
        // SIF section numbers (`Boundary Condition`, `Target Boundaries`)
        // are Elmer's 1-based numbering; error paths below use the 0-based
        // case index `i`.
        let number = i + 1;
        let group_name = bc.group().unwrap_or("-");
        w!(text, "Boundary Condition {number}")?;
        w!(text, "  Name = \"{} {group_name}\"", bc.type_name())?;
        w!(text, "  Target Boundaries(1) = {number}")?;
        match bc {
            BcSpec::Temperature { value, .. } => {
                req_finite(*value, &format!("bc[{i}].value"))?;
                w!(text, "  Temperature = {}", num(*value))?;
            }
            BcSpec::HeatFlux { flux, .. } => {
                req_finite(*flux, &format!("bc[{i}].flux"))?;
                // `Heat Flux BC = Logical True` is only needed by the legacy
                // HeatSolve; the current solver triggers on the presence of
                // `Heat Flux` itself. Kept for older installations.
                w!(text, "  Heat Flux BC = Logical True")?;
                w!(text, "  Heat Flux = {}", num(*flux))?;
            }
            BcSpec::Convection { h, ambient, .. } => {
                req_finite(*h, &format!("bc[{i}].h"))?;
                req_finite(*ambient, &format!("bc[{i}].ambient"))?;
                w!(text, "  Heat Transfer Coefficient = {}", num(*h))?;
                w!(text, "  External Temperature = {}", num(*ambient))?;
            }
            BcSpec::Radiation {
                emissivity,
                ambient,
                ..
            } => {
                req_finite(*ambient, &format!("bc[{i}].ambient"))?;
                w!(text, "  Radiation = Diffuse Gray")?;
                if let Some(e) = emissivity {
                    req_finite(*e, &format!("bc[{i}].emissivity"))?;
                    w!(text, "  Emissivity = {}", num(*e))?;
                } else if !has_material_emissivity {
                    tracing::warn!(
                        "bc[{i}] (radiation on '{group_name}') has no emissivity and no \
                         material carries one; Elmer will abort at run time"
                    );
                }
                w!(text, "  External Temperature = {}", num(*ambient))?;
            }
            other => {
                // Structural / CFD condition: owns its BC number (so the
                // boundary file stays consistent) but has no thermal keys;
                // Elmer treats the target boundaries as insulated.
                w!(
                    text,
                    "  ! {} condition: no thermal effect in the Elmer export",
                    other.type_name()
                )?;
            }
        }
        w!(text, "End")?;
        w!(text)?;
    }

    for (l, load) in input.case.loads.iter().enumerate() {
        let Some(number) = plan.surface_heat_numbers[l] else {
            continue;
        };
        let LoadSpec::SurfaceHeat { group: name, power } = load else {
            unreachable!("numbered loads are surface-heat loads");
        };
        req_finite(*power, &format!("load[{l}].power"))?;
        let resolved = group(input, name, &format!("load[{l}].group"))?;
        let area = group_area(input.mesh, &resolved.tris);
        if !(area.is_finite() && area > 0.0) {
            return Err(ElmerError::InvalidCase {
                path: format!("load[{l}].group"),
                reason: format!("group '{name}' has zero surface area for the surface-heat load"),
            });
        }
        w!(text, "Boundary Condition {number}")?;
        w!(text, "  Name = \"surface_heat {name}\"")?;
        w!(text, "  Target Boundaries(1) = {number}")?;
        w!(
            text,
            "  ! {} W over {} m² → positive = into the body",
            num(*power),
            num(area)
        )?;
        w!(text, "  Heat Flux = {}", num(power / area))?;
        w!(text, "End")?;
        w!(text)?;
    }
    Ok(())
}

/// Total area [m²] of a set of tri indices (linear sub-triangles of each
/// Tri6; exact for straight-faced meshes like the box testkit mesher).
fn group_area(mesh: &Mesh, tris: &[u32]) -> f64 {
    tris.iter()
        .map(|&t| {
            let tri = mesh.tris[t as usize];
            TRI6_SUBTRIS
                .iter()
                .map(|s| {
                    let a = mesh.nodes[tri[s[0]] as usize];
                    let b = mesh.nodes[tri[s[1]] as usize];
                    let c = mesh.nodes[tri[s[2]] as usize];
                    norm(cross(sub(b, a), sub(c, a))) / 2.0
                })
                .sum::<f64>()
        })
        .sum()
}

/// Formats a float for the ASCII files: shortest round-trip representation,
/// always with a decimal point or exponent (`7850.0`, not `7850`).
fn num(v: f64) -> String {
    format!("{v:?}")
}

/// Rejects non-finite physical values with a case-path tag.
fn req_finite(v: f64, path: &str) -> Result<(), ElmerError> {
    if !v.is_finite() {
        return Err(ElmerError::InvalidCase {
            path: path.to_owned(),
            reason: "value must be finite".to_owned(),
        });
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// runner (task M3-19)
// ---------------------------------------------------------------------------

/// Number of log lines kept for the `log_tail` of [`ElmerError::Log`].
const LOG_TAIL_LINES: usize = 30;

/// Temperature result of an [`run_elmer`] invocation.
#[derive(Debug, Clone, PartialEq)]
pub struct ElmerResult {
    /// Nodal temperature [K] of the last output step, in **our exported mesh
    /// order** (parallel to `Mesh::nodes`).
    pub temperature: Vec<f64>,
    /// Physical time [s] of every output step, ascending; the last entry is
    /// the time of `temperature`. `vec![0.0]` for a steady-state run.
    pub times: Vec<f64>,
}

/// One classified output line of ElmerSolver (see [`classify_elmer_line`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ElmerLine {
    /// Any non-error output (banner, `MAIN:`, solver progress, warnings).
    Info,
    /// An `ERROR::` line — always a failure, even with exit code 0.
    Error,
}

/// Classifies one ElmerSolver log line.
///
/// Elmer prints errors as `ERROR:: <Caller>: <message>` (verified in real
/// solver logs); leading whitespace is tolerated. Everything else counts as
/// [`ElmerLine::Info`].
#[must_use]
pub(crate) fn classify_elmer_line(line: &str) -> ElmerLine {
    if line.trim_start().starts_with("ERROR") {
        ElmerLine::Error
    } else {
        ElmerLine::Info
    }
}

/// Runs `ElmerSolver case.sif` serially in `case_dir` and parses the VTU
/// temperature output.
///
/// `case_dir` must contain the case written by [`write_elmer_mesh`] and
/// [`write_sif`] (`case.sif`, `mesh.*`). The solver log is streamed through
/// `ctx` as `ProgressEvent::Log` (source label `ElmerSolver`) and appended to
/// `<case_dir>/elmersolver.log`; the run is wrapped in the `Stage::Solve`
/// stage. See the [module documentation](self) for the exact failure and
/// output-matching rules.
///
/// # Errors
/// [`ElmerError::Tool`] / [`ElmerError::Process`] / [`ElmerError::Log`] /
/// [`ElmerError::MissingOutput`] / [`ElmerError::VtuParse`], and
/// [`ElmerError::InvalidCase`] when the case directory lacks the exported
/// `mesh.nodes`.
pub fn run_elmer(case_dir: &Path, ctx: &RunContext) -> Result<ElmerResult, ElmerError> {
    ctx.stage(Stage::Solve, || run_elmer_inner(case_dir, ctx))
}

/// Body of [`run_elmer`] (so the stage wrapper stays tiny).
fn run_elmer_inner(case_dir: &Path, ctx: &RunContext) -> Result<ElmerResult, ElmerError> {
    if !case_dir.is_dir() {
        return Err(ElmerError::InvalidCase {
            path: case_dir.display().to_string(),
            reason: "the Elmer case directory does not exist; export the case with \
                     write_elmer_mesh + write_sif first"
                .to_owned(),
        });
    }
    let program = ctx.tools.require(Tool::Elmer)?.to_path_buf();
    let log_file = case_dir.join("elmersolver.log");

    let spec = ProcessSpec {
        program,
        args: vec!["case.sif".to_owned()],
        cwd: Some(case_dir.to_path_buf()),
        env: Vec::new(),
        log_file: Some(log_file),
        source_label: "ElmerSolver".to_owned(),
    };

    let mut errors: Vec<String> = Vec::new();
    let mut solver_total_time: Option<String> = None;
    let mut tail: VecDeque<String> = VecDeque::with_capacity(LOG_TAIL_LINES);

    run_streaming(&spec, ctx, &mut |_kind, line| {
        if classify_elmer_line(line) == ElmerLine::Error {
            errors.push(line.trim().to_owned());
        }
        // Footer line, verified in real logs:
        // `SOLVER TOTAL TIME(CPU,REAL):         0.13        0.60`.
        if line.contains("SOLVER TOTAL TIME") {
            solver_total_time = Some(line.trim().to_owned());
        }
        if tail.len() == LOG_TAIL_LINES {
            tail.pop_front();
        }
        tail.push_back(line.to_owned());
    })?;

    let log_tail = tail.into_iter().collect::<Vec<_>>().join("\n");

    // Any `ERROR::` line fails the run even if the exit code was 0 (the same
    // rule as gmsh, see fema-geometry's runner).
    if !errors.is_empty() {
        return Err(ElmerError::Log {
            message: errors.join("\n"),
            log_tail,
        });
    }
    if let Some(total) = solver_total_time {
        tracing::debug!("ElmerSolver finished: {total}");
    }

    // Find the output steps (files + physical times) and parse the last one.
    let steps = discover_output_steps(case_dir)?;
    let Some((time, path)) = steps.last() else {
        return Err(ElmerError::MissingOutput {
            dir: case_dir.to_path_buf(),
            reason: "no .vtu steps were discovered".to_owned(),
        });
    };
    ctx.progress(
        Stage::Solve,
        None,
        format!(
            "parsing the final Elmer output step (t = {time} s, {} steps total)",
            steps.len()
        ),
    );
    let data = read_vtu(path)?;
    let vtu = data
        .scalar_field("temperature")
        .ok_or_else(|| ElmerError::VtuParse {
            path: path.display().to_string(),
            message: "the VTU output has no nodal 'Temperature' field; the SIF must declare \
                      Variable = Temperature and the ResultOutput solver must save nodal fields"
                .to_owned(),
        })?
        .to_vec();
    if vtu.len() != data.n_points {
        return Err(ElmerError::VtuParse {
            path: path.display().to_string(),
            message: format!(
                "the Temperature field has {} values but the mesh has {} points",
                vtu.len(),
                data.n_points
            ),
        });
    }
    let times: Vec<f64> = steps.iter().map(|(time, _)| *time).collect();

    // Map Elmer's node order onto our exported mesh order (see module docs).
    let our_nodes = read_mesh_nodes(case_dir)?;
    let order = node_order_map(&data.points, &our_nodes, path)?;
    let temperature = order.into_iter().map(|i| vtu[i]).collect();

    Ok(ElmerResult { temperature, times })
}

/// One discovered VTU output step: its physical time and file.
type OutputStep = (f64, PathBuf);

/// Finds the VTU output steps in `case_dir` with their physical times.
///
/// * A `<prefix>.pvd` collection (written when the SIF sets `Vtu Time
///   Collection = True` in a transient run) is authoritative: each
///   `<DataSet timestep="..." file="..."/>` entry gives one step.
/// * Otherwise the `<prefix>_t<index>.vtu` files are used in file-index
///   order: a single file (steady state) gets time `0.0`; several files get
///   `index * dt` with `dt` from the `Timestep Sizes = <dt>` line of
///   `case.sif` (falls back to the bare index when the SIF cannot be read).
fn discover_output_steps(case_dir: &Path) -> Result<Vec<OutputStep>, ElmerError> {
    let missing = |reason: String| ElmerError::MissingOutput {
        dir: case_dir.to_path_buf(),
        reason,
    };

    let pvd_path = case_dir.join(format!("{OUTPUT_PREFIX}.pvd"));
    if pvd_path.is_file() {
        let text = std::fs::read_to_string(&pvd_path).map_err(|e| ElmerError::VtuParse {
            path: pvd_path.display().to_string(),
            message: format!("cannot read the collection file: {e}"),
        })?;
        let steps = parse_pvd(&pvd_path, &text)?;
        if !steps.is_empty() {
            return steps
                .into_iter()
                .map(|(time, file)| {
                    let path = case_dir.join(&file);
                    if path.is_file() {
                        Ok((time, path))
                    } else {
                        Err(ElmerError::VtuParse {
                            path: pvd_path.display().to_string(),
                            message: format!("the collection lists missing file \"{file}\""),
                        })
                    }
                })
                .collect();
        }
        // An empty collection falls through to the file scan below.
        tracing::warn!(
            "{} lists no steps; scanning for {}_t*.vtu files instead",
            pvd_path.display(),
            OUTPUT_PREFIX
        );
    }

    // File-index scan: `<prefix>_t<index>.vtu`.
    let mut files: Vec<(u64, PathBuf)> = Vec::new();
    let entries = std::fs::read_dir(case_dir).map_err(|source| ElmerError::Io {
        path: case_dir.display().to_string(),
        source,
    })?;
    for entry in entries {
        let entry = entry.map_err(|source| ElmerError::Io {
            path: case_dir.display().to_string(),
            source,
        })?;
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        if let Some(index) = file_index(&path) {
            files.push((index, path));
        }
    }
    files.sort_by_key(|(index, _)| *index);

    if files.is_empty() {
        return Err(missing(format!(
            "no {OUTPUT_PREFIX}.pvd and no {OUTPUT_PREFIX}_t<index>.vtu files found; \
             ElmerSolver likely never wrote its ResultOutput files (check the log)"
        )));
    }

    if files.len() == 1 {
        // Steady state: one save, no physical time.
        return Ok(vec![(0.0, files.remove(0).1)]);
    }

    let dt = timestep_size(case_dir).unwrap_or(0.0);
    if dt <= 0.0 {
        tracing::warn!(
            "no usable 'Timestep Sizes' entry in case.sif; reporting the VTU file \
             indices as times (the index × dt mapping needs a fixed dt)"
        );
    }
    Ok(files
        .into_iter()
        .map(|(index, path)| {
            let time = if dt > 0.0 {
                dt * index as f64
            } else {
                index as f64
            };
            (time, path)
        })
        .collect())
}

/// `_t<index>` file suffix of a `<prefix>_t<index>.vtu` output file.
fn file_index(path: &Path) -> Option<u64> {
    let name = path.file_name()?.to_str()?;
    let rest = name.strip_prefix(OUTPUT_PREFIX)?.strip_prefix("_t")?;
    let stem = rest.strip_suffix(".vtu")?;
    stem.parse::<u64>().ok()
}

/// Parses a `.pvd` collection into `(timestep, file)` pairs in file order.
fn parse_pvd(pvd_path: &Path, text: &str) -> Result<Vec<(f64, String)>, ElmerError> {
    let mut steps = Vec::new();
    let mut rest = text;
    while let Some(start) = rest.find("<DataSet") {
        rest = &rest[start..];
        let end = rest.find('>').ok_or_else(|| ElmerError::VtuParse {
            path: pvd_path.display().to_string(),
            message: "<DataSet> tag is unterminated".to_owned(),
        })?;
        let attrs = &rest[..end];
        rest = &rest[end..];
        let time = xml_attr(attrs, "timestep").ok_or_else(|| ElmerError::VtuParse {
            path: pvd_path.display().to_string(),
            message: "<DataSet> is missing the timestep attribute".to_owned(),
        })?;
        let time = time.parse::<f64>().map_err(|e| ElmerError::VtuParse {
            path: pvd_path.display().to_string(),
            message: format!("<DataSet> timestep \"{time}\" is not a number: {e}"),
        })?;
        let file = xml_attr(attrs, "file").ok_or_else(|| ElmerError::VtuParse {
            path: pvd_path.display().to_string(),
            message: "<DataSet> is missing the file attribute".to_owned(),
        })?;
        steps.push((time, file));
    }
    Ok(steps)
}

/// Value of a `key="value"` attribute inside a simple whitespace-separated
/// attribute string (`<DataSet timestep="..." part="..." file="..."/>`).
fn xml_attr(attrs: &str, key: &str) -> Option<String> {
    attrs.split_whitespace().find_map(|token| {
        // Tokens may carry the self-closing `/` on the last attribute.
        let token = token.strip_suffix('/').unwrap_or(token);
        let (name, value) = token.split_once('=')?;
        if name != key {
            return None;
        }
        value
            .strip_prefix('"')
            .and_then(|v| v.strip_suffix('"'))
            .map(str::to_owned)
            .or_else(|| {
                value
                    .strip_prefix('\'')
                    .and_then(|v| v.strip_suffix('\''))
                    .map(str::to_owned)
            })
    })
}

/// The `Timestep Sizes = <dt>` value of `case.sif` in `case_dir`, if present
/// and parseable (fixed-step exports; `None` on any problem).
fn timestep_size(case_dir: &Path) -> Option<f64> {
    let sif = std::fs::read_to_string(case_dir.join("case.sif")).ok()?;
    let line = sif.lines().find(|l| {
        l.trim_start()
            .to_ascii_lowercase()
            .starts_with("timestep sizes")
    })?;
    let value = line.split('=').nth(1)?.trim();
    value
        .split_whitespace()
        .next()?
        .parse::<f64>()
        .ok()
        .filter(|dt| dt.is_finite() && *dt > 0.0)
}

/// Reads the exported `mesh.nodes` coordinates (our node order).
///
/// File format (written by [`write_elmer_mesh`]): one node per line,
/// `<id> -1 <x> <y> <z>`.
fn read_mesh_nodes(case_dir: &Path) -> Result<Vec<Vec3>, ElmerError> {
    let path = case_dir.join("mesh.nodes");
    let text = std::fs::read_to_string(&path).map_err(|source| ElmerError::Io {
        path: path.display().to_string(),
        source,
    })?;
    let mut nodes = Vec::new();
    for line in text.lines() {
        let fields = line.split_whitespace().collect::<Vec<_>>();
        if fields.len() < 5 {
            continue; // blank / malformed line: the exported file has none
        }
        let parse = |f: &str| -> Result<f64, ElmerError> {
            f.parse::<f64>().map_err(|e| ElmerError::InvalidCase {
                path: path.display().to_string(),
                reason: format!("mesh node line \"{line}\" is not parseable: {e}"),
            })
        };
        nodes.push([parse(fields[2])?, parse(fields[3])?, parse(fields[4])?]);
    }
    if nodes.is_empty() {
        return Err(ElmerError::InvalidCase {
            path: path.display().to_string(),
            reason: "mesh.nodes carries no coordinates".to_owned(),
        });
    }
    Ok(nodes)
}

/// Relative tolerance of the coordinate-based node matching: coordinates are
/// quantized to this many significant decimal digits (9 covers Elmer's
/// binary-exact doubles and ASCII output written with more digits; exported
/// node coordinates are distinct at spacings far above 1e-9 relative).
const COORD_SIGNIFICANT_DIGITS: usize = 9;

/// Quantized coordinate key used for the node matching table.
fn coord_key(coords: &[f64]) -> String {
    coords
        .iter()
        .map(|v| format!("{:.*e}", COORD_SIGNIFICANT_DIGITS - 1, v))
        .collect::<Vec<_>>()
        .join(",")
}

/// Maps Elmer's VTU node order onto our exported mesh order.
///
/// Returns `vtu_index -> our_node_index`. The fast path is the identity: for
/// our identity-ordered serial export Elmer's VTU lists the nodes in our
/// order, which is verified coordinate-by-coordinate. When that check fails
/// (a reordered or renumbered output), the nodes are matched through a
/// quantized-coordinate table, which requires a bijection.
///
/// # Errors
/// [`ElmerError::VtuParse`] when the counts differ or no unambiguous mapping
/// exists.
fn node_order_map(
    vtu_points: &[f64],
    our_nodes: &[Vec3],
    vtu_path: &Path,
) -> Result<Vec<usize>, ElmerError> {
    let n_points = vtu_points.len() / 3;
    if !vtu_points.len().is_multiple_of(3) {
        return Err(ElmerError::VtuParse {
            path: vtu_path.display().to_string(),
            message: format!(
                "the Points array has {} values, not a multiple of 3",
                vtu_points.len()
            ),
        });
    }
    if n_points != our_nodes.len() {
        return Err(ElmerError::VtuParse {
            path: vtu_path.display().to_string(),
            message: format!(
                "the VTU output has {n_points} points but the exported mesh has {} nodes",
                our_nodes.len()
            ),
        });
    }

    let vtu_coord = |i: usize| {
        [
            vtu_points[3 * i],
            vtu_points[3 * i + 1],
            vtu_points[3 * i + 2],
        ]
    };

    // Fast path: identity order.
    let identity = (0..n_points).all(|i| coord_key(&vtu_coord(i)) == coord_key(&our_nodes[i]));
    if identity {
        return Ok((0..n_points).collect());
    }

    // Non-identity order: build a quantized-coordinate lookup of our nodes.
    let mut table: HashMap<String, usize> = HashMap::with_capacity(our_nodes.len());
    for (i, node) in our_nodes.iter().enumerate() {
        if table.insert(coord_key(node), i).is_some() {
            return Err(ElmerError::VtuParse {
                path: vtu_path.display().to_string(),
                message: format!(
                    "the exported mesh has duplicate node coordinates (node {}), \
                     so the output order cannot be matched uniquely",
                    i + 1
                ),
            });
        }
    }
    let mut used = vec![false; our_nodes.len()];
    let mut order = Vec::with_capacity(n_points);
    for i in 0..n_points {
        let our = table
            .get(&coord_key(&vtu_coord(i)))
            .copied()
            .ok_or_else(|| ElmerError::VtuParse {
                path: vtu_path.display().to_string(),
                message: format!(
                    "VTU point {i} does not match any exported node coordinate (within \
                         {COORD_SIGNIFICANT_DIGITS} significant digits); the output node order \
                         cannot be resolved"
                ),
            })?;
        if used[our] {
            return Err(ElmerError::VtuParse {
                path: vtu_path.display().to_string(),
                message: format!(
                    "two VTU points map to exported node {}; the output node order cannot \
                     be resolved uniquely",
                    our + 1
                ),
            });
        }
        used[our] = true;
        order.push(our);
    }
    tracing::debug!(
        points = n_points,
        "Elmer's VTU node order differs from the exported order; matched by coordinate"
    );
    Ok(order)
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::case::Case;
    use fema_core::case::schema::MaterialAssignment;
    use fema_core::groups::GroupDef;
    use fema_core::ids::EntityTag;
    use fema_core::material::{Conductivity, ElasticModel, MaterialLibrary, MaterialRecord};
    use fema_core::{resolve_groups, resolve_materials};
    use fema_testkit::box_mesh::{self, BoxMeshSpec};
    use fema_testkit::cases::{ambient_temperature, face_group, volume_group};

    use super::*;

    /// Assignment for the box unit cube: isotropic aluminium-like conductor.
    fn conductor(groups: Vec<String>, emissivity: Option<f64>) -> MaterialAssignment {
        MaterialAssignment {
            name: "alu".to_owned(),
            groups,
            orientation: None,
            properties: MaterialRecord {
                model: Some(ElasticModel::Isotropic),
                density: Some(2700.0),
                youngs_modulus: Some(210.0e9),
                poisson_ratio: Some(0.3),
                conductivity: Some(Conductivity::Isotropic(167.0)),
                specific_heat: Some(896.0),
                emissivity,
                ..MaterialRecord::default()
            },
        }
    }

    /// Groups of a unit box: hot = x-min, cold = y-min, side = z-min,
    /// tip = x-max, rad = z-max, body = the volume.
    fn box_groups() -> BTreeMap<String, GroupDef> {
        let face = |tags: &[EntityTag]| face_group(tags);
        BTreeMap::from([
            ("hot".to_owned(), face(&[1])),
            ("cold".to_owned(), face(&[3])),
            ("side".to_owned(), face(&[5])),
            ("tip".to_owned(), face(&[2])),
            ("rad".to_owned(), face(&[6])),
            ("body".to_owned(), volume_group(&[1])),
        ])
    }

    fn time_spec() -> fema_core::case::TimeSpec {
        fema_core::case::TimeSpec {
            initial_temperature: Some(ambient_temperature()),
            end: 10.0,
            step: 0.5,
            scheme: TimeScheme::BackwardEuler,
            output_times: vec![1.0, 10.0],
            output_every: None,
            write_interval: None,
            max_courant: None,
        }
    }

    /// Steady box case exercising every thermal BC, one non-thermal BC, and
    /// both load kinds.
    fn steady_case() -> Case {
        let materials = vec![conductor(Vec::new(), Some(0.1))];
        let bcs = vec![
            BcSpec::Temperature {
                group: "hot".to_owned(),
                value: ambient_temperature() + 50.0,
            },
            BcSpec::Convection {
                group: "cold".to_owned(),
                h: 25.0,
                ambient: ambient_temperature(),
            },
            BcSpec::Fixed {
                group: "side".to_owned(),
            },
            BcSpec::HeatFlux {
                group: "tip".to_owned(),
                flux: 5000.0,
            },
            BcSpec::Radiation {
                group: "rad".to_owned(),
                emissivity: Some(0.85),
                ambient: ambient_temperature(),
            },
        ];
        let loads = vec![
            LoadSpec::VolumeHeat {
                group: "body".to_owned(),
                power_density: 1.0e6,
            },
            LoadSpec::SurfaceHeat {
                group: "tip".to_owned(),
                power: 10.0,
            },
        ];
        fema_testkit::cases::thermal_steady_case("elmer_box", box_groups(), materials, bcs, loads)
    }

    /// Case + mesh + resolved groups/materials, kept alive together so a
    /// [`FemInput`] can borrow from all of them.
    struct Fixture {
        case: Case,
        mesh: Mesh,
        groups: fema_core::groups::ResolvedGroups,
        materials: fema_core::assign::ElementMaterials,
    }

    impl Fixture {
        fn new(case: Case, mesh: Mesh) -> Self {
            let groups = resolve_groups(&mesh, &case.groups).expect("box groups must resolve");
            let materials = resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline materials must resolve");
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
    }

    /// A 2×1×1-cell unit box: 45 nodes, 12 tets, 20 boundary tris.
    fn box_input() -> (Case, Mesh) {
        let case = steady_case();
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 1, 1],
        });
        (case, mesh)
    }

    const BOX_NODES: usize = 45;
    const BOX_TETS: usize = 12;
    const BOX_TRIS: usize = 20;

    #[test]
    fn sif_snapshot() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let sif = sif_text(&fixture.input()).expect("steady box SIF must render");
        insta::assert_snapshot!(sif);
    }

    #[test]
    fn mesh_files_are_consistent_with_header() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let input = fixture.input();

        let header = header_text(&fixture.mesh);
        let mut lines = header.lines();
        let first = lines.next().expect("header line 1");
        assert_eq!(
            first.split_whitespace().collect::<Vec<_>>(),
            vec![
                BOX_NODES.to_string(),
                BOX_TETS.to_string(),
                BOX_TRIS.to_string()
            ]
        );
        assert_eq!(lines.next().expect("header line 2"), "2");
        assert_eq!(lines.next().expect("header line 3"), "306 20");
        assert_eq!(lines.next().expect("header line 4"), "510 12");

        assert_eq!(
            nodes_text(&fixture.mesh).expect("nodes").lines().count(),
            BOX_NODES
        );
        assert_eq!(
            elements_text(&input).expect("elements").lines().count(),
            BOX_TETS
        );
        let parents = tri_parents(&fixture.mesh).expect("parents");
        assert_eq!(
            boundary_text(&input, &parents)
                .expect("boundary")
                .lines()
                .count(),
            BOX_TRIS
        );

        // Every exterior box face tri has exactly one parent; the boundary
        // file's parents must be 1-based bulk ids in range.
        for [p1, p2] in parents {
            assert!((1..=BOX_TETS as u32).contains(&p1));
            assert_eq!(p2, 0, "box boundary faces are all exterior");
        }
    }

    #[test]
    fn write_elmer_mesh_produces_the_four_files() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let dir = tempfile::tempdir().expect("tempdir");
        write_elmer_mesh(&fixture.input(), dir.path()).expect("mesh export");

        for name in [
            "mesh.header",
            "mesh.nodes",
            "mesh.elements",
            "mesh.boundary",
        ] {
            let path = dir.path().join(name);
            assert!(path.is_file(), "{name} missing");
        }

        let header = std::fs::read_to_string(dir.path().join("mesh.header")).expect("header");
        let counts: Vec<usize> = header
            .lines()
            .next()
            .expect("header line 1")
            .split_whitespace()
            .map(|v| v.parse().expect("count"))
            .collect();
        assert_eq!(counts, vec![BOX_NODES, BOX_TETS, BOX_TRIS]);

        let n_nodes = std::fs::read_to_string(dir.path().join("mesh.nodes"))
            .expect("nodes")
            .lines()
            .count();
        assert_eq!(n_nodes, counts[0]);
        let n_bulk = std::fs::read_to_string(dir.path().join("mesh.elements"))
            .expect("elements")
            .lines()
            .count();
        assert_eq!(n_bulk, counts[1]);
        let n_boundary = std::fs::read_to_string(dir.path().join("mesh.boundary"))
            .expect("boundary")
            .lines()
            .count();
        assert_eq!(n_boundary, counts[2]);
    }

    #[test]
    fn bc_numbers_cover_all_boundary_tris() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let plan = bc_plan(&fixture.input()).expect("bc plan");

        // Faces 1,3,5,2,6 get BCs 1,2,3,4,5; the surface-heat load on face 2
        // only claims tris not already claimed (none) → number 6 unused.
        assert_eq!(plan.surface_heat_numbers, vec![None, Some(6)]);
        assert_eq!(
            plan.surface_heat_numbers.iter().flatten().max(),
            Some(&6),
            "all case BCs + the surface-heat load = 6 BC numbers"
        );
        assert!(plan.tri_bc.iter().all(|&bc| bc <= 6));
        assert!(plan.tri_bc.contains(&0), "no BC covers face 4 (y-max)");
    }

    #[test]
    fn surface_heat_load_converts_power_per_area() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let input = fixture.input();
        let resolved = group(&input, "tip", "load[1]").expect("tip group");
        let area = group_area(&fixture.mesh, &resolved.tris);
        assert_relative_eq!(area, 1.0, epsilon = 1e-12);
        let sif = sif_text(&input).expect("sif");
        assert!(sif.contains("Heat Flux = 10.0"), "10 W over 1 m² → 10 W/m²");
    }

    #[test]
    fn transient_sif_carries_time_table_and_initial_condition() {
        let case = fema_testkit::cases::thermal_transient_case(
            "elmer_transient",
            time_spec(),
            box_groups(),
            vec![conductor(Vec::new(), None)],
            vec![BcSpec::Temperature {
                group: "hot".to_owned(),
                value: 400.0,
            }],
            Vec::new(),
        );
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh.clone());
        let sif = sif_text(&fixture.input()).expect("transient SIF");
        assert!(sif.contains("Simulation Type = Transient"));
        assert!(sif.contains("Timestep Intervals = 20"));
        assert!(sif.contains("Timestep Sizes = 0.5"));
        assert!(sif.contains("Timestepping Method = BDF"));
        assert!(sif.contains("BDF Order = 1"));
        assert!(sif.contains("Initial Condition 1"));
        assert!(sif.contains("Temperature = 298.15"));
        // Backward Euler without a Crank-Nicolson marker.
        assert!(!sif.contains("Crank-Nicolson"));

        // Crank-Nicolson scheme spelling.
        let cn_case = fema_testkit::cases::thermal_transient_case(
            "elmer_cn",
            fema_core::case::TimeSpec {
                scheme: TimeScheme::CrankNicolson,
                ..time_spec()
            },
            box_groups(),
            vec![conductor(Vec::new(), None)],
            Vec::new(),
            Vec::new(),
        );
        let cn_fixture = Fixture::new(cn_case, mesh.clone());
        let cn_sif = sif_text(&cn_fixture.input()).expect("CN SIF");
        assert!(cn_sif.contains("Timestepping Method = Crank-Nicolson"));
        assert!(!cn_sif.contains("BDF Order"));
    }

    #[test]
    fn steady_export_omits_missing_capacity_with_comment() {
        let case = fema_testkit::cases::thermal_steady_case(
            "elmer_sparse_material",
            box_groups(),
            vec![MaterialAssignment {
                name: "bare".to_owned(),
                groups: Vec::new(),
                orientation: None,
                properties: MaterialRecord {
                    model: Some(ElasticModel::Isotropic),
                    density: Some(2700.0),
                    youngs_modulus: Some(210.0e9),
                    poisson_ratio: Some(0.3),
                    conductivity: Some(Conductivity::Isotropic(50.0)),
                    ..MaterialRecord::default()
                },
            }],
            vec![BcSpec::Temperature {
                group: "hot".to_owned(),
                value: 400.0,
            }],
            Vec::new(),
        );
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let sif = sif_text(&fixture.input()).expect("SIF");
        assert!(sif.contains("Heat Conductivity = 50.0"));
        assert!(sif.contains("Density = 2700.0"));
        assert!(sif.contains("! Heat Capacity not set in the case file"));
        assert!(
            !sif.contains("Heat Capacity = "),
            "no capacity value emitted"
        );
    }

    #[test]
    fn orthotropic_conductivity_writes_tensor() {
        let mut material = conductor(Vec::new(), None);
        material.properties.conductivity = Some(Conductivity::Orthotropic([2.0, 3.0, 5.0]));
        let case = fema_testkit::cases::thermal_steady_case(
            "elmer_ortho",
            box_groups(),
            vec![material],
            vec![BcSpec::Temperature {
                group: "hot".to_owned(),
                value: 400.0,
            }],
            Vec::new(),
        );
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let sif = sif_text(&fixture.input()).expect("SIF");
        assert!(
            sif.contains("Heat Conductivity(3,3) = 2.0 0.0 0.0 0.0 3.0 0.0 0.0 0.0 5.0"),
            "diagonal orthotropic tensor with no orientation"
        );
    }

    #[test]
    fn unknown_group_is_reported_with_case_path() {
        let mut case = steady_case();
        case.bcs[0] = BcSpec::Temperature {
            group: "ho".to_owned(),
            value: 400.0,
        };
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let err = sif_text(&fixture.input()).expect_err("unknown group");
        let msg = err.to_string();
        assert!(msg.contains("bc[0].group"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'hot'?"), "unexpected: {msg}");
    }

    /// An unknown group in the *second* BC names `bc[1].group` — the index
    /// follows the 0-based case position.
    #[test]
    fn unknown_group_in_second_bc_reports_zero_based_case_index() {
        let mut case = steady_case();
        case.bcs[1] = BcSpec::Temperature {
            group: "coold".to_owned(),
            value: 400.0,
        };
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let err = sif_text(&fixture.input()).expect_err("unknown group");
        let msg = err.to_string();
        assert!(msg.contains("bc[1].group"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'cold'?"), "unexpected: {msg}");
    }

    /// An unknown group in a load names `load[<0-based position>].group`.
    #[test]
    fn unknown_group_in_loads_reports_zero_based_case_index() {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });

        // The volume-heat load is the first load (position 0).
        let mut case = steady_case();
        case.loads[0] = LoadSpec::VolumeHeat {
            group: "bod".to_owned(),
            power_density: 1.0e6,
        };
        let err = sif_text(&Fixture::new(case, mesh.clone()).input())
            .expect_err("unknown volume-heat group");
        let msg = err.to_string();
        assert!(msg.contains("load[0]"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'body'?"), "unexpected: {msg}");

        // The surface-heat load is the second load (position 1).
        let mut case = steady_case();
        case.loads[1] = LoadSpec::SurfaceHeat {
            group: "ti".to_owned(),
            power: 10.0,
        };
        let err =
            sif_text(&Fixture::new(case, mesh).input()).expect_err("unknown surface-heat group");
        let msg = err.to_string();
        assert!(msg.contains("load[1].group"), "unexpected: {msg}");
        assert!(msg.contains("did you mean 'tip'?"), "unexpected: {msg}");
    }

    /// A non-finite BC value names `bc[<0-based position>].value`.
    #[test]
    fn non_finite_bc_value_reports_zero_based_case_index() {
        let mut case = steady_case();
        case.bcs[0] = BcSpec::Temperature {
            group: "hot".to_owned(),
            value: f64::NAN,
        };
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let err = sif_text(&fixture.input()).expect_err("non-finite value");
        let msg = err.to_string();
        assert!(msg.contains("bc[0].value"), "unexpected: {msg}");
        assert!(msg.contains("value must be finite"), "unexpected: {msg}");
    }

    /// A non-finite volume-heat power density names
    /// `load[<0-based position>].power_density`.
    #[test]
    fn non_finite_load_power_reports_zero_based_case_index() {
        let mut case = steady_case();
        case.loads[0] = LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: f64::INFINITY,
        };
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        let fixture = Fixture::new(case, mesh);
        let err = sif_text(&fixture.input()).expect_err("non-finite power density");
        let msg = err.to_string();
        assert!(msg.contains("load[0].power_density"), "unexpected: {msg}");
        assert!(msg.contains("value must be finite"), "unexpected: {msg}");
    }

    #[test]
    fn non_thermal_bc_section_carries_no_keys() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let sif = sif_text(&fixture.input()).expect("SIF");
        let section = sif
            .split("Boundary Condition 3")
            .nth(1)
            .expect("BC 3 exists")
            .split("End")
            .next()
            .expect("section body");
        assert!(section.contains("Target Boundaries(1) = 3"));
        assert!(section.contains("fixed condition"));
        assert!(!section.contains("Temperature ="), "no thermal keys");
    }

    #[test]
    fn volume_heat_load_gets_its_own_body_and_force() {
        let (case, mesh) = box_input();
        let fixture = Fixture::new(case, mesh);
        let sif = sif_text(&fixture.input()).expect("SIF");
        let elements = elements_text(&fixture.input()).expect("elements");
        // All 12 tets belong to the volume-heat body (1 material + load 1).
        assert!(
            elements
                .lines()
                .all(|l| l.split_whitespace().nth(1) == Some("2"))
        );
        assert!(sif.contains("Body 2"));
        assert!(sif.contains("Body Force 1"));
        assert!(sif.contains("Heat Source = 1000000.0"));
    }

    #[test]
    fn overlapping_volume_heat_loads_are_rejected() {
        let (mut case, mesh) = box_input();
        // Second volume-heat load on the same (whole-volume) group.
        case.loads.push(LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: 2.0e6,
        });
        let fixture = Fixture::new(case, mesh);
        let err = sif_text(&fixture.input()).expect_err("overlap");
        assert!(
            matches!(err, ElmerError::Unsupported(_)),
            "unexpected: {err}"
        );
        assert!(err.to_string().contains("overlap on tetrahedron"));
    }

    // --------------------------------------------------------------- M3-19 ---

    #[test]
    fn classify_elmer_line_detects_error_prefix() {
        use super::{ElmerLine, classify_elmer_line};
        // Verified from real ElmerSolver logs: `ERROR:: <Caller>: <message>`.
        assert_eq!(
            classify_elmer_line("ERROR:: LUDecomp: Matrix is singular."),
            ElmerLine::Error
        );
        assert_eq!(
            classify_elmer_line("  ERROR:: Load: FATAL"),
            ElmerLine::Error
        );
        assert_eq!(
            classify_elmer_line("MAIN: *** Elmer Solver: ALL DONE ***"),
            ElmerLine::Info
        );
        assert_eq!(
            classify_elmer_line("WARNING:: CompareToReferenceSolution: FAILED"),
            ElmerLine::Info,
            "warnings are not errors"
        );
        assert_eq!(
            classify_elmer_line("SOLVER TOTAL TIME(CPU,REAL):  0.13  0.60"),
            ElmerLine::Info
        );
    }

    /// Builds a minimal appended-raw `.vtu` in Elmer's output shape (see
    /// [`crate::vtu_reader`] for the documented layout).
    fn build_vtu(points: &[f64], temperature: &[f64]) -> Vec<u8> {
        fn declare(
            xml: &mut String,
            block: &mut Vec<u8>,
            name: &str,
            values: &[f64],
            comps: Option<usize>,
        ) {
            let mut data = Vec::new();
            for v in values {
                data.extend_from_slice(&v.to_le_bytes());
            }
            let count = u32::try_from(data.len()).expect("test sizes fit u32");
            let offset = block.len();
            block.extend_from_slice(&count.to_le_bytes());
            block.extend_from_slice(&data);
            let comps_attr = comps
                .map(|c| format!(" NumberOfComponents=\"{c}\""))
                .unwrap_or_default();
            let _ = writeln!(
                xml,
                "        <DataArray type=\"Float64\" Name=\"{name}\"{comps_attr} format=\"appended\" offset=\"{offset}\"/>"
            );
        }

        let n_points = points.len() / 3;
        let mut xml = String::from(
            r#"<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
"#,
        );
        let mut block = Vec::<u8>::new();
        let _ = writeln!(
            xml,
            "    <Piece NumberOfPoints=\"{n_points}\" NumberOfCells=\"1\">"
        );
        let _ = writeln!(xml, "      <PointData>");
        declare(&mut xml, &mut block, "Temperature", temperature, None);
        let _ = writeln!(xml, "      </PointData>");
        let _ = writeln!(xml, "      <Points>");
        declare(&mut xml, &mut block, "Points", points, Some(3));
        let _ = writeln!(xml, "      </Points>");
        let _ = writeln!(xml, "    </Piece>");
        let _ = writeln!(xml, "    <AppendedData encoding=\"raw\">");
        let _ = write!(xml, "_");
        let mut bytes = xml.into_bytes();
        bytes.extend_from_slice(&block);
        bytes.extend_from_slice(b"\n  </AppendedData>\n</UnstructuredGrid>\n</VTKFile>\n");
        bytes
    }

    /// A stub `ElmerSolver`: prints `stdout` and exits with `status`, writing
    /// nothing (the tests pre-place the output files it "would have" written).
    fn stub_elmer(script: &Path, stdout: &str, status: u32) -> PathBuf {
        let text = format!("#!/bin/sh\ncat <<'EOF'\n{stdout}EOF\nexit {status}\n");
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

    /// RunContext with the stub configured as Elmer.
    fn stub_ctx(program: &Path) -> RunContext {
        use fema_core::progress::{CancelToken, NullSink};
        RunContext {
            progress: std::sync::Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: fema_core::tools::ToolPaths {
                elmer: Some(program.to_path_buf()),
                ..fema_core::tools::ToolPaths::default()
            },
        }
    }

    /// A 2-node "mesh" in the exported `mesh.nodes` format.
    fn write_mesh_nodes(dir: &Path, nodes: &[Vec3]) {
        let mut text = String::new();
        for (i, &[x, y, z]) in nodes.iter().enumerate() {
            let _ = writeln!(text, "{} -1 {} {} {}", i + 1, x, y, z);
        }
        std::fs::write(dir.join("mesh.nodes"), text).expect("write mesh.nodes");
    }

    const TWO_NODES: [Vec3; 2] = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]];

    #[test]
    fn error_line_fails_even_with_exit_zero() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        let stdout = "MAIN: reading case\nERROR:: HeatSolve: could not open mesh\nMAIN: done\n";
        let program = stub_elmer(&dir.join("elmer-stub.sh"), stdout, 0);
        let err = run_elmer(dir, &stub_ctx(&program)).expect_err("ERROR line must fail");
        match err {
            ElmerError::Log { message, log_tail } => {
                assert!(message.contains("could not open mesh"), "{message}");
                assert!(log_tail.contains("MAIN: done"), "{log_tail}");
            }
            other => panic!("unexpected error: {other}"),
        }
    }

    #[test]
    fn nonzero_exit_is_a_process_error() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "STOP 1\n", 2);
        let err = run_elmer(dir, &stub_ctx(&program)).expect_err("non-zero exit must fail");
        assert!(
            matches!(err, ElmerError::Process(_)),
            "exit-code failures surface as Process: {err}"
        );
    }

    #[test]
    fn missing_case_dir_is_invalid_case() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path().join("does-not-exist");
        let ctx = stub_ctx(&dir.join("stub.sh"));
        let err = run_elmer(&dir, &ctx).expect_err("missing dir must fail");
        assert!(matches!(err, ElmerError::InvalidCase { .. }), "{err}");
    }

    #[test]
    fn missing_output_is_reported() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "all good\n", 0);
        let err = run_elmer(dir, &stub_ctx(&program)).expect_err("no vtu must fail");
        match err {
            ElmerError::MissingOutput { dir: d, reason } => {
                assert_eq!(d, dir);
                assert!(reason.contains("case_t"), "{reason}");
            }
            other => panic!("unexpected error: {other}"),
        }
    }

    #[test]
    fn successful_run_parses_temperature_in_mesh_order() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        // Elmer's identity order: T = 300 at node 1, 350 at node 2.
        std::fs::write(
            dir.join("case_t0001.vtu"),
            build_vtu(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0], &[300.0, 350.0]),
        )
        .expect("write vtu");
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "ok\n", 0);
        let result = run_elmer(dir, &stub_ctx(&program)).expect("run");
        assert_eq!(result.temperature, vec![300.0, 350.0]);
        assert_eq!(result.times, vec![0.0], "steady single step");
    }

    #[test]
    fn reordered_output_is_mapped_by_coordinates() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        // Elmer's VTU lists node 2 first: T = 350, 300.
        std::fs::write(
            dir.join("case_t0001.vtu"),
            build_vtu(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], &[350.0, 300.0]),
        )
        .expect("write vtu");
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "ok\n", 0);
        let result = run_elmer(dir, &stub_ctx(&program)).expect("run");
        assert_eq!(
            result.temperature,
            vec![300.0, 350.0],
            "values follow our mesh order, not the VTU order"
        );
    }

    #[test]
    fn pvd_gives_the_times() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        for (index, time) in [(1u64, 0.5f64), (2, 1.0)] {
            std::fs::write(
                dir.join(format!("case_t{index:04}.vtu")),
                build_vtu(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0], &[300.0, 350.0]),
            )
            .expect("write vtu");
            let _ = time;
        }
        std::fs::write(
            dir.join("case.pvd"),
            r#"<VTKFile type="Collection" version="0.1">
  <Collection>
    <DataSet timestep="0.5" part="0" file="case_t0001.vtu"/>
    <DataSet timestep="1" part="1" file="case_t0002.vtu"/>
  </Collection>
</VTKFile>
"#,
        )
        .expect("write pvd");
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "ok\n", 0);
        let result = run_elmer(dir, &stub_ctx(&program)).expect("run");
        assert_eq!(result.times, vec![0.5, 1.0], "times from the .pvd");
        assert_eq!(result.temperature, vec![300.0, 350.0], "last step");
    }

    #[test]
    fn transient_fallback_times_come_from_the_sif_dt() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        std::fs::write(
            dir.join("case.sif"),
            "Simulation\n  Timestep Sizes = 0.5\nEnd\n",
        )
        .expect("write sif");
        for index in [1u64, 2] {
            std::fs::write(
                dir.join(format!("case_t{index:04}.vtu")),
                build_vtu(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0], &[300.0, 350.0]),
            )
            .expect("write vtu");
        }
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "ok\n", 0);
        let result = run_elmer(dir, &stub_ctx(&program)).expect("run");
        assert_eq!(
            result.times,
            vec![0.5, 1.0],
            "index × dt from the case.sif 'Timestep Sizes' entry"
        );
    }

    #[test]
    fn node_count_mismatch_is_a_parse_error() {
        let temp = tempfile::tempdir().expect("tempdir");
        let dir = temp.path();
        write_mesh_nodes(dir, &TWO_NODES);
        std::fs::write(
            dir.join("case_t0001.vtu"),
            build_vtu(&[0.0, 0.0, 0.0], &[300.0]),
        )
        .expect("write vtu");
        let program = stub_elmer(&dir.join("elmer-stub.sh"), "ok\n", 0);
        let err = run_elmer(dir, &stub_ctx(&program)).expect_err("count mismatch");
        let msg = err.to_string();
        assert!(
            msg.contains("1 points but the exported mesh has 2"),
            "{msg}"
        );
    }

    /// Direct checks of [`node_order_map`] (identity fast path, permutation,
    /// bijection failure) without a stub run.
    #[test]
    fn node_order_map_identities_and_permutations() {
        let our = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0]];
        let path = Path::new("x.vtu");

        // Identity: coordinates in our order.
        let mut points = Vec::new();
        for node in &our {
            points.extend_from_slice(node);
        }
        assert_eq!(
            node_order_map(&points, &our, path).expect("identity"),
            vec![0, 1, 2]
        );

        // Reversed order: coordinate mapping.
        let mut reversed = Vec::new();
        for node in our.iter().rev() {
            reversed.extend_from_slice(node);
        }
        assert_eq!(
            node_order_map(&reversed, &our, path).expect("permutation"),
            vec![2, 1, 0]
        );

        // A coordinate that matches nothing fails cleanly.
        let mut broken = reversed.clone();
        broken[0] = 42.0;
        let err = node_order_map(&broken, &our, path).expect_err("unmatched coordinate");
        assert!(
            err.to_string().contains("does not match any exported node"),
            "{err}"
        );
    }

    // ------------------------------------------------- real ElmerSolver run ---

    /// Full slab run against the installed ElmerSolver (feature `test-elmer`).
    ///
    /// On the first real run, record the tested Elmer version in the module
    /// documentation's "Elmer version" section (probe it with
    /// `ctx.tools.version(Tool::Elmer)` or the log banner) and confirm:
    /// the `Solver 2` ResultOutput section keys, `Vtu Time Collection`, the
    /// `_t<index>.vtu` file naming and that the VTU node order is our
    /// identity order (the parser warns otherwise).
    #[test]
    #[cfg_attr(
        not(feature = "test-elmer"),
        ignore = "requires ElmerSolver: enable feature test-elmer"
    )]
    fn elmer_slab_center_temperature_matches_analytic() {
        use fema_testkit::require_tool;

        // First line: abort with the readable "Elmer not found ..." message
        // when the tool is missing (the feature alone is not enough).
        let _program = require_tool(Tool::Elmer);

        const T_HOT: f64 = 400.0;
        const T_COLD: f64 = 300.0;
        // Analytic 1D slab: fixed temperatures on x = 0 and x = 1 give a
        // linear profile, so the center is the arithmetic mean. Tolerance:
        // the task's 0.5 K, dominated by the iterative solver tolerance.
        const CENTER_ANALYTIC: f64 = (T_HOT + T_COLD) / 2.0;

        let case = fema_testkit::cases::thermal_steady_case(
            "elmer_slab",
            BTreeMap::from([
                (
                    "hot".to_owned(),
                    face_group(&[fema_testkit::box_mesh::face::XMIN]),
                ),
                (
                    "cold".to_owned(),
                    face_group(&[fema_testkit::box_mesh::face::XMAX]),
                ),
                ("body".to_owned(), volume_group(&[1])),
            ]),
            vec![conductor(Vec::new(), None)],
            vec![
                BcSpec::Temperature {
                    group: "hot".to_owned(),
                    value: T_HOT,
                },
                BcSpec::Temperature {
                    group: "cold".to_owned(),
                    value: T_COLD,
                },
            ],
            Vec::new(),
        );
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 0.2, 0.2],
            divisions: [8, 2, 2],
        });
        let fixture = Fixture::new(case, mesh);
        let input = fixture.input();

        let dir = tempfile::tempdir().expect("tempdir");
        write_elmer_mesh(&input, dir.path()).expect("mesh export");
        write_sif(&input, dir.path()).expect("sif export");

        let ctx = fema_core::progress::RunContext::new_silent();
        if let Ok(version) = ctx.tools.version(Tool::Elmer) {
            tracing::info!("ElmerSolver version under test: {version}");
        }
        let result = run_elmer(dir.path(), &ctx).expect("Elmer slab run");

        assert_eq!(result.times, vec![0.0], "steady state: one output step");
        assert_eq!(
            result.temperature.len(),
            input.mesh.nodes.len(),
            "one value per node"
        );

        // Center node: the exact double-grid point (0.5, 0.1, 0.1).
        let center = [0.5, 0.1, 0.1];
        let (idx, _) = input
            .mesh
            .nodes
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let da = (a[0] - center[0]).powi(2)
                    + (a[1] - center[1]).powi(2)
                    + (a[2] - center[2]).powi(2);
                let db = (b[0] - center[0]).powi(2)
                    + (b[1] - center[1]).powi(2)
                    + (b[2] - center[2]).powi(2);
                da.partial_cmp(&db).expect("finite distances")
            })
            .expect("non-empty mesh");
        assert!(
            approx::relative_eq!(input.mesh.nodes[idx][0], 0.5, epsilon = 1e-12),
            "the box mesher has a node exactly at the slab center"
        );
        let center_temp = result.temperature[idx];
        assert_relative_eq!(center_temp, CENTER_ANALYTIC, epsilon = 0.5);
    }
}
