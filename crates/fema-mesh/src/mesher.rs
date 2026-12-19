//! Gmsh Tet10 meshing — task M1-25 (contracts §8.3, decision D1/D8).
//!
//! [`generate_mesh`] is the FEM meshing pipeline for one case:
//!
//! 1. [`prepare_geometry_file`] (M1-21) resolves the geometry file against
//!    the case directory and, for STL input, checks watertightness and
//!    applies `[geometry] stl_scale`, returning the [`GeometryKind`] and the
//!    absolute file to embed;
//! 2. a `.msh` geometry (decision D8) is *pre-meshed input*: it is read
//!    directly, no gmsh is run;
//! 3. otherwise the shared import snippet (`import_snippet`, M1-21 — the
//!    tags must match the geometry preview!) plus the meshing options from
//!    `[mesh]` (`mesh_script`, M1-24) are written to `<work_dir>/mesh.geo`;
//! 4. `run_gmsh(.., ["-3"], <work_dir>/mesh.msh, <work_dir>/gmsh.log)` meshes
//!    it — `-3` overrides the runner's default `-2` because gmsh processes
//!    options in order;
//! 5. the output is parsed (`read_msh`), converted ([`mesh_from_msh`]),
//!    normalized (`fix_orientation` + `link_boundary`) and validated.
//!
//! Everything is reported through `ctx.stage(Stage::Mesh, …)`; the
//! `mesh.geo`, `mesh.msh` and `gmsh.log` artifacts stay in `work_dir` (the
//! pipeline points `work_dir` at `<results>/mesh`).

use std::path::Path;

use tracing::{debug, info};

use fema_core::case::{GeometrySpec, LoadedCase};
use fema_core::mesh::Mesh;
use fema_core::progress::{RunContext, Stage};
use fema_geometry::error::GeometryError;
use fema_geometry::{
    GeometryKind, default_thread_count, import_snippet, prepare_geometry_file, read_msh, run_gmsh,
};

use crate::convert::mesh_from_msh;
use crate::error::MeshGenError;
use crate::script::mesh_script;

/// Default `[geometry] stl_feature_angle` [deg] (contracts §5; STL input
/// only, the feature edge angle of gmsh's `ClassifySurfaces`).
const DEFAULT_STL_FEATURE_ANGLE: f64 = 40.0;

/// Generates the FEM mesh for `case` into `work_dir` (contracts §8.3).
///
/// Writes `<work_dir>/mesh.geo`, runs gmsh and parses
/// `<work_dir>/mesh.msh`; a pre-meshed `.msh` geometry (decision D8) is read
/// directly without running gmsh — in that case no `[mesh]` table is needed.
/// The returned mesh is normalized (all tets positively oriented, boundary
/// triangles linked to their owning tetrahedron and oriented outwards) and
/// validated.
///
/// # Errors
/// [`MeshGenError::Spec`] from the `[mesh]` table handling, [`MeshGenError::Geometry`]
/// for the geometry import / MSH reading, [`MeshGenError::Gmsh`] for gmsh
/// failures, [`MeshGenError::FirstOrder`] / [`MeshGenError::Empty`] /
/// [`MeshGenError::Mesh`] from the conversion and normalization, and
/// [`MeshGenError::Io`] for script/log file I/O.
pub fn generate_mesh(
    case: &LoadedCase,
    work_dir: &Path,
    ctx: &RunContext,
) -> Result<Mesh, MeshGenError> {
    ctx.stage_with_summary(Stage::Mesh, || {
        match generate_mesh_inner(case, work_dir, ctx) {
            Ok(mesh) => {
                let summary = format!(
                    "{} nodes, {} tets, {} boundary faces",
                    mesh.n_nodes(),
                    mesh.n_tets(),
                    mesh.tris.len()
                );
                (Ok::<Mesh, MeshGenError>(mesh), Some(summary))
            }
            Err(err) => (Err(err), None),
        }
    })
}

/// Body of [`generate_mesh`] (kept separate so the stage wrapper stays a
/// one-liner).
fn generate_mesh_inner(
    case: &LoadedCase,
    work_dir: &Path,
    ctx: &RunContext,
) -> Result<Mesh, MeshGenError> {
    let spec: &GeometrySpec = &case.case.geometry;
    let (kind, file) = prepare_geometry_file(spec, &case.dir, work_dir)?;

    let msh = match kind {
        GeometryKind::Msh => {
            // Decision D8: a pre-meshed input skips gmsh entirely.
            info!(source = %file.display(), "pre-meshed geometry: reading .msh directly (no gmsh run)");
            read_msh(&file).map_err(|err| MeshGenError::from(GeometryError::from(err)))?
        }
        GeometryKind::Step | GeometryKind::Stl => {
            std::fs::create_dir_all(work_dir)?;

            let threads = case
                .case
                .solver
                .threads
                .unwrap_or_else(default_thread_count);
            let feature_angle = spec.stl_feature_angle.unwrap_or(DEFAULT_STL_FEATURE_ANGLE);
            let script = mesh_script(
                &case.case,
                &import_snippet(kind, &file, feature_angle),
                threads,
            )?;
            let script_path = work_dir.join("mesh.geo");
            std::fs::write(&script_path, &script)?;
            debug!(script = %script_path.display(), "mesh script written");

            let out = work_dir.join("mesh.msh");
            let log = work_dir.join("gmsh.log");
            ctx.progress(Stage::Mesh, None, "running gmsh 3D meshing");
            // `-3` is appended last so it overrides the runner's default
            // `-2` (gmsh processes options in order, M1-21).
            run_gmsh(&script_path, &[String::from("-3")], &out, &log, ctx)?;

            info!(mesh = %out.display(), "parsing gmsh output");
            read_msh(&out).map_err(|err| MeshGenError::from(GeometryError::from(err)))?
        }
    };

    let mut mesh = mesh_from_msh(&msh)?;
    ctx.progress(Stage::Mesh, None, "orienting and validating the mesh");
    mesh.normalize()?;
    mesh.validate()?;

    info!(
        nodes = mesh.n_nodes(),
        tets = mesh.tets.len(),
        tris = mesh.tris.len(),
        faces = mesh.face_tags().len(),
        "FEM mesh generated"
    );
    Ok(mesh)
}
