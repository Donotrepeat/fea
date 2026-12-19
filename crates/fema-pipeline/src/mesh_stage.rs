//! Pipeline mesh stage — task M1-28 (contracts §15 step 4).
//!
//! The FEM part of `run_loaded`:
//!
//! 1. generate the Tet10 mesh (`fema_mesh::generate_mesh` — gmsh, or a
//!    pre-meshed `.msh` read directly per decision D8);
//! 2. compute the quality report (`fema_mesh::quality_report`) and store it
//!    as `mesh/quality.json` (written directly with `serde_json`;
//!    `ResultsDir` has no dedicated quality writer) plus the raw mesh
//!    arrays (`ResultsDir::write_mesh`);
//! 3. re-validate the case against the mesh's *actual* entity tags — a
//!    group referencing a face/volume/edge/vertex tag that the mesh does
//!    not have is an error here (before meshing there is no mesh, so the
//!    first validation cannot check tags);
//! 4. resolve the named groups (`resolve_groups`) and the per-element
//!    material table (`resolve_materials`).
//!
//! CFD analyses skip this stage entirely (task M5-18).

use std::sync::Arc;

use anyhow::anyhow;

use fema_core::assign::{ElementMaterials, resolve_materials};
use fema_core::case::{LoadedCase, MeshTags, ValidationContext};
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::{RunContext, Stage};
use fema_mesh::{MeshQualityReport, generate_mesh, quality_report};
use fema_post::ResultsDir;

use crate::error::PipelineError;

/// Everything `run_loaded` prepares before an analysis stage can start
/// (the internal bundle contracts §15 describes for the analysis stages).
pub(crate) struct Prepared {
    /// The loaded (and validated) case.
    pub case: LoadedCase,
    /// Results directory: `mesh/` holds the mesh arrays, the
    /// `mesh.geo`/`mesh.msh`/`gmsh.log` artifacts and `quality.json`.
    pub results: ResultsDir,
    /// The generated Tet10 mesh.
    pub mesh: Arc<Mesh>,
    /// Named groups resolved against the mesh.
    pub groups: ResolvedGroups,
    /// Per-tetrahedron material table.
    pub materials: ElementMaterials,
    /// Quality report (also stored as `mesh/quality.json`).
    pub quality: MeshQualityReport,
}

/// Runs the FEM mesh stage and returns the prepared analysis bundle.
///
/// Every failure is wrapped with its stage via
/// [`PipelineError::stage`](crate::error::PipelineError::stage); tag
/// re-validation failures are [`PipelineError::Validation`].
///
/// # Errors
/// See [`PipelineError`].
pub(crate) fn prepare(
    case: &LoadedCase,
    results: ResultsDir,
    library: &MaterialLibrary,
    ctx: &RunContext,
) -> Result<Prepared, PipelineError> {
    ctx.check()?;
    let mesh = generate_mesh(case, &results.path("mesh"), ctx)
        .map_err(|err| PipelineError::stage(Stage::Mesh, err))?;
    ctx.check()?;

    let quality = quality_report(&mesh);

    // `mesh/quality.json` (contracts §12.4): `ResultsDir` has no dedicated
    // quality writer, so the pipeline stores the serialized report itself.
    let quality_path = results.path("mesh/quality.json");
    let json = serde_json::to_string_pretty(&quality).map_err(|err| {
        PipelineError::stage(
            Stage::Mesh,
            anyhow!("serializing mesh quality report: {err}"),
        )
    })?;
    std::fs::write(&quality_path, json).map_err(|err| {
        PipelineError::stage(
            Stage::Mesh,
            anyhow!("writing {}: {err}", quality_path.display()),
        )
    })?;
    results.write_mesh(&mesh).map_err(|err| {
        PipelineError::stage(Stage::Mesh, anyhow!("writing the mesh arrays: {err}"))
    })?;

    // Re-validate with the mesh's actual entity tags: a group referencing a
    // face/volume/edge/vertex tag the mesh does not have is an error now.
    let mesh_tags = MeshTags {
        faces: mesh.face_tags(),
        volumes: mesh.volume_tags(),
        edges: mesh.curve_tags(),
        vertices: mesh.vertex_tags(),
    };
    let report = case.case.validate(&ValidationContext {
        library,
        case_dir: Some(&case.dir),
        mesh_tags: Some(mesh_tags),
    });
    if report.has_errors() {
        return Err(PipelineError::Validation(report));
    }

    let groups = resolve_groups(&mesh, &case.case.groups)
        .map_err(|err| PipelineError::stage(Stage::Mesh, err))?;
    let materials = resolve_materials(&case.case, &mesh, &groups, library)
        .map_err(|err| PipelineError::stage(Stage::Mesh, err))?;

    Ok(Prepared {
        case: case.clone(),
        results,
        mesh: Arc::new(mesh),
        groups,
        materials,
        quality,
    })
}
