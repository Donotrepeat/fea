//! Results-directory store — contracts §12.4.
//!
//! A results directory looks like
//!
//! ```text
//! <case-dir>/<case-name>.results/
//! ├── manifest.json              # ResultsManifest
//! ├── case.toml                  # verbatim copy of the input case (written by the pipeline)
//! ├── summary.json               # Summary (§12.3)
//! ├── mesh/                      # mesh.json + raw arrays (+ patches.json for CFD meshes)
//! ├── fields/<step-id>/<field-name>.f64
//! ├── vtk/  logs/  report/       # filled by later tasks
//! ```
//!
//! Raw arrays are little-endian with no header: `*.f64` holds plain
//! `f64::to_le_bytes` values, `*.u32` / `*.u8` the corresponding integers.
//! Because values are stored as raw bytes (never formatted through text),
//! every bit pattern — including `NaN` — round-trips exactly.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use fema_core::case::AnalysisKind;
use fema_core::ids::Vec3;
use fema_core::mesh::{Mesh, TriParent};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};

use crate::error::StoreError;
use crate::results::{
    Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch, UnstructuredMesh,
};
use crate::summary::Summary;

/// On-disk format version of the results directory (contracts §12.4).
pub const FORMAT_VERSION: u32 = 1;

/// `mesh_kind` value for Tet10 FEM meshes.
pub const MESH_KIND_TET10: &str = "tet10";
/// `mesh_kind` value for unstructured CFD meshes.
pub const MESH_KIND_UNSTRUCTURED: &str = "unstructured";

/// `mesh/mesh.json`: mesh kind, element counts, and the raw-array files
/// (contracts §12.4).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshHeader {
    /// `"tet10"` or `"unstructured"`.
    pub kind: String,
    /// Named counts, e.g. `n_nodes`, `n_tets` (Tet10) or `n_points`,
    /// `n_cells`, `n_patches` (unstructured).
    pub counts: BTreeMap<String, u64>,
    /// Root-relative paths of the top-level raw arrays; per-patch files are
    /// listed in `mesh/patches.json`.
    pub files: Vec<String>,
}

/// One entry of `mesh/patches.json`: a stored [`SurfacePatch`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PatchEntry {
    /// Original patch name (e.g. the OpenFOAM patch name).
    pub name: String,
    /// Directory under the results root holding this patch's arrays
    /// (`points.f64`, `connectivity.u32`, `offsets.u32`, `cell_types.u8`,
    /// `point_fields/`, `cell_fields/`).
    pub dir: String,
    /// Point-data fields of the patch.
    pub point_fields: Vec<FieldEntry>,
    /// Cell-data fields of the patch.
    pub cell_fields: Vec<FieldEntry>,
}

/// One stored field in the manifest: name, location, component count, and the
/// file that holds the raw array.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FieldEntry {
    /// Field name (the original, unsanitized name).
    pub name: String,
    /// Where the data lives.
    pub location: Location,
    /// Components per entity.
    pub components: usize,
    /// Root-relative file path of the raw array (e.g.
    /// `fields/static/displacement.f64`).
    pub file: String,
}

/// One stored step in the manifest.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StepEntry {
    /// Step identifier (e.g. `"static"`, `"mode_001"`, `"t_000010"`).
    pub id: String,
    /// Human-readable label.
    pub label: String,
    /// Physical time [s], if any.
    pub time: Option<f64>,
    /// Natural frequency [Hz], if any.
    pub frequency_hz: Option<f64>,
    /// Fields stored for this step.
    pub fields: Vec<FieldEntry>,
}

/// `manifest.json`: index of everything stored in a results directory
/// (contracts §12.4).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResultsManifest {
    /// On-disk format version (see [`FORMAT_VERSION`]).
    pub format_version: u32,
    /// `fema` crate version that wrote the directory.
    pub fema_version: String,
    /// Case name from `[case] name`.
    pub case_name: String,
    /// Analysis kind that produced the results.
    pub analysis: AnalysisKind,
    /// Creation time, RFC 3339.
    pub created_utc: String,
    /// `"tet10"` or `"unstructured"`.
    pub mesh_kind: String,
    /// One entry per stored step.
    pub steps: Vec<StepEntry>,
    /// Relative paths of VTK files (filled by task M1-19).
    pub vtk_files: Vec<String>,
    /// Relative paths of report files (filled by fema-report).
    pub report_files: Vec<String>,
}

/// A results directory: `<case-dir>/<case-name>.results/` with the layout of
/// contracts §12.4.
#[derive(Debug, Clone)]
pub struct ResultsDir {
    /// Results-directory root path.
    pub root: PathBuf,
}

impl ResultsDir {
    /// Creates (or reuses) a results directory and its `mesh`, `fields`,
    /// `vtk`, `logs` and `report` subdirectories. Existing files are left in
    /// place — `report/` and `logs/` are never wiped.
    ///
    /// # Errors
    /// [`StoreError::Io`] if a directory cannot be created.
    pub fn create(root: &Path) -> Result<Self, StoreError> {
        let dir = Self {
            root: root.to_path_buf(),
        };
        for sub in ["mesh", "fields", "vtk", "logs", "report"] {
            dir.ensure_dir(sub)?;
        }
        Ok(dir)
    }

    /// Opens an existing results directory (the path must exist and be a
    /// directory; the manifest may not have been written yet).
    ///
    /// # Errors
    /// [`StoreError::Io`] if the path does not exist, or
    /// [`StoreError::Format`] if it is not a directory.
    pub fn open(root: &Path) -> Result<Self, StoreError> {
        let metadata = fs::metadata(root).map_err(|e| StoreError::io(root, e))?;
        if !metadata.is_dir() {
            return Err(StoreError::format(root, "not a directory"));
        }
        Ok(Self {
            root: root.to_path_buf(),
        })
    }

    /// Joins a root-relative path (e.g. `"fields/static/p.f64"`) onto the
    /// results-directory root.
    #[must_use]
    pub fn path(&self, rel: &str) -> PathBuf {
        self.root.join(rel)
    }

    /// Writes a Tet10 mesh into `mesh/`: `mesh.json` plus the raw arrays
    /// `nodes.f64`, `tets.u32`, `tet_volume.u32`, `tris.u32`, `tri_face.u32`,
    /// `tri_parent.u32`, `lines.u32`, `line_curve.u32`, `points.u32`,
    /// `point_vertex.u32`.
    ///
    /// # Errors
    /// [`StoreError::Io`] / [`StoreError::Json`] if a file cannot be written;
    /// [`StoreError::Format`] if the mesh violates the store's length
    /// invariants (`tri_parent`/`tri_face`/`tet_volume`/... must match the
    /// element counts — call `Mesh::normalize` first), so a mesh that cannot
    /// be read back is never written in the first place.
    pub fn write_mesh(&self, mesh: &Mesh) -> Result<(), StoreError> {
        // Same invariants `read_tet10` enforces, checked up front: writing
        // a mesh the reader would reject produces an unreadable directory
        // with no error at write time.
        let mismatches: [(&str, usize, usize); 5] = [
            ("tet_volume", mesh.tet_volume.len(), mesh.tets.len()),
            ("tri_face", mesh.tri_face.len(), mesh.tris.len()),
            ("tri_parent", mesh.tri_parent.len(), mesh.tris.len()),
            ("line_curve", mesh.line_curve.len(), mesh.lines.len()),
            ("point_vertex", mesh.point_vertex.len(), mesh.points.len()),
        ];
        for (array, len, expected) in mismatches {
            if len != expected {
                return Err(StoreError::format(
                    &self.path(&format!("mesh/{array}.u32")),
                    format!(
                        "{array} has {len} entries but the mesh has {expected} elements; \
                         run `Mesh::normalize` to link boundary entities before storing"
                    ),
                ));
            }
        }

        self.ensure_dir("mesh")?;

        let nodes: Vec<f64> = mesh.nodes.iter().flat_map(|p| p.iter()).copied().collect();
        write_f64(&self.path("mesh/nodes.f64"), &nodes)?;
        let tets: Vec<u32> = mesh.tets.iter().flat_map(|t| t.iter()).copied().collect();
        write_u32(&self.path("mesh/tets.u32"), &tets)?;
        write_u32(&self.path("mesh/tet_volume.u32"), &mesh.tet_volume)?;
        let tris: Vec<u32> = mesh.tris.iter().flat_map(|t| t.iter()).copied().collect();
        write_u32(&self.path("mesh/tris.u32"), &tris)?;
        write_u32(&self.path("mesh/tri_face.u32"), &mesh.tri_face)?;
        let tri_parents: Vec<u32> = mesh
            .tri_parent
            .iter()
            .flat_map(|p| [p.tet, u32::from(p.local_face)])
            .collect();
        write_u32(&self.path("mesh/tri_parent.u32"), &tri_parents)?;
        let lines: Vec<u32> = mesh.lines.iter().flat_map(|l| l.iter()).copied().collect();
        write_u32(&self.path("mesh/lines.u32"), &lines)?;
        write_u32(&self.path("mesh/line_curve.u32"), &mesh.line_curve)?;
        write_u32(&self.path("mesh/points.u32"), &mesh.points)?;
        write_u32(&self.path("mesh/point_vertex.u32"), &mesh.point_vertex)?;

        const FILES: [&str; 10] = [
            "mesh/nodes.f64",
            "mesh/tets.u32",
            "mesh/tet_volume.u32",
            "mesh/tris.u32",
            "mesh/tri_face.u32",
            "mesh/tri_parent.u32",
            "mesh/lines.u32",
            "mesh/line_curve.u32",
            "mesh/points.u32",
            "mesh/point_vertex.u32",
        ];
        let header = MeshHeader {
            kind: MESH_KIND_TET10.to_owned(),
            counts: BTreeMap::from([
                ("n_nodes", mesh.n_nodes() as u64),
                ("n_tets", mesh.n_tets() as u64),
                ("n_tris", mesh.tris.len() as u64),
                ("n_lines", mesh.lines.len() as u64),
                ("n_points", mesh.points.len() as u64),
            ])
            .into_iter()
            .map(|(k, v)| (k.to_owned(), v))
            .collect(),
            files: FILES.iter().map(|f| (*f).to_owned()).collect(),
        };
        write_json(&self.path("mesh/mesh.json"), &header)
    }

    /// Reads back a Tet10 mesh written by [`ResultsDir::write_mesh`].
    ///
    /// # Errors
    /// [`StoreError::Format`] naming the file if the mesh kind is not
    /// `"tet10"`, an array length is inconsistent, or a node index is out of
    /// range; [`StoreError::Io`] / [`StoreError::Json`] for low-level errors.
    pub fn read_mesh(&self) -> Result<Mesh, StoreError> {
        self.read_tet10()
    }

    /// Writes an unstructured mesh and its boundary patches into `mesh/`:
    /// `mesh.json` with the top-level arrays plus `patches.json` and one
    /// directory per patch under `mesh/patches/`.
    ///
    /// Patch and field names are sanitized for use as directory/file names
    /// (anything outside `[A-Za-z0-9._-]` becomes `_`); the original names are
    /// preserved in `patches.json`.
    ///
    /// # Errors
    /// [`StoreError::Io`] / [`StoreError::Json`] if a file cannot be written.
    pub fn write_unstructured(
        &self,
        m: &UnstructuredMesh,
        patches: &[SurfacePatch],
    ) -> Result<(), StoreError> {
        self.ensure_dir("mesh")?;

        let points: Vec<f64> = m.points.iter().flat_map(|p| p.iter()).copied().collect();
        write_f64(&self.path("mesh/points.f64"), &points)?;
        write_u32(&self.path("mesh/connectivity.u32"), &m.connectivity)?;
        write_u32(&self.path("mesh/offsets.u32"), &m.offsets)?;
        write_u8(&self.path("mesh/cell_types.u8"), &m.cell_types)?;

        let mut used_dirs = BTreeSet::new();
        let mut entries = Vec::with_capacity(patches.len());
        for patch in patches {
            let dir_name = unique_dir_name(&patch.name, &mut used_dirs);
            let rel = format!("mesh/patches/{dir_name}");
            self.ensure_dir(&format!("{rel}/point_fields"))?;
            self.ensure_dir(&format!("{rel}/cell_fields"))?;

            let patch_points: Vec<f64> = patch
                .mesh
                .points
                .iter()
                .flat_map(|p| p.iter())
                .copied()
                .collect();
            write_f64(&self.path(&format!("{rel}/points.f64")), &patch_points)?;
            write_u32(
                &self.path(&format!("{rel}/connectivity.u32")),
                &patch.mesh.connectivity,
            )?;
            write_u32(
                &self.path(&format!("{rel}/offsets.u32")),
                &patch.mesh.offsets,
            )?;
            write_u8(
                &self.path(&format!("{rel}/cell_types.u8")),
                &patch.mesh.cell_types,
            )?;

            let point_fields =
                self.write_fields(&format!("{rel}/point_fields"), &patch.point_fields)?;
            let cell_fields =
                self.write_fields(&format!("{rel}/cell_fields"), &patch.cell_fields)?;
            entries.push(PatchEntry {
                name: patch.name.clone(),
                dir: rel,
                point_fields,
                cell_fields,
            });
        }
        write_json(&self.path("mesh/patches.json"), &entries)?;

        const FILES: [&str; 4] = [
            "mesh/points.f64",
            "mesh/connectivity.u32",
            "mesh/offsets.u32",
            "mesh/cell_types.u8",
        ];
        let header = MeshHeader {
            kind: MESH_KIND_UNSTRUCTURED.to_owned(),
            counts: BTreeMap::from([
                ("n_points", m.points.len() as u64),
                ("n_cells", m.n_cells() as u64),
                ("n_patches", patches.len() as u64),
            ])
            .into_iter()
            .map(|(k, v)| (k.to_owned(), v))
            .collect(),
            files: FILES.iter().map(|f| (*f).to_owned()).collect(),
        };
        write_json(&self.path("mesh/mesh.json"), &header)
    }

    /// Writes all field files of `rs` (one `fields/<step-id>/<name>.f64` per
    /// field), `summary.json`, and `manifest.json`; returns the manifest.
    /// Field lengths are validated against the mesh carried by `rs`.
    ///
    /// The mesh itself is written separately with [`ResultsDir::write_mesh`]
    /// or [`ResultsDir::write_unstructured`].
    ///
    /// # Errors
    /// [`StoreError::Format`] naming the field if its length does not match
    /// the mesh; [`StoreError::Io`] / [`StoreError::Json`] for low-level
    /// errors.
    pub fn write_result_set(
        &self,
        rs: &ResultSet,
        case_name: &str,
    ) -> Result<ResultsManifest, StoreError> {
        self.ensure_dir("fields")?;

        let mut steps = Vec::with_capacity(rs.steps.len());
        // Step directories get unique sanitized names (the same mechanism as
        // patch directories): two step ids whose sanitized names collide
        // (e.g. "a/b" and "a?b") would otherwise share one fields/<dir> and
        // silently overwrite each other's .f64 files. Readers resolve fields
        // by the manifest-declared file paths, so the suffixed directory
        // names are transparent to them.
        let mut used_step_dirs = BTreeSet::new();
        for step in &rs.steps {
            let step_dir = format!("fields/{}", unique_dir_name(&step.id, &mut used_step_dirs));
            self.ensure_dir(&step_dir)?;
            check_field_names_unique(&self.path(&step_dir), &step.fields)?;
            let mut fields = Vec::with_capacity(step.fields.len());
            for field in &step.fields {
                self.check_field_length(field, &rs.mesh, &step_dir)?;
                let file = format!("{step_dir}/{}.f64", sanitize(&field.name));
                write_f64(&self.path(&file), &field.data)?;
                fields.push(FieldEntry {
                    name: field.name.clone(),
                    location: field.location,
                    components: field.components,
                    file,
                });
            }
            steps.push(StepEntry {
                id: step.id.clone(),
                label: step.label.clone(),
                time: step.time,
                frequency_hz: step.frequency_hz,
                fields,
            });
        }

        write_json(&self.path("summary.json"), &rs.summary)?;

        let manifest = ResultsManifest {
            format_version: FORMAT_VERSION,
            fema_version: env!("CARGO_PKG_VERSION").to_owned(),
            case_name: case_name.to_owned(),
            analysis: rs.analysis,
            created_utc: chrono::Utc::now().to_rfc3339(),
            mesh_kind: mesh_kind(&rs.mesh).to_owned(),
            steps,
            vtk_files: Vec::new(),
            report_files: Vec::new(),
        };
        write_json(&self.path("manifest.json"), &manifest)?;
        Ok(manifest)
    }

    /// Reads back a full [`ResultSet`] written by [`ResultsDir::write_result_set`]:
    /// mesh (from `mesh/`), summary (from `summary.json`), and every field
    /// file listed in `manifest.json`, each length-checked against the mesh.
    ///
    /// # Errors
    /// [`StoreError::Format`] naming the file for unknown mesh kinds, wrong
    /// array lengths, or truncated field files; [`StoreError::Io`] /
    /// [`StoreError::Json`] for low-level errors.
    pub fn read_result_set(&self) -> Result<ResultSet, StoreError> {
        let manifest = self.read_manifest()?;

        let mesh = match manifest.mesh_kind.as_str() {
            MESH_KIND_TET10 => ResultMesh::Tet10(Arc::new(self.read_tet10()?)),
            MESH_KIND_UNSTRUCTURED => {
                let (internal, patches) = self.read_unstructured()?;
                ResultMesh::Unstructured {
                    internal: Arc::new(internal),
                    patches,
                }
            }
            other => {
                return Err(StoreError::format(
                    &self.path("manifest.json"),
                    format!("unknown mesh kind \"{other}\""),
                ));
            }
        };

        let summary: Summary = read_json(&self.path("summary.json"))?;

        check_manifest_files_unique(&self.path("manifest.json"), &manifest.steps)?;

        let mut steps = Vec::with_capacity(manifest.steps.len());
        for step in &manifest.steps {
            let mut fields = Vec::with_capacity(step.fields.len());
            for entry in &step.fields {
                let path = self.path(&entry.file);
                let data = read_f64(&path)?;
                check_field_length_on_read(&path, &data, entry, &mesh)?;
                fields.push(Field {
                    name: entry.name.clone(),
                    location: entry.location,
                    components: entry.components,
                    data,
                });
            }
            steps.push(ResultStep {
                id: step.id.clone(),
                label: step.label.clone(),
                time: step.time,
                frequency_hz: step.frequency_hz,
                fields,
            });
        }

        Ok(ResultSet {
            analysis: manifest.analysis,
            mesh,
            steps,
            summary,
        })
    }

    /// Reads `summary.json`.
    ///
    /// # Errors
    /// [`StoreError::Json`] (naming the file) if the summary cannot be parsed.
    pub fn read_summary(&self) -> Result<Summary, StoreError> {
        read_json(&self.path("summary.json"))
    }

    /// Reads `manifest.json` and checks the on-disk format version.
    ///
    /// # Errors
    /// [`StoreError::Json`] (naming the file) if the manifest cannot be parsed,
    /// or [`StoreError::Format`] if `format_version` differs from
    /// [`FORMAT_VERSION`] (the directory was written by an incompatible fema
    /// version).
    pub fn read_manifest(&self) -> Result<ResultsManifest, StoreError> {
        let manifest: ResultsManifest = read_json(&self.path("manifest.json"))?;
        check_format_version(&self.path("manifest.json"), manifest.format_version)?;
        Ok(manifest)
    }

    /// Reads `manifest.json`, applies `f`, and writes it back (used to record
    /// VTK and report files after they are produced).
    ///
    /// # Errors
    /// Like [`ResultsDir::read_manifest`], plus [`StoreError::Io`] /
    /// [`StoreError::Json`] if the write-back fails.
    pub fn update_manifest(&self, f: impl FnOnce(&mut ResultsManifest)) -> Result<(), StoreError> {
        let mut manifest = self.read_manifest()?;
        f(&mut manifest);
        write_json(&self.path("manifest.json"), &manifest)
    }

    fn ensure_dir(&self, rel: &str) -> Result<PathBuf, StoreError> {
        let dir = self.path(rel);
        fs::create_dir_all(&dir).map_err(|e| StoreError::io(&dir, e))?;
        Ok(dir)
    }

    fn read_tet10(&self) -> Result<Mesh, StoreError> {
        let header: MeshHeader = read_json(&self.path("mesh/mesh.json"))?;
        if header.kind != MESH_KIND_TET10 {
            return Err(StoreError::format(
                &self.path("mesh/mesh.json"),
                format!(
                    "expected mesh kind \"{MESH_KIND_TET10}\", found \"{}\"",
                    header.kind
                ),
            ));
        }

        let nodes = read_f64(&self.path("mesh/nodes.f64"))?;
        if nodes.len() % 3 != 0 {
            return Err(StoreError::format(
                &self.path("mesh/nodes.f64"),
                format!(
                    "length {} is not a multiple of 3 (corrupt coordinate array)",
                    nodes.len()
                ),
            ));
        }
        let nodes: Vec<Vec3> = nodes.as_chunks::<3>().0.to_vec();

        let tets = read_grouped_u32::<10>(&self.path("mesh/tets.u32"))?;
        let tet_volume = read_u32(&self.path("mesh/tet_volume.u32"))?;
        let tris = read_grouped_u32::<6>(&self.path("mesh/tris.u32"))?;
        let tri_face = read_u32(&self.path("mesh/tri_face.u32"))?;
        let tri_parent_raw = read_u32(&self.path("mesh/tri_parent.u32"))?;
        let lines = read_grouped_u32::<3>(&self.path("mesh/lines.u32"))?;
        let line_curve = read_u32(&self.path("mesh/line_curve.u32"))?;
        let points = read_u32(&self.path("mesh/points.u32"))?;
        let point_vertex = read_u32(&self.path("mesh/point_vertex.u32"))?;

        if tets.len() != tet_volume.len() {
            return Err(StoreError::format(
                &self.path("mesh/tet_volume.u32"),
                format!(
                    "length {} does not match {} tets in tets.u32",
                    tet_volume.len(),
                    tets.len()
                ),
            ));
        }
        if tris.len() != tri_face.len() {
            return Err(StoreError::format(
                &self.path("mesh/tri_face.u32"),
                format!(
                    "length {} does not match {} triangles in tris.u32",
                    tri_face.len(),
                    tris.len()
                ),
            ));
        }
        if tri_parent_raw.len() != 2 * tris.len() {
            return Err(StoreError::format(
                &self.path("mesh/tri_parent.u32"),
                format!(
                    "length {} is not twice the {} triangles in tris.u32",
                    tri_parent_raw.len(),
                    tris.len()
                ),
            ));
        }
        if lines.len() != line_curve.len() {
            return Err(StoreError::format(
                &self.path("mesh/line_curve.u32"),
                format!(
                    "length {} does not match {} lines in lines.u32",
                    line_curve.len(),
                    lines.len()
                ),
            ));
        }
        if points.len() != point_vertex.len() {
            return Err(StoreError::format(
                &self.path("mesh/point_vertex.u32"),
                format!(
                    "length {} does not match {} points in points.u32",
                    point_vertex.len(),
                    points.len()
                ),
            ));
        }

        let mut tri_parent = Vec::with_capacity(tris.len());
        for (tri, pair) in tri_parent_raw.as_chunks::<2>().0.iter().enumerate() {
            let (tet, local_face) = (pair[0], pair[1]);
            let face = u8::try_from(local_face).ok().filter(|f| *f < 4);
            match face {
                Some(face) if (tet as usize) < tets.len() => tri_parent.push(TriParent {
                    tet,
                    local_face: face,
                }),
                Some(_) => {
                    return Err(StoreError::format(
                        &self.path("mesh/tri_parent.u32"),
                        format!(
                            "triangle {tri} references tet {tet}, but tets.u32 has only {} \
                             (corrupt or mesh-mismatched file)",
                            tets.len()
                        ),
                    ));
                }
                None => {
                    return Err(StoreError::format(
                        &self.path("mesh/tri_parent.u32"),
                        format!(
                            "triangle {tri}: invalid local face index {local_face} (must be \
                             0..4)"
                        ),
                    ));
                }
            }
        }

        check_indices_in_range(&self.path("mesh/tets.u32"), &tets, nodes.len())?;
        check_indices_in_range(&self.path("mesh/tris.u32"), &tris, nodes.len())?;
        check_indices_in_range(&self.path("mesh/lines.u32"), &lines, nodes.len())?;
        check_flat_indices_in_range(&self.path("mesh/points.u32"), &points, nodes.len())?;

        Ok(Mesh {
            nodes,
            tets,
            tet_volume,
            tris,
            tri_face,
            tri_parent,
            lines,
            line_curve,
            points,
            point_vertex,
        })
    }

    fn read_unstructured(&self) -> Result<(UnstructuredMesh, Vec<SurfacePatch>), StoreError> {
        let header: MeshHeader = read_json(&self.path("mesh/mesh.json"))?;
        if header.kind != MESH_KIND_UNSTRUCTURED {
            return Err(StoreError::format(
                &self.path("mesh/mesh.json"),
                format!(
                    "expected mesh kind \"{MESH_KIND_UNSTRUCTURED}\", found \"{}\"",
                    header.kind
                ),
            ));
        }

        let points = read_f64(&self.path("mesh/points.f64"))?;
        if points.len() % 3 != 0 {
            return Err(StoreError::format(
                &self.path("mesh/points.f64"),
                format!(
                    "length {} is not a multiple of 3 (corrupt coordinate array)",
                    points.len()
                ),
            ));
        }
        let points: Vec<Vec3> = points.as_chunks::<3>().0.to_vec();
        let connectivity = read_u32(&self.path("mesh/connectivity.u32"))?;
        let offsets = read_u32(&self.path("mesh/offsets.u32"))?;
        let cell_types = read_u8(&self.path("mesh/cell_types.u8"))?;

        check_unstructured_shape(
            &self.path("mesh/offsets.u32"),
            points.len(),
            &connectivity,
            &offsets,
            &cell_types,
        )?;
        let internal = UnstructuredMesh {
            points,
            connectivity,
            offsets,
            cell_types,
        };

        let entries: Vec<PatchEntry> = read_json(&self.path("mesh/patches.json"))?;
        let mut patches = Vec::with_capacity(entries.len());
        for entry in entries {
            let base = &entry.dir;
            let points = read_f64(&self.path(&format!("{base}/points.f64")))?;
            if points.len() % 3 != 0 {
                return Err(StoreError::format(
                    &self.path(&format!("{base}/points.f64")),
                    format!("length {} is not a multiple of 3", points.len()),
                ));
            }
            let points: Vec<Vec3> = points.as_chunks::<3>().0.to_vec();
            let connectivity = read_u32(&self.path(&format!("{base}/connectivity.u32")))?;
            let offsets = read_u32(&self.path(&format!("{base}/offsets.u32")))?;
            let cell_types = read_u8(&self.path(&format!("{base}/cell_types.u8")))?;
            check_unstructured_shape(
                &self.path(&format!("{base}/offsets.u32")),
                points.len(),
                &connectivity,
                &offsets,
                &cell_types,
            )?;
            let mesh = UnstructuredMesh {
                points,
                connectivity,
                offsets,
                cell_types,
            };

            let point_fields = self.read_patch_fields(&entry.point_fields, &mesh, "point")?;
            let cell_fields = self.read_patch_fields(&entry.cell_fields, &mesh, "cell")?;

            patches.push(SurfacePatch {
                name: entry.name,
                mesh,
                point_fields,
                cell_fields,
            });
        }

        Ok((internal, patches))
    }

    /// Reads patch fields and length-checks them against the patch mesh.
    fn read_patch_fields(
        &self,
        entries: &[FieldEntry],
        mesh: &UnstructuredMesh,
        kind: &str,
    ) -> Result<Vec<Field>, StoreError> {
        let mut fields = Vec::with_capacity(entries.len());
        for entry in entries {
            let path = self.path(&entry.file);
            let data = read_f64(&path)?;
            let n_entities = match entry.location {
                Location::Node | Location::Point => mesh.points.len(),
                Location::Cell => mesh.n_cells(),
                Location::Element => {
                    return Err(StoreError::format(
                        &path,
                        format!("location \"element\" is invalid for a {kind} field"),
                    ));
                }
            };
            let expected = n_entities
                .checked_mul(entry.components)
                .ok_or_else(|| StoreError::format(&path, "field length overflows usize"))?;
            if data.len() != expected {
                return Err(StoreError::format(
                    &path,
                    format!(
                        "expected {n_entities} entities × {} components = {expected} values, found {}",
                        entry.components,
                        data.len()
                    ),
                ));
            }
            fields.push(Field {
                name: entry.name.clone(),
                location: entry.location,
                components: entry.components,
                data,
            });
        }
        Ok(fields)
    }

    /// Writes fields under `base/` and returns their manifest entries.
    /// Rejects field names whose sanitized file names collide (task M1-19
    /// review fix).
    fn write_fields(&self, base: &str, fields: &[Field]) -> Result<Vec<FieldEntry>, StoreError> {
        check_field_names_unique(&self.path(base), fields)?;
        let mut entries = Vec::with_capacity(fields.len());
        for field in fields {
            let file = format!("{base}/{}.f64", sanitize(&field.name));
            write_f64(&self.path(&file), &field.data)?;
            entries.push(FieldEntry {
                name: field.name.clone(),
                location: field.location,
                components: field.components,
                file,
            });
        }
        Ok(entries)
    }

    /// Write-side field length validation against the mesh in the result set.
    /// `step_dir` is the relative field directory of the step (e.g.
    /// `fields/static`), used to name the file in errors.
    fn check_field_length(
        &self,
        field: &Field,
        mesh: &ResultMesh,
        step_dir: &str,
    ) -> Result<(), StoreError> {
        let file = format!("{step_dir}/{}.f64", sanitize(&field.name));
        let Some(n_entities) = n_entities(field.location, mesh) else {
            return Err(StoreError::format(
                &self.path(&file),
                format!(
                    "location \"{}\" is not valid for mesh kind \"{}\"",
                    field.location.as_str(),
                    mesh_kind(mesh)
                ),
            ));
        };
        let Some(expected) = n_entities.checked_mul(field.components) else {
            return Err(StoreError::format(
                &self.path(&file),
                "field length overflows usize",
            ));
        };
        if field.data.len() != expected {
            return Err(StoreError::format(
                &self.path(&file),
                format!(
                    "data length {} does not match {n_entities} entities × {} components = {expected}",
                    field.data.len(),
                    field.components
                ),
            ));
        }
        Ok(())
    }
}

/// Number of entities a field with `location` must cover on `mesh`, or `None`
/// if the location is not valid for the mesh kind.
fn n_entities(location: Location, mesh: &ResultMesh) -> Option<usize> {
    match (mesh, location) {
        (ResultMesh::Tet10(m), Location::Node) => Some(m.n_nodes()),
        (ResultMesh::Tet10(m), Location::Element) => Some(m.n_tets()),
        // A Point-location field on a Tet10 mesh means point/node data
        // (contracts §12.1), so it is sized by mesh nodes — the same mapping
        // the VTU writer uses (`tet10_field_target` in vtu.rs). `m.points`
        // would count CAD vertex point elements instead (§2.2), a
        // semantically different array.
        (ResultMesh::Tet10(m), Location::Point) => Some(m.n_nodes()),
        (ResultMesh::Unstructured { internal, .. }, Location::Node | Location::Point) => {
            Some(internal.points.len())
        }
        (ResultMesh::Unstructured { internal, .. }, Location::Cell) => Some(internal.n_cells()),
        // Element data is a Tet10 concept; cells of an unstructured mesh use
        // Location::Cell.
        (ResultMesh::Unstructured { .. }, Location::Element)
        | (ResultMesh::Tet10(_), Location::Cell) => None,
    }
}

/// Read-side field length validation, naming the file on mismatch.
fn check_field_length_on_read(
    path: &Path,
    data: &[f64],
    entry: &FieldEntry,
    mesh: &ResultMesh,
) -> Result<(), StoreError> {
    let Some(n_entities) = n_entities(entry.location, mesh) else {
        return Err(StoreError::format(
            path,
            format!(
                "location \"{}\" is not valid for mesh kind \"{}\"",
                entry.location.as_str(),
                mesh_kind(mesh)
            ),
        ));
    };
    let Some(expected) = n_entities.checked_mul(entry.components) else {
        return Err(StoreError::format(path, "field length overflows usize"));
    };
    if data.len() != expected {
        return Err(StoreError::format(
            path,
            format!(
                "expected {n_entities} entities × {} components = {expected} values, found {} (truncated or corrupt field file?)",
                entry.components,
                data.len()
            ),
        ));
    }
    Ok(())
}

fn mesh_kind(mesh: &ResultMesh) -> &'static str {
    match mesh {
        ResultMesh::Tet10(_) => MESH_KIND_TET10,
        ResultMesh::Unstructured { .. } => MESH_KIND_UNSTRUCTURED,
    }
}

/// Checks the on-disk format version of a manifest against [`FORMAT_VERSION`];
/// a mismatch means the results directory was written by an incompatible fema
/// version and its layout cannot be trusted.
fn check_format_version(path: &Path, found: u32) -> Result<(), StoreError> {
    if found != FORMAT_VERSION {
        return Err(StoreError::format(
            path,
            format!(
                "results format version {found} is not supported (this fema version expects {FORMAT_VERSION})"
            ),
        ));
    }
    Ok(())
}

/// Write-side guard (task M1-19 review fix): two field names whose sanitized
/// file names collide (`p_` and `p?` both map to `p_.f64`, exact duplicates
/// included) would silently overwrite each other's `.f64` files while the
/// manifest still lists both. Rejected naming both original names.
fn check_field_names_unique(dir: &Path, fields: &[Field]) -> Result<(), StoreError> {
    let mut used: BTreeMap<String, &str> = BTreeMap::new(); // sanitized -> first original
    for field in fields {
        let sanitized = sanitize(&field.name);
        match used.get(&sanitized) {
            Some(first) => {
                return Err(StoreError::format(
                    dir,
                    format!(
                        "field names \"{first}\" and \"{}\" both map to the file name \"{}.f64\"; rename one of them",
                        field.name, sanitized
                    ),
                ));
            }
            None => {
                used.insert(sanitized, field.name.as_str());
            }
        }
    }
    Ok(())
}

/// Read-side guard (task M1-19 review fix): a manifest that lists the same
/// field file twice within one step would silently read the same data as two
/// different fields; rejected naming the file and the step.
fn check_manifest_files_unique(path: &Path, steps: &[StepEntry]) -> Result<(), StoreError> {
    for step in steps {
        let mut used = BTreeSet::new();
        for entry in &step.fields {
            if !used.insert(entry.file.as_str()) {
                return Err(StoreError::format(
                    path,
                    format!(
                        "step \"{}\" lists the field file \"{}\" more than once (fields \"{}\" and later entries share it)",
                        step.id, entry.file, entry.name
                    ),
                ));
            }
        }
    }
    Ok(())
}

/// Checks `points`, `connectivity`, `offsets` and `cell_types` for internal
/// consistency; `offsets_path` is named in errors.
fn check_unstructured_shape(
    offsets_path: &Path,
    n_points: usize,
    connectivity: &[u32],
    offsets: &[u32],
    cell_types: &[u8],
) -> Result<(), StoreError> {
    if offsets.len() != cell_types.len() + 1 {
        return Err(StoreError::format(
            offsets_path,
            format!(
                "length {} must be one more than the {} cell types (n_cells + 1)",
                offsets.len(),
                cell_types.len()
            ),
        ));
    }
    match offsets.last() {
        Some(last) if usize::try_from(*last) == Ok(connectivity.len()) => {}
        Some(last) => {
            return Err(StoreError::format(
                offsets_path,
                format!(
                    "last offset {last} does not match the connectivity length {}",
                    connectivity.len()
                ),
            ));
        }
        None => {}
    }
    // Cell i owns connectivity[offsets[i]..offsets[i + 1]], so the offsets
    // must be non-decreasing; a decreasing offset would mean negative cell
    // extents (task M1-19 review fix).
    for (i, pair) in offsets.windows(2).enumerate() {
        if pair[1] < pair[0] {
            return Err(StoreError::format(
                offsets_path,
                format!(
                    "offsets are not monotonic: offsets[{i}] = {} is followed by {}",
                    pair[0], pair[1]
                ),
            ));
        }
    }
    let bad = connectivity.iter().find(|&&i| i as usize >= n_points);
    if let Some(index) = bad {
        return Err(StoreError::format(
            offsets_path,
            format!("connectivity point index {index} is out of range ({n_points} points)"),
        ));
    }
    Ok(())
}

/// Checks that all node indices in a flat index array are within `n_nodes`.
fn check_flat_indices_in_range(
    path: &Path,
    indices: &[u32],
    n_nodes: usize,
) -> Result<(), StoreError> {
    for &index in indices {
        if index as usize >= n_nodes {
            return Err(StoreError::format(
                path,
                format!("node index {index} is out of range ({n_nodes} nodes)"),
            ));
        }
    }
    Ok(())
}

/// Checks that all node indices in grouped arrays are within `n_nodes`.
fn check_indices_in_range<const N: usize>(
    path: &Path,
    indices: &[[u32; N]],
    n_nodes: usize,
) -> Result<(), StoreError> {
    for group in indices {
        for &index in group {
            if index as usize >= n_nodes {
                return Err(StoreError::format(
                    path,
                    format!("node index {index} is out of range ({n_nodes} nodes)"),
                ));
            }
        }
    }
    Ok(())
}

/// Maps a name for use as a directory or file name: characters outside
/// `[A-Za-z0-9._-]` become `_`; an empty result becomes `"_"`. Also used by
/// the VTU writer for step and patch file names.
pub(crate) fn sanitize(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-') {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty() {
        "_".to_owned()
    } else {
        cleaned
    }
}

/// Returns a unique, sanitized directory name for a patch or result step;
/// colliding names (after sanitization) get a `_2`, `_3`, ... suffix.
fn unique_dir_name(name: &str, used: &mut BTreeSet<String>) -> String {
    let base = sanitize(name);
    let mut candidate = base.clone();
    let mut suffix = 1;
    while !used.insert(candidate.clone()) {
        suffix += 1;
        candidate = format!("{base}_{suffix}");
    }
    candidate
}

fn write_f64(path: &Path, data: &[f64]) -> Result<(), StoreError> {
    let file = File::create(path).map_err(|e| StoreError::io(path, e))?;
    let mut writer = BufWriter::new(file);
    for value in data {
        writer
            .write_all(&value.to_le_bytes())
            .map_err(|e| StoreError::io(path, e))?;
    }
    writer.flush().map_err(|e| StoreError::io(path, e))?;
    Ok(())
}

fn write_u32(path: &Path, data: &[u32]) -> Result<(), StoreError> {
    let file = File::create(path).map_err(|e| StoreError::io(path, e))?;
    let mut writer = BufWriter::new(file);
    for value in data {
        writer
            .write_all(&value.to_le_bytes())
            .map_err(|e| StoreError::io(path, e))?;
    }
    writer.flush().map_err(|e| StoreError::io(path, e))?;
    Ok(())
}

fn write_u8(path: &Path, data: &[u8]) -> Result<(), StoreError> {
    let file = File::create(path).map_err(|e| StoreError::io(path, e))?;
    let mut writer = BufWriter::new(file);
    writer
        .write_all(data)
        .map_err(|e| StoreError::io(path, e))?;
    writer.flush().map_err(|e| StoreError::io(path, e))?;
    Ok(())
}

fn read_f64(path: &Path) -> Result<Vec<f64>, StoreError> {
    let bytes = fs::read(path).map_err(|e| StoreError::io(path, e))?;
    if bytes.len() % 8 != 0 {
        return Err(StoreError::format(
            path,
            format!(
                "file length {} is not a multiple of 8 (truncated f64 array?)",
                bytes.len()
            ),
        ));
    }
    let mut values = Vec::with_capacity(bytes.len() / 8);
    for &le in bytes.as_chunks::<8>().0 {
        values.push(f64::from_le_bytes(le));
    }
    Ok(values)
}

fn read_u32(path: &Path) -> Result<Vec<u32>, StoreError> {
    let bytes = fs::read(path).map_err(|e| StoreError::io(path, e))?;
    if bytes.len() % 4 != 0 {
        return Err(StoreError::format(
            path,
            format!(
                "file length {} is not a multiple of 4 (truncated u32 array?)",
                bytes.len()
            ),
        ));
    }
    let mut values = Vec::with_capacity(bytes.len() / 4);
    for &le in bytes.as_chunks::<4>().0 {
        values.push(u32::from_le_bytes(le));
    }
    Ok(values)
}

fn read_u8(path: &Path) -> Result<Vec<u8>, StoreError> {
    fs::read(path).map_err(|e| StoreError::io(path, e))
}

/// Reads a flat `u32` array and groups it into `[u32; N]` elements.
fn read_grouped_u32<const N: usize>(path: &Path) -> Result<Vec<[u32; N]>, StoreError> {
    let flat = read_u32(path)?;
    if flat.len() % N != 0 {
        return Err(StoreError::format(
            path,
            format!(
                "length {} is not a multiple of {N} (corrupt element array)",
                flat.len()
            ),
        ));
    }
    let mut grouped = Vec::with_capacity(flat.len() / N);
    for element in flat.as_chunks::<N>().0 {
        grouped.push(*element);
    }
    Ok(grouped)
}

fn write_json<T: Serialize>(path: &Path, value: &T) -> Result<(), StoreError> {
    let text = serde_json::to_string_pretty(value).map_err(|e| StoreError::json(path, e))?;
    fs::write(path, text).map_err(|e| StoreError::io(path, e))?;
    Ok(())
}

fn read_json<T: DeserializeOwned>(path: &Path) -> Result<T, StoreError> {
    let text = fs::read_to_string(path).map_err(|e| StoreError::io(path, e))?;
    serde_json::from_str(&text).map_err(|e| StoreError::json(path, e))
}
