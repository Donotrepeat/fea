//! Geometry model construction — task M1-23 (contracts §8.2).
//!
//! [`load_geometry`] builds a [`GeometryModel`] from a case `[geometry]`
//! spec:
//!
//! * `.step`/`.stp` — the surface preview of task M1-21 runs gmsh on the
//!   shared import snippet ([`import_snippet`]) and writes
//!   `<work_dir>/geometry.msh`; the model is built from its tri3 surface
//!   blocks.
//! * `.stl` — the checked, pre-scaled STL ([`prepare_geometry_file`]) goes
//!   through the same preview, with the mesh size taken from the STL
//!   bounding-box diagonal computed in Rust.
//! * `.msh` (decision D8) — a pre-meshed file is read directly, without
//!   running gmsh; the model is built from its Tri6 surface blocks, each
//!   split into 4 linear triangles by [`TRI6_SUBTRIS`].
//!
//! Every face keeps a *locally compacted* vertex array plus the display
//! triangulation indexing into it, so the GUI can render faces without
//! carrying the full global node list. Areas are exact (summed over the
//! linear triangles); volumes and face adjacency come from the `$Entities`
//! volume bounding surfaces (absolute tags).
//!
//! Models round-trip through JSON ([`GeometryModel::save_json`] /
//! [`GeometryModel::load_json`]) for the GUI and the results store.

use std::collections::{BTreeMap, HashMap};
use std::io::BufReader;
use std::path::{Path, PathBuf};

use fema_core::case::GeometrySpec;
use fema_core::ids::{EntityTag, Vec3};
use fema_core::math::{Aabb, cross, norm, sub};
use fema_core::progress::{RunContext, Stage};
use fema_core::topology::TRI6_SUBTRIS;
use serde::{Deserialize, Serialize};
use tracing::{debug, info, warn};

use crate::error::GeometryError;
use crate::gmsh::{import_snippet, prepare_geometry_file, run_gmsh, surface_preview_script};
use crate::msh::{MshFile, element_type};
use crate::stl::read_stl;

/// Default `[geometry] stl_feature_angle` in degrees (contracts §5).
const DEFAULT_STL_FEATURE_ANGLE: f64 = 40.0;

// ------------------------------------------------------- geometry kind ---

/// The geometry input format (contracts §8.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GeometryKind {
    /// A CAD file read through the gmsh OpenCASCADE kernel (`.step`/`.stp`).
    Step,
    /// A triangle-soup STL, checked and pre-scaled by [`crate::stl`].
    Stl,
    /// A pre-meshed Gmsh MSH 4.1 file (decision D8 — no gmsh run needed).
    Msh,
}

impl GeometryKind {
    /// Classifies a geometry file by its extension (case-insensitive).
    ///
    /// # Errors
    /// [`GeometryError::UnsupportedFormat`] for anything but
    /// `.step`/`.stp`/`.stl`/`.msh`.
    pub fn from_path(path: &Path) -> Result<Self, GeometryError> {
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        match ext.as_str() {
            "step" | "stp" => Ok(Self::Step),
            "stl" => Ok(Self::Stl),
            "msh" => Ok(Self::Msh),
            _ => Err(GeometryError::UnsupportedFormat(ext)),
        }
    }

    /// Lower-case extension used in user-facing messages.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Step => "step",
            Self::Stl => "stl",
            Self::Msh => "msh",
        }
    }
}

// ---------------------------------------------------------------- types ---

/// One CAD face of a [`GeometryModel`]: id, exact area and a display
/// triangulation (contracts §8.2).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeoFace {
    /// Surface entity tag (CAD face id, ≥ 1).
    pub id: EntityTag,
    /// Exact surface area [m²], summed over the display triangles.
    pub area: f64,
    /// Display triangulation vertices [m] — a local array holding only the
    /// vertices this face uses.
    pub positions: Vec<Vec3>,
    /// Linear triangles as indices into `positions`.
    pub triangles: Vec<[u32; 3]>,
    /// Volume entity tags of the volumes this face bounds (sorted,
    /// deduplicated; absolute tags).
    pub adjacent_volumes: Vec<EntityTag>,
}

/// One CAD edge (curve) of a [`GeometryModel`] as a polyline (contracts §8.2).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeoEdge {
    /// Curve entity tag (CAD edge id, ≥ 1).
    pub id: EntityTag,
    /// Ordered polyline points [m]; chained line elements when the curve is
    /// split, segment pairs in file order when chaining is ambiguous.
    pub polyline: Vec<Vec3>,
}

/// The geometric model of a case: faces for display/CFD export, volumes,
/// edges and vertices with their CAD tags (contracts §8.2).
///
/// Faces and edges are sorted by id; `bbox` covers all face vertices.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeometryModel {
    /// Absolute path of the geometry file the model was built from.
    pub source: PathBuf,
    /// Axis-aligned bounding box [m] of all face vertices.
    pub bbox: Aabb,
    /// The faces, sorted by id.
    pub faces: Vec<GeoFace>,
    /// Volume entity tags (sorted; absolute).
    pub volumes: Vec<EntityTag>,
    /// The edges, sorted by id.
    pub edges: Vec<GeoEdge>,
    /// CAD vertices as `(entity tag, position [m])`, sorted by tag.
    pub vertices: Vec<(EntityTag, Vec3)>,
}

// --------------------------------------------------------- load_geometry ---

/// Builds the [`GeometryModel`] for `spec` (contracts §8.2).
///
/// * `.msh` input (decision D8) is read directly — no gmsh is run, and
///   `work_dir` is not created.
/// * `.step`/`.stl` input runs the M1-21 surface preview:
///   `<work_dir>/geometry.geo` → gmsh → `<work_dir>/geometry.msh` (log in
///   `<work_dir>/gmsh.log`), reported as [`Stage::Geometry`].
///
/// The model's `source` is the absolute geometry file the import actually
/// consumed (the pre-scaled `<work_dir>/scaled.stl` for STL input).
///
/// # Errors
/// [`GeometryError`] for unsupported extensions, missing files, unreadable
/// or non-watertight STLs, gmsh failures and MSH parse errors.
pub fn load_geometry(
    spec: &GeometrySpec,
    case_dir: &Path,
    work_dir: &Path,
    ctx: &RunContext,
) -> Result<GeometryModel, GeometryError> {
    ctx.stage(Stage::Geometry, || {
        load_geometry_inner(spec, case_dir, work_dir, ctx)
    })
}

/// Body of [`load_geometry`] (kept separate so the stage wrapper stays a
/// one-liner).
fn load_geometry_inner(
    spec: &GeometrySpec,
    case_dir: &Path,
    work_dir: &Path,
    ctx: &RunContext,
) -> Result<GeometryModel, GeometryError> {
    let (kind, file) = prepare_geometry_file(spec, case_dir, work_dir)?;

    match kind {
        GeometryKind::Msh => {
            let msh = crate::msh::read_msh(&file)?;
            info!(
                source = %file.display(),
                "pre-meshed geometry read (no gmsh run)"
            );
            Ok(model_from_msh(&msh, &file))
        }
        GeometryKind::Step | GeometryKind::Stl => {
            std::fs::create_dir_all(work_dir)?;
            let snippet = import_snippet(
                kind,
                &file,
                spec.stl_feature_angle.unwrap_or(DEFAULT_STL_FEATURE_ANGLE),
            );
            // For STL, the gmsh `BoundingBox Volume{:}` may be unsupported
            // for the discrete volume, so the size is computed in Rust
            // (M1-21: `fallback_diag`).
            let fallback_diag = match kind {
                GeometryKind::Stl => {
                    let (vertices, _tris) = read_stl(&file)?;
                    Some(Aabb::from_points(&vertices).diagonal())
                }
                _ => None,
            };
            let script = surface_preview_script(&snippet, fallback_diag);
            let script_path = work_dir.join("geometry.geo");
            std::fs::write(&script_path, &script)?;
            debug!(script = %script_path.display(), "surface preview script written");

            let out = work_dir.join("geometry.msh");
            let log = work_dir.join("gmsh.log");
            ctx.progress(Stage::Geometry, None, "running gmsh surface preview");
            run_gmsh(&script_path, &[], &out, &log, ctx)?;

            let msh = crate::msh::read_msh(&out)?;
            let model = model_from_msh(&msh, &file);
            info!(
                source = %file.display(),
                faces = model.faces.len(),
                volumes = model.volumes.len(),
                "geometry model built"
            );
            Ok(model)
        }
    }
}

// --------------------------------------------------------- model_from_msh ---

/// Builds a [`GeometryModel`] from a parsed MSH 4.1 file.
///
/// Two shapes of input are recognised (bad data degrades to empty parts,
/// never a panic):
///
/// * A **surface preview** (M1-21, `-2`): dim-2 blocks of Gmsh type 2
///   (tri3) become faces — id = entity tag, locally compacted vertex array,
///   exact area. This path wins whenever any tri3 dim-2 block exists.
/// * A **pre-meshed** file (decision D8): dim-2 blocks of Gmsh type 9
///   (Tri6) are split into 4 linear triangles each by [`TRI6_SUBTRIS`].
///
/// Dim-1 blocks (line2 / line3) become [`GeoEdge`] polylines, dim-0 point
/// blocks become CAD vertices, and volumes plus face adjacency come from
/// the `$Entities` volume bounding surfaces (absolute tags; if the file has
/// no `$Entities` volumes, the Tet10 block tags are used as a fallback).
/// Faces and edges are sorted by id; `bbox` covers all face vertices.
#[must_use]
pub fn model_from_msh(msh: &MshFile, source: &Path) -> GeometryModel {
    let volume_bounds = volume_bounds(msh);
    let volumes: Vec<EntityTag> = volume_bounds.keys().copied().collect();

    let faces: Vec<GeoFace> = build_faces(msh)
        .into_iter()
        .map(|(id, builder)| GeoFace {
            id,
            area: builder.area,
            positions: builder.positions,
            triangles: builder.triangles,
            adjacent_volumes: volume_bounds
                .iter()
                .filter(|(_, bounds)| bounds.contains(&id))
                .map(|(volume, _)| *volume)
                .collect(),
        })
        .collect();

    let edges: Vec<GeoEdge> = build_edge_polylines(msh)
        .into_iter()
        .map(|(id, polyline)| GeoEdge { id, polyline })
        .collect();

    let vertices = build_vertices(msh);
    let bbox = Aabb::from_points(faces.iter().flat_map(|face| &face.positions));

    GeometryModel {
        source: source.to_path_buf(),
        bbox,
        faces,
        volumes,
        edges,
        vertices,
    }
}

// -------------------------------------------------------------- internals ---

/// The face/curve id of an element block: the entity tag as an [`EntityTag`],
/// or `None` (with a warning) for the reserved tag 0 and negative tags.
fn positive_tag(tag: i32, what: &str) -> Option<EntityTag> {
    if tag <= 0 {
        warn!(
            tag,
            "skipping MSH block with non-positive {what} entity tag"
        );
        return None;
    }
    u32::try_from(tag).ok()
}

/// Volume tags with the (absolute) face tags they bound, from `$Entities`.
///
/// When the file carries no volume entities, the fallback is the tags of the
/// Tet10 volume blocks (decision D8 files may lack `$Entities`).
fn volume_bounds(msh: &MshFile) -> BTreeMap<EntityTag, std::collections::BTreeSet<EntityTag>> {
    let mut bounds: BTreeMap<EntityTag, std::collections::BTreeSet<EntityTag>> = BTreeMap::new();
    for (tag, surfaces) in &msh.entities.volumes {
        // Volume tags are positive; orientation only ever marks surfaces,
        // so the absolute value is used throughout (task M1-23).
        let volume = tag.unsigned_abs();
        if volume == 0 {
            continue;
        }
        let entry = bounds.entry(volume).or_default();
        for &surface in surfaces {
            // Surface tags inside a volume's bounding list may be negative
            // (orientation only) — the absolute value is the face id.
            let face = surface.unsigned_abs();
            if face == 0 {
                continue;
            }
            entry.insert(face);
        }
    }
    if bounds.is_empty() {
        for block in &msh.blocks {
            if block.entity_dim == 3
                && block.element_type == element_type::TET10
                && let Some(volume) = positive_tag(block.entity_tag, "volume")
            {
                bounds.entry(volume).or_default();
            }
        }
    }
    bounds
}

/// Locally compacted vertex array of one face under construction.
struct FaceBuilder {
    /// Face vertices in first-appearance order.
    positions: Vec<Vec3>,
    /// MSH node index → index into `positions`.
    local: HashMap<usize, u32>,
    /// Triangles as indices into `positions`.
    triangles: Vec<[u32; 3]>,
    /// Exact area [m²], accumulated per triangle.
    area: f64,
}

impl FaceBuilder {
    fn new() -> Self {
        Self {
            positions: Vec::new(),
            local: HashMap::new(),
            triangles: Vec::new(),
            area: 0.0,
        }
    }

    /// Index of `node` in `positions`, appending the vertex when new.
    fn local_index(&mut self, node: usize, position: Vec3) -> u32 {
        if let Some(&index) = self.local.get(&node) {
            return index;
        }
        let index = u32::try_from(self.positions.len()).unwrap_or(u32::MAX);
        self.local.insert(node, index);
        self.positions.push(position);
        index
    }

    /// Adds one linear triangle given its MSH node indices; triangles that
    /// reference unknown nodes are skipped with a warning (never a panic).
    fn add_triangle(&mut self, msh: &MshFile, nodes: [usize; 3]) {
        let mut coords: [Vec3; 3] = [[0.0; 3]; 3];
        for (slot, &node) in coords.iter_mut().zip(nodes.iter()) {
            match msh.nodes.get(node) {
                Some(&position) => *slot = position,
                None => {
                    warn!(?nodes, "skipping triangle with out-of-range node index");
                    return;
                }
            }
        }
        let local: [u32; 3] = std::array::from_fn(|i| self.local_index(nodes[i], coords[i]));
        self.area += tri_area(coords[0], coords[1], coords[2]);
        self.triangles.push(local);
    }
}

/// Area of one linear triangle [m²] — half the parallelogram area.
fn tri_area(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    0.5 * norm(cross(sub(b, a), sub(c, a)))
}

/// Builds the faces of `msh` as `(id, builder)` pairs in tag order.
///
/// Preview files (any dim-2 tri3 block present) are built from tri3 rows;
/// otherwise the Tri6 rows of a pre-meshed file are split by
/// [`TRI6_SUBTRIS`]. Blocks with non-positive entity tags are skipped.
fn build_faces(msh: &MshFile) -> BTreeMap<EntityTag, FaceBuilder> {
    let has_tri3 = msh
        .blocks
        .iter()
        .any(|b| b.entity_dim == 2 && b.element_type == element_type::TRI3);
    let wanted = if has_tri3 {
        element_type::TRI3
    } else {
        element_type::TRI6
    };

    let mut faces: BTreeMap<EntityTag, FaceBuilder> = BTreeMap::new();
    for block in &msh.blocks {
        if block.entity_dim != 2 || block.element_type != wanted {
            continue;
        }
        let Some(id) = positive_tag(block.entity_tag, "surface") else {
            continue;
        };
        let Some(nodes_per) = crate::msh::nodes_per_element(block.element_type) else {
            continue;
        };
        let builder = faces.entry(id).or_insert_with(FaceBuilder::new);
        for row in block.connectivity.chunks(nodes_per) {
            if row.len() != nodes_per {
                continue;
            }
            if wanted == element_type::TRI3 {
                builder.add_triangle(msh, [row[0], row[1], row[2]]);
            } else {
                for slots in TRI6_SUBTRIS {
                    builder.add_triangle(msh, [row[slots[0]], row[slots[1]], row[slots[2]]]);
                }
            }
        }
    }
    faces
}

/// Builds the edge polylines of `msh` as `(curve id, points [m])` pairs.
///
/// Every dim-1 line2 / line3 element becomes a mini-polyline of its nodes in
/// element order ([`element_type::LINE3`] stores `[end0, end1, mid]`, so the
/// mid node is reordered); mini-polylines are then chained end-to-start.
fn build_edge_polylines(msh: &MshFile) -> BTreeMap<EntityTag, Vec<Vec3>> {
    let mut curves: BTreeMap<EntityTag, Vec<Vec<usize>>> = BTreeMap::new();
    for block in &msh.blocks {
        if block.entity_dim != 1
            || (block.element_type != element_type::LINE2
                && block.element_type != element_type::LINE3)
        {
            continue;
        }
        let Some(id) = positive_tag(block.entity_tag, "curve") else {
            continue;
        };
        let Some(nodes_per) = crate::msh::nodes_per_element(block.element_type) else {
            continue;
        };
        let segments = curves.entry(id).or_default();
        for row in block.connectivity.chunks(nodes_per) {
            if row.len() != nodes_per {
                continue;
            }
            match block.element_type {
                element_type::LINE2 => segments.push(vec![row[0], row[1]]),
                // Line3 stores [end0, end1, mid]: element order is end–mid–end.
                element_type::LINE3 => segments.push(vec![row[0], row[2], row[1]]),
                _ => {}
            }
        }
    }

    curves
        .into_iter()
        .map(|(id, segments)| {
            let polyline = chain_segments(&segments)
                .into_iter()
                .filter_map(|node| msh.nodes.get(node).copied())
                .collect::<Vec<Vec3>>();
            // A chained polyline can repeat a shared endpoint; collapse runs.
            let mut deduped: Vec<Vec3> = Vec::with_capacity(polyline.len());
            for point in polyline {
                if deduped.last().is_none_or(|last| *last != point) {
                    deduped.push(point);
                }
            }
            (id, deduped)
        })
        .collect()
}

/// Chains ordered node-index segments into one polyline.
///
/// Starting from the first segment, the chain is extended end-to-start while
/// exactly one unused segment matches the current end point (in either
/// orientation). When no segment matches (disconnected curve) or more than
/// one does (ambiguous), chaining stops and the remaining segments keep
/// their file order as consecutive point pairs — the task's "keep segment
/// pairs in order" rule.
fn chain_segments(segments: &[Vec<usize>]) -> Vec<usize> {
    if segments.is_empty() {
        return Vec::new();
    }
    let mut used = vec![false; segments.len()];
    let mut polyline = segments[0].clone();
    used[0] = true;

    while let Some(&end) = polyline.last() {
        let matches: Vec<usize> = (0..segments.len())
            .filter(|&i| {
                !used[i] && (segments[i].first() == Some(&end) || segments[i].last() == Some(&end))
            })
            .collect();
        if matches.len() > 1 {
            warn!("curve chaining is ambiguous; keeping segments in file order");
            break;
        }
        let Some(&next) = matches.first() else {
            break;
        };
        let mut extension = segments[next].clone();
        if extension.first() == Some(&end) {
            extension.remove(0);
        } else {
            extension.reverse();
            extension.remove(0);
        }
        polyline.extend(extension);
        used[next] = true;
    }

    for (i, segment) in segments.iter().enumerate() {
        if !used[i] {
            polyline.extend(segment.iter().copied());
        }
    }
    polyline
}

/// Builds the CAD vertices of `msh`, sorted by tag.
///
/// Primary source: dim-0 point blocks (first node per tag wins). When the
/// file has no point elements at all, the `$Entities` point positions are
/// used instead.
fn build_vertices(msh: &MshFile) -> Vec<(EntityTag, Vec3)> {
    let mut vertices: BTreeMap<EntityTag, Vec3> = BTreeMap::new();
    for block in &msh.blocks {
        if block.entity_dim != 0 || block.element_type != element_type::POINT {
            continue;
        }
        let Some(id) = positive_tag(block.entity_tag, "vertex") else {
            continue;
        };
        for &node in &block.connectivity {
            if let Some(&position) = msh.nodes.get(node) {
                vertices.entry(id).or_insert(position);
            }
        }
    }
    if vertices.is_empty() {
        for (tag, position) in &msh.entities.points {
            if let Some(id) = positive_tag(*tag, "vertex") {
                vertices.entry(id).or_insert(*position);
            }
        }
    }
    vertices.into_iter().collect()
}

// -------------------------------------------------------------- json io ---

impl GeometryModel {
    /// Writes the model as pretty JSON to `path`.
    ///
    /// # Errors
    /// [`GeometryError::Io`] when the file cannot be created,
    /// [`GeometryError::Json`] when serialization fails.
    pub fn save_json(&self, path: &Path) -> Result<(), GeometryError> {
        let file = std::fs::File::create(path)?;
        let writer = std::io::BufWriter::new(file);
        serde_json::to_writer_pretty(writer, self).map_err(|source| GeometryError::Json {
            path: path.to_owned(),
            source,
        })?;
        Ok(())
    }

    /// Reads a model written by [`GeometryModel::save_json`].
    ///
    /// # Errors
    /// [`GeometryError::Io`] when the file cannot be read,
    /// [`GeometryError::Json`] when it is not valid model JSON.
    pub fn load_json(path: &Path) -> Result<GeometryModel, GeometryError> {
        let file = std::fs::File::open(path)?;
        let reader = BufReader::new(file);
        serde_json::from_reader(reader).map_err(|source| GeometryError::Json {
            path: path.to_owned(),
            source,
        })
    }
}

// ----------------------------------------------------------------- tests ---

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::case::GeometrySpec;
    use fema_core::progress::{CancelToken, NullSink, RunContext};
    use fema_core::tools::ToolPaths;
    use tempfile::TempDir;

    use super::*;

    /// A silent run context with fresh cancellation.
    fn ctx() -> RunContext {
        RunContext {
            progress: std::sync::Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: ToolPaths::default(),
        }
    }

    /// The hand-written two-face fixture (see `tests/fixtures/two_faces.msh`).
    const TWO_FACES: &str = include_str!("../tests/fixtures/two_faces.msh");

    #[test]
    fn two_face_fixture_gives_two_faces_with_adjacency() {
        let msh = crate::msh::parse_msh(TWO_FACES).expect("the fixture parses");
        let model = model_from_msh(&msh, Path::new("two_faces.msh"));

        assert_eq!(model.faces.len(), 2, "one face per surface entity");
        assert_eq!(model.volumes, vec![1], "the volume entity tag");

        let face1 = &model.faces[0];
        assert_eq!(face1.id, 1);
        // Two half-unit triangles in the z=0 plane.
        assert_relative_eq!(face1.area, 1.0, epsilon = 1e-12);
        assert_eq!(face1.adjacent_volumes, vec![1]);
        assert_eq!(face1.triangles, vec![[0, 1, 2], [0, 2, 3]]);
        assert_eq!(face1.positions.len(), 4, "locally compacted vertices");

        let face2 = &model.faces[1];
        assert_eq!(face2.id, 2);
        assert_relative_eq!(face2.area, 1.0, epsilon = 1e-12);
        assert_eq!(face2.adjacent_volumes, vec![1]);

        // bbox of all face vertices: x 0..4, y 0..1, z 0.
        assert_eq!(model.bbox.min, [0.0, 0.0, 0.0]);
        assert_eq!(model.bbox.max, [4.0, 1.0, 0.0]);
    }

    #[test]
    fn fixture_edges_and_vertices_are_built() {
        let msh = crate::msh::parse_msh(TWO_FACES).expect("the fixture parses");
        let model = model_from_msh(&msh, Path::new("two_faces.msh"));

        assert_eq!(model.edges.len(), 2);
        assert_eq!(model.edges[0].id, 1);
        assert_eq!(
            model.edges[0].polyline,
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]
        );
        assert_eq!(model.edges[1].id, 2);
        assert_eq!(
            model.edges[1].polyline,
            vec![[3.0, 0.0, 0.0], [4.0, 0.0, 0.0]]
        );

        assert_eq!(
            model.vertices,
            vec![(1, [0.0, 0.0, 0.0]), (2, [3.0, 0.0, 0.0])]
        );
    }

    /// A curve of three line2 segments written in shuffled file order; the
    /// first is a chain end, so the whole curve becomes one polyline.
    const CHAIN: &str = concat!(
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
        "$Nodes\n1 4 1 4\n1 1 0 4\n1\n2\n3\n4\n0 0 0\n1 0 0\n2 0 0\n3 0 0\n$EndNodes\n",
        "$Entities\n0 1 0 0\n1 0 0 0 3 0 0 0 0\n$EndEntities\n",
        "$Elements\n1 3 1 3\n1 1 1 3\n1 1 2\n2 3 4\n3 2 3\n$EndElements\n",
    );

    #[test]
    fn line_segments_chain_into_one_polyline() {
        let msh = crate::msh::parse_msh(CHAIN).expect("the chain fixture parses");
        let model = model_from_msh(&msh, Path::new("chain.msh"));
        assert_eq!(model.edges.len(), 1);
        assert_eq!(
            model.edges[0].polyline,
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [3.0, 0.0, 0.0]
            ],
            "the shuffled segments chain end-to-start"
        );
    }

    /// A curve where two segments share the same start point: chaining is
    /// ambiguous, so the segments stay as consecutive pairs in file order.
    const AMBIGUOUS: &str = concat!(
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
        "$Nodes\n1 4 1 4\n1 1 0 4\n1\n2\n3\n4\n0 0 0\n1 0 0\n2 0 0\n1 1 0\n$EndNodes\n",
        "$Entities\n0 1 0 0\n1 0 0 0 2 1 0 0 0\n$EndEntities\n",
        "$Elements\n1 3 1 3\n1 1 1 3\n1 1 2\n2 2 3\n3 2 4\n$EndElements\n",
    );

    #[test]
    fn ambiguous_chaining_keeps_segment_pairs_in_order() {
        let msh = crate::msh::parse_msh(AMBIGUOUS).expect("the ambiguous fixture parses");
        let model = model_from_msh(&msh, Path::new("ambiguous.msh"));
        assert_eq!(model.edges.len(), 1);
        // Both of segments 2 and 3 start at node 2, so chaining stops after
        // segment 1 and the rest keep their file order (each segment pair is
        // consecutive; node 2 is therefore revisited).
        assert_eq!(
            model.edges[0].polyline,
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0]
            ]
        );
    }

    /// A file without `$Entities` volumes: the Tet10 block tags become the
    /// volumes, and a file without surface blocks builds with empty faces.
    #[test]
    fn volume_fallback_without_entities_section() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 10 1 10\n3 1 0 10\n1\n2\n3\n4\n5\n6\n7\n8\n9\n10\n",
            "0 0 0\n1 0 0\n0 1 0\n0 0 1\n0.5 0 0\n0.5 0.5 0\n0 0.5 0\n0 0 0.5\n0.5 0 0.5\n0 0.5 0.5\n$EndNodes\n",
            "$Elements\n1 1 1 1\n3 1 11 1\n1 1 2 3 4 5 6 7 8 9 10\n$EndElements\n",
        );
        let msh = crate::msh::parse_msh(text).expect("parses");
        let model = model_from_msh(&msh, Path::new("no-entities.msh"));
        assert!(model.faces.is_empty(), "no surface blocks → no faces");
        assert_eq!(
            model.volumes,
            vec![1],
            "the Tet10 block tag is the fallback volume"
        );
        assert_eq!(model.bbox, Aabb::empty(), "bbox without faces is empty");
    }

    #[test]
    fn json_round_trip_is_equal() {
        let msh = crate::msh::parse_msh(TWO_FACES).expect("the fixture parses");
        let model = model_from_msh(&msh, Path::new("two_faces.msh"));

        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("model.json");
        model.save_json(&path).expect("save_json succeeds");
        let loaded = GeometryModel::load_json(&path).expect("load_json succeeds");
        assert_eq!(loaded, model, "the JSON round-trip must be exact");
    }

    #[test]
    fn load_json_reports_broken_files() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("broken.json");
        std::fs::write(&path, "{ not json").expect("write junk");

        let err = GeometryModel::load_json(&path).expect_err("broken JSON must fail");
        assert!(matches!(err, GeometryError::Json { .. }), "{err}");
        assert!(
            err.to_string().contains(&path.display().to_string()),
            "the error names the file: {err}"
        );
    }

    #[test]
    fn load_geometry_reads_a_pre_meshed_file_without_gmsh() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("two_faces.msh");
        std::fs::write(&path, TWO_FACES).expect("write fixture");

        let spec = GeometrySpec {
            file: path.clone(),
            stl_scale: None,
            stl_feature_angle: None,
        };
        let work = dir.path().join("work");
        let model =
            load_geometry(&spec, dir.path(), &work, &ctx()).expect("the .msh loads directly");

        assert_eq!(model.source, path, "source is the geometry file itself");
        assert_eq!(model.faces.len(), 2);
        // The work dir must not be created for .msh input.
        assert!(!work.exists(), "no gmsh run, no work dir");
    }

    /// `tri3` wins over `tri6` when both appear (preview path preference).
    #[test]
    fn tri3_blocks_win_over_tri6_blocks() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 3 1 3\n1 1 0 3\n1\n2\n3\n0 0 0\n1 0 0\n0 1 0\n$EndNodes\n",
            "$Entities\n0 0 2 0\n",
            "1 0 0 0 1 1 0 0 0\n",
            "2 0 0 0 1 1 0 0 0\n",
            "$EndEntities\n",
            "$Elements\n2 2 1 2\n",
            "2 1 2 1\n1 1 2 3\n",
            "2 2 9 1\n2 1 2 3 1 2 3\n",
            "$EndElements\n",
        );
        let msh = crate::msh::parse_msh(text).expect("parses");
        let model = model_from_msh(&msh, Path::new("mixed.msh"));
        assert_eq!(model.faces.len(), 1, "the tri6 block is ignored");
        assert_eq!(model.faces[0].triangles, vec![[0, 1, 2]]);
        assert_relative_eq!(model.faces[0].area, 0.5, epsilon = 1e-12);
    }

    /// A surface block with the reserved entity tag 0 is skipped, not a
    /// panic.
    #[test]
    fn non_positive_face_tags_are_skipped() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 3 1 3\n1 1 0 3\n1\n2\n3\n0 0 0\n1 0 0\n0 1 0\n$EndNodes\n",
            "$Elements\n1 1 1 1\n2 0 2 1\n1 1 2 3\n$EndElements\n",
        );
        let msh = crate::msh::parse_msh(text).expect("parses");
        let model = model_from_msh(&msh, Path::new("tag-zero.msh"));
        assert!(model.faces.is_empty(), "tag 0 is reserved and skipped");
    }
}
