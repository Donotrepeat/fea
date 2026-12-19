//! Boundary skin extraction — task M2-12.
//!
//! Implements contracts §12.6: [`extract_skin`] builds a linear-triangle
//! surface ([`SkinMesh`]) from the external boundary of a quadratic Tet10
//! mesh. A `Mesh::tris` entry is on the skin iff its face is not shared by a
//! second tetrahedron (interface faces owned by two tets are skipped), each
//! Tri6 is split into [`TRI6_SUBTRIS`] = 4 linear triangles, and every
//! triangle is oriented so its normal points away from its parent tet's
//! centroid.

use std::collections::HashMap;

use fema_core::ids::{ElemIdx, EntityTag, NodeIdx, Vec3};
use fema_core::math::{Aabb, cross, dot, sub};
use fema_core::mesh::{Mesh, TriParent};
use fema_core::topology::{TET10_FACES, TRI6_SUBTRIS};
use tracing::warn;

use crate::results::{SurfacePatch, UnstructuredMesh};

/// Sentinel `tri_parent_tet` value for triangles that have no owning
/// tetrahedron (unstructured boundary patch skins; contracts §12.6).
pub const NO_PARENT_TET: ElemIdx = u32::MAX;

/// VTK cell types that describe surface polygons on a [`SurfacePatch`]
/// (contracts §2.3).
const VTK_TRIANGLE: u8 = 5;
/// VTK quad cell type.
const VTK_QUAD: u8 = 9;
/// VTK (general) polygon cell type.
const VTK_POLYGON: u8 = 7;

/// A linear-triangle skin surface over a Tet10 mesh (contracts §12.6).
#[derive(Debug, Clone)]
pub struct SkinMesh {
    /// Skin vertex -> mesh node index (shared vertices are deduplicated).
    ///
    /// For unstructured patch skins see [`skin_from_unstructured`] (initially
    /// skin-local vertex indices) and [`remap_skin_to_internal_points`] (maps
    /// them to global volume point ids).
    pub node_of_vertex: Vec<NodeIdx>,
    /// Vertex positions, parallel to `node_of_vertex` [m].
    pub positions: Vec<Vec3>,
    /// Linear triangles (each boundary Tri6 split into `TRI6_SUBTRIS`), each
    /// oriented outward from its parent tetrahedron.
    pub triangles: Vec<[u32; 3]>,
    /// CAD face tag (`Mesh::tri_face` of the source triangle) of each triangle.
    pub tri_face: Vec<EntityTag>,
    /// Owning tetrahedron of each triangle (the skin side's parent).
    pub tri_parent_tet: Vec<ElemIdx>,
}

impl SkinMesh {
    /// Returns the number of linear triangles.
    #[inline]
    pub fn n_triangles(&self) -> usize {
        self.triangles.len()
    }
}

/// Extracts the external boundary surface of a Tet10 mesh as linear triangles.
///
/// A boundary Tri6 is one whose corner triple matches exactly one tetrahedron
/// face (this agrees with `Mesh::tri_parent` for single-owner faces; interface
/// faces shared by two tets and triangles without any owning tet are skipped).
/// Each Tri6 contributes `TRI6_SUBTRIS` = 4 linear triangles, oriented so that
/// the normal points away from the parent tet's centroid (zero-area
/// degenerate triangles keep the parent's orientation).
///
/// # Malformed meshes
///
/// The function has no error channel and never panics: a mesh that does not
/// satisfy [`Mesh::validate`] is processed on a best-effort basis and the
/// affected parts are skipped, so the returned skin can describe only a subset
/// of the true boundary (or be empty):
///
/// * triangles without a CAD face tag (a `Mesh::tri_face` shorter than
///   `Mesh::tris`) are skipped,
/// * triangles whose node indices fall outside `Mesh::nodes` are skipped,
/// * tetrahedra whose corner node indices fall outside `Mesh::nodes` cannot
///   be oriented and the triangles they own are skipped.
///
/// Every skipped part is reported through [`tracing::warn!`]. Callers that
/// need a complete skin should validate the mesh first and treat a failed
/// validation as an error.
pub fn extract_skin(mesh: &Mesh) -> SkinMesh {
    let n_nodes = mesh.nodes.len();

    // `Mesh::tri_face` is parallel to `Mesh::tris`; without a face tag a
    // triangle cannot be reported on the skin.
    let n_tagged = mesh.tris.len().min(mesh.tri_face.len());
    if n_tagged < mesh.tris.len() {
        warn!(
            triangles = mesh.tris.len(),
            tags = mesh.tri_face.len(),
            "mesh tri_face is shorter than tris; untagged triangles are skipped"
        );
    }

    // Corner triple -> (number of owning tets, first usable owner). Counting
    // over tet faces directly identifies external boundary faces without
    // requiring `Mesh::tri_parent` to be filled. A tet whose corner nodes are
    // out of range still takes part in the count (so that a shared face is
    // not mistaken for a boundary face) but cannot own an oriented triangle.
    let mut faces: HashMap<[NodeIdx; 3], (u32, Option<TriParent>)> =
        HashMap::with_capacity(mesh.tets.len() * 4);
    for (tet_index, tet) in mesh.tets.iter().enumerate() {
        let usable = tet[..4].iter().all(|&node| (node as usize) < n_nodes);
        for (local_face, face) in TET10_FACES.iter().enumerate() {
            let key = sorted_corners([tet[face[0]], tet[face[1]], tet[face[2]]]);
            let owner = TriParent {
                tet: tet_index as ElemIdx,
                local_face: local_face as u8,
            };
            match faces.entry(key) {
                std::collections::hash_map::Entry::Vacant(entry) => {
                    entry.insert((1, usable.then_some(owner)));
                }
                std::collections::hash_map::Entry::Occupied(mut entry) => {
                    let slot = entry.get_mut();
                    slot.0 += 1;
                    if slot.1.is_none() && usable {
                        slot.1 = Some(owner);
                    }
                }
            }
        }
    }

    let mut skin = SkinMesh {
        node_of_vertex: Vec::new(),
        positions: Vec::new(),
        triangles: Vec::new(),
        tri_face: Vec::new(),
        tri_parent_tet: Vec::new(),
    };
    let mut vertex_of_node: HashMap<NodeIdx, u32> = HashMap::with_capacity(n_tagged * 6);

    for (tri_index, tri) in mesh.tris.iter().take(n_tagged).enumerate() {
        if tri.iter().any(|&node| (node as usize) >= n_nodes) {
            warn!(
                triangle = tri_index,
                nodes = n_nodes,
                "boundary triangle refers to a node outside the mesh; skipping it"
            );
            continue;
        }
        let key = sorted_corners([tri[0], tri[1], tri[2]]);
        let Some((count, parent)) = faces.get(&key).copied() else {
            continue;
        };
        if count != 1 {
            continue; // interface face (shared) or orphan triangle
        }
        let Some(parent) = parent else {
            warn!(
                triangle = tri_index,
                "parent tetrahedron of the boundary triangle is unusable; skipping it"
            );
            continue;
        };
        let tet = &mesh.tets[parent.tet as usize];
        let tet_centroid = std::array::from_fn(|axis| {
            (0..4)
                .map(|c| mesh.nodes[tet[c] as usize][axis])
                .sum::<f64>()
                / 4.0
        });

        let mut vertex_of = [0u32; 6];
        for (slot, &node) in tri.iter().enumerate() {
            vertex_of[slot] = *vertex_of_node.entry(node).or_insert_with(|| {
                let index = skin.node_of_vertex.len() as u32;
                skin.node_of_vertex.push(node);
                skin.positions.push(mesh.nodes[node as usize]);
                index
            });
        }
        for slots in TRI6_SUBTRIS {
            let mut triangle = [
                vertex_of[slots[0]],
                vertex_of[slots[1]],
                vertex_of[slots[2]],
            ];
            let p0 = skin.positions[triangle[0] as usize];
            let p1 = skin.positions[triangle[1] as usize];
            let p2 = skin.positions[triangle[2] as usize];
            let normal = cross(sub(p1, p0), sub(p2, p0));
            if dot(normal, sub(p0, tet_centroid)) < 0.0 {
                triangle.swap(1, 2);
            }
            skin.triangles.push(triangle);
            skin.tri_face.push(mesh.tri_face[tri_index]);
            skin.tri_parent_tet.push(parent.tet);
        }
    }

    skin
}

/// Sorts three node indices so that tet/tri face corner sets compare equal
/// regardless of local orientation.
fn sorted_corners(mut corners: [NodeIdx; 3]) -> [NodeIdx; 3] {
    corners.sort_unstable();
    corners
}

/// Builds a linear-triangle boundary skin from unstructured CFD surface
/// patches (contracts §12.6).
///
/// Every polygon cell (VTK types 5 triangle, 9 quad, 7 polygon) of every
/// patch is fan-triangulated around its first corner, preserving the source
/// winding (foamToVTK patch polygons are already outward oriented). Patches
/// carry independent point lists, so vertices are appended patch by patch:
/// `positions` is the concatenation of the patch points and
/// `node_of_vertex[v]` is the **skin-local** vertex index `v` (the invariant
/// `positions[v] == positions[node_of_vertex[v]]` holds). Callers that need
/// global volume point ids for CFD Point-field indexing must map the skin
/// with [`remap_skin_to_internal_points`] using the internal volume mesh.
/// `tri_face[t]` is `patch index + 1` (1-based), letting callers map a
/// triangle back to `patches[tri_face - 1].name`; `tri_parent_tet` is
/// [`NO_PARENT_TET`] because boundary patches have no owning tetrahedron.
///
/// Mirroring [`extract_skin`], malformed input never panics: non-polygon
/// cells, missing/non-monotonic/out-of-range offsets, point indices outside
/// the patch, and cells whose corner count does not match their VTK type are
/// skipped with a [`tracing::warn!`] instead of being clamped or truncated.
#[must_use]
pub fn skin_from_unstructured(patches: &[SurfacePatch]) -> SkinMesh {
    let mut skin = SkinMesh {
        node_of_vertex: Vec::new(),
        positions: Vec::new(),
        triangles: Vec::new(),
        tri_face: Vec::new(),
        tri_parent_tet: Vec::new(),
    };
    for (patch_index, patch) in patches.iter().enumerate() {
        let n_points = patch.mesh.points.len();
        let connectivity_len = patch.mesh.connectivity.len();
        let (Ok(vertex_base), Ok(n_points_u32)) =
            (u32::try_from(skin.positions.len()), u32::try_from(n_points))
        else {
            warn!(
                patch = %patch.name,
                points = n_points,
                "patch point list exceeds the skin vertex index range; skipping the patch"
            );
            continue;
        };
        let Some(vertex_end) = vertex_base.checked_add(n_points_u32) else {
            warn!(
                patch = %patch.name,
                points = n_points,
                "patch point list exceeds the skin vertex index range; skipping the patch"
            );
            continue;
        };
        skin.node_of_vertex.extend(vertex_base..vertex_end);
        skin.positions.extend_from_slice(&patch.mesh.points);

        for (cell_index, &cell_type) in patch.mesh.cell_types.iter().enumerate() {
            let (Some(&raw_start), Some(&raw_end)) = (
                patch.mesh.offsets.get(cell_index),
                patch.mesh.offsets.get(cell_index + 1),
            ) else {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    "patch offsets are shorter than the cell list; skipping the cell"
                );
                continue;
            };
            let start = raw_start as usize;
            let end = raw_end as usize;
            if start > end {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    start,
                    end,
                    "patch cell offsets are non-monotonic; skipping the cell"
                );
                continue;
            }
            if end > connectivity_len {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    start,
                    end,
                    connectivity = connectivity_len,
                    "patch cell offset exceeds the patch connectivity; skipping the cell"
                );
                continue;
            }
            let Some(corners) = patch.mesh.connectivity.get(start..end) else {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    "patch cell connectivity range is invalid; skipping the cell"
                );
                continue;
            };
            if corners.iter().any(|&p| p as usize >= n_points) {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    "patch cell refers to a point outside the patch; skipping it"
                );
                continue;
            }
            if !matches!(cell_type, VTK_TRIANGLE | VTK_QUAD | VTK_POLYGON) {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    cell_type,
                    "unsupported patch cell type; skipping it"
                );
                continue;
            }
            let valid_arity = match cell_type {
                VTK_TRIANGLE => corners.len() == 3,
                VTK_QUAD => corners.len() == 4,
                VTK_POLYGON => corners.len() >= 3,
                _ => false,
            };
            if !valid_arity {
                warn!(
                    patch = %patch.name,
                    cell = cell_index,
                    cell_type,
                    corners = corners.len(),
                    "patch cell corner count does not match its VTK type; skipping it"
                );
                continue;
            }
            for index in 1..corners.len() - 1 {
                skin.triangles.push([
                    vertex_base + corners[0],
                    vertex_base + corners[index],
                    vertex_base + corners[index + 1],
                ]);
                skin.tri_face.push((patch_index + 1) as EntityTag);
                skin.tri_parent_tet.push(NO_PARENT_TET);
            }
        }
    }
    skin
}

/// Canonical key of one coordinate for exact point matching (normalizes
/// `-0.0` to `+0.0`).
fn point_key(point: Vec3) -> [u64; 3] {
    point.map(|value| {
        if value == 0.0 {
            0.0_f64.to_bits()
        } else {
            value.to_bits()
        }
    })
}

/// Spatial-hash cell containing `point` for a grid rooted at `origin` with a
/// positive, finite `cell_size`. Returns `None` when the cell coordinates are
/// not representable.
fn grid_cell(point: Vec3, origin: Vec3, cell_size: f64) -> Option<[i64; 3]> {
    let mut cell = [0_i64; 3];
    for (axis, slot) in cell.iter_mut().enumerate() {
        let coordinate = ((point[axis] - origin[axis]) / cell_size).floor();
        if !coordinate.is_finite() || coordinate < i64::MIN as f64 || coordinate > i64::MAX as f64 {
            return None;
        }
        *slot = coordinate as i64;
    }
    Some(cell)
}

/// Finds the nearest point to `query` within `tolerance` in the spatial hash
/// grid, breaking equal-distance ties by the smaller global point index.
fn nearest_in_grid(
    grid: &HashMap<[i64; 3], Vec<(u32, Vec3)>>,
    origin: Vec3,
    tolerance: f64,
    query: Vec3,
) -> Option<u32> {
    if !query.iter().all(|coordinate| coordinate.is_finite()) {
        return None;
    }
    let center = grid_cell(query, origin, tolerance)?;
    let tolerance2 = tolerance * tolerance;
    let mut best: Option<(u32, f64)> = None;
    for dx in -1..=1_i64 {
        let Some(cx) = center[0].checked_add(dx) else {
            continue;
        };
        for dy in -1..=1_i64 {
            let Some(cy) = center[1].checked_add(dy) else {
                continue;
            };
            for dz in -1..=1_i64 {
                let Some(cz) = center[2].checked_add(dz) else {
                    continue;
                };
                let Some(candidates) = grid.get(&[cx, cy, cz]) else {
                    continue;
                };
                for &(index, candidate) in candidates {
                    let delta = [
                        candidate[0] - query[0],
                        candidate[1] - query[1],
                        candidate[2] - query[2],
                    ];
                    let distance2 = delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2];
                    if distance2 <= tolerance2
                        && best.is_none_or(|(best_index, best_distance2)| {
                            distance2 < best_distance2
                                || (distance2 == best_distance2 && index < best_index)
                        })
                    {
                        best = Some((index, distance2));
                    }
                }
            }
        }
    }
    best.map(|(index, _)| index)
}

/// Remaps every skin vertex of an unstructured patch skin onto the matching
/// global point index of the volume mesh `internal`.
///
/// [`skin_from_unstructured`] concatenates the independent patch point lists,
/// so its `node_of_vertex` is only a skin-local index while CFD result fields
/// on the volume mesh are indexed by global point ids. This helper overwrites
/// `skin.node_of_vertex` (parallel to `skin.positions`; any previous mapping
/// is ignored) with those global ids:
///
/// 1. exact coordinate-bit match first (normalizing `-0.0` to `+0.0`), so a
///    patch point normally maps to its identical volume point directly;
/// 2. otherwise the nearest internal point within `1e-9 × bbox diagonal`
///    (or `1e-12` for an empty/degenerate bounding box), searched through a
///    spatial hash grid over the internal points.
///
/// Vertices that cannot be matched get `u32::MAX` and are reported with a
/// [`tracing::warn!`] so downstream support checks reject the mapping instead
/// of painting mis-indexed data. Non-finite coordinates are never matched,
/// and the function never panics.
pub fn remap_skin_to_internal_points(skin: &mut SkinMesh, internal: &UnstructuredMesh) {
    let bbox = Aabb::from_points(
        internal
            .points
            .iter()
            .filter(|point| point.iter().all(|coordinate| coordinate.is_finite())),
    );
    let diagonal = bbox.diagonal();
    let scaled_tolerance = 1.0e-9 * diagonal;
    let tolerance = if scaled_tolerance.is_finite() && scaled_tolerance > 0.0 {
        scaled_tolerance
    } else {
        1.0e-12
    };

    let mut by_key: HashMap<[u64; 3], u32> = HashMap::with_capacity(internal.points.len());
    let mut grid: HashMap<[i64; 3], Vec<(u32, Vec3)>> = HashMap::new();
    for (index, &point) in internal.points.iter().enumerate() {
        if !point.iter().all(|coordinate| coordinate.is_finite()) {
            continue;
        }
        let Ok(index_u32) = u32::try_from(index) else {
            continue;
        };
        by_key.entry(point_key(point)).or_insert(index_u32);
        if let Some(cell) = grid_cell(point, bbox.min, tolerance) {
            grid.entry(cell).or_default().push((index_u32, point));
        }
    }

    let mut unmatched = 0_usize;
    let mut node_of_vertex = Vec::with_capacity(skin.positions.len());
    for &position in &skin.positions {
        let node = if position.iter().all(|coordinate| coordinate.is_finite()) {
            by_key.get(&point_key(position)).copied().or_else(|| {
                let within_bbox = (0..3).all(|axis| {
                    position[axis] >= bbox.min[axis] - tolerance
                        && position[axis] <= bbox.max[axis] + tolerance
                });
                if within_bbox {
                    nearest_in_grid(&grid, bbox.min, tolerance, position)
                } else {
                    None
                }
            })
        } else {
            None
        };
        match node {
            Some(index) => node_of_vertex.push(index),
            None => {
                unmatched += 1;
                node_of_vertex.push(u32::MAX);
            }
        }
    }
    skin.node_of_vertex = node_of_vertex;
    if unmatched > 0 {
        warn!(
            vertices = skin.positions.len(),
            unmatched, "unstructured skin vertices could not be mapped to volume points"
        );
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use approx::assert_relative_eq;
    use fema_core::math::{cross, dot, norm, sub};
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// Builds the unit box mesh with the given divisions.
    fn unit_box(divisions: [usize; 3]) -> fema_core::mesh::Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Number of distinct nodes appearing in the mesh's boundary triangles.
    fn boundary_node_count(mesh: &fema_core::mesh::Mesh) -> usize {
        mesh.tris
            .iter()
            .flat_map(|tri| tri.iter())
            .collect::<HashSet<_>>()
            .len()
    }

    #[test]
    fn box_skin_has_all_boundary_faces_split_into_linear_tris() {
        // The box is a single volume, so every Mesh::tri is on the skin.
        for divisions in [[1, 1, 1], [2, 1, 1], [2, 2, 2], [3, 2, 1]] {
            let mesh = unit_box(divisions);
            let skin = extract_skin(&mesh);

            assert_eq!(skin.triangles.len(), 4 * mesh.tris.len());
            assert_eq!(skin.tri_face.len(), skin.triangles.len());
            assert_eq!(skin.tri_parent_tet.len(), skin.triangles.len());
            assert_eq!(skin.node_of_vertex.len(), boundary_node_count(&mesh));
            assert_eq!(skin.positions.len(), skin.node_of_vertex.len());
        }

        // Exact counts for the 2x2x2 box: 48 boundary Tri6 -> 192 linear
        // triangles over 98 unique vertices, 32 per CAD face.
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);
        assert_eq!(mesh.tris.len(), 48);
        assert_eq!(skin.triangles.len(), 192);
        assert_eq!(skin.node_of_vertex.len(), 98);
        for tag in 1..=6u32 {
            let per_face = skin
                .triangles
                .iter()
                .zip(&skin.tri_face)
                .filter(|&(_, face)| *face == tag)
                .count();
            assert_eq!(per_face, 32, "face tag {tag}");
        }
    }

    #[test]
    fn skin_vertices_map_to_real_mesh_nodes() {
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);

        assert!(
            skin.node_of_vertex
                .iter()
                .all(|&n| (n as usize) < mesh.nodes.len())
        );
        for (vertex, &node) in skin.node_of_vertex.iter().enumerate() {
            assert_relative_eq!(
                skin.positions[vertex].as_slice(),
                mesh.nodes[node as usize].as_slice(),
                epsilon = 1e-15,
            );
        }
        // Vertices are unique.
        assert_eq!(
            skin.node_of_vertex.iter().collect::<HashSet<_>>().len(),
            skin.node_of_vertex.len()
        );
    }

    #[test]
    fn every_triangle_points_away_from_its_parent_tet() {
        for divisions in [[1, 1, 1], [2, 2, 2], [3, 1, 2]] {
            let mesh = unit_box(divisions);
            let skin = extract_skin(&mesh);
            for (triangle, &tet) in skin.triangles.iter().zip(&skin.tri_parent_tet) {
                let p = [
                    skin.positions[triangle[0] as usize],
                    skin.positions[triangle[1] as usize],
                    skin.positions[triangle[2] as usize],
                ];
                let normal = cross(sub(p[1], p[0]), sub(p[2], p[0]));
                assert!(norm(normal) > 0.0, "zero-area triangle");
                let centroid = std::array::from_fn(|axis| {
                    (0..4)
                        .map(|c| mesh.nodes[mesh.tets[tet as usize][c] as usize][axis])
                        .sum::<f64>()
                        / 4.0
                });
                assert!(
                    dot(normal, sub(p[0], centroid)) > 0.0,
                    "triangle {triangle:?} faces its parent tet {tet}"
                );
            }
        }
    }

    #[test]
    fn linear_tris_tile_the_parent_tri6() {
        // The four linear triangles of each Tri6 cover the quadratic face.
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);

        let tri6_area: f64 = mesh.tris.iter().map(|tri| tri6_area(&mesh, tri)).sum();
        let skin_area: f64 = skin
            .triangles
            .iter()
            .map(|t| {
                let p = [
                    skin.positions[t[0] as usize],
                    skin.positions[t[1] as usize],
                    skin.positions[t[2] as usize],
                ];
                norm(cross(sub(p[1], p[0]), sub(p[2], p[0]))) / 2.0
            })
            .sum();
        assert_relative_eq!(skin_area, tri6_area, max_relative = 1e-12);
        assert_relative_eq!(skin_area, 6.0, max_relative = 1e-12); // unit box surface
    }

    #[test]
    fn interface_faces_are_not_skin() {
        // Two tets glued along face (0, 1, 2): the shared face must be
        // excluded, the six outer faces included.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 2.0],
        ];
        let tets = vec![
            [0, 1, 2, 3, 0, 0, 0, 0, 0, 0],
            [0, 1, 2, 4, 0, 0, 0, 0, 0, 0],
        ];
        // Boundary faces plus the shared interface face.
        let tris = vec![
            [0, 1, 3, 0, 0, 0],
            [0, 2, 3, 0, 0, 0],
            [1, 2, 3, 0, 0, 0],
            [0, 1, 4, 0, 0, 0],
            [0, 2, 4, 0, 0, 0],
            [1, 2, 4, 0, 0, 0],
            [0, 1, 2, 0, 0, 0],
        ];
        let mut mesh = fema_core::mesh::Mesh {
            nodes,
            tets,
            tet_volume: vec![1, 1],
            tris,
            tri_face: vec![1, 2, 3, 4, 5, 6, 7],
            ..fema_core::mesh::Mesh::default()
        };
        mesh.normalize().expect("hand-built mesh must link");

        let skin = extract_skin(&mesh);
        assert_eq!(mesh.tris.len(), 7);
        assert_eq!(skin.triangles.len(), 24); // 6 boundary Tri6 x 4
        // The interface face (tag 7) contributes no triangle.
        assert!(!skin.tri_face.contains(&7));
        for tag in 1..=6u32 {
            assert_eq!(skin.tri_face.iter().filter(|&&f| f == tag).count(), 4);
        }
    }

    #[test]
    fn empty_mesh_yields_empty_skin() {
        let skin = extract_skin(&fema_core::mesh::Mesh::default());
        assert!(skin.node_of_vertex.is_empty());
        assert!(skin.positions.is_empty());
        assert!(skin.triangles.is_empty());
        assert!(skin.tri_face.is_empty());
        assert!(skin.tri_parent_tet.is_empty());
    }

    #[test]
    fn short_tri_face_does_not_panic() {
        // `Mesh::tri_face` shorter than `Mesh::tris`: the untagged triangles
        // are skipped instead of panicking on an out-of-range tag index.
        let mut mesh = unit_box([1, 1, 1]);
        let n_tris = mesh.tris.len();
        assert!(n_tris > 1);
        mesh.tri_face.truncate(1);

        let skin = extract_skin(&mesh);
        // Only the first (tagged) triangle contributes; it is on the skin.
        assert_eq!(skin.triangles.len(), 4);
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        assert_eq!(skin.tri_parent_tet.len(), skin.triangles.len());
        assert!(
            skin.triangles
                .iter()
                .all(|t| t.iter().all(|&v| (v as usize) < skin.positions.len()))
        );
    }

    #[test]
    fn out_of_range_tri_node_does_not_panic() {
        // A triangle referring to a node outside `Mesh::nodes` is skipped
        // instead of panicking on the node lookup.
        let mut mesh = unit_box([1, 1, 1]);
        let n_tris = mesh.tris.len();
        let out_of_range = mesh.nodes.len() as u32 + 10;
        // Slot 3 is a mid-side node; the corner triple still matches a tet
        // face, so the invalid node is only caught by the bounds check.
        mesh.tris[0][3] = out_of_range;

        let skin = extract_skin(&mesh);
        // The offending triangle is dropped, the rest of the skin survives.
        assert_eq!(skin.triangles.len(), 4 * (n_tris - 1));
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        assert!(
            skin.node_of_vertex
                .iter()
                .all(|&n| (n as usize) < mesh.nodes.len())
        );
    }

    #[test]
    fn out_of_range_tet_node_does_not_panic() {
        // A tetrahedron whose corner node is out of range cannot be oriented;
        // the triangles it owns are skipped instead of panicking.
        let mut mesh = unit_box([1, 1, 1]);
        let out_of_range = mesh.nodes.len() as u32 + 10;
        mesh.tets[0][3] = out_of_range;

        let skin = extract_skin(&mesh);
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        // The triangles owned by the broken tet are dropped, the rest of the
        // boundary is still extracted.
        assert!(!skin.triangles.is_empty());
        assert!(skin.triangles.len() < 4 * mesh.tris.len());
        assert!(
            skin.triangles
                .iter()
                .all(|t| t.iter().all(|&v| (v as usize) < skin.positions.len()))
        );
    }

    /// Area of a Tri6 as the sum of its four linear sub-triangles.
    fn tri6_area(mesh: &fema_core::mesh::Mesh, tri: &[NodeIdx; 6]) -> f64 {
        fema_core::topology::TRI6_SUBTRIS
            .iter()
            .map(|s| {
                let p = [
                    mesh.nodes[tri[s[0]] as usize],
                    mesh.nodes[tri[s[1]] as usize],
                    mesh.nodes[tri[s[2]] as usize],
                ];
                norm(cross(sub(p[1], p[0]), sub(p[2], p[0]))) / 2.0
            })
            .sum()
    }

    fn patch(
        name: &str,
        points: Vec<Vec3>,
        connectivity: Vec<u32>,
        cell_types: Vec<u8>,
    ) -> SurfacePatch {
        let mut offsets = vec![0];
        let mut cursor = 0u32;
        for &cell_type in &cell_types {
            let stride = match cell_type {
                VTK_TRIANGLE => 3,
                VTK_QUAD => 4,
                VTK_POLYGON => connectivity.len() as u32 - cursor,
                _ => 0,
            };
            cursor += stride;
            offsets.push(cursor);
        }
        SurfacePatch {
            name: name.to_owned(),
            mesh: crate::results::UnstructuredMesh {
                points,
                connectivity,
                offsets,
                cell_types,
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        }
    }

    #[test]
    fn skin_from_unstructured_fans_quads_and_polygons() {
        let patch = patch(
            "inlet",
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [2.0, 0.0, 0.0],
                [2.0, 1.0, 0.0],
                [3.0, 0.5, 0.0],
            ],
            // Quad (0,1,2,3), triangle (1,4,5), pentagon (0,1,6,5,3).
            vec![0, 1, 2, 3, 1, 4, 5, 0, 1, 6, 5, 3],
            vec![VTK_QUAD, VTK_TRIANGLE, VTK_POLYGON],
        );
        let skin = skin_from_unstructured(std::slice::from_ref(&patch));
        assert_eq!(skin.positions, patch.mesh.points);
        assert_eq!(
            skin.node_of_vertex,
            (0..patch.mesh.points.len() as u32).collect::<Vec<_>>()
        );
        assert_eq!(
            skin.triangles,
            vec![
                [0, 1, 2],
                [0, 2, 3],
                [1, 4, 5],
                [0, 1, 6],
                [0, 6, 5],
                [0, 5, 3],
            ],
            "fan triangulation around corner 0, source winding preserved"
        );
        assert_eq!(skin.tri_face, vec![1; 6]);
        assert_eq!(skin.tri_parent_tet, vec![NO_PARENT_TET; 6]);
    }

    #[test]
    fn skin_from_unstructured_tags_patches_with_index_plus_one() {
        let patch_a = patch(
            "walls",
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            vec![0, 1, 2],
            vec![VTK_TRIANGLE],
        );
        let patch_b = patch(
            "outlet",
            vec![[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            vec![0, 1, 2],
            vec![VTK_TRIANGLE],
        );
        let skin = skin_from_unstructured(&[patch_a, patch_b]);
        assert_eq!(
            skin.positions.len(),
            6,
            "patch point lists are concatenated"
        );
        assert_eq!(skin.node_of_vertex, vec![0, 1, 2, 3, 4, 5]);
        assert_eq!(
            skin.triangles,
            vec![[0, 1, 2], [3, 4, 5]],
            "second patch vertices are offset by the first patch's point count"
        );
        assert_eq!(skin.tri_face, vec![1, 2], "tri_face = patch index + 1");
        for (vertex, &node) in skin.node_of_vertex.iter().enumerate() {
            assert_eq!(
                skin.positions[vertex], skin.positions[node as usize],
                "node_of_vertex is the skin-local vertex identity"
            );
        }
        assert!(skin.tri_parent_tet.iter().all(|&t| t == NO_PARENT_TET));
    }

    #[test]
    fn skin_from_unstructured_handles_empty_and_malformed_input() {
        assert!(
            skin_from_unstructured(&[]).triangles.is_empty(),
            "no patches -> empty skin"
        );
        let mut broken = patch(
            "bad",
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            vec![0, 1, 2],
            vec![VTK_TRIANGLE],
        );
        broken.mesh.points.clear();
        let skin = skin_from_unstructured(std::slice::from_ref(&broken));
        assert!(skin.triangles.is_empty(), "out-of-range points are skipped");
        assert!(skin.positions.is_empty());

        let mut non_polygon = patch(
            "line",
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            vec![0, 1],
            vec![3],
        );
        non_polygon.mesh.offsets = vec![0, 2];
        let skin = skin_from_unstructured(std::slice::from_ref(&non_polygon));
        assert!(skin.triangles.is_empty(), "non-polygon cells are skipped");
        assert_eq!(skin.positions.len(), 2, "points still kept");
    }

    #[test]
    fn skin_from_unstructured_empty_inputs_have_all_fields_empty() {
        let skin = skin_from_unstructured(&[]);
        assert!(skin.node_of_vertex.is_empty());
        assert!(skin.positions.is_empty());
        assert!(skin.triangles.is_empty());
        assert!(skin.tri_face.is_empty());
        assert!(skin.tri_parent_tet.is_empty());

        let empty_patch = patch("empty", Vec::new(), Vec::new(), Vec::new());
        let skin = skin_from_unstructured(std::slice::from_ref(&empty_patch));
        assert!(skin.node_of_vertex.is_empty());
        assert!(skin.positions.is_empty());
        assert!(skin.triangles.is_empty());
        assert!(skin.tri_face.is_empty());
        assert!(skin.tri_parent_tet.is_empty());
    }

    #[test]
    fn skin_from_unstructured_skips_truncated_polygon_instead_of_clamping() {
        // A quad whose declared connectivity end (4) exceeds connectivity.len()
        // (3) used to be silently clamped and fan-triangulated as a triangle.
        let truncated = patch(
            "truncated",
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            vec![0, 1, 2],
            vec![VTK_QUAD],
        );
        assert_eq!(truncated.mesh.offsets, vec![0, 4]);
        let skin = skin_from_unstructured(std::slice::from_ref(&truncated));
        assert!(skin.triangles.is_empty(), "malformed quad is skipped");
        assert_eq!(skin.positions.len(), 4, "patch points are still kept");
        assert_eq!(skin.node_of_vertex, vec![0, 1, 2, 3]);
        assert!(skin.tri_face.is_empty());
        assert!(skin.tri_parent_tet.is_empty());
    }

    #[test]
    fn skin_from_unstructured_keeps_valid_cells_and_skips_bad_offsets() {
        let points = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ];
        let base = || {
            patch(
                "mixed",
                points.clone(),
                vec![0, 1, 2, 1, 3, 2],
                vec![VTK_TRIANGLE, VTK_TRIANGLE],
            )
        };

        // Cell 1's end exceeds the connectivity length: only cell 0 survives.
        let mut past_end = base();
        past_end.mesh.offsets = vec![0, 3, 99];
        let skin = skin_from_unstructured(std::slice::from_ref(&past_end));
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);
        assert_eq!(skin.tri_face, vec![1]);
        assert_eq!(skin.tri_parent_tet, vec![NO_PARENT_TET]);

        // Non-monotonic offsets: cell 1 has start > end.
        let mut non_monotonic = base();
        non_monotonic.mesh.offsets = vec![0, 3, 2];
        let skin = skin_from_unstructured(std::slice::from_ref(&non_monotonic));
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);

        // Missing trailing offset for cell 1.
        let mut short_offsets = base();
        short_offsets.mesh.offsets = vec![0, 3];
        let skin = skin_from_unstructured(std::slice::from_ref(&short_offsets));
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);

        // Cell 1 references a point outside the patch.
        let mut bad_point = base();
        bad_point.mesh.connectivity = vec![0, 1, 2, 0, 1, 99];
        let skin = skin_from_unstructured(std::slice::from_ref(&bad_point));
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);

        // Later cells start beyond connectivity.len() and are skipped too.
        let mut start_past_end = base();
        start_past_end.mesh.offsets = vec![0, 3, 10, 12];
        start_past_end.mesh.cell_types.push(VTK_TRIANGLE);
        let skin = skin_from_unstructured(std::slice::from_ref(&start_past_end));
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);
    }

    #[test]
    fn skin_from_unstructured_skips_cells_with_wrong_corner_count() {
        let points = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ];
        // Quad with only 3 corners and triangle with 4 corners.
        let mut bad_cells = patch(
            "bad_arity",
            points,
            vec![0, 1, 2, 0, 1, 2, 3],
            vec![VTK_QUAD, VTK_TRIANGLE],
        );
        bad_cells.mesh.offsets = vec![0, 3, 7];
        let skin = skin_from_unstructured(std::slice::from_ref(&bad_cells));
        assert!(skin.triangles.is_empty());
    }

    fn internal_mesh(points: Vec<Vec3>) -> UnstructuredMesh {
        UnstructuredMesh {
            points,
            connectivity: Vec::new(),
            offsets: vec![0],
            cell_types: Vec::new(),
        }
    }

    #[test]
    fn remap_skin_maps_patch_local_vertices_to_global_volume_point_ids() {
        let patch_a = patch(
            "walls",
            vec![[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            vec![0, 1, 2],
            vec![VTK_TRIANGLE],
        );
        let patch_b = patch(
            "outlet",
            vec![[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            Vec::new(),
            Vec::new(),
        );
        let internal = internal_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let mut skin = skin_from_unstructured(&[patch_a, patch_b]);
        assert_eq!(
            skin.node_of_vertex,
            vec![0, 1, 2, 3, 4],
            "skin-local ids before remap"
        );
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);

        remap_skin_to_internal_points(&mut skin, &internal);

        // Patch A: local 0 -> global 1, local 1 -> global 0, local 2 -> global 2.
        // Patch B: local 3 -> global 3, local 4 -> global 2.
        assert_eq!(skin.node_of_vertex, vec![1, 0, 2, 3, 2]);
        assert_eq!(skin.triangles, vec![[0, 1, 2]], "topology is unchanged");
        assert_eq!(skin.positions.len(), 5, "positions are unchanged");
    }

    #[test]
    fn remap_treats_negative_zero_as_positive_zero() {
        let patch = patch("walls", vec![[-0.0, 0.0, 0.0]], Vec::new(), Vec::new());
        let internal = internal_mesh(vec![[0.0, 0.0, 0.0]]);
        let mut skin = skin_from_unstructured(std::slice::from_ref(&patch));
        remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(skin.node_of_vertex, vec![0]);
    }

    #[test]
    fn remap_falls_back_to_spatial_grid_within_tolerance() {
        let origin = [1.0e6, -2.0e6, 3.0e6];
        let internal = internal_mesh(vec![
            origin,
            [origin[0] + 1.0, origin[1], origin[2]],
            [origin[0], origin[1] + 1.0, origin[2]],
            [origin[0], origin[1], origin[2] + 1.0],
        ]);
        let tolerance = 1.0e-9 * 3.0_f64.sqrt();
        // Just across the grid-cell boundary below the bbox minimum, within
        // tolerance of point 0 (exercises neighbour-cell lookup).
        let near_origin = [origin[0] - 0.25 * tolerance, origin[1], origin[2]];
        // Within tolerance of point 1.
        let near_second = [origin[0] + 1.0 + 0.25 * tolerance, origin[1], origin[2]];
        // Outside tolerance of every point: stays unmatched.
        let far = [origin[0] + 1.0 + 2.0 * tolerance, origin[1], origin[2]];
        let patch = patch(
            "walls",
            vec![
                near_origin,
                near_second,
                [origin[0], origin[1] + 1.0, origin[2]],
                far,
            ],
            vec![0, 1, 2],
            vec![VTK_TRIANGLE],
        );
        let mut skin = skin_from_unstructured(std::slice::from_ref(&patch));
        remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(skin.node_of_vertex, vec![0, 1, 2, u32::MAX]);
        assert_eq!(skin.triangles, vec![[0, 1, 2]]);
    }

    #[test]
    fn remap_handles_empty_unmatched_and_non_finite_inputs_without_panicking() {
        let mut empty = skin_from_unstructured(&[]);
        let internal = internal_mesh(vec![[0.0, 0.0, 0.0]]);
        remap_skin_to_internal_points(&mut empty, &internal);
        assert!(empty.node_of_vertex.is_empty());

        let walls = patch(
            "walls",
            vec![[5.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0], [0.0, 0.0, 0.0]],
            Vec::new(),
            Vec::new(),
        );
        let mut skin = skin_from_unstructured(std::slice::from_ref(&walls));
        remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(skin.node_of_vertex, vec![u32::MAX, u32::MAX, 0]);

        let no_points = internal_mesh(Vec::new());
        let mut skin = skin_from_unstructured(std::slice::from_ref(&walls));
        remap_skin_to_internal_points(&mut skin, &no_points);
        assert_eq!(skin.node_of_vertex, vec![u32::MAX, u32::MAX, u32::MAX]);

        // Non-finite volume points are ignored by both exact and grid matching.
        let non_finite = internal_mesh(vec![
            [f64::NAN, 0.0, 0.0],
            [f64::INFINITY, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ]);
        let nan_only = patch("walls", vec![[f64::NAN, 0.0, 0.0]], Vec::new(), Vec::new());
        let mut skin = skin_from_unstructured(std::slice::from_ref(&nan_only));
        remap_skin_to_internal_points(&mut skin, &non_finite);
        assert_eq!(skin.node_of_vertex, vec![u32::MAX]);
    }
}
