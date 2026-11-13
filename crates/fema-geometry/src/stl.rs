//! STL reading, scaling and watertight checking — task M1-22.
//!
//! STL has no units: the case-file key `[geometry] stl_scale` (default 1.0)
//! multiplies every coordinate (decision D12). Both binary and ASCII STL are
//! accepted for reading; writing is binary only (it is what gmsh consumes).
//!
//! Vertex merging: `stl_io` already merges bit-identical vertices. On top of
//! that, vertices closer than `1e-7 · bbox_diagonal` are merged, which
//! repairs CAD exports whose shared corners differ by one float round-trip
//! (the STL format stores `f32`, whose unit in the last place is about
//! `6e-8` relative). The merge is distance-bounded: the vertices are bucketed
//! into a grid of that tolerance and every point is compared against the
//! points of the 27 neighbouring cells, so points that straddle a cell
//! boundary are merged as well. The tolerance is purely proportional to the
//! bounding-box diagonal; there is no absolute floor.
//!
//! Watertightness: an undirected edge must be used by exactly two triangles
//! (`open` = used once, `nonmanifold` = used 3+ times) and consistent
//! orientation means every *directed* edge appears exactly once, so every
//! undirected edge occurs once in each direction (`inconsistent` = an edge
//! used twice in the same direction). Outward orientation is assumed when the
//! signed volume is positive; an inward-oriented mesh (negative volume) is
//! flipped in [`load_checked_stl`] with a warning, which is not an error.

use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, Write};
use std::path::Path;

use fema_core::ids::Vec3;
use fema_core::math::{self, Aabb};
use tracing::{debug, warn};

use crate::error::GeometryError;

/// Triangle soup loaded from an STL file (vertex positions, index triplets).
pub type StlMesh = (Vec<Vec3>, Vec<[u32; 3]>);

/// Loaded STL geometry plus its [`StlReport`], as returned by
/// [`load_checked_stl`].
pub type CheckedStl = (Vec<Vec3>, Vec<[u32; 3]>, StlReport);

/// Watertightness and integrity report for a triangle mesh.
///
/// Produced by [`check_watertight`]; carried through [`load_checked_stl`] after
/// any orientation fix so callers can log provenance.
#[derive(Debug, Clone, PartialEq)]
pub struct StlReport {
    /// Number of triangles.
    pub n_triangles: usize,
    /// Number of (merged) vertices.
    pub n_vertices: usize,
    /// Undirected edges used by exactly one triangle (the mesh leaks here).
    pub open_edges: usize,
    /// Undirected edges used by more than two triangles.
    pub nonmanifold_edges: usize,
    /// Edges used twice with the same direction (inconsistent orientation).
    pub inconsistent_edges: usize,
    /// Triangles with zero area or out-of-range vertex indices.
    pub degenerate_triangles: usize,
    /// Signed volume Σ v₀·(v₁×v₂)/6; positive for an outward-oriented mesh.
    pub signed_volume: f64,
    /// Bounding box of the vertices referenced by well-formed triangles.
    pub bbox: Aabb,
    /// Midpoint of the first problematic edge (or `None` for a clean mesh).
    pub example_problem_point: Option<Vec3>,
}

/// Reads a binary or ASCII STL and returns merged vertices and triangle vertex
/// indices.
///
/// Vertices closer than the merge tolerance (see module docs) are merged;
/// indices are remapped accordingly. Triangle orientation is left untouched.
/// An STL file without a single triangle is rejected: it carries no geometry
/// and would slip through the watertightness check as an empty, "closed"
/// mesh.
///
/// # Errors
/// [`GeometryError::FileNotFound`] if the file is missing,
/// [`GeometryError::StlParse`] if it is not a valid STL or has no triangles,
/// [`GeometryError::Io`] on read errors.
pub fn read_stl(path: &Path) -> Result<StlMesh, GeometryError> {
    let file = match File::open(path) {
        Ok(file) => file,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            return Err(GeometryError::FileNotFound(path.to_owned()));
        }
        Err(err) => return Err(GeometryError::Io(err)),
    };
    let mut reader = BufReader::new(file);
    let mesh = stl_io::read_stl(&mut reader).map_err(|err| GeometryError::StlParse {
        path: path.to_owned(),
        message: err.to_string(),
    })?;

    if mesh.faces.is_empty() {
        return Err(GeometryError::StlParse {
            path: path.to_owned(),
            message: "the STL file has no triangles".to_owned(),
        });
    }

    let vertices: Vec<Vec3> = mesh
        .vertices
        .iter()
        .map(|v| [f64::from(v.0[0]), f64::from(v.0[1]), f64::from(v.0[2])])
        .collect();
    if vertices.len() > u32::MAX as usize {
        return Err(GeometryError::StlParse {
            path: path.to_owned(),
            message: format!(
                "the STL file has {} vertices, more than the u32 index space allows",
                vertices.len()
            ),
        });
    }
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(mesh.faces.len());
    for face in &mesh.faces {
        tris.push([
            index32(face.vertices[0], path)?,
            index32(face.vertices[1], path)?,
            index32(face.vertices[2], path)?,
        ]);
    }

    let merged = merge_nearby_vertices(&vertices, &tris);
    debug!(
        path = %path.display(),
        triangles = merged.1.len(),
        "read STL ({} raw vertices, {} after merging)",
        vertices.len(),
        merged.0.len()
    );
    Ok(merged)
}

/// Converts one `usize` vertex index into the `u32` index space, reporting an
/// [`GeometryError::StlParse`] naming `path` if it does not fit.
fn index32(index: usize, path: &Path) -> Result<u32, GeometryError> {
    u32::try_from(index).map_err(|_| GeometryError::StlParse {
        path: path.to_owned(),
        message: format!("vertex index {index} exceeds the u32 index space"),
    })
}

/// Relative merge tolerance: a bit above one `f32` unit in the last place, so
/// that corners which survived a float round-trip through an STL file are
/// merged while genuinely distinct vertices are not.
const MERGE_REL_TOLERANCE: f64 = 1e-7;

/// Merges vertices that lie within `MERGE_REL_TOLERANCE · bbox_diagonal` of
/// each other, returning the compacted vertex list and re-indexed triangles.
///
/// The merge is distance-bounded, not cell-bounded: the vertices are bucketed
/// into a grid whose cells have the tolerance's size and every point is
/// compared against the points of the 27 neighbouring cells. Points that
/// straddle a cell boundary are therefore merged as well, while two points
/// that are farther apart than the tolerance never are.
fn merge_nearby_vertices(vertices: &[Vec3], tris: &[[u32; 3]]) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let bbox = Aabb::from_points(vertices.iter());
    let tolerance = MERGE_REL_TOLERANCE * bbox.diagonal();
    // A degenerate model (all points identical) has a zero-length diagonal;
    // the grid then falls back to a unit cell and only exactly equal points
    // are merged.
    let cell = if tolerance > 0.0 { tolerance } else { 1.0 };
    let cell_of = |p: Vec3| -> [i64; 3] {
        let mut key = [0i64; 3];
        for (axis, key) in key.iter_mut().enumerate() {
            *key = ((p[axis] - bbox.min[axis]) / cell).floor() as i64;
        }
        key
    };

    // Representatives of the cells seen so far, and the vertex each of them
    // stands for.
    let mut cell_vertices: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let mut merged: Vec<Vec3> = Vec::new();
    let mut remap = vec![0u32; vertices.len()];

    for (index, &point) in vertices.iter().enumerate() {
        let key = cell_of(point);
        let mut closest: Option<(f64, u32)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let neighbour = [key[0] + dx, key[1] + dy, key[2] + dz];
                    let Some(candidates) = cell_vertices.get(&neighbour) else {
                        continue;
                    };
                    for &candidate in candidates {
                        let distance = math::norm(math::sub(point, merged[candidate as usize]));
                        if distance <= tolerance && closest.is_none_or(|(best, _)| distance < best)
                        {
                            closest = Some((distance, candidate));
                        }
                    }
                }
            }
        }
        let vertex = match closest {
            Some((_, candidate)) => candidate,
            None => {
                merged.push(point);
                u32::try_from(merged.len() - 1).expect("internal invariant: vertex count fits u32")
            }
        };
        cell_vertices.entry(key).or_default().push(vertex);
        remap[index] = vertex;
    }

    let reindexed = tris
        .iter()
        .map(|t| {
            [
                remap[t[0] as usize],
                remap[t[1] as usize],
                remap[t[2] as usize],
            ]
        })
        .collect();
    (merged, reindexed)
}

/// Checks that a mesh is closed, manifold and consistently oriented, and
/// computes its signed volume.
///
/// Never errors and never panics: triangles with out-of-range vertex indices
/// are counted as degenerate and ignored otherwise. The caller
/// ([`load_checked_stl`]) decides what counts as a hard failure. See the
/// module docs for the edge-counter definitions.
#[must_use]
pub fn check_watertight(vertices: &[Vec3], tris: &[[u32; 3]]) -> StlReport {
    // Only triangles whose indices are all in range participate; the rest
    // only contribute to the degenerate count.
    let outline = vertices.len();
    let valid: Vec<&[u32; 3]> = tris
        .iter()
        .filter(|t| {
            t.iter()
                .all(|i| usize::try_from(*i).unwrap_or(usize::MAX) < outline)
        })
        .collect();

    // Per undirected edge (sorted index pair): how often it is used, and in
    // which direction. `.0` counts directed edges min → max, `.1` counts
    // max → min.
    let mut edges: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
    for t in &valid {
        for i in 0..3 {
            let a = t[i];
            let b = t[(i + 1) % 3];
            let (lo, hi, fwd) = if a < b { (a, b, true) } else { (b, a, false) };
            let entry = edges.entry((lo, hi)).or_insert((0, 0));
            if fwd {
                entry.0 += 1;
            } else {
                entry.1 += 1;
            }
        }
    }

    let mut open_edges = 0usize;
    let mut nonmanifold_edges = 0usize;
    let mut inconsistent_edges = 0usize;
    let mut example_problem_point: Option<Vec3> = None;
    for ((lo, hi), &(fwd, rev)) in &edges {
        let used = fwd + rev;
        let is_open = used == 1;
        let is_nonmanifold = used > 2;
        let is_inconsistent = used == 2 && fwd != 1;
        if is_open || is_nonmanifold || is_inconsistent {
            if is_open {
                open_edges += 1;
            }
            if is_nonmanifold {
                nonmanifold_edges += 1;
            }
            if is_inconsistent {
                inconsistent_edges += 1;
            }
            if example_problem_point.is_none() {
                let pa = vertices.get(*lo as usize).copied();
                let pb = vertices.get(*hi as usize).copied().or(pa);
                if let Some((pa, pb)) = pa.zip(pb) {
                    example_problem_point = Some(math::scale(math::add(pa, pb), 0.5));
                }
            }
        }
    }

    let mut volume = 0.0f64;
    for t in &valid {
        let v0 = vertices[t[0] as usize];
        let v1 = vertices[t[1] as usize];
        let v2 = vertices[t[2] as usize];
        volume += math::dot(v0, math::cross(v1, v2)) / 6.0;
    }

    let degenerate_triangles = valid
        .iter()
        .filter(|t| {
            let v0 = vertices[t[0] as usize];
            let v1 = vertices[t[1] as usize];
            let v2 = vertices[t[2] as usize];
            math::cross(math::sub(v1, v0), math::sub(v2, v0)) == [0.0; 3]
        })
        .count()
        + (tris.len() - valid.len());

    let used_vertices = valid
        .iter()
        .flat_map(|t| t.iter().map(|&i| &vertices[i as usize]));
    let bbox = Aabb::from_points(used_vertices);

    StlReport {
        n_triangles: tris.len(),
        n_vertices: vertices.len(),
        open_edges,
        nonmanifold_edges,
        inconsistent_edges,
        degenerate_triangles,
        signed_volume: volume,
        bbox,
        example_problem_point,
    }
}

/// Writes a binary STL file, computing the unit normal from the triangle
/// geometry (`[0, 0, 0]` for degenerate triangles).
///
/// Coordinates are written as `f32` (the STL format has no `f64`); the caller
/// must have applied any unit scaling before calling.
///
/// # Errors
/// [`GeometryError::Io`] on write errors,
/// [`GeometryError::StlParse`] if a triangle references a vertex outside
/// `vertices`.
pub fn write_binary_stl(
    path: &Path,
    vertices: &[Vec3],
    tris: &[[u32; 3]],
) -> Result<(), GeometryError> {
    for (index, triangle) in tris.iter().enumerate() {
        for &vertex in triangle {
            if usize::try_from(vertex).unwrap_or(usize::MAX) >= vertices.len() {
                return Err(GeometryError::StlParse {
                    path: path.to_owned(),
                    message: format!(
                        "triangle {index} references vertex {vertex}, but the mesh has only {} vertices",
                        vertices.len()
                    ),
                });
            }
        }
    }

    let triangles: Vec<stl_io::Triangle> = tris
        .iter()
        .map(|t| {
            let to_f32 = |c: f64| c as f32;
            let v0 = vertices[t[0] as usize];
            let v1 = vertices[t[1] as usize];
            let v2 = vertices[t[2] as usize];
            let normal = math::normalize(math::cross(math::sub(v1, v0), math::sub(v2, v0)))
                .unwrap_or([0.0; 3]);
            stl_io::Triangle {
                normal: stl_io::Normal::new(normal.map(to_f32)),
                vertices: [
                    stl_io::Vertex::new(v0.map(to_f32)),
                    stl_io::Vertex::new(v1.map(to_f32)),
                    stl_io::Vertex::new(v2.map(to_f32)),
                ],
            }
        })
        .collect();

    let mut file = File::create(path)?;
    stl_io::write_stl(&mut file, triangles.iter()).map_err(GeometryError::Io)?;
    file.flush()?;
    Ok(())
}

/// Loads an STL, applies the unit scale `stl_scale` (decision D12), checks
/// watertightness and returns vertices, triangles and the report.
///
/// If the signed volume is negative (normals point inward) all triangles are
/// flipped with a `warn!` — that is not an error. An open, non-manifold or
/// inconsistent mesh is a hard [`GeometryError::StlNotWatertight`] failure
/// whose message contains the edge counts and an example location.
///
/// # Errors
/// All of [`read_stl`]'s errors plus [`GeometryError::StlNotWatertight`].
pub fn load_checked_stl(path: &Path, scale: f64) -> Result<CheckedStl, GeometryError> {
    let (vertices, tris) = read_stl(path)?;
    let vertices = vertices
        .iter()
        .map(|v| math::scale(*v, scale))
        .collect::<Vec<Vec3>>();

    if check_watertight(&vertices, &tris).signed_volume < 0.0 {
        warn!(
            path = %path.display(),
            "STL normals point inward (negative signed volume); flipping all triangles"
        );
        let flipped = tris
            .iter()
            .map(|t| [t[0], t[2], t[1]])
            .collect::<Vec<[u32; 3]>>();
        let report = check_watertight(&vertices, &flipped);
        return finish_checked(path, vertices, flipped, report);
    }
    let report = check_watertight(&vertices, &tris);
    finish_checked(path, vertices, tris, report)
}

/// Turns the check result into either the loaded mesh or a
/// [`GeometryError::StlNotWatertight`].
fn finish_checked(
    path: &Path,
    vertices: Vec<Vec3>,
    tris: Vec<[u32; 3]>,
    report: StlReport,
) -> Result<CheckedStl, GeometryError> {
    if report.n_triangles == 0 {
        return Err(GeometryError::StlParse {
            path: path.to_owned(),
            message: "the STL file has no triangles".to_owned(),
        });
    }
    if report.degenerate_triangles > 0 {
        warn!(
            path = %path.display(),
            count = report.degenerate_triangles,
            "STL contains degenerate (zero-area) triangles"
        );
    }
    if report.open_edges > 0 || report.nonmanifold_edges > 0 || report.inconsistent_edges > 0 {
        let example = report
            .example_problem_point
            .map(|p| format!(" (e.g. near ({:.3}, {:.3}, {:.3}))", p[0], p[1], p[2]))
            .unwrap_or_default();
        return Err(GeometryError::StlNotWatertight {
            open_edges: report.open_edges,
            nonmanifold_edges: report.nonmanifold_edges,
            inconsistent_edges: report.inconsistent_edges,
            example,
        });
    }
    debug!(
        path = %path.display(),
        triangles = report.n_triangles,
        vertices = report.n_vertices,
        "loaded checked STL"
    );
    Ok((vertices, tris, report))
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// Unit-cube vertices 0..7 (corners in lexicographic order).
    fn cube_vertices() -> Vec<Vec3> {
        (0..8)
            .map(|i| {
                [
                    f64::from(i & 1),
                    f64::from((i >> 1) & 1),
                    f64::from((i >> 2) & 1),
                ]
            })
            .collect()
    }

    /// 12 outward-oriented triangles of the unit cube. Each face quad is
    /// split along its diagonal into two triangles; all internal (diagonal)
    /// edges are traversed twice in opposite directions and every external
    /// edge once in each direction by its two adjacent faces, so the mesh is
    /// closed, manifold and consistently oriented.
    fn cube_tris() -> Vec<[u32; 3]> {
        vec![
            [0, 2, 3],
            [0, 3, 1], // bottom (z = 0)
            [4, 5, 7],
            [4, 7, 6], // top (z = 1)
            [0, 1, 5],
            [0, 5, 4], // front (y = 0)
            [2, 6, 7],
            [2, 7, 3], // back (y = 1)
            [0, 4, 6],
            [0, 6, 2], // left (x = 0)
            [1, 3, 7],
            [1, 7, 5], // right (x = 1)
        ]
    }

    #[test]
    fn cube_is_watertight_with_volume_one() {
        let report = check_watertight(&cube_vertices(), &cube_tris());
        assert_eq!(report.n_vertices, 8);
        assert_eq!(report.open_edges, 0);
        assert_eq!(report.nonmanifold_edges, 0);
        assert_eq!(report.inconsistent_edges, 0);
        assert_eq!(report.degenerate_triangles, 0);
        assert!(report.signed_volume > 0.0, "cube oriented outward");
        assert_relative_eq!(report.signed_volume, 1.0, epsilon = 1e-12);
        assert_eq!(report.bbox.min, [0.0; 3]);
        assert_eq!(report.bbox.max, [1.0; 3]);
        assert_eq!(report.example_problem_point, None);
    }

    #[test]
    fn inverted_cube_has_negative_volume() {
        let inward = cube_tris()
            .iter()
            .map(|t| [t[0], t[2], t[1]])
            .collect::<Vec<_>>();
        let report = check_watertight(&cube_vertices(), &inward);
        assert_relative_eq!(report.signed_volume, -1.0, epsilon = 1e-12);
        assert_eq!(report.open_edges, 0, "flipping keeps the mesh closed");
        assert_eq!(report.nonmanifold_edges, 0);
        assert_eq!(report.inconsistent_edges, 0);
    }

    #[test]
    fn removed_triangle_gives_three_open_edges() {
        let mut tris = cube_tris();
        tris.pop();
        let report = check_watertight(&cube_vertices(), &tris);
        assert_eq!(report.open_edges, 3);
        assert_eq!(report.nonmanifold_edges, 0);
        assert!(report.example_problem_point.is_some());
    }

    #[test]
    fn duplicated_triangle_is_nonmanifold() {
        let mut tris = cube_tris();
        let copy = tris[0];
        tris.push(copy);
        let report = check_watertight(&cube_vertices(), &tris);
        assert_eq!(report.open_edges, 0);
        assert_eq!(
            report.nonmanifold_edges, 3,
            "the 3 edges of the doubled face"
        );
        assert!(report.example_problem_point.is_some());
    }

    #[test]
    fn flip_one_triangle_is_inconsistent() {
        let mut tris = cube_tris();
        let flipped = [tris[0][0], tris[0][2], tris[0][1]];
        tris[0] = flipped;
        let report = check_watertight(&cube_vertices(), &tris);
        assert_eq!(report.open_edges, 0);
        assert_eq!(report.nonmanifold_edges, 0);
        assert_eq!(report.inconsistent_edges, 3);
    }

    #[test]
    fn nearby_vertices_are_merged() {
        // Two vertices 1e-12 apart on a mesh of diagonal ~1.7 merge into one.
        let vertices = vec![[0.0, 0.0, 0.0], [1e-12, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let tris = vec![[0u32, 1, 2]];
        let (merged, remapped) = merge_nearby_vertices(&vertices, &tris);
        assert_eq!(merged.len(), 2);
        assert_eq!(remapped, vec![[0u32, 0, 1]]);
    }

    #[test]
    fn vertices_across_a_cell_boundary_are_merged() {
        // The model's diagonal is 1000, so the merge tolerance is 1e-4 and
        // the grid cells are 1e-4 wide. The two points below fall into
        // neighbouring cells although they are only 9.5e-5 apart.
        let vertices = vec![
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [499.99991, 0.0, 0.0],
            [500.000005, 0.0, 0.0],
        ];
        let tris = vec![[0u32, 1, 2], [0u32, 2, 3]];
        let (merged, remapped) = merge_nearby_vertices(&vertices, &tris);
        assert_eq!(merged.len(), 3, "the two close points are merged");
        assert_eq!(
            remapped[0][2], remapped[1][2],
            "both triangles use the same vertex"
        );
    }

    #[test]
    fn distant_vertices_are_not_merged() {
        // 0.1 is 1e-4 of the diagonal — far beyond the 1e-7 tolerance.
        let vertices = vec![
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [500.0, 0.0, 0.0],
            [500.1, 0.0, 0.0],
        ];
        let tris = vec![[0u32, 1, 2], [0u32, 2, 3]];
        let (merged, remapped) = merge_nearby_vertices(&vertices, &tris);
        assert_eq!(merged.len(), 4, "distinct vertices stay distinct");
        assert_ne!(remapped[0][2], remapped[1][2]);
    }

    #[test]
    fn out_of_range_indices_are_degenerate_but_do_not_panic() {
        let tris = vec![[0u32, 1, 99]];
        let report = check_watertight(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], &tris);
        assert_eq!(report.degenerate_triangles, 1);
        assert_eq!(report.n_triangles, 1);
        assert_eq!(report.signed_volume, 0.0);
    }
}
