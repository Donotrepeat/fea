//! Programmatic sphere (icosphere) triangle meshes for CFD/STL tests.
//!
//! Added for task M5-21 (sphere drag benchmark): the CFD validation test needs
//! a watertight, outward-oriented sphere STL without running an external
//! mesher. [`icosphere`] starts from a regular icosahedron and subdivides
//! each triangle into four, projecting every new midpoint onto the sphere of
//! the requested radius. Shared edge midpoints are cached, so the resulting
//! mesh is closed, manifold and consistently outward-oriented (positive
//! signed volume).
//!
//! * `subdivisions = 0`: 20 triangles, 12 vertices (the regular icosahedron).
//! * Every further subdivision quadruples the triangle count:
//!   `20 · 4^n` triangles and `10 · 4^n + 2` vertices.
//!
//! All vertices lie exactly on the sphere (within `f64` rounding), so the
//! polyhedral surface is a chordal approximation of the sphere: the maximum
//! inward sagitta shrinks as `O(4^-n)`.

use std::collections::HashMap;

use fema_core::Vec3;
use fema_core::math::{add, cross, dot, normalize, scale, sub};

/// Golden ratio `φ = (1 + √5)/2`.
const GOLDEN_RATIO: f64 = std::f64::consts::GOLDEN_RATIO;

/// Maximum supported subdivision level (level 8 has 1 310 720 triangles;
/// the cap keeps accidental huge requests from exhausting memory).
const MAX_SUBDIVISIONS: u32 = 8;

/// A closed, outward-oriented triangle mesh on a sphere.
///
/// Returned by [`icosphere`]; indices in [`SphereMesh::triangles`] refer to
/// [`SphereMesh::vertices`].
#[derive(Debug, Clone, PartialEq)]
pub struct SphereMesh {
    /// Vertex positions [m], all on the sphere surface.
    pub vertices: Vec<Vec3>,
    /// Outward-oriented (counter-clockwise seen from outside) triangles as
    /// indices into [`SphereMesh::vertices`].
    pub triangles: Vec<[u32; 3]>,
}

impl SphereMesh {
    /// Number of triangles in the mesh.
    #[must_use]
    pub fn n_triangles(&self) -> usize {
        self.triangles.len()
    }

    /// Renders the mesh as an ASCII STL file with one `solid <solid_name>`
    /// section.
    ///
    /// Triangle facet normals are computed from the vertex winding (zero for
    /// degenerate triangles), and coordinates/normals are written with 9
    /// significant digits (`{:.8e}`), matching the CFD STL exporter.
    #[must_use]
    pub fn to_ascii_stl(&self, solid_name: &str) -> String {
        let mut out = String::new();
        out.push_str(&format!("solid {solid_name}\n"));
        for &[i0, i1, i2] in &self.triangles {
            let a = self.vertices[i0 as usize];
            let b = self.vertices[i1 as usize];
            let c = self.vertices[i2 as usize];
            let normal = normalize(cross(sub(b, a), sub(c, a))).unwrap_or([0.0; 3]);
            out.push_str(&format!(
                "  facet normal {:.8e} {:.8e} {:.8e}\n",
                normal[0], normal[1], normal[2]
            ));
            out.push_str("    outer loop\n");
            for point in [a, b, c] {
                out.push_str(&format!(
                    "      vertex {:.8e} {:.8e} {:.8e}\n",
                    point[0], point[1], point[2]
                ));
            }
            out.push_str("    endloop\n  endfacet\n");
        }
        out.push_str(&format!("endsolid {solid_name}\n"));
        out
    }
}

/// Generates an icosphere triangle mesh.
///
/// The sphere is centred at `center` [m] with `radius` [m] (must be finite and
/// positive); `subdivisions` (≤ 8) is the number of midpoint subdivisions
/// applied to the 20 faces of the initial regular icosahedron. Vertices are
/// projected onto the exact sphere and shared edge midpoints are reused, so
/// the result is watertight and outward-oriented.
///
/// # Panics
///
/// When `radius` is not finite or not positive, `center` contains a non-finite
/// component, or `subdivisions` exceeds 8.
#[must_use]
pub fn icosphere(center: Vec3, radius: f64, subdivisions: u32) -> SphereMesh {
    assert!(
        radius.is_finite() && radius > 0.0,
        "icosphere radius must be finite and > 0, got {radius}"
    );
    assert!(
        center.iter().all(|component| component.is_finite()),
        "icosphere center must be finite, got {center:?}"
    );
    assert!(
        subdivisions <= MAX_SUBDIVISIONS,
        "icosphere subdivisions {subdivisions} exceeds the supported maximum \
         {MAX_SUBDIVISIONS}"
    );

    // The 12 vertices of a regular icosahedron, centred at the origin before
    // being projected to the unit sphere and placed at `center`/`radius`.
    let raw_vertices: [[f64; 3]; 12] = [
        [-1.0, GOLDEN_RATIO, 0.0],
        [1.0, GOLDEN_RATIO, 0.0],
        [-1.0, -GOLDEN_RATIO, 0.0],
        [1.0, -GOLDEN_RATIO, 0.0],
        [0.0, -1.0, GOLDEN_RATIO],
        [0.0, 1.0, GOLDEN_RATIO],
        [0.0, -1.0, -GOLDEN_RATIO],
        [0.0, 1.0, -GOLDEN_RATIO],
        [GOLDEN_RATIO, 0.0, -1.0],
        [GOLDEN_RATIO, 0.0, 1.0],
        [-GOLDEN_RATIO, 0.0, -1.0],
        [-GOLDEN_RATIO, 0.0, 1.0],
    ];
    let mut vertices: Vec<Vec3> = raw_vertices
        .iter()
        .map(|&raw| {
            let unit = normalize(raw).expect("icosahedron vertices are non-zero");
            add(center, scale(unit, radius))
        })
        .collect();

    // The 20 triangular faces of the icosahedron; each face is oriented
    // outward below, so the initial winding does not matter.
    let mut triangles: Vec<[u32; 3]> = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for triangle in &mut triangles {
        let a = vertices[triangle[0] as usize];
        let b = vertices[triangle[1] as usize];
        let c = vertices[triangle[2] as usize];
        let centroid = scale(add(add(a, b), c), 1.0 / 3.0);
        let outward = sub(centroid, center);
        if dot(cross(sub(b, a), sub(c, a)), outward) < 0.0 {
            triangle.swap(1, 2);
        }
    }

    for _ in 0..subdivisions {
        let mut midpoints: HashMap<(u32, u32), u32> = HashMap::new();
        let mut next = Vec::with_capacity(triangles.len() * 4);
        for &[a, b, c] in &triangles {
            let ab = edge_midpoint(a, b, center, radius, &mut vertices, &mut midpoints);
            let bc = edge_midpoint(b, c, center, radius, &mut vertices, &mut midpoints);
            let ca = edge_midpoint(c, a, center, radius, &mut vertices, &mut midpoints);
            next.push([a, ab, ca]);
            next.push([b, bc, ab]);
            next.push([c, ca, bc]);
            next.push([ab, bc, ca]);
        }
        triangles = next;
    }

    SphereMesh {
        vertices,
        triangles,
    }
}

/// Returns the cached (or newly created) index of the spherical midpoint of
/// edge `a`–`b`, projecting the chord midpoint back onto the sphere.
fn edge_midpoint(
    a: u32,
    b: u32,
    center: Vec3,
    radius: f64,
    vertices: &mut Vec<Vec3>,
    midpoints: &mut HashMap<(u32, u32), u32>,
) -> u32 {
    let key = if a < b { (a, b) } else { (b, a) };
    if let Some(&index) = midpoints.get(&key) {
        return index;
    }
    let midpoint = scale(add(vertices[a as usize], vertices[b as usize]), 0.5);
    let direction = normalize(sub(midpoint, center)).expect("edge midpoint is not at the centre");
    let index = u32::try_from(vertices.len()).expect("icosphere vertex count fits u32");
    vertices.push(add(center, scale(direction, radius)));
    midpoints.insert(key, index);
    index
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use approx::assert_relative_eq;
    use fema_core::Vec3;
    use fema_core::math::{add, cross, dot, norm, scale, sub};

    use super::{SphereMesh, icosphere};

    /// Checks the geometric invariants shared by every icosphere mesh:
    /// vertices on the sphere, non-degenerate outward triangles, closed
    /// manifold edges with opposite directions, Euler characteristic 2 and
    /// positive signed volume matching the enclosed polyhedron.
    fn check_icosphere(mesh: &SphereMesh, center: Vec3, radius: f64) {
        for &vertex in &mesh.vertices {
            let distance = norm(sub(vertex, center));
            // Projection uses f64 normalize/scale; 1e-12 absolute covers the
            // accumulated f64 roundoff (the vertex is also stored in f64 here,
            // before any STL f32 round-trip).
            assert_relative_eq!(distance, radius, epsilon = 1e-12);
        }

        let mut directed_edges: HashMap<(u32, u32), i32> = HashMap::new();
        let mut volume = 0.0_f64;
        for &[i0, i1, i2] in &mesh.triangles {
            assert!(i0 < mesh.vertices.len() as u32);
            assert!(i1 < mesh.vertices.len() as u32);
            assert!(i2 < mesh.vertices.len() as u32);
            assert!(i0 != i1 && i1 != i2 && i2 != i0, "degenerate indices");
            let a = mesh.vertices[i0 as usize];
            let b = mesh.vertices[i1 as usize];
            let c = mesh.vertices[i2 as usize];
            let normal = cross(sub(b, a), sub(c, a));
            assert!(norm(normal) > 0.0, "zero-area triangle");
            let centroid = scale(add(add(a, b), c), 1.0 / 3.0);
            assert!(
                dot(normal, sub(centroid, center)) > 0.0,
                "triangle is not oriented outward"
            );
            // Signed volume about `center` of the tetrahedron (center, a, b, c).
            volume += dot(sub(a, center), cross(sub(b, center), sub(c, center))) / 6.0;
            for (from, to) in [(i0, i1), (i1, i2), (i2, i0)] {
                let key = if from < to { (from, to) } else { (to, from) };
                let direction = if from < to { 1 } else { -1 };
                *directed_edges.entry(key).or_insert(0) += direction;
            }
        }
        for edge in directed_edges.keys() {
            let mut uses = 0;
            for (from, to) in mesh.triangles.iter().flat_map(|triangle| {
                [
                    (triangle[0], triangle[1]),
                    (triangle[1], triangle[2]),
                    (triangle[2], triangle[0]),
                ]
            }) {
                if (from.min(to), from.max(to)) == *edge {
                    uses += 1;
                }
            }
            assert_eq!(
                uses, 2,
                "edge {edge:?} is not shared by exactly two triangles"
            );
        }
        assert!(
            directed_edges.values().all(|balance| *balance == 0),
            "each undirected edge must be traversed once in each direction"
        );

        let n_vertices = mesh.vertices.len() as i64;
        let n_edges = directed_edges.len() as i64;
        let n_faces = mesh.n_triangles() as i64;
        assert_eq!(
            n_vertices - n_edges + n_faces,
            2,
            "closed sphere mesh must satisfy Euler's formula"
        );
        assert!(volume > 0.0, "outward mesh must enclose positive volume");
        let sphere_volume = 4.0 / 3.0 * std::f64::consts::PI * radius.powi(3);
        // The polyhedron is inscribed in the sphere, so its volume is ≤ the
        // sphere volume; 1e-12 absolute slack absorbs f64 summation roundoff
        // (no chordal mesh can exceed the circumscribed sphere).
        assert!(
            volume <= sphere_volume + 1e-12,
            "chordal polyhedron volume cannot exceed the sphere volume"
        );
    }

    #[test]
    fn counts_follow_the_icosphere_formula() {
        for subdivisions in 0..=3 {
            let mesh = icosphere([0.0; 3], 1.0, subdivisions);
            assert_eq!(
                mesh.n_triangles(),
                20 * 4usize.pow(subdivisions),
                "triangle count at level {subdivisions}"
            );
            assert_eq!(
                mesh.vertices.len(),
                10 * 4usize.pow(subdivisions) + 2,
                "vertex count at level {subdivisions}"
            );
        }
    }

    #[test]
    fn mesh_is_spherical_outward_and_closed() {
        let center = [0.25, -0.5, 1.25];
        let radius = 0.05;
        for subdivisions in 0..=2 {
            let mesh = icosphere(center, radius, subdivisions);
            check_icosphere(&mesh, center, radius);
        }
    }

    #[test]
    fn volume_converges_to_the_sphere_volume() {
        let radius = 0.1_f64;
        let sphere_volume = 4.0 / 3.0 * std::f64::consts::PI * radius.powi(3);
        let coarse = icosphere([0.0; 3], radius, 0);
        let fine = icosphere([0.0; 3], radius, 3);
        let signed_volume = |mesh: &SphereMesh| -> f64 {
            mesh.triangles
                .iter()
                .map(|&[i0, i1, i2]| {
                    let a = mesh.vertices[i0 as usize];
                    let b = mesh.vertices[i1 as usize];
                    let c = mesh.vertices[i2 as usize];
                    dot(a, cross(b, c)) / 6.0
                })
                .sum()
        };
        let coarse_volume = signed_volume(&coarse);
        let fine_volume = signed_volume(&fine);
        assert!(coarse_volume > 0.0);
        assert!(fine_volume > coarse_volume);
        // Level-3 icosphere inscribed chordal volume is within ~0.4 % below
        // the analytic sphere volume; 1 % relative bound covers the chordal
        // approximation (inscribed polyhedron, max sagitta O(4^-3)).
        assert_relative_eq!(fine_volume, sphere_volume, max_relative = 0.01);
    }

    #[test]
    fn ascii_stl_contains_one_solid_with_all_facets() {
        let mesh = icosphere([0.0; 3], 0.05, 1);
        let stl = mesh.to_ascii_stl("sphere");
        assert!(stl.starts_with("solid sphere\n"));
        assert!(stl.ends_with("endsolid sphere\n"));
        assert_eq!(
            stl.lines()
                .filter(|line| line.trim_start().starts_with("facet normal"))
                .count(),
            mesh.n_triangles()
        );
        assert_eq!(
            stl.lines()
                .filter(|line| line.trim_start().starts_with("vertex "))
                .count(),
            3 * mesh.n_triangles()
        );
        assert_eq!(
            stl.lines()
                .filter(|line| line.trim() == "outer loop")
                .count(),
            mesh.n_triangles()
        );
        assert_eq!(
            stl.lines().filter(|line| line.trim() == "endfacet").count(),
            mesh.n_triangles()
        );
    }

    #[test]
    #[should_panic(expected = "radius must be finite and > 0")]
    fn rejects_non_positive_radius() {
        let _ = icosphere([0.0; 3], 0.0, 0);
    }

    #[test]
    #[should_panic(expected = "center must be finite")]
    fn rejects_non_finite_center() {
        let _ = icosphere([f64::NAN, 0.0, 0.0], 1.0, 0);
    }

    #[test]
    #[should_panic(expected = "exceeds the supported maximum")]
    fn rejects_excessive_subdivisions() {
        let _ = icosphere([0.0; 3], 1.0, 9);
    }
}
