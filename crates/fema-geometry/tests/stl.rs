//! STL scale application and binary round-trip (task M1-22 acceptance).

use approx::assert_relative_eq;
use fema_core::ids::Vec3;
use fema_geometry::stl::{check_watertight, load_checked_stl, read_stl, write_binary_stl};
use tempfile::TempDir;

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

/// 12 outward-oriented triangles of the unit cube (same as `stl::tests`).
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

/// An ASCII STL of the unit cube whose first corner is displaced by
/// `offset` — the crack an `f32` round-trip through a CAD export leaves.
fn ascii_cube_with_a_crack(offset: f64) -> String {
    let vertices = cube_vertices();
    let mut text = String::from("solid cube\n");
    for (index, triangle) in cube_tris().iter().enumerate() {
        let corners: Vec<Vec3> = triangle
            .iter()
            .map(|&i| {
                let corner = vertices[i as usize];
                if index == 0 && i == triangle[0] {
                    [offset, corner[1], corner[2]]
                } else {
                    corner
                }
            })
            .collect();
        text.push_str("facet normal 0 0 0\nouter loop\n");
        for corner in corners {
            text.push_str(&format!(
                "vertex {} {} {}\n",
                corner[0], corner[1], corner[2]
            ));
        }
        text.push_str("endloop\nendfacet\n");
    }
    text.push_str("endsolid cube\n");
    text
}

#[test]
fn scale_0_001_gives_volume_1e9_mm() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("cube.stl");
    write_binary_stl(&path, &cube_vertices(), &cube_tris()).unwrap();

    // Scaling by 0.001 (mm input) turns the 1 m³ cube into 1e-9 m³.
    let (_, _, report) = load_checked_stl(&path, 1e-3).unwrap();
    assert_relative_eq!(report.signed_volume, 1e-9, epsilon = 1e-12);
    assert_eq!(report.bbox.max, [1e-3; 3]);
}

#[test]
fn binary_write_read_round_trips() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("cube.stl");
    write_binary_stl(&path, &cube_vertices(), &cube_tris()).unwrap();

    let (vertices, tris) = read_stl(&path).unwrap();
    assert_eq!(tris.len(), 12, "12 triangles survive the round trip");
    assert_eq!(vertices.len(), 8, "8 weld-merged vertices");

    // f32 serialization loses a little precision; the watertight structure
    // must be intact to ~1e-6 relative (f32 has ~7 significant digits).
    let report = check_watertight(&vertices, &tris);
    assert_eq!(report.open_edges, 0);
    assert_eq!(report.nonmanifold_edges, 0);
    assert_eq!(report.inconsistent_edges, 0);
    // f32 coordinates change the volume by at most ~1e-6.
    assert_relative_eq!(report.signed_volume, 1.0, epsilon = 1e-6);
}

#[test]
fn an_stl_without_triangles_is_rejected() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("empty.stl");
    std::fs::write(&path, "solid s\nendsolid s").unwrap();

    let err = read_stl(&path).expect_err("an STL without triangles carries no geometry");
    assert!(err.to_string().contains("no triangles"), "{err}");

    let err = load_checked_stl(&path, 1.0).expect_err("an empty STL is not a closed mesh");
    assert!(err.to_string().contains("no triangles"), "{err}");
}

#[test]
fn a_crack_of_one_float_round_trip_is_repaired() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("cracked.stl");
    // 1e-7 of the unit cube's diagonal: one `f32` round trip.
    std::fs::write(&path, ascii_cube_with_a_crack(1e-7)).unwrap();

    let (vertices, tris) = read_stl(&path).expect("the cracked STL reads");
    assert_eq!(vertices.len(), 8, "the crack is welded");
    let report = check_watertight(&vertices, &tris);
    assert_eq!(report.open_edges, 0);
    assert_eq!(report.nonmanifold_edges, 0);
    assert_eq!(report.inconsistent_edges, 0);

    let (_, _, report) = load_checked_stl(&path, 1.0).expect("the repaired mesh is watertight");
    assert_eq!(report.n_vertices, 8);
}

#[test]
fn writing_a_vertex_index_out_of_range_is_an_error() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("bad.stl");
    // The mesh has two vertices, the triangle asks for vertex 7.
    let tris = vec![[0u32, 1, 7]];
    let err = write_binary_stl(&path, &cube_vertices()[..2], &tris)
        .expect_err("the triangle references a vertex that does not exist");
    assert!(err.to_string().contains('7'), "{err}");
}

#[test]
fn the_watertight_error_reports_inconsistent_edges() {
    let dir = TempDir::new().unwrap();
    let path = dir.path().join("flipped.stl");
    let mut tris = cube_tris();
    tris[0] = [tris[0][0], tris[0][2], tris[0][1]];
    write_binary_stl(&path, &cube_vertices(), &tris).unwrap();

    let err = load_checked_stl(&path, 1.0).expect_err("the flipped triangle breaks the mesh");
    let message = err.to_string();
    assert!(
        message.contains("3 inconsistently oriented edges"),
        "the message names the real defect: {message}"
    );
}
