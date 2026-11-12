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
