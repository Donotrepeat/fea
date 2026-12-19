//! Integration tests for the legacy VTK reader (task M5-13): hand-written
//! `foamToVTK -legacy` style fixtures (tet, hex, POLYDATA patch), clean
//! errors for missing/broken sections, compatibility with the results store
//! (contracts §12.1/§12.4), and a 1M-point parse performance check.

use std::fs::File;
use std::io::BufWriter;
use std::io::Write;
use std::path::Path;

use fema_post::results::{Location, SurfacePatch, UnstructuredMesh};
use fema_post::store::ResultsDir;
use fema_post::{read_legacy_vtk, read_patch_vtk};
use tempfile::TempDir;

fn fixture(name: &str) -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
}

/// Header + a dataset line for error-case files built on the fly.
fn header(dataset: &str) -> String {
    format!("# vtk DataFile Version 2.0\nerror case\nASCII\nDATASET {dataset}\n")
}

/// A minimal consistent UNSTRUCTURED_GRID body.
fn tet_body() -> String {
    "POINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nCELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n10\n".to_owned()
}

#[test]
fn tet_fixture_parses_exactly() {
    let vtk = read_legacy_vtk(&fixture("tet_legacy.vtk")).expect("parse tet fixture");

    assert_eq!(
        vtk.points,
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0]
        ]
    );
    assert_eq!(vtk.cells.cell_types, vec![10]);
    assert_eq!(vtk.cells.offsets, vec![0, 4]);
    assert_eq!(vtk.cells.connectivity, vec![0, 1, 2, 3]);
    assert_eq!(vtk.cells.points, vtk.points, "cells.points mirrors points");

    // Point fields keep their OpenFOAM names and component counts.
    assert_eq!(vtk.point_fields.len(), 2);
    let p = &vtk.point_fields[0];
    assert_eq!(p.name, "p");
    assert_eq!(p.location, Location::Point);
    assert_eq!(p.components, 1);
    assert_eq!(p.data, vec![0.0, 0.5, 1.0, 1.5]);
    let u = &vtk.point_fields[1];
    assert_eq!(u.name, "U");
    assert_eq!(u.components, 3);
    assert_eq!(u.get(0), &[1.0, 0.0, 0.0]);
    assert_eq!(u.get(2), &[0.0, 0.0, 1.0]);

    // Cell fields land in the CellData slot.
    assert_eq!(vtk.cell_fields.len(), 1);
    assert_eq!(vtk.cell_fields[0].name, "cell_id");
    assert_eq!(vtk.cell_fields[0].location, Location::Cell);
    assert_eq!(vtk.cell_fields[0].data, vec![42.0]);
}

#[test]
fn hex_fixture_tolerates_ragged_whitespace() {
    let vtk = read_legacy_vtk(&fixture("hex_legacy.vtk")).expect("parse hex fixture");

    assert_eq!(
        vtk.points,
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [0.0, 1.0, 1.0],
            [1.0, 1.0, 1.0],
        ]
    );
    assert_eq!(vtk.cells.cell_types, vec![12]);
    assert_eq!(vtk.cells.offsets, vec![0, 8]);
    assert_eq!(vtk.cells.connectivity, vec![0, 1, 2, 3, 4, 5, 6, 7]);

    // SCALARS with an omitted numComp, values spread over two lines.
    assert_eq!(vtk.point_fields[0].name, "p");
    assert_eq!(vtk.point_fields[0].components, 1);
    assert_eq!(
        vtk.point_fields[0].data,
        vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
    );
    // VECTORS packed two tuples per line.
    assert_eq!(vtk.point_fields[1].data.len(), 24);
    assert_eq!(vtk.point_fields[1].magnitude(), vec![1.0; 8]);
    // Cell scalar written in scientific notation, no LOOKUP_TABLE line.
    assert_eq!(vtk.cell_fields[0].name, "pressure");
    assert_eq!(vtk.cell_fields[0].data, vec![125.0]);
}

#[test]
fn patch_fixture_derives_the_patch_name_and_polygon_cells() {
    let (vtk, name) = read_patch_vtk(&fixture("inlet.vtk")).expect("parse patch fixture");
    assert_eq!(name, "inlet");

    assert_eq!(
        vtk.cells.cell_types,
        vec![7, 7, 7],
        "every POLYGONS cell is type 7"
    );
    assert_eq!(vtk.cells.offsets, vec![0, 3, 6, 10]);
    assert_eq!(vtk.cells.connectivity, vec![0, 1, 2, 0, 2, 3, 0, 1, 3, 4]);
    assert_eq!(vtk.point_fields[0].name, "p");
    assert_eq!(vtk.point_fields[0].data, vec![0.0, 1.0, 2.0, 3.0, 4.0]);
    assert_eq!(vtk.point_fields[1].name, "U");
    assert_eq!(
        vtk.point_fields[1].data,
        vec![
            0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0
        ]
    );
}

#[test]
fn parsed_patch_fits_surface_patch_and_results_store() {
    let (vtk, name) = read_patch_vtk(&fixture("inlet.vtk")).expect("parse patch fixture");

    // The reader output maps 1:1 onto the contracts §12.1 SurfacePatch.
    let patch = SurfacePatch {
        name: name.clone(),
        mesh: vtk.cells.clone(),
        point_fields: vtk.point_fields.clone(),
        cell_fields: vtk.cell_fields.clone(),
    };

    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("cfd.results")).expect("create results dir");
    let volume = UnstructuredMesh {
        points: vtk.points.clone(),
        connectivity: vec![0, 1, 2, 3],
        offsets: vec![0, 4],
        cell_types: vec![10],
    };
    dir.write_unstructured(&volume, std::slice::from_ref(&patch))
        .expect("the parsed patch must satisfy the store's unstructured-mesh checks");
    assert_eq!(patch.name, "inlet");
    assert_eq!(patch.mesh.n_cells(), 3);
}

#[test]
fn missing_cell_types_is_a_clean_error() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("broken.vtk");
    std::fs::write(
        &path,
        format!(
            "{}{}",
            header("UNSTRUCTURED_GRID"),
            tet_body().replace("CELL_TYPES 1\n10\n", "")
        ),
    )
    .expect("write fixture");
    let error = read_legacy_vtk(&path).expect_err("CELL_TYPES is required");
    let message = error.to_string();
    assert!(message.contains("missing CELL_TYPES"), "got: {message}");
    assert!(
        message.contains(&path.display().to_string()),
        "error must name the file: {message}"
    );
}

#[test]
fn point_data_count_mismatch_is_a_clean_error() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("broken.vtk");
    let text = format!(
        "{}{}\nPOINT_DATA 3\nSCALARS p double 1\nLOOKUP_TABLE default\n0 1 2\n",
        header("UNSTRUCTURED_GRID"),
        tet_body()
    );
    std::fs::write(&path, text).expect("write fixture");
    let error = read_legacy_vtk(&path).expect_err("count mismatch");
    let message = error.to_string();
    assert!(
        message.contains("POINT_DATA declares 3") && message.contains("4 points"),
        "got: {message}"
    );
}

#[test]
fn truncated_scalars_name_the_section_and_line() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("broken.vtk");
    let text = format!(
        "{}{}\nPOINT_DATA 4\nSCALARS p double 1\nLOOKUP_TABLE default\n0 1 2\n",
        header("UNSTRUCTURED_GRID"),
        tet_body()
    );
    std::fs::write(&path, text).expect("write fixture");
    let error = read_legacy_vtk(&path).expect_err("truncated data");
    let message = error.to_string();
    assert!(message.contains("SCALARS \"p\""), "got: {message}");
    assert!(message.contains("expected 4 values"), "got: {message}");
    assert!(
        message.contains("line "),
        "error must carry a line number: {message}"
    );
}

#[test]
fn unknown_keyword_is_a_clean_error() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("broken.vtk");
    let text = format!(
        "{}{}\nFROBNICATE 4\n",
        header("UNSTRUCTURED_GRID"),
        tet_body()
    );
    std::fs::write(&path, text).expect("write fixture");
    let error = read_legacy_vtk(&path).expect_err("unknown keyword");
    let message = error.to_string();
    assert!(message.contains("FROBNICATE"), "got: {message}");
    assert!(message.contains("unexpected token"), "got: {message}");
}

#[test]
fn binary_files_are_rejected_with_an_ascii_hint() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("binary.vtk");
    std::fs::write(
        &path,
        "# vtk DataFile Version 2.0\nx\nBINARY\nDATASET UNSTRUCTURED_GRID\n",
    )
    .expect("write fixture");
    let error = read_legacy_vtk(&path).expect_err("binary is unsupported");
    let message = error.to_string();
    assert!(message.contains("binary"), "got: {message}");
    assert!(message.contains("-ascii"), "got: {message}");
}

#[test]
fn missing_file_is_an_io_error_naming_the_path() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("does-not-exist.vtk");
    let error = read_legacy_vtk(&path).expect_err("missing file");
    let message = error.to_string();
    assert!(message.contains("does-not-exist.vtk"), "got: {message}");
}

/// Writes a 1M-point synthetic legacy VTK file and checks that parsing stays
/// under 1 s in release builds (timing assertion is release-only; debug
/// builds still parse the file and must finish in sane time).
#[test]
fn parses_a_one_million_point_file_quickly() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("big.vtk");
    const N: u64 = 1_000_000;

    {
        let file = File::create(&path).expect("create file");
        let mut writer = BufWriter::new(file);
        write!(
            writer,
            "# vtk DataFile Version 2.0\nsynthetic 1M points\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS {N} double\n"
        )
        .expect("write header");
        // 8 points per line.
        let mut i = 0;
        while i < N {
            let end = (i + 8).min(N);
            for j in i..end {
                write!(writer, "{j} {j} 0 ").expect("write point");
            }
            writeln!(writer).expect("write point line");
            i = end;
        }
        write!(
            writer,
            "CELLS 1 9\n8 0 1 2 3 4 5 6 999999\nCELL_TYPES 1\n12\nPOINT_DATA {N}\nSCALARS p double 1\nLOOKUP_TABLE default\n"
        )
        .expect("write cells");
        // 8 scalars per line.
        let mut i = 0;
        while i < N {
            let end = (i + 8).min(N);
            for j in i..end {
                write!(writer, "{j}.5 ").expect("write scalar");
            }
            writeln!(writer).expect("write scalar line");
            i = end;
        }
        writer.flush().expect("flush");
    }

    let start = std::time::Instant::now();
    let vtk = read_legacy_vtk(&path).expect("parse big file");
    let elapsed = start.elapsed();

    assert_eq!(vtk.points.len(), N as usize);
    assert_eq!(vtk.points[0], [0.0, 0.0, 0.0]);
    assert_eq!(
        vtk.points[N as usize - 1],
        [(N - 1) as f64, (N - 1) as f64, 0.0]
    );
    assert_eq!(vtk.cells.cell_types, vec![12]);
    assert_eq!(vtk.point_fields.len(), 1);
    assert_eq!(vtk.point_fields[0].name, "p");
    assert_eq!(vtk.point_fields[0].get(42), &[42.5]);
    assert_eq!(vtk.point_fields[0].n_entities(), N as usize);

    // The <1 s claim holds in release builds; debug builds just have to
    // finish in a sane multiple of that.
    #[cfg(not(debug_assertions))]
    {
        assert!(
            elapsed.as_secs_f64() < 1.0,
            "parsing 1M points must take < 1 s in release, took {elapsed:?}"
        );
    }
    #[cfg(debug_assertions)]
    {
        assert!(
            elapsed.as_secs_f64() < 20.0,
            "debug-mode parse of 1M points took {elapsed:?}"
        );
    }
}
