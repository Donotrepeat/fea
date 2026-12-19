//! VTU writer — task M1-19 (contracts §12.4 `vtk/`).
//!
//! Writes VTK XML `UnstructuredGrid` (`.vtu`) files that ParaView opens
//! directly, plus `.pvd` time collections. Tet10 meshes are written as
//! quadratic tetrahedra (VTK cell type 24; the node order of contracts §2.1
//! is identical to VTK's). [`UnstructuredMesh`] cells are written with the
//! VTK cell types already stored in `cell_types` (10 tetra, 22 quadratic
//! triangle, ...).
//!
//! Field mapping: `Location::Node` / `Location::Point` fields become
//! `PointData`, `Location::Element` (Tet10) / `Location::Cell`
//! (unstructured) fields become `CellData`. Symmetric tensors with 6
//! components use the VTK order XX, YY, ZZ, XY, YZ, XZ, which is our Voigt
//! order, so no permutation is applied.
//!
//! Binary encoding (base64): every `DataArray` uses `format="binary"` and its
//! text content is `base64(UInt32 LE byte count ++ raw little-endian data)`,
//! encoded as one block. The count header covers the data bytes only;
//! `header_type="UInt32"` and `byte_order="LittleEndian"` are declared in
//! `<VTKFile>`.

use std::collections::BTreeSet;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use fema_core::case::AnalysisKind;
use fema_core::mesh::Mesh;
use tracing::debug;

use crate::error::VtkError;
use crate::names::VON_MISES;
use crate::results::{Field, Location, ResultMesh, ResultSet, UnstructuredMesh};
use crate::store::{ResultsDir, sanitize};

/// VTK cell type of a quadratic tetrahedron (10 nodes, contracts §2.1).
const VTK_TET10: u8 = 24;

/// ASCII mode wraps long value lists after this many values per line. VTK XML
/// is whitespace-agnostic, so this is purely for readability.
const VALUES_PER_LINE: usize = 6;

/// Text encoding of a `.vtu` file (task M1-19).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VtuEncoding {
    /// Human-readable ASCII numbers (large files, slow to parse).
    Ascii,
    /// Inline base64 binary blocks (`format="binary"`); the default.
    #[default]
    Base64,
}

/// Writes a Tet10 mesh to `path` as a VTK XML UnstructuredGrid (`.vtu`).
///
/// Every tetrahedron becomes one VTK type-24 cell with the 10 node indices in
/// internal (VTK) order; `point_fields` become `PointData` and
/// `cell_fields` become `CellData`. Field lengths are validated against the
/// mesh; when a `von_mises` field is present, the `PointData` element gets a
/// `Scalars="von_mises"` attribute.
///
/// # Errors
/// [`VtkError::Format`] if a field has a location that is invalid for a Tet10
/// mesh (`cell`), belongs in the other data slot, or its length does not match
/// the mesh; [`VtkError::Io`] if the file cannot be written.
pub fn write_vtu_tet10(
    path: &Path,
    mesh: &Mesh,
    point_fields: &[&Field],
    cell_fields: &[&Field],
    enc: VtuEncoding,
) -> Result<(), VtkError> {
    for field in point_fields {
        assert_slot(field, tet10_field_target(mesh, field)?, FieldTarget::Point)?;
    }
    for field in cell_fields {
        assert_slot(field, tet10_field_target(mesh, field)?, FieldTarget::Cell)?;
    }

    let cells = CellsArrays {
        connectivity: mesh
            .tets
            .iter()
            .flat_map(|tet| tet.iter().map(|&node| i64::from(node)))
            .collect(),
        offsets: (0..mesh.n_tets())
            .map(|cell| 10 * (cell as i64 + 1))
            .collect(),
        types: vec![VTK_TET10; mesh.n_tets()],
    };
    let points: Vec<f64> = mesh.nodes.iter().flat_map(|p| p.iter()).copied().collect();
    write_vtu_file(path, &points, &cells, point_fields, cell_fields, enc)
}

/// Writes an [`UnstructuredMesh`] to `path` as a VTK XML UnstructuredGrid
/// (`.vtu`), preserving the VTK cell types in [`UnstructuredMesh::cell_types`].
///
/// `point_fields` become `PointData` and `cell_fields` become `CellData`;
/// field lengths are validated against the mesh.
///
/// # Errors
/// [`VtkError::Format`] if a field has a location that is invalid for an
/// unstructured mesh (`element`), belongs in the other data slot, or its
/// length does not match the mesh; if `offsets` is inconsistent with
/// `connectivity` / `cell_types`; [`VtkError::Io`] if the file cannot be
/// written.
pub fn write_vtu_unstructured(
    path: &Path,
    mesh: &UnstructuredMesh,
    point_fields: &[&Field],
    cell_fields: &[&Field],
    enc: VtuEncoding,
) -> Result<(), VtkError> {
    for field in point_fields {
        assert_slot(
            field,
            unstructured_field_target(mesh, field)?,
            FieldTarget::Point,
        )?;
    }
    for field in cell_fields {
        assert_slot(
            field,
            unstructured_field_target(mesh, field)?,
            FieldTarget::Cell,
        )?;
    }

    // Shape sanity: never emit a silently corrupt file for a broken mesh.
    if mesh.offsets.len() != mesh.n_cells() + 1 {
        return Err(VtkError::Format(format!(
            "mesh has {} offsets but {} cell types (expected n_cells + 1)",
            mesh.offsets.len(),
            mesh.n_cells()
        )));
    }
    if let Some(last) = mesh.offsets.last()
        && usize::try_from(*last) != Ok(mesh.connectivity.len())
    {
        return Err(VtkError::Format(format!(
            "last offset {last} does not match the connectivity length {}",
            mesh.connectivity.len()
        )));
    }

    let cells = CellsArrays {
        connectivity: mesh.connectivity.iter().map(|&c| i64::from(c)).collect(),
        offsets: mesh.offsets.iter().map(|&o| i64::from(o)).collect(),
        types: mesh.cell_types.clone(),
    };
    let points: Vec<f64> = mesh.points.iter().flat_map(|p| p.iter()).copied().collect();
    write_vtu_file(path, &points, &cells, point_fields, cell_fields, enc)
}

/// Writes a VTK XML `.pvd` collection file pairing each timestep value with a
/// file path (typically relative to the directory the `.pvd` is written to).
///
/// # Errors
/// [`VtkError::Io`] if the file cannot be written.
pub fn write_pvd(path: &Path, entries: &[(f64, String)]) -> Result<(), VtkError> {
    let file = File::create(path).map_err(|e| VtkError::io(path, e))?;
    let mut out = BufWriter::new(file);
    writeln!(out, r#"<?xml version="1.0"?>"#).map_err(|e| VtkError::io(path, e))?;
    writeln!(out, r#"<VTKFile type="Collection" version="0.1">"#)
        .map_err(|e| VtkError::io(path, e))?;
    writeln!(out, "  <Collection>").map_err(|e| VtkError::io(path, e))?;
    for (part, (timestep, file_name)) in entries.iter().enumerate() {
        writeln!(
            out,
            "    <DataSet timestep=\"{timestep}\" part=\"{part}\" file=\"{}\"/>",
            escape_xml(file_name)
        )
        .map_err(|e| VtkError::io(path, e))?;
    }
    writeln!(out, "  </Collection>").map_err(|e| VtkError::io(path, e))?;
    writeln!(out, "</VTKFile>").map_err(|e| VtkError::io(path, e))?;
    out.flush().map_err(|e| VtkError::io(path, e))?;
    Ok(())
}

/// Writes the VTK output of a whole [`ResultSet`] into `dir`'s `vtk/`
/// subdirectory (contracts §12.4) and returns the relative paths of all
/// written files.
///
/// - One `.vtu` per step at `vtk/<step-id>.vtu` (step ids are sanitized for
///   use as file names; a single structural-static step has id `static`, so
///   the single-step case produces `vtk/static.vtu`).
/// - When there are several steps, a `.pvd` collection at
///   `vtk/<analysis>.pvd` (`static`, `modal`, `thermal` or `cfd`) whose
///   `DataSet` entries use the step's physical time, falling back to the
///   step index when it has none.
/// - For a [`ResultMesh::Unstructured`], the internal mesh is written per
///   step as above and each boundary patch gets one extra file
///   `vtk/patch_<name>.vtu` carrying the patch's own fields.
///
/// The manifest is not updated; the caller can record the returned paths
/// with [`ResultsDir::update_manifest`].
///
/// # Errors
/// [`VtkError::Format`] if a field is invalid for the mesh (see
/// [`write_vtu_tet10`] / [`write_vtu_unstructured`]); [`VtkError::Io`] if a
/// file cannot be written.
pub fn write_result_set_vtk(
    dir: &ResultsDir,
    rs: &ResultSet,
    enc: VtuEncoding,
) -> Result<Vec<String>, VtkError> {
    let vtk_dir = dir.path("vtk");
    std::fs::create_dir_all(&vtk_dir).map_err(|e| VtkError::io(&vtk_dir, e))?;

    let mut used_stems = BTreeSet::new();
    let mut written = Vec::new();
    let mut pvd_entries: Vec<(f64, String)> = Vec::with_capacity(rs.steps.len());

    for (index, step) in rs.steps.iter().enumerate() {
        let (point_fields, cell_fields) = split_step_fields(&rs.mesh, &step.fields)?;
        let stem = unique_stem(sanitize(&step.id), &mut used_stems);
        let rel = format!("vtk/{stem}.vtu");
        let path = dir.path(&rel);
        match &rs.mesh {
            ResultMesh::Tet10(mesh) => {
                write_vtu_tet10(&path, mesh, &point_fields, &cell_fields, enc)?;
            }
            ResultMesh::Unstructured { internal, .. } => {
                write_vtu_unstructured(&path, internal, &point_fields, &cell_fields, enc)?;
            }
        }
        written.push(rel.clone());
        // PVD timestep: physical time when the step has one, else the index.
        // The `file` attribute must be relative to the `.pvd` file's own
        // directory (`vtk/`), not the results root — ParaView resolves it
        // that way, so a root-relative path would double the `vtk/` prefix.
        pvd_entries.push((step.time.unwrap_or(index as f64), format!("{stem}.vtu")));
    }

    if rs.steps.len() > 1 {
        let rel = format!("vtk/{}.pvd", pvd_stem(rs.analysis));
        write_pvd(&dir.path(&rel), &pvd_entries)?;
        written.push(rel);
    }

    if let ResultMesh::Unstructured { patches, .. } = &rs.mesh {
        for patch in patches {
            // Same stem namespace as the step files above: a step id like
            // `patch_inlet` and a patch named `inlet` must not silently
            // overwrite each other's `vtk/patch_inlet.vtu`.
            let stem = unique_stem(format!("patch_{}", sanitize(&patch.name)), &mut used_stems);
            let rel = format!("vtk/{stem}.vtu");
            let point_refs: Vec<&Field> = patch.point_fields.iter().collect();
            let cell_refs: Vec<&Field> = patch.cell_fields.iter().collect();
            write_vtu_unstructured(&dir.path(&rel), &patch.mesh, &point_refs, &cell_refs, enc)?;
            written.push(rel);
        }
    }

    debug!(directory = %dir.root.display(), files = written.len(), "wrote VTK result files");
    Ok(written)
}

/// The three per-cell arrays of a `<Cells>` element.
struct CellsArrays {
    /// Flattened cell connectivity (point indices).
    connectivity: Vec<i64>,
    /// Cumulative end offset of each cell (cell `i` owns
    /// `connectivity[offsets[i - 1]..offsets[i]]`).
    offsets: Vec<i64>,
    /// VTK cell type of each cell.
    types: Vec<u8>,
}

/// Value payload of one `DataArray`, already converted to the declared VTK
/// type (little-endian on disk).
enum Payload {
    /// VTK `Float64` (8 bytes per value).
    F64(Vec<f64>),
    /// VTK `Int64` (8 bytes per value).
    I64(Vec<i64>),
    /// VTK `UInt8` (1 byte per value).
    U8(Vec<u8>),
}

impl Payload {
    /// The VTK type name declared in the `DataArray` element.
    fn vtk_type(&self) -> &'static str {
        match self {
            Payload::F64(_) => "Float64",
            Payload::I64(_) => "Int64",
            Payload::U8(_) => "UInt8",
        }
    }

    /// Raw little-endian data bytes — exactly what the `UInt32` byte-count
    /// header counts.
    fn le_bytes(&self) -> Vec<u8> {
        match self {
            Payload::F64(values) => values.iter().flat_map(|v| v.to_le_bytes()).collect(),
            Payload::I64(values) => values.iter().flat_map(|v| v.to_le_bytes()).collect(),
            Payload::U8(values) => values.clone(),
        }
    }

    /// Whitespace-separated ASCII rendering, wrapped every
    /// [`VALUES_PER_LINE`] values.
    fn ascii_text(&self) -> String {
        let mut text = String::new();
        let mut count = 0usize;
        let mut push = |item: String| {
            if count > 0 {
                if count.is_multiple_of(VALUES_PER_LINE) {
                    text.push('\n');
                } else {
                    text.push(' ');
                }
            }
            text.push_str(&item);
            count += 1;
        };
        match self {
            Payload::F64(values) => {
                for value in values {
                    push(format!("{value}"));
                }
            }
            Payload::I64(values) => {
                for value in values {
                    push(value.to_string());
                }
            }
            Payload::U8(values) => {
                for value in values {
                    push(value.to_string());
                }
            }
        }
        text
    }
}

/// Writes the whole XML document (file header, one `Piece`, all arrays).
///
/// `points` is the flattened coordinate array (3 values per point).
fn write_document(
    out: &mut impl Write,
    points: &[f64],
    cells: &CellsArrays,
    point_fields: &[&Field],
    cell_fields: &[&Field],
    enc: VtuEncoding,
) -> std::io::Result<()> {
    writeln!(out, r#"<?xml version="1.0"?>"#)?;
    writeln!(
        out,
        r#"<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">"#
    )?;
    writeln!(out, "  <UnstructuredGrid>")?;

    let n_points = points.len() / 3;
    let n_cells = cells.types.len();
    writeln!(
        out,
        "    <Piece NumberOfPoints=\"{n_points}\" NumberOfCells=\"{n_cells}\">"
    )?;

    // ParaView picks this field as the default contour color.
    let scalars = point_fields.iter().find(|field| field.name == VON_MISES);
    match scalars {
        Some(field) => writeln!(
            out,
            "      <PointData Scalars=\"{}\">",
            escape_xml(&field.name)
        )?,
        None => writeln!(out, "      <PointData>")?,
    }
    for field in point_fields {
        let components = (field.components > 1).then_some(field.components);
        let payload = Payload::F64(field.data.clone());
        write_data_array(out, &field.name, components, &payload, enc)?;
    }
    writeln!(out, "      </PointData>")?;

    writeln!(out, "      <CellData>")?;
    for field in cell_fields {
        let components = (field.components > 1).then_some(field.components);
        let payload = Payload::F64(field.data.clone());
        write_data_array(out, &field.name, components, &payload, enc)?;
    }
    writeln!(out, "      </CellData>")?;

    writeln!(out, "      <Cells>")?;
    write_data_array(
        out,
        "connectivity",
        None,
        &Payload::I64(cells.connectivity.clone()),
        enc,
    )?;
    write_data_array(
        out,
        "offsets",
        None,
        &Payload::I64(cells.offsets.clone()),
        enc,
    )?;
    write_data_array(out, "types", None, &Payload::U8(cells.types.clone()), enc)?;
    writeln!(out, "      </Cells>")?;

    writeln!(out, "      <Points>")?;
    let points_payload = Payload::F64(points.to_vec());
    write_data_array(out, "Points", Some(3), &points_payload, enc)?;
    writeln!(out, "      </Points>")?;

    writeln!(out, "    </Piece>")?;
    writeln!(out, "  </UnstructuredGrid>")?;
    writeln!(out, "</VTKFile>")
}

/// Writes one `DataArray` element: attributes plus the payload rendered for
/// the requested encoding as the element text.
fn write_data_array(
    out: &mut impl Write,
    name: &str,
    components: Option<usize>,
    payload: &Payload,
    enc: VtuEncoding,
) -> std::io::Result<()> {
    let format = match enc {
        VtuEncoding::Ascii => "ascii",
        VtuEncoding::Base64 => "binary",
    };
    write!(
        out,
        "        <DataArray type=\"{}\" Name=\"{}\"",
        payload.vtk_type(),
        escape_xml(name)
    )?;
    if let Some(n) = components {
        write!(out, " NumberOfComponents=\"{n}\"")?;
    }
    writeln!(out, " format=\"{format}\">")?;
    match enc {
        VtuEncoding::Ascii => write!(out, "{}", payload.ascii_text())?,
        VtuEncoding::Base64 => {
            let data = payload.le_bytes();
            let count = u32::try_from(data.len()).map_err(|_| {
                std::io::Error::other(format!(
                    "DataArray \"{name}\" data is {} bytes, exceeding the 4 GiB inline base64 limit",
                    data.len()
                ))
            })?;
            let mut block = Vec::with_capacity(4 + data.len());
            block.extend_from_slice(&count.to_le_bytes());
            block.extend_from_slice(&data);
            write!(out, "{}", BASE64_STANDARD.encode(&block))?;
        }
    }
    writeln!(out, "</DataArray>")
}

/// Creates the file and writes a complete VTU document through a `BufWriter`.
///
/// `points` is the flattened coordinate array (3 values per point).
fn write_vtu_file(
    path: &Path,
    points: &[f64],
    cells: &CellsArrays,
    point_fields: &[&Field],
    cell_fields: &[&Field],
    enc: VtuEncoding,
) -> Result<(), VtkError> {
    let file = File::create(path).map_err(|e| VtkError::io(path, e))?;
    let mut out = BufWriter::new(file);
    write_document(&mut out, points, cells, point_fields, cell_fields, enc)
        .map_err(|e| VtkError::io(path, e))?;
    out.flush().map_err(|e| VtkError::io(path, e))?;
    Ok(())
}

/// Where a field belongs inside a VTU file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FieldTarget {
    /// `PointData` (per mesh node / point).
    Point,
    /// `CellData` (per element / cell).
    Cell,
}

/// Resolves where `field` belongs on a Tet10 mesh and validates its length.
fn tet10_field_target(mesh: &Mesh, field: &Field) -> Result<FieldTarget, VtkError> {
    let (target, n_entities) = match field.location {
        Location::Node | Location::Point => (FieldTarget::Point, mesh.n_nodes()),
        Location::Element => (FieldTarget::Cell, mesh.n_tets()),
        Location::Cell => {
            return Err(VtkError::Format(format!(
                "field \"{}\": location \"cell\" is not valid for a Tet10 mesh (use \"node\" for point data or \"element\" for cell data)",
                field.name
            )));
        }
    };
    check_field_len(&field.name, field.components, field.data.len(), n_entities)?;
    Ok(target)
}

/// Resolves where `field` belongs on an unstructured mesh and validates its
/// length.
fn unstructured_field_target(
    mesh: &UnstructuredMesh,
    field: &Field,
) -> Result<FieldTarget, VtkError> {
    let (target, n_entities) = match field.location {
        Location::Node | Location::Point => (FieldTarget::Point, mesh.points.len()),
        Location::Cell => (FieldTarget::Cell, mesh.n_cells()),
        Location::Element => {
            return Err(VtkError::Format(format!(
                "field \"{}\": location \"element\" is not valid for an unstructured mesh (use \"point\" for point data or \"cell\" for cell data)",
                field.name
            )));
        }
    };
    check_field_len(&field.name, field.components, field.data.len(), n_entities)?;
    Ok(target)
}

/// Checks `n_entities × components == len` for a field, naming the field on
/// mismatch.
fn check_field_len(
    name: &str,
    components: usize,
    len: usize,
    n_entities: usize,
) -> Result<(), VtkError> {
    let expected = n_entities.checked_mul(components).ok_or_else(|| {
        VtkError::Format(format!("field \"{name}\": data length overflows usize"))
    })?;
    if len != expected {
        return Err(VtkError::Format(format!(
            "field \"{name}\": data length {len} does not match {n_entities} entities × {components} components = {expected}"
        )));
    }
    Ok(())
}

/// Errors when a field was passed in the wrong slot (a point field inside
/// `cell_fields` or vice versa).
fn assert_slot(field: &Field, target: FieldTarget, want: FieldTarget) -> Result<(), VtkError> {
    if target != want {
        let target_name = match target {
            FieldTarget::Point => "point",
            FieldTarget::Cell => "cell",
        };
        let slot = match want {
            FieldTarget::Point => "point_fields",
            FieldTarget::Cell => "cell_fields",
        };
        return Err(VtkError::Format(format!(
            "field \"{}\" has location \"{}\", which is {target_name} data, but it was passed in {slot}",
            field.name,
            field.location.as_str()
        )));
    }
    Ok(())
}

/// Splits a step's fields into `(point data, cell data)` by location,
/// validating each against the mesh.
fn split_step_fields<'a>(
    mesh: &ResultMesh,
    fields: &'a [Field],
) -> Result<(Vec<&'a Field>, Vec<&'a Field>), VtkError> {
    let mut point = Vec::new();
    let mut cell = Vec::new();
    for field in fields {
        let target = match mesh {
            ResultMesh::Tet10(m) => tet10_field_target(m, field)?,
            ResultMesh::Unstructured { internal, .. } => {
                unstructured_field_target(internal, field)?
            }
        };
        match target {
            FieldTarget::Point => point.push(field),
            FieldTarget::Cell => cell.push(field),
        }
    }
    Ok((point, cell))
}

/// `.pvd` file stem for an analysis kind (contracts §12.4 layout).
fn pvd_stem(analysis: AnalysisKind) -> &'static str {
    match analysis {
        AnalysisKind::StructuralStatic => "static",
        AnalysisKind::StructuralModal => "modal",
        AnalysisKind::ThermalSteady | AnalysisKind::ThermalTransient => "thermal",
        AnalysisKind::CfdIncompressibleSteady
        | AnalysisKind::CfdIncompressibleTransient
        | AnalysisKind::CfdCompressibleSteady
        | AnalysisKind::CfdCompressibleTransient => "cfd",
    }
}

/// Returns a unique file-name stem: colliding names get a `_2`, `_3`, ...
/// suffix (same scheme as the store's patch directories).
fn unique_stem(base: String, used: &mut BTreeSet<String>) -> String {
    let mut candidate = base.clone();
    let mut suffix = 1;
    while !used.insert(candidate.clone()) {
        suffix += 1;
        candidate = format!("{base}_{suffix}");
    }
    candidate
}

/// Escapes the five XML special characters for attribute values and text.
fn escape_xml(text: &str) -> String {
    let mut escaped = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => escaped.push_str("&amp;"),
            '<' => escaped.push_str("&lt;"),
            '>' => escaped.push_str("&gt;"),
            '"' => escaped.push_str("&quot;"),
            '\'' => escaped.push_str("&apos;"),
            _ => escaped.push(c),
        }
    }
    escaped
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn escape_xml_escapes_all_special_characters() {
        assert_eq!(escape_xml("a<&>\"'&b"), "a&lt;&amp;&gt;&quot;&apos;&amp;b");
        assert_eq!(escape_xml("plain"), "plain");
    }

    #[test]
    fn ascii_text_wraps_and_separates_values() {
        let payload = Payload::I64((0..8).collect());
        assert_eq!(payload.ascii_text(), "0 1 2 3 4 5\n6 7");
        assert_eq!(Payload::F64(vec![]).ascii_text(), "");
        assert_eq!(Payload::F64(vec![0.5, -1.25]).ascii_text(), "0.5 -1.25");
    }

    #[test]
    fn le_bytes_are_little_endian_with_correct_widths() {
        assert_eq!(Payload::U8(vec![1, 2]).le_bytes(), vec![1, 2]);
        assert_eq!(
            Payload::I64(vec![1]).le_bytes(),
            1_i64.to_le_bytes().to_vec()
        );
        assert_eq!(
            Payload::F64(vec![1.0]).le_bytes(),
            1.0_f64.to_le_bytes().to_vec()
        );
        assert_eq!(Payload::I64(vec![1]).vtk_type(), "Int64");
        assert_eq!(Payload::U8(vec![1]).vtk_type(), "UInt8");
    }

    #[test]
    fn unique_stem_suffixes_collisions() {
        let mut used = BTreeSet::new();
        assert_eq!(unique_stem("a".to_owned(), &mut used), "a");
        assert_eq!(unique_stem("a".to_owned(), &mut used), "a_2");
        assert_eq!(unique_stem("b".to_owned(), &mut used), "b");
    }

    #[test]
    fn pvd_stem_follows_the_analysis_kind() {
        assert_eq!(pvd_stem(AnalysisKind::StructuralStatic), "static");
        assert_eq!(pvd_stem(AnalysisKind::StructuralModal), "modal");
        assert_eq!(pvd_stem(AnalysisKind::ThermalTransient), "thermal");
        assert_eq!(pvd_stem(AnalysisKind::CfdCompressibleSteady), "cfd");
    }

    #[test]
    fn tet10_rejects_cell_location_and_wrong_lengths() {
        let mesh = Mesh::default();
        let field = Field::scalar("p", Location::Cell, vec![1.0]);
        let err = tet10_field_target(&mesh, &field).expect_err("cell is invalid for Tet10");
        assert!(
            err.to_string().contains("p"),
            "error names the field: {err}"
        );
        assert!(err.to_string().contains("cell"), "error says why: {err}");

        let short = Field::scalar("von_mises", Location::Node, vec![1.0, 2.0]);
        let err = tet10_field_target(&mesh, &short).expect_err("length must match 0 nodes");
        assert!(
            err.to_string().contains("von_mises"),
            "error names the field: {err}"
        );

        // A valid node field on a mesh without nodes still passes (empty).
        assert_eq!(
            tet10_field_target(&mesh, &Field::scalar("von_mises", Location::Node, vec![]))
                .expect("empty node field is valid"),
            FieldTarget::Point
        );
    }

    #[test]
    fn unstructured_rejects_element_location() {
        let mesh = UnstructuredMesh::default();
        let field = Field::scalar("q", Location::Element, vec![1.0]);
        let err = unstructured_field_target(&mesh, &field)
            .expect_err("element is invalid for unstructured");
        assert!(
            err.to_string().contains("q"),
            "error names the field: {err}"
        );
        assert!(err.to_string().contains("element"), "error says why: {err}");
    }

    #[test]
    fn write_vtu_tet10_rejects_a_field_in_the_wrong_slot() {
        let mesh = Mesh::default();
        let field = Field::scalar("von_mises", Location::Node, vec![]);
        let err = write_vtu_tet10(
            Path::new("/tmp/should-not-exist.vtu"),
            &mesh,
            &[],
            &[&field],
            VtuEncoding::Ascii,
        )
        .expect_err("a point field in cell_fields must be rejected");
        assert!(
            err.to_string().contains("cell_fields"),
            "error names the slot: {err}"
        );
        // Nothing must have been written before validation failed.
        assert!(!Path::new("/tmp/should-not-exist.vtu").exists());
    }
}
