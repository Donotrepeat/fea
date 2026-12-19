//! Legacy VTK reader — task M5-13.
//!
//! Reads the ASCII legacy VTK files written by `foamToVTK -legacy`: the
//! volume file (`<case>.vtk` or `internal.vtk`) is a `DATASET
//! UNSTRUCTURED_GRID`, and the per-patch boundary files (`<patch>.vtk`) are
//! `DATASET POLYDATA`. The volume mesh is parsed into an [`UnstructuredMesh`]
//! (points, connectivity, offsets, `cell_types` holding the VTK cell ids);
//! each patch file is parsed into the same shape with polygon cells (VTK type
//! 7) via [`read_patch_vtk`], which derives the patch name from the file stem.
//!
//! Field names are kept exactly as written in the file (contracts §12.2 CFD
//! row: `U`, `p`, `T`, `k`, `epsilon`, `omega`, `nut`, `yPlus`,
//! `wallShearStress`). `SCALARS`/`VECTORS`/`NORMALS`/`TENSORS` blocks under
//! `POINT_DATA` become `Location::Point` fields; blocks under `CELL_DATA`
//! become `Location::Cell` fields. Values are stored raw — no unit
//! conversion (the kinematic→dynamic pressure conversion is task M5-16).
//!
//! The file is parsed line by line through a [`BufRead`] tokenizer, so
//! 100+ MB files never need to be slurped. Only the ASCII legacy format is
//! supported (binary legacy files are rejected with a hint); parse errors
//! name the offending section and line number.

use std::collections::VecDeque;
use std::fs::File;
use std::io::BufRead;
use std::io::BufReader;
use std::path::Path;
use std::path::PathBuf;

use fema_core::ids::Vec3;
use tracing::debug;

use crate::error::VtkError;
use crate::results::Field;
use crate::results::Location;
use crate::results::UnstructuredMesh;

/// VTK cell type of a single vertex.
const VTK_VERTEX: u8 = 1;
/// VTK cell type of a 2-point line.
const VTK_LINE: u8 = 3;
/// VTK cell type of a multi-point polyline.
const VTK_POLY_LINE: u8 = 4;
/// VTK cell type of a triangle.
const VTK_TRIANGLE: u8 = 5;
/// VTK cell type of an n-gon (the representation used for POLYDATA polygon
/// cells, contracts §2.3 "polygons (types 5/9/7)").
const VTK_POLYGON: u8 = 7;

/// A legacy VTK file parsed into the fema-post mesh and field types
/// (task M5-13).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct LegacyVtk {
    /// Point coordinates, in file order.
    pub points: Vec<Vec3>,
    /// All cells of the dataset. For an `UNSTRUCTURED_GRID` these are the
    /// volume cells (`cell_types` = the ids of the `CELL_TYPES` section); for
    /// a `POLYDATA` dataset they are the polygon/line/vertex cells. The two
    /// dataset kinds can be told apart by content: volume cells have VTK ids
    /// ≥ 10 (10 tet, 12 hex, 13 wedge, 14 pyramid), surface cells are ≤ 9.
    pub cells: UnstructuredMesh,
    /// Fields from `POINT_DATA` blocks, `Location::Point`, file order.
    pub point_fields: Vec<Field>,
    /// Fields from `CELL_DATA` blocks, `Location::Cell`, file order.
    pub cell_fields: Vec<Field>,
}

/// Reads a legacy VTK file (`foamToVTK -legacy -ascii` output) into a
/// [`LegacyVtk`].
///
/// Use this for the volume file (`<case>.vtk` / `internal.vtk`,
/// `UNSTRUCTURED_GRID`); [`read_patch_vtk`] additionally derives a patch name
/// for the per-patch `POLYDATA` files. Polyhedral cells appear decomposed
/// into primitive cells already and are stored as-is.
///
/// # Errors
/// [`VtkError::Io`] if the file cannot be opened or read;
/// [`VtkError::Format`] if the file is not an ASCII legacy VTK file, uses an
/// unsupported feature, or is inconsistent (a missing section, a wrong
/// count, an out-of-range index); every message names the file, the section
/// and — for parse errors — the line number.
pub fn read_legacy_vtk(path: &Path) -> Result<LegacyVtk, VtkError> {
    let file = File::open(path).map_err(|source| VtkError::io(path, source))?;
    let parser = Parser::new(path.to_owned(), BufReader::new(file))?;
    let vtk = parser.parse()?;
    debug!(
        points = vtk.points.len(),
        cells = vtk.cells.n_cells(),
        point_fields = vtk.point_fields.len(),
        cell_fields = vtk.cell_fields.len(),
        "read legacy VTK {}",
        path.display()
    );
    Ok(vtk)
}

/// Reads a legacy VTK boundary-patch file and derives the patch name from
/// the file stem (`foamToVTK` names patch files `<patch-name>.vtk`).
///
/// Both dataset kinds are accepted: a `POLYDATA` patch file yields polygon
/// cells (type 7), an `UNSTRUCTURED_GRID` file is parsed like
/// [`read_legacy_vtk`] does. The result fits [`crate::results::SurfacePatch`]
/// directly (`name`, `mesh`, `point_fields`, `cell_fields`).
///
/// # Errors
/// As [`read_legacy_vtk`], plus [`VtkError::Format`] if no patch name can be
/// derived from the file name.
pub fn read_patch_vtk(path: &Path) -> Result<(LegacyVtk, String), VtkError> {
    let vtk = read_legacy_vtk(path)?;
    let stem = path
        .file_stem()
        .and_then(std::ffi::OsStr::to_str)
        .filter(|stem| !stem.is_empty());
    let name = match stem {
        Some(stem) => stem.to_owned(),
        None => path
            .file_name()
            .and_then(std::ffi::OsStr::to_str)
            .filter(|name| !name.is_empty())
            .ok_or_else(|| VtkError::format(path, "cannot derive a patch name from the file name"))?
            .to_owned(),
    };
    Ok((vtk, name))
}

/// Which dataset type the `DATASET` header line declared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DatasetKind {
    UnstructuredGrid,
    PolyData,
}

/// One `POINT_DATA` / `CELL_DATA` slot declared in the file, with the fields
/// collected under it.
#[derive(Debug)]
struct DataSlot {
    /// The entity count `n` declared on the `POINT_DATA`/`CELL_DATA` line.
    n: u64,
    fields: Vec<Field>,
}

/// One whitespace-separated token with the 1-based source line it came from.
struct Token {
    text: String,
    line: u64,
}

/// Streaming tokenizer over a [`BufRead`].
///
/// Splits each line into whitespace-separated tokens, skipping blank lines
/// and `#` comments. The tokens of one line are loaded into `pending`
/// together, so header lines can be validated as lines (see
/// [`Parser::line_rest`]).
struct Lexer<R: BufRead> {
    inner: R,
    pending: VecDeque<Token>,
    line_no: u64,
    eof: bool,
}

impl<R: BufRead> Lexer<R> {
    fn new(inner: R) -> Self {
        Self {
            inner,
            pending: VecDeque::new(),
            line_no: 0,
            eof: false,
        }
    }

    /// Loads the tokens of the next non-blank, non-comment line when
    /// `pending` is empty.
    fn fill(&mut self) -> Result<(), std::io::Error> {
        while self.pending.is_empty() && !self.eof {
            let mut line = String::new();
            if self.inner.read_line(&mut line)? == 0 {
                self.eof = true;
                break;
            }
            self.line_no += 1;
            let line_no = self.line_no;
            for token in line.split_whitespace() {
                // `#` starts a comment running to the end of the line.
                if token.starts_with('#') {
                    break;
                }
                self.pending.push_back(Token {
                    text: token.to_owned(),
                    line: line_no,
                });
            }
        }
        Ok(())
    }

    /// Returns the next token without consuming it.
    fn peek(&mut self) -> Result<Option<&Token>, std::io::Error> {
        self.fill()?;
        Ok(self.pending.front())
    }

    /// Consumes and returns the next token.
    fn next(&mut self) -> Result<Option<Token>, std::io::Error> {
        self.fill()?;
        Ok(self.pending.pop_front())
    }
}

/// Incremental legacy VTK parser.
struct Parser<R: BufRead> {
    path: PathBuf,
    lexer: Lexer<R>,
    dataset: DatasetKind,
    points: Vec<Vec3>,
    points_seen: bool,
    connectivity: Vec<u32>,
    offsets: Vec<u32>,
    cell_types: Vec<u8>,
    n_cells_declared: Option<u64>,
    n_cell_types_declared: Option<u64>,
    poly_cells_seen: bool,
    point_data: Option<DataSlot>,
    cell_data: Option<DataSlot>,
    /// The slot that new data attributes belong to (the last
    /// `POINT_DATA`/`CELL_DATA` line seen).
    active: Option<Location>,
}

impl<R: BufRead> Parser<R> {
    /// Reads the header from `inner` and returns a ready parser.
    ///
    /// # Errors
    /// [`VtkError::Format`] if the header is not a legacy VTK ASCII header.
    fn new(path: PathBuf, mut inner: R) -> Result<Self, VtkError> {
        let dataset = read_header(&path, &mut inner)?;
        Ok(Self {
            lexer: Lexer::new(inner),
            path,
            dataset,
            points: Vec::new(),
            points_seen: false,
            connectivity: Vec::new(),
            offsets: Vec::new(),
            cell_types: Vec::new(),
            n_cells_declared: None,
            n_cell_types_declared: None,
            poly_cells_seen: false,
            point_data: None,
            cell_data: None,
            active: None,
        })
    }

    /// Builds a [`VtkError::Format`] naming the file and the source line.
    fn err(&self, line: u64, message: impl std::fmt::Display) -> VtkError {
        VtkError::format(&self.path, format!("line {line}: {message}"))
    }

    /// Consumes and returns the next token, or an end-of-file error naming
    /// `section`.
    fn next_token(&mut self, section: &str) -> Result<Token, VtkError> {
        match self.lexer.next() {
            Ok(Some(token)) => Ok(token),
            Ok(None) => Err(self.err(
                self.lexer.line_no,
                format!("{section}: unexpected end of file"),
            )),
            Err(source) => Err(VtkError::io(&self.path, source)),
        }
    }

    /// Pops the remaining tokens of source line `line`. The tokens of one
    /// line are loaded into `pending` together, so this never crosses a line
    /// boundary and never performs I/O.
    fn line_rest(&mut self, line: u64) -> Vec<Token> {
        let mut rest = Vec::new();
        while self
            .lexer
            .pending
            .front()
            .is_some_and(|front| front.line == line)
        {
            if let Some(token) = self.lexer.pending.pop_front() {
                rest.push(token);
            }
        }
        rest
    }

    /// Parses a non-negative integer token.
    fn parse_u64(&self, token: &Token, what: &str) -> Result<u64, VtkError> {
        token.text.parse::<u64>().map_err(|_| {
            self.err(
                token.line,
                format!(
                    "{what} must be a non-negative integer, found '{}'",
                    token.text
                ),
            )
        })
    }

    /// Reads `count` floating-point values for `section`, streaming across
    /// line boundaries.
    fn read_f64(&mut self, count: u64, section: &str) -> Result<Vec<f64>, VtkError> {
        let mut values: Vec<f64> = Vec::with_capacity(count.min(4_000_000) as usize);
        let mut last_line = self.lexer.line_no;
        for index in 0..count {
            let token = match self.lexer.next() {
                Ok(Some(token)) => token,
                Ok(None) => {
                    return Err(self.err(
                        last_line,
                        format!(
                            "{section}: expected {count} values but the file ended after {index}"
                        ),
                    ));
                }
                Err(source) => return Err(VtkError::io(&self.path, source)),
            };
            let Token { text, line } = token;
            match text.parse::<f64>() {
                Ok(value) => values.push(value),
                Err(_) => {
                    return Err(self.err(
                        line,
                        format!("{section}: expected a number, found '{text}'"),
                    ));
                }
            }
            last_line = self.lexer.line_no;
        }
        Ok(values)
    }

    /// Reads one connectivity point index (fits in `u32`).
    fn read_index(&mut self, section: &str) -> Result<u32, VtkError> {
        let token = self.next_token(section)?;
        let index = self.parse_u64(&token, &format!("{section} point index"))?;
        if index > u64::from(u32::MAX) {
            return Err(self.err(
                token.line,
                format!("{section} point index {index} does not fit in 32 bits"),
            ));
        }
        Ok(index as u32)
    }

    /// Reads the `count` point indices of one cell into `connectivity`.
    fn read_cell_indices(&mut self, section: &str, count: u64) -> Result<(), VtkError> {
        for _ in 0..count {
            let index = self.read_index(section)?;
            self.connectivity.push(index);
        }
        Ok(())
    }

    /// Pushes the start offset of the next cell.
    fn push_offset(&mut self) -> Result<(), VtkError> {
        let offset = u32::try_from(self.connectivity.len()).map_err(|_| {
            VtkError::format(
                &self.path,
                "the mesh is too large for 32-bit cell offsets (more than 2^32-1 connectivity entries)",
            )
        })?;
        self.offsets.push(offset);
        Ok(())
    }

    /// Emits the triangles of a triangle strip (cell type 5), alternating
    /// the winding to keep orientation.
    fn push_strip_triangles(&mut self, strip: &[u32]) -> Result<(), VtkError> {
        for i in 0..strip.len().saturating_sub(2) {
            let triangle = if i % 2 == 0 {
                [strip[i], strip[i + 1], strip[i + 2]]
            } else {
                [strip[i], strip[i + 2], strip[i + 1]]
            };
            self.push_offset()?;
            self.connectivity.extend_from_slice(&triangle);
            self.cell_types.push(VTK_TRIANGLE);
        }
        Ok(())
    }

    /// Parses the whole dataset after the header and builds the result.
    ///
    /// # Errors
    /// [`VtkError::Format`] for every inconsistency; messages name the
    /// section and line.
    fn parse(mut self) -> Result<LegacyVtk, VtkError> {
        loop {
            let token = match self.lexer.next() {
                Ok(Some(token)) => token,
                Ok(None) => break,
                Err(source) => return Err(VtkError::io(&self.path, source)),
            };
            let Token {
                text: keyword,
                line,
            } = token;
            match keyword.as_str() {
                "POINTS" => self.parse_points(line)?,
                "CELLS" => self.parse_cells(line)?,
                "CELL_TYPES" => self.parse_cell_types(line)?,
                "POINT_DATA" => self.parse_data_slot(Location::Point, line)?,
                "CELL_DATA" => self.parse_data_slot(Location::Cell, line)?,
                "SCALARS" | "VECTORS" | "NORMALS" | "TENSORS" => {
                    self.parse_data_attribute(&keyword, line)?;
                }
                "VERTICES" | "LINES" | "POLYGONS" | "TRIANGLE_STRIPS" => {
                    self.parse_poly_cells(&keyword, line)?;
                }
                "FIELD" | "COLOR_SCALARS" | "METADATA" => {
                    return Err(self.err(
                        line,
                        format!("{keyword} is not supported (foamToVTK -legacy -ascii does not write it)"),
                    ));
                }
                other => {
                    return Err(self.err(
                        line,
                        format!("unexpected token '{other}'; expected a section keyword (POINTS, CELLS, CELL_TYPES, POINT_DATA, CELL_DATA, SCALARS, VECTORS, ...)"),
                    ));
                }
            }
        }
        self.finish()?;

        let points = std::mem::take(&mut self.points);
        let cells = UnstructuredMesh {
            points: points.clone(),
            connectivity: std::mem::take(&mut self.connectivity),
            offsets: std::mem::take(&mut self.offsets),
            cell_types: std::mem::take(&mut self.cell_types),
        };
        let point_fields = self.point_data.map_or_else(Vec::new, |slot| slot.fields);
        let cell_fields = self.cell_data.map_or_else(Vec::new, |slot| slot.fields);
        Ok(LegacyVtk {
            points,
            cells,
            point_fields,
            cell_fields,
        })
    }

    /// Parses `POINTS <n> <type>` followed by 3n coordinates.
    fn parse_points(&mut self, line: u64) -> Result<(), VtkError> {
        if self.points_seen {
            return Err(self.err(line, "duplicate POINTS section"));
        }
        let rest = self.line_rest(line);
        let [n_token, _type_token] = rest.as_slice() else {
            return Err(self.err(line, "expected 'POINTS <n> <type>' on one line"));
        };
        let n = self.parse_u64(n_token, "POINTS count")?;
        self.points_seen = true;
        let values = self.read_f64(n.saturating_mul(3), "POINTS")?;
        // 3n values: the remainder (if any) can only be empty.
        self.points = values.as_chunks::<3>().0.to_vec();
        Ok(())
    }

    /// Parses `CELLS <n> <size>` followed by n cells
    /// (`<count> <index>...` each).
    fn parse_cells(&mut self, line: u64) -> Result<(), VtkError> {
        if self.dataset != DatasetKind::UnstructuredGrid {
            return Err(self.err(
                line,
                "CELLS is only valid in UNSTRUCTURED_GRID datasets (POLYDATA uses VERTICES/LINES/POLYGONS)",
            ));
        }
        if self.n_cells_declared.is_some() {
            return Err(self.err(line, "duplicate CELLS section"));
        }
        let rest = self.line_rest(line);
        let [n_token, size_token] = rest.as_slice() else {
            return Err(self.err(line, "expected 'CELLS <n> <size>' on one line"));
        };
        let n_cells = self.parse_u64(n_token, "CELLS cell count")?;
        let size = self.parse_u64(size_token, "CELLS size")?;
        self.n_cells_declared = Some(n_cells);
        let mut used: u64 = 0;
        for _ in 0..n_cells {
            let count_token = self.next_token("CELLS")?;
            let count = self.parse_u64(&count_token, "CELLS cell point count")?;
            self.push_offset()?;
            self.read_cell_indices("CELLS", count)?;
            used = used.saturating_add(1).saturating_add(count);
        }
        if used != size {
            return Err(self.err(
                line,
                format!(
                    "CELLS header declares {size} connectivity entries but the cells contain {used}"
                ),
            ));
        }
        Ok(())
    }

    /// Parses `CELL_TYPES <n>` followed by n VTK cell-type ids (stored as
    /// `u8`, any id 0..=255 is accepted).
    fn parse_cell_types(&mut self, line: u64) -> Result<(), VtkError> {
        if self.dataset != DatasetKind::UnstructuredGrid {
            return Err(self.err(
                line,
                "CELL_TYPES is only valid in UNSTRUCTURED_GRID datasets",
            ));
        }
        if self.n_cell_types_declared.is_some() {
            return Err(self.err(line, "duplicate CELL_TYPES section"));
        }
        let rest = self.line_rest(line);
        let [n_token] = rest.as_slice() else {
            return Err(self.err(line, "expected 'CELL_TYPES <n>' on one line"));
        };
        let n = self.parse_u64(n_token, "CELL_TYPES count")?;
        self.n_cell_types_declared = Some(n);
        for _ in 0..n {
            let token = self.next_token("CELL_TYPES")?;
            let cell_type = self.parse_u64(&token, "CELL_TYPES cell type")?;
            if cell_type > u64::from(u8::MAX) {
                return Err(self.err(
                    token.line,
                    format!("CELL_TYPES cell type {cell_type} does not fit in a u8 (VTK ids are 0..=255)"),
                ));
            }
            self.cell_types.push(cell_type as u8);
        }
        Ok(())
    }

    /// Parses `POINT_DATA <n>` / `CELL_DATA <n>`; the data attributes that
    /// follow belong to that slot.
    fn parse_data_slot(&mut self, location: Location, line: u64) -> Result<(), VtkError> {
        let slot_name = if location == Location::Point {
            "POINT_DATA"
        } else {
            "CELL_DATA"
        };
        let rest = self.line_rest(line);
        let [n_token] = rest.as_slice() else {
            return Err(self.err(line, format!("expected '{slot_name} <n>' on one line")));
        };
        let n = self.parse_u64(n_token, &format!("{slot_name} count"))?;
        let slot = if location == Location::Point {
            &mut self.point_data
        } else {
            &mut self.cell_data
        };
        if slot.is_some() {
            return Err(self.err(line, format!("duplicate {slot_name} section")));
        }
        *slot = Some(DataSlot {
            n,
            fields: Vec::new(),
        });
        self.active = Some(location);
        Ok(())
    }

    /// Parses a `SCALARS`/`VECTORS`/`NORMALS`/`TENSORS` data attribute into
    /// a [`Field`] of the active slot.
    fn parse_data_attribute(&mut self, keyword: &str, line: u64) -> Result<(), VtkError> {
        let location = match self.active {
            Some(location) => location,
            None => {
                return Err(self.err(
                    line,
                    format!("{keyword} data must follow a POINT_DATA or CELL_DATA section"),
                ));
            }
        };
        let is_point = location == Location::Point;
        let slot_error = format!("{keyword} data must follow a POINT_DATA or CELL_DATA section");
        // Read the declared entity count without holding the slot borrow.
        let slot_n = if is_point {
            self.point_data.as_ref().map(|slot| slot.n)
        } else {
            self.cell_data.as_ref().map(|slot| slot.n)
        };
        let Some(slot_n) = slot_n else {
            return Err(self.err(line, &slot_error));
        };

        let rest = self.line_rest(line);
        let (name, components) = match keyword {
            "SCALARS" => match rest.as_slice() {
                [name_token, _type_token] => (name_token.text.clone(), 1usize),
                [name_token, _type_token, components_token] => {
                    let n =
                        self.parse_u64(components_token, &format!("{keyword} component count"))?;
                    if !(1..=4).contains(&n) {
                        return Err(self.err(
                            components_token.line,
                            format!("{keyword} component count {n} must be between 1 and 4"),
                        ));
                    }
                    (name_token.text.clone(), n as usize)
                }
                _ => {
                    return Err(self.err(
                        line,
                        "expected 'SCALARS <name> <type> [numComp]' on one line",
                    ));
                }
            },
            "VECTORS" | "NORMALS" | "TENSORS" => match rest.as_slice() {
                [name_token, _type_token] => {
                    let components = if keyword == "TENSORS" { 9 } else { 3 };
                    (name_token.text.clone(), components)
                }
                _ => {
                    return Err(self.err(
                        line,
                        format!("expected '{keyword} <name> <type>' on one line"),
                    ));
                }
            },
            other => {
                return Err(self.err(line, format!("unsupported data attribute '{other}'")));
            }
        };

        // The LOOKUP_TABLE line after SCALARS is optional (VTK file format
        // specification); it carries no data.
        if keyword == "SCALARS" {
            let lookup = match self.lexer.peek() {
                Ok(Some(token)) if token.text == "LOOKUP_TABLE" => Some(token.line),
                Ok(_) => None,
                Err(source) => return Err(VtkError::io(&self.path, source)),
            };
            if let Some(lookup_line) = lookup {
                self.next_token("LOOKUP_TABLE")?;
                let rest = self.line_rest(lookup_line);
                if rest.len() != 1 {
                    return Err(self.err(lookup_line, "expected 'LOOKUP_TABLE <name>' on one line"));
                }
            }
        }

        let count = slot_n.saturating_mul(components as u64);
        let section = format!("{keyword} \"{name}\"");
        let data = self.read_f64(count, &section)?;
        let slot = if is_point {
            self.point_data.as_mut()
        } else {
            self.cell_data.as_mut()
        };
        let Some(slot) = slot else {
            return Err(self.err(line, &slot_error));
        };
        slot.fields.push(Field {
            name,
            location,
            components,
            data,
        });
        Ok(())
    }

    /// Parses one POLYDATA cell section: `VERTICES`, `LINES`, `POLYGONS` or
    /// `TRIANGLE_STRIPS`, each as `<n> <size>` followed by n cells
    /// (`<count> <index>...`). Polygon cells become VTK type 7; triangle
    /// strips are decomposed into type-5 triangles.
    fn parse_poly_cells(&mut self, section: &str, line: u64) -> Result<(), VtkError> {
        if self.dataset != DatasetKind::PolyData {
            return Err(self.err(
                line,
                format!("{section} is only valid in POLYDATA datasets (UNSTRUCTURED_GRID uses CELLS/CELL_TYPES)"),
            ));
        }
        let rest = self.line_rest(line);
        let [n_token, size_token] = rest.as_slice() else {
            return Err(self.err(line, format!("expected '{section} <n> <size>' on one line")));
        };
        let n = self.parse_u64(n_token, &format!("{section} cell count"))?;
        let size = self.parse_u64(size_token, &format!("{section} size"))?;
        self.poly_cells_seen = true;
        let mut used: u64 = 0;
        for _ in 0..n {
            let count_token = self.next_token(section)?;
            let count = self.parse_u64(&count_token, &format!("{section} cell point count"))?;
            used = used.saturating_add(1).saturating_add(count);
            if section == "TRIANGLE_STRIPS" {
                let mut strip: Vec<u32> = Vec::new();
                for _ in 0..count {
                    let token = self.next_token(section)?;
                    let index = match token.text.parse::<i64>() {
                        Ok(index) => index,
                        Err(_) => {
                            return Err(self.err(
                                token.line,
                                format!(
                                    "{section} strip index must be an integer, found '{}'",
                                    token.text
                                ),
                            ));
                        }
                    };
                    if index < 0 {
                        // Negative indices restart the strip.
                        self.push_strip_triangles(&strip)?;
                        strip.clear();
                    } else if index > i64::from(u32::MAX) {
                        return Err(self.err(
                            token.line,
                            format!("{section} point index {index} does not fit in 32 bits"),
                        ));
                    } else {
                        strip.push(index as u32);
                    }
                }
                self.push_strip_triangles(&strip)?;
            } else {
                self.push_offset()?;
                self.read_cell_indices(section, count)?;
                let cell_type = match section {
                    "VERTICES" => VTK_VERTEX,
                    // A 2-point line is a VTK_LINE, longer ones a polyline.
                    "LINES" if count > 2 => VTK_POLY_LINE,
                    "LINES" => VTK_LINE,
                    _ => VTK_POLYGON,
                };
                self.cell_types.push(cell_type);
            }
        }
        if used != size {
            return Err(self.err(
                line,
                format!("{section} header declares {size} connectivity entries but the cells contain {used}"),
            ));
        }
        Ok(())
    }

    /// Final consistency checks: required sections present, connectivity in
    /// range, declared data counts matching the mesh.
    fn finish(&mut self) -> Result<(), VtkError> {
        if !self.points_seen {
            return Err(VtkError::format(&self.path, "missing POINTS section"));
        }
        match self.dataset {
            DatasetKind::UnstructuredGrid => {
                let n_cells = self.n_cells_declared.ok_or_else(|| {
                    VtkError::format(
                        &self.path,
                        "missing CELLS section (an UNSTRUCTURED_GRID needs POINTS, CELLS and CELL_TYPES)",
                    )
                })?;
                let n_types = self.n_cell_types_declared.ok_or_else(|| {
                    VtkError::format(
                        &self.path,
                        "missing CELL_TYPES section (an UNSTRUCTURED_GRID needs POINTS, CELLS and CELL_TYPES)",
                    )
                })?;
                if n_types != n_cells {
                    return Err(VtkError::format(
                        &self.path,
                        format!(
                            "CELL_TYPES declares {n_types} types but CELLS declares {n_cells} cells"
                        ),
                    ));
                }
            }
            DatasetKind::PolyData => {
                if !self.poly_cells_seen {
                    return Err(VtkError::format(
                        &self.path,
                        "missing VERTICES/LINES/POLYGONS/TRIANGLE_STRIPS section (a POLYDATA dataset must declare its cells)",
                    ));
                }
            }
        }

        self.push_offset()?;

        for (cell, window) in self.offsets.windows(2).enumerate() {
            for &index in &self.connectivity[window[0] as usize..window[1] as usize] {
                if index as usize >= self.points.len() {
                    return Err(VtkError::format(
                        &self.path,
                        format!(
                            "point index {index} in cell {cell} is out of range ({} points)",
                            self.points.len()
                        ),
                    ));
                }
            }
        }

        if let Some(slot) = &self.point_data
            && slot.n != self.points.len() as u64
        {
            return Err(VtkError::format(
                &self.path,
                format!(
                    "POINT_DATA declares {} values but the dataset has {} points",
                    slot.n,
                    self.points.len()
                ),
            ));
        }
        if let Some(slot) = &self.cell_data
            && slot.n != self.cell_types.len() as u64
        {
            return Err(VtkError::format(
                &self.path,
                format!(
                    "CELL_DATA declares {} values but the dataset has {} cells",
                    slot.n,
                    self.cell_types.len()
                ),
            ));
        }
        Ok(())
    }
}

/// Reads the four mandatory header lines (`# vtk DataFile ...`, title,
/// `ASCII`/`ANSI`/`BINARY`, `DATASET <type>`) and returns the dataset type.
fn read_header(path: &Path, inner: &mut impl BufRead) -> Result<DatasetKind, VtkError> {
    let mut line = String::new();
    for line_no in 1..=3 {
        line.clear();
        let read = inner
            .read_line(&mut line)
            .map_err(|source| VtkError::io(path, source))?;
        if read == 0 {
            return Err(VtkError::format(
                path,
                format!("line {line_no}: unexpected end of file in the VTK header"),
            ));
        }
        let text = line.trim_end_matches(['\n', '\r']);
        match line_no {
            1 => {
                if !text.trim_start().starts_with("# vtk DataFile") {
                    return Err(VtkError::format(
                        path,
                        format!(
                            "line 1: not a legacy VTK file (expected it to start with '# vtk DataFile Version ...', found '{text}')"
                        ),
                    ));
                }
            }
            // Line 2 is the free-form title.
            2 => {}
            3 => match text.trim().to_ascii_uppercase().as_str() {
                "ASCII" | "ANSI" => {}
                "BINARY" => {
                    return Err(VtkError::format(
                        path,
                        "line 3: binary legacy VTK files are not supported; only ASCII is read (re-run foamToVTK with -ascii)",
                    ));
                }
                other => {
                    return Err(VtkError::format(
                        path,
                        format!("line 3: expected the format keyword 'ASCII', found '{other}'"),
                    ));
                }
            },
            _ => {}
        }
    }

    line.clear();
    let read = inner
        .read_line(&mut line)
        .map_err(|source| VtkError::io(path, source))?;
    if read == 0 {
        return Err(VtkError::format(
            path,
            "line 4: unexpected end of file in the VTK header (expected 'DATASET <type>')",
        ));
    }
    let text = line.trim();
    let mut parts = text.split_whitespace();
    let keyword = parts.next().unwrap_or_default();
    let kind_text = parts.next().unwrap_or_default();
    if !keyword.eq_ignore_ascii_case("DATASET") {
        return Err(VtkError::format(
            path,
            format!("line 4: expected 'DATASET <type>', found '{text}'"),
        ));
    }
    match kind_text.to_ascii_uppercase().as_str() {
        "UNSTRUCTURED_GRID" => Ok(DatasetKind::UnstructuredGrid),
        "POLYDATA" => Ok(DatasetKind::PolyData),
        other => Err(VtkError::format(
            path,
            format!(
                "line 4: unsupported dataset type '{other}' (expected UNSTRUCTURED_GRID or POLYDATA)"
            ),
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::LegacyVtk;
    use super::Parser;
    use super::read_patch_vtk;
    use std::io::Cursor;
    use std::path::PathBuf;

    /// Parses a legacy VTK file from an in-memory string.
    fn parse(text: &str) -> Result<LegacyVtk, crate::error::VtkError> {
        Parser::new(PathBuf::from("test.vtk"), Cursor::new(text.to_owned()))?.parse()
    }

    /// Parses and returns the error message, asserting that parsing fails.
    fn parse_err(text: &str) -> String {
        match parse(text) {
            Ok(_) => panic!("expected a parse error for:\n{text}"),
            Err(error) => error.to_string(),
        }
    }

    /// Header + a dataset line, to be extended by the caller.
    fn header(dataset: &str) -> String {
        format!("# vtk DataFile Version 2.0\ntest\nASCII\nDATASET {dataset}\n")
    }

    #[test]
    fn rejects_binary_files_with_a_hint() {
        let error = parse_err("# vtk DataFile Version 2.0\nx\nBINARY\nDATASET UNSTRUCTURED_GRID\n");
        assert!(error.contains("binary"), "got: {error}");
        assert!(error.contains("-ascii"), "got: {error}");
    }

    #[test]
    fn rejects_files_without_the_vtk_header() {
        let error = parse_err("some random text file\n");
        assert!(error.contains("# vtk DataFile"), "got: {error}");
        assert!(error.contains("line 1"), "got: {error}");
    }

    #[test]
    fn rejects_unsupported_dataset_types() {
        let error = parse_err(&header("STRUCTURED_POINTS"));
        assert!(error.contains("dataset type"), "got: {error}");
        assert!(error.contains("STRUCTURED_POINTS"), "got: {error}");
    }

    #[test]
    fn missing_sections_are_named() {
        let error = parse_err(&header("UNSTRUCTURED_GRID"));
        assert!(error.contains("missing POINTS"), "got: {error}");

        let error = parse_err(&format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n",
            header("UNSTRUCTURED_GRID")
        ));
        assert!(error.contains("missing CELLS"), "got: {error}");

        let error = parse_err(&format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nCELLS 1 5\n4 0 1 2 3\n",
            header("UNSTRUCTURED_GRID")
        ));
        assert!(error.contains("missing CELL_TYPES"), "got: {error}");
    }

    #[test]
    fn truncated_data_names_the_section_and_count() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nCELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n10\nPOINT_DATA 4\nSCALARS p double 1\nLOOKUP_TABLE default\n0 1 2\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("SCALARS \"p\""), "got: {error}");
        assert!(error.contains("expected 4 values"), "got: {error}");
    }

    #[test]
    fn data_attribute_before_point_data_is_rejected() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nSCALARS p double 1\n0 1 2 3\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("POINT_DATA or CELL_DATA"), "got: {error}");
    }

    #[test]
    fn lookup_table_line_is_optional_and_values_span_lines() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nCELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n10\nPOINT_DATA 4\nSCALARS p double\n0 1\n2 3\n",
            header("UNSTRUCTURED_GRID")
        );
        let vtk = parse(&text).expect("parse");
        assert_eq!(vtk.point_fields.len(), 1);
        assert_eq!(vtk.point_fields[0].name, "p");
        assert_eq!(vtk.point_fields[0].components, 1);
        assert_eq!(vtk.point_fields[0].data, vec![0.0, 1.0, 2.0, 3.0]);
    }

    #[test]
    fn vectors_and_multi_component_scalars_keep_their_names() {
        let text = format!(
            "{}\nPOINTS 2 double\n0 0 0 1 0 0\nCELLS 1 3\n2 0 1\nCELL_TYPES 1\n3\nPOINT_DATA 2\nSCALARS vec double 2\nLOOKUP_TABLE default\n1 2\n3 4\nVECTORS U double\n0 0 1\n1 0 0\n",
            header("UNSTRUCTURED_GRID")
        );
        let vtk = parse(&text).expect("parse");
        assert_eq!(vtk.point_fields[0].name, "vec");
        assert_eq!(vtk.point_fields[0].components, 2);
        assert_eq!(vtk.point_fields[0].data, vec![1.0, 2.0, 3.0, 4.0]);
        assert_eq!(vtk.point_fields[1].name, "U");
        assert_eq!(vtk.point_fields[1].components, 3);
        assert_eq!(
            vtk.point_fields[1].location,
            crate::results::Location::Point
        );
    }

    #[test]
    fn duplicate_sections_are_rejected() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("duplicate POINTS"), "got: {error}");
    }

    #[test]
    fn polydata_polygons_become_type_7_cells() {
        let text = format!(
            "{}\nPOINTS 5 double\n0 0 0 1 0 0 1 1 0 0 1 0 0.5 0.5 0\nPOLYGONS 2 9\n3 0 1 2\n4 0 1 2 3\n",
            header("POLYDATA")
        );
        let vtk = parse(&text).expect("parse");
        assert_eq!(vtk.cells.cell_types, vec![7, 7]);
        assert_eq!(vtk.cells.offsets, vec![0, 3, 7]);
        assert_eq!(vtk.cells.connectivity, vec![0, 1, 2, 0, 1, 2, 3]);
    }

    #[test]
    fn vertices_and_lines_get_their_vtk_types() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 2 0 0 3 0 0\nVERTICES 1 2\n1 0\nLINES 2 7\n2 0 1\n3 1 2 3\n",
            header("POLYDATA")
        );
        let vtk = parse(&text).expect("parse");
        assert_eq!(vtk.cells.cell_types, vec![1, 3, 4]);
        assert_eq!(vtk.cells.offsets, vec![0, 1, 3, 6]);
    }

    #[test]
    fn polydata_cell_sections_are_rejected_in_unstructured_grid() {
        let text = format!(
            "{}\nPOINTS 3 double\n0 0 0 1 0 0 0 1 0\nPOLYGONS 1 4\n3 0 1 2\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("POLYGONS"), "got: {error}");
        assert!(error.contains("POLYDATA"), "got: {error}");
    }

    #[test]
    fn out_of_range_connectivity_names_the_cell() {
        let text = format!(
            "{}\nPOINTS 2 double\n0 0 0 1 0 0\nCELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n9\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("point index 2"), "got: {error}");
        assert!(error.contains("cell 0"), "got: {error}");
        assert!(error.contains("2 points"), "got: {error}");
    }

    #[test]
    fn point_data_count_mismatch_is_reported() {
        let text = format!(
            "{}\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\nCELLS 1 5\n4 0 1 2 3\nCELL_TYPES 1\n10\nPOINT_DATA 3\nSCALARS p double 1\n0 1 2\n",
            header("UNSTRUCTURED_GRID")
        );
        let error = parse_err(&text);
        assert!(error.contains("POINT_DATA declares 3"), "got: {error}");
        assert!(error.contains("4 points"), "got: {error}");
    }

    #[test]
    fn comments_and_blank_lines_are_ignored() {
        let text = format!(
            "{}\nPOINTS 2 double\n0 0 0\n# a comment line\n1 0 0\n\nCELLS 1 3\n2 0 1\nCELL_TYPES 1\n3\n",
            header("UNSTRUCTURED_GRID")
        );
        let vtk = parse(&text).expect("parse");
        assert_eq!(vtk.points.len(), 2);
        assert_eq!(vtk.cells.cell_types, vec![3]);
    }

    #[test]
    fn patch_name_comes_from_the_file_stem() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("inlet.vtk");
        std::fs::write(
            &path,
            format!(
                "{}\nPOINTS 1 double\n0 0 0\nVERTICES 1 2\n1 0\n",
                header("POLYDATA")
            ),
        )
        .expect("write fixture");
        let (_vtk, name) = read_patch_vtk(&path).expect("read patch");
        assert_eq!(name, "inlet");
    }
}
