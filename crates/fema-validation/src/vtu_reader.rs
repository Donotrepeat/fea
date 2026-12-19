//! Minimal `.vtu` reader for Elmer's thermal output — task M3-19.
//!
//! `fema-post`'s VTU support is write-only (M1-19's out-of-scope note), so the
//! Elmer runner parses the solver's output with this small local reader. We
//! control what we request (one nodal `Temperature` field over the mesh we
//! exported), so linear scanning over the XML structure is enough — no XML
//! crate.
//!
//! # Formats parsed
//!
//! Verified against Elmer's writer `fem/src/modules/ResultOutputSolve/
//! VtuOutputSolver.F90` (ElmerCSC/elmerfem@devel, fetched 2026-11), plus a
//! committed fixture built in that exact shape:
//!
//! * **Appended binary** (Elmer's default `Binary Output = True`): the
//!   `DataArray`s are declared `format="appended" offset="N"` and all payloads
//!   live after `<AppendedData encoding="raw">_` as one raw byte region. Each
//!   payload block is `UInt32 LE byte count` (Elmer's default 4-byte integer —
//!   `WRITE(VtuUnit) k` with `IntSize = KIND(i) = 4`, matching the offset
//!   accounting `Offset = Offset + IntSize + k`) followed by the little-endian
//!   values. This is the same block layout fema-post's inline-base64 writer
//!   encodes, minus the base64 wrap.
//! * **Inline base64 binary** (`format="binary"`, fema-post's writer style):
//!   `base64(UInt32 LE byte count ++ little-endian data)` as the element text.
//! * **ASCII** (`format="ascii"`): whitespace-separated decimal values.
//!
//! Only what the runner needs is decoded: the `<Piece>` counts, the `Points`
//! coordinate array and `PointData` scalars. `CellData` / `Cells` arrays are
//! declared but skipped, so large cell payloads never leave the file.
//!
//! `DataArray` types are decoded to `f64` (Float64, Float32 and the integer
//! types); Elmer writes `Float64` nodal fields in double precision and
//! `Int32` connectivity by default. All values are decoded little-endian, so
//! a header declaring `byte_order="BigEndian"` is rejected with a
//! [`ElmerError::VtuParse`] instead of decoding garbage (the spec default is
//! LittleEndian when the attribute is absent).

use std::path::Path;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;

use crate::error::ElmerError;

/// Contents of a `.vtu` file the Elmer runner needs.
///
/// Cell-level arrays are not decoded (they are skipped while scanning) and
/// therefore not represented here.
#[derive(Debug, Clone, PartialEq)]
pub struct VtuData {
    /// `NumberOfPoints` of the `<Piece>` element.
    pub n_points: usize,
    /// `NumberOfCells` of the `<Piece>` element.
    pub n_cells: usize,
    /// Coordinates flattened as `x,y,z` per point (length `3 * n_points`),
    /// or empty when the `Points` array is absent.
    pub points: Vec<f64>,
    /// Nodal scalar/vector fields of `<PointData>` in file order
    /// (entity-major, `components` values per point).
    pub point_fields: Vec<(String, Vec<f64>)>,
}

impl VtuData {
    /// Returns the first `PointData` field whose name matches `name`
    /// case-insensitively (Elmer writes the variable name as declared in the
    /// SIF — `Temperature`, capitalized).
    #[must_use]
    pub fn scalar_field(&self, name: &str) -> Option<&[f64]> {
        self.point_fields
            .iter()
            .find(|(field, _)| field.eq_ignore_ascii_case(name))
            .map(|(_, data)| data.as_slice())
    }
}

/// The value type declared by a `DataArray`'s `type` attribute.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VtkType {
    Float32,
    Float64,
    Int8,
    Int16,
    Int32,
    Int64,
    UInt8,
    UInt16,
    UInt32,
    UInt64,
}

impl VtkType {
    /// Maps a `type` attribute value; `None` for unsupported types.
    fn parse(type_attr: &str) -> Option<Self> {
        Some(match type_attr {
            "Float32" => Self::Float32,
            "Float64" => Self::Float64,
            "Int8" => Self::Int8,
            "Int16" => Self::Int16,
            "Int32" => Self::Int32,
            "Int64" => Self::Int64,
            "UInt8" => Self::UInt8,
            "UInt16" => Self::UInt16,
            "UInt32" => Self::UInt32,
            "UInt64" => Self::UInt64,
            _ => return None,
        })
    }

    /// Width of one value in bytes.
    fn width(self) -> usize {
        match self {
            Self::Float32 | Self::Int8 | Self::UInt8 => 1,
            Self::Int16 | Self::UInt16 => 2,
            Self::Int32 | Self::UInt32 => 4,
            Self::Float64 | Self::Int64 | Self::UInt64 => 8,
        }
    }
}

/// How the payload of a `DataArray` is stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PayloadFormat {
    /// Whitespace-separated decimal values as the element text.
    Ascii,
    /// Inline `base64(UInt32 LE byte count ++ LE data)` element text.
    Base64,
    /// Raw block after `<AppendedData encoding="raw">_`, `offset` bytes from
    /// the start of the appended region (after the same
    /// `UInt32 LE byte count` header).
    Appended { offset: usize },
}

/// Declaration of one `DataArray` collected during the XML scan.
struct Decl {
    name: String,
    kind: VtkType,
    /// Whether the array sits in `<PointData>` (the only ones decoded besides
    /// the coordinates).
    in_point_data: bool,
    format: PayloadFormat,
}

/// A declared array, with its decoded values when already available (inline
/// ascii / base64 arrays decode during the scan; appended ones later).
struct Pending {
    decl: Decl,
    values: Option<Vec<f64>>,
}

/// Error construction with the offending file path attached.
struct Ctx<'a> {
    path: &'a Path,
}

impl Ctx<'_> {
    fn err(&self, message: String) -> ElmerError {
        ElmerError::VtuParse {
            path: self.path.display().to_string(),
            message,
        }
    }
}

/// Reads the mesh counts, coordinates and nodal fields of a `.vtu` file.
///
/// # Errors
/// [`ElmerError::VtuParse`] when the file cannot be read or its XML/binary
/// structure does not match the documented VTK `UnstructuredGrid` layout
/// (missing `<Piece>`, malformed `DataArray`, truncated appended data, ...).
pub fn read_vtu(path: &Path) -> Result<VtuData, ElmerError> {
    let bytes = std::fs::read(path).map_err(|e| ElmerError::VtuParse {
        path: path.display().to_string(),
        message: format!("cannot read the file: {e}"),
    })?;
    parse_vtu(path, &bytes)
}

/// Parses already-read `.vtu` bytes.
pub(crate) fn parse_vtu(path: &Path, bytes: &[u8]) -> Result<VtuData, ElmerError> {
    let ctx = Ctx { path };

    let mut n_points: Option<usize> = None;
    let mut n_cells: Option<usize> = None;
    let mut pending: Vec<Pending> = Vec::new();
    let mut appended_start: Option<usize> = None;

    // Section a DataArray is declared in; only PointData fields (plus the
    // coordinates) get decoded.
    let mut section = Section::None;
    // Payload of the currently open DataArray (ascii / base64).
    let mut open_array: Option<OpenArray> = None;

    let mut pos = 0usize;
    while pos < bytes.len() {
        let Some(tag_start) = find_byte(bytes, pos, b'<') else {
            break; // trailing bytes after the last tag: ignore
        };
        // An open DataArray's payload (ascii numbers or base64) never contains
        // '<'; the byte at `tag_start` therefore ends the payload. (This also
        // covers the closing `</DataArray>` itself.)
        if let Some(open) = open_array.take() {
            let text = std::str::from_utf8(&bytes[open.content_start..tag_start])
                .map_err(|_| ctx.err("DataArray payload is not valid UTF-8".to_owned()))?;
            let decl = open.decl;
            let name = decl.name.clone();
            let values = match decl.format {
                PayloadFormat::Ascii => parse_ascii(&decl, text, &ctx)?,
                PayloadFormat::Base64 => decode_base64(&decl, text, &ctx)?,
                PayloadFormat::Appended { .. } => {
                    return Err(ctx.err(format!(
                        "DataArray '{name}': appended arrays must be self-closing"
                    )));
                }
            };
            pending.push(Pending {
                decl,
                values: Some(values),
            });
        }
        let Some(tag_end_rel) = find_byte(bytes, tag_start, b'>') else {
            return Err(ctx.err("unterminated XML tag (no '>' before EOF)".to_owned()));
        };
        let tag_end = tag_end_rel + 1;
        let tag = std::str::from_utf8(&bytes[tag_start + 1..tag_end_rel])
            .map_err(|_| ctx.err("XML tag is not valid UTF-8".to_owned()))?;
        pos = tag_end;

        // Comments / processing instructions: skip to their terminator.
        if tag.starts_with("!--") {
            // `<!-- ... -->`: the tag text typically already ends with `--`
            // (only a comment containing '>' needs the terminator search).
            if !tag.ends_with("--") {
                let Some(close) = find_subslice(bytes, tag_end, b"-->") else {
                    return Err(ctx.err("unterminated XML comment".to_owned()));
                };
                pos = close + 3;
            }
            continue;
        }
        if tag.starts_with('?') {
            // `<?xml ...?>`: the tag text already ends with the closing `?`,
            // so the cursor (set past `>`) is already correct.
            continue;
        }

        let (name, attrs, self_closing) = split_tag(tag);
        match name {
            "VTKFile" => check_byte_order(&ctx, attrs)?,
            "UnstructuredGrid" | "FieldData" => {}
            "Piece" => {
                n_points = Some(
                    parse_usize_attr(&ctx, attrs, "NumberOfPoints", "<Piece>")?.ok_or_else(
                        || ctx.err("<Piece> is missing the NumberOfPoints attribute".to_owned()),
                    )?,
                );
                n_cells =
                    Some(parse_usize_attr(&ctx, attrs, "NumberOfCells", "<Piece>")?.unwrap_or(0));
            }
            "PointData" => section = Section::PointData,
            "CellData" => section = Section::CellData,
            "Points" => section = Section::Points,
            "Cells" => section = Section::Cells,
            "/PointData" | "/CellData" | "/Points" | "/Cells" => section = Section::None,
            "DataArray" => {
                let decl = parse_data_array(&ctx, attrs, section)?;
                if self_closing {
                    pending.push(Pending { decl, values: None });
                } else {
                    open_array = Some(OpenArray {
                        decl,
                        content_start: tag_end,
                    });
                }
            }
            "/DataArray" => {}
            "AppendedData" => {
                // Everything after the next '_' is raw binary: stop scanning
                // tags. All DataArray declarations precede the appended data
                // (both in Elmer's writer and in ours).
                let underscore = find_byte(bytes, tag_end, b'_').ok_or_else(|| {
                    ctx.err("<AppendedData> without the '_' data marker".to_owned())
                })?;
                appended_start = Some(underscore + 1);
                break;
            }
            // Unknown tags are tolerated: we control the producers, but other
            // meta-information may appear.
            _ => {}
        }
    }

    let n_points =
        n_points.ok_or_else(|| ctx.err("no <Piece NumberOfPoints=...> found".to_owned()))?;
    let n_cells = n_cells.unwrap_or(0);

    // Phase B: decode appended payloads in declaration order.
    let mut points = Vec::new();
    let mut point_fields: Vec<(String, Vec<f64>)> = Vec::new();
    for item in pending {
        let values = match item.values {
            Some(values) => values,
            None => {
                let offset = match item.decl.format {
                    PayloadFormat::Appended { offset } => offset,
                    _ => unreachable!("pending values are filled for all inline arrays"),
                };
                let start = appended_start.ok_or_else(|| {
                    ctx.err(format!(
                        "DataArray '{}': appended payload but the file has no <AppendedData>",
                        item.decl.name
                    ))
                })?;
                decode_appended(&ctx, &item.decl, start + offset, bytes)?
            }
        };
        if item.decl.name == "Points" {
            points = values;
        } else if item.decl.in_point_data {
            point_fields.push((item.decl.name, values));
        }
        // CellData / Cells arrays: skipped by design.
    }

    // Length sanity against the declared counts.
    if points.len() % 3 != 0 {
        return Err(ctx.err(format!(
            "the Points array has {} values, not a multiple of 3",
            points.len()
        )));
    }
    if !points.is_empty() && points.len() != 3 * n_points {
        return Err(ctx.err(format!(
            "the Points array has {} values but NumberOfPoints is {n_points}",
            points.len()
        )));
    }
    for (name, data) in &point_fields {
        if !data.is_empty() && data.len() % n_points != 0 {
            return Err(ctx.err(format!(
                "PointData '{name}' has {} values, which is not a whole number of values per point ({n_points} points)",
                data.len()
            )));
        }
    }

    Ok(VtuData {
        n_points,
        n_cells,
        points,
        point_fields,
    })
}

/// Rejects a `<VTKFile>` header that does not declare little-endian data.
///
/// The VTK file-format spec defaults to little-endian when `byte_order` is
/// absent. Every binary payload below is decoded little-endian, so a
/// `BigEndian` file would silently decode as garbage — reject it up front
/// instead (we control the producers: Elmer's `VtuOutputSolver.F90` and
/// fema-post's writer both emit `byte_order="LittleEndian"`).
fn check_byte_order(ctx: &Ctx<'_>, attrs: &str) -> Result<(), ElmerError> {
    match parse_attr(attrs, "byte_order").as_deref() {
        None | Some("LittleEndian") => Ok(()),
        Some("BigEndian") => Err(ctx.err(
            "declares byte_order=\"BigEndian\", but the reader only decodes \
             little-endian VTU files"
                .to_owned(),
        )),
        Some(other) => Err(ctx.err(format!(
            "declares unsupported byte_order=\"{other}\" (expected \
             LittleEndian or BigEndian)"
        ))),
    }
}

/// XML section a `DataArray` was declared in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Section {
    None,
    PointData,
    CellData,
    Points,
    Cells,
}

/// A `DataArray` whose text payload is still being scanned.
struct OpenArray {
    decl: Decl,
    /// Byte offset just after the open tag's `>`.
    content_start: usize,
}

/// Splits `tag` (already without the angle brackets) into element name,
/// attribute string and self-closing flag.
fn split_tag(tag: &str) -> (&str, &str, bool) {
    let (body, self_closing) = tag.strip_suffix('/').map_or((tag, false), |b| (b, true));
    let trimmed = body.trim();
    let name_end = trimmed
        .find(|c: char| c.is_ascii_whitespace())
        .unwrap_or(trimmed.len());
    let name = &trimmed[..name_end];
    let attrs = trimmed[name_end..].trim();
    (name, attrs, self_closing)
}

/// Reads an attribute value `key="..."` (double quotes are the only style VTK
/// writes; single-quoted values are tolerated).
fn parse_attr(attrs: &str, key: &str) -> Option<String> {
    let mut rest = attrs;
    while let Some(eq) = rest.find('=') {
        let name = rest[..eq].trim();
        let value_start = rest[eq + 1..].trim_start();
        let (value, tail) = if let Some(stripped) = value_start.strip_prefix('"') {
            let end = stripped.find('"')?;
            (stripped[..end].to_owned(), &stripped[end + 1..])
        } else if let Some(stripped) = value_start.strip_prefix('\'') {
            let end = stripped.find('\'')?;
            (stripped[..end].to_owned(), &stripped[end + 1..])
        } else {
            let end = value_start
                .find(|c: char| c.is_ascii_whitespace())
                .unwrap_or(value_start.len());
            (value_start[..end].to_owned(), &value_start[end..])
        };
        if name.eq_ignore_ascii_case(key) {
            return Some(value);
        }
        rest = tail;
    }
    None
}

/// Reads an integer attribute; `Ok(None)` when the attribute is absent.
fn parse_usize_attr(
    ctx: &Ctx<'_>,
    attrs: &str,
    key: &str,
    what: &str,
) -> Result<Option<usize>, ElmerError> {
    let Some(value) = parse_attr(attrs, key) else {
        return Ok(None);
    };
    value.parse::<usize>().map(Some).map_err(|e| {
        ctx.err(format!(
            "{what}: attribute '{key}' = \"{value}\" is not an integer: {e}"
        ))
    })
}

/// Collects the declaration of one `<DataArray ...>` open tag.
fn parse_data_array(ctx: &Ctx<'_>, attrs: &str, section: Section) -> Result<Decl, ElmerError> {
    let what = "<DataArray>";
    let Some(type_attr) = parse_attr(attrs, "type") else {
        return Err(ctx.err(format!("{what} is missing the 'type' attribute")));
    };
    let Some(name) = parse_attr(attrs, "Name") else {
        return Err(ctx.err(format!("{what} is missing the 'Name' attribute")));
    };
    let Some(kind) = VtkType::parse(&type_attr) else {
        return Err(ctx.err(format!(
            "{what} '{name}' has an unsupported type \"{type_attr}\""
        )));
    };
    let format = match parse_attr(attrs, "format") {
        Some(f) => match f.as_str() {
            "ascii" => PayloadFormat::Ascii,
            "binary" => PayloadFormat::Base64,
            "appended" => {
                let offset = parse_usize_attr(ctx, attrs, "offset", what)?.ok_or_else(|| {
                    ctx.err(format!("{what} '{name}': appended arrays need an 'offset'"))
                })?;
                PayloadFormat::Appended { offset }
            }
            other => {
                return Err(ctx.err(format!(
                    "{what} '{name}' uses an unsupported format \"{other}\""
                )));
            }
        },
        None => {
            return Err(ctx.err(format!("{what} '{name}' is missing the 'format' attribute")));
        }
    };
    Ok(Decl {
        name,
        kind,
        format,
        in_point_data: section == Section::PointData,
    })
}

/// Decodes a whitespace-separated ASCII payload (values parse as `f64` for
/// every declared type; integer values are exact).
fn parse_ascii(decl: &Decl, text: &str, ctx: &Ctx<'_>) -> Result<Vec<f64>, ElmerError> {
    text.split_ascii_whitespace()
        .map(|token| {
            token.parse::<f64>().map_err(|e| {
                ctx.err(format!(
                    "DataArray '{}': \"{token}\" is not a number: {e}",
                    decl.name
                ))
            })
        })
        .collect()
}

/// Decodes an inline base64 payload: `UInt32 LE byte count ++ LE data`.
fn decode_base64(decl: &Decl, text: &str, ctx: &Ctx<'_>) -> Result<Vec<f64>, ElmerError> {
    let compact: String = text.chars().filter(|c| !c.is_ascii_whitespace()).collect();
    let decoded = BASE64_STANDARD
        .decode(compact.as_bytes())
        .map_err(|e| ctx.err(format!("DataArray '{}': invalid base64: {e}", decl.name)))?;
    let payload = block_payload(&decoded).ok_or_else(|| {
        ctx.err(format!(
            "DataArray '{}': base64 block is too short for its count header",
            decl.name
        ))
    })?;
    decode_values(ctx, decl, payload)
}

/// Slices the `UInt32 LE byte count ++ data` block layout, skipping the
/// header.
///
/// An 8-byte (`UInt64`) header is tolerated too: Elmer built with 8-byte
/// default integers writes a wider count.
fn block_payload(block: &[u8]) -> Option<&[u8]> {
    if block.len() < 4 {
        return None;
    }
    let count32 = u32::from_le_bytes([block[0], block[1], block[2], block[3]]) as usize;
    if block.len() == 4 + count32 {
        return Some(&block[4..]);
    }
    if block.len() >= 8 {
        let count64 = u64::from_le_bytes([
            block[0], block[1], block[2], block[3], block[4], block[5], block[6], block[7],
        ]) as usize;
        if block.len() == 8 + count64 {
            return Some(&block[8..]);
        }
    }
    None
}

/// Decodes the appended payload block that starts at byte `at`:
/// `UInt32 LE byte count ++ LE data`.
fn decode_appended(
    ctx: &Ctx<'_>,
    decl: &Decl,
    at: usize,
    bytes: &[u8],
) -> Result<Vec<f64>, ElmerError> {
    if at + 4 > bytes.len() {
        return Err(ctx.err(format!(
            "DataArray '{}': appended block at byte {at} is beyond the end of the file",
            decl.name
        )));
    }
    let count =
        u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]) as usize;
    let data_start = at + 4;
    let data_end = data_start.checked_add(count).ok_or_else(|| {
        ctx.err(format!(
            "DataArray '{}': appended block size overflows",
            decl.name
        ))
    })?;
    if data_end > bytes.len() {
        return Err(ctx.err(format!(
            "DataArray '{}': appended block claims {count} bytes but only {} are available",
            decl.name,
            bytes.len() - data_start
        )));
    }
    decode_values(ctx, decl, &bytes[data_start..data_end])
}

/// Converts raw little-endian values of `decl.kind` into `f64`s.
fn decode_values(ctx: &Ctx<'_>, decl: &Decl, data: &[u8]) -> Result<Vec<f64>, ElmerError> {
    let width = decl.kind.width();
    if !data.len().is_multiple_of(width) {
        return Err(ctx.err(format!(
            "DataArray '{}': {} bytes is not a whole number of {width}-byte values",
            decl.name,
            data.len()
        )));
    }
    let values: Vec<f64> = data
        .chunks_exact(width)
        .map(|c| {
            let mut full = [0u8; 8];
            full[..width].copy_from_slice(c);
            match decl.kind {
                VtkType::Float32 => f32::from_le_bytes([c[0], c[1], c[2], c[3]]) as f64,
                VtkType::Float64 => f64::from_le_bytes(full),
                VtkType::Int8 => i8::from_le_bytes([c[0]]) as f64,
                VtkType::Int16 => i16::from_le_bytes([c[0], c[1]]) as f64,
                VtkType::Int32 => i32::from_le_bytes([c[0], c[1], c[2], c[3]]) as f64,
                VtkType::Int64 => i64::from_le_bytes(full) as f64,
                VtkType::UInt8 => u8::from_le_bytes([c[0]]) as f64,
                VtkType::UInt16 => u16::from_le_bytes([c[0], c[1]]) as f64,
                VtkType::UInt32 => u32::from_le_bytes([c[0], c[1], c[2], c[3]]) as f64,
                VtkType::UInt64 => u64::from_le_bytes(full) as f64,
            }
        })
        .collect();
    Ok(values)
}

/// Index of the first occurrence of `needle` at or after `from`.
fn find_byte(haystack: &[u8], from: usize, needle: u8) -> Option<usize> {
    haystack
        .get(from..)?
        .iter()
        .position(|&b| b == needle)
        .map(|p| p + from)
}

/// Index of the first occurrence of byte pattern `needle` at or after `from`.
///
/// The searched regions are XML header text (tens of bytes per comment), so
/// the naive scan is more than fast enough.
fn find_subslice(haystack: &[u8], from: usize, needle: &[u8]) -> Option<usize> {
    haystack
        .get(from..)?
        .windows(needle.len())
        .position(|w| w == needle)
        .map(|p| p + from)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Committed fixture: a synthesized 27-node cube `.vtu` in Elmer's
    /// appended-raw output shape (see the fixture header comment). The
    /// temperature field is linear `300 + 10x + 20y + 30z`, so the mean is
    /// exactly 330.0 K over the 27 grid nodes.
    fn fixture_path() -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/elmer/box27_temperature.vtu")
    }

    /// Builds an appended-raw `.vtu` file in Elmer's layout (verified against
    /// `VtuOutputSolver.F90`): PointData fields, Points, then Cells; the
    /// declared `offset`s accumulate `4 + data_bytes` per array.
    fn build_appended_vtu(
        points: &[f64],
        fields: &[(&str, &[f64])],
        n_cells: usize,
        with_cell_data: bool,
    ) -> Vec<u8> {
        let mut xml = String::from(
            r#"<?xml version="1.0"?>
<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
"#,
        );
        xml.push_str(&format!(
            "    <Piece NumberOfPoints=\"{}\" NumberOfCells=\"{n_cells}\">\n",
            points.len() / 3
        ));
        let mut block = Vec::<u8>::new();
        let mut declare = |name: &str, values: &[f64], comps: Option<usize>, xml: &mut String| {
            let mut data = Vec::new();
            for v in values {
                data.extend_from_slice(&v.to_le_bytes());
            }
            let count = u32::try_from(data.len()).expect("test sizes fit u32");
            let offset = block.len();
            block.extend_from_slice(&count.to_le_bytes());
            block.extend_from_slice(&data);
            let comps_attr = comps
                .map(|c| format!(" NumberOfComponents=\"{c}\""))
                .unwrap_or_default();
            xml.push_str(&format!(
                "        <DataArray type=\"Float64\" Name=\"{name}\"{comps_attr} format=\"appended\" offset=\"{offset}\"/>\n"
            ));
        };

        if !fields.is_empty() {
            xml.push_str("      <PointData>\n");
            for (name, values) in fields {
                declare(name, values, None, &mut xml);
            }
            xml.push_str("      </PointData>\n");
        }
        if with_cell_data {
            xml.push_str("      <CellData>\n");
            let cell_values = vec![1.0f64; n_cells];
            declare("cell_scalar", &cell_values, None, &mut xml);
            xml.push_str("      </CellData>\n");
        }
        xml.push_str("      <Points>\n");
        declare("Points", points, Some(3), &mut xml);
        xml.push_str("      </Points>\n      <Cells>\n");
        let conn: Vec<f64> = (0..4 * n_cells as u32).map(f64::from).collect();
        let offsets: Vec<f64> = (1..=n_cells as u32).map(|c| f64::from(4 * c)).collect();
        let types: Vec<f64> = vec![10.0; n_cells];
        declare("connectivity", &conn, None, &mut xml);
        declare("offsets", &offsets, None, &mut xml);
        declare("types", &types, None, &mut xml);
        xml.push_str("      </Cells>\n    </Piece>\n    <AppendedData encoding=\"raw\">\n_");
        let mut bytes = xml.into_bytes();
        bytes.extend_from_slice(&block);
        bytes.extend_from_slice(b"\n  </AppendedData>\n</UnstructuredGrid>\n</VTKFile>\n");
        bytes
    }

    #[test]
    fn committed_fixture_parses_with_known_mean() {
        let data = read_vtu(&fixture_path()).expect("fixture parses");
        assert_eq!(data.n_points, 27);
        assert_eq!(data.n_cells, 1);
        assert_eq!(data.points.len(), 81);
        let temp = data.scalar_field("temperature").expect("temperature field");
        assert_eq!(temp.len(), 27);
        let mean = temp.iter().sum::<f64>() / temp.len() as f64;
        // Tolerance: the fixture values are exact binary fractions and the
        // sum 8910 / 27 is exactly representable.
        approx::assert_relative_eq!(mean, 330.0, epsilon = 1e-12);
    }

    #[test]
    fn appended_vtu_with_cell_data_parses() {
        let points: Vec<f64> = (0..6).map(f64::from).collect(); // 2 points
        let temp = vec![300.0, 350.0];
        let bytes = build_appended_vtu(&points, &[("Temperature", &temp)], 1, true);
        let data = parse_vtu(Path::new("test.vtu"), &bytes).expect("parses");
        assert_eq!(data.n_points, 2);
        assert_eq!(data.n_cells, 1);
        assert_eq!(data.points, points);
        assert_eq!(data.scalar_field("temperature"), Some(&temp[..]));
        assert_eq!(data.scalar_field("TEMPERATURE"), Some(&temp[..]));
        assert_eq!(
            data.scalar_field("cell_scalar"),
            None,
            "cell data is skipped"
        );
    }

    #[test]
    fn base64_inline_vtu_parses() {
        // fema-post writer style: base64(UInt32 LE count ++ LE data).
        let points = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0];
        let temp = vec![100.0, 200.0];
        let encode = |values: &[f64]| {
            let mut block = Vec::new();
            block.extend_from_slice(&(8 * values.len() as u32).to_le_bytes());
            for v in values {
                block.extend_from_slice(&v.to_le_bytes());
            }
            BASE64_STANDARD.encode(&block)
        };
        let xml = format!(
            r#"<VTKFile type="UnstructuredGrid" byte_order="LittleEndian" header_type="UInt32">
  <UnstructuredGrid>
    <Piece NumberOfPoints="2" NumberOfCells="0">
      <PointData>
        <DataArray type="Float64" Name="Temperature" format="binary">{}</DataArray>
      </PointData>
      <Points>
        <DataArray type="Float64" Name="Points" NumberOfComponents="3" format="binary">{}</DataArray>
      </Points>
    </Piece>
  </UnstructuredGrid>
</VTKFile>"#,
            encode(&temp),
            encode(&points)
        );
        let data = parse_vtu(Path::new("b64.vtu"), xml.as_bytes()).expect("parses");
        assert_eq!(data.n_points, 2);
        assert_eq!(data.points, points);
        assert_eq!(data.scalar_field("Temperature"), Some(&temp[..]));
    }

    #[test]
    fn ascii_vtu_parses() {
        let xml = r#"<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian">
  <UnstructuredGrid>
    <Piece NumberOfPoints="3" NumberOfCells="1">
      <PointData>
        <DataArray type="Float64" Name="Temperature" format="ascii">
          293.15 300.5 310.25
        </DataArray>
      </PointData>
      <Points>
        <DataArray type="Float64" Name="Points" NumberOfComponents="3" format="ascii">
          0 0 0
          1 0 0
          0 1 0
        </DataArray>
      </Points>
      <Cells>
        <DataArray type="Int32" Name="connectivity" format="ascii">0 1 2 0</DataArray>
        <DataArray type="Int32" Name="offsets" format="ascii">4</DataArray>
        <DataArray type="Int32" Name="types" format="ascii">10</DataArray>
      </Cells>
    </Piece>
  </UnstructuredGrid>
</VTKFile>"#;
        let data = parse_vtu(Path::new("ascii.vtu"), xml.as_bytes()).expect("parses");
        assert_eq!(data.n_points, 3);
        assert_eq!(data.n_cells, 1);
        assert_eq!(
            data.scalar_field("temperature"),
            Some(&[293.15, 300.5, 310.25][..])
        );
        assert_eq!(
            data.points,
            vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        );
    }

    #[test]
    fn big_endian_header_is_rejected_cleanly() {
        // Header-declared BigEndian: without the check the little-endian
        // decode would silently produce garbage values.
        let xml = r#"<VTKFile type="UnstructuredGrid" version="0.1" byte_order="BigEndian">
  <UnstructuredGrid>
    <Piece NumberOfPoints="2" NumberOfCells="0">
      <PointData>
        <DataArray type="Float64" Name="Temperature" format="ascii">300 350</DataArray>
      </PointData>
    </Piece>
  </UnstructuredGrid>
</VTKFile>"#;
        let err = parse_vtu(Path::new("be.vtu"), xml.as_bytes()).expect_err("BigEndian header");
        assert!(matches!(err, ElmerError::VtuParse { .. }), "{err}");
        // The error names the offending file and the attribute.
        assert!(err.to_string().contains("be.vtu"), "{err}");
        assert!(err.to_string().contains("BigEndian"), "{err}");

        // An out-of-spec byte_order value is rejected too.
        let xml = xml.replace("BigEndian", "MiddleEndian");
        let err =
            parse_vtu(Path::new("me.vtu"), xml.as_bytes()).expect_err("out-of-spec byte_order");
        assert!(err.to_string().contains("MiddleEndian"), "{err}");

        // The spec default: an absent byte_order attribute parses.
        let xml = r#"<VTKFile type="UnstructuredGrid">
  <UnstructuredGrid>
    <Piece NumberOfPoints="1" NumberOfCells="0">
      <PointData>
        <DataArray type="Float64" Name="Temperature" format="ascii">300</DataArray>
      </PointData>
    </Piece>
  </UnstructuredGrid>
</VTKFile>"#;
        let data = parse_vtu(Path::new("default.vtu"), xml.as_bytes()).expect("default is LE");
        assert_eq!(data.scalar_field("temperature"), Some(&[300.0][..]));
    }

    #[test]
    fn malformed_vtu_errors_cleanly() {
        let points: Vec<f64> = vec![0.0; 9];
        let temp = vec![1.0; 3];

        // Missing Piece.
        let bytes =
            b"<VTKFile type=\"UnstructuredGrid\"><UnstructuredGrid></UnstructuredGrid></VTKFile>";
        let err = parse_vtu(Path::new("x.vtu"), bytes).expect_err("no Piece");
        assert!(matches!(err, ElmerError::VtuParse { .. }), "{err}");
        assert!(err.to_string().contains("no <Piece"), "{err}");

        // Truncated appended data (cut well into the raw block): the first
        // block that no longer fits is reported.
        let bytes = build_appended_vtu(&points, &[("Temperature", &temp)], 1, false);
        let err = parse_vtu(Path::new("x.vtu"), &bytes[..bytes.len() - 80]).expect_err("truncated");
        assert!(
            err.to_string().contains("appended block")
                || err.to_string().contains("beyond the end"),
            "{err}"
        );

        // No temperature field: parses fine, lookup misses.
        let bytes = build_appended_vtu(&points, &[], 1, false);
        let data = parse_vtu(Path::new("x.vtu"), &bytes).expect("parses without fields");
        assert_eq!(data.scalar_field("temperature"), None);

        // Wrong Points length vs NumberOfPoints.
        let xml = r#"<Piece NumberOfPoints="4" NumberOfCells="0">
          <Points><DataArray type="Float64" Name="Points" NumberOfComponents="3" format="ascii">0 0 0 1 0 0 0 1 0</DataArray></Points>
        </Piece>"#;
        let err = parse_vtu(Path::new("x.vtu"), xml.as_bytes()).expect_err("3 vs 4 points");
        assert!(err.to_string().contains("NumberOfPoints is 4"), "{err}");

        // Unknown type.
        let xml = r#"<Piece NumberOfPoints="1" NumberOfCells="0">
          <PointData><DataArray type="Complex128" Name="T" format="ascii">0</DataArray></PointData>
        </Piece>"#;
        let err = parse_vtu(Path::new("x.vtu"), xml.as_bytes()).expect_err("bad type");
        assert!(err.to_string().contains("Complex128"), "{err}");

        // Unknown format.
        let xml = r#"<Piece NumberOfPoints="1" NumberOfCells="0">
          <PointData><DataArray type="Float64" Name="T" format="sidecar">0</DataArray></PointData>
        </Piece>"#;
        let err = parse_vtu(Path::new("x.vtu"), xml.as_bytes()).expect_err("bad format");
        assert!(err.to_string().contains("sidecar"), "{err}");

        // Invalid base64 payload.
        let xml = r#"<Piece NumberOfPoints="1" NumberOfCells="0">
          <PointData><DataArray type="Float64" Name="T" format="binary">%%%!</DataArray></PointData>
        </Piece>"#;
        let err = parse_vtu(Path::new("x.vtu"), xml.as_bytes()).expect_err("bad base64");
        assert!(err.to_string().contains("base64"), "{err}");
    }
}
