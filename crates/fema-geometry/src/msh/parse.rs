//! MSH 4.1 ASCII parser — task M1-20 (contracts §8.1).
//!
//! Parses the `$MeshFormat`, `$PhysicalNames`, `$Entities`, `$Nodes` and
//! `$Elements` sections; any other `$Section … $EndSection` is skipped with a
//! warning, as are element blocks with types outside the supported set
//! (contracts §8.1). Syntax errors carry the 1-based line of the offending
//! token (`MshError::Syntax`).

use std::collections::HashMap;
use std::path::Path;
use std::str::FromStr;

use fema_core::ids::Vec3;
use tracing::warn;

use super::{MshElementBlock, MshEntities, MshError, MshFile, is_supported, nodes_per_element};

/// Reads and parses an MSH 4.1 ASCII file from `path`.
///
/// The raw bytes are inspected before they are decoded, so a binary MSH file
/// is reported as [`MshError::BinaryNotSupported`] instead of an I/O or UTF-8
/// error. Every parse error carries the path of the file it came from
/// ([`MshError::InFile`]).
///
/// # Errors
/// [`MshError::Io`] if the file cannot be read, [`MshError::BinaryNotSupported`]
/// for binary files, [`MshError::NotUtf8`] for non-text files, plus whatever
/// [`parse_msh`] reports (with the path attached).
pub fn read_msh(path: &Path) -> Result<MshFile, MshError> {
    let bytes = std::fs::read(path).map_err(|source| MshError::Io {
        path: path.to_owned(),
        source,
    })?;

    // Binary MSH files are not valid UTF-8, so the header must be inspected
    // before decoding: the user deserves the dedicated diagnostic.
    if mesh_format_file_type(&bytes) == Some(1) {
        return Err(MshError::BinaryNotSupported);
    }

    let text = String::from_utf8(bytes).map_err(|_| MshError::NotUtf8 {
        path: path.to_owned(),
    })?;
    parse_msh(&text).map_err(|source| match source {
        // Already unambiguous on its own; keep the variant recognisable.
        MshError::BinaryNotSupported => source,
        other => MshError::InFile {
            path: path.to_owned(),
            source: Box::new(other),
        },
    })
}

/// Reads the MSH file type from the `$MeshFormat` header of `bytes`.
///
/// Both the ASCII header (the section name followed by a line
/// `version file-type data-size`) and the MSH 4.1 binary preamble (which
/// stores the section name as raw bytes) are recognised. `None` means the
/// header could not be found or understood.
fn mesh_format_file_type(bytes: &[u8]) -> Option<i32> {
    binary_header_file_type(bytes).or_else(|| ascii_header_file_type(bytes))
}

/// Reads the file type from the MSH 4.1 binary preamble.
///
/// The preamble is `int one; int numTags; char tag[numTags]; int fileType;`,
/// all little-endian; the section name is stored as plain characters.
fn binary_header_file_type(bytes: &[u8]) -> Option<i32> {
    const TAG: &[u8] = b"$MeshFormat";
    let header_len = 4 + 4 + TAG.len() + 4;
    if bytes.len() < header_len {
        return None;
    }
    if u32::from_le_bytes(bytes[0..4].try_into().ok()?) != 1 {
        return None;
    }
    let num_tags = u32::from_le_bytes(bytes[4..8].try_into().ok()?) as usize;
    if num_tags != TAG.len() || &bytes[8..8 + TAG.len()] != TAG {
        return None;
    }
    let offset = 8 + TAG.len();
    Some(i32::from_le_bytes(
        bytes[offset..offset + 4].try_into().ok()?,
    ))
}

/// Reads the file type from an ASCII `$MeshFormat` header.
///
/// Only the head of the file is inspected; the section name is searched for
/// and the line after it holds `version file-type data-size`.
fn ascii_header_file_type(bytes: &[u8]) -> Option<i32> {
    const TAG: &[u8] = b"$MeshFormat";
    let head = &bytes[..bytes.len().min(4096)];
    let start = find_subslice(head, TAG)? + TAG.len();
    let mut cursor = start;
    while cursor < head.len() && head[cursor] != b'\n' {
        cursor += 1;
    }
    if cursor >= head.len() {
        return None;
    }
    cursor += 1;
    let line_end = head[cursor..]
        .iter()
        .position(|&byte| byte == b'\n')
        .map_or(head.len(), |offset| cursor + offset);
    let line = std::str::from_utf8(&head[cursor..line_end]).ok()?;
    let mut tokens = line.split_ascii_whitespace();
    let _version = tokens.next()?;
    tokens.next()?.parse::<i32>().ok()
}

/// Returns the index of the first occurrence of `needle` in `haystack`.
fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || haystack.len() < needle.len() {
        return None;
    }
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

/// Parses the MSH 4.1 ASCII subset described in contracts §8.1 from `text`.
///
/// Node tags are mapped to 0-based indices through a side table, so sparse
/// tag spaces are fine. Tet10 blocks keep the Gmsh node order (contracts
/// §2.1); binary files or other versions are rejected with clear errors.
///
/// A file must start with `$MeshFormat` and must contain at least one of the
/// `$Nodes` and `$Elements` sections; an empty file is an error, not an empty
/// [`MshFile`].
///
/// # Errors
/// [`MshError`] on malformed input: syntax errors carry the line, binary /
/// foreign versions have dedicated variants, elements referencing unknown
/// node tags or of unknown types name both.
pub fn parse_msh(text: &str) -> Result<MshFile, MshError> {
    let mut cursor = Cursor::new(text);
    let mut file = MshFile::default();
    let mut node_tags: HashMap<u64, usize> = HashMap::new();
    let mut format_seen = false;
    let mut nodes_seen = false;
    let mut elements_seen = false;

    while let Some((token, line)) = cursor.next() {
        if !token.starts_with('$') {
            return Err(MshError::Syntax {
                line,
                msg: format!("expected a '$Section …' header, found '{token}'"),
            });
        }
        match token {
            "$MeshFormat" => {
                parse_mesh_format(&mut cursor)?;
                format_seen = true;
            }
            _ if !format_seen => {
                return Err(MshError::Syntax {
                    line,
                    msg: format!("the first section must be $MeshFormat, found '{token}'"),
                });
            }
            "$PhysicalNames" => parse_physical_names(&mut cursor, &mut file)?,
            "$Entities" => parse_entities(&mut cursor, &mut file)?,
            "$Nodes" => {
                parse_nodes(&mut cursor, &mut file, &mut node_tags)?;
                nodes_seen = true;
            }
            "$Elements" => {
                parse_elements(&mut cursor, &mut file, &node_tags)?;
                elements_seen = true;
            }
            section => skip_section(&mut cursor, section, line)?,
        }
    }

    if !format_seen {
        return Err(MshError::Syntax {
            line: cursor.line_no.max(1),
            msg: "the file has no $MeshFormat section".to_owned(),
        });
    }
    if !nodes_seen && !elements_seen {
        return Err(MshError::Syntax {
            line: cursor.line_no.max(1),
            msg: "the file has neither a $Nodes nor an $Elements section".to_owned(),
        });
    }

    Ok(file)
}

/// Token cursor over the file text that remembers the line of every token.
struct Cursor<'a> {
    lines: std::str::Lines<'a>,
    line_no: usize,
    current: Option<std::str::SplitAsciiWhitespace<'a>>,
}

impl<'a> Cursor<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            lines: text.lines(),
            line_no: 0,
            current: None,
        }
    }

    /// Advances to the next token, returning it with its (1-based) line.
    fn next(&mut self) -> Option<(&'a str, usize)> {
        loop {
            if let Some(token) = self.current.as_mut().and_then(|tokens| tokens.next()) {
                return Some((token, self.line_no));
            }
            self.current = None;
            let line = self.lines.next()?;
            self.line_no += 1;
            self.current = Some(line.split_ascii_whitespace());
        }
    }

    /// Next token or an end-of-file error naming `what` was expected.
    fn expect(&mut self, what: &str) -> Result<(&'a str, usize), MshError> {
        match self.next() {
            Some(token) => Ok(token),
            None => Err(MshError::Syntax {
                line: self.line_no.max(1),
                msg: format!("unexpected end of file, expected {what}"),
            }),
        }
    }
}

/// Parses one number, reporting `line` and `what` on failure.
fn parse_num<T>(token: &str, line: usize, what: &str) -> Result<T, MshError>
where
    T: FromStr,
    T::Err: std::fmt::Display,
{
    token.parse().map_err(|err| MshError::Syntax {
        line,
        msg: format!("expected {what}, found '{token}' ({err})"),
    })
}

/// Reads the next token as a number, naming `what` in any error.
fn read_num<T>(cursor: &mut Cursor, what: &str) -> Result<T, MshError>
where
    T: FromStr,
    T::Err: std::fmt::Display,
{
    let (token, line) = cursor.expect(what)?;
    parse_num(token, line, what)
}

/// Consumes the next token as a number and discards it.
fn read_discard<T>(cursor: &mut Cursor, what: &str) -> Result<T, MshError>
where
    T: FromStr,
    T::Err: std::fmt::Display,
{
    read_num(cursor, what)
}

/// Expects the `$End<Section>` token that closes `section` (e.g. `"$Nodes"`).
fn expect_end(cursor: &mut Cursor, section: &str) -> Result<(), MshError> {
    let end = format!("$End{}", &section[1..]);
    let (token, line) = cursor.expect(&format!("'{end}'"))?;
    if token == end {
        Ok(())
    } else {
        Err(MshError::Syntax {
            line,
            msg: format!("expected '{end}', found '{token}'"),
        })
    }
}

/// Skips an unknown `$Section … $EndSection` after a warning.
fn skip_section(cursor: &mut Cursor, section: &str, line: usize) -> Result<(), MshError> {
    let end = format!("$End{}", &section[1..]);
    warn!(section, "skipping unsupported MSH section");
    while let Some((token, _)) = cursor.next() {
        if token == end {
            return Ok(());
        }
    }
    Err(MshError::Syntax {
        line,
        msg: format!("missing '{end}' for section '{section}'"),
    })
}

/// Parses `$MeshFormat`: version `4.1`, file-type 0 (ASCII), data-size 8.
fn parse_mesh_format(cursor: &mut Cursor) -> Result<(), MshError> {
    let (version_token, line) = cursor.expect("the MSH version")?;
    let version = parse_num::<f64>(version_token, line, "the MSH version")?;
    if version != 4.1 {
        return Err(MshError::UnsupportedVersion {
            version: version_token.to_owned(),
        });
    }
    let file_type = read_num::<i32>(cursor, "the MSH file-type")?;
    if file_type == 1 {
        return Err(MshError::BinaryNotSupported);
    }
    if file_type != 0 {
        return Err(MshError::Syntax {
            line,
            msg: format!("MSH file-type must be 0 (ASCII), found {file_type}"),
        });
    }
    let data_size = read_num::<i32>(cursor, "the MSH data-size")?;
    if data_size != 8 {
        return Err(MshError::Syntax {
            line,
            msg: format!("MSH data-size must be 8, found {data_size}"),
        });
    }
    expect_end(cursor, "$MeshFormat")
}

/// Parses the optional `$PhysicalNames` section; names may contain spaces
/// (quoted).
fn parse_physical_names(cursor: &mut Cursor, file: &mut MshFile) -> Result<(), MshError> {
    let count = read_num::<u64>(cursor, "the number of physical names")?;
    for _ in 0..count {
        let dim = read_num::<u8>(cursor, "the physical dimension")?;
        let tag = read_num::<i32>(cursor, "the physical tag")?;
        let name = parse_quoted(cursor)?;
        file.physical_names.push((dim, tag, name));
    }
    expect_end(cursor, "$PhysicalNames")
}

/// Parses a quoted name that may span spaces into a `String` without quotes.
fn parse_quoted(cursor: &mut Cursor) -> Result<String, MshError> {
    let (token, line) = cursor.expect("a quoted name")?;
    if !token.starts_with('"') {
        return Err(MshError::Syntax {
            line,
            msg: format!("expected a quoted name, found '{token}'"),
        });
    }
    let mut text = token.to_owned();
    while !(text.len() > 1 && text.ends_with('"')) {
        let (token, _line) = cursor.expect("the closing quote of a name")?;
        text.push(' ');
        text.push_str(token);
    }
    Ok(text[1..text.len() - 1].to_owned())
}

/// Parses the optional `$Entities` section into `file.entities`.
///
/// Point lines are `tag x y z numPhysTags [physTags]`; curve/surface/volume
/// lines additionally carry a (min, max) bounding box and the bounding tags of
/// the next lower dimension (possibly negative for orientation).
fn parse_entities(cursor: &mut Cursor, file: &mut MshFile) -> Result<(), MshError> {
    let num_points = read_num::<u64>(cursor, "the number of point entities")?;
    let num_curves = read_num::<u64>(cursor, "the number of curve entities")?;
    let num_surfaces = read_num::<u64>(cursor, "the number of surface entities")?;
    let num_volumes = read_num::<u64>(cursor, "the number of volume entities")?;
    let mut entities = MshEntities::default();

    for _ in 0..num_points {
        let tag = read_num::<i32>(cursor, "the point entity tag")?;
        let position: Vec3 = [
            read_num::<f64>(cursor, "the point x coordinate")?,
            read_num::<f64>(cursor, "the point y coordinate")?,
            read_num::<f64>(cursor, "the point z coordinate")?,
        ];
        skip_physical_tags(cursor)?;
        entities.points.push((tag, position));
    }
    for _ in 0..num_curves {
        let tag = read_num::<i32>(cursor, "the curve entity tag")?;
        read_bbox(cursor)?;
        skip_physical_tags(cursor)?;
        let bounds = read_tags(cursor, "curve bounding point tags")?;
        entities.curves.push((tag, bounds));
    }
    for _ in 0..num_surfaces {
        let tag = read_num::<i32>(cursor, "the surface entity tag")?;
        read_bbox(cursor)?;
        skip_physical_tags(cursor)?;
        let bounds = read_tags(cursor, "surface bounding curve tags")?;
        entities.surfaces.push((tag, bounds));
    }
    for _ in 0..num_volumes {
        let tag = read_num::<i32>(cursor, "the volume entity tag")?;
        read_bbox(cursor)?;
        skip_physical_tags(cursor)?;
        let bounds = read_tags(cursor, "volume bounding surface tags")?;
        entities.volumes.push((tag, bounds));
    }

    file.entities = entities;
    expect_end(cursor, "$Entities")
}

/// Reads (and drops) the six bounding-box numbers of an entity line.
fn read_bbox(cursor: &mut Cursor) -> Result<(), MshError> {
    for axis in 0..6 {
        read_discard::<f64>(cursor, &format!("bounding box number {axis}"))?;
    }
    Ok(())
}

/// Reads (and drops) `numPhysicalTags` physical tags.
fn skip_physical_tags(cursor: &mut Cursor) -> Result<(), MshError> {
    let count = read_num::<u64>(cursor, "the number of physical tags")?;
    for _ in 0..count {
        read_discard::<i32>(cursor, "a physical tag")?;
    }
    Ok(())
}

/// Reads `numTags` tags into a `Vec<i32>`.
fn read_tags(cursor: &mut Cursor, what: &str) -> Result<Vec<i32>, MshError> {
    let count = read_num::<u64>(cursor, &format!("the number of {what}"))?;
    let mut tags = Vec::with_capacity(count.min(1024) as usize);
    for _ in 0..count {
        tags.push(read_num::<i32>(cursor, what)?);
    }
    Ok(tags)
}

/// Parses the `$Nodes` section: tag → 0-based index per node plus coordinates.
///
/// Parametric coordinates are skipped: MSH 4.1 writes `dim` extra coordinates
/// per node when `parametric = 1`, and none at all for a point entity
/// (`dim = 0`). Node tags may appear in any order and gaps are allowed.
fn parse_nodes(
    cursor: &mut Cursor,
    file: &mut MshFile,
    node_tags: &mut HashMap<u64, usize>,
) -> Result<(), MshError> {
    let num_blocks = read_num::<u64>(cursor, "the number of node blocks")?;
    let num_nodes = read_num::<u64>(cursor, "the number of nodes")?;
    read_discard::<u64>(cursor, "the minimum node tag")?;
    read_discard::<u64>(cursor, "the maximum node tag")?;
    let start = file.nodes.len();
    let mut added: u64 = 0;

    for _ in 0..num_blocks {
        let dim = read_num::<u8>(cursor, "the entity dimension of a node block")?;
        if dim > 3 {
            return Err(MshError::Syntax {
                line: cursor.line_no,
                msg: format!("node block entity dimension must be 0..=3, found {dim}"),
            });
        }
        let _entity_tag = read_num::<i32>(cursor, "the entity tag of a node block")?;
        let parametric = read_num::<u8>(cursor, "the parametric flag of a node block")?;
        if parametric > 1 {
            return Err(MshError::Syntax {
                line: cursor.line_no,
                msg: format!("node block parametric flag must be 0 or 1, found {parametric}"),
            });
        }
        let extras: u64 = if parametric == 1 {
            // MSH 4.1: `dim` extra coordinates per node, none for dim 0.
            u64::from(dim)
        } else {
            0
        };
        let count = read_num::<u64>(cursor, "the number of nodes in a block")?;

        let mut block_tags = Vec::with_capacity(count.min(1024) as usize);
        for _ in 0..count {
            let tag = read_num::<u64>(cursor, "a node tag")?;
            block_tags.push(tag);
        }
        for tag in block_tags {
            let position: Vec3 = [
                read_num::<f64>(cursor, "the node x coordinate")?,
                read_num::<f64>(cursor, "the node y coordinate")?,
                read_num::<f64>(cursor, "the node z coordinate")?,
            ];
            for extra in 0..extras {
                read_discard::<f64>(cursor, &format!("parametric coordinate {extra}"))?;
            }
            let index = file.nodes.len();
            match node_tags.entry(tag) {
                std::collections::hash_map::Entry::Occupied(_) => {
                    return Err(MshError::Syntax {
                        line: cursor.line_no,
                        msg: format!("duplicate node tag {tag}"),
                    });
                }
                std::collections::hash_map::Entry::Vacant(slot) => {
                    slot.insert(index);
                }
            }
            file.nodes.push(position);
            file.node_tags.push(tag);
            added += 1;
        }
    }

    if added != num_nodes || file.nodes.len() - start != added as usize {
        return Err(MshError::Syntax {
            line: cursor.line_no,
            msg: format!("$Nodes declared {num_nodes} nodes but {added} were found"),
        });
    }
    expect_end(cursor, "$Nodes")
}

/// Parses the `$Elements` section into supported blocks (contracts §8.1).
///
/// Every block's data is consumed; blocks whose Gmsh element type is not
/// stored are skipped with a `warn!`. Element tags are kept per block.
fn parse_elements(
    cursor: &mut Cursor,
    file: &mut MshFile,
    node_tags: &HashMap<u64, usize>,
) -> Result<(), MshError> {
    let num_blocks = read_num::<u64>(cursor, "the number of element blocks")?;
    let num_elements = read_num::<u64>(cursor, "the number of elements")?;
    read_discard::<u64>(cursor, "the minimum element tag")?;
    read_discard::<u64>(cursor, "the maximum element tag")?;
    let mut counted: u64 = 0;

    for _ in 0..num_blocks {
        let dim = read_num::<u8>(cursor, "the entity dimension of an element block")?;
        if dim > 3 {
            return Err(MshError::Syntax {
                line: cursor.line_no,
                msg: format!("element block entity dimension must be 0..=3, found {dim}"),
            });
        }
        let entity_tag = read_num::<i32>(cursor, "the entity tag of an element block")?;
        let (type_token, type_line) = cursor.expect("the element type of an element block")?;
        let element_type: u64 = parse_num(type_token, type_line, "the element type")?;
        let count = read_num::<u64>(cursor, "the number of elements in a block")?;
        // The accumulated count must not wrap around: a malformed file could
        // otherwise claim more elements than a `u64` can hold.
        counted = counted.checked_add(count).ok_or(MshError::Syntax {
            line: cursor.line_no,
            msg: "the element blocks claim more elements than a 64-bit counter can hold".to_owned(),
        })?;

        // Element types are `u32` in Gmsh; a larger id must not be truncated
        // into a valid one (4294967298 would alias to TRI3).
        let element_type_id =
            u32::try_from(element_type).map_err(|_| MshError::UnknownElementType {
                line: type_line,
                element_type,
            })?;

        let Some(nodes_per) = nodes_per_element(element_type_id) else {
            // Without the node count we cannot consume the block's rows.
            return Err(MshError::UnknownElementType {
                line: type_line,
                element_type,
            });
        };
        let supported = is_supported(element_type_id);
        if !supported {
            warn!(
                element_type,
                entity_dim = dim,
                entity_tag,
                "skipping MSH element block with unsupported Gmsh element type"
            );
        }

        let mut block = MshElementBlock {
            entity_dim: dim,
            entity_tag,
            element_type: element_type_id,
            element_tags: Vec::new(),
            connectivity: Vec::new(),
        };
        for _ in 0..count {
            let element_tag = read_num::<u64>(cursor, "an element tag")?;
            for _ in 0..nodes_per {
                let (token, line) = cursor.expect("a node tag")?;
                if supported {
                    let node_tag: u64 = parse_num(token, line, "a node tag")?;
                    let Some(&index) = node_tags.get(&node_tag) else {
                        return Err(MshError::UnknownNode {
                            line,
                            tag: node_tag,
                        });
                    };
                    block.connectivity.push(index);
                }
            }
            if supported {
                block.element_tags.push(element_tag);
            }
        }
        if supported {
            file.blocks.push(block);
        }
    }

    if counted != num_elements {
        return Err(MshError::Syntax {
            line: cursor.line_no,
            msg: format!("$Elements declared {num_elements} elements but {counted} were found"),
        });
    }
    expect_end(cursor, "$Elements")
}

#[cfg(test)]
mod tests {
    use fema_core::ids::Vec3;
    use fema_core::topology::GMSH_TET10_TO_FEMA;

    use super::{MshError, parse_msh};
    use crate::msh::element_type;

    /// A minimal one-block tet10 file (reference element coordinates).
    fn tet10_text() -> String {
        String::from("$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 10 1 10\n3 1 0 10\n")
            + &(1..=10).map(|t| format!("{t}\n")).collect::<String>()
            + "0 0 0\n1 0 0\n0 1 0\n0 0 1\n0.5 0 0\n0.5 0.5 0\n0 0.5 0\n0 0 0.5\n0.5 0 0.5\n0 0.5 0.5\n$EndNodes\n"
            + "$Elements\n1 1 1 1\n3 1 11 1\n1 1 2 3 4 5 6 7 8 9 10\n$EndElements\n"
    }

    #[test]
    fn tet10_keeps_gmsh_order() {
        let file = parse_msh(&tet10_text()).expect("a valid one-tet file");
        assert_eq!(file.nodes.len(), 10);
        assert_eq!(file.node_tags, (1..=10).collect::<Vec<_>>());
        assert_eq!(file.blocks.len(), 1);
        let block = &file.blocks[0];
        assert_eq!(block.element_type, element_type::TET10);
        // The file here uses ascending tags: Gmsh order is ours with 8/9
        // swapped; tapping indices 8 and 9 shows the parser preserves order.
        assert_eq!(&block.connectivity[..], &(0..10).collect::<Vec<_>>());
        assert_eq!(GMSH_TET10_TO_FEMA[8], 9);
    }

    #[test]
    fn binary_file_type_is_rejected() {
        let text = "$MeshFormat\n4.1 1 8\n$EndMeshFormat\n";
        let err = parse_msh(text).expect_err("binary files must be rejected");
        assert!(matches!(err, MshError::BinaryNotSupported), "{err:?}");
    }

    #[test]
    fn foreign_version_is_rejected() {
        let text = "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n";
        let err = parse_msh(text).expect_err("only 4.1 is supported");
        match err {
            MshError::UnsupportedVersion { version } => assert_eq!(version, "2.2"),
            other => panic!("expected an unsupported-version error, got {other:?}"),
        }
    }

    #[test]
    fn unknown_section_is_skipped() {
        let text = tet10_text().replace(
            "$EndNodes\n",
            "$EndNodes\n$MyLittleSection\n1 2 3 junk\n$EndMyLittleSection\n",
        );
        let file = parse_msh(&text).expect("unknown sections are skipped");
        assert_eq!(file.blocks.len(), 1);
    }

    #[test]
    fn parametric_nodes_parse() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 1 1 1\n2 1 1 1\n3\n0 0 0 0.25 0.75\n$EndNodes\n",
            "$Elements\n0 0 1 0\n$EndElements\n",
        );
        let file = parse_msh(text).expect("parametric surface nodes parse");
        assert_eq!(file.nodes, vec![[0.0_f64, 0.0, 0.0]] as Vec<Vec3>);
        assert_eq!(file.node_tags, vec![3_u64]);
    }

    #[test]
    fn sparse_node_tags_resolve() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 3 5 2000\n3 1 0 3\n5\n2000\n100\n",
            "0 0 0\n0 0 1\n0 1 0\n$EndNodes\n",
            "$Elements\n1 1 100 2000\n3 1 4 1\n10 5 2000 100 5\n$EndElements\n",
        );
        let file = parse_msh(text).expect("sparse tags resolve to indices");
        assert_eq!(file.node_tags, vec![5, 2000, 100]);
        assert_eq!(file.blocks[0].connectivity, vec![0, 1, 2, 0]);
    }

    #[test]
    fn unknown_element_type_is_an_error() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$Nodes\n1 1 1 1\n3 1 0 1\n1\n0 0 0\n$EndNodes\n",
            "$Elements\n1 1 1 1\n3 1 999 1\n1 1\n$EndElements\n",
        );
        let err = parse_msh(text).expect_err("type 999 is not known");
        assert!(
            matches!(
                err,
                MshError::UnknownElementType {
                    element_type: 999,
                    ..
                }
            ),
            "{err:?}"
        );
    }

    #[test]
    fn syntax_errors_carry_the_line() {
        let text = "$MeshFormat\n4.1 0 8\nfried\n$MeshFormatEnd\n";
        let err = parse_msh(text).expect_err("unparsable token");
        match err {
            MshError::Syntax { line, .. } => assert_eq!(line, 3),
            other => panic!("expected a syntax error, got {other:?}"),
        }
    }

    #[test]
    fn physical_names_with_spaces_parse() {
        let text = concat!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
            "$PhysicalNames\n2\n3 1 \"big volume\"\n2 7 \"side (b)\"\n$EndPhysicalNames\n",
            "$Nodes\n1 1 1 1\n3 1 0 1\n1\n0 0 0\n$EndNodes\n",
            "$Elements\n0 0 1 0\n$EndElements\n",
        );
        let file = parse_msh(text).expect("quoted names parse");
        assert_eq!(
            file.physical_names,
            vec![
                (3_u8, 1_i32, "big volume".to_owned()),
                (2_u8, 7_i32, "side (b)".to_owned())
            ]
        );
    }
}
