//! MSH 4.1 ASCII input and output — task M1-20 (contracts §8.1).
//!
//! [`parse_msh`] / [`read_msh`] read the subset of MSH 4.1 ASCII that fema
//! consumes (`$MeshFormat`, `$PhysicalNames`, `$Entities`, `$Nodes`,
//! `$Elements`); any other `$Section … $EndSection` is skipped with a warning.
//! Node tags are resolved through a side table, so sparse tag spaces work.
//!
//! The parser keeps Gmsh Tet10 node ordering in [`MshFile`] blocks (contracts
//! §2.1: Gmsh nodes 8 and 9, 0-based, are swapped relative to our internal
//! order). Conversion happens downstream in the mesh importer (M1-25);
//! [`write_msh_tet10`] converts back to Gmsh order on output.
//!
//! [`read_msh`] inspects the raw bytes before decoding them, so a binary MSH
//! file is reported as [`MshError::BinaryNotSupported`] instead of an I/O or
//! UTF-8 error, and it attaches the file path to every parse error it
//! returns ([`MshError::InFile`]). [`parse_msh`] stays usable for in-memory
//! text and reports errors without a path.

pub mod parse;

pub mod write;

use std::path::PathBuf;

use fema_core::ids::Vec3;
use thiserror::Error;

pub use parse::{parse_msh, read_msh};
pub use write::write_msh_tet10;

/// Gmsh element type ids that can appear in [`MshElementBlock::element_type`]
/// for the blocks this implementation stores.
pub mod element_type {
    /// Two-node first-order line (Gmsh type 1).
    pub const LINE2: u32 = 1;
    /// Three-node first-order triangle (Gmsh type 2).
    pub const TRI3: u32 = 2;
    /// Four-node first-order tetrahedron (Gmsh type 4).
    pub const TET4: u32 = 4;
    /// Three-node second-order line (Gmsh type 8).
    pub const LINE3: u32 = 8;
    /// Six-node second-order triangle (Gmsh type 9).
    pub const TRI6: u32 = 9;
    /// Ten-node second-order tetrahedron (Gmsh type 11).
    pub const TET10: u32 = 11;
    /// One-node point on a CAD vertex (Gmsh type 15).
    pub const POINT: u32 = 15;
}

/// Entity and element types that are carried into [`MshFile::blocks`]; all
/// other (well-formed) element types are skipped with a `warn!`.
const SUPPORTED_TYPES: [u32; 7] = [
    element_type::LINE2,
    element_type::TRI3,
    element_type::TET4,
    element_type::LINE3,
    element_type::TRI6,
    element_type::TET10,
    element_type::POINT,
];

/// Number of nodes per element for a Gmsh element type, or `None` if the type
/// is unknown to this parser (the block cannot be skipped without knowing how
/// many node tags each element row carries).
///
/// Covers the element types of the MSH 4.1 specification (the first-order and
/// second-order hexa variants, and the high-order triangles, edges and tets).
#[must_use]
pub fn nodes_per_element(element_type: u32) -> Option<usize> {
    Some(match element_type {
        1 => 2,    // two-node line
        2 => 3,    // three-node triangle
        3 => 4,    // four-node quadrangle
        4 => 4,    // four-node tetrahedron
        5 => 8,    // eight-node hexahedron
        6 => 6,    // six-node prism
        7 => 5,    // five-node pyramid
        8 => 3,    // three-node second-order line
        9 => 6,    // six-node second-order triangle
        10 => 9,   // nine-node second-order quadrangle
        11 => 10,  // ten-node second-order tetrahedron
        12 => 27,  // 27-node second-order hexahedron
        13 => 18,  // 18-node second-order prism
        14 => 14,  // 14-node second-order pyramid
        15 => 1,   // one-node point
        16 => 8,   // eight-node second-order incomplete quadrangle
        17 => 20,  // 20-node second-order incomplete hexahedron
        18 => 15,  // 15-node second-order incomplete prism
        19 => 13,  // 13-node second-order incomplete pyramid
        20 => 9,   // 9-node third-order incomplete triangle
        21 => 10,  // 10-node third-order triangle
        22 => 12,  // 12-node fourth-order incomplete triangle
        23 => 15,  // 15-node fourth-order triangle
        24 => 15,  // 15-node fifth-order incomplete triangle
        25 => 21,  // 21-node fifth-order triangle
        26 => 4,   // 4-node third-order edge
        27 => 5,   // 5-node fourth-order edge
        28 => 6,   // 6-node fifth-order edge
        29 => 20,  // 20-node third-order tetrahedron
        30 => 35,  // 35-node fourth-order tetrahedron
        31 => 56,  // 56-node fifth-order tetrahedron
        92 => 64,  // 64-node third-order hexahedron
        93 => 125, // 125-node fourth-order hexahedron
        _ => return None,
    })
}

/// Whether a Gmsh element type is stored in [`MshFile::blocks`] (contracts
/// §8.1). Other well-formed types are skipped with a warning.
#[must_use]
pub fn is_supported(element_type: u32) -> bool {
    SUPPORTED_TYPES.contains(&element_type)
}

/// A parsed MSH 4.1 ASCII file (contracts §8.1).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MshFile {
    /// Node coordinates [m], in file order.
    pub nodes: Vec<Vec3>,
    /// Gmsh node tag of each node, parallel to `nodes` (may be sparse).
    pub node_tags: Vec<u64>,
    /// Element blocks in file order; unsupported types are skipped.
    pub blocks: Vec<MshElementBlock>,
    /// `(dimension, tag, name)` entries from the optional `$PhysicalNames`.
    pub physical_names: Vec<(u8, i32, String)>,
    /// Entity relations from the optional `$Entities` section.
    pub entities: MshEntities,
}

/// One `$Elements` block: all elements of one (entity dimension, entity tag,
/// element type) group.
#[derive(Debug, Clone, PartialEq)]
pub struct MshElementBlock {
    /// Entity dimension (0 point, 1 curve, 2 surface, 3 volume).
    pub entity_dim: u8,
    /// Gmsh entity tag of the block (may be 0 for unclassified elements).
    pub entity_tag: i32,
    /// Gmsh element type (1 line2, 2 tri3, 4 tet4, 8 line3, 9 tri6, 11 tet10,
    /// 15 point; contracts §8.1).
    pub element_type: u32,
    /// Gmsh element tag of each element, parallel to `connectivity`.
    pub element_tags: Vec<u64>,
    /// Zero-based node indices into `nodes`, `nodes_per_element × n`,
    /// flattened. Tet10 blocks keep the Gmsh node order (contracts §2.1).
    pub connectivity: Vec<usize>,
}

/// Entity relations from the optional `$Entities` section: bounding tags of
/// curves, surfaces and volumes (may be negative — orientation).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MshEntities {
    /// `(tag, position)` of every point entity [m].
    pub points: Vec<(i32, Vec3)>,
    /// `(tag, bounding point tags)` of every curve entity.
    pub curves: Vec<(i32, Vec<i32>)>,
    /// `(tag, bounding curve tags)` of every surface entity.
    pub surfaces: Vec<(i32, Vec<i32>)>,
    /// `(tag, bounding surface tags)` of every volume entity; tags may be
    /// negative (orientation).
    pub volumes: Vec<(i32, Vec<i32>)>,
}

/// Errors while parsing or writing MSH 4.1 files.
#[derive(Debug, Error)]
pub enum MshError {
    /// Malformed MSH text, with the 1-based line number of the token.
    #[error("MSH syntax error at line {line}: {msg}")]
    Syntax {
        /// 1-based line number of the offending token.
        line: usize,
        /// What was wrong.
        msg: String,
    },

    /// File I/O failed while reading or writing an `.msh` file.
    #[error(".msh io error for {path}: {source}")]
    Io {
        /// Path of the file being read or written.
        path: PathBuf,
        /// The underlying I/O error.
        #[source]
        source: std::io::Error,
    },

    /// Binary MSH files (`file-type 1`) are not supported.
    #[error("MSH file is binary (file-type 1); only ASCII MSH (file-type 0) is supported")]
    BinaryNotSupported,

    /// Only MSH version 4.1 is supported.
    #[error("unsupported MSH version {version}; only 4.1 is supported")]
    UnsupportedVersion {
        /// The version string found in `$MeshFormat`.
        version: String,
    },

    /// An element references a node tag that does not exist in `$Nodes`.
    #[error("line {line}: element references unknown node tag {tag}")]
    UnknownNode {
        /// 1-based line number of the node tag.
        line: usize,
        /// The undefined node tag.
        tag: u64,
    },

    /// An element type unknown to this parser; its block cannot be skipped
    /// because the number of node tags per element is unknown.
    #[error("line {line}: unknown Gmsh element type {element_type}")]
    UnknownElementType {
        /// 1-based line number of the element type.
        line: usize,
        /// The unresolvable Gmsh element type id.
        element_type: u64,
    },

    /// A parse error that occurred while reading a specific file.
    ///
    /// Wraps the underlying error and adds the path of the file it came from,
    /// so the user learns *which* file is broken. Produced by [`read_msh`];
    /// [`parse_msh`] reports the bare error instead.
    #[error("{path}: {source}")]
    InFile {
        /// Path of the file being parsed.
        path: PathBuf,
        /// The underlying parse error.
        #[source]
        source: Box<MshError>,
    },

    /// The file is not valid UTF-8; MSH 4.1 files must be ASCII text.
    #[error(".msh file {path} is not valid UTF-8; only ASCII MSH files are supported")]
    NotUtf8 {
        /// Path of the offending file.
        path: PathBuf,
    },
}
