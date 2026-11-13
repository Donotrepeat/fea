//! Group definitions and resolution — contracts §3.
//!
//! [`GroupDef`] mirrors one named table of a case file's `[groups]` map and is
//! shared with the case schema ([`crate::case`]). Resolving definitions against
//! a [`Mesh`](crate::mesh::Mesh) into concrete element/node lists is task
//! M0-16, which extends this module.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::ids::EntityTag;

/// One named selector table of the case file (`[groups] name = { ... }`).
///
/// All keys are optional and default to empty. The implicit group **`all`** =
/// all volumes of the mesh; defining a group named `all` explicitly is a
/// validation error (checked by `Case::validate`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroupDef {
    /// CAD face tags (surface entities).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faces: Vec<EntityTag>,
    /// CAD volume tags (solid entities).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub volumes: Vec<EntityTag>,
    /// CAD curve tags (edge entities).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edges: Vec<EntityTag>,
    /// CAD vertex tags (point entities).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vertices: Vec<EntityTag>,
}

impl GroupDef {
    /// `true` when the group selects no entities at all.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
            && self.volumes.is_empty()
            && self.edges.is_empty()
            && self.vertices.is_empty()
    }
}

/// Errors from group resolution against a mesh (contracts §3).
///
/// The resolution step itself (`resolve_groups`, `ResolvedGroup`, `ResolvedGroups`)
/// is task M0-16; the error type is defined here already so downstream crates can
/// depend on it without a later public type migration.
#[derive(Debug, Error)]
pub enum GroupError {
    /// A group name was referenced but not defined in the case's `[groups]`.
    #[error("unknown group '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    Unknown {
        /// Group name that was not found.
        name: String,
        /// Closest defined group name, if any.
        suggestion: Option<String>,
    },
    /// The group references a CAD entity whose tag does not exist in the mesh.
    #[error("group '{group}' references {kind} {tag} which does not exist in the mesh")]
    MissingEntity {
        /// Name of the offending group.
        group: String,
        /// Entity kind, e.g. `"volume"`, `"face"`, `"edge"`, `"vertex"`.
        kind: &'static str,
        /// CAD entity tag that does not exist in the mesh (at least 1).
        tag: EntityTag,
    },
    /// The group resolved to zero entities, which an analysis cannot use.
    #[error("group '{0}' is empty")]
    Empty(
        /// Name of the empty group.
        String,
    ),
}
