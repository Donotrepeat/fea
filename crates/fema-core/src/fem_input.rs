//! FEM input bundle — contracts §4.4.

use crate::assign::ElementMaterials;
use crate::case::Case;
use crate::groups::ResolvedGroups;
use crate::mesh::Mesh;

/// Everything a physics solver needs, borrowed from the pipeline: the parsed
/// case, its mesh, the resolved groups, and the per-element material table
/// (contracts §4.4).
///
/// Build the pieces with [`Case::from_toml_str`](crate::case::Case::from_toml_str),
/// [`resolve_groups`](crate::resolve_groups) and
/// [`resolve_materials`](crate::resolve_materials), then bundle the
/// references.
#[derive(Debug, Clone, Copy)]
pub struct FemInput<'a> {
    /// The parsed case file.
    pub case: &'a Case,
    /// The mesh resolved from the case's geometry.
    pub mesh: &'a Mesh,
    /// Groups resolved against [`FemInput::mesh`].
    pub groups: &'a ResolvedGroups,
    /// Materials resolved against [`FemInput::case`] and [`FemInput::mesh`].
    pub materials: &'a ElementMaterials,
}

impl<'a> FemInput<'a> {
    /// Bundles already-resolved references into a [`FemInput`].
    #[must_use]
    pub fn new(
        case: &'a Case,
        mesh: &'a Mesh,
        groups: &'a ResolvedGroups,
        materials: &'a ElementMaterials,
    ) -> Self {
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }
}
