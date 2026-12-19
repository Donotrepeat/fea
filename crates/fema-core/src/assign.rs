//! Per-element material assignment — contracts §4.3.
//!
//! [`ResolvedMaterial`] and [`ElementMaterials`] are the shared containers for
//! one element's resolved materials, used by every physics crate.
//! [`resolve_materials`] turns the case file's `[[material]]` assignments into
//! that table: inline definitions (`model` present) are validated directly,
//! otherwise the material is looked up in the library, and every tetrahedron
//! must end up with exactly one material.

use thiserror::Error;

use crate::case::{Case, MaterialAssignment};
use crate::groups::{GroupError, ResolvedGroup, ResolvedGroups};
use crate::material::{Material, MaterialError, MaterialLibrary, MaterialSource, Orientation};
use crate::mesh::Mesh;

/// One material assignment, resolved against the mesh (contracts §4.3).
#[derive(Debug, Clone)]
pub struct ResolvedMaterial {
    /// Validated material (contracts §4.2).
    pub material: Material,
    /// Optional local material axes for orthotropic properties.
    pub orientation: Option<Orientation>,
    /// Where the material definition came from.
    pub source: MaterialSource,
    /// Index into `Case::materials` of the assignment that produced this entry.
    pub assignment_index: usize,
}

/// Per-element material resolution container (contracts §4.3).
#[derive(Debug, Clone, Default)]
pub struct ElementMaterials {
    /// One entry per case `[[material]]` assignment; `tet_material` indexes into this.
    pub materials: Vec<ResolvedMaterial>,
    /// Material index (into `materials`) for each tet.
    pub tet_material: Vec<u16>,
}

impl ElementMaterials {
    /// Minimal constructor: `materials` in assignment order, `tet_material[e]`
    /// = index into `materials` for tet `e`. The M0-17 resolution step fills it.
    #[must_use]
    pub fn new(materials: Vec<ResolvedMaterial>, tet_material: Vec<u16>) -> Self {
        Self {
            materials,
            tet_material,
        }
    }
}

/// Errors from per-element material resolution (contracts §4.3).
#[derive(Debug, Error)]
pub enum AssignError {
    /// A material definition is invalid or a library lookup failed.
    #[error(transparent)]
    Material(#[from] MaterialError),
    /// A referenced group could not be resolved.
    #[error(transparent)]
    Group(#[from] GroupError),
    /// The referenced group selects no tetrahedra, so it cannot carry a
    /// volume material.
    #[error("material[{index}]: group '{group}' contains no volumes")]
    NotAVolumeGroup {
        /// Zero-based index into `Case::materials` of the assignment.
        index: usize,
        /// Name of the group that selects no volumes.
        group: String,
    },
    /// At least one tetrahedron received no material at all.
    #[error(
        "no material assigned to {count} tetrahedra (e.g. tetrahedron {example_tet}); \
         every tetrahedron must get exactly one material"
    )]
    Unassigned {
        /// Number of tetrahedra without a material.
        count: usize,
        /// Zero-based index of the first unassigned tetrahedron.
        example_tet: usize,
    },
    /// A tetrahedron is covered by more than one material assignment.
    #[error("tetrahedron {tet} is covered by both material[{first}] and material[{second}]")]
    Overlap {
        /// Zero-based index of the doubly covered tetrahedron.
        tet: usize,
        /// Assignment index (into `Case::materials`) of the first cover.
        first: usize,
        /// Assignment index (into `Case::materials`) of the second cover.
        second: usize,
    },
    /// More material assignments than `tet_material` can index (`u16`).
    #[error(
        "too many material assignments (more than {}, the u16::MAX index limit)",
        u16::MAX
    )]
    TooMany,
}

/// Name of the implicit group that selects every tetrahedron (contracts §3).
const ALL: &str = "all";

/// Resolves the case file's `[[material]]` assignments into a per-tet material
/// table (contracts §4.3).
///
/// A `[[material]]` entry is an *inline definition* when `properties.model`
/// is present; it is built with
/// [`Material::from_record`](crate::material::Material::from_record) and an
/// inline definition whose name also exists in the library overrides it (with
/// a warning). Otherwise the material is looked up in `library` by name.
///
/// Every assignment selects a set of tetrahedra via volume groups; an empty
/// `groups` list means the implicit group `all`. Each referenced group must
/// contain volumes, and every tetrahedron of the mesh must end up with
/// exactly one material.
///
/// # Errors
/// [`AssignError::Material`] for an invalid inline definition or an unknown
/// library name; [`AssignError::Group`] for an unknown group;
/// [`AssignError::NotAVolumeGroup`] for a group that selects no tetrahedra;
/// [`AssignError::Overlap`] for the first doubly covered tetrahedron
/// (assignments are processed in case-file order);
/// [`AssignError::Unassigned`] when any tetrahedron has no material;
/// [`AssignError::TooMany`] for more than [`u16::MAX`] assignments.
pub fn resolve_materials(
    case: &Case,
    mesh: &Mesh,
    groups: &ResolvedGroups,
    library: &MaterialLibrary,
) -> Result<ElementMaterials, AssignError> {
    let assignments = &case.materials;
    if assignments.len() > u16::MAX as usize {
        return Err(AssignError::TooMany);
    }

    // 1. Resolve (and validate) every material definition.
    let materials: Vec<ResolvedMaterial> = assignments
        .iter()
        .enumerate()
        .map(|(index, assignment)| resolve_definition(index, assignment, library))
        .collect::<Result<_, _>>()?;

    // 2. Expand the group selections into per-tet ownership; the first
    //    assignment (case-file order) covering a tetrahedron wins, a second
    //    one is an overlap error.
    let mut owner: Vec<Option<usize>> = vec![None; mesh.tets.len()];
    for (index, assignment) in assignments.iter().enumerate() {
        for tet in assignment_tets(index, assignment, groups)? {
            match &mut owner[tet] {
                Some(first) => {
                    return Err(AssignError::Overlap {
                        tet,
                        first: *first,
                        second: index,
                    });
                }
                slot @ None => *slot = Some(index),
            }
        }
    }

    // 3. Every tetrahedron must be covered exactly once.
    let unassigned = owner.iter().filter(|slot| slot.is_none()).count();
    if unassigned > 0 {
        let example_tet = owner
            .iter()
            .position(Option::is_none)
            .expect("counted above");
        return Err(AssignError::Unassigned {
            count: unassigned,
            example_tet,
        });
    }

    let tet_material = owner
        .into_iter()
        .map(|slot| slot.expect("checked above: every tetrahedron is assigned") as u16)
        .collect();

    Ok(ElementMaterials::new(materials, tet_material))
}

/// Resolves one `[[material]]` assignment into a [`ResolvedMaterial`].
///
/// An assignment with `properties.model` present is an inline definition and
/// is validated directly (source [`MaterialSource::Inline`]); otherwise the
/// material is looked up in the library.
fn resolve_definition(
    index: usize,
    assignment: &MaterialAssignment,
    library: &MaterialLibrary,
) -> Result<ResolvedMaterial, AssignError> {
    if assignment.properties.model.is_some() {
        if library.get(&assignment.name).is_some() {
            tracing::warn!(
                "material[{index}]: inline definition overrides library material '{}'",
                assignment.name
            );
        }
        let material = Material::from_record(&assignment.name, &assignment.properties)?;
        return Ok(ResolvedMaterial {
            material,
            orientation: assignment.orientation,
            source: MaterialSource::Inline,
            assignment_index: index,
        });
    }

    let Some(material) = library.get(&assignment.name) else {
        return Err(AssignError::Material(MaterialError::Unknown {
            name: assignment.name.clone(),
            suggestion: library.suggest(&assignment.name),
        }));
    };
    // `get` succeeded, so the source of the same entry must be known too
    // (library invariant).
    let source = library.source(&assignment.name).unwrap_or_default();
    Ok(ResolvedMaterial {
        material: material.clone(),
        orientation: assignment.orientation,
        source,
        assignment_index: index,
    })
}

/// Expands one assignment's `groups` into the set of covered tetrahedra
/// (ascending, deduplicated). An empty `groups` list selects `all`.
fn assignment_tets(
    index: usize,
    assignment: &MaterialAssignment,
    groups: &ResolvedGroups,
) -> Result<Vec<usize>, AssignError> {
    let names: Vec<&str> = if assignment.groups.is_empty() {
        vec![ALL]
    } else {
        assignment.groups.iter().map(String::as_str).collect()
    };

    let mut tets: Vec<usize> = Vec::new();
    for name in names {
        let group = groups.get(name)?;
        require_volumes(index, name, group)?;
        tets.extend(group.tets.iter().map(|&tet| tet as usize));
    }
    // A group may be listed more than once, which must not count as an
    // overlap of the assignment with itself.
    tets.sort_unstable();
    tets.dedup();
    Ok(tets)
}

/// Checks that a referenced group actually selects tetrahedra.
fn require_volumes(index: usize, name: &str, group: &ResolvedGroup) -> Result<(), AssignError> {
    if group.tets.is_empty() {
        return Err(AssignError::NotAVolumeGroup {
            index,
            group: name.to_owned(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn volume_group_error_names_the_assignment_and_group() {
        let err = AssignError::NotAVolumeGroup {
            index: 1,
            group: "skin".to_owned(),
        };
        assert_eq!(
            err.to_string(),
            "material[1]: group 'skin' contains no volumes"
        );
    }

    #[test]
    fn unassigned_error_carries_count_and_example() {
        let err = AssignError::Unassigned {
            count: 3,
            example_tet: 7,
        };
        assert_eq!(
            err.to_string(),
            "no material assigned to 3 tetrahedra (e.g. tetrahedron 7); \
             every tetrahedron must get exactly one material"
        );
    }

    #[test]
    fn overlap_error_names_both_assignments() {
        let err = AssignError::Overlap {
            tet: 5,
            first: 0,
            second: 2,
        };
        assert_eq!(
            err.to_string(),
            "tetrahedron 5 is covered by both material[0] and material[2]"
        );
    }

    #[test]
    fn too_many_error_states_the_limit() {
        assert_eq!(
            AssignError::TooMany.to_string(),
            "too many material assignments (more than 65535, the u16::MAX index limit)"
        );
    }
}
