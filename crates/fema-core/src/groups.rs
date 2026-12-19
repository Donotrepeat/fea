//! Group definitions and resolution — contracts §3.
//!
//! [`GroupDef`] mirrors one named table of a case file's `[groups]` map and is
//! shared with the case schema ([`crate::case`]). [`resolve_groups`] resolves
//! the definitions against a [`Mesh`] into concrete element and node lists
//! ([`ResolvedGroup`] / [`ResolvedGroups`]).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use serde::{Deserialize, Serialize};
use strsim::jaro_winkler;
use thiserror::Error;

use crate::ids::{ElemIdx, EntityTag, NodeIdx};
use crate::mesh::Mesh;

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

/// Name of the implicit group that selects every tetrahedron of the mesh.
const ALL: &str = "all";

/// Case-insensitive Jaro–Winkler threshold for "did you mean …" suggestions,
/// as in [`crate::material::MaterialLibrary::suggest`].
const SUGGESTION_THRESHOLD: f64 = 0.8;

/// A [`GroupDef`] resolved against a [`Mesh`] (contracts §3).
///
/// Element lists contain zero-based indices into the corresponding mesh arrays,
/// in ascending order. [`ResolvedGroup::nodes`] is the sorted, deduplicated
/// union of the nodes of all selected items.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ResolvedGroup {
    /// Group name as defined in the case file.
    pub name: String,
    /// Indices into [`Mesh::tris`] whose `tri_face` tag is in the group's `faces`.
    pub tris: Vec<u32>,
    /// Indices into [`Mesh::tets`] whose `tet_volume` tag is in the group's `volumes`.
    pub tets: Vec<ElemIdx>,
    /// Indices into [`Mesh::lines`] whose `line_curve` tag is in the group's `edges`.
    pub lines: Vec<u32>,
    /// Indices into [`Mesh::points`] whose `point_vertex` tag is in the group's `vertices`.
    pub points: Vec<u32>,
    /// Sorted, deduplicated union of all nodes of the selected tris, tets, lines, and points.
    pub nodes: Vec<NodeIdx>,
}

/// All named groups of a case, resolved against one mesh (contracts §3).
///
/// Iteration order is alphabetical by group name ([`BTreeMap`]). The implicit
/// group `all` (every tetrahedron of the mesh) is always present.
#[derive(Debug, Clone, Default)]
pub struct ResolvedGroups {
    /// Resolved groups by name.
    pub groups: BTreeMap<String, ResolvedGroup>,
}

impl ResolvedGroups {
    /// Returns the group `name`, or [`GroupError::Unknown`] with a
    /// "did you mean …" suggestion among the defined names when it does not
    /// exist.
    ///
    /// # Errors
    /// [`GroupError::Unknown`] when no group with this name was resolved.
    pub fn get(&self, name: &str) -> Result<&ResolvedGroup, GroupError> {
        self.groups.get(name).ok_or_else(|| GroupError::Unknown {
            name: name.to_owned(),
            suggestion: suggest(name, self.groups.keys().map(String::as_str)),
        })
    }
}

/// Resolves the `[groups]` definitions of a case against `mesh` (contracts §3).
///
/// Every referenced entity tag must exist in the mesh (else
/// [`GroupError::MissingEntity`]), every group must select at least one entity
/// (else [`GroupError::Empty`]), and the implicit group `all` (all
/// tetrahedra) is always inserted. Defining `all` explicitly is a validation
/// error of `Case::validate`; here an explicit `all` definition wins over the
/// implicit one.
///
/// # Errors
/// [`GroupError::MissingEntity`] for the first referenced but nonexistent tag
/// (alphabetically first group, definition order within it);
/// [`GroupError::Empty`] for the alphabetically first group that selects
/// nothing.
pub fn resolve_groups(
    mesh: &Mesh,
    defs: &BTreeMap<String, GroupDef>,
) -> Result<ResolvedGroups, GroupError> {
    let face_tris = index_by_tag(&mesh.tri_face);
    let volume_tets = index_by_tag(&mesh.tet_volume);
    let curve_lines = index_by_tag(&mesh.line_curve);
    let vertex_points = index_by_tag(&mesh.point_vertex);

    let mut groups = BTreeMap::new();
    for (name, def) in defs {
        groups.insert(
            name.clone(),
            resolve_group(
                name,
                def,
                mesh,
                &face_tris,
                &volume_tets,
                &curve_lines,
                &vertex_points,
            )?,
        );
    }
    groups
        .entry(ALL.to_owned())
        .or_insert_with(|| implicit_all(mesh));

    for (name, group) in &groups {
        if group.tris.is_empty()
            && group.tets.is_empty()
            && group.lines.is_empty()
            && group.points.is_empty()
        {
            return Err(GroupError::Empty(name.clone()));
        }
    }

    Ok(ResolvedGroups { groups })
}

/// Resolves one group definition against the pre-indexed mesh entities.
fn resolve_group(
    name: &str,
    def: &GroupDef,
    mesh: &Mesh,
    face_tris: &HashMap<EntityTag, Vec<u32>>,
    volume_tets: &HashMap<EntityTag, Vec<u32>>,
    curve_lines: &HashMap<EntityTag, Vec<u32>>,
    vertex_points: &HashMap<EntityTag, Vec<u32>>,
) -> Result<ResolvedGroup, GroupError> {
    check_tags(name, &def.faces, face_tris, "face")?;
    check_tags(name, &def.volumes, volume_tets, "volume")?;
    check_tags(name, &def.edges, curve_lines, "edge")?;
    check_tags(name, &def.vertices, vertex_points, "vertex")?;

    let tris = collect_items(&def.faces, face_tris);
    let tets = collect_items(&def.volumes, volume_tets);
    let lines = collect_items(&def.edges, curve_lines);
    let points = collect_items(&def.vertices, vertex_points);

    let mut nodes = BTreeSet::new();
    for &tri in &tris {
        nodes.extend(mesh.tris[tri as usize]);
    }
    for &tet in &tets {
        nodes.extend(mesh.tets[tet as usize]);
    }
    for &line in &lines {
        nodes.extend(mesh.lines[line as usize]);
    }
    for &point in &points {
        nodes.insert(mesh.points[point as usize]);
    }

    Ok(ResolvedGroup {
        name: name.to_owned(),
        tris,
        tets,
        lines,
        points,
        nodes: nodes.into_iter().collect(),
    })
}

/// The implicit group `all`: every tetrahedron of the mesh and its nodes.
fn implicit_all(mesh: &Mesh) -> ResolvedGroup {
    let mut nodes = BTreeSet::new();
    for tet in &mesh.tets {
        nodes.extend(tet);
    }
    ResolvedGroup {
        name: ALL.to_owned(),
        tets: (0..mesh.tets.len() as ElemIdx).collect(),
        nodes: nodes.into_iter().collect(),
        ..ResolvedGroup::default()
    }
}

/// Checks that every referenced tag of one kind exists in the mesh.
fn check_tags(
    group: &str,
    tags: &[EntityTag],
    index: &HashMap<EntityTag, Vec<u32>>,
    kind: &'static str,
) -> Result<(), GroupError> {
    for &tag in tags {
        if !index.contains_key(&tag) {
            return Err(GroupError::MissingEntity {
                group: group.to_owned(),
                kind,
                tag,
            });
        }
    }
    Ok(())
}

/// Ascending, deduplicated element indices for the wanted tags, in mesh order.
fn collect_items(wanted: &[EntityTag], index: &HashMap<EntityTag, Vec<u32>>) -> Vec<u32> {
    let mut items = Vec::new();
    for tag in wanted {
        items.extend(index.get(tag).into_iter().flatten().copied());
    }
    // Tags may repeat in the definition, and indices of different tags
    // interleave in mesh order.
    items.sort_unstable();
    items.dedup();
    items
}

/// Pre-indexes parallel element-tag arrays: tag → ascending element indices.
fn index_by_tag(tags: &[EntityTag]) -> HashMap<EntityTag, Vec<u32>> {
    let mut index: HashMap<EntityTag, Vec<u32>> = HashMap::with_capacity(tags.len());
    for (item, &tag) in tags.iter().enumerate() {
        index.entry(tag).or_default().push(item as u32);
    }
    index
}

/// Best "did you mean" candidate by case-insensitive Jaro–Winkler similarity
/// above [`SUGGESTION_THRESHOLD`]; ties go to the alphabetically first
/// candidate.
fn suggest<'a>(name: &str, candidates: impl Iterator<Item = &'a str>) -> Option<String> {
    let lowered = name.to_ascii_lowercase();
    let mut best: Option<(f64, &str)> = None;
    for candidate in candidates {
        let score = jaro_winkler(&lowered, &candidate.to_ascii_lowercase());
        if score > SUGGESTION_THRESHOLD && best.is_none_or(|(best_score, _)| score > best_score) {
            best = Some((score, candidate));
        }
    }
    best.map(|(_, candidate)| candidate.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::topology::TET10_FACES;

    /// One positively oriented tet at the reference position (M0-04) with all
    /// four local faces as boundary tris, one curve line, and one vertex point.
    fn reference_mesh() -> Mesh {
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let mut nodes = corners.to_vec();
        nodes.push([0.5, 0.0, 0.0]); // 4 = mid (0,1)
        nodes.push([0.5, 0.5, 0.0]); // 5 = mid (1,2)
        nodes.push([0.0, 0.5, 0.0]); // 6 = mid (0,2)
        nodes.push([0.0, 0.0, 0.5]); // 7 = mid (0,3)
        nodes.push([0.5, 0.0, 0.5]); // 8 = mid (1,3)
        nodes.push([0.0, 0.5, 0.5]); // 9 = mid (2,3)
        Mesh {
            nodes,
            tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            tet_volume: vec![1],
            tris: TET10_FACES
                .iter()
                .map(|face| std::array::from_fn(|i| face[i] as NodeIdx))
                .collect(),
            tri_face: vec![1, 2, 3, 4],
            lines: vec![[0, 1, 4]], // curve edge (0, 1)
            line_curve: vec![1],
            points: vec![2], // vertex at node 2
            point_vertex: vec![1],
            ..Mesh::default()
        }
    }

    fn defs(pairs: &[(&str, GroupDef)]) -> BTreeMap<String, GroupDef> {
        pairs
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect()
    }

    #[test]
    fn face_group_selects_tris_and_their_node_union() {
        let mesh = reference_mesh();
        let groups = resolve_groups(
            &mesh,
            &defs(&[(
                "top",
                GroupDef {
                    faces: vec![1, 2],
                    ..GroupDef::default()
                },
            )]),
        )
        .expect("all tags exist");
        let group = groups.get("top").expect("defined above");

        // tri 0 (face tag 1) = local face 0, tri 1 (face tag 2) = local face 1.
        assert_eq!(group.tris, vec![0, 1]);
        assert_eq!(group.tets, Vec::<ElemIdx>::new());
        assert_eq!(group.lines, Vec::<u32>::new());
        assert_eq!(group.points, Vec::<u32>::new());
        // Face 0 = {0,2,1,6,5,4}, face 1 = {0,1,3,4,8,7}: the two faces share
        // corners 0 and 1 plus mid-edge node 4, so 6 + 6 − 3 = 9 distinct nodes;
        // node 9 (mid (2,3)) belongs to neither face.
        assert_eq!(group.nodes, vec![0, 1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn edge_and_vertex_groups_select_lines_and_points() {
        let mesh = reference_mesh();
        let groups = resolve_groups(
            &mesh,
            &defs(&[
                (
                    "curve",
                    GroupDef {
                        edges: vec![1],
                        ..GroupDef::default()
                    },
                ),
                (
                    "corner",
                    GroupDef {
                        vertices: vec![1],
                        ..GroupDef::default()
                    },
                ),
            ]),
        )
        .expect("all tags exist");

        assert_eq!(groups.get("curve").expect("defined above").lines, vec![0]);
        assert_eq!(
            groups.get("curve").expect("defined above").nodes,
            vec![0, 1, 4]
        );
        assert_eq!(groups.get("corner").expect("defined above").points, vec![0]);
        assert_eq!(groups.get("corner").expect("defined above").nodes, vec![2]);
    }

    #[test]
    fn implicit_all_group_has_every_tet_and_all_ten_nodes() {
        let mesh = reference_mesh();
        let groups = resolve_groups(&mesh, &BTreeMap::new()).expect("no definitions");
        let all = groups.get("all").expect("all is always inserted");

        assert_eq!(all.name, "all");
        assert_eq!(all.tets, vec![0]);
        assert_eq!(all.tris, Vec::<u32>::new());
        assert_eq!(all.lines, Vec::<u32>::new());
        assert_eq!(all.points, Vec::<u32>::new());
        // A tet references all 10 nodes of the one-tet reference mesh.
        assert_eq!(all.nodes, (0..10).collect::<Vec<NodeIdx>>());
    }

    #[test]
    fn missing_entity_tags_are_rejected_per_kind() {
        let mesh = reference_mesh();

        assert!(matches!(
            resolve_groups(
                &mesh,
                &defs(&[(
                    "f",
                    GroupDef {
                        faces: vec![1, 99],
                        ..GroupDef::default()
                    }
                )])
            ),
            Err(GroupError::MissingEntity { group, kind: "face", tag: 99 }) if group == "f"
        ));
        assert!(matches!(
            resolve_groups(
                &mesh,
                &defs(&[(
                    "v",
                    GroupDef {
                        volumes: vec![99],
                        ..GroupDef::default()
                    }
                )])
            ),
            Err(GroupError::MissingEntity { group, kind: "volume", tag: 99 }) if group == "v"
        ));
        assert!(matches!(
            resolve_groups(
                &mesh,
                &defs(&[(
                    "e",
                    GroupDef {
                        edges: vec![99],
                        ..GroupDef::default()
                    }
                )])
            ),
            Err(GroupError::MissingEntity { group, kind: "edge", tag: 99 }) if group == "e"
        ));
        assert!(matches!(
            resolve_groups(
                &mesh,
                &defs(&[(
                    "p",
                    GroupDef {
                        vertices: vec![99],
                        ..GroupDef::default()
                    }
                )])
            ),
            Err(GroupError::MissingEntity { group, kind: "vertex", tag: 99 }) if group == "p"
        ));
    }

    #[test]
    fn get_suggests_closest_group_name() {
        let mesh = reference_mesh();
        let groups = resolve_groups(
            &mesh,
            &defs(&[(
                "top",
                GroupDef {
                    faces: vec![1],
                    ..GroupDef::default()
                },
            )]),
        )
        .expect("no definitions are invalid");

        assert!(matches!(
            groups.get("tops"),
            Err(GroupError::Unknown { name, suggestion: Some(suggestion) })
                if name == "tops" && suggestion == "top"
        ));
        assert!(matches!(
            groups.get("al"),
            Err(GroupError::Unknown { name, suggestion: Some(suggestion) })
                if name == "al" && suggestion == "all"
        ));
        // Nothing similar to "completely-different" is defined.
        assert!(matches!(
            groups.get("completely-different"),
            Err(GroupError::Unknown { name, suggestion: None }) if name == "completely-different"
        ));
        assert!(groups.get("top").is_ok());
    }

    #[test]
    fn a_group_that_selects_nothing_is_an_error() {
        let mesh = reference_mesh();
        assert!(matches!(
            resolve_groups(&mesh, &defs(&[("nothing", GroupDef::default())])),
            Err(GroupError::Empty(name)) if name == "nothing"
        ));

        // An empty `all` is equally unusable: a mesh without tets.
        let mut surface_only = reference_mesh();
        surface_only.tets.clear();
        surface_only.tet_volume.clear();
        assert!(matches!(
            resolve_groups(&surface_only, &BTreeMap::new()),
            Err(GroupError::Empty(name)) if name == "all"
        ));
    }

    #[test]
    fn repeated_tags_are_resolved_once() {
        let mesh = reference_mesh();
        let groups = resolve_groups(
            &mesh,
            &defs(&[(
                "dup",
                GroupDef {
                    faces: vec![1, 1, 2, 2],
                    ..GroupDef::default()
                },
            )]),
        )
        .expect("all tags exist");

        let group = groups.get("dup").expect("defined above");
        assert_eq!(group.tris, vec![0, 1]);
        assert_eq!(group.nodes, vec![0, 1, 2, 3, 4, 5, 6, 7, 8]);
    }
}
