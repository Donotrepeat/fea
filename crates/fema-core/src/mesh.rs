//! Quadratic tetrahedral mesh data model and boundary topology.

use std::collections::{HashMap, HashSet, hash_map::Entry};

use thiserror::Error;

use crate::{
    ids::{ElemIdx, EntityTag, NodeIdx, Vec3},
    math::{Aabb, add, cross, dot, scale, sub},
    topology::{TET10_FACES, TET10_FLIP, TRI6_FLIP},
};

/// A quadratic tetrahedral mesh with associated CAD entity tags.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Mesh {
    /// Node coordinates [m].
    pub nodes: Vec<Vec3>,
    /// Quadratic tetrahedra in internal ordering, positively oriented after `normalize()`.
    pub tets: Vec<[NodeIdx; 10]>,
    /// Volume entity tag of each tetrahedron (CAD volume id, at least 1).
    pub tet_volume: Vec<EntityTag>,
    /// Boundary or interface Tri6 faces carried over from surface entities.
    pub tris: Vec<[NodeIdx; 6]>,
    /// Surface entity tag of each triangle (CAD face id).
    pub tri_face: Vec<EntityTag>,
    /// Owning tetrahedron and local face, filled by `link_boundary()`.
    pub tri_parent: Vec<TriParent>,
    /// Line3 elements on CAD curves.
    pub lines: Vec<[NodeIdx; 3]>,
    /// Curve entity tag of each line element.
    pub line_curve: Vec<EntityTag>,
    /// Point elements on CAD vertices.
    pub points: Vec<NodeIdx>,
    /// Vertex entity tag of each point element.
    pub point_vertex: Vec<EntityTag>,
}

/// The tetrahedron and local face that own a boundary triangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TriParent {
    /// Zero-based index into `Mesh::tets`.
    pub tet: ElemIdx,
    /// Zero-based local face index into `TET10_FACES`.
    pub local_face: u8,
}

/// Structural mesh validation and boundary-linking errors.
#[derive(Debug, Error)]
pub enum MeshError {
    /// Mesh arrays or quadratic face nodes are inconsistent.
    #[error("inconsistent mesh arrays: {0}")]
    Inconsistent(String),
    /// An element references a node outside the node array.
    #[error("node index {index} out of range ({n_nodes} nodes) in {what}")]
    IndexOutOfRange {
        /// Invalid zero-based node index.
        index: u32,
        /// Number of nodes in the mesh.
        n_nodes: usize,
        /// Element or array containing the invalid index.
        what: &'static str,
    },
    /// A tetrahedron has zero or numerically negligible corner volume.
    #[error("degenerate tetrahedron {0} (zero volume)")]
    Degenerate(ElemIdx),
    /// A boundary triangle does not match any tetrahedron face.
    #[error("boundary triangle {0} does not match any tetrahedron face")]
    OrphanTri(usize),
}

impl Mesh {
    /// Returns the number of nodes.
    #[inline]
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Returns the number of quadratic tetrahedra.
    #[inline]
    pub fn n_tets(&self) -> usize {
        self.tets.len()
    }

    /// Returns the axis-aligned bounding box of all nodes.
    pub fn bbox(&self) -> Aabb {
        Aabb::from_points(&self.nodes)
    }

    /// Checks array lengths, node indices, and tetrahedron corner volumes.
    pub fn validate(&self) -> Result<(), MeshError> {
        check_length("tet_volume", self.tet_volume.len(), self.tets.len(), "tets")?;
        check_length("tri_face", self.tri_face.len(), self.tris.len(), "tris")?;
        check_length(
            "line_curve",
            self.line_curve.len(),
            self.lines.len(),
            "lines",
        )?;
        check_length(
            "point_vertex",
            self.point_vertex.len(),
            self.points.len(),
            "points",
        )?;
        if !self.tri_parent.is_empty() && self.tri_parent.len() != self.tris.len() {
            return Err(MeshError::Inconsistent(format!(
                "tri_parent length {} does not match tris length {} (it must be empty or have one entry per triangle)",
                self.tri_parent.len(),
                self.tris.len()
            )));
        }

        for tet in &self.tets {
            for &index in tet {
                self.check_node_index(index, "tet")?;
            }
        }
        for tri in &self.tris {
            for &index in tri {
                self.check_node_index(index, "tri")?;
            }
        }
        for line in &self.lines {
            for &index in line {
                self.check_node_index(index, "line")?;
            }
        }
        for &index in &self.points {
            self.check_node_index(index, "point")?;
        }

        let min_volume = 1e-30 * self.bbox().diagonal().powi(3);
        for (index, _) in self.tets.iter().enumerate() {
            let volume = self.tet_corner_volume(index as ElemIdx).abs();
            if volume.is_nan() || volume <= min_volume {
                return Err(MeshError::Degenerate(index as ElemIdx));
            }
        }

        Ok(())
    }

    /// Returns the signed volume of the linear tetrahedron spanned by the four
    /// corner nodes, including the factor of one sixth.
    pub fn tet_corner_volume(&self, e: ElemIdx) -> f64 {
        let tet = &self.tets[e as usize];
        let x0 = self.nodes[tet[0] as usize];
        let x1 = self.nodes[tet[1] as usize];
        let x2 = self.nodes[tet[2] as usize];
        let x3 = self.nodes[tet[3] as usize];
        dot(cross(sub(x1, x0), sub(x2, x0)), sub(x3, x0)) / 6.0
    }

    /// Flips negatively oriented tetrahedra with `TET10_FLIP` and returns the
    /// number flipped.
    ///
    /// # Errors
    /// [`MeshError::IndexOutOfRange`] when a tetrahedron references a node
    /// outside [`Mesh::nodes`] (the corner volumes cannot be computed then).
    pub fn fix_orientation(&mut self) -> Result<usize, MeshError> {
        let mut flipped = 0;
        for e in 0..self.tets.len() {
            let tet = self.tets[e];
            // Check the indices before the corner volume is computed: an
            // unvalidated mesh must not panic here.
            for &index in &tet {
                self.check_node_index(index, "tet")?;
            }
            if self.tet_corner_volume(e as ElemIdx) < 0.0 {
                self.tets[e] = std::array::from_fn(|i| tet[TET10_FLIP[i]]);
                flipped += 1;
            }
        }
        Ok(flipped)
    }

    /// Links every triangle to a tetrahedron face by its corner-node set and
    /// orients it outward from the owning tetrahedron.
    ///
    /// If an interface face is shared by multiple tetrahedra, the first
    /// tetrahedron in mesh order owns it and a warning is emitted.
    pub fn link_boundary(&mut self) -> Result<(), MeshError> {
        let mut faces = HashMap::with_capacity(self.tets.len() * 4);
        let mut shared_faces = HashSet::new();

        for (tet_index, tet) in self.tets.iter().enumerate() {
            for (local_face, face) in TET10_FACES.iter().enumerate() {
                let key = sorted_corners([tet[face[0]], tet[face[1]], tet[face[2]]]);
                let parent = TriParent {
                    tet: tet_index as ElemIdx,
                    local_face: local_face as u8,
                };
                match faces.entry(key) {
                    Entry::Vacant(entry) => {
                        entry.insert(parent);
                    }
                    Entry::Occupied(_) => {
                        shared_faces.insert(key);
                    }
                }
            }
        }

        self.tri_parent.clear();
        self.tri_parent.reserve(self.tris.len());
        const OPPOSITE_NODE: [usize; 4] = [3, 2, 0, 1];

        for tri_index in 0..self.tris.len() {
            let tri = self.tris[tri_index];
            let key = sorted_corners([tri[0], tri[1], tri[2]]);
            let Some(parent) = faces.get(&key).copied() else {
                return Err(MeshError::OrphanTri(tri_index));
            };

            if shared_faces.contains(&key) {
                tracing::warn!(
                    triangle = tri_index,
                    tet = parent.tet,
                    local_face = parent.local_face,
                    "interface triangle is shared by multiple tetrahedra; using the first tetrahedron"
                );
            }

            let face = TET10_FACES[parent.local_face as usize];
            let tet = self.tets[parent.tet as usize];
            let tri_mids = sorted_corners([tri[3], tri[4], tri[5]]);
            let face_mids = sorted_corners([tet[face[3]], tet[face[4]], tet[face[5]]]);
            if tri_mids != face_mids {
                return Err(MeshError::Inconsistent(format!(
                    "boundary triangle {tri_index} mid-nodes do not match tetrahedron {} local face {}",
                    parent.tet, parent.local_face
                )));
            }

            let x0 = self.node_position(tri[0], "boundary triangle")?;
            let x1 = self.node_position(tri[1], "boundary triangle")?;
            let x2 = self.node_position(tri[2], "boundary triangle")?;
            let opposite = self.node_position(
                tet[OPPOSITE_NODE[parent.local_face as usize]],
                "owning tetrahedron",
            )?;
            let normal = cross(sub(x1, x0), sub(x2, x0));
            let centroid = scale(add(add(x0, x1), x2), 1.0 / 3.0);
            if dot(normal, sub(opposite, centroid)) > 0.0 {
                self.tris[tri_index] = std::array::from_fn(|i| tri[TRI6_FLIP[i]]);
            }
            self.tri_parent.push(parent);
        }

        Ok(())
    }

    /// Fixes tetrahedron orientation and then links and orients boundary triangles.
    ///
    /// # Errors
    /// [`MeshError::IndexOutOfRange`] when the mesh references nodes outside
    /// [`Mesh::nodes`]; the mesh is left untouched in that case.
    pub fn normalize(&mut self) -> Result<(), MeshError> {
        self.fix_orientation()?;
        self.link_boundary()
    }

    /// Returns the sorted, distinct volume entity tags in the mesh.
    pub fn volume_tags(&self) -> Vec<EntityTag> {
        sorted_tags(&self.tet_volume)
    }

    /// Returns the sorted, distinct surface entity tags in the mesh.
    pub fn face_tags(&self) -> Vec<EntityTag> {
        sorted_tags(&self.tri_face)
    }

    /// Returns the sorted, distinct curve entity tags in the mesh.
    pub fn curve_tags(&self) -> Vec<EntityTag> {
        sorted_tags(&self.line_curve)
    }

    /// Returns the sorted, distinct vertex entity tags in the mesh.
    pub fn vertex_tags(&self) -> Vec<EntityTag> {
        sorted_tags(&self.point_vertex)
    }

    fn check_node_index(&self, index: NodeIdx, what: &'static str) -> Result<(), MeshError> {
        if index as usize >= self.nodes.len() {
            Err(MeshError::IndexOutOfRange {
                index,
                n_nodes: self.nodes.len(),
                what,
            })
        } else {
            Ok(())
        }
    }

    fn node_position(&self, index: NodeIdx, what: &'static str) -> Result<Vec3, MeshError> {
        self.check_node_index(index, what)?;
        Ok(self.nodes[index as usize])
    }
}

fn check_length(
    what: &'static str,
    actual: usize,
    expected: usize,
    elements: &'static str,
) -> Result<(), MeshError> {
    if actual == expected {
        Ok(())
    } else {
        Err(MeshError::Inconsistent(format!(
            "{what} length {actual} does not match {elements} length {expected}"
        )))
    }
}

fn sorted_corners(mut corners: [NodeIdx; 3]) -> [NodeIdx; 3] {
    corners.sort_unstable();
    corners
}

fn sorted_tags(tags: &[EntityTag]) -> Vec<EntityTag> {
    let mut tags = tags.to_vec();
    tags.sort_unstable();
    tags.dedup();
    tags
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use crate::{
        math::add,
        topology::{TET10_EDGES, TET10_FACES},
    };

    fn reference_mesh() -> Mesh {
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let mut nodes = corners.to_vec();
        nodes.extend(
            TET10_EDGES
                .iter()
                .map(|edge| scale(add(corners[edge[0]], corners[edge[1]]), 0.5)),
        );
        Mesh {
            nodes,
            tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
            tet_volume: vec![1],
            ..Mesh::default()
        }
    }

    fn reference_tri(tet: &[NodeIdx; 10], local_face: usize) -> [NodeIdx; 6] {
        std::array::from_fn(|i| tet[TET10_FACES[local_face][i]])
    }

    #[test]
    fn reference_tet_has_one_sixth_corner_volume() {
        let mesh = reference_mesh();
        // Only exactly representable coordinates and one division are involved;
        // one ulp is therefore an appropriate tolerance.
        assert_relative_eq!(mesh.tet_corner_volume(0), 1.0 / 6.0, epsilon = f64::EPSILON);
        assert_eq!(mesh.n_nodes(), 10);
        assert_eq!(mesh.n_tets(), 1);
        assert!(mesh.validate().is_ok());
    }

    #[test]
    fn flipping_and_fixing_restores_positive_orientation() {
        let mut mesh = reference_mesh();
        let old = mesh.tets[0];
        mesh.tets[0] = std::array::from_fn(|i| old[TET10_FLIP[i]]);
        assert_relative_eq!(
            mesh.tet_corner_volume(0),
            -1.0 / 6.0,
            epsilon = f64::EPSILON
        );

        assert_eq!(mesh.fix_orientation().expect("valid mesh"), 1);
        assert_relative_eq!(mesh.tet_corner_volume(0), 1.0 / 6.0, epsilon = f64::EPSILON);
        assert_eq!(mesh.tets[0], old);
        assert_eq!(mesh.fix_orientation().expect("valid mesh"), 0);
    }

    #[test]
    fn normalize_rejects_a_mesh_with_out_of_range_node_indices() {
        // An unvalidated mesh must not panic: the node index is out of range,
        // so the corner volume cannot be computed.
        let mut mesh = reference_mesh();
        mesh.tets[0][0] = 42;

        assert!(matches!(
            mesh.normalize(),
            Err(MeshError::IndexOutOfRange {
                index: 42,
                n_nodes: 10,
                what: "tet"
            })
        ));
        assert!(matches!(
            mesh.fix_orientation(),
            Err(MeshError::IndexOutOfRange {
                index: 42,
                n_nodes: 10,
                what: "tet"
            })
        ));
    }

    #[test]
    fn all_local_face_normals_point_outward() {
        let mesh = reference_mesh();
        let tet = mesh.tets[0];
        const OPPOSITE_NODE: [usize; 4] = [3, 2, 0, 1];

        for (local_face, face) in TET10_FACES.iter().enumerate() {
            let x0 = mesh.nodes[tet[face[0]] as usize];
            let x1 = mesh.nodes[tet[face[1]] as usize];
            let x2 = mesh.nodes[tet[face[2]] as usize];
            let normal = cross(sub(x1, x0), sub(x2, x0));
            let centroid = scale(add(add(x0, x1), x2), 1.0 / 3.0);
            let opposite = mesh.nodes[tet[OPPOSITE_NODE[local_face]] as usize];
            assert!(
                dot(normal, sub(opposite, centroid)) < 0.0,
                "local face {local_face} points into the tetrahedron"
            );
        }
    }

    #[test]
    fn link_boundary_flips_all_inward_faces_and_sets_parents() {
        let mut mesh = reference_mesh();
        let tet = mesh.tets[0];
        mesh.tris = (0..4)
            .map(|face| {
                let inward = reference_tri(&tet, face);
                std::array::from_fn(|i| inward[TRI6_FLIP[i]])
            })
            .collect();
        mesh.tri_face = vec![7; 4];

        mesh.link_boundary().expect("all reference faces must link");

        for local_face in 0..4 {
            assert_eq!(mesh.tris[local_face], reference_tri(&tet, local_face));
            assert_eq!(
                mesh.tri_parent[local_face],
                TriParent {
                    tet: 0,
                    local_face: local_face as u8,
                }
            );
        }
    }

    #[test]
    fn orphan_triangle_is_rejected() {
        let mut mesh = reference_mesh();
        mesh.tris = vec![[0, 1, 4, 5, 6, 7]];

        assert!(matches!(mesh.link_boundary(), Err(MeshError::OrphanTri(0))));
    }

    #[test]
    fn inconsistent_face_mid_nodes_are_rejected() {
        let mut mesh = reference_mesh();
        let tet = mesh.tets[0];
        let mut tri = reference_tri(&tet, 0);
        tri[3] = 7;
        mesh.tris = vec![tri];

        assert!(matches!(
            mesh.link_boundary(),
            Err(MeshError::Inconsistent(message)) if message.contains("mid-nodes")
        ));
    }

    #[test]
    fn face_mid_nodes_match_their_corner_edges() {
        for (local_face, face) in TET10_FACES.iter().enumerate() {
            let corner_edges = [[face[0], face[1]], [face[1], face[2]], [face[2], face[0]]];
            for (position, [a, b]) in corner_edges.into_iter().enumerate() {
                let edge = TET10_EDGES
                    .iter()
                    .find(|edge| (edge[0] == a && edge[1] == b) || (edge[0] == b && edge[1] == a))
                    .expect("every face edge must be a tetrahedron edge");
                assert_eq!(
                    face[position + 3],
                    edge[2],
                    "wrong mid-node for edge {position} of local face {local_face}"
                );
            }
        }
    }

    #[test]
    fn validation_checks_lengths_indices_and_degeneracy() {
        let mut mesh = reference_mesh();
        mesh.tet_volume.clear();
        assert!(matches!(
            mesh.validate(),
            Err(MeshError::Inconsistent(message)) if message.contains("tet_volume")
        ));

        let mut mesh = reference_mesh();
        mesh.tets[0][9] = 10;
        assert!(matches!(
            mesh.validate(),
            Err(MeshError::IndexOutOfRange {
                index: 10,
                n_nodes: 10,
                what: "tet"
            })
        ));

        let mut mesh = reference_mesh();
        mesh.nodes[3] = [0.0, 0.0, 0.0];
        assert!(matches!(mesh.validate(), Err(MeshError::Degenerate(0))));
    }

    #[test]
    fn entity_tags_are_sorted_and_deduplicated() {
        let mut mesh = reference_mesh();
        mesh.tet_volume = vec![3, 1, 3, 2];
        mesh.tets = vec![mesh.tets[0]; 4];
        mesh.tri_face = vec![8, 4, 8];
        mesh.line_curve = vec![6, 2, 6];
        mesh.point_vertex = vec![9, 5, 9];

        assert_eq!(mesh.volume_tags(), vec![1, 2, 3]);
        assert_eq!(mesh.face_tags(), vec![4, 8]);
        assert_eq!(mesh.curve_tags(), vec![2, 6]);
        assert_eq!(mesh.vertex_tags(), vec![5, 9]);
    }
}
