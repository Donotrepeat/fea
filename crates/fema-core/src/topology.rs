//! Tet10 and Tri6 node-ordering and topology constants.

/// Tet10 local faces as Tri6 local-node lists, with outward normals for a
/// positively oriented tetrahedron.
pub const TET10_FACES: [[usize; 6]; 4] = [
    [0, 2, 1, 6, 5, 4], // face 0, opposite node 3   (CalculiX face S1)
    [0, 1, 3, 4, 8, 7], // face 1, opposite node 2   (CalculiX face S2)
    [1, 2, 3, 5, 9, 8], // face 2, opposite node 0   (CalculiX face S3)
    [0, 3, 2, 7, 9, 6], // face 3, opposite node 1   (CalculiX face S4)
];

/// Tet10 edges as `[corner a, corner b, mid-edge node]`.
pub const TET10_EDGES: [[usize; 3]; 6] = [
    [0, 1, 4],
    [1, 2, 5],
    [0, 2, 6],
    [0, 3, 7],
    [1, 3, 8],
    [2, 3, 9],
];

/// Gmsh-to-internal Tet10 permutation: `fema[i] = gmsh[GMSH_TET10_TO_FEMA[i]]`.
pub const GMSH_TET10_TO_FEMA: [usize; 10] = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8];

/// Re-orders a negatively oriented Tet10 into a positive one (swap corners 1<->2).
pub const TET10_FLIP: [usize; 10] = [0, 2, 1, 3, 6, 5, 4, 7, 9, 8];

/// Re-orders a Tri6 to reverse its normal.
pub const TRI6_FLIP: [usize; 6] = [0, 2, 1, 5, 4, 3];

/// Split of a Tet10 into 8 linear sub-tets (for slicing / locating / viz).
pub const TET10_SUBTETS: [[usize; 4]; 8] = [
    [0, 4, 6, 7],
    [4, 1, 5, 8],
    [6, 5, 2, 9],
    [7, 8, 9, 3],
    [4, 9, 5, 8],
    [4, 9, 8, 7],
    [4, 9, 7, 6],
    [4, 9, 6, 5],
];

/// Split of a Tri6 into 4 linear triangles (same orientation as parent).
pub const TRI6_SUBTRIS: [[usize; 3]; 4] = [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]];
