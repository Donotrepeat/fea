//! Primitive index and vector types.

/// Zero-based index into a mesh's node array.
pub type NodeIdx = u32;

/// Zero-based index into a mesh's tetrahedron array.
pub type ElemIdx = u32;

/// Gmsh/CAD entity tag (face, volume, curve, or vertex identifier); at least 1.
pub type EntityTag = u32;

/// Three-dimensional vector or point, with components in SI units where applicable.
pub type Vec3 = [f64; 3];
