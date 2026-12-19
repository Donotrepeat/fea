//! Visualization helpers — task M2-12.
//!
//! Colormaps, color scales, and boundary skin extraction shared by the GUI
//! and the report generator (contracts §12.6). Plane slicing lives in
//! [`slice`] (task M4-07).

pub mod colormap;

pub mod skin;
pub mod slice;

pub use colormap::{ColorScale, Colormap};
pub use skin::{
    NO_PARENT_TET, SkinMesh, extract_skin, remap_skin_to_internal_points, skin_from_unstructured,
};
pub use slice::{Plane, SliceMesh, slice_tet10, slice_unstructured};
