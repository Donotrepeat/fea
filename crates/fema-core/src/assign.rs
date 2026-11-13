//! Per-element material assignment — contracts §4.3.
//!
//! [`ResolvedMaterial`] and [`ElementMaterials`] are the shared containers for
//! one element's resolved materials, used by every physics crate. The
//! resolution step (`resolve_materials`) is task M0-17, which extends this
//! module; the container types live here already so downstream crates need no
//! later public type migration.

use crate::material::{Material, MaterialSource, Orientation};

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
