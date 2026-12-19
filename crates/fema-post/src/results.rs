//! Result types — contracts §12.1 and §2.3.
//!
//! [`Field`] is the unit of stored data: a named, typed array over mesh
//! entities ([`Location`]). [`ResultSet`] bundles the analysis kind, the mesh
//! ([`ResultMesh`]), per-step fields ([`ResultStep`]) and the [`crate::summary::Summary`]
//! that also lands in `summary.json`.

use std::sync::Arc;

use fema_core::case::AnalysisKind;
use fema_core::ids::Vec3;
use fema_core::mesh::Mesh;
use serde::{Deserialize, Serialize};

/// Where a result field lives (contracts §12.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Location {
    /// Per mesh node (Tet10 meshes; also accepted as an alias for
    /// [`Location::Point`] on unstructured meshes).
    Node,
    /// Per quadratic tetrahedron (Tet10 meshes).
    Element,
    /// Per unstructured-mesh cell (CFD meshes).
    Cell,
    /// Per unstructured-mesh point (CFD meshes).
    Point,
}

impl Location {
    /// The canonical serde name, e.g. `"node"` (contracts §12.1).
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Node => "node",
            Self::Element => "element",
            Self::Cell => "cell",
            Self::Point => "point",
        }
    }
}

/// A named result field over mesh entities (contracts §12.1).
///
/// [`Field::data`] holds `n_entities × components` values, entity-major
/// (all components of entity 0, then entity 1, ...).
#[derive(Debug, Clone, PartialEq)]
pub struct Field {
    /// Field name, e.g. one of the [`crate::names`] constants.
    pub name: String,
    /// Where the data lives.
    pub location: Location,
    /// Components per entity (1 for scalars, 3 for vectors, 6 for Voigt tensors).
    pub components: usize,
    /// Raw values, entity-major; length = `n_entities × components`.
    pub data: Vec<f64>,
}

impl Field {
    /// Builds a 1-component (scalar) field.
    #[must_use]
    pub fn scalar(name: &str, location: Location, data: Vec<f64>) -> Self {
        Self {
            name: name.to_owned(),
            location,
            components: 1,
            data,
        }
    }

    /// Builds a 3-component (vector) field from per-entity vectors.
    #[must_use]
    pub fn vector(name: &str, location: Location, data: &[Vec3]) -> Self {
        let mut flat = Vec::with_capacity(data.len() * 3);
        for vector in data {
            flat.extend_from_slice(vector);
        }
        Self {
            name: name.to_owned(),
            location,
            components: 3,
            data: flat,
        }
    }

    /// Returns the number of entities the field covers
    /// (`data.len() / components`; 0 when `components` is 0).
    #[must_use]
    pub fn n_entities(&self) -> usize {
        self.data.len().checked_div(self.components).unwrap_or(0)
    }

    /// Returns the components of one entity; an out-of-range entity yields an
    /// empty slice.
    #[must_use]
    pub fn get(&self, entity: usize) -> &[f64] {
        let components = self.components.max(1);
        match entity
            .checked_mul(components)
            .and_then(|start| start.checked_add(components))
        {
            Some(end) => self.data.get(end - components..end).unwrap_or(&[]),
            None => &[],
        }
    }

    /// Per-entity magnitude. For a 1-component field this is the value itself;
    /// otherwise the Euclidean norm over all components of the entity.
    /// Non-finite values propagate (`NaN` yields `NaN`).
    #[must_use]
    pub fn magnitude(&self) -> Vec<f64> {
        if self.components <= 1 {
            return self.data.clone();
        }
        self.data
            .chunks_exact(self.components)
            .map(|chunk| chunk.iter().map(|v| v * v).sum::<f64>().sqrt())
            .collect()
    }

    /// Returns `(min, max)` over the given zero-based component, or over the
    /// per-entity [`Field::magnitude`] when `component` is `None`.
    /// Non-finite values are ignored so that one `NaN` cannot blank a whole
    /// color scale; a field without any finite value (or an empty field, or an
    /// out-of-range component) yields `(0.0, 0.0)`.
    #[must_use]
    pub fn range(&self, component: Option<usize>) -> (f64, f64) {
        let components = self.components.max(1);
        match component {
            Some(index) if index < components => {
                range_of(self.data.iter().skip(index).step_by(components).copied())
            }
            Some(_) => (0.0, 0.0),
            None if components <= 1 => range_of(self.data.iter().copied()),
            None => range_of(
                self.data
                    .chunks_exact(components)
                    .map(|chunk| chunk.iter().map(|v| v * v).sum::<f64>().sqrt()),
            ),
        }
    }
}

fn range_of(values: impl Iterator<Item = f64>) -> (f64, f64) {
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for value in values {
        if value.is_finite() {
            if value < min {
                min = value;
            }
            if value > max {
                max = value;
            }
        }
    }
    if min > max { (0.0, 0.0) } else { (min, max) }
}

/// One result snapshot: a load case, mode, or saved time step
/// (contracts §12.1).
#[derive(Debug, Clone)]
pub struct ResultStep {
    /// Step identifier used for directories and file names, e.g. `"static"`,
    /// `"mode_001"`, `"t_000010"`, `"final"`.
    pub id: String,
    /// Human-readable label, e.g. `"Mode 1 — 417.8 Hz"`, `"t = 10 s"`.
    pub label: String,
    /// Physical time [s] for transient steps.
    pub time: Option<f64>,
    /// Natural frequency [Hz] for modal steps.
    pub frequency_hz: Option<f64>,
    /// Fields of this step.
    pub fields: Vec<Field>,
}

/// A linear unstructured mesh with VTK cell types (contracts §2.3), used for
/// CFD and general visualization.
///
/// Cell `i` owns `connectivity[offsets[i]..offsets[i + 1]]`; `offsets` has
/// `n_cells + 1` entries. Cell types are VTK numbers: 10 tet, 12 hex, 13
/// wedge, 14 pyramid, 5 triangle, 9 quad, 7 polygon.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct UnstructuredMesh {
    /// Point coordinates [m].
    pub points: Vec<Vec3>,
    /// Flattened cell connectivity (point indices).
    pub connectivity: Vec<u32>,
    /// Cell start offsets into [`UnstructuredMesh::connectivity`];
    /// length = number of cells + 1.
    pub offsets: Vec<u32>,
    /// VTK cell type of each cell.
    pub cell_types: Vec<u8>,
}

impl UnstructuredMesh {
    /// Returns the number of cells (the length of [`UnstructuredMesh::cell_types`]).
    #[must_use]
    pub fn n_cells(&self) -> usize {
        self.cell_types.len()
    }
}

/// One CFD boundary patch (contracts §2.3, from `foamToVTK` POLYDATA).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfacePatch {
    /// Patch name (e.g. the OpenFOAM patch name).
    pub name: String,
    /// The patch's own polygon mesh (cell types 5/9/7).
    pub mesh: UnstructuredMesh,
    /// Point-data fields carried on the patch.
    pub point_fields: Vec<Field>,
    /// Cell-data fields carried on the patch.
    pub cell_fields: Vec<Field>,
}

/// The mesh a result set refers to (contracts §12.1).
#[derive(Debug, Clone)]
pub enum ResultMesh {
    /// A quadratic tetrahedral FEM mesh.
    Tet10(Arc<Mesh>),
    /// An unstructured CFD/visualization mesh with its boundary patches.
    Unstructured {
        /// The internal (volume) mesh.
        internal: Arc<UnstructuredMesh>,
        /// Boundary patches carrying their own fields.
        patches: Vec<SurfacePatch>,
    },
}

/// A complete analysis result: kind, mesh, steps, and summary
/// (contracts §12.1).
#[derive(Debug, Clone)]
pub struct ResultSet {
    /// Which analysis produced these results.
    pub analysis: AnalysisKind,
    /// The mesh the fields refer to.
    pub mesh: ResultMesh,
    /// One entry per result snapshot.
    pub steps: Vec<ResultStep>,
    /// The summary also stored as `summary.json`.
    pub summary: Summary,
}

// `Summary` is re-exported here for convenience because `ResultSet` carries it.
pub use crate::summary::Summary;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scalar_and_vector_constructors() {
        let scalar = Field::scalar("von_mises", Location::Node, vec![1.0, 2.0, 3.0]);
        assert_eq!(scalar.components, 1);
        assert_eq!(scalar.n_entities(), 3);
        assert_eq!(scalar.get(1), &[2.0]);

        let vector = Field::vector(
            "displacement",
            Location::Node,
            &[[1.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
        );
        assert_eq!(vector.components, 3);
        assert_eq!(vector.n_entities(), 2);
        assert_eq!(vector.get(0), &[1.0, 0.0, 0.0]);
        assert_eq!(vector.get(2), &[] as &[f64]);
        assert_eq!(vector.get(usize::MAX), &[] as &[f64]);
    }

    #[test]
    fn magnitude_is_euclidean_for_vectors_and_identity_for_scalars() {
        let scalar = Field::scalar("temperature", Location::Node, vec![-3.0, 4.0]);
        assert_eq!(scalar.magnitude(), vec![-3.0, 4.0]);

        let vector = Field::vector(
            "heat_flux",
            Location::Node,
            &[[3.0, 0.0, 0.0], [0.0, 0.0, 5.0]],
        );
        assert_eq!(vector.magnitude(), vec![3.0, 5.0]);
    }

    #[test]
    fn magnitude_propagates_nan() {
        let vector = Field::vector("displacement", Location::Node, &[[f64::NAN, 0.0, 0.0]]);
        assert!(vector.magnitude()[0].is_nan());
    }

    #[test]
    fn range_selects_components_and_skips_non_finite_values() {
        let field = Field {
            name: "stress".to_owned(),
            location: Location::Node,
            components: 2,
            data: vec![1.0, -5.0, 3.0, f64::NAN, -2.0, 7.0],
        };
        // Component 1 holds a NaN, which must not blank the range.
        assert_eq!(field.range(Some(1)), (-5.0, 7.0));
        assert_eq!(field.range(Some(0)), (-2.0, 3.0));
        // Magnitude range over both components: the NaN-carrying entity
        // (magnitude NaN) is skipped; the others are √(1+25) and √(4+49).
        assert_eq!(
            field.range(None),
            ((1.0_f64 * 1.0 + 25.0).sqrt(), (4.0 + 49.0_f64).sqrt())
        );
        // Out-of-range component and empty field fall back to (0, 0).
        assert_eq!(field.range(Some(2)), (0.0, 0.0));
        let empty = Field::scalar("p", Location::Cell, Vec::new());
        assert_eq!(empty.range(None), (0.0, 0.0));
    }

    #[test]
    fn location_strings_match_the_serde_names() {
        for (location, name) in [
            (Location::Node, "node"),
            (Location::Element, "element"),
            (Location::Cell, "cell"),
            (Location::Point, "point"),
        ] {
            assert_eq!(location.as_str(), name);
        }
    }
}
