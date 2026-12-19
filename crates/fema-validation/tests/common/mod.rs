//! Shared helpers for the `fema-validation` integration tests (W10-13).
//!
//! Each integration test binary is its own crate, so these helpers are
//! included with `mod common;`. Not every binary uses every helper; the
//! module-level `allow(dead_code)` keeps `-D warnings` builds clean without
//! duplicating the code per test file.

#![allow(dead_code)]

use std::collections::BTreeMap;

use fema_core::Vec3;
use fema_core::assign::ElementMaterials;
use fema_core::case::Case;
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::math::{add, cross, dot, scale, sub};
use fema_core::mesh::Mesh;
use fema_post::{Field, Location, ResultMesh, ResultSet, SurfacePatch, UnstructuredMesh};

/// A case + mesh + resolved groups/materials kept alive together so a
/// [`FemInput`] can borrow from all of them.
pub struct Fixture {
    pub case: Case,
    pub mesh: Mesh,
    pub groups: ResolvedGroups,
    pub materials: ElementMaterials,
}

impl Fixture {
    /// Resolves the case's groups and inline materials against its mesh.
    pub fn new(case: Case, mesh: Mesh) -> Self {
        let groups = resolve_groups(&mesh, &case.groups).expect("cross-check groups resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline cross-check material resolves");
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }

    /// Borrows the four fixture parts as a [`FemInput`].
    pub fn input(&self) -> FemInput<'_> {
        FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
    }
}

/// Symmetric relative error of two scalars (safe when either is zero).
pub fn relative_error(actual: f64, expected: f64) -> f64 {
    let scale = actual.abs().max(expected.abs());
    if scale == 0.0 {
        0.0
    } else {
        (actual - expected).abs() / scale
    }
}

/// Parses the `forces (fx,fy,fz)` reaction blocks of a ccx `.dat` file into
/// `node id -> [fx, fy, fz]` (duplicate nodes across support NSETs carry the
/// same total nodal reaction and are stored once).
pub fn parse_force_block(dat: &str) -> BTreeMap<u32, Vec<f64>> {
    let mut out: BTreeMap<u32, Vec<f64>> = BTreeMap::new();
    let mut active = false;
    for line in dat.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("forces (fx,fy,fz)") {
            active = true;
            continue;
        }
        if !active {
            continue;
        }
        if trimmed.is_empty() {
            continue;
        }
        let tokens: Vec<&str> = trimmed.split_whitespace().collect();
        let Some(node) = tokens.first().and_then(|t| t.parse::<u32>().ok()) else {
            active = false;
            continue;
        };
        let values: Vec<f64> = tokens[1..]
            .iter()
            .filter_map(|t| t.parse::<f64>().ok())
            .collect();
        out.insert(node, values);
    }
    out
}

/// Asserts that `actual` and `expected` agree within `max_relative` using
/// `approx`'s relative comparison, including `what` context in the panic
/// message. `epsilon = f64::EPSILON` also handles exact-zero expectations.
///
/// Every call site documents why its tolerance is appropriate.
#[track_caller]
pub fn assert_rel(actual: f64, expected: f64, max_relative: f64, what: &str) {
    assert!(
        approx::relative_eq!(
            actual,
            expected,
            max_relative = max_relative,
            epsilon = f64::EPSILON
        ),
        "{what}: expected {expected:.12e}, got {actual:.12e} \
         (relative error {rel:.3e}, max_relative {max_relative:.3e})",
        rel = relative_error(actual, expected)
    );
}

/// Whether an imported CFD field is located on mesh points or mesh cells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldBasis {
    /// Per-point data (`Location::Point`).
    Point,
    /// Per-cell data (`Location::Cell`).
    Cell,
}

impl FieldBasis {
    /// Validates a dynamic field location for unstructured CFD results.
    ///
    /// Only `Location::Point` and `Location::Cell` are meaningful on
    /// [`UnstructuredMesh`]; FEM locations (`Node`/`Element`) are rejected
    /// explicitly instead of being silently treated as point data.
    #[track_caller]
    pub fn from_location(location: Location, context: &str) -> Self {
        match location {
            Location::Point => Self::Point,
            Location::Cell => Self::Cell,
            unexpected => panic!(
                "{context}: unsupported unstructured CFD field location {unexpected:?}; \
                 expected Location::Point or Location::Cell"
            ),
        }
    }

    /// Returns whether the field is point-based.
    #[must_use]
    pub fn is_point(self) -> bool {
        matches!(self, Self::Point)
    }

    /// Number of entities the mesh provides for this field basis.
    #[must_use]
    pub fn n_entities(self, mesh: &UnstructuredMesh) -> usize {
        match self {
            Self::Point => mesh.points.len(),
            Self::Cell => mesh.n_cells(),
        }
    }

    /// Human-readable entity kind for diagnostics.
    #[must_use]
    pub fn entity_name(self) -> &'static str {
        match self {
            Self::Point => "point",
            Self::Cell => "cell",
        }
    }
}

/// Selects the first field named `name` with `components` components,
/// preferring point data over cell data, validates its location and entity
/// count against `mesh`, and returns it with its [`FieldBasis`].
#[track_caller]
fn select_field<'a>(
    candidates: &[&'a Field],
    mesh: &UnstructuredMesh,
    name: &str,
    components: usize,
    context: &str,
) -> (&'a Field, FieldBasis) {
    let matching: Vec<&'a Field> = candidates
        .iter()
        .copied()
        .filter(|field| field.name == name && field.components == components)
        .collect();
    let field = matching
        .iter()
        .copied()
        .find(|field| field.location == Location::Point)
        .or_else(|| {
            matching
                .iter()
                .copied()
                .find(|field| field.location == Location::Cell)
        })
        .or_else(|| matching.first().copied())
        .unwrap_or_else(|| {
            let available: Vec<_> = candidates
                .iter()
                .map(|field| (field.name.as_str(), field.location, field.components))
                .collect();
            panic!(
                "{context}: no '{name}' field with {components} component(s); available: {available:?}"
            )
        });
    let basis = FieldBasis::from_location(field.location, context);
    let expected = basis.n_entities(mesh);
    assert_eq!(
        field.n_entities(),
        expected,
        "{context}: field '{}' ({:?}) has {} entities but the mesh has {expected} {}-based entities",
        field.name,
        field.location,
        field.n_entities(),
        basis.entity_name()
    );
    (field, basis)
}

/// Looks up the named field in a step's field list, validates its location
/// (`Point` or `Cell` only) and entity count against `mesh`, and returns it
/// with its [`FieldBasis`].
#[track_caller]
pub fn find_field<'a>(
    fields: &'a [Field],
    mesh: &UnstructuredMesh,
    name: &str,
    components: usize,
    context: &str,
) -> (&'a Field, FieldBasis) {
    let candidates: Vec<&'a Field> = fields.iter().collect();
    select_field(&candidates, mesh, name, components, context)
}

/// Looks up the named field on a boundary patch (`point_fields` preferred
/// over `cell_fields`), validates its location (`Point` or `Cell` only) and
/// entity count against the patch mesh.
#[track_caller]
pub fn find_patch_field<'a>(
    patch: &'a SurfacePatch,
    name: &str,
    components: usize,
) -> (&'a Field, FieldBasis) {
    let candidates: Vec<&'a Field> = patch
        .point_fields
        .iter()
        .chain(patch.cell_fields.iter())
        .collect();
    let context = format!("patch '{}'", patch.name);
    select_field(&candidates, &patch.mesh, name, components, &context)
}

/// Finds the named boundary patch in an unstructured CFD result.
#[track_caller]
pub fn find_result_patch<'a>(result: &'a ResultSet, name: &str) -> &'a SurfacePatch {
    let ResultMesh::Unstructured { patches, .. } = &result.mesh else {
        panic!("CFD result must carry ResultMesh::Unstructured");
    };
    patches
        .iter()
        .find(|patch| patch.name == name)
        .unwrap_or_else(|| {
            panic!(
                "result patches do not include '{name}'; present: {:?}",
                patches
                    .iter()
                    .map(|patch| patch.name.as_str())
                    .collect::<Vec<_>>()
            )
        })
}

/// Returns the 3-vector stored at entity `index` of a point- or cell-based
/// vector field on an unstructured patch.
fn field_vector_at(field: &Field, index: usize, patch_name: &str) -> Vec3 {
    let values = field.get(index);
    assert_eq!(
        values.len(),
        3,
        "patch '{patch_name}': field '{}' entity {index} has {} components, expected 3",
        field.name,
        values.len()
    );
    [values[0], values[1], values[2]]
}

/// Signed net volumetric flux `∫ U · n dA` [m³/s] through a boundary patch
/// for the vector field named `field_name`.
///
/// Every polygon is fan-triangulated from its first vertex. For a point field
/// the velocity is linearly interpolated over each triangle, so the exact
/// triangle integral is `dot((u0 + u1 + u2)/3, area_vector_triangle)` (the
/// vertex mean equals the centroid value of the linear field). For a cell
/// field the cell value is constant over the polygon and multiplies the
/// summed fan area vectors. Signed triangle contributions are accumulated
/// over the whole patch; callers take `abs()` only of the net total so
/// oppositely oriented faces cancel instead of adding in magnitude.
#[track_caller]
pub fn patch_signed_volume_flux(patch: &SurfacePatch, field_name: &str) -> f64 {
    let (field, basis) = find_patch_field(patch, field_name, 3);
    let mesh = &patch.mesh;
    let vector_at = |index: usize| field_vector_at(field, index, &patch.name);
    let mut flux = 0.0_f64;
    for cell in 0..mesh.n_cells() {
        let start = *mesh.offsets.get(cell).unwrap_or_else(|| {
            panic!(
                "patch '{}': cell {cell} has no start offset entry",
                patch.name
            )
        }) as usize;
        let end = *mesh.offsets.get(cell + 1).unwrap_or_else(|| {
            panic!(
                "patch '{}': cell {cell} has no end offset entry",
                patch.name
            )
        }) as usize;
        let connectivity = mesh.connectivity.get(start..end).unwrap_or_else(|| {
            panic!(
                "patch '{}': cell {cell} connectivity range {start}..{end} is out of bounds",
                patch.name
            )
        });
        if connectivity.len() < 3 {
            continue;
        }
        let origin_index = connectivity[0] as usize;
        let point = |index: usize| {
            *mesh.points.get(index).unwrap_or_else(|| {
                panic!(
                    "patch '{}': cell {cell} references point {index} beyond {} points",
                    patch.name,
                    mesh.points.len()
                )
            })
        };
        let origin = point(origin_index);
        for pair in connectivity[1..].windows(2) {
            let i1 = pair[0] as usize;
            let i2 = pair[1] as usize;
            let normal_area = scale(cross(sub(point(i1), origin), sub(point(i2), origin)), 0.5);
            let velocity = match basis {
                FieldBasis::Point => {
                    let u0 = vector_at(origin_index);
                    let u1 = vector_at(i1);
                    let u2 = vector_at(i2);
                    scale(add(add(u0, u1), u2), 1.0 / 3.0)
                }
                FieldBasis::Cell => vector_at(cell),
            };
            flux += dot(velocity, normal_area);
        }
    }
    assert!(
        flux.is_finite(),
        "patch '{}': net volumetric flux from field '{field_name}' is not finite ({flux})",
        patch.name
    );
    flux
}

/// Magnitude `|∫ U · n dA|` [m³/s] of the signed net volumetric flux through
/// a boundary patch (see [`patch_signed_volume_flux`]).
#[track_caller]
pub fn patch_volume_flux(patch: &SurfacePatch, field_name: &str) -> f64 {
    patch_signed_volume_flux(patch, field_name).abs()
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::Vec3;
    use fema_post::{Field, Location, PRESSURE, SurfacePatch, UnstructuredMesh, VELOCITY};

    use super::{find_field, find_patch_field, patch_signed_volume_flux, patch_volume_flux};

    fn single_quad_patch(points: Vec<Vec3>, point_fields: Vec<Field>) -> SurfacePatch {
        SurfacePatch {
            name: "test_patch".to_owned(),
            mesh: UnstructuredMesh {
                points,
                connectivity: vec![0, 1, 2, 0, 2, 3],
                offsets: vec![0, 3, 6],
                cell_types: vec![5, 5],
            },
            point_fields,
            cell_fields: Vec::new(),
        }
    }

    #[test]
    fn triangle_fan_point_flux_integrates_linear_field_exactly() {
        // Non-parallelogram quad. For U = (0, 0, z(U)):
        //   triangle (0,1,2): area_vec_z = 1.0, mean U_z = (0+1+4)/3
        //   triangle (0,2,3): area_vec_z = 0.3, mean U_z = (0+4+2)/3
        // The old polygon-mean * polygon-area shortcut gives 1.3 * 1.75.
        let patch = single_quad_patch(
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 2.0, 0.0],
                [0.2, 1.0, 0.0],
            ],
            vec![Field::vector(
                VELOCITY,
                Location::Point,
                &[
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [0.0, 0.0, 4.0],
                    [0.0, 0.0, 2.0],
                ],
            )],
        );
        let expected = 1.0 * (0.0 + 1.0 + 4.0) / 3.0 + 0.3 * (0.0 + 4.0 + 2.0) / 3.0;
        assert_relative_eq!(
            patch_signed_volume_flux(&patch, VELOCITY),
            expected,
            epsilon = 1e-12
        );
        assert_relative_eq!(
            patch_volume_flux(&patch, VELOCITY),
            expected,
            epsilon = 1e-12
        );
    }

    #[test]
    fn signed_flux_is_net_sum_before_abs() {
        // Two equal-area triangles with opposite orientations and identical
        // normal velocity cancel in the signed net flux.
        let patch = SurfacePatch {
            name: "opposed".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2, 0, 2, 1],
                offsets: vec![0, 3, 6],
                cell_types: vec![5, 5],
            },
            point_fields: vec![Field::vector(
                VELOCITY,
                Location::Point,
                &[[0.0, 0.0, 1.0]; 3],
            )],
            cell_fields: Vec::new(),
        };
        assert_relative_eq!(
            patch_signed_volume_flux(&patch, VELOCITY),
            0.0,
            epsilon = 1e-12
        );
        assert_relative_eq!(patch_volume_flux(&patch, VELOCITY), 0.0, epsilon = 1e-12);
    }

    #[test]
    fn cell_field_flux_uses_cell_value_over_polygon() {
        let mut patch = single_quad_patch(
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 2.0, 0.0],
                [0.2, 1.0, 0.0],
            ],
            Vec::new(),
        );
        patch.cell_fields = vec![Field::vector(
            VELOCITY,
            Location::Cell,
            &[[0.0, 0.0, 3.0], [0.0, 0.0, 3.0]],
        )];
        // Polygon area vector is 1.0 + 0.3 = 1.3 in +z; constant U_z = 3.
        assert_relative_eq!(
            patch_signed_volume_flux(&patch, VELOCITY),
            3.9,
            epsilon = 1e-12
        );
    }

    #[test]
    #[should_panic(expected = "unsupported unstructured CFD field location Node")]
    fn field_lookup_rejects_fem_node_location() {
        let mesh = UnstructuredMesh {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            connectivity: vec![0, 1],
            offsets: vec![0, 2],
            cell_types: vec![1],
        };
        let fields = vec![Field::scalar(PRESSURE, Location::Node, vec![1.0, 2.0])];
        let _ = find_field(&fields, &mesh, PRESSURE, 1, "test step");
    }

    #[test]
    #[should_panic(expected = "unsupported unstructured CFD field location Element")]
    fn field_lookup_rejects_fem_element_location() {
        let mesh = UnstructuredMesh {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            connectivity: vec![0, 1],
            offsets: vec![0, 2],
            cell_types: vec![1],
        };
        let fields = vec![Field::scalar(PRESSURE, Location::Element, vec![1.0])];
        let _ = find_field(&fields, &mesh, PRESSURE, 1, "test step");
    }

    #[test]
    #[should_panic(
        expected = "patch 'test_patch': unsupported unstructured CFD field location Node"
    )]
    fn patch_field_lookup_rejects_fem_node_location() {
        let patch = SurfacePatch {
            name: "test_patch".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: vec![Field::vector(VELOCITY, Location::Node, &[[0.0, 0.0, 1.0]])],
            cell_fields: Vec::new(),
        };
        let _ = find_patch_field(&patch, VELOCITY, 3);
    }
}
