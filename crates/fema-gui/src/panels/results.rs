//! Results panel — task M4-17; contour controls & legend — task M4-18.
//!
//! Thin wrapper around [`crate::results_view`] plus the contour-plot UI:
//! component/colormap/range controls and the vertical color legend overlay.
//! The pure color mapping helper [`contour_colors`] implements the
//! contracts §12.6 convention shared with the report rasterizer (M2-13).

use egui::{Align2, Color32, FontId, Rect, RichText, Stroke, Ui, pos2, vec2};
use fema_core::ids::{NodeIdx, Vec3};
use fema_post::names;
use fema_post::results::{Field, Location, ResultMesh, UnstructuredMesh};
use fema_post::viz::{ColorScale, Colormap};

use crate::state::{AppState, ContourSettings, DisplayMode, LoadedResults};

/// Sentinel [`ContourSettings::component`] value meaning "vector magnitude"
/// (converted to `None` for [`contour_colors`]).
pub const MAGNITUDE_COMPONENT: usize = usize::MAX;

/// Number of tick intervals drawn on the color legend (`n + 1` labels).
pub const LEGEND_TICKS: usize = 5;

// ---------------------------------------------------------------------------
// Pure contour helpers (no egui; unit-tested headlessly)
// ---------------------------------------------------------------------------

/// Maps [`ContourSettings::component`] to the [`contour_colors`] selector:
/// `None` = magnitude, `Some(index)` = that component column.
#[must_use]
pub fn contour_component(settings: &ContourSettings) -> Option<usize> {
    (settings.component != MAGNITUDE_COMPONENT).then_some(settings.component)
}

/// Like [`contour_component`] but also treats an out-of-range component
/// index as the magnitude, matching [`Field::range`]'s `None` convention.
#[must_use]
pub fn contour_component_for_field(field: &Field, settings: &ContourSettings) -> Option<usize> {
    let components = field.components.max(1);
    match contour_component(settings) {
        Some(index) if index < components => Some(index),
        _ => None,
    }
}

/// Converts [`ContourSettings::bands`] into [`ColorScale::bands`]: `0`/`1`
/// mean continuous, `>= 2` quantizes into that many bands.
#[must_use]
pub fn contour_bands(bands: usize) -> Option<u32> {
    if bands >= 2 {
        Some(u32::try_from(bands).unwrap_or(u32::MAX))
    } else {
        None
    }
}

/// Builds the [`ColorScale`] for the current contour settings and field.
///
/// Auto range (`settings.auto_range`) derives `min`/`max` from the selected
/// component or magnitude via [`Field::range`]; manual range uses
/// `settings.min`/`settings.max`.
#[must_use]
pub fn contour_color_scale(field: &Field, settings: &ContourSettings) -> ColorScale {
    let component = contour_component_for_field(field, settings);
    let (min, max) = if settings.auto_range {
        field.range(component)
    } else {
        (settings.min, settings.max)
    };
    ColorScale {
        min,
        max,
        colormap: settings.colormap,
        bands: contour_bands(settings.bands),
    }
}

/// Per-skin-vertex contour colors (contracts §12.6, M4-18).
///
/// For each of the `n_vertices` skin vertices, the mesh node is
/// `node_of_vertex[v]`; the value is the selected component of the nodal
/// `field` at that node (`component == None` selects the per-node magnitude,
/// matching [`Field::range`]'s `None` convention). Values map through `cs`
/// ([`ColorScale::color`], which clamps out-of-range values to the endpoint
/// colors). Missing vertices/nodes, out-of-range components and non-finite
/// values map to the low end of `cs`.
///
/// This pure helper supports valid nodal inputs. `Element`/`Cell` fields
/// have no per-vertex value in this signature and therefore map every vertex
/// to the low end; active contour code validates the field/source with
/// [`contour_field_support`] and uses the source-aware helpers
/// ([`active_contour_colors`]) to sample unstructured volume `Cell` fields
/// and patch-local fields instead of applying this helper to them (W10-6).
#[must_use]
pub fn contour_colors(
    field: &Field,
    component: Option<usize>,
    cs: &ColorScale,
    n_vertices: usize,
    node_of_vertex: &[NodeIdx],
) -> Vec<[u8; 3]> {
    let components = field.components.max(1);
    let nodal = matches!(field.location, Location::Node | Location::Point);
    (0..n_vertices)
        .map(|vertex| {
            let value = if nodal {
                node_of_vertex
                    .get(vertex)
                    .map(|&node| entity_value(field, node as usize, component, components))
                    .filter(|value| value.is_finite())
                    .unwrap_or(cs.min)
            } else {
                cs.min
            };
            cs.color(value)
        })
        .collect()
}

/// Why a result field cannot be contoured on the loaded skin (W9-12).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContourUnsupported {
    /// Unstructured (CFD) results: kept for compatibility with earlier
    /// callers; unsupported entity data on an unstructured mesh is reported
    /// as [`ContourUnsupported::NonNodal`] or
    /// [`ContourUnsupported::InvalidMapping`] now that nodal Point fields
    /// are contoured through `skin_from_unstructured`.
    UnstructuredMesh,
    /// The field is entity-located (`Element`, or `Cell` on a Tet10 result)
    /// and cannot be mapped to skin vertices.
    NonNodal {
        /// The field's entity location.
        location: Location,
    },
    /// The field is malformed, or the skin's vertex -> node mapping is
    /// incomplete, does not match the mesh geometry, or points outside the
    /// field's nodal data.
    InvalidMapping,
}

impl std::fmt::Display for ContourUnsupported {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UnstructuredMesh => write!(
                f,
                "contour coloring is disabled for this unstructured result mesh \
                 (neutral colors shown)"
            ),
            Self::NonNodal { location } => write!(
                f,
                "contour coloring cannot map {} data to skin vertices on this \
                 result mesh (neutral colors shown)",
                location.as_str()
            ),
            Self::InvalidMapping => write!(
                f,
                "contour coloring needs a complete vertex-to-node mapping into \
                 this field's nodal data (neutral colors shown)"
            ),
        }
    }
}

/// Checks whether contour colors may be applied to `field` on `results`
/// (W9-12, extended W10-6).
///
/// Supported sources:
///
/// * Tet10 result meshes: nodal `Node`/`Point` fields whose skin
///   `node_of_vertex` mapping covers every skin vertex, stays within the
///   field's entity count and agrees with the mesh point positions (ordinary
///   behavior unchanged).
/// * Unstructured CFD result meshes:
///   - volume `Point`/`Node` fields from the displayed step (`U`, `T`, …)
///     mapped through the remapped global volume point ids
///     ([`fema_post::viz::remap_skin_to_internal_points`]); matching entity
///     count and positions are required, and unmatched `u32::MAX` entries are
///     invalid;
///   - volume `Cell` fields (`p`, turbulence scalars, …) with entity count
///     equal to the volume mesh cell count, sampled at the nearest cell
///     centre;
///   - patch-local point/cell fields present only on boundary patches
///     (`yPlus`, `wallShearStress`, …), validated via patch order and
///     `tri_face` tags. Multiple patches sharing one canonical name are
///     aggregated per patch; patches lacking the field fall back to the
///     scale minimum.
///   - `Element` fields are always rejected.
///
/// Unsupported fields keep the neutral/default scene colors instead of
/// painting mis-indexed data.
///
/// # Errors
/// Returns the reason `field` cannot be contoured.
pub fn contour_field_support(
    results: &LoadedResults,
    field: &Field,
) -> Result<(), ContourUnsupported> {
    if field.components == 0 || !field.data.len().is_multiple_of(field.components) {
        return Err(ContourUnsupported::InvalidMapping);
    }
    match &results.set.mesh {
        ResultMesh::Tet10(mesh) => {
            if !matches!(field.location, Location::Node | Location::Point) {
                return Err(ContourUnsupported::NonNodal {
                    location: field.location,
                });
            }
            let n_entities = field.n_entities();
            let skin = &results.skin;
            validate_skin_index_shape(skin)?;
            if skin
                .node_of_vertex
                .iter()
                .any(|&node| node as usize >= n_entities)
            {
                return Err(ContourUnsupported::InvalidMapping);
            }
            let diagonal = mesh.bbox().diagonal();
            let tolerance = if diagonal.is_finite() && diagonal > 0.0 {
                1.0e-9 * diagonal
            } else {
                1.0e-12
            };
            for (vertex, &node) in skin.node_of_vertex.iter().enumerate() {
                let Some(&node_position) = mesh.nodes.get(node as usize) else {
                    return Err(ContourUnsupported::InvalidMapping);
                };
                if !same_point(skin.positions[vertex], node_position, tolerance) {
                    return Err(ContourUnsupported::InvalidMapping);
                }
            }
            Ok(())
        }
        ResultMesh::Unstructured { internal, patches } => {
            if field.location == Location::Element {
                return Err(ContourUnsupported::NonNodal {
                    location: Location::Element,
                });
            }
            validate_skin_index_shape(&results.skin)?;
            // W10-9: unmatched remap sentinels (u32::MAX) and any mapping
            // whose vertex no longer agrees with the volume point position
            // are invalid for every unstructured contour source.
            validate_unstructured_remap(&results.skin, internal)?;

            if crate::results_view::step_field(&results.set, results.step, &field.name).is_some() {
                match field.location {
                    Location::Node | Location::Point => {
                        if field.n_entities() != internal.points.len() {
                            return Err(ContourUnsupported::InvalidMapping);
                        }
                        Ok(())
                    }
                    Location::Cell => {
                        if field.n_entities() != internal.n_cells() || cell_grid(internal).is_none()
                        {
                            return Err(ContourUnsupported::InvalidMapping);
                        }
                        Ok(())
                    }
                    Location::Element => unreachable!("Element rejected above"),
                }
            } else {
                validate_patch_field_support(results, field, patches)
            }
        }
    }
}

/// Skin arrays must be parallel and every triangle vertex must reference a
/// valid skin position.
fn validate_skin_index_shape(skin: &fema_post::viz::SkinMesh) -> Result<(), ContourUnsupported> {
    if skin.node_of_vertex.len() != skin.positions.len()
        || skin
            .triangles
            .iter()
            .flatten()
            .any(|&vertex| vertex as usize >= skin.positions.len())
    {
        return Err(ContourUnsupported::InvalidMapping);
    }
    Ok(())
}

/// Verifies an unstructured skin's `node_of_vertex` remap against the volume
/// points: no `u32::MAX` unmatched sentinel, every index in range, and every
/// vertex position equal to its mapped global point within tolerance.
fn validate_unstructured_remap(
    skin: &fema_post::viz::SkinMesh,
    internal: &UnstructuredMesh,
) -> Result<(), ContourUnsupported> {
    let diagonal = fema_core::math::Aabb::from_points(&internal.points).diagonal();
    let tolerance = if diagonal.is_finite() && diagonal > 0.0 {
        1.0e-9 * diagonal
    } else {
        1.0e-12
    };
    for (vertex, &node) in skin.node_of_vertex.iter().enumerate() {
        if node == u32::MAX {
            return Err(ContourUnsupported::InvalidMapping);
        }
        let Some(&point) = internal.points.get(node as usize) else {
            return Err(ContourUnsupported::InvalidMapping);
        };
        if !same_point(skin.positions[vertex], point, tolerance) {
            return Err(ContourUnsupported::InvalidMapping);
        }
    }
    Ok(())
}

/// Cumulative vertex ranges of each patch in the concatenated
/// `skin_from_unstructured` layout, plus validation that positions and
/// `tri_face` tags agree with the patch meshes.
fn patch_vertex_ranges(
    patches: &[fema_post::results::SurfacePatch],
    skin: &fema_post::viz::SkinMesh,
) -> Result<Vec<(usize, usize)>, ContourUnsupported> {
    let mut ranges = Vec::with_capacity(patches.len());
    let mut base = 0usize;
    for patch in patches {
        let n_points = patch.mesh.points.len();
        let end = base
            .checked_add(n_points)
            .ok_or(ContourUnsupported::InvalidMapping)?;
        if end > skin.positions.len() {
            return Err(ContourUnsupported::InvalidMapping);
        }
        let diagonal = fema_core::math::Aabb::from_points(&patch.mesh.points).diagonal();
        let tolerance = if diagonal.is_finite() && diagonal > 0.0 {
            1.0e-9 * diagonal
        } else {
            1.0e-12
        };
        for (local, &point) in patch.mesh.points.iter().enumerate() {
            if !same_point(skin.positions[base + local], point, tolerance) {
                return Err(ContourUnsupported::InvalidMapping);
            }
        }
        ranges.push((base, end));
        base = end;
    }
    if base != skin.positions.len() || skin.tri_face.len() < skin.triangles.len() {
        return Err(ContourUnsupported::InvalidMapping);
    }
    for (triangle, &tag) in skin.triangles.iter().zip(&skin.tri_face) {
        let patch_index = (tag as usize)
            .checked_sub(1)
            .ok_or(ContourUnsupported::InvalidMapping)?;
        let &(start, end) = ranges
            .get(patch_index)
            .ok_or(ContourUnsupported::InvalidMapping)?;
        if triangle
            .iter()
            .any(|&vertex| (vertex as usize) < start || (vertex as usize) >= end)
        {
            return Err(ContourUnsupported::InvalidMapping);
        }
    }
    Ok(ranges)
}

/// Validates a patch-only field (not present in the step): at least one patch
/// carries a field in the matching point/cell category, all such fields have
/// the expected entity count/location, and the patch skin layout matches.
fn validate_patch_field_support(
    results: &LoadedResults,
    field: &Field,
    patches: &[fema_post::results::SurfacePatch],
) -> Result<(), ContourUnsupported> {
    let want_point = matches!(field.location, Location::Node | Location::Point);
    let want_cell = field.location == Location::Cell;
    if !want_point && !want_cell {
        return Err(ContourUnsupported::NonNodal {
            location: field.location,
        });
    }
    let refs = crate::results_view::patch_fields(&results.set, &field.name);
    if refs.is_empty() {
        return Err(ContourUnsupported::InvalidMapping);
    }
    patch_vertex_ranges(patches, &results.skin)?;
    let mut matched = false;
    for reference in refs {
        let category_matches = (reference.point && want_point) || (!reference.point && want_cell);
        if !category_matches {
            continue;
        }
        matched = true;
        let patch = patches
            .get(reference.patch)
            .ok_or(ContourUnsupported::InvalidMapping)?;
        if reference.point {
            if !matches!(reference.field.location, Location::Node | Location::Point)
                || reference.field.n_entities() != patch.mesh.points.len()
            {
                return Err(ContourUnsupported::InvalidMapping);
            }
        } else if reference.field.location != Location::Cell
            || reference.field.n_entities() != patch.mesh.n_cells()
            || cell_grid(&patch.mesh).is_none()
        {
            return Err(ContourUnsupported::InvalidMapping);
        }
    }
    if matched {
        Ok(())
    } else {
        Err(ContourUnsupported::InvalidMapping)
    }
}

/// Whether two points agree within Euclidean `tolerance` (squared compare).
fn same_point(a: Vec3, b: Vec3, tolerance: f64) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz <= tolerance * tolerance
}

/// The currently selected contour field and why it cannot be painted, or
/// `None` when there is no selection or the field is supported (shown as an
/// inline note by the contour controls; W9-12).
#[must_use]
pub fn active_contour_rejection(state: &AppState) -> Option<(String, ContourUnsupported)> {
    let results = state.results.as_ref()?;
    let name = state.view.contour.field.clone()?;
    let field = selected_contour_field(results, &name)?;
    contour_field_support(results, field)
        .err()
        .map(|reason| (name, reason))
}

/// Value of `field` at one entity for the selected component (`None` =
/// magnitude), following [`Field::get`] / [`Field::magnitude`] semantics.
/// Non-finite or out-of-range values return `NaN`.
fn entity_value(field: &Field, entity: usize, component: Option<usize>, components: usize) -> f64 {
    match component {
        None if components <= 1 => field.data.get(entity).copied().unwrap_or(f64::NAN),
        None => {
            let chunk = field.get(entity);
            if chunk.len() == components {
                chunk.iter().map(|value| value * value).sum::<f64>().sqrt()
            } else {
                f64::NAN
            }
        }
        Some(index) if index < components => {
            field.get(entity).get(index).copied().unwrap_or(f64::NAN)
        }
        Some(_) => f64::NAN,
    }
}

/// Uniform nearest-neighbour grid shared by unstructured contour cell/point
/// sampling and streamline scalar resampling (W10-6/W10-7).
///
/// Entries carry their original entity id so a nearest lookup maps back to a
/// cell/point index; queries expand grid shells outward until the remaining
/// shells cannot improve the best Euclidean distance. Ties resolve to the
/// lower entity id, making sampling deterministic.
pub(crate) struct NearestGrid {
    points: Vec<Vec3>,
    ids: Vec<u32>,
    origin: Vec3,
    h: f64,
    dims: [usize; 3],
    buckets: Vec<Vec<u32>>,
}

impl NearestGrid {
    /// Builds a grid from `(entity_id, position)` entries; non-finite
    /// positions are ignored. Returns `None` when no entry is usable.
    pub(crate) fn new(entries: impl IntoIterator<Item = (u32, Vec3)>) -> Option<Self> {
        let entries: Vec<(u32, Vec3)> = entries
            .into_iter()
            .filter(|(_, point)| point.iter().all(|coordinate| coordinate.is_finite()))
            .collect();
        if entries.is_empty() {
            return None;
        }
        let points: Vec<Vec3> = entries.iter().map(|&(_, point)| point).collect();
        let ids: Vec<u32> = entries.iter().map(|&(id, _)| id).collect();
        let bbox = fema_core::math::Aabb::from_points(&points);
        let diagonal = bbox.diagonal();
        let h = if diagonal.is_finite() && diagonal > 0.0 {
            diagonal / 64.0
        } else {
            1.0
        };
        let size = bbox.size();
        let dims: [usize; 3] = std::array::from_fn(|axis| {
            let cells = (size[axis] / h).ceil();
            if cells.is_finite() && cells >= 1.0 {
                (cells as usize).clamp(1, 64)
            } else {
                1
            }
        });
        let mut buckets = vec![Vec::new(); dims[0] * dims[1] * dims[2]];
        for (slot, &point) in points.iter().enumerate() {
            let cell: [usize; 3] = std::array::from_fn(|axis| {
                let coordinate = ((point[axis] - bbox.min[axis]) / h).floor();
                let coordinate = if coordinate.is_finite() {
                    coordinate
                } else {
                    0.0
                };
                (coordinate as i64).clamp(0, dims[axis] as i64 - 1) as usize
            });
            let index = (cell[0] * dims[1] + cell[1]) * dims[2] + cell[2];
            buckets[index].push(slot as u32);
        }
        Some(Self {
            points,
            ids,
            origin: bbox.min,
            h,
            dims,
            buckets,
        })
    }

    /// Nearest entry id to `query`, or `None` when the grid is empty or the
    /// query is non-finite.
    pub(crate) fn nearest(&self, query: Vec3) -> Option<u32> {
        if !query.iter().all(|coordinate| coordinate.is_finite()) || self.points.is_empty() {
            return None;
        }
        let base: [usize; 3] = std::array::from_fn(|axis| {
            let coordinate = ((query[axis] - self.origin[axis]) / self.h).floor();
            let coordinate = if coordinate.is_finite() {
                coordinate
            } else {
                0.0
            };
            (coordinate as i64).clamp(0, self.dims[axis] as i64 - 1) as usize
        });
        let max_shell = (0..3)
            .map(|axis| base[axis].max(self.dims[axis] - 1 - base[axis]))
            .max()
            .unwrap_or(0);
        let mut best: Option<(u32, f64)> = None;
        for shell in 0..=max_shell {
            if shell >= 1
                && let Some((_, best_d2)) = best
                && (shell as f64 - 1.0) * self.h > best_d2.sqrt()
            {
                break;
            }
            let shell_i = shell as i64;
            for cx in (base[0] as i64 - shell_i).max(0)
                ..=(base[0] as i64 + shell_i).min(self.dims[0] as i64 - 1)
            {
                for cy in (base[1] as i64 - shell_i).max(0)
                    ..=(base[1] as i64 + shell_i).min(self.dims[1] as i64 - 1)
                {
                    for cz in (base[2] as i64 - shell_i).max(0)
                        ..=(base[2] as i64 + shell_i).min(self.dims[2] as i64 - 1)
                    {
                        let chebyshev = (cx - base[0] as i64)
                            .abs()
                            .max((cy - base[1] as i64).abs())
                            .max((cz - base[2] as i64).abs());
                        if chebyshev != shell_i {
                            continue;
                        }
                        let index =
                            (cx as usize * self.dims[1] + cy as usize) * self.dims[2] + cz as usize;
                        for &slot in &self.buckets[index] {
                            let point = self.points[slot as usize];
                            let delta = [
                                point[0] - query[0],
                                point[1] - query[1],
                                point[2] - query[2],
                            ];
                            let distance2 =
                                delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2];
                            let id = self.ids[slot as usize];
                            if best.is_none_or(|(best_id, best_distance2)| {
                                distance2 < best_distance2
                                    || (distance2 == best_distance2 && id < best_id)
                            }) {
                                best = Some((id, distance2));
                            }
                        }
                    }
                }
            }
        }
        best.map(|(id, _)| id)
    }
}

/// Average of a cell's corner positions (works for all linear VTK cell types
/// in contracts §2.3). Returns `None` for malformed offsets/connectivity,
/// empty cells, out-of-range point ids or non-finite coordinates.
fn cell_center(mesh: &UnstructuredMesh, cell: usize) -> Option<Vec3> {
    let start = usize::try_from(*mesh.offsets.get(cell)?).ok()?;
    let end = usize::try_from(*mesh.offsets.get(cell + 1)?).ok()?;
    if start >= end || end > mesh.connectivity.len() {
        return None;
    }
    let corners = mesh.connectivity.get(start..end)?;
    let mut sum = [0.0_f64; 3];
    for &point_index in corners {
        let point = *mesh.points.get(point_index as usize)?;
        if !point.iter().all(|coordinate| coordinate.is_finite()) {
            return None;
        }
        for axis in 0..3 {
            sum[axis] += point[axis];
        }
    }
    let count = corners.len() as f64;
    Some([sum[0] / count, sum[1] / count, sum[2] / count])
}

/// Builds a nearest-neighbour grid over the valid cell centres of `mesh`.
/// Cell ids are original cell indices.
pub(crate) fn cell_grid(mesh: &UnstructuredMesh) -> Option<NearestGrid> {
    let entries = (0..mesh.n_cells()).filter_map(|cell| {
        let id = u32::try_from(cell).ok()?;
        Some((id, cell_center(mesh, cell)?))
    });
    NearestGrid::new(entries)
}

/// Samples `field` at arbitrary `points` on an unstructured mesh:
///
/// * `Node`/`Point` fields: nearest mesh point (requires entity count equal
///   to `mesh.points.len()`);
/// * `Cell` fields: nearest cell centre (requires entity count equal to
///   `mesh.n_cells()`);
/// * `Element` fields or wrong entity counts: `None`.
///
/// Missing/non-finite samples are `NaN`. Results use the selected component
/// (`None` = magnitude) matching [`entity_value`]. Shared by contour cell
/// sampling (W10-6) and streamline pressure/scalar sampling (W10-7).
pub(crate) fn sample_unstructured_field_at_points(
    mesh: &UnstructuredMesh,
    field: &Field,
    component: Option<usize>,
    points: &[Vec3],
) -> Option<Vec<f64>> {
    let components = field.components;
    if components == 0 || !field.data.len().is_multiple_of(components) {
        return None;
    }
    match field.location {
        Location::Node | Location::Point => {
            if field.n_entities() != mesh.points.len() {
                return None;
            }
            let entries = mesh
                .points
                .iter()
                .enumerate()
                .filter_map(|(index, &point)| Some((u32::try_from(index).ok()?, point)));
            let grid = NearestGrid::new(entries)?;
            Some(
                points
                    .iter()
                    .map(|&point| {
                        grid.nearest(point)
                            .map(|id| entity_value(field, id as usize, component, components))
                            .filter(|value| value.is_finite())
                            .unwrap_or(f64::NAN)
                    })
                    .collect(),
            )
        }
        Location::Cell => {
            if field.n_entities() != mesh.n_cells() {
                return None;
            }
            let grid = cell_grid(mesh)?;
            Some(
                points
                    .iter()
                    .map(|&point| {
                        grid.nearest(point)
                            .map(|id| entity_value(field, id as usize, component, components))
                            .filter(|value| value.is_finite())
                            .unwrap_or(f64::NAN)
                    })
                    .collect(),
            )
        }
        Location::Element => None,
    }
}

/// Finite value range of `field` for the selected component/magnitude, or
/// `None` if no finite value exists.
fn field_value_range(field: &Field, component: Option<usize>) -> Option<(f64, f64)> {
    let components = field.components.max(1);
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for entity in 0..field.n_entities() {
        let value = entity_value(field, entity, component, components);
        if value.is_finite() {
            min = min.min(value);
            max = max.max(value);
        }
    }
    (min <= max).then_some((min, max))
}

/// Auto-range of the selected field across all its unstructured sources
/// (step field or all matching patch-local fields).
fn effective_contour_range(
    results: &LoadedResults,
    field: &Field,
    component: Option<usize>,
) -> (f64, f64) {
    if matches!(results.set.mesh, ResultMesh::Tet10(_))
        || crate::results_view::step_field(&results.set, results.step, &field.name).is_some()
    {
        return field_value_range(field, component).unwrap_or((0.0, 0.0));
    }
    let want_point = matches!(field.location, Location::Node | Location::Point);
    let want_cell = field.location == Location::Cell;
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for reference in crate::results_view::patch_fields(&results.set, &field.name) {
        if !((reference.point && want_point) || (!reference.point && want_cell)) {
            continue;
        }
        if let Some((lo, hi)) = field_value_range(reference.field, component) {
            min = min.min(lo);
            max = max.max(hi);
        }
    }
    if min <= max { (min, max) } else { (0.0, 0.0) }
}

/// Source-aware color scale for the active field (patch-only fields
/// aggregate their range across all matching patches).
fn contour_scale_for_results(
    results: &LoadedResults,
    field: &Field,
    settings: &ContourSettings,
) -> ColorScale {
    let component = contour_component_for_field(field, settings);
    let (min, max) = if settings.auto_range {
        effective_contour_range(results, field, component)
    } else {
        (settings.min, settings.max)
    };
    ColorScale {
        min,
        max,
        colormap: settings.colormap,
        bands: contour_bands(settings.bands),
    }
}

/// Source-aware per-skin-vertex colors for a supported field. Nodal fields
/// use [`contour_colors`]; unstructured volume `Cell` fields sample the
/// nearest cell centre and patch-local fields map through the patch layout /
/// `tri_face` tags (W10-6). Unmatched/non-finite values fall back to
/// `cs.min`.
fn contour_colors_for_results(
    results: &LoadedResults,
    field: &Field,
    component: Option<usize>,
    cs: &ColorScale,
) -> Vec<[u8; 3]> {
    let n_vertices = results.skin.positions.len();
    let low = cs.color(cs.min);
    match &results.set.mesh {
        ResultMesh::Tet10(_) => contour_colors(
            field,
            component,
            cs,
            n_vertices,
            &results.skin.node_of_vertex,
        ),
        ResultMesh::Unstructured { internal, patches } => {
            let step_source =
                crate::results_view::step_field(&results.set, results.step, &field.name).is_some();
            if step_source {
                match field.location {
                    Location::Node | Location::Point => contour_colors(
                        field,
                        component,
                        cs,
                        n_vertices,
                        &results.skin.node_of_vertex,
                    ),
                    Location::Cell => {
                        let values = sample_unstructured_field_at_points(
                            internal,
                            field,
                            component,
                            &results.skin.positions,
                        );
                        match values {
                            Some(values) => values
                                .into_iter()
                                .map(|value| {
                                    if value.is_finite() {
                                        cs.color(value)
                                    } else {
                                        low
                                    }
                                })
                                .collect(),
                            None => vec![low; n_vertices],
                        }
                    }
                    Location::Element => vec![low; n_vertices],
                }
            } else {
                contour_colors_patch_field(results, field, component, cs, patches)
            }
        }
    }
}

/// Per-patch colors for a patch-only unstructured field: point fields map
/// directly to patch-local vertex order; cell fields sample the nearest
/// patch cell centre. Patches missing the field keep the low-end fallback.
fn contour_colors_patch_field(
    results: &LoadedResults,
    field: &Field,
    component: Option<usize>,
    cs: &ColorScale,
    patches: &[fema_post::results::SurfacePatch],
) -> Vec<[u8; 3]> {
    let n_vertices = results.skin.positions.len();
    let low = cs.color(cs.min);
    let mut colors = vec![low; n_vertices];
    let Ok(ranges) = patch_vertex_ranges(patches, &results.skin) else {
        return colors;
    };
    let want_point = matches!(field.location, Location::Node | Location::Point);
    let want_cell = field.location == Location::Cell;
    for (patch_index, patch) in patches.iter().enumerate() {
        let Some(&(base, end)) = ranges.get(patch_index) else {
            continue;
        };
        if base >= end || end > n_vertices {
            continue;
        }
        let patch_field = if want_point {
            patch.point_fields.iter().find(|candidate| {
                candidate.name == field.name
                    && matches!(candidate.location, Location::Node | Location::Point)
            })
        } else if want_cell {
            patch.cell_fields.iter().find(|candidate| {
                candidate.name == field.name && candidate.location == Location::Cell
            })
        } else {
            None
        };
        let Some(patch_field) = patch_field else {
            continue;
        };
        if want_point {
            if patch_field.n_entities() != patch.mesh.points.len() {
                continue;
            }
            let components = patch_field.components.max(1);
            for local in 0..end - base {
                let value = entity_value(patch_field, local, component, components);
                colors[base + local] = if value.is_finite() {
                    cs.color(value)
                } else {
                    low
                };
            }
        } else if let Some(values) = sample_unstructured_field_at_points(
            &patch.mesh,
            patch_field,
            component,
            &results.skin.positions[base..end],
        ) {
            for (offset, value) in values.into_iter().enumerate() {
                let slot = base + offset;
                if slot < end {
                    colors[slot] = if value.is_finite() {
                        cs.color(value)
                    } else {
                        low
                    };
                }
            }
        }
    }
    colors
}

/// Sets `settings.auto_range`; switching from auto to manual seeds
/// `settings.min`/`settings.max` from the current field range `data_range`
/// so the manual range starts where the auto range was.
pub fn set_auto_range(settings: &mut ContourSettings, auto_range: bool, data_range: (f64, f64)) {
    if settings.auto_range == auto_range {
        return;
    }
    if !auto_range {
        settings.min = data_range.0;
        settings.max = data_range.1;
    }
    settings.auto_range = auto_range;
}

/// Toggles auto/manual range (the legend click action).
pub fn toggle_auto_range(settings: &mut ContourSettings, data_range: (f64, f64)) {
    let auto_range = !settings.auto_range;
    set_auto_range(settings, auto_range, data_range);
}

/// The field named `name` of the currently displayed result step, or a
/// matching patch-local field on the unstructured CFD boundary patches
/// (step fields take priority; e.g. `p` uses the volume cell field, while
/// patch-only `yPlus` resolves to the wall patch field).
#[must_use]
pub fn selected_contour_field<'a>(results: &'a LoadedResults, name: &str) -> Option<&'a Field> {
    crate::results_view::representative_field(&results.set, results.step, name)
}

/// The [`ColorScale`] of the selected contour field/step in `state`, or
/// `None` when no results/field are selected, the field is not present in
/// the current step, or the field cannot be contoured on the loaded mesh
/// (see [`contour_field_support`]).
#[must_use]
pub fn active_contour_scale(state: &AppState) -> Option<ColorScale> {
    let results = state.results.as_ref()?;
    let name = state.view.contour.field.as_deref()?;
    let field = selected_contour_field(results, name)?;
    contour_field_support(results, field).ok()?;
    Some(contour_scale_for_results(
        results,
        field,
        &state.view.contour,
    ))
}

/// Per-skin-vertex contour colors for the selected field/step in `state`, or
/// `None` when no results/field are selected, the field is missing from the
/// current step, or [`contour_field_support`] rejects it (non-nodal
/// Element/Cell field or an invalid/unremapped vertex mapping). `None` leaves
/// the neutral/default result coloring in place (W9-12).
#[must_use]
pub fn active_contour_colors(state: &AppState) -> Option<Vec<[u8; 3]>> {
    let results = state.results.as_ref()?;
    let name = state.view.contour.field.as_deref()?;
    let field = selected_contour_field(results, name)?;
    contour_field_support(results, field).ok()?;
    let settings = &state.view.contour;
    let scale = contour_scale_for_results(results, field, settings);
    let component = contour_component_for_field(field, settings);
    Some(contour_colors_for_results(
        results, field, component, &scale,
    ))
}

// ---------------------------------------------------------------------------
// Deformed shape & mode animation helpers (M4-19)
// ---------------------------------------------------------------------------

/// The nodal 3-component displacement field used for the deformed shape of
/// the displayed result step: `mode_shape` for modal steps, `displacement`
/// for static/transient structural steps (first present suitable field).
#[must_use]
pub fn deformation_field(results: &LoadedResults) -> Option<&Field> {
    let step = results.set.steps.get(results.step)?;
    [names::MODE_SHAPE, names::DISPLACEMENT]
        .into_iter()
        .find_map(|name| {
            step.fields.iter().find(|field| {
                field.name == name
                    && field.components == 3
                    && matches!(field.location, Location::Node | Location::Point)
            })
        })
}

/// Nodal displacement sampled at every skin vertex via `node_of_vertex` (for
/// Tet10 result meshes). `None` when there is no 3-component displacement
/// field or the skin mapping is invalid.
#[must_use]
pub fn skin_displacements(results: &LoadedResults) -> Option<Vec<Vec3>> {
    if !matches!(&results.set.mesh, ResultMesh::Tet10(_)) {
        return None;
    }
    let field = deformation_field(results)?;
    let skin = &results.skin;
    if skin.node_of_vertex.len() != skin.positions.len() {
        return None;
    }
    let n_entities = field.n_entities();
    let mut displacements = Vec::with_capacity(skin.positions.len());
    for &node in &skin.node_of_vertex {
        if node as usize >= n_entities {
            return None;
        }
        let values = field.get(node as usize);
        if values.len() != 3 || !values.iter().all(|value| value.is_finite()) {
            return None;
        }
        displacements.push([values[0], values[1], values[2]]);
    }
    Some(displacements)
}

/// Auto deformation scale for the displayed result field from the skin's
/// bounding-box diagonal and max displacement magnitude (M4-19 formula).
#[must_use]
pub fn auto_scale_for_state(state: &AppState) -> Option<f64> {
    let results = state.results.as_ref()?;
    let displacements = skin_displacements(results)?;
    Some(crate::scene::auto_deform_scale(
        &results.skin.positions,
        &displacements,
    ))
}

/// Displacement amplitude factor at `time` [s]: static deformation uses
/// `1.0`, animation uses `sin(2π · display_hz · t)`.
#[must_use]
pub fn deform_factor_for_state(state: &AppState, time: f64) -> f64 {
    if state.view.animate {
        (std::f64::consts::TAU * state.view.animate_hz * time).sin()
    } else {
        1.0
    }
}

/// `true` while mode animation needs continuous repaints: the animate flag is
/// on, a result step with a displacement field is displayed, and the scale is
/// non-zero. When the flag is toggled off this returns `false` so the frame
/// loop stops requesting repaints (battery-friendly).
#[must_use]
pub fn deformation_animation_active(state: &AppState) -> bool {
    state.view.animate
        && state.view.deform_scale != 0.0
        && state.view.display == DisplayMode::Result
        && state
            .results
            .as_ref()
            .is_some_and(|results| skin_displacements(results).is_some())
}

/// Deformed positions for every skin vertex of the displayed result at
/// `time` [s], or `None` when no deformation applies (no results/displacement
/// field or an undeformed zero scale). Applies the static displacement or the
/// animated mode shape with [`crate::scene::deformed_positions_with_factor`].
#[must_use]
pub fn deformed_skin_positions(state: &AppState, time: f64) -> Option<Vec<Vec3>> {
    if state.view.deform_scale == 0.0 {
        return None;
    }
    let results = state.results.as_ref()?;
    let displacements = skin_displacements(results)?;
    let factor = deform_factor_for_state(state, time);
    Some(crate::scene::deformed_positions_with_factor(
        &results.skin.positions,
        &displacements,
        state.view.deform_scale,
        factor,
    ))
}

/// Compact human-readable legend/tick number formatting.
#[must_use]
pub fn format_legend_value(value: f64) -> String {
    if !value.is_finite() {
        return "—".to_owned();
    }
    if value == 0.0 {
        return "0".to_owned();
    }
    let magnitude = value.abs();
    if magnitude >= 1.0e4 || magnitude < 1.0e-3 {
        format!("{value:.3e}")
    } else {
        let text = format!("{value:.4}");
        text.trim_end_matches('0').trim_end_matches('.').to_owned()
    }
}

// ---------------------------------------------------------------------------
// egui UI
// ---------------------------------------------------------------------------

/// Renders the Results panel: the M4-17 content (loading, selectors,
/// summary/plots) — the selectors include the M4-18 contour controls — plus
/// the M4-25 viewport image export actions.
pub fn show(ui: &mut Ui, state: &mut AppState) {
    crate::results_view::show_panel(ui, state);
    export_controls(ui, state);
}

/// Viewport export controls (M4-25): "Export image…" saves the current 3D
/// viewport as a PNG, "Use in report" writes it under
/// `<results>/report/images/viewport_<n>.png` and regenerates the report,
/// and the checkbox toggles the optional case-name + date watermark.
///
/// The buttons only set [`AppState::export_request`]; the app shell performs
/// the capture, save dialog and report regeneration once the current frame
/// has rendered, because panels do not own the renderer.
pub fn export_controls(ui: &mut Ui, state: &mut AppState) {
    ui.add_space(6.0);
    ui.separator();
    ui.label(RichText::new("Viewport image").strong());
    ui.horizontal_wrapped(|ui| {
        if ui
            .button("Export image…")
            .on_hover_text(
                "Save the current 3D view as a PNG. View cube, legend, hover/selection \
                 highlights and colored overlay lines are not included.",
            )
            .clicked()
        {
            state.export_request = Some(crate::state::ExportAction::SaveImage);
        }
        let has_results = state.results.is_some();
        if ui
            .add_enabled(has_results, egui::Button::new("Use in report"))
            .on_hover_text(
                "Write the viewport PNG to <results>/report/images/viewport_<n>.png \
                 and regenerate the report.",
            )
            .on_disabled_hover_text("Load analysis results first.")
            .clicked()
        {
            state.export_request = Some(crate::state::ExportAction::UseInReport);
        }
    });
    ui.checkbox(&mut state.export_watermark, "Watermark (case name + date)")
        .on_hover_text(
            "Draw the case name and UTC date at the bottom-left of exported viewport images.",
        );
}

/// Contour controls shown under the field selector: component (for vectors),
/// colormap, auto/manual range with manual min/max, and bands. When the
/// selected field cannot be contoured (W9-12) an inline note explains why
/// and the controls are hidden (the scene keeps neutral colors).
pub fn contour_controls(ui: &mut Ui, state: &mut AppState) {
    let (components, data_range, name, support) = {
        let Some(results) = state.results.as_ref() else {
            return;
        };
        let Some(name) = state.view.contour.field.clone() else {
            return;
        };
        let Some(field) = selected_contour_field(results, &name) else {
            return;
        };
        let components = field.components.max(1);
        let data_range = effective_contour_range(
            results,
            field,
            contour_component_for_field(field, &state.view.contour),
        );
        let support = contour_field_support(results, field);
        (components, data_range, name, support)
    };

    ui.add_space(4.0);
    ui.separator();
    ui.label(RichText::new(format!("Contour: {name}")).strong());
    if let Err(reason) = support {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(Color32::YELLOW, "⚠");
            ui.label(reason.to_string());
        });
        return;
    }
    let settings = &mut state.view.contour;

    if components > 1 {
        let current = match contour_component(settings) {
            Some(index) if index < components => component_label(index),
            _ => "magnitude".to_owned(),
        };
        egui::ComboBox::from_label("Component")
            .selected_text(current)
            .show_ui(ui, |ui| {
                for index in 0..components {
                    let selected = settings.component == index;
                    if ui
                        .selectable_label(selected, component_label(index))
                        .clicked()
                    {
                        settings.component = index;
                    }
                }
                let is_magnitude = !matches!(
                    contour_component(settings),
                    Some(index) if index < components
                );
                if ui.selectable_label(is_magnitude, "magnitude").clicked() {
                    settings.component = MAGNITUDE_COMPONENT;
                }
            });
    }

    let mut colormap = settings.colormap;
    egui::ComboBox::from_label("Colormap")
        .selected_text(colormap_label(colormap))
        .show_ui(ui, |ui| {
            for &option in Colormap::all() {
                if ui
                    .selectable_label(option == colormap, colormap_label(option))
                    .clicked()
                {
                    colormap = option;
                }
            }
        });
    settings.colormap = colormap;

    range_controls(ui, settings, data_range);

    let mut bands = settings.bands;
    ui.horizontal(|ui| {
        ui.label("Bands");
        if ui
            .add(egui::DragValue::new(&mut bands).range(0..=256))
            .on_hover_text("0–1 = continuous; larger values quantize the contour into bands")
            .changed()
        {
            settings.bands = bands;
        }
    });
}

/// Deformed-shape & mode-animation controls (M4-19): scale slider with raw
/// value and auto-scale button, animate toggle with display-frequency slider
/// (0.5–5 Hz), and the "show original" undeformed-wireframe toggle.
pub fn deformation_controls(ui: &mut Ui, state: &mut AppState) {
    if state.results.is_none() {
        return;
    }
    let has_deformation = state
        .results
        .as_ref()
        .is_some_and(|results| skin_displacements(results).is_some());
    let auto_scale = auto_scale_for_state(state);

    ui.add_space(4.0);
    ui.separator();
    ui.label(RichText::new("Deformed shape").strong());
    if !has_deformation {
        ui.label(
            RichText::new("No nodal 3-component displacement/mode-shape field in this step.")
                .weak()
                .small(),
        );
        return;
    }

    let mut changed = false;
    let mut changed_scale = state.view.deform_scale;
    ui.horizontal_wrapped(|ui| {
        ui.label("Scale");
        if ui
            .add(egui::Slider::new(&mut changed_scale, 0.0..=100.0).logarithmic(true))
            .on_hover_text("Displacement exaggeration factor; 0 = undeformed.")
            .changed()
        {
            state.view.deform_scale = changed_scale;
            changed = true;
        }
        ui.label(format!("raw {:.3}", state.view.deform_scale));
        if let Some(auto) = auto_scale {
            if ui
                .button("Auto")
                .on_hover_text(format!("5% of model diagonal / max|u| = {auto:.4}"))
                .clicked()
            {
                state.view.deform_scale = auto;
                changed = true;
            }
            ui.label(format!("auto {auto:.3}"));
        }
    });

    if ui
        .checkbox(&mut state.view.animate, "Animate mode shape")
        .on_hover_text("Oscillate x + scale·sin(2π·f·t)·φ with the display frequency below.")
        .changed()
    {
        changed = true;
    }
    if state.view.animate {
        ui.horizontal_wrapped(|ui| {
            ui.label("Display Hz");
            if ui
                .add(egui::Slider::new(&mut state.view.animate_hz, 0.5..=5.0))
                .on_hover_text(
                    "Display oscillation frequency (independent of the real eigenfrequency).",
                )
                .changed()
            {
                changed = true;
            }
            ui.label(format!("{:.2} Hz", state.view.animate_hz));
        });
    }
    if ui
        .checkbox(&mut state.view.show_original, "Show original wireframe")
        .on_hover_text("Overlay the undeformed edge wireframe (second line buffer).")
        .changed()
    {
        changed = true;
    }
    if changed {
        state.touch_scene();
    }
}

/// Auto-range checkbox plus manual min/max `DragValue`s. While auto range is
/// on, the controls show the current data range but are disabled; toggling
/// auto off seeds the manual range from `data_range`.
pub fn range_controls(ui: &mut Ui, settings: &mut ContourSettings, data_range: (f64, f64)) {
    let mut auto_range = settings.auto_range;
    if ui.checkbox(&mut auto_range, "Auto range").changed() {
        set_auto_range(settings, auto_range, data_range);
    }

    let span = (data_range.1 - data_range.0).abs();
    let speed = if span.is_finite() && span > 0.0 {
        span * 0.01
    } else {
        0.01
    };
    let mut min = if settings.auto_range {
        data_range.0
    } else {
        settings.min
    };
    let mut max = if settings.auto_range {
        data_range.1
    } else {
        settings.max
    };
    let mut min_changed = false;
    let mut max_changed = false;
    ui.add_enabled_ui(!settings.auto_range, |ui| {
        ui.horizontal(|ui| {
            ui.label("Min");
            min_changed = ui
                .add(egui::DragValue::new(&mut min).speed(speed))
                .changed();
            ui.label("Max");
            max_changed = ui
                .add(egui::DragValue::new(&mut max).speed(speed))
                .changed();
        });
    });
    if !settings.auto_range {
        if min_changed {
            settings.min = min;
        }
        if max_changed {
            settings.max = max;
        }
    }
}

/// Paints the vertical color legend overlay in the viewport's bottom-right
/// corner (task M4-18): a colormap bar with min/max labels and tick values
/// from [`ColorScale::ticks`], click-to-toggle auto/manual range, and manual
/// min/max controls.
pub fn legend_overlay(ctx: &egui::Context, state: &mut AppState, viewport_rect: Rect) {
    if state.view.display != DisplayMode::Result {
        return;
    }
    let Some((scale, data_range)) = legend_state(state) else {
        return;
    };
    let ticks = scale.ticks(LEGEND_TICKS);
    let area = egui::Area::new(egui::Id::unique("fema_contour_legend"))
        .order(egui::Order::Foreground)
        .pivot(Align2::RIGHT_BOTTOM)
        .fixed_pos(viewport_rect.right_bottom() + vec2(-12.0, -12.0))
        .movable(false);
    area.show(ctx, |ui| {
        egui::Frame::popup(ui.style()).show(ui, |ui| {
            ui.set_max_width(150.0);
            let text_color = ui.visuals().text_color();
            let (rect, response) = ui.allocate_exact_size(vec2(128.0, 180.0), egui::Sense::click());
            draw_color_bar(ui, rect, &scale, &ticks, text_color);
            if response.clicked() {
                toggle_auto_range(&mut state.view.contour, data_range);
            }
            response.on_hover_text("Click the color bar to toggle auto/manual range");
            ui.add_space(2.0);
            range_controls(ui, &mut state.view.contour, data_range);
            ui.label(
                RichText::new(if state.view.contour.auto_range {
                    "range: auto"
                } else {
                    "range: manual"
                })
                .small(),
            );
        });
    });
}

/// Effective scale and selected-component data range for the legend.
fn legend_state(state: &AppState) -> Option<(ColorScale, (f64, f64))> {
    let results = state.results.as_ref()?;
    let name = state.view.contour.field.as_deref()?;
    let field = selected_contour_field(results, name)?;
    contour_field_support(results, field).ok()?;
    let component = contour_component_for_field(field, &state.view.contour);
    let scale = contour_scale_for_results(results, field, &state.view.contour);
    let data_range = effective_contour_range(results, field, component);
    Some((scale, data_range))
}

/// Draws the color bar (left) and its tick labels (right) into `rect`.
fn draw_color_bar(ui: &Ui, rect: Rect, scale: &ColorScale, ticks: &[f64], text_color: Color32) {
    let painter = ui.painter_at(rect);
    let bar_width = 18.0;
    let bar_rect = Rect::from_min_size(rect.min, vec2(bar_width, rect.height()));
    let steps = match scale.bands {
        Some(bands) if bands >= 2 => (bands as usize).min(128),
        _ => 64,
    };
    let span = scale.max - scale.min;
    for index in 0..steps {
        // Top of the bar is max, bottom is min.
        let t = 1.0 - (index as f64 + 0.5) / steps as f64;
        let color = if span > 0.0 && span.is_finite() {
            scale.color(scale.min + t * span)
        } else {
            scale.colormap.sample(t as f32)
        };
        let y0 = bar_rect.top() + bar_rect.height() * index as f32 / steps as f32;
        let y1 = bar_rect.top() + bar_rect.height() * (index + 1) as f32 / steps as f32;
        painter.rect_filled(
            Rect::from_min_max(pos2(bar_rect.left(), y0), pos2(bar_rect.right(), y1)),
            0.0,
            Color32::from_rgb(color[0], color[1], color[2]),
        );
    }
    painter.rect_stroke(
        bar_rect,
        0.0,
        Stroke::new(1.0, Color32::from_gray(100)),
        egui::StrokeKind::Inside,
    );
    for &value in ticks {
        let t = if span > 0.0 && span.is_finite() {
            ((value - scale.min) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let y = bar_rect.bottom() - t as f32 * bar_rect.height();
        painter.line_segment(
            [pos2(bar_rect.right(), y), pos2(bar_rect.right() + 4.0, y)],
            Stroke::new(1.0, text_color),
        );
        painter.text(
            pos2(bar_rect.right() + 6.0, y),
            Align2::LEFT_CENTER,
            format_legend_value(value),
            FontId::monospace(10.0),
            text_color,
        );
    }
}

/// Component dropdown label: x/y/z for the first three components, then
/// `c<index>`.
fn component_label(index: usize) -> String {
    match index {
        0 => "x".to_owned(),
        1 => "y".to_owned(),
        2 => "z".to_owned(),
        other => format!("component {other}"),
    }
}

/// Display name of a colormap (shared by the contour, vector-glyph and
/// streamline controls).
#[must_use]
pub fn colormap_label(colormap: Colormap) -> &'static str {
    match colormap {
        Colormap::Viridis => "Viridis",
        Colormap::Turbo => "Turbo",
        Colormap::CoolWarm => "CoolWarm",
        Colormap::Grayscale => "Grayscale",
    }
}

/// Stable numeric tag of a colormap for cache/overlay hash keys.
#[must_use]
pub(crate) fn colormap_tag(colormap: Colormap) -> u8 {
    colormap as u8
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::Arc;

    use fema_core::Mesh;
    use fema_core::case::AnalysisKind;
    use fema_post::names;
    use fema_post::results::{
        Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch, UnstructuredMesh,
    };
    use fema_post::summary::{CfdSummary, StaticSummary, Summary};
    use fema_post::viz::{SkinMesh, extract_skin};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};

    use super::*;
    use crate::results_view::contour_field_list_step;

    fn gray_scale(min: f64, max: f64) -> ColorScale {
        ColorScale {
            min,
            max,
            colormap: Colormap::Grayscale,
            bands: None,
        }
    }

    /// A unit-box Tet10 mesh.
    fn unit_box() -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        })
    }

    /// Builds [`LoadedResults`] over a Tet10 result set with `fields` in one
    /// step and an optional skin override (default: the extracted skin).
    fn loaded_tet10(mesh: Mesh, skin: Option<SkinMesh>, fields: Vec<Field>) -> LoadedResults {
        let skin = skin.unwrap_or_else(|| extract_skin(&mesh));
        LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::StructuralStatic,
                mesh: ResultMesh::Tet10(Arc::new(mesh)),
                steps: vec![ResultStep {
                    id: "static".to_owned(),
                    label: "static".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields,
                }],
                summary: Summary::StructuralStatic(StaticSummary::default()),
            }),
            skin: Arc::new(skin),
            step: 0,
        }
    }

    /// A state showing `results` with `field` selected in Result mode.
    fn state_for(results: LoadedResults, field: &str) -> AppState {
        let mut state = AppState {
            results: Some(results),
            ..AppState::for_tests()
        };
        state.view.contour.field = Some(field.to_owned());
        state.view.display = DisplayMode::Result;
        state
    }

    #[test]
    fn shared_colormap_labels_and_tags_cover_all_maps() {
        let labels: Vec<&str> = Colormap::all()
            .iter()
            .map(|&colormap| colormap_label(colormap))
            .collect();
        assert_eq!(labels, vec!["Viridis", "Turbo", "CoolWarm", "Grayscale"]);
        let tags: std::collections::BTreeSet<u8> =
            Colormap::all().iter().map(|&c| colormap_tag(c)).collect();
        assert_eq!(tags.len(), Colormap::all().len());
    }

    /// W9-12: a valid nodal linear field produces active contour colors,
    /// scale and legend state on a Tet10 skin.
    #[test]
    fn valid_nodal_field_produces_active_contour_colors() {
        let mesh = unit_box();
        let values: Vec<f64> = mesh.nodes.iter().map(|p| 100.0 * p[0]).collect();
        let field = Field::scalar(names::VON_MISES, Location::Node, values);
        let results = loaded_tet10(mesh, None, vec![field]);
        assert_eq!(
            contour_field_list_step(&results),
            vec![names::VON_MISES.to_owned()]
        );

        let state = state_for(results, names::VON_MISES);
        let colors = active_contour_colors(&state).expect("valid nodal field is contourable");
        let results = state.results.as_ref().expect("results");
        assert_eq!(colors.len(), results.skin.positions.len());
        let scale = active_contour_scale(&state).expect("scale for valid nodal field");
        assert!(legend_state(&state).is_some());
        let field = selected_contour_field(results, names::VON_MISES).expect("field");
        let expected = contour_colors(
            field,
            contour_component_for_field(field, &state.view.contour),
            &scale,
            results.skin.positions.len(),
            &results.skin.node_of_vertex,
        );
        assert_eq!(colors, expected);
        assert!(
            colors.iter().any(|&color| color != colors[0]),
            "linear nodal field varies across the skin"
        );
    }

    /// W9-12: Element/Cell fields are never indexed as nodal contours; active
    /// application yields no colors/scale and the selector excludes them.
    #[test]
    fn element_and_cell_fields_are_rejected_as_contours() {
        let mesh = unit_box();
        let n_nodes = mesh.n_nodes();
        let n_tets = mesh.n_tets();
        let nodal = Field::scalar(names::VON_MISES, Location::Node, vec![1.0; n_nodes]);
        let element = Field::scalar(names::MATERIAL_ID, Location::Element, vec![1.0; n_tets]);
        let cell = Field::scalar(names::PRESSURE, Location::Cell, vec![101_325.0; 2]);
        let results = loaded_tet10(
            mesh,
            None,
            vec![nodal.clone(), element.clone(), cell.clone()],
        );

        assert!(contour_field_support(&results, &nodal).is_ok());
        assert_eq!(
            contour_field_support(&results, &element),
            Err(ContourUnsupported::NonNodal {
                location: Location::Element
            })
        );
        assert_eq!(
            contour_field_support(&results, &cell),
            Err(ContourUnsupported::NonNodal {
                location: Location::Cell
            })
        );
        assert_eq!(
            contour_field_list_step(&results),
            vec![names::VON_MISES.to_owned()],
            "non-nodal fields are excluded from the contour field selector"
        );

        // The pure helper maps non-nodal fields to the low end, never a
        // misleading gradient.
        let scale = gray_scale(0.0, 100.0);
        let colors = contour_colors(&element, Some(0), &scale, 3, &[0, 1, 2]);
        assert!(colors.iter().all(|&color| color == scale.color(0.0)));

        // Active application falls back to neutral/default scene colors.
        let state = state_for(results, names::MATERIAL_ID);
        assert!(active_contour_colors(&state).is_none());
        assert!(active_contour_scale(&state).is_none());
        assert!(legend_state(&state).is_none());
        assert_eq!(
            active_contour_rejection(&state),
            Some((
                names::MATERIAL_ID.to_owned(),
                ContourUnsupported::NonNodal {
                    location: Location::Element
                }
            ))
        );
    }

    /// W9-12: a skin mapping index outside the field's nodal data rejects
    /// contouring instead of painting clamped/default colors as real data.
    #[test]
    fn out_of_range_mapping_is_rejected() {
        let mesh = unit_box();
        let n_nodes = mesh.n_nodes();
        let field = Field::scalar(names::VON_MISES, Location::Node, vec![1.0; n_nodes]);
        let mut skin = extract_skin(&mesh);
        skin.node_of_vertex[0] = n_nodes as u32; // one past the field's data
        let results = loaded_tet10(mesh, Some(skin), vec![field.clone()]);

        assert_eq!(
            contour_field_support(&results, &field),
            Err(ContourUnsupported::InvalidMapping)
        );
        assert!(
            contour_field_list_step(&results).is_empty(),
            "invalid mapping field is not offered in the contour selector"
        );

        let state = state_for(results, names::VON_MISES);
        assert!(active_contour_colors(&state).is_none());
        assert!(active_contour_scale(&state).is_none());
        assert!(legend_state(&state).is_none());
        assert_eq!(
            active_contour_rejection(&state),
            Some((
                names::VON_MISES.to_owned(),
                ContourUnsupported::InvalidMapping
            ))
        );
    }

    /// Builds an unstructured CFD [`LoadedResults`] with one triangle patch
    /// (patch points deliberately in a different order than the volume
    /// points, exercising the coordinate remap) and the given step fields.
    fn loaded_cfd(fields: Vec<Field>) -> LoadedResults {
        let patch = SurfacePatch {
            name: "walls".to_owned(),
            mesh: UnstructuredMesh {
                // Patch-local order 0 -> volume point 1, 1 -> volume point 0,
                // 2 -> volume point 2.
                points: vec![[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5], // VTK triangle
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let patches = vec![patch];
        let internal = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            connectivity: vec![0, 1, 2],
            offsets: vec![0, 3],
            cell_types: vec![5],
        };
        let mut skin = fema_post::viz::skin_from_unstructured(&patches);
        crate::results_view::remap_skin_to_internal_points(&mut skin, &internal);
        LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::CfdIncompressibleSteady,
                mesh: ResultMesh::Unstructured {
                    internal: Arc::new(internal),
                    patches,
                },
                steps: vec![ResultStep {
                    id: "final".to_owned(),
                    label: "final".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields,
                }],
                summary: Summary::Cfd(CfdSummary::default()),
            }),
            skin: Arc::new(skin),
            step: 0,
        }
    }

    /// M5-19: unstructured CFD Point fields are contoured on the patch skin
    /// through the remapped global volume-point indices.
    #[test]
    fn unstructured_point_field_is_contoured_on_the_patch_skin() {
        let field = Field::vector(
            names::VELOCITY,
            Location::Point,
            &[
                [0.1, 0.0, 0.0],
                [0.4, 0.0, 0.0],
                [0.2, 0.0, 0.0],
                [0.3, 0.0, 0.0],
            ],
        );
        let cell = Field::scalar(names::PRESSURE, Location::Cell, vec![101_325.0]);
        let results = loaded_cfd(vec![field.clone(), cell.clone()]);
        assert_eq!(
            results.skin.node_of_vertex,
            vec![1, 0, 2],
            "patch-local vertices remap by coordinates to volume point ids"
        );

        assert!(contour_field_support(&results, &field).is_ok());
        assert!(
            contour_field_support(&results, &cell).is_ok(),
            "unstructured volume Cell fields are sampled (W10-6)"
        );
        assert_eq!(
            contour_field_list_step(&results),
            vec![names::VELOCITY.to_owned(), names::PRESSURE.to_owned()],
            "Point and Cell fields are both offered on unstructured results"
        );

        let state = state_for(results, names::VELOCITY);
        let colors = active_contour_colors(&state).expect("unstructured Point field contours");
        assert_eq!(colors.len(), 3);
        let scale = active_contour_scale(&state).expect("scale for CFD Point field");
        assert_eq!(colors[0], scale.color(0.4), "vertex -> volume point 1");
        assert_eq!(colors[1], scale.color(0.1), "vertex -> volume point 0");
        assert_eq!(colors[2], scale.color(0.2), "vertex -> volume point 2");
        assert!(legend_state(&state).is_some());
        assert_eq!(active_contour_rejection(&state), None);
    }

    /// M5-19: an unstructured Point field whose skin mapping points at a
    /// different volume point is rejected instead of painting wrong data.
    #[test]
    fn unstructured_mismatched_mapping_is_rejected() {
        let field = Field::scalar(names::Y_PLUS, Location::Point, vec![1.0, 2.0, 3.0, 4.0]);
        let mut results = loaded_cfd(vec![field.clone()]);
        // Point vertex 0 (at [1,0,0]) at volume point 2 ([0,1,0]) instead.
        Arc::make_mut(&mut results.skin).node_of_vertex[0] = 2;
        assert_eq!(
            contour_field_support(&results, &field),
            Err(ContourUnsupported::InvalidMapping)
        );
        let state = state_for(results, names::Y_PLUS);
        assert!(active_contour_colors(&state).is_none());
        assert_eq!(
            active_contour_rejection(&state),
            Some((names::Y_PLUS.to_owned(), ContourUnsupported::InvalidMapping))
        );
    }

    /// A linear scalar field 0..=100 on three nodes produces a monotonic
    /// grayscale gradient along the mapped axis.
    #[test]
    fn linear_field_gives_monotonic_gradient() {
        let field = Field::scalar("T", Location::Node, vec![0.0, 50.0, 100.0]);
        let colors = contour_colors(&field, Some(0), &gray_scale(0.0, 100.0), 3, &[0, 1, 2]);
        assert_eq!(colors.len(), 3);
        assert_eq!(colors, vec![[0, 0, 0], [128, 128, 128], [255, 255, 255]]);
        assert!(colors[0][0] < colors[1][0]);
        assert!(colors[1][0] < colors[2][0]);
    }

    /// Node mapping: vertex order follows `node_of_vertex`, not node order.
    #[test]
    fn contour_colors_follow_node_of_vertex() {
        let field = Field::scalar("T", Location::Node, vec![0.0, 50.0, 100.0]);
        let colors = contour_colors(&field, None, &gray_scale(0.0, 100.0), 3, &[2, 0, 1]);
        assert_eq!(colors, vec![[255, 255, 255], [0, 0, 0], [128, 128, 128]]);
    }

    /// Values below/above the scale clamp to the endpoint colors.
    #[test]
    fn contour_colors_clamp_out_of_range_values() {
        let field = Field::scalar("T", Location::Node, vec![-10.0, 0.0, 50.0, 100.0, 150.0]);
        let scale = gray_scale(0.0, 100.0);
        let colors = contour_colors(&field, Some(0), &scale, 5, &[0, 1, 2, 3, 4]);
        assert_eq!(colors[0], colors[1], "below range clamps to min color");
        assert_eq!(colors[4], colors[3], "above range clamps to max color");
        assert_eq!(colors[0], scale.color(0.0));
        assert_eq!(colors[4], scale.color(100.0));
    }

    /// The legend tick list from the same ColorScale is ascending with
    /// `n + 1` entries (contracts §12.6; cross-check with M2-13).
    #[test]
    fn legend_ticks_are_ascending_n_plus_one() {
        let scale = gray_scale(0.0, 100.0);
        for n in [2_usize, 4, 5, 10] {
            let ticks = scale.ticks(n);
            assert_eq!(ticks.len(), n + 1);
            assert!(ticks.windows(2).all(|pair| pair[0] < pair[1]), "{ticks:?}");
            assert_eq!(ticks[0], 0.0);
            assert_eq!(ticks[n], 100.0);
        }

        // The GUI's contour scale produces the same ticks convention.
        let field = Field::scalar("T", Location::Node, vec![0.0, 100.0]);
        let settings = ContourSettings::default();
        let scale = contour_color_scale(&field, &settings);
        let ticks = scale.ticks(4);
        assert_eq!(ticks.len(), 5);
        assert!(ticks.windows(2).all(|pair| pair[0] < pair[1]));
    }

    /// Component selection picks the right column of a 3-component field;
    /// `None` selects the Euclidean magnitude.
    #[test]
    fn component_selection_picks_the_right_column() {
        let field = Field::vector(
            "u",
            Location::Node,
            &[[1.0, 10.0, 100.0], [2.0, 20.0, 200.0], [3.0, 30.0, 300.0]],
        );
        let scale = gray_scale(0.0, 300.0);
        let nodes = [0, 1, 2];

        let x = contour_colors(&field, Some(0), &scale, 3, &nodes);
        let y = contour_colors(&field, Some(1), &scale, 3, &nodes);
        let z = contour_colors(&field, Some(2), &scale, 3, &nodes);
        assert_eq!(y[1], scale.color(20.0));
        assert_eq!(z[2], scale.color(300.0));
        assert_eq!(x[2], scale.color(3.0));
        assert_ne!(x[0], y[0]);
        assert_ne!(y[2], z[2]);

        // Magnitude of node 0 is sqrt(1² + 10² + 100²).
        let mag = contour_colors(&field, None, &scale, 3, &nodes);
        let expected_mag = field.magnitude();
        assert_eq!(mag[0], scale.color(expected_mag[0]));
        assert_eq!(mag[2], scale.color(expected_mag[2]));
        assert!(
            expected_mag[0] > 100.0 && expected_mag[0] < 101.1,
            "magnitude uses all three columns: {}",
            expected_mag[0]
        );
        assert!(mag[0][0] > y[0][0], "magnitude uses all three columns");
    }

    /// Auto range derives the scale from the selected component; manual
    /// range honors min/max; bands map to ColorScale quantization.
    #[test]
    fn contour_scale_auto_manual_and_bands() {
        let field = Field::vector("u", Location::Node, &[[1.0, -5.0, 2.0], [3.0, 7.0, 4.0]]);
        let mut settings = ContourSettings {
            component: 1,
            ..ContourSettings::default()
        };
        let auto = contour_color_scale(&field, &settings);
        assert!(
            (auto.min - (-5.0)).abs() < 1.0e-12,
            "auto min: {}",
            auto.min
        );
        assert!((auto.max - 7.0).abs() < 1.0e-12, "auto max: {}", auto.max);
        assert_eq!(auto.bands, Some(16), "default bands = 16");

        settings.auto_range = false;
        settings.min = -1.0;
        settings.max = 1.0;
        settings.bands = 0;
        let manual = contour_color_scale(&field, &settings);
        assert_eq!(manual.min, -1.0);
        assert_eq!(manual.max, 1.0);
        assert_eq!(manual.bands, None, "0 bands = continuous");

        settings.component = MAGNITUDE_COMPONENT;
        settings.auto_range = true;
        let mag = contour_color_scale(&field, &settings);
        let (lo, hi) = field.range(None);
        assert_eq!(mag.min, lo);
        assert_eq!(mag.max, hi);
        assert!(mag.max > 7.0, "magnitude of node 1 exceeds component y");
    }

    /// Toggling auto range seeds the manual limits from the data range.
    #[test]
    fn toggle_auto_range_seeds_manual_limits() {
        let mut settings = ContourSettings {
            min: 0.0,
            max: 1.0,
            ..ContourSettings::default()
        };
        toggle_auto_range(&mut settings, (2.0, 8.0));
        assert!(!settings.auto_range);
        assert_eq!(settings.min, 2.0);
        assert_eq!(settings.max, 8.0);
        toggle_auto_range(&mut settings, (2.0, 8.0));
        assert!(settings.auto_range);
        assert_eq!(settings.min, 2.0, "manual values preserved while auto");
    }

    #[test]
    fn missing_nodes_and_non_finite_values_map_to_low_end() {
        let field = Field::scalar("T", Location::Node, vec![f64::NAN, 50.0]);
        let scale = gray_scale(0.0, 100.0);
        let colors = contour_colors(&field, Some(0), &scale, 4, &[0, 1, 99]);
        assert_eq!(colors[0], scale.color(0.0), "NaN maps to low end");
        assert_eq!(colors[1], scale.color(50.0));
        assert_eq!(colors[2], scale.color(0.0), "node out of range");
        assert_eq!(colors[3], scale.color(0.0), "missing mapping");
    }

    #[test]
    fn legend_value_formatting_is_compact() {
        assert_eq!(format_legend_value(0.0), "0");
        assert_eq!(format_legend_value(1.5), "1.5");
        assert_eq!(format_legend_value(12.3456), "12.3456");
        assert_eq!(format_legend_value(1.0e5), "1.000e5");
        assert_eq!(format_legend_value(f64::NAN), "—");
    }

    #[test]
    fn deformation_field_maps_skin_vertices_and_gates_animation() {
        let mesh = unit_box();
        let n_nodes = mesh.n_nodes();
        // Displacement varies with node index so the skin sampling is visible.
        let displacement: Vec<Vec3> = (0..n_nodes).map(|i| [0.001 * i as f64, 0.0, 0.0]).collect();
        let field = Field::vector(names::DISPLACEMENT, Location::Node, &displacement);
        let results = loaded_tet10(mesh, None, vec![field]);
        let skin_positions = results.skin.positions.clone();
        let u = skin_displacements(&results).expect("uniform field maps");
        assert_eq!(u.len(), skin_positions.len());
        for (vertex, &node) in results.skin.node_of_vertex.iter().enumerate() {
            assert_eq!(u[vertex], displacement[node as usize]);
        }

        let mut state = state_for(results, names::DISPLACEMENT);
        state.view.deform_scale = 1.0;
        state.view.animate = false;
        assert!(!deformation_animation_active(&state));
        let static_shape = deformed_skin_positions(&state, 12.0).expect("static deformed shape");
        for (vertex, &p) in skin_positions.iter().enumerate() {
            assert!((static_shape[vertex][0] - (p[0] + u[vertex][0])).abs() < 1e-12);
        }
        // Animation only oscillates when the flag is on and a displacement
        // field is displayed; the display frequency drives the phase.
        state.view.animate = true;
        state.view.animate_hz = 2.0;
        assert!(deformation_animation_active(&state));
        let at_zero = deformed_skin_positions(&state, 0.0).expect("animated shape");
        assert!(
            (at_zero[0][0] - skin_positions[0][0]).abs() < 1e-12,
            "sin(0) = 0"
        );
        let at_quarter = deformed_skin_positions(&state, 1.0 / 8.0).expect("animated shape");
        assert!((at_quarter[0][0] - (skin_positions[0][0] + u[0][0])).abs() < 1e-12);
        // Toggling animate off stops the repaint gate.
        state.view.animate = false;
        assert!(!deformation_animation_active(&state));
        // Zero scale disables deformation.
        state.view.deform_scale = 0.0;
        assert!(deformed_skin_positions(&state, 0.0).is_none());
    }

    #[test]
    fn auto_scale_for_state_uses_skin_diagonal_and_max_displacement() {
        let mesh = unit_box();
        let n_nodes = mesh.n_nodes();
        let base_skin_positions = {
            let skin = fema_post::viz::extract_skin(&mesh);
            skin.positions
        };
        let field = Field::vector(
            names::DISPLACEMENT,
            Location::Node,
            &vec![[0.01, 0.0, 0.0]; n_nodes],
        );
        let results = loaded_tet10(mesh, None, vec![field]);
        let state = state_for(results, names::DISPLACEMENT);
        let diagonal = fema_core::math::Aabb::from_points(&base_skin_positions).diagonal();
        let expected = 0.05 * diagonal / 0.01;
        let got = auto_scale_for_state(&state).expect("auto scale");
        assert!((got - expected).abs() < 1e-12, "{got} vs {expected}");
    }
    /// W10-6: synthetic unstructured result with a Cell pressure field on two
    /// far-apart cells; skin vertices sample the nearest cell centre.
    #[test]
    fn unstructured_cell_field_contours_by_nearest_cell_center() {
        let internal = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [0.1, 0.0, 0.0],
                [0.1, 0.1, 0.0],
                [10.0, 0.0, 0.0],
                [10.1, 0.0, 0.0],
                [10.0, 0.1, 0.0],
            ],
            connectivity: vec![0, 1, 2, 3, 4, 5],
            offsets: vec![0, 3, 6],
            cell_types: vec![5, 5],
        };
        let patch = SurfacePatch {
            name: "walls".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 0.1, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let patches = vec![patch];
        let mut skin = fema_post::viz::skin_from_unstructured(&patches);
        crate::results_view::remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(skin.node_of_vertex, vec![0, 3, 5]);
        let cell = Field::scalar(names::PRESSURE, Location::Cell, vec![100.0, 200.0]);
        let results = LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::CfdIncompressibleSteady,
                mesh: ResultMesh::Unstructured {
                    internal: Arc::new(internal),
                    patches,
                },
                steps: vec![ResultStep {
                    id: "final".to_owned(),
                    label: "final".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields: vec![cell.clone()],
                }],
                summary: Summary::Cfd(CfdSummary::default()),
            }),
            skin: Arc::new(skin),
            step: 0,
        };

        assert!(contour_field_support(&results, &cell).is_ok());
        assert_eq!(
            contour_field_list_step(&results),
            vec![names::PRESSURE.to_owned()]
        );
        let state = state_for(results, names::PRESSURE);
        let colors = active_contour_colors(&state).expect("Cell field contours");
        let scale = active_contour_scale(&state).expect("Cell field scale");
        assert_eq!(colors.len(), 3);
        assert_eq!(colors[0], scale.color(100.0), "vertex 0 -> cell 0");
        assert_eq!(colors[1], scale.color(200.0), "vertex 1 -> cell 1");
        assert_eq!(colors[2], scale.color(200.0), "vertex 2 -> cell 1");
        assert_eq!(active_contour_rejection(&state), None);
    }

    /// W10-3/W10-6: a patch-only field (`yPlus`) is exposed by the selector
    /// and mapped through patch-local vertex order (not the remapped global
    /// point ids); multiple patches sharing one canonical name aggregate into
    /// one selectable field.
    #[test]
    fn unstructured_patch_only_field_selects_and_contours_patch_locally() {
        let internal = UnstructuredMesh {
            points: vec![
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
            ],
            connectivity: vec![0, 1, 2, 0, 2, 3],
            offsets: vec![0, 3, 6],
            cell_types: vec![5, 5],
        };
        let patch_a = SurfacePatch {
            name: "walls_a".to_owned(),
            // Patch-local order differs from global volume point ids.
            mesh: UnstructuredMesh {
                points: vec![[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: vec![Field::scalar(
                names::Y_PLUS,
                Location::Point,
                vec![10.0, 20.0, 30.0],
            )],
            cell_fields: Vec::new(),
        };
        let patch_b = SurfacePatch {
            name: "walls_b".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: vec![Field::scalar(
                names::Y_PLUS,
                Location::Point,
                vec![40.0, 50.0, 60.0],
            )],
            cell_fields: Vec::new(),
        };
        let patches = vec![patch_a, patch_b];
        let mut skin = fema_post::viz::skin_from_unstructured(&patches);
        crate::results_view::remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(skin.node_of_vertex, vec![0, 1, 2, 1, 0, 3]);

        let results = LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::CfdIncompressibleSteady,
                mesh: ResultMesh::Unstructured {
                    internal: Arc::new(internal),
                    patches,
                },
                steps: vec![ResultStep {
                    id: "final".to_owned(),
                    label: "final".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields: Vec::new(),
                }],
                summary: Summary::Cfd(CfdSummary::default()),
            }),
            skin: Arc::new(skin),
            step: 0,
        };

        let representative = selected_contour_field(&results, names::Y_PLUS).expect("patch field");
        assert!(contour_field_support(&results, representative).is_ok());
        assert_eq!(
            contour_field_list_step(&results),
            vec![names::Y_PLUS.to_owned()],
            "one selectable canonical patch-only field"
        );
        let state = state_for(results, names::Y_PLUS);
        let colors = active_contour_colors(&state).expect("patch point field contours");
        let scale = active_contour_scale(&state).expect("aggregated patch range");
        assert_eq!(scale.min, 10.0);
        assert_eq!(scale.max, 60.0);
        let expected = [
            (0usize, 10.0),
            (1, 20.0),
            (2, 30.0),
            (3, 40.0),
            (4, 50.0),
            (5, 60.0),
        ];
        for (vertex, value) in expected {
            assert_eq!(
                colors[vertex],
                scale.color(value),
                "patch-local vertex {vertex} uses its own patch order"
            );
        }
    }

    /// W10-6: Element fields remain unsupported on unstructured results, and
    /// unmatched remap sentinels (`u32::MAX`) reject contouring.
    #[test]
    fn unstructured_element_field_and_unmatched_remap_are_rejected() {
        let element = Field::scalar(names::MATERIAL_ID, Location::Element, vec![1.0, 1.0]);
        let results = loaded_cfd(vec![element.clone()]);
        assert_eq!(
            contour_field_support(&results, &element),
            Err(ContourUnsupported::NonNodal {
                location: Location::Element
            })
        );
        assert!(contour_field_list_step(&results).is_empty());

        let pressure = Field::scalar(names::PRESSURE, Location::Cell, vec![101_325.0]);
        let mut results = loaded_cfd(vec![pressure.clone()]);
        Arc::make_mut(&mut results.skin).node_of_vertex[0] = u32::MAX;
        assert_eq!(
            contour_field_support(&results, &pressure),
            Err(ContourUnsupported::InvalidMapping)
        );
        let state = state_for(results, names::PRESSURE);
        assert!(active_contour_colors(&state).is_none());
        assert_eq!(
            active_contour_rejection(&state),
            Some((
                names::PRESSURE.to_owned(),
                ContourUnsupported::InvalidMapping
            ))
        );
    }
}
