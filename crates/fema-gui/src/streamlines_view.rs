//! Streamline rendering and seeding — task M4-22.
//!
//! Integrates streamlines through a 3-component nodal vector field using the
//! M4-21 integrator ([`fema_post::streamlines`]) and converts the resulting
//! polylines into the shared [`GlyphData`] line-list format for the viewport's
//! colored line overlay.
//!
//! # Seeding modes
//!
//! * [`StreamlineSeedMode::Points`] — user-typed seed points.
//! * [`StreamlineSeedMode::FaceGroup`] — deterministic uniform-area sampling
//!   of the skin triangles whose `tri_face` belongs to the selected face
//!   group (`seed_faces` resolved by the UI from the case's group definition).
//!   A fixed SplitMix64 RNG stream makes the same seed produce identical
//!   points.
//! * [`StreamlineSeedMode::Plane`] — a regular grid on a user plane, clipped
//!   to the model bounding box.
//!
//! # Caching & inline integration
//!
//! Integration runs inline on the GUI thread in v1 (documented deviation: no
//! background job). The result is cached in [`AppState::streamline_cache`]
//! keyed by a hash of the settings, displayed step and result mesh, so it is
//! recomputed only when inputs change. [`INLINE_STEP_BUDGET`] flags large
//! jobs (more than 50 000 RK2 steps) with an inline warning; the run still
//! executes inline.

use std::collections::{BTreeSet, HashSet};
use std::hash::{Hash, Hasher};

use egui::Ui;

use fema_core::ids::{EntityTag, Vec3};
use fema_core::math::{Aabb, add, cross, norm, normalize, scale as vscale, sub};
use fema_core::mesh::Mesh;
use fema_post::names;
use fema_post::results::{Field, Location, ResultMesh, UnstructuredMesh};
use fema_post::streamlines::{
    Streamline, StreamlineSettingsPost, integrate, integrate_unstructured,
};
use fema_post::viz::{ColorScale, Colormap, SkinMesh, remap_skin_to_internal_points};

use crate::glyphs::{GlyphData, select_vector_field, vector_field_list};
use crate::state::{AppState, StreamlineColorBy, StreamlineSeedMode, StreamlineSettings};

/// Inline integration budget [RK2 steps]: jobs above this show an inline
/// warning (v1 integrates inline on the GUI thread).
pub const INLINE_STEP_BUDGET: u64 = 50_000;

/// Maximum number of streamlines accepted by the UI/seed generators.
pub const MAX_STREAMLINE_SEEDS: usize = 2000;

/// Default RK2 step cap when adding streamlines from the UI.
const DEFAULT_STREAMLINE_MAX_STEPS: usize = 500;

/// Trait abstracting the mesh source of [`build_streamline_scene`]: implemented
/// for the Tet10 [`Mesh`], the CFD [`UnstructuredMesh`] and the loaded
/// [`ResultMesh`] wrapper.
pub trait StreamlineSource {
    /// Integrates streamlines through `velocity` from `seeds`.
    fn integrate_lines(
        &self,
        velocity: &[Vec3],
        seeds: &[Vec3],
        opts: &StreamlineSettingsPost,
    ) -> Vec<Streamline>;

    /// Boundary skin used for face-group seeding, when available.
    fn face_skin(&self) -> Option<SkinMesh> {
        None
    }

    /// Model bounding box used for plane seeding.
    fn bbox(&self) -> Aabb;
}

impl StreamlineSource for Mesh {
    fn integrate_lines(
        &self,
        velocity: &[Vec3],
        seeds: &[Vec3],
        opts: &StreamlineSettingsPost,
    ) -> Vec<Streamline> {
        integrate(self, velocity, seeds, opts)
    }

    fn face_skin(&self) -> Option<SkinMesh> {
        Some(fema_post::viz::extract_skin(self))
    }

    fn bbox(&self) -> Aabb {
        self.bbox()
    }
}

impl StreamlineSource for UnstructuredMesh {
    fn integrate_lines(
        &self,
        velocity: &[Vec3],
        seeds: &[Vec3],
        opts: &StreamlineSettingsPost,
    ) -> Vec<Streamline> {
        integrate_unstructured(self, velocity, seeds, opts)
    }

    fn bbox(&self) -> Aabb {
        Aabb::from_points(&self.points)
    }
}

impl StreamlineSource for ResultMesh {
    fn integrate_lines(
        &self,
        velocity: &[Vec3],
        seeds: &[Vec3],
        opts: &StreamlineSettingsPost,
    ) -> Vec<Streamline> {
        match self {
            Self::Tet10(mesh) => integrate(mesh, velocity, seeds, opts),
            Self::Unstructured { internal, .. } => {
                integrate_unstructured(internal, velocity, seeds, opts)
            }
        }
    }

    fn face_skin(&self) -> Option<SkinMesh> {
        match self {
            Self::Tet10(mesh) => Some(fema_post::viz::extract_skin(mesh)),
            Self::Unstructured {
                internal, patches, ..
            } => {
                let mut skin = fema_post::viz::skin_from_unstructured(patches);
                remap_skin_to_internal_points(&mut skin, internal);
                Some(skin)
            }
        }
    }

    fn bbox(&self) -> Aabb {
        match self {
            Self::Tet10(mesh) => mesh.bbox(),
            Self::Unstructured { internal, .. } => Aabb::from_points(&internal.points),
        }
    }
}

/// Deterministic SplitMix64 PRNG used for face-group seed sampling.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform `f64` in `[0, 1)` with 53 bits of precision.
    fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) / ((1_u64 << 53) as f64)
    }
}

/// Samples `count` points uniformly by area on the skin triangles whose face
/// tag is in `faces` (deterministic for a given `seed`).
///
/// Uses area-weighted triangle selection and the square-root barycentric
/// mapping, so every point lies exactly in its sampled triangle's plane.
#[must_use]
pub fn sample_face_group_seeds(
    skin: &SkinMesh,
    faces: &[EntityTag],
    count: usize,
    seed: u64,
) -> Vec<Vec3> {
    if count == 0 || faces.is_empty() {
        return Vec::new();
    }
    let face_set: HashSet<EntityTag> = faces.iter().copied().collect();
    let mut triangles: Vec<([Vec3; 3], f64)> = Vec::new();
    let mut total_area = 0.0_f64;
    for (index, triangle) in skin.triangles.iter().enumerate() {
        let Some(&tag) = skin.tri_face.get(index) else {
            continue;
        };
        if !face_set.contains(&tag) {
            continue;
        }
        let (Some(&a), Some(&b), Some(&c)) = (
            skin.positions.get(triangle[0] as usize),
            skin.positions.get(triangle[1] as usize),
            skin.positions.get(triangle[2] as usize),
        ) else {
            continue;
        };
        let area = 0.5 * norm(cross(sub(b, a), sub(c, a)));
        if !area.is_finite() || area <= 0.0 {
            continue;
        }
        total_area += area;
        triangles.push(([a, b, c], total_area));
    }
    if triangles.is_empty() || !total_area.is_finite() || total_area <= 0.0 {
        return Vec::new();
    }

    let mut rng = SplitMix64(seed);
    let mut points = Vec::with_capacity(count);
    for _ in 0..count {
        let target = rng.next_f64() * total_area;
        // First triangle whose cumulative area exceeds the target.
        let mut chosen = triangles.len() - 1;
        for (index, &(_, cumulative)) in triangles.iter().enumerate() {
            if target < cumulative {
                chosen = index;
                break;
            }
        }
        let [a, b, c] = triangles[chosen].0;
        let r1 = rng.next_f64();
        let r2 = rng.next_f64();
        let sqrt_r1 = r1.sqrt();
        let w0 = 1.0 - sqrt_r1;
        let w1 = sqrt_r1 * (1.0 - r2);
        let w2 = sqrt_r1 * r2;
        let p = add(add(vscale(a, w0), vscale(b, w1)), vscale(c, w2));
        points.push(p);
    }
    points
}

/// Generates a regular grid of seed points on the plane
/// `origin + i·spacing·u + j·spacing·v`, clipped to `bbox`. `spacing <= 0`
/// picks 1/10 of the bounding-box diagonal.
#[must_use]
pub fn plane_seed_points(
    bbox: &Aabb,
    origin: Vec3,
    normal: Vec3,
    spacing: f64,
    max_count: usize,
) -> Vec<Vec3> {
    if max_count == 0 {
        return Vec::new();
    }
    let Some(normal) = normalize(normal) else {
        return Vec::new();
    };
    let diagonal = bbox.diagonal();
    let diagonal = if diagonal.is_finite() && diagonal > 0.0 {
        diagonal
    } else {
        1.0
    };
    let spacing = if spacing.is_finite() && spacing > 0.0 {
        spacing
    } else {
        diagonal / 10.0
    };
    // Stable in-plane basis.
    let mut least = 0_usize;
    for axis in 1..3 {
        if normal[axis].abs() < normal[least].abs() {
            least = axis;
        }
    }
    let mut axis = [0.0_f64; 3];
    axis[least] = 1.0;
    let Some(u) = normalize(cross(normal, axis)) else {
        return Vec::new();
    };
    let v = cross(normal, u);
    let half = diagonal / 2.0;
    let steps = ((half / spacing).floor() as i64).clamp(0, 200);
    let tol = 1e-9 * diagonal;
    let mut points = Vec::new();
    for j in -steps..=steps {
        for i in -steps..=steps {
            let p = add(
                origin,
                add(vscale(u, i as f64 * spacing), vscale(v, j as f64 * spacing)),
            );
            if bbox.contains(p, tol) {
                points.push(p);
                if points.len() >= max_count {
                    return points;
                }
            }
        }
    }
    points
}

/// Resolves the seed points for `settings` on `source`.
fn resolve_seeds<S: StreamlineSource + ?Sized>(
    source: &S,
    settings: &StreamlineSettings,
) -> Vec<Vec3> {
    let max_count = settings.max_count.min(MAX_STREAMLINE_SEEDS);
    if max_count == 0 {
        return Vec::new();
    }
    match settings.seed_mode {
        StreamlineSeedMode::Points => settings
            .seed_points
            .iter()
            .take(max_count)
            .copied()
            .collect(),
        StreamlineSeedMode::FaceGroup => {
            let Some(skin) = source.face_skin() else {
                return Vec::new();
            };
            sample_face_group_seeds(&skin, &settings.seed_faces, max_count, settings.seed)
        }
        StreamlineSeedMode::Plane => plane_seed_points(
            &source.bbox(),
            settings.plane_origin,
            settings.plane_normal,
            settings.plane_spacing,
            max_count,
        ),
    }
}

/// Converts a 3-component field into per-entity vectors. Returns `None` for a
/// non-vector/malformed field.
fn field_vectors(field: &Field) -> Option<Vec<Vec3>> {
    if field.components != 3 || !field.data.len().is_multiple_of(3) {
        return None;
    }
    let mut vectors = Vec::with_capacity(field.data.len() / 3);
    for chunk in field.data.as_chunks::<3>().0 {
        if !chunk.iter().all(|value| value.is_finite()) {
            vectors.push([0.0; 3]);
            continue;
        }
        vectors.push([chunk[0], chunk[1], chunk[2]]);
    }
    Some(vectors)
}

/// Builds the streamlines for `field` on `mesh` using `settings` (M4-22
/// interface): resolves seeds according to the seed mode, runs the M4-21 RK2
/// integrator and returns one [`Streamline`] per seed (empty streamlines for
/// seeds outside the domain or a zero velocity field).
#[must_use]
pub fn build_streamline_scene<S: StreamlineSource + ?Sized>(
    mesh: &S,
    field: &Field,
    settings: &StreamlineSettings,
) -> Vec<Streamline> {
    if !matches!(field.location, Location::Node | Location::Point) {
        return Vec::new();
    }
    let Some(velocity) = field_vectors(field) else {
        return Vec::new();
    };
    let seeds = resolve_seeds(mesh, settings);
    if seeds.is_empty() {
        return Vec::new();
    }
    let opts = StreamlineSettingsPost {
        max_steps: settings.max_steps,
        step_rel: settings.step_rel,
        both_directions: settings.both_directions,
    };
    mesh.integrate_lines(&velocity, &seeds, &opts)
}

/// Converts integrated streamlines into colored line-list geometry. Each
/// streamline contributes a polyline of consecutive segments; vertex colors
/// come from `cs.color(value)` using [`Streamline::values`]. Streamlines with
/// fewer than 2 points contribute no segments. A closed streamline
/// (`Streamline::closed`) additionally appends the closing segment from the
/// last vertex back to the first, so closed loops render without a gap
/// (W10-8); the closing segment reuses the existing per-vertex colors.
#[must_use]
pub fn streamlines_to_lines(sl: &[Streamline], cs: &ColorScale) -> GlyphData {
    let mut data = GlyphData::default();
    for line in sl {
        if line.points.len() < 2 {
            continue;
        }
        let base = data.line_vertices.len() as u32;
        for (index, &point) in line.points.iter().enumerate() {
            data.line_vertices
                .push([point[0] as f32, point[1] as f32, point[2] as f32]);
            let value = line
                .values
                .get(index)
                .copied()
                .filter(|value| value.is_finite())
                .unwrap_or(cs.min);
            data.colors.push(cs.color(value));
            if index > 0 {
                let previous = base + index as u32 - 1;
                let current = base + index as u32;
                data.indices.extend([previous, current]);
            }
        }
        if line.closed {
            let last = base + line.points.len() as u32 - 1;
            data.indices.extend([last, base]);
        }
    }
    data
}

/// Whether `seeds × max_steps` exceeds the inline integration budget.
#[must_use]
pub fn inline_budget_exceeded(seed_count: usize, max_steps: usize) -> bool {
    (seed_count as u64).saturating_mul(max_steps as u64) > INLINE_STEP_BUDGET
}

/// Hash key of the streamline inputs for [`AppState::streamline_cache`].
/// Includes the displayed step, the active vector field name and the loaded
/// result-set/skin identity (Arc pointers, W10-4) so re-running into the same
/// results directory never reuses streamlines integrated from stale fields.
#[must_use]
pub fn streamline_cache_key(state: &AppState) -> Option<u64> {
    let settings = state.view.streamlines.as_ref()?;
    let results = state.results.as_ref()?;
    let step = results.step;
    let field_name = active_streamline_field(state)?.name.clone();
    let scalar_name = active_scalar_field(state).map(|field| field.name.clone());
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    step.hash(&mut hasher);
    field_name.hash(&mut hasher);
    scalar_name.hash(&mut hasher);
    results.dir.hash(&mut hasher);
    (std::sync::Arc::as_ptr(&results.set) as usize).hash(&mut hasher);
    (std::sync::Arc::as_ptr(&results.skin) as usize).hash(&mut hasher);
    settings.field.hash(&mut hasher);
    settings.color_by.hash(&mut hasher);
    settings.seed_mode.hash(&mut hasher);
    settings.seed_group.hash(&mut hasher);
    settings.seed_faces.hash(&mut hasher);
    settings.seed.hash(&mut hasher);
    settings.max_count.hash(&mut hasher);
    settings.max_steps.hash(&mut hasher);
    settings.both_directions.hash(&mut hasher);
    settings.step_rel.to_bits().hash(&mut hasher);
    settings.plane_origin.map(f64::to_bits).hash(&mut hasher);
    settings.plane_normal.map(f64::to_bits).hash(&mut hasher);
    settings.plane_spacing.to_bits().hash(&mut hasher);
    crate::panels::results::colormap_tag(settings.colormap).hash(&mut hasher);
    settings.bands.hash(&mut hasher);
    settings.auto_range.hash(&mut hasher);
    settings.min.to_bits().hash(&mut hasher);
    settings.max.to_bits().hash(&mut hasher);
    for point in &settings.seed_points {
        point.map(f64::to_bits).hash(&mut hasher);
    }
    Some(hasher.finish())
}

/// The 3-component field used for integration: `settings.field` if present
/// and suitable, else the preferred standard vector field (`U`, heat flux,
/// displacement, mode shape, wall shear) or the first suitable field.
pub fn active_streamline_field(state: &AppState) -> Option<&Field> {
    let results = state.results.as_ref()?;
    let settings = state.view.streamlines.as_ref()?;
    let step = results.set.steps.get(results.step)?;
    select_vector_field(&step.fields, settings.field.as_deref())
}

/// Whether `field` can be sampled as a scalar along streamlines on `mesh`:
/// 1 component and a location/entity count matching the result mesh
/// (Node/Point with `mesh.n_nodes()`, or Cell with the volume cell count on
/// an unstructured CFD mesh; Element and mismatched counts are rejected).
fn supports_scalar_field(mesh: &ResultMesh, field: &Field) -> bool {
    if field.components != 1 || field.data.is_empty() {
        return false;
    }
    match mesh {
        ResultMesh::Tet10(mesh) => {
            matches!(field.location, Location::Node | Location::Point)
                && field.n_entities() == mesh.n_nodes()
        }
        ResultMesh::Unstructured { internal, .. } => match field.location {
            Location::Node | Location::Point => field.n_entities() == internal.points.len(),
            Location::Cell => field.n_entities() == internal.n_cells(),
            Location::Element => false,
        },
    }
}

/// Optional scalar field for pressure coloring. Requires a supported 1-field
/// location/entity count for the loaded result mesh (W10-7): Tet10 accepts
/// `Node`/`Point` fields matching the node count; unstructured CFD accepts
/// `Point` fields matching the volume point count or `Cell` pressure/scalar
/// fields matching the volume cell count (sampled by nearest cell centre in
/// [`resample_scalar`]). Wrong-entity-count or `Element` fields are skipped
/// cleanly (`None`), leaving the velocity-magnitude coloring in place.
pub fn active_scalar_field(state: &AppState) -> Option<&Field> {
    let results = state.results.as_ref()?;
    let settings = state.view.streamlines.as_ref()?;
    if settings.color_by != StreamlineColorBy::Pressure {
        return None;
    }
    let step = results.set.steps.get(results.step)?;
    if let Some(name) = settings.scalar_field.as_deref()
        && let Some(field) = step
            .fields
            .iter()
            .find(|field| field.name == name && supports_scalar_field(&results.set.mesh, field))
    {
        return Some(field);
    }
    step.fields.iter().find(|field| {
        field.name == names::PRESSURE && supports_scalar_field(&results.set.mesh, field)
    })
}

/// Samples a scalar field along streamlines (Tet10 exact isoparametric
/// interpolation via the M3-10 locator, unstructured nearest point for
/// Point/Node fields and nearest cell centre for Cell pressure/scalar
/// fields via the shared W10-6 sampler). Returns cloned streamlines with
/// `values` replaced by the sampled scalar; unsupported locations or
/// mismatched entity counts leave the input unchanged.
fn resample_scalar(mesh: &ResultMesh, field: &Field, lines: &[Streamline]) -> Vec<Streamline> {
    if field.components != 1 || field.data.is_empty() || !supports_scalar_field(mesh, field) {
        return lines.to_vec();
    }
    match mesh {
        ResultMesh::Tet10(mesh) => {
            let n_nodes = mesh.n_nodes();
            if !matches!(field.location, Location::Node | Location::Point)
                || field.n_entities() != n_nodes
            {
                return lines.to_vec();
            }
            let nodal = &field.data[..n_nodes];
            let locator = fema_post::PointLocator::new(mesh);
            let tol = fema_post::PointLocator::default_tol(mesh);
            lines
                .iter()
                .map(|line| {
                    let values = line
                        .points
                        .iter()
                        .map(|&p| match locator.locate(mesh, p, tol) {
                            Some(location) => location.evaluate(mesh, nodal),
                            None => {
                                let node = locator.nearest_node(mesh, p);
                                nodal.get(node as usize).copied().unwrap_or(0.0)
                            }
                        })
                        .collect();
                    Streamline {
                        points: line.points.clone(),
                        values,
                        closed: line.closed,
                    }
                })
                .collect()
        }
        ResultMesh::Unstructured { internal, .. } => {
            // Flatten all queries so the shared spatial grid is built once
            // for the whole polyline set.
            let all_points: Vec<Vec3> = lines
                .iter()
                .flat_map(|line| line.points.iter().copied())
                .collect();
            let Some(sampled) = crate::panels::results::sample_unstructured_field_at_points(
                internal,
                field,
                Some(0),
                &all_points,
            ) else {
                return lines.to_vec();
            };
            let mut sampled = sampled.into_iter();
            lines
                .iter()
                .map(|line| {
                    let values = line
                        .points
                        .iter()
                        .map(|_| {
                            sampled
                                .next()
                                .filter(|value| value.is_finite())
                                .unwrap_or(0.0)
                        })
                        .collect();
                    Streamline {
                        points: line.points.clone(),
                        values,
                        closed: line.closed,
                    }
                })
                .collect()
        }
    }
}

/// Builds the active streamline glyph data from `state`, using the cache in
/// [`AppState::streamline_cache`] keyed by [`streamline_cache_key`].
#[must_use]
pub fn active_streamline_glyphs(state: &mut AppState) -> Option<GlyphData> {
    state.view.streamlines.as_ref()?;
    let key = streamline_cache_key(state)?;
    let lines = if let Some(cached) = state.streamline_cache.get(&key) {
        cached.clone()
    } else {
        let settings = state.view.streamlines.as_ref()?.clone();
        let results = state.results.as_ref()?;
        let field = active_streamline_field(state)?.clone();
        let mut computed = build_streamline_scene(&results.set.mesh, &field, &settings);
        if settings.color_by == StreamlineColorBy::Pressure
            && let Some(scalar) = active_scalar_field(state).cloned()
        {
            computed = resample_scalar(&results.set.mesh, &scalar, &computed);
        }
        state.streamline_cache.insert(key, computed.clone());
        computed
    };
    let settings = state.view.streamlines.as_ref()?;
    let (lo, hi) = if settings.auto_range {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for line in &lines {
            for &value in &line.values {
                if value.is_finite() {
                    lo = lo.min(value);
                    hi = hi.max(value);
                }
            }
        }
        if !lo.is_finite() || !hi.is_finite() {
            (0.0, 0.0)
        } else {
            (lo, hi)
        }
    } else {
        (settings.min, settings.max)
    };
    let cs = ColorScale {
        min: lo,
        max: hi,
        colormap: settings.colormap,
        bands: if settings.bands >= 2 {
            Some(u32::try_from(settings.bands).unwrap_or(u32::MAX))
        } else {
            None
        },
    };
    let glyphs = streamlines_to_lines(&lines, &cs);
    (!glyphs.is_empty()).then_some(glyphs)
}

/// Seedable face groups for the current results: for unstructured CFD
/// results the boundary patch names with their synthetic skin face tag
/// `patch index + 1` (contracts §12.6 `skin_from_unstructured`), otherwise
/// the case's face groups with their CAD face tags.
#[must_use]
pub fn seed_face_groups(state: &AppState) -> Vec<(String, Vec<EntityTag>)> {
    if let Some(results) = state.results.as_ref()
        && let ResultMesh::Unstructured { patches, .. } = &results.set.mesh
    {
        return patches
            .iter()
            .enumerate()
            .map(|(index, patch)| {
                (
                    patch.name.clone(),
                    vec![EntityTag::try_from(index + 1).unwrap_or(EntityTag::MAX)],
                )
            })
            .collect();
    }
    state
        .case
        .groups
        .iter()
        .filter(|(_, def)| !def.faces.is_empty())
        .map(|(name, def)| (name.clone(), def.faces.clone()))
        .collect()
}

/// Streamline controls shown in the results panel (M4-22).
pub fn show_controls(ui: &mut Ui, state: &mut AppState) {
    if state.results.is_none() {
        return;
    }
    ui.add_space(4.0);
    ui.separator();
    let mut enabled = state.view.streamlines.is_some();
    let mut changed = false;
    if ui.checkbox(&mut enabled, "Streamlines").changed() {
        if enabled {
            state.view.streamlines = Some(StreamlineSettings::default());
        } else {
            state.view.streamlines = None;
        }
        changed = true;
    }
    if !enabled {
        if changed {
            state.streamline_cache.clear();
            state.touch_scene();
        }
        return;
    }

    let fields = vector_field_list(state);
    let face_groups = seed_face_groups(state);
    let (seed_count, max_steps) = state
        .view
        .streamlines
        .as_ref()
        .map_or((0, 0), |settings| (settings.max_count, settings.max_steps));

    {
        let Some(settings) = state.view.streamlines.as_mut() else {
            return;
        };
        ui.horizontal(|ui| {
            ui.label("Velocity field");
            let current = settings
                .field
                .clone()
                .unwrap_or_else(|| fields.first().cloned().unwrap_or_else(|| "—".to_owned()));
            egui::ComboBox::from_id_salt("fema_streamline_field")
                .selected_text(current)
                .show_ui(ui, |ui| {
                    if fields.is_empty() {
                        ui.label(egui::RichText::new("no 3-component fields").weak().small());
                    }
                    for name in &fields {
                        if ui
                            .selectable_label(settings.field.as_deref() == Some(name), name)
                            .clicked()
                        {
                            settings.field = Some(name.clone());
                            changed = true;
                        }
                    }
                });
        });

        let mut mode = settings.seed_mode;
        egui::ComboBox::from_id_salt("fema_streamline_seed_mode")
            .selected_text(seed_mode_label(mode))
            .show_ui(ui, |ui| {
                for option in [
                    StreamlineSeedMode::Points,
                    StreamlineSeedMode::FaceGroup,
                    StreamlineSeedMode::Plane,
                ] {
                    if ui
                        .selectable_label(mode == option, seed_mode_label(option))
                        .clicked()
                    {
                        mode = option;
                    }
                }
            });
        if mode != settings.seed_mode {
            settings.seed_mode = mode;
            changed = true;
        }

        match settings.seed_mode {
            StreamlineSeedMode::Points => {
                ui.label("Seed points (one x y z per line)");
                let edit_id = egui::Id::unique("fema_streamline_points_text");
                let mut text = ui.ctx().data_mut(|d| {
                    d.get_temp::<String>(edit_id)
                        .unwrap_or_else(|| format_points(&settings.seed_points))
                });
                if ui.text_edit_multiline(&mut text).changed() {
                    settings.seed_points = parse_points(&text);
                    changed = true;
                }
                ui.ctx().data_mut(|d| d.insert_temp(edit_id, text));
            }
            StreamlineSeedMode::FaceGroup => {
                ui.horizontal(|ui| {
                    ui.label("Face group");
                    let current = settings
                        .seed_group
                        .clone()
                        .unwrap_or_else(|| "—".to_owned());
                    egui::ComboBox::from_id_salt("fema_streamline_group")
                        .selected_text(current)
                        .show_ui(ui, |ui| {
                            for (name, faces) in &face_groups {
                                let selected = settings.seed_group.as_deref() == Some(name);
                                if ui.selectable_label(selected, name).clicked() {
                                    settings.seed_group = Some(name.clone());
                                    settings.seed_faces = faces.clone();
                                    changed = true;
                                }
                            }
                        });
                });
                ui.horizontal(|ui| {
                    ui.label("Random seed");
                    let mut seed = settings.seed;
                    if ui
                        .add(egui::DragValue::new(&mut seed))
                        .on_hover_text("Fixed seed keeps sampled seed points deterministic.")
                        .changed()
                    {
                        settings.seed = seed;
                        changed = true;
                    }
                });
            }
            StreamlineSeedMode::Plane => {
                egui::Grid::new("fema_streamline_plane")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label("Origin");
                        ui.horizontal(|ui| {
                            for axis in 0..3 {
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut settings.plane_origin[axis])
                                            .speed(0.05),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                            }
                        });
                        ui.end_row();
                        ui.label("Normal");
                        ui.horizontal(|ui| {
                            for axis in 0..3 {
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut settings.plane_normal[axis])
                                            .speed(0.05),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                            }
                        });
                        ui.end_row();
                        ui.label("Spacing [m]");
                        if ui
                            .add(
                                egui::DragValue::new(&mut settings.plane_spacing)
                                    .speed(0.01)
                                    .range(0.0..=1.0e6),
                            )
                            .on_hover_text("0 = automatic (diagonal / 10).")
                            .changed()
                        {
                            changed = true;
                        }
                        ui.end_row();
                    });
            }
        }

        ui.horizontal(|ui| {
            ui.label("Max count");
            let mut max_count = settings.max_count;
            if ui
                .add(egui::DragValue::new(&mut max_count).range(1..=MAX_STREAMLINE_SEEDS))
                .changed()
            {
                settings.max_count = max_count;
                changed = true;
            }
            ui.label("Max steps");
            let mut max_steps = settings.max_steps;
            if ui
                .add(
                    egui::DragValue::new(&mut max_steps)
                        .range(1..=DEFAULT_STREAMLINE_MAX_STEPS * 20),
                )
                .changed()
            {
                settings.max_steps = max_steps;
                changed = true;
            }
        });
        if ui
            .checkbox(&mut settings.both_directions, "Both directions")
            .changed()
        {
            changed = true;
        }

        let mut color_by = settings.color_by;
        egui::ComboBox::from_id_salt("fema_streamline_color_by")
            .selected_text(color_by_label(color_by))
            .show_ui(ui, |ui| {
                for option in [
                    StreamlineColorBy::VelocityMagnitude,
                    StreamlineColorBy::Pressure,
                ] {
                    if ui
                        .selectable_label(color_by == option, color_by_label(option))
                        .clicked()
                    {
                        color_by = option;
                    }
                }
            });
        if color_by != settings.color_by {
            settings.color_by = color_by;
            changed = true;
        }
        let mut colormap = settings.colormap;
        egui::ComboBox::from_id_salt("fema_streamline_colormap")
            .selected_text(crate::panels::results::colormap_label(colormap))
            .show_ui(ui, |ui| {
                for &option in Colormap::all() {
                    if ui
                        .selectable_label(
                            option == colormap,
                            crate::panels::results::colormap_label(option),
                        )
                        .clicked()
                    {
                        colormap = option;
                    }
                }
            });
        if colormap != settings.colormap {
            settings.colormap = colormap;
            changed = true;
        }
        if ui
            .checkbox(&mut settings.auto_range, "Auto color range")
            .changed()
        {
            changed = true;
        }
    }

    if inline_budget_exceeded(seed_count, max_steps) {
        ui.label(
            egui::RichText::new(
                "Large streamline job (> 50k steps): v1 integrates inline on the GUI thread.",
            )
            .weak()
            .small(),
        );
    }

    if changed {
        state.streamline_cache.clear();
        state.touch_scene();
    }
}

fn seed_mode_label(mode: StreamlineSeedMode) -> &'static str {
    match mode {
        StreamlineSeedMode::Points => "typed points",
        StreamlineSeedMode::FaceGroup => "face group",
        StreamlineSeedMode::Plane => "plane grid",
    }
}

fn color_by_label(color_by: StreamlineColorBy) -> &'static str {
    match color_by {
        StreamlineColorBy::VelocityMagnitude => "velocity magnitude",
        StreamlineColorBy::Pressure => "pressure",
    }
}

fn format_points(points: &[Vec3]) -> String {
    points
        .iter()
        .map(|p| format!("{} {} {}", p[0], p[1], p[2]))
        .collect::<Vec<_>>()
        .join("\n")
}

fn parse_points(text: &str) -> Vec<Vec3> {
    text.lines()
        .filter_map(|line| {
            let mut parts = line.split_whitespace();
            let x = parts.next()?.parse::<f64>().ok()?;
            let y = parts.next()?.parse::<f64>().ok()?;
            let z = parts.next()?.parse::<f64>().ok()?;
            Some([x, y, z])
        })
        .collect()
}

/// All face tags appearing on `skin` (used by the UI/tests for `all`-like
/// group seeding).
#[must_use]
pub fn skin_face_tags(skin: &SkinMesh) -> BTreeSet<EntityTag> {
    skin.tri_face.iter().copied().collect()
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_post::results::{Location, ResultMesh, ResultSet};
    use fema_post::streamlines::Streamline;
    use fema_testkit::box_mesh::{self, BoxMeshSpec, face};

    use super::*;

    fn unit_box() -> Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })
    }

    fn axial_field(mesh: &Mesh) -> Field {
        Field::vector(
            names::VELOCITY,
            Location::Node,
            &vec![[1.0, 0.0, 0.0]; mesh.n_nodes()],
        )
    }

    #[test]
    fn face_group_seeding_lies_on_the_selected_face_plane_and_is_deterministic() {
        let mesh = unit_box();
        let skin = fema_post::viz::extract_skin(&mesh);
        // Face 1 is x-min (box_mesh face tags follow the testkit convention).
        let faces = vec![face::XMIN];
        let a = sample_face_group_seeds(&skin, &faces, 40, 12345);
        let b = sample_face_group_seeds(&skin, &faces, 40, 12345);
        assert_eq!(a.len(), 40);
        assert_eq!(a, b, "same seed must produce the same points");
        let different = sample_face_group_seeds(&skin, &faces, 40, 54321);
        assert_ne!(a, different, "different seed changes the samples");

        // The x-min face is the plane x = 0.
        for point in &a {
            assert!((point[0]).abs() < 1e-6, "point on x=0 face: {point:?}");
            assert!((-1e-6..=1.0 + 1e-6).contains(&point[1]));
            assert!((-1e-6..=1.0 + 1e-6).contains(&point[2]));
        }
        // Unknown face group yields no points.
        assert!(sample_face_group_seeds(&skin, &[999], 10, 1).is_empty());
    }

    #[test]
    fn face_group_seeding_picks_only_the_groups_triangles() {
        let mesh = unit_box();
        let skin = fema_post::viz::extract_skin(&mesh);
        let points = sample_face_group_seeds(&skin, &[face::XMAX], 25, 7);
        for point in points {
            assert_relative_eq!(point[0], 1.0, epsilon = 1e-6);
        }
    }

    #[test]
    fn build_scene_uses_face_seeds_and_integrates_polylines() {
        let mesh = unit_box();
        let field = axial_field(&mesh);
        let settings = StreamlineSettings {
            seed_mode: StreamlineSeedMode::FaceGroup,
            seed_faces: vec![face::XMIN],
            max_count: 4,
            max_steps: 200,
            ..StreamlineSettings::default()
        };
        let lines = build_streamline_scene(&mesh, &field, &settings);
        assert_eq!(lines.len(), 4);
        for line in &lines {
            assert!(line.points.len() > 2, "polyline has segments: {line:?}");
            let length: f64 = line.points.windows(2).map(|w| norm(sub(w[1], w[0]))).sum();
            assert!(length > 0.5, "polyline length sane: {length}");
            let exit = line.points.last().expect("non-empty");
            assert_relative_eq!(exit[0], 1.0, epsilon = 1e-6);
        }
    }

    #[test]
    fn typed_and_plane_seeding_respect_modes_and_max_count() {
        let mesh = unit_box();
        let field = axial_field(&mesh);
        let typed = StreamlineSettings {
            seed_mode: StreamlineSeedMode::Points,
            seed_points: vec![[0.1, 0.5, 0.5], [0.2, 0.3, 0.4], [0.3, 0.5, 0.5]],
            max_count: 2,
            ..StreamlineSettings::default()
        };
        let lines = build_streamline_scene(&mesh, &field, &typed);
        assert_eq!(lines.len(), 2, "max_count caps the typed seed list");

        let plane = StreamlineSettings {
            seed_mode: StreamlineSeedMode::Plane,
            plane_origin: [0.5, 0.5, 0.5],
            plane_normal: [1.0, 0.0, 0.0],
            plane_spacing: 0.25,
            max_count: 20,
            ..StreamlineSettings::default()
        };
        let seeds = resolve_seeds(&mesh, &plane);
        assert!(!seeds.is_empty());
        assert!(seeds.len() <= 20);
        for seed in seeds {
            assert_relative_eq!(seed[0], 0.5, epsilon = 1e-12);
        }
    }

    #[test]
    fn streamlines_to_lines_colors_match_scale_and_have_segments() {
        let lines = vec![
            Streamline {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
                values: vec![0.0, 50.0, 100.0],
                closed: false,
            },
            Streamline {
                points: vec![[0.0, 1.0, 0.0], [1.0, 1.0, 0.0]],
                values: vec![25.0, 75.0],
                closed: false,
            },
        ];
        let cs = ColorScale {
            min: 0.0,
            max: 100.0,
            colormap: Colormap::Grayscale,
            bands: None,
        };
        let data = streamlines_to_lines(&lines, &cs);
        assert_eq!(data.line_vertices.len(), 5);
        assert_eq!(data.colors.len(), 5);
        assert_eq!(data.indices.len(), 2 * 3, "3 segments total");
        assert_eq!(data.colors[0], cs.color(0.0));
        assert_eq!(data.colors[2], cs.color(100.0));
        assert_eq!(data.colors[4], cs.color(75.0));
    }

    #[test]
    fn zero_field_and_outside_seeds_yield_empty_lines() {
        let mesh = unit_box();
        let zero = Field::vector(
            names::VELOCITY,
            Location::Node,
            &vec![[0.0; 3]; mesh.n_nodes()],
        );
        let settings = StreamlineSettings {
            seed_mode: StreamlineSeedMode::Points,
            seed_points: vec![[0.5, 0.5, 0.5]],
            ..StreamlineSettings::default()
        };
        let lines = build_streamline_scene(&mesh, &zero, &settings);
        assert_eq!(lines.len(), 1);
        assert!(lines[0].points.is_empty());
    }

    /// M5-19: unstructured CFD results seed by patch name against the
    /// `tri_face = patch index + 1` tags of `skin_from_unstructured`.
    #[test]
    fn unstructured_face_group_seeding_uses_patch_tags() {
        let patch = fema_post::results::SurfacePatch {
            name: "inlet".to_owned(),
            mesh: UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![5],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let mut state = AppState::for_tests();
        state.results = Some(crate::state::LoadedResults {
            dir: std::path::PathBuf::from("/unused"),
            set: std::sync::Arc::new(ResultSet {
                analysis: fema_core::case::AnalysisKind::CfdIncompressibleSteady,
                mesh: ResultMesh::Unstructured {
                    internal: std::sync::Arc::new(UnstructuredMesh::default()),
                    patches: vec![patch.clone()],
                },
                steps: vec![fema_post::results::ResultStep {
                    id: "final".to_owned(),
                    label: "final".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields: vec![Field::vector(
                        names::VELOCITY,
                        Location::Point,
                        &[[1.0, 0.0, 0.0]; 3],
                    )],
                }],
                summary: fema_post::Summary::Cfd(fema_post::CfdSummary::default()),
            }),
            skin: std::sync::Arc::new(fema_post::viz::skin_from_unstructured(
                std::slice::from_ref(&patch),
            )),
            step: 0,
        });
        let groups = seed_face_groups(&state);
        assert_eq!(groups, vec![("inlet".to_owned(), vec![1])]);
        let skin = fema_post::viz::skin_from_unstructured(std::slice::from_ref(&patch));
        let seeds = sample_face_group_seeds(&skin, &[1], 5, 7);
        assert_eq!(seeds.len(), 5, "patch tag seeds the patch's triangles");
        for seed in seeds {
            assert_relative_eq!(seed[2], 0.0, epsilon = 1e-12);
        }
    }

    /// W10-4: the cache key includes the loaded ResultSet/SkinMesh identity,
    /// so a reload into the same results directory cannot hit a stale cache
    /// entry even before the explicit cache clear runs.
    #[test]
    fn cache_key_changes_with_result_identity() {
        let mesh = unit_box();
        let skin = fema_post::viz::extract_skin(&mesh);
        let make_results = || crate::state::LoadedResults {
            dir: std::path::PathBuf::from("/same.results"),
            set: std::sync::Arc::new(ResultSet {
                analysis: fema_core::case::AnalysisKind::CfdIncompressibleSteady,
                mesh: ResultMesh::Tet10(std::sync::Arc::new(mesh.clone())),
                steps: vec![fema_post::results::ResultStep {
                    id: "static".to_owned(),
                    label: "static".to_owned(),
                    time: None,
                    frequency_hz: None,
                    fields: vec![axial_field(&mesh)],
                }],
                summary: fema_post::Summary::Cfd(fema_post::CfdSummary::default()),
            }),
            skin: std::sync::Arc::new(skin.clone()),
            step: 0,
        };
        let mut state = AppState::for_tests();
        state.results = Some(make_results());
        state.view.streamlines = Some(StreamlineSettings::default());
        let first = streamline_cache_key(&state).expect("velocity field exists");
        assert_eq!(first, streamline_cache_key(&state).expect("stable key"));
        state.results = Some(make_results());
        let second = streamline_cache_key(&state).expect("fresh identity");
        assert_ne!(first, second, "new result/skin Arcs change the key");
    }

    #[test]
    fn result_mesh_source_works_for_unstructured() {
        let mesh = UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            connectivity: vec![0, 1, 2, 0, 2, 3],
            offsets: vec![0, 3, 6],
            cell_types: vec![5, 5],
        };
        let field = Field::vector(names::VELOCITY, Location::Point, &[[1.0, 0.0, 0.0]; 4]);
        let settings = StreamlineSettings {
            seed_mode: StreamlineSeedMode::Points,
            seed_points: vec![[0.2, 0.5, 0.0]],
            max_steps: 50,
            ..StreamlineSettings::default()
        };
        let source = ResultMesh::Unstructured {
            internal: std::sync::Arc::new(mesh),
            patches: Vec::new(),
        };
        let lines = build_streamline_scene(&source, &field, &settings);
        assert_eq!(lines.len(), 1);
        assert!(!lines[0].points.is_empty());
    }
    /// W10-8: closed streamlines contribute the closing last -> first segment
    /// and keep the per-vertex color/index arrays aligned.
    #[test]
    fn streamlines_to_lines_closes_closed_loop_segments() {
        let lines = vec![
            Streamline {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]],
                values: vec![0.0, 50.0, 100.0],
                closed: true,
            },
            Streamline {
                points: vec![[0.0, 2.0, 0.0], [1.0, 2.0, 0.0]],
                values: vec![25.0, 75.0],
                closed: false,
            },
        ];
        let cs = ColorScale {
            min: 0.0,
            max: 100.0,
            colormap: Colormap::Grayscale,
            bands: None,
        };
        let data = streamlines_to_lines(&lines, &cs);
        assert_eq!(data.line_vertices.len(), 5);
        assert_eq!(data.colors.len(), 5);
        assert_eq!(
            data.indices,
            vec![0, 1, 1, 2, 2, 0, 3, 4],
            "closed loop adds 2 -> 0; open line stays one segment"
        );
        assert_eq!(data.colors[0], cs.color(0.0));
        assert_eq!(data.colors[2], cs.color(100.0));
    }

    /// W10-7: a Cell-located pressure field on an unstructured mesh is
    /// accepted and sampled by nearest cell centre (the same shared helper as
    /// contour cell sampling); wrong entity counts are rejected cleanly.
    #[test]
    fn cell_pressure_scalar_field_samples_by_cell_center_and_guards_counts() {
        let mesh = UnstructuredMesh {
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
        let pressure = Field::scalar(names::PRESSURE, Location::Cell, vec![101.0, 202.0]);
        let result_mesh = ResultMesh::Unstructured {
            internal: std::sync::Arc::new(mesh),
            patches: Vec::new(),
        };
        let make_state = |field: Field| {
            let mut state = AppState::for_tests();
            state.results = Some(crate::state::LoadedResults {
                dir: std::path::PathBuf::from("/unused"),
                set: std::sync::Arc::new(ResultSet {
                    analysis: fema_core::case::AnalysisKind::CfdIncompressibleSteady,
                    mesh: result_mesh.clone(),
                    steps: vec![fema_post::results::ResultStep {
                        id: "final".to_owned(),
                        label: "final".to_owned(),
                        time: Some(1.5),
                        frequency_hz: None,
                        fields: vec![field],
                    }],
                    summary: fema_post::Summary::Cfd(fema_post::CfdSummary::default()),
                }),
                skin: std::sync::Arc::new(SkinMesh {
                    node_of_vertex: Vec::new(),
                    positions: Vec::new(),
                    triangles: Vec::new(),
                    tri_face: Vec::new(),
                    tri_parent_tet: Vec::new(),
                }),
                step: 0,
            });
            state.view.streamlines = Some(StreamlineSettings {
                color_by: StreamlineColorBy::Pressure,
                scalar_field: Some(names::PRESSURE.to_owned()),
                ..StreamlineSettings::default()
            });
            state
        };

        let lines = vec![Streamline {
            points: vec![[0.03, 0.03, 0.0], [10.03, 0.03, 0.0]],
            values: vec![1.0, 2.0],
            closed: false,
        }];
        let state = make_state(pressure.clone());
        let scalar = active_scalar_field(&state).expect("Cell p is a supported scalar");
        assert_eq!(scalar.location, Location::Cell);
        let sampled = resample_scalar(&result_mesh, scalar, &lines);
        assert_eq!(sampled[0].values, vec![101.0, 202.0]);
        assert!(!sampled[0].closed);

        // Wrong entity count (1 value for 2 cells) -> clean rejection and
        // resample fallback leaves the velocity-magnitude values untouched.
        let wrong_cell = Field::scalar(names::PRESSURE, Location::Cell, vec![101.0]);
        let state = make_state(wrong_cell.clone());
        assert!(active_scalar_field(&state).is_none());
        let unchanged = resample_scalar(&result_mesh, &wrong_cell, &lines);
        assert_eq!(unchanged[0].values, vec![1.0, 2.0]);

        // Wrong point Field count (3 values for 6 points) -> rejected too.
        let wrong_point = Field::scalar(names::PRESSURE, Location::Point, vec![1.0, 2.0, 3.0]);
        let state = make_state(wrong_point);
        assert!(active_scalar_field(&state).is_none());
    }
}
