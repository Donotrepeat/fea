//! blockMesh dictionary generation (spec §4.3, contracts §13) — task M5-04.
//!
//! Generates the `system/blockMeshDict` for the *background* hex mesh: a
//! single axis-aligned block over [`CfdPlan::domain`] with uniform grading.
//!
//! # Canonical box
//!
//! The block is always the canonical axis-aligned box over `plan.domain`
//! (external flow: the padded box around the part AABB computed by
//! `plan_case`; internal flow: the part-enclosing box). [`CfdPlan::flow_direction`]
//! does not rotate anything (v1: ±x/±y/±z only, decision D11, so the block
//! stays a single hex) — it only selects *which* face of the canonical box is
//! the upstream [`PatchKind::Inlet`] patch: the face the flow enters through
//! is the box face at the "negative" end of the flow axis when the flow
//! travels in the axis' positive direction, and vice versa.
//!
//! # Patches (contracts §13)
//!
//! * External: `inlet` (upstream face, type `patch`), `outlet` (downstream
//!   face, type `patch`), `sides` (the 4 lateral faces, type `symmetry`).
//! * Internal: `background` (all 6 faces, type `wall`; snappyHexMesh removes
//!   it). Internal vs external is detected via [`CfdPlan::is_internal`] (the
//!   presence of a [`PatchKind::Background`] patch in `plan.patches`).
//!
//! # Cells
//!
//! [`CfdPlan::cells`] are consumed verbatim; `plan_case` fills them from the
//! background size with [`cells_for`]. Grading is uniform
//! `simpleGrading (1 1 1)` for v1 (`FoamValue::Raw`); grading toward walls is
//! a v2 nicety. `convertToMeters` is 1 — everything is already SI.

use std::path::Path;

use fema_core::{Aabb, Vec3};

use crate::error::CfdError;
use crate::foam_dict::{FoamDict, FoamValue, foam_file_checked};
use crate::plan::CfdPlan;

/// Fixed blockMesh patch names (contracts §13).
const INLET: &str = "inlet";
/// Fixed blockMesh patch names (contracts §13).
const OUTLET: &str = "outlet";
/// Fixed blockMesh patch names (contracts §13).
const SIDES: &str = "sides";
/// Fixed blockMesh patch names (contracts §13).
const BACKGROUND: &str = "background";

/// Outward-oriented blockMesh face quads of the canonical box:
/// `[axis][end]`, where `axis` is 0 = x, 1 = y, 2 = z and `end` is 0 = the
/// min face, 1 = the max face. Valid for the canonical vertex layout produced
/// by [`box_vertices`] (vertices 0–3 = the z-min face counterclockwise from
/// the min corner, 4–7 = the matching z-max face, `hex (0 1 2 3 4 5 6 7)`).
const FACE_QUADS: [[[i64; 4]; 2]; 3] = [
    [[0, 4, 7, 3], [1, 2, 6, 5]], // x faces (outward −X / +X)
    [[0, 1, 5, 4], [3, 7, 6, 2]], // y faces (outward −Y / +Y)
    [[0, 3, 2, 1], [4, 5, 6, 7]], // z faces (outward −Z / +Z)
];

/// A blockMesh boundary patch: fixed name, blockMesh patch type, and the
/// box-face quads it covers.
struct BoundaryPatch {
    name: &'static str,
    /// blockMesh patch type word (`patch`, `symmetry`, `wall`).
    block_type: &'static str,
    faces: Vec<[i64; 4]>,
}

/// Builds the `blockMeshDict` body dictionary for the background box of
/// `plan`.
///
/// Entries: `convertToMeters` (1, SI), `vertices` (the 8 box corners),
/// `blocks` (a single `hex` over [`CfdPlan::cells`] with uniform
/// `simpleGrading (1 1 1)`), `edges` (empty), and `boundary` (patch names per
/// contracts §13, see the module docs).
///
/// The plan is assumed valid (see [`validate_plan`], applied by
/// [`write_block_mesh`]); a zero `flow_direction` falls back to the canonical
/// +x upstream face with a warning.
#[must_use]
pub fn block_mesh_dict(plan: &CfdPlan) -> FoamDict {
    let vertices = box_vertices(&plan.domain);
    let (flow_axis, flow_sign) = flow_axis(plan);

    let mut dict = FoamDict::new();
    dict.set("convertToMeters", 1.0)
        .set("vertices", vertices.to_vec())
        .set(
            "blocks",
            vec![FoamValue::Raw(format!(
                "hex (0 1 2 3 4 5 6 7) ({} {} {}) simpleGrading (1 1 1)",
                plan.cells[0], plan.cells[1], plan.cells[2]
            ))],
        )
        .set("edges", Vec::<FoamValue>::new())
        .set(
            "boundary",
            boundary_patches(plan, (flow_axis, flow_sign))
                .iter()
                .map(render_boundary_patch)
                .collect::<Vec<FoamValue>>(),
        );
    dict
}

/// Writes `system/blockMeshDict` under `dir` via
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) (the generated
/// dictionary is validated before it reaches disk).
///
/// # Errors
/// [`CfdError::InvalidPlan`] when `plan` cannot produce a valid block mesh
/// (non-finite or inverted domain corners, a zero cell count, or — for
/// external flow — a `flow_direction` that is not axis-aligned, decision
/// D11); [`CfdError::Io`] when the file or its `system/` directory cannot be
/// written; [`CfdError::FoamDict`] when the rendered dictionary fails
/// validation.
pub fn write_block_mesh(plan: &CfdPlan, dir: &Path) -> Result<(), CfdError> {
    validate_plan(plan)?;
    let path = dir.join("system").join("blockMeshDict");
    let content = foam_file_checked(
        "dictionary",
        "blockMeshDict",
        Some("system"),
        &block_mesh_dict(plan),
    )
    .map_err(|source| CfdError::FoamDict {
        path: path.display().to_string(),
        source,
    })?;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|source| CfdError::Io {
            path: parent.display().to_string(),
            source,
        })?;
    }
    std::fs::write(&path, content).map_err(|source| CfdError::Io {
        path: path.display().to_string(),
        source,
    })?;
    tracing::debug!("wrote {}", path.display());
    Ok(())
}

/// Computes the background cell count per direction from a background cell
/// size [m]: `ceil(extent / size)` per axis (contracts §13: `CfdPlan::cells`
/// is "from `background_size`").
///
/// A quotient sitting within 1e-9 of an exact multiple counts as that
/// multiple (binary-float edge protection). Returns 0 per axis when the
/// inputs are invalid (non-positive/non-finite `background_size`, non-finite
/// or zero extent) — `plan_case` (M5-14) validates the result.
#[must_use]
pub fn cells_for(domain: &Aabb, background_size: f64) -> [u32; 3] {
    let size = domain.size();
    std::array::from_fn(|axis| {
        if !background_size.is_finite()
            || background_size <= 0.0
            || !size[axis].is_finite()
            || size[axis] <= 0.0
        {
            return 0;
        }
        let quotient = size[axis] / background_size;
        let count = (quotient - 1.0e-9).ceil().clamp(0.0, f64::from(u32::MAX));
        count as u32
    })
}

/// Returns the 8 blockMesh vertices of the canonical box: 0–3 = the z-min
/// face ordered 0 = min corner, +x, +y, 4–7 = the matching z-max corners, so
/// that `hex (0 1 2 3 4 5 6 7)` has local axes +x (0→1), +y (1→2), +z (0→4).
fn box_vertices(domain: &Aabb) -> [Vec3; 8] {
    let min = domain.min;
    let max = domain.max;
    [
        [min[0], min[1], min[2]],
        [max[0], min[1], min[2]],
        [max[0], max[1], min[2]],
        [min[0], max[1], min[2]],
        [min[0], min[1], max[2]],
        [max[0], min[1], max[2]],
        [max[0], max[1], max[2]],
        [min[0], max[1], max[2]],
    ]
}

/// Returns the flow axis (0 = x, 1 = y, 2 = z) and its travel sign (+1/−1)
/// from [`CfdPlan::flow_direction`].
///
/// The plan carries an axis-aligned unit vector (contracts §13, validated by
/// [`validate_plan`] before writing), so the dominant component decides; a
/// zero vector (only reachable from an unvalidated plan) falls back to the
/// canonical +x with a warning.
fn flow_axis(plan: &CfdPlan) -> (usize, i64) {
    let direction = plan.flow_direction;
    let mut axis = 0;
    let mut largest = 0.0_f64;
    for (candidate, &component) in direction.iter().enumerate() {
        let magnitude = component.abs();
        if magnitude > largest {
            largest = magnitude;
            axis = candidate;
        }
    }
    if largest == 0.0 {
        tracing::warn!("flow_direction is the zero vector; assuming the canonical +x flow");
        return (0, 1);
    }
    let sign = if direction[axis] < 0.0 { -1 } else { 1 };
    (axis, sign)
}

/// Returns the blockMesh boundary patch set for `plan` (contracts §13): a
/// single `background` wall patch over all 6 faces for internal flow, or
/// `inlet`/`outlet`/`sides` (symmetry) for external flow, with the faces
/// selected by the flow axis/sign.
fn boundary_patches(plan: &CfdPlan, (flow_axis, flow_sign): (usize, i64)) -> Vec<BoundaryPatch> {
    if plan.is_internal() {
        return vec![BoundaryPatch {
            name: BACKGROUND,
            block_type: "wall",
            faces: FACE_QUADS.iter().flatten().copied().collect(),
        }];
    }

    // Upstream = the face the flow enters through: the min face of the flow
    // axis when the flow travels in the axis' positive direction, else the
    // max face. The outlet is the opposite end; everything else is `sides`.
    let upstream_end = if flow_sign > 0 { 0 } else { 1 };
    let quad = |axis: usize, end: usize| FACE_QUADS[axis][end];
    let mut patches = vec![
        BoundaryPatch {
            name: INLET,
            block_type: "patch",
            faces: vec![quad(flow_axis, upstream_end)],
        },
        BoundaryPatch {
            name: OUTLET,
            block_type: "patch",
            faces: vec![quad(flow_axis, 1 - upstream_end)],
        },
    ];
    let sides: Vec<[i64; 4]> = (0..3)
        .flat_map(|axis| [(axis, 0), (axis, 1)])
        .filter(|&(axis, _)| axis != flow_axis)
        .map(|(axis, end)| FACE_QUADS[axis][end])
        .collect();
    patches.push(BoundaryPatch {
        name: SIDES,
        block_type: "symmetry",
        faces: sides,
    });
    patches
}

/// Renders one boundary patch as a `boundary` list entry:
/// `name { type patch; faces ((0 4 7 3)); }`.
///
/// The names and types are compile-time constants (see the `INLET`-family
/// consts), so the verbatim [`FoamValue::Raw`] emission cannot corrupt the
/// dictionary.
fn render_boundary_patch(patch: &BoundaryPatch) -> FoamValue {
    let quads = patch
        .faces
        .iter()
        .map(|quad| format!("({} {} {} {})", quad[0], quad[1], quad[2], quad[3]))
        .collect::<Vec<_>>()
        .join(" ");
    FoamValue::Raw(format!(
        "{name} {{ type {block_type}; faces ({quads}); }}",
        name = patch.name,
        block_type = patch.block_type,
        quads = quads,
    ))
}

/// Validates the parts of `plan` the blockMeshDict depends on.
///
/// # Errors
/// [`CfdError::InvalidPlan`] describing the first problem found.
fn validate_plan(plan: &CfdPlan) -> Result<(), CfdError> {
    for axis in 0..3 {
        for (end, corner) in [
            ("min", plan.domain.min[axis]),
            ("max", plan.domain.max[axis]),
        ] {
            if !corner.is_finite() {
                return Err(CfdError::InvalidPlan(format!(
                    "domain.{end}[{axis}] is not finite ({corner})"
                )));
            }
        }
        if plan.domain.min[axis] > plan.domain.max[axis] {
            return Err(CfdError::InvalidPlan(format!(
                "domain.min[{axis}] ({}) is greater than domain.max[{axis}] ({})",
                plan.domain.min[axis], plan.domain.max[axis]
            )));
        }
    }
    for (axis, &count) in plan.cells.iter().enumerate() {
        if count == 0 {
            return Err(CfdError::InvalidPlan(format!(
                "cells[{axis}] is zero: the background box needs at least one cell per \
                 direction (check background_size against the domain extent)"
            )));
        }
    }
    if !plan.is_internal() {
        validate_flow_direction(plan.flow_direction)?;
    }
    Ok(())
}

/// Checks that `direction` is an axis-aligned (±x/±y/±z) flow direction
/// (decision D11): finite, non-zero, and with the non-dominant components
/// negligible relative to the dominant one.
///
/// # Errors
/// [`CfdError::InvalidPlan`] naming the offending component(s).
fn validate_flow_direction(direction: Vec3) -> Result<(), CfdError> {
    if direction.iter().any(|component| !component.is_finite()) {
        return Err(CfdError::InvalidPlan(format!(
            "flow_direction {direction:?} contains a non-finite component"
        )));
    }
    let (axis, &largest) = direction
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
        .unwrap_or((0, &0.0));
    if largest == 0.0 {
        return Err(CfdError::InvalidPlan(
            "flow_direction is the zero vector: external flow must point along ±x, ±y or ±z \
             (decision D11)"
                .to_owned(),
        ));
    }
    for (candidate, &component) in direction.iter().enumerate() {
        if candidate != axis && component.abs() > 1.0e-6 * largest.abs() {
            return Err(CfdError::InvalidPlan(format!(
                "flow_direction {direction:?} is not axis-aligned: component {candidate} \
                 deviates from the dominant axis {axis}; external flow must point along \
                 ±x, ±y or ±z (decision D11)"
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::plan::{PatchKind, PatchPlan, ResolvedReference};
    use crate::properties::FluidProperties;

    /// Air-like resolved fluid for the fixture plans.
    fn air() -> FluidProperties {
        FluidProperties {
            name: "air".to_owned(),
            rho: 1.2,
            nu: 1.5e-5,
            mu: 1.8e-5,
            cp: 1005.0,
            gamma: 1.4,
            r_specific: 287.0,
            pr: 0.71,
        }
    }

    /// Neutral resolved reference quantities for the fixture plans.
    fn reference() -> ResolvedReference {
        ResolvedReference {
            area: 1.0,
            length: 1.0,
            velocity: 10.0,
            center: [0.5, 0.5, 0.5],
            drag_dir: [1.0, 0.0, 0.0],
            lift_dir: [0.0, 0.0, 1.0],
            pitch_axis: [0.0, 1.0, 0.0],
            rho: 1.2,
            p_ref: 101_325.0,
        }
    }

    /// External plan for a unit-cube part (AABB [0,1]³) with padding
    /// upstream 1 m, downstream 2 m, lateral 0.5 m along +x, background size
    /// 0.5 m ⇒ domain [−1,3]×[−0.5,1.5]×[−0.5,1.5], cells (8, 4, 4).
    fn external_plan() -> CfdPlan {
        CfdPlan {
            solver: "simpleFoam",
            compressible: false,
            transient: false,
            flow_direction: [1.0, 0.0, 0.0],
            domain: Aabb {
                min: [-1.0, -0.5, -0.5],
                max: [3.0, 1.5, 1.5],
            },
            cells: [8, 4, 4],
            patches: vec![
                PatchPlan {
                    name: INLET.to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: OUTLET.to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: SIDES.to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: Vec::new(),
                    bc: None,
                },
            ],
            fluid: air(),
            turbulence: fema_core::case::TurbulenceModel::KOmegaSst,
            location_in_mesh: [2.5, 1.25, 1.25],
            reference: reference(),
            processes: 1,
        }
    }

    /// Internal plan: a box enclosing the part, with the removable
    /// `background` wall patch (contracts §13).
    fn internal_plan() -> CfdPlan {
        CfdPlan {
            flow_direction: [0.0, 0.0, 0.0],
            domain: Aabb {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 1.0, 1.0],
            },
            cells: [4, 2, 2],
            patches: vec![PatchPlan {
                name: BACKGROUND.to_owned(),
                kind: PatchKind::Background,
                faces: Vec::new(),
                bc: None,
            }],
            location_in_mesh: [1.0, 0.5, 0.5],
            ..external_plan()
        }
    }

    /// Extracts the `vertices` list of the dictionary (test helper).
    fn vertices_of(dict: &FoamDict) -> Vec<Vec3> {
        let (_, value) = dict
            .entries
            .iter()
            .find(|(key, _)| key == "vertices")
            .expect("blockMeshDict has a vertices entry");
        match value {
            FoamValue::List(values) => values
                .iter()
                .map(|value| match value {
                    FoamValue::Vector(vector) => *vector,
                    other => panic!("vertex must be a vector, got {other:?}"),
                })
                .collect(),
            other => panic!("vertices must be a list, got {other:?}"),
        }
    }

    /// Extracts the `boundary` list of raw entries (test helper).
    fn boundary_of(dict: &FoamDict) -> Vec<String> {
        let (_, value) = dict
            .entries
            .iter()
            .find(|(key, _)| key == "boundary")
            .expect("blockMeshDict has a boundary entry");
        match value {
            FoamValue::List(values) => values
                .iter()
                .map(|value| match value {
                    FoamValue::Raw(text) => text.clone(),
                    other => panic!("boundary entry must be raw, got {other:?}"),
                })
                .collect(),
            other => panic!("boundary must be a list, got {other:?}"),
        }
    }

    /// Extracts the `blocks` list of raw entries (test helper).
    fn blocks_of(dict: &FoamDict) -> Vec<String> {
        let (_, value) = dict
            .entries
            .iter()
            .find(|(key, _)| key == "blocks")
            .expect("blockMeshDict has a blocks entry");
        match value {
            FoamValue::List(values) => values
                .iter()
                .map(|value| match value {
                    FoamValue::Raw(text) => text.clone(),
                    other => panic!("block entry must be raw, got {other:?}"),
                })
                .collect(),
            other => panic!("blocks must be a list, got {other:?}"),
        }
    }

    /// The hand-computed vertices of the external fixture box
    /// [−1,3]×[−0.5,1.5]×[−0.5,1.5] in canonical order.
    fn external_vertices() -> Vec<Vec3> {
        vec![
            [-1.0, -0.5, -0.5],
            [3.0, -0.5, -0.5],
            [3.0, 1.5, -0.5],
            [-1.0, 1.5, -0.5],
            [-1.0, -0.5, 1.5],
            [3.0, -0.5, 1.5],
            [3.0, 1.5, 1.5],
            [-1.0, 1.5, 1.5],
        ]
    }

    #[test]
    fn external_vertices_are_exact_and_in_canonical_order() {
        let dict = block_mesh_dict(&external_plan());
        assert_eq!(vertices_of(&dict), external_vertices());
        assert_eq!(
            blocks_of(&dict),
            vec!["hex (0 1 2 3 4 5 6 7) (8 4 4) simpleGrading (1 1 1)".to_owned()]
        );
    }

    #[test]
    fn external_patches_are_inlet_outlet_sides_for_plus_x() {
        let patches = boundary_patches(&external_plan(), flow_axis(&external_plan()));
        assert_eq!(patches.len(), 3);
        assert_eq!(patches[0].name, "inlet");
        assert_eq!(patches[0].block_type, "patch");
        assert_eq!(patches[0].faces, vec![[0, 4, 7, 3]], "upstream = x-min");
        assert_eq!(patches[1].name, "outlet");
        assert_eq!(patches[1].block_type, "patch");
        assert_eq!(patches[1].faces, vec![[1, 2, 6, 5]], "downstream = x-max");
        assert_eq!(patches[2].name, "sides");
        assert_eq!(patches[2].block_type, "symmetry");
        assert_eq!(
            patches[2].faces,
            vec![[0, 1, 5, 4], [3, 7, 6, 2], [0, 3, 2, 1], [4, 5, 6, 7]],
            "the 4 lateral faces"
        );
    }

    #[test]
    fn flow_direction_selects_which_side_is_upstream() {
        let cases: [([f64; 3], [i64; 4], [i64; 4]); 4] = [
            ([1.0, 0.0, 0.0], [0, 4, 7, 3], [1, 2, 6, 5]), // +x: inlet x-min
            ([-1.0, 0.0, 0.0], [1, 2, 6, 5], [0, 4, 7, 3]), // -x: inlet x-max
            ([0.0, 1.0, 0.0], [0, 1, 5, 4], [3, 7, 6, 2]), // +y: inlet y-min
            ([0.0, 0.0, -1.0], [4, 5, 6, 7], [0, 3, 2, 1]), // -z: inlet z-max
        ];
        for (flow_direction, inlet, outlet) in cases {
            let plan = CfdPlan {
                flow_direction,
                ..external_plan()
            };
            let patches = boundary_patches(&plan, flow_axis(&plan));
            assert_eq!(patches[0].name, "inlet", "flow {flow_direction:?}");
            assert_eq!(patches[0].faces, vec![inlet], "flow {flow_direction:?}");
            assert_eq!(patches[1].name, "outlet", "flow {flow_direction:?}");
            assert_eq!(patches[1].faces, vec![outlet], "flow {flow_direction:?}");
            assert_eq!(patches[2].faces.len(), 4, "flow {flow_direction:?}");
        }
    }

    #[test]
    fn internal_box_uses_a_single_background_wall_patch() {
        let plan = internal_plan();
        assert!(plan.is_internal());
        let dict = block_mesh_dict(&plan);
        assert_eq!(vertices_of(&dict).len(), 8);
        assert_eq!(
            blocks_of(&dict),
            vec!["hex (0 1 2 3 4 5 6 7) (4 2 2) simpleGrading (1 1 1)".to_owned()]
        );
        let boundary = boundary_of(&dict);
        assert_eq!(boundary.len(), 1);
        assert_eq!(
            boundary[0],
            "background { type wall; faces ((0 4 7 3) (1 2 6 5) (0 1 5 4) (3 7 6 2) \
             (0 3 2 1) (4 5 6 7)); }"
        );
    }

    #[test]
    fn cells_computed_from_background_size() {
        // The external fixture: extents 4 / 2 / 2 m at background size 0.5 m.
        let domain = Aabb {
            min: [-1.0, -0.5, -0.5],
            max: [3.0, 1.5, 1.5],
        };
        assert_eq!(cells_for(&domain, 0.5), [8, 4, 4]);
        // Non-integer quotient rounds up: ceil(1/0.3) = 4.
        let unit = Aabb {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
        };
        assert_eq!(cells_for(&unit, 0.3), [4, 4, 4]);
        // A quotient within 1e-9 of an exact multiple counts as the multiple
        // (0.4/0.1 evaluates to 4.000000000000001, not 5).
        assert_eq!(cells_for(&unit, 0.1), [10, 10, 10]);
        // Zero/negative/non-finite background size and zero extent ⇒ 0.
        assert_eq!(cells_for(&unit, 0.0), [0, 0, 0]);
        assert_eq!(cells_for(&unit, -1.0), [0, 0, 0]);
        assert_eq!(cells_for(&unit, f64::NAN), [0, 0, 0]);
        assert_eq!(
            cells_for(
                &Aabb {
                    min: [0.0; 3],
                    max: [0.0; 3]
                },
                0.5
            ),
            [0, 0, 0]
        );
    }

    #[test]
    fn external_block_mesh_dict_snapshot() {
        let dict = block_mesh_dict(&external_plan());
        let file = foam_file_checked("dictionary", "blockMeshDict", Some("system"), &dict)
            .expect("external fixture dict must be valid");
        insta::assert_snapshot!(file);
    }

    #[test]
    fn internal_block_mesh_dict_snapshot() {
        let dict = block_mesh_dict(&internal_plan());
        let file = foam_file_checked("dictionary", "blockMeshDict", Some("system"), &dict)
            .expect("internal fixture dict must be valid");
        insta::assert_snapshot!(file);
    }

    #[test]
    fn writes_system_block_mesh_dict() {
        let dir = tempfile::tempdir().expect("tempdir");
        write_block_mesh(&external_plan(), dir.path()).expect("write must succeed");
        let path = dir.path().join("system/blockMeshDict");
        let content = std::fs::read_to_string(&path).expect("file must exist");
        assert!(content.contains("object      blockMeshDict;"));
        insta::assert_snapshot!(content);
    }

    #[test]
    fn write_block_mesh_rejects_invalid_plans() {
        let dir = tempfile::tempdir().expect("tempdir");

        // Not axis-aligned (decision D11): the 45° case.
        let tilted = CfdPlan {
            flow_direction: [1.0, 1.0, 0.0],
            ..external_plan()
        };
        let error = write_block_mesh(&tilted, dir.path()).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidPlan(ref message) if message.contains("axis-aligned")),
            "unexpected error: {error}"
        );
        assert!(
            !dir.path().join("system").exists(),
            "nothing written on error"
        );

        // Zero vector.
        let zero = CfdPlan {
            flow_direction: [0.0, 0.0, 0.0],
            ..external_plan()
        };
        assert!(matches!(
            write_block_mesh(&zero, dir.path()),
            Err(CfdError::InvalidPlan(_))
        ));

        // Non-finite flow direction.
        let nan = CfdPlan {
            flow_direction: [f64::NAN, 0.0, 0.0],
            ..external_plan()
        };
        assert!(matches!(
            write_block_mesh(&nan, dir.path()),
            Err(CfdError::InvalidPlan(_))
        ));

        // Zero cells.
        let no_cells = CfdPlan {
            cells: [8, 0, 4],
            ..external_plan()
        };
        let error = write_block_mesh(&no_cells, dir.path()).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidPlan(ref message) if message.contains("cells[1]")),
            "unexpected error: {error}"
        );

        // Inverted domain extent.
        let inverted = CfdPlan {
            domain: Aabb {
                min: [3.0, -0.5, -0.5],
                max: [-1.0, 1.5, 1.5],
            },
            ..external_plan()
        };
        let error = write_block_mesh(&inverted, dir.path()).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidPlan(ref message) if message.contains("domain.min[0]")),
            "unexpected error: {error}"
        );

        // Internal plans are exempt from the flow-direction checks.
        assert!(
            write_block_mesh(&internal_plan(), dir.path()).is_ok(),
            "internal flow has no flow direction"
        );
    }

    /// Real-OpenFOAM check (task M5-04 acceptance): `blockMesh` runs on the
    /// generated dict and `checkMesh` reports a clean basic mesh. Only run
    /// with `--features test-openfoam`.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn blockmesh_and_checkmesh_accept_the_generated_dict() {
        use fema_core::ToolPaths;

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let env = crate::env::discover(&ToolPaths::detect())
            .expect("OpenFOAM must be discoverable after require_tool succeeded");
        let ctx = fema_core::RunContext::new_silent();

        let dir = tempfile::tempdir().expect("tempdir");
        write_block_mesh(&external_plan(), dir.path()).expect("write must succeed");

        let out = crate::env::run_cmd(&env, dir.path(), "blockMesh", &ctx)
            .expect("blockMesh must run on the generated dict");
        assert_eq!(out.status_code, Some(0), "blockMesh must exit cleanly");

        let out = crate::env::run_cmd(&env, dir.path(), "checkMesh", &ctx)
            .expect("checkMesh must run after blockMesh");
        assert_eq!(out.status_code, Some(0), "checkMesh must exit cleanly");
        let combined = out
            .stdout_tail
            .iter()
            .chain(&out.stderr_tail)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            combined.contains("Mesh OK."),
            "checkMesh must report a clean basic mesh:\n{combined}"
        );
    }
}
