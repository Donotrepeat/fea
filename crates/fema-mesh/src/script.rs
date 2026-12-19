//! Mesh `.geo` generation with size controls — task M1-24.
//!
//! [`mesh_script`] takes the shared geometry import snippet
//! (`fema_geometry::import_snippet`, M1-21 — tags must match the preview!)
//! and appends the Tet10 meshing options, size fields and the
//! `[[mesh.refine]]` distance/threshold fields derived from the case's
//! `[mesh]` table. Running gmsh on the result is task M1-25
//! ([`crate::mesher`]).
//!
//! Refine groups are resolved to CAD face tags through the case's
//! `[groups]` definitions; only their `faces` lists matter (refining is a
//! surface operation). An unknown group or a group without faces is a
//! [`MeshGenError::Spec`] naming the case path `mesh.refine[i].group`.

use std::collections::BTreeMap;

use strsim::jaro_winkler;

use fema_core::case::Case;
use fema_core::groups::GroupDef;
use fema_core::ids::EntityTag;

use crate::error::MeshGenError;

/// Case-insensitive Jaro–Winkler threshold for "did you mean …" suggestions,
/// as in `fema_core::groups` and `fema_core::material`.
const SUGGESTION_THRESHOLD: f64 = 0.8;

/// One resolved `[[mesh.refine]]` entry: CAD face tags and the size control
/// values to turn into a Distance/Threshold field pair.
struct RefineField {
    /// Sorted, deduplicated CAD face tags of the group.
    faces: Vec<EntityTag>,
    /// Target element size inside the group [m].
    size: f64,
    /// Maximum size transition distance [m].
    dist_max: f64,
}

/// Builds the complete FEM meshing `.geo` script: the geometry `snippet`
/// verbatim (from `fema_geometry::import_snippet`) plus the Tet10 meshing
/// options and size fields generated from `case`'s `[mesh]` table:
///
/// * `Mesh.ElementOrder = 2` / `SecondOrderLinear = 0` — quadratic Tet10 with
///   curved mid-side nodes placed on the geometry;
/// * `Mesh.HighOrderOptimize = 2` (elastic smoothing, decision D19) or `0`
///   when `optimize = false`; `Mesh.Optimize = 1` and `Algorithm3D = 1`
///   (Delaunay) always;
/// * `Mesh.MeshSizeMax` / `MeshSizeMin` from `[mesh] size` / `min_size`;
///   without an explicit `min_size` the default is
///   `min(size, refine sizes) / 10`;
/// * `Mesh.MeshSizeFromCurvature` when `[mesh] curvature` is set (> 0);
/// * MSH 4.1 ASCII output and `General.NumThreads`.
///
/// For every `[[mesh.refine]]` entry *i* (fields `k = 2i+1`, `k+1 = 2i+2`) a
/// `Distance` field sampling the group's faces and a `Threshold` field
/// (size from `refine.size` up to the global `size` over
/// `transition or 3·size`) are emitted, combined as a `Min` background
/// field. When refine fields exist, `Mesh.MeshSizeExtendFromBoundary` and
/// `Mesh.MeshSizeFromPoints` are switched off so only the fields control
/// the size.
///
/// `threads` is the gmsh worker count (the case's `[solver] threads`, or the
/// number of cores).
///
/// # Errors
/// [`MeshGenError::Spec`] when the case has no `[mesh]` table, or when a
/// `[[mesh.refine]]` entry names a group that is not defined in `[groups]`
/// (with a "did you mean …" suggestion) or defines no faces. The message
/// names the case path `mesh.refine[i].group`.
pub fn mesh_script(case: &Case, snippet: &str, threads: usize) -> Result<String, MeshGenError> {
    let mesh = case.mesh.as_ref().ok_or_else(|| {
        MeshGenError::Spec(
            "the case has no [mesh] table — add [mesh] with size = <max element size in m>"
                .to_owned(),
        )
    })?;

    // Resolve every refine group to its face tags first (so Spec errors are
    // reported for entry i before anything is emitted) and derive the
    // default min size from the smallest target.
    let mut refines = Vec::with_capacity(mesh.refine.len());
    let mut smallest = mesh.size;
    for (i, refine) in mesh.refine.iter().enumerate() {
        let def = case
            .groups
            .get(&refine.group)
            .ok_or_else(|| unknown_group_error(i, &refine.group, &case.groups))?;
        if def.faces.is_empty() {
            return Err(MeshGenError::Spec(format!(
                "mesh.refine[{i}].group: group '{}' defines no faces — only face groups \
                 can be refined (add faces = [<surface tag>] to [groups.{}])",
                refine.group, refine.group
            )));
        }
        let mut faces = def.faces.clone();
        faces.sort_unstable();
        faces.dedup();
        smallest = smallest.min(refine.size);
        refines.push(RefineField {
            faces,
            size: refine.size,
            dist_max: refine.transition.unwrap_or(3.0 * mesh.size),
        });
    }
    let min_size = mesh.min_size.unwrap_or(smallest / 10.0);

    let mut script = String::from(snippet);
    if !snippet.is_empty() && !snippet.ends_with('\n') {
        script.push('\n');
    }
    script.push_str("Mesh.ElementOrder = 2;\n");
    script.push_str("Mesh.SecondOrderLinear = 0;\n");
    script.push_str(&format!(
        "Mesh.HighOrderOptimize = {};\n",
        if mesh.optimize { 2 } else { 0 }
    ));
    script.push_str("Mesh.Optimize = 1;\n");
    script.push_str("Mesh.Algorithm3D = 1;\n");
    script.push_str(&format!("Mesh.MeshSizeMax = {};\n", mesh.size));
    script.push_str(&format!("Mesh.MeshSizeMin = {min_size};\n"));
    if let Some(curvature) = mesh.curvature.filter(|&c| c > 0) {
        script.push_str(&format!("Mesh.MeshSizeFromCurvature = {curvature};\n"));
    }
    script.push_str("Mesh.MshFileVersion = 4.1;\n");
    script.push_str("Mesh.Binary = 0;\n");
    script.push_str(&format!("General.NumThreads = {threads};\n"));

    if !refines.is_empty() {
        for (i, refine) in refines.iter().enumerate() {
            let k = 2 * i + 1;
            let tags = join_tags(&refine.faces);
            script.push_str(&format!(
                "Field[{k}] = Distance;\n\
                 Field[{k}].SurfacesList = {{{tags}}};\n\
                 Field[{k}].Sampling = 30;\n\
                 Field[{}] = Threshold;\n\
                 Field[{}].InField = {k};\n\
                 Field[{}].SizeMin = {};\n\
                 Field[{}].SizeMax = {};\n\
                 Field[{}].DistMin = 0;\n\
                 Field[{}].DistMax = {};\n",
                k + 1,
                k + 1,
                k + 1,
                refine.size,
                k + 1,
                mesh.size,
                k + 1,
                k + 1,
                refine.dist_max,
            ));
        }
        let threshold_fields: Vec<String> = (0..refines.len())
            .map(|i| (2 * (i + 1)).to_string())
            .collect();
        script.push_str(&format!(
            "Field[100] = Min;\nField[100].FieldsList = {{{}}};\nBackground Field = 100;\n",
            threshold_fields.join(", ")
        ));
        script.push_str("Mesh.MeshSizeExtendFromBoundary = 0;\n");
        script.push_str("Mesh.MeshSizeFromPoints = 0;\n");
    }

    tracing::debug!(
        refines = refines.len(),
        size = mesh.size,
        "generated mesh .geo script"
    );
    Ok(script)
}

/// Builds the [`MeshGenError::Spec`] for a `[[mesh.refine]]` entry whose
/// group is not defined, with a "did you mean …" hint among the defined
/// group names (threshold like `fema_core::groups`).
fn unknown_group_error(
    index: usize,
    name: &str,
    groups: &BTreeMap<String, GroupDef>,
) -> MeshGenError {
    let lowered = name.to_ascii_lowercase();
    let suggestion = groups
        .keys()
        .filter(|candidate| {
            jaro_winkler(&lowered, &candidate.to_ascii_lowercase()) > SUGGESTION_THRESHOLD
        })
        .min(); // ties go to the alphabetically first candidate
    let hint = suggestion
        .map(|candidate| format!(" (did you mean '{candidate}'?)"))
        .unwrap_or_default();
    let defined = if groups.is_empty() {
        "no groups are defined".to_owned()
    } else {
        format!(
            "defined groups: {}",
            groups.keys().cloned().collect::<Vec<_>>().join(", ")
        )
    };
    MeshGenError::Spec(format!(
        "mesh.refine[{index}].group: unknown group '{name}'{hint} — {defined}"
    ))
}

/// Joins face tags for a `.geo` list literal: `{9, 12}`.
fn join_tags(tags: &[EntityTag]) -> String {
    tags.iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(", ")
}
