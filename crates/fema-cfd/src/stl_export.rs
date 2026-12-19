//! Surface STL export per face group — task M5-03 (spec §4.3, §8.6).
//!
//! snappyHexMesh reads either one STL file with named regions (ASCII
//! `solid …`/`endsolid …` sections) or separate files. We export ONE
//! multi-solid ASCII STL:
//!
//! * every face group **referenced by a CFD BC** ([`export_surface_stl`]'s
//!   `referenced` argument, contracts §13 patch naming) becomes one solid
//!   named after the (sanitized) group — snappy treats each solid as a named
//!   surface region, so per-group patching works without separate files;
//! * every other face — ungrouped *and* belonging to non-referenced groups —
//!   folds into a single solid named `part`.
//!
//! The triangles are the faces' display triangulations of the
//! [`GeometryModel`] (M1-23 already stores linear triangles; Tri6 inputs were
//! split there by `TRI6_SUBTRIS`). Units are SI metres directly (decision
//! D12: the `[geometry] stl_scale` factor is applied at import).
//!
//! Two safety checks run before anything is written:
//!
//! * **Overlap**: a face entity claimed by two referenced groups would make
//!   patch ownership ambiguous — hard error naming both groups.
//! * **Watertightness**: M1-22's [`check_watertight`] runs on the *combined*
//!   surface (all solids merged). snappy fails confusingly on leaky
//!   geometry, so a leaky surface is rejected up front with the edge counts
//!   in the error message.
//!
//! ASCII formatting: coordinates and normals use 9 significant digits
//! (`{:.8e}`) — the classic precision that identifies an `f32` exactly, and
//! the STL consumers (including our own `fema_geometry::stl::read_stl`)
//! store `f32` anyway. A group name is sanitized to an OpenFOAM-usable solid
//! name by replacing every character outside `[A-Za-z0-9_]` with `_`
//! (mirroring `fema_post`'s name handling); sanitized names must stay
//! distinct and must not collide with `part` while ungrouped faces exist.
//! A referenced group with no faces in the geometry is reported with a
//! `warn!` (an empty patch is a CFD configuration smell the case writer,
//! M5-14, may turn into an error later).

use std::collections::{BTreeMap, HashMap};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use fema_core::groups::GroupDef;
use fema_core::ids::{EntityTag, Vec3};
use fema_core::math::{cross, normalize, sub};
use fema_geometry::model::{GeoFace, GeometryModel};
use fema_geometry::stl::check_watertight;
use tracing::{debug, info, warn};

use crate::error::CfdError;

/// Name of the STL solid collecting every face not owned by a referenced
/// group (the wall patch `part` of contracts §13).
const PART_SOLID: &str = "part";

/// One triangle as its three vertex positions [m].
type Tri = [Vec3; 3];

/// Exports the part's surface as one multi-solid ASCII STL grouped per face
/// group, for snappyHexMesh (contracts §13 patch naming).
///
/// `groups` are the case's named groups (`[groups]` definitions; only their
/// `faces` matter here), `referenced` lists the group names used by CFD BCs —
/// each becomes an STL solid named after the group (sanitized), and every
/// other face folds into the `part` solid. Output order: the referenced
/// groups in `referenced` order, then `part`.
///
/// The file is not written until the combined surface passed the
/// watertightness check.
///
/// # Errors
/// [`CfdError::AmbiguousPatch`] when a face belongs to two referenced
/// groups, [`CfdError::SolidNameCollision`] when two group names sanitize to
/// the same solid name (or a group collides with `part` while ungrouped
/// faces exist), [`CfdError::UnusableSurface`] when the geometry has no
/// surface triangles, [`CfdError::LeakySurface`] when the combined surface
/// is not watertight, and [`CfdError::Io`] when the file cannot be written.
pub fn export_surface_stl(
    geometry: &GeometryModel,
    groups: &BTreeMap<String, GroupDef>,
    referenced: &[String],
    path: &Path,
) -> Result<(), CfdError> {
    let (order, owners) = referenced_owners(referenced, groups)?;
    let solids = build_solids(geometry, &order, &owners)?;
    assert_watertight(&solids)?;
    write_ascii_stl(path, &solids)?;
    info!(
        path = %path.display(),
        solids = solids.len(),
        triangles = solids.iter().map(|(_, tris)| tris.len()).sum::<usize>(),
        "surface STL exported"
    );
    Ok(())
}

/// Maps every referenced face tag to its owning referenced group name.
///
/// Group names are deduplicated (listing one group twice is harmless). A tag
/// already owned by a *different* referenced group is a patch-ownership
/// ambiguity ([`CfdError::AmbiguousPatch`]); a repeated tag inside one group
/// is fine. Referenced names missing from `groups` (or with no faces at all)
/// are warned about later, once we know they own no surface.
fn referenced_owners(
    referenced: &[String],
    groups: &BTreeMap<String, GroupDef>,
) -> Result<(Vec<String>, HashMap<EntityTag, String>), CfdError> {
    let mut order: Vec<String> = Vec::new();
    let mut owners: HashMap<EntityTag, String> = HashMap::new();
    for name in referenced {
        if order.iter().any(|seen| seen == name) {
            continue;
        }
        order.push(name.clone());
        let Some(def) = groups.get(name) else {
            warn!(
                group = %name,
                "referenced CFD group is not defined in [groups]; it will get no surface"
            );
            continue;
        };
        for &tag in &def.faces {
            match owners.get(&tag) {
                // The same tag twice in one group is not an ambiguity.
                Some(first) if first != name => {
                    return Err(CfdError::AmbiguousPatch {
                        face: tag,
                        first: first.clone(),
                        second: name.clone(),
                    });
                }
                Some(_) | None => {
                    owners.insert(tag, name.clone());
                }
            }
        }
    }
    Ok((order, owners))
}

/// Formats one coordinate with 9 significant digits (`{:.8e}`) — the
/// precision that identifies an `f32` exactly, which is what STL consumers
/// store anyway.
fn f9(value: f64) -> String {
    format!("{value:.8e}")
}

/// Unit facet normal by the right-hand rule (`[0, 0, 0]` for a degenerate
/// triangle, as M1-22's writer does).
fn facet_normal(tri: &Tri) -> Vec3 {
    normalize(cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]))).unwrap_or([0.0; 3])
}

/// The world-space positions of one face triangle, or `None` when the
/// triangulation references a vertex the face does not carry (malformed
/// model data; the triangle is skipped with a warning instead of panicking —
/// the watertightness check then reports the resulting leak).
fn face_tri(face: &GeoFace, triangle: [u32; 3]) -> Option<Tri> {
    let mut tri: Tri = [[0.0; 3]; 3];
    for (slot, &index) in tri.iter_mut().zip(triangle.iter()) {
        match face.positions.get(index as usize) {
            Some(&position) => *slot = position,
            None => return None,
        }
    }
    Some(tri)
}

// ------------------------------------------------------------- solid list ---

/// Collects, sanitizes and orders the solids to write.
///
/// Referenced groups keep `referenced` order; `part` comes last and only
/// when ungrouped faces exist. Groups whose faces are all absent from the
/// geometry produce no solid and a `warn!`.
fn build_solids(
    geometry: &GeometryModel,
    order: &[String],
    owners: &HashMap<EntityTag, String>,
) -> Result<Vec<(String, Vec<Tri>)>, CfdError> {
    let mut per_group: HashMap<&str, Vec<Tri>> = HashMap::new();
    let mut part: Vec<Tri> = Vec::new();

    for face in &geometry.faces {
        let group = owners.get(&face.id).map(String::as_str);
        for &triangle in &face.triangles {
            let Some(tri) = face_tri(face, triangle) else {
                warn!(
                    face = face.id,
                    ?triangle,
                    "skipping face triangle with out-of-range vertex index"
                );
                continue;
            };
            match group {
                Some(name) => per_group.entry(name).or_default().push(tri),
                None => part.push(tri),
            }
        }
    }

    // Sanitize the referenced names that actually own surface and reject
    // collisions before anything is written.
    let mut by_solid: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for name in order {
        if per_group.contains_key(name.as_str()) {
            by_solid
                .entry(sanitize_solid_name(name))
                .or_default()
                .push(name.clone());
        }
    }
    for (solid, names) in &by_solid {
        if names.len() > 1 {
            return Err(CfdError::SolidNameCollision {
                name: solid.clone(),
                groups: names.clone(),
            });
        }
    }
    if !part.is_empty() && by_solid.contains_key(PART_SOLID) {
        let group = order
            .iter()
            .find(|name| sanitize_solid_name(name) == PART_SOLID)
            .cloned()
            .unwrap_or_else(|| PART_SOLID.to_owned());
        return Err(CfdError::SolidNameCollision {
            name: PART_SOLID.to_owned(),
            groups: vec![group, "the ungrouped faces".to_owned()],
        });
    }

    let mut solids: Vec<(String, Vec<Tri>)> = Vec::new();
    for name in order {
        match per_group.remove(name.as_str()) {
            Some(tris) if !tris.is_empty() => {
                solids.push((sanitize_solid_name(name), tris));
            }
            _ => warn!(
                group = %name,
                "referenced CFD group has no faces in the geometry; the snappy region and patch will be empty"
            ),
        }
    }
    if !part.is_empty() {
        solids.push((PART_SOLID.to_owned(), part));
    }

    if solids.is_empty() {
        return Err(CfdError::UnusableSurface(
            "the geometry model has no surface triangles to export".to_owned(),
        ));
    }
    Ok(solids)
}

/// Maps a group name to a valid OpenFOAM word usable as an STL solid /
/// snappy region name: every character outside `[A-Za-z0-9_]` becomes `_`
/// (the same shape as `fema_post`'s name sanitization), an empty result
/// becomes `_`.
fn sanitize_solid_name(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if cleaned.is_empty() {
        "_".to_owned()
    } else {
        cleaned
    }
}

// ----------------------------------------------------------- watertightness ---

/// Runs M1-22's checker on the combined surface of all solids.
///
/// The solids' triangles are merged into one soup with exactly-equal vertex
/// positions shared (the vertices of adjacent faces come from the same MSH
/// node list, so they are bit-identical); any remaining seam then shows up
/// as an open edge, which is what we want to surface.
///
/// # Errors
/// [`CfdError::UnusableSurface`] when a face would need more than the `u32`
/// index space allows, [`CfdError::LeakySurface`] when the combined surface
/// has open, non-manifold or inconsistently oriented edges.
fn assert_watertight(solids: &[(String, Vec<Tri>)]) -> Result<(), CfdError> {
    let mut vertices: Vec<Vec3> = Vec::new();
    // Exactly-equal positions share a vertex; the key is the bit pattern so
    // `f64` can be hashed (the coordinates are finite STL geometry).
    let mut vertex_index: HashMap<[u64; 3], u32> = HashMap::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();

    for (_, solid_tris) in solids {
        for tri in solid_tris {
            let mut ids = [0u32; 3];
            for (slot, &position) in ids.iter_mut().zip(tri.iter()) {
                let next = match u32::try_from(vertices.len()) {
                    Ok(next) => next,
                    Err(_) => {
                        return Err(CfdError::UnusableSurface(format!(
                            "the surface has more than {} unique vertices, beyond the u32 index space",
                            u32::MAX
                        )));
                    }
                };
                *slot = *vertex_index
                    .entry(position.map(f64::to_bits))
                    .or_insert_with(|| {
                        vertices.push(position);
                        next
                    });
            }
            tris.push(ids);
        }
    }

    debug!(
        vertices = vertices.len(),
        triangles = tris.len(),
        "checking exported surface for watertightness"
    );
    let report = check_watertight(&vertices, &tris);
    if report.open_edges > 0 || report.nonmanifold_edges > 0 || report.inconsistent_edges > 0 {
        let example = report
            .example_problem_point
            .map(|p| format!(" (e.g. near ({:.3}, {:.3}, {:.3}))", p[0], p[1], p[2]))
            .unwrap_or_default();
        return Err(CfdError::LeakySurface {
            open_edges: report.open_edges,
            nonmanifold_edges: report.nonmanifold_edges,
            inconsistent_edges: report.inconsistent_edges,
            example,
        });
    }
    Ok(())
}

// ---------------------------------------------------------------- writing ---

/// Writes the multi-solid ASCII STL: `solid <name>` … `endsolid <name>`
/// per group, 9-significant-digit coordinates, facet normals from the
/// triangle geometry.
///
/// # Errors
/// [`CfdError::Io`] when the file (or its parent directory) cannot be
/// written.
fn write_ascii_stl(path: &Path, solids: &[(String, Vec<Tri>)]) -> Result<(), CfdError> {
    let io_err = |source: std::io::Error| CfdError::Io {
        path: path.display().to_string(),
        source,
    };

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent).map_err(|source| CfdError::Io {
            path: parent.display().to_string(),
            source,
        })?;
    }

    let file = File::create(path).map_err(io_err)?;
    let mut out = BufWriter::new(file);
    for (name, tris) in solids {
        writeln!(out, "solid {name}").map_err(io_err)?;
        for tri in tris {
            let n = facet_normal(tri);
            writeln!(out, " facet normal {} {} {}", f9(n[0]), f9(n[1]), f9(n[2]))
                .map_err(io_err)?;
            writeln!(out, "  outer loop").map_err(io_err)?;
            for vertex in tri {
                writeln!(
                    out,
                    "   vertex {} {} {}",
                    f9(vertex[0]),
                    f9(vertex[1]),
                    f9(vertex[2])
                )
                .map_err(io_err)?;
            }
            writeln!(out, "  endloop").map_err(io_err)?;
            writeln!(out, " endfacet").map_err(io_err)?;
        }
        writeln!(out, "endsolid {name}").map_err(io_err)?;
    }
    out.flush().map_err(io_err)?;
    Ok(())
}

// ------------------------------------------------------------------ tests ---

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use approx::assert_relative_eq;
    use fema_core::math::Aabb;
    use fema_geometry::stl::read_stl;
    use tempfile::TempDir;

    use super::*;

    /// A unit tetrahedron as a hand-built [`GeometryModel`]: four faces of
    /// one triangle each, ids 1..4, positively oriented volume. All
    /// coordinates are exactly representable in `f32`, so an ASCII STL
    /// round-trip is exact.
    fn tet_model() -> GeometryModel {
        let corners: [Vec3; 4] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        // Outward-oriented faces (each opposite one corner), id, corners:
        let outward: [(EntityTag, [usize; 3]); 4] = [
            (1, [1, 2, 3]),
            (2, [0, 3, 2]),
            (3, [0, 1, 3]),
            (4, [0, 2, 1]),
        ];
        let faces = outward
            .into_iter()
            .map(|(id, corner_ids)| {
                let positions: Vec<Vec3> = corner_ids.map(|i| corners[i]).to_vec();
                let area = 0.5
                    * fema_core::math::norm(fema_core::math::cross(
                        sub(positions[1], positions[0]),
                        sub(positions[2], positions[0]),
                    ));
                GeoFace {
                    id,
                    area,
                    positions,
                    triangles: vec![[0, 1, 2]],
                    adjacent_volumes: vec![1],
                }
            })
            .collect();
        GeometryModel {
            source: PathBuf::from("tet.msh"),
            bbox: Aabb::from_points(&corners),
            faces,
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    /// Builds a `[groups]` map from `(name, face tags)` pairs.
    fn groups(defs: &[(&str, &[EntityTag])]) -> BTreeMap<String, GroupDef> {
        defs.iter()
            .map(|(name, faces)| {
                (
                    (*name).to_owned(),
                    GroupDef {
                        faces: (*faces).to_vec(),
                        ..GroupDef::default()
                    },
                )
            })
            .collect()
    }

    /// The exported file's `solid …`/`endsolid` sections in file order.
    fn solid_sections(text: &str) -> Vec<String> {
        let mut sections: Vec<String> = Vec::new();
        let mut current: Option<String> = None;
        for line in text.lines() {
            if let Some(buffer) = current.as_mut() {
                buffer.push_str(line);
                buffer.push('\n');
            } else if line.starts_with("solid ") {
                current = Some(format!("{line}\n"));
            }
            if line.starts_with("endsolid")
                && let Some(buffer) = current.take()
            {
                sections.push(buffer);
            }
        }
        sections
    }

    /// Facet count of one solid section.
    fn facet_count(section: &str) -> usize {
        section
            .lines()
            .filter(|l| l.starts_with(" facet normal"))
            .count()
    }

    /// Canonical triangle-soup comparison: triangles sorted lexicographically
    /// (the coordinates are finite, so a partial-order sort is total here).
    fn canon(mut tris: Vec<Tri>) -> Vec<Tri> {
        tris.sort_by(|a, b| {
            for i in 0..3 {
                for j in 0..3 {
                    match a[i][j].partial_cmp(&b[i][j]) {
                        Some(std::cmp::Ordering::Equal) => continue,
                        Some(ordering) => return ordering,
                        None => continue,
                    }
                }
            }
            std::cmp::Ordering::Equal
        });
        tris
    }

    /// The model's triangles as a soup, in face order.
    fn model_soup(model: &GeometryModel) -> Vec<Tri> {
        model
            .faces
            .iter()
            .flat_map(|face| face.triangles.iter().filter_map(|&t| face_tri(face, t)))
            .collect()
    }

    /// Standard case: `inlet` (face 1) and `wall` (face 2) referenced,
    /// a non-referenced group `extra` (face 3), face 4 ungrouped.
    fn export_default(dir: &TempDir) -> String {
        let path = dir.path().join("surface.stl");
        export_surface_stl(
            &tet_model(),
            &groups(&[("inlet", &[1]), ("wall", &[2]), ("extra", &[3])]),
            &["inlet".to_owned(), "wall".to_owned()],
            &path,
        )
        .expect("the watertight tetrahedron must export");
        std::fs::read_to_string(&path).expect("the exported file must be readable")
    }

    #[test]
    fn exports_three_solids_with_names_and_triangle_counts() {
        let dir = TempDir::new().expect("tempdir");
        let text = export_default(&dir);

        let sections = solid_sections(&text);
        assert_eq!(sections.len(), 3, "inlet, wall, part — in that order");
        assert!(sections[0].starts_with("solid inlet\n"));
        assert!(sections[1].starts_with("solid wall\n"));
        assert!(sections[2].starts_with("solid part\n"));
        assert_eq!(facet_count(&sections[0]), 1, "face 1 → inlet");
        assert_eq!(facet_count(&sections[1]), 1, "face 2 → wall");
        assert_eq!(
            facet_count(&sections[2]),
            2,
            "faces 3 (non-referenced group) and 4 (ungrouped) fold into part"
        );
        assert!(
            !text.contains("extra"),
            "non-referenced groups are not solids"
        );
        // Watertight union passed silently (no error) — also asserted by the
        // absence of `Err` above.
    }

    /// Re-parses every solid section of the exported file with M1-22's
    /// `read_stl` and compares the union of triangles against the model.
    #[test]
    fn round_trip_reparses_the_same_triangles() {
        let dir = TempDir::new().expect("tempdir");
        let text = export_default(&dir);

        let mut reparsed: Vec<Tri> = Vec::new();
        for (i, section) in solid_sections(&text).iter().enumerate() {
            let path = dir.path().join(format!("solid_{i}.stl"));
            std::fs::write(&path, section).expect("write section");
            let (vertices, tris) = read_stl(&path).expect("the section re-parses");
            for tri in tris {
                reparsed.push(tri.map(|index| vertices[index as usize]));
            }
        }

        let want = canon(model_soup(&tet_model()));
        let got = canon(reparsed);
        assert_eq!(got.len(), want.len(), "same triangle count");
        // Tolerance 1e-9: the fixture coordinates (0 and 1) are f32-exact and
        // the 9-significant-digit output round-trips them exactly.
        for (got_tri, want_tri) in got.iter().zip(want.iter()) {
            for got_v in got_tri.iter().zip(want_tri.iter()) {
                for (a, b) in got_v.0.iter().zip(got_v.1.iter()) {
                    assert_relative_eq!(a, b, epsilon = 1e-9);
                }
            }
        }
    }

    #[test]
    fn all_faces_fold_into_part_without_referenced_groups() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("surface.stl");
        export_surface_stl(
            &tet_model(),
            &groups(&[("inlet", &[1]), ("extra", &[3])]),
            &[],
            &path,
        )
        .expect("export succeeds");

        let text = std::fs::read_to_string(&path).expect("read export");
        let sections = solid_sections(&text);
        assert_eq!(sections.len(), 1, "only `part` remains");
        assert!(sections[0].starts_with("solid part\n"));
        assert_eq!(facet_count(&sections[0]), 4, "every face is in part");
    }

    #[test]
    fn overlapping_referenced_groups_are_rejected() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("surface.stl");
        let err = export_surface_stl(
            &tet_model(),
            &groups(&[("inlet", &[1]), ("wall", &[1, 2])]),
            &["inlet".to_owned(), "wall".to_owned()],
            &path,
        )
        .expect_err("the shared face must be rejected");

        assert!(
            matches!(err, CfdError::AmbiguousPatch { face: 1, .. }),
            "{err}"
        );
        let message = err.to_string();
        assert!(
            message.contains("inlet") && message.contains("wall"),
            "{message}"
        );
        assert!(!path.exists(), "nothing is written on error");
    }

    #[test]
    fn a_repeated_tag_inside_one_group_is_not_an_overlap() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("surface.stl");
        export_surface_stl(
            &tet_model(),
            &groups(&[("inlet", &[1, 1])]),
            &["inlet".to_owned()],
            &path,
        )
        .expect("one group repeating its own tag is fine");
        let text = std::fs::read_to_string(&path).expect("read export");
        assert_eq!(facet_count(&solid_sections(&text)[0]), 1, "deduplicated");
    }

    #[test]
    fn a_leaky_surface_is_rejected_naming_the_leak_count() {
        let dir = TempDir::new().expect("tempdir");
        // Remove face 3's triangle: three open edges remain on the union.
        let mut leaky = tet_model();
        leaky.faces[2].triangles.clear();

        let err = export_surface_stl(
            &leaky,
            &groups(&[("inlet", &[1]), ("wall", &[2])]),
            &["inlet".to_owned(), "wall".to_owned()],
            &dir.path().join("surface.stl"),
        )
        .expect_err("the leaky surface must be rejected");

        assert!(
            matches!(
                err,
                CfdError::LeakySurface {
                    open_edges: 3,
                    nonmanifold_edges: 0,
                    inconsistent_edges: 0,
                    ..
                }
            ),
            "{err}"
        );
        assert!(err.to_string().contains("3 open"), "{err}");
    }

    #[test]
    fn group_names_are_sanitized_for_solid_names() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("surface.stl");
        export_surface_stl(
            &tet_model(),
            &groups(&[("cold plate-2", &[1])]),
            &["cold plate-2".to_owned()],
            &path,
        )
        .expect("export succeeds");

        let text = std::fs::read_to_string(&path).expect("read export");
        assert!(
            text.starts_with("solid cold_plate_2\n"),
            "invalid characters become underscores: {text}"
        );
    }

    #[test]
    fn sanitized_name_collisions_are_rejected() {
        let dir = TempDir::new().expect("tempdir");
        let err = export_surface_stl(
            &tet_model(),
            &groups(&[("a-b", &[1]), ("a b", &[2])]),
            &["a-b".to_owned(), "a b".to_owned()],
            &dir.path().join("surface.stl"),
        )
        .expect_err("colliding solid names must be rejected");

        assert!(
            matches!(
                err,
                CfdError::SolidNameCollision { ref name, ref groups }
                    if name == "a_b" && groups.len() == 2
            ),
            "{err}"
        );
    }

    #[test]
    fn a_group_named_part_collides_with_the_ungrouped_solid() {
        let dir = TempDir::new().expect("tempdir");
        let err = export_surface_stl(
            &tet_model(),
            &groups(&[("part", &[1])]),
            &["part".to_owned()],
            &dir.path().join("surface.stl"),
        )
        .expect_err("a referenced group named 'part' collides with the ungrouped solid");

        assert!(
            matches!(
                err,
                CfdError::SolidNameCollision { ref name, .. } if name == "part"
            ),
            "{err}"
        );
    }

    #[test]
    fn an_empty_referenced_group_is_skipped_with_a_warning() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("surface.stl");
        export_surface_stl(
            &tet_model(),
            &groups(&[("inlet", &[1]), ("ghost", &[99])]),
            &["inlet".to_owned(), "ghost".to_owned()],
            &path,
        )
        .expect("export succeeds with a warning for 'ghost'");

        let text = std::fs::read_to_string(&path).expect("read export");
        let sections = solid_sections(&text);
        assert_eq!(sections.len(), 2, "inlet and part, no ghost solid");
        assert!(sections[0].starts_with("solid inlet\n"));
        assert!(sections[1].starts_with("solid part\n"), "{text}");
        assert_eq!(
            facet_count(&sections[1]),
            3,
            "faces 2, 3 and 4 are ungrouped"
        );
    }

    #[test]
    fn a_faceless_geometry_is_rejected() {
        let dir = TempDir::new().expect("tempdir");
        let mut empty = tet_model();
        empty.faces.clear();
        let err = export_surface_stl(
            &empty,
            &BTreeMap::new(),
            &[],
            &dir.path().join("surface.stl"),
        )
        .expect_err("a geometry without faces cannot be exported");
        assert!(matches!(err, CfdError::UnusableSurface(_)), "{err}");
    }
}
