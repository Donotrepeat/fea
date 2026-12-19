//! CFD case directory assembler — task M5-14 (spec §8.6, contracts §13).
//!
//! [`write_case`] assembles the complete OpenFOAM case directory of a
//! [`CfdPlan`] from the dictionary generators of M5-04/M5-05/M5-07/M5-09/M5-10.
//! The generated layout is
//!
//! ```text
//! <dir>/
//! ├── case.toml                                   # provenance copy (§12.4 convention)
//! ├── system/
//! │   ├── blockMeshDict                           # M5-04
//! │   ├── snappyHexMeshDict                       # M5-05
//! │   ├── surfaceFeatureExtractDict               # M5-05
//! │   ├── controlDict                             # M5-10
//! │   ├── fvSchemes                               # M5-10
//! │   ├── fvSolution                              # M5-10
//! │   └── decomposeParDict                        # M5-10
//! ├── constant/
//! │   ├── transportProperties | thermophysicalProperties   # M5-07
//! │   ├── turbulenceProperties                    # M5-07
//! │   ├── polyMesh/                               # empty — blockMesh fills it (M5-15)
//! │   └── triSurface/geometry.stl                 # M5-03 surface export
//! └── 0/
//!     ├── U, p, nut, alphat                       # M5-09
//!     └── k + epsilon | omega                     # M5-09, per turbulence model
//! ```
//!
//! The file *names* come verbatim from the generators' `(relative path,
//! FoamDict)` outputs — this module never re-hardcodes a dictionary name or
//! re-derives a resolved v2312 naming decision (the ESI/OpenCFD
//! `transportProperties`/`thermophysicalProperties` split was resolved by
//! M5-07 inside [`constant_dicts`](crate::properties::constant_dicts)).
//!
//! # Idempotency
//!
//! Every file is written with overwrite (`std::fs::write`), so re-running
//! [`write_case`] into the same directory produces byte-identical dict files.
//! The directory is *never* wiped: files that a previous OpenFOAM run left
//! behind (`constant/polyMesh/` contents from an earlier `blockMesh`,
//! `postProcessing/`, time directories, …) are preserved untouched.
//!
//! # Compressible solver family
//!
//! [`field_files_0`] dispatches on [`CfdPlan::compressible`]: the
//! incompressible field set lives in `fields.rs` (M5-09), the compressible
//! `0/U`, `0/p` (absolute Pa), `0/T`, `0/alphat` set in `compressible.rs`
//! (M5-17). The `system/` and `constant/` dictionaries already cover both
//! regimes (M5-07/M5-10).
//!
//! # Consistency check
//!
//! Before any file is generated, [`validate_patch_consistency`] verifies the
//! plan's patch names/kinds/BCs agree across the blockMesh box patches, the
//! snappy surface patches and the `0/` boundaryField entries.

use std::path::Path;

use fema_core::case::Case;
use fema_geometry::model::GeometryModel;

use crate::block_mesh::write_block_mesh;
use crate::error::CfdError;
use crate::fields::field_files_0;
use crate::foam_dict::{FoamDict, foam_file_checked};
use crate::plan::{CfdPlan, validate_patch_consistency};
use crate::properties::constant_dicts;
use crate::snappy::{write_feature_extract_dict, write_snappy_dict};
use crate::stl_export::export_surface_stl;
use crate::system::system_dicts;

/// Name of the part-surface STL inside the case (the M5-03/M5-05 convention;
/// [`crate::snappy::snappy_dict`] and
/// [`feature_extract_dict`](crate::snappy::feature_extract_dict) reference the
/// same file name).
const STL_NAME: &str = "geometry.stl";

/// Provenance copy of the input case file, written to the case root (the same
/// convention as the `<case>.results/case.toml` copy of contracts §12.4).
const CASE_TOML: &str = "case.toml";

/// Assembles the complete OpenFOAM case directory for `plan` under `dir`
/// (contracts §13, task M5-14).
///
/// All dictionary bodies are generated *first* (M5-04 blockMeshDict, M5-05
/// snappy/surface-feature dictionaries, M5-07 `constant/` dictionaries, M5-10
/// `system/` dictionaries, M5-09 `0/` field files); if any generator rejects
/// the plan or case, nothing is written. The dictionaries are then rendered
/// through [`foam_file_checked`] (validated before they reach disk), the part
/// surface is exported to `constant/triSurface/geometry.stl` with
/// [`export_surface_stl`] (one solid per face group referenced by a CFD BC,
/// `part` for the rest), and a `case.toml` provenance copy is written to the
/// case root.
///
/// The call is idempotent: files are overwritten in place and existing
/// content of a previous run (e.g. `constant/polyMesh/` output of an earlier
/// `blockMesh`) is preserved — see the module docs. After writing, a dry
/// validation re-reads every generated file and compares it byte-for-byte
/// with the rendered content, and checks that the STL and `case.toml` exist
/// and are non-empty ([`foam_dict`](crate::foam_dict) ships a writer and a
/// validator but no parser, so the files cannot be re-parsed here — the
/// byte-exact re-read plus the structural banner/`FoamFile`/`object` asserts
/// of [`self_check`] are the self-check).
///
/// # Errors
///
/// [`CfdError::InvalidPlan`] when the plan fails the patch consistency check
/// ([`validate_patch_consistency`]), [`CfdError::InvalidCase`] when `case`
/// has no `[cfd]` section or carries invalid user values (including
/// compressible runs missing a required inlet temperature),
/// [`CfdError::FoamDict`] when a generated dictionary fails OpenFOAM
/// validation, [`CfdError::Io`] when a file cannot be written or re-read,
/// and the [`export_surface_stl`] errors ([`CfdError::AmbiguousPatch`],
/// [`CfdError::SolidNameCollision`], [`CfdError::UnusableSurface`],
/// [`CfdError::LeakySurface`]).
pub fn write_case(
    plan: &CfdPlan,
    case: &Case,
    geometry: &GeometryModel,
    dir: &Path,
) -> Result<(), CfdError> {
    if case.cfd.is_none() {
        return Err(CfdError::InvalidCase(
            "the case has no [cfd] section to assemble an OpenFOAM case from".to_owned(),
        ));
    }
    validate_patch_consistency(plan)?;

    // Generate every dictionary body before touching the file system, so a
    // rejected plan/case cannot leave a partial case behind.
    let system = system_dicts(plan, case)?;
    let constants = constant_dicts(plan);
    let fields = field_files_0(plan, case)?;

    // The `constant/polyMesh` directory is created empty; blockMesh (M5-15)
    // fills it. Existing content of a previous run is kept (module docs).
    for sub in [
        "system",
        "0",
        "constant",
        "constant/polyMesh",
        "constant/triSurface",
    ] {
        let path = dir.join(sub);
        std::fs::create_dir_all(&path).map_err(|source| CfdError::Io {
            path: path.display().to_string(),
            source,
        })?;
    }

    // MESH-time dictionaries (M5-04/M5-05 writers validate the plan/case on
    // the way in and render through `foam_file_checked`).
    write_block_mesh(plan, dir)?;
    write_snappy_dict(plan, case, dir)?;
    write_feature_extract_dict(STL_NAME, dir)?;

    // Solver-time dictionaries and field files, written from the generators'
    // relative paths (module docs: no file name is invented here).
    let mut rendered: Vec<(String, String)> = Vec::new();
    for (rel, body) in system.into_iter().chain(constants).chain(fields) {
        let content = render_dict(&rel, &body)?;
        write_file(dir, &rel, &content)?;
        rendered.push((rel, content));
    }

    // Part surface STL (M5-03): one solid per CFD-referenced face group, the
    // rest folds into `part`.
    let stl_path = dir.join("constant").join("triSurface").join(STL_NAME);
    let referenced = referenced_groups(plan);
    export_surface_stl(geometry, &case.groups, &referenced, &stl_path)?;

    // Provenance copy of the input case (§12.4 convention).
    let toml = case.to_toml_string().map_err(|error| {
        CfdError::InvalidCase(format!(
            "cannot serialize the {CASE_TOML} provenance copy: {error}"
        ))
    })?;
    write_file(dir, CASE_TOML, &toml)?;

    self_check(dir, &rendered, &stl_path)?;
    tracing::info!(
        dir = %dir.display(),
        dicts = rendered.len(),
        patches = plan.patches.len(),
        "assembled the OpenFOAM case directory"
    );
    Ok(())
}

/// The face-group names referenced by the plan's CFD BCs (contracts §13):
/// every part-surface patch — non-empty [`PatchPlan::faces`] — that carries a
/// BC. The leftover patches (`part`, the internal `walls`) carry no BC and
/// are *not* referenced groups; their faces fold into the `part` STL solid of
/// the export (M5-03).
fn referenced_groups(plan: &CfdPlan) -> Vec<String> {
    plan.patches
        .iter()
        .filter(|patch| patch.bc.is_some() && !patch.faces.is_empty())
        .map(|patch| patch.name.clone())
        .collect()
}

/// The `FoamFile` `class` of a generated case file: `volVectorField` for
/// `0/U`, `volScalarField` for every other `0/` field, plain `dictionary`
/// elsewhere.
fn foam_class(rel: &str) -> &'static str {
    match rel {
        "0/U" => "volVectorField",
        other if other.starts_with("0/") => "volScalarField",
        _ => "dictionary",
    }
}

/// Renders one generated dictionary into the complete file content via
/// [`foam_file_checked`], with the object name and `location` header derived
/// from the generator's relative path (`system/controlDict` → object
/// `controlDict`, location `system`).
fn render_dict(rel: &str, body: &FoamDict) -> Result<String, CfdError> {
    let (location, object) = match rel.rsplit_once('/') {
        Some((parent, object)) => (Some(parent), object),
        None => (None, rel),
    };
    foam_file_checked(foam_class(rel), object, location, body).map_err(|source| {
        CfdError::FoamDict {
            path: rel.to_owned(),
            source,
        }
    })
}

/// Writes one file under `dir`, creating parent directories and overwriting
/// any existing file (idempotent re-runs, module docs).
fn write_file(dir: &Path, rel: &str, content: &str) -> Result<(), CfdError> {
    let path = dir.join(rel);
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

/// Dry validation of the assembled case (task acceptance): every rendered
/// dictionary is re-read and compared byte-for-byte with the rendered
/// content, the standard file structure (banner, `FoamFile` header, `object`
/// line) is asserted, and the STL and `case.toml` must exist and be
/// non-empty.
///
/// [`foam_dict`](crate::foam_dict) has no parser (M5-01 ships render +
/// validation only), so the files cannot be re-parsed as dictionaries; the
/// byte-exact re-read plus the structural asserts are the documented
/// self-check. A content mismatch or a missing file is an
/// [`CfdError::Io`] with an `InvalidData` source naming the file.
fn self_check(dir: &Path, rendered: &[(String, String)], stl_path: &Path) -> Result<(), CfdError> {
    for (rel, content) in rendered {
        let path = dir.join(rel);
        let on_disk = std::fs::read(&path).map_err(|source| CfdError::Io {
            path: path.display().to_string(),
            source,
        })?;
        let object = rel.rsplit('/').next().unwrap_or(rel);
        let valid = !on_disk.is_empty()
            && on_disk.starts_with(b"/*")
            && contains(&on_disk, "FoamFile")
            && contains(&on_disk, &format!("object      {object};"));
        if !valid {
            return Err(CfdError::Io {
                path: path.display().to_string(),
                source: std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "re-read dictionary is missing the FoamFile banner/header/object line",
                ),
            });
        }
        if on_disk != content.as_bytes() {
            return Err(CfdError::Io {
                path: path.display().to_string(),
                source: std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "re-read content differs from the rendered dictionary",
                ),
            });
        }
    }

    for (path, what) in [
        (stl_path, "surface STL"),
        (&dir.join(CASE_TOML), "case.toml provenance copy"),
    ] {
        let len = std::fs::metadata(path)
            .map(|meta| meta.len())
            .map_err(|source| CfdError::Io {
                path: path.display().to_string(),
                source,
            })?;
        if len == 0 {
            return Err(CfdError::Io {
                path: path.display().to_string(),
                source: std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    format!("the written {what} is empty"),
                ),
            });
        }
    }
    Ok(())
}

/// Case-insensitive-free byte-substring helper (`haystack` contains
/// `needle`).
fn contains(haystack: &[u8], needle: &str) -> bool {
    haystack
        .windows(needle.len())
        .any(|window| window == needle.as_bytes())
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};
    use std::path::Path;

    use fema_core::Aabb;
    use fema_core::case::{Case, TurbulenceModel};
    use fema_geometry::model::{GeoFace, GeometryModel};
    use tempfile::TempDir;

    use super::*;
    use crate::error::CfdError;
    use crate::plan::{PatchKind, PatchPlan, ResolvedReference};
    use crate::properties::FluidProperties;

    /// Air-like resolved fluid (the shared fixture value).
    fn air() -> FluidProperties {
        FluidProperties {
            name: "air".to_owned(),
            rho: 1.2,
            nu: 1.516e-5,
            mu: 1.8e-5,
            cp: 1005.0,
            gamma: 1.4,
            r_specific: 287.0,
            pr: 0.71,
        }
    }

    /// Neutral resolved reference quantities (moment centre at the part
    /// centre, flow +x, lift +z).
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

    /// The raw fixture-case TOML: external steady flow, air, kOmegaSST, a
    /// `body` wall group and a `spoiler` symmetry group (the same BC set as
    /// the M5-09/M5-10 fixtures, plus the `[groups]` the STL export reads).
    fn fixture_case_text() -> String {
        r#"
[case]
name = "m5_14"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.step"

[groups]
body = { faces = [1, 2] }
spoiler = { faces = [3] }

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"

[[bc]]
type = "symmetry"
group = "spoiler"
"#
        .to_owned()
    }

    /// The external steady fixture case.
    fn fixture_case() -> Case {
        Case::from_toml_str(&fixture_case_text()).expect("the test case TOML must parse")
    }

    /// External steady simpleFoam plan over the tetrahedron model: the
    /// referenced groups `body` (faces 1, 2) and `spoiler` (face 3), the
    /// ungrouped face 4 folding into `part` (contracts §13 patch naming).
    fn external_plan() -> CfdPlan {
        let case = fixture_case();
        let bc = |index: usize| case.bcs[index].clone();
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
                    name: "inlet".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: Some(bc(0)),
                },
                PatchPlan {
                    name: "outlet".to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: Some(bc(1)),
                },
                PatchPlan {
                    name: "sides".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "body".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![1, 2],
                    bc: Some(bc(2)),
                },
                PatchPlan {
                    name: "spoiler".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: vec![3],
                    bc: Some(bc(3)),
                },
                PatchPlan {
                    name: "part".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![4],
                    bc: None,
                },
            ],
            fluid: air(),
            turbulence: TurbulenceModel::KOmegaSst,
            location_in_mesh: [2.5, 1.25, 1.25],
            reference: reference(),
            processes: 1,
        }
    }

    /// A unit tetrahedron as a hand-built [`GeometryModel`]: four faces of
    /// one triangle each (ids 1–4, positively oriented). Face 4 is left
    /// ungrouped by the fixture, so the STL gets solids `body`, `spoiler`
    /// and `part`.
    fn tet_model() -> GeometryModel {
        let corners: [fema_core::Vec3; 4] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let outward: [(u32, [usize; 3]); 4] = [
            (1, [1, 2, 3]),
            (2, [0, 3, 2]),
            (3, [0, 1, 3]),
            (4, [0, 2, 1]),
        ];
        let faces = outward
            .into_iter()
            .map(|(id, corner_ids)| {
                let positions: Vec<fema_core::Vec3> = corner_ids.map(|i| corners[i]).to_vec();
                let area = 0.5
                    * fema_core::norm(fema_core::cross(
                        fema_core::sub(positions[1], positions[0]),
                        fema_core::sub(positions[2], positions[0]),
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
            source: std::path::PathBuf::from("tet.msh"),
            bbox: Aabb::from_points(&corners),
            faces,
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    /// Writes the assembled case into a fresh temp directory.
    fn assembled(dir: &TempDir) {
        write_case(&external_plan(), &fixture_case(), &tet_model(), dir.path())
            .expect("the fixture case must assemble");
    }

    /// Recursively collects `dir`'s regular files as (relative path, bytes),
    /// sorted by path.
    fn contents(dir: &Path) -> BTreeMap<String, Vec<u8>> {
        fn walk(dir: &Path, prefix: &str, out: &mut BTreeMap<String, Vec<u8>>) {
            let entries =
                std::fs::read_dir(dir).unwrap_or_else(|error| panic!("{}: {error}", dir.display()));
            for entry in entries {
                let entry = entry.expect("read_dir entry");
                let path = entry.path();
                let rel = if prefix.is_empty() {
                    entry.file_name().to_string_lossy().into_owned()
                } else {
                    format!("{prefix}/{}", entry.file_name().to_string_lossy())
                };
                if path.is_dir() {
                    walk(&path, &rel, out);
                } else {
                    out.insert(rel, std::fs::read(&path).expect("read file"));
                }
            }
        }
        let mut out = BTreeMap::new();
        walk(dir, "", &mut out);
        out
    }

    /// The exact expected file set of the assembled external fixture case.
    fn expected_files() -> BTreeSet<String> {
        [
            "0/U",
            "0/p",
            "0/k",
            "0/omega",
            "0/nut",
            "0/alphat",
            "case.toml",
            "constant/transportProperties",
            "constant/turbulenceProperties",
            "constant/triSurface/geometry.stl",
            "system/blockMeshDict",
            "system/controlDict",
            "system/decomposeParDict",
            "system/fvSchemes",
            "system/fvSolution",
            "system/snappyHexMeshDict",
            "system/surfaceFeatureExtractDict",
        ]
        .into_iter()
        .map(str::to_owned)
        .collect()
    }

    /// Reads a written file as text.
    fn read(dir: &Path, rel: &str) -> String {
        std::fs::read_to_string(dir.join(rel)).unwrap_or_else(|error| panic!("{rel}: {error}"))
    }

    // --- directory tree (acceptance criterion) --------------------------------

    /// The assembled case contains exactly the documented file set, and
    /// `constant/polyMesh` exists as an empty directory (blockMesh fills it
    /// later, M5-15).
    #[test]
    fn assembles_the_expected_directory_tree() {
        let dir = TempDir::new().expect("tempdir");
        assembled(&dir);

        let files: BTreeSet<String> = contents(dir.path()).into_keys().collect();
        assert_eq!(files, expected_files(), "unexpected file set");

        // The polyMesh directory exists and is empty.
        let poly_mesh = dir.path().join("constant/polyMesh");
        assert!(poly_mesh.is_dir());
        assert!(
            std::fs::read_dir(&poly_mesh)
                .expect("read polyMesh")
                .next()
                .is_none(),
            "constant/polyMesh must be empty before blockMesh runs"
        );

        // Every generated dictionary carries the standard OpenFOAM banner and
        // a FoamFile header naming its object.
        let first = read(dir.path(), "system/controlDict");
        assert!(first.starts_with("/*---"), "banner first line");
        assert!(first.contains("FoamFile"));
        assert!(first.contains("object      controlDict;"));

        // The STL carries one `solid` per referenced group plus `part`.
        let stl = read(dir.path(), "constant/triSurface/geometry.stl");
        assert!(stl.contains("solid body"));
        assert!(stl.contains("solid spoiler"));
        assert!(stl.contains("solid part"));
    }

    /// Snapshots of three assembled dict files (one per directory): the
    /// controlDict, the incompressible transport properties and the kinematic
    /// pressure field file.
    #[test]
    fn assembled_dicts_snapshot() {
        let dir = TempDir::new().expect("tempdir");
        assembled(&dir);

        insta::assert_snapshot!(
            "external_control_dict_assembled",
            read(dir.path(), "system/controlDict")
        );
        insta::assert_snapshot!(
            "external_transport_properties_assembled",
            read(dir.path(), "constant/transportProperties")
        );
        insta::assert_snapshot!("external_p_field_assembled", read(dir.path(), "0/p"));
    }

    /// The `case.toml` provenance copy round-trips into the original case
    /// (the §12.4 convention).
    #[test]
    fn case_toml_provenance_round_trips() {
        let dir = TempDir::new().expect("tempdir");
        assembled(&dir);

        let toml = read(dir.path(), "case.toml");
        let copy = Case::from_toml_str(&toml).expect("the provenance copy must re-parse");
        assert_eq!(copy.case.name, "m5_14");
        assert_eq!(copy.case.analysis, fixture_case().case.analysis);
        assert_eq!(copy.groups, fixture_case().groups);
    }

    // --- idempotency (acceptance criterion) -----------------------------------

    /// Re-running overwrites every generated file with identical bytes and
    /// *keeps* previous-run artifacts (`constant/polyMesh` output of an
    /// earlier blockMesh) untouched.
    #[test]
    fn rerun_is_idempotent_and_keeps_polymesh() {
        let dir = TempDir::new().expect("tempdir");
        assembled(&dir);

        let mut before = contents(dir.path());
        // Simulate a previous blockMesh run left in constant/polyMesh.
        let points = b"previous blockMesh output".to_vec();
        before.insert("constant/polyMesh/points".to_owned(), points.clone());
        std::fs::write(dir.path().join("constant/polyMesh/points"), &points)
            .expect("seed previous mesh output");

        write_case(&external_plan(), &fixture_case(), &tet_model(), dir.path())
            .expect("the re-run must succeed");

        let after = contents(dir.path());
        assert_eq!(after, before, "re-run must be byte-identical and additive");
        assert_eq!(
            after.get("constant/polyMesh/points").map(Vec::as_slice),
            Some(points.as_slice()),
            "the previous blockMesh output must be preserved"
        );
    }

    // --- error paths -----------------------------------------------------------

    /// A compressible plan (M5-17) assembles the complete case: the
    /// compressible `0/` set (`U`, absolute `p`, `T`, `alphat`, …),
    /// `constant/thermophysicalProperties` and the compressible `system/`
    /// dictionaries, with no files left behind on rejection.
    #[test]
    fn compressible_case_is_assembled_end_to_end() {
        let dir = TempDir::new().expect("tempdir");
        let case = Case::from_toml_str(
            r#"
[case]
name = "m5_17"
analysis = "cfd.compressible.steady"

[geometry]
file = "part.step"

[groups]
body = { faces = [1, 2] }
spoiler = { faces = [3] }

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]

[cfd.reference]
pressure = 95000.0

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]
temperature = 293.15

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"

[[bc]]
type = "symmetry"
group = "spoiler"
"#,
        )
        .expect("compressible fixture case must parse");
        let loaded = fema_core::case::LoadedCase {
            case: case.clone(),
            path: std::path::PathBuf::from("m5_17.toml"),
            dir: dir.path().to_path_buf(),
        };
        let plan = crate::plan_case(&loaded, &tet_model()).expect("plan_case");
        assert_eq!(plan.solver, "rhoSimpleFoam");
        assert!(plan.compressible && !plan.transient);
        write_case(&plan, &case, &tet_model(), dir.path()).expect("compressible assembly");

        let files: BTreeSet<String> = contents(dir.path()).into_keys().collect();
        assert!(files.contains("0/T"));
        assert!(files.contains("0/alphat"));
        assert!(files.contains("constant/thermophysicalProperties"));
        assert!(!files.contains("constant/transportProperties"));
        let p = read(dir.path(), "0/p");
        assert!(p.contains("dimensions [1 -1 -2 0 0 0 0];"));
        assert!(p.contains("internalField uniform 95000;"));
        let t = read(dir.path(), "0/T");
        assert!(t.contains("internalField uniform 293.15;"));
        let alphat = read(dir.path(), "0/alphat");
        assert!(alphat.contains("compressible::alphatWallFunction"));
        assert!(alphat.contains("Prt 0.85;"));
        let control = read(dir.path(), "system/controlDict");
        assert!(control.contains("application rhoSimpleFoam;"));
    }

    /// A compressible plan missing its inlet temperature is rejected before
    /// any file is written (no partial case).
    #[test]
    fn compressible_without_inlet_temperature_leaves_no_partial_case() {
        let dir = TempDir::new().expect("tempdir");
        let plan = CfdPlan {
            solver: "rhoSimpleFoam",
            compressible: true,
            ..external_plan()
        };
        let target = dir.path().join("case");
        let error = write_case(&plan, &fixture_case(), &tet_model(), &target)
            .expect_err("the incompressible fixture has no inlet temperature");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("temperature")),
            "unexpected error: {error}"
        );
        assert!(!target.exists(), "no partial case directory may be created");
    }

    /// An inconsistent plan (e.g. a renamed box patch) is rejected by the
    /// consistency check before any file is written.
    #[test]
    fn inconsistent_patch_plan_is_rejected_without_writing() {
        let dir = TempDir::new().expect("tempdir");
        let mut plan = external_plan();
        plan.patches[0].name = "inflow".to_owned();
        let target = dir.path().join("case");
        let error = write_case(&plan, &fixture_case(), &tet_model(), &target)
            .expect_err("missing inlet box patch");
        assert!(
            matches!(&error, CfdError::InvalidPlan(message) if message.contains("inlet")),
            "unexpected error: {error}"
        );
        assert!(!target.exists());
    }

    /// A case/plan rejected by a generator produces no partial case: the
    /// dictionary bodies are generated (and validated) before any directory
    /// is created.
    #[test]
    fn generator_errors_leave_no_partial_case() {
        let dir = TempDir::new().expect("tempdir");
        // Transient plan without a [time] section: system_dicts rejects it.
        let plan = CfdPlan {
            solver: "pimpleFoam",
            transient: true,
            ..external_plan()
        };
        let target = dir.path().join("case");
        let error = write_case(&plan, &fixture_case(), &tet_model(), &target)
            .expect_err("a transient plan needs [time]");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("[time]")),
            "unexpected error: {error}"
        );
        assert!(!target.exists(), "no partial case directory may be created");
    }

    // --- referenced groups ------------------------------------------------------

    /// The STL `referenced` list is exactly the part-surface patches that
    /// carry a BC — the box patches (`inlet`, `outlet`, `sides`) and the
    /// leftover `part` patch contribute nothing.
    #[test]
    fn referenced_groups_are_the_bc_patches_with_surface() {
        let referenced = referenced_groups(&external_plan());
        assert_eq!(referenced, ["body", "spoiler"]);

        // An internal plan: the `walls` leftover patch has surface but no BC.
        let internal = CfdPlan {
            patches: vec![
                PatchPlan {
                    name: "background".to_owned(),
                    kind: PatchKind::Background,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "walls".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![1],
                    bc: None,
                },
            ],
            ..external_plan()
        };
        assert!(referenced_groups(&internal).is_empty());
    }

    // --- fluid sanity inside the assembled files ---------------------------------

    /// The assembled `0/p` carries the kinematic gauge pressure of the
    /// fixture outlet (0 Pa → 0 m²/s², ρ = 1.2): the M5-09 conversion ran
    /// through the assembler untouched.
    #[test]
    fn assembled_p_field_carries_the_kinematic_outlet_pressure() {
        let dir = TempDir::new().expect("tempdir");
        assembled(&dir);
        let text = read(dir.path(), "0/p");
        assert!(text.contains("dimensions [0 2 -2 0 0 0 0];"));
        assert!(text.contains("internalField uniform 0;"));
        let outlet = text
            .split("outlet")
            .nth(1)
            .expect("the outlet patch entry must exist");
        assert!(outlet.contains("type fixedValue;"));
        assert!(outlet.contains("value uniform 0;"));
    }

    // --- real OpenFOAM (acceptance criterion, test-openfoam) ---------------------

    /// Real-OpenFOAM check (task M5-14 acceptance): `blockMesh` accepts the
    /// assembled case and runs without error (the deeper mesh validation
    /// stays in M5-05's tests). Only run with `--features test-openfoam`.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn blockmesh_accepts_the_assembled_case() {
        use fema_core::ToolPaths;

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let env = crate::env::discover(&ToolPaths::detect())
            .expect("OpenFOAM must be discoverable after require_tool succeeded");
        let ctx = fema_core::RunContext::new_silent();

        let dir = TempDir::new().expect("tempdir");
        write_case(&external_plan(), &fixture_case(), &tet_model(), dir.path())
            .expect("the fixture case must assemble");

        let out = crate::env::run_cmd(&env, dir.path(), "blockMesh", &ctx)
            .expect("blockMesh must run on the assembled case");
        assert_eq!(out.status_code, Some(0), "blockMesh must exit cleanly");
    }
}
