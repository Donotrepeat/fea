# M0 — Foundation

This milestone sets up the workspace, the shared core types, the case-file schema, the
test kit and the results store, so that everything after it can run in parallel. Read
`README.md` → "Conventions" and `contracts.md` before starting any task.

---

### M0-01 — Workspace scaffolding & module stubs
- **Milestone / Crate:** M0 / workspace (all crates)
- **Depends on:** —
- **Size:** M
- **Goal:** Create the Cargo workspace with all 14 crates, every dependency, the feature
  flags and empty module files, so that `cargo build --workspace` and `cargo test --workspace` pass.
- **Context:** Rust edition 2024. Crates and module files are listed in README "Workspace
  layout" and "Module stubs". External crate versions are in README "Recommended external
  crates". Internal dependencies follow the README crate graph. Later tasks fill in the
  stub files and should **not** need to touch `Cargo.toml`, so declare every dependency now.
- **Files to create / modify:**
  - `Cargo.toml` (workspace root): `[workspace] members = ["crates/*"]`, `resolver = "3"`;
    `[workspace.package]` (version `0.1.0`, edition `2024`, license `MIT OR Apache-2.0`,
    rust-version); `[workspace.dependencies]` with every external crate and each internal
    crate as `fema-core = { path = "crates/fema-core" }` etc.; `[workspace.lints.rust]`
    `unsafe_code = "forbid"`, `missing_docs = "warn"`; `[workspace.lints.clippy]` `all = "warn"`;
    `[profile.release] debug = 1`, `[profile.dev.package."*"] opt-level = 2`
    (so faer/nalgebra are usable in debug tests).
  - `rust-toolchain.toml` (`channel = "stable"`, components rustfmt, clippy), `rustfmt.toml`
    (`max_width = 100`), `.gitignore` (`/target`, `*.results/`, `/tmp`).
  - `crates/<crate>/Cargo.toml` for all 14 crates, `lints.workspace = true`, deps via `workspace = true`.
  - Every module file from the README stub table, containing only a `//!` doc line that
    names its owning task (e.g. `//! Tet10 shape functions — task M1-02.`). `lib.rs` declares
    every module (`pub mod x;`) and has a crate-level `//!` doc.
  - `crates/fema-cli/src/main.rs` and `crates/fema-gui/src/main.rs`: `fn main() {}` placeholders.
  - `crates/fema-report/src/templates/*.j2` empty files; `crates/fema-core/src/material/builtin_materials.toml` containing `# filled by M2-10`.
  - `crates/fema-gui/src/render/*.wgsl`: empty files.
- **Interface:** Cargo features:
  - `fema-geometry`, `fema-mesh`, `fema-pipeline`, `fema-cli`, `fema-validation`: `test-gmsh = []`
  - `fema-cfd`, `fema-pipeline`, `fema-validation`: `test-openfoam = []`
  - `fema-validation`: `test-calculix = []`, `test-elmer = []`
  - `fema-report`: `default = ["pdf"]`, `pdf = ["dep:typst-as-lib", "dep:typst-pdf"]`
  - `fema-cli`: `default = ["gui"]`, `gui = ["dep:fema-gui"]`
  - `fema-testkit` and `fema-validation`: `publish = false`.
  - `fema-gui`: both `[lib]` and `[[bin]] name = "fema-gui"`; `fema-cli`: `[[bin]] name = "fema"`.
- **Implementation notes:** Dependencies per crate (beyond internal ones in the README graph):
  core: serde, toml, serde_json, thiserror, tracing, strsim, dirs, which, nix, chrono;
  geometry: stl_io, regex, serde_json, tracing, thiserror; mesh: regex, tracing, thiserror;
  fem: faer (features `rayon`), rayon, nalgebra, thiserror, tracing; structural/thermal: nalgebra, rayon, serde, thiserror, tracing;
  post: base64, serde, serde_json, chrono, thiserror; cfd: regex, stl_io, serde, thiserror, tracing;
  report: minijinja, png, base64, chrono, serde, typst-as-lib (optional), typst-pdf (optional);
  pipeline: anyhow, tracing, tracing-subscriber, rayon; cli: clap, anyhow, ctrlc, console, indicatif, tracing-subscriber;
  gui: eframe (features `wgpu`), egui, egui_extras, egui_plot, glam, bytemuck, rfd, png, crossbeam-channel, anyhow;
  testkit: approx, libm, tempfile; dev-deps everywhere: approx, tempfile, insta; cli dev: assert_cmd, predicates.
  If `typst-as-lib` or `eframe` needs a newer toolchain, set rust-version to match.
  Make sure the whole workspace compiles. If a dependency is unused at this stage, that's fine.
- **Acceptance criteria / tests:** `cargo build --workspace`, `cargo test --workspace`,
  `cargo clippy --workspace --all-targets -- -D warnings` (stubs may need `#![allow(missing_docs)]`
  only if a stub is truly empty: prefer a doc line), `cargo fmt --check` all succeed.
  `cargo build -p fema-report --no-default-features` succeeds.
- **Out of scope:** Any real code, CI files (M0-02).

---

### M0-02 — Base CI workflow
- **Milestone / Crate:** M0 / workspace
- **Depends on:** M0-01
- **Size:** S
- **Goal:** GitHub Actions workflow running fmt, clippy and tests on every push/PR.
- **Context:** Linux only. External-tool jobs come later (M1-36, M2-25, M3-21, M5-22). They
  enable cargo features `test-gmsh`, `test-calculix`, `test-elmer` and `test-openfoam`.
- **Files to create / modify:** `.github/workflows/ci.yml`.
- **Interface:** Jobs: `fmt` (`cargo fmt --all --check`), `clippy`
  (`cargo clippy --workspace --all-targets -- -D warnings`), `test`
  (`cargo test --workspace`), and `build-release` (`cargo build --workspace --release`).
  Ubuntu latest, `dtolnay/rust-toolchain@stable`, `Swatinem/rust-cache@v2`. Install GUI
  system deps for eframe on Ubuntu (`libxkbcommon-dev libwayland-dev libx11-dev libxcursor-dev libxrandr-dev libxi-dev libgl1-mesa-dev libgtk-3-dev`, needed by rfd).
- **Implementation notes:** Add a commented placeholder section `# external-tool jobs: see tasks M1-36, M2-25, M3-21, M5-22`.
- **Acceptance criteria / tests:** YAML is valid (`python3 -c "import yaml,sys;yaml.safe_load(open('.github/workflows/ci.yml'))"`). Commands match the conventions.
- **Out of scope:** Tool-specific jobs, release packaging.

---

### M0-03 — Core primitives: errors, ids, constants, vec3 math
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-01
- **Size:** S
- **Goal:** Implement contracts §1 (`ids.rs`, `constants.rs`, `math.rs`) and a crate-level
  `error.rs` that re-exports per-module errors once they exist.
- **Context:** `Vec3 = [f64;3]`. `Aabb` is used for mesh bounding boxes, CFD domains and
  camera fitting. Constants: Stefan–Boltzmann 5.670374419e-8 W/m²K⁴, g = 9.80665 m/s², 273.15 K.
- **Files to create / modify:** `crates/fema-core/src/{ids.rs,constants.rs,math.rs,error.rs,lib.rs}`.
- **Interface:** Exactly contracts §1. `lib.rs` re-exports `ids::*`, `math::{Aabb, ...}`.
  Derive `serde::{Serialize, Deserialize}` on `Aabb`.
- **Implementation notes:** `Aabb::empty()` uses `f64::INFINITY`/`NEG_INFINITY`.
  `diagonal()` of an empty box returns 0.0. `normalize` returns None for norm < 1e-300.
  Mark all helpers `#[inline]`.
- **Acceptance criteria / tests:** Unit tests: cross((1,0,0),(0,1,0)) = (0,0,1);
  dot/norm; normalize zero → None; `Aabb::from_points` of the cube corners gives
  center (0.5,0.5,0.5) and diagonal √3 within 1e-15; `contains` with tolerance. Clippy clean.
- **Out of scope:** Matrix types (use nalgebra in later crates).

---

### M0-04 — Mesh data model & Tet10/Tri6 topology
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-03
- **Size:** M
- **Goal:** Implement `Mesh`, `TriParent`, `MeshError` and all topology constants
  (contracts §2.1–§2.2), including `fix_orientation`, `link_boundary` and `validate`.
- **Context:** Internal Tet10 ordering = VTK: corners 0–3, mids 4:(0,1) 5:(1,2) 6:(0,2)
  7:(0,3) 8:(1,3) 9:(2,3). Tri6: corners 0,1,2, mids 3:(0,1) 4:(1,2) 5:(2,0). Copy the
  constants `TET10_FACES`, `TET10_EDGES`, `GMSH_TET10_TO_FEMA`, `TET10_FLIP`, `TRI6_FLIP`,
  `TET10_SUBTETS` and `TRI6_SUBTRIS` *verbatim* from contracts §2.1. Positive orientation:
  `dot(cross(x1−x0, x2−x0), x3−x0) > 0`.
- **Files to create / modify:** `crates/fema-core/src/{mesh.rs,topology.rs,lib.rs}`.
- **Interface:** contracts §2.2 (`Mesh` with all pub fields + methods), constants in `topology.rs`.
- **Implementation notes:**
  - `link_boundary`: build a `HashMap<[u32;3] (sorted corner ids), (tet, local_face)>`
    over all tet faces (corners = first 3 entries of each `TET10_FACES` row). For each tri,
    look up its sorted corners. If it isn't found → `MeshError::OrphanTri(i)`. Compute the
    tri normal `(x1−x0)×(x2−x0)` and the vector from the tri centroid to the tet's
    opposite corner. If the dot product is > 0 (normal points into the tet), permute the
    tri with `TRI6_FLIP`. Also check that tri mid-nodes equal the tet face mid-nodes
    (as sets); a mismatch → `Inconsistent`.
  - If a face key gets inserted twice (internal face between two tets), keep the first.
    That's fine: only boundary tris get looked up.
  - `fix_orientation`: permute any tet with negative corner volume using `TET10_FLIP`
    (`new[i] = old[TET10_FLIP[i]]`).
  - `validate`: equal lengths (`tets`/`tet_volume`, `tris`/`tri_face`, `lines`/`line_curve`,
    `points`/`point_vertex`; `tri_parent` empty or equal to tris), index ranges, |volume| > 1e-30·bbox_diag³.
- **Acceptance criteria / tests:**
  - A single reference Tet10 (corners at unit axes, mids at midpoints) has corner volume 1/6.
  - Flipping it with `TET10_FLIP` makes the volume −1/6, and `fix_orientation` restores +1/6 and returns 1.
  - Each `TET10_FACES[f]` normal (corners 0,1,2 of the row) points away from the opposite
    corner for the reference tet (dot with (opposite − face centroid) < 0).
  - `link_boundary` on the reference tet with its 4 faces given as tris in *wrong*
    orientation re-orients all of them and sets the correct `local_face`.
  - An orphan tri gives `OrphanTri`.
  - Mid-node consistency: for every `TET10_FACES` row, entries 3..6 are the mids of the edges (0,1),(1,2),(2,0) of that row according to `TET10_EDGES`. Add this as a test.
- **Out of scope:** File IO (fema-geometry / fema-post), quality metrics (M1-26).

---

### M0-05 — Material types, records & library container
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-03
- **Size:** M
- **Goal:** Implement contracts §4.1–§4.2: `MaterialRecord`, `Conductivity`,
  `ElasticModel`, `NamedMaterialRecord`, `MaterialFile`, `Elastic`, `Material`
  (+ `from_record` validation), `Orientation`, `MaterialLibrary` (without built-in data),
  and `MaterialError`.
- **Context:** Isotropic: E, ν, ρ. Orthotropic: E1, E2, E3, G12, G23, G13, ν12, ν23, ν13, ρ.
  Plus optional yield/ultimate strength, conductivity (scalar or `[k1,k2,k3]`), specific
  heat and emissivity. The TOML record format is shown in contracts §4.1. The user file
  lives at `$XDG_CONFIG_HOME/fema/materials.toml`, falling back to `~/.config/fema/materials.toml`
  (use `dirs::config_dir()`).
- **Files to create / modify:** `crates/fema-core/src/material/{mod.rs,record.rs,library.rs}`, `lib.rs`.
- **Interface:** contracts §4.1–§4.2. `MaterialLibrary::builtin()` returns
  `from_toml_str(include_str!("builtin_materials.toml"), BuiltIn)`. The file has no
  entries yet (M2-10 fills it), so return an empty library when there are none.
- **Implementation notes:**
  - Orthotropic positive-definiteness: with ν21 = ν12·E2/E1, ν32 = ν23·E3/E2, ν31 = ν13·E3/E1,
    require Δ = 1 − ν12ν21 − ν23ν32 − ν13ν31 − 2ν21ν32ν13 > 0 and all moduli > 0.
  - Error messages: `material 'X': poisson_ratio = 0.6 out of range (-1, 0.5)`.
  - `from_record` with `model = None` → `Invalid{msg:"no 'model' given"}`. Thermal-only
    materials are allowed: an elastic model is optional **only** if no elastic keys
    are present. Accept `model` absent + only thermal keys → `elastic: None`.
  - `Orientation::rotation`: Gram–Schmidt as documented. Parallel axes → `Invalid`.
  - `load_default()`: missing user file → just built-ins. A user file that exists but
    doesn't parse → error with the file path.
- **Acceptance criteria / tests:** Parse a two-material TOML (one iso, one ortho) and get the right values.
  Missing `youngs_modulus` → `Missing{prop:"youngs_modulus"}`. ν = 0.5 → error.
  Ortho with ν12 = 0.9, E1 = E2 → error (not PD). Orientation (axis1 = (0,1,0),
  axis2 = (1,0,0)) gives rows e1 = (0,1,0), e2 = (1,0,0), e3 = (0,0,−1). Conductivity
  untagged parses both `167.0` and `[1.0, 2.0, 3.0]`. `suggest("Al6061")` returns
  `"Al6061-T6"` when that's in the library. `to_record`→`from_record` round-trips.
- **Out of scope:** Built-in values (M2-10), CLI listing (M2-11), per-element resolution (M0-17).

---

### M0-06 — Case file schema (serde types + parse)
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-05
- **Size:** L
- **Goal:** Transcribe the complete case schema from contracts §5 (all structs/enums,
  default functions, `AnalysisKind` helpers, `BcSpec`/`LoadSpec` helpers, `LoadedCase`,
  `CaseError`) and make all three spec examples parse.
- **Context:** One TOML case file per analysis, SI units. The three reference examples
  below must parse exactly as written (put them in `crates/fema-core/tests/fixtures/`):

  ```toml
  # structural.toml
  [case]
  name = "bracket_static"
  analysis = "structural.static"
  [geometry]
  file = "bracket.step"
  [mesh]
  size = 0.002
  order = 2
  [[mesh.refine]]
  group = "fillet"
  size = 0.0005
  [groups]
  body = { volumes = [1] }
  mount_holes = { faces = [12, 13] }
  top_face = { faces = [4] }
  bolt_face = { faces = [7] }
  fillet = { faces = [9] }
  [[material]]
  name = "Al6061-T6"
  groups = ["body"]
  [[bc]]
  type = "fixed"
  group = "mount_holes"
  [[load]]
  type = "force"
  group = "top_face"
  vector = [0.0, 0.0, -500.0]
  [[load]]
  type = "remote"
  group = "bolt_face"
  point = [0.05, 0.0, 0.02]
  force = [100.0, 0.0, 0.0]
  moment = [0.0, 5.0, 0.0]
  coupling = "distributing"
  [[load]]
  type = "gravity"
  vector = [0.0, 0.0, -9.81]
  [output]
  vtk = true
  report = ["html", "pdf"]
  ```
  ```toml
  # thermal.toml
  [case]
  name = "heatsink_transient"
  analysis = "thermal.transient"
  [geometry]
  file = "heatsink.step"
  [mesh]
  size = 0.001
  [[material]]
  name = "Al6061-T6"
  groups = ["body"]
  [[bc]]
  type = "convection"
  group = "fins"
  h = 15.0
  ambient = 293.15
  [[bc]]
  type = "radiation"
  group = "fins"
  emissivity = 0.85
  ambient = 293.15
  [[load]]
  type = "surface_heat"
  group = "chip_contact"
  power = 10.0
  [time]
  initial_temperature = 293.15
  end = 600.0
  step = 1.0
  scheme = "backward_euler"
  [[probe]]
  name = "fin_tip"
  point = [0.0, 0.0, 0.04]
  ```
  ```toml
  # cfd.toml
  [case]
  name = "enclosure_drag"
  analysis = "cfd.incompressible.steady"
  [geometry]
  file = "enclosure.step"
  [cfd]
  type = "external"
  turbulence = "kOmegaSST"
  fluid = "air"
  [cfd.domain]
  upstream = 1.0
  downstream = 3.0
  lateral = 1.0
  [cfd.mesh]
  background_size = 0.05
  surface_level = [3, 4]
  layers = 5
  expansion_ratio = 1.2
  [[bc]]
  type = "velocity_inlet"
  velocity = [10.0, 0.0, 0.0]
  [[bc]]
  type = "pressure_outlet"
  pressure = 0.0
  [solver]
  iterations = 1000
  processes = 8
  ```
- **Files to create / modify:** `crates/fema-core/src/case/{mod.rs,schema.rs,cfd.rs}`, `lib.rs`, `crates/fema-core/tests/case_parse.rs`, fixtures.
- **Interface:** contracts §5 verbatim (types + `LoadedCase::{load, geometry_path, results_dir}`,
  `Case::from_toml_str`). `Case::validate` and `to_toml_string` are stubbed with
  `todo!()`-free placeholders: `validate` returns an empty report (M0-07 implements it),
  and `to_toml_string` uses `toml::to_string_pretty` (M0-08 improves and tests it).
- **Implementation notes:**
  - Use `#[serde(tag = "type", rename_all = "snake_case")]` for `BcSpec`/`LoadSpec`.
    Variant `Pinned` gets `#[serde(alias = "partial")]`. If serde rejects
    `deny_unknown_fields` on the internally tagged enum, put it on each variant instead
    (struct variants accept field attributes).
  - `MaterialAssignment` flattens `MaterialRecord`, so no `deny_unknown_fields` there.
  - `CaseError::Parse.message` = the toml error's `Display` (it contains line/col and a snippet).
  - `LoadedCase::load` reads the file, parses it, and stores the canonicalized dir.
- **Acceptance criteria / tests:** All three fixtures parse. Spot-check values (e.g.
  `loads[1]` is `Remote{coupling: Distributing, moment: [0,5,0], ..}`,
  `cfd.mesh.surface_level == [3,4]`, `solver.processes == Some(8)`). An unknown key
  `[[bc]] type="fixed" group="a" foo=1` gives a `Parse` error mentioning `foo`.
  `analysis = "structural.statik"` gives an error that lists the valid variants.
  `type = "partial"` parses to `Pinned`. `results_dir()` of `/x/y/case.toml` with name
  `n` is `/x/y/n.results`. Defaults: `OutputSpec::default().vtk == true`,
  `min_safety_factor == 1.0`; `MeshSpec.order` defaults to 2; `ModalSpec.modes` defaults to 6.
- **Out of scope:** Semantic validation (M0-07), pretty writing (M0-08).

---

### M0-07 — Case semantic validation
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-06
- **Size:** M
- **Goal:** Implement `Case::validate(&ValidationContext) -> ValidationReport` with clear,
  path-addressed diagnostics and "did you mean" suggestions.
- **Context:** Types from contracts §5 (`ValidationContext`, `MeshTags`, `Diagnostic`,
  `Severity`, `ValidationReport`). The implicit group `all` = all volumes (defining `all`
  yourself is an error). Paths look like `bc[2].group`, `load[0].vector`, `material[1].name`,
  `mesh.refine[0].group`, `groups.top_face.faces`.
- **Files to create / modify:** `crates/fema-core/src/case/validate.rs`, `tests/case_validate.rs`.
- **Interface:** contracts §5.
- **Implementation notes:** Rules (Error unless noted):
  1. `case.name` matches `^[A-Za-z0-9_.-]+$`.
  2. Geometry extension ∈ {step, stp, stl, msh} (case-insensitive). If `case_dir` is
     given, the file must exist. `stl_scale > 0`. `stl_scale` on non-STL → Warning.
  3. Mesh: required for structural/thermal; `size > 0`; `order == 2` ("only order = 2 (Tet10) is supported");
     `min_size < size`; refine group exists and has faces; refine size > 0.
  4. Groups: none empty; `all` is reserved. If `mesh_tags` is given, every referenced tag must exist.
  5. Every group referenced anywhere exists (Unknown → suggest with strsim jaro-winkler ≥ 0.8).
  6. Physics applicability: each BC/load's `physics()` must match `analysis.physics()`
     (e.g. `bc[0]: 'convection' is a thermal boundary condition but analysis is structural.static`).
  7. Structural: ≥ 1 material; static needs ≥ 1 load (Warning if none). Modal: loads
     ignored (Warning), supports optional. Pinned `dofs` non-empty and unique. Remote:
     `force`/`moment` not both zero (Warning). `gravity` needs density (checked later at
     resolution; skip here).
  8. Thermal: transient needs `[time]` with `initial_temperature`, `end > 0`,
     `0 < step ≤ end`. `output_times` lie within (0, end]. `h > 0`. Emissivity in [0,1].
     Steady with no Dirichlet/convection/radiation BC → Error ("temperature field is not
     determined: add a temperature, convection or radiation boundary condition").
  9. Materials: names resolve in `library` or define `model` inline. Unknown names get
     suggestions from `library.suggest`. Inline records go through `Material::from_record`
     (report its error at `material[i]`). Material `groups` must be volume groups
     (contain `volumes`) or `all`.
  10. CFD: `[cfd]` required for cfd analyses (and forbidden otherwise → Warning). External needs
      `domain` with all paddings > 0. Internal needs `location_in_mesh`. `background_size > 0`.
      `surface_level[0] ≤ surface_level[1]`. `expansion_ratio ≥ 1`. Exactly one inlet-type
      BC (velocity_inlet / mass_flow_inlet / far_field) and ≥ 1 outlet (pressure_outlet or
      far_field). `mass_flow_inlet` and `far_field` only for compressible. External flow: the inlet
      velocity must be parallel to a principal axis within 1e-6 (decision D11). Internal: inlet/outlet
      BCs need `group`. `fluid` ∈ {air, water, custom}; `custom` needs `fluid_properties`.
      Transient CFD needs `[time]`. Compressible needs a temperature on the inlet.
  11. `solver.processes ≥ 1`, `threads ≥ 1`.
  Return *all* diagnostics, not just the first.
- **Acceptance criteria / tests:** Structural fixture (from M0-06) with a library that
  contains "Al6061-T6" and correct groups → no errors. Thermal fixture → errors for
  undefined groups `body`, `fins`, `chip_contact` (exactly 3+ distinct diagnostics, each
  with a path). A misspelled group `mount_hole` → message contains `did you mean 'mount_holes'`.
  A convection BC in a structural case → physics mismatch error. CFD fixture → no
  errors. The same CFD case with velocity `[10,1,0]` → axis-alignment error. `Display`
  output has one line per diagnostic, prefixed `error:` / `warning:`.
- **Out of scope:** Mesh-dependent checks beyond `mesh_tags` (done at resolution time).

---

### M0-08 — Case TOML writer & round-trip
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-06
- **Size:** S
- **Goal:** `Case::to_toml_string()` produces readable TOML that re-parses to an equal `Case`. The GUI uses it to save case files.
- **Context:** Section order in the output: `[case]`, `[geometry]`, `[mesh]` (+ `[[mesh.refine]]`),
  `[groups]` (inline tables `name = { faces = [..] }`), `[[material]]`, `[[bc]]`, `[[load]]`,
  `[modal]`, `[time]`, `[[probe]]`, `[cfd]`…, `[solver]`, `[output]`. Skip default/empty
  sections (`skip_serializing_if`). Floats must round-trip exactly.
- **Files to create / modify:** `crates/fema-core/src/case/write.rs`, `tests/case_roundtrip.rs`.
- **Interface:** `impl Case { pub fn to_toml_string(&self) -> Result<String, CaseError>; pub fn save(&self, path: &Path) -> Result<(), CaseError>; }`
  (`save` writes atomically: temp file + rename).
- **Implementation notes:** `toml::to_string_pretty` + serde attributes probably get you
  most of the way. Make sure `groups` render as inline tables (if needed, post-process
  with `toml::Table`/`toml_edit`-like manual formatting; adding `toml_edit` as a
  dependency is allowed). Add a header comment `# FEMA case file (SI units)`.
- **Acceptance criteria / tests:** For each of the three fixtures: parse → write → parse
  gives an equal `Case` (`assert_eq!`). The written structural file contains
  `mount_holes = { faces = [12, 13] }` on one line. Writing to a temp dir and reading
  back works.
- **Out of scope:** Preserving the user's comments/formatting (not required in v1).

---

### M0-09 — Progress, cancellation & RunContext
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-03
- **Size:** S
- **Goal:** Implement contracts §6 in `progress.rs`.
- **Context:** CLI and GUI both observe long runs through `ProgressSink`. Cancellation is
  cooperative through `CancelToken`. `RunContext::tools` has type `ToolPaths` (contracts §7).
  That's implemented in M0-10, which runs in parallel: put a minimal
  `pub struct ToolPaths { gmsh: Option<PathBuf>, openfoam_bashrc: Option<PathBuf>, calculix: Option<PathBuf>, elmer: Option<PathBuf> }`
  with `Default` in `tools.rs` if it doesn't exist yet (M0-10 will extend that file;
  coordinate by keeping exactly these field names).
- **Files to create / modify:** `crates/fema-core/src/progress.rs`, (minimal) `tools.rs`, `lib.rs`.
- **Interface:** contracts §6.
- **Implementation notes:** `RunContext::stage` emits `StageStarted`, runs the closure,
  emits `StageFinished{elapsed}`. Provide a `stage_with_summary` variant taking a closure
  that returns `(T, Option<String>)`. `TracingSink` maps events to `tracing::info!/debug!`.
  `ChannelSink` ignores send errors (receiver dropped). Everything must be `Send + Sync`.
- **Acceptance criteria / tests:** A recording sink (`Mutex<Vec<ProgressEvent>>`) sees
  Started/Finished in order with elapsed ≥ the closure's sleep (5 ms). `CancelToken`
  clones share state; `check()` returns `Err(Cancelled)` after `cancel()`. `RunContext` is
  `Clone + Send + Sync` (compile-time assertion).
- **Out of scope:** CLI rendering (M1-30), GUI channel handling (M4-16).

---

### M0-10 — External tool locator & FEMA config
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-03
- **Size:** S
- **Goal:** Implement `ToolPaths`, `Tool`, `ToolError` (contracts §7) and the config file
  reader `config.rs` (`~/.config/fema/config.toml`).
- **Context:** Config format, env overrides and detection order are in contracts §7.
  OpenFOAM detection: `$WM_PROJECT_DIR/etc/bashrc`, else the lexicographically newest
  `/usr/lib/openfoam/openfoam*/etc/bashrc`, else `/opt/openfoam*/etc/bashrc`. Gmsh:
  `which("gmsh")`. CalculiX: `ccx`, then `ccx_2.*` patterns via `which`. Elmer: `ElmerSolver`.
- **Files to create / modify:** `crates/fema-core/src/{tools.rs,config.rs}`, `lib.rs`.
- **Interface:** contracts §7 `ToolPaths`, `Tool`, `ToolError`; plus
  `pub struct FemaConfig { pub tools: ToolPaths }` with `FemaConfig::load() -> Result<FemaConfig, ConfigError>`
  and `FemaConfig::path() -> Option<PathBuf>`.
- **Implementation notes:** Precedence: env var > config file > auto-detect. Expand a
  leading `~` in paths. `version(Gmsh)` runs `gmsh --version` (plain `std::process::Command`
  is fine here, with a 10 s timeout via `wait_timeout`-style polling). `version(OpenFoam)`
  runs `bash -c "source <bashrc> && foamVersion"` or reads `$WM_PROJECT_VERSION`.
  Make detection testable: `fn detect_with(env: &dyn Fn(&str) -> Option<String>, cfg: Option<FemaConfig>, which: &dyn Fn(&str) -> Option<PathBuf>) -> ToolPaths`.
- **Acceptance criteria / tests:** Unit tests of `detect_with` with fake env/which: env
  beats config, config beats which. `require(Tool::Gmsh)` on empty paths returns `NotFound`
  whose message mentions `config.toml` and `FEMA_GMSH`. Config TOML parses.
- **Out of scope:** Running tools (M0-11).

---

### M0-11 — Streaming subprocess runner
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-09
- **Size:** M
- **Goal:** Implement `process.rs` (contracts §7): spawn a process, stream stdout/stderr
  lines live, tee them into a log file, forward them as `ProgressEvent::Log`, and kill the
  process group on cancel.
- **Context:** Used for gmsh, OpenFOAM (`bash -c "source …/bashrc && simpleFoam"`, `mpirun`),
  CalculiX and Elmer. `mpirun` spawns children, so cancellation must kill the **process group**.
- **Files to create / modify:** `crates/fema-core/src/process.rs`, `lib.rs`, `tests/process.rs`.
- **Interface:** contracts §7 `ProcessSpec`, `StreamKind`, `ProcessOutput`, `run_streaming`,
  `bash_with_env`, `ProcessError`.
- **Implementation notes:** `std::process::Command` with
  `std::os::unix::process::CommandExt::process_group(0)`. Use two reader threads
  (BufReader::lines) feeding a `std::sync::mpsc` channel. The main loop does
  `recv_timeout(100ms)`, calls `on_line`, appends to the log file, emits a Log event, and
  checks `ctx.cancel`. On cancel: `nix::sys::signal::killpg(pgid, SIGTERM)`, wait up to
  2 s, then `SIGKILL`, and return `ProcessError::Cancelled`. A non-zero exit →
  `ProcessError::Failed` with the last 20 lines of stderr (or stdout if stderr is empty)
  in `tail`. Handle non-UTF-8 output with `String::from_utf8_lossy`.
  `bash_with_env` builds `program = "bash"`, `args = ["-c", format!("source '{}' >/dev/null 2>&1 && {}", bashrc, command)]`.
- **Acceptance criteria / tests:** (use `sh`/`bash`, always on Linux)
  `sh -c "echo a; echo b 1>&2; echo c"` → `on_line` sees a, b, c with the right
  StreamKind and the log file contains all 3. `sh -c "exit 3"` → `Failed{code:Some(3)}`.
  Cancellation: `sh -c "sleep 30 & sleep 30"` with the token cancelled after 200 ms
  returns `Cancelled` in < 3 s and leaves no `sleep` child behind (check via
  `kill(pid, 0)` failing on the recorded child pid). A missing program → `Spawn` error.
- **Out of scope:** Tool-specific output parsing.

---

### M0-12 — Testkit: structured box Tet10 mesher
- **Milestone / Crate:** M0 / fema-testkit
- **Depends on:** M0-04
- **Size:** M
- **Goal:** Pure-Rust generator of a Tet10 `Mesh` for an axis-aligned box, with tagged
  faces/edges/vertices like a CAD box. Benchmarks and unit tests use it without Gmsh.
- **Context:** `Mesh` (contracts §2.2) must come out with positively oriented tets, Tri6
  boundary faces with outward normals (`link_boundary` done), Line3 edges and point
  vertices. CAD-like tags for a box: volume 1. Faces: 1 = x-min, 2 = x-max, 3 = y-min,
  4 = y-max, 5 = z-min, 6 = z-max. Edges 1–12 and vertices 1–8 numbered deterministically
  (document the numbering in rustdoc).
- **Files to create / modify:** `crates/fema-testkit/src/{box_mesh.rs,lib.rs}`.
- **Interface:**
  ```rust
  pub struct BoxMeshSpec { pub min: Vec3, pub max: Vec3, pub divisions: [usize; 3] }
  pub fn box_mesh(spec: &BoxMeshSpec) -> Mesh;
  /// Applies x' = f(x) to all nodes (mid-nodes included) for mapped geometries.
  pub fn map_nodes(mesh: &mut Mesh, f: impl Fn(Vec3) -> Vec3);
  pub mod face { pub const XMIN: u32 = 1; pub const XMAX: u32 = 2; pub const YMIN: u32 = 3; pub const YMAX: u32 = 4; pub const ZMIN: u32 = 5; pub const ZMAX: u32 = 6; }
  ```
- **Implementation notes:** Build a structured grid of (2nx+1)(2ny+1)(2nz+1) nodes (the
  "double" grid gives mid-nodes for free: corner nodes at even indices). Split each hex
  cell into 6 tets with the Kuhn/Freudenthal split along the main diagonal (v0→v6), which
  is conforming across cells. For each tet, take mid-nodes from the double grid at the
  averaged index. Mid-nodes are then exactly at edge midpoints, and every Kuhn tet
  edge's midpoint sits on a double-grid point because the index average is an integer.
  Boundary tris: for each tet face whose 3 corners lie on the same box face, emit a Tri6
  tagged with that face. Lines: the edges along the 12 box edges (Line3 per cell segment).
  Points: 8 corners. Finish with `mesh.normalize().unwrap()`.
- **Acceptance criteria / tests:** `divisions=[2,1,1]` on a unit box → 12 tets. Node
  count = (2·2+1)(2·1+1)(2·1+1) = 45. Sum of tet corner volumes = box volume (1e-12
  relative). Each face tag's tri area sum equals the face area. All tri normals point
  outward (dot(normal, tri centroid − box center) > 0). `validate()` passes. 12 distinct
  curve tags, 8 vertex tags.
- **Out of scope:** Cylinders (M0-13), non-box shapes.

---

### M0-13 — Testkit: annular-sector Tet10 mesher
- **Milestone / Crate:** M0 / fema-testkit
- **Depends on:** M0-04
- **Size:** M
- **Goal:** Pure-Rust Tet10 mesh of a thick-walled cylinder sector (inner radius `ri`,
  outer `ro`, angle `θ0..θ1`, height `0..h`) with mid-nodes placed on the true curved
  geometry. It's used by the Lamé benchmark and the CalculiX cross-check.
- **Context:** Same conventions as M0-12. Face tags: 1 = inner (r = ri), 2 = outer
  (r = ro), 3 = θ = θ0 plane, 4 = θ = θ1 plane, 5 = z = 0, 6 = z = h. Volume tag 1.
- **Files to create / modify:** `crates/fema-testkit/src/{annulus_mesh.rs,lib.rs}`.
- **Interface:**
  ```rust
  pub struct AnnulusSpec { pub r_inner: f64, pub r_outer: f64, pub theta0: f64, pub theta1: f64, pub height: f64, pub divisions: [usize; 3] /* r, θ, z */ }
  pub fn annulus_mesh(spec: &AnnulusSpec) -> Mesh;
  pub mod annulus_face { pub const INNER: u32 = 1; pub const OUTER: u32 = 2; pub const THETA0: u32 = 3; pub const THETA1: u32 = 4; pub const ZMIN: u32 = 5; pub const ZMAX: u32 = 6; }
  ```
- **Implementation notes:** Build the double-grid box mesh in parametric space
  (r, θ, z) ∈ [ri, ro] × [θ0, θ1] × [0, h], the same way as M0-12. You may call
  `box_mesh` (M0-12) if it's already merged; otherwise duplicate the logic. Then map each
  node with (x, y, z) = (r cos θ, r sin θ, z). Mid-nodes end up on the curved surface
  automatically because they're mapped at their parametric midpoints. Re-run
  `normalize()` after mapping (the map may flip orientation if θ increases clockwise).
- **Acceptance criteria / tests:** Volume of a quarter annulus (ri = 0.05, ro = 0.1,
  θ ∈ [0, π/2], h = 0.01, divisions [4, 8, 1]) computed with `Mesh::tet_corner_volume`
  approaches π/4·(ro²−ri²)·h within 1% (corner volumes are linear chords). All inner-face
  nodes satisfy |r − ri| < 1e-12. `validate()` passes.
- **Out of scope:** Full 360° (avoid seam handling; benchmarks use symmetry sectors).

---

### M0-14 — Testkit: assertions, convergence, tool gating, analytics
- **Milestone / Crate:** M0 / fema-testkit
- **Depends on:** M0-01, M0-06
- **Size:** S
- **Goal:** Shared helpers for benchmark and integration tests.
- **Context:** Benchmarks run on ≥ 3 mesh refinements. The error must drop at an expected
  observed rate p = ln(e1/e2)/ln(h1/h2). External-tool tests call `require_tool`.
- **Files to create / modify:** `crates/fema-testkit/src/{assert.rs,convergence.rs,tools.rs,analytic.rs,cases.rs,lib.rs}`.
- **Interface:**
  ```rust
  pub fn assert_rel(actual: f64, expected: f64, rel_tol: f64, what: &str);        // panics with a formatted message
  pub fn observed_rates(h: &[f64], err: &[f64]) -> Vec<f64>;
  pub fn assert_convergence(h: &[f64], err: &[f64], min_rate: f64, what: &str);   // errors strictly decreasing AND every rate >= min_rate
  pub fn require_tool(tool: fema_core::Tool) -> std::path::PathBuf;              // ToolPaths::detect().require(..) or panic!("… not installed …")
  pub fn temp_dir() -> tempfile::TempDir;
  pub mod analytic {
      pub fn cantilever_tip_deflection(p: f64, l: f64, e: f64, i: f64) -> f64;   // P L³ / (3 E I)
      pub fn timoshenko_shear_deflection(p: f64, l: f64, g: f64, a: f64, kappa: f64) -> f64; // P L / (κ G A)
      pub fn cantilever_bending_stress(p: f64, l: f64, x: f64, c: f64, i: f64) -> f64;  // P (L−x) c / I
      pub fn lame_stresses(p: f64, ri: f64, ro: f64, r: f64) -> (f64 /*σr*/, f64 /*σθ*/);
      pub fn lame_radial_displacement_plane_strain(p: f64, ri: f64, ro: f64, r: f64, e: f64, nu: f64) -> f64;
      pub fn cantilever_frequencies(beta_l: &[f64], l: f64, e: f64, i: f64, rho: f64, a: f64) -> Vec<f64>;
      pub fn ss_plate_frequency(m: u32, n: u32, a: f64, b: f64, e: f64, nu: f64, rho: f64, h: f64) -> f64;
      pub fn fin_adiabatic_tip(h: f64, k: f64, d: f64, l: f64, theta_b: f64) -> (f64 /*q [W]*/, f64 /*θ(L)/θb*/);
      pub fn lumped_capacitance(t_i: f64, t_inf: f64, tau: f64, t: f64) -> f64;
      pub fn semi_infinite(t_s: f64, t_i: f64, alpha: f64, x: f64, t: f64) -> f64; // Ts + (Ti−Ts) erf(x/(2√(αt)))
      pub fn radiation_equilibrium_temperature(q: f64, eps: f64, area: f64, t_amb: f64) -> f64;
  }
  pub mod cases { /* builders: fn structural_case(name, groups, materials, bcs, loads) -> Case, etc. */ }
  ```
- **Implementation notes:** Lamé: σr = A − B/r², σθ = A + B/r², with A = p ri²/(ro²−ri²),
  B = p ri² ro²/(ro²−ri²). Plane-strain radial displacement:
  u(r) = (1+ν) p ri² / (E (ro²−ri²)) · [ (1−2ν) r + ro²/r ]. Cantilever frequencies:
  f_n = (β_n L)² / (2π L²) · √(EI/(ρA)) with β1L = 1.875104069, β2L = 4.694091133,
  β3L = 7.854757438. SS plate: f_mn = (π/2)[(m/a)² + (n/b)²] √(D/(ρh)), D = Eh³/(12(1−ν²)).
  Fin: m = √(4h/(kD)), q = √(h·πD·k·πD²/4)·θb·tanh(mL), θ(L)/θb = 1/cosh(mL). Radiation:
  T = (T_amb⁴ + Q/(εσA))^{1/4}. Use `libm::erf`. The `cases` builders make it easy to
  build `Case` values in Rust for tests (fill required sections with sensible defaults).
- **Acceptance criteria / tests:** Numeric checks: cantilever δ(P=1000, L=0.2, E=210e9,
  I=0.02⁴/12) = 9.5238e-4 (1e-4 rel). Lamé σθ(ri) for p=10e6, ri=0.05, ro=0.1 = 16.667e6.
  Fin (h=25, k=200, D=0.01, L=0.1, θb=80) q = 5.410 W (1e-3 rel), θ(L)/θb = 0.7933.
  Radiation (Q=10, ε=0.9, A=0.015, Tamb=293.15) ≈ 378.1 K (±0.2 K). Cantilever f1 for
  L=0.4, b=h=0.02 steel (E=210e9, ρ=7850) ≈ 104.4 Hz (±0.5%). `observed_rates([0.1,0.05],[1e-2,2.5e-3]) == [2.0]`.
- **Out of scope:** Mesh generation (M0-12/13).

---

### M0-15 — Result types & results-directory store
- **Milestone / Crate:** M0 / fema-post
- **Depends on:** M0-04, M0-06
- **Size:** M
- **Goal:** Implement contracts §12.1–§12.4: `Location`, `Field`, `ResultStep`,
  `ResultMesh`, `ResultSet`, `UnstructuredMesh`, `SurfacePatch` (§2.3), standard names
  (§12.2), all `Summary` types (§12.3), and `ResultsDir` with the raw-array storage layout.
- **Context:** Layout and manifest format are in contracts §12.4. Raw arrays are
  little-endian without a header. `summary.json` is the serde JSON of `Summary`
  (internally tagged by `kind`). Types referenced by summaries that live in other crates
  (`GroupReaction`, `RemotePointResult`, `SolveStats`, `ModeParticipation`,
  `GroupHeatFlow`, `MeshQualityReport`) **must be defined here in `fema-post::summary`**
  to avoid dependency cycles. Structural/thermal/mesh crates re-export or use them from
  fema-post (the contracts sketch shows them in §10/§11 for readability; their home is fema-post).
- **Files to create / modify:** `crates/fema-post/src/{results.rs,names.rs,summary.rs,store.rs,error.rs,lib.rs}`, `tests/store_roundtrip.rs`.
- **Interface:** contracts §12.1–§12.4 plus `StoreError` (`Io`, `Json`, `Format(String)`).
- **Implementation notes:** Field files are `fields/<step-id>/<name>.f64`. Write with
  `f64::to_le_bytes` into a `BufWriter`. When reading, check that
  `len == n_entities × components × 8`, where n_entities comes from the mesh
  (Node → n_nodes, Element → n_tets, Point/Cell → unstructured counts). `ResultsDir::create`
  makes the subdirectories `mesh fields vtk logs report`. `created_utc` via
  `chrono::Utc::now().to_rfc3339()`. `fema_version` = `env!("CARGO_PKG_VERSION")`.
- **Acceptance criteria / tests:** Round-trip a `ResultSet` on a 1-tet mesh with two
  steps and fields of 1, 3 and 6 components (Node & Element) plus a `StaticSummary` →
  read back equal (bitwise f64). The manifest lists every field file, and the files exist.
  An unstructured mesh with 2 cells + 1 patch round-trips. A truncated field file →
  `StoreError::Format` naming the file.
- **Out of scope:** VTK output (M1-19), CFD import (M5-16).

---

### M0-16 — Group resolution on meshes
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-04, M0-06
- **Size:** S
- **Goal:** Implement contracts §3 `resolve_groups`, `ResolvedGroup(s)`, `GroupError`.
- **Context:** Groups map entity tags to mesh items: faces → `tris` with `tri_face ∈ faces`,
  volumes → tets with `tet_volume ∈ volumes`, edges → lines with `line_curve ∈ edges`,
  vertices → points with `point_vertex ∈ vertices`. The implicit group `all` = all tets.
  `nodes` = sorted, unique union of all nodes of the selected items.
- **Files to create / modify:** `crates/fema-core/src/groups.rs`, `lib.rs`.
- **Interface:** contracts §3.
- **Implementation notes:** Pre-index `tri_face` with a `HashMap<EntityTag, Vec<u32>>`
  (likewise for the others). A missing tag → `MissingEntity{kind:"face"...}`. Unknown
  group names (at `get`) → `Unknown` with a strsim suggestion over the existing names.
  Always insert `all`.
- **Acceptance criteria / tests:** Hand-built 1-tet mesh (corner positions as in M0-04)
  with 4 tris tagged 1..4, a group `{faces=[1,2]}` → 2 tris and the union of their nodes
  (9 distinct nodes: 3+3 corners share 2, check the exact count from the face table).
  `all` has 1 tet and 10 nodes. A missing face tag 99 → error. `get("al")` → suggestion `all`.
- **Out of scope:** Validation of group *types* per use (done by consumers).

---

### M0-17 — Material resolution per element
- **Milestone / Crate:** M0 / fema-core
- **Depends on:** M0-05, M0-06, M0-16
- **Size:** S
- **Goal:** Implement contracts §4.3 `resolve_materials`, `ElementMaterials`,
  `ResolvedMaterial`, `AssignError`, and `fem_input.rs` (`FemInput`, §4.4).
- **Context:** A case `[[material]]` entry is inline if `properties.model.is_some()`
  (build with `Material::from_record(name, &properties)`). Otherwise it's looked up by
  `name` in the library. Empty `groups` = `all`. Groups must contain volumes (or be
  `all`). Each tet needs exactly one material.
- **Files to create / modify:** `crates/fema-core/src/{assign.rs,fem_input.rs,lib.rs}`.
- **Interface:** contracts §4.3, §4.4. `AssignError` variants: `Material(MaterialError)`,
  `Group(GroupError)`, `NotAVolumeGroup{index, group}`, `Unassigned{count, example_tet}`,
  `Overlap{tet, first, second}` (indices of the assignments), `TooMany` (> u16::MAX).
- **Implementation notes:** Inline material with the same name as a library material →
  `tracing::warn!` ("inline definition overrides library material"). Keep
  `assignment_index` for error messages (`material[1]`).
- **Acceptance criteria / tests:** A 2-volume mesh (two hand-built tets with
  tet_volume 1 and 2), library with "A", assignments `{name:"A", groups:["v1"]}` and an
  inline `{name:"B", model: isotropic…, groups:["v2"]}` → tet_material = [0,1].
  Leaving out v2 → `Unassigned{count:1}`. Assigning A to `all` and B to v2 → `Overlap`.
  Unknown library name → `Material(Unknown{suggestion})`.
- **Out of scope:** Analysis-specific property checks (done by solvers: e.g. modal requires density).
