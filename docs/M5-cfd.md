# M5 — CFD (OpenFOAM backend)

What this milestone delivers: the OpenFOAM backend (spec §8) — case generation from
the TOML case (blockMesh + snappyHexMesh for external/internal flow), running the
four solvers (incompressible/compressible × steady/transient) with turbulence models,
parallel runs via decomposePar/mpirun, log streaming, result import via foamToVTK,
key results (forces, coefficients, pressure drop, y⁺, residuals), the pipeline/CLI/GUI
wiring and the CFD benchmarks. Read `README.md` → "Conventions" and `contracts.md`
first — the CFD API is contracts §13, patch naming rules included, and decisions
D10 (ESI v2312+) and D11 (geometry limits) constrain everything.

---

### M5-01 — OpenFOAM dictionary writer
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-03
- **Size:** S
- **Goal:** `fema-cfd::foam_dict`: the `FoamValue`/`FoamDict` AST and `foam_file`
  header writer (contracts §13).
- **Context:** OpenFOAM dict syntax: `FoamFile { version 2.0; format ascii; class
  volScalarField; object p; }` header, then key-value entries and nested dicts.
  Rendering rules: words bare (`simpleFoam`), strings quoted, vectors `(1 0 0)`,
  lists space-separated `(1 2 3)`, dicts `key { … }`, booleans `true/false`,
  numbers: integers without a dot, reals with one (OpenFOAM is picky: `1` ≠ `1.0`
  in places — emit Int for i64, Num for f64 always with a decimal point). `Raw`
  emits verbatim (for pre-joined blocks like graded `simpleGrading (1 1 1)`).
  `foam_file` produces the full file with the standard banner comment block
  (exact banner text — match a committed fixture from a real OpenFOAM 2312 file).
- **Files to create / modify:** `crates/fema-cfd/src/foam_dict.rs`, `lib.rs`.
- **Interface:** contracts §13 (`FoamValue`, `FoamDict::set/sub/render`,
  `foam_file`).
- **Implementation notes:** Vector formatting: minimal digits (e.g. `1`, `0.5`,
  `1e-06`) — use a small formatter: if the value is integral print without a dot;
  else `{:e}` when |x| < 1e-3 or ≥ 1e6, else `{:.` significant digits `}`. Indent
  = 4 spaces per level. Order preservation matters (diff-friendly output).
- **Acceptance criteria / tests:** Snapshot tests (`insta`): a representative dict
  (all FoamValue variants, nested dicts, lists of vectors) vs a committed reference
  produced with a real OpenFOAM tool (`foamDictionary`-validated: if the contributor
  has OpenFOAM, round-trip `foamDictionary -expand` parity is a `test-openfoam`
  gated test). Unit tests: Int vs Num formatting, Raw passthrough, insertion-order
  preservation, sub() get-or-create semantics.
- **Out of scope:** Dict PARSING (we only write; log parsing is separate M5-11).

---

### M5-02 — OpenFOAM environment & command runner
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-10, M0-11
- **Size:** S
- **Goal:** Locate the OpenFOAM installation and run commands inside its bash
  environment (contracts §7, decision D10).
- **Context:** Detection: `ToolPaths::openfoam_bashrc` — candidates: env var
  `FEMA_OPENFOAM_BASHRC`, `/usr/lib/openfoam/openfoam*/etc/bashrc` (ESI deb layout),
  `/opt/openfoam*/etc/bashrc`, user config override (`[tools] openfoam_bashrc` in
  fema config, M0-10). Run commands as `bash -c "source <bashrc> && <cmd>"` via
  `fema_core::process::run_streaming` (contracts §7). Validation: `blockMesh -help`
  exits 0 and prints "Usage:" — the check command (M1-30) uses this.
- **Files to create / modify:** `crates/fema-cfd/src/env.rs`, `lib.rs`.
- **Interface:** `pub struct OpenfoamEnv { pub bashrc: PathBuf }`; `pub fn discover(config: &ToolPaths) -> Result<OpenfoamEnv, ToolError>`; `pub fn run_cmd(env: &OpenfoamEnv, cwd: &Path, cmd: &str, ctx: &RunContext) -> Result<Output, ProcessError>`; `pub fn openfoam_version(env: &OpenfoamEnv) -> Result<String, ToolError>` (parses `blockMesh -help` banner or `echo $WM_PROJECT_VERSION`).
- **Implementation notes:** PATH after sourcing must be re-derived per command (each
  `bash -c` is fresh) — build the full command string each time. `WM_PROJECT_DIR`
  exported by bashrc is what subprocesses need; nothing to do manually. Version
  gate: require ≥ v2312 (warn below, error below 2206, mapping ESI version scheme —
  parse `v2312` or `2312`).
- **Acceptance criteria / tests:** Discover: fixture directories + env var override
  (unit tests with a fake bashrc script that echoes). `test-openfoam` gated:
  discovery finds the real install, `blockMesh -help` runs, version parses.
  Cancellation: a `sleep 10 && blockMesh` command cancelled mid-run kills the
  process group (M0-11 provides it; assert the exit path).
- **Out of scope:** Docker-based execution (noted in D18 as a CI concern only),
  Windows (non-goal).

---

### M5-03 — Surface STL export per group
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M1-23
- **Size:** S
- **Goal:** Export the part's surface as a triangulated STL grouped per face group
  for snappyHexMesh (spec §4.3, §8.6).
- **Context:** snappyHexMesh reads either one STL with named regions (solids) or
  separate STL files. We export ONE multi-solid STL: each face group → an ASCII STL
  "solid <groupname>" section (snappy treats each solid as a named surface region);
  ungrouped faces → solid `part`. Triangles: triangulate each face's surface
  triangles from the `GeometryModel` (M1-23 gives per-face triangulated surfaces —
  if it stores Tri6, split to linear per M2-12's TRI6_SUBTRIS rule). Units: SI
  metres directly (D12 scale was applied at import).
- **Files to create / modify:** `crates/fema-cfd/src/stl_export.rs`, `lib.rs`.
- **Interface:** `pub fn export_surface_stl(geometry: &GeometryModel, groups: &NamedGroups, referenced: &[String], path: &Path) -> Result<(), CfdError>` — `referenced` = group names used by CFD BCs (patch naming, contracts §13); everything not in a referenced group folds into `part`.
- **Implementation notes:** ASCII STL (robust, snappy is fine with it); float
  formatting 9 significant digits. Assert watertightness of the union (M1-22's
  checker on the combined surface) — snappy fails confusingly on leaky geometry, so
  we pre-empt with a clear error naming the leak count. Overlapping groups (same
  face in two referenced groups) → error (patch ownership ambiguous).
- **Acceptance criteria / tests:** Fixture geometry with 2 groups + ungrouped faces:
  output contains 3 solids with correct names and triangle counts; re-parse the
  STL with M1-22's reader → same triangles (1e-9). Overlap → error naming both
  groups. Non-referenced groups fold into `part`.
- **Out of scope:** Binary STL (ascii fine), feature-edge extraction (that's
  surfaceFeatureExtract, M5-05 runs it).

---

### M5-04 — blockMeshDict generation
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-01, M0-06
- **Size:** S
- **Goal:** Generate `blockMeshDict` for the background hex mesh (spec §4.3): box
  domain with padding (external) or enclosing box (internal), patch names per
  contracts §13.
- **Context:** External: box from the part AABB with `upstream/downstream/lateral`
  padding along `flow_direction` (axis-aligned per D11; CfdPlan::flow_direction
  rotates the canonical box — simplest: always build the canonical −x→+x box and
  document that `flow_direction` selects which padded side is upstream; v1: only
  ±x/±y/±z so the box axes stay world-aligned and blocks are a single hex).
  Patches: `inlet` (upstream face), `outlet` (downstream), `sides` (4 laterals,
  type `symmetry`). Internal: one box enclosing the part; patch `background`
  (type `wall`; snappy removes it). Cells: `CfdPlan::cells` = from
  `background_size` (per direction: ceil(extent/size)). convertToMeters = 1 (SI
  already).
- **Files to create / modify:** `crates/fema-cfd/src/block_mesh.rs`, `lib.rs`.
- **Interface:** `pub fn block_mesh_dict(plan: &CfdPlan) -> FoamDict`; `pub fn write_block_mesh(plan: &CfdPlan, dir: &Path) -> Result<(), CfdError>` (writes `system/blockMeshDict` via foam_file).
- **Implementation notes:** `plan_case` (contracts §13) computes the domain/cells —
  this task consumes CfdPlan. Grading: uniform `simpleGrading (1 1 1)` (v1;
  `Raw`). Simple grading toward walls is a v2 nicety. Also write the
  `meshQualityDict`? No — inline snappy settings (M5-05).
- **Acceptance criteria / tests:** Snapshot tests: external box dict for a unit-cube
  part with padding (vertices exact — compute expected by hand in the test),
  patch names/kinds correct; internal box; cell counts from background_size.
  `test-openfoam` gated: `blockMesh` runs on the generated dict, `checkMesh`-clean
  block mesh (basic checks pass).
- **Out of scope:** snappy (M5-05), multi-block refinement.

---

### M5-05 — snappyHexMeshDict & surfaceFeatureExtractDict
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-01, M0-06
- **Size:** M
- **Goal:** Generate `snappyHexMeshDict` (castellation + snapping + layers) and
  `surfaceFeatureExtractDict` from CfdPlan + case (spec §4.3, §8.6).
- **Context:** Input STL: `geometry.stl` with regions per group (M5-03).
  Castellated: `locationInMesh` from CfdPlan (internal flow: the user point;
  external: a point in the padding region — pick downstream-ish, D11); refinement
  surfaces: one entry per STL region: referenced groups at `surface_level`
  (from `[cfd.mesh] surface_level` — min/max levels), `part` at min level;
  refinement regions: `[cfd.mesh.refine_boxes]` if present in the schema (M0-06 —
  if absent, additively add `[[cfd.mesh.refine_box]] { min, max, level }` and note
  it). Snap: `nSolveIter` defaults, tolerance from background size. Layers: per
  referenced-group patches + part: `nSurfaceLayers = layers`,
  `expansionRatio`, `firstLayerThickness`/`finalLayerThickness` (from the case's
  first-layer setting — M0-06 schema; if only `expansion_ratio` + `layers` exist,
  compute first layer from a y+ estimate? No — spec §4.3 lists first layer
  thickness as a control; use the case value, default relative sizing mode
  `finalLayerThickness = 0.5` relative — document). Also `surfaceFeatureExtract`
  for feature edges (sharp features of the part).
- **Files to create / modify:** `crates/fema-cfd/src/snappy.rs`, `lib.rs`.
- **Interface:** `pub fn snappy_dict(plan: &CfdPlan, case: &Case) -> FoamDict`; `pub fn feature_extract_dict(stl_name: &str) -> FoamDict`; writers for both into `system/`.
- **Implementation notes:** Keep the dict CLOSE to OpenFOAM tutorial values
  (document which tutorial the defaults come from). Debug switches (`debug 0`),
  mergeTolerance. Layer application per patch with fallback `nSurfaceLayers` —
  allow layers to fail on some faces (snappy semantics) and report the resulting
  coverage from checkMesh/logs (M5-11/M5-06 summarize).
- **Acceptance criteria / tests:** Snapshot tests for both dicts on fixture plans
  (external with 2 groups + refine box; internal). `test-openfoam` gated:
  full mesh run on the unit-cube part (blockMesh + surfaceFeatureExtract +
  snappyHexMesh serial) completes, patch list in the log matches PatchPlan names,
  and cells > background cells (refinement happened).
- **Out of scope:** Parallel snappy (serial per D11), mesh quality tuning wizard.

---

### M5-06 — checkMesh log parser
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-03, M0-15
- **Size:** S
- **Goal:** Parse `checkMesh` output into `CheckMeshSummary` (contracts §12.3).
- **Context:** checkMesh prints: "Mesh stats: cells: N … faces: … points: …",
  then a list of checks each with "failed"/"ok" and values, notably "Max
  aspect ratio", "Max non-orthogonality", "Max skewness", and the final verdict
  "Mesh OK." / "Failed N mesh checks." Parse robustly across minor version wording
  (2312 vs 2406): match by keyword stems with regex (README table has `regex`),
  tolerate missing lines (Some/None fields), and capture the last few message
  lines for the summary (`messages`).
- **Files to create / modify:** `crates/fema-cfd/src/check_mesh.rs`, `lib.rs`.
- **Interface:** `pub fn parse_check_mesh(log: &str) -> Result<CheckMeshSummary, CfdError>` (error if the log has no mesh-stats block at all).
- **Implementation notes:** Commit 2 fixture logs: a clean run (from a real
  OpenFOAM, hand-sanitized) and a failed-check run (synthesized per the format).
  `ok` = final line contains "Mesh OK" (or no failures counted). Values may print
  as "1.23456" or scientific — parse both.
- **Acceptance criteria / tests:** Both fixtures parse to the expected numbers
  (exact fixture-derived assertions); garbage input → error; a log with checks
  missing (older format) → None fields, still ok. No OpenFOAM needed (pure parser).
- **Out of scope:** Running checkMesh (M5-15), fixing bad meshes.

---

### M5-07 — Fluid properties & constant/ dictionaries
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-01, M0-06
- **Size:** S
- **Goal:** Generate `constant/` (physicalProperties / thermophysicalProperties,
  momentumTransport|turbulenceProperties, transportProperties per solver) from the
  case's fluid + regime (contracts §13, spec §8.1/8.2).
- **Context:** Incompressible: `physicalProperties` (ν [m²/s] and ρ from the
  fluid). Compressible: `thermophysicalProperties` (perfectGas with R_specific,
  Cp, μ via sutherland for air or constant). Fluids: `air` (ν = 1.516e-5 at 20 °C
  default; compressible: ρ = 1.2 kg/m³ reference, γ = 1.4, R = 287.058, μ =
  1.8e-5, Pr = 0.71), `water` (ν = 1.0e-6, ρ = 998), custom (`[cfd.fluid]` inline
  properties from the schema — check M0-06 `case/cfd.rs`; if missing additively
  add `[cfd.fluid] { name, rho, nu / mu, cp, gamma, r_specific }`). Turbulence:
  laminar → `simulationType laminar`; k-ε / realizable / k-ω SST → RAS model
  names `kEpsilon`, `kRealizable`? (the realizable model name in OpenFOAM is
  `kEpsilon` variant — the ESI name is `kEpsilon` and realizable is `kEpsilon`
  … VERIFY: OpenFOAM ESI has `kEpsilon` (standard) and realizable as
  `kEpsilon` with `realizable`? No — OpenFOAM has `kEpsilon` and there IS a
  `LienLeschziner`… the correct ESI name for realizable is `kEpsilon` variant
  `kEpsilon` — resolve at implementation: ESI ships `kEpsilon`, `kOmegaSST`,
  and realizable k-ε as `kEpsilon` coefficients? — the actual ESI model name is
  `kEpsilon` for standard and realizable is `kEpsilon`… STOP: the real name is
  `kEpsilon` (standard) and `RNGkEpsilon`/realizable exists as `kEpsilon`? The
  implementer must check `$FOAM_TUTORIALS` / `$FOAM_SRC/TurbulenceModels` for the
  exact keyword (`kEpsilon`, `kOmegaSST`, realizable = `kEpsilon` with
  realizable coefficients is NOT right — ESI has `kEpsilonRealizable`? …)
  **Resolution rule for the agent: grep the OpenFOAM source tree for the model
  name (`turbulentTransportModels.C` / `compressibleTurbulenceModels.C`) and use
  the registered name; record it in a comment and in the fixture.**
- **Files to create / modify:** `crates/fema-cfd/src/{properties.rs,turbulence.rs}`, `lib.rs`.
- **Interface:** `pub struct FluidProperties { pub name: String, pub rho: f64, pub nu: f64, pub mu: f64, pub cp: f64, pub gamma: f64, pub r_specific: f64, pub pr: f64 }` (contracts §13 uses `FluidProperties` — this RESOLVED struct is `fema_cfd::FluidProperties` in module `properties.rs`; it is a different type from the case-file override `fema_core::case::cfd::FluidProperties` in contracts §5 — that one is the INPUT to `resolve_fluid`); `pub fn resolve_fluid(case: &Case) -> Result<FluidProperties, CfdError>`; `pub fn constant_dicts(plan: &CfdPlan) -> Vec<(String /*rel path*/, FoamDict)>`.
- **Implementation notes:** Which dict files exist depends on the solver flavour
  (ESI 2312: incompressible → `constant/physicalProperties` +
  `constant/momentumTransport`; older: transportProperties/turbulenceProperties —
  WRITE BOTH NAME VARIANTS based on the detected version? No: target v2312+ only
  (D10), use the v2312 names; document). For compressible: energy on
  (`thermophysicalProperties` with `hePsiThermo`, `perfectGas`).
- **Acceptance criteria / tests:** Snapshot tests: air incompressible steady,
  water transient compressible — dict paths, keys, values. Fluid lookup unknown
  name → error with suggestions. Turbulence model name resolution recorded in the
  fixture and asserted (the grep-the-source rule above).
- **Out of scope:** Non-Newtonian fluids, species transport.

---

### M5-08 — Turbulence inlet quantities
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-03
- **Size:** S
- **Goal:** Compute inlet turbulence fields from intensity + length scale
  (spec §8.4: "inlet temperature and turbulence intensity / length scale").
- **Context:** I (intensity, fraction), ℓ (mixing length, m). k = 1.5·(U·I)²,
  ε = C_μ^0.75·k^1.5/ℓ (C_μ = 0.09), ω = k^0.5/(C_μ^0.25·ℓ), ν_t = C_μ·k²/ε,
  ν_t/ν ratio sanity (warn if < 1 or > 1000 at an inlet). Defaults when the case
  omits them: I = 0.05, ℓ = 0.07·L_char (L_char from CfdPlan::reference.length).
- **Files to create / modify:** `crates/fema-cfd/src/turbulence.rs` (extend M5-07's file set).
- **Interface:** `pub struct InletTurbulence { pub k: f64, pub epsilon: f64, pub omega: f64, pub nut: f64, pub intensity: f64, pub length: f64 }`; `pub fn inlet_turbulence(u_ref: f64, intensity: f64, length: f64, nu: f64) -> InletTurbulence`.
- **Implementation notes:** Compressible inlets: k/ω same (specific), ε same;
  alphat/Pr_t handled in the field files (M5-09/17). Pure math module — no I/O.
- **Acceptance criteria / tests:** Hand-computed reference values for U = 10, I =
  0.05, ℓ = 0.1: k = 0.375, ε = C_μ^0.75·k^1.5/ℓ = 0.37735… (compute exactly in the
  test from the formula, not the rounded decimal), ω = k^0.5/(C_μ^0.25·ℓ), ν_t.
  Defaults applied when 0/absent. Sanity warnings (ratio bounds) — assert the warn
  path via a tracing capture or return a warning list (prefer: return
  `Vec<String>` of warnings in a companion fn `inlet_turbulence_checked` used by
  the pipeline).
- **Out of scope:** Atmospheric boundary-layer profiles, wall-function choice
  (M5-09/10 sets nutUSpalding or kqRwallFunction consistently — decide there).

---

### M5-09 — 0/ field files (incompressible)
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-01, M5-08, M0-06
- **Size:** M
- **Goal:** Generate the `0/` field files for the incompressible solvers: `U`, `p`,
  turbulence fields (`k`/`epsilon` or `k`/`omega` or none for laminar), `nut`,
  plus `alphat` placeholder — with boundary conditions per patch (spec §8.4,
  contracts §13 patch naming).
- **Context:** Per PatchPlan (contracts §13): U: velocity_inlet →
  `fixedValue` (or `flowRateInletVelocity` for mass flow inlets — compressible
  only, M5-17), pressure_outlet → `pressureInletOutletVelocity` (or `inletOutlet`),
  wall → `noSlip`, slip/symmetry → `slip`/`symmetry`, far_field →
  `freestreamVelocity`. p: inlet → `zeroGradient` (or totalPressure for far field),
  outlet → `fixedValue` (gauge, kinematic p/ρ for simpleFoam! — document the
  kinematic conversion: OpenFOAM incompressible p is p/ρ [m²/s²]; the case file
  gives Pa (spec §9.3: `pressure = 0.0 # Pa (gauge)`) so divide by ρ at
  generation and note it; M5-16 converts BACK ×ρ for reporting per contracts
  §12.2), walls `zeroGradient`. k/ε/ω: inlet `fixedValue` from M5-08 (or
  `turbulentIntensityKineticEnergyInlet`/`turbulentMixingLengthFrequencyInlet` —
  v1: fixedValue from computed quantities, simpler + predictable), outlet
  `inletOutlet`/`zeroGradient`, walls `kqRWallFunction`/`epsilonWallFunction`/
  `omegaWallFunction` (nut: `nutUSpaldingWallFunction` — robust across y⁺;
  document the choice). internalField `uniform` zeros (or potentialFlow init —
  v1 zeros).
- **Files to create / modify:** `crates/fema-cfd/src/fields.rs`, `lib.rs`.
- **Interface:** `pub fn field_files_0(plan: &CfdPlan, case: &Case) -> Result<Vec<(String /*rel path*/, FoamDict)>, CfdError>`.
- **Implementation notes:** BC-to-patch mapping follows PatchPlan::bc (contracts
  §13). Missing BC for a patch kind (e.g. no velocity_inlet case entry) →
  sensible defaults: external → inlet = freestream uniform from
  `[cfd] velocity`? NO — validation (M0-07) requires a velocity_inlet and
  pressure_outlet for external, an inlet+outlet for internal; the dict writer
  assumes validated input but stays defensive (skip patch if no BC: emit `zeroGradient`
  + warn). Boundary types in field files must match blockMesh/snappy patch TYPES
  (symmetry/symmetryPlane constraints in OpenFOAM) — read PatchKind and emit
  consistent entries.
- **Acceptance criteria / tests:** Snapshot tests: external incompressible kOmegaSST
  case → exact 0/U, 0/p, 0/k, 0/omega, 0/nut with expected patch entries (fixture
  assertions on key-value pairs, not the whole file — plus one full-file insta).
  Kinematic conversion test: pressure = 100 Pa, ρ = 1.2 → p file has 83.333.
  Laminar: no k/epsilon files at all.
- **Out of scope:** Compressible field set (M5-17), advanced inlet profiles.

---

### M5-10 — system/ dictionaries & function objects
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-01, M0-06
- **Size:** M
- **Goal:** Generate `system/controlDict`, `fvSchemes`, `fvSolution`,
  `decomposeParDict` and the function objects for monitoring (residuals, forces,
  y⁺, field min/max — spec §8.5/8.6).
- **Context:** controlDict: application = solver name (CfdPlan::solver),
  `startFrom latestTime`, `stopAt endTime`, `endTime`/`deltaT` from `[solver]`/flow
  type (steady: iterations as `endTime` in "iterations" units for simpleFoam —
  simpleFoam's endTime IS the iteration count; transient: `[solver] end_time`? The
  schema (M0-06) has `[solver] iterations` and `processes`; for transient add
  additively `[solver] { end_time, delta_t, write_interval }` if absent — note
  it), `writeControl timeStep`/`writeInterval`, functionObjects: `functions {
  residuals … forces … yPlus … fieldMinMax … }` (use the runtime post-processing
  function-object syntax of v2312: either controlDict `functions` or
  `system/functions/` files — v1: inline in controlDict, one block each; forces:
  patches = part wall patches (`part` + referenced wall groups), `rho rhoInf`,
  `rhoInf` from fluid, `CofR` = reference center (CfdPlan), write to
  `postProcessing/forces/…`). fvSchemes: steady → steadyState convection schemes
  (`bounded Gauss linearUpwind grad(U)`), transient → Euler/ backward; divergence
  schemes per field; limitedLinear for k/ε/ω. fvSolution: GAMG or PCG for p
  (`GAMG` with `tolerance 1e-7`, smoother GaussSeidel), smoothSolver for U/k/ε/ω,
  SIMPLE/PIMPLE block with residualControl (convergence criteria from
  `[solver] convergence`? additively add `[solver] residual_tolerance = 1e-4` if
  absent). decomposeParDict: `numberOfSubdomains = processes` (CfdPlan), method
  `scotch`.
- **Files to create / modify:** `crates/fema-cfd/src/system.rs`, `lib.rs`.
- **Interface:** `pub fn system_dicts(plan: &CfdPlan, case: &Case) -> Result<Vec<(String, FoamDict)>, CfdError>` (controlDict, fvSchemes, fvSolution, decomposeParDict always; `MESH`-time dicts not here).
- **Implementation notes:** Residual control must match the parsed field names in
  the log parser (M5-11 parses "Solving for Ux" etc. — keep the field list
  consistent). Forces function object coefficients: CofR = reference center so
  moments are about the right point (CfdPlan::reference.center). PIMPLE settings
  for transient: nOuterCorrectors 1 (isothermal incompressible — fine), nCorrectors
  2.
- **Acceptance criteria / tests:** Snapshot tests per solver flavour (simpleFoam
  external, pimpleFoam internal, rho variants) — dict paths + key values;
  decomposeParDict processes count; forces patches match the PatchPlan walls;
  endTime semantics (steady iterations vs transient end_time). `test-openfoam`
  gated smoke: a generated case passes `foamDictionary` sanity (no parse errors)
  — optional.
- **Out of scope:** Solver numerics tuning beyond sane tutorial-level defaults,
  MRF/porous zones.

---

### M5-11 — Solver log parser
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-03
- **Size:** S
- **Goal:** Parse OpenFOAM solver logs into the residual/iteration history
  (contracts §13 `CfdRunInfo`).
- **Context:** Log structure: `Time = 123` lines; per field per equation component
  lines like `smoothSolver:  Solving for Ux, Initial residual = 1.234e-05, Final
  residual = 5.6e-07, No Iterations 3`; SIMPLE also prints execution time/`Time =
  N` per iteration. Build `residual_history: Vec<(u64, Vec<(String, f64)>)>` —
  entry per time/iteration with the INITIAL residual of each solved field
  component (Ux, Uy, Uz, p, k, epsilon, omega…). Convergence: SIMPLE's
  residualControl prints "solution singularity"/converged markers — simplest robust
  converged detection: the last iteration's max initial residual ≤ residualControl
  values (cross-check with fvSolution's settings — CfdRunInfo::converged from
  M5-15 which knows the targets; this parser only reports history + iterations).
  Also detect "FOAM FATAL" error blocks → `CfdError::SolverFailed{message}` with
  the tail of the log.
- **Files to create / modify:** `crates/fema-cfd/src/log_parser.rs`, `lib.rs`.
- **Interface:** `pub struct SolverLog { pub iterations: u64, pub residual_history: Vec<(u64, Vec<(String, f64)>)>, pub fatal: Option<String> }`; `pub fn parse_solver_log(text: &str) -> SolverLog` (infallible; bad logs → empty history + fatal maybe) + `pub fn parse_solver_log_streaming(line_cb)` used live by the runner (M5-15 streams per line).
- **Implementation notes:** Streaming variant: the runner feeds lines as they come
  (run_streaming callback) so the GUI/CLI show live residuals (contracts §13 step
  3). Regexes: `^Time = (\S+)`, `Solving for (\w+), Initial residual = (\S+)`.
  PIMPLE prints multiple solves per field per outer iteration — take the FIRST
  initial residual per field per time step.
- **Acceptance criteria / tests:** Fixture logs (committed, sanitized from real
  runs): simpleFoam (steady: time == iteration), pimpleFoam with outer correctors,
  a fatal-error log. Iteration counts, history lengths, per-field series correct;
  fatal extraction. Garbage lines ignored without error.
- **Out of scope:** Force parsing (M5-12 — postProcessing .dat), restart handling.

---

### M5-12 — postProcessing .dat parsers
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M0-03, M0-15
- **Size:** S
- **Goal:** Parse function-object outputs: `postProcessing/forces/…/forces.dat`,
  `yPlus.dat`, `fieldMinMax.dat`, `residuals.dat` (spec §8.5).
- **Context:** OpenFOAM .dat format: `#` comment header lines (the LAST header
  line names the columns), whitespace/comma… (tab/space separated, some versions
  comma — handle both) columns, rows per time. forces.dat columns: time, then
  (per patch group) pressure force (3), viscous force (3), moment (3) — parse into
  `ForceResult` (contracts §12.3): sum the per-patch contributions (the file may
  have `(total)` and per-patch blocks — v1: parse the `total` row which OpenFOAM
  writes with patch group `(total)`); drag/lift coefficients: OpenFOAM's `forces`
  function object can also output `Cd`/`Cl` via `forceCoeffs` (add a `forceCoeffs`
  function object in M5-10 with Aref/Lref from CfdPlan::reference) — parse
  `coefficients.dat` similarly. yPlus.dat: per-patch min/average… actual columns:
  patch names as columns with `yPlus min/average/max` rows — map to `YPlusStats`.
- **Files to create / modify:** `crates/fema-cfd/src/post_dat.rs`, `lib.rs`.
- **Interface:** `pub fn parse_forces(text: &str) -> Result<Vec<(f64, ForceResult)>, CfdError>`; `pub fn parse_coeffs(text: &str) -> Result<Vec<(f64, f64, f64)>, CfdError> /* time, Cd, Cl */`; `pub fn parse_yplus(text: &str) -> Result<Vec<YPlusStats>, CfdError>` (final values); `pub fn parse_field_min_max(text: &str) -> Result<Vec<(f64, String, f64, f64)>, CfdError>` (time, field, min, max).
- **Implementation notes:** Take the LAST row for final values, full series for
  plots (M4-23). Header parsing must not assume exact column counts — map by the
  header's column-name row. Fixtures committed from real runs (sanitized).
- **Acceptance criteria / tests:** Fixture files parse to expected series/final
  values; malformed → error naming the line; missing header → error. Both comma
  and whitespace separators.
- **Out of scope:** Probing arbitrary patches (the function objects we WRITE define
  what exists — extend M5-10 if a needed quantity is missing).

---

### M5-13 — Legacy VTK reader
- **Milestone / Crate:** M5 / fema-post
- **Depends on:** M0-15
- **Size:** M
- **Goal:** Read `foamToVTK -legacy` output (poly data + unstructured grid) into
  `UnstructuredMesh` + fields → feeds the result import (M5-16) and GUI display.
- **Context:** foamToVTK writes `VTK/…case>.vtk` (legacy ASCII by default; add
  `-ascii` explicitly in M5-15 to pin the format) as `vtkUnstructuredGrid` (all
  cells, polyhedral cells decompose into primitive cells) and separate boundary
  files per patch as `vtkPolyData`. Legacy format: header lines
  (`# vtk DataFile Version 2.0`, title, ASCII, dataset type, points (n, x y z
  …), CELLS/CELL_TYPES, POINT_DATA/CELL_DATA, SCALARS/Lookup table, VECTORS).
  Parse into `UnstructuredMesh` (contracts §12.1: points, connectivity, offsets,
  cell_types) + `SurfacePatch` per boundary file (patch name from the filename —
  foamToVTK names them `<patch-name>.vtk`; also writes an `internal.vtk`? name it:
  the volume file is `<case>.vtk` or `internal.vtk` — detect by content:
  POLYDATA = surface, UNSTRUCTURED_GRID = volume). Fields: keep names as-is
  (contracts §12.2 CFD row: U, p, T, k, epsilon, omega, nut, yPlus, wallShearStress).
  p kinematic→×ρ conversion happens in M5-16 (this task stores raw values).
- **Files to create / modify:** `crates/fema-post/src/vtk_legacy.rs`, `lib.rs`.
- **Interface:** `pub struct LegacyVtk { pub points: Vec<Vec3>, pub cells: UnstructuredMesh, pub point_fields: Vec<Field>, pub cell_fields: Vec<Field> }`; `pub fn read_legacy_vtk(path: &Path) -> Result<LegacyVtk, VtkError>`; helper `pub fn read_patch_vtk(path: &Path) -> Result<(LegacyVtk, String /*patch name*/), VtkError>`.
- **Implementation notes:** ASCII only (we control the foamToVTK invocation). Cell
  types: VTK_TETRA(10), HEXAHEDRON(12), WEDGE(13), PYRAMID(14), POLYGON(7),
  POLYHEDRON?? legacy polyhedra appear as decomposed prims — accept them all;
  store cell_types as VTK ids (u8). Fields: SCALARS (n,1) + optional LOOKUP, and
  VECTORS (3 per point/cell). Trailing whitespace tolerances; large files: read
  line-streaming (BufReader), no full slurp (files can be 100s of MB).
- **Acceptance criteria / tests:** Hand-written small legacy VTK fixtures (a tet,
  a hex, scalars + vectors) parse exactly. A big synthetic file (1M points
  generated in the test) parses < 1 s release. Missing sections → clean errors
  naming the section. Round-trip with the VTU writer (M1-19) is NOT required
  (different formats) — instead, imported mesh renders via `skin_from_unstructured`
  (M2-12).
- **Out of scope:** Binary legacy format, XML .vtu reading (Elmer parser in
  fema-validation has its own minimal one), polyhedral reassembly.

---

### M5-14 — Case directory assembler
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-03, M5-04, M5-05, M5-07, M5-09, M5-10
- **Size:** S
- **Goal:** `write_case` (contracts §13): assemble the complete OpenFOAM case
  directory from a CfdPlan.
- **Context:** Layout per spec §8.6: `system/` (blockMeshDict, snappyHexMeshDict,
  surfaceFeatureExtractDict, controlDict, fvSchemes, fvSolution, decomposeParDict),
  `constant/` (physicalProperties/thermophysicalProperties, momentumTransport),
  `0/` (field files), `constant/polyMesh/` empty (blockMesh fills), and the STL
  exported to `constant/triSurface/geometry.stl` (M5-03). Also write
  `Allmesh`-style convenience: no — the runner (M5-15) sequences commands directly.
- **Files to create / modify:** `crates/fema-cfd/src/case_writer.rs`, `lib.rs`.
- **Interface:** contracts §13: `write_case(plan, case, geometry, dir) -> Result<(), CfdError>`.
- **Implementation notes:** Idempotent: create dirs, overwrite files. Copy the STL
  in place (write directly from M5-03's exporter into `constant/triSurface/`).
  A `case.toml` copy for provenance (like the results dir convention). After
  assembly, a dry validation: all files exist and parse (self-check by
  re-rendering counts — cheap asserts).
- **Acceptance criteria / tests:** Fixture plan → directory tree asserted
  (file list + snapshot of 2–3 dicts); re-run overwrites cleanly (idempotent —
  compare file sets before/after). `test-openfoam` gated: `blockMesh` accepts the
  generated case (runs without error) — the deeper mesh test stays in M5-05.
- **Out of scope:** Running anything (M5-15), decomposition execution (decomposePar
  runs in M5-15).

---

### M5-15 — CFD run orchestration (mesh, solve, parallel, export)
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-14, M5-02, M5-06, M5-11
- **Size:** M
- **Goal:** `run_case` (contracts §13): sequence blockMesh → surfaceFeatureExtract →
  snappyHexMesh → checkMesh → [decomposePar → mpirun … reconstructPar | solver] →
  foamToVTK, streaming logs (spec §8.6).
- **Context:** Command sequence (ESI v2312): `blockMesh`, `surfaceFeatureExtract`,
  `snappyHexMesh -overwrite`, `checkMesh` (serial always — cheap), then: if
  `processes > 1`: `decomposePar -force`, `mpirun -np N simpleFoam -parallel`
  (or `mpirun … -overlap 0`… keep plain), `reconstructPar -latestTime`; else the
  solver serially. Then `foamToVTK -ascii` (volume + patches; arguments:
  `foamToVTK -allPatches`? v1: `foamToVTK` with default (writes volume +
  boundary files)). Each step through `run_cmd` (M5-02) with per-tool log files in
  the results dir (`logs/openfoam/<tool>.log`, contracts §12.4). LIVE residual
  streaming: feed solver stdout lines to M5-11's streaming parser and
  `ctx.report(("residuals", …))` (contracts §6) so CLI/GUI show progress.
  Convergence: steady — stop early? v1: run to endTime; `converged` = last
  residuals ≤ targets (from the fvSolution settings M5-10 wrote — pass them in
  CfdRunInfo::converged via comparison in this task). Cancellation: between steps
  AND mid-solver (run_streaming's cancel kills the process group — M0-11).
- **Files to create / modify:** `crates/fema-cfd/src/run.rs`, `lib.rs`.
- **Interface:** contracts §13: `run_case(plan, dir, ctx) -> Result<CfdRunInfo, CfdError>` (`CfdRunInfo`: check_mesh summary, iterations, converged, residual_history, final_time).
- **Implementation notes:** mpirun in containers/CI: `--oversubscribe` fallback if
  slot errors (detect in output and retry once). If any step fails → error with
  WHICH step + log path. Time stepping transient: reconstructPar -latestTime only
  (space); foamToVTK exports the last time by default — v1 exports last + a few
  (`foamToVTK -time '(0 …)'`? keep: last time only for v1, note it).
- **Acceptance criteria / tests:** `test-openfoam` gated integration: the
  unit-cube-part external laminar steady case runs end-to-end (small background
  size for speed — e.g. 8³ cells, snappy minimal), CfdRunInfo populated, VTK files
  exist. Unit tests with a FAKE runner: inject a script that emits a canned log →
  the orchestration steps, log files, and CfdRunInfo are right (design
  `run_case` with a `runner: &dyn Fn(...)` seam or trait for this).
- **Out of scope:** Mesh-parallel snappy (D11), adaptive end-time, restarts.

---

### M5-16 — CFD results import & key results
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-12, M5-13
- **Size:** M
- **Goal:** `import_results` (contracts §13): VTK + .dat → `ResultSet` +
  `CfdSummary` key results (forces, coefficients, Δp, y⁺).
- **Context:** Read volume legacy VTK (M5-13) → `UnstructuredMesh` + fields (U, p,
  T?, turbulence); read patch files for `yPlus`, `wallShearStress` → attach as
  patch-level info in the summary (fields on the volume mesh only; wall values go
  to `YPlusStats` summary — the GUI shows wall contours from the patch files via
  `skin_from_unstructured(patches)` — ResultMesh::Unstructured with patches,
  contracts §12.1). p: incompressible p/ρ → multiply by ρ (CfdPlan::reference.rho)
  to get Pa (contracts §12.2). Pressure drop: area-averaged static p over the
  inlet patch minus outlet patch (parse the patch VTKs, average). Forces: final
  row of forces.dat (M5-12) → ForceResult; Cd/Cl from coefficients.dat. Summary
  per contracts §12.3 (`CfdSummary`).
- **Files to create / modify:** `crates/fema-cfd/src/results.rs`, `lib.rs`.
- **Interface:** contracts §13: `import_results(plan, dir, info) -> Result<ResultSet, CfdError>`.
- **Implementation notes:** Patch files: keep only the ones referenced (part walls +
  inlet/outlet) to bound memory. Field names per contracts §12.2 CFD row.
  `pressure_drop` = None for external flow (no inlet/outlet patches) — but the
  spec lists it as a result; for external flow, v1 sets None and the report shows
  forces instead (document). Steps: one step `id = "final"` for steady; transient:
  v1 last time only (M5-15 note) → single step.
- **Acceptance criteria / tests:** Fixture VTK + .dat files (from the M5-15 gated
  run, committed sanitized): import produces the right field set, kinematic→Pa
  conversion exact, Δp computed from patch averages (fixture with known values),
  ForceResult sums consistent with forces.dat, summary JSON schema per contracts
  §12.3. Missing patch file → None fields, not an error.
- **Out of scope:** CFD report section (M5-18 wires it), GUI (M5-19).

---

### M5-17 — Compressible solver support
- **Milestone / Crate:** M5 / fema-cfd
- **Depends on:** M5-14
- **Size:** M
- **Goal:** The compressible half: `rhoSimpleFoam`/`rhoPimpleFoam` case generation
  (thermophysical, energy, compressible BCs) — completing spec §8.1's table.
- **Context:** Differences from incompressible: `constant/thermophysicalProperties`
  (M5-07 already writes it), `0/` fields: U, p (ABSOLUTE pressure in Pa —
  compressible p is dimensional Pa, not kinematic; pRef from `[cfd] pressure_ref`
  or 101325 for external far field — schema check M0-06, additively add
  `[cfd] pressure_ref` if absent), T (far field/inlet temperature, spec §8.4
  "inlet temperature"), alphat (with `alphatWallFunction` + Pr), mut^{mu_t},
  turbulence same. BCs: velocity inlet → `massFlowInlet`? spec §8.4: "mass flow
  inlet for compressible" → `flowRateInletVelocity` with mass flow rate from the
  case (`mass_flow` field — schema additive if missing) OR velocity inlet;
  far_field → `freestream`/`waveTransmissive` for outlets (external compressible:
  outlet `waveTransmissive`, far field patch `freestream`). Energy schemes:
  `limitedLinear` for T.
- **Files to create / modify:** `crates/fema-cfd/src/compressible.rs`, `lib.rs`.
- **Interface:** Extends `field_files_0`/`system_dicts` dispatch on
  `plan.compressible` (contracts §13 `CfdPlan`); keep the same public entry
  points — this task adds the compressible branches + its own dict functions.
- **Implementation notes:** rhoPimpleFoam transient: PIMPLE + transonic flag off
  (low Mach v1), `deltaT` from `[solver] delta_t`. fvSchemes differences documented
  in the task (upwind for U in rhoSimple). Cases: compressible EXTERNAL only is
  the common use; internal compressible allowed (pipe gas flow) — same dict logic.
- **Acceptance criteria / tests:** Snapshot tests for both compressible solvers'
  0/ + system dicts; consistency: patch types across blockMesh/snappy/0 files
  agree (a validation helper in the task). `test-openfoam` gated smoke: small
  compressible case runs 5 iterations without fatal (subsonic settings).
- **Out of scope:** Supersonic/shock capturing, reacting flow, gravity/buoyancy
  (buoyantBoussinesq is v2).

---

### M5-18 — Pipeline CFD stage + CLI + report section
- **Milestone / Crate:** M5 / fema-pipeline
- **Depends on:** M5-15, M5-16, M2-17, M1-29
- **Size:** S
- **Goal:** `analysis = "cfd.*"` runs end-to-end from the CLI with reports.
- **Context:** Pipeline stage: parse case → load/import geometry (needs a surface
  for STL export — geometry import via M1-23; CFD never needs a volume mesh) →
  `plan_case` (contracts §13) → `write_case` → `run_case` → `import_results` →
  store (`ResultMesh::Unstructured`, M0-15 write_unstructured) → summary.json →
  report section: key results (drag/lift coefficients, forces, Δp, converged?) +
  tables (y⁺ per patch, residual summary). CLI: `fema run` and `fema mesh` work
  for CFD (`mesh` = blockMesh+snappy+checkMesh only, then stop — StopAfter::Mesh,
  contracts §15).
- **Files to create / modify:** `crates/fema-pipeline/src/cfd.rs`, `crates/fema-report/src/model.rs` (CFD rows), integration test.
- **Interface:** No new public API (extension of `run`); report population additive.
- **Implementation notes:** The OpenFOAM case directory is stored under
  `<results>/openfoam/` (contracts §12.4) and VTK under `<results>/vtk/cfd/` —
  foamToVTK writes where it wants: run it with `-case` pointing into the results
  openfoam dir and move/copy outputs into `vtk/cfd/` (document the exact foamToVTK
  output path convention used). Validation gaps surface early: `plan_case`
  validates BC completeness (contracts §13 patch naming) with case-file paths in
  errors.
- **Acceptance criteria / tests:** Integration (`test-openfoam`): the small
  external laminar case (M5-15's) runs via `fema run` (assert_cmd): exit 0,
  summary.json is `CfdSummary`, vtk/cfd/ populated, report contains drag
  coefficient row. `fema mesh` on the same case stops after checkMesh (no solver
  log). Failure injection: wrong inlet group name → exit 2 with a naming error.
- **Out of scope:** GUI CFD panels (M5-19), transient series export (M5-15 v1
  note).

---

### M5-19 — GUI CFD setup & result display
- **Milestone / Crate:** M5 / fema-gui
- **Depends on:** M5-16, M4-15, M4-18
- **Size:** M
- **Goal:** CFD in the GUI: setup panel wired to jobs, CFD result display (fields,
  forces, y⁺, residual plots, streamlines) — spec §8 + §11.
- **Context:** M4-15 built the CFD form; this task: (1) validation highlights for
  CFD (patch naming conflicts, missing inlet/outlet — from M0-07 + plan_case
  errors); (2) run via JobState (M4-16) with live residual streaming into the log
  + a mini residual plot (M4-23's residual_plot) updating live during the job
  (events carry the parsed residuals — extend M4-16's event enum additively);
  (3) results: field selector with CFD names (M4-17), contour on the
  UnstructuredMesh skin (`skin_from_unstructured` — the GUI's scene builder must
  accept the Unstructured result mesh, extend M4-04 additively), vector glyphs
  (M4-20 on U), streamlines (M4-22), y⁺ table (summary), forces/coefficients
  summary cards.
- **Files to create / modify:** `crates/fema-gui/src/panels/cfd.rs`, `crates/fema-gui/src/results_view.rs` (unstructured path), `lib.rs`.
- **Interface:** Panel signature per contracts §16; additive extensions of
  M4-04/17/20 noted here and coordinated with those tasks' files.
- **Implementation notes:** Unstructured skin: SurfacePatch list already has per-
  patch triangles — the scene builder maps patch index ↔ group names. Live residual
  plot: keep the last N events in the job state; repaint at ≥ 2 Hz.
- **Acceptance criteria / tests:** Pure tests: unstructured skin scene building
  (patch coloring), field list for CFD; live-residual event application to state.
  Gated integration (test-openfoam) is too heavy for GUI tests — manual smoke
  checklist documented.
- **Out of scope:** CFD mesh snappy controls beyond the form (advanced dicts editable
  as raw text later — v2), report images from the GUI (M4-25 covers).

---

### M5-20 — Benchmark: laminar pipe (Poiseuille)
- **Milestone / Crate:** M5 / fema-validation
- **Depends on:** M5-18
- **Size:** M
- **Goal:** Spec §13.1: laminar flow in a pipe/parallel plates vs Poiseuille.
- **Context:** Internal-flow case: a straight square duct (the part = duct walls;
  the cavity is the fluid) L = 1 m, hydraulic diameter D_h = 0.02 m, Re = 500
  (laminar), velocity inlet U_bulk, pressure outlet 0 Pa, kOmegaSST or laminar —
  use LAMINAR (cleanest reference). Analytical: fully-developed square-duct
  profile — use the parallel-plate 2D analogy for the centerline (or the well-known
  square-duct f·Re = 14.227 constant): assert (1) centerline max velocity vs
  U_bulk ratio (2D: 1.5; square duct: 1.795) — pick the SQUARE duct value 1.795 ±
  5% (fully developed check at mid-length: entrance length ~0.05·Re·D_h = 0.5 m
  half the pipe… use L = 2 m to be safe and probe the second half); (2) pressure
  drop Δp = f·(L/D_h)·ρU²/2 with f = 14.227/Re for square ducts, ± 8% (mesh +
  entrance effects); (3) mass conservation: inlet flow = outlet flow ± 1%.
- **Files to create / modify:** `crates/fema-validation/tests/cfd_pipe.rs`.
- **Interface:** Tests only (`test-openfoam` gated).
- **Implementation notes:** Building the duct as a part with an internal cavity per
  D11: inlet/outlet must be faces of the part (model the duct with open ends —
  faces at x=0 and x=L removed from the STL? D11: "inlets and outlets must be
  modelled as faces of the part" — a duct with end CAPS as separate faces works:
  cap faces = inlet/outlet groups). Mesh: background 0.05, surface levels 2–3,
  3 layers. Run time budget: keep < 10 min in CI (small cell count ~100k — trim
  L or cells if needed, document).
- **Acceptance criteria / tests:** All three assertions above; residual convergence
  to 1e-4 (else mark why in the log); a second refinement improves Δp error
  (2-mesh study — CFD convergence is noisy: allow non-monotone, assert both within
  tolerance).
- **Out of scope:** Turbulent pipe (Colebrook), heat-coupled flow.

---

### M5-21 — Benchmark: sphere drag
- **Milestone / Crate:** M5 / fema-validation
- **Depends on:** M5-18
- **Size:** M
- **Goal:** Spec §13.1: drag on a sphere vs reference data.
- **Context:** External flow: sphere d = 0.1 m, Re = 100 (laminar vortex-free
  regime — steady solver valid), reference Cd(Re=100) ≈ 1.08 (Clift-Grace values;
  commit the reference table with sources as a comment). Domain per spec §4.3
  padding (upstream 5d, downstream 10d+ wake… the standard blockage guidance:
  blockage < 1%, use lateral 10d). Case: velocity inlet 0.0152 m/s (Re 100 in
  air ν = 1.516e-5… compute), pressure outlet, sides symmetry, sphere = wall
  (default `part`). kOmegaSST with turbulence quantities from M5-08 (low I) — at
  Re 100 flow is laminar; run laminar for the clean reference and note SST as the
  second variant (optional). Assert Cd within 8% (wall-resolved snappy meshes
  without y⁺~1 layers can deviate; with 5 layers first-layer tuned for y⁺ ≈ 1 —
  target 5%, accept 8%).
- **Files to create / modify:** `crates/fema-validation/tests/cfd_sphere.rs`.
- **Interface:** Tests only (`test-openfoam` gated).
- **Implementation notes:** Sphere geometry: no testkit mesher for STL spheres —
  generate the sphere STL programmatically in the test (icosphere generator, 40
  lines of Rust, commit as a test helper in fema-testkit — additive note) and
  import via M1-22 (watertight check) → face groups: `all` (whole sphere = part).
  Runtime budget: ~200k cells, < 15 min CI; if too slow, Re = 100 with a coarser
  background + 4 refinement levels only on the sphere surface — document the
  final config.
- **Acceptance criteria / tests:** Cd within tolerance + the committed reference;
  y⁺ stats reported (average y⁺ < 2 with layers, warn-level assert only);
  symmetry sanity (lift ≈ 0 ± 2% of drag). Mass conservation at inlet/outlet.
- **Out of scope:** Lift/drag on complex geometry, transient vortex shedding
  (Re > ~190 needs pimpleFoam — v2 benchmark).

---

### M5-22 — CI: OpenFOAM job
- **Milestone / Crate:** M5 / workspace
- **Depends on:** M5-20, M5-21, M1-36
- **Size:** S
- **Goal:** `.github/workflows/ci.yml` job running the CFD benchmarks (decision
  D18: OpenFOAM via the `opencfd/openfoam-default` Docker image).
- **Context:** Job runs in the container `opencfd/openfoam-default:<tag>` (ESI
  flavour — matches D10; pin the tag). Rust toolchain installed in-job (rustup).
  The runner needs `mpirun` (openmpi) — the image ships it; `--allow-run-as-root`
  if the container runs as root (document). Enable `test-openfoam`. CFD tests are
  the slowest — run the two benchmarks only on nightly or on path-filtered PRs
  (fema-cfd/**, fema-validation/**).
- **Files to create / modify:** `.github/workflows/ci.yml`.
- **Interface:** Job `openfoam`: container image, `cargo test --release
  -p fema-validation --features test-openfoam`, `blockMesh -help` printed first,
  `timeout-minutes: 90`.
- **Implementation notes:** Cache cargo between runs (actions/cache with
  Cargo.lock). If the container's OpenMPI needs extra flags, record them in the
  workflow file comments and in `fema-cfd` docs (D10's runner notes). Consider
  splitting: a fast smoke job (M5-15's unit-cube case) on every PR + the two
  benchmarks nightly.
- **Acceptance criteria / tests:** Workflow valid; the smoke path green on the
  first run; benchmarks green on nightly.
- **Out of scope:** Self-hosted GPU runners, Foundation OpenFOAM.
