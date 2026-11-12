# FEMA Code Review Findings

**Review date:** 2026-11-12  
**Scope:** Uncommitted implementation against `docs/README.md`, `docs/contracts.md`,
`docs/spec.md`, the milestone task documents, and `docs/STATUS.md`  
**Audit pass:** Expanded after a second-pass audit of the original 15 findings and the newly
landed implementation files

## Summary

- **Standards / correctness:** 28 findings — 12 medium, 16 low
- **Spec / project state:** 6 findings — 2 medium, 4 low
- **Total:** 34 findings — 14 medium, 20 low
- No critical findings were identified.

## Verification

- On the baseline examined before concurrent edits resumed in `case/validate.rs` and
  `fema-cfd/src/env.rs`, `cargo fmt --all -- --check`,
  `cargo clippy --workspace --all-targets --locked -- -D warnings`, and
  `cargo test --workspace --locked` passed.
- During the second-pass audit, the repository continued changing concurrently (`case/validate.rs`,
  `fema-cfd/src/env.rs`, `fema-fem/src/{eigen.rs,geometry.rs}`, `material/builtin_materials.toml`,
  `process.rs`, `shape/tri6.rs`, `pattern.rs`), and `cargo fmt --all -- --check` currently fails on
  in-progress changes in `crates/fema-cfd/src/env.rs` and `crates/fema-core/src/case/validate.rs`.
- External-tool feature tests for OpenFOAM, Gmsh, CalculiX, and Elmer were not run, so those
  integration paths remain unverified.

## Standards / correctness

### 1. [Medium] Orthotropic validation accepts an indefinite compliance matrix

**Location:** `crates/fema-core/src/material/mod.rs:337-351`  
**Requirement:** `docs/contracts.md:314-316`

The implementation checks only the determinant factor `Δ > 0`. It does not check the additional
principal-minor or `νᵢⱼ² < Eᵢ/Eⱼ` conditions required by the binding material contract.

For example, with equal moduli and:

```text
nu12 = 1.365392291
nu23 = 1.490621563
nu13 = -1.039389191
```

`Δ ≈ 0.0643` passes, but the compliance matrix has two negative eigenvalues. The source comment
claiming that `Δ > 0` implies the remaining conditions is mathematically incorrect.

**Trigger:** An orthotropic material record whose compliance matrix is indefinite but has a positive
determinant factor.

**Impact:** Invalid orthotropic materials can pass validation and later produce non-physical
stiffness behavior when orthotropic structural support is implemented.

**Direction:** Check every principal minor of the compliance matrix, or perform an
eigenvalue/positive-definiteness check, in addition to `Δ > 0`.

### 2. [Medium] A child process killed by a signal is reported as a successful run

**Location:** `crates/fema-core/src/process.rs:276-279`  
**Requirement:** `docs/contracts.md:769`, `crates/fema-core/src/process.rs:100-101`

`run_streaming()` treats `status.code() == None` the same as exit code `0`:

```rust
let status_code = status_code.or_else(|| child.wait().ok().and_then(|status| status.code()));
match status_code {
    Some(0) | None => {}
```

On Unix, `ExitStatus::code()` returns `None` when a process is terminated by a signal.

**Trigger:** An external tool (`gmsh`, OpenFOAM, CalculiX, Elmer) crashes or is killed by a signal
such as `SIGSEGV`, `SIGABRT`, `SIGKILL` (OOM), or an external `SIGTERM`.

**Impact:** `run_streaming()` returns `Ok(ProcessOutput { status_code: None, .. })`, so the caller
treats a crashed tool as having succeeded and fails later with a misleading missing/corrupt output
error.

**Direction:** Check `ExitStatus::success()` directly and return
`ProcessError::Failed { code: None, .. }` when a non-cancelled child exits due to a signal.

### 3. [Medium] `run_streaming()` waits for pipe EOF rather than child exit, and cancellation can block indefinitely

**Location:** `crates/fema-core/src/process.rs:224-270`  
**Requirement:** `docs/M0-foundation.md:477-479`

The main loop exits normally only on `RecvTimeoutError::Disconnected`, which happens when all pipe
write ends close. After cancellation, the loop drains for `DRAIN_AFTER_CANCEL`, but then executes
unbounded `thread.join()` calls on the stdout/stderr reader threads.

**Trigger:** A spawned command leaves a background/descendant process holding stdout or stderr open
(or a descendant escapes the process group with `setsid`).

**Impact:** Normal runs stall after the direct tool process has already exited, and cancelled runs
can hang in `thread.join()` instead of returning `ProcessError::Cancelled` within the required
`< 3 s` budget.

**Direction:** Poll `child.try_wait()` in the main loop and do not block indefinitely joining reader
threads after process-group termination.

### 4. [Medium] Unknown keys in `[[material]]` are silently ignored, turning `group = [...]` into `groups = []` (`all`)

**Location:** `crates/fema-core/src/case/schema.rs:229-242`,
`crates/fema-core/src/material/record.rs:32-72`  
**Requirement:** `docs/contracts.md:373`, `docs/contracts.md:395`

`MaterialAssignment` flattens `MaterialRecord`, and neither type rejects unknown fields. Any
misspelled assignment key is absorbed and dropped during deserialization.

**Trigger:** A user writes `group = ["body"]` instead of `groups = ["body"]`, or misspells
`orientation` / `description` in `[[material]]`.

**Impact:** `groups` silently defaults to empty, which means the implicit `all` volume group. The
material is applied to every volume in the mesh without a parse or validation diagnostic.

**Direction:** Reject unknown keys in `MaterialRecord` / `MaterialAssignment` (for example via a
custom deserializer or explicit key check before/while deserializing).

### 5. [Medium] `von_mises()` and `equivalent_strain()` collapse `NaN` tensors to `0.0`

**Location:** `crates/fema-post/src/derived.rs:11-15`, `crates/fema-post/src/derived.rs:48-61`

Both functions clamp a sum-of-squares expression with `.max(0.0)` before `.sqrt()`:

```rust
(normal + shear).max(0.0).sqrt()
```

In Rust, `f64::NAN.max(0.0)` evaluates to `0.0`.

**Trigger:** Any `NaN` component in a stress or strain tensor (for example from a diverged solve or
corrupted field data).

**Impact:** Non-finite stresses and strains are silently reported as `0.0`, while `principal()` in
the same module propagates `NaN`. This makes a broken solution look stress-free.

**Direction:** Propagate `NaN` (or remove `.max(0.0)` on sums of squares that are non-negative for
all finite inputs).

### 6. [Medium] `safety_factor()` maps `NaN` stress or yield strength to `1e6` ("infinitely safe")

**Location:** `crates/fema-post/src/derived.rs:64-70`

`safety_factor()` computes:

```rust
(yield_strength / von_mises).min(1e6)
```

Because `f64::NAN.min(1e6) == 1e6`, any `NaN` ratio becomes the maximum safety factor cap. Combined
with Finding 5 (`von_mises([NaN, ..]) == 0.0`), non-finite stress states always turn into
`safety_factor = 1e6`.

**Trigger:** `von_mises` or `yield_strength` is `NaN`, or `von_mises` is negative.

**Impact:** A pass/fail safety check fails open and reports the maximum possible safety factor on
invalid numerical data.

**Direction:** Preserve `NaN` (or reject non-finite / negative inputs explicitly) before applying
the `1e6` cap for finite positive ratios.

### 7. [Medium] Integer-overflow panic on a malformed `$Elements` section

**Location:** `crates/fema-geometry/src/msh/parse.rs:420`  
**Requirement:** `docs/contracts.md:824`

`parse_elements()` accumulates `counted += count;` using unchecked `u64` addition before verifying
or consuming the rows.

**Trigger:** A malformed `.msh` file with two or more element blocks whose `numElementsInBlock`
values overflow `u64`.

**Impact:** Debug builds panic with arithmetic overflow on user-controlled file input; release
builds wrap around and can bypass the `counted != num_elements` consistency check.

**Direction:** Use `checked_add` and return `MshError::Syntax` on overflow.

### 8. [Medium] Binary MSH files fail as UTF-8 I/O errors before `MshError::BinaryNotSupported` can run

**Location:** `crates/fema-geometry/src/msh/parse.rs:23-29`,
`crates/fema-geometry/src/msh/parse.rs:186-189`  
**Requirement:** `docs/M1-structural-core.md:534`

`read_msh()` reads the entire file with `std::fs::read_to_string(path)` before parsing
`$MeshFormat`. Real binary MSH 4.1 files contain raw IEEE-754 bytes that are not valid UTF-8.

**Trigger:** Passing a binary `.msh` file to `read_msh()`.

**Impact:** The user gets `.msh io error ... stream did not contain valid UTF-8` instead of the
dedicated `MshError::BinaryNotSupported` diagnostic explaining that only ASCII MSH 4.1 is supported.

**Direction:** Inspect the `$MeshFormat` header from raw bytes first, return `BinaryNotSupported`
when `file_type == 1`, and decode UTF-8 afterward.

### 9. [Medium] An STL with zero triangles passes `load_checked_stl()` as watertight

**Location:** `crates/fema-geometry/src/stl.rs:311-367`  
**Requirement:** `docs/spec.md:81`, `docs/M1-structural-core.md:656-678`

An empty ASCII or binary STL produces `open_edges = 0`, `nonmanifold_edges = 0`, and
`inconsistent_edges = 0`, so `finish_checked()` accepts it.

**Trigger:** Loading a 0-facet STL file (such as `solid s\nendsolid s`).

**Impact:** `load_checked_stl()` returns an empty mesh whose bounding box has `min = +inf` and
`max = -inf`, poisoning downstream bounding-box and mesh-sizing calculations instead of failing at
geometry import.

**Direction:** Reject `report.n_triangles == 0` in `read_stl()` / `finish_checked()`.

### 10. [Medium] An empty `.msh` file parses as a valid empty `MshFile`

**Location:** `crates/fema-geometry/src/msh/parse.rs:41-74`

`parse_msh()` tracks `format_seen`, but never checks `format_seen` after the token loop.

**Trigger:** A 0-byte or whitespace-only `.msh` file (for example from an aborted Gmsh run).

**Impact:** `parse_msh("")` returns `Ok(MshFile::default())`, allowing an empty/corrupt file to pass
the parser without error.

**Direction:** Require `format_seen` at EOF (and reject meshes lacking `$Nodes` / `$Elements` when
appropriate).

### 11. [Medium] STL vertex merging does not implement its documented repair behavior

**Location:** `crates/fema-geometry/src/stl.rs:7-10`, `crates/fema-geometry/src/stl.rs:122-156`

The documented behavior is to merge vertices within `1e-9 × bbox_diagonal`, including corners that
differ by one float round-trip. The current implementation has three problems:

- Grid quantization only merges points in the **same cell**. Two nearby points straddling a cell
  boundary remain separate, while two points up to `√3 × cell` apart inside one cell are merged.
- At `1e-9` relative to the diagonal, the tolerance is below one `f32` ULP (`~6e-8` relative), so a
  one-round-trip `f32` crack is not repaired.
- `.max(1.0)` changes the tolerance to an absolute `1e-9` for models with diagonal `< 1 m`,
  contradicting the documented proportional rule.

**Trigger:** A CAD STL with coincident corners separated by a small floating-point round-trip or
straddling a quantization cell boundary.

**Impact:** Cracked or nearly coincident CAD STL vertices are still rejected as non-watertight, so
the advertised repair path is largely ineffective.

**Direction:** Use neighbour-cell lookup or another distance-bounded merge, with a tolerance suited
to `f32` STL coordinates.

### 12. [Medium] A later `FOAM FATAL` block overwrites the original failure

**Location:** `crates/fema-cfd/src/log_parser.rs:54-63`, `crates/fema-cfd/src/log_parser.rs:107-109`

When a line containing `FOAM FATAL` is encountered, `self.fatal` is unconditionally replaced. The
public documentation states that the first fatal block is retained.

**Trigger:** Multiple MPI ranks fail, or a solver log contains two fatal blocks.

**Impact:** The first/root-cause failure and everything collected before the second marker are
discarded. The user sees the last failure rather than the original cause.

**Direction:** Assign only when `fatal.is_none()`, or append subsequent fatal blocks explicitly.

### 13. [Low] `Mesh::normalize()` and `fix_orientation()` can panic on unvalidated meshes

**Location:** `crates/fema-core/src/mesh.rs:145-166`, `crates/fema-core/src/mesh.rs:244-248`

`normalize()` calls `fix_orientation()` without running `validate()`. `fix_orientation()` calls
`tet_corner_volume()`, which directly indexes `self.nodes[...]`.

*(Audit note: downgraded from Medium to Low because `parse_msh()` already validates node tags and
no MSH→`Mesh` converter exists yet; today this requires constructing an unvalidated `Mesh` via the
library API.)*

**Trigger:** Calling `normalize()` or `fix_orientation()` on an unvalidated `Mesh` whose tet node
indices exceed `nodes.len()`.

**Impact:** The library panics with an index-out-of-bounds error instead of returning
`MeshError::IndexOutOfRange`.

**Direction:** Check node indices before computing corner volumes, or call `validate()` / a bounds
check inside `normalize()`.

### 14. [Low] The MSH parser expects an extra coordinate for dimension-zero parametric node blocks

**Location:** `crates/fema-geometry/src/msh/parse.rs:314-349`

The parser calculates the number of parametric coordinates as `u64::from(dim).max(1)`. In MSH 4.1,
parametric coordinates are `u` for `dim >= 1`, `v` for `dim >= 2`, and `w` for `dim == 3`, so
`dim == 0` has zero extra coordinates.

*(Audit note: downgraded from Medium to Low because Gmsh does not normally emit `dim = 0` with
`parametric = 1`, and the parser's doc comment intentionally encoded this mistaken rule.)*

**Trigger:** A `$Nodes` block header with `entityDim = 0` and `parametric = 1`.

**Impact:** The parser consumes one extra number per node, corrupting subsequent reads or failing
with a misleading syntax error.

**Direction:** Use `u64::from(dim)` and update the doc comment.

### 15. [Low] Camera fitting ignores viewport aspect ratio and clips models in portrait viewports

**Location:** `crates/fema-gui/src/camera.rs:99-116`

`Camera::fit()` sizes the camera distance using only `fov_y`. When `aspect = width / height < 1.0`,
the horizontal half-FOV is narrower than the vertical half-FOV.

**Trigger:** Viewing a fitted model in a portrait/narrow viewport (for example `600 × 900`).

**Impact:** Even a unit cube marginally clips horizontally (`|ndc.x| ≈ 1.006`), and elongated parts
viewed broadside are clipped by ~30–37%.

**Direction:** Fit against `min(tan(fov_y / 2), aspect * tan(fov_y / 2))` (or store/pass the
viewport aspect ratio).

### 16. [Low] `Camera::pan()` scales horizontal drag by viewport height instead of width

**Location:** `crates/fema-gui/src/camera.rs:83-89`

`pan()` computes `world_per_pixel` using `viewport.y` and applies it to both `dx` and `dy`. Because
`projection()` uses vertical FOV (`fov_y`), the vertical world-per-pixel scale is in fact the
correct scale for square pixels in both axes, **provided** `viewport.y > 0`; however, neither
`pan()` nor `ray_through()` guards against `viewport.x <= 0.0` or `viewport.y <= 0.0`, nor against
`elevation = ±π/2` where `forward.cross(Vec3::Z)` is zero and `.normalize()` produces `NaN`.

**Trigger:** A collapsed/zero-sized egui viewport (`viewport.x == 0` or `viewport.y == 0`) or direct
assignment of `camera.elevation = ±FRAC_PI_2`.

**Impact:** Division by zero or normalizing a zero vector permanently poisons `camera.target` or the
picking ray with `NaN`.

**Direction:** Guard non-positive viewport dimensions and degenerate `forward × Z` vectors in
`pan()` and `ray_through()`.

### 17. [Low] The binary STL writer panics on out-of-range triangle indices

**Location:** `crates/fema-geometry/src/stl.rs:270-281`

`write_binary_stl()` indexes `vertices[t[0] as usize]` directly, unlike `check_watertight()` in the
same module which explicitly guards out-of-range indices.

**Trigger:** Passing a triangle referencing a vertex index `>= vertices.len()`.

**Impact:** Panic instead of returning a `GeometryError`.

**Direction:** Validate all triangle indices up front and return an error when out of bounds.

### 18. [Low] Watertightness errors hide inconsistent orientation counts

**Location:** `crates/fema-geometry/src/stl.rs:349-359`, `crates/fema-geometry/src/error.rs:24-36`

`StlReport` counts `inconsistent_edges`, and `finish_checked()` rejects `inconsistent_edges > 0`,
but `GeometryError::StlNotWatertight` only formats `open_edges` and `nonmanifold_edges`.

**Trigger:** A closed, manifold STL where two adjacent triangles have inconsistent winding.

**Impact:** The error message reads `STL is not watertight: 0 open edges, 0 non-manifold edges`,
hiding the actual defect.

**Direction:** Add `inconsistent_edges` to `GeometryError::StlNotWatertight` and its display string.

### 19. [Low] User material errors do not consistently identify their source file

**Location:** `crates/fema-core/src/material/library.rs:130-134`,
`crates/fema-core/src/material/library.rs:226-233`

`with_file_context()` rewrites only `MaterialError::Parse`. `MaterialError::Invalid`,
`MaterialError::Missing`, and `MaterialError::Io` from `std::fs::read_to_string(path)?` do not carry
the user material file path.

**Trigger:** `~/.config/fema/materials.toml` is unreadable or contains an invalid property value
such as `youngs_modulus = -1.0`.

**Impact:** The error omits the file path, violating the convention that errors state both what and
where.

**Direction:** Attach `path.display()` to all errors originating from loading a material file.

### 20. [Low] `TracingSink` discards the actual residual values

**Location:** `crates/fema-core/src/progress.rs:208-214`

`TracingSink` logs `iteration`, `time`, and `n_values = values.len()`, dropping the `(field, value)`
pairs themselves.

**Trigger:** Emitting `ProgressEvent::Residuals` while using `TracingSink`.

**Impact:** Debug/CLI tracing logs show how many residuals were emitted, but not their values.

**Direction:** Format or record `values` in the tracing event.

### 21. [Low] The MSH writer emits `$Nodes` on reserved entity tag `0` and collapses multi-volume node ownership

**Location:** `crates/fema-geometry/src/msh/write.rs:175-202`

`write_nodes()` always writes a single dim-3 node block using the first volume tag, or `3 0 0 N`
when the mesh has no volumes. In MSH 4.1, entity tag `0` is reserved, and in multi-volume meshes
all nodes are misclassified onto volume 1.

**Trigger:** Exporting a surface-only mesh (`tets.is_empty()`) or a multi-volume mesh.

**Impact:** Surface-only `.msh` files have an invalid dim-3 entity tag `0`, and multi-volume `.msh`
files lose node-to-entity classification.

**Direction:** Emit node blocks per owning entity `(dim, tag)` rather than a single hardcoded dim-3
block.

### 22. [Low] MSH element types `> u32::MAX` are truncated before lookup and can alias supported types

**Location:** `crates/fema-geometry/src/msh/parse.rs:418-445`

`element_type` is parsed as `u64`, then cast with `element_type as u32` when calling
`nodes_per_element()` and `is_supported()`, and when storing `MshElementBlock.element_type`.

**Trigger:** An `$Elements` block with `element_type = 4294967298` (`2^32 + 2`).

**Impact:** The parser truncates the type to `2` (`TRI3`) and accepts the block instead of returning
`MshError::UnknownElementType`.

**Direction:** Convert with `u32::try_from(element_type)` before lookup and return
`MshError::UnknownElementType` on overflow.

### 23. [Low] `read_msh()` omits the file path on syntax, version, and unknown-node errors

**Location:** `crates/fema-geometry/src/msh/parse.rs:23-29`,
`crates/fema-geometry/src/msh/mod.rs:158-208`  
**Requirement:** `docs/contracts.md:1497-1498`

`read_msh()` delegates directly to `parse_msh(&text)` without attaching `path` to the returned
`MshError`.

**Trigger:** Any malformed or unsupported `.msh` file loaded via `read_msh(path)`.

**Impact:** The user sees `MSH syntax error at line ...` or `unsupported MSH version ...` with no
file path.

**Direction:** Carry `path` in `MshError` or wrap file-backed parse errors with path context.

### 24. [Low] Non-finite positive material values (`+inf`) pass material validation

**Location:** `crates/fema-core/src/material/mod.rs:472-484`

`require_positive_given()` checks only `value > 0.0`, which is true for `f64::INFINITY`.

**Trigger:** A TOML material definition with `youngs_modulus = inf`, `density = inf`,
`conductivity = inf`, `specific_heat = inf`, or `yield_strength = inf`.

**Impact:** Infinite material properties pass `Material::from_record()` and corrupt downstream
matrices with `inf`/`NaN`.

**Direction:** Require `value.is_finite() && value > 0.0` (and `is_finite()` on bounded scalar
fields).

### 25. [Low] `DofMap::reduce_vector()` silently drops trailing DOFs when given a short slice, and `tie()` accepts empty master lists

**Location:** `crates/fema-fem/src/dofmap.rs:71-80`, `crates/fema-fem/src/dofmap.rs:184-232`

- `reduce_vector()` iterates `f.iter().enumerate().take(self.n_total())`; if `f.len() < n_total()`,
  missing physical or virtual DOFs are silently treated as zero instead of asserting or returning an
  error.
- `DofMapBuilder::tie(dof, vec![])` succeeds and creates `DofKind::Linear(vec![])`, which acts as a
  silent zero constraint (`u_dof = 0`) that is absent from `prescribed_dofs()`.

**Trigger:** Passing a `n_physical`-sized load vector when virtual DOFs exist (such as RBE2
couplings), or tying a slave DOF to an empty master list.

**Impact:** Loads on virtual DOFs are silently lost, or DOFs are constrained to zero without appearing
in support/reaction bookkeeping.

**Direction:** Assert `f.len() == self.n_total()` in `reduce_vector()` (matching
`SparseFactor::solve_in_place`) and reject `terms.is_empty()` in `DofMapBuilder::tie()`.

### 26. [Low] `FoamDict` emits invalid OpenFOAM syntax on non-finite numbers or whitespace in `Word`

**Location:** `crates/fema-cfd/src/foam_dict.rs:114-124`,
`crates/fema-cfd/src/foam_dict.rs:250-280`

- `format_vector_number()` returns `number.to_string()` for `NaN`/`±inf`, producing `NaN` or `inf`
  tokens that OpenFOAM's dictionary parser rejects.
- `From<&str>` and `From<String>` construct `FoamValue::Word` without checking that the string is a
  single valid OpenFOAM word.

**Trigger:** Passing a non-finite float or a string containing spaces/semicolons into `dict.set()`.

**Impact:** Generated dictionaries fail inside OpenFOAM with syntax errors instead of failing early in
Rust with the offending key/value.

**Direction:** Validate or sanitize `FoamValue::Word` / `FoamValue::Num` / `FoamValue::Vector` when
building or rendering dictionaries.

### 27. [Low] `inlet_turbulence_checked()` zeroes the reported `intensity`/`length` and emits a misleading viscosity-ratio warning when `u_ref <= 0`

**Location:** `crates/fema-cfd/src/turbulence.rs:74-86`,
`crates/fema-cfd/src/turbulence.rs:156-166`

When `u_ref <= 0.0`, `inlet_turbulence()` returns `intensity: 0.0, length: 0.0` even though
`inlet_turbulence_checked()` already resolved the defaults (`0.05` and `0.07 * L_char`). It then
computes `nut / nu = 0.0` and warns that `ν_t/ν = 0.000` is outside `[1, 1000]`, without including
an invalid-`u_ref` warning in the returned `Vec<String>`.

**Trigger:** Calling `inlet_turbulence_checked()` with `u_ref == 0.0` or a negative/non-finite
speed.

**Impact:** The returned struct misreports the intensity and length scale actually selected, and the
returned warning list blames `ν_t/ν` rather than the invalid reference velocity.

**Direction:** Keep the resolved `intensity` and `length` on the returned struct, report the invalid
`u_ref` in `warnings`, and skip the `ν_t/ν` ratio check when `nut == 0.0` due to invalid input.

### 28. [Low] `extract_skin()` panics if `Mesh::tri_face` is shorter than `Mesh::tris` or node indices are out of bounds

**Location:** `crates/fema-post/src/viz/skin.rs:91-125`

`extract_skin()` directly indexes `mesh.nodes[...]` and `mesh.tri_face[tri_index]` without checking
that the mesh satisfies `Mesh::validate()`.

**Trigger:** Passing an unvalidated `Mesh` whose `tri_face.len() < tris.len()` or with an
out-of-bounds node index.

**Impact:** Panic in library code instead of a graceful fallback or error.

**Direction:** Guard array lengths/indices or require a validated mesh invariant explicitly.

## Spec / project state

### 1. [Medium] M5-12 remains scheduled in two waves despite its new dependency

**Location:** `docs/README.md:403`, `docs/README.md:406`

The change moved M5-12 from Wave 3 to Wave 6 after adding the M0-15 dependency, but the old Wave 3
entry was not removed. Wave 3 now lists 13 tasks while claiming 14.

Since the dispatch protocol chooses the lowest wave number, M5-12 could be dispatched before its
M0-15 dependency is complete.

**Trigger:** An orchestrator selects ready tasks using the documented wave ordering.

**Impact:** M5-12 can be implemented against missing `ForceResult` and `YPlusStats` types, violating
the task dependency and requiring rework.

**Direction:** Remove M5-12 from Wave 3 and change that wave's count from 14 to 13.

### 2. [Medium] Structural material types and error variants diverge from `docs/contracts.md`

**Location:** `crates/fema-structural/src/constitutive.rs:65-89`,
`crates/fema-structural/src/error.rs:21-25`, `crates/fema-core/src/case/schema.rs:357-365`  
**Requirement:** `docs/contracts.md:360-371`, `docs/contracts.md:493`, `docs/contracts.md:1012`

- `ResolvedMaterial` and `ElementMaterials` are defined in `fema-structural::constitutive` instead
  of `fema-core::assign`, so `ElasticityTable::new()` does not take the contract's
  `fema_core::assign::ElementMaterials`.
- `StructuralError::Group(String)` is a `String` rather than `Group(#[from] GroupError)`.
- `BcSpec::FarField.group` is `Option<String>` in `fema-core/src/case/schema.rs:359`, whereas the
  contract snippet in `docs/contracts.md:493` writes `Option<String>` in §5 but `docs/M0-foundation.md`
  and `contracts.md` §13 treat external far-field patch assignment specially; this should be kept
  explicitly aligned across validator and CFD planner.

**Trigger:** Implementing M0-16, M0-17, and downstream structural/thermal consumers against the
binding contracts.

**Impact:** Downstream crates face avoidable public type migrations when `fema-core::groups` and
`fema-core::assign` are filled in.

**Direction:** Move `ResolvedMaterial` / `ElementMaterials` and `GroupError` to `fema-core` now and
re-export them where needed.

### 3. [Low] M5-01 is marked done without its required OpenFOAM-gated parity test

**Location:** `crates/fema-cfd/Cargo.toml:26-27`, `crates/fema-cfd/src/foam_dict.rs`

The `test-openfoam` feature exists, but there is no `#[cfg(feature = "test-openfoam")]` test in
`foam_dict.rs`. The current snapshot only verifies output against a fixture committed alongside the
implementation.

**Trigger:** Running M5-01's acceptance checks with `--features test-openfoam`.

**Impact:** `foam_dict` is not round-trip checked with `foamDictionary -expand` even when OpenFOAM
is installed.

**Direction:** Add the `foamDictionary -expand` parity test or note the omission in `STATUS.md`.

### 4. [Low] Task docs M5-08 and M2-12 contain incorrect reference numbers in their acceptance criteria

**Location:** `docs/M5-cfd.md:258-260`, `docs/M2-structural-complete.md:400-406`

- `docs/M5-cfd.md:259` states `ε = 0.0294…` for `U = 10`, `I = 0.05`, `ℓ = 0.1`, `Cμ = 0.09`,
  whereas `Cμ^0.75 · k^1.5 / ℓ = 0.37735…`.
- `docs/M2-structural-complete.md:401-405` states `Turbo(1) ≈ (165,0,38)-ish` and says a `2×2×2`
  testkit box skin has `24 Tri6 → 96 linear tris, 25 unique vertices`; the published Google Turbo
  table endpoint is `(122, 4, 3)` and a `2×2×2` box has `6 × 2 × 2 × 2 = 48` boundary `Tri6`
  (`192` linear triangles and `98` boundary vertices).

**Trigger:** Implementing or auditing tests strictly from the milestone prose.

**Impact:** The code and tests are mathematically right, but the prose acceptance numbers contradict
them and can mislead future agents into breaking working code.

**Direction:** Correct the reference numbers in `docs/M5-cfd.md` and `docs/M2-structural-complete.md`.

### 5. [Low] Two conflicting `FluidProperties` definitions exist across `contracts.md` and `docs/M5-cfd.md`

**Location:** `docs/contracts.md:583-589`, `docs/contracts.md:1343`, `docs/M5-cfd.md:229`,
`crates/fema-core/src/case/cfd.rs:72-86`

`fema_core::case::cfd::FluidProperties` has fields `{ density, kinematic_viscosity, specific_heat, prandtl, molar_mass }`,
while `docs/M5-cfd.md:229` specifies a different `fema_cfd::FluidProperties` with
`{ name, rho, nu, mu, cp, gamma, r_specific, pr }`, and `CfdPlan.fluid: FluidProperties` in
`docs/contracts.md:1343` does not disambiguate which struct it refers to.

**Trigger:** Implementing M5-07 and `CfdPlan`.

**Impact:** Name and field collision between the case-schema fluid override struct and the resolved
CFD fluid properties struct.

**Direction:** Rename the resolved struct in `fema-cfd` (for example `ResolvedFluid`) or clarify the
qualified type in `docs/contracts.md` §13 before M5-07 is dispatched.

### 6. [Low] Required test fixtures and snapshots are still untracked in git

**Location:** `crates/fema-cfd/src/snapshots/`, `crates/fema-cfd/tests/`,
`crates/fema-core/tests/`, `crates/fema-geometry/tests/`

`git status` shows these test/snapshot directories as untracked (`??`), while tracked library files
reference them via `include_str!` and fixture readers.

**Trigger:** Committing only tracked files (`git commit -a`).

**Impact:** The commit will fail to compile or fail tests in a clean checkout because the fixtures
and snapshots are missing.

**Direction:** Stage all new fixture, snapshot, and integration-test directories alongside the code
changes.

## Current implementation state

The repository is actively advancing through Waves 3–5:

- Completed or substantially implemented modules now include:
  - `fema-core`: IDs/math, `Mesh` & topology, `Material` + `MaterialLibrary` + built-in materials,
    full `Case` TOML schema, `ProgressEvent` / `CancelToken` / `RunContext`, `FemaConfig` +
    `ToolPaths`, and `process::run_streaming` (with `case/validate.rs` also being populated).
  - `fema-testkit`: `box_mesh` and `annulus_mesh`.
  - `fema-fem`: quadrature rules, `tet10` and `tri6` shape functions, `DofMap`, `SparsityPattern`,
    and `SparseFactor` (with `geometry.rs` and `eigen.rs` in flight).
  - `fema-structural`: isotropic constitutive matrix and Voigt helpers.
  - `fema-geometry`: MSH 4.1 ASCII parser/writer and STL reader/watertightness checker/writer.
  - `fema-post`: derived stress/strain/safety-factor helpers, `Extremum`, colormaps, and boundary
    skin extraction.
  - `fema-gui`: turntable camera math.
  - `fema-cfd`: `FoamDict`, inlet turbulence math, solver-log parser (with `env.rs` in flight).
- Still unimplemented for an end-to-end user workflow:
  - `fema-cli` (`crates/fema-cli/src/main.rs` is still `fn main() {}`),
  - `fema-mesh`, `fema-pipeline`, `fema-thermal`, `fema-report`, and `fema-validation`,
  - FEM assembly/loads/supports/static & modal drivers, VTU/legacy-VTK I/O, GUI rendering/panels,
    and OpenFOAM case generation/execution.
