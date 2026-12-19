# FEMA Code Review Findings

**Review date:** 2026-11-12  
**Scope:** Uncommitted implementation against `docs/README.md`, `docs/contracts.md`,
`docs/spec.md`, the milestone task documents, and `docs/STATUS.md`  
**Audit pass:** Expanded after a second-pass audit of the original 15 findings and the newly
landed implementation files  
**Follow-up pass:** 2026-11-16 — all 34 findings verified fixed; wave-5 re-review appended at
the bottom of this file (0 high, 0 medium, 9 low/informational).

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

---

# Wave 5 re-review (2026-11-16)

**Scope:** All wave-5 implementation (`0a4cc68..958a7ba` batch-1 tasks plus the uncommitted
batches 2–5 working tree), reviewed against `docs/contracts.md`, the milestone task
documents (`docs/M*.md`), and the Conventions section of `docs/README.md`. All 34 findings
of the 2026-11-12 review were verified fixed before this pass (see `docs/STATUS.md` header).
**Method:** Direct file-by-file review (review sub-agents unavailable — usage limits).

## Summary

- **Findings: 0 high, 0 medium, 9 low/informational.**
- All physics/numerics formulas checked and correct.
- Conventions conformance is good; the tree is fmt/clippy/test green
  (36 suites, 0 failures, `-D warnings`).

## Verified correct (no findings)

| Area | Check |
|---|---|
| `testkit/analytic.rs` (M0-14) | Cantilever δ, Timoshenko shear, thick-cylinder Lamé, plate, fin, lumped-cooling formulas all match the standard textbook results |
| `testkit/tools.rs` (M0-14) | `require_tool` built on `ToolPaths::detect().require()`; gating pattern correct |
| `thermal/convection.rs` (M3-04) | `K_c = h∫NNᵀdA`, `f_c = h·T∞·∫N dA`, degree-4 tri6 rule, `h ≤ 0`/NaN rejected, `_checked` companion pattern |
| `thermal/radiation.rs` (M3-05) | Residual `εσ(T⁴−T_amb⁴)`, exact Newton tangent `4εσT³·NNᵀ`, T ≤ 0 K / non-finite rejected with local node index 0–5 |
| `cfd/properties.rs` (M5-07) | cp = γR/(γ−1) ≈ 1004.7 ✓, molWeight = R_univ/R_s ≈ 28.96 g/mol ✓, Sutherland μ(293.15 K) ≈ 1.82e-5 ✓, incompressible vs compressible dictionary names verified against v2312 |
| `cfd/turbulence.rs` (M5-07) | k = 1.5(u·I)², ε = Cμ^0.75·k^1.5/ℓ, ω = √k/(Cμ^0.25·ℓ) ✓; RAS model names = v2312 registry (`realizableKE`, `kOmegaSST`) |
| `cfd/block_mesh.rs` (M5-04) | `cells_for` handles float-noise edge (1e-9 guard), clamps to u32::MAX, returns 0 for invalid input |
| `cfd/foam_dict.rs` (M5-10) | `sub()` invariant sound; non-finite substitution is warn-logged and `try_render` offers the strict path; real formatting keeps a decimal point for scalars |
| `post/locate.rs` (M3-10) | Cramer barycentrics, degenerate-tet rejection, saturated casts for out-of-range points, Tet10 weights ordering matches contracts §2.1 |
| `post/summary.rs` (M0-15) | All §12.3 payload types present with serde tagging |
| `post/viz/slice.rs` (M4-07) | Connectivity bounds checked before indexing; single `expect` on an internal invariant (u32 vertex count), documented |
| `post/store.rs` (M0-15) | Write path length-checked, per-field `checked_mul` on read, patch dirs deduplicated |
| `fem/assembly.rs` (M1-07) | Chunked rayon with cancellation checks, lifting of prescribed values correct, pattern-missing = documented panic (programming error) |
| `core/groups.rs` (M0-16) | Implicit `all`, explicit-wins rule, empty-group error, jaro-winkler suggestions consistent with materials |
| `core/case/write.rs` (M0-08) | Roundtrip documented + tested, atomic temp-file save |
| `geometry/gmsh.rs` (M1-21) | Same snippet for preview/meshing, `Error :`-line fails even on exit 0, no-volume friendly message, path escaping correct |

## Findings

### 1. [Low] `read_result_set` does not check `format_version` — **FIXED 2026-11-17 (wave-6 batch 3)**

**Location:** `crates/fema-post/src/store.rs` (read path)

The write path stamps `FORMAT_VERSION = 1` into `manifest.json`, but the read path
never verifies it. A results directory written by a future/foreign format could be
silently misread instead of rejected.

**Direction:** compare against `FORMAT_VERSION` on read and map mismatches to
`StoreError::Format`.

### 2. [Low] Field-name sanitization collisions are silent — **FIXED 2026-11-17 (wave-6 batch 3)**

**Location:** `crates/fema-post/src/store.rs` (`write_fields`, `sanitize`)

Two field names that sanitize identically (e.g. `p_` and `p?`) in the same step both
write `<name>.f64`; the second clobbers the first while the manifest lists both
entries pointing at the same file. Patch directories get `unique_dir_name`, fields
do not.

**Direction:** detect collisions when writing (error or dedupe suffix), and/or reject
duplicate field names in one step.

### 3. [Low] Unstructured `offsets` monotonicity not validated on read — **FIXED 2026-11-17 (wave-6 batch 3)**

**Location:** `crates/fema-post/src/store.rs` (`check_unstructured_shape`)

Only the last offset and connectivity index range are checked; a non-monotonic
offsets array passes validation and would misbehave in per-cell slicing.

**Direction:** assert offsets are non-decreasing during shape validation.

### 4. [Low] `gmsh_args` uses `rayon::current_num_threads()` for `-nt` — **FIXED 2026-11-17 (wave-6 batch 2)**

**Location:** `crates/fema-geometry/src/gmsh.rs:194`

Calling `current_num_threads()` from a non-rayon thread initializes rayon's global
thread pool inside a library — the Conventions say libraries must not do that.

**Direction:** use `std::thread::available_parallelism()` or carry the thread count in
`RunContext`/config.

### 5. [Low] `nearest_node` is a full O(n) scan per query

**Location:** `crates/fema-post/src/locate.rs:214`

The documented fallback for `locate` misses scans every node without using the
acceleration grid. Fine for CLI probes; GUI-heavy usage (wave 9+) may need the grid.

**Direction:** informational; revisit when the GUI tasks consume it.

### 6. [Low] `implicit_all` casts length with `as ElemIdx`

**Location:** `crates/fema-core/src/groups.rs`

`mesh.tets.len() as u32` truncates on meshes with >4B tets (physically impossible in
memory, but inconsistent with `try_from`-style overflow checks elsewhere).

**Direction:** judgement call; switch to `u32::try_from` for consistency.

### 7. [Low] Duplicated Code: `write_f64`/`write_u32` and `read_f64`/`read_u32`

**Location:** `crates/fema-post/src/store.rs`

Structurally identical pairs differing only in element type. Fowler smell baseline
(judgement call). **Direction:** genericize over `bytemuck`-castable slice types, or
leave as-is — it is only two short helpers each.

### 8. [Info] Parallel assembly bit-nondeterminism

**Location:** `crates/fema-fem/src/assembly.rs`

Atomic scatter order is nondeterministic, so assembled values can differ in the last
ULP between runs. Inherent to the design and consistent with the testkit's
tolerance-based assertions; documented here so future strict-equality tests are not
written against it.

### 9. [Info] `format_vector_number` prints huge integral floats expanded

**Location:** `crates/fema-cfd/src/foam_dict.rs:608`

`fract() == 0.0` values outside the scientific range print as full decimal
expansion (e.g. `1e20` → `100000000000000000000`). A valid OpenFOAM token; only
cosmetic. Non-finite substitution with `0.0` + `tracing::warn!` is by design
(`try_render` is the strict alternative).

## Wave-6 impact

None of the findings block wave 6. Findings 1–3 (fema-post) touch files that
M1-19/M1-30/M5-13 extend; fold the fixes in there. Finding 4 touches
`fema-geometry`, which M1-23 extends in wave-6 batch 2 — fix opportunistically.

**Remediation status:** findings 1–4 were fixed during wave 6 (batches 2–3); findings
5–9 were recorded (5 and 7 addressed if the owning tasks touch the files; 6 and 8
remain as documented design notes; 9 cosmetic).

---

# Wave 6 re-review (2026-11-17)

**Scope:** All 18 wave-6 tasks (uncommitted working tree on `958a7ba`): M0-17, M1-09,
M1-11, M1-13, M1-19, M1-23, M1-24, M1-26, M1-30, M2-01, M2-14, M3-01, M3-02, M4-01,
M4-21, M5-06, M5-12, M5-13. Reviewed against `docs/contracts.md`, the milestone task
documents, and the Conventions section of `docs/README.md`. **Method:** two parallel
review agents (numerics crates; systems/IO crates), tree verified green by both
(fmt, clippy `-D warnings`, 44 test suites, 0 failures).

## Summary

- **Findings: 0 high, 1 medium, 8 low, 11 informational.**
- All re-derived physics/numerics correct (load integrators, B matrix, mass/
  conductivity/capacity with the tet14 D3 rule, Rᵀdiag(k)R convention, quality
  metric, RK2 streamlines, VTU binary layout).
- Parsers (legacy VTK, checkMesh, .dat) robust: streaming, line-numbered errors,
  name-based column mapping, bounded allocations.
- Tests are fixture/closed-form derived, not tautological.

## Verified correct (highlights)

| Area | Check |
|---|---|
| `fem/integrate.rs` (M1-09) | Tri6 corner-0/mid-A/3, Tet10 −V/20·V/5, Line3 shape fns + Gauss constants, dof `3·node+c`, reference-measure weights |
| `structural/{bmatrix,supports,mass}.rs` | §10 entry-exact B, owner = first BC, M[3i+a,3j+b]=ρw·detJ·NᵢNⱼδ_ab, tet14 rank-10 per component |
| `thermal/{conductivity,capacity}.rs` | ∫BₜᵀkBₜ dV, Rᵀdiag(k)R rows-local-axes (axis-swap + rotate-geometry invariance tests), closed-form barycentric-moment reference, cross-crate mass/capacity equivalence |
| `mesh/{script,quality}.rs` | .geo options/Distance-Threshold fields, q = √2·6V/(ℓaℓbℓc) with correct corner edge sets, ratio over tet4 + node natural points |
| `post/{vtu,store,streamlines,locate}.rs` | base64(UInt32 LE count ++ LE bytes) decode-verified, cell type 24, Voigt ≡ VTK tensor order, the 3 store remediation fixes each test-covered; RK2 midpoint/arc-length/closed-loop/merge; stale-hint-safe `locate_from` |
| `core/assign.rs` (M0-17) | inline-wins+warn, first-assignment-wins Overlap, Unassigned/NotAVolumeGroup/TooMany boundary arithmetic |
| `geometry/model.rs` (M1-23) | tri3 vs Tri6 selection, exact area, $Entities adjacency w/ fallback, edge chaining, JSON round-trip |
| `post/vtk_legacy.rs` (M5-13) | streaming tokenizer, BINARY rejected w/ hint, size-vs-actual cross-checks, 1M-point perf 0.29 s release |
| `cfd/{check_mesh,post_dat,system}.rs` | stats-region bounding, name-based column mapping incl. v2312 split layout, paren-group tokenizer, forceCoeffs FO additive |
| `report/model.rs` (M2-14) | no physics recomputation, verdict = `pass` verbatim, SI ladder per acceptance examples |
| `cli/*` (M1-30) | whole-chain exit-code mapping, double-Ctrl-C pure logic, quiet/verbose policy |
| `gui/{state,app}.rs` (M4-01) | dirty cleared only on success, failed opens leave state untouched, atomic Case::save, corruption fallback |

## Findings — numerics crates

### N1. [low] `element_capacity` reports invalid ρ·c_p as `FemError::DofConflict`
**Location:** `crates/fema-thermal/src/capacity.rs:53-56`
`element_mass` returns the new `FemError::InvalidInput` for the identical condition;
`DofConflict` has a documented different meaning ("conflicting DOF constraints") and
would mislead downstream matching. **Direction:** return `InvalidInput` and update the
test message. **FIXED (wave-6 remediation).**

### N2. [low] `Location::Point` length semantics disagree between store and vtu on Tet10
**Location:** `crates/fema-post/src/store.rs:808` vs `crates/fema-post/src/vtu.rs:489`
VTU validates a `Point` field against `n_nodes`; the store validates against
`mesh.points.len()` (CAD vertex point elements — a semantically different array on
Tet10 meshes). Same field can pass one and fail the other. **Direction:** make both
map `(Tet10, Point)` → `n_nodes` (or reject in both). **FIXED (wave-6 remediation).**

### N3. [low] Step-id sanitization collisions can silently overwrite fields across steps
**Location:** `crates/fema-post/src/store.rs:352,904`
Two step ids sanitizing to the same `fields/<dir>` overwrite each other's `.f64`
files; the read-side duplicate-file guard only checks within one step. Current
generated ids (`static`, `t_000010`, …) cannot collide. **Direction:** route step dirs
through `unique_dir_name` or compare field files across steps. **FIXED (wave-6 remediation).**

### N4. [info] fema-mesh depends on fema-post for `MeshQualityReport`
Type home moved to `fema_post::summary` (documented there) so summaries can embed
quality without a cycle; inverts natural layering. Recorded — watch that fema-post
never ends up depending on fema-mesh.

### N5. [info] Placeholder doc link in conductivity.rs
`https://docs.rs` placeholder in the module docs. **FIXED (wave-6 remediation — plain
code span).**

### N6. [info] Point location uses the linear corner map on curved Tet10s
Documented approximation in `locate.rs`; exact for straight tets and linear fields.
Recorded; Newton refinement is the future upgrade if curved-tet probe exactness is
needed.

### N7. [info] Closed-loop detection is a cell-revisit heuristic
An S-curved trajectory re-entering a tet can be falsely marked `closed` (Tet10 field
only). Documented; geometric-distance fallback exists if false positives appear.

## Findings — systems/IO crates

### S1. [medium] `AppState` missing the §16 `quality` field; justification stale
**Location:** `crates/fema-gui/src/state.rs:5-10,52-90`
The omission note says `MeshQualityReport` "does not exist yet (M1-26 pending)" —
but M1-26 landed in this wave. `ViewSettings::show_quality` exists with no data
source. **Direction:** add `pub quality: Option<MeshQualityReport>` to `AppState`.
**FIXED (wave-6 remediation).**

### S2. [low] CLI tracing default (`warn`) contradicts the README convention (`info`) and diverges from the GUI
**Location:** `crates/fema-cli/src/main.rs:30-33` vs `fema-gui/src/main.rs`
Deliberate (printer already prints stage marks), but undocumented. **Direction:**
record the CLI default as normative in the README conventions.
**RESOLVED (wave-6 remediation — README note added).**

### S3. [low] `forceCoeffs` output-path comments state the wrong directory
**Location:** `crates/fema-cfd/src/system.rs:602-608,65-68`
OpenFOAM's `writeFile` derives the dir from the FO name: `postProcessing/forceCoeffs/<start>/coefficients.dat`, not `postProcessing/forces/…`. The dict is correct; only the comments (which M5-16 will code against) are wrong. **FIXED (wave-6 remediation).**

### S4. [low] Stale NOTE claims `fema_testkit::require_tool` doesn't exist
**Location:** `crates/fema-geometry/tests/gmsh_scripts.rs:306-310`
`require_tool` exists (M0-14) and the sibling file already uses it. **Direction:**
switch the two gated tests to `require_tool` and delete the NOTE.
**FIXED (wave-6 remediation — also clears the deferred follow-up).**

### S5. [low] `.dat` tokenizer: stray `)` becomes an empty word; bare multi-word parens glue
**Location:** `crates/fema-cfd/src/post_dat.rs:118-131,323-340`
Malformed-input-only; diagnostics are then confusing ("fewer columns" instead of
"stray ')'"). **Direction:** reject top-level `)` with a line-numbered message; split
bare-paren header content on whitespace. **FIXED (wave-6 remediation).**

### S6. [low] Recent-files entries stored as raw spellings, not canonical paths
**Location:** `crates/fema-gui/src/state.rs:421-460`
Relative/`..`/symlink spellings create duplicate entries; non-UTF-8 paths persist
lossily. **Direction:** canonicalize before `push_recent` (keep the existing fallback
pattern). **FIXED (wave-6 remediation).**

### S7. [info] CLI exit-code mapping is pre-`PipelineError`
Validation-shaped errors that only surface at run time (`AssignError::Overlap`,
`MeshGenError`) currently map to 1; M1-28's `PipelineError` downcast must catch them.
Recorded for the M1-28 wiring.

### S8. [info] checkMesh verdict is an OR of two signals
`ok = contains("Mesh OK") || failed_checks == 0` — a contradictory log would report
ok. Real output never does this. Comment strengthened in remediation; stricter
variant optional.

### S9. [info] "Not yet implemented" CLI stubs exit 1 (not 2)
Deliberate and tested; recorded so it isn't "fixed" into inconsistency later.

### S10. [info] `FaceBuilder::local_index` saturates past `u32::MAX`
Unreachable in practice; would be silent corruption instead of an error if ever
reachable. Recorded.

### S11. [info] Opening another case silently discards a dirty document
No confirm-discard prompt in the M4-01 skeleton; put the confirm dialog on the
GUI-UX task list (M4-04/M4-05 territory).

### S12. [info] `GuiConfig` uses `deny_unknown_fields` on a forward-evolving file
A newer fema's `gui.toml` read by an older binary drops the whole list (graceful
fallback). Consider ignoring unknown keys instead when the config grows.

### S13. [info] `.dat` errors report the canonical file name
v2312 `force.dat` errors surface as `forces.dat: line N`. Documented; plumb the real
name through in M5-16 if it matters.

## Remediation plan (wave 6)

- **fema-post** (one agent): N2, N3.
- **fema-gui** (one agent): S1, S6.
- **fema-cfd** (one agent): S3, S5, S8 comment.
- **fema-geometry** (one agent): S4.
- **fema-thermal** (direct): N1, N5.
- **README conventions** (direct): S2 note.
- Info findings N4, N6, N7, S7, S9–S13: recorded, no code change.

---

# Wave 7 re-review (2026-11-18)

**Scope:** All 18 wave-7 tasks (uncommitted on the wave-6 state): M1-12, M1-14, M1-16,
M1-25, M2-11, M2-15, M2-16, M3-03, M3-08, M3-18, M4-03, M4-06, M4-10, M4-17, M4-24,
M4-26, M5-03, M5-16. Reviewed against `docs/contracts.md`, task docs, and README
Conventions. **Method:** two parallel review agents (numerics; systems/IO), tree
verified green (fmt, clippy `-D warnings`, 51 suites, 0 failures, `--no-default-features`
CLI build, no pending snapshots, no window-launching tests).

## Summary

- **Findings: 0 high, 5 medium, 6 low, 11 informational.**
- Numerics re-derived correct (stiffness exactness, extrapolation matrix ulp-exact,
  load signs, stress/flux recovery, area-weighted Δp, kinematic→Pa, gmsh permutation).
- Elmer exporter claims independently verified against elmerfem sources
  (MeshIO.F90/HeatSolve.F90/ModelDescription.F90): codes 510/306, Heat-Flux-positive-
  into-domain, `Radiation = Diffuse Gray`, `Heat Capacity` keyword.

## Verified correct (highlights)

| Area | Check |
|---|---|
| `structural/stiffness.rs` (M1-12) | tet4 exact for straight Tet10, analytic nodal-force reference re-derived |
| `fem/extrapolate.rs` | constants ulp-correct, affine-exactness proved by hand |
| `structural/{loads,recovery}.rs` | F/A, −p·n_out, ρ·a, F/L+F/n, first-non-empty precedence; unweighted nodal mean D15, deterministic vM reduce |
| `fem/convert.rs` (M1-25) | permutation per §2.1, pruning renumber consistency, FirstOrder/Empty |
| `thermal/{bcs,flux}.rs` | flux sign, ConflictingBc first-wins, q=−k·∇T w/ t_ref trick exactly-zero uniform |
| `cfd/{stl_export,results}.rs` | watertight pre-check before write, 9-sig-digit round-trip, kinematic→Pa only incompressible, Δp 48-vs-93 area-weighting pinned |
| `validation/elmer.rs` (M3-18) | file formats vs MeshIO.F90, sign vs HeatSolve.F90, keyword spellings |
| `gui/render/*` (M4-03) | GPU-free degradation, readback row pitch, UploadTracker, device-loss retry, WGSL↔Rust layout tests |
| `gui/{viewcube,panels/tree,results_view,panels/validation}.rs` | hit-testing/clamping, dirty+scene_version discipline, state-untouched-on-failure, save-confirm cleared on open |
| `pipeline/check.rs` + CLI refactor | additive move, CLI output/exit codes unchanged (tests assert) |
| `core/material/library.rs` (M2-11) | merge semantics case-insensitive override + warn |
| `report/{html,pdf}.rs` | escaping (HTML + Typst specials), self-containment, feature-off path |

## Findings — systems/IO crates

### S1. [medium] Broken user materials file silently drops ALL materials (incl. built-ins)
**Location:** `crates/fema-gui/src/state.rs:288-296`; same pattern in `crates/fema-report/src/model.rs:255-265`
The warn says "using built-in materials only" but the fallback is `MaterialLibrary::empty()` — one syntax error in the user file leaves the GUI/report with zero materials. **Direction:** fall back to `builtin()`, mirror the warning into the GUI log panel, fix report_library's doc/code contradiction. **FIXED (wave-7 remediation).**

### S2. [medium] "Save anyway?" dialog stays open after a successful Ctrl+S save
**Location:** `crates/fema-gui/src/app.rs:112-147`
The `Allow` path never clears `state.save_confirm`, so the modal survives a subsequent successful save and "Save anyway" would write twice. **Direction:** clear at the top of `save_case_dialog`. **FIXED (wave-7 remediation).**

### S3. [medium] View-cube animation stalls between input events
**Location:** `crates/fema-gui/src/app.rs:205-216`
No `request_repaint` anywhere — egui only repaints on interaction, so the 0.25 s animation freezes when the mouse is still. **Direction:** `ctx.request_repaint()` while an anim is active. **FIXED (wave-7 remediation).**

### S4. [medium] Integration test writes the developer's real `~/.config/fema/gui.toml`
**Location:** `crates/fema-gui/src/app.rs:553-570` via `FemaApp::with_case` → `save_recent_files`
Persistence belongs in the `run_with` startup path, not the (pure, testable) `with_case`. **Direction:** move the persistence call; keep `with_case` side-effect-free. **FIXED (wave-7 remediation).**

### S5. [medium] Global `--config` flag only honored by `fema materials`
**Location:** `crates/fema-cli/src/cli.rs:17-21`, `main.rs:66-67`, `pipeline/check.rs:129`
`fema --config DIR check` still loads materials from the default XDG location — subcommands disagree about the config dir. **Direction:** plumb the config dir through `check_case` and the other commands (or scope the flag help). **FIXED (wave-7 remediation).**

### S6. [low] WGSL `normalize` of zero normals is NaN — degenerate faces can poison fragment color
**Location:** `crates/fema-gui/src/render/mesh.wgsl:43`
`SceneData` documents zero normals as valid input. **Direction:** select-based normalize guard. **FIXED (wave-7 remediation).**

### S7. [low] Step/field selection never bumps `scene_version`
**Location:** `crates/fema-gui/src/results_view.rs:237-252`
Latent until M4-04's scene builder; then the viewport would go stale. **Direction:** bump in `select_step`/`select_field` and document. **FIXED (wave-7 remediation).**

### S8. [low] No coverage for the "missing external tool → exit 3" mapping
**Location:** `crates/fema-cli/tests/check.rs`, `pipeline/check.rs:172-178`
**Direction:** unit test for `CheckExit::MissingTool` + CLI exit-3 path. **FIXED (wave-7 remediation).**

### S9. [info] Contracts §15 note stale after the check-core move
Parenthetical updated by the orchestrator (recorded docs edit). **RESOLVED.**

### S10. [info] `patch_skin` stand-in: `node_of_vertex` is patch-local
When `fema_post::viz::skin_from_unstructured` lands, pin global-vs-per-patch indices so M4-18's contour builder doesn't guess.

### S11. [info] `Viewport::render` doesn't capture the separate `camera` argument in its signature
Safe today (`app.rs` passes `&state.view.camera`); decide the invariant explicitly.

### S12. [info] flate2 pin covers only graphs containing fema-report
Note the boundary in the pin comment if GUI PNG snapshots ever appear.

## Findings — numerics crates

### N1. [low] Elmer exporter error paths use 1-based case indices
**Location:** `crates/fema-validation/src/elmer.rs:425,497,874,932`
`bc[1]`/`load[1]` here vs 0-based everywhere else (validation, loads, bcs). **Direction:** 0-based in error paths; SIF section numbers stay 1-based (Elmer's). **FIXED (wave-7 remediation).**

### N2. [low] `recover_heat_flux` indexes the material table unguarded
**Location:** `crates/fema-thermal/src/flux.rs:90`
Panic (index OOB) instead of the `KTensorIndex`-style error on inconsistent input. **Direction:** `.get(e)` + descriptive error, mirroring recovery.rs. **FIXED (wave-7 remediation).**

### N3. [low] `PRESCRIBED_VALUE_TOLERANCE` duplicated fema-fem/fema-thermal
**Location:** `crates/fema-thermal/src/bcs.rs:71` vs `fema-fem/src/dofmap.rs:5`
**Direction:** make the fema-fem constant public and reference it. **FIXED (wave-7 remediation).**

### N4. [info] `lines_total_length` duplicates fema-fem's private Line3 Gauss rule
Sync enforced only by comment. **FIXED as info-courtesy (wave-7 remediation):** expose the rule from `fema_fem::integrate` and consume it.

### N5. [info] STL exponent format is Rust-style (`e0`), not classic `e±00`
Round-trips through strtod/OpenFOAM; our reader tested. Interop polish only.

### N6. [info] `export_surface_stl` takes `&BTreeMap<String, GroupDef>` (task text said `NamedGroups`)
No such type exists; the concrete §5 type is correct. STATUS records the realization.

### N7. [info] Elmer `Body Force` numbering can be non-consecutive (gaps)
Verified tolerated by Elmer (`ModelDescription.F90`); comment added, M3-19 confirms at runtime. **Addressed (comment) in remediation.**

### N8. [info] STATUS M3-08 row stale (pre-helper-promotion wording) — orchestrator doc sync. **RESOLVED.**

### N9. [info] M3-08 slab 1 %/2 % checks intentionally deferred to M3-06/M3-13 (confirmed intentional).

### N10. [info] Elmer export source-verified, runtime-unverified — M3-19/M3-20 to confirm against installed ElmerSolver and record the version.

### N11. [info] `import_results` aborts on the first unparseable VTK candidate (even unreferenced stale patch files)
Optionally skip failures for patch files that would be dropped anyway.

## Remediation plan (wave 7)

- **fema-gui** (one agent): S1, S2, S3, S4, S6, S7.
- **fema-cli + fema-pipeline** (one agent): S5, S8.
- **fema-fem + fema-thermal + fema-structural** (one agent): N2, N3, N4.
- **fema-validation** (one agent): N1, N7 comment.
- **Direct (orchestrator):** S9 contracts §15 parenthetical, N8 STATUS sync, N6 STATUS note.
- Info-only, recorded: S10–S12, N5, N9–N11.

---

# Wave 8 re-review (2026-11-18)

**Scope:** All 11 wave-8 tasks (uncommitted on the wave-7 state): M1-15, M1-28, M2-08,
M2-19, M3-06, M3-19, M4-04, M4-12, M4-15, M4-23, M5-14 + cross-cutting test-hygiene and
snapshot checks. **Method:** two parallel review agents. Tree verified green (fmt, clippy
`-D warnings`, 55 suites, `--no-default-features` CLI build) — one flaky test
root-caused (below).

## Summary

- **Findings: 0 high, 4 medium, 7 low, 9 informational.**
- RBE3 deviation from the task text **independently verified as mathematically
  necessary** (the task formula does not equilibrate force for off-face c).
- CalculiX ordering/S#/sign decisions verified against ccx conventions.
- M3-06 task-vs-contract tolerance conflict correctly resolved per §5.

## Verified correct (highlights)

| Area | Check |
|---|---|
| `structural/{model,static_solve}.rs` (M1-15) | flow per §10, lifting comment, D14 warn, Unconstrained mapping, patch test |
| `structural/rbe3.rs` (M2-08) | deviation justified: ∫t dA = F exactly (centroid property), ∫(x−c)×t = M_c |
| `validation/calculix.rs` (M2-19) | C3D10 = our §2.1 (Gmsh is the odd one), S<i> = local face i−1, +p sign correct |
| `thermal/steady.rs` (M3-06) | Newton forms/slopes, ε=0 warm start, pattern reuse, §5-wired tolerances |
| `validation/{elmer,vtu_reader}.rs` (M3-19) | appended-raw decode, node-order map, ERROR:: classifier |
| `cfd/case_writer.rs` (M5-14) | generators' outputs verbatim, idempotent, dry self-check |
| `pipeline/*` (M1-28) | §15 shapes, local pool, results-dir reuse, FileLogSink format |
| `gui/scene.rs` (M4-04) | expansion rationale, precedence, face_ranges completeness, cache policy |
| `gui/panels/{materials,analysis}.rs` | schema-exact field edits, inapplicable_entries matches validator semantics |
| `gui/plots.rs` (M4-23) | downsample/log-floor/NaN/palette; egui_plot 0.38 pin verified (one egui in lockfile) |

## Findings

### W8-1. [medium] `Text file busy` flake root-caused: Linux fork/exec fd-inheritance race
**Location:** `crates/fema-core/src/process.rs::run_streaming` (spawn site); affects `crates/fema-geometry/tests/gmsh_scripts.rs` and fema-validation elmer stub tests.
NOT a shared stub file — each test has its own tempdir stub. Mechanism: a concurrent `Command::spawn`'s fork/posix_spawn briefly copies the whole process fd table; a thread inside `fs::write(stub)` gets its write fd inherited, and its own `execve` then sees a foreign writable fd → `ETXTBSY` (rust-lang/rust#114554, open). **Direction:** bounded retry on `ErrorKind::ExecutableFileBusy` in `run_streaming` (standard mitigation; covers all stub tests). **FIXED (wave-8 remediation).**

### W8-2. [medium] fema-gui tests read the real `~/.config/fema/{gui,materials,config}.toml`
**Location:** `crates/fema-gui/src/state.rs` `AppState::new()` → real `material_library(dirs::config_dir())` + `ToolPaths::detect()`; ~14 call sites. Environment-dependent test outcomes (user file overrides break two tests' expectations). **Direction:** `AppState::for_tests()` test-only constructor (builtin library, empty recents, default ToolPaths) and switch all fixtures. **FIXED (wave-8 remediation).**

### W8-3. [medium] Residual plot log-y toggle defaults to off, docs say on
**Location:** `crates/fema-gui/src/plots.rs:330-338` vs module docs. **Direction:** seed the toggle `true`. **FIXED (wave-8 remediation).**

### W8-4. [medium] `apply_rigid_couplings` hook has no error channel
**Location:** `crates/fema-structural/src/model.rs:77-83` — M2-09 needs `tie()` results; changing a published `pub` signature later breaks stability. **Direction:** change to `-> Result<Vec<RemoteCoupling>, StructuralError>` now. **FIXED (wave-8 remediation).**

### W8-5. [low] README decision D9 still documents the non-equilibrating traction formula
**Location:** `docs/README.md` D9 row. **RESOLVED (orchestrator): D9 updated to the centroid-transfer form.**

### W8-6. [low] `rbe3_traction` silently ignores a singular inertia tensor
**Location:** `crates/fema-structural/src/rbe3.rs:205-211`. **FIXED (wave-8 remediation): debug_assert + doc.**

### W8-7. [low] Stale `#[allow(dead_code)]` + comment on `PipelineError::stage`
**Location:** `crates/fema-pipeline/src/error.rs:48-51`. **FIXED (wave-8 remediation).**

### W8-8. [low] Single-sample probe histories render nothing (steady thermal)
**Location:** `crates/fema-gui/src/plots.rs:140-144` — egui_plot draws no line for 1 point. **FIXED (wave-8 remediation): Points layer.**

### W8-9. [low] `set_cfd_fluid("air"/"water")` deletes a legal `[cfd.fluid_properties]` override
**Location:** `crates/fema-gui/src/panels/analysis.rs:398-412` — schema says the table overrides presets. **FIXED (wave-8 remediation).**

### W8-10. [low] `view.show_edges` is a hidden input of the scene cache
**Location:** `crates/fema-gui/src/scene.rs:128-132`. **FIXED (wave-8 remediation): always emit line data; renderer gates the draw.**

### W8-11. [low] Every hover transition triggers a full scene rebuild incl. `extract_skin`
**Location:** `crates/fema-gui/src/app.rs:393-423`. **PARTIALLY FIXED (wave-8 remediation): SkinMesh/base-scene cache keyed by mesh identity; per-face attribute left as future work.**

### W8-12. [info] contracts §10 lacks `rbe3_traction` — added additively by the orchestrator (recorded). **RESOLVED.**

### W8-13. [info] M3-06 convergence gate details (task 1e-10 floor replaced by user-settable §5 default ≈3e-6 K effective; criterion scales on ‖T_prev‖) — recorded, defensible.

### W8-14. [info] VTU reader ignores `byte_order` — **guard added in remediation.**

### W8-15. [info] ccx NSET/ELSET namespace may be shared; newton-path NotPositiveDefinite maps to Underconstrained — **both hardened in remediation.**

### W8-16. [info] contracts §16 missing the five additive AppState fields — **added by the orchestrator (recorded docs edit).**

### W8-17. [info] `force_plot` drag/lift footnote only valid for the default +x-flow/+z-lift convention — footnote reworded in remediation.

### W8-18. [info] Non-thermal `load_results` leaves stale `probe_visibility` — cleared in remediation.

### W8-19. [info] `output_times_editor` can append duplicate `end` times — deduped in remediation.

### W8-20. [info] Log-axis label rounding + one stale "egui_plot 0.37" doc line — doc fixed in remediation.

## Remediation plan (wave 8)

- **fema-core + fema-pipeline** (one agent): W8-1 (spawn retry), W8-7.
- **fema-structural + fema-thermal** (one agent): W8-4, W8-6, W8-15b (newton error mapping).
- **fema-gui** (one agent): W8-2, W8-3, W8-8, W8-9, W8-10, W8-11 (cache part), W8-17–W8-20.
- **fema-validation** (one agent): W8-14, W8-15a (shared used set).
- **Direct (orchestrator):** W8-5 (README D9), W8-12 (contracts §10), W8-16 (contracts §16).
- Info-only: W8-13.

# Wave 9 re-review (2026-12-18)

**Scope:** All 17 wave-9 tasks (uncommitted on the wave-8 state): M1-17, M1-32, M1-33,
M1-34, M2-03, M2-07, M2-09, M2-20, M3-07, M3-09, M4-05, M4-08, M4-09, M4-16, M4-18,
M5-15, M5-17 + M2-04 landed early from wave 10. **Method:** two parallel review
agents (Standards and Spec axes). Tree verified green before review: fmt, clippy
`-D warnings`, 60 test suites, CLI `--no-default-features` build; no `.snap.new`.
gmsh/ccx/OpenFOAM/wgpu are absent locally, so tool-gated tests compile but are not
executed.

## Summary

- **Findings: 0 high, 6 medium, 12 low, 1 informational.**
- M5-17 `plan_case` + compressible fields and M2-09 RBE2 verified correct;
  M2-03/M2-04 physics resolutions, M3-07/M3-09 θ-scheme and heat-flow signs,
  and the M5-15 orchestration were independently verified.
- Unverified-until-CI items: M1-34 Kt numerics (gmsh), M2-20 real-ccx fixture
  (ccx), M5-17 compressible smoke (OpenFOAM), M4-18 GPU smoke (wgpu).

## Verified correct (highlights)

| Area | Check |
|---|---|
| `structural/reactions.rs` (M1-17) | residual `K·u − f_ext` at owner DOFs; support-on-body signs (−1000 N patch, −20 N·m cantilever about y); equilibrium ratio at 1e-6 |
| `structural/{modal,participation}.rs` (M2-03/04) | default shift `−(2π)²`, negative-shift NotConverged retry, rigid flags, `1024·ε·‖K‖_F·‖φ‖` floor; `Γ=Σρ∫N·φ dV` tet14, mass completeness / bar-theory tests |
| `structural/constitutive.rs` (M2-07) | per-material global D, `Orientation::rotation` Gram-Schmidt + Bond rotation, `tet_material[e]` indexing, missing-orientation warning |
| `structural/rbe2.rs` + `model/loads/static_solve` (M2-09) | tie `u=u0+θ×r`, `f=B(BᵀB)⁻¹[F;M_c]` exact resultant/moment, pure moment zero net force, SPD Cholesky, `RemotePointResult` from virtual DOFs, `RbeConflict` |
| `thermal` (M3-07/09) | θ-scheme incremental `C/Δt+θK`, single factorization on linear path, radiation Newton re-linearization, CN tripwire, heat-flow signs and balance tests |
| `gui` (M4-05/08/09/16) | BVH/Möller–Trumbore picking + clip-plane filter, Sutherland–Hodgman section clip + face_ranges rebuild, feature/wireframe edge threshold, CoolWarm parent-tet quality, hover overlay without scene bump, job channel/cancel/5000-line log |
| `cfd/{run,plan,compressible}` (M5-15/17) | step order/logs/oversubscribe retry/`reconstructPar -latestTime`; `plan_case` domain/patch naming/reference/location; absolute p = p_ref+gauge, T, alphat wall fn, massFlowRate, freestream/waveTransmissive, explicit `transonic false` |
| Tool gating | M1-34 plate-hole and M2-20 ccx tests use `test-*` features + `require_tool`; fixture provenance documented |
| `validation/calculix.rs` (M2-20) | header-keyword parser, last-increment-wins blocks, raw GP order + `gp_elems`, exit 201 → Input with stderr, stale `.dat` removed |

## Findings

### W9-1. [medium] OpenFOAM-gated tests bypass the documented `require_tool` pattern

**FIXED (wave-9 remediation):** `fema-testkit` dev-dep added to fema-cfd; all 8 `test-openfoam` tests call `require_tool(Tool::OpenFoam)` first; stale notes removed.
**Location:** `crates/fema-cfd/src/run.rs:760-775`, `case_writer.rs:892-902`, `system.rs:1847-1857`, `env.rs:510-518`, `block_mesh.rs:729-739`, `snappy.rs:1526-1536`, `foam_dict.rs:939-949`. (Standards S-1)
**Evidence:** Tests call `crate::env::discover(&ToolPaths::detect())` and panic manually; several files still claim `fema_testkit::require_tool` "is not implemented yet" (false). README "External binaries" prescribes `require_tool(Tool::OpenFoam)`.
**Direction:** add `fema-testkit` dev-dependency to `fema-cfd`, call `fema_testkit::require_tool(Tool::OpenFoam)` first in every `test-openfoam` test, delete stale notes.

### W9-2. [low] Missing compressible inlet temperature names no case location

**FIXED (wave-9 remediation):** `plan_case` validates compressible inlet `bc[i].temperature` (finite > 0 K) with `loaded.path` + entry path; defensive compressible.rs error names the inlet BC/patch; tests added.
**Location:** `crates/fema-cfd/src/compressible.rs:164-168`. (Standards S-2)
**Evidence:** `InvalidCase("compressible flow requires an inlet temperature ...")` names neither `bc[i].temperature` nor the patch/case path (contracts §17/README Errors).
**Direction:** validate in `plan_case` with `loaded.path` and `bc[i].temperature`; keep generator error as defensive fallback with patch context. Add plan_case test.

### W9-3. [low] Orthotropic elasticity errors lose the material name

**FIXED (wave-9 remediation):** `resolved_d`/`d_of_material` enrich `InvalidMaterial` with the material name; test asserts it.
**Location:** `crates/fema-structural/src/constitutive.rs:296,342` (`resolved_d`/`d_of_material`) + `orthotropic_d` `InvalidMaterial { material: String::new(), .. }` at `:101,118,126,148,171`. (Standards S-3)
**Evidence:** resolved `CFRP` error renders `material '': e1 must be positive...`, contradicting `InvalidMaterial` docs.
**Direction:** enrich/map `InvalidMaterial` errors with `resolved.material.name` in `resolved_d` and `d_of_material`; test message contains the name.

### W9-4. [medium] Analysis panel contradicts `[modal] free_free` schema and cannot edit it

**FIXED (wave-9 remediation):** modal section has a `free_free` checkbox + help text; `set_modal_fields` preserves the schema flag (`set_modal_free_free` additive helper); docs updated; TOML round-trip test covers `true`.
**Location:** `crates/fema-gui/src/panels/analysis.rs:22-28,198,643-679`. (Standards S-4)
**Evidence:** module docs say "`free_free` does not exist in the schema"; `set_modal_fields` hardcodes `free_free: false`; modal grid exposes only modes/shift_hz/tolerance, while schema/contracts now have `free_free: bool`.
**Direction:** add a `free_free` checkbox + help text, update module notes, and round-trip test with `true`.

### W9-5. [medium] Radiation emissivity resolved once from the first face of the whole BC group

**FIXED (wave-9 remediation):** emissivity resolved per radiation triangle from the owning tet's material (explicit `emissivity` still overrides); mixed-material group tests added.
**Location:** `fema-thermal/src/model.rs:205-208,237-238`, `heat_flow.rs:164-168`. (Standards S-5)
**Evidence:** `face_material_emissivity(..., resolved.tris[0])` assumes one material per BC group; contracts §5 says emissivity defaults to *material* ε, and a face group may span materials.
**Direction:** resolve/store emissivity per face/triangle in `ResolvedFaceBc`/`RadFace`/heat-flow entries; test mixed-material group.

### W9-6. [low] Stale claims/comments contradict wave-9 behavior + stale STATUS rows

**FIXED (wave-9 remediation):** all stale comments/UI copy updated (auto-load after solve, fields dispatch, ElasticityTable errors, section picking wired, quality populated); STATUS M1-17/M1-32 rows completed.
**Locations:** `gui/results_view.rs:28-29,411-413` (auto-load after solve deferred, but `jobs.rs:537-549` calls it); `cfd/fields.rs:132-133` (says compressible InvalidPlan while `:145-147` dispatches); `structural/model.rs:166-167` (Unsupported from `ElasticityTable::new`); `gui/app.rs:835` ("M4-08 will wire the section plane"); `gui/state.rs:9` (quality later task); **`docs/STATUS.md:96,111` still `todo` for M1-17/M1-32** despite done implementations/tests. (Standards S-6, Spec P-10)
**Direction:** update comments/UI copy; record full M1-17/M1-32 rows in STATUS.

### W9-7. [low] RBE2 setup errors for empty/degenerate groups omit load location

**FIXED (wave-9 remediation):** all rigid-coupling setup errors carry `load[i]` + group context; Gram/Cholesky degeneracy check added to `add_rbe2_at` before mutating the builder; tests added.
**Location:** `fema-structural/src/model.rs:117-123`, `rbe2.rs:119-126,210-230`. (Standards S-7)
**Evidence:** only `DofConflict` maps to `RbeConflict`; empty-group `InvalidInput` becomes a bare `StructuralError::Fem` with no `load[i]`/group.
**Direction:** wrap all `add_rbe2_at` errors with `load[{load_index}]` and group name; test empty-group error names the load/group.

### W9-8. [low] Duplicated element-material lookup and radiation linearization shapes

**FIXED (wave-9 remediation):** shared `tet_material`/`tet_elasticity` helpers in structural constitutive; shared `linearized_radiation_load` helper in thermal (steady/transient/heat_flow).
**Location:** `structural/{reactions,static_solve,modal,participation,loads}.rs` repeated `material_of_tet`-style match/error; `thermal/{transient,heat_flow}.rs` repeated `J·T − (J·T − r_face)`. (Standards S-8, judgement)
**Direction:** extract small shared helpers in each crate if clean; otherwise document why.

### W9-9. [low] `jobs.rs` tests race thread scheduling

**FIXED (wave-9 remediation):** `#[cfg(test)]` case-keyed worker gate makes immediate-cancel and second-start tests deterministic (worker provably parked before assertions).
**Location:** `fema-gui/src/jobs.rs:687-701,768-786`; `start` spawns worker before returning (`:442-444`). (Standards S-9)
**Evidence:** immediate `cancel()`/second `start` assumes the worker has not completed; a fast worker can defeat the assertions.
**Direction:** deterministic test gate/barrier in the worker (cfg(test)) so cancel/refusal are tested while the worker is provably alive.

### W9-10. [info] Modal shift-retry loop differs from contracts §9.5 text

**FIXED (orchestrator):** contracts §9.5 updated with the up-to-6 negative-shift NotConverged retries and eigen roundoff floor.
**Location:** `fema-structural/src/modal.rs:151-155` (retries up to 6 on `NotConverged` for negative shifts) vs `docs/contracts.md:997-999` (retry once σ×100 then LU fallback). (Standards S-10)
**Direction:** update contracts §9.5 text to the implemented negative-shift retry (recording amendment).

### W9-11. [medium] M2-20 `.dat` fixture is synthetic, not from a real ccx run

**RECORDED / deferred:** fixture provenance and pending real-run confirmation documented in `calculix.rs`; replacing/confirming the fixture with an actual ccx run (and recording the tested ccx version) is carried into the M2-21 gated CI work in wave 10 (ccx unavailable locally).
**Location:** `fema-validation/src/calculix.rs:157-176`, `tests/fixtures/calculix_static.dat`. (Spec P-1)
**Evidence:** task requires "Fixture .dat files (committed, from a real ccx run — one static job)"; fixture is hand-computed/synthetic.
**Direction:** record tested ccx version + explicit fixture provenance in `calculix.rs` docs and defer replacement/confirmation of the fixture to the gated M2-21 cross-check (no ccx locally); keep parser tests honest.

### W9-12. [medium] M4-18 contour colors index non-nodal and unstructured fields incorrectly

**FIXED (wave-9 remediation):** `contour_field_support` rejects unstructured/patch-local skins, Element/Cell fields, and incomplete/out-of-range mappings; selector filters non-contourable fields with inline note; neutral colors on rejection; 4 tests added.
**Location:** `fema-gui/src/panels/results.rs:86-104`, `results_view.rs:306-328`, `fema-cfd/src/results.rs:213-221`. (Spec P-2)
**Evidence:** `node_of_vertex` from unstructured/patch skins are patch-local `0..n_points`, while fields have global Point/Cell data; Element fields (`MATERIAL_ID`, `ELEMENT_QUALITY`) also get indexed as nodal.
**Direction:** contour only nodal fields whose mapping is valid (validate association/location and index bounds; disable/fallback for unstructured until `skin_from_unstructured` maps global nodes); add tests for rejected element/unstructured indexing.

### W9-13. [medium] M5-17 compressible `test-openfoam` smoke test is absent

**FIXED (wave-9 remediation):** gated `compressible_subsonic_steady_runs_end_to_end` added (rhoSimpleFoam, 10 m/s air at 293.15 K, M≈0.03, 5 iterations, plan_case→write_case→run_case); compiles with `test-openfoam` (OpenFOAM absent locally).
**Location:** `fema-cfd/src/compressible.rs` (snapshots/unit only), `run.rs:755-764` (incompressible only). (Spec P-3)
**Evidence:** task requires a gated smoke: small compressible case runs 5 iterations without fatal (subsonic).
**Direction:** add `test-openfoam` gated compressible (rhoSimpleFoam, M≈0.03, iterations=5) assembly+run test asserting parsed iterations/residuals/no fatal; must compile with feature.

### W9-14. [low] M3-09 "first applicable BC per face" rule is incomplete for overlapping BCs

**FIXED (wave-9 remediation):** deterministic first-thermal-BC-per-face ownership (`thermal_face_owners`) shared by resolve/loads/flows; fema-core validation rejects overlapping thermal face BCs at `bc[i].group`; tests added.
**Location:** `fema-thermal/src/model.rs:157-225`, `heat_flow.rs:186-214,283-297`, `fema-core/src/case/validate.rs:529-572`. (Spec P-4)
**Evidence:** overlapping conv/rad and fixed-T BCs are not rejected or deduped; residual assembly includes all conv/rad faces while face integrals use an owner map, breaking double-count balance.
**Direction:** dedupe first-applicable BC per face deterministically in thermal model/heat flows; optionally add M0-07 validation diagnostic for overlapping thermal face BCs (update tests).

### W9-15. [low] M3-07 initial state overwrites prescribed nodes before t=0 snapshot/probes

**FIXED (wave-9 remediation):** t=0 snapshot/probes record uniform `initial_temperature`; Dirichlet imposed immediately afterwards for step 1; test renamed/updated.
**Location:** `fema-thermal/src/transient.rs:775-779`. (Spec P-5)
**Evidence:** task says "Start T₀ = uniform `initial_temperature`"; prescribed DOFs are applied before recording t=0 snapshot/probes, so t=0 is not uniform.
**Direction:** either record t=0 uniformly and impose Dirichlet from step 1, or document the chosen consistent-initial-state deviation in code/STATUS/tests.

### W9-16. [low] M2-04 participation acceptance thresholds diverge from task text

**RESOLVED (documented):** participation module docs + test comments record that 93.3% is the exact 3-mode bar-theory ceiling `8/π²·(1+1/9+1/25)`; lateral acceptance is effective-mass fraction <1e-4 of total mass plus factor ratio <5e-2 (asymmetric Kuhn split), with named constants; STATUS M2-04 row updated.
**Location:** `fema-structural/src/participation.rs:243-291`. (Spec P-6)
**Evidence:** task says ">95% cumulative after 3 modes" and "Γ_y of mode 1 < 1e-3·Γ_x"; test uses first axial-dominated mode, bar-theory 93.3% cumulative (physically correct: 8/π² mode 1), and 5e-2·Γ_x lateral factor plus mass-fraction <1e-4.
**Direction:** record the physical resolution explicitly (93.3% is exact bar-theory ceiling; lateral mass-fraction criterion) and assert the documented intended lateral criterion; note in STATUS.

### W9-17. [low] M2-03 coarse 2-element rod acceptance test missing

**FIXED (wave-9 remediation):** coarse 1×1×2-cell rod test asserts first axial frequency within 10% (12 Kuhn Tet10s; literal 2-tet prismatic rod is geometrically infeasible, documented).
**Location:** `fema-structural/src/modal.rs:389-451`. (Spec P-7)
**Evidence:** task asks 2-Tet10 rod within 10% plus 1×1×4 within 5%; only the 4-cell/5% case exists.
**Direction:** add a 2-element Tet10 rod test within 10% (or document why geometry makes it infeasible with the current testkit mesh).

### W9-18. [low] Internal `location_in_mesh` not checked to be inside the cavity

**FIXED (wave-9 remediation):** `plan_case` internal `location_in_mesh` validated strictly inside the closed part shell via 3 oblique Möller–Trumbore parity rays (bbox rejection, grazing retry, on-surface rejection, documented tolerances); inside/outside/on-surface tests added.
**Location:** `fema-cfd/src/plan.rs:315-340`. (Spec P-8)
**Evidence:** only finiteness + containment in the padded background domain is checked; a point in the solid part is accepted (contract §5: "point inside cavity") and snappy would keep wrong region.
**Direction:** validate against the part volume/cavity if feasible, or explicitly document the v1 limitation (point-in-solid parity check is the natural implementation).

### W9-19. [low] `foamToVTK` last-time-only export not explicitly enforced

**FIXED (wave-9 remediation):** `foamToVTK -ascii -latestTime`; serial/parallel fake-runner expectations updated and transient `-latestTime` test added.
**Location:** `fema-cfd/src/run.rs:227-229`. (Spec P-9)
**Evidence:** bare `foamToVTK -ascii` relies on an unverified default; task says v1 exports last time only (`-latestTime`).
**Direction:** pass `-latestTime` explicitly; update fake-runner expectations and add a transient test.

## Remediation plan (wave 9)

- **fema-cfd** (agent): W9-1 (testkit dev-dep + `require_tool(Tool::OpenFoam)` in all gated tests + stale notes), W9-2 (`plan_case` temp validation w/ path), W9-6 cfd docs, W9-13 compressible gated smoke, W9-18 document/ensure limitation (or parity check if clean), W9-19 `-latestTime` + tests.
- **fema-gui** (agent): W9-4 free_free panel, W9-6 gui docs/copy, W9-9 deterministic job tests (cfg(test) gate), W9-12 contour nodal/unstructured guard + tests.
- **fema-thermal** (agent): W9-5 per-face/triangle emissivity, W9-8 radiation helper, W9-14 first-applicable face BC dedupe (and M0-07 overlap validation if safe), W9-15 initial-state resolution.
- **fema-structural** (agent): W9-3 material name in errors, W9-6 model doc, W9-7 RBE2 error context, W9-8 material helper, W9-16 participation resolution, W9-17 coarse rod test.
- **Direct (orchestrator):** W9-6 STATUS M1-17/M1-32 rows, W9-10 contracts §9.5, W9-11 fixture provenance note (deferred confirmation to M2-21/CI), wave-9 header/docs close-out.

## Remediation outcome (wave 9)

All actionable findings fixed: W9-1–W9-10, W9-12–W9-15, W9-17–W9-19. W9-11 fixture
provenance recorded; replacement/confirmation with a real ccx run deferred to the M2-21
gated CI work (ccx unavailable locally). W9-16 physical resolution documented and
recorded in STATUS. Direct orchestrator edits: contracts §9.5 (W9-10), STATUS rows
(M1-17, M1-32, M2-03, M2-04, M2-20, M3-07, M3-09, M4-15, M4-16, M4-18, M5-17).

Post-remediation gates: `cargo fmt --check` clean; `cargo clippy --workspace
--all-targets -- -D warnings` clean; feature compiles clean for `fema-cfd
--features test-openfoam`, `fema-gui --features test-wgpu`, and `fema-validation
--features test-gmsh,test-calculix`; `cargo test --workspace` 60 suites, 0 failures;
`cargo build -p fema-cli --no-default-features` ok; no `.snap.new`/`pending-snap`.

# Wave 10 re-review (2026-12-18)

**Scope:** All 17 new wave-10 tasks (M2-04 was completed/reviewed in wave 9):
M1-27, M2-21, M2-23, M2-24, M3-11, M3-13, M3-14, M3-15, M3-16, M3-17, M3-20,
M4-11, M4-14, M4-19, M4-20, M4-22, M5-19 + wave-10 additive contracts (§16
JobState/JobEvent/ResidualPoint, VectorSettings/StreamlineSettings, animate_hz,
show_original, streamline_cache; §12.6 skin_from_unstructured note).
**Method:** two parallel review agents (Standards + Spec). Pre-review gates green:
fmt, clippy workspace `-D warnings`, feature clippy (test-openfoam, test-wgpu,
test-gmsh+test-calculix+test-elmer compile), 69 test suites 0 failures, CLI
`--no-default-features`. gmsh/ccx/Elmer/OpenFOAM/wgpu absent locally.

## Summary

- **Findings: 2 high, 5 medium, 9 low, 3 informational.**
- M1-27/M3-11 packaging, M3-13..17 benchmarks, M2-24, M4-19/20 helpers and most
  M5-19 CFD result plumbing verified correct.
- High: new property panels unreachable in the GUI; RBE3 distributing degeneracy
  test dimensionally wrong (drove an enlarged M2-23 geometry to hide it).

## Verified correct (highlights)

| Area | Check |
|---|---|
| M1-27 `structural/results.rs` | §12.2 field names/locations/comps, tensor-shear halving, SF per adjacent yield material, no-yield omission, extrema/reactions/remote points/mass/MeshStats, optional quality |
| M3-11 `thermal/results.rs` | steady/transient step ids/labels/times, TEMPERATURE/HEAT_FLUX fields, probes summary-only, PVD timestep attrs, summary JSON schema, 1e-12 round-trip |
| M3-13/14/15 | slab linear/quadratic flux constancy, fin 1D solution/tolerances/energy, lumped Bi/τ/exponential/CN-BE sanity; documented deviations sound |
| M3-16/17 | depth 6.5√(αt) justification, erf profiles/back-face/energy integral, radiation-only/mixed/ε=0 balances and Newton counts |
| M2-24 | TOML orientation round-trip, 30° isotropic-equivalence 4.55e-12, E1-along-z axial 0.03% + convergence |
| M4-19/M4-20 | deformed_positions phase/auto-scale 5·diag/max, animation repaint stop, glyph stride cap/head plane/coloring; GPU unrun |
| M4-22 seeding | deterministic area-weighted face-group seeds on faces, typed/plane modes, scalar coloring, cache keying |
| M5-19 helpers | `skin_from_unstructured` fan triangulation/tri_face/NO_PARENT_TET, coordinate remap for CFD Point fields, Point-vs-Cell contour guard, patch colors, residual cap 2000/log streaming, summary cards/y+ table |
| Tool gating | gated tests use `require_tool` + ignore features except W10-3; no `.snap.new` |

## Findings

### W10-1. [high] Wave-10 GUI property panels are never mounted in the app

**FIXED (wave-10 remediation Round A):** `panels::properties` dispatches a mounted resizable property panel from `tree_selection` (Group/None→Groups, Mesh→Mesh, Analysis→Analysis + CFD panel for Cfd kinds, etc.); tree Groups header opens Groups; headless reachability test added.
**Location:** `fema-gui/src/app.rs:416-444`, `panels/{groups.rs:285, mesh.rs:318, cfd.rs:397}`, `panels/tree.rs:440-466,569-581`. (Standards S10-1, Spec P10-2)
**Evidence:** `app.rs` mounts only tree/validation/section/log; `groups::show`, `mesh::show`, `cfd::show` have no production caller. Tree Groups has only auto-named add/delete/select (no rename/prompt/volume-add); tree Mesh is a single row (no settings/run); CFD panel unreachable. Users cannot reach M4-11/M4-14/M5-19 flows; tests only cover pure helpers.
**Direction:** add a `tree_selection`-driven property-panel host (or per-section panel area) calling the panels in `app.rs`, update tree sections to open them, and add a headless test proving reachability/wiring.

### W10-2. [high] RBE3 distributing degeneracy test has wrong dimensions; M2-23 geometry enlarged to evade it

**FIXED (wave-10 remediation):** RBE3 inertia check is now the scale-free eigenvalue ratio `λ_min(J) < 1e-12·λ_max(J)` (both det-based variants fail for planar slivers); regression test 0.02 m square face accepted + real sliver rejection; fixed loads.rs test helper that accidentally used implicit `all` group; M2-23 restored to testkit 0.2×0.02×0.02 m with unchanged errors (−1.27%/−1.30%, mutual 0.03%, convergence 2.378→1.274→0.903%).
**Location:** `fema-structural/src/rbe3.rs:60-62,147`; `fema-validation/tests/remote_moment_benchmark.rs:3,54-58`; `docs/STATUS.md` wave-10 note. (Spec P10-1)
**Evidence:** `det J < 1e-12·A³` compares L¹² against L⁶: for square side a, `det J ≈ a¹²/864`, so any a < 0.0308 m is rejected regardless of shape. M2-23 used 0.5×0.05×0.05 m instead of the testkit 0.02 m face to work around it.
**Direction:** make criterion dimensionless (`det J < 1e-12·A⁶` or normalized J/A²), update sliver test, restore/test the normal 0.02 m-scale cantilever in M2-23.

### W10-3. [medium] Elmer radiation test unconditionally ignored + duplicate import

**RESOLVED per task M3-20:** task explicitly permits ignoring the fragile radiation cross-check with a comment + transient fallback; ignore reason now states M3-20 optional/opt-in (`--ignored`), duplicate `solve_steady` import removed, module docs updated. Active lumped transient fallback covers case 4.
**Location:** `fema-validation/tests/elmer_crosscheck.rs:458-461`. (Standards S10-2)
**Evidence:** `radiating_block_matches_elmer` has unconditional `#[ignore]`, so `--features test-elmer` still silently skips; duplicate `use fema_thermal::solve_steady;`.
**Direction:** task M3-20 explicitly permits marking the fragile radiation case ignored with comment + transient fallback; keep that documented resolution but remove duplicate import and make the ignore reason explicit (opt-in), or wire opt-in feature/env if clean.

### W10-4. [medium] Stale vector/streamline overlays and un-cleared streamline cache

**FIXED (wave-10 remediation Round A):** overlay and streamline cache keys include result-set/skin Arc identity + dir/step/settings; `select_step`/`select_field` clear `streamline_cache`; reload/step/field invalidation + overlay re-upload tests added.
**Location:** `fema-gui/src/app.rs:622-668`, `render/mod.rs:449-465`, `results_view.rs:296-326`, `streamlines_view.rs:420-453`. (Standards S10-3)
**Evidence:** `overlay_key` hashes only results.dir/step/settings, not result/skin identity; re-running into same results dir reuses cached GPU overlay `(key, has_overlay)`. `select_step`/`select_field` never clear `streamline_cache` despite contract §16 "cleared on result/settings change".
**Direction:** include result/skin identity (Arc pointer or content hash) in overlay key (or invalidate on load_results), clear streamlines cache on load_results/step/field changes; add tests.

### W10-5. [medium] Groups panel discards errors; volume-group menu collision is case-sensitive

**FIXED (wave-10 remediation Round A):** groups panel surfaces quick-add/volume-add errors in inline error slots; `volume_group_name` uses case-insensitive uniqueness via `next_group_name`; collision/error-slot tests added.
**Location:** `fema-gui/src/panels/groups.rs:334-341,463-474`. (Standards S10-4)
**Evidence:** `let _ = err`, `let _ = add_volume_group(...)`; volume menu checks `groups.contains_key(&base)` case-sensitively while `validate_group_name` is case-insensitive, so existing `Volume1` silently blocks `volume 1`.
**Direction:** surface errors in existing `error_id` slot, use case-insensitive reservation/`next_group_name`; tests.

### W10-6. [medium] CFD field selector excludes Cell and patch-only fields

**FIXED (wave-10 remediation Round B):** selector exposes volume Cell and patch-only fields (canonical names aggregated across patches); contour sampling uses spatial-grid nearest-cell-centre for volume Cell fields and patch-local point/cell mapping for patch fields; Element/unmatched (`u32::MAX`) rejected; Cell/patch selector+contour tests added.
**Location:** `fema-gui/src/results_view.rs:193-205,553-554`, `panels/results.rs:177-184`, `fema-cfd/src/results.rs:213-220,358-370`. (Spec P10-3)
**Evidence:** volume Cell fields (p, turbulence scalars) and patch-only fields (yPlus, wallShearStress in patch point/cell_fields) are rejected/never enter the selector; tests only check unfiltered `field_list` and expect Cell p excluded from contour list.
**Direction:** expose CFD names incl. Cell/patch-only fields in selector; implement sampling/coloring for Cell fields and patch fields (cell-centre/patch-local lookup) or narrow contract explicitly; test real selector list with Cell + patch field.

### W10-7. [medium] Streamline scalar coloring accepts Cell fields and misindexes them

**FIXED (wave-10 remediation Round B):** streamline scalar selection validates 1 component + location/entity count (Tet10 Node, unstructured Point/Cell); Cell pressure sampled by nearest cell centre via shared helper; wrong-count/Cell-pressure tests added.
**Location:** `fema-gui/src/streamlines_view.rs:505-521,526-590`. (Spec P10-4)
**Evidence:** `active_scalar_field` accepts any 1-component field named `p` without Location/entity count; `resample_scalar` indexes field.data by volume point index, wrong for Cell pressure/overrides.
**Direction:** require Node/Point with matching entity count or implement proper cell sampling; test Cell-located pressure rejection/handling.

### W10-8. [low] Closed streamlines render with an open gap

**FIXED (wave-10 remediation Round B):** `streamlines_to_lines` appends the last→first closing segment when `Streamline::closed`; parallel colors/vertices maintained; test added.
**Location:** `fema-gui/src/streamlines_view.rs:384-408`; `fema-post/src/streamlines.rs:575-585`. (Spec P10-5)
**Evidence:** `Streamline::closed` ignored by `streamlines_to_lines`; integrator doesn't append seed, so closed loop misses last→first segment.
**Direction:** append closing segment when `closed`; test.

### W10-9. [low] `skin_from_unstructured` node mapping vs contract; silent polygon offset clamping

**FIXED (wave-10 remediation):** fema-post `skin_from_unstructured` validates offsets/arity strictly and warns/skips malformed cells; new exported `remap_skin_to_internal_points(skin, internal)` does exact match then spatial-hash-grid nearest (unmatched `u32::MAX` + warn); GUI replaces local remap, public scene/face-skin helpers return remapped ids (`scene_base_from_unstructured_with_internal`), glyphs guard unmatched; contracts §12.6 updated; tests added.
**Location:** `fema-post/src/viz/skin.rs:212-234,232-235,250-256,286-288`, `docs/contracts.md:1304`, `fema-gui/src/{results_view.rs:101-102,363, scene.rs:160-173, streamlines_view.rs:127-132}`. (Spec P10-6, Standards S10-8)
**Evidence:** `node_of_vertex` is skin-local identity while contract comment says "mapped to global point ids for CFD field lookup" (remap lives only in GUI); malformed polygon `end` silently clamped instead of warn/skip.
**Direction:** move/export remap helper in fema-post used by all consumers (or correct contract/docs), and reject/skip out-of-range polygon offsets with warning; tests with patch point order ≠ volume ids and malformed offsets.

### W10-10. [low] Mesh panel refine-entry docs vs behavior and non-positive sizes

**FIXED (wave-10 remediation Round A):** `add_refine_entry` docs match auto-creation of `[mesh]`; non-positive/non-finite sizes rejected consistently in add/set; tests added.
**Location:** `fema-gui/src/panels/mesh.rs:96-118,205`. (Standards S10-5)
**Evidence:** `add_refine_entry` docs claim error when no `[mesh]` table but it auto-creates (via ensure_mesh_spec); only rejects non-finite size while `refine_warnings` expects positive.
**Direction:** align docs/behavior and reject non-positive sizes consistently; test.

### W10-11. [low] `fema-testkit` is a normal dependency of fema-validation

**FIXED (wave-10 remediation):** `fema-testkit` moved to `[dev-dependencies]` of fema-validation (all src uses already cfg(test)).
**Location:** `fema-validation/Cargo.toml:14`. (Standards S10-6)
**Evidence:** testkit used only in `#[cfg(test)]` modules + integration tests; should be dev-dependency per W9-1/D7 convention.
**Direction:** move to `[dev-dependencies]`; verify builds/tests.

### W10-12. [low] `transient_result_set` silently truncates mismatched histories and fabricates probes

**FIXED (wave-10 remediation):** `transient_result_set` validates snapshots/snapshot_times, probe_values vs case.probes and per-probe history lengths with `ThermalError::LengthMismatch` (no truncation/fabricated probes); mismatch tests added.
**Location:** `fema-thermal/src/results.rs:157-190`. (Standards S10-7)
**Evidence:** `n_steps = min(...)` zips truncated snapshot/probe times; extra probe_values fabricate `probe_{index}` at `[0,0,0]` instead of `ThermalError::LengthMismatch`.
**Direction:** validate snapshot/time/probe lengths explicitly with `LengthMismatch`; tests.

### W10-13. [low] Duplicated helpers / speculative API in glyphs, streamlines, validation tests

**FIXED (wave-10 remediation):** glyphs/streamlines use `fema_core::math`; shared `colormap_label`/`colormap_tag` and field fallback helpers; unused public `vector_between` removed and debug helpers `#[cfg(test)]` private; validation tests share `tests/common/mod.rs` helpers.
**Location:** `fema-gui/src/{glyphs.rs:244-272,423-443, unused vector_between/debug_basis/triple_product, streamlines_view.rs:293-300,474-502,965-972, panels/results.rs:825-832}`, `fema-validation/tests/{calculix_crosscheck.rs:148-175, calculix_ccx.rs:197-224, elmer_crosscheck.rs:108-115}`. (Standards S10-9)
**Evidence:** local add/sub/norm reimplement fema_core::math; four colormap label switches; duplicated test helpers; `#[doc(hidden)] pub fn vector_between` and test-only debug fns public.
**Direction:** use fema_core::math, add shared Colormap label helper, `#[cfg(test)]`/remove unused pub helpers, factor validation fixtures where clean.

### W10-14. [low] Corrupted-SIF test accepts any Process error without diagnostic check

**FIXED (wave-10 remediation):** corrupted-SIF test requires parsed `ElmerError::Log` ERROR lines or exit-code Process failure whose diagnostic identifies NotASolver/unknown procedure/loader error.
**Location:** `fema-validation/tests/elmer_crosscheck.rs:508-533`. (Spec P10-7)
**Evidence:** accepts `ElmerError::Log | ElmerError::Process` and only checks non-empty Display; `Process` could be unrelated spawn failure.
**Direction:** assert Elmer `Log` with unknown-procedure diagnostic (or Process message containing NotASolver); test.

### W10-15. [low] CalculiX GP→corner mapping assumption unverified/documented

**FIXED (documented):** ccx GP 1..4→corner 0..3 extrapolation assumption and source basis documented in calculix_crosscheck.rs; first-real-ccx CI check plan + pending ccx-version/GP-order/fixture confirmation recorded in calculix.rs `# ccx version` docs.
**Location:** `fema-validation/tests/calculix_crosscheck.rs:203-258`. (Spec P10-8)
**Evidence:** `ccx_nodal_von_mises` assumes stress GP 1..4 map to local corners 0..3 for extrapolation without ccx-source verification; only synthetic fixture exists.
**Direction:** document the assumption/source and add a first-real-ccx-run check note (record ccx version) for M2-25/CI; verify mapping from ccx docs or coordinates when ccx available.

### W10-16. [low] CFD GUI job blocked on M5-18 stub; residual time dropped

**FIXED (time) + documented dependency:** residual `time` now preserved `ProgressEvent::Residuals`→`JobEvent::Residuals`→`ResidualPoint.time`→`residual_history_with_time`/`residual_records` with EventSink test; M5-18 pipeline CFD stage (wave 14) blocker documented in CFD panel/start_cfd_job/manual checklist and visible run-section notice (`CFD_PIPELINE_BLOCKED_ON_M5_18`).
**Location:** `fema-pipeline/src/cfd.rs:1`, `stages.rs:279-292`, `fema-gui/src/jobs.rs` EventSink Residuals mapping. (Spec P10-9)
**Evidence:** start_cfd_job uses JobKind::Solve → pipeline CFD arm returns "not implemented yet" until M5-18; ProgressEvent::Residuals `time` is discarded (always None).
**Direction:** carry `time` through `JobEvent::Residuals`/ResidualPoint; document M5-19 end-to-end integration blocked on M5-18 (wave 14) in code/STATUS.

### W10-17. [info] CFD panel runs validation/plan_case every frame; remap fallback O(N×M)

**FIXED (wave-10 remediation Round A/B):** CFD panel validation/plan_case cached by case content/scene_version/geometry identities with explicit Refresh; remap fallback spatial-hashed (`fema_post::remap_skin_to_internal_points`), contour/streamline cell sampling uses spatial grids; tests added.
**Location:** `fema-gui/src/panels/cfd.rs:478,495`, `results_view.rs:363-415`. (Standards S10-10)
**Direction:** cache validation/plan_case by document revision/scene_version and use a spatial hash/grid for remap fallback.

### W10-18. [info] Stale GUI docs after M5-19

**FIXED (wave-10 remediation Round A):** stale analysis CFD-wiring and results_view unstructured-contour comments updated.
**Location:** `fema-gui/src/panels/analysis.rs:63-65` ("CFD run wiring lands in M5-19"), `results_view.rs:186-191` (unstructured skins excluded). (Standards S10-11)
**Direction:** update comments to current behavior.

### W10-19. [info] Unverified local tool items recorded

**RECORDED (info):** absent gmsh/ccx/Elmer/OpenFOAM/wgpu items remain explicitly recorded in STATUS/module docs; feature compiles verified, runs pending CI.
GPU overlays (M4-19/20/22, test-wgpu), OpenFOAM smoke (M5-15/17/19 integration), gmsh/ccx/Elmer gated runs remain CI/tool-dependent; STATUS/docs explicit. No action beyond W10-3/W10-14/W10-15 notes.

## Remediation plan (wave 10)

- **fema-structural + fema-validation** (agent): W10-2 (dimensionless RBE3 degeneracy + restore normal M2-23 geometry), W10-3, W10-11, W10-14, W10-15.
- **fema-thermal** (agent): W10-12.
- **fema-post** (agent): W10-9 post-side strict offsets + remap API/contract docs.
- **fema-gui** (two sequential agents): Round A W10-1 (mount panels + reachability test), W10-4, W10-5, W10-10, W10-13, W10-17, W10-18; Round B W10-6, W10-7, W10-8, W10-9 GUI adoption, W10-16 residual time.
- **Direct (orchestrator):** STATUS/contract note updates, W10-19 record, W10-3 resolution documented.

## Remediation outcome (wave 10)

All actionable findings fixed: W10-1–W10-18. W10-3 resolved per task M3-20's explicit
radiation-ignore allowance (opt-in documented); W10-15 documented GP assumption + CI
confirmation plan; W10-16 residual time fixed and M5-18 blocker recorded; W10-19 info.
Direct orchestrator edits: contracts §12.6 (`skin_from_unstructured` strict/remap helper
docs), STATUS wave-10/row updates.

Post-remediation gates: `cargo fmt --check` clean; `cargo clippy --workspace
--all-targets -- -D warnings` clean; feature clippy clean for fema-cfd `test-openfoam`,
fema-gui `test-wgpu`, fema-validation `test-gmsh,test-calculix,test-elmer`; `cargo test
--workspace` 69 suites, 0 failures; `cargo build -p fema-cli --no-default-features` ok;
no `.snap.new`/`pending-snap`.

# Wave 11 re-review (2026-12-19)

**Scope:** Wave 11 tasks M1-29, M2-05, M2-22, M4-13 + additive `MODE_SHAPE_MAG`
name in fema-post. **Method:** two parallel review agents (Standards + Spec).
Pre-review gates green: fmt, clippy workspace `-D warnings`, feature compiles
(test-openfoam/test-wgpu/test-gmsh,test-calculix,test-elmer), 72 test suites
0 failures, CLI `--no-default-features`.

## Summary

- **Findings: 0 high, 2 medium, 6 low, 1 informational.**
- M1-29 solve/post/write pipeline happy path, M2-05 packaging/VTU, M2-22 physics
  references/convergence, and M4-13 union panel coverage verified correct.
- Medium: `StopAfter::Solve` ignored once an analysis arm exists; `modal_result_set`
  embeds zeroed `SolveStats` with no validation and deep-clones the mesh.

## Verified correct (highlights)

| Area | Check |
|---|---|
| M1-29 pipeline | end-to-end no-gmsh uniaxial bar 5e-7 m, manifest/static.vtu, vtk=false, gravity reactions = −weight, stage order Assemble/Solve/PostProcess/WriteResults, Arc<Mesh> reuse |
| M2-05 packaging | mode_001 ids, em-dash labels one decimal/scientific >1e4, rigid suffix, MODE_SHAPE/MODE_SHAPE_MAG shapes, max-magnitude normalization, zero-safe, participation summary-only, serde round-trip, per-mode VTUs |
| M2-22 benchmarks | free-free 6 rigid modes first; cantilever β2=4.6941 resolution physically right (task literal typo), f1/f2 1.47%/1.33%; SS plate recipe documented (mid-plane perimeter z-pin + 3 corner in-plane constraints), flexural f1 0.65%; orthogonality 4e-16; release gating |
| M4-13 panel | all 13 BcSpec + 6 LoadSpec variants editable, filtered menus, group prefill, validation filtering, wrong-physics greyed, 8 snapshots clean |
| Storage/docs | snapshot hygiene, no `.snap.new`, additive names documented in STATUS |

## Findings

### W11-1. [medium] `StopAfter::Solve` silently ignored for implemented analyses

**FIXED (wave-11 remediation):** `stop_after` threaded through `dispatch`/`structural_arm`/`run_structural_static`; `StopAfter::Solve` returns after `solve_static` with `summary: None` and skips PostProcess/WriteResults/fields/manifest/VTK; test asserts stage sequence LoadCase/Mesh/Assemble/Solve and no result artifacts.
**Location:** `fema-pipeline/src/stages.rs:179-219`, `src/structural.rs:30-79`, `src/options.rs:12`. (Standards S11-1, Spec P11-1)
**Evidence:** `StopAfter::Solve` is documented "Load case + mesh + analysis solve, without post-processing", but dispatch only branches on `Mesh`; `run_structural_static` always does PostProcess/WriteResults/VTK. No test covers `Solve`.
**Direction:** thread `stop_after` into dispatch/analysis; for `Solve` return after `solve_static` without recovery/reactions/packaging/writes; test no summary/vtk and only Assemble/Solve timings.

### W11-2. [medium] `modal_result_set` embeds zero `SolveStats`, lacks validation, deep-clones mesh

**FIXED (wave-11 remediation):** `modal_result_set(input, sol, mesh: Arc<Mesh>, mesh_stats, solve) -> Result<ResultSet, StructuralError>` and `modal_summary(...) -> Result<ModalSummary, StructuralError>` now share the Arc (no deep clone), embed real MeshStats/SolveStats (no default-stats path), and validate all parallel vector lengths, per-mode node counts, input/mesh/stats counts with clear errors; mismatch/Arc-sharing/real-stats tests added.
**Location:** `fema-structural/src/results.rs:306-375`; `tests/modal_results.rs`. (Standards S11-2/S11-4/S11-5, Spec P11-4)
**Evidence:** `modal_result_set` has no stats arg and embeds `SolveStats::default()` (zeros); use of `unwrap_or(false)`/`unwrap_or(&[])`/`unwrap_or_default()` silently tolerates mismatched rigid/mode/participation lengths; `Arc::new(input.mesh.clone())` deep-clones mesh unlike `static_result_set` accepting `Arc<Mesh>`.
**Direction:** replace default-stats path with a checked API taking `Arc<Mesh>`, `&MeshStats`, `&SolveStats` and returning `Result<..., StructuralError>` with explicit length/node-count validation; keep `modal_summary` consistent; update tests (and future M2-18 callers).

### W11-3. [low] `MODE_SHAPE_MAG` missing from contracts §12.2

**FIXED (orchestrator):** contracts §12.2 gained the `MODE_SHAPE_MAG = "mode_shape_mag"` row (Node, 1, display-normalized, wave-11 additive).
**Location:** `fema-post/src/names.rs:24-28`, `lib.rs:30-35`, `docs/contracts.md` §12.2. (Standards S11-3, Spec P11-5)
**Direction:** add `MODE_SHAPE_MAG = "mode_shape_mag"` (Node,1, display-normalized) to contracts §12.2 table.

### W11-4. [low] Modal benchmark "vertical kinetic-energy fraction" is actually L2 displacement ratio

**FIXED (wave-11 remediation):** plate flexural selector now computes true M-weighted vertical KE fraction `u_zᵀ M u_z / uᵀ M u` with `mass_inner_product`/`element_mass`; docs updated; debug/release modal benchmark tests pass unchanged.
**Location:** `fema-validation/tests/modal_benchmarks.rs:272-286`. (Standards S11-6)
**Evidence:** doc claims KE fraction `u_zᵀ M u_z / uᵀ M u` but code computes `sum(u_z²)/sum(|u|²)`.
**Direction:** use `mass_inner_product` with z-only vector for a true M-weighted fraction, or rename/document as L2 proxy.

### W11-5. [low] `VolumeHeat` group targeting not entity-aware

**FIXED (wave-11 remediation):** group targeting is entity-aware (face groups = non-empty faces, volume groups = non-empty volumes, mixed both; implicit all volume); group dropdowns filter by required kind; `VolumeHeat` type-switch/add picks first volume group or warns inline; add-from-selection hidden/rejected for VolumeHeat; tests added; snapshots unchanged.
**Location:** `fema-gui/src/panels/bcs_loads.rs:509-519,639-651,754-770,1587-1605`. (Spec P11-2)
**Evidence:** switching Force→VolumeHeat keeps a face group; group dropdown lists all groups; add-from-selection creates/assigns a face group for VolumeHeat; validation only checks group existence.
**Direction:** require/filter volume groups for VolumeHeat, pick first volume group on type switch, hide/disable face-selection prefill for volume-targeted entries; tests.

### W11-6. [low] Vector editors omit visible unit suffixes

**FIXED (wave-11 remediation):** vector rows show visible unit suffixes (`m/s`, `N`, `m/s²`); UI text test verifies labels.
**Location:** `fema-gui/src/panels/bcs_loads.rs:1753-1759,1831-1837,1866-1872,1887-1893,1969-1973`. (Spec P11-3)
**Evidence:** `velocity_row` hardcodes `""` suffix, so velocity/force/gravity DragValues show no visible units (only hover), unlike scalar/remote rows.
**Direction:** add unit parameter and pass `m/s`, `N`, `m/s²`; test/verify labels.

### W11-7. [low] Wrong-physics note for CFD loads offers impossible type pick

**FIXED (wave-11 remediation):** wrong-physics note takes available alternatives; CFD loads say delete (no CFD [[load]] entries) instead of impossible type pick; tests added.
**Location:** `fema-gui/src/panels/bcs_loads.rs:1652-1665,1555-1563`. (Standards S11-7)
**Evidence:** note always says "Pick a {physics} type below or delete it", but CFD has no load types and dropdown is hidden.
**Direction:** pass available alternatives; for CFD loads show "Delete this load; CFD analyses have no [[load]] entries" style message; test.

### W11-8. [low] Duplicated BC/load panel widget/editor/filter code

**FIXED (wave-11 remediation):** new crate-private `panels/common.rs` with shared path-filter helpers, small widgets (`diagnostic_line`, `inline_error`, `combo`, `drag`, `drag_vec3`, `optional_drag`) and headless test helpers used by bcs_loads/materials/analysis/properties; bcs_loads shares list-row/entry diagnostics; type-specific editors kept separate; UI/snapshots unchanged.
**Location:** `fema-gui/src/panels/bcs_loads.rs:1078-1164 vs 1229-1313,1424-1528 vs 1531-1648,2024-2121`. (Standards S11-8, judgement)
**Evidence:** copy-paired BC/load list rows/editors/diagnostics; local `diagnostic_line`/`combo`/`drag_vec3`/`optional_drag`/`collect_texts`/`render_texts` duplicate helpers in materials/analysis/properties.
**Direction:** consolidate path-filter helpers and shared widget helpers where clean; otherwise document reason; keep snapshots stable.

### W11-9. [info] `group_from_selection` can leave validation stale

**FIXED (wave-11 remediation):** `group_from_selection` refreshes validation after creating a group; stale-validation regression test added.
**Location:** `fema-gui/src/panels/bcs_loads.rs:530-544`. (Standards S11-9)
**Evidence:** public helper can create a group (dirty + scene bump) without calling `refresh_validation`, though internal callers refresh after.
**Direction:** call refresh in helper or make mutating inner path private and refresh at public entry points.

## Remediation plan (wave 11)

- **fema-pipeline** (agent): W11-1.
- **fema-structural** (agent): W11-2 (checked modal_result_set API with Arc<Mesh>/MeshStats/SolveStats, validation, tests).
- **fema-validation** (agent): W11-4 (true M-weighted vertical KE fraction or doc fix).
- **fema-gui** (agent): W11-5, W11-6, W11-7, W11-8 (cleanup), W11-9.
- **Direct (orchestrator):** W11-3 contracts §12.2 update + STATUS wave-11 remediation notes.

## Remediation outcome (wave 11)

All 9 findings fixed: W11-1–W11-9. Direct orchestrator edit: contracts §12.2
MODE_SHAPE_MAG. Post-remediation gates: fmt clean; clippy workspace `-D warnings`
clean; feature clippy compile clean (test-openfoam, test-wgpu, test-gmsh+test-calculix+
test-elmer); `cargo test --workspace` 72 suites 0 failures; CLI `--no-default-features`
build ok; no `.snap.new`/`pending-snap`.

# Wave 12 re-review (2026-12-19)

**Scope:** Wave-12 tasks M1-31 (CLI `fema mesh`/`fema run`) and M2-18 (pipeline modal,
orthotropic & remote loads) + modal early validation (fema-core). **Method:** two
parallel review agents (Standards + Spec). Pre-review gates: fmt, clippy workspace
`-D warnings`, feature compiles, 74 test suites 0 failures, CLI `--no-default-features`.

## Summary

- **Findings: 0 high, 2 medium, 9 low.**
- CLI summary/quality printing, exit mapping, modal pipeline flow/VTUs/summary,
  early modal validation, StopAfter::Solve, rod <5% check, orthotropic+remote run
  verified correct.
- Medium: `--config` ignored by `run`/`mesh`; modal `SolveStats` rebuilt by a second
  `build_model` + progress interception with `factor_s=0`.

## Verified correct (highlights)

| Area | Check |
|---|---|
| M1-31 CLI | all Summary variants printed (mm/MPa/SF PASS/FAIL/reactions, modal Hz+fractions, thermal K/°C/flows/probes, CFD iters/forces/Cd/Cl/Δp/y+); quality report Elements/histogram/warnings; --threads/--results-dir/--no-report parse; PipelineError exit map 2/3/130/1; FAIL returns 0; assert_cmd PASS/mesh tests |
| M2-18 pipeline | solve_modal → checked modal_result_set (Arc share, real MeshStats) → fields/summary/manifest + vtk/mode_XXX.vtu (+ modal.pvd via M1-19 multi-step writer), [output].vtk respected; StopAfter::Solve skip; stage ordering |
| M2-18 tests | fixed-base 6 modes ascending positive + VTUs/manifest; M2-03 1×1×4 rod axial <5% via participation; static orthotropic+rigid remote summary.json remote_points |
| Validation | modal.modes=0 and non-positive/non-finite shift_hz rejected at modal.modes/modal.shift_hz before results dir creation; tests added |
| Conventions | no unwrap/expect in new library paths; tracing default warn; snapshots clean |

## Findings

### W12-1. [medium] `--config DIR` ignored by `fema run`/`fema mesh`

**FIXED (wave-12 remediation):** additive `RunOptions.config_dir: Option<PathBuf>` (pipeline loads `<DIR>/fema/materials.toml` over builtins via `MaterialLibrary::load_user`, None = default `load_default`); CLI threads global `--config DIR` into run+mesh via shared pure `run_options`; pipeline test + `cli_run` run/mesh config-dir tests (custom-steel library reference; without config exits 2); stale comments removed.
**Location:** `fema-cli/src/main.rs:59-76`, `commands/{run,mesh}.rs`, `fema-pipeline/src/stages.rs:239-251`; stale comments at `stages.rs:8-9,238`. (Standards S12-1)
**Evidence:** global `--config DIR` documented for user materials is honored by check/materials but run/mesh never pass it; pipeline always `MaterialLibrary::load_default()`. `fema --config DIR check` can pass while run fails unknown material.
**Direction:** thread config dir into pipeline run (additive `RunOptions` field or library override), use `MaterialLibrary::load_user` honoring dir, add CLI test mirroring check's config-dir test, remove stale comments.

### W12-2. [medium] Modal `SolveStats` reconstructed by double model build + timing interception; factor_s=0

**FIXED (wave-12 remediation):** additive `fema_structural::solve_modal_with_stats(input, ctx) -> Result<(ModalSolution, SolveStats), StructuralError>` (single model build; Assemble covers build+density+K/M matching solve_static scope; Solve covers Lanczos including eigen factorization/retries with `factor_s=0.0` documented; `solve_modal` delegates). Pipeline calls it directly (removed second `build_model`, `ModalStageTiming` interception/duplicate aggregation, poison fallback); tests require measured nonzero assemble_s/solve_s and factor_s==0; contracts §10/§12.3/§15 updated.
**Location:** `fema-pipeline/src/structural.rs:149-199,232-275`, `stages.rs:328-358`; `modal.rs:141-222`; tests. (Standards S12-2, Spec P12-1/P12-2)
**Evidence:** `solve_modal` builds the model; pipeline wraps progress in `ModalStageTiming` then calls `build_model` a second time solely for n_dofs/n_eq/nnz, repeats free_free interpretation, sets `factor_s: 0.0` while factorization is inside `solve_s`, and duplicates StageTimingSink aggregation with silent poison fallback. `assemble_s` scope differs from solve_static; tests only check >=0 so zeroed timings pass.
**Direction:** add additive modal-solve API returning real `SolveStats` from the single model build (e.g. `solve_modal_with_stats`), consolidate timing capture, align assemble_s scope with static and document factor_s fold in contracts §10/§12.3 if eigen factorization timing is not split, assert measured nonzero assemble_s/solve_s in pipeline tests.

### W12-3. [low] Modal participation/post-solve work outside any ctx stage and cancellation check

**FIXED (wave-12 remediation):** post-solve mode expansion/frequencies/rigidity/participation run inside a reported `Solve` stage with `"participation"` progress and `ctx.check()` polling between modes and within the participation element/mode loops (`participation_with_cancel`); structural test verifies stages/stats/cancellation hooks.
**Location:** `fema-structural/src/modal.rs:141-222`; pipeline cannot cover. (Spec P12-1)
**Evidence:** only shift_invert_lanczos wrapped in Stage::Solve; residuals/mode expansion/total_mass/participation run after StageFinished with no progress event or ctx.check.
**Direction:** report post-solve/participation under a ctx stage/progress event and poll ctx.check inside participation loop / between modes.

### W12-4. [low] `vtk/modal.pvd` and manifest inclusion undocumented in contracts §12.4

**FIXED (orchestrator):** contracts §12.4 documents `modal.pvd`/`thermal.pvd` multi-step PVD files and that `manifest.vtk_files` includes PVD paths alongside VTUs.
**Location:** `fema-pipeline/src/structural.rs:212-228`, `fema-post/src/vtu.rs:234-238`, `docs/contracts.md` §12.4. (Spec P12-3)
**Direction:** document modal.pvd in §12.4 and clarify manifest.vtk_files includes PVD entries (M1-19 multi-step behavior).

### W12-5. [low] CLI acceptance missing FAIL exit 0 case and option effect assertions

**FIXED (wave-12 remediation):** added `run_failing_safety_factor_verdict_exits_zero` (exit 0 + FAIL summary), pure `run_options` forwarding unit tests (threads/results_dir/report/no-report/config_dir/stop_after), renamed `run_honours_results_dir` with M2-17 note for `--no-report` effect.
**Location:** `fema-cli/tests/cli_run.rs:90-184`, `commands/run.rs:421-431`. (Spec P12-4)
**Evidence:** FAIL verdict exit 0 only unit-tested; test named results_dir_threads_no_report doesn't assert threads/no-report effects.
**Direction:** add assert_cmd FAIL-verdict case exit 0 + "FAIL"; assert RunArgs→RunOptions forwarding (threads/results-dir/no-report) with note that --no-report effect lands with M2-17.

### W12-6. [low] Orthotropic orientation not proven effective in pipeline test; no modal vtk=false test

**FIXED (wave-12 remediation):** orthotropic pipeline test now compares rotated vs identity orientation asserting >1% response difference; added `modal_vtk_output_is_skipped_when_disabled` (no mode VTUs/PVD, empty vtk_files, summary/manifest still written).
**Location:** `fema-pipeline/tests/pipeline_structural_modal.rs:503-547,140-267`. (Spec P12-5)
**Evidence:** test would pass if 30° orientation were ignored; no modal test disabling [output].vtk.
**Direction:** add orientation-on/off (or isotropic control vs rotated orthotropic) difference/assertion and modal vtk=false test (no mode_*.vtu/modal.pvd, empty vtk_files).

### W12-7. [low] Reaction moments printed without reference point

**FIXED (wave-12 remediation):** static reactions table notes moments are about each group's node centroid and adds per-row `about [m]` column; unit test asserts value.
**Location:** `fema-cli/src/commands/run.rs:150-166`. (Standards S12-5)
**Evidence:** table prints Mx/My/Mz [N·m] without GroupReaction.about (contracts §10 centroid).
**Direction:** print moment reference point in header/note or per row.

### W12-8. [low] Test names outlive verified scope

**FIXED (wave-12 remediation):** CLI tests renamed (`run_honours_results_dir`, `report_is_not_implemented_yet_exit_one`); pipeline test renamed `thermal_stage_is_not_implemented_yet`.
**Location:** `fema-cli/tests/cli_run.rs:156-184`, `pipeline_mesh.rs:207`, `check.rs:326`. (Standards S12-6)
**Direction:** rename to actual scope (`run_honours_results_dir`, `analysis_stages_are_not_implemented_yet` → thermal, `report_is_not_implemented` etc.) and attach new assertions.

### W12-9. [low] Duplicated static/modal result-writing block

**FIXED (wave-12 remediation):** shared crate-private `write_results(&Prepared, &ResultSet)` helper used by static and modal write blocks; duplicate doc sentence removed.
**Location:** `fema-pipeline/src/structural.rs:95-111` vs `212-228` (+ duplicated doc sentence 131-135). (Standards S12-3)
**Direction:** extract shared crate-private `write_results(&Prepared, &ResultSet)` helper; remove duplicate sentence.

### W12-10. [low] New numeric tests omit tolerance rationale

**FIXED (wave-12 remediation):** tolerance rationale comments added for 1e-12 JSON last-ULP and 1e-9 quadrature-exact asserts in pipeline_structural_modal.rs.
**Location:** `fema-pipeline/tests/pipeline_structural_modal.rs:141-145,543-547,584-588`. (Standards S12-4)
**Direction:** add rationale comments (`1e-12` last-ulp JSON round-trip; `1e-9` quadrature-exact) or shared helper.

### W12-11. [low] fema-cli → fema-post edge missing from README dependency graph

**FIXED (orchestrator):** README dependency graph updated `cli --> pipeline & core & gui & post` with rationale note for Summary/MeshQualityReport printing.
**Location:** `fema-cli/Cargo.toml:18`, `docs/README.md:106`. (Standards S12-7)
**Direction:** update README graph with rationale (Summary/MeshQualityReport printing) or re-export from pipeline and drop direct dep.

## Remediation plan (wave 12)

- **fema-pipeline + fema-structural + fema-core** (agent): W12-2, W12-3, W12-6, W12-9, W12-10, plus pipeline-side support for W12-1 (additive RunOptions config-dir material loading/stale comments).
- **fema-cli** (follow-up agent): W12-1 CLI wiring/tests, W12-5, W12-7, W12-8.
- **Direct (orchestrator):** W12-4 contracts §12.4 modal.pvd/manifest, W12-11 README graph, STATUS remediation notes.

## Remediation outcome (wave 12)

All 11 findings fixed: W12-1–W12-11. Direct orchestrator edits: contracts §10
(`solve_modal_with_stats`), §12.3 note, §12.4 modal.pvd/manifest, §15
`RunOptions.config_dir`; README dependency graph. Post-remediation gates: fmt clean;
clippy workspace `-D warnings` clean; feature compiles clean; `cargo test --workspace`
74 suites 0 failures; `cargo build -p fema-cli --no-default-features` ok; no
`.snap.new`/`pending-snap`.

# Wave 13 re-review (2026-12-19)

**Scope:** Wave-13 tasks M1-35 (gmsh-gated CLI e2e tests) and M2-17 (report stage +
`fema report`). **Method:** two parallel review agents (Standards + Spec). Pre-review
gates green: fmt, clippy workspace `-D warnings`, feature compiles incl.
`fema-cli --features test-gmsh`, 77 test suites 0 failures, CLI
`--no-default-features` build.

## Summary

- **Findings: 0 high, 3 medium, 5 low, 1 informational.**
- M1-35 matches the task exactly (unrun locally without gmsh); report pipeline/image
  embedding/manifest/offline regen/PDF tolerance verified correct.
- Medium: CLI report tests fail under PDF-off `--no-default-features`; report stage
  ignores `--config`/config_dir materials; fatal report errors lack path context.

## Verified correct (highlights)

| Area | Check |
|---|---|
| M1-35 | exact STEP/STL scripts, test-gmsh gating + require_tool(Tool::Gmsh), runtime face classification, cantilever beam-theory 5%, broken STL not-watertight, check/mesh/run all exercised, isolated env |
| M2-17 API | `regenerate_report(results_dir, formats, ctx)` matches §15 & re-exported; reads case.toml/ResultSet; images rendered into report/images and embedded; manifest.report_files relative paths; duplicate formats deduped |
| M2-17 tolerance | PDF failure logs tracing::error!, keeps HTML, omits failed PDF, partial-success summary, exit 0; HTML failure fatal; `--no-report`/empty list skip; StopAfter::All only; Stage::Report timing after WriteResults |
| Offline regen | works with geometry removed; solver artifacts untouched; report rewritten; PDF feature forwarding cli→pipeline→report with Unavailable stub |
| CLI report | prints written paths; empty formats no-op; missing results dir error; FAIL run exit 0 |

## Findings

### W13-1. [medium] CLI report tests fail under `--no-default-features` (PDF off)

**FIXED (wave-13 remediation):** CLI report tests gate PDF assertions with `#[cfg(feature = "pdf")]`; added `#[cfg(not(feature = "pdf"))]` test asserting HTML written, PDF absent, exit 0, path-bearing PDF failure message + partial-success log; `cargo test -p fema-cli --no-default-features --test cli_report` passes (7).
**Location:** `fema-cli/tests/cli_report.rs:77-182` (assertions at 98,140,180); `Cargo.toml` pdf feature default-on. (Spec P13-1, Standards S13-5)
**Evidence:** `cargo test -p fema-cli --no-default-features --test cli_report` fails: unconditionally asserts `report.pdf` exists while PDF is optional; production correctly writes HTML, omits PDF, exits 0.
**Direction:** gate PDF assertions with `#[cfg(feature = "pdf")]` and add a `#[cfg(not(feature = "pdf"))]` test asserting HTML exists, no PDF, exit 0, and partial-success/error note.

### W13-2. [medium] Report stage/`fema report` ignore `--config`/config_dir materials

**FIXED (wave-13 remediation):** additive config-aware report APIs: `fema_report::build_report_data_with_config(results, case, config_dir)` (default build_report_data delegates None), `fema_pipeline::{report_formats, regenerate_report_with_config, regenerate_report_from_results, ReportRegeneration}`; RunOptions.config_dir threaded from run stage; `fema report` accepts global `--config DIR`; tests cover config-dir library material in run + report and unknown-material fallback without config.
**Location:** `fema-pipeline/src/report_stage.rs:136`, `stages.rs:225`, `fema-cli/src/commands/report.rs:29`, `fema-report/src/model.rs:258-268`. (Standards S13-1)
**Evidence:** `build_report_data` resolves materials via `MaterialLibrary::load_default()`; `RunOptions.config_dir`/global `--config` not threaded into report generation or `fema report`. A case solved via `--config DIR` gets report placeholders/unknown materials resolved against default config.
**Direction:** additive config-aware report API (e.g. `regenerate_report_with_config`/`build_report_data_with_config` or library parameter) threaded from `RunOptions.config_dir` and CLI global `--config` into `fema report`; keep existing contract signatures delegating to default; add tests.

### W13-3. [medium] Fatal report errors lack path context (§17)

**FIXED (wave-13 remediation):** `ReportError::io(path, source)` adds path context; HTML/PDF/report-data/read/render/output errors and PDF failure logs/summaries name results/output paths; blocked-output-directory tests assert path in message (report/pipeline/CLI).
**Location:** `fema-pipeline/src/report_stage.rs:136,142,155,158-166,198`, `fema-report/src/error.rs:9-12`. (Standards S13-2)
**Evidence:** HTML write failure yields `"Report failed: io error: Permission denied"`; PDF summary `"PDF report failed: {err}"` names no results dir/file; `ReportError::Io` is bare.
**Direction:** include results dir/output path in report errors and PDF failure logs/summary; test path appears in error message.

### W13-4. [low] Untested M2-17 branches

**FIXED (wave-13 remediation):** added tests for `images=false` (no image files/embedded data URIs), non-empty `RunOptions.report` override replacement, FAIL-verdict HTML report with fail badge (run + CLI report exit 0), CLI empty-format no-op note, CLI FAIL regeneration, PDF-off report.
**Location:** `pipeline_report.rs:148-446`, `cli_report.rs:76-203`, `stages.rs:218-221`, `report_stage.rs:138`. (Spec P13-2, Standards S13-5)
**Evidence:** no test for `output.images = false` (no images dir/embedded image), non-empty `RunOptions.report` override differing from case list, FAIL verdict with report enabled, CLI `fema report` empty formats/PDF-failure/FAIL exit paths.
**Direction:** add tests for images=false, non-empty format override replacement, FAIL+report exit 0 with fail badge; CLI empty-format no-op, PDF-off message, FAIL exit 0.

### W13-5. [low] Duplicated report format/load logic and unreachable summary branch

**FIXED (wave-13 remediation):** pure `report_formats(case, override)` shared by stages/report_stage; CLI uses single-load `regenerate_report_from_results`; reachable/tested empty-format stage summary branch.
**Location:** `fema-cli/src/commands/report.rs:32-42` vs `report_stage.rs:124-133,186-194` vs `stages.rs:218-227`. (Standards S13-3)
**Evidence:** CLI opens ResultsDir/loads case.toml only for regenerate_report to redo; empty-format policy in 3 places; `"no report formats requested"` summary branch unreachable from both callers.
**Direction:** centralize format resolution/loading helper or single pipeline entry; remove dead branch or make reachable/tested.

### W13-6. [low] Duplicated test fixture builders

**FIXED (partially) / recorded:** shared report-case + unit-box mesh builders moved to `fema_testkit::cases::{report_case, report_case_mesh}` and used by both integration tests; gmsh `.geo` script duplication across crates left as low-risk judgement item documented in report.
**Location:** `cli_report.rs:28-74` vs `pipeline_report.rs:27-73`; `e2e_gmsh.rs:178-203` vs fema-mesh tests. (Standards S13-4, judgement)
**Direction:** factor shared report-case fixture / gmsh STEP helper into fema-testkit if clean; otherwise document why and keep minimal duplication.

### W13-7. [low] Fragile mtime-based assertions with sleep(25ms)

**FIXED (wave-13 remediation):** removed sleep/mtime-ordering assertions; tests assert regenerated file content/existence and byte-identical untouched solver artifacts.
**Location:** `cli_report.rs:128,145-152`, `pipeline_report.rs:247,257-264`. (Standards S13-6)
**Evidence:** strict mtime ordering after sleep can flake on coarse timestamp filesystems.
**Direction:** assert recreated file existence/content; compare bytes for untouched artifacts; drop sleep or tolerate equal mtimes.

### W13-8. [low] `write_report_images` mixed args + untested `unique_formats`/`relative_path`/traversal guard

**FIXED (wave-13 remediation):** `write_report_images` takes only `&ResultsDir`; added unit tests for `unique_formats`, `relative_path` safety/normalization and path-traversal/absolute rejection.
**Location:** `report_stage.rs:206-245,249-254`. (Standards S13-7)
**Evidence:** takes `&ResultsDir` and `&Path` (path only to bypass ResultsDir::path); no unit tests for helper functions/traversal rejection.
**Direction:** accept one type; add small unit tests for relative path safety and format dedupe.

### W13-9. [info] Misleading "partial success" wording when PDF-only fails with nothing written

**FIXED (wave-13 remediation):** summary/log distinguishes `"partial success: wrote …"` from `"nothing written: PDF report failed …"` with path context.
**Location:** `report_stage.rs:106-111`. (Standards S13-8)
**Direction:** distinguish "nothing written" from true partial success in summary/log.

## Remediation plan (wave 13)

- **fema-report + fema-pipeline + fema-cli** (one agent — tightly coupled): W13-1, W13-2, W13-3, W13-4, W13-5, W13-7, W13-8, W13-9; W13-6 if low-risk (else record).
- **Direct (orchestrator):** contracts §14/§15 config-aware report API notes, STATUS remediation notes.

## Remediation outcome (wave 13)

All 9 findings fixed (W13-6 gmsh script duplication across crates left as documented
low-risk judgement item). Direct orchestrator edits: contracts §14/§15 additive
config-aware report API + ReportError::io. Post-remediation gates: fmt clean; clippy
workspace + feature compiles clean; `cargo test --workspace` green; no-default-features
report/pipeline/CLI report tests green; CLI `--no-default-features` build ok; no
`.snap.new`.

# Wave 14 re-review (2026-12-19)

**Scope:** Wave-14 tasks M1-36 (CI gmsh + validation jobs), M3-12 (pipeline thermal
stage + report), M4-25 (GUI viewport export/report action), M5-18 (pipeline CFD stage
+ CLI + report + fema-cfd mesh-only helpers). **Method:** two parallel review agents
(Standards + Spec). Pre-review gates: fmt, clippy workspace + feature compiles
(test-openfoam/test-wgpu/test-gmsh,test-calculix,test-elmer), 81 test suites 0 failures,
CLI `--no-default-features`. gmsh/OpenFOAM/wgpu absent locally.

## Summary

- **Findings: 0 high, 4 medium, 10 low, 2 informational.**
- M1-36 job contents, M3-12 thermal steady/transient pipeline + probes/report, M5-18
  CFD pipeline/store/mesh-only/report rows/fake-OpenFOAM coverage, M4-25 PNG/watermark/
  viewport image precedence verified correct.
- Medium: CI heavy jobs run on every push/PR vs D18 nightly/on-demand; CFD validation
  diagnostics use hard-coded paths; OpenFOAM logs not relocated on failure; M4-25
  capture reads stale last frame including selection/hover/line overlays.

## Verified correct (highlights)

| Area | Check |
|---|---|
| M1-36 | gmsh + validation release jobs with timeout 60, cache, gmsh --version, GUI deps, package-qualified test-gmsh features, existing jobs intact |
| M3-12 | thermal steady/transient dispatch, pre-solve PointLocator probe check, M3-11 packaging, VTU/PVD/summary, StopAfter::Solve/vtk=false, report probe table, tests |
| M5-18 | geometry import → plan_case → write_case → run_case → import_results → write_unstructured/result_set → CfdSummary/VTK copy/logs/manifest; run_case_mesh mesh-only; wrong inlet exit 2; fake-OpenFOAM end-to-end; report Cd/Cl/force/Δp/converged/y+/residual table; coefficient.dat alias |
| M4-25 | capture_viewport RGBA/PNG/watermark top-down (no flip), use_in_report numbering/regeneration/path, viewport_*.png precedence over raster images, UI export/use-in-report/watermark, gated wgpu compile, integration tests |
| Contracts/CSR | additive contracts §13/§14/§16 notes; no `.snap.new` |

## Findings

### W14-1. [medium] CI heavy gmsh/validation jobs run on every push/PR (D18: nightly/on-demand)

**FIXED (wave-14 remediation):** `.github/workflows/ci.yml` adds nightly `schedule` (`cron: '0 2 * * *'`) and `workflow_dispatch`; `gmsh` and `validation` jobs gated to schedule/dispatch per D18; fast jobs stay on push/PR.
**Location:** `.github/workflows/ci.yml:3-5,62-92`. (Standards S14-1)
**Evidence:** README D18 says external-tool/heavy jobs run nightly/on demand; new `gmsh` and `validation` jobs trigger on push/pull_request.
**Direction:** add schedule/workflow_dispatch triggers and gate these jobs to schedule/dispatch (keeping fast fmt/clippy/test/build on push/PR); add headless CLI build check (W14-14).

### W14-2. [medium] CFD validation diagnostics use hard-coded `"geometry"`/`"cfd"` paths

**FIXED (wave-14 remediation):** CFD validation diagnostics derive `Diagnostic.path` from actual case entry/message (`bc[i].group`, `cfd.mesh.*`, `cfd.fluid`, `geometry.file`, `groups.<name>`, case path fallback) instead of `"cfd"`/`"geometry"`; exit-2 tests assert entry path in output.
**Location:** `fema-pipeline/src/cfd.rs:401-432`. (Standards S14-2)
**Evidence:** `map_cfd_error` builds `Diagnostic.path` literals, violating §17 requirement to name the offending case-file path/entry; CLI prints generic `"cfd: ..."`.
**Direction:** populate Diagnostic.path with actual case path/entry (extract entry from CfdError message or carry structured context); test exit-2 message/path.

### W14-3. [medium] OpenFOAM logs not relocated on failure; error names non-contract path

**FIXED (wave-14 remediation):** OpenFOAM logs relocated to `<results>/logs/openfoam/` on both success and failure via shared phase helper; failing `CfdError::RunStep::log_path` rewritten to relocated path; fake-OpenFOAM failure test covers logs + stderr path.
**Location:** `fema-pipeline/src/cfd.rs:142-163,223-283`, `fema-cfd/src/run.rs`. (Standards S14-3)
**Evidence:** relocation `<results>/openfoam/logs/openfoam` → `<results>/logs/openfoam` runs only after success; on failure `CfdError::RunStep` names the old path and documented logs/openfoam files are absent.
**Direction:** relocate logs on both success and failure (guard/finally) and rewrite/adjust error log_path to contract path; test failure path.

### W14-4. [medium] M4-25 capture reads stale last frame including overlays; no fresh overlay-free render

**FIXED (wave-14 remediation):** `Renderer::capture_image` performs a fresh render into a temporary offscreen target with `OverlayFlags::capture()` suppressing hover/selection highlights and colored line overlays, leaving interactive state untouched; `SceneData::capture_colors` selection-neutral colors kept in sync through contour/section/render paths; capture_viewport uses it; unit + gated test-wgpu tests + manual checklist; additive `OverlayFlags`, `capture_colors`, `capture_image`, `update_*_with_capture` APIs.
**Location:** `fema-gui/src/export.rs:109-114`, `app.rs:564-573,640,683`, renderer render path. (Spec P14-1)
**Evidence:** capture uses `renderer.last_image()`; app calls it after hover/selection updates and `show_viewport` renders before hover update; selection highlight and colored overlay lines are baked into offscreen texture; no capture flag/fresh render as task requires ("capture WITHOUT overlays (render once with a flag)").
**Direction:** add Renderer capture render/readback path that suppresses hover/selection/line overlays (or clears them and forces a fresh render before readback) used by capture_viewport; document; gated wgpu test + unit coverage for suppression helper.

### W14-5. [low] Thermal out-of-body probe error lacks case path/probe index and stage wrapper

**FIXED (wave-14 remediation):** thermal out-of-body probe error names case-file path, `probe[i].point`, probe name and point inside a `Stage::Solve` progress wrapper before solving; tests updated.
**Location:** `fema-pipeline/src/thermal.rs:131-140`. (Standards S14-4)
**Evidence:** message names probe name/point but not case file or `probe[i]` (§17); emitted outside any Stage execution.
**Direction:** include `case.path` + `probe[{i}]` in message, wrap in appropriate stage/progress context; test.

### W14-6. [low] `ExportAction` not publicly accessible at `fema_gui::state`

**FIXED (wave-14 remediation):** `fema_gui::state::ExportAction` publicly re-exported (`pub use crate::export::ExportAction`); crate-root/export paths consistent; integration compile reference added.
**Location:** `fema-gui/src/export.rs:72-79`, `state.rs:34,159`, `lib.rs:9`. (Standards S14-5, Spec P14-7)
**Evidence:** contracts §16 lists ExportAction under `fema-gui::state`; state imports it privately.
**Direction:** `pub use crate::export::ExportAction;` in state.rs (or define there + re-export); test/compile check path.

### W14-7. [low] Geometry load errors mis-staged as CfdSetup; geometry files written before plan_case validation

**FIXED (wave-14 remediation):** CFD geometry load failures map to `Stage::Geometry`; `mesh/geometry.json` and `results/openfoam/` created only after `plan_case` succeeds; docs/tests verify absence on validation failure and Geometry stage attribution.
**Location:** `fema-pipeline/src/cfd.rs:98-114`. (Standards S14-6, Spec P14-2)
**Evidence:** `load_geometry` failure mapped to Stage::CfdSetup even though it emits Stage::Geometry; geometry.json written before `plan_case` while docs claim plan_case validates before any file written.
**Direction:** map geometry failures to Stage::Geometry; save geometry.json only after plan_case/validation succeeds (or correct docs); test validation failure leaves openfoam/geometry artifacts absent or as documented.

### W14-8. [low] Duplicated steady/transient thermal arm + mesh-log wrapper code

**FIXED (wave-14 remediation):** shared thermal post-solve/write helper and shared CFD mesh-phase log-dir/stage wrapper extracted in thermal.rs/fema-cfd run.rs.
**Location:** `fema-pipeline/src/thermal.rs:68-104`, `fema-cfd/src/run.rs:193-205,265-280`. (Standards S14-7, judgement)
**Direction:** factor shared solve/post/write pipeline helper and shared log-dir/stage wrapper for run_case_mesh/run_case; keep behavior.

### W14-9. [low] CLI `fema mesh` detects CFD via `quality.is_none()` and re-parses checkMesh log

**FIXED (wave-14 remediation):** additive `RunOutcome::check_mesh: Option<CheckMeshSummary>` populated for CFD mesh-only/solve/full runs; CLI `fema mesh` prints typed summary directly (no log re-parse/degrade); unit test uses nonexistent results dir to prove no log dependency; contracts §15 updated.
**Location:** `fema-cli/src/commands/mesh.rs:61-84`. (Standards S14-8)
**Evidence:** pipeline already parsed CheckMeshSummary but discarded; CLI re-reads log from disk, silently degrades on missing log while exit 0.
**Direction:** surface typed checkMesh summary additively (e.g. RunOutcome field) or return typed mesh outcome; CLI prints it without re-parsing.

### W14-10. [low] `use_in_report` leaves orphan viewport PNG when later report step fails

**FIXED (wave-14 remediation):** `use_in_report` validates results dir/stored case/report formats before writing; any failure after writing removes just-written PNG and newly created empty images dir; tests cover empty report list and regeneration-failure cleanup.
**Location:** `fema-gui/src/export.rs:182-219`. (Standards S14-9)
**Evidence:** writes viewport_<n>.png before discovering empty formats/regeneration failure; failed action mutates report inputs.
**Direction:** pre-check formats/validate before writing or remove just-written file on failure; test failure leaves directory unchanged.

### W14-11. [low] `foamToVTK` not invoked with `-case` as task specifies

**FIXED (wave-14 remediation):** `foamToVTK -case '<case-dir>' -ascii -latestTime` explicit `-case`; fake OpenFOAM script validates `-case` and chdir; docs/tests updated.
**Location:** `fema-cfd/src/run.rs:350-356`. (Spec P14-3)
**Evidence:** runs `foamToVTK -ascii -latestTime` relying on cwd; task says run with `-case` pointing into results openfoam dir.
**Direction:** pass `-case <dir>` explicitly (update fake-runner expectations/docs) or document approved cwd-equivalent deviation; gated compile.

### W14-12. [low] CFD report with default `images = true` (unstructured ResultSet) untested end-to-end

**FIXED (wave-14 remediation):** un-gated fake-OpenFOAM integration test with `images = true` asserts report/images/final_p.png + final_U.png valid PNGs and HTML embedded base64 data URIs/figures (no raster fix needed).
**Location:** `fema-cli/tests/cfd.rs:67,78`, `pipeline_cfd.rs` set images=false. (Spec P14-4)
**Evidence:** report image rendering on CFD Unstructured ResultSet only unit-tested in raster.rs, not pipeline/CLI.
**Direction:** add fake-OpenFOAM integration test with images=true asserting report/images output and embedded data URI in HTML (fix any unstructured raster issue discovered).

### W14-13. [low] M3-12 "energy balance row in summary" absent

**FIXED (wave-14 remediation):** `ThermalSummary::energy_balance_w: Option<f64>` additive (serde default/skip; sum of heat_flows watts, positive leaving); thermal_summary populates; report adds Energy balance key result; CLI summary prints it; steady near-zero balance + JSON tests; contracts §12.3 updated.
**Location:** `fema-thermal/src/results.rs:255-274`, contracts §12.3 ThermalSummary. (Spec P14-5)
**Evidence:** ThermalSummary only has per-group heat_flows; tests sum externally; STATUS notes no new field.
**Direction:** add additive optional net-balance field/row (serde default/skip) + contracts §12.3 note and tests, or explicitly record resolution aligning acceptance with heat_flows rows.

### W14-14. [low] Missing headless `--no-default-features` CI check (M4-26 note)

**FIXED (wave-14 remediation):** CI `headless` job on push/PR runs `cargo build -p fema-cli --no-default-features` + `cargo test -p fema-cli --no-default-features --test cli_run --test cli_report`; verified locally (9+7 tests).
**Location:** `.github/workflows/ci.yml:62-94`. (Spec P14-8)
**Evidence:** M4-26 acceptance says add `cargo build -p fema-cli --no-default-features` check in M1-36 workflow; not present.
**Direction:** add a step/job running headless CLI build (and optionally no-default-features cli_run test).

### W14-15. [info] Viewport image ordering is lexicographic after 9 captures

**FIXED (wave-14 remediation):** report_stage sorts viewport_*.png by parsed numeric index (lexicographic fallback for non-numeric); unit test `1,2,10,11,alpha` added.
**Location:** `fema-pipeline/src/report_stage.rs:411`. (Spec P14-6)
**Direction:** sort `viewport_*.png` by parsed numeric index (or zero-pad names) so >9 captures embed in capture order; test.

### W14-16. [info] `write_results` defensive ResultMesh match

**RECORDED (info):** defensive Unstructured match in write_results accepted as invariant guard; no action.
**Location:** `fema-pipeline/src/cfd.rs:192-219`. (Standards S14-10)
Accepted invariant guard; no action.

## Remediation plan (wave 14)

- **fema-pipeline + fema-cfd + fema-cli + fema-report + fema-thermal** (agent): W14-2, W14-3, W14-5, W14-7, W14-8, W14-9, W14-11, W14-12, W14-13, W14-15.
- **fema-gui** (agent): W14-4, W14-6, W14-10.
- **CI** (agent): W14-1, W14-14 (.github/workflows/ci.yml only).
- **Direct (orchestrator):** contracts updates for additive RunOutcome/thermal balance if any, STATUS remediation notes.

## Remediation outcome (wave 14)

All actionable findings fixed: W14-1–W14-15; W14-16 accepted info. Direct
orchestrator edits: contracts §12.3 `energy_balance_w`, §15 `RunOutcome.check_mesh`.
Post-remediation gates: fmt clean; clippy workspace + feature compiles clean;
`cargo test --workspace` green; CLI `--no-default-features` build/tests green; no
`.snap.new`/`pending-snap`.

# Wave 15 re-review (2026-12-19)

**Scope:** Wave-15 tasks M2-25 (CI CalculiX job), M3-21 (CI Elmer job), M5-20 (laminar
pipe benchmark), M5-21 (sphere drag benchmark + fema-testkit icosphere/STL helper).
**Method:** two parallel review agents (Standards + Spec). Pre-review gates green: fmt,
clippy workspace + feature compiles incl. `fema-validation --features
test-gmsh,test-calculix,test-elmer,test-openfoam`, 83 test suites 0 failures, CLI
`--no-default-features`. OpenFOAM/gmsh/ccx/Elmer absent locally.

## Summary

- **Findings: 1 high, 2 medium, 8 low, 2 informational.**
- CI job definitions/gating, icosphere helper, duct/sphere geometry setups and physics
  resolutions verified correct.
- High: `foamToVTK` invocation lacks `-legacy`, so real OpenFOAM would write XML VTK
  and both new benchmarks would fail in `import_results` with MissingVolumeVtk.

## Verified correct (highlights)

| Area | Check |
|---|---|
| CI M2-25/M3-21 | D18 schedule/dispatch gating, ubuntu-latest/24.04, timeout 45, continue-on-error false, ccx/gmsh install + version probes, Elmer PPA fallback documented (Docker Hub 404), features valid |
| M5-20 physics | square-duct Umax/Ubulk = 2.096 (task 1.795 correction), Darcy f_D Re=56.908 (14.227 Fanning correction), duct geometry watertight, internal case/patches, laminar setup |
| M5-20/21 gating | exact `cfg_attr(not(feature=\"test-openfoam\"), ignore=...)` + `require_tool(Tool::OpenFoam)` first; compile with/without feature |
| M5-21 helper | icosphere counts/watertight/Euler/outward/volume/STL tests pass; ASCII STL `{:.8e}` format consistent; additive root exports |
| M5-21 case | d=0.1/Re=100/U=0.01516, Clift-Grace-Weber Cd=1.08 table, domain padding, default part wall/sides symmetry, reference area/length/lift/drag |
| M5-21 assertions | Cd ±8%, lift/Cl ≤2% drag, triangle-fan flux ±1%, y+ warn-only, v2312 yPlus format verified |
| Docs/STATUS | documented M5-20/M5-21/M3-21 deviations sound and recorded |

## Findings

### W15-1. [high] `foamToVTK` missing `-legacy` → XML output breaks legacy VTK import

**FIXED (wave-15 remediation):** `foamToVTK` now invoked as `foamToVTK -case '<dir>' -ascii -latestTime -legacy` in fema-cfd/src/run.rs; ESI v2312 XML-default rationale documented; command expectations updated + explicit `-legacy` unit assertions; fake OpenFOAM foamToVTK script validates `-case` and `-legacy`; pipeline docs updated; feature clippy + fema-cfd/cli/pipeline tests (incl. fake end-to-end import_results) green.
**Location:** `fema-cfd/src/run.rs` (`foam_to_vtk_command` ~350-356/384), fake scripts/tests in fema-cli/pipeline/fema-cfd; blocks `fema-validation/tests/cfd_{pipe,sphere}.rs`. (Spec P15-1)
**Evidence:** ESI v2312 foamToVTK defaults to XML ("use -legacy"); `import_results` scans only legacy `.vtk` and calls `read_legacy_vtk`; real runs would fail MissingVolumeVtk.
**Direction:** add `-legacy` to foamToVTK command (`foamToVTK -case '<dir>' -ascii -latestTime -legacy`), update fake-runner scripts/expectations across cold tests, verify gated compiles; document.

### W15-2. [medium] Pipe benchmark uses field-name string literals instead of `fema_post` constants

**FIXED (wave-15 remediation):** cfd_pipe.rs uses `fema_post::{VELOCITY, PRESSURE}` constants for all field lookups/messages.
**Location:** `fema-validation/tests/cfd_pipe.rs:470,519,630,636`. (Standards S15-1)
**Evidence:** `"U"`/`"p"` literals vs contracts §12.2 "use these constants everywhere"; sphere test uses `VELOCITY`.
**Direction:** use `fema_post::{VELOCITY, PRESSURE}` constants everywhere.

### W15-3. [medium] Sphere benchmark hard-codes air preset constants instead of resolving fluid

**FIXED (wave-15 remediation):** cfd_sphere.rs parses case TOML, calls `fema_cfd::resolve_fluid`, derives rho/nu/U=Re·nu/d/q=½ρU², regenerates final TOML with derived U and asserts BC/reference density/viscosity consistency; ungated consistency test added.
**Location:** `fema-validation/tests/cfd_sphere.rs:116-121,546`; pipe test resolves via `fema_cfd::resolve_fluid`. (Standards S15-2)
**Evidence:** AIR_DENSITY/NU/INLET_VELOCITY duplicate M5-07 preset; drift could desync case vs assertions.
**Direction:** parse probe case/case TOML and derive fluid via `fema_cfd::resolve_fluid`, compute U=Re·nu/d and dynamic pressure from resolved FluidProperties; add consistency test/assertions.

### W15-4. [low] Duplicated field lookup/flux integration with divergent semantics + local math helpers

**FIXED (wave-15 remediation):** shared `common` helpers (FieldBasis, find_field/find_patch_field/find_result_patch, triangle-fan signed `patch_volume_flux`/`patch_signed_volume_flux` with net-abs semantics); both tests use them; local sub3/cross3/dot3 replaced by fema_core::math; helper flux/signed/cell tests added.
**Location:** `cfd_pipe.rs:324-370,563-598,583-719` vs `cfd_sphere.rs:305-370`; local `sub3/cross3/dot3`. (Standards S15-3, Spec P15-6)
**Evidence:** two field lookup/entity-count/flux implementations; pipe multiplies mean polygon vertex U by fan-summed area vector (inexact for non-parallelograms) and sums abs per face; sphere triangle-fan integrates per triangle signed net; pipe reimplements fema_core::math.
**Direction:** share field lookup + triangle-fan signed flux helper (tests/common or fema-testkit/fema-post where deps permit), use absolute net flux, import fema_core::math.

### W15-5. [low] Location fallback accepts any non-Cell field as Point

**FIXED (wave-15 remediation):** unstructured field lookups accept only Location::Point|Cell and fail clearly naming unexpected Node/Element locations; helper tests added.
**Location:** `cfd_pipe.rs:338-342`; `cfd_sphere.rs:332`. (Standards S15-4)
**Evidence:** defensive alias would silently accept malformed importer results (Node/Element in Unstructured).
**Direction:** require `Location::Point | Location::Cell` and fail clearly naming unexpected location.

### W15-6. [low] Hand-rolled tolerance assertions + missing tolerance rationale comments

**FIXED (wave-15 remediation):** replaced hand-rolled relative asserts with approx-based `assert_rel`/`assert_relative_eq!`/`abs_diff_eq!` with context; tolerance rationale comments added in pipe/sphere/fema-testkit sphere tests.
**Location:** `cfd_pipe.rs:971-1014`; `cfd_sphere.rs:529-533,559-562,571-588,625-629`; `sphere.rs:231,293,346`; `cfd_sphere.rs:403-440`. (Standards S15-5/S15-8)
**Evidence:** `(a-b).abs() <= tol` instead of `approx::assert_relative_eq!`; 1e-12/1% tolerances lack rationale comments.
**Direction:** use `approx::assert_relative_eq!` (with context) or shared assert helper; add rationale comments (f64 projection roundoff, chordal volume error, exact copy).

### W15-7. [low] Duplicated probe-case velocity/air nu constants and reference drop recomputation

**FIXED (wave-15 remediation):** pipe probe TOML uses documented placeholder speed only to resolve fluid; U_bulk/f_D/q/Δp_fd/Δp_ref computed once in DuctFlow and passed to run_mesh_level; consistency test added.
**Location:** `cfd_pipe.rs:915,922-923,846-848`. (Standards S15-6)
**Evidence:** probe TOML hard-codes `REYNOLDS * 1.516e-5 / D_H` (duplicate of air preset) only to parse; darcy/delta_p reference recomputed in two places.
**Direction:** resolve fluid from probe/case before computing velocity (or placeholder velocity for parse), compute reference drop once and pass into `run_mesh_level`.

### W15-8. [low] `CfdSummary.pressure_drop` not gated against a tolerance in pipe benchmark

**FIXED (wave-15 remediation):** CfdSummary::pressure_drop gated ±15% against documented entrance-inclusive reference Δp_fd + K(∞)·q (Steinke–Kandlikar square-duct K(∞)=1.529, ≈13.4% at L/D=100) plus lower bound ≥ measured Δp_fd; fully-developed spectral gradient gate ±8% retained.
**Location:** `cfd_pipe.rs:846-861,1007-1014`. (Spec P15-2)
**Evidence:** test gates second-half gradient-scaled Δp vs 56.908/Re; summary pressure_drop only asserted positive/≥Δp_fd.
**Direction:** assert summary pressure_drop against documented entrance-inclusive reference (e.g. friction + laminar entrance excess band) or explicitly document/justify gradient-only gate.

### W15-9. [low] Benchmark diagnostics only println/eprintln, hidden in passing CI runs

**FIXED (wave-15 remediation):** both benchmarks write full diagnostic reports to benchmark_report.txt (residual notes/iteration-cap reason, refinement comparison, y+ table) and print path/content; comments note M5-22 CI uses `-- --nocapture`.
**Location:** `cfd_pipe.rs:752-768,930-967,1020-1033`; `cfd_sphere.rs:477-665`. (Spec P15-3)
**Evidence:** required residual-cap note/table/refinement/y+ reports captured on passing tests; planned M5-22 command has no --nocapture.
**Direction:** write diagnostics to a file in run/results directory and/or ensure M5-22 openfoam CI runs `cargo test ... -- --nocapture`; document.

### W15-10. [low] Geometry/watertight/plan checks hidden inside test-openfoam gating

**FIXED (wave-15 remediation):** added ungated passing tests: duct_case_velocity_matches_resolved_fluid, duct_geometry_plan_and_write_case_without_openfoam, sphere_geometry_import_and_plan_write_without_openfoam, and shared helper flux/location tests; all pass locally without OpenFOAM.
**Location:** `cfd_sphere.rs:239-302`; `cfd_pipe.rs:207-251,795-835`. (Spec P15-4)
**Evidence:** STL load/watertight/vertex-count and duct plan/write checks never run without OpenFOAM; STATUS claims unverified locally.
**Direction:** add ungated unit/integration tests for `sphere_geometry`+`load_checked_stl` and `duct_geometry`+`plan_case`/`write_case` (no OpenFOAM needed), keeping gated numerics.

### W15-11. [low] Pipe benchmark doc arithmetic errors

**FIXED (wave-15 remediation):** corrected cfd_pipe.rs docs/table arithmetic (entrance 0.05·Re·D_h = 0.5 m; 20/6≈3.33→6.67, 20/4.5≈4.44→8.89 cells across).
**Location:** `cfd_pipe.rs:18,50-53`. (Spec P15-5)
**Evidence:** 0.05·Re·D_h = 0.5 m (not 0.48); 20/6=3.33, 20/4.5=4.44 cells across (with level-1 ≈6.67/8.89), not 3.8/4.8.
**Direction:** correct text/table arithmetic.

### W15-12. [info] M2-25 D18 gating deviates from task's PR-path wording

**RECORDED (info):** D18 schedule/dispatch gating supersedes M2-25 PR path wording; documented in workflow/STATUS; accepted.
**Location:** `.github/workflows/ci.yml:6-9,123`. (Spec P15-7)
**Evidence:** calculix job gated schedule/dispatch only; resolution documented in workflow comment/STATUS consistent with D18 and W14-1. Accepted; optionally add PR paths condition if desired.

### W15-13. [info] Documented physics/config deviations verified sound

**RECORDED (info):** documented physics/config deviations (2.096 square-duct ratio, Darcy 56.908, mesh sizes, sphere y+ first-layer estimate, Elmer PPA fallback) verified sound; accepted.
**Location:** STATUS/M5-20/M5-21/M3-21 docs. (Spec P15-8)
Square-duct 2.096, Darcy 56.908, mesh sizes, sphere first-layer y+ estimate, Elmer PPA fallback all justified. Accepted.

## Remediation plan (wave 15)

- **fema-cfd + fake-script call sites** (agent): W15-1 (`-legacy` flag + update tests/mocks/docs, gated compiles).
- **fema-validation tests (+ helper module)** (agent): W15-2, W15-3, W15-4, W15-5, W15-6, W15-7, W15-8, W15-9 (diagnostic file + note), W15-10, W15-11.
- **Direct (orchestrator):** W15-12/W15-13 recorded; M5-22 CI will add --nocapture/notes.

## Remediation outcome (wave 15)

All actionable findings fixed: W15-1–W15-11; W15-12/W15-13 recorded info.
`foamToVTK -legacy` fix applied in fema-cfd + fake scripts; benchmark tests cleaned
with shared flux helpers, resolved-fluid constants, approx assertions, entrance-
inclusive summary pressure gate, diagnostics files, and ungated geometry/plan tests.
Post-remediation gates: fmt clean; clippy workspace + feature compiles clean; workspace
tests green; no `.snap.new`/`pending-snap`.

# Wave 16 re-review (2026-12-19)

**Scope:** Wave-16 task M5-22 (OpenFOAM CI job) + fema-cfd D10 CI runner notes.
**Method:** two parallel review agents (Standards + Spec). Pre-review gates: fmt,
clippy workspace + features, 83 test suites green, CLI `--no-default-features`.
OpenFOAM unavailable locally; workflow YAML/shell validated.

## Summary

- **Findings: 0 high, 1 medium, 2 low, 2 informational.**
- Container image `opencfd/openfoam-default:2312`, bashrc path, root OpenMPI env,
  blockMesh probe, cache key, nightly gating, test command and docs verified correct.
- Medium: CI only enables fema-validation `test-openfoam`; other OpenFOAM-gated tests in
  fema-cfd/pipeline/cli never run (D18 incomplete coverage).

## Verified correct (highlights)

| Area | Check |
|---|---|
| Image & env | pinned ESI OpenFOAM `2312`; `FEMA_OPENFOAM_BASHRC=/usr/lib/openfoam/openfoam2312/etc/bashrc` exists/sources; root OMPI env vars work; non-errexit bash probe matches `bash_with_env` |
| Steps/commands | prerequisites installed before checkout; rustup stable; actions/cache keyed Cargo.lock; `blockMesh -help` first then version/mpirun; release test with --nocapture; timeout 90; continue-on-error false |
| Gating/YAML | D18 schedule/workflow_dispatch gate; YAML/shell parse clean; no GUI/gmsh deps needed by benchmarks |
| Docs | STATUS/fema-cfd runner notes accurate and honest about unrun CI |

## Findings

### W16-1. [medium] CI enables `test-openfoam` only for fema-validation; other gated suites never run

**FIXED (wave-16 remediation):** `openfoam` job enables `test-openfoam` for all owning crates: `cargo test --release -p fema-cfd -p fema-pipeline -p fema-validation --features fema-cfd/test-openfoam,fema-pipeline/test-openfoam,fema-validation/test-openfoam -- --nocapture` plus `cargo test --release -p fema-cli --no-default-features --features test-openfoam --test cfd -- --nocapture` (avoids GUI system libs/Typst in container); both compile locally (`--no-run` confirmation), ungated CLI cfd suite passes (6 passed, 2 gated ignored), granted tests listed active with feature; actual OpenFOAM run pending CI.
**Location:** `.github/workflows/ci.yml:240-244`; gated tests in fema-cfd, fema-pipeline, fema-cli. (Standards S16-1, Spec P16-1)
**Evidence:** `cargo test -p fema-validation --features test-openfoam` runs only the validation benchmarks; fema-cfd/fema-pipeline/fema-cli test-openfoam tests stay ignored in all jobs.
**Direction:** run all owning-crate OpenFOAM-gated suites with per-package features (e.g. `-p fema-cfd -p fema-pipeline -p fema-cli -p fema-validation --features fema-cfd/test-openfoam,fema-pipeline/test-openfoam,fema-cli/test-openfoam,fema-validation/test-openfoam` + `-- --nocapture`); update STATUS.

### W16-2. [low] Container default shell `sh -e` weakens `curl | sh` rustup install; misleading comment

**FIXED (wave-16 remediation):** rustup install downloads `https://sh.rustup.rs` to `/tmp/rustup-init.sh` and runs it instead of `curl | sh` (no masked failure under container `sh -e`); probe comment corrected to container default `sh -e` (probe uses non-errexit `bash -c`).
**Location:** `.github/workflows/ci.yml:216-220,234-236`. (Standards S16-2)
**Evidence:** container jobs default to `sh -e`; `curl ... | sh` lacks pipefail; comment claims bash -e default.
**Direction:** set `shell: bash` on rustup step or download rustup-init and execute directly; correct comment.

### W16-3. [low] Hand-rolled rustup/cache setup diverges from shared actions without rationale; unused components

**FIXED (wave-16 remediation):** workflow comment documents manual rustup/cache rationale (minimal image lacks git/curl/rustup, root/ephemeral HOME, pinned /usr/local homes, explicit Cargo.lock cache paths); unused rustfmt/clippy components removed; minimal stable only.
**Location:** `.github/workflows/ci.yml:216-232`. (Standards S16-3)
**Evidence:** other jobs use dtolnay/rust-toolchain + Swatinem/rust-cache; container job hand-rolls and installs unused rustfmt/clippy components; divergence undocumented.
**Direction:** use shared actions if container-compatible, else document container constraints and install/cache only required components (no unused components; optionally cache toolchain).

### W16-4. [info] Duplicated CI/container explanation across workflow, env.rs, STATUS

**FIXED (orchestrator):** `fema-cfd/src/env.rs` D10 runner notes shortened to cross-reference `.github/workflows/ci.yml` as authoritative for container env details.
**Location:** `crates/fema-cfd/src/env.rs:12-24`, `.github/workflows/ci.yml:173-190`, `docs/STATUS.md` M5-22 row. (Standards S16-4)
**Direction:** keep workflow authoritative for CI details and cross-reference from env.rs/STATUS (shorten duplicate prose).

### W16-5. [info] Nightly-only gating intentional per D18 (no PR path filter/smoke split)

**RECORDED (info):** nightly-only gating intentional per D18/W15-12 documented resolution; optional future PR-path smoke split noted.
**Location:** `.github/workflows/ci.yml:187-191`. (Spec P16-2)
**Direction:** documented resolution consistent with D18/W15-12; optional future paths-filtered smoke job.

## Remediation plan (wave 16)

- **CI** (agent): W16-1, W16-2, W16-3.
- **Direct (orchestrator):** W16-4 env.rs/STATUS cross-reference trim, STATUS wave-16 close-out.

## Remediation outcome (wave 16)

All actionable findings fixed: W16-1–W16-4; W16-5 accepted info. Final
post-remediation gates: fmt clean; clippy workspace `-D warnings` clean; feature
compiles clean (test-openfoam, test-wgpu, test-gmsh,test-calculix,test-elmer); workspace
tests green; CLI `--no-default-features` build/tests green; no `.snap.new`.
