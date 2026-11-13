# M2 — Structural complete

What this milestone delivers: modal analysis (consistent mass, shift-invert Lanczos,
effective mass participation), orthotropic materials with local orientation, remote
loads (RBE2 rigid / RBE3 distributing), the built-in material library, HTML and PDF
reports, the CalculiX cross-checks, and pipeline/CLI wiring for all of it. Read
`README.md` → "Conventions" and `contracts.md` first. The M0/M1 tasks referenced here
(SupportMap, `load_vector`, static driver, DofMap, assembly) are defined in
`M0-foundation.md` / `M1-structural-core.md`.

---

### M2-01 — Consistent mass matrix (Tet10)
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M1-04, M1-07
- **Size:** S
- **Goal:** `element_mass` (contracts §10) producing the consistent mass matrix for a
  Tet10 element.
- **Context:** M_e = ∫ ρ NᵀN dV over the element, where N is the 10×30 matrix of shape
  functions (each N_i contributes N_i·I₃ to the 3 translation components of node i;
  DOF order node-major, contracts §10). Integration uses the **tet14** rule (decision
  D3 — the tet4 rule gives a rank-deficient mass). Element must fail with
  `FemError::NegativeJacobian` when any quadrature point has det_j ≤ 0.
- **Files to create / modify:** `crates/fema-structural/src/mass.rs`, `lib.rs`.
- **Interface:** `pub fn element_mass(coords: &[Vec3; 10], rho: f64) -> Result<SMatrix<f64, 30, 30>, FemError>` (contracts §10).
- **Implementation notes:** For each quadrature point: `tet10_point` → det_j and shape
  functions; accumulate ρ·w·det_j·NᵀN. Symmetry is inherent in the outer product.
  Sanity check for tests: total mass = Σ_e ρ·V_e must be reproduced by
  `onesᵀ M ones`-style block sums per component (Σ_j M[3i+c, 3j+c] = ρV/10·… — see
  tests).
- **Acceptance criteria / tests:** (1) For a unit-edge reference tet the sum of all
  entries of M/ρ equals V·(∫N)ᵀ(∫N)-consistency: the vector of all-ones per component
  (u = (1,1,…,1) constant field) gives uᵀMu = ρ·V exactly (rigid translation energy),
  1e-12 relative. (2) The matrix is symmetric to 1e-12 and positive definite (all
  eigenvalues of the 30×30 > 0 — use `nalgebra` symmetric eigen). (3) Rank of the
  per-component block is 10 (not rank-deficient — this is the point of decision D3):
  determinant of M restricted to translations of one component > 0. (4) For two
  elements sharing a face, no crash and total translation sum per row is ρV_e
  distributed.
- **Out of scope:** Lumped mass (never used), assembly into the global matrix (M1-07
  does it).

---

### M2-02 — Shift-invert Lanczos generalized eigensolver
- **Milestone / Crate:** M2 / fema-fem
- **Depends on:** M1-08
- **Size:** L
- **Goal:** `fema-fem::eigen::shift_invert_lanczos` (contracts §9.5): solve
  K·φ = λ·M·φ for the `n_modes` eigenvalues closest above `shift`.
- **Context:** No sparse eigensolver exists in faer (decision D2), so we implement
  shift-invert Lanczos. Factor S = K − σM (SPD for σ below the first eigenvalue →
  Cholesky, otherwise LU, contracts §9.5). Each Lanczos iteration solves S·w = M·v.
  Build a tridiagonal T from the Lanczos coefficients with full reorthogonalization
  (M-orthonormal basis: vᵢᵀM vⱼ = δᵢⱼ). Compute eigenpairs of T with
  `nalgebra::SymmetricEigen` on the small dense tridiagonal (or its full dense form),
  select the n_modes λ closest above σ, transform eigenvectors back (q = V·s), and
  normalize φᵀMφ = 1. Iterate until the residual ‖Kφ − λMφ‖/max(‖Kφ‖, |λ|·‖Mφ‖)
  < `tolerance` for all returned modes or the subspace is exhausted.
- **Files to create / modify:** `crates/fema-fem/src/eigen.rs`, `lib.rs`.
- **Interface:** `EigenOptions`, `EigenResult`, `EigenError`,
  `shift_invert_lanczos(k: &SpMat, m: &SpMat, opts: &EigenOptions, cancel: &CancelToken) -> Result<EigenResult, EigenError>` (contracts §9.5). `EigenError` variants: `NotConverged{got, wanted}`, `Factor(SolverError)`, `Cancelled(Cancelled)`, `Breakdown(String)`.
- **Implementation notes:** Default `tolerance` if zero: 1e-8. Default `max_subspace`:
  max(4·n_modes, 32), capped at n_eq. Random start vector via `opts.seed` and a
  fixed-seed small PRNG (write 20 lines of xoshiro, do not add a rand dependency).
  Lanczos coefficients: α = wᵀM w, β from the M-norm of the residual. Full
  reorthogonalization each step against all previous basis vectors (the problem sizes
  are small enough). Check cancellation at every iteration via `cancel.check()`
  (contracts §6). Guard against M·v = 0 (breakdown) and invariant subspaces. The
  shift-invert factorization is done ONCE (reuse across all iterations) — factorize
  with `SparseFactor::factorize(Spd)`; on `NotPositiveDefinite` retry σ×100, then LU
  (contracts §9.5 note). Document the M-orthonormality convention in the doc comment.
- **Acceptance criteria / tests:** Hand-built 1D chain: N mass-spring pairs
  (K = tridiag(−k, 2k, −k) on dofs, M = diag(m)) — exact eigenvalues λ_j =
  (4k/m)·sin²(jπ/(2(N+1))), j = 1..N. Assert found frequencies within 1e-6 relative,
  ascending, and eigenvector residuals < 1e-8. A 2-spring system with a shift between
  the two eigenvalues returns the one above the shift. Requesting more modes than
  exist → clean error. M-orthonormality: φᵢᵀMφⱼ = δᵢⱼ within 1e-10. Cancellation test:
  pre-cancelled token → `EigenError::Cancelled`. This task is pure linalg — build tiny
  SpMat fixtures with `faer`'s triplet constructors directly.
- **Out of scope:** Modal driver and result types (M2-03); mass matrix assembly (M2-01
  produces element matrices; the modal driver assembles M globally).

---

### M2-03 — Modal analysis driver
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M2-01, M2-02, M1-15
- **Size:** M
- **Goal:** `solve_modal` (contracts §10): assemble K and M, run Lanczos, return
  `ModalSolution`.
- **Context:** Build the structural model (`build_model(input, with_supports = true)`;
  a `supportless` flag — case `[modal] free_free = true` — builds without supports for
  free-free modal). Assemble K (stiffness) and M (mass, `element_mass`) with
  `fema_fem::assemble`. EigenOptions: n_modes from `[modal] modes` (default 6), shift
  per contracts §9.5 (default σ = −(2π·1 Hz)², `[modal] shift_hz` overrides),
  tolerance 1e-8. Frequencies f = √λ/(2π). `rigid[i]` = f < max(0.1 Hz,
  1e-3·f_first_elastic) where f_first_elastic is the smallest frequency above 1 Hz
  (fallback: 3× the 0.1 Hz bound). Modes are expanded to physical space via
  `DofMap::expand` and reshaped to per-node `Vec3`. `total_mass` = rᵀ M r with r the
  indicator of x (sums mass; translational). Density is required: if any resolved
  material lacks density → `StructuralError::MissingDensity{material}`.
- **Files to create / modify:** `crates/fema-structural/src/modal.rs`, `lib.rs`.
- **Interface:** `pub fn solve_modal(input: &FemInput, ctx: &RunContext) -> Result<ModalSolution, StructuralError>` (contracts §10).
- **Implementation notes:** Progress: ctx.report stages "assemble K", "assemble M",
  "eigen" (contracts §6). After solving, verify each mode's residual (from
  `EigenResult::residuals`) and `tracing::warn!` above 1e-6. Remove rigid modes from
  the returned list? No — keep them and mark `rigid` (the report shows "rigid body
  mode"). Empty result (no modes found) → clean `EigenError::NotConverged`.
- **Acceptance criteria / tests:** Simple 1D rod approximated with 2 Tet10 elements
  (built with `fema-testkit::box_mesh`, 1×1×2 cells): axial modes; compare against
  bar theory f_n = (2n−1)/(2L)·√(E/ρ) for a fixed-free rod within 10% (coarse mesh —
  Tet10 over-performs; a finer 1×1×4 mesh within 5%). Free-free box: first rigid modes
  near 0 Hz, `rigid` flags set. Missing density → clean error naming the material.
  Deformed-shape sanity: mode 1 of the rod has max displacement at the free end.
- **Out of scope:** Participation factors (M2-04), result packaging (M2-05).

---

### M2-04 — Effective mass participation
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M2-03
- **Size:** S
- **Goal:** `ModeParticipation` and the `participation`/`total_mass` fields of
  `ModalSolution` (contracts §10).
- **Context:** For each mode i and each direction d ∈ {x, y, z}: participation factor
  Γ_id = φ_iᵀ M r_d where r_d is the rigid-body translation vector (1 on dof 3n+d, 0
  else), restricted to translational dofs. Effective mass = Γ_id² (φ is
  mass-normalized, so this equals the modal mass in that direction, in kg). Fraction =
  effective mass / total_mass, cumulative = running sum over modes in ascending
  frequency. `total_mass` = Σ over nodes of ρV equivalent — reuse M2-03's value.
- **Files to create / modify:** `crates/fema-structural/src/participation.rs`, `lib.rs`.
- **Interface:** `pub fn participation(input: &FemInput, modes: &[Vec<Vec3>], total_mass: f64) -> Result<Vec<ModeParticipation>, StructuralError>` (helper; the driver calls it). `ModeParticipation` per contracts §10.
- **Implementation notes:** Compute r_d·M·φ efficiently without forming M: for each
  element, r_dᵀ M_e φ_e = ρ ∫ (N·φ_e,d) dV (per direction d, sum over tet14 points ×
  det_j). Γ_id = Σ_e (that integral). Equivalent masses in kg are the natural output
  (spec: "effective mass participation").
- **Acceptance criteria / tests:** Sum of effective masses over ALL modes of a
  fixed-free rod must equal total mass in the axial direction (completeness) within
  2% on a 1×1×8 mesh (truncation of higher modes — use a generous mode count for the
  test). Mode 1 of the rod dominates axial participation (> 95% cumulative after 3
  modes). Lateral directions: for a prismatic rod aligned x, y/z participations are
  ~0 for axial-dominated modes — assert Γ_y of mode 1 < 1e-3·Γ_x.
- **Out of scope:** Report formatting (M2-14), modal packaging (M2-05).

---

### M2-05 — Modal results packaging & VTU
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M2-04, M1-27, M1-19
- **Size:** S
- **Goal:** Convert a `ModalSolution` into a `ResultSet` + `ModalSummary` and write
  VTU per mode (contracts §10, §12).
- **Context:** One `ResultStep` per mode: id `mode_001` (1-based, zero-padded 3),
  label `"Mode 1 — 417.8 Hz"` (one decimal, or scientific above 10⁴ Hz), `frequency_hz`.
  Fields per step: `MODE_SHAPE` (Node, 3), `MODE_SHAPE_MAG`. Also a step
  `participation` is NOT a step — participation goes into the summary. `ModalSummary`
  per contracts §12.3 (`ModeInfo` list, `total_mass`, mesh stats, solve stats).
  Reuse the packaging helpers from M1-27 (`MeshStats`, field naming, step ids).
- **Files to create / modify:** `crates/fema-structural/src/results.rs` (modal half),
  `lib.rs`.
- **Interface:** `pub fn modal_result_set(input: &FemInput, sol: &ModalSolution, mesh_stats: &MeshStats) -> ResultSet` and `pub fn modal_summary(sol: &ModalSolution, mesh_stats: &MeshStats, solve: &SolveStats) -> ModalSummary`.
- **Implementation notes:** Normalize each mode shape for display: scale so max
  magnitude = 1 (document it; the animation slider rescales anyway). Keep the raw
  mass-normalized values out of the VTK (tiny numbers confuse ranges). Rigid modes get
  label suffix " (rigid)".
- **Acceptance criteria / tests:** A 2-mode fixture: ids/labels correct, fields present
  with right lengths (n_nodes × 3 / n_nodes), summary JSON round-trips through
  serde_json. VTU file count equals mode count (integration test with `ResultsDir`
  from M0-15 in a tempdir).
- **Out of scope:** Report rendering (M2-15/16), pipeline stage (M2-18).

---

### M2-06 — Orthotropic elasticity & rotation
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M1-10
- **Size:** S
- **Goal:** `orthotropic_d` and `rotate_d` (contracts §10) for orthotropic linear
  elasticity in 3D.
- **Context:** Compliance in material axes: ε₁ = σ₁/E₁ − ν₂₁σ₂/E₂ − ν₃₁σ₃/E₃ etc.
  Reciprocal relations: ν₂₁/E₁ = ν₁₂/E₂, ν₃₁/E₁ = ν₁₃/E₃, ν₃₂/E₂ = ν₂₃/E₃. G_ij is
  given directly. Build the 6×6 compliance S, invert to get D in LOCAL axes
  (Voigt order contracts §10), then `rotate_d`: D_global = R·D_local·Rᵀ with the
  6×6 rotation (Bond) matrix built from R = rotation matrix (row vectors X=(x₁,x₂,x₃)
  axes): mapping σ_global = A σ_local with A from R; engineering-shear rows scaled by
  2 appropriately — construct via the 3×3 rotation R: σ' = RσRᵀ. Derive the Bond
  matrix carefully; test against a direct tensor rotation instead of trusting the
  closed form.
- **Files to create / modify:** `crates/fema-structural/src/constitutive.rs` (extend),
  `lib.rs`.
- **Interface:** contracts §10: `orthotropic_d(el: &Elastic::Orthotropic)`, `rotate_d(d_local, rot)`.
- **Implementation notes:** Validate inputs: E_i > 0, G_ij > 0, |ν_ij| < 0.5 each and
  the positive-definiteness of D (check via Cholesky of the 3×3 normal block after
  symmetry) → `StructuralError::InvalidMaterial{material, reason}`. `Elastic::Orthotropic`
  with optional orientation axes (contracts §4) → the caller (M2-07) builds R; this
  task only rotates. Isotropic D from M1-10 must equal orthotropic D with E₁=E₂=E₃=E,
  G = E/(2(1+ν)), ν₁₂=ν₂₃=ν₁₃=ν — write that test, it catches Bond errors.
- **Acceptance criteria / tests:** (1) Isotropic-equivalence test above (1e-9).
  (2) Uniaxial loading in material axis 1 of the orthotropic D: σ = D·ε with
  ε = (ε,0,0,0,0,0) gives σ₁ = E₁ε and lateral stresses 0. (3) Rotate the isotropic
  matrix by any R → unchanged (1e-12). (4) Rotate an orthotropic D with R = Rx(90°)
  and verify D[0,0] swaps with D[2,2] and G rows permute accordingly (exact index
  mapping). (5) A plate of "printed PLA" (E₁ = 2.5 GPa layer-normal vs E₃ = 2.0 GPa):
  smoketest numbers only.
- **Out of scope:** The local coordinate system parsing (M0-06 schema / M2-07
  plumbing), thermal orthotropy (M3 uses conductivity_tensor, separate).

---

### M2-07 — Per-element material orientation plumbing
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M2-06, M1-15
- **Size:** S
- **Goal:** Make the static and modal solvers honor orthotropic materials with a local
  coordinate system, i.e. build `ElasticityTable` with per-element global D.
- **Context:** `ElasticityTable::new(m: &ElementMaterials)` (contracts §10): for each
  resolved material: `Elastic::Isotropic` → `isotropic_d`; `Orthotropic` without
  orientation → identity rotation; with orientation → build R from either explicit
  axes (normalize, Gram-Schmidt if not perfectly orthogonal — error if cross products
  are ~0, tolerance 1e-6) or from `axis`/`angle` (Rodrigues formula). Element stiffness
  in M1-12/M1-15 then uses `table.d[mat_index]` — verify the static driver actually
  indexes by `tet_material[e]` (fix if it hardcoded isotropic).
- **Files to create / modify:** `crates/fema-structural/src/constitutive.rs`
  (`ElasticityTable`), `crates/fema-structural/src/static_solve.rs` (index fix if
  needed), `lib.rs`.
- **Interface:** contracts §10 (`ElasticityTable`).
- **Implementation notes:** The rotation must map LOCAL axes → GLOBAL axes (X rows are
  the local x-axis expressed in global coordinates). Write it down in the doc comment —
  this is the classic transpose bug. Warn once per case when an orthotropic material
  has no orientation (behaves as transverse-isotropic-nothing, i.e. full orthotropic
  along global axes).
- **Acceptance criteria / tests:** Two-element fixture: element 0 isotropic steel,
  element 1 orthotropic with E₁∥x. Uniaxial x load → both elements give the same
  stiffness-driven displacement as an equivalent-E isotropic element (analytical bar
  check within 2% on the coarse mesh). Rotated case: E₁ ∥ z → extension in z is
  governed by E₁ (bar stretched in z, compare tip displacement against E₁-based bar
  theory ±5%).
- **Out of scope:** GUI orientation widgets (M4-12), thermal conductivity rotation
  (M3-01 has its own).

---

### M2-08 — Remote load: distributing (RBE3-style)
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M1-14
- **Size:** S
- **Goal:** `load.type = "remote"` with `coupling = "distributing"` → an equivalent
  linear traction on the face group (decision D9).
- **Context:** Given total force F and moment M_c about reference point c, distribute
  over the group's faces as a linear traction t(x) = F/A + (J⁻¹M_c)×(x−c) where A is
  the total face area and J the area-inertia tensor of the face patch about c
  (J_ij = ∫(r²δ_ij − r_i r_j) dA, r = x−c). Verify: ∫t dA = F and ∫(x−c)×t dA = M_c
  exactly (the cross-product form with J⁻¹ guarantees it for linear t). Evaluate t at
  Tri6 quadrature points (`tri6` rule, contracts §9.1) and accumulate
  `∫ N_i t dA` into the load vector (reuse the surface-integration utilities M1-09).
  Non-planar faces: the formulas still hold (integrals over the actual surface);
  document that J uses the surface metric.
- **Files to create / modify:** `crates/fema-structural/src/loads.rs` (remote branch),
  `lib.rs`.
- **Interface:** Part of `load_vector` (contracts §10). New public helper:
  `pub fn rbe3_traction(face_area: f64, inertia: [[f64;3];3], f: Vec3, m: Vec3, x: Vec3, c: Vec3) -> Vec3`.
- **Implementation notes:** Degenerate face (A = 0 or J singular, det < 1e-12·A³) →
  `StructuralError::DegenerateRemoteGroup{load_index, group}` suggesting a bigger
  group. Warn (`tracing::warn!`) when the group spans multiple disjoint patches —
  legal but usually a user mistake. Keep the exact-equilibrium self-check as a
  `debug_assert` in dev builds.
- **Acceptance criteria / tests:** Flat square face (from the testkit box mesh, one
  z-max face): pure F = (0,0,−500) → traction uniform, corner loads equal, sum equals
  F. Pure M_c = (100,0,0) on the same face → net force zero (∫t dA = 0 within 1e-9
  relative) and the moment integral equals M_c. Static solve of a cantilever with the
  remote load at the free end vs an equivalent beam-theory moment: tip deflection
  within 5% (covered fully in benchmark M2-23 — here just the load-vector tests).
- **Out of scope:** Rigid coupling (M2-09), benchmarks (M2-23).

---

### M2-09 — Remote load: rigid (RBE2-style) coupling
- **Milestone / Crate:** M2 / fema-structural
- **Depends on:** M1-15
- **Size:** M
- **Goal:** `coupling = "rigid"` remote loads via master–slave elimination with 6
  virtual DOFs at the reference point (decision D9, contracts §9.3).
- **Context:** Add 6 virtual dofs per remote load: 3 translations u₀ and 3 rotations θ
  of the reference point. Each face-node dof becomes a slave:
  u(x) = u₀ + θ×(x−c) → for node n at x_n, the tie matrix has, per component c:
  u_c = u₀_c + Σ_k θ_k·ε_ckn (x_n − c)_k. Implement with
  `DofMapBuilder::tie` (contracts §9.3): 3 slave dofs per face node, masters =
  {u₀_c → coef 1} ∪ {θ_k → (r×e_c)_k}. Load application: the total force/moment
  goes on the virtual dofs as consistent loads — transform F/M_c to equivalent loads
  on the slave dofs using the SAME kinematics (f_slave = Bᵀ·[F; M_c]), so `load_vector`
  writes into the reduced vector correctly. After solving, recover the reference-point
  motion from the virtual dofs → `RemotePointResult` (contracts §10: displacement +
  rotation).
- **Files to create / modify:** `crates/fema-structural/src/rbe2.rs`,
  `crates/fema-structural/src/model.rs` (`RemoteCoupling` registration into
  `build_model`), `crates/fema-structural/src/loads.rs` (rigid branch), `lib.rs`.
- **Interface:** contracts §9.3 (`add_virtual`, `tie`), §10 (`RemoteCoupling`,
  `RemotePointResult`). New: `pub fn add_rbe2(b: &mut DofMapBuilder, face_nodes: &[NodeIdx], c: Vec3) -> Result<usize /* first virtual dof */, FemError>` and `pub fn rbe2_loads(...) -> ...` (exact signatures free, keep them in contracts-additive style).
- **Implementation notes:** Pitfalls: (1) a face node that is also prescribed →
  `tie` fails → propagate a clear error (`StructuralError::RbeConflict{load_index,
  node}`). (2) Two remote loads sharing nodes → ties compose fine via DofMap (a slave
  may not be a master — if load A's ref node is load B's face node, error clearly).
  (3) The virtual dofs must be included in the sparsity pattern: `elem_dofs` in
  M1-06 must be extended — for elements containing tied nodes, add the master dofs
  (DofMap::terms already expands Linear ties, so pattern building just works IF the
  element callback consults `terms`; verify). (4) Cholesky on the coupled system must
  stay SPD — the elimination form guarantees it; the static-solve test asserts the
  factorization succeeds with FactorKind::Spd.
- **Acceptance criteria / tests:** Cantilever box (testkit), rigid coupling on the
  free-end face with F at an offset point → reactions at the support satisfy moment
  equilibrium (ΣM = 0 within 1e-8 of the applied moment). Slave displacement of two
  nodes on the face matches the rigid motion u₀ + θ×r within 1e-10 (solve a trivially
  supported case where θ is large enough to see). Pure M_c input → net force on the
  face is zero. Reference point displacement/rotation equals hand-computed rigid body
  values from the support-side reactions.
- **Out of scope:** Distributing coupling (M2-08), benchmark M2-23.

---

### M2-10 — Built-in material library
- **Milestone / Crate:** M2 / fema-core
- **Depends on:** M0-05
- **Size:** S
- **Goal:** `builtin_materials.toml` (embedded) + `MaterialLibrary::builtin()`.
- **Context:** Spec §5.3 built-ins: structural steel, stainless steel 304,
  aluminium 6061-T6, aluminium 7075-T6, copper, PLA, PETG, ABS, nylon (PA12) "and
  others" — add: titanium Ti-6Al-4V, grey cast iron, brass, glass (soda-lime),
  polycarbonate, PEEK. Values: use standard handbook values (document the source in a
  comment; tolerances are your own values so tests just check ranges, e.g.
  steel E = 200–210 GPa). Include yield strength for metals and plastics (PLA ~50 MPa
  tensile etc.), density, plus thermal properties (k, cp, emissivity) where known —
  thermal tasks (M3) consume the same file. Isotropic for all built-ins (orthotropic
  is user territory).
- **Files to create / modify:** `crates/fema-core/src/material/{builtin_materials.toml,library.rs}` (extend), `lib.rs`.
- **Interface:** `MaterialLibrary::builtin() -> Arc<MaterialLibrary>` (contracts §4).
  Same record schema as user files (M0-05).
- **Implementation notes:** `include_str!` the TOML. On parse failure (built-in file
  broken = our bug) panic with a clear message in `builtin()` only — never for user
  files. Add a `const BUILTIN_NAMES` list used by `fema materials list` ordering.
- **Acceptance criteria / tests:** Every built-in parses, has E, ν, ρ > 0; metals have
  yield > 0; steel E in [200, 210] GPa, ν in [0.27, 0.31], ρ in [7700, 7900] kg/m³;
  PLA density < 1300 kg/m³. Names unique case-insensitively. Lookup
  `builtin().get("al6061-t6")` works case-insensitively (spec example uses
  "Al6061-T6").
- **Out of scope:** User config file & CLI (M2-11), thermal property validation (M3).

---

### M2-11 — User materials file & `fema materials`
- **Milestone / Crate:** M2 / fema-cli
- **Depends on:** M2-10, M1-30
- **Size:** S
- **Goal:** Load `~/.config/fema/materials.toml` into every run, and implement
  `fema materials list|show`.
- **Context:** User file has the same schema as built-ins (spec §5.3). Merge rules:
  a user material with the same name OVERRIDES a built-in (warn via tracing);
  lookups are case-insensitive. `fema materials list` prints a table (name, source
  builtin|user, E, ν, ρ, yield); `fema materials show <name>` prints all fields and
  the source file. Missing config file → empty user library, NOT an error. Broken
  file → exit code 2 with path + line info (CaseError style).
- **Files to create / modify:** `crates/fema-core/src/material/library.rs` (merge),
  `crates/fema-cli/src/commands/materials.rs`, `crates/fema-cli/src/cli.rs` (subcommand already stubbed by M1-30).
- **Interface:** `MaterialLibrary::load_user(dirs: Option<&Path>) -> Result<MaterialLibrary, MaterialError>` (None = skip user file, for tests). Contracts §4.
- **Implementation notes:** Use `dirs` crate for the config dir (README table). The
  pipeline's `RunContext`/case loading (M1-28) must use the merged library — verify
  and wire if not. `--config <dir>` CLI flag overrides the default location (useful
  for tests).
- **Acceptance criteria / tests:** `assert_cmd` tests (fixture dir via `--config`):
  list contains steel and a fixture user material; show unknown name → exit 2 with
  "did you mean"; overriding steel changes the shown E; broken TOML → exit 2, message
  contains the file path and the TOML error span.
- **Out of scope:** GUI material editing (M4-12), inline case materials (already M0-17).

---

### M2-12 — Viz basics: colormap & skin extraction
- **Milestone / Crate:** M2 / fema-post
- **Depends on:** M0-04
- **Size:** S
- **Goal:** `fema-post::viz` core: `Colormap`, `ColorScale`, `extract_skin`,
  `SkinMesh` (contracts §12.6).
- **Context:** Colormaps (Viridis, Turbo, CoolWarm, Grayscale): implement Viridis and
  Turbo from the canonical polynomial approximations (Google's Turbo polynomial or
  lookup table of 256 entries generated offline and committed as `const` — prefer the
  table for Turbo, polynomials for Viridis: the known vertex-polynomial fit).
  CoolWarm = the standard diverging blue-white-red (Unlike & Levkowitz coefficients).
  `extract_skin`: boundary faces of the Tet10 mesh = Mesh::tris that have exactly one
  owning tet (contracts §12.6 — Mesh stores `tri_parent` per tri: (tet, local face);
  a tri is on the skin iff its face is not shared). Each Tri6 face → TRI6_SUBTRIS = 4
  linear triangles (corners + edge mids), outward orientation (against the owning
  tet's face winding — fix sign by checking the normal against the tet centroid).
- **Files to create / modify:** `crates/fema-post/src/viz/{mod.rs,colormap.rs,skin.rs}`, `lib.rs`.
- **Interface:** contracts §12.6 (`SkinMesh`, `Colormap::sample/all`, `ColorScale::color/ticks`).
- **Implementation notes:** `ColorScale::ticks(n)`: n+1 "nice" numbers spanning
  [min,max] (1-2-5 style rounding). Colormap endpoints: sample(0) and sample(1) exact.
  Skin from a box mesh must have exactly the 6·k faces of the box. `tri_face` = the
  CAD face tag of the source tri (from Mesh::tri_face).
- **Acceptance criteria / tests:** Colormap monotonic channels on [0,1], endpoints:
  Viridis(0) ≈ (68,1,84), Viridis(1) ≈ (253,231,37) ±3; Turbo(0) ≈ (48,18,59),
  Turbo(1) ≈ (122,4,3) per the published Google Turbo table (assert against the
  committed table itself for exactness — test the SAMPLE function against the table,
  and the table endpoints against the published values). CoolWarm(0.5) is neutral
  grey. `extract_skin` on the testkit box (2×2×2 cells): exact face count 48 Tri6 →
  192 linear tris, 98 unique vertices (6 sides × 2×2 quads × 2 tris each),
  node_of_vertex maps to real mesh nodes. Orientation: every
  triangle normal points away from its parent tet centroid (dot(normal, v − centroid) > 0).
- **Out of scope:** Slicing (M4-07), rasterizer (M2-13).

---

### M2-13 — Software rasterizer for report images
- **Milestone / Crate:** M2 / fema-report
- **Depends on:** M2-12
- **Size:** M
- **Goal:** `render_images` (contracts §14): render contour plots of result fields on
  the skin mesh to PNG, headless and deterministic (decision D6).
- **Context:** A small CPU rasterizer: painter's algorithm over the skin's linear
  triangles after projection by a fixed iso-preset camera set (iso views: +x+y+z and
  3 face views; pick 3: front-top-right iso, x-front, z-top — plus a deformed variant
  when displacement exists). Per-vertex color from `ColorScale` (nodal values,
  Gouraud interpolation or flat — per-vertex barycentric interpolation is easy and
  looks fine). Optional: deformed positions = x + scale·displacement. Draw mesh edges
  optionally (skip — v1 keeps it off for reports). Output PNG via the `png` crate at
  960×720 (4:3) with a color legend bar (10 ticks, min/max labels via a tiny built-in
  5×7 bitmap font — commit it as a const table; no text crates).
- **Files to create / modify:** `crates/fema-report/src/raster.rs`, `lib.rs`,
  `crates/fema-report/src/templates/` (none yet).
- **Interface:** `pub struct ImageOptions { pub width: u32, pub height: u32, pub colormap: Colormap, pub views: u32 /*bitfield*/, pub deformed_scale: Option<f64> }`, `pub fn render_images(rs: &ResultSet, opts: &ImageOptions) -> Result<Vec<ReportImage>, ReportError>` (contracts §14). One image per (step × chosen field): structural → von Mises on the last step (or each mode: mode shapes); thermal → temperature per snapshot (cap at 6 images, evenly spaced); CFD → pressure, velocity.
- **Implementation notes:** Backface culling + z-buffer (simple, deterministic). Depth
  via barycentric z. Normal shading: headlight (dot(n, view)·0.3 + 0.7). If the field
  range is degenerate (max == min) use a mid color. Camera: shared convention with
  the GUI (document target/eye/up in a comment — reuse `fema-gui`? No: report cannot
  depend on gui; duplicate the 30-line orbit math, note it in the doc comment).
- **Acceptance criteria / tests:** Render the testkit box with a synthetic linear
  field: PNG decodes, dimensions right, corner pixels = background (white),
  center pixel is not background, and a warm pixel appears for high values. Snapshot
  test (`insta`) on one small render to catch regressions (128×96, tiny). No panics on
  empty result sets (0 images).
- **Out of scope:** GUI viewport rendering (M4-03 — separate), PDF/HTML embedding
  (M2-15/16), streamline rendering (later, M5-18 report section only lists fields).

---

### M2-14 — Report data model
- **Milestone / Crate:** M2 / fema-report
- **Depends on:** M0-15
- **Size:** M
- **Goal:** `ReportData` + `build_report_data` (contracts §14): turn a results
  directory + case into presentation-ready rows.
- **Context:** Sections: header (case name, analysis label, date, fema version),
  geometry file, mesh stats, quality, materials table (name, source, groups, E, ν, ρ,
  yield, k), BC/load rows (human labels: "Fixed support — mount_holes (2 faces)",
  "Force — top_face: (0, 0, −500) N"), key results with pass/fail, tables (reactions
  per group; modes: n, Hz, participation; heat flows; y+ stats), verdict. Formatting
  helpers: SI with sensible units (mm for small displacements, MPa for stress,
  3 significant digits).
- **Files to create / modify:** `crates/fema-report/src/model.rs`, `lib.rs`.
- **Interface:** contracts §14 (`ReportData`, `MaterialRow`, `KeyValueRow`, `KeyResult`, `ReportTable`, `Verdict`, `build_report_data`).
- **Implementation notes:** All numbers come from `summary.json` (M0-15/M1-27) — never
  recompute physics here. Verdict: for static with yield known → pass/fail on
  required_safety_factor (default 1.5 if `[output] required_safety_factor` absent —
  check schema M0-06; if the field isn't in the schema, add it additively and note
  it). Modal/thermal/CFD → verdict None. Key results per analysis kind per spec §12
  (max displacement, max vM, min SF, max temperature, frequencies table, drag/lift,
  Δp).
- **Acceptance criteria / tests:** Fixture results dir (write one with `ResultsDir` +
  a synthetic static summary): `build_report_data` produces expected key-result labels
  and a pass verdict when SF is high / fail when low. Formatting: 1.234e-5 m →
  "0.01234 mm"; 210e9 → "210 GPa". Round-trip serializable (serde for debugging).
- **Out of scope:** Rendering (M2-15/16), image generation (M2-13 — pipeline composes
  them).

---

### M2-15 — HTML report
- **Milestone / Crate:** M2 / fema-report
- **Depends on:** M2-13, M2-14
- **Size:** M
- **Goal:** `write_html` (contracts §14): self-contained `report/report.html`.
- **Context:** `minijinja` template `templates/report.html.j2`. Self-contained = all
  images inline as base64 `data:` URIs (no external files), inline CSS (small
  stylesheet in the template), print-friendly. Sections in spec §12 order. Status
  badges for pass/fail key results. No JavaScript.
- **Files to create / modify:** `crates/fema-report/src/html.rs`, `templates/report.html.j2`, `lib.rs`.
- **Interface:** `pub fn write_html(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError>` (contracts §14).
- **Implementation notes:** Template receives the pre-formatted strings from
  `ReportData` — keep logic in Rust, not Jinja (only loops/ifs in the template).
  Escape everything (minijinja auto-escape on). Images: `ReportImage::file_name` maps
  to the data URI; cap total HTML size warning at 50 MB (`tracing::warn!`).
- **Acceptance criteria / tests:** Fixture `ReportData` with one 8×8 PNG: output HTML
  parses (well-formed enough: tags balanced via a simple check or `scraper`-free
  manual assertions), contains case name, one `data:image/png;base64,` URI, pass/fail
  badge text, and the reactions table rows. Insta snapshot on a minimal report
  (stable, deterministic).
- **Out of scope:** PDF (M2-16), pipeline wiring (M2-17).

---

### M2-16 — PDF report via Typst
- **Milestone / Crate:** M2 / fema-report
- **Depends on:** M2-13, M2-14
- **Size:** M
- **Goal:** `write_pdf` (contracts §14): `report/report.pdf` from the same
  `ReportData` (spec §12), Typst as a library (decision D5).
- **Context:** Render a Typst source template (`templates/report.typ.j2` via
  minijinja → `.typ` string) with `typst-as-lib` + `typst-pdf`, fonts embedded at
  compile time (feature `typst-kit-embed-fonts`). Images via Typst's `image::decode`
  from the in-memory PNG bytes. Behind cargo feature `pdf` (default on); with the
  feature off, `write_pdf` returns `ReportError::Unavailable("built without pdf feature")`.
- **Files to create / modify:** `crates/fema-report/src/pdf.rs`, `templates/report.typ.j2`, `Cargo.toml` (features), `lib.rs`.
- **Interface:** `pub fn write_pdf(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError>` (contracts §14).
- **Implementation notes:** Keep the .typ generation intermediate available for
  debugging: write `report/report.typ` next to the PDF (do not delete — useful bug
  reports). Escape Typst special chars (`#`, `$`, `@`) in user strings. Page: A4,
  margins 2 cm, header with case name, page numbers. Table styling via a simple
  `#table` helper in the template preamble. Risk per D5: if typst-as-lib 0.17's API
  differs from these notes, follow its docs.rs examples — the contract is only
  `write_pdf`'s signature.
- **Acceptance criteria / tests:** Fixture report (small, one image): output starts
  with `%PDF-`, is non-trivially sized (> 20 KB with fonts), and page count ≥ 2
  (parse via a minimal `/Type /Page` count or the `pdf` crate as a dev-dependency —
  counting with `strings`-like scan is fine). Feature-off build compiles and returns
  the Unavailable error.
- **Out of scope:** HTML (M2-15), pagination niceties.

---

### M2-17 — Report stage + `fema report`
- **Milestone / Crate:** M2 / fema-pipeline
- **Depends on:** M2-15, M2-16, M1-31
- **Size:** S
- **Goal:** Wire report generation into the pipeline (`[output] report = ["html",
  "pdf"]`) and implement `fema report <results-dir>`.
- **Context:** After a successful run stage, if the case requests reports: load the
  result set from `ResultsDir` (M0-15), build `ReportData` (M2-14), render images
  (M2-13) into `report/images/`, write HTML/PDF (M2-15/16), and update the manifest's
  `report_files` (contracts §12.4). `fema report <results-dir>` regenerates from an
  existing directory: it reads `case.toml` (copied there by the store, contracts
  §12.4) + summary — `regenerate_report` in contracts §15.
- **Files to create / modify:** `crates/fema-pipeline/src/report_stage.rs`, `crates/fema-cli/src/commands/report.rs`, `lib.rs`.
- **Interface:** `regenerate_report(results_dir, formats, ctx)` (contracts §15). The `run` path composes the same function.
- **Implementation notes:** Report generation must be skippable (`[output] report = []`)
  and must not fail the whole run if PDF fails: log the error, keep the HTML, mark
  the run as partially successful (exit code still 0, `tracing::error!` + summary
  note). Report of a case with `verdict = fail` must still exit 0 (the user decides).
- **Acceptance criteria / tests:** Integration test: run a tiny case (testkit mesh
  via `[geometry] file = "x.msh"`, decision D8) with `report = ["html","pdf"]` →
  files exist, manifest lists them. Second call to `fema report` on the same dir
  regenerates without solving (assert a solve artifact timestamp unchanged vs report
  timestamp changed — or simply that it works offline). PDF failure injection
  (feature off) → run succeeds, error logged.
- **Out of scope:** Viewport-sourced images (M4-25).

---

### M2-18 — Pipeline: modal, orthotropic & remote loads
- **Milestone / Crate:** M2 / fema-pipeline
- **Depends on:** M2-05, M2-07, M2-08, M2-09, M1-29
- **Size:** S
- **Goal:** Extend the pipeline structural stage so `analysis = "structural.modal"`
  and static cases with orthotropic/remote features run end-to-end.
- **Context:** The M1-29 stage dispatches on `AnalysisKind`; add the modal branch:
  solve_modal (M2-03) → participation (M2-04) → packaging (M2-05) → VTK (M1-19) →
  summary.json. Static path needs no branch change for orthotropic/remote (they flow
  through `load_vector`/`ElasticityTable`) — just verify and add integration tests.
  VTU per mode already handled by M1-19's multi-step writer.
- **Files to create / modify:** `crates/fema-pipeline/src/structural.rs`, integration test file.
- **Interface:** No new public API (extension of `run`).
- **Implementation notes:** Modal runtimes can be long: report progress through ctx
  (contracts §6) per stage. Modal + `[output] vtk` → one VTU per mode (naming
  `mode_001.vtu`, contracts §12.4). Validate early: `[modal] modes` ≤ 0 or shift_hz ≤ 0
  → CaseError from validation (add to M0-07's rules additively if missing).
- **Acceptance criteria / tests:** End-to-end modal run on the testkit box (fixed
  base) with `[geometry] file = "x.msh"`: `.results/` contains `mode_*.vtu`,
  summary.json has 6 modes with ascending positive frequencies, first elastic mode
  within 10% of the analytic free-free… (fixed box: use the rod check from M2-03 on a
  1×1×4 mesh instead — assert < 5%). Static case with remote load + orthotropic
  material runs and its summary contains `remote_points`.
- **Out of scope:** GUI (M4), reports of modal (M2-17 handles generically via
  summary).

---

### M2-19 — CalculiX .inp exporter
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M0-16, M1-14
- **Size:** M
- **Goal:** Export a structural FemInput as a CalculiX input deck for cross-checks
  (spec §13.2).
- **Context:** CalculiX (ccx) reads Abaqus-style .inp: `*NODE` (id, x, y, z),
  `*ELEMENT, TYPE=C3D10` (Tet10, SAME node ordering as Gmsh — CalculiX C3D10 uses
  corner 0-1-2-3 then edges 01,12,20,03,13,23 i.e. our order contracts §2.1 — assert
  with a single-element test, see below), `*MATERIAL, *ELASTIC, *DENSITY`,
  `*SOLID SECTION`, `*BOUNDARY` (node sets per support), `*NSET`/`*ELSET` for groups,
  loads: `*CLOAD` (concentrated), `*DLOAD` (pressure — NEGATIVE of our pressure sign:
  CalculiX pressure acts INTO the face, we define positive pressure pushing on the
  face… document: ccx `P` is compressive on the element, so export `−p`), gravity via
  `*DLOAD` with `GRAV`. Static: `*STATIC`. Remote loads: NOT exported in v1
  cross-checks (note in the test file why: ccx has no direct RBE3; equivalent loads
  could differ).
- **Files to create / modify:** `crates/fema-validation/src/calculix.rs` (exporter half), `tests/fixtures/`.
- **Interface:** `pub fn write_inp(input: &FemInput, path: &Path) -> Result<(), CalculixError>` — dev-crate public API.
- **Implementation notes:** Nodes 1-based, elements 1-based. Node sets: fixed/pinned
  support node sets (`*NSET,NSET=fixed_mount_holes`), loaded faces → element faces for
  pressure use `*DLOAD` with face identifiers `P<local_face>` — for C3D10 faces use
  the S# convention (S1 = face opposite node 1 …). Map our local face index (contracts
  §2.1 tet face table) to ccx S# — verify with a one-tet pressure test (below).
  Units: ccx is unit-free; our SI passes through (m, Pa, N).
- **Acceptance criteria / tests:** (1) Single C3D10 tet, all corners fixed, one face
  pressure: run ccx (feature `test-calculix`) and check the reaction force equals
  p·A — this validates the S# mapping. (2) Snapshot test of a generated deck for the
  box fixture (insta, no ccx needed). (3) Deck parses back: node/element counts match
  the mesh.
- **Out of scope:** Parsing results (M2-20), thermal export (Elmer handles that).

---

### M2-20 — CalculiX runner & .dat parser
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M0-11, M2-19
- **Size:** S
- **Goal:** Run `ccx` on a deck and parse requested outputs from the `.dat` file.
- **Context:** The deck must `*NODE FILE`/`*EL PRINT`-style blocks: we add `*NODE
  PRINT, NSET=NALL` → `U` (displacements) and `*EL PRINT, ELSET=ALL` → `S` (stress at
  integration points), plus `*NODE PRINT` reaction forces `RF` for support sets. ccx
  writes `job.dat` (framed ASCII: block headers with meta data lines). Parse into
  per-node displacement / per-integration-point stress maps. Run through
  `fema_core::process::run_streaming` with `Tool::Calculix` (contracts §7), feature
  `test-calculix`.
- **Files to create / modify:** `crates/fema-validation/src/calculix.rs` (runner/parser half).
- **Interface:** `pub struct CalculixResult { pub displacement: Vec<Vec3>, pub stress_gp: Vec<[f64;6]>, pub gp_elems: Vec<u32> }`; `pub fn run_calculix(inp: &Path, ctx: &RunContext) -> Result<CalculixResult, CalculixError>`.
- **Implementation notes:** ccx exit code 201 = input error; surface stderr. The .dat
  block format: each block starts with lines of meta (field, step) then columns —
  parse robustly by header keywords, not positions. Integration-point stress ordering
  per ccx docs (4 GP per tet face-layered: C3D10 has 4 GP) — keep the raw order, the
  cross-check tests average per element.
- **Acceptance criteria / tests:** Fixture .dat files (committed, from a real ccx run
  — one static job) parse without ccx installed (parser unit tests). With
  `test-calculix`: cantilever deck → max tip displacement matches our solver's
  (within 2%, the cross-check itself is M2-21; here just "parses and is finite").
- **Out of scope:** Cross-check assertions (M2-21), modal ccx runs (`*FREQUENCY` —
  stretch goal, note as future work).

---

### M2-21 — CalculiX cross-check tests
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M2-20, M2-03, M0-12, M0-13
- **Size:** M
- **Goal:** Spec §13.2: structural models compared against CalculiX, < 2% on key
  quantities for converged meshes.
- **Context:** Cases (testkit meshes, no gmsh needed): (1) cantilever box, tip force →
  tip displacement; (2) Lamé cylinder (M0-13 annulus mesh), internal pressure → hoop
  stress & radial displacement; (3) plate with hole (gmsh-gated variant) — keep it
  feature-gated `test-gmsh` AND `test-calculix`. Same mesh bytes feed both solvers
  (that's the point): our `.msh` → `write_inp`. Compare: max displacement magnitude
  (L2 norm field), max von Mises (nodal), reaction total.
- **Files to create / modify:** `crates/fema-validation/tests/calculix_crosscheck.rs`.
- **Interface:** Tests only (`#[cfg_attr(not(feature = "test-calculix"), ignore = ...)]` per README conventions).
- **Implementation notes:** Tolerance: 2% on displacement and reactions for the box
  and Lamé cases (both solvers converge there); von Mises nodal averages can differ
  more due to smoothing — compare the 95th percentile instead, tolerance 5% (document
  why). Print a small comparison table with `println!` in tests (allowed in tests).
- **Acceptance criteria / tests:** Both cases pass at the stated tolerances when both
  features are enabled; skipped cleanly otherwise. A deliberately corrupted export
  (unit test) produces a ccx input error → our error path is exercised.
- **Out of scope:** CI wiring (M2-25), thermal (Elmer, M3-20).

---

### M2-22 — Benchmark: modal cantilever & SS plate
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M2-04, M0-12, M0-14
- **Size:** M
- **Goal:** Spec §13.1 modal benchmarks with mesh convergence.
- **Context:** (1) Cantilever beam (slender, L/h = 10), fixed-free: f₁ = 1.875²/(2π) ·
  √(EI/(ρA L⁴)) (with E, I = bh³/12, ρA); f₂ ≈ 6.267²/(2π)·√(EI/(ρA L⁴)). 3D solid
  adds shear/ST effects — expect up to ~3% high for L/h = 10 at f₁, more at f₂; use
  tolerance 3% on f₁, 8% on f₂, and REQUIRE improvement under refinement (M0-14
  convergence helper). (2) Simply-supported square plate, thin-plate reference
  f₁ = (π/2)·√(D/(ρt))·((1/a² + 1/b²)) with D = Et³/(12(1−ν²)), a = b. Our solid mesh
  with t/a = 0.05: supports applied on the mid-plane edge nodes only (z-fixed on the
  two x-edges' mid-layer… implement SS as: all edge nodes fixed in the vertical
  direction only + minimal in-plane constraint to kill rigid modes — document the
  exact constraint recipe in the test). Tolerance 5%.
- **Files to create / modify:** `crates/fema-validation/tests/modal_benchmarks.rs`.
- **Interface:** Tests only. Use `fema_testkit::convergence` (M0-14) for the
  refinement series.
- **Implementation notes:** Free-free check too: un-supported box must yield 6 rigid
  modes flagged `rigid` before the first elastic mode — cheap, catches DofMap bugs.
  Keep the coarsest mesh under ~2 s in release mode (validation tests run release in
  CI).
- **Acceptance criteria / tests:** Frequencies within stated tolerances; error
  decreases monotonically (or near-monotonically — allow one non-improving
  refinement step, document) over ≥ 3 refinements; mode shapes orthogonal (M:
  φ₁ᵀMφ₂ ≈ 0).
- **Out of scope:** CFD and thermal benchmarks.

---

### M2-23 — Benchmark: remote moment on cantilever
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M2-08, M2-09, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: remote moment on a cantilever vs beam theory.
- **Context:** Cantilever box (testkit), remote load at the free end: pure moment
  M = (0, ±M, 0) via (1) distributing coupling (M2-08) and (2) rigid coupling (M2-09).
  Reference: tip deflection from bending w = M·L²/(2EI); root bending stress σ =
  M·c/I. Both couplings must agree with theory within 3% (bending-dominated box with
  enough elements through the thickness — 4 layers minimum) and with EACH OTHER within
  2% (the couplings differ only in higher-order distribution effects).
- **Files to create / modify:** `crates/fema-validation/tests/remote_moment_benchmark.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Also test force+moment combined (offset point load =
  F·d equivalent): tip deflection matches superposition within 3%. Sanity: reactions
  at the fixed end must balance the applied F and M exactly (1e-6 relative — this
  checks the load vector, not the discretization).
- **Acceptance criteria / tests:** All three checks above, with a 3-refinement
  convergence series (M0-14) showing error decrease for the distributing case.
- **Out of scope:** RBE benchmark on curved faces.

---

### M2-24 — Benchmark: rotated orthotropic bar
- **Milestone / Crate:** M2 / fema-validation
- **Depends on:** M2-07, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §5.1/§6: orthotropic bar with a user-defined local coordinate system,
  checked against an equivalent rotated isotropic solution.
- **Context:** Bar along x, orthotropic with E₁ = E₂ = E₃ = E, G, ν set isotropic-equivalent
  BUT rotated 30° about z, loaded axially in x: a truly isotropic-equivalent
  orthotropic gives IDENTICAL results to the isotropic case regardless of rotation
  (isotropy is rotation-invariant) — this isolates the rotation plumbing. Second
  case: genuinely orthotropic (E₁ ≠ E₂) with material axis 1 along z, loaded in
  z-compression: stiffness governed by E₁; compare against bar theory δ = F·L/(E₁·A)
  within 3%.
- **Files to create / modify:** `crates/fema-validation/tests/orthotropic_benchmark.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Orientation through the case-file path (inline material
  with orientation) to also exercise the M0-06 schema round-trip, not just the Rust
  API.
- **Acceptance criteria / tests:** Isotropic-equivalence: max |u_iso − u_ortho_rotated|
  / max|u_iso| < 1e-3 (discretization identical, so should be ~1e-12; allow solver
  noise). Orthotropic axial: within 3%. Convergence series for the second case.
- **Out of scope:** Shear-coupling benchmarks (off-axis laminates — v2).

---

### M2-25 — CI: CalculiX job
- **Milestone / Crate:** M2 / workspace
- **Depends on:** M2-21, M1-36
- **Size:** S
- **Goal:** `.github/workflows/ci.yml` job running the CalculiX cross-checks.
- **Context:** Ubuntu runner: `sudo apt-get install -y calculix-ccx`. Enable
  `test-calculix` (and `test-gmsh` for the plate case). Runs on PRs touching
  fema-structural/fema-validation, nightly otherwise (decision D18).
- **Files to create / modify:** `.github/workflows/ci.yml`.
- **Interface:** Job `calculix`: `cargo test --release -p fema-validation --features test-calculix` (plus gmsh feature for the gated case) with `ccx --version` printed first.
- **Implementation notes:** Cache ccx install? It's an apt package — no caching needed.
  `timeout-minutes: 45`. Mark the job `continue-on-error: false` — a cross-check
  regression blocks merge.
- **Acceptance criteria / tests:** Workflow YAML valid; the job passes locally with
  `act`-style invocation or documented manual steps.
- **Out of scope:** Elmer (M3-21), OpenFOAM (M5-22).
