# M3 — Thermal

What this milestone delivers: steady-state and transient conduction on Tet10 meshes,
convection, nonlinear radiation to ambient, volumetric/surface heat sources, heat-flux
recovery, per-group boundary heat flows, probe points, the thermal benchmarks and the
Elmer cross-checks. Read `README.md` → "Conventions" and `contracts.md` first (the
thermal API is contracts §11; sign conventions at the top of §11 matter). Reuses M1
infrastructure: `DofMap`, assembly (M1-06/07), linear solver (M1-08), integration
utilities (M1-09), Tri6 face geometry (M1-03).

---

### M3-01 — Thermal conductivity element matrix
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M1-04, M0-05
- **Size:** S
- **Goal:** `element_conductivity` and `conductivity_tensor` (contracts §11).
- **Context:** K_e = ∫ Bᵀ_t k B_t dV where B_t is the 3×10 matrix of shape-function
  gradients (∇N_i) and k is the 3×3 conductivity tensor in GLOBAL axes — isotropic
  k·I or Rᵀ diag(k₁,k₂,k₃) R (R from the material's local orientation, same
  convention as M2-07: rows are local axes in global coordinates). Integrate with the
  tet4 rule. `conductivity_tensor` reads the `ResolvedMaterial`'s thermal properties
  (contracts §4): isotropic `k` or orthotropic `k1,k2,k3` + orientation.
- **Files to create / modify:** `crates/fema-thermal/src/conductivity.rs`, `lib.rs`.
- **Interface:** contracts §11: `conductivity_tensor(m: &ResolvedMaterial) -> Result<[[f64;3];3], ThermalError>`, `element_conductivity(coords: &[Vec3;10], k: &[[f64;3];3]) -> Result<SMatrix<f64,10,10>, FemError>`.
- **Implementation notes:** Missing conductivity → `ThermalError::MissingProperty{material, property: "k"}`. Negative-jacobian check as in M1 (delegate to `tet10_point`). Sum of K_e rows must be zero (constant temperature field ⇒ zero heat flow) — use as a dev_assert.
- **Acceptance criteria / tests:** Unit reference tet, k = I: K_e equals the 3D
  Laplacian stiffness of the Tet10 (compare against a known-value test computed with
  an independent dense quadrature in the test itself — recompute with tet14, agree
  within 1e-9 relative since the integrand is degree 4 ≤ 5). Row sums < 1e-12.
  Anisotropic: k = diag(10,1,1) rotated by Rx(90°) → K[0,0]-block and K[2,2]-block
  swap (same index test style as M2-06). Isotropic-material path equals tensor path
  with k·I.
- **Out of scope:** Assembly (M1-07), convection faces (M3-04).

---

### M3-02 — Thermal capacity matrix
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M1-04
- **Size:** S
- **Goal:** `element_capacity` (contracts §11): consistent heat-capacity matrix
  C_e = ∫ ρ·c_p·NᵀN dV.
- **Context:** Identical structure to the structural mass matrix (M2-01) but with
  ρ·c_p as the coefficient. tet14 rule (decision D3 — same rank-deficiency argument;
  contracts §9.1 note). Needs density AND specific heat; missing either →
  `ThermalError::MissingProperty{material, property}` naming `"density"` or `"cp"`.
- **Files to create / modify:** `crates/fema-thermal/src/capacity.rs`, `lib.rs`.
- **Interface:** contracts §11: `element_capacity(coords: &[Vec3;10], rho_cp: f64) -> Result<SMatrix<f64,10,10>, FemError>`.
- **Implementation notes:** Keep the signature per contracts (`rho_cp` product); the
  caller (M3-07) resolves ρ·c_p per element from `ElementMaterials`. Symmetry +
  positive-definiteness checks as in M2-01.
- **Acceptance criteria / tests:** Constant-temperature vector T = (1,…,1):
  Tᵀ C T = ρ·c_p·V exactly (1e-12). PD check. Equivalence with
  `fema_structural::element_mass` when ρ·c_p = ρ (both tet14) — cross-crate test
  proving the shared quadrature.
- **Out of scope:** Time integration (M3-07).

---

### M3-03 — Thermal Dirichlet & source/flux loads
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M1-05, M1-09, M0-16, M0-17
- **Size:** S
- **Goal:** Prescribed-temperature handling and the load vector for heat flux,
  surface heat and volumetric heat sources (contracts §11 `thermal_loads`).
- **Context:** (1) `bc.type = "fixed_temperature"`: prescribe nodal dofs of the
  group's nodes via `DofMapBuilder::prescribe` (contracts §9.3). (2) `load.type =
  "heat_flux"`: surface load ∫ N_i·q dA over the group's Tri6 faces with the tri6
  rule (q > 0 INTO the body, contracts §11 sign convention). (3) `load.type =
  "surface_heat"`: total power P over the group → uniform traction P/A. (4)
  `load.type = "volume_heat"` (W/m³ on a body group): ∫ N_i·q_vol dV with tet4 rule.
- **Files to create / modify:** `crates/fema-thermal/src/bcs.rs`, `lib.rs`.
- **Interface:** `thermal_loads(input, model) -> Result<Vec<f64>, ThermalError>` (contracts §11); Dirichlet application happens through the DofMap at `build_thermal_model` time (M3-06 owns the builder; this task provides `pub fn prescribe_fixed_temperature(input: &FemInput, b: &mut DofMapBuilder) -> Result<(), ThermalError>`).
- **Implementation notes:** Insulated (zero-flux) faces need NO contribution — the
  natural BC is the default; document this in the module docs. Conflicting fixed
  temperatures on one node (two BCs, different T) → `ThermalError::ConflictingBc{node, first, second}` (DofMapBuilder::prescribe already errors — map it). Surface heat over a
  group with A = 0 → error naming the group.
- **Acceptance criteria / tests:** Uniform flux q on one face of the box: total
  applied power Σf = q·A (1e-9). Surface heat P = 10 W → Σf = 10 exactly. Volume
  heat q_v over the full body → Σf = q_v·V_total. Two conflicting fixed-T BCs →
  clean error naming both case entries. Flux on a nonexistent group → validation
  error (already M0-07; assert the message names `load[0].group`).
- **Out of scope:** Convection/radiation faces (M3-04/05 — they are matrix
  contributions, not pure loads).

---

### M3-04 — Convection face matrix & load
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M1-03, M1-01
- **Size:** S
- **Goal:** Convection BC on face groups: h·(T − T∞) contributes K_c = h·∫N Nᵀ dA and
  f_c = h·T∞·∫N dA (contracts §11, `face_mass`, `face_load`).
- **Context:** Face integrals over the group's Tri6 faces with the tri6 rule:
  `face_mass(coords, coef = h)` adds to K (symmetric, makes the system BETTER
  conditioned), `face_load(coords, value = h·T∞)` adds to the RHS. Sign check:
  steady energy — outflow h(T−T∞) > 0 for T > T∞ must REDUCE T, i.e. K_c enters K
  and f_c = h·T∞·∫N enters the RHS (K·T = f with both terms positive-coefficient).
- **Files to create / modify:** `crates/fema-thermal/src/convection.rs`, `lib.rs`.
- **Interface:** contracts §11 (`face_mass`, `face_load`). New: `pub struct ConvectionContrib { pub k_face: SMatrix<f64,6,6>, pub f_face: [f64;6] }`; `pub fn convection_face(coords: &[Vec3;6], h: f64, t_amb: f64) -> ConvectionContrib`.
- **Implementation notes:** h ≤ 0 → `ThermalError::InvalidBc{group, reason: "h must be positive"}`. The face-mass matrix is element-local: assemble it into the global pattern like an element (its dofs are the 6 face nodes — include them in the pattern via the elem_dofs callback).
- **Acceptance criteria / tests:** Flat Tri6 of area A, uniform h: Σ K_c = h·A·(onesᵀones consistency — sum of all entries = h·A·(∫N)²… assert the simpler identity: K_c·1 = h·A·1 (constant field reproduces the lumped outflow), 1e-12). f_face sums to h·T∞·A. A 1D slab steady solve with convection on both sides (testkit box, thin in x) matches the analytic two-resistance solution T_center within 2%: T_center = (T∞₁·R₂ + T∞₂·R₁)/(R₁+R₂)-style — full check in M3-13; here unit-level only.
- **Out of scope:** Radiation (M3-05), solving (M3-06).

---

### M3-05 — Radiation residual & tangent
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M1-03, M1-01
- **Size:** S
- **Goal:** `radiation_face` (contracts §11): the nonlinear radiation-to-ambient BC
  q_out = ε·σ·(T⁴ − T_amb⁴) with its Newton tangent.
- **Context:** Surface integral over Tri6 faces with the tri6 rule. Per face:
  residual r_i = ∫ N_i·ε·σ·(T⁴ − T_amb⁴) dA (OUTFLOW, contracts §11: positive =
  leaving; the solver SUBTRACTS it from the load-side — fix the convention in
  M3-06 by writing R(T) = K·T + C_terms − f and adding r here) and tangent
  J_ij = ∫ N_i·ε·σ·4·T³·N_j dA (both with the face_mass-style integral, T varying
  over the face via shape functions). σ = 5.670374419e-8 W/m²K⁴ (exact 2019 SI value
  as a const).
- **Files to create / modify:** `crates/fema-thermal/src/radiation.rs`, `lib.rs`.
- **Interface:** contracts §11: `radiation_face(coords: &[Vec3;6], t_nodes: &[f64;6], eps: f64, t_amb: f64) -> ([f64;6], SMatrix<f64,6,6>)`.
- **Implementation notes:** Guard T³ for T ≤ 0 (absolute temperatures): if any nodal
  T ≤ 0 during Newton → `ThermalError::NegativeTemperature{node, value}` (physical
  nonsense; surface it). ε ∈ [0,1] validated at case level (M0-07) and here
  (defensive). Linearization is exact (T⁴ is the model); Newton should converge
  quadratically — the steady solver test verifies iteration counts.
- **Acceptance criteria / tests:** Uniform T over the face (all 6 nodes equal T):
  residual sums to ε·σ·(T⁴ − T_amb⁴)·A exactly and tangent to 4ε·σ·T³·A·(∫NNᵀ-consistency:
  J·1 = 4εσT³·A·1), 1e-12. Finite-difference check: perturb one nodal T by 1e-6 K,
  (r(T+δ)−r(T−δ))/(2δ) vs the tangent column, agree 1e-4 relative. T = T_amb →
  residual ≈ 0 (1e-12·ε·σ·T⁴).
- **Out of scope:** View factors (non-goal, spec §2), solving (M3-06).

---

### M3-06 — Steady-state thermal solver (linear + Newton)
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M3-01, M3-03, M3-04, M3-05, M1-07, M1-08
- **Size:** M
- **Goal:** `build_thermal_model` + `solve_steady` (contracts §11).
- **Context:** Assemble K = Σ K_e (M3-01) + convection (M3-04) into the global
  pattern; RHS from `thermal_loads` (M3-03) + convection ambient loads. WITHOUT
  radiation: single Cholesky solve (`SparseFactor::factorize(Spd)` — K is SPD thanks
  to either prescribed T or at least one convection/radiation BC; a fully insulated
  model with no prescribed T → `ThermalError::Underconstrained` hinting "add a fixed
  temperature or convection BC"). WITH radiation: Newton — iterate T_{k+1} =
  solve(K + J_rad(T_k), f − r_rad(T_k)) until ‖ΔT‖_∞ < tol_abs + tol_rel·‖T‖_∞
  (defaults 1e-8 K absolute, 1e-10 relative), max 20 iterations, report
  `newton_iterations`. Cancellation between iterations (contracts §6).
- **Files to create / modify:** `crates/fema-thermal/src/{model.rs,steady.rs}`, `lib.rs`.
- **Interface:** contracts §11: `build_thermal_model`, `thermal_loads` (if not done in M3-03), `solve_steady` returning `(ThermalModel, SteadySolution)`.
- **Implementation notes:** Reuse ONE sparsity pattern across Newton iterations;
  refactorize each iteration (radiation changes J). K-only factorization can be
  reused if no radiation — detect at BC scan. Re-factorize count and timings go into
  `SolveStats`. Progress: ctx.report("assemble"), ("newton", iter). DofMap: thermal
  dofs = nodes (contracts §9.3); no virtual dofs.
- **Acceptance criteria / tests:** (1) Slab 1D: 0.1 m thick, k = 50, T fixed 400 K /
  300 K on the two faces → linear T, center 350 K ± 0.1 K on a 1×1×8 mesh; flux
  magnitude = k·ΔT/L = 50 000 W/m² (checked properly in M3-08's tests, here via
  K·T balance). (2) Convection+radiation on a small block: Newton converges ≤ 5
  iterations (quadratic convergence sanity), and turning ε = 0 reproduces the linear
  answer to 1e-10. (3) Underconstrained (all insulated, no fixed T) → clean error
  with the hint. (4) Prescribed-T-only model solves (SPD via Dirichlet).
- **Out of scope:** Transient (M3-07), flux recovery (M3-08), heat flows (M3-09).

---

### M3-07 — Transient θ-scheme solver (BE/CN)
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M3-06, M3-02
- **Size:** M
- **Goal:** `solve_transient` (contracts §11): implicit time integration, backward
  Euler default, Crank–Nicolson optional (spec §7.1), fixed time step.
- **Context:** θ-scheme: (C + θ·Δt·K_eff)·T_{n+1} = (C − (1−θ)·Δt·K_eff)·T_n +
  Δt·(θ·f_{n+1} + (1−θ)·f_n), where K_eff includes convection contributions and f
  excludes them (convection is a K-type term; radiation is nonlinear → include its
  tangent in K_eff and residual per sub-step with an inner Newton — v1 simplification:
  re-linearize radiation each time step, iterate the θ-step to convergence with the
  same 1e-8 K tolerance; document). θ = 1 backward Euler, θ = 0.5 CN
  (`scheme = "crank_nicolson"`); CN can oscillate for large Δt — warn if
  Δt > 2·τ_min/… (practical check: warn when the CN amplification factor goes
  negative: Δt > 2/(λ_max of C⁻¹K) — estimating that is costly; instead warn when CN
  produces any node change > 50 K in one step, a pragmatic tripwire). Snapshots at
  `[time] output_times` (or evenly: default ≈ 20 snapshots), probes every step
  (contracts §11 `TransientSolution`).
- **Files to create / modify:** `crates/fema-thermal/src/transient.rs`, `lib.rs`.
- **Interface:** contracts §11: `solve_transient` returning `(ThermalModel, TransientSolution)`.
- **Implementation notes:** Factorize (C + θΔtK) ONCE when linear (no radiation) —
  the big win; with radiation, refactorize per step after the inner Newton converges
  in ≤ 2 rounds typically. C assembled once (tet14 via M3-02). Mass-scaling: C can be
  singular-ish for badly shaped elements — no action, Cholesky of the shifted sum is
  fine. Start T₀ = uniform `initial_temperature` (case `[time]`, contracts §5).
  Cancellation per step. Progress every step (ctx.report with step/total, contracts §6).
  Number of steps can be huge — cap snapshots in memory, write snapshots incrementally
  to the ResultsDir is OUT of scope here (M3-11 holds everything; fine for v1 sizes —
  note the memory profile in the doc comment).
- **Acceptance criteria / tests:** (1) Lumped cooling: small block with convection
  everywhere, Bi ≪ 1 (h·L/k small): T(t) = T_amb + (T₀−T_amb)·exp(−hA/(ρcV)·t) —
  match within 2% at 5 sample times (BE lags: Δt small vs τ). (2) Energy balance:
  ∫(ρc·dT/dt)dV over the run equals net boundary heat flow (M3-09) within 1% (BE) /
  0.5% (CN). (3) BE with Δt = 10·τ still stable (no overshoot below T_amb); CN with
  the same Δt trips the oscillation warning. (4) Steady-state end point: running to
  t → 5τ matches `solve_steady` within 0.5%.
- **Out of scope:** Adaptive time stepping (fixed step per spec), radiation-view
  factors.

---

### M3-08 — Heat flux recovery
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M3-01
- **Size:** S
- **Goal:** `recover_heat_flux` (contracts §11): nodal heat-flux vectors q = −k·∇T.
- **Context:** Same recipe as stress recovery (M1-16, decision D15): per element,
  per Gauss point (tet4) compute q_gp = −k·∇T (gradients from `tet10_point`, k from
  `k_tensors` of the ThermalModel — already global-axes per material), extrapolate
  Gauss → corners (4×4 matrix, reuse M1-16's helper if it's public, else duplicate
  the 12-line matrix), mid-nodes = average of their edge corners, then nodal average
  weighted by element volume.
- **Files to create / modify:** `crates/fema-thermal/src/flux.rs`, `lib.rs`.
- **Interface:** contracts §11: `recover_heat_flux(input, model, t) -> Result<Vec<Vec3>, ThermalError>`.
- **Implementation notes:** Reuse M1-16's extrapolation helper — promote it to a
  shared `fema-fem` utility (`pub fn gauss_to_nodes`) instead of duplicating; that is
  an ADDITIVE contracts change (note it in the task report). For the 1D slab the
  recovered flux must be constant through the thickness — the classic recovery
  quality check.
- **Acceptance criteria / tests:** Slab steady case (M3-06 fixture): every node's
  |q| = k·ΔT/L within 1%, direction ±x. Zero-flux (insulated) faces of that slab:
  recovered q·n ≈ 0 within 2% there (recovery is not exact at Neumann boundaries —
  document the expected wiggle). Uniform T field → q = 0 exactly.
- **Out of scope:** Boundary heat flows (M3-09 — different computation, uses
  residuals), VTU (M3-11).

---

### M3-09 — Boundary heat flow per group
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M3-06
- **Size:** M
- **Goal:** `boundary_heat_flows` (contracts §11): total heat flow through each
  boundary group, sign convention positive = LEAVING the body.
- **Context:** Two paths: (1) prescribed-T faces — compute the reaction-style flow
  from the residual: assemble element "heat reactions" r = K_e·T_e − f_e restricted to
  prescribed dofs of the group (use `fema_fem::element_residual`, contracts §9.4,
  with the thermal element callback), sum per group; (2) convection/radiation/flux
  faces — integrate the boundary term directly: flux faces: −∫q dA (applied into
  body ⇒ leaving = −P_applied); convection: ∫h(T−T∞) dA with T from the solution
  (tri6 rule, exact evaluation); radiation: ∫εσ(T⁴−T_amb⁴) dA. Return one
  `GroupHeatFlow` per BC entry (bc_type strings: `fixed_temperature`, `heat_flux`,
  `convection`, `radiation`).
- **Files to create / modify:** `crates/fema-thermal/src/heat_flow.rs`, `lib.rs`.
- **Interface:** contracts §11: `boundary_heat_flows(input, model, t) -> Result<Vec<GroupHeatFlow>, ThermalError>`.
- **Implementation notes:** Energy balance is the acceptance test: for a converged
  steady solution Σ_groups watts ≈ 0 (all losses balance sources) — this is the
  strongest correctness check in the whole milestone; make it a hard test. A group
  with BOTH a fixed-T and a convection BC on the same face is a user error (M0-07
  validation); here just take the first applicable BC per face deterministically.
- **Acceptance criteria / tests:** (1) Slab with fixed T on both faces + internal
  volume heat Q: flow out of the two faces sums to Q·V within 0.5%, split according
  to position. (2) Convection block: watts(convection) = −watts(fixed T face) within
  0.5%. (3) Radiation case: energy balance within 1%. (4) Sign check: hot body
  losing heat to ambient → positive (leaving) watts on the convection group.
- **Out of scope:** Flux-vector visualization (M3-08/M4), report formatting.

---

### M3-10 — Point locator & probe interpolation
- **Milestone / Crate:** M3 / fema-post
- **Depends on:** M1-02
- **Size:** M
- **Goal:** `PointLocator`, `ProbeLocation` (contracts §12.7): find the tet containing
  a point and interpolate nodal fields.
- **Context:** Uniform grid over the mesh AABB (target ~50³ cells, cell size from
  bbox/64 clamped), each cell stores candidate tets whose bbox overlaps (AABB per tet
  precomputed). `locate(p, tol)`: walk cells along the ray… simpler: look up the
  cell of p, test its tets by computing natural coordinates (solve the 4×3 system —
  use the barycentric inversion via `tet10_point`-style: for Tet10, first test the
  CORNER tet (linear shape functions at corners 0..3) as a cheap inside test, then
  refine: compute exact barycentrics from the corner tet; weights for the 10 Tet10
  nodes from the linear corner weights (isoparametric on the corner tet — this is
  exact for the corner-interpolated field, and what we want for smooth fields; document
  this approximation). Inside test: all 4 barycentrics ≥ −tol. Miss → try neighboring
  cells (the 6-adjacent), then `nearest_node` fallback (records that it's a fallback:
  `ProbeLocation` vs nearest — return Option; caller decides with `nearest_node`).
- **Files to create / modify:** `crates/fema-post/src/locate.rs`, `lib.rs`.
- **Interface:** contracts §12.7 (`ProbeLocation::evaluate` uses the 10 weights on
  nodal fields — for temperature that's exact node interpolation on the isoparametric
  map).
- **Implementation notes:** Build cost: O(n_tets). `locate` must be robust for points
  on faces/edges (tol default 1e-9·diag). Multi-volume meshes: any tet wins. The grid
  is `Send + Sync` (GUI future use).
- **Acceptance criteria / tests:** Testkit box 2×2×2: locate cell centers, face
  centers, vertices (tol on-boundary), outside points (None), and a point 1e-6 outside
  the AABB (None — no false positives). `evaluate` of a linear field T = 2x+3y+z is
  EXACT (isoparametric reproduces linears, 1e-12). `nearest_node` returns the right
  node for 1000 random points. Performance smoke: 100k-tet mesh builds < 1 s release.
- **Out of scope:** Unstructured/CFD point location (CFD probes come from OpenFOAM
  data, M5-16 handles its own), streamlines (M4-21 uses this internally — that task
  extends it).

---

### M3-11 — Thermal results packaging & time series VTU
- **Milestone / Crate:** M3 / fema-thermal
- **Depends on:** M3-07, M3-08, M3-09, M3-10, M1-19
- **Size:** S
- **Goal:** Thermal `ResultSet`/`ThermalSummary` + PVD/VTU time series output
  (contracts §11, §12).
- **Context:** Steady: one step `id = "final"`, label "Steady state", fields
  TEMPERATURE (Node,1), HEAT_FLUX (Node,3). Transient: one step per snapshot
  (`t_000010`, label "t = 10 s", `time` set) + a PVD manifest `thermal.pvd`
  referencing the VTU files (ParaView convention: plain XML list of
  `<DataSet t="…" file="…"/>` — write it in this task, 20 lines). Summary:
  `ThermalSummary` (contracts §12.3) with max/min temperature Extremums (M0-15
  helpers), heat_flows, probes (from `TransientSolution::probe_times/values`), mesh
  + solve stats.
- **Files to create / modify:** `crates/fema-thermal/src/results.rs`, `lib.rs`.
- **Interface:** `pub fn steady_result_set(...) -> ResultSet`, `pub fn transient_result_set(...) -> ResultSet`, `pub fn thermal_summary(...) -> ThermalSummary` (exact signatures free, follow M1-27 style).
- **Implementation notes:** VTU naming: `thermal_000000.vtu` (t=0) then per snapshot.
  Probe values are NOT fields — they live in summary.json (`ProbeHistory`). Round-trip
  through `ResultsDir::write_result_set`/`read_result_set` must preserve everything
  (serde on ResultSet — already in M0-15).
- **Acceptance criteria / tests:** Steady + transient fixtures: step count, labels,
  PVD file content (insta snapshot), field lengths; read-back equality (1e-12 on
  temperature arrays); summary JSON schema matches contracts §12.3 field names.
- **Out of scope:** GUI plotting of probes (M4-23), report section (M3-12).

---

### M3-12 — Pipeline thermal stages + report section
- **Milestone / Crate:** M3 / fema-pipeline
- **Depends on:** M3-11, M1-29, M2-17
- **Size:** S
- **Goal:** `analysis = "thermal.steady"` / `"thermal.transient"` run end-to-end from
  the CLI, with reports.
- **Context:** Dispatch in the pipeline structural stage pattern (M1-29): mesh stage
  → build FemInput → solve_steady/solve_transient → packaging (M3-11) → VTU/PVD →
  summary.json. Report section (M2-14 `ReportData`) gains thermal key results: max
  temperature, min temperature, heat flows table, probe table for transient.
- **Files to create / modify:** `crates/fema-pipeline/src/thermal.rs`, `crates/fema-report/src/model.rs` (thermal rows), integration test.
- **Interface:** No new public API (extension of `run`); additive `ReportData` population.
- **Implementation notes:** `[time]` validation already in M0-07 (end > 0, step > 0,
  scheme ∈ {backward_euler, crank_nicolson}, initial_temperature present for
  transient). Probes: resolve each `[[probe]]` through the PointLocator (M3-10) BEFORE
  solving (fail fast on a probe outside the body: `PipelineError` with the probe name
  and point).
- **Acceptance criteria / tests:** End-to-end steady run on the testkit box with
  fixed-T + convection: `.results/` has `final.vtu` (+ `thermal.pvd` absent for
  steady), summary.json thermal kind, energy balance row in summary. Transient run:
  PVD + snapshot count matches `[time]` settings; probe history in summary. `fema run`
  exit code 0; report contains the max temperature key result.
- **Out of scope:** GUI thermal display (M4-17+ handles generically).

---

### M3-13 — Benchmark: 1D slab conduction
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-06, M3-09, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: steady 1D conduction through a slab.
- **Context:** Slab L = 0.1 m, k = 50 W/mK, T₁ = 400 K, T₂ = 300 K prescribed on the
  end faces (testkit box, 1×1×N series through x). Exact: T(x) linear,
  q = k·(T₁−T₂)/L = 50 000 W/m². Key quantities: center temperature (0.1 K tol) and
  boundary heat flows (0.5%).
- **Files to create / modify:** `crates/fema-validation/tests/thermal_slab.rs`.
- **Interface:** Tests only; use the M0-14 convergence helper (error must ↓ with
  refinement — for a linear field the error is near-zero at all refinements; the
  convergence check here is on the FLUX constantness and the q value).
- **Implementation notes:** Also a quadratic-temperature variant: internal volume
  heat q_v makes T(x) parabolic — center temperature T_c = T₁ + q_v·L²/(8k)·(4x/L −
  (x/L)²)… simplest exact form: with fixed 0 K and 100 K ends plus q_v: T(x) follows
  the quadratic; assert center within 0.1 K. This exercises volume loads (M3-03) in a
  benchmark.
- **Acceptance criteria / tests:** Linear case center T within 0.1 K, outflows sum to
  0 (steady, no sources) and each face's q = 50 000 W/m²·A within 0.5%. Quadratic
  variant center within 0.2 K on the coarsest mesh.
- **Out of scope:** Transient slab (M3-15/16).

---

### M3-14 — Benchmark: pin fin with convection
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-06, M3-09, M3-10, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: analytical fin solution (1D fin equation) vs 3D FEM.
- **Context:** Cylindrical fin approximated by a square bar (testkit box, thin): L =
  0.1 m, a = 0.004 m side, k = 200 (aluminium), h = 50 W/m²K, base fixed at 400 K,
  tip insulated (default). 1D fin: T(x) − T∞ = (T_b − T∞)·cosh(m(L−x))/cosh(mL), m² =
  hP/(kA_c) with P perimeter, A_c cross-section. Compare FEM temperature along the
  axis (PointLocator at 5 stations, M3-10) and total heat flow at the base (M3-09)
  against Q = √(hPkA_c)·(T_b−T∞)·tanh(mL). NOTE the 3D correction: the 1D model
  ignores the tip's enhanced area and axial-conduction subtleties — expected
  agreement 3–5%; use 5% on Q and 2 K on T at the stations, document why.
- **Files to create / modify:** `crates/fema-validation/tests/thermal_fin.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Build the fin from the box mesher (1×1×N cells, N ≥ 16)
  with convection applied to the four side faces + tip face group — a good workout
  for group-tagged convection (M3-04). Mesh convergence: 3 refinements, error on Q
  must decrease.
- **Acceptance criteria / tests:** T at x = L/2 within 2 K; Q within 5% and improving
  with refinement; energy balance (M3-09): base inflow = side+tip outflow within 0.5%.
- **Out of scope:** Pin-fin radiation, fin arrays.

---

### M3-15 — Benchmark: lumped-capacitance cooling
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-07, M3-10, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: transient cooling of a small body (Bi ≪ 1) vs the exponential
  decay law.
- **Context:** Cube a = 0.02 m, k = 50, ρ = 7800, c = 500, h = 25 (check Bi = h·V/(A·k)
  = h·(a/6)/k ≪ 0.1). T(t) = T∞ + (T₀−T∞)·exp(−t/τ), τ = ρ·c·V/(h·A). Compare probe
  temperature (center probe via M3-10) at 6 times spanning 2τ, tolerance 1% with Δt =
  τ/20 (BE error O(Δt/τ) — document the chosen Δt and its error budget).
- **Files to create / modify:** `crates/fema-validation/tests/thermal_lumped.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Convection on all 6 faces (one group or per-face groups —
  use one `all`-faces group). Also verifies the probe machinery end-to-end. Assert
  monotone cooling and T(∞) → T∞.
- **Acceptance criteria / tests:** All 6 sample times within 1%; τ estimated from the
  FEM curve (log-linear fit) within 1.5% of the analytic τ; CN at Δt = τ/4 is closer
  than BE at the same step (document as a scheme sanity, not a hard assertion —
  assert < 0.5% difference at the first sample).
- **Out of scope:** Radiation cooling (M3-17).

---

### M3-16 — Benchmark: semi-infinite solid
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-07, M3-10, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: transient conduction in a semi-infinite solid (step surface
  temperature).
- **Context:** A large block with a prescribed-T face (T_s) and initial T_i elsewhere,
  modeled as a box deep enough that the back face stays at T_i for the simulated time
  (depth 4·√(α·t_end), check the back-face probe stays within 0.01 K of T_i — that IS
  the semi-infinite sanity). Exact: T(x,t) = T_s + (T_i−T_s)·erf(x/(2√(α·t)))
  (constant surface temperature case). Compare the probe/field profile along x at 3
  times, tolerance 1 K (discretization + BE), using `libm::erf` (README table) in the
  test.
- **Files to create / modify:** `crates/fema-validation/tests/thermal_semi_infinite.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Fixed-T BC = step change at t = 0 (initial temperature
  T_i, BC T_s). Mesh grading helps (coarse deep, fine near surface) — the testkit box
  mesher is uniform; if accuracy suffers, allow the test to use a slightly finer
  uniform mesh and note the trade-off. Output snapshots at the comparison times
  ([time] output_times).
- **Acceptance criteria / tests:** Profile within 1 K at each of 3 times on the
  chosen mesh; back-face independence check; energy absorbed = ∫q dt at the surface
  matches ∫k(T_s−T_i)/(√(π α t)) dt within 2% (use M3-09 per-snapshot flows and
  trapezoid-integrate over the snapshot times).
- **Out of scope:** Convective surface variant.

---

### M3-17 — Benchmark: radiating heated block
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-06, M3-09, M0-12, M0-14
- **Size:** S
- **Goal:** Spec §13.1: radiation to ambient from a heated block (energy balance).
- **Context:** Block with internal volume heat Q_v (or surface heat), only radiation
  BCs (ε = 0.8, T_amb = 300 K). Steady state: Q_generated = ε·σ·A·(T_s⁴ − T_amb⁴)
  with T_s the surface temperature — for a nearly-isothermal small block (high k),
  FEM T_s should match the algebraic solution within 1 K. Solve requires Newton
  (M3-06). Energy balance via M3-09: generation = radiation outflow within 0.5%.
- **Files to create / modify:** `crates/fema-validation/tests/thermal_radiation.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Use a moderate temperature (T_s ≈ 500–600 K) so the
  nonlinearity is strong but Newton converges in < 10 iterations. Second case:
  radiation + convection combined (h = 10) — verifies the linear+nonlinear mix;
  balance both outflows against generation.
- **Acceptance criteria / tests:** T_s within 1 K of the analytic balance; Newton
  iteration count ≤ 10 (log it, assert); energy balance 0.5%; ε = 0 run reproduces
  the convection-only analytic answer.
- **Out of scope:** Enclosure radiation / view factors (non-goal).

---

### M3-18 — Elmer mesh & SIF exporter
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M0-16, M0-17
- **Size:** M
- **Goal:** Export our thermal model as an ElmerSolver input (spec §13.2 cross-checks
  for thermal).
- **Context:** ElmerSolver input = a mesh directory (`mesh.header`, `mesh.nodes`,
  `mesh.elements`, `mesh.boundary` — plain ASCII, documented in the Elmer manuals;
  element type 504 = 10-node tet, boundary type 506 = 6-node tri — VERIFY the type
  codes against the Elmer mesh documentation before writing tests; they are stable
  for years) plus a solver input file (.sif): Header, Simulation (steady/transient),
  Body 1 (equation heat, material 1, body force), Material (heat conductivity,
  density, specific heat), Boundary Condition sections per group (Temperature =
  …, Heat Flux = …, Heat Transfer Coefficient + External Temperature, Emissivity via
  `Radiation = Stefan-Boltzmann model` — Elmer: `Radiation Model = Diffuse Gray`,
  set `Emissivity` and `External Temperature`). Loads: Body Force `Heat Source =
  q_v`, boundary `Heat Flux` for surface heat (sign: Elmer flux is POSITIVE INTO the
  domain? — verify and document in a comment; cross-check M3-20 will catch a wrong
  sign as a 2× discrepancy).
- **Files to create / modify:** `crates/fema-validation/src/elmer.rs` (exporters), `tests/fixtures/`.
- **Interface:** `pub fn write_elmer_mesh(input: &FemInput, dir: &Path) -> Result<(), ElmerError>` and `pub fn write_sif(input: &FemInput, dir: &Path) -> Result<(), ElmerError>`.
- **Implementation notes:** Node/element ids 1-based. The boundary file lists surface
  elements with their boundary condition number — one BC number per case BC. Transient:
  `Simulation Type = Transient` with `Timestep Intervals/Sizes` from `[time]`. Keep a
  README comment block in `elmer.rs` with the exact Elmer version tested against.
- **Acceptance criteria / tests:** Export the box fixture: mesh files line counts
  consistent with header; SIF contains one BC section per case BC with the right keys
  (insta snapshot). A tiny hand-made Elmer mesh round-trips through OUR reader if we
  add one — skip the reader; instead validate by running Elmer (M3-19, gated).
- **Out of scope:** Running Elmer (M3-19), structural Elmer checks.

---

### M3-19 — Elmer runner & output parsing
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-18, M0-11
- **Size:** S
- **Goal:** Run `ElmerSolver` on the exported case and parse the temperature results.
- **Context:** Simplest robust output: add to the SIF a `ResultOutput Solver`
  (or `SaveScalars`) — v1: use Elmer's VTK output (`Output File Name` +
  `VTK Format = Binary`… verify: the standard route is `Result Output Solver,
  Exec Solver = After Timestep, VTK Format = True` producing `.vtu` per step) and
  parse the resulting .vtu with the fema-post VTU READER — but M1-19 only WRITES VTU.
  So: parse Elmer's .vtu with a minimal reader in fema-validation (we control what we
  request: one nodal `temperature` field, same mesh topology we exported — match by
  node id order) OR request Elmer's ASCII `SaveScalars` dat for scalars. v1 contract:
  parse OUR exported mesh order + Elmer's VTU nodal temperature via a
  fema-validation-local minimal VTU reader (XML + base64 → f64 little-endian,
  `base64` crate is already in the workspace for fema-post).
- **Files to create / modify:** `crates/fema-validation/src/elmer.rs` (runner/parser), feature `test-elmer` gating.
- **Interface:** `pub struct ElmerResult { pub temperature: Vec<f64>, pub times: Vec<f64> /* transient */ }`; `pub fn run_elmer(case_dir: &Path, ctx: &RunContext) -> Result<ElmerResult, ElmerError>`.
- **Implementation notes:** Binary: `ElmerSolver` (Tool::Elmer, contracts §7) with
  `mpiexec` NOT needed (serial). Parse the solver log for "SOLVER TOTAL TIME" /
  errors (`ERROR` lines) via run_streaming. Fixture: commit ONE small real Elmer
  .vtu output (from a manual run) for parser tests without Elmer installed.
- **Acceptance criteria / tests:** Fixture .vtu parses to the right node count and a
  known mean temperature (recorded from the manual run). With `test-elmer`: the slab
  case runs and its center temperature is within 0.5 K of analytic.
- **Out of scope:** Cross-check assertions (M3-20).

---

### M3-20 — Elmer cross-check tests
- **Milestone / Crate:** M3 / fema-validation
- **Depends on:** M3-19, M3-07, M0-12
- **Size:** M
- **Goal:** Spec §13.2: thermal models compared against Elmer, < 2% on key quantities.
- **Context:** Cases (same meshes both solvers): (1) slab steady with fixed T; (2)
  fin with convection (M3-14 geometry); (3) radiating block (M3-17) — Elmer handles
  gray radiation; if the Elmer radiation setup proves fragile, mark this case
  `#[ignore]` with a comment and fall back to the transient conduction case (4)
  lumped cooling transient. Compare max/min temperature and per-group heat flows
  (Elmer `SaveScalars` writes boundary sums — if parsing that is painful, compare
  only temperature fields, tolerance 2%, and note the omission).
- **Files to create / modify:** `crates/fema-validation/tests/elmer_crosscheck.rs`.
- **Interface:** Tests only (`test-elmer` gated per README conventions).
- **Implementation notes:** Tolerance 2% on temperature extremes for cases 1, 2, 4;
  radiation case 5% (radiation linearization details differ between codes). Print
  side-by-side tables.
- **Acceptance criteria / tests:** Cases pass at stated tolerances when Elmer is
  installed; skip cleanly otherwise; a deliberately corrupted SIF produces a parsed
  Elmer error → our error path covered.
- **Out of scope:** CI wiring (M3-21).

---

### M3-21 — CI: Elmer job
- **Milestone / Crate:** M3 / workspace
- **Depends on:** M3-20, M1-36
- **Size:** S
- **Goal:** `.github/workflows/ci.yml` job running Elmer cross-checks.
- **Context:** Elmer via Docker (`elmerfem/elmerfem`) or the Ubuntu PPA — pick the PPA
  (`elmerfem` nightly PPA is flaky; the Docker route per decision D18 is more stable):
  job runs inside the container image with the workspace mounted. Enable
  `test-elmer`.
- **Files to create / modify:** `.github/workflows/ci.yml`.
- **Interface:** Job `elmer`: container `elmerfem/elmerfem:<tag>` (pin a version),
  `cargo test --release -p fema-validation --features test-elmer`, `ElmerSolver
  --version` printed first.
- **Implementation notes:** Rust inside the Elmer container: install rustup in the
  job (or use a composite image). If container friction is high, prefer the PPA route
  and document the choice in the workflow comments. `timeout-minutes: 45`.
- **Acceptance criteria / tests:** Workflow valid; the cross-check suite passes in
  CI (first run establishes the baseline).
- **Out of scope:** OpenFOAM CI (M5-22).
