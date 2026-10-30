# M1 — Structural core

What this milestone delivers: STEP/STL import via Gmsh, Tet10 meshing with size controls,
the FEM core, a linear static solver with fixed/pinned supports and force/pressure/gravity
loads, stress recovery, reactions, VTK output, the CLI (`check`, `mesh`, `run`) and the
structural benchmarks (cantilever, plate with hole, Lamé cylinder). Read `README.md` →
"Conventions" and `contracts.md` first.

---

### M1-01 — Quadrature rules (tet/tri)
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M0-01
- **Size:** S
- **Goal:** Implement contracts §9.1: `QuadRule`, `tet4()`, `tet14()`, `tri3()`, `tri6()`.
- **Context:** Points are natural coordinates on the reference simplex. Tet:
  (ξ,η,ζ) with volume coordinates L0 = 1−ξ−η−ζ, L1 = ξ, L2 = η, L3 = ζ (reference volume 1/6).
  Triangle: (ξ,η) with L0 = 1−ξ−η, L1 = ξ, L2 = η (reference area 1/2).
  Stiffness/conductivity use `tet4`. Mass/capacity use `tet14` (decision D3: the 4-point
  rule gives a rank-deficient consistent mass). Surface integrals use `tri6`.
- **Files to create / modify:** `crates/fema-fem/src/quadrature.rs`, `lib.rs`.
- **Interface:** contracts §9.1.
- **Implementation notes:** Data:
  - **tet4** (degree 2): a = (5+3√5)/20 = 0.5854101966249685, b = (5−√5)/20 = 0.1381966011250105.
    Point k has volume coordinate L_k = a and the others = b, in **this order**:
    k=0: (ξ,η,ζ) = (b,b,b); k=1: (a,b,b); k=2: (b,a,b); k=3: (b,b,a). Weight 1/24 each.
    (Gauss point k sits next to node k. M1-16 relies on this ordering.)
  - **tet14** (degree 5, Walkington). Normalized weights (sum 1), multiply by 1/6:
    - 4 points: all permutations of volume coords (a1,a1,a1,1−3a1), a1 = 0.31088591926330060980, w = 0.11268792571801585080
    - 4 points: (a2,a2,a2,1−3a2), a2 = 0.09273525031089122640, w = 0.07349304311636194955
    - 6 points: all distinct permutations of (b,b,½−b,½−b), b = 0.04550370412564964949, w = 0.04254602077708146644
    Convert volume coords (L0,L1,L2,L3) → (ξ,η,ζ) = (L1,L2,L3).
  - **tri3** (degree 2): points (1/6,1/6), (2/3,1/6), (1/6,2/3), weights 1/6 each.
  - **tri6** (degree 4, Dunavant). Normalized weights ×1/2: (a,a),(a,1−2a),(1−2a,a) with
    a = 0.445948490915965, w = 0.223381589678011; (b,b),(b,1−2b),(1−2b,b) with
    b = 0.091576213509771, w = 0.109951743655322.
- **Acceptance criteria / tests:** Weight sums are 1/6 and 1/2. Exactness: tet4 integrates
  every monomial ξ^i η^j ζ^k with i+j+k ≤ 2, and tet14 every one with i+j+k ≤ 5, to
  1e-14 relative against the exact value i! j! k! / (i+j+k+3)!. tri3 is exact up to
  degree 2, and tri6 up to degree 4, against i! j! / (i+j+2)!. All points lie inside the
  simplex.
- **Out of scope:** Line rules and higher orders.

---

### M1-02 — Tet10 shape functions
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M0-04
- **Size:** S
- **Goal:** `fema_fem::shape::tet10::{n, dn}` (contracts §9.2).
- **Context:** Node ordering is contracts §2.1: corners 0..3, mids 4:(0,1) 5:(1,2) 6:(0,2)
  7:(0,3) 8:(1,3) 9:(2,3). Volume coords: L0 = 1−ξ−η−ζ, L1 = ξ, L2 = η, L3 = ζ.
  Corner i: N_i = L_i(2L_i − 1). Mid node on edge (i,j): N = 4 L_i L_j.
  Derivatives: ∇L0 = (−1,−1,−1), ∇L1 = (1,0,0), ∇L2 = (0,1,0), ∇L3 = (0,0,1) (w.r.t. ξ,η,ζ).
  Corner: ∇N_i = (4L_i − 1)∇L_i. Mid: ∇N_ij = 4(L_j∇L_i + L_i∇L_j).
- **Files to create / modify:** `crates/fema-fem/src/shape/{mod.rs,tet10.rs}`.
- **Interface:** `pub fn n(xi: [f64;3]) -> [f64;10]`, `pub fn dn(xi: [f64;3]) -> [[f64;3];10]`,
  plus `pub const NODE_NATURAL: [[f64;3];10]` = (0,0,0),(1,0,0),(0,1,0),(0,0,1),
  (½,0,0),(½,½,0),(0,½,0),(0,0,½),(½,0,½),(0,½,½).
- **Implementation notes:** Use the edge table `TET10_EDGES` from fema-core for the mid-node
  pairs so the ordering can't drift.
- **Acceptance criteria / tests:** Kronecker property N_i(node_j) = δ_ij (1e-15).
  Partition of unity ΣN = 1 and Σ∇N = 0 at random points. Central finite differences
  (h = 1e-6) match `dn` within 1e-8. Σ_i N_i(ξ)·NODE_NATURAL[i] = ξ (reproduces linear fields).
- **Out of scope:** Geometry mapping (M1-04).

---

### M1-03 — Tri6 shape functions & surface geometry
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M0-04
- **Size:** S
- **Goal:** `fema_fem::shape::tri6::{n, dn, tri6_point, Tri6Point}`, re-exported at the crate root (contracts §9.2).
- **Context:** Tri6 ordering: corners 0,1,2; mids 3:(0,1), 4:(1,2), 5:(2,0). L0 = 1−ξ−η,
  L1 = ξ, L2 = η. Corner N_i = L_i(2L_i−1); mid N = 4L_iL_j. Surface point: x = ΣN_i x_i,
  a_ξ = Σ ∂N_i/∂ξ x_i, a_η = Σ ∂N_i/∂η x_i, n = a_ξ × a_η, da = |n|, normal = n/da
  (outward when the tri is ordered outward, which `Mesh::link_boundary` guarantees).
- **Files to create / modify:** `crates/fema-fem/src/shape/tri6.rs`, `lib.rs` (`pub use shape::tri6::{tri6_point, Tri6Point};`).
- **Interface:** contracts §9.2 (`Tri6Point { n, x, normal, da }`), plus `NODE_NATURAL: [[f64;2];6]`.
- **Implementation notes:** For a flat triangle, da = 2·area everywhere.
- **Acceptance criteria / tests:** Kronecker / partition of unity / FD checks as in M1-02.
  A flat triangle with corners (0,0,0),(2,0,0),(0,1,0): normal = (0,0,1) and
  Σ_q w_q·da = 1.0 with the tri6 rule (needs M1-01; if it's not merged yet, inline the
  3-point rule in the test). ∫N_i dA over a flat tri = [0,0,0,A/3,A/3,A/3] (1e-14).
  Curved patch: a Tri6 with mids pushed onto a cylinder of radius R gives a larger area
  than the flat triangle.
- **Out of scope:** Integration over face sets (M1-09).

---

### M1-04 — Tet10 isoparametric geometry (Jacobian, gradients)
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M1-01, M1-02
- **Size:** S
- **Goal:** `fema_fem::geometry::{tet10_point, Tet10Point, gather}` and `FemError` (contracts §9.2, §17).
- **Context:** J_ab = Σ_i x_{i,a} ∂N_i/∂ξ_b (3×3). dN/dx = J⁻ᵀ dN/dξ. det J > 0 for valid
  elements. Volume = Σ_q w_q det J_q.
- **Files to create / modify:** `crates/fema-fem/src/{geometry.rs,error.rs,lib.rs}`.
- **Interface:** contracts §9.2. `FemError` variants (at least): `NegativeJacobian { elem: Option<u32>, det: f64 }`,
  `DofConflict(String)`, `Pattern(String)`, `Cancelled(#[from] fema_core::Cancelled)`.
  Also `pub fn tet10_volume(coords: &[Vec3;10]) -> Result<f64, FemError>` (tet14 rule).
- **Implementation notes:** Invert the 3×3 with `nalgebra::Matrix3::try_inverse` or explicit
  cofactors. Return `NegativeJacobian{elem: None}`; callers attach the element index with
  a helper `FemError::at_elem(self, e)`.
- **Acceptance criteria / tests:** Reference tet: det J = 1, volume 1/6. Affine tet
  (corners (0,0,0),(2,0,0),(0,3,0),(0,0,4), straight mids): volume 4, and for the linear
  field f = 3x − y + 2z, Σ_i f(x_i)·dNdx_i = (3,−1,2) at every Gauss point (1e-12).
  A flipped tet → `NegativeJacobian`. A curved tet (mid 4 moved by +0.1 in −y) has
  volume ≠ 1/6 but det J > 0 at all tet4 points.
- **Out of scope:** Element matrices.

---

### M1-05 — Constraint-aware DofMap
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M0-03
- **Size:** M
- **Goal:** Implement `DofMap`, `DofMapBuilder`, `DofKind` (contracts §9.3).
- **Context:** Each physical DOF is either Free (gets an equation number), Prescribed (known
  value; Dirichlet BC), or Linear (a slave: u = Σ c_k·u_master_k). Linear is used by RBE2
  rigid couplings, where face-node DOFs become linear combinations of 6 virtual
  reference-node DOFs. Virtual DOFs are appended after the physical ones and are always
  Free. Structural DOF id = 3·node + comp; thermal = node.
- **Files to create / modify:** `crates/fema-fem/src/dofmap.rs`, `lib.rs`.
- **Interface:** contracts §9.3 (note `terms(dof) -> (&[u32], &[f64])`).
- **Implementation notes:**
  - Builder state: `Vec<Pending>` with `Unset | Prescribed(f64) | Tied(Vec<(usize,f64)>)`.
  - `prescribe` twice with the same value (|Δ| ≤ 1e-12·max(1,|v|)) is OK. Different values →
    `DofConflict("dof 123 prescribed twice with different values (0 and 0.001)")`.
  - `tie` on a prescribed dof (or prescribe on a tied one) → `DofConflict` with a message
    suggesting the user removes the overlapping support/coupling. A master that is itself
    tied or prescribed → `DofConflict` (no chains in v1).
  - `build`: number Unset dofs (physical then virtual) consecutively → Free(eq). Store CSR
    `term_ptr/term_eq/term_coef` for O(1) `terms()`.
  - `expand(x)`: Free → x[eq], Prescribed → value, Linear → Σ coef·x[eq].
  - `reduce_vector(f)`: f_eq[eq] += coef·f[dof] for every term; Prescribed dofs are dropped.
- **Acceptance criteria / tests:** 5 dofs with dof1 = 0.5 prescribed and dof3 tied to
  {dof4: 2.0}: n_eq = 3 (dofs 0, 2, 4 → eqs 0, 1, 2), `terms(3)` = ([2],[2.0]),
  `expand([1,2,3])` = [1, 0.5, 2, 6, 3], `reduce_vector([1,1,1,1,1])` = [1, 1, 1+2·1=3].
  Conflict cases return errors. Virtual dofs: `new(3)` + `add_virtual(2)` → n_total 5, ids 3 and 4.
- **Out of scope:** Building supports from the case (M1-13), RBE2 equations (M2-09).

---

### M1-06 — Sparsity pattern builder
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M1-05
- **Size:** M
- **Goal:** `SparsityPattern::build` (contracts §9.4): the full (both triangles) CSC
  pattern in equation space for a set of elements.
- **Context:** Element dofs are expanded through `DofMap::terms`, so prescribed dofs drop
  out and Linear dofs add their masters. Memory matters (≈1e5–1e6 tets): **don't**
  collect all (row, col) pairs globally.
- **Files to create / modify:** `crates/fema-fem/src/pattern.rs`, `lib.rs`.
- **Interface:** contracts §9.4 (`SparsityPattern { n, col_ptr, row_idx }`, `build`, `nnz`, `find`).
- **Implementation notes:** Two-pass algorithm:
  1. For each element, compute its expanded, deduplicated eq list. Build an eq→elements
     incidence in CSR form (count, prefix sum, fill).
  2. For each column eq c (rayon `par_iter` over columns, with a thread-local marker
     `Vec<u32>` of size n initialised to u32::MAX): visit the elements touching c, collect
     every eq of those elements once (marker), sort → `row_idx` of column c. Then
     concatenate columns (compute counts first, then fill in parallel with
     `par_chunks`, or collect `Vec<Vec<usize>>` and flatten; both are fine).
  `find(row, col)` = binary search in `row_idx[col_ptr[col]..col_ptr[col+1]]`.
- **Acceptance criteria / tests:** Two 2-node "elements" sharing dof 1 over 3 dofs →
  column patterns {0,1},{0,1,2},{1,2}. A prescribed dof is absent. A Linear dof tied to a
  virtual dof adds that virtual eq to the pattern. On a `fema_testkit::box_mesh` [2,2,2]
  with 3 dofs/node, the pattern is symmetric (row r in col c ⇔ row c in col r) and the
  diagonal is present for every eq.
- **Out of scope:** Numeric values (M1-07).

---

### M1-07 — Parallel numeric assembly
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M1-06
- **Size:** M
- **Goal:** `assemble`, `element_residual`, `spmv`, `ElementBuffer`, `AssembledSystem`,
  `SpMat` (contracts §9.4).
- **Context:** K[eq_p, eq_q] += c_p·c_q·ke_ij for every term pair of local dofs i, j.
  RHS: rhs[eq_p] += c_p·(fe_i − Σ_{j prescribed} ke_ij·u_j). The lifting term moves
  non-zero prescribed values to the right-hand side. `ke` is row-major n×n.
- **Files to create / modify:** `crates/fema-fem/src/assembly.rs`, `lib.rs`.
- **Interface:** contracts §9.4.
- **Implementation notes:** Values `Vec<AtomicU64>` (f64 bits) with a CAS add loop:
  `let mut cur = a.load(Relaxed); loop { let new = (f64::from_bits(cur) + v).to_bits(); match a.compare_exchange_weak(cur, new, Relaxed, Relaxed) { Ok(_) => break, Err(x) => cur = x } }`
  (no `unsafe` needed). Use rayon `par_chunks` of element indices (chunk 1024) with
  `for_each_init` holding an `ElementBuffer`, and check `cancel` per chunk. Build the faer
  matrix from parts. In faer 0.24 that's
  `SymbolicSparseColMat::new_checked(n, n, col_ptr, None, row_idx)` plus
  `SparseColMat::new(symbolic, values)` (look up the exact names/signatures on docs.rs for
  faer 0.24). `element_residual`: rayon `fold` with per-thread `Vec<f64>` of length n_total,
  then `reduce` by summing; r_i += Σ_j ke_ij u_j − fe_i using physical dof ids directly
  (no DofMap). `spmv`: serial CSC loop (y = 0; for col j: for k: y[row[k]] += v[k]·x[j]).
- **Acceptance criteria / tests:** A 1D bar of 3 two-node elements (k = 1 each) with
  dof0 prescribed = 0 and fe = [0,…,1] at the end: the assembled 3×3 matrix equals
  [[2,−1,0],[−1,2,−1],[0,−1,1]] and rhs = [0,0,1]. With dof0 prescribed = 1.0, rhs[0]
  gets +1 (lifting). Parallel assembly of 10 000 random duplicate contributions equals a
  serial reference to 1e-12. `element_residual` with u = solution gives ≈0 at free dofs
  and the reaction at dof0. Cancelled token → `FemError::Cancelled`.
- **Out of scope:** Element formulations.

---

### M1-08 — Sparse linear solver wrapper (faer)
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M0-03
- **Size:** S
- **Goal:** `SparseFactor`, `FactorKind`, `SolverError`, `LinearOperator` (contracts §9.5).
- **Context:** In faer 0.24, `SparseColMatRef::sp_cholesky(Side::Lower) -> Result<Llt<I,T>, LltError>`
  (AMD fill-reducing ordering included) and `sp_lu() -> Result<Lu<I,T>, LuError>`; solving
  goes through the `Solve` trait (`solve_in_place`) on a `MatMut`. Index type `usize`.
  Check docs.rs for the exact paths in 0.24 (`faer::sparse::linalg::solvers::{Llt, Lu}`,
  `faer::Side`, and `faer::MatMut::from_column_major_slice_mut`).
- **Files to create / modify:** `crates/fema-fem/src/solver.rs`, `lib.rs`.
- **Interface:** contracts §9.5 (`factorize`, `kind`, `solve_in_place`, `n`). Also
  `pub fn solve_many_in_place(&self, cols: &mut [Vec<f64>])`.
- **Implementation notes:** Map `LltError::Numeric(_)` (non-positive pivot) →
  `SolverError::NotPositiveDefinite`. LU errors → `Singular`. Log the factorization time
  with `tracing::debug!`.
- **Acceptance criteria / tests:** 1D Poisson tridiagonal (n = 100, 2/−1) with b = 1 matches
  the analytic discrete solution to 1e-10. Matrix [[1,2],[2,1]] with Spd →
  `NotPositiveDefinite`. A nonsymmetric 3×3 solves with General. A singular matrix
  (zero column) with General → error. `solve_in_place` works on a slice of length n.
- **Out of scope:** Iterative solvers, eigen (M2-02).

---

### M1-09 — Surface & volume integration utilities
- **Milestone / Crate:** M1 / fema-fem
- **Depends on:** M1-01, M1-03, M1-04
- **Size:** M
- **Goal:** Generic consistent-load integrators over face sets (Tri6) and tet sets
  (Tet10), plus face-set geometric properties. Structural loads, remote loads and thermal
  loads all use them.
- **Context:** Consistent nodal loads: f_i = ∫ N_i t dA (surface) and f_i = ∫ N_i b dV (volume).
  For Tri6 under uniform traction on a flat face, corner loads are **zero** and each mid
  gets A/3. For Tet10 under a uniform body force, corners get **−V/20** and mids **V/5**
  (negative corner loads are correct). Face-set properties: area A = Σ∫dA, centroid
  c = ∫x dA / A, polar tensor J = ∫(|r|²I − r rᵀ) dA with r = x − c.
- **Files to create / modify:** `crates/fema-fem/src/integrate.rs`, `lib.rs`.
- **Interface:**
  ```rust
  pub struct FaceSetGeometry { pub area: f64, pub centroid: Vec3, pub polar: [[f64;3];3] }
  pub fn face_set_geometry(mesh: &Mesh, tris: &[u32]) -> FaceSetGeometry;
  /// f has 3 entries per node (dof 3*node+c) and may be longer (virtual dofs); adds into f.
  pub fn add_surface_vector_load(mesh: &Mesh, tris: &[u32], traction: &(dyn Fn(Vec3, Vec3) -> Vec3 + Sync), f: &mut [f64]);   // traction(x, n_out)
  pub fn add_surface_scalar_load(mesh: &Mesh, tris: &[u32], q: &(dyn Fn(Vec3) -> f64 + Sync), f: &mut [f64]);               // 1 dof/node
  pub fn add_volume_vector_load(mesh: &Mesh, tets: &[u32], b: &(dyn Fn(u32, Vec3) -> Vec3 + Sync), f: &mut [f64]) -> Result<(), FemError>;
  pub fn add_volume_scalar_load(mesh: &Mesh, tets: &[u32], q: &(dyn Fn(u32, Vec3) -> f64 + Sync), f: &mut [f64]) -> Result<(), FemError>;
  pub fn tets_volume(mesh: &Mesh, tets: &[u32]) -> Result<f64, FemError>;
  pub fn add_line_vector_load(mesh: &Mesh, lines: &[u32], per_length: Vec3, f: &mut [f64]); // Line3 (3-pt Gauss on [−1,1])
  ```
- **Implementation notes:** Surfaces use the tri6 rule (degree 4), volumes the tet14 rule.
  Line3 shape functions on s ∈ [−1,1] with nodes [end0(s=−1), end1(s=+1), mid(s=0)]:
  N0 = s(s−1)/2, N1 = s(s+1)/2, N2 = 1−s². Serial loops are fine (these aren't hot paths).
- **Acceptance criteria / tests:** On `fema_testkit::box_mesh` (unit cube, [2,2,2]): XMAX
  face area = 1 and centroid (1, 0.5, 0.5). Uniform traction (0,0,−10) on XMAX → Σ f_z = −10
  (1e-12) and every corner-node entry of a tri is 0 except where a node is also a mid of
  another tri (just check the total and the zero entries on a single-tri mesh). Uniform
  body force (0,0,ρg) over the cube → total = ρg·1 and node pattern −V/20, V/5 for a single
  tet. Polar tensor of a unit square face at its centroid: J_xx (normal axis x) =
  ∫(y²+z²) = 1/6, J_yy = J_zz = 1/12.
- **Out of scope:** Interpreting case loads (M1-14).

---

### M1-10 — Isotropic elasticity matrix & Voigt helpers
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M0-05
- **Size:** S
- **Goal:** `isotropic_d`, Voigt helpers, `ElasticityTable` (isotropic only for now) and `StructuralError`.
- **Context:** Voigt order [xx, yy, zz, xy, yz, xz], engineering shear strains.
  λ = Eν/((1+ν)(1−2ν)), μ = E/(2(1+ν)). D = [[λ+2μ, λ, λ, 0,0,0], [λ, λ+2μ, λ, …],
  [λ, λ, λ+2μ, …], diag(μ, μ, μ) for the shear block].
- **Files to create / modify:** `crates/fema-structural/src/{constitutive.rs,error.rs,lib.rs}`.
- **Interface:** contracts §10 `Voigt6`, `isotropic_d`, `ElasticityTable { d }` with
  `ElasticityTable::new(&ElementMaterials)`. Also
  `pub fn voigt_stress_to_tensor(s: &Voigt6) -> [[f64;3];3]` and
  `pub fn tensor_to_voigt_stress(t: &[[f64;3];3]) -> Voigt6`. `StructuralError` variants:
  `Fem(FemError)`, `Solver(SolverError)`, `Group(GroupError)`, `MissingProperty{material, property, needed_for}`,
  `Unsupported(String)`, `Unconstrained(String)`, `Cancelled(Cancelled)`, `Invalid(String)`.
- **Implementation notes:** `ElasticityTable::new`: Isotropic → `isotropic_d`. Orthotropic →
  `Err(Unsupported("orthotropic materials: implemented in M2-06/M2-07"))` for now. Missing
  elastic → `MissingProperty{property:"elastic model", needed_for:"structural analysis"}`.
- **Acceptance criteria / tests:** E = 210e9, ν = 0.3 → λ = 121.1538e9, μ = 80.7692e9
  (1e-6 rel). Uniaxial check: ε = [σ/E, −νσ/E, −νσ/E, 0,0,0] → Dε = [σ,0,0,0,0,0] (1e-9 rel).
  D is symmetric positive definite (nalgebra Cholesky succeeds).
- **Out of scope:** Orthotropic (M2-06).

---

### M1-11 — Tet10 strain-displacement B matrix
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-04
- **Size:** S
- **Goal:** `b_matrix(dndx) -> SMatrix<f64, 6, 30>` (contracts §10).
- **Context:** Element dof order is node-major: (u0,v0,w0,u1,v1,w1,…). For node i with
  gradient (a,b,c) = ∂N_i/∂(x,y,z), columns 3i..3i+2 are:
  row εxx: (a,0,0); εyy: (0,b,0); εzz: (0,0,c); γxy: (b,a,0); γyz: (0,c,b); γxz: (c,0,a).
- **Files to create / modify:** `crates/fema-structural/src/bmatrix.rs`.
- **Interface:** contracts §10.
- **Implementation notes:** Plain loops. Keep it `#[inline]`.
- **Acceptance criteria / tests:** On an affine tet, for the linear displacement u = A·x
  with A = [[1e-3, 2e-3, 0],[0, −5e-4, 1e-3],[3e-4, 0, 2e-4]], B·u_e equals
  [A00, A11, A22, A01+A10, A12+A21, A02+A20] at every Gauss point (1e-12). A rigid
  rotation u = ω×x gives zero strain.
- **Out of scope:** Stiffness integration (M1-12).

---

### M1-12 — Tet10 element stiffness
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-10, M1-11
- **Size:** S
- **Goal:** `element_stiffness(coords, d) -> SMatrix<f64,30,30>` = Σ_q w_q det J_q Bᵀ D B (tet4 rule).
- **Context:** Uses `fema_fem::tet10_point` (gives dN/dx, det J) and `quadrature::tet4`.
  The 4-point rule is exact for straight-sided Tet10 stiffness.
- **Files to create / modify:** `crates/fema-structural/src/stiffness.rs`, `lib.rs`.
- **Interface:** contracts §10.
- **Implementation notes:** Accumulate `bt_d = Bᵀ·D` (30×6), then `ke += bt_d·B·(w det J)`.
  Symmetrize at the end ((K+Kᵀ)/2) to remove round-off.
- **Acceptance criteria / tests:** For the reference tet with E = 1, ν = 0.25: Ke is
  symmetric; its eigenvalues (nalgebra `SymmetricEigen`) have exactly 6 values with
  |λ| < 1e-10·λ_max (rigid-body modes) and 24 positive ones. Constant-strain patch: for
  u = A·x (as in M1-11), Ke·u_e equals ∫Bᵀσ dV with σ = D·ε(A) (1e-10). Scaling all
  coordinates by 2 doubles Ke.
- **Out of scope:** Mass (M2-01), assembly loops (M1-15).

---

### M1-13 — Structural supports → DofMap
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-05, M0-16
- **Size:** S
- **Goal:** `build_supports(input, &mut DofMapBuilder) -> Result<SupportMap, StructuralError>` (contracts §10).
- **Context:** Case BCs: `Fixed { group }` → all 3 translational dofs = 0 on every node of
  the group (faces, edges, vertices or volumes). `Pinned { group, dofs }` → only the listed
  components (x=0, y=1, z=2) = 0. Non-structural BCs are ignored (validation already
  rejected them). DOF id = 3·node + comp.
- **Files to create / modify:** `crates/fema-structural/src/supports.rs`.
- **Interface:** contracts §10 (`SupportMap { owner: Vec<Option<u16>> }`, len 3·n_nodes).
- **Implementation notes:** `owner[dof]` = first BC index that constrained the dof. An empty
  group → error naming `bc[i]`. Log `info!` with the number of constrained dofs per BC.
- **Acceptance criteria / tests:** Box mesh [2,2,2]: Fixed on XMIN constrains 3 × (nodes on
  that face) dofs, and the owner is 0 for those. Pinned z on ZMIN constrains 1 per node.
  Overlapping Fixed + Pinned on a shared edge keeps owner = the first BC and no error
  (same value 0).
- **Out of scope:** Prescribed non-zero displacements (not in spec v1).

---

### M1-14 — Structural loads: force, pressure, gravity
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-09, M0-16, M0-17
- **Size:** M
- **Goal:** `load_vector(input, model) -> Result<Vec<f64>, StructuralError>` for Force, Pressure and Gravity (contracts §10).
- **Context:** TOML semantics:
  - `force { group, vector }`: the **total** force [N], spread uniformly by area over the
    group's faces (traction t = F/A). For edge-only groups it's spread per length
    (F/L along Line3s). For vertex-only groups F/n is applied at each point node.
  - `pressure { group, value }`: [Pa], positive pushes **into** the surface: t = −p·n_out.
  - `gravity { vector }`: acceleration [m/s²], body force density ρ·a on every tet. A
    material without density → `MissingProperty{needed_for:"gravity load"}`.
  - `remote` → not handled here. Return `Err(Unsupported("remote loads: tasks M2-08/M2-09"))`
    for now, but make the dispatch a `match` so M2-08/M2-09 can just add arms in
    `rbe3.rs`/`rbe2.rs`.
  - Thermal/CFD loads are ignored.
  The output vector has length `model.dofmap.n_total()` (physical dofs 3·node+c, then virtual).
- **Files to create / modify:** `crates/fema-structural/src/loads.rs`, `lib.rs`.
- **Interface:** contracts §10 `load_vector`. Also
  `pub fn structural_mass(input: &FemInput) -> Result<Option<f64>, StructuralError>` (Σρ·V; None if any density missing).
- **Implementation notes:** Use `fema_fem::integrate::*` (M1-09). Faces with A = 0 → error.
  Log per-load totals (sum of nodal forces) with `debug!` to help users.
- **Acceptance criteria / tests:** On a unit box [2,2,2] (`fema_testkit`): force
  (0,0,−500) on ZMAX → Σf_z = −500, Σf_x = Σf_y = 0 (1e-10). Pressure 1e5 on ZMAX →
  total (0,0,−1e5). Pressure on XMIN → total (+1e5, 0, 0) (pushes into the body = +x).
  Gravity (0,0,−9.81), ρ = 7850 → Σf_z = −7850·9.81 (1e-10 rel). Remote → Unsupported.
- **Out of scope:** Remote loads (M2-08/09), thermal loads.

---

### M1-15 — Linear static solve driver
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-07, M1-08, M1-12, M1-13, M1-14
- **Size:** M
- **Goal:** `build_model` and `solve_static` (contracts §10): build the DofMap, pattern and
  elasticity table, assemble K and F in parallel, Cholesky-solve, expand to nodal
  displacements.
- **Context:** Flow: `DofMapBuilder::new(3·n_nodes)` → `build_supports` → (M2-09 adds RBE2
  virtual dofs + ties here: leave a clearly marked hook `apply_rigid_couplings(input, &mut builder) -> Vec<RemoteCoupling>`
  that returns an empty Vec for now) → `build()` → `SparsityPattern::build` with element
  dofs = the 30 dofs of each tet → `assemble` with `element_stiffness` of the tet's material
  D → rhs += `dofmap.reduce_vector(&load_vector(..))` → `SparseFactor::factorize(Spd)` →
  solve → `dofmap.expand`. Report stages through `ctx.stage(Stage::Assemble, …)` /
  `ctx.stage(Stage::Solve, …)`.
- **Files to create / modify:** `crates/fema-structural/src/{model.rs,static_solve.rs,lib.rs}`.
- **Interface:** contracts §10 `StructuralModel`, `build_model`, `solve_static`, `StaticSolution`, `SolveStats`.
- **Implementation notes:** Map `SolverError::NotPositiveDefinite` → `StructuralError::Unconstrained("the model can move as a rigid body: add supports (fixed/pinned) that prevent translation in x, y, z and rotation about all axes")`.
  Warn (`tracing::warn!` + `ctx.log`) when n_eq > 1.5e6 (decision D14). Fill `SolveStats`
  with wall-clock seconds.
- **Acceptance criteria / tests:**
  - **Uniaxial patch test** (exact for Tet10): box [0,1]×[0,0.1]×[0,0.1], divisions [4,1,1],
    E = 200e9, ν = 0.3. Pinned x on XMIN, pinned y on YMIN, pinned z on ZMIN (rollers),
    force (1000,0,0) on XMAX. Then u_x at x = 1 is F·L/(E·A) = 5e-7 m on every XMAX node
    (1e-9 rel), and u_y = −ν·σ/E·y for every node (1e-9 abs scale).
  - An unconstrained model → `Unconstrained`.
  - A cancelled token → `Cancelled`.
- **Out of scope:** Stress recovery (M1-16), reactions (M1-17), orthotropic (M2-07), RBE2 (M2-09).

---

### M1-16 — Stress/strain recovery to nodes
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-10, M1-11, M1-18
- **Size:** M
- **Goal:** `recover_stress_strain(input, table, displacement) -> NodalStressStrain` (contracts §10).
- **Context:** Per element, at the 4 tet4 Gauss points: ε = B·u_e (engineering shear),
  σ = D·ε. Extrapolate the Gauss values to the 4 corners with the linear map whose
  coefficients are 1.9270509831248421 on the matching point (Gauss point k ↔ node k,
  see M1-01) and −0.3090169943749474 on the other three:
  corner_i = 1.92705·g_i − 0.30902·Σ_{k≠i} g_k. Mid-node values = the average of the two
  corners of that edge (within the element). Nodal averaging: the unweighted mean over all
  elements sharing the node (decision D15). Also track the unaveraged maximum von Mises
  over all Gauss points (use `fema_post::derived::von_mises`, M1-18).
- **Files to create / modify:** `crates/fema-structural/src/recovery.rs`.
- **Interface:** contracts §10 `NodalStressStrain`, `recover_stress_strain`.
- **Implementation notes:** Parallelize over elements with rayon and accumulate with a fold
  into per-thread `(Vec<[f64;6]> sums, Vec<u32> counts)`, then reduce. Strain stays in
  engineering form here. Conversion to tensor shear happens in packaging (M1-27).
- **Acceptance criteria / tests:** Feed the exact displacement of the uniaxial patch test
  (u = (σ/E·x, −νσ/E·y, −νσ/E·z)) on a box mesh → every nodal σ = (σ,0,0,0,0,0) (1e-8 rel)
  and ε_xx = σ/E. Extrapolation unit test: Gauss values of a linear field f = 1 + 2ξ − η
  + 3ζ evaluated at the tet4 points extrapolate to exactly f at the 4 corners.
- **Out of scope:** Derived scalar fields (M1-27 using M1-18).

---

### M1-17 — Reaction forces & moments
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-15
- **Size:** S
- **Goal:** `reactions(input, model, sol) -> Vec<GroupReaction>` (contracts §10; type defined in `fema_post::summary`).
- **Context:** Residual r = Σ_e K_e u_e − f_ext over physical dofs (`fema_fem::element_residual`
  with the stiffness closure and fe = 0, then subtract the external load vector). For each
  support BC i: force R = Σ r[dof] over dofs with `supports.owner[dof] == Some(i)`, grouped
  per node. Moment about the group's node centroid c: M = Σ_nodes (x_n − c) × R_n. The
  reported value is the force the support exerts **on the body**.
- **Files to create / modify:** `crates/fema-structural/src/reactions.rs`.
- **Interface:** contracts §10.
- **Implementation notes:** Also return (or log) the global equilibrium check
  |ΣR + ΣF_ext| / max(|ΣF_ext|, ε). If it's > 1e-6, emit a warning.
- **Acceptance criteria / tests:** In the uniaxial patch test, the XMIN reaction
  force_x = −1000 (1e-8 rel). A cantilever (box [0,0.2]×[0,0.02]×[0,0.02] [8,1,1], fixed
  XMIN, force (0,0,−100) on XMAX) gives reaction force (0,0,+100) and a moment about y of
  magnitude ≈ 100·(0.2) = 20 N·m (2% rel, the centroid is at x = 0), and the equilibrium
  error is < 1e-8.
- **Out of scope:** Reaction recovery at RBE2 reference points (covered by M2-09's remote point results).

---

### M1-18 — Derived stress quantities (von Mises, principal, SF)
- **Milestone / Crate:** M1 / fema-post
- **Depends on:** M0-03
- **Size:** S
- **Goal:** `fema_post::derived` (contracts §12.5).
- **Context:** Voigt σ = [xx,yy,zz,xy,yz,xz]. von Mises
  σ_vm = √(½[(σxx−σyy)² + (σyy−σzz)² + (σzz−σxx)²] + 3(σxy² + σyz² + σxz²)).
  Principal: eigenvalues of the symmetric 3×3, descending. Equivalent strain (input in
  engineering Voigt): convert to tensor (shear/2), take the deviator e = ε − tr(ε)/3·I,
  ε_eq = √(2/3·e:e). Safety factor = yield/σ_vm capped at 1e6.
- **Files to create / modify:** `crates/fema-post/src/derived.rs`, `lib.rs`.
- **Interface:** contracts §12.5 (also `extremum_min`).
- **Implementation notes:** Principal via the trigonometric method: p1 = σxy²+σyz²+σxz².
  If p1 ≈ 0, the result is the sorted diagonal. Otherwise q = tr/3,
  p2 = Σ(σii−q)² + 2p1, p = √(p2/6), B = (σ − qI)/p, r = det(B)/2 clamped to [−1,1],
  φ = acos(r)/3, eig1 = q + 2p cos φ, eig3 = q + 2p cos(φ + 2π/3), eig2 = 3q − eig1 − eig3.
- **Acceptance criteria / tests:** Uniaxial (100,0,0,0,0,0): vm = 100, principal
  (100,0,0). Pure shear xy = 50: vm = 50√3, principal (50,0,−50). Hydrostatic (−7,−7,−7):
  vm = 0, principal all −7. 100 random symmetric tensors match nalgebra
  `SymmetricEigen` (sorted) to 1e-9 relative. Incompressible uniaxial strain
  (ε,−ε/2,−ε/2) → ε_eq = ε. `safety_factor(250e6, 0.0) == 1e6`.
- **Out of scope:** Nodal field assembly (M1-27).

---

### M1-19 — VTU writer
- **Milestone / Crate:** M1 / fema-post
- **Depends on:** M0-15
- **Size:** M
- **Goal:** Write VTK XML UnstructuredGrid (`.vtu`) files for Tet10 meshes and unstructured
  meshes with point/cell fields, plus `.pvd` collections. ParaView should open them directly.
- **Context:** VTK cell type 24 = quadratic tetra (node order identical to ours, contracts
  §2.1), 10 = tetra, 22 = quadratic triangle. Symmetric tensors with 6 components use VTK
  order XX, YY, ZZ, XY, YZ, XZ, which is ours. Inline base64 binary: for each DataArray,
  `format="binary"`, and the content is base64(UInt32 byte-count header ++ raw
  little-endian bytes), encoded together as one block. Declare
  `header_type="UInt32"` and `byte_order="LittleEndian"` in `<VTKFile>`.
- **Files to create / modify:** `crates/fema-post/src/vtu.rs`, `error.rs`, `lib.rs`.
- **Interface:**
  ```rust
  pub enum VtuEncoding { Ascii, Base64 }
  pub fn write_vtu_tet10(path: &Path, mesh: &Mesh, point_fields: &[&Field], cell_fields: &[&Field], enc: VtuEncoding) -> Result<(), VtkError>;
  pub fn write_vtu_unstructured(path: &Path, mesh: &UnstructuredMesh, point_fields: &[&Field], cell_fields: &[&Field], enc: VtuEncoding) -> Result<(), VtkError>;
  pub fn write_pvd(path: &Path, entries: &[(f64, String)]) -> Result<(), VtkError>;   // (time/value, relative file)
  /// Writes one .vtu per step (`vtk/<step-id>.vtu`; single-step static → `vtk/static.vtu`) and a .pvd
  /// when there are several steps; returns relative paths. Node fields → PointData, Element → CellData.
  pub fn write_result_set_vtk(dir: &ResultsDir, rs: &ResultSet, enc: VtuEncoding) -> Result<Vec<String>, VtkError>;
  ```
- **Implementation notes:** Points: Float64, 3 components. Connectivity: Int64. Offsets:
  Int64 (cumulative 10, 20, …). Types: UInt8. Add a `PointData Scalars="von_mises"`
  attribute when present. Escape field names. Write through a `BufWriter`. For
  `ResultMesh::Unstructured`, write the internal mesh only (patches are optional extra
  files `vtk/patch_<name>.vtu`).
- **Acceptance criteria / tests:** An ASCII file for a 1-tet mesh with a 3-component point
  field contains `NumberOfPoints="10" NumberOfCells="1"`, the 10 connectivity indices in
  order, and type `24`. Base64 mode: decode the Points DataArray (strip whitespace,
  base64-decode, the first 4 bytes = 240 = 10·3·8) and get the exact coordinates back.
  The PVD has the correct `<DataSet timestep=…>` entries. Results for a 2-step ResultSet
  produce 2 vtu + 1 pvd. (If ParaView/`vtk` Python is available locally, opening the file
  is a nice manual check, but it isn't required.)
- **Out of scope:** Reading VTU, legacy VTK (M5-13).

---

### M1-20 — Gmsh MSH 4.1 ASCII parser
- **Milestone / Crate:** M1 / fema-geometry
- **Depends on:** M0-03
- **Size:** M
- **Goal:** `parse_msh`, `read_msh`, `write_msh_tet10`, `MshFile`, `MshElementBlock`, `MshError` (contracts §8.1).
- **Context:** MSH 4.1 ASCII format (only the sections we need; skip any unknown `$Section … $EndSection`):
  ```
  $MeshFormat
  4.1 0 8                      # version, file-type (0 = ASCII; reject 1 = binary with a clear error), data-size
  $EndMeshFormat
  $PhysicalNames               # optional
  n
  dim tag "name"
  $EndPhysicalNames
  $Entities                    # optional for us; parse to know volume→bounding-surface relations
  numPoints numCurves numSurfaces numVolumes
  pointTag X Y Z numPhysicalTags [physTags…]
  curveTag minX minY minZ maxX maxY maxZ numPhysicalTags [physTags…] numBoundingPoints [pointTags…]
  surfaceTag minX … maxZ numPhysicalTags [physTags…] numBoundingCurves [curveTags…]
  volumeTag minX … maxZ numPhysicalTags [physTags…] numBoundingSurfaces [surfaceTags…]   # tags may be negative (orientation)
  $EndEntities
  $Nodes
  numEntityBlocks numNodes minNodeTag maxNodeTag
  entityDim entityTag parametric(0|1) numNodesInBlock
  nodeTag                      # numNodesInBlock lines of tags
  …
  x y z [u [v [w]]]            # numNodesInBlock lines of coords (+ parametric coords if parametric=1: dim-many extra numbers)
  …
  $EndNodes
  $Elements
  numEntityBlocks numElements minElementTag maxElementTag
  entityDim entityTag elementType numElementsInBlock
  elementTag nodeTag nodeTag …  # numElementsInBlock lines
  $EndElements
  ```
  Element types → nodes per element: 15 point → 1, 1 line2 → 2, 8 line3 → 3, 2 tri3 → 3,
  9 tri6 → 6, 4 tet4 → 4, 11 tet10 → 10. Other types: skip the block with a `warn!`.
  Node tags may be sparse: map tag → index. Gmsh Tet10 node order differs from ours in
  nodes 8/9 (contracts §2.1, `GMSH_TET10_TO_FEMA`). The **parser keeps Gmsh order**
  (conversion happens in M1-25). The writer converts back.
- **Files to create / modify:** `crates/fema-geometry/src/msh/{mod.rs,parse.rs,write.rs}`, `error.rs`, `lib.rs`, `tests/fixtures/one_tet10.msh`, `tests/msh.rs`.
- **Interface:** contracts §8.1. Also store the entities:
  `pub entities: MshEntities { points: Vec<(i32, Vec3)>, curves: Vec<(i32, Vec<i32>)>, surfaces: Vec<(i32, Vec<i32>)>, volumes: Vec<(i32, Vec<i32>)> }` (tag, bounding tags).
- **Implementation notes:** Tokenize with `split_ascii_whitespace` per line while tracking
  line numbers for errors (`MshError::Syntax { line, msg }`). Parse the `$Nodes` block
  generically, including parametric coordinates (skip them). The writer
  (`write_msh_tet10`) emits `$MeshFormat`, `$Entities` (one point per vertex tag, one
  curve per curve tag, one surface per face tag, one volume per volume tag; bounding boxes
  may be computed or zeros; no physical tags; volumes list all face tags as bounding
  surfaces), `$Nodes` (a single block on the first volume entity), and `$Elements` (one
  block per (dim, tag, type): points 15, lines 8, tris 9, tets 11 with the inverse
  permutation). Element tags are 1..N.
- **Acceptance criteria / tests:** Hand-write `one_tet10.msh`: 10 nodes, 1 volume entity,
  4 surface entities, one tri6 block per surface, one tet10 block, in Gmsh order. Parsing
  it gives 10 nodes, 5 blocks, correct tags and connectivity indices. Parametric nodes
  (`parametric=1` on a surface block with 2 extra numbers) parse. Binary file-type → clear
  error. Round trip: `fema_testkit::box_mesh` → `write_msh_tet10` → `parse_msh` → same
  node count and the same number of tet/tri/line/point elements per tag.
- **Out of scope:** Binary MSH, MSH 2.2.

---

### M1-21 — Gmsh import scripts & runner (STEP/STL)
- **Milestone / Crate:** M1 / fema-geometry
- **Depends on:** M0-10, M0-11, M1-22
- **Size:** M
- **Goal:** Generate the shared `.geo` import snippet, a surface-preview script, and a
  robust gmsh runner that detects errors.
- **Context:** Decision D1: gmsh runs as a subprocess. The **same import snippet** must be
  used for the geometry preview (2D) and for FEM meshing (3D), so that face tags match.
  - STEP snippet (OpenCASCADE; `Geometry.OCCTargetUnit` converts to metres. Without it OCC
    defaults to millimetres):
    ```
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/path/part.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    ```
  - STL snippet (the STL is checked and pre-scaled by M1-22 into `<work>/scaled.stl`):
    ```
    Merge "/abs/path/scaled.stl";
    ClassifySurfaces{40 * Pi / 180, 1, 1, Pi};   // feature angle from [geometry] stl_feature_angle (default 40°)
    CreateGeometry;
    Surface Loop(1) = Surface{:};
    Volume(1) = {1};
    ```
  - Surface preview script = snippet + `Mesh.MeshSizeFromCurvature = 20; Mesh.ElementOrder = 1; Mesh.MeshSizeMax = <diag/40>;`.
    Compute the diagonal in-script: `bb() = BoundingBox Volume{:}; diag = Sqrt((bb(3)-bb(0))^2+(bb(4)-bb(1))^2+(bb(5)-bb(2))^2); Mesh.MeshSizeMax = diag/40;`.
    If BoundingBox isn't supported for discrete STL volumes in the installed gmsh, use
    the STL bbox computed in Rust (M1-22) and write the number in directly.
  - Command: `gmsh <script.geo> -2 -format msh41 -save_all -o <out.msh> -nopopup -nt <threads>`
    (for 3D meshing M1-25 uses `-3`).
  - Gmsh prints lines like `Info    : …`, `Warning : …`, `Error   : …`. Any line starting
    with `Error` counts as failure even if the exit code is 0.
- **Files to create / modify:** `crates/fema-geometry/src/gmsh.rs`, `lib.rs`, `tests/gmsh_scripts.rs` (insta snapshots).
- **Interface:**
  ```rust
  pub fn import_snippet(kind: GeometryKind, file: &Path, feature_angle_deg: f64) -> String;   // contracts §8.2
  pub fn surface_preview_script(snippet: &str, fallback_diag: Option<f64>) -> String;
  pub struct GmshRun { pub warnings: Vec<String>, pub log_path: PathBuf }
  pub fn run_gmsh(script: &Path, extra_args: &[String], out: &Path, log: &Path, ctx: &RunContext) -> Result<GmshRun, GeometryError>;
  pub fn prepare_geometry_file(spec: &GeometrySpec, case_dir: &Path, work_dir: &Path) -> Result<(GeometryKind, PathBuf), GeometryError>; // STL → checked+scaled copy
  ```
  `GeometryError` variants (at least): `UnsupportedFormat(String)`, `FileNotFound(PathBuf)`,
  `StlNotWatertight{..}` (from M1-22), `Gmsh{ message: String, log_tail: String }`,
  `Tool(ToolError)`, `Process(ProcessError)`, `Msh(MshError)`, `Io`.
- **Implementation notes:** Escape quotes/backslashes in paths. Pass the threads count
  from `rayon::current_num_threads()`. Stream gmsh output through `run_streaming` with
  source label `gmsh`, and collect `Error` and `Warning` lines. If gmsh reports "No volume"
  / an empty mesh, turn that into a friendly error ("the geometry contains no closed
  volume; STL must be watertight, STEP must contain a solid").
- **Acceptance criteria / tests:** insta snapshots of both snippets and the preview
  script. `run_gmsh` failure detection: unit-test the log classifier on sample lines.
  Feature-gated (`test-gmsh`): a gmsh-generated STEP box (see M1-35 for the generator
  script) produces a surface MSH with 6 surface entities.
- **Out of scope:** Building `GeometryModel` (M1-23), 3D meshing (M1-25).

---

### M1-22 — STL reading, scaling & watertight check
- **Milestone / Crate:** M1 / fema-geometry
- **Depends on:** M0-03
- **Size:** S
- **Goal:** Read ASCII/binary STL, check that it's closed and watertight, apply
  `stl_scale`, and write a scaled binary STL for gmsh (and for CFD later).
- **Context:** The spec says the STL must be closed and watertight, otherwise import fails
  with a descriptive error. STL has no units: `[geometry] stl_scale` (default 1.0)
  multiplies the coordinates (decision D12).
- **Files to create / modify:** `crates/fema-geometry/src/stl.rs`, `tests/stl.rs`, small fixtures (a closed tetrahedron/cube STL and an open one) generated in-test.
- **Interface:**
  ```rust
  pub struct StlReport { pub n_triangles: usize, pub n_vertices: usize, pub open_edges: usize, pub nonmanifold_edges: usize,
                         pub inconsistent_edges: usize, pub degenerate_triangles: usize, pub signed_volume: f64, pub bbox: Aabb,
                         pub example_problem_point: Option<Vec3> }
  pub fn read_stl(path: &Path) -> Result<(Vec<Vec3>, Vec<[u32; 3]>), GeometryError>;   // merged vertices
  pub fn check_watertight(vertices: &[Vec3], tris: &[[u32; 3]]) -> StlReport;
  pub fn write_binary_stl(path: &Path, vertices: &[Vec3], tris: &[[u32; 3]]) -> Result<(), GeometryError>;
  pub fn load_checked_stl(path: &Path, scale: f64) -> Result<(Vec<Vec3>, Vec<[u32;3]>, StlReport), GeometryError>; // error if not watertight
  ```
- **Implementation notes:** Use `stl_io::read_stl` (gives an `IndexedMesh` with merged
  identical vertices). Additionally merge vertices that are within 1e-9·bbox_diag by
  quantising to a grid in a HashMap. Edge check: count undirected edges (must be exactly 2
  faces each) and directed edges (each directed edge exactly once for consistent
  orientation). Signed volume = Σ (v0·(v1×v2))/6. If it's negative, the normals point
  inward: flip all triangles and log a warning (that isn't an error). Error message
  example: `STL is not watertight: 12 open edges, 0 non-manifold edges (e.g. near (0.010, 0.002, 0.000)); repair the mesh (e.g. in your CAD/mesh tool) and export again`.
- **Acceptance criteria / tests:** A closed cube (12 triangles) gives 0 open edges and
  volume 1 (after scale 1). With scale 0.001 the volume is 1e-9. With one triangle removed
  you get 3 open edges and `load_checked_stl` errors with the open-edge count in the
  message. An inward-oriented cube gets flipped with a warning and positive volume. Binary
  write → read round-trip.
- **Out of scope:** Repairing meshes.

---

### M1-23 — GeometryModel from surface mesh
- **Milestone / Crate:** M1 / fema-geometry
- **Depends on:** M1-20, M1-21
- **Size:** M
- **Goal:** `load_geometry(spec, case_dir, work_dir, ctx) -> GeometryModel` (contracts §8.2).
  It provides face IDs with display triangulations for the GUI, CFD STL export and validation.
- **Context:** Run the surface preview (M1-21) → `geometry.msh` → for each dim-2 block of
  type 2 (tri3): face id = entity_tag, triangles with locally compacted vertex arrays,
  area. Dim-1 blocks (type 1 line2) → `GeoEdge` polylines (chain segments; if chaining is
  ambiguous, keep segment pairs in order). Dim-0 blocks (type 15) → vertices. Volumes and
  face adjacency come from `$Entities` volume bounding surfaces (use abs of tags). For
  `.msh` input (decision D8), build the model from the Tet10 mesh's tris instead (each
  Tri6 split into 4 linear triangles by `TRI6_SUBTRIS`) without running gmsh.
- **Files to create / modify:** `crates/fema-geometry/src/model.rs`, `lib.rs`.
- **Interface:** contracts §8.2 plus
  `pub fn save_json(&self, path: &Path) -> Result<(), GeometryError>` and `pub fn load_json(path: &Path) -> Result<GeometryModel, GeometryError>`,
  and `pub fn model_from_msh(msh: &MshFile, source: &Path) -> GeometryModel`.
- **Implementation notes:** Stage reporting through `ctx.stage(Stage::Geometry, …)`. Sort
  faces by id. bbox from all face vertices.
- **Acceptance criteria / tests:** A hand-written fixture surface MSH with 2 surface
  entities (two triangles each) and one volume entity bounding both → 2 faces with the
  right areas and adjacent_volumes = [1]. JSON round-trip is equal. Feature-gated
  (`test-gmsh`): STEP box 0.1×0.02×0.02 → 6 faces, total area 2·(0.1·0.02·2 + 0.02·0.02)
  = 0.0088 m² (1e-6 rel), bbox correct (proves `OCCTargetUnit` works).
- **Out of scope:** Rendering.

---

### M1-24 — Mesh .geo generation with size controls
- **Milestone / Crate:** M1 / fema-mesh
- **Depends on:** M0-06, M1-21
- **Size:** S
- **Goal:** `mesh_script(...) -> String`: the import snippet plus Tet10 meshing options and
  size fields generated from `[mesh]`.
- **Context:** `[mesh]` keys: `size` (global max), `min_size`, `curvature` (elements per 2π),
  `optimize` (default true), `[[mesh.refine]] { group, size, transition }`. Refine groups
  resolve to face tags through `case.groups` (only `faces` matter).
- **Files to create / modify:** `crates/fema-mesh/src/script.rs`, `lib.rs`, `tests/snapshots` (insta).
- **Interface:** `pub fn mesh_script(case: &Case, snippet: &str, threads: usize) -> Result<String, MeshGenError>`
  plus `MeshGenError` in `error.rs` (variants: `Spec(String)`, `Geometry(GeometryError)`,
  `Gmsh{message, log_tail}`, `FirstOrder`, `Mesh(MeshError)`, `Empty`, `Io`).
- **Implementation notes:** Emit, after the snippet:
  ```
  Mesh.ElementOrder = 2;
  Mesh.SecondOrderLinear = 0;
  Mesh.HighOrderOptimize = 2;        // 0 if optimize = false
  Mesh.Optimize = 1;
  Mesh.Algorithm3D = 1;              // Delaunay
  Mesh.MeshSizeMax = <size>;
  Mesh.MeshSizeMin = <min_size or min(size, refine sizes)/10>;
  Mesh.MeshSizeFromCurvature = <curvature>;   // only if Some(n>0)
  Mesh.MshFileVersion = 4.1;
  Mesh.Binary = 0;
  General.NumThreads = <threads>;
  ```
  For each refine i (k = 2i+1): `Field[k] = Distance; Field[k].SurfacesList = {tags}; Field[k].Sampling = 30;`
  `Field[k+1] = Threshold; Field[k+1].InField = k; Field[k+1].SizeMin = s_i; Field[k+1].SizeMax = <size>; Field[k+1].DistMin = 0; Field[k+1].DistMax = <transition or 3·size>;`
  then `Field[100] = Min; Field[100].FieldsList = {2, 4, …}; Background Field = 100;` and
  `Mesh.MeshSizeExtendFromBoundary = 0; Mesh.MeshSizeFromPoints = 0;` (only when refine fields exist).
  Unknown refine group / group without faces → `Spec` error naming `mesh.refine[i].group`.
- **Acceptance criteria / tests:** Snapshot for the structural example (refine on group
  `fillet` = face 9). Snapshot without refine and with `curvature = 12`. `optimize = false`
  → `HighOrderOptimize = 0`.
- **Out of scope:** Running gmsh (M1-25).

---

### M1-25 — Gmsh Tet10 meshing & MSH→Mesh conversion
- **Milestone / Crate:** M1 / fema-mesh
- **Depends on:** M1-20, M1-24
- **Size:** M
- **Goal:** `generate_mesh(case, work_dir, ctx) -> Mesh` and `mesh_from_msh(&MshFile) -> Mesh` (contracts §8.3).
- **Context:** Steps: `prepare_geometry_file` (M1-21; STL is checked/scaled) → if the file
  is `.msh`: `read_msh` + convert (pre-meshed input, decision D8); else write
  `<work_dir>/mesh.geo` (M1-24) → `run_gmsh(.., ["-3"], <work_dir>/mesh.msh, logs)` →
  parse → convert → `mesh.normalize()` → `mesh.validate()`. Conversion: type 11 blocks →
  `tets` with `fema[i] = gmsh[GMSH_TET10_TO_FEMA[i]]` and `tet_volume = entity_tag`; type 9
  → `tris`/`tri_face`; type 8 → `lines`/`line_curve`; type 15 → `points`/`point_vertex`.
  Type 4 (Tet4) or 2 (tri3) present without tet10 → `FirstOrder` error. No tets → `Empty`
  ("gmsh produced no volume elements…"). Report through `ctx.stage(Stage::Mesh, …)`.
- **Files to create / modify:** `crates/fema-mesh/src/{mesher.rs,convert.rs,lib.rs}`, `tests/convert.rs`.
- **Interface:** contracts §8.3.
- **Implementation notes:** Remove nodes not referenced by any element and renumber (gmsh
  may keep geometry-only nodes). Log node/element counts. Keep `mesh.geo`, `mesh.msh` and
  `gmsh.log` in work_dir (the pipeline points work_dir at `<results>/mesh`).
- **Acceptance criteria / tests:** Convert the `one_tet10.msh` fixture (from M1-20; copy or
  re-create it in this crate's fixtures) → 1 tet with nodes 8/9 swapped relative to the
  file, and 4 linked tris. Round trip: testkit box → `write_msh_tet10` → `mesh_from_msh`
  → normalize → equal to the original box mesh (same node coordinates and connectivity).
  Feature-gated `test-gmsh`: mesh the STEP box (size 0.005) → all tets positive, every
  tri linked, face tags {1..6}, total volume 4e-5 m³ (1e-6 rel). Mesh an STL cube.
- **Out of scope:** Quality report (M1-26).

---

### M1-26 — Mesh quality metrics & report
- **Milestone / Crate:** M1 / fema-mesh
- **Depends on:** M1-04
- **Size:** S
- **Goal:** `element_quality`, `quality_report`, `MeshQualityReport` (contracts §8.3; the
  struct type itself lives in `fema_post::summary` (M0-15); re-export it).
- **Context:** Spec: element count, node count, min/avg quality (scaled Jacobian), warnings
  for poor elements. Shape quality q_e = min over the 4 corners of √2·6V / (ℓ_a ℓ_b ℓ_c),
  where V is the signed linear corner volume and ℓ are the lengths of the 3 edges meeting
  at that corner (regular tet → 1, degenerate → 0, inverted < 0). Curvature quality:
  jacobian ratio r_e = min det J / max det J over the 4 tet4 Gauss points + the 10 node
  natural points (if max ≤ 0 → −1). Poor: q < 0.1 or r < 0.2. Inverted: any det J ≤ 0.
- **Files to create / modify:** `crates/fema-mesh/src/quality.rs`, `lib.rs`.
- **Interface:** contracts §8.3.
- **Implementation notes:** Parallel over elements (rayon). Histogram over q in 10 bins
  (q < 0 goes to bin 0). Warnings text examples: `"37 elements have quality < 0.1 (worst 0.03 at element 1234)"`,
  `"2 inverted elements (negative Jacobian) — refine the mesh or disable curved high-order nodes"`.
- **Acceptance criteria / tests:** Regular tet (straight mids) → q = 1 (1e-12) and r = 1.
  Reference right-corner tet → q = 1/√2 ≈ 0.70711. A sliver (4th corner at height 1e-4
  over the base plane) → q < 0.01 and counted as poor. Pushing mid node 4 far across the
  element → n_inverted = 1.
- **Out of scope:** GUI visualisation (M4-09).

---

### M1-27 — Structural static results packaging
- **Milestone / Crate:** M1 / fema-structural
- **Depends on:** M1-15, M1-16, M1-17, M1-18, M0-15
- **Size:** S
- **Goal:** Turn the solver outputs into a `ResultSet` with standard fields and a `StaticSummary`.
- **Context:** Field names come from contracts §12.2: `displacement`(3), `displacement_magnitude`,
  `stress`(6), `strain`(6, **tensor** shear: halve the engineering shear from
  `NodalStressStrain`), `von_mises`, `principal_stress`(3), `equivalent_strain`,
  `safety_factor`, `material_id`(Element), optionally `element_quality`(Element). Safety
  factor per node = min over materials of adjacent tets of (yield_m / σ_vm). A node whose
  adjacent materials have no yield strength gets no SF: if no material has a yield
  strength, leave the field out entirely and set `min_safety_factor = None`. `pass =
  min_sf ≥ case.output.min_safety_factor`.
- **Files to create / modify:** `crates/fema-structural/src/results.rs`, `lib.rs`.
- **Interface:**
  ```rust
  pub fn static_result_set(input: &FemInput, mesh: Arc<Mesh>, sol: &StaticSolution, ss: &NodalStressStrain,
      reactions: Vec<GroupReaction>, quality: Option<&MeshQualityReport>) -> Result<ResultSet, StructuralError>;
  ```
  with one step `id = "static"`, `label = "Static"`, and `Summary::StructuralStatic`.
- **Implementation notes:** Extremum locations = node coordinates. `total_mass` from
  `structural_mass`. `MeshStats` from the mesh plus quality.
- **Acceptance criteria / tests:** On the uniaxial patch test (σ = 1e5 Pa, material yield
  250e6): von_mises = 1e5 everywhere, min SF = 2500, pass = true with the default 1.0,
  strain field xy-component = γ/2, max displacement extremum located on the XMAX face.
  A material without yield → no `safety_factor` field and `min_safety_factor: None`.
- **Out of scope:** Writing files (M1-29).

---

### M1-28 — Pipeline skeleton & mesh stage
- **Milestone / Crate:** M1 / fema-pipeline
- **Depends on:** M0-07, M0-11, M0-15, M1-23, M1-25, M1-26
- **Size:** M
- **Goal:** Implement `fema_pipeline::{run, run_loaded, RunOptions, StopAfter, RunOutcome, PipelineError}`
  (contracts §15) with the load-case, mesh, groups and materials stages and the
  analysis-dispatch skeleton.
- **Context:** Flow of `run_loaded`:
  1. `Stage::LoadCase`: `MaterialLibrary::load_default()`, `case.validate(ctx{library, case_dir})`.
     Errors → `PipelineError::Validation`.
  2. Create `ResultsDir` (default `<case-dir>/<name>.results/`), copy the case file to `case.toml`.
  3. Wrap `ctx.progress` in a `FileLogSink` that appends every event (stage timings, tool
     output, residuals) to `logs/fema.log`, then forwards it.
  4. FEM analyses: `Stage::Mesh` → `fema_mesh::generate_mesh(case, results/mesh, ctx)` →
     `quality_report` → write `mesh/quality.json` + `ResultsDir::write_mesh`. Re-validate
     with `MeshTags` from the mesh (unknown face tags become errors now) →
     `resolve_groups` → `resolve_materials`. `StopAfter::Mesh` returns here.
  5. Dispatch on `AnalysisKind` inside a local rayon pool
     (`ThreadPoolBuilder::new().num_threads(opts.threads.or(case.solver.threads).unwrap_or(0))`):
     return `PipelineError::Stage{source: anyhow!("analysis X not implemented yet")}` for
     every kind for now. Later tasks (M1-29, M2-18, M3-12, M5-18) fill in the arms, each in its own file.
  6. CFD analyses skip steps 4–5 (handled by M5-18).
- **Files to create / modify:** `crates/fema-pipeline/src/{lib.rs,options.rs,error.rs,stages.rs,mesh_stage.rs,logging.rs}`, `tests/pipeline_mesh.rs`.
- **Interface:** contracts §15. Internal: `pub(crate) struct Prepared { case: LoadedCase, results: ResultsDir, mesh: Arc<Mesh>, groups: ResolvedGroups, materials: ElementMaterials, quality: MeshQualityReport }`.
- **Implementation notes:** `FileLogSink` formats lines as `[12.345s] [mesh] message`. Wrap
  every error with its stage (`PipelineError::Stage { stage, source }`). Record stage
  times in `RunOutcome::stage_times`. Cancelled → `PipelineError::Cancelled`. Don't delete
  an existing results dir. Overwrite the files instead.
- **Acceptance criteria / tests:** Integration test with no gmsh: write a testkit box mesh
  to `box.msh` (`write_msh_tet10`), write a case TOML referencing it (structural.static,
  groups on faces 1/2, inline material) into a temp dir, then `run(.., StopAfter::Mesh)`.
  Afterwards the results dir has `case.toml`, `mesh/nodes.f64`, `mesh/quality.json` and
  `logs/fema.log`, and `RunOutcome.quality` is Some. An invalid case (unknown group) →
  `PipelineError::Validation` whose Display contains the group name. A face tag that's
  missing from the mesh → validation error after meshing.
- **Out of scope:** Analysis stages (M1-29 and later), reports (M2-17).

---

### M1-29 — Pipeline structural static stage + VTK output
- **Milestone / Crate:** M1 / fema-pipeline
- **Depends on:** M1-28, M1-27, M1-19
- **Size:** M
- **Goal:** Implement the `structural.static` arm: solve → recover → reactions → package →
  write the result set → VTK.
- **Context:** Use `fema_structural::{solve_static, recover_stress_strain, reactions, static_result_set}`
  (contracts §10, M1-27), then `ResultsDir::write_result_set`. If `[output] vtk` (default
  true): `fema_post::vtu::write_result_set_vtk(.., Base64)` → `vtk/static.vtu`, and add the
  file to the manifest `vtk_files`. Stages: Assemble/Solve (inside the solver),
  `PostProcess`, `WriteResults`.
- **Files to create / modify:** `crates/fema-pipeline/src/structural.rs`, `stages.rs` (dispatch arm), `tests/pipeline_static.rs`.
- **Interface:** `pub(crate) fn run_structural_static(p: &Prepared, ctx: &RunContext) -> Result<Summary, PipelineError>`.
- **Implementation notes:** Keep the `Arc<Mesh>` from `Prepared` so it isn't cloned. Put
  the summary into `RunOutcome.summary`.
- **Acceptance criteria / tests:** End to end without gmsh: box .msh uniaxial bar case
  (rollers + force) → `run(StopAfter::All)` → `summary.json` max displacement 5e-7
  (1e-6 rel), `vtk/static.vtu` exists, and `manifest.json` lists the static fields. A
  cantilever with gravity → reactions sum to −weight.
- **Out of scope:** Reports (M2-17), modal (M2-18).

---

### M1-30 — CLI skeleton, progress printer & `fema check`
- **Milestone / Crate:** M1 / fema-cli
- **Depends on:** M0-07, M0-09, M0-10
- **Size:** M
- **Goal:** The `fema` binary with clap subcommands, tracing setup, Ctrl-C cancellation,
  a progress printer (a `ProgressSink`), exit codes, and a full `fema check`.
- **Context:** Spec CLI:
  ```
  fema run <case.toml>           # mesh + solve + post-process
  fema mesh <case.toml>          # mesh only, print quality report
  fema check <case.toml>         # validate case file and dependencies
  fema report <results-dir>      # (re)generate report
  fema materials [list|show]     # inspect material library
  fema gui [case.toml]           # launch GUI
  ```
  Progress output with per-stage timing; non-zero exit code on failure. Exit codes
  (contracts §15): 0 ok, 1 runtime failure, 2 usage/validation error, 3 missing external
  tool, 130 cancelled.
- **Files to create / modify:** `crates/fema-cli/src/{main.rs,cli.rs,printer.rs,commands/mod.rs,commands/check.rs}`, stubs for the other commands that print "not yet implemented" and exit 1.
- **Interface:** `printer::ConsolePrinter: ProgressSink` (constructor takes `verbose: bool`, `quiet: bool`).
  Global flags `-v/--verbose`, `-q/--quiet`. `commands::check::run(path) -> anyhow::Result<i32>`.
- **Implementation notes:**
  - `ConsolePrinter`: on `StageStarted`, print `▸ Mesh …`. On `StageFinished`, print
    `✓ Mesh  3.21 s  (summary)` (via `console::style`). Tool `Log` lines are shown only with
    `--verbose`; otherwise the latest line goes in an indicatif spinner. Print `Residuals`
    at most once per second. Respect `--quiet` (errors only). Must be `Send + Sync`
    (use a Mutex inside).
  - Ctrl-C: `ctrlc::set_handler` → `CancelToken::cancel()`. A second Ctrl-C exits immediately (130).
  - Tracing: `tracing_subscriber::fmt().with_env_filter(EnvFilter::try_from_env("FEMA_LOG").unwrap_or("warn"))` to stderr.
  - `fema check <case>`: parse (`LoadedCase::load`; a parse error prints the toml
    message → exit 2), validate with `MaterialLibrary::load_default()` and `case_dir`, check
    tools: gmsh needed for step/stl geometry, OpenFOAM for cfd analyses (`ToolPaths::detect().require`).
    Print a ✓/✗ checklist ("case file parsed", "N errors, M warnings" with diagnostics,
    "geometry file found", "gmsh 4.13.1 found at /usr/bin/gmsh"). Exit 0 if no errors;
    2 for validation errors; 3 for a missing tool.
  - Error → exit code mapping: downcast `anyhow::Error` to `PipelineError` (Validation/Case
    → 2, Tool → 3, Cancelled → 130, others → 1). Print errors with their full chain (`{:#}`).
- **Acceptance criteria / tests:** `assert_cmd`: `fema --help` lists all 6 subcommands.
  `fema check` on a valid case (with an existing dummy `.msh` geometry file; no gmsh
  needed for .msh) → exit 0. A case with an unknown group → exit 2 and stdout contains
  `did you mean`. A nonexistent case file → exit 2. A printer unit test: feeding
  Started/Finished events produces a line containing the stage label and seconds.
- **Out of scope:** `run`/`mesh` (M1-31), `report` (M2-17), `materials` (M2-11), `gui` (M4-26).

---

### M1-31 — CLI `fema mesh` and `fema run`
- **Milestone / Crate:** M1 / fema-cli
- **Depends on:** M1-30, M1-29
- **Size:** S
- **Goal:** Implement `fema mesh <case>` (prints the quality report) and `fema run <case>`
  (full run, prints a key-results summary) on top of `fema_pipeline::run`.
- **Context:** Results go to `<case-name>.results/` next to the case file. Options for
  `run`: `--threads N`, `--results-dir DIR`, `--no-report`. `mesh` uses `StopAfter::Mesh`.
- **Files to create / modify:** `crates/fema-cli/src/commands/{mesh.rs,run.rs}`, `tests/cli_run.rs`.
- **Interface:** `commands::mesh::run(args) -> anyhow::Result<i32>`, `commands::run::run(args) -> anyhow::Result<i32>`,
  plus `pub fn print_summary(s: &Summary)` covering **all** `Summary` variants:
  - static: max displacement [mm], max von Mises [MPa], min safety factor + PASS/FAIL, reactions table
  - modal: mode table (index, Hz, effective-mass fractions x/y/z %)
  - thermal: max/min T [K and °C], heat flows table, probe final values
  - cfd: iterations/converged, force, Cd, Cl, Δp, y+ range
- **Implementation notes:** Quality report printing: nodes, elements, min/avg quality, a
  10-bin text histogram, and warnings in yellow. Exit 1 if the pass/fail verdict is FAIL?
  **No**: a FAIL verdict is still a successful run (exit 0) but is printed prominently.
- **Acceptance criteria / tests:** `assert_cmd` without gmsh: the uniaxial `.msh` case from
  M1-29 → `fema run` exit 0, stdout contains "max displacement" and "PASS", and the
  results dir exists. `fema mesh` → stdout contains "Elements" and the count. `--results-dir`
  is honoured.
- **Out of scope:** Report generation (M2-17).

---

### M1-32 — Benchmark: cantilever static (+convergence)
- **Milestone / Crate:** M1 / fema-validation
- **Depends on:** M1-15, M1-16, M1-18, M0-12, M0-14
- **Size:** M
- **Goal:** Automated test: cantilever tip deflection and bending stress vs beam theory on
  4 mesh refinements, with a convergence-rate check.
- **Context:** Geometry: box [0,0.2]×[0,0.02]×[0,0.02] (L = 0.2, b = h = 0.02), steel
  E = 210e9, ν = 0.3. Fixed on XMIN (face 1), force (0,0,−1000) N on XMAX (face 2).
  I = b·h³/12 = 1.3333e-8 m⁴, A = 4e-4 m², G = E/(2(1+ν)), κ = 5/6.
  Reference: δ = PL³/(3EI) + PL/(κGA) = 9.5238e-4 + 7.43e-6 = 9.598e-4 m (Timoshenko).
  Bending stress at x = L/2 on the top fibre (z = h, distance c = h/2 from the neutral
  axis): σxx = P(L−x)c/I = 75 MPa (tension at the top for a downward load).
- **Files to create / modify:** `crates/fema-validation/tests/structural_cantilever.rs`, `crates/fema-validation/src/lib.rs` (shared helper `run_static(mesh, case) -> (StaticSolution, NodalStressStrain)` if useful).
- **Interface:** Test functions only (plus helpers in `fema_validation`).
- **Implementation notes:** Build `Case` values with `fema_testkit::cases` and meshes with
  `box_mesh` divisions [8,1,1], [16,2,2], [32,4,4], [64,8,8]. Tip deflection = mean u_z
  over the nodes of XMAX. Stress: nodal σxx at the nodes with x = 0.1 and z = 0.02
  (average them). Accuracy check on the finest mesh: δ within 2% and σ within 3%.
  Convergence check on successive differences d_i = |q_i − q_{i+1}|: observed rate
  log2(d_i/d_{i+1}) ≥ 1.5 for δ (displacement-type), ≥ 1.0 for σ, using
  `fema_testkit::assert_convergence` on the differences. Mark the finest mesh test
  `#[ignore]` in debug builds (`#[cfg_attr(debug_assertions, ignore = "run with --release")]`).
- **Acceptance criteria / tests:** `cargo test --release -p fema-validation --test structural_cantilever` passes. On failure, the test prints a table of h, δ, error and rate.
- **Out of scope:** Remote moment variant (M2-23), modal (M2-22).

---

### M1-33 — Benchmark: Lamé thick cylinder (+convergence)
- **Milestone / Crate:** M1 / fema-validation
- **Depends on:** M1-15, M1-16, M1-18, M0-13, M0-14
- **Size:** M
- **Goal:** Automated test: thick-walled cylinder under internal pressure vs Lamé, in plane strain.
- **Context:** Quarter annulus from `fema_testkit::annulus_mesh`: ri = 0.05, ro = 0.1,
  θ ∈ [0, π/2], height 0.01. E = 210e9, ν = 0.3, internal pressure p = 10 MPa (`pressure`
  load, value 1e7, on face INNER = 1). Supports: THETA0 (face 3, the y = 0 plane) pinned y;
  THETA1 (face 4, the x = 0 plane) pinned x; ZMIN and ZMAX (faces 5, 6) pinned z (plane strain).
  Exact: σθ(ri) = p(ro²+ri²)/(ro²−ri²) = 16.667 MPa, σr(ri) = −10 MPa,
  u_r(ri) = (1+ν)p ri²/(E(ro²−ri²))·[(1−2ν)ri + ro²/ri] = 4.5397e-6 m.
- **Files to create / modify:** `crates/fema-validation/tests/structural_lame.rs`.
- **Interface:** Test functions only.
- **Implementation notes:** Divisions (r, θ, z): [2,4,1], [4,8,1], [8,16,1], [16,32,1].
  u_r = u·(x,y)/r averaged over INNER nodes. Hoop stress at INNER nodes: t = (−sinθ, cosθ, 0),
  σθ = tᵀσt (convert Voigt to tensor). Accuracy (finest): u_r within 0.5%, σθ within 2%.
  Also check σθ at the outer surface: 2p ri²/(ro²−ri²) = 6.667 MPa within 2%. Convergence
  of the u_r error vs the exact solution: rate ≥ 1.5 (errors strictly decreasing).
- **Acceptance criteria / tests:** Passes in release.
- **Out of scope:** Open-ended cylinder variants.

---

### M1-34 — Benchmark: plate with hole Kt (gmsh)
- **Milestone / Crate:** M1 / fema-validation
- **Depends on:** M1-25, M1-15, M1-16, M1-18, M0-14
- **Size:** M
- **Goal:** Feature-gated (`test-gmsh`) test: the stress concentration at a circular hole in
  a plate under tension is ≈ 3.
- **Context:** Quarter model generated by a gmsh OCC script written in the test:
  `SetFactory("OpenCASCADE"); Box(1) = {0,0,0, 0.1,0.1,0.002}; Cylinder(2) = {0,0,-0.001, 0,0,0.004, 0.005}; BooleanDifference(3) = { Volume{1}; Delete; }{ Volume{2}; Delete; }; Save "plate.step";`
  (full plate 0.2×0.2, hole radius r = 0.005, so D/W = 0.05, thickness 2 mm). Steel.
  Tension σ0 = 10 MPa on the x = 0.1 face (`pressure` with value −1e7). Symmetry: x = 0 face
  pinned x, y = 0 face pinned y, z = 0 face pinned z. Peterson for D/W = 0.05:
  Kt_net ≈ 3 − 3.14(0.05) + 3.667(0.05)² − 1.527(0.05)³ = 2.852,
  Kt_gross = Kt_net/(1 − 0.05) ≈ 3.00. Peak σxx sits at (0, r, z) on the hole.
- **Files to create / modify:** `crates/fema-validation/tests/structural_plate_hole.rs`.
- **Interface:** Test functions only.
- **Implementation notes:** Find face tags at run time by loading the geometry
  (`fema_geometry::load_geometry`) and classifying faces by centroid/normal (hole face:
  every vertex has x²+y² ≈ r²). Mesh with `size = 0.004` and a refine on the hole face with
  sizes 0.001, 0.0005 and 0.00025 (3 refinements). Kt = max nodal σxx on hole nodes / σ0.
  Accept 2.85 ≤ Kt ≤ 3.15 on the finest mesh, and require |Kt − 3.0| to decrease over the
  refinements (monotone).
- **Acceptance criteria / tests:** `cargo test --release -p fema-validation --features test-gmsh --test structural_plate_hole` passes with gmsh installed. It's ignored without the feature.
- **Out of scope:** Fatigue notch factors.

---

### M1-35 — End-to-end CLI tests with gmsh (STEP & STL)
- **Milestone / Crate:** M1 / fema-cli
- **Depends on:** M1-31
- **Size:** S
- **Goal:** Feature-gated (`test-gmsh`) end-to-end tests of `fema check|mesh|run` on real STEP and STL geometry.
- **Context:** Generate the fixtures with gmsh in the test setup:
  - STEP: `SetFactory("OpenCASCADE"); Box(1) = {0,0,0, 0.1,0.02,0.02}; Save "box.step";`
  - STL: `SetFactory("OpenCASCADE"); Box(1) = {0,0,0, 100,20,20}; Mesh.MeshSizeMax = 5; Mesh 2; Save "box_mm.stl";` (mm, so use `stl_scale = 0.001`)
  Face tags: determine them at run time with `fema_geometry::load_geometry` (classify by
  face centroid: x≈0 → fixed group, x≈max → load group) and write the case TOML with
  those tags.
- **Files to create / modify:** `crates/fema-cli/tests/e2e_gmsh.rs`.
- **Interface:** Tests only.
- **Implementation notes:** Cantilever: fixed at x = 0, force (0,0,−100) at x = 0.1,
  mesh size 0.004, material inline steel. Expected tip deflection ≈ PL³/(3EI) =
  100·0.001/(3·210e9·1.3333e-8) = 1.19e-5 m (+ shear). Accept within 5%. The STL variant
  gives the same answer within 5%. A broken STL (write it, drop one facet) → `fema run`
  exit code ≠ 0 and stderr contains "not watertight".
- **Acceptance criteria / tests:** Pass with `--features test-gmsh` when gmsh is installed.
- **Out of scope:** Performance.

---

### M1-36 — CI: gmsh job & release-mode validation job
- **Milestone / Crate:** M1 / workspace
- **Depends on:** M0-02, M1-35
- **Size:** S
- **Goal:** Extend `.github/workflows/ci.yml` with (a) a `gmsh` job and (b) a
  `validation` job that runs `fema-validation` benchmarks in release mode.
- **Context:** Ubuntu: `sudo apt-get install -y gmsh`. The features are listed in README conventions.
- **Files to create / modify:** `.github/workflows/ci.yml`.
- **Interface:** Jobs:
  - `gmsh`: `cargo test --release -p fema-geometry -p fema-mesh -p fema-pipeline -p fema-cli -p fema-validation --features test-gmsh` (pass features per package with `--features fema-geometry/test-gmsh,…`
    or run one cargo invocation per package).
  - `validation`: `cargo test --release -p fema-validation`.
- **Implementation notes:** Use `timeout-minutes: 60`. Cache cargo. Print `gmsh --version`.
- **Acceptance criteria / tests:** YAML is valid. The commands work locally when gmsh is installed.
- **Out of scope:** Other tools' jobs.

