# FEMA — Shared Interface Contracts

These contracts are **binding** for every task. Parallel agents implement against
the signatures below instead of re-deciding them. If a task needs a small extension
(an extra helper method, an extra enum variant), add it *additively* and keep every
name/signature here intact. Section numbers (§N) are referenced from task files.

Conventions used in sketches: `#[derive(...)]` lines are abbreviated as
`// derive: Debug, Clone, PartialEq, Serialize, Deserialize`. All physical
quantities are SI (m, kg, s, N, Pa, K, W, J). Angles in the case file are degrees,
internally radians.

---

## §1 Primitive types & constants (`fema-core::ids`, `fema-core::constants`, `fema-core::math`)

```rust
// fema-core/src/ids.rs
pub type NodeIdx = u32;      // 0-based index into Mesh::nodes
pub type ElemIdx = u32;      // 0-based index into Mesh::tets
pub type EntityTag = u32;    // Gmsh/CAD entity tag (face id, volume id, curve id, vertex id); >= 1
pub type Vec3 = [f64; 3];

// fema-core/src/constants.rs
pub const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8; // W/(m²·K⁴)
pub const STANDARD_GRAVITY: f64 = 9.806_65;          // m/s²
pub const ZERO_CELSIUS: f64 = 273.15;                // K

// fema-core/src/math.rs — tiny helpers on [f64;3] (no external crate needed)
pub fn add(a: Vec3, b: Vec3) -> Vec3;
pub fn sub(a: Vec3, b: Vec3) -> Vec3;
pub fn scale(a: Vec3, s: f64) -> Vec3;
pub fn dot(a: Vec3, b: Vec3) -> f64;
pub fn cross(a: Vec3, b: Vec3) -> Vec3;
pub fn norm(a: Vec3) -> f64;
pub fn normalize(a: Vec3) -> Option<Vec3>;            // None if |a| < 1e-300
pub struct Aabb { pub min: Vec3, pub max: Vec3 }      // derive: Debug, Clone, Copy, PartialEq, Serialize, Deserialize
impl Aabb {
    pub fn empty() -> Self;                            // min=+inf, max=-inf
    pub fn from_points<'a>(pts: impl IntoIterator<Item = &'a Vec3>) -> Self;
    pub fn extend(&mut self, p: Vec3);
    pub fn size(&self) -> Vec3;
    pub fn center(&self) -> Vec3;
    pub fn diagonal(&self) -> f64;
    pub fn contains(&self, p: Vec3, tol: f64) -> bool;
}
```

Small dense matrices inside element routines use `nalgebra` fixed-size types
(`SMatrix<f64, 6, 6>`, `SMatrix<f64, 30, 30>`, `Matrix3<f64>`). Global sparse /
large dense linear algebra uses `faer`. GUI math uses `glam` (f32).

---

## §2 Mesh data model (`fema-core::mesh`)

### §2.1 Node ordering conventions (CRITICAL)

Internal ordering = **VTK / CalculiX / Elmer** ordering.

**Tet10** (corner nodes 0–3, mid-edge nodes 4–9):

| local node | position |
|---|---|
| 0,1,2,3 | corners |
| 4 | mid (0,1) |
| 5 | mid (1,2) |
| 6 | mid (0,2) |
| 7 | mid (0,3) |
| 8 | mid (1,3) |
| 9 | mid (2,3) |

Reference element: node 0 at (0,0,0), 1 at (1,0,0), 2 at (0,1,0), 3 at (0,0,1).
Natural coords (ξ, η, ζ); volume coords L0 = 1−ξ−η−ζ, L1 = ξ, L2 = η, L3 = ζ.
Positive orientation: `dot(cross(x1−x0, x2−x0), x3−x0) > 0`.

**Gmsh** Tet10 (element type 11) differs: Gmsh node 8 = mid(2,3), node 9 = mid(1,3).
Conversion: `fema[i] = gmsh[GMSH_TET10_TO_FEMA[i]]` with
`GMSH_TET10_TO_FEMA = [0,1,2,3,4,5,6,7,9,8]` (same array converts back).

**Tri6** (Gmsh type 9, VTK type 22 — identical): corners 0,1,2; 3 = mid(0,1),
4 = mid(1,2), 5 = mid(2,0). Normal by right-hand rule over (0,1,2).
Flipping a Tri6: `[c0,c1,c2,m01,m12,m20] → [c0,c2,c1,m20,m12,m01]` i.e. index
permutation `[0,2,1,5,4,3]`.

**Line3** (Gmsh type 8, VTK type 21 — identical): `[end0, end1, mid]`.

**Tet10 local faces** (outward normal for a positively oriented tet), as Tri6
local-node lists:

```rust
pub const TET10_FACES: [[usize; 6]; 4] = [
    [0, 2, 1, 6, 5, 4], // face 0, opposite node 3   (CalculiX face S1)
    [0, 1, 3, 4, 8, 7], // face 1, opposite node 2   (CalculiX face S2)
    [1, 2, 3, 5, 9, 8], // face 2, opposite node 0   (CalculiX face S3)
    [0, 3, 2, 7, 9, 6], // face 3, opposite node 1   (CalculiX face S4)
];
pub const TET10_EDGES: [[usize; 3]; 6] = [ // [corner a, corner b, mid node]
    [0, 1, 4], [1, 2, 5], [0, 2, 6], [0, 3, 7], [1, 3, 8], [2, 3, 9],
];
pub const GMSH_TET10_TO_FEMA: [usize; 10] = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8];
/// Re-orders a negatively oriented Tet10 into a positive one (swap corners 1<->2).
pub const TET10_FLIP: [usize; 10] = [0, 2, 1, 3, 6, 5, 4, 7, 9, 8];
pub const TRI6_FLIP: [usize; 6] = [0, 2, 1, 5, 4, 3];
/// Split of a Tet10 into 8 linear sub-tets (for slicing / locating / viz).
pub const TET10_SUBTETS: [[usize; 4]; 8] = [
    [0, 4, 6, 7], [4, 1, 5, 8], [6, 5, 2, 9], [7, 8, 9, 3],
    [4, 9, 5, 8], [4, 9, 8, 7], [4, 9, 7, 6], [4, 9, 6, 5],
];
/// Split of a Tri6 into 4 linear triangles (same orientation as parent).
pub const TRI6_SUBTRIS: [[usize; 3]; 4] = [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]];
```

### §2.2 `Mesh`

```rust
// derive: Debug, Clone, PartialEq, Default
pub struct Mesh {
    pub nodes: Vec<Vec3>,
    /// Quadratic tetrahedra, internal ordering (§2.1), positively oriented after `normalize()`.
    pub tets: Vec<[NodeIdx; 10]>,
    /// Volume entity tag of each tet (CAD volume id, >= 1).
    pub tet_volume: Vec<EntityTag>,
    /// Boundary / interface Tri6 faces carried over from Gmsh surface entities.
    pub tris: Vec<[NodeIdx; 6]>,
    /// Surface entity tag (CAD face id) of each tri.
    pub tri_face: Vec<EntityTag>,
    /// Owning tet + local face index; filled by `link_boundary()`. Same length as `tris` after linking.
    pub tri_parent: Vec<TriParent>,
    /// Line3 elements on CAD curves (edges).
    pub lines: Vec<[NodeIdx; 3]>,
    pub line_curve: Vec<EntityTag>,
    /// Point elements on CAD vertices.
    pub points: Vec<NodeIdx>,
    pub point_vertex: Vec<EntityTag>,
}

// derive: Debug, Clone, Copy, PartialEq, Eq
pub struct TriParent { pub tet: ElemIdx, pub local_face: u8 }

impl Mesh {
    pub fn n_nodes(&self) -> usize;
    pub fn n_tets(&self) -> usize;
    pub fn bbox(&self) -> Aabb;
    /// Structural checks: array lengths consistent, indices in range, no degenerate tets.
    pub fn validate(&self) -> Result<(), MeshError>;
    /// Signed volume of the *linear* tet spanned by the 4 corners (/6 included).
    pub fn tet_corner_volume(&self, e: ElemIdx) -> f64;
    /// Flip negatively oriented tets with TET10_FLIP. Returns number flipped.
    pub fn fix_orientation(&mut self) -> usize;
    /// For every tri find the owning tet face (match corner node sets), store TriParent,
    /// and re-order the tri (TRI6_FLIP) so its normal points out of the owning tet.
    /// For interface tris shared by two tets the first found tet wins (warn via tracing).
    /// Error if a tri matches no tet face.
    pub fn link_boundary(&mut self) -> Result<(), MeshError>;
    /// fix_orientation() + link_boundary().
    pub fn normalize(&mut self) -> Result<(), MeshError>;
    /// Sorted distinct volume / face / curve / vertex tags present.
    pub fn volume_tags(&self) -> Vec<EntityTag>;
    pub fn face_tags(&self) -> Vec<EntityTag>;
    pub fn curve_tags(&self) -> Vec<EntityTag>;
    pub fn vertex_tags(&self) -> Vec<EntityTag>;
}

// derive: Debug, thiserror::Error
pub enum MeshError {
    #[error("inconsistent mesh arrays: {0}")] Inconsistent(String),
    #[error("node index {index} out of range ({n_nodes} nodes) in {what}")] IndexOutOfRange { index: u32, n_nodes: usize, what: &'static str },
    #[error("degenerate tetrahedron {0} (zero volume)")] Degenerate(ElemIdx),
    #[error("boundary triangle {0} does not match any tetrahedron face")] OrphanTri(usize),
}
```

### §2.3 `UnstructuredMesh` (CFD / general visualization; `fema-post::results`)

```rust
/// Linear unstructured mesh with VTK cell types (10 tet, 12 hex, 13 wedge, 14 pyramid, 5 tri, 9 quad, 7 polygon).
// derive: Debug, Clone, PartialEq, Default
pub struct UnstructuredMesh {
    pub points: Vec<Vec3>,
    pub connectivity: Vec<u32>,
    /// offsets[i]..offsets[i+1] slices connectivity for cell i; len = n_cells + 1.
    pub offsets: Vec<u32>,
    pub cell_types: Vec<u8>,
}
// derive: Debug, Clone, PartialEq
pub struct SurfacePatch {          // one CFD boundary patch (from foamToVTK POLYDATA)
    pub name: String,
    pub mesh: UnstructuredMesh,    // polygons (types 5/9/7)
    pub point_fields: Vec<Field>,
    pub cell_fields: Vec<Field>,
}
```

---

## §3 Groups (`fema-core::groups`)

TOML: `[groups] name = { faces = [..], volumes = [..], edges = [..], vertices = [..] }`
(all keys optional, default empty). The implicit group **`all`** = all volumes of the
mesh; defining a group named `all` explicitly is a validation error.

```rust
// derive: Debug, Clone, PartialEq, Default, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct GroupDef {
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub faces: Vec<EntityTag>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub volumes: Vec<EntityTag>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub edges: Vec<EntityTag>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub vertices: Vec<EntityTag>,
}
impl GroupDef { pub fn is_empty(&self) -> bool; }

// derive: Debug, Clone, PartialEq, Default
pub struct ResolvedGroup {
    pub name: String,
    pub tris: Vec<u32>,      // indices into Mesh::tris whose tri_face ∈ faces
    pub tets: Vec<ElemIdx>,  // indices into Mesh::tets whose tet_volume ∈ volumes
    pub lines: Vec<u32>,
    pub points: Vec<u32>,
    /// Sorted, deduplicated union of all nodes of the tris (6), tets (10), lines (3), points (1).
    pub nodes: Vec<NodeIdx>,
}
// derive: Debug, Clone, Default
pub struct ResolvedGroups { pub groups: std::collections::BTreeMap<String, ResolvedGroup> }
impl ResolvedGroups {
    pub fn get(&self, name: &str) -> Result<&ResolvedGroup, GroupError>;
}
pub fn resolve_groups(mesh: &Mesh, defs: &BTreeMap<String, GroupDef>) -> Result<ResolvedGroups, GroupError>;
// derive: Debug, thiserror::Error
pub enum GroupError {
    #[error("unknown group '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    Unknown { name: String, suggestion: Option<String> },
    #[error("group '{group}' references {kind} {tag} which does not exist in the mesh")]
    MissingEntity { group: String, kind: &'static str, tag: EntityTag },
    #[error("group '{0}' is empty")] Empty(String),
}
```

---

## §4 Materials (`fema-core::material`)

### §4.1 On-disk record (library files, user file, inline in case)

`materials.toml` (built-in and `~/.config/fema/materials.toml`) is a list of
`[[material]]` tables:

```toml
[[material]]
name = "Al6061-T6"
description = "Aluminium 6061-T6 (typical)"
model = "isotropic"            # "isotropic" | "orthotropic"
density = 2700.0               # kg/m³
youngs_modulus = 68.9e9        # Pa       (isotropic)
poisson_ratio = 0.33           #          (isotropic)
# orthotropic instead: e1,e2,e3 [Pa], g12,g23,g13 [Pa], nu12,nu23,nu13
yield_strength = 276e6         # Pa (optional)
ultimate_strength = 310e6      # Pa (optional)
conductivity = 167.0           # W/(m·K), or [k1, k2, k3] (orthotropic, material axes)
specific_heat = 896.0          # J/(kg·K)
emissivity = 0.1               # 0..1
```

```rust
/// Flat, all-optional serde mirror of one TOML material table (minus assignment keys).
// derive: Debug, Clone, PartialEq, Default, Serialize, Deserialize
pub struct MaterialRecord {
    pub description: Option<String>,
    pub model: Option<ElasticModel>,          // presence => this is a full inline definition
    pub density: Option<f64>,
    pub youngs_modulus: Option<f64>, pub poisson_ratio: Option<f64>,
    pub e1: Option<f64>, pub e2: Option<f64>, pub e3: Option<f64>,
    pub g12: Option<f64>, pub g23: Option<f64>, pub g13: Option<f64>,
    pub nu12: Option<f64>, pub nu23: Option<f64>, pub nu13: Option<f64>,
    pub yield_strength: Option<f64>, pub ultimate_strength: Option<f64>,
    pub conductivity: Option<Conductivity>,
    pub specific_heat: Option<f64>,
    pub emissivity: Option<f64>,
}
// derive: Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize ; #[serde(rename_all = "snake_case")]
pub enum ElasticModel { Isotropic, Orthotropic }

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(untagged)]
pub enum Conductivity { Isotropic(f64), Orthotropic([f64; 3]) }

/// Named record as stored in library files.
// derive: Debug, Clone, PartialEq, Serialize, Deserialize
pub struct NamedMaterialRecord { pub name: String, #[serde(flatten)] pub record: MaterialRecord }
// derive: Debug, Clone, PartialEq, Serialize, Deserialize
pub struct MaterialFile { #[serde(default, rename = "material")] pub materials: Vec<NamedMaterialRecord> }
```

### §4.2 Validated material

```rust
// derive: Debug, Clone, PartialEq, Serialize
pub enum Elastic {
    Isotropic { youngs_modulus: f64, poisson_ratio: f64 },
    Orthotropic { e1: f64, e2: f64, e3: f64, g12: f64, g23: f64, g13: f64, nu12: f64, nu23: f64, nu13: f64 },
}
// derive: Debug, Clone, PartialEq, Serialize
pub struct Material {
    pub name: String,
    pub description: Option<String>,
    pub density: Option<f64>,
    pub elastic: Option<Elastic>,
    pub yield_strength: Option<f64>,
    pub ultimate_strength: Option<f64>,
    pub conductivity: Option<Conductivity>,
    pub specific_heat: Option<f64>,
    pub emissivity: Option<f64>,
}
impl Material {
    /// Validates: positive moduli/density/k/cp; isotropic −1 < ν < 0.5; orthotropic compliance
    /// matrix positive definite (equivalently 1−ν12ν21−ν23ν32−ν13ν31−2ν21ν32ν13 > 0 and
    /// ν_ij² < E_i/E_j); 0 ≤ ε ≤ 1; yield ≤ ultimate if both. Missing model-specific keys => error naming them.
    pub fn from_record(name: &str, rec: &MaterialRecord) -> Result<Material, MaterialError>;
    pub fn to_record(&self) -> MaterialRecord;
}

/// Local material coordinate system for orthotropic properties (case file: `orientation`).
// derive: Debug, Clone, Copy, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct Orientation { pub axis1: Vec3, pub axis2: Vec3 }
impl Orientation {
    /// Rows = local axes e1, e2, e3 expressed in global coords. e1 = normalize(axis1),
    /// e2 = normalize(axis2 − (axis2·e1) e1), e3 = e1 × e2. Error if parallel/zero.
    pub fn rotation(&self) -> Result<[[f64; 3]; 3], MaterialError>;
}

pub struct MaterialLibrary { /* BTreeMap<String, (Material, MaterialSource)> */ }
// derive: Debug, Clone, Copy, PartialEq, Eq, Serialize
pub enum MaterialSource { BuiltIn, User, Inline }
impl MaterialLibrary {
    pub fn empty() -> Self;
    pub fn builtin() -> Self;                                  // filled in task M2-10 (empty until then)
    pub fn from_toml_str(s: &str, source: MaterialSource) -> Result<Self, MaterialError>;
    pub fn user_file_path() -> Option<PathBuf>;                // $XDG_CONFIG_HOME/fema/materials.toml or ~/.config/fema/materials.toml
    /// builtin() overlaid with the user file (user entries replace built-ins with same name; warn).
    pub fn load_default() -> Result<Self, MaterialError>;
    pub fn insert(&mut self, m: Material, source: MaterialSource);
    pub fn get(&self, name: &str) -> Option<&Material>;        // exact name match
    pub fn source(&self, name: &str) -> Option<MaterialSource>;
    pub fn names(&self) -> Vec<String>;
    pub fn suggest(&self, name: &str) -> Option<String>;       // strsim::jaro_winkler best match > 0.8
}
// derive: Debug, thiserror::Error
pub enum MaterialError {
    #[error("material '{name}': {msg}")] Invalid { name: String, msg: String },
    #[error("material '{name}': missing property '{prop}'")] Missing { name: String, prop: &'static str },
    #[error("material file parse error: {0}")] Parse(String),
    #[error("unknown material '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    Unknown { name: String, suggestion: Option<String> },
    #[error("io error: {0}")] Io(#[from] std::io::Error),
}
```

### §4.3 Per-element material table (`fema-core::assign`)

```rust
// derive: Debug, Clone
pub struct ResolvedMaterial {
    pub material: Material,
    pub orientation: Option<Orientation>,
    pub source: MaterialSource,
    pub assignment_index: usize,           // index into Case::materials
}
// derive: Debug, Clone
pub struct ElementMaterials {
    pub materials: Vec<ResolvedMaterial>,  // one per case [[material]] entry
    pub tet_material: Vec<u16>,            // per tet index into `materials`
}
/// Rules: assignment with `model` set => inline definition; otherwise looked up in `library`.
/// `groups` must reference volume groups (or the implicit `all`); empty `groups` = `all`.
/// Every tet must get exactly one material: unassigned tets or double assignment => error.
pub fn resolve_materials(case: &Case, mesh: &Mesh, groups: &ResolvedGroups, library: &MaterialLibrary)
    -> Result<ElementMaterials, AssignError>;
```

### §4.4 FEM input bundle (`fema-core::fem_input`)

```rust
pub struct FemInput<'a> {
    pub case: &'a Case,
    pub mesh: &'a Mesh,
    pub groups: &'a ResolvedGroups,
    pub materials: &'a ElementMaterials,
}
```

---

## §5 Case file schema (`fema-core::case`)

Parse with `toml::from_str::<Case>` (toml 1.x) — toml errors already carry line/column;
wrap them as `CaseError::Parse { path, message }`. `deny_unknown_fields` everywhere except
where `flatten` is used (serde limitation).

```rust
// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct Case {
    pub case: CaseMeta,
    pub geometry: GeometrySpec,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub mesh: Option<MeshSpec>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")] pub groups: BTreeMap<String, GroupDef>,
    #[serde(default, rename = "material", skip_serializing_if = "Vec::is_empty")] pub materials: Vec<MaterialAssignment>,
    #[serde(default, rename = "bc", skip_serializing_if = "Vec::is_empty")] pub bcs: Vec<BcSpec>,
    #[serde(default, rename = "load", skip_serializing_if = "Vec::is_empty")] pub loads: Vec<LoadSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub modal: Option<ModalSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub time: Option<TimeSpec>,
    #[serde(default, rename = "probe", skip_serializing_if = "Vec::is_empty")] pub probes: Vec<ProbeSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub cfd: Option<CfdSpec>,
    #[serde(default)] pub solver: SolverSpec,
    #[serde(default)] pub output: OutputSpec,
}

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct CaseMeta {
    pub name: String,                       // [A-Za-z0-9_.-]+ ; used for `<name>.results/`
    pub analysis: AnalysisKind,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub description: Option<String>,
}

// derive: Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize
pub enum AnalysisKind {
    #[serde(rename = "structural.static")] StructuralStatic,
    #[serde(rename = "structural.modal")] StructuralModal,
    #[serde(rename = "thermal.steady")] ThermalSteady,
    #[serde(rename = "thermal.transient")] ThermalTransient,
    #[serde(rename = "cfd.incompressible.steady")] CfdIncompressibleSteady,
    #[serde(rename = "cfd.incompressible.transient")] CfdIncompressibleTransient,
    #[serde(rename = "cfd.compressible.steady")] CfdCompressibleSteady,
    #[serde(rename = "cfd.compressible.transient")] CfdCompressibleTransient,
}
impl AnalysisKind {
    pub fn physics(&self) -> Physics;       // Structural | Thermal | Cfd
    pub fn is_transient(&self) -> bool;
    pub fn as_str(&self) -> &'static str;   // "structural.static" ...
}
pub enum Physics { Structural, Thermal, Cfd }   // derive: Debug, Clone, Copy, PartialEq, Eq

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct GeometrySpec {
    pub file: PathBuf,                       // relative to the case file directory; .step/.stp/.stl/.msh
    #[serde(default, skip_serializing_if = "Option::is_none")] pub stl_scale: Option<f64>,         // STL only, default 1.0 (e.g. 0.001 for mm STL)
    #[serde(default, skip_serializing_if = "Option::is_none")] pub stl_feature_angle: Option<f64>, // deg, default 40
}

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct MeshSpec {
    pub size: f64,                                            // global max element size [m]
    #[serde(default = "default_order")] pub order: u8,        // must be 2 in v1
    #[serde(default, skip_serializing_if = "Option::is_none")] pub min_size: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub curvature: Option<u32>, // elements per 2π; None/0 = off
    #[serde(default = "default_true")] pub optimize: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub refine: Vec<RefineSpec>,
}
// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct RefineSpec {
    pub group: String,                                        // face group
    pub size: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub transition: Option<f64>, // m, default 3 × global size
}

// derive: Debug, Clone, PartialEq, Serialize, Deserialize      (NO deny_unknown_fields: flatten)
pub struct MaterialAssignment {
    pub name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub groups: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")] pub orientation: Option<Orientation>,
    #[serde(flatten)] pub properties: MaterialRecord,        // inline definition when properties.model.is_some()
}

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BcSpec {
    // --- structural ---
    Fixed { group: String },
    #[serde(alias = "partial")]
    Pinned { group: String, dofs: Vec<Dof> },                 // e.g. dofs = ["z"]
    // --- thermal ---
    Temperature { group: String, value: f64 },                // K
    HeatFlux { group: String, flux: f64 },                    // W/m², positive = INTO the body
    Convection { group: String, h: f64, ambient: f64 },       // W/(m²K), K ; q_out = h (T − ambient)
    Radiation { group: String, #[serde(default)] emissivity: Option<f64>, ambient: f64 }, // ε defaults to material ε
    // --- cfd ---
    VelocityInlet { #[serde(default)] group: Option<String>, velocity: Vec3,
        #[serde(default)] temperature: Option<f64>, #[serde(default)] turbulence_intensity: Option<f64>,
        #[serde(default)] length_scale: Option<f64> },
    MassFlowInlet { group: String, mass_flow: f64, #[serde(default)] temperature: Option<f64>,
        #[serde(default)] turbulence_intensity: Option<f64>, #[serde(default)] length_scale: Option<f64> },
    PressureOutlet { #[serde(default)] group: Option<String>, pressure: f64 },   // Pa gauge
    Wall { group: String, #[serde(default)] temperature: Option<f64> },        // no-slip
    Slip { group: String },
    Symmetry { group: String },
    FarField { #[serde(default)] group: Option<String>, velocity: Vec3, pressure: f64, temperature: f64 },
}
// derive: Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize ; #[serde(rename_all = "lowercase")]
pub enum Dof { X, Y, Z }
impl BcSpec { pub fn group(&self) -> Option<&str>; pub fn type_name(&self) -> &'static str; pub fn physics(&self) -> Physics; }

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum LoadSpec {
    Force { group: String, vector: Vec3 },                    // N, total, distributed uniformly by area
    Pressure { group: String, value: f64 },                   // Pa, positive pushes INTO the surface (along −n)
    Gravity { vector: Vec3 },                                 // m/s², body force density = ρ·vector
    Remote { group: String, point: Vec3, #[serde(default)] force: Vec3, #[serde(default)] moment: Vec3,
        #[serde(default)] coupling: Coupling },
    VolumeHeat { group: String, power_density: f64 },         // W/m³ on a volume group
    SurfaceHeat { group: String, power: f64 },                // W total on a face group (into body)
}
// derive: Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize ; #[serde(rename_all = "snake_case")]
pub enum Coupling { #[default] Distributing, Rigid }
impl LoadSpec { pub fn group(&self) -> Option<&str>; pub fn type_name(&self) -> &'static str; pub fn physics(&self) -> Physics; }

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct ModalSpec {
    #[serde(default = "default_modes")] pub modes: usize,            // default 6
    #[serde(default)] pub shift_hz: Option<f64>,                     // default: auto (see §9.5)
    #[serde(default = "default_eig_tol")] pub tolerance: f64,        // default 1e-8
    #[serde(default, skip_serializing_if = "is_false")] pub free_free: bool, // additive (M2-03): no supports
}

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct TimeSpec {
    #[serde(default)] pub initial_temperature: Option<f64>,  // K (thermal.transient: required)
    pub end: f64,                                            // s
    pub step: f64,                                           // s (fixed)
    #[serde(default)] pub scheme: TimeScheme,
    #[serde(default, skip_serializing_if = "Vec::is_empty")] pub output_times: Vec<f64>, // snapshot times
    #[serde(default)] pub output_every: Option<u32>,         // snapshot every N steps (if output_times empty)
    #[serde(default)] pub write_interval: Option<f64>,       // CFD transient write interval [s]
    #[serde(default)] pub max_courant: Option<f64>,          // CFD transient (enables adjustTimeStep)
}
// derive: Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize ; #[serde(rename_all = "snake_case")]
pub enum TimeScheme { #[default] BackwardEuler, CrankNicolson }

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct ProbeSpec { pub name: String, pub point: Vec3 }

// derive: Debug, Clone, PartialEq, Default, Serialize, Deserialize ; #[serde(deny_unknown_fields, default)]
pub struct SolverSpec {
    pub threads: Option<usize>,              // FEM rayon threads (None = all cores)
    pub newton_tolerance: Option<f64>,       // thermal radiation Newton, default 1e-8 (relative)
    pub max_newton_iterations: Option<u32>,  // default 30
    pub iterations: Option<u32>,             // CFD steady iterations (default 1000)
    pub processes: Option<u32>,              // CFD MPI ranks (default 1 = serial)
    pub residual_tolerance: Option<f64>,     // CFD residualControl (default 1e-5)
    pub method: Option<SolverMethod>,        // auto (default) | direct | pcg
    pub max_memory_mb: Option<u64>,          // direct-factor memory cap (MiB; None = 70 % available)
    pub pcg_tolerance: Option<f64>,          // default 1e-8
    pub pcg_max_iterations: Option<u32>,     // default 5000
}
// derive: Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize
#[serde(rename_all = "snake_case")]
pub enum SolverMethod { #[default] Auto, Direct, Pcg }

// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields, default)]
pub struct OutputSpec {
    pub vtk: bool,                           // default true
    pub report: Vec<ReportFormat>,           // default []
    pub min_safety_factor: f64,              // pass/fail threshold, default 1.0
    pub images: bool,                        // render result images for reports, default true
}
impl Default for OutputSpec { /* vtk: true, report: vec![], min_safety_factor: 1.0, images: true */ }
// derive: Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize ; #[serde(rename_all = "lowercase")]
pub enum ReportFormat { Html, Pdf }
```

CFD section:

```rust
// derive: Debug, Clone, PartialEq, Serialize, Deserialize ; #[serde(deny_unknown_fields)]
pub struct CfdSpec {
    #[serde(rename = "type")] pub flow: FlowType,
    #[serde(default)] pub turbulence: TurbulenceModel,
    #[serde(default = "default_fluid")] pub fluid: String,             // "air" | "water" | "custom"
    #[serde(default)] pub fluid_properties: Option<FluidProperties>,   // required when fluid = "custom"; overrides otherwise
    #[serde(default)] pub location_in_mesh: Option<Vec3>,              // internal flow: REQUIRED (point inside cavity)
    #[serde(default)] pub domain: Option<DomainSpec>,                  // external flow: REQUIRED
    pub mesh: CfdMeshSpec,
    #[serde(default)] pub reference: Option<ReferenceSpec>,
}
// derive: ... ; #[serde(rename_all = "snake_case")]
pub enum FlowType { External, Internal }
// derive: ..., Default
pub enum TurbulenceModel {
    #[serde(rename = "laminar")] Laminar,
    #[serde(rename = "kEpsilon")] KEpsilon,
    #[serde(rename = "realizableKE")] RealizableKE,
    #[default] #[serde(rename = "kOmegaSST")] KOmegaSst,
}
// derive: ... ; #[serde(deny_unknown_fields)]
pub struct FluidProperties {
    pub density: f64,                        // kg/m³ (incompressible; reference density for compressible)
    pub kinematic_viscosity: f64,            // m²/s
    #[serde(default)] pub specific_heat: Option<f64>,  // J/(kg K) (compressible)
    #[serde(default)] pub prandtl: Option<f64>,
    #[serde(default)] pub molar_mass: Option<f64>,     // kg/kmol (compressible)
}
// derive: ... ; #[serde(deny_unknown_fields)]
pub struct DomainSpec { pub upstream: f64, pub downstream: f64, pub lateral: f64 }   // m, padding around part bbox
// derive: ... ; #[serde(deny_unknown_fields)]
pub struct CfdMeshSpec {
    pub background_size: f64,                // m
    pub surface_level: [u32; 2],             // snappy (min max) refinement level on part surfaces
    #[serde(default)] pub feature_level: Option<u32>,          // default = surface_level[1]
    #[serde(default)] pub layers: u32,                         // 0 = no layers
    #[serde(default = "default_expansion")] pub expansion_ratio: f64,   // default 1.2
    #[serde(default)] pub first_layer_thickness: Option<f64>,  // m; None => relative final thickness 0.3
    #[serde(default, rename = "region", skip_serializing_if = "Vec::is_empty")] pub regions: Vec<RefinementRegion>,
}
// derive: ... ; #[serde(deny_unknown_fields)]
pub struct RefinementRegion { pub min: Vec3, pub max: Vec3, pub level: u32 }
// derive: ..., Default ; #[serde(deny_unknown_fields, default)]
pub struct ReferenceSpec {
    pub area: Option<f64>,                   // m², default = projected bbox area normal to flow
    pub length: Option<f64>,                 // m, default = bbox extent along flow
    pub velocity: Option<f64>,               // m/s, default = |inlet velocity|
    pub center: Option<Vec3>,                // moment reference point, default = bbox center
    pub lift_direction: Option<Vec3>,        // default: +z (or +y when flow ∥ z)
    pub pressure: Option<f64>,               // Pa absolute operating pressure (compressible), default 101325
}
```

Loading helper:

```rust
pub struct LoadedCase { pub case: Case, pub path: PathBuf, pub dir: PathBuf }
impl LoadedCase {
    pub fn load(path: &Path) -> Result<LoadedCase, CaseError>;
    pub fn geometry_path(&self) -> PathBuf;                    // dir.join(case.geometry.file) unless absolute
    pub fn results_dir(&self) -> PathBuf;                      // dir.join(format!("{}.results", case.case.name))
}
impl Case {
    pub fn from_toml_str(s: &str) -> Result<Case, CaseError>;
    pub fn to_toml_string(&self) -> Result<String, CaseError>;   // task M0-08
    pub fn validate(&self, ctx: &ValidationContext) -> ValidationReport;   // task M0-07
}
// derive: Debug, thiserror::Error
pub enum CaseError {
    #[error("{path}: {message}")] Parse { path: String, message: String },
    #[error("io error reading {path}: {source}")] Io { path: String, #[source] source: std::io::Error },
    #[error("serialize error: {0}")] Serialize(String),
}
pub struct ValidationContext<'a> {
    pub library: &'a MaterialLibrary,
    pub case_dir: Option<&'a Path>,          // to check geometry file existence
    pub mesh_tags: Option<MeshTags>,         // known face/volume/edge/vertex tags if a geometry/mesh is loaded
}
pub struct MeshTags { pub faces: Vec<EntityTag>, pub volumes: Vec<EntityTag>, pub edges: Vec<EntityTag>, pub vertices: Vec<EntityTag> }
// derive: Debug, Clone, PartialEq, Serialize
pub struct Diagnostic { pub severity: Severity, pub path: String, pub message: String }   // path like "bc[2].group"
pub enum Severity { Error, Warning }
pub struct ValidationReport { pub diagnostics: Vec<Diagnostic> }
impl ValidationReport { pub fn has_errors(&self) -> bool; pub fn errors(&self) -> impl Iterator<Item=&Diagnostic>; }
impl std::fmt::Display for ValidationReport { /* one line per diagnostic: "error: bc[2].group: unknown group 'x' (did you mean 'y'?)" */ }
```

---

## §6 Progress, cancellation, run context (`fema-core::progress`)

```rust
// derive: Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize
pub enum Stage {
    LoadCase, Geometry, Mesh, Assemble, Solve, PostProcess, WriteResults, Report,
    CfdSetup, CfdMesh, CfdSolve, CfdExport,
}
impl Stage { pub fn label(&self) -> &'static str; }   // "Load case", "Mesh", ...

// derive: Debug, Clone, Copy, PartialEq, Eq
pub enum LogLevel { Debug, Info, Warn, Error }

// derive: Debug, Clone
pub enum ProgressEvent {
    StageStarted { stage: Stage },
    StageFinished { stage: Stage, elapsed: std::time::Duration, summary: Option<String> },
    StageProgress { stage: Stage, fraction: Option<f32>, message: String },
    /// A line of output from an external tool or an informational message.
    Log { level: LogLevel, source: String, line: String },
    /// Iterative-solver convergence data (CFD residuals, Newton residuals, Lanczos).
    Residuals { iteration: u64, time: Option<f64>, values: Vec<(String, f64)> },
}

pub trait ProgressSink: Send + Sync {
    fn event(&self, ev: ProgressEvent);
}
pub struct NullSink;                         // ignores everything
pub struct ChannelSink(pub std::sync::mpsc::Sender<ProgressEvent>);  // GUI uses this
pub struct TracingSink;                      // forwards to tracing (CLI default under the printer)

// derive: Debug, Clone, Default
pub struct CancelToken(std::sync::Arc<std::sync::atomic::AtomicBool>);
impl CancelToken {
    pub fn new() -> Self;
    pub fn cancel(&self);
    pub fn is_cancelled(&self) -> bool;
    pub fn check(&self) -> Result<(), Cancelled>;
}
// derive: Debug, Clone, Copy, thiserror::Error ; #[error("operation cancelled")]
pub struct Cancelled;

// derive: Clone
pub struct RunContext {
    pub progress: std::sync::Arc<dyn ProgressSink>,
    pub cancel: CancelToken,
    pub tools: ToolPaths,                    // §7
}
impl RunContext {
    pub fn new_silent() -> Self;             // NullSink, fresh token, ToolPaths::detect()
    pub fn stage<T>(&self, stage: Stage, f: impl FnOnce() -> T) -> T;  // emits Started/Finished with elapsed
    pub fn log(&self, level: LogLevel, source: &str, line: impl Into<String>);
    pub fn progress(&self, stage: Stage, fraction: Option<f32>, msg: impl Into<String>);
}
```

Long loops (assembly chunks, Lanczos iterations, time steps, Newton iterations,
external-process line reads) must call `ctx.cancel.check()?` at least every ~100 ms
of work.

---

## §7 External tools & subprocesses (`fema-core::tools`, `fema-core::config`, `fema-core::process`)

Config file `~/.config/fema/config.toml` (optional):

```toml
[tools]
gmsh = "/usr/bin/gmsh"
openfoam_bashrc = "/usr/lib/openfoam/openfoam2412/etc/bashrc"
calculix = "ccx"
elmer = "ElmerSolver"
```
Env overrides: `FEMA_GMSH`, `FEMA_OPENFOAM_BASHRC`, `FEMA_CCX`, `FEMA_ELMER`.
Auto-detection: `which gmsh`; OpenFOAM: `$WM_PROJECT_DIR/etc/bashrc` if set, else
newest `/usr/lib/openfoam/openfoam*/etc/bashrc`, else `/opt/openfoam*/etc/bashrc`.

```rust
// derive: Debug, Clone, Default, Serialize, Deserialize
pub struct ToolPaths {
    pub gmsh: Option<PathBuf>,
    pub openfoam_bashrc: Option<PathBuf>,
    pub calculix: Option<PathBuf>,
    pub elmer: Option<PathBuf>,
}
pub enum Tool { Gmsh, OpenFoam, CalculiX, Elmer }
impl ToolPaths {
    pub fn detect() -> Self;                 // config file + env + PATH search
    pub fn require(&self, tool: Tool) -> Result<&Path, ToolError>;
    pub fn version(&self, tool: Tool) -> Result<String, ToolError>;   // e.g. `gmsh --version`
}
// derive: Debug, thiserror::Error
pub enum ToolError {
    #[error("{tool} not found. Install it or set its path in ~/.config/fema/config.toml ([tools] {key} = \"...\") or ${env}")]
    NotFound { tool: &'static str, key: &'static str, env: &'static str },
    #[error("failed to run {tool}: {msg}")] Failed { tool: &'static str, msg: String },
}

// fema-core/src/process.rs
pub struct ProcessSpec {
    pub program: PathBuf,
    pub args: Vec<String>,
    pub cwd: Option<PathBuf>,
    pub env: Vec<(String, String)>,
    pub log_file: Option<PathBuf>,           // all stdout+stderr lines appended here
    pub source_label: String,                // e.g. "gmsh", "simpleFoam" (used in ProgressEvent::Log)
}
pub enum StreamKind { Stdout, Stderr }
pub struct ProcessOutput { pub status_code: Option<i32>, pub stdout_tail: Vec<String>, pub stderr_tail: Vec<String> } // last 50 lines each
/// Spawns in its own process group, streams lines to `on_line` (and ctx.progress as Log events),
/// kills the whole process group (SIGTERM, then SIGKILL after 2 s) when ctx.cancel fires.
pub fn run_streaming(spec: &ProcessSpec, ctx: &RunContext,
    on_line: &mut dyn FnMut(StreamKind, &str)) -> Result<ProcessOutput, ProcessError>;
/// Convenience: run `bash -c "source <bashrc> >/dev/null 2>&1 && <command>"` in `cwd`.
pub fn bash_with_env(bashrc: &Path, command: &str, cwd: &Path) -> ProcessSpec;
// derive: Debug, thiserror::Error
pub enum ProcessError {
    #[error("failed to spawn {program}: {source}")] Spawn { program: String, #[source] source: std::io::Error },
    #[error("{label} exited with code {code:?}\n{tail}")] Failed { label: String, code: Option<i32>, tail: String },
    #[error(transparent)] Cancelled(#[from] Cancelled),
    #[error("io error: {0}")] Io(#[from] std::io::Error),
}
```

---

## §8 Geometry & meshing APIs (`fema-geometry`, `fema-mesh`)

### §8.1 MSH 4.1 (`fema-geometry::msh`)

```rust
// derive: Debug, Clone, PartialEq, Default
pub struct MshFile {
    pub nodes: Vec<Vec3>,
    pub node_tags: Vec<u64>,                         // parallel to nodes (Gmsh tags, may be sparse)
    pub blocks: Vec<MshElementBlock>,
    pub physical_names: Vec<(u8 /*dim*/, i32 /*tag*/, String)>,
}
// derive: Debug, Clone, PartialEq
pub struct MshElementBlock {
    pub entity_dim: u8, pub entity_tag: i32, pub element_type: u32,   // 2 tri3, 4 tet4, 8 line3, 9 tri6, 11 tet10, 15 point, 1 line2
    pub element_tags: Vec<u64>,
    pub connectivity: Vec<usize>,                    // node INDICES (0-based into `nodes`), nodes_per_element × n
}
pub fn parse_msh(text: &str) -> Result<MshFile, MshError>;
pub fn read_msh(path: &Path) -> Result<MshFile, MshError>;
pub fn write_msh_tet10(mesh: &Mesh, path: &Path) -> Result<(), MshError>;  // writes Gmsh ordering (inverse perm)
```

### §8.2 Geometry model (`fema-geometry::model`)

```rust
pub enum GeometryKind { Step, Stl, Msh }
// derive: Debug, Clone, Serialize, Deserialize
pub struct GeometryModel {
    pub source: PathBuf,
    pub bbox: Aabb,
    pub faces: Vec<GeoFace>,                 // sorted by id
    pub volumes: Vec<EntityTag>,
    pub edges: Vec<GeoEdge>,
    pub vertices: Vec<(EntityTag, Vec3)>,
}
// derive: Debug, Clone, Serialize, Deserialize
pub struct GeoFace {
    pub id: EntityTag,
    pub area: f64,
    pub positions: Vec<Vec3>,                // display triangulation (linear), local vertex array
    pub triangles: Vec<[u32; 3]>,
    pub adjacent_volumes: Vec<EntityTag>,
}
// derive: Debug, Clone, Serialize, Deserialize
pub struct GeoEdge { pub id: EntityTag, pub polyline: Vec<Vec3> }

/// Imports STEP/STL (via gmsh -2 surface mesh) or reads a .msh; never panics on bad input.
pub fn load_geometry(spec: &GeometrySpec, case_dir: &Path, work_dir: &Path, ctx: &RunContext)
    -> Result<GeometryModel, GeometryError>;
/// The exact .geo import snippet shared by geometry preview and FEM meshing (tags must match!).
pub fn import_snippet(kind: GeometryKind, file: &Path, feature_angle_deg: f64) -> String;
```

### §8.3 FEM mesher (`fema-mesh`)

```rust
// derive: Debug, Clone, Serialize, Deserialize
pub struct MeshQualityReport {
    pub n_nodes: usize, pub n_tets: usize, pub n_boundary_tris: usize,
    pub min_quality: f64, pub avg_quality: f64,          // normalized corner scaled Jacobian (1 = regular)
    pub min_jacobian_ratio: f64,                          // min over elements of detJmin/detJmax (curved Tet10)
    pub histogram: [usize; 10],                           // quality bins [0,0.1),...,[0.9,1.0]
    pub n_poor: usize,                                    // quality < 0.1 or jacobian ratio < 0.2
    pub n_inverted: usize,                                // any detJ <= 0
    pub worst_elements: Vec<(ElemIdx, f64)>,              // up to 20
    pub warnings: Vec<String>,
}
pub fn element_quality(mesh: &Mesh) -> Vec<f64>;          // per tet, used as an element field
pub fn quality_report(mesh: &Mesh) -> MeshQualityReport;
/// Writes `<work_dir>/mesh.geo`, runs gmsh, parses `<work_dir>/mesh.msh`, converts, normalizes.
/// If spec.file is a .msh, reads it directly (no gmsh) — "pre-meshed" input.
pub fn generate_mesh(case: &LoadedCase, work_dir: &Path, ctx: &RunContext) -> Result<Mesh, MeshGenError>;
pub fn mesh_from_msh(msh: &MshFile) -> Result<Mesh, MeshGenError>;
```

---

## §9 FEM core (`fema-fem`)

### §9.1 Quadrature (`fema-fem::quadrature`)

```rust
// derive: Debug, Clone
pub struct QuadRule<const D: usize> { pub points: Vec<[f64; D]>, pub weights: Vec<f64> }
pub fn tet4() -> QuadRule<3>;   // degree 2; weights sum to 1/6 — STIFFNESS / conductivity
pub fn tet14() -> QuadRule<3>;  // degree 5; weights sum to 1/6 — MASS / capacity (see README decision D3)
pub fn tri3() -> QuadRule<2>;   // degree 2; weights sum to 1/2
pub fn tri6() -> QuadRule<2>;   // degree 4; weights sum to 1/2 — convection, radiation, surface loads
```
Points are natural coordinates (ξ,η,ζ) / (ξ,η) on the reference simplex.

### §9.2 Shape functions (`fema-fem::shape`)

```rust
pub mod tet10 {
    pub fn n(xi: [f64; 3]) -> [f64; 10];
    pub fn dn(xi: [f64; 3]) -> [[f64; 3]; 10];      // dN_i/d(ξ,η,ζ)
}
pub mod tri6 {
    pub fn n(xi: [f64; 2]) -> [f64; 6];
    pub fn dn(xi: [f64; 2]) -> [[f64; 2]; 6];
}
// fema-fem::geometry   (task M1-04; re-exported at crate root)
pub struct Tet10Point { pub n: [f64; 10], pub dndx: [[f64; 3]; 10], pub det_j: f64, pub x: Vec3 }
/// Isoparametric map at natural point; Err(NegativeJacobian) if det_j <= 0.
pub fn tet10_point(coords: &[Vec3; 10], xi: [f64; 3]) -> Result<Tet10Point, FemError>;
pub fn gather<const N: usize>(mesh_nodes: &[Vec3], conn: &[u32; N]) -> [Vec3; N];
// fema-fem::shape::tri6  (task M1-03; re-exported at crate root)
pub struct Tri6Point { pub n: [f64; 6], pub x: Vec3, pub normal: Vec3 /* unit */, pub da: f64 /* |∂x/∂ξ × ∂x/∂η| */ }
pub fn tri6_point(coords: &[Vec3; 6], xi: [f64; 2]) -> Tri6Point;
```

### §9.3 DOF map (`fema-fem::dofmap`)

Physical DOF numbering: structural `dof = 3*node + comp` (comp 0=x,1=y,2=z);
thermal `dof = node`. **Virtual DOFs** (e.g. RBE2 reference node: 3 translations +
3 rotations) are appended after the physical ones: ids `n_physical..n_total`.

```rust
// derive: Debug, Clone, PartialEq
pub enum DofKind {
    Free(u32),                              // equation number
    Prescribed(f64),                        // known value
    Linear(Vec<(u32, f64)>),                // u = Σ coef · x[eq]  (slave of free eqs; no constant term)
}
pub struct DofMap { /* kinds: Vec<DofKind>, n_eq: usize, n_physical: usize */ }
impl DofMap {
    pub fn n_eq(&self) -> usize;
    pub fn n_physical(&self) -> usize;
    pub fn n_total(&self) -> usize;          // physical + virtual
    pub fn kind(&self, dof: usize) -> &DofKind;
    /// Expanded representation used by assembly (CSR storage inside): (equation numbers, coefficients).
    /// Free → ([eq], [1.0]); Prescribed → ([], []); Linear → masters' eqs and coefs.
    pub fn terms(&self, dof: usize) -> (&[u32], &[f64]);
    pub fn prescribed_value(&self, dof: usize) -> Option<f64>;
    /// Map a physical/virtual-space vector (len n_total) to equation space: f_eq[eq] += coef·f[dof].
    pub fn reduce_vector(&self, f: &[f64]) -> Vec<f64>;
    /// Map an equation-space solution back to all DOFs (prescribed values & Linear combos applied).
    pub fn expand(&self, x_eq: &[f64]) -> Vec<f64>;
    pub fn prescribed_dofs(&self) -> impl Iterator<Item = (usize, f64)> + '_;
}
pub struct DofMapBuilder { /* ... */ }
impl DofMapBuilder {
    pub fn new(n_physical: usize) -> Self;
    pub fn add_virtual(&mut self, count: usize) -> usize;       // returns first virtual dof id
    pub fn prescribe(&mut self, dof: usize, value: f64) -> Result<(), FemError>; // conflicting value => error
    /// Make `dof` a slave: u_dof = Σ coef·u_master. Masters must end up Free. Slave may not be prescribed.
    pub fn tie(&mut self, dof: usize, terms: Vec<(usize /*master dof*/, f64)>) -> Result<(), FemError>;
    pub fn build(self) -> Result<DofMap, FemError>;  // numbers Free dofs in increasing dof order
}
```

### §9.4 Assembly (`fema-fem::pattern`, `fema-fem::assembly`)

```rust
pub type SpMat = faer::sparse::SparseColMat<usize, f64>;

pub struct SparsityPattern { pub n: usize, pub col_ptr: Vec<usize>, pub row_idx: Vec<usize> } // full (both triangles), rows sorted per column
impl SparsityPattern {
    /// `elem_dofs(e, &mut buf)` pushes the physical/virtual dofs of element e.
    pub fn build(dofmap: &DofMap, n_elems: usize, elem_dofs: &(dyn Fn(usize, &mut Vec<usize>) + Sync)) -> Self;
    pub fn nnz(&self) -> usize;
    pub fn find(&self, row: usize, col: usize) -> Option<usize>;  // binary search -> value index
}
pub struct ElementBuffer {
    pub dofs: Vec<usize>,                     // len n
    pub ke: Vec<f64>,                         // n×n row-major
    pub fe: Vec<f64>,                         // len n (may stay all-zero)
}
pub struct AssembledSystem { pub matrix: SpMat, pub rhs: Vec<f64> }  // rhs in eq space, includes lifting −K_ep·u_p
/// Parallel (rayon) numeric assembly into the precomputed pattern using atomic f64 adds.
/// `elem(e, &mut buf)` fills dofs/ke/fe for element e (buffer is cleared by the assembler).
pub fn assemble(pattern: &SparsityPattern, dofmap: &DofMap, n_elems: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync),
    cancel: &CancelToken) -> Result<AssembledSystem, FemError>;
/// r = Σ_e ke·u_e − (fe) in physical/virtual dof space (len n_total). Used for reactions/heat flows.
pub fn element_residual(n_total: usize, n_elems: usize,
    elem: &(dyn Fn(usize, &mut ElementBuffer) -> Result<(), FemError> + Sync), u: &[f64]) -> Result<Vec<f64>, FemError>;
/// y = A x for an assembled matrix (convenience, used by Lanczos and Newton).
pub fn spmv(a: &SpMat, x: &[f64], y: &mut [f64]);
```

### §9.5 Linear & eigen solvers (`fema-fem::solver`, `fema-fem::eigen`)

```rust
pub enum FactorKind { Spd, General }
pub struct SparseFactor { /* Llt<usize,f64> or Lu<usize,f64> */ }
impl SparseFactor {
    /// Spd: faer `sp_cholesky(Side::Lower)` (AMD ordering built in). On failure returns
    /// SolverError::NotPositiveDefinite. General: `sp_lu()`.
    pub fn factorize(a: &SpMat, kind: FactorKind) -> Result<SparseFactor, SolverError>;
    pub fn factorize_checked(a: &SpMat, kind: FactorKind, budget: Option<&MemoryBudget>) -> Result<SparseFactor, SolverError>;
    pub fn kind(&self) -> FactorKind;
    pub fn solve_in_place(&self, b: &mut [f64]);
    pub fn n(&self) -> usize;
}
pub trait LinearOperator: Sync { fn n(&self) -> usize; fn apply(&self, x: &[f64], y: &mut [f64]); }
// Memory guard + SPD method selection (additive):
pub struct FactorMemoryEstimate { pub l_nnz: u64, pub estimated_bytes: u64 }
pub struct MemoryInfo { pub total_bytes: u64, pub available_bytes: u64, pub swap_total_bytes: u64, pub swap_free_bytes: u64 }
pub struct MemoryBudget { pub limit_bytes: u64, pub available_bytes: Option<u64> }
pub fn estimate_spd_factor_memory(a: &SpMat) -> Result<FactorMemoryEstimate, SolverError>;
pub fn solve_memory_budget(config_limit_mb: Option<u64>, info: Option<&MemoryInfo>) -> Option<MemoryBudget>;
pub enum LinearMethod { Direct, Pcg }
pub struct PcgOptions { pub tolerance: f64, pub max_iterations: u32 }
pub struct PcgStats { pub iterations: u64, pub residual: f64, pub converged: bool }
pub struct SpdSolveOptions { pub method: SolverMethod, pub max_memory_mb: Option<u64>, pub pcg: PcgOptions }
pub fn plan_spd_solve(a: &SpMat, opts: &SpdSolveOptions) -> Result<SpdSolvePlan, SolverError>;
pub fn solve_spd_system(a: &SpMat, b: Vec<f64>, opts: &SpdSolveOptions, cancel: &CancelToken,
    on_pcg_iteration: &mut dyn FnMut(u64, f64)) -> Result<SpdSolveOutcome, SolverError>;
pub fn solve_spd_with_plan(a: &SpMat, b: Vec<f64>, opts: &SpdSolveOptions, plan: SpdSolvePlan,
    cancel: &CancelToken, on_pcg_iteration: &mut dyn FnMut(u64, f64)) -> Result<SpdSolveOutcome, SolverError>;
pub fn pcg_solve(a: &SpMat, b: &[f64], opts: &PcgOptions, cancel: &CancelToken,
    on_iteration: &mut dyn FnMut(u64, f64)) -> Result<(Vec<f64>, PcgStats), SolverError>;
// derive: Debug, thiserror::Error
pub enum SolverError {
    #[error("matrix is not positive definite (model is probably insufficiently constrained: rigid-body motion possible)")]
    NotPositiveDefinite,
    #[error("matrix is singular")] Singular,
    #[error("direct sparse solve needs about {needed_gib:.2} GiB ({l_nnz} factor non-zeros), but the memory budget is {budget_gib:.2} GiB; {hint}")]
    MemoryBudget { needed_bytes: u64, budget_bytes: u64, l_nnz: u64, needed_gib: f64, budget_gib: f64, hint: String },
    #[error("PCG did not converge in {iterations} iteration(s) (last relative residual {residual:.3e}); increase [solver] pcg_max_iterations or [solver] pcg_tolerance")]
    NotConverged { iterations: u64, residual: f64 },
    #[error(transparent)] Cancelled(#[from] fema_core::Cancelled),
    #[error("factorization failed: {0}")] Other(String),
}

// derive: Debug, Clone
pub struct EigenOptions { pub n_modes: usize, pub shift: f64, pub tolerance: f64, pub max_subspace: Option<usize>, pub seed: u64, pub max_memory_mb: Option<u64> }
// derive: Debug, Clone
pub struct EigenResult {
    pub eigenvalues: Vec<f64>,               // λ = ω², ascending
    pub eigenvectors: Vec<Vec<f64>>,         // M-orthonormal (φᵀMφ = 1), eq space
    pub residuals: Vec<f64>,                 // ‖Kφ − λMφ‖ / ‖Kφ‖ (or /|λ| scale)
    pub lanczos_steps: usize,
}
/// Solve K φ = λ M φ for the n_modes eigenvalues closest above `shift` (shift < smallest λ
/// ⇒ K − σM is SPD and Cholesky is used; otherwise LU).
pub fn shift_invert_lanczos(k: &SpMat, m: &SpMat, opts: &EigenOptions, cancel: &CancelToken)
    -> Result<EigenResult, EigenError>;
```
Default shift: `σ = −(2π · 1 Hz)²` unless `[modal] shift_hz` given (σ = (2π·shift_hz)²
— user then gets modes nearest above that frequency). If Cholesky fails with the
default shift, retry once with σ×100, then fall back to LU. (Wave-9 amendment, M2-03:
`solve_modal` additionally retries on `EigenError::NotConverged` with σ scaled ×100 per
attempt, up to 6 retries, for negative shifts whose shifted matrix is SPD but
ill-conditioned at the tiny default shift; `eigen.rs` counts numerically rigid modes
converged with the residual roundoff floor `1024·ε·‖K‖_F·‖φ‖`.)

---

## §10 Structural API (`fema-structural`)

```rust
pub type Voigt6 = [f64; 6];  // ORDER: [xx, yy, zz, xy, yz, xz]; strains in Voigt form use ENGINEERING shear γ = 2ε

pub fn isotropic_d(e: f64, nu: f64) -> nalgebra::SMatrix<f64, 6, 6>;
pub fn orthotropic_d(el: &Elastic /* Orthotropic */) -> Result<SMatrix<f64,6,6>, StructuralError>;
pub fn rotate_d(d_local: &SMatrix<f64,6,6>, rot: &[[f64;3];3]) -> SMatrix<f64,6,6>;
/// Per-material D in GLOBAL axes, indexed like ElementMaterials::materials.
pub struct ElasticityTable { pub d: Vec<SMatrix<f64, 6, 6>> }
impl ElasticityTable { pub fn new(m: &ElementMaterials) -> Result<Self, StructuralError>; }

pub fn b_matrix(dndx: &[[f64; 3]; 10]) -> SMatrix<f64, 6, 30>;   // dof order: node-major (n0x,n0y,n0z,n1x,...)
pub fn element_stiffness(coords: &[Vec3; 10], d: &SMatrix<f64,6,6>) -> Result<SMatrix<f64,30,30>, FemError>;  // tet4 rule
pub fn element_mass(coords: &[Vec3; 10], rho: f64) -> Result<SMatrix<f64,30,30>, FemError>;                // tet14 rule

// Additive (wave 8, M2-08): RBE3 distributing traction; J and m must be about c.
// The caller (loads.rs) passes the patch centroid as c — see fema-structural::rbe3 docs
// and README decision D9 for the equilibrium-exact formulation.
pub fn rbe3_traction(face_area: f64, inertia: [[f64;3];3], f: Vec3, m: Vec3, x: Vec3, c: Vec3) -> Vec3;

pub struct StructuralModel {             // built once, reused by static & modal
    pub dofmap: DofMap,
    pub pattern: SparsityPattern,
    pub elasticity: ElasticityTable,
    pub supports: SupportMap,
    pub remote: Vec<RemoteCoupling>,      // RBE2 couplings (virtual dofs)
}
/// owner[dof] = index into Case::bcs of the support that prescribed this physical dof (first wins).
pub struct SupportMap { pub owner: Vec<Option<u16>> }
pub struct RemoteCoupling { pub load_index: usize, pub group: String, pub point: Vec3, pub first_virtual_dof: usize }
pub fn build_model(input: &FemInput, with_supports: bool) -> Result<StructuralModel, StructuralError>;
pub fn build_supports(input: &FemInput, b: &mut DofMapBuilder) -> Result<SupportMap, StructuralError>;    // M1-13
pub fn load_vector(input: &FemInput, model: &StructuralModel) -> Result<Vec<f64>, StructuralError>; // len n_total, M1-14 (+ M2-08/09)

// derive: Debug, Clone
pub struct StaticSolution {
    pub displacement: Vec<Vec3>,                  // per mesh node
    pub u_full: Vec<f64>,                         // len n_total (incl. virtual dofs)
    pub remote_points: Vec<RemotePointResult>,
    pub stats: SolveStats,
}
// derive: Debug, Clone, Serialize, Deserialize
pub struct RemotePointResult { pub load_index: usize, pub point: Vec3, pub displacement: Vec3, pub rotation: Vec3 }
// derive: Debug, Clone, Default, Serialize, Deserialize
pub struct SolveStats { pub n_dofs: usize, pub n_eq: usize, pub nnz: usize, pub assemble_s: f64, pub factor_s: f64, pub solve_s: f64 }
pub fn solve_static(input: &FemInput, ctx: &RunContext) -> Result<(StructuralModel, StaticSolution), StructuralError>;

// derive: Debug, Clone
pub struct NodalStressStrain {
    pub stress: Vec<Voigt6>,                      // Pa, averaged at nodes
    pub strain: Vec<Voigt6>,                      // ENGINEERING shear in this struct
    pub max_von_mises_gauss: (f64, ElemIdx),      // unaveraged peak
}
pub fn recover_stress_strain(input: &FemInput, table: &ElasticityTable, displacement: &[Vec3]) -> Result<NodalStressStrain, StructuralError>;

// derive: Debug, Clone, Serialize, Deserialize
pub struct GroupReaction { pub group: String, pub force: Vec3, pub moment: Vec3, pub about: Vec3 }  // moment about `about` (= group node centroid)
pub fn reactions(input: &FemInput, model: &StructuralModel, sol: &StaticSolution) -> Result<Vec<GroupReaction>, StructuralError>;

// derive: Debug, Clone
pub struct ModalSolution {
    pub frequencies_hz: Vec<f64>,
    pub eigenvalues: Vec<f64>,
    pub modes: Vec<Vec<Vec3>>,                    // per mode, per node; mass-normalized
    pub participation: Vec<ModeParticipation>,
    pub total_mass: f64,                          // kg (from full M, translational)
    pub rigid: Vec<bool>,                         // f < max(0.1 Hz, 1e-3·f_first_elastic)
}
// derive: Debug, Clone, Serialize, Deserialize
pub struct ModeParticipation { pub factor: Vec3, pub effective_mass: Vec3, pub fraction: Vec3, pub cumulative: Vec3 }
pub fn solve_modal(input: &FemInput, ctx: &RunContext) -> Result<ModalSolution, StructuralError>;
// additive wave 12 (M2-18/W12-2): single-model solve returning real SolveStats
pub fn solve_modal_with_stats(input: &FemInput, ctx: &RunContext) -> Result<(ModalSolution, SolveStats), StructuralError>;
// solve_modal delegates to it; Assemble covers model build + density check + K/M assembly (assemble_s),
// Solve covers shift-invert Lanczos incl. internal eigen factorization/retries (solve_s; factor_s = 0.0),
// then mode expansion/frequencies/rigidity/participation run in a reported Solve stage with
// "participation" progress and ctx.check() cancellation.
```

---

## §11 Thermal API (`fema-thermal`)

Sign conventions: heat flux BC `flux > 0` = into the body; convection/radiation
outflow `q_out = h(T−T∞)` / `εσ(T⁴−T_amb⁴)`; reported boundary heat flow **positive =
leaving the body**.

```rust
pub fn conductivity_tensor(m: &ResolvedMaterial) -> Result<[[f64;3];3], ThermalError>; // k or Rᵀdiag(k1,k2,k3)R
pub fn element_conductivity(coords: &[Vec3;10], k: &[[f64;3];3]) -> Result<SMatrix<f64,10,10>, FemError>; // tet4
pub fn element_capacity(coords: &[Vec3;10], rho_cp: f64) -> Result<SMatrix<f64,10,10>, FemError>;        // tet14
pub fn face_mass(coords: &[Vec3;6], coef: f64) -> SMatrix<f64,6,6>;         // ∫ coef N Nᵀ dA (tri6 rule)
pub fn face_load(coords: &[Vec3;6], value: f64) -> [f64; 6];                // ∫ value N dA
pub fn radiation_face(coords: &[Vec3;6], t_nodes: &[f64;6], eps: f64, t_amb: f64) -> ([f64;6], SMatrix<f64,6,6>); // residual (outflow), tangent

pub struct ThermalModel { pub dofmap: DofMap, pub pattern: SparsityPattern, pub k_tensors: Vec<[[f64;3];3]> }
pub fn build_thermal_model(input: &FemInput) -> Result<ThermalModel, ThermalError>;
pub fn thermal_loads(input: &FemInput, model: &ThermalModel) -> Result<Vec<f64>, ThermalError>; // flux, surface heat, volume heat (len n_total)

// derive: Debug, Clone
pub struct SteadySolution { pub temperature: Vec<f64>, pub newton_iterations: u32, pub stats: SolveStats }
pub fn solve_steady(input: &FemInput, ctx: &RunContext) -> Result<(ThermalModel, SteadySolution), ThermalError>;

// derive: Debug, Clone
pub struct TransientSolution {
    pub snapshot_times: Vec<f64>,
    pub snapshots: Vec<Vec<f64>>,                 // nodal temperatures at snapshot_times (t=0 included)
    pub probe_times: Vec<f64>,                    // every step incl. t=0
    pub probe_values: Vec<Vec<f64>>,              // [probe][step]
    pub final_temperature: Vec<f64>,
}
pub fn solve_transient(input: &FemInput, ctx: &RunContext) -> Result<(ThermalModel, TransientSolution), ThermalError>;

pub fn recover_heat_flux(input: &FemInput, model: &ThermalModel, t: &[f64]) -> Result<Vec<Vec3>, ThermalError>; // W/m² per node
// derive: Debug, Clone, Serialize, Deserialize
pub struct GroupHeatFlow { pub group: String, pub bc_type: String, pub watts: f64 } // + = leaving body
pub fn boundary_heat_flows(input: &FemInput, model: &ThermalModel, t: &[f64]) -> Result<Vec<GroupHeatFlow>, ThermalError>;
```

---

## §12 Results, storage & post-processing (`fema-post`)

### §12.1 Result types (`fema-post::results`)

```rust
// derive: Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize ; #[serde(rename_all = "snake_case")]
pub enum Location { Node, Element, Cell, Point }   // Node/Element for Tet10 meshes; Point/Cell for UnstructuredMesh
// derive: Debug, Clone, PartialEq
pub struct Field { pub name: String, pub location: Location, pub components: usize, pub data: Vec<f64> } // len = n_entities × components, entity-major
impl Field {
    pub fn scalar(name: &str, location: Location, data: Vec<f64>) -> Self;
    pub fn vector(name: &str, location: Location, data: &[Vec3]) -> Self;
    pub fn n_entities(&self) -> usize;
    pub fn get(&self, entity: usize) -> &[f64];
    pub fn magnitude(&self) -> Vec<f64>;
    pub fn range(&self, component: Option<usize>) -> (f64, f64);   // None = magnitude
}
// derive: Debug, Clone
pub struct ResultStep {
    pub id: String,                      // "static", "mode_001", "t_000010", "final"
    pub label: String,                   // "Mode 1 — 417.8 Hz", "t = 10 s"
    pub time: Option<f64>,
    pub frequency_hz: Option<f64>,
    pub fields: Vec<Field>,
}
pub enum ResultMesh { Tet10(std::sync::Arc<Mesh>), Unstructured { internal: Arc<UnstructuredMesh>, patches: Vec<SurfacePatch> } }
pub struct ResultSet { pub analysis: AnalysisKind, pub mesh: ResultMesh, pub steps: Vec<ResultStep>, pub summary: Summary }
```

### §12.2 Standard field names (`fema-post::names`) — use these constants everywhere

| const | name | loc | comps | notes |
|---|---|---|---|---|
| DISPLACEMENT | `displacement` | Node | 3 | m |
| DISPLACEMENT_MAG | `displacement_magnitude` | Node | 1 | m |
| STRESS | `stress` | Node | 6 | Pa, [xx,yy,zz,xy,yz,xz] |
| STRAIN | `strain` | Node | 6 | **tensor** shear (ε_xy = γ_xy/2) |
| VON_MISES | `von_mises` | Node | 1 | Pa |
| PRINCIPAL_STRESS | `principal_stress` | Node | 3 | σ1 ≥ σ2 ≥ σ3 |
| EQUIVALENT_STRAIN | `equivalent_strain` | Node | 1 | √(2/3 εᵈᵉᵛ:εᵈᵉᵛ) |
| SAFETY_FACTOR | `safety_factor` | Node | 1 | yield / von Mises, capped at 1e6 |
| MODE_SHAPE | `mode_shape` | Node | 3 | per mode step |
| MODE_SHAPE_MAG | `mode_shape_mag` | Node | 1 | per mode step; display-normalized (max nodal magnitude = 1) — additive wave 11 (M2-05) |
| TEMPERATURE | `temperature` | Node | 1 | K |
| HEAT_FLUX | `heat_flux` | Node | 3 | W/m² |
| MATERIAL_ID | `material_id` | Element | 1 | |
| ELEMENT_QUALITY | `element_quality` | Element | 1 | |
| CFD: `U`(3), `p`(1, Pa — kinematic converted ×ρ for incompressible), `T`, `k`, `epsilon`, `omega`, `nut`, `yPlus`, `wallShearStress`(3) | | Point/Cell | | names as in OpenFOAM |

### §12.3 Summary (`summary.json`)

```rust
// derive: Debug, Clone, Serialize, Deserialize ; #[serde(tag = "kind", rename_all = "snake_case")]
pub enum Summary {
    StructuralStatic(StaticSummary),
    StructuralModal(ModalSummary),
    Thermal(ThermalSummary),
    Cfd(CfdSummary),
}
// derive: Debug, Clone, Serialize, Deserialize
pub struct Extremum { pub value: f64, pub location: Vec3, pub entity: u32 }
pub struct StaticSummary {
    pub max_displacement: Extremum,
    pub max_von_mises: Extremum,              // nodal averaged
    pub max_von_mises_gauss: f64,             // unaveraged peak
    pub min_safety_factor: Option<Extremum>,  // None if no yield strength known
    pub required_safety_factor: f64,
    pub pass: Option<bool>,                   // min_sf >= required
    pub reactions: Vec<GroupReaction>,
    pub remote_points: Vec<RemotePointResult>,
    pub total_mass: Option<f64>,
    pub mesh: MeshStats,
    pub solve: SolveStats,
}
pub struct ModalSummary { pub modes: Vec<ModeInfo>, pub total_mass: f64, pub mesh: MeshStats, pub solve: SolveStats } // solve from solve_modal_with_stats (eigen factorization folded into solve_s, factor_s = 0.0; wave-12 note)
pub struct ModeInfo { pub index: usize, pub frequency_hz: f64, pub rigid: bool, pub participation: ModeParticipation }
pub struct ThermalSummary {
    pub transient: bool,
    pub max_temperature: Extremum, pub min_temperature: Extremum,
    pub heat_flows: Vec<GroupHeatFlow>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub energy_balance_w: Option<f64>,          // additive wave 14 (M3-12/W14-13): sum of heat_flows[*].watts [W], positive = leaving; near zero at steady balance; older JSON -> None
    pub probes: Vec<ProbeHistory>,
    pub newton_iterations: Option<u32>,
    pub mesh: MeshStats, pub solve: SolveStats,
}
pub struct ProbeHistory { pub name: String, pub point: Vec3, pub times: Vec<f64>, pub values: Vec<f64> }
pub struct MeshStats { pub n_nodes: usize, pub n_elements: usize, pub min_quality: Option<f64>, pub avg_quality: Option<f64> }
pub struct CfdSummary {
    pub solver: String, pub iterations: u64, pub converged: bool,
    pub force: Option<ForceResult>,          // on all part wall patches
    pub drag_coefficient: Option<f64>, pub lift_coefficient: Option<f64>,
    pub pressure_drop: Option<f64>,          // Pa, inlet avg − outlet avg static pressure
    pub y_plus: Vec<YPlusStats>,
    pub residual_history: Vec<(u64, Vec<(String, f64)>)>,
    pub force_history: Vec<(f64, Vec3)>,
    pub check_mesh: Option<CheckMeshSummary>,
    pub mesh: MeshStats,
}
pub struct ForceResult { pub total: Vec3, pub pressure: Vec3, pub viscous: Vec3, pub moment: Vec3, pub about: Vec3 }
pub struct YPlusStats { pub patch: String, pub min: f64, pub max: f64, pub average: f64 }
pub struct CheckMeshSummary { pub cells: u64, pub faces: u64, pub points: u64, pub max_non_orthogonality: f64, pub max_skewness: f64, pub max_aspect_ratio: f64, pub ok: bool, pub failed_checks: u32, pub messages: Vec<String> }
```
(all derive `Debug, Clone, Serialize, Deserialize`.)

### §12.4 Results directory layout (`fema-post::store`)

```
<case-dir>/<case-name>.results/
├── manifest.json              # ResultsManifest (below)
├── case.toml                  # verbatim copy of the input case
├── summary.json               # Summary (§12.3)
├── mesh/
│   ├── mesh.geo / mesh.msh    # Gmsh script & raw output (FEM)
│   ├── geometry.json          # GeometryModel (optional)
│   ├── quality.json           # MeshQualityReport
│   ├── mesh.json              # MeshHeader {kind:"tet10"|"unstructured", counts, files}
│   └── *.f64 / *.u32 / *.u8   # raw arrays (see below)
├── fields/<step-id>/<field-name>.f64
├── vtk/                       # static.vtu | mode_001.vtu … + modal.pvd | thermal.pvd + thermal_000000.vtu … | cfd/ (foamToVTK copy)
├── logs/                      # fema.log, gmsh.log, openfoam/<tool>.log
├── report/                    # report.html, report.pdf, images/*.png
└── openfoam/                  # generated OpenFOAM case (CFD only)
```
Raw arrays: little-endian, no header. Tet10 mesh files: `nodes.f64` (3n), `tets.u32` (10m),
`tet_volume.u32`, `tris.u32` (6k), `tri_face.u32`, `tri_parent.u32` (2k: tet, local_face),
`lines.u32`, `line_curve.u32`, `points.u32`, `point_vertex.u32`. Unstructured:
`points.f64`, `connectivity.u32`, `offsets.u32`, `cell_types.u8`, plus `patches/<name>/…`.

For multi-step VTU sets the writer also emits a ParaView collection `<prefix>.pvd`
(`modal.pvd`, `thermal.pvd`) and includes the `.pvd` path in `manifest.vtk_files`
alongside the `.vtu` files (additive wave-12 clarification, M1-19/M2-18).

```rust
// derive: Debug, Clone, Serialize, Deserialize
pub struct ResultsManifest {
    pub format_version: u32,                 // 1
    pub fema_version: String,
    pub case_name: String,
    pub analysis: AnalysisKind,
    pub created_utc: String,                 // RFC 3339
    pub mesh_kind: String,                   // "tet10" | "unstructured"
    pub steps: Vec<StepEntry>,
    pub vtk_files: Vec<String>,              // relative paths
    pub report_files: Vec<String>,
}
pub struct StepEntry { pub id: String, pub label: String, pub time: Option<f64>, pub frequency_hz: Option<f64>, pub fields: Vec<FieldEntry> }
pub struct FieldEntry { pub name: String, pub location: Location, pub components: usize, pub file: String }

pub struct ResultsDir { pub root: PathBuf }
impl ResultsDir {
    pub fn create(root: &Path) -> Result<Self, StoreError>;   // mkdir -p subdirs; does NOT wipe report/ or logs/
    pub fn open(root: &Path) -> Result<Self, StoreError>;
    pub fn path(&self, rel: &str) -> PathBuf;
    pub fn write_mesh(&self, mesh: &Mesh) -> Result<(), StoreError>;
    pub fn read_mesh(&self) -> Result<Mesh, StoreError>;
    pub fn write_unstructured(&self, m: &UnstructuredMesh, patches: &[SurfacePatch]) -> Result<(), StoreError>;
    pub fn write_result_set(&self, rs: &ResultSet, case_name: &str) -> Result<ResultsManifest, StoreError>; // fields + summary + manifest
    pub fn read_result_set(&self) -> Result<ResultSet, StoreError>;
    pub fn read_summary(&self) -> Result<Summary, StoreError>;
    pub fn read_manifest(&self) -> Result<ResultsManifest, StoreError>;
    pub fn update_manifest(&self, f: impl FnOnce(&mut ResultsManifest)) -> Result<(), StoreError>;
}
```

### §12.5 Derived quantities (`fema-post::derived`)

```rust
pub fn von_mises(s: &Voigt6) -> f64;          // √(½[(sxx−syy)²+(syy−szz)²+(szz−sxx)²] + 3(sxy²+syz²+sxz²))
pub fn principal(s: &Voigt6) -> [f64; 3];     // descending, analytic (trigonometric) method
pub fn equivalent_strain(e_eng: &Voigt6) -> f64;
pub fn safety_factor(yield_strength: f64, von_mises: f64) -> f64;   // min(yield/vm, 1e6); vm==0 => 1e6
pub fn engineering_to_tensor_strain(e: &Voigt6) -> Voigt6;           // halve shear comps
pub fn extremum_max(values: &[f64], locations: &[Vec3]) -> Extremum; // and extremum_min
```

### §12.6 Visualization helpers shared by GUI & report (`fema-post::viz`)

```rust
// derive: Debug, Clone
pub struct SkinMesh {
    pub node_of_vertex: Vec<NodeIdx>,     // skin vertex -> mesh node (Tet10), or skin-local / remapped global volume point id (unstructured)
    pub positions: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,         // linear triangles (Tri6 split by TRI6_SUBTRIS), outward
    pub tri_face: Vec<EntityTag>,         // CAD face of each triangle
    pub tri_parent_tet: Vec<ElemIdx>,
}
pub fn extract_skin(mesh: &Mesh) -> SkinMesh;              // from Mesh::tris that have exactly one owning tet side (external boundary)
pub fn skin_from_unstructured(patches: &[SurfacePatch]) -> SkinMesh; // polygons fan-triangulated with strict offset/arity checks; malformed cells skipped with warn; tri_face = patch index+1; node_of_vertex is skin-local (concatenated patch points, positions[v] == positions[node_of_vertex[v]])
pub fn remap_skin_to_internal_points(skin: &mut SkinMesh, internal: &UnstructuredMesh); // rewrites node_of_vertex to global volume point ids for CFD Point-field lookup: exact coordinate-bit match (normalizes -0.0), else spatial-hash-grid nearest within 1e-9×bbox diagonal; unmatched = u32::MAX + warn
// derive: Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize
pub enum Colormap { Viridis, Turbo, CoolWarm, Grayscale }
impl Colormap { pub fn sample(&self, t: f32) -> [u8; 3]; pub fn all() -> &'static [Colormap]; }
// derive: Debug, Clone, Copy, PartialEq
pub struct ColorScale { pub min: f64, pub max: f64, pub colormap: Colormap, pub bands: Option<u32> }
impl ColorScale { pub fn color(&self, v: f64) -> [u8; 3]; pub fn ticks(&self, n: usize) -> Vec<f64>; }
pub struct Plane { pub origin: Vec3, pub normal: Vec3 }
pub struct SliceMesh { pub positions: Vec<Vec3>, pub triangles: Vec<[u32;3]>, pub values: Vec<f64> }
pub fn slice_tet10(mesh: &Mesh, plane: &Plane, nodal: Option<&[f64]>) -> SliceMesh;   // task M4-07
pub fn slice_unstructured(m: &UnstructuredMesh, plane: &Plane, point_values: Option<&[f64]>) -> SliceMesh;
```

### §12.7 Point location (`fema-post::locate`)

```rust
pub struct ProbeLocation { pub tet: ElemIdx, pub xi: [f64; 3], pub weights: [f64; 10] }
impl ProbeLocation { pub fn evaluate(&self, mesh: &Mesh, nodal: &[f64]) -> f64; }
pub struct PointLocator { /* uniform grid of tet bboxes */ }
impl PointLocator {
    pub fn new(mesh: &Mesh) -> Self;
    pub fn locate(&self, mesh: &Mesh, p: Vec3, tol: f64) -> Option<ProbeLocation>;
    pub fn nearest_node(&self, mesh: &Mesh, p: Vec3) -> NodeIdx;  // fallback
}
```

---

## §13 CFD API (`fema-cfd`)

Target: **OpenFOAM ESI/OpenCFD (openfoam.com) v2312 or newer** (decision D10).

Patch naming:
- External: blockMesh box patches `inlet`, `outlet`, `sides` (all 4 lateral faces;
  type `symmetry`); part faces → one patch per **face group** referenced by any CFD
  BC (`<group name>`), all remaining part faces → `part` (wall).
- Internal: background box patch `background` (removed by snappy), cavity faces →
  one patch per referenced face group, remaining faces → `walls` (wall).
- A BC without `group` (external only): `velocity_inlet`/`far_field` → `inlet`
  (far_field also `outlet`, `sides`), `pressure_outlet` → `outlet`.

```rust
pub struct CfdPlan {                      // everything derived from the case before writing files
    pub solver: &'static str,             // simpleFoam | pimpleFoam | rhoSimpleFoam | rhoPimpleFoam
    pub compressible: bool, pub transient: bool,
    pub flow_direction: Vec3,             // unit, axis-aligned (external)
    pub domain: Aabb,                     // background box
    pub cells: [u32; 3],
    pub patches: Vec<PatchPlan>,          // final patch list
    pub fluid: FluidProperties,           // resolved (air/water/custom)
                                          // NOTE: this is `fema_cfd::FluidProperties` (the
                                          // resolved struct built by M5-07: name, rho, nu, mu,
                                          // cp, gamma, r_specific, pr). It is a DIFFERENT type
                                          // from `fema_core::case::cfd::FluidProperties` (the
                                          // `[cfd.fluid]` case-file override, §5). The
                                          // case-file override type is consumed by
                                          // `resolve_fluid(&Case)`, which produces the §13 type.
    pub location_in_mesh: Vec3,
    pub reference: ResolvedReference,     // area, length, velocity, center, lift/drag dirs, rho, p_ref
    pub processes: u32,
}
pub struct PatchPlan { pub name: String, pub kind: PatchKind, pub faces: Vec<EntityTag>, pub bc: Option<BcSpec> }
pub enum PatchKind { Inlet, Outlet, Wall, Slip, Symmetry, FarField, Background }
pub struct ResolvedReference { pub area: f64, pub length: f64, pub velocity: f64, pub center: Vec3, pub drag_dir: Vec3, pub lift_dir: Vec3, pub pitch_axis: Vec3, pub rho: f64, pub p_ref: f64 }

pub fn plan_case(case: &LoadedCase, geometry: &GeometryModel) -> Result<CfdPlan, CfdError>;
pub fn validate_patch_consistency(plan: &CfdPlan) -> Result<(), CfdError>;  // additive M5-17: blockMesh/snappy/0 patch-name & kind agreement helper (called by write_case)
pub fn write_case(plan: &CfdPlan, case: &Case, geometry: &GeometryModel, dir: &Path) -> Result<(), CfdError>;   // M5-14
pub fn run_case(plan: &CfdPlan, dir: &Path, ctx: &RunContext) -> Result<CfdRunInfo, CfdError>;                // M5-15
pub fn run_case_mesh(plan: &CfdPlan, dir: &Path, ctx: &RunContext) -> Result<CheckMeshSummary, CfdError>;       // additive M5-18: blockMesh→surfaceFeatureExtract→snappyHexMesh -overwrite→checkMesh only (CFD StopAfter::Mesh, Stage CfdMesh)
pub fn run_case_mesh_with(_plan: &CfdPlan, dir: &Path, ctx: &RunContext, runner: &dyn CommandRunner) -> Result<CheckMeshSummary, CfdError>; // additive M5-18: runner-injectable core
pub fn import_results(plan: &CfdPlan, dir: &Path, info: &CfdRunInfo) -> Result<ResultSet, CfdError>;          // M5-16
pub struct CfdRunInfo { pub check_mesh: CheckMeshSummary, pub iterations: u64, pub converged: bool, pub residual_history: Vec<(u64, Vec<(String, f64)>)>, pub final_time: String }
```

FoamDict AST (`fema-cfd::foam_dict`):

```rust
// derive: Debug, Clone, PartialEq
pub enum FoamValue {
    Word(String), Str(String) /* quoted */, Num(f64), Int(i64), Bool(bool) /* true/false */,
    Vector(Vec3), List(Vec<FoamValue>), Dict(FoamDict), Raw(String) /* emitted verbatim, e.g. "uniform (1 0 0)" */,
}
// derive: Debug, Clone, PartialEq, Default
pub struct FoamDict { pub entries: Vec<(String, FoamValue)> }   // insertion order preserved
impl FoamDict {
    pub fn new() -> Self;
    pub fn set(&mut self, key: &str, v: impl Into<FoamValue>) -> &mut Self;
    pub fn sub(&mut self, key: &str) -> &mut FoamDict;           // get-or-create sub-dict
    pub fn render(&self, indent: usize) -> String;
}
pub fn foam_file(class: &str, object: &str, location: Option<&str>, body: &FoamDict) -> String; // header banner + FoamFile{} + body
```

---

## §14 Report API (`fema-report`)

```rust
// derive: Debug, Clone, Serialize
pub struct ReportData {
    pub title: String, pub case_name: String, pub analysis: String, pub analysis_label: String,
    pub generated_utc: String, pub fema_version: String,
    pub geometry_file: String, pub mesh: Option<MeshStats>, pub quality: Option<MeshQualityReport>,
    pub materials: Vec<MaterialRow>,            // name, source, groups, key properties as formatted strings
    pub bcs: Vec<KeyValueRow>, pub loads: Vec<KeyValueRow>,
    pub key_results: Vec<KeyResult>,            // label, value (formatted with unit), status Some(pass/fail)
    pub tables: Vec<ReportTable>,               // reactions, modes, heat flows, y+ …
    pub images: Vec<ReportImage>,               // caption + PNG bytes
    pub verdict: Option<Verdict>,               // overall pass/fail for strength checks
}
pub struct ReportImage { pub caption: String, pub file_name: String, pub png: Vec<u8> }
pub struct KeyResult { pub label: String, pub value: String, pub status: Option<Verdict> }
pub enum Verdict { Pass, Fail }
pub fn build_report_data(results: &ResultsDir, case: &Case) -> Result<ReportData, ReportError>;
pub fn build_report_data_with_config(results: &ResultsDir, case: &Case, config_dir: Option<&Path>) -> Result<ReportData, ReportError>; // additive wave 13 (W13-2): config_dir = config root DIR for <DIR>/fema/materials.toml; build_report_data delegates with None
// additive wave 13 (W13-3): ReportError::io(path: &Path, source: std::io::Error) attaches path context
pub fn render_images(rs: &ResultSet, opts: &ImageOptions) -> Result<Vec<ReportImage>, ReportError>;  // software rasterizer
pub fn write_html(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError>;   // report/report.html (self-contained, base64 images)
pub fn write_pdf(data: &ReportData, out_dir: &Path) -> Result<PathBuf, ReportError>;    // report/report.pdf via typst
// additive wave 13: ReportError::io(path, source) with path context.
// additive M4-25 report image selection: existing <results>/report/images/viewport_*.png are read in sorted
// path order as ReportImage { caption: "Viewport image (<filename>)", file_name: "images/<filename>" } and
// win over automatic rasterized images when present (rasterizer skipped; embedded even when [output].images=false).
```

---

## §15 Pipeline API (`fema-pipeline`)

```rust
// derive: Debug, Clone, Copy, PartialEq, Eq
pub enum StopAfter { Mesh, Solve, All }
// derive: Debug, Clone
pub struct RunOptions {
    pub stop_after: StopAfter,
    pub results_dir: Option<PathBuf>,           // default LoadedCase::results_dir()
    pub threads: Option<usize>,                 // overrides [solver] threads
    pub report: Option<Vec<ReportFormat>>,      // overrides [output] report
    pub config_dir: Option<PathBuf>,            // wave 12 (W12-1): config root DIR; Some loads <DIR>/fema/materials.toml over builtins, None = load_default()
}
// RunOptions and StopAfter derive Serialize/Deserialize for the worker protocol.
// Isolated worker (fema_pipeline::worker): both `fema` and `fema-gui` check
// FEMA_PIPELINE_WORKER=1 before argument parsing, read a WorkerRequest JSON file
// named by FEMA_PIPELINE_WORKER_REQUEST, and emit NDJSON WorkerMessage lines on
// stdout (progress events + final Result). The GUI spawns this worker via
// systemd-run --user --scope (MemoryMax=/MemorySwapMax=0) when available.
// derive: Debug, Clone
pub struct RunOutcome { pub results_dir: PathBuf, pub summary: Option<Summary>, pub quality: Option<MeshQualityReport>, pub stage_times: Vec<(Stage, Duration)>, pub check_mesh: Option<CheckMeshSummary> /* additive wave 14 (M5-18/W14-9): CFD runs populate the parsed checkMesh summary; None for FEM runs */ }
pub fn run(case_path: &Path, opts: &RunOptions, ctx: &RunContext) -> Result<RunOutcome, PipelineError>;
pub fn run_loaded(case: &LoadedCase, opts: &RunOptions, ctx: &RunContext) -> Result<RunOutcome, PipelineError>;
// (`fema check` logic was moved additively to fema-pipeline::check in wave 7 (M4-24) so
// the GUI can share it; the CLI renders the output and keeps the exit-code mapping.)
pub fn regenerate_report(results_dir: &Path, formats: &[ReportFormat], ctx: &RunContext) -> Result<Vec<PathBuf>, PipelineError>;
// additive wave 13 (W13-2..5):
pub fn report_formats(case: &Case, override_formats: Option<&[ReportFormat]>) -> Vec<ReportFormat>;
pub fn regenerate_report_with_config(results_dir: &Path, formats: &[ReportFormat], config_dir: Option<&Path>, ctx: &RunContext) -> Result<Vec<PathBuf>, PipelineError>;
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReportRegeneration { pub formats: Vec<ReportFormat>, pub written: Vec<PathBuf> }
pub fn regenerate_report_from_results(results_dir: &Path, config_dir: Option<&Path>, ctx: &RunContext) -> Result<ReportRegeneration, PipelineError>;
// regenerate_report delegates with None; from_results loads case.toml once, derives formats via report_formats, returns formats+written paths.
// derive: Debug, thiserror::Error
pub enum PipelineError {
    #[error("{0}")] Case(#[from] CaseError),
    #[error("case validation failed:\n{0}")] Validation(ValidationReport),
    #[error(transparent)] Tool(#[from] ToolError),
    #[error(transparent)] Cancelled(#[from] Cancelled),
    #[error("{stage:?} failed: {source}")] Stage { stage: Stage, #[source] source: anyhow::Error },
}
```
(`fema-pipeline` may use `anyhow` internally only inside `PipelineError::Stage`.)

CLI exit codes: `0` ok · `1` runtime/solver failure · `2` usage or case-validation
error · `3` missing external tool · `130` cancelled (Ctrl-C).

---

## §16 GUI state contract (`fema-gui::state`)

All panels are free functions `pub fn show(ui: &mut egui::Ui, state: &mut AppState)`
operating on this shared state; they never own data.

```rust
pub struct AppState {
    pub case: Case,                              // the document (always valid serde-wise)
    pub case_path: Option<PathBuf>,
    pub dirty: bool,
    pub geometry: Option<Arc<GeometryModel>>,
    pub mesh: Option<Arc<Mesh>>,
    pub quality: Option<MeshQualityReport>,
    pub selection: Selection,
    pub tree_selection: TreeItem,
    pub view: ViewSettings,
    pub results: Option<LoadedResults>,
    pub jobs: JobState,                          // M4-16
    pub log: Vec<LogLine>,
    pub validation: Option<ValidationReport>,
    pub library: Arc<MaterialLibrary>,
    pub tools: ToolPaths,
    pub scene_version: u64,                      // bump when geometry/mesh/results change → renderer re-uploads
    // Additive extensions (waves 6–8, recorded):
    pub recent_files: Vec<PathBuf>,              // wave 6 (M4-01); canonicalized on push
    pub tool_status: Vec<fema_pipeline::check::CheckLine>,   // wave 7 (M4-24); refreshed by Validate
    pub save_confirm: Option<PathBuf>,           // wave 7 (M4-24); pending "Save anyway?" target, cleared on every save attempt/open
    pub probe_visibility: BTreeSet<String>,      // wave 8 (M4-23); seeded on thermal load_results, toggled by probe_plot, cleared by clear_derived
    pub gui_config_override: Option<PathBuf>,    // wave 8 remediation; test-only override of ~/.config/fema/gui.toml
    pub log_auto_scroll: bool,                   // wave 9 (M4-16); log-panel auto-scroll toggle (default true)
    pub streamline_cache: HashMap<u64, Vec<fema_post::streamline::Streamline>>, // wave 10 (M4-22); keyed by settings/step, cleared on result/settings change
    pub export_watermark: bool,                  // wave 14 (M4-25); case-name + date watermark on viewport captures
    pub export_request: Option<ExportAction>,    // wave 14 (M4-25); pending Export image…/Use in report action handled after frame render
}
pub enum ExportAction { SaveImage, UseInReport }  // additive wave 14 (M4-25)
#[derive(Default)] pub struct Selection { pub faces: BTreeSet<EntityTag>, pub hovered_face: Option<EntityTag> }
pub enum TreeItem { None, Geometry, Group(String), Material(usize), Bc(usize), Load(usize), Mesh, Analysis, Results }
pub struct ViewSettings {
    pub camera: Camera,                          // M4-02
    pub show_edges: bool, pub show_quality: bool,
    pub section: Option<SectionPlane>,           // origin, normal, enabled
    pub display: DisplayMode,                    // Geometry | Mesh | Result
    pub contour: ContourSettings,                // field, component, auto_range, min, max, colormap, bands
    pub deform_scale: f64, pub animate: bool,
    pub animate_hz: f64, pub show_original: bool, // wave 10 (M4-19); display frequency 0.5–5 Hz and undeformed wireframe toggle
    pub vectors: Option<VectorSettings>, pub streamlines: Option<StreamlineSettings>,
}
// wave 10 (M4-20/M4-22) concrete settings shapes (fema-gui::state):
pub enum VectorColorMode { Solid, Magnitude }
pub struct VectorSettings { pub field: Option<String>, pub density: usize, pub scale: f64, pub color_mode: VectorColorMode, pub colormap: Colormap }
pub enum StreamlineSeedMode { Points, FaceGroup, Plane }
pub enum StreamlineColorBy { VelocityMagnitude, Pressure }
pub struct StreamlineSettings {
    pub field: Option<String>, pub scalar_field: Option<String>, pub color_by: StreamlineColorBy,
    pub seed_mode: StreamlineSeedMode, pub seed_points: Vec<Vec3>, pub seed_group: Option<String>,
    pub seed_faces: Vec<EntityTag>, pub plane_origin: Vec3, pub plane_normal: Vec3,
    pub plane_spacing: f64, pub max_count: usize, pub max_steps: usize, pub step_rel: f64,
    pub both_directions: bool, pub seed: u64, pub colormap: Colormap, pub bands: usize,
    pub auto_range: bool, pub min: f64, pub max: f64,
}
pub struct LoadedResults { pub dir: PathBuf, pub set: Arc<ResultSet>, pub skin: Arc<SkinMesh>, pub step: usize }
pub struct LogLine { pub level: LogLevel, pub source: String, pub text: String }
// wave 9/10 additive JobState/JobEvent details (M4-16/M5-19):
// JobState { kind: Option<JobKind>, progress: Option<(String,f32)>, cancel: Arc<CancelToken>,
//   events: Receiver<JobEvent>, stage: Option<Stage>, toast: Option<String>,
//   residuals: Vec<ResidualPoint> /* cap 2000 */ }
// JobEvent { Stage(Stage), Progress{message,fraction}, Log{level,source,line}, Done(JobResult),
//   Residuals{iteration: u64, time: Option<f64>, values: Vec<(String,f64)>} }
// ResidualPoint { iteration: u64, time: Option<f64>, values: Vec<(String,f64)> }
```

---

## §17 Error conventions per crate

| crate | error type | notes |
|---|---|---|
| fema-core | `MeshError`, `GroupError`, `MaterialError`, `AssignError`, `CaseError`, `ToolError`, `ProcessError`, `Cancelled` | thiserror |
| fema-geometry | `GeometryError`, `MshError` | wraps ToolError/ProcessError/io |
| fema-mesh | `MeshGenError` | |
| fema-fem | `FemError` (incl. `NegativeJacobian { elem: Option<ElemIdx> }`, `DofConflict`), `SolverError`, `EigenError` | |
| fema-structural | `StructuralError` | wraps FemError, SolverError, GroupError, `Cancelled` |
| fema-thermal | `ThermalError` | |
| fema-post | `StoreError`, `VtkError` | |
| fema-cfd | `CfdError` | |
| fema-report | `ReportError` | |
| fema-pipeline | `PipelineError` | |
| fema-cli / fema-gui | `anyhow::Result` | |

Every error message shown to users must name the offending case-file path
(`bc[1].group`), group, entity tag or file — never a bare "invalid input".

