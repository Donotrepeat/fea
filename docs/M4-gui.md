# M4 — GUI

What this milestone delivers: the `eframe`/`egui` desktop app with an offscreen `wgpu`
viewport, orbit/pan/zoom camera, face picking with named groups, all setup panels
(groups, materials, BCs, loads, mesh, analysis), background solving with progress/log
and cancellation, result visualization (contours, deformed shape, mode animation,
vectors, streamlines, probe plots), section planes, case round-trip and the
`fema gui` subcommand. Read `README.md` → "Conventions" and `contracts.md` first —
the GUI state contract is §16 and the rendering decision is D16 (offscreen wgpu
texture shown as an egui image; use eframe's re-exported `wgpu`; CPU BVH picking).

---

### M4-01 — GUI app skeleton & case open/save
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M0-08
- **Size:** M
- **Goal:** A running eframe app with the `AppState` shell (contracts §16): open a
  case (rfd dialog), parse it, save it, dirty tracking, window layout (viewport +
  right sidebar + bottom log panel).
- **Context:** `eframe::run_native` with an app struct holding `AppState`. Open:
  `rfd::FileDialog` → read TOML → `Case::parse` → `state.case`. Save: `Case::to_toml`
  (M0-08) + write; `dirty` cleared; Ctrl+S / Ctrl+O shortcuts. Panels via
  `egui::SidePanel::right`, `TopBottomPanel::bottom`, `CentralPanel` for the viewport
  placeholder. Recent-files list in `~/.config/fema/gui.toml` (reuse
  `fema_core::config`, contracts §7). Window title shows `case-name — FEMA` with a
  `*` when dirty.
- **Files to create / modify:** `crates/fema-gui/src/{lib.rs,main.rs,app.rs,state.rs}`, `Cargo.toml`.
- **Interface:** `pub struct FemaApp { pub state: AppState, … }` implementing
  `eframe::App` (`update`, `save`). AppState per contracts §16. `pub fn run() -> anyhow::Result<()>` as the entry used by `main.rs` and fema-cli.
- **Implementation notes:** No renderer yet — the CentralPanel shows an
  "initializing…" placeholder until M4-03 lands. All panel functions take
  `(&mut egui::Context-free ui, &mut AppState)` per contracts §16 and live in
  `panels/` (stubs created now, implemented by later tasks — each later task fills
  its own file, so don't implement panel bodies here). Autosave of layout: skip (v1).
- **Acceptance criteria / tests:** `cargo run -p fema-gui` launches (manual smoke);
  unit tests for the pure parts: open/save round-trip of a fixture case in a tempdir
  (state mutations only), dirty flag logic, recent-files persistence. Headless-safe:
  panel unit tests construct `AppState` without a GPU (no renderer calls).
- **Out of scope:** Rendering (M4-03), jobs (M4-16), CLI launch (M4-26).

---

### M4-02 — Camera math
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M0-01
- **Size:** S
- **Goal:** `fema-gui::camera::Camera`: orbit/pan/zoom with view & projection
  matrices, shared with the report rasterizer's conventions (decision D6).
- **Context:** Turntable camera: target point, distance, azimuth/elevation angles.
  `ViewProjection` = perspective (fov 45°, near/far from model size) × look-at. Pan
  moves the target in the view plane (screen-space drag scaled by distance), zoom
  scales distance (exponential for smoothness), orbit rotates. `fit(bounds: Aabb)`
  centers and sizes the view with a 10% margin. f32 throughout (glam). Up axis = +z
  (engineering convention — document; the view cube in M4-06 depends on it).
- **Files to create / modify:** `crates/fema-gui/src/camera.rs`, `lib.rs`.
- **Interface:** `pub struct Camera { pub target: glam::Vec3, pub distance: f32, pub azimuth: f32, pub elevation: f32, pub fov_y: f32 }` with `pub fn view_matrix(&self) -> glam::Mat4`, `pub fn projection(&self, aspect: f32) -> glam::Mat4`, `pub fn orbit(&mut self, dx: f32, dy: f32)`, `pub fn pan(&mut self, dx: f32, dy: f32, viewport: glam::Vec2)`, `pub fn zoom(&mut self, factor: f32)`, `pub fn fit(&mut self, bounds: &Aabb)`, `pub fn eye(&self) -> glam::Vec3`, `pub fn ray_through(&self, screen: glam::Vec2, viewport: glam::Vec2) -> (glam::Vec3, glam::Vec3)` (for picking).
- **Implementation notes:** Conventions documented in one comment block that BOTH
  fema-gui and fema-report reference: right-handed, +z up, y = up in NDC → clip
  space conversions for wgpu (depth 0..1). Elevation clamped to ±89.9° (no pole
  flip). Keep it dependency-light (glam only) so `fema-report` could copy it.
- **Acceptance criteria / tests:** Pure-math tests: `fit` on the unit box gives
  distance ≈ 2.2 (with 45° fov + margin — compute expected exactly); unproject a
  screen point and ray-cast the unit box center: the ray hits (0,0,0) when the
  camera targets it; orbit then pan-then-back round-trips the target (1e-5); zoom
  halves distance; matrices areinvertible; depth range correct (near > 0).
- **Out of scope:** Mouse input wiring (M4-04/05), the report rasterizer (M2-13
  duplicates this math — cross-check its conventions in that task).

---

### M4-03 — Offscreen wgpu 3D renderer
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01, M4-02
- **Size:** L
- **Goal:** Render the 3D scene (triangles with per-vertex colors + lines) into an
  offscreen wgpu texture and display it as an egui image (decision D16).
- **Context:** Pipeline: CPU builds a `SceneMesh` (positions f32, normals, vertex
  colors, indices) → uploaded once per `scene_version` bump (contracts §16) into
  vertex/index buffers. Render pass: color + depth textures (4× MSAA, resolved),
  clear = background, draw triangles (lit: headlight + fixed key light), draw lines
  (mesh edges) with a separate pipeline (1 px). The resolved texture is copied into
  an egui image and shown in the CentralPanel; re-render only on state changes (dirty
  flags: camera, scene_version, view settings) — egui repaints otherwise cheaply.
  Surface-aware: render at the CentralPanel's physical size, handle resize.
- **Files to create / modify:** `crates/fema-gui/src/render/{mod.rs,renderer.rs,mesh.wgsl,lines.wgsl}`, `crates/fema-gui/src/app.rs` (hook), `Cargo.toml` (eframe `wgpu` feature).
- **Interface:** `pub struct Renderer { /* device, queue, pipelines, textures */ }` with `pub fn new(adapter-args) -> Self`, `pub fn upload(&mut self, scene: &SceneData)`, `pub fn render(&mut self, camera: &Camera, view: &ViewSettings, size: [u32;2]) -> egui::TextureId` (exact shape free — the contract is §16 `scene_version` + this module being the only wgpu code). WGSL files as `include_str!`.
- **Implementation notes:** Use `egui_wgpu::wgpu` re-export (D16 — do NOT add a
  separate wgpu dependency; versions must match eframe 0.37). Adapt eframe's wgpu
  integration: create our own device/queue inside the app (offscreen target, no swap
  chain needed) — simpler than sharing eframe's painter device. Depth buffer for
  correct occlusion (why we're offscreen, D16). Normals: smooth per-vertex from the
  skin (M2-12). Degenerate/zero-size panels: skip render. Keep ALL wgpu code in
  `render/` — panels never touch it. Handle device loss by re-creating on error
  (log + rebuild once).
- **Acceptance criteria / tests:** Unit-testable parts without a GPU: `SceneData`
  construction from a `SkinMesh` + color scale (vertex colors computed from nodal
  values), index buffer generation, `scene_version` upload-skip logic (mock
  counters). GPU paths verified by a manual smoke test (documented in the task:
  launch, see a colored box, orbit it). If `wgpu` is available in CI via llvmpipe
  (Software fallback `wgpu = { backend = "gl" }` env) add a headless render test
  producing a non-blank PNG — gate on feature `test-wgpu` (off by default in CI).
- **Out of scope:** Picking (M4-05), section planes (M4-08), result contours (M4-18).

---

### M4-04 — Scene meshes from geometry / mesh
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-03, M1-23, M2-12
- **Size:** S
- **Goal:** Build `SceneData` from the current `GeometryModel`/`Mesh` + selection
  state: skin triangles with per-face colors (groups highlighted, hover, selection).
- **Context:** Source of triangles: if a `Mesh` exists → `extract_skin` (M2-12);
  else the geometry surface mesh (M1-23 `GeometryModel`). Per-triangle color:
  base light grey; triangles of faces in a named group get the group's color
  (deterministic palette, `const GROUP_PALETTE: [[u8;3]; 12]`); hovered face →
  brighter; selected faces → highlight color. `Selection` (contracts §16) holds
  face ids — the scene builder maps face id → triangle range (the skin stores
  `tri_face`). Rebuild on `scene_version` bump or selection change only.
- **Files to create / modify:** `crates/fema-gui/src/scene.rs`, `lib.rs`.
- **Interface:** `pub struct SceneData { /* vertex/index buffers, face ranges, bounds */ }`; `pub fn build_scene(mesh: Option<&Mesh>, geometry: Option<&GeometryModel>, selection: &Selection, groups: &NamedGroups, view: &ViewSettings) -> SceneData` (follows contracts §16 field names).
- **Implementation notes:** Face → triangles index: build a `BTreeMap<EntityTag,
  Vec<u32>>` once per scene. Deformed shape / contours are SEPARATE render paths
  (M4-18/19) that transform positions before upload — this task's builder takes
  plain coordinates; those tasks call it with modified positions. Show `MATERIAL_ID`
  shading? No — v1 keeps single-body colors.
- **Acceptance criteria / tests:** Pure-CPU tests with the testkit box: triangle
  counts match the skin; assigning a group covering one face recolors exactly that
  face's triangles; hover of an unassigned face changes only hover color; bounds ==
  mesh AABB; selection of 2 faces → 2 ranges marked.
- **Out of scope:** wgpu upload (M4-03), picking (M4-05).

---

### M4-05 — Face picking (BVH), hover & selection
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-04
- **Size:** M
- **Goal:** Click/shift-click face selection and hover highlight (spec §11 viewport),
  CPU BVH ray cast (decision D16).
- **Context:** On mouse move over the viewport: build/cast a ray (`Camera::ray_through`),
  intersect against the scene's triangles (BVH over triangle AABBs, median split,
  leaf size 8) → hit triangle → its face id → `Selection::hovered_face`. Click sets
  `selection.faces` (click = replace, shift-click = toggle, ctrl-drag = box-select
  stretch goal — skip box-select in v1, note it). Also expose
  `pick(point) -> Option<(EntityTag, Vec3 /*hit point*/)>` for later tasks. BVH
  rebuilt on scene_version bump only.
- **Files to create / modify:** `crates/fema-gui/src/picking.rs`, `lib.rs`.
- **Interface:** `pub struct FacePicker { /* bvh + tri_face map */ }`; `pub fn new(scene: &SceneData) -> Self`; `pub fn pick(&self, ray: (glam::Vec3, glam::Vec3)) -> Option<(EntityTag, f32 /*t*/, glam::Vec3)>`; `pub fn nearest(&self, ray: (glam::Vec3, glam::Vec3), max_t: f32) -> Option<(EntityTag, f32, glam::Vec3)>`.
- **Implementation notes:** Robustness: ray-triangle (Möller–Trumbore) with
  epsilon scaled to the model size; both-sided hits (no backface culling for
  picking). Performance target: picking < 5 ms on a 200k-triangle skin (BVH). Hide
  faces hidden by section planes (M4-08): picker takes an optional clip plane and
  ignores triangles behind it. Hover updates must not trigger full scene rebuilds
  (separate overlay in the renderer — M4-03's renderer takes a hover face id
  parameter; coordinate: additively extend M4-03's render signature and note it).
- **Acceptance criteria / tests:** Pure CPU tests: unit box, ray through the center
  hits the +z face; ray from behind hits the −z face; ray missing the box → None;
  45° ray hits the expected face; hover id round-trips through the face-range map.
  BVH correctness: brute-force scan over 1000 random rays vs BVH pick — same
  triangle chosen (or same distance) in ≥ 99% and distance always within 1e-6.
  Perf smoke (release): 200k tris < 5 ms median.
- **Out of scope:** Groups panel UI (M4-11), box-select.

---

### M4-06 — View cube
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01, M4-02
- **Size:** S
- **Goal:** Interactive view cube overlay (spec §11): corner/edge/face labels
  (+X, top, iso…), click to animate the camera to that orientation.
- **Context:** Draw in an egui painter overlay in the viewport's top-right corner:
  project a small unit cube's 8 vertices + face centers with the current camera
  (scaled/translated to the widget), paint the 3 visible faces shaded, label them
  (X/Y/Z axes), click on a face → set `Camera` azimuth/elevation to that face's
  canonical view (animate: interpolate over ~0.25 s — store an animation target in
  `ViewSettings`-adjacent app state, applied in `update` before render).
- **Files to create / modify:** `crates/fema-gui/src/viewcube.rs`, `lib.rs`.
- **Interface:** `pub fn draw(ui: &mut egui::Ui, camera: &Camera, anim: &mut Option<CameraAnim>) -> Option<CameraAnim>` returning a requested animation; the app applies it. `pub struct CameraAnim { pub from: Camera, pub to: Camera, pub t: f32 }`.
- **Implementation notes:** Hit-testing on the projected faces (egui `Response` from
  an invisible widget covering the cube area). The labels and the axis-color
  convention (X red, Y green, Z blue) documented; consistent with M4-02's +z up.
  Simple cubic-ease interpolation. Must not steal scroll/zoom events (only respond
  to clicks within the cube polygon).
- **Acceptance criteria / tests:** Pure tests: projection of the cube for the 6
  canonical views — the requested face is frontmost (largest projected area);
  `CameraAnim` interpolation hits the target exactly at t = 1 (1e-6); elevation
  clamping respected. UI itself is a manual smoke test.
- **Out of scope:** Section planes (M4-08), free rotation animation around
  obstacles.

---

### M4-07 — Plane slicing algorithm
- **Milestone / Crate:** M4 / fema-post
- **Depends on:** M2-12
- **Size:** S
- **Goal:** `slice_tet10` (contracts §12.6): cut a Tet10 mesh with a plane and get a
  triangulated cross-section with interpolated values.
- **Context:** For each tet (all of them, or cull by bbox first): compute the signed
  distance of the 10 nodes to the plane; standard polygon clipping on the iso-zero
  contour of the quadratic element. Correct approach for Tet10: the cutting
  conic… practical approach: treat each tet as its 4 CORNER tetrahedra for topology
  (slice the linear corner-tet: 0/1-triangle cases of tet-plane intersection),
  then for VALUE interpolation use the full isoparametric evaluation: for each
  section triangle vertex (a point on a tet edge — edge midpoint if the cut passes
  through mids), evaluate the nodal field via `tet10` shape functions at the edge
  point (natural coords of an edge point of the corner tet: for edge (i,j) at
  parameter s, xi = L-corner combination — compute via the natural-coordinate edge
  parametrization contracts §2.1: p(ξ) along the edge; solve for the parameter where
  the distance is 0 by projecting linearly between corner distances, good enough for
  visualization). Output `SliceMesh` (contracts §12.6): positions, triangles,
  values (nodal scalar interpolated; None → 0).
- **Files to create / modify:** `crates/fema-post/src/viz/slice.rs`, `lib.rs`.
- **Interface:** contracts §12.6: `slice_tet10(mesh, plane, nodal: Option<&[f64]>) -> SliceMesh`, `slice_unstructured(m, plane, point_values) -> SliceMesh` (the Unstructured variant: slice per cell from `offsets/cell_types` — support linear tets and hexes minimal: actually CFD meshes are mixed polyhedral… v1: slice only by marching the CELLS' faces: simpler — slice the VTK surface extracted from the cell data is out of scope; implement per-cell linear slicing for tet/hex/wedge cells, skip polyhedra with a `tracing::warn!` count).
- **Implementation notes:** Degenerate cases: plane exactly through nodes (distance
  0) — perturb by nudging the plane 1e-12·diag internally and document; duplicate
  vertices across tets → merge by position hash (3D grid quantized to 1e-9·diag) so
  the slice is one connected surface per body. Winding: consistent CCW seen from
  the plane normal direction.
- **Acceptance criteria / tests:** Box mesh sliced by z = mid plane: exactly 4
  (per column) rectangles → 4·2 triangles… assert total triangle count and area ==
  box cross-section area (1e-9). Values: slice a linear field T = x with the plane
  x = c → all values == c (1e-12). Tilted plane through the 2×2×2 box: total slice
  AREA == analytic polygon area of the box∩plane (compute in test via known
  geometry). Unstructured: slice a single hex → 1 quad (2 tris).
- **Out of scope:** GUI integration (M4-08), report images (M2-13 could use it —
  optional wiring there is out of scope; note as future).

---

### M4-08 — Section planes in viewport
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-07, M4-04
- **Size:** S
- **Goal:** Viewport section planes (spec §11): cut away geometry on one plane, with
  a draggable/rotatable plane widget.
- **Context:** `ViewSettings::section` (contracts §16: origin, normal, enabled).
  Implementation: pass the plane to the scene builder (M4-04 — cull triangles fully
  behind the plane… a REAL cut needs clipping per triangle; v1: triangle-level clip
  (Sutherland–Hodgman per triangle in the scene builder) producing exact cut
  geometry on the skin mesh) + optionally show the `slice_tet10` interior surface
  (toggle "show cut surface") colored by the current field (M4-18 integration). UI:
  small panel section with origin sliders (per-axis fraction of bounds) + normal
  presets (±X/±Y/±Z + flip) + enable checkbox; drag arrows in 3D are out of scope
  (sliders are fine for v1).
- **Files to create / modify:** `crates/fema-gui/src/section.rs`, `crates/fema-gui/src/scene.rs` (clip hook), `lib.rs`.
- **Interface:** `pub fn apply_section(scene: &mut SceneData, plane: &Option<SectionPlane>, bounds: &Aabb)`.
- **Implementation notes:** Rebuild scene on section change (scene_version bump).
  Picking (M4-05) must ignore clipped-away triangles: rebuild the picker with the
  same clip (its `max_t` clip per M4-05's optional plane — wire it here).
- **Acceptance criteria / tests:** CPU tests: box with z-mid section → triangles
  only on one side; cut boundary vertices lie on the plane (1e-6); disabled section
  → scene unchanged. Picker ignores culled faces.
- **Out of scope:** Arbitrary axis widget dragging in 3D, cut-surface contour polish.

---

### M4-09 — Mesh edges & element-quality view
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-04, M1-26
- **Size:** S
- **Goal:** Mesh view (spec §11): toggle mesh edges and color the skin by element
  quality.
- **Context:** `ViewSettings::show_edges` (contracts §16): draw the skin triangle
  EDGES of the mesh — but a full 200k-tri edge list is heavy; draw only the
  FEATURE edges (dihedral angle > 30°) plus all CAD-face boundary edges by default,
  and the full wireframe only when `show_edges && mesh small (< 50k tris)` —
  document. `show_quality` (contracts §16): color triangles by their parent tet's
  `ELEMENT_QUALITY` (from the quality report mapped onto tets → skin tris inherit
  the parent tet value) with the CoolWarm map and the quality range.
- **Files to create / modify:** `crates/fema-gui/src/scene.rs` (edge extraction + quality coloring), `lib.rs`.
- **Interface:** Extension of `build_scene` (M4-04) — `SceneData` gains `line_vertices/line_indices` and the quality color mode.
- **Implementation notes:** Edge extraction from the skin: unique edges of the
  linear triangles (hash set), then feature filter via the dihedral angle computed
  from adjacent triangle normals (or simply: keep edges where the two adjacent
  triangles differ in face id, plus boundary of the boundary — the CAD face boundary
  edges ARE the feature edges for our purposes; prefer the face-id rule, it's
  simpler and matches CAD edges).
- **Acceptance criteria / tests:** Testkit box: face-boundary edges = box outline +
  the internal CAD-face borders (expected counts from the fixture); quality view:
  triangle colors match the parent tet's quality via the colormap sample. Perf: edge
  extraction on a 100k-tri skin < 100 ms (release, allow the smoke test to be
  `#[ignore]` in debug).
- **Out of scope:** Element-level quality slicing, mesh generation in GUI (M4-14
  triggers it via jobs).

---

### M4-10 — Model tree panel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01
- **Size:** S
- **Goal:** The model tree (spec §11): geometry, groups, materials, BCs, loads, mesh,
  analysis, results as a selectable tree driving `TreeItem` (contracts §16).
- **Context:** `egui` `CollapsingHeader` sections with per-entry rows: counts next
  to sections ("Groups (3)"), click → `state.tree_selection`; double-click or a +
  button adds entries (groups need face selection → disabled with a tooltip when
  `selection.faces` is empty until M4-11; materials add from the library; BC/load
  add with a default template). Delete buttons per row (with undo? no undo in v1 —
  note it; dirty flag set on every mutation). Tree selection drives which property
  panel shows (M4-11..15 read `tree_selection`).
- **Files to create / modify:** `crates/fema-gui/src/panels/tree.rs`, `lib.rs`.
- **Interface:** `pub fn show(ui: &mut egui::Ui, state: &mut AppState)` (contracts §16 signature for all panels).
- **Implementation notes:** Every mutation sets `dirty = true` and bumps
  `scene_version` when it affects the scene (group add/remove). Keyboard: Delete key
  deletes the selected tree item. Keep the tree dumb — validation of edits happens
  in M4-24 (case round-trip) before save.
- **Acceptance criteria / tests:** Headless UI tests are limited in egui — test the
  pure helpers: item listing from a fixture case (counts, labels), add/remove
  operations on `AppState` produce the expected case mutations + dirty flag. Manual
  smoke test for interactions.
- **Out of scope:** Property editing panels (M4-11+), validation display (M4-24).

---

### M4-11 — Named groups panel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-05, M4-10
- **Size:** S
- **Goal:** Create/rename/delete named groups from selected faces; show group
  membership in the viewport (spec §4.4, §11).
- **Context:** The tree's Groups section opens this panel: list groups (name, type
  faces/volumes, count); buttons: "Add from selection" (creates
  `groups.<name> = { faces = [...] }` from `state.selection.faces`, name prompt with
  uniqueness check case-insensitively), rename (inline text edit), delete. Selecting
  a group in the tree highlights its faces (via `Selection::faces = group faces` —
  a display-only selection, don't overwrite the user's working selection: use a
  separate `ViewSettings`-adjacent highlight? Simplest: tree selection of a group
  sets `selection.faces` — document the behavior).
- **Files to create / modify:** `crates/fema-gui/src/panels/groups.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16.
- **Implementation notes:** Face ids come from picking (M4-05) — this panel only
  consumes `state.selection`. Volume groups: created from a whole-body pick? v1:
  volume groups are auto (`all` implicit, D17) plus a manual "add body group"
  listing volume ids if the geometry has multiple volumes (M1-23 exposes them).
  Empty-name or duplicate-name attempts → inline error text, no state change.
- **Acceptance criteria / tests:** Pure helpers: add/rename/delete on a fixture
  case; duplicate detection; the resulting TOML round-trips (M0-08) and the group's
  faces survive save/load. Scene highlight mapping: group faces → correct triangle
  ranges (delegates to M4-04, tested there; here assert the tree→selection wiring
  sets the right face set).
- **Out of scope:** Edge/vertex groups (v2), BC/Load panels (M4-13).

---

### M4-12 — Materials panel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-10, M2-10
- **Size:** M
- **Goal:** Edit per-case material assignments and inline materials; pick from the
  library; set orientation for orthotropic (spec §5, §11).
- **Context:** Tree Materials section → panel: list of `[[material]]` entries
  (name, groups chips); "Add" → dropdown of library names (built-in + user,
  M2-10/11); per entry: change name (library lookup or inline toggle), edit groups
  (multi-select of existing groups), and for inline materials edit E, ν, ρ, yield,
  k, cp, ε numeric fields (egui `DragValue` with SI-unit tooltips). Orthotropic
  fields + orientation: dropdown (global axes / local axes by 3 vectors / axis+angle)
  with vector editors. Volume-unit assignment warnings: groups must be volume groups
  (validation M0-07 shows live errors inline — the panel calls `Case::validate` on
  the spot and shows the relevant lines).
- **Files to create / modify:** `crates/fema-gui/src/panels/materials.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16.
- **Implementation notes:** Numeric editing on the case struct directly (serde types
  from M0-06) — no shadow copy; invalid intermediate states are fine, validation
  gates the save/run. Orientation vectors normalized on edit (display raw, store
  normalized). Live preview: assign material → re-color scene by material_id? Out of
  scope; the scene colors stay group-based.
- **Acceptance criteria / tests:** Pure tests: add/edit/remove material entries on a
  fixture case; orthotropic orientation serialization round-trips; library dropdown
  content matches `MaterialLibrary` names; validation flags (missing E inline)
  surface as `ValidationReport` entries the panel would show.
- **Out of scope:** Material creation wizard, custom-library editing UI (v2).

---

### M4-13 — Boundary condition & load panels
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-11
- **Size:** M
- **Goal:** Edit `[[bc]]` and `[[load]]` entries per analysis type (spec §6.3/6.4,
  §7.2/7.3): fixed/pinned supports; force/pressure/gravity/remote; fixed temperature/
  flux/convection/radiation; heat sources.
- **Context:** One panel handles the union, showing only the fields relevant to the
  current analysis kind (from `case.analysis`): structural → supports + structural
  loads; thermal → thermal BCs + heat loads. Per entry: type dropdown (filtered),
  group dropdown (existing groups; a BC needs selected faces → prefill from
  current selection via "Add from selection"), numeric fields with units
  (vector editor for force/gravity, point editor for remote, h/ambient for
  convection…). Remote coupling dropdown (rigid/distributing). Scalar pressure
  field. Live inline validation (M0-07) filtered to this entry.
- **Files to create / modify:** `crates/fema-gui/src/panels/bcs_loads.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16.
- **Implementation notes:** Editing edits the `Vec<Bc>`/`Vec<Load>` in place; drag to
  reorder is optional (up/down buttons fine). The BC/load type enums are the serde
  schema from M0-06 (`BcSpec`/`LoadSpec` — check exact names in contracts §5). When
  the analysis kind changes (M4-15), entries of the other physics become invalid →
  the validation report flags them; the panel greys them.
- **Acceptance criteria / tests:** Pure tests: add each BC/load type on fixture
  cases for each analysis kind; the TOML produced equals a reference snippet (insta);
  group dropdown contents; "add from selection" prefills the current face selection.
- **Out of scope:** Load arrows drawn in 3D (M4-20 covers vector plots; BC arrows
  are a v2 nicety), remote-load reference point picking in 3D (typed coordinates in
  v1).

---

### M4-14 — Mesh settings panel & mesh run
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-10, M4-16
- **Size:** S
- **Goal:** Edit `[mesh]` settings (size, order, per-face refine entries) and run
  meshing as a background job showing the quality report (spec §4.2, §11).
- **Context:** Fields: global size, order (fixed 2 — display only), refine list
  (group + size rows, add/remove), optimize toggle (D19). "Mesh" button → job
  (M4-16) running the pipeline mesh stage (M1-28) with `StopAfter::Mesh`; on
  success the resulting `Mesh` + `MeshQualityReport` populate
  `state.mesh`/`state.quality` and the scene switches to Mesh display; quality
  warnings surface as a summary line (min quality, counts).
- **Files to create / modify:** `crates/fema-gui/src/panels/mesh.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16; job wiring via `JobState` (M4-16).
- **Implementation notes:** The mesh job needs geometry loaded (state.geometry);
  if missing, offer "Import geometry" first (runs the geometry import job — same
  JobState mechanism). Per-face refine sizes sanity-check live (size < global size,
  else inline warning).
- **Acceptance criteria / tests:** Pure tests: refine-entry add/edit/remove on a
  fixture case; TOML round-trip. The job path is covered by M4-16's tests; here a
  manual smoke test (gmsh-gated integration test optional, reuse M1-35 patterns if
  cheap).
- **Out of scope:** Mesh generation itself (pipeline M1-25/28), quality view
  rendering (M4-09).

---

### M4-15 — Analysis & solver settings panel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-10
- **Size:** M
- **Goal:** Edit `[case] analysis` kind and `[solver]` settings (iterations,
  processes for CFD, modal modes/shift, thermal time integration — spec §9, §10/§11
  solver knobs).
- **Context:** Analysis dropdown: structural.static / structural.modal /
  thermal.steady / thermal.transient / cfd.* (CFD options enabled after M5-19).
  Switching kind updates `case.analysis` and shows the relevant sub-form: modal →
  modes, shift_hz, free_free; transient → end, step, scheme, initial_temperature,
  output_times; solver → threads (rayon pool size for the pipeline, contracts §15
  RunOptions::threads). CFD section (type external/internal, turbulence, fluid,
  domain padding, background size, layers…) — the fields exist in the schema
  (M0-06 `case/cfd.rs`); build the form now, the RUN wiring is M5-19.
- **Files to create / modify:** `crates/fema-gui/src/panels/analysis.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16.
- **Implementation notes:** Switching analysis must keep groups/materials (they're
  shared) and warn about BC/load entries that don't apply anymore (inline note, not
  deletion). Time-series output_times editor: list of values + "every N steps"
  helper that expands into explicit times on save (schema detail — check M0-06;
  if `[time] output_times` doesn't exist additively note it).
- **Acceptance criteria / tests:** Pure tests: switching analysis kinds on fixture
  cases; modal/time/cfd field edits round-trip through TOML; threads clamp ≥ 1.
- **Out of scope:** CFD job running (M5-19), solving itself.

---

### M4-16 — Background jobs, progress/log panel, cancel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01, M1-28
- **Size:** M
- **Goal:** Run pipeline stages in background threads with progress streaming into
  the log panel and a cancellable job state (spec §11 "Solve").
- **Context:** `JobState` (contracts §16): current job kind (Mesh/Solve/Report/
  Import), progress line, cancel flag. Thread model: `std::thread` +
  `crossbeam-channel` events (Progress, Log, Done(Result), Stage) into the egui
  frame loop (drain the channel each `update`, egui contexts request repaint on
  events). The job runs `fema_pipeline::run` with a `RunContext` whose reporter
  closure sends Progress/Log events and whose `CancelToken` (contracts §6) is armed
  by the panel's Cancel button (also Ctrl-C style shortcut). On Done: populate
  state (mesh/quality/results/summary) and bump `scene_version`. Log panel: the
  bottom `LogLine` ring buffer (cap 5000 lines), level-colored, auto-scroll toggle,
  copy button. One job at a time (busy indicator; starting a new job while busy →
  confirm-and-cancel or refuse — refuse with a toast, simpler).
- **Files to create / modify:** `crates/fema-gui/src/jobs.rs`, `crates/fema-gui/src/panels/log.rs`, `lib.rs`.
- **Interface:** `pub enum JobKind { Mesh, Solve, Report, ImportGeometry }`; `pub struct JobState { pub kind: Option<JobKind>, pub progress: Option<(String, f32)>, pub cancel: Arc<CancelToken>, pub events: Receiver<…> }` (exact shape free, must satisfy contracts §16 `jobs: JobState`); `pub fn start(kind, case_path, opts, state-parts) -> Result<(), String>`.
- **Implementation notes:** The job thread owns NO gui state: it sends events; the
  frame loop applies them to `AppState` (single-writer). Loaded results go through
  `LoadedResults` (contracts §16) reading the ResultsDir after Done. Cancel:
  cooperative — the pipeline checks the token between stages/iterations (contracts
  §6); a hung subprocess kill uses `fema_core::process` cancellation (M0-11).
- **Acceptance criteria / tests:** Threaded test without GPU: start a job on a tiny
  case (testkit mesh), drain events until Done, assert state populated and cancel
  token clean; start-then-cancel immediately → Done(Cancelled) and state unchanged;
  two concurrent starts → second refused. Log panel: ring-buffer cap test.
- **Out of scope:** Parallel multi-job queue, remote solving.

---

### M4-17 — Results loading & field selector
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01, M0-15
- **Size:** S
- **Goal:** Load a results directory into the app (open `<case>.results/` manually
  or auto after a solve) and select steps/fields (spec §11 "Results").
- **Context:** `LoadedResults` (contracts §16): `ResultsDir::open` →
  `read_result_set` → extract skin once (`extract_skin` or unstructured patches →
  `skin_from_unstructured`, M2-12) → `LoadedResults.skin`. Field selector UI:
  analysis-kind-aware list (structural: displacement magnitude/components, von
  Mises, principal, SF; modal: per-mode shape; thermal: temperature/flux; CFD:
  U/p/T/…), step selector (static: single; modal: mode list; transient: time
  slider), reading `ResultSet`/`Summary` (M0-15). Selecting sets
  `ViewSettings::display = Result` and the `ContourSettings.field`.
- **Files to create / modify:** `crates/fema-gui/src/results_view.rs`, `lib.rs`.
- **Interface:** `pub fn load_results(dir: &Path, state: &mut AppState) -> Result<(), anyhow::Error>`; `pub fn field_list(rs: &ResultSet) -> Vec<String>`; panel hook into the tree's Results section.
- **Implementation notes:** Loading is synchronous but fast (memory-mapped-ish reads
  — plain file reads fine); do it off-thread only if > 50 MB (keep simple: inline,
  note perf). Auto-load after a solve job Done (M4-16 wiring). Missing/legacy
  results dirs → clean error dialog.
- **Acceptance criteria / tests:** Round-trip: write a fixture ResultSet (M0-15) →
  load_results populates `LoadedResults` with the right steps/fields; field_list
  per analysis kind matches the §12.2 name constants; skin extraction consistency
  (vertex count).
- **Out of scope:** Contour rendering (M4-18), plots (M4-23).

---

### M4-18 — Contour plots with legend & range
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-17, M4-04
- **Size:** M
- **Goal:** Contour-plot rendering of the selected field on the skin with a color
  legend and adjustable range (spec §11).
- **Context:** `ContourSettings` (contracts §16): field, component (scalar or vector
  component/magnitude), auto_range vs manual min/max, colormap, bands. Render path:
  recompute vertex colors from the current step's field + ColorScale (M2-12) →
  update the scene's vertex colors in place (fast path: only color upload, not full
  scene rebuild) → render. Legend overlay: vertical color bar (painted in egui) with
  min/max labels and tick values from `ColorScale::ticks`; clicking the legend
  toggles auto/manual range; manual min/max DragValues. Range clamping (values
  outside → clamped to endpoint colors).
- **Files to create / modify:** `crates/fema-gui/src/render/renderer.rs` (color update path), `crates/fema-gui/src/panels/results.rs` (legend UI), `lib.rs`.
- **Interface:** `pub fn contour_colors(field: &Field, component: Option<usize>, cs: &ColorScale, n_vertices: usize, node_of_vertex: &[NodeIdx]) -> Vec<[u8;3]>` (pure helper — shared with M2-13 conventions; NOTE fema-report cannot depend on fema-gui, so the pure math lives here and M2-13 keeps its own copy — cross-check tests duplicate one assertion).
- **Implementation notes:** Field is nodal; skin vertices map to nodes (`node_of_vertex`,
  contracts §12.6) → per-vertex value = field[node]. Vector fields: component
  dropdown (x/y/z/magnitude). Mode shapes: per-step field MODE_SHAPE. Deformed
  overlay handled by M4-19; contour applies to the same step.
- **Acceptance criteria / tests:** Pure tests: linear field → gradient of vertex
  colors monotonic along the axis; clamping at range ends; legend ticks ascending
  n+1 values; component selection picks the right column of a 3-comp field. Manual
  smoke: orbit a contoured box.
- **Out of scope:** Discrete band rendering (bands setting exists in ColorScale —
  implement quantization there, trivial), isosurfaces.

---

### M4-19 — Deformed shape & mode animation
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-18
- **Size:** S
- **Goal:** Exaggerated deformed shape with a scale slider, and animated mode
  shapes (spec §11, §6.5).
- **Context:** `ViewSettings::deform_scale` (contracts §16): displaced positions
  x' = x + s·u. Auto-scale helper: s_auto = 5% of model diagonal / max|u| (button
  "auto"), displayed next to the raw value. Mode animation: `animate` flag →
  positions oscillate x' = x + A·sin(2π·f_anim·t)·φ with a display frequency
  decoupled from the real frequency (slider 0.5–5 Hz "display Hz") and amplitude =
  deform_scale·φ. Animations drive continuous egui repaints (request_repaint with
  the frame time; stop when toggled off — battery friendly).
- **Files to create / modify:** `crates/fema-gui/src/panels/results.rs` (sliders), `crates/fema-gui/src/scene.rs` (position transform helper), `lib.rs`.
- **Interface:** `pub fn deformed_positions(base: &[Vec3], u: &[Vec3], scale: f64, phase: f64) -> Vec<Vec3>` (pure; phase 0 = static displacement, sin for animation).
- **Implementation notes:** For Tet10 skin rendering the displacement field is
  nodal on the full mesh — sample at skin vertices via `node_of_vertex` (same as
  contours). Animation phase computed from `egui::Context::input().time`. Keep the
  undeformed wireframe available (toggle "show original") — cheap: second line
  buffer.
- **Acceptance criteria / tests:** Pure tests: deformed_positions for uniform u →
  uniform offset; sin phase −1/+1 envelope; auto-scale formula on a fixture
  (diagonal 1.0, max|u| 0.01 → s = 5). Animation repaint stop asserted via a
  counter in a headless app test if feasible (else manual).
- **Out of scope:** Nonlinear scale options, mode superposition.

---

### M4-20 — Vector glyph plots
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-18
- **Size:** S
- **Goal:** Vector plots (heat flux, velocity — spec §11): arrows at sampled points
  colored/scaled by the vector field.
- **Context:** `VectorSettings` (contracts §16: which field, density, scale, color
  mode). Sampling: pick every Nth skin vertex (or a grid sample using M3-10's
  locator for interior fields — v1: skin vertices only, uniform stride to cap ≤
  2000 arrows). Render: line pairs (tail → head) + 2 short head strokes, uploaded
  via the line pipeline (M4-03); length ∝ scale·|v| (normalized display scale from
  the field max), color = solid accent or colormap by magnitude (reuse M4-18's
  helper).
- **Files to create / modify:** `crates/fema-gui/src/glyphs.rs`, `lib.rs`.
- **Interface:** `pub struct GlyphData { pub line_vertices: Vec<[f32;3]>, pub indices: Vec<u32>, pub colors: Vec<[u8;3]> }`; `pub fn build_glyphs(field: &Field, skin: &SkinMesh, settings: &VectorSettings) -> GlyphData`.
- **Implementation notes:** Arrow heads: two strokes at 25° from the tail direction
  (screen-invariant in 3D: build them in the plane spanned by v and an arbitrary
  perpendicular — compute a stable perpendicular via the cross product with the
  least-aligned axis). Zero-length vectors skipped. Works for HEAT_FLUX, CFD U,
  displacement gradients — anything 3-comp nodal.
- **Acceptance criteria / tests:** Pure tests: uniform field → equal-length parallel
  arrows, count = expected stride sample; stride caps at 2000; zero field → empty.
  Head-stroke geometry: both heads lie in the plane ⊥ computed correctly (determinant
  test). Manual smoke test with a flux field.
- **Out of scope:** Streamlines (M4-22), surface-restricted sampling controls.

---

### M4-21 — Streamline integrator
- **Milestone / Crate:** M4 / fema-post
- **Depends on:** M0-15
- **Size:** M
- **Goal:** `fema-post::streamlines`: integrate streamlines through a nodal vector
  field on a Tet10 mesh (CFD velocity; also usable for heat flux), for the GUI and
  report.
- **Context:** RK2 midpoint integration in the isoparametric domain: seed point →
  locate (M3-10 PointLocator, extend it to cache the last tet for locality —
  additive change noted) → step h (fraction of the local element size) along the
  interpolated velocity → locate again → … until: leaves the mesh, |v| < ε·‖v‖_max,
  max steps, or returns to a visited cell (closed loop — cap and mark). Direction:
  forward, backward, or both (merge). Output: polyline points + per-point values
  (velocity magnitude, plus a chosen scalar for coloring, e.g. pressure).
- **Files to create / modify:** `crates/fema-post/src/streamlines.rs`, `lib.rs`.
- **Interface:** `pub struct StreamlineSettingsPost { pub max_steps: usize, pub step_rel: f64 /* h relative to element size */, pub both_directions: bool }`; `pub struct Streamline { pub points: Vec<Vec3>, pub values: Vec<f64> }`; `pub fn integrate(mesh: &Mesh, velocity: &[Vec3], seeds: &[Vec3], opts) -> Vec<Streamline>`.
- **Implementation notes:** Velocity is a NODAL Vec3 field (M5-16 imports OpenFOAM
  point data interpolated to our representation — for CFD the mesh is actually the
  OpenFOAM polyhedral mesh… WAIT: CFD results come as UnstructuredMesh (contracts
  §12.1) — so the integrator must ALSO run on `UnstructuredMesh` with linear cells:
  implement the integrator over a trait `VelField` with two impls (Tet10 nodal via
  M3-10; Unstructured via its own cell lookup — v1 for Unstructured: nearest-cell
  gradient… too rough. Simpler robust v1: nearest-NODE velocity sampling with a
  uniform grid (reuse the locator grid over points) — accurate enough for
  visualization; document the approximation). Tet10 path uses exact isoparametric
  interpolation.
- **Acceptance criteria / tests:** Tet10 tube mesh with an exact axial flow
  v = (1,0,0): streamline from any seed is a straight x-line, exits at the far end,
  step-independent within 1e-6 (RK2 exact for linear fields — great test). Swirl
  field v = (−y, x, 0)·r on a cylinder-ish box: closed loop detected (marked, steps
  capped). Backward integration mirrors forward. Unstructured linear hex pipe:
  plausible path (monotone x progression, tolerance-based checks only).
- **Out of scope:** Integration on OpenFOAM's native polyhedral cells (visualization
  approximation is fine), streamlines in the report (v2 note).

---

### M4-22 — Streamline rendering & seeding
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-21, M4-18
- **Size:** S
- **Goal:** Render streamlines in the viewport with seed-point control (spec §11).
- **Context:** `StreamlineSettings` (contracts §16): seed mode (points typed in,
  face group seeding = sample points on the group's faces via the skin, plane
  seeding = grid on a user plane), max count, color by scalar (velocity magnitude
  or pressure). Render as polyline LINES (M4-03's line pipeline) colored per-point
  by the chosen scalar's ColorScale. Seeding from a face group: uniform sampling of
  the group's skin triangles (barycentric random with a fixed seed — deterministic).
- **Files to create / modify:** `crates/fema-gui/src/streamlines_view.rs`, `lib.rs`.
- **Interface:** `pub fn build_streamline_scene(mesh-source, field, settings) -> Vec<Streamline>` and `pub fn streamlines_to_lines(sl: &[Streamline], cs: &ColorScale) -> GlyphData` (reuse M4-20's glyph plumbing for upload).
- **Implementation notes:** Recompute on settings/step change only (cache in the
  panel module state — the contract says panels are stateless over AppState; store
  the cache in a `HashMap` keyed by settings hash inside `AppState`-adjacent
  render cache — note the additive field). Integration runs off-thread if seeds ×
  steps is large (> 50k steps total) via the job system? v1: inline with a progress
  guard — document.
- **Acceptance criteria / tests:** Pure tests: face-group seeding produces points
  ON the group's faces (distance to the face plane < 1e-6); determinism (same seed
  → same points); lines coloring by scalar range; polyline length sane (not 0).
  Manual smoke: pipe flow streamlines.
- **Out of scope:** Animated particles, report streamlines.

---

### M4-23 — Probe & convergence plots
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-17
- **Size:** S
- **Goal:** Probe time-history plots (transient) and residual/force convergence
  plots (CFD) with `egui_plot` (spec §11, §8.5).
- **Context:** Transient: plot each `[[probe]]`'s `ProbeHistory` (summary.json,
  M3-11) — line plot, time on x, temperature on y; toggle probes on/off; hover
  shows values. CFD: `residual_history` (per-field lines, log y) and `force_history`
  (drag/lift components vs time) from `CfdSummary` (contracts §12.3). Modal: no
  plots (table only, M4-10).
- **Files to create / modify:** `crates/fema-gui/src/plots.rs`, `lib.rs`.
- **Interface:** `pub fn probe_plot(ui, probes: &[ProbeHistory], visible: &mut BTreeSet<String>)`; `pub fn residual_plot(ui, history: &[(u64, Vec<(String, f64)>)])`; `pub fn force_plot(ui, history: &[(f64, Vec3)])`.
- **Implementation notes:** Log-scale toggle for residuals (egui_plot supports log
  axes). Line colors: stable palette per series name. Downsample to ≤ 5000 points
  per series for egui performance (stride decimation). The plots live in the
  Results section of the tree (and the CFD panel M5-19 reuses them).
- **Acceptance criteria / tests:** Pure tests: downsampling preserves first/last
  point and count ≤ cap; probe visibility toggling; empty history → "no data"
  placeholder branch. Rendering itself manual.
- **Out of scope:** Editing probe definitions (that's the case file / M4-24 flow),
  export of plot images (v2).

---

### M4-24 — Case round-trip & validation panel
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-01, M0-07
- **Size:** S
- **Goal:** Before-save validation display and guaranteed GUI↔CLI case fidelity
  (spec §2 goal: anything set up in the GUI can be re-run from the CLI).
- **Context:** On save (and on demand via a "Validate" button / status-bar chip):
  run `Case::validate` (M0-07) → show `ValidationReport` entries in a panel
  (severity icons, message, clickable → jumps to the tree item via `TreeItem`
  mapping where possible). Save is allowed with warnings but BLOCKED on errors
  (offer "Save anyway" — allowed, it's the user's file; document). Also: a
  round-trip regression test — the GUI's save path (M4-01) + CLI's parse path
  (M0-06) agree for a battery of fixture cases built through the panels' pure
  helpers.
- **Files to create / modify:** `crates/fema-gui/src/panels/validation.rs`, `lib.rs`.
- **Interface:** Panel signature per contracts §16; `pub fn jump_target(err: &CaseError) -> Option<TreeItem>` mapping validation errors to tree items.
- **Implementation notes:** The report also lists dependency status (gmsh/OpenFOAM
  found or not — `ToolPaths`, contracts §7) — "Check" equivalent inside the GUI
  (mirrors `fema check` M1-30; reuse the same core function, extract it to
  fema-pipeline::check if M1-30 put it in the CLI — NOTE: contracts §15 says `fema
  check` logic lives in fema-cli; if it's CLI-only, MOVE it additively to
  fema-pipeline and have the CLI call it, noting the contracts change).
- **Acceptance criteria / tests:** Round-trip battery: 6 fixture cases (one per
  analysis kind + a weird-but-legal one) — GUI-format TOML == CLI parse → same
  `Case` (serde equality). Validation panel: an invalid fixture shows the expected
  errors; jump_target maps `bc[1].group`-style paths to the right TreeItem.
- **Out of scope:** Auto-fix suggestions (v2), inline diffing of edits.

---

### M4-25 — Viewport image export & report action
- **Milestone / Crate:** M4 / fema-gui
- **Depends on:** M4-18, M2-17
- **Size:** S
- **Goal:** Export the current viewport as a PNG for reports (spec §12: "result
  images rendered from the viewport"), and trigger report regeneration using it.
- **Context:** Read back the offscreen color texture (M4-03 render already produces
  one — copy to RGBA8 bytes, flip vertically per wgpu→image convention) → PNG via
  the `png` crate → "Export image…" (rfd save dialog) and "Use in report": writes
  the PNG into `<results>/report/images/viewport_<n>.png` and (re)runs the report
  stage (M2-17 `regenerate_report`) — the report template shows explicit viewport
  images before/instead of rasterized ones when present (naming convention
  `viewport_*.png` wins; additively document in M2-13's image selection logic —
  the report task M2-17 accepts extra images from the results dir; keep the
  contract: images in `report/images/` are embedded in path order).
- **Files to create / modify:** `crates/fema-gui/src/export.rs`, `lib.rs`.
- **Interface:** `pub fn capture_viewport(renderer: &Renderer) -> Result<Vec<u8> /*png*/, anyhow::Error>`; `pub fn use_in_report(results_dir: &Path, png: &[u8], state: &AppState) -> Result<PathBuf, anyhow::Error>` (returns the regenerated report path).
- **Implementation notes:** Hide UI overlays (view cube, legend) in captures? v1:
  capture WITHOUT overlays (render once with a flag) — cleaner reports; document.
  Watermark (case name + date) as an optional toggle, drawn as pixels (bitmap font
  from M2-13) at the bottom-left.
- **Acceptance criteria / tests:** CPU tests: capture pipeline from a rendered
  texture requires wgpu — gate the automated capture test behind `test-wgpu`;
  untested-by-default parts covered by a manual smoke checklist. `use_in_report`:
  file written, report regenerated, manifest updated (integration test with
  fixture results, no wgpu needed).
- **Out of scope:** Batch rendering all steps (v2), video export.

---

### M4-26 — `fema gui` subcommand
- **Milestone / Crate:** M4 / fema-cli
- **Depends on:** M4-01, M1-30
- **Size:** S
- **Goal:** `fema gui [case.toml]` launches the GUI (spec §10).
- **Context:** The CLI binary links fema-gui behind the default cargo feature `gui`
  (README layout decision; allows headless builds `--no-default-features`). With a
  case argument: open it at startup (load errors → dialog, not crash). Without:
  start with an empty document + welcome hint. Also `fema gui --new` opens an
  empty document explicitly.
- **Files to create / modify:** `crates/fema-cli/src/commands/gui.rs`, `crates/fema-cli/src/cli.rs`, `Cargo.toml` (feature).
- **Interface:** clap subcommand per spec §10; calls `fema_gui::run_with(optional_case)`.
- **Implementation notes:** GUI failures (no display on headless servers) → clean
  error message suggesting `fema run` instead (exit 1). Keep the CLI dependency on
  the GUI light: only the entry function.
- **Acceptance criteria / tests:** `fema gui --help` works (assert_cmd, no display
  needed); `--no-default-features` build succeeds (CI check additively in the M1-36
  workflow — note it); with a broken case path and no display → exit 1 with the
  parse error. Full launch test is manual.
- **Out of scope:** Embedding the GUI in a web view, remote sessions.
