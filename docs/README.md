# FEMA — Implementation Plan (index)

FEMA is a Linux 3D analysis tool for personal engineering use, written in Rust: **linear
structural** (static + modal) and **thermal** (steady + transient) analysis with an
in-house quadratic-tetrahedron (Tet10) FEM solver (`faer` + `rayon`), plus **CFD** through a
wrapped OpenFOAM. Geometry comes in as STEP/STL through Gmsh. You drive it with TOML case
files from a CLI (`fema run|mesh|check|report|materials|gui`) or from an `egui`/`wgpu`
desktop GUI, and it writes VTK output plus HTML/PDF (Typst) reports. Results are checked
against analytical benchmarks and cross-checked with CalculiX and Elmer.

This plan splits the project into **147 small tasks** in 6 milestones. Each task is
written so that a coding agent that has never seen `spec.md` can complete it.

## Files

| File | Contents |
|---|---|
| `README.md` | This index: layout, conventions, decisions, task table, waves |
| `contracts.md` | Binding shared Rust interfaces (§1–§17). Tasks refer to it as "contracts §N" |
| `M0-foundation.md` | Workspace, core types, case schema, test kit, results store (17 tasks) |
| `M1-structural-core.md` | FEM core, linear static, Gmsh import/meshing, VTK, CLI, structural benchmarks (36) |
| `M2-structural-complete.md` | Modal, orthotropic, remote loads, material library, reports, CalculiX (25) |
| `M3-thermal.md` | Steady/transient conduction, convection, radiation, benchmarks, Elmer (21) |
| `M4-gui.md` | Desktop GUI (26) |
| `M5-cfd.md` | OpenFOAM backend, CFD benchmarks (22) |
| `dependency-graph.md` | Full task-level Mermaid graph |
| `how-to-use.md` | End-user guide: case files, CLI, GUI, materials, results and reports |

## How to use this plan (instructions for the orchestrating agent)

1. Keep a status list of task IDs (todo / in-progress / done). A task is **ready** when
   every ID in its `Depends on` is done (merged into the working tree, `cargo test` green).
2. Pick ready tasks. Prefer the lowest wave number and tasks on the critical path
   (M0 → M1-04/05/06/07 → M1-15 → M1-28/29 → M1-31). Tasks in the same wave can run in
   parallel. **Don't run two tasks at the same time if they edit the same file** (the
   `Files` list of each task tells you). Shared files like `lib.rs` re-exports or
   `Cargo.toml` features can conflict a little; merge those by hand.
3. Give the sub-agent: (a) the full task section from the milestone file, (b)
   `contracts.md`, (c) the "Conventions" section of this README. That's all it needs.
   It must not read `spec.md`.
4. When the agent is done, check the task's acceptance criteria:
   `cargo fmt --check`, `cargo clippy -p <crate> --all-targets -- -D warnings`,
   `cargo test -p <crate>`, plus any listed feature-gated tests if the tool is installed.
5. If an agent finds a real contract problem, it should add things *additively* and
   write it down in its final message. Update `contracts.md` before you dispatch any
   dependent task.

## Workspace layout

```
fema/
├── Cargo.toml                # [workspace], [workspace.package], [workspace.dependencies], [workspace.lints]
├── rust-toolchain.toml       # channel = "stable", components = ["rustfmt","clippy"]
├── rustfmt.toml, clippy.toml, .gitignore, deny.toml (optional)
├── .github/workflows/ci.yml
├── crates/
│   ├── fema-core/            # mesh model, materials, case schema, groups, progress, tools, process
│   ├── fema-geometry/        # MSH 4.1 parse/write, gmsh import scripts/runner, STL checks, GeometryModel
│   ├── fema-mesh/            # gmsh Tet10 meshing (size controls), MSH→Mesh, quality report
│   ├── fema-fem/             # quadrature, shape fns, isoparametric map, DofMap, assembly, solvers, Lanczos
│   ├── fema-structural/      # elasticity, stiffness/mass, supports, loads, RBE2/RBE3, static, modal, recovery
│   ├── fema-thermal/         # conduction, capacity, convection, radiation, steady/transient, flux, heat flow
│   ├── fema-post/            # result types, names, store, derived (vM, principal, SF), VTU/VTK IO, viz, locate, streamlines
│   ├── fema-cfd/             # OpenFOAM dicts, case gen, runner, log parsers, result import
│   ├── fema-report/          # report model, software rasterizer, HTML (minijinja), PDF (typst)
│   ├── fema-pipeline/        # orchestration shared by CLI and GUI (EXTRA crate, decision D7)
│   ├── fema-cli/             # `fema` binary
│   ├── fema-gui/             # desktop app (lib + `fema-gui` bin)
│   ├── fema-testkit/         # dev-only: structured meshers, assertions, analytic solutions (EXTRA, D7)
│   └── fema-validation/      # benchmarks & cross-checks as integration tests (EXTRA, D7)
```

### Module stubs (created empty by M0-01 so parallel tasks only fill in their own files)

| crate | `src/` files |
|---|---|
| fema-core | `lib.rs, error.rs, ids.rs, constants.rs, math.rs, mesh.rs, topology.rs, material/{mod.rs,record.rs,library.rs,builtin_materials.toml}, case/{mod.rs,schema.rs,cfd.rs,validate.rs,write.rs}, groups.rs, assign.rs, fem_input.rs, progress.rs, tools.rs, config.rs, process.rs` |
| fema-geometry | `lib.rs, error.rs, msh/{mod.rs,parse.rs,write.rs}, gmsh.rs, stl.rs, model.rs` |
| fema-mesh | `lib.rs, error.rs, script.rs, mesher.rs, convert.rs, quality.rs` |
| fema-fem | `lib.rs, error.rs, quadrature.rs, shape/{mod.rs,tet10.rs,tri6.rs}, geometry.rs, dofmap.rs, pattern.rs, assembly.rs, solver.rs, integrate.rs, eigen.rs` |
| fema-structural | `lib.rs, error.rs, constitutive.rs, bmatrix.rs, stiffness.rs, mass.rs, supports.rs, loads.rs, rbe3.rs, rbe2.rs, model.rs, static_solve.rs, recovery.rs, reactions.rs, modal.rs, participation.rs, results.rs` |
| fema-thermal | `lib.rs, error.rs, conductivity.rs, capacity.rs, bcs.rs, convection.rs, radiation.rs, model.rs, steady.rs, transient.rs, flux.rs, heat_flow.rs, results.rs` |
| fema-post | `lib.rs, error.rs, results.rs, names.rs, summary.rs, store.rs, derived.rs, vtu.rs, vtk_legacy.rs, locate.rs, streamlines.rs, viz/{mod.rs,colormap.rs,skin.rs,slice.rs}` |
| fema-cfd | `lib.rs, error.rs, foam_dict.rs, env.rs, plan.rs, stl_export.rs, block_mesh.rs, snappy.rs, check_mesh.rs, properties.rs, turbulence.rs, fields.rs, system.rs, log_parser.rs, post_dat.rs, case_writer.rs, run.rs, results.rs, compressible.rs` |
| fema-report | `lib.rs, error.rs, model.rs, raster.rs, html.rs, pdf.rs, templates/{report.html.j2,report.typ.j2}` |
| fema-pipeline | `lib.rs, error.rs, options.rs, stages.rs, mesh_stage.rs, structural.rs, thermal.rs, cfd.rs, report_stage.rs, check.rs, logging.rs` |
| fema-cli | `main.rs, cli.rs, printer.rs, commands/{mod.rs,check.rs,mesh.rs,run.rs,report.rs,materials.rs,gui.rs}` |
| fema-gui | `lib.rs, main.rs, app.rs, state.rs, camera.rs, render/{mod.rs,renderer.rs,mesh.wgsl,lines.wgsl}, scene.rs, picking.rs, viewcube.rs, section.rs, jobs.rs, results_view.rs, glyphs.rs, streamlines_view.rs, plots.rs, export.rs, panels/{mod.rs,tree.rs,groups.rs,materials.rs,bcs_loads.rs,mesh.rs,analysis.rs,log.rs,validation.rs,results.rs,cfd.rs}` |
| fema-testkit | `lib.rs, box_mesh.rs, annulus_mesh.rs, assert.rs, convergence.rs, tools.rs, analytic.rs, cases.rs` |
| fema-validation | `src/lib.rs, src/calculix.rs, src/elmer.rs, tests/*.rs` |

### Internal crate dependency graph

```mermaid
flowchart BT
  core[fema-core]
  fem[fema-fem] --> core
  post[fema-post] --> core & fem
  geometry[fema-geometry] --> core
  mesh[fema-mesh] --> core & geometry & fem & post
  structural[fema-structural] --> core & fem & mesh & post
  thermal[fema-thermal] --> core & fem & post & structural
  cfd[fema-cfd] --> core & geometry & post
  report[fema-report] --> core & post
  pipeline[fema-pipeline] --> core & geometry & mesh & structural & thermal & cfd & post & report
  gui[fema-gui] --> pipeline & post & geometry & core & mesh & cfd
  cli[fema-cli] --> pipeline & core & gui & post & geometry
  testkit[fema-testkit] --> core
  validation[fema-validation] --> testkit & core & geometry & mesh & structural & thermal & cfd & pipeline & post
```
(Kept in sync with the `Cargo.toml`s — regenerate it from `cargo metadata` when a
crate gains or loses a dependency. `fema-testkit` is additionally a
**dev**-dependency of every crate with tests. `fema-cli → fema-gui` is behind
the default cargo feature `gui`; `fema-cli → fema-post` is for CLI
summary/quality-report printing of `Summary`/`MeshQualityReport`.
`fema-mesh → fema-post` exists because `MeshQualityReport` lives in
`fema_post::summary` (its type home, contracts §12), and
`fema-structural → fema-mesh` feeds element quality into
`static_result_set`. `fema-report` used to declare `fema-mesh` and
`fema-cli` used to declare `fema-cfd`; both were unused and removed.)

### Recommended external crates (pin these in `[workspace.dependencies]`)

| crate | version | used by | notes |
|---|---|---|---|
| serde (+derive) | 1 | all | |
| toml | 1.1 | core | `toml::from_str`, `toml::to_string_pretty` |
| serde_json | 1 | core, post, report | manifest / summary / geometry cache |
| thiserror | 2 | libs | |
| anyhow | 1 | cli, gui, pipeline(internal), tests | |
| tracing / tracing-subscriber | 0.1 / 0.3 (`env-filter`, `fmt`) | all / binaries | |
| strsim | 0.11 | core | "did you mean" |
| dirs | 6 | core | config dir |
| which | 8 | core | tool detection |
| nix | 0.31 (`signal`, `process`) | core | kill process groups |
| faer | 0.24 (`rayon` feature) | fem | sparse LLT/LU, dense eigen. **Check docs.rs for 0.24 APIs. Don't rely on memory of older versions.** |
| rayon | 1.12 | fem, structural, thermal | |
| nalgebra | 0.35 | fem, structural, thermal | fixed-size element matrices |
| stl_io | 0.11 | geometry, cfd | |
| regex | 1 | cfd, mesh (log parsing) | |
| libm | 0.2 | testkit | `erf` |
| minijinja | 2 | report | HTML + Typst source templating |
| typst-as-lib | 0.17 (features `typst-kit-fonts`, `typst-kit-embed-fonts`) | report | pins typst 0.15 |
| typst-pdf | 0.15 | report | `typst_pdf::pdf(&doc, &PdfOptions::default())` |
| png | 0.18 | report, gui | PNG encode |
| base64 | 0.22 | post (VTU), report (HTML images) | |
| chrono | 0.4 (`serde`) | post, report | timestamps |
| clap | 4.6 (`derive`) | cli | |
| ctrlc | 3 | cli | Ctrl-C → CancelToken |
| console / indicatif | 0.16 / 0.18 | cli | progress printing |
| eframe / egui / egui_extras / egui_plot | 0.37 (eframe features `wgpu`, `persistence` off) | gui | use `egui_wgpu::wgpu` re-export, don't add your own `wgpu` dependency (decision D16) |
| glam | 0.34 (`bytemuck`) | gui | f32 camera math |
| bytemuck | 1 (`derive`) | gui | vertex buffers |
| rfd | 0.17 | gui | file dialogs |
| crossbeam-channel | 0.5 | gui | job events (or std mpsc) |
| approx | 0.5 | dev | `assert_relative_eq!` |
| tempfile | 3 | dev | |
| insta | 1 | dev | snapshot tests for generated dictionaries/scripts |
| assert_cmd / predicates | 2 / 3 | dev (cli) | |

## Conventions (every task must follow these)

**Language & tooling**
- Rust **edition 2024**. `rust-version` in `[workspace.package]` = the highest MSRV among
  eframe 0.37 / faer 0.24 at scaffold time (at least 1.85).
- `cargo fmt` clean. `cargo clippy --all-targets -- -D warnings` clean. Workspace lints:
  `unsafe_code = "forbid"` (exceptions only in fema-fem's atomic-add helper if needed, with
  `#[allow]` + comment), `missing_docs = "warn"` on public items of library crates.
- No `unwrap()`/`expect()` on user-controlled data in library code. `expect("reason")` is
  OK only for internal invariants.

**Errors & logging**
- Libraries use one `thiserror` error enum per crate (contracts §17). Binaries (`fema-cli`,
  `fema-gui`) use `anyhow`.
- Errors must say *what* is wrong and *where* (case path like `load[2].group`, file
  path, entity tag), plus a hint when you can (e.g. "did you mean …").
- Logging goes through `tracing` (`debug!` for internals, `info!` for stage milestones,
  `warn!` for user-relevant problems). No `println!` in libraries. User-visible progress
  goes through `RunContext` (contracts §6), not tracing.
- Binaries set up `tracing_subscriber` with env filter `FEMA_LOG` (default `info`). The
  pipeline adds a file layer writing `<results>/logs/fema.log`. Exception: `fema-cli`
  deliberately defaults to `warn` — its `ConsolePrinter` already prints stage milestones,
  so `info` would duplicate every line.

**Numerics & units**
- SI everywhere (m, kg, s, N, Pa, K, W). `f64` for all physics; `f32` only in GUI rendering.
- Unit comments on public fields/args: `/// Young's modulus [Pa]`.
- Voigt order `[xx, yy, zz, xy, yz, xz]`. Engineering shear in B·u. Tensor shear in stored `strain`.
- Tet10/Tri6 ordering exactly as in contracts §2.1.
- Global DOF numbering: structural `3*node + comp`, thermal `node`.

**Code organization**
- Module files as listed in "Module stubs". A task fills in its own files and adds
  `pub use` lines to its crate's `lib.rs`. Don't move or rename other modules.
- Public API names exactly as in `contracts.md`. Private helpers are free-form.
- Naming: `snake_case` functions/modules, `CamelCase` types, constants `SCREAMING_CASE`.
  Physics symbols may be kept as-is in local variables (`e`, `nu`, `d`, `ke`).
- Parallelism: `rayon` only. Never create global thread pools inside libraries. The
  pipeline installs a local pool sized by `[solver] threads`.

**Testing**
- Unit tests in-module (`#[cfg(test)] mod tests`). Cross-module tests go in `crates/<crate>/tests/`.
  Benchmarks and cross-checks go in `crates/fema-validation/tests/`.
- Floats: `approx::assert_relative_eq!(a, b, max_relative = …)` / `epsilon = …`. Every
  numeric test states its tolerance and why.
- Fixtures: `crates/<crate>/tests/fixtures/`. Hand-written small MSH 4.1 files, recorded
  (or hand-written per documented format) OpenFOAM logs/dicts, CalculiX `.dat`, Elmer
  output. Generated text (gmsh `.geo`, OpenFOAM dicts) uses `insta` snapshots.
- **External binaries.** Tests that need gmsh / OpenFOAM / CalculiX / Elmer sit behind cargo
  features declared on the crate that owns the test: `test-gmsh`, `test-openfoam`,
  `test-calculix`, `test-elmer`. Mark them like this:
  ```rust
  #[test]
  #[cfg_attr(not(feature = "test-gmsh"), ignore = "requires gmsh: enable feature test-gmsh")]
  fn meshes_a_box() { let gmsh = fema_testkit::require_tool(Tool::Gmsh); /* panics with clear msg if missing */ }
  ```
  If the feature is on and the tool is missing, the test **fails**. It doesn't skip silently.
- **No-tool path.** Every analysis can run without gmsh. `fema-testkit` builds Tet10 meshes
  in pure Rust, and the pipeline accepts a pre-meshed `.msh` as `[geometry] file`
  (decision D8). Use those in unit and integration tests.
- Heavy benchmark tests run in release mode in CI (`cargo test --release -p fema-validation`).
  Debug-mode test runtime for any single non-validation test should stay under ~5 s.

**Subprocesses**
- Always launch external programs through `fema_core::process::run_streaming` (contracts
  §7). That gives you streaming logs, cancellation and log files. OpenFOAM commands run
  as `bash -c "source <bashrc> && <cmd>"` via `bash_with_env`.
- Never hard-code tool paths. Use `RunContext::tools` (`ToolPaths`).

## Decisions & risks (recommended choices; tasks already assume them)

| # | Topic | Decision / mitigation |
|---|---|---|
| D1 | **Gmsh integration** | **Subprocess + generated `.geo` scripts + our own MSH 4.1 ASCII parser.** No maintained Gmsh Rust bindings exist (`gmsh-sys`/`rgmsh` were abandoned in 2019, newer ones are immature). FFI to `libgmsh` would add build and link pain. Pitfalls handled in tasks: `Geometry.OCCTargetUnit = "M"` (OCC defaults to mm), `-save_all`, error detection by scanning output for `Error   :` lines, plus a non-zero exit. |
| D2 | **faer API surface** | faer 0.24 has sparse Cholesky (`SparseColMatRef::sp_cholesky(Side::Lower)`, AMD ordering built in), `sp_lu()`, `SymbolicLlt::try_new` + `Llt::try_new_with_symbolic` (reuse symbolic for repeated numeric factorizations), and dense `self_adjoint_eigen`. There is **no sparse eigensolver**, so we write shift-invert Lanczos ourselves (M2-02). Risk: faer API churn between minor versions. Pin `faer = "0.24"`, and agents must check docs.rs. |
| D3 | **Mass-matrix quadrature** | The spec says 4-point Gauss for stiffness *and* mass. A 4-point rule makes the Tet10 consistent mass matrix rank-deficient (rank ≤ 4 per component, 10 nodes), which breaks M-orthogonal Lanczos. **Stiffness/conductivity use 4-point. Mass/capacity use a 14-point degree-5 rule.** This is a deliberate deviation from the spec. |
| D4 | **Modal shift** | Default σ = −(2π·1 Hz)² < 0. Then K − σM is SPD even for free-free models, so Cholesky works. Retry with σ×100, then fall back to LU. A user `shift_hz` gives modes near that frequency. |
| D5 | **PDF via Typst** | **Typst as a library**: `typst-as-lib` 0.17 + `typst-pdf` 0.15 with embedded fonts (`typst-kit-embed-fonts`), so there's no runtime dependency. Lives behind cargo feature `pdf` (default on) to keep compile times manageable. Risk: Typst API churn. `typst-as-lib` absorbs most of it. Fallback if integration breaks: write `.typ` + images and run the `typst` CLI (same template). |
| D6 | **Report images** | A **CPU software rasterizer** in `fema-report` renders result images with the same colormaps and camera conventions as the GUI. It's deterministic and works headless, so CLI and CI get images. The GUI can also export viewport captures (M4-25). This is our reading of "images rendered from the viewport". |
| D7 | **Extra crates** | `fema-pipeline` (orchestration shared by CLI and GUI; it avoids a CLI↔GUI dependency cycle because `fema gui` links the GUI). `fema-testkit` and `fema-validation` (dev/test only, `publish = false`). |
| D8 | **Pre-meshed input** | `[geometry] file = "x.msh"` (Gmsh MSH 4.1 with Tet10) skips Gmsh. This allows end-to-end tests without Gmsh, and users can bring their own meshes. |
| D9 | **Remote loads** | RBE3/distributing becomes an equivalent *linear traction*, integrated with Tri6 shape functions. **Form (corrected wave 8):** with patch area `A`, centroid `s`, polar tensor `J` about `s` (surface metric), and `M = M_c + (c−s)×F`, the traction is `t(x) = F/A + (J⁻¹M)×(x−s)`. This reproduces `∫t dA = F` and `∫(x−c)×t dA = M_c` **exactly for every remote point c**; the originally sketched `t = F/A + (J_c⁻¹M_c)×(x−c)` does not equilibrate the force when `c ≠ s` — see `fema-structural::rbe3` module docs (authoritative). Corner loads are zero under Tri6. RBE2/rigid uses master–slave elimination inside the `DofMap` (`Linear` DOFs plus 6 virtual DOFs), so K stays SPD and Cholesky still works. No Lagrange multipliers, no penalty. |
| D10 | **OpenFOAM flavour** | Target **ESI/OpenCFD openfoam.com v2312+**. The spec names `simpleFoam/pimpleFoam/rhoSimpleFoam/rhoPimpleFoam` and `foamToVTK -legacy`, and Foundation v11+ replaced those with `foamRun`. The environment comes from sourcing `etc/bashrc` (path auto-detected or configured). Foundation versions are out of scope for v1. |
| D11 | **CFD geometry limits** | Internal flow needs a *closed* cavity: inlets and outlets must be modelled as faces of the part. External flow must point along a principal axis (±x/±y/±z) in v1. Validation errors explain both. Snappy runs serially in v1; only the solver runs in parallel. |
| D12 | **STL units** | STL has no units, so there's an optional `[geometry] stl_scale` (e.g. 0.001 for mm). Everything is still SI internally. STEP gets converted to metres by Gmsh/OCC. |
| D13 | **Result storage** | `manifest.json` + `summary.json` + raw little-endian arrays (no extra serialization crate, trivial to read). VTU (XML, base64 binary) for ParaView. |
| D14 | **Direct-solver memory** | Big 3D meshes can make sparse Cholesky memory-hungry (fill-in). Before any direct factorization we compute the symbolic fill count `nnz(L)` with AMD ordering **without materialising `L`** and compare the estimated peak (numeric values + symbolic structure + workspace, 15 % margin) against `[solver] max_memory_mb` or 70 % of `MemAvailable`. `[solver] method = "auto"` (default) uses direct Cholesky when it fits and otherwise falls back to Jacobi-preconditioned CG (`"pcg"`); `"direct"` refuses with a `MemoryBudget` error, `"pcg"` always iterates. PCG controls: `pcg_tolerance` (default 1e-8), `pcg_max_iterations` (default 5000). Modal shift-invert still requires a factorization, so it uses the same budget guard but has no PCG path. The GUI runs pipeline jobs in an isolated child process/systemd user scope with `MemoryMax`/`MemorySwapMax=0`, so an OOM kill cannot take down the GUI or its terminal multiplexer. |
| D15 | **Stress smoothing** | Gauss-point stresses get extrapolated to corners (4×4 matrix), mid-nodes get the average of their edge corners, then everything is averaged at nodes. Safety factor uses averaged von Mises. The unaveraged Gauss peak is reported too. |
| D16 | **GUI rendering** | Render the 3D scene into an **offscreen wgpu texture (colour + depth, 4× MSAA resolved)** and show it as an egui image. That gives a depth buffer, easy screenshots, and no dependency on egui's render pass. Always use eframe's re-exported `wgpu` to avoid version mismatch (eframe 0.37 ↔ wgpu 30). Picking uses a CPU BVH ray cast, not a GPU ID buffer. |
| D17 | **Implicit group `all`** | `all` = every volume. Materials with no `groups` apply to `all`. The spec examples reference groups (`body`, `fins`) that aren't defined there; those count as user errors with good diagnostics. |
| D18 | **External-tool CI** | gmsh via apt (`gmsh`). CalculiX via apt (`calculix-ccx`). Elmer via the `elmerfem/elmerfem` Docker image or the Ubuntu PPA. OpenFOAM via the `opencfd/openfoam-default` Docker image. Each is a separate CI job that enables its `test-*` feature. Risk: CI time. Heavy jobs run nightly / on demand. |
| D19 | **Tet10 curved elements** | Gmsh's curved high-order nodes can produce negative Jacobians. The quality report counts inverted elements. The mesher sets `Mesh.HighOrderOptimize = 2` when `optimize = true`. Element routines return `FemError::NegativeJacobian` naming the element. |

## Task table (all 147 tasks)

Sizes: S ≈ 1–3 h, M ≈ 3–6 h, L ≈ 6–10 h of focused work. "Wave" = earliest parallel
batch (longest dependency chain).

| ID | Title | Milestone | Crate | Depends on | Size | Wave |
|---|---|---|---|---|---|---|
| M0-01 | Workspace scaffolding & module stubs | M0 | (workspace) | — | M | 1 |
| M0-02 | Base CI workflow | M0 | (workspace) | M0-01 | S | 2 |
| M0-03 | Core primitives: errors, ids, constants, vec3 math | M0 | fema-core | M0-01 | S | 2 |
| M0-04 | Mesh data model & Tet10/Tri6 topology | M0 | fema-core | M0-03 | M | 3 |
| M0-05 | Material types, records & library container | M0 | fema-core | M0-03 | M | 3 |
| M0-06 | Case file schema (serde types + parse) | M0 | fema-core | M0-05 | L | 4 |
| M0-07 | Case semantic validation | M0 | fema-core | M0-06 | M | 5 |
| M0-08 | Case TOML writer & round-trip | M0 | fema-core | M0-06 | S | 5 |
| M0-09 | Progress, cancellation & RunContext | M0 | fema-core | M0-03 | S | 3 |
| M0-10 | External tool locator & FEMA config | M0 | fema-core | M0-03 | S | 3 |
| M0-11 | Streaming subprocess runner | M0 | fema-core | M0-09 | M | 4 |
| M0-12 | Testkit: structured box Tet10 mesher | M0 | fema-testkit | M0-04 | M | 4 |
| M0-13 | Testkit: annular-sector Tet10 mesher | M0 | fema-testkit | M0-04 | M | 4 |
| M0-14 | Testkit: assertions, convergence, tool gating, analytics | M0 | fema-testkit | M0-01, M0-06 | S | 5 |
| M0-15 | Result types & results-directory store | M0 | fema-post | M0-04, M0-06 | M | 5 |
| M0-16 | Group resolution on meshes | M0 | fema-core | M0-04, M0-06 | S | 5 |
| M0-17 | Material resolution per element | M0 | fema-core | M0-05, M0-06, M0-16 | S | 6 |
| M1-01 | Quadrature rules (tet/tri) | M1 | fema-fem | M0-01 | S | 2 |
| M1-02 | Tet10 shape functions | M1 | fema-fem | M0-04 | S | 4 |
| M1-03 | Tri6 shape functions & surface geometry | M1 | fema-fem | M0-04 | S | 4 |
| M1-04 | Tet10 isoparametric geometry (Jacobian, gradients) | M1 | fema-fem | M1-01, M1-02 | S | 5 |
| M1-05 | Constraint-aware DofMap | M1 | fema-fem | M0-03 | M | 3 |
| M1-06 | Sparsity pattern builder | M1 | fema-fem | M1-05 | M | 4 |
| M1-07 | Parallel numeric assembly | M1 | fema-fem | M1-06 | M | 5 |
| M1-08 | Sparse linear solver wrapper (faer) | M1 | fema-fem | M0-03 | S | 3 |
| M1-09 | Surface & volume integration utilities | M1 | fema-fem | M1-01, M1-03, M1-04 | M | 6 |
| M1-10 | Isotropic elasticity matrix & Voigt helpers | M1 | fema-structural | M0-05 | S | 4 |
| M1-11 | Tet10 strain-displacement B matrix | M1 | fema-structural | M1-04 | S | 6 |
| M1-12 | Tet10 element stiffness | M1 | fema-structural | M1-10, M1-11 | S | 7 |
| M1-13 | Structural supports → DofMap | M1 | fema-structural | M1-05, M0-16 | S | 6 |
| M1-14 | Structural loads: force, pressure, gravity | M1 | fema-structural | M1-09, M0-16, M0-17 | M | 7 |
| M1-15 | Linear static solve driver | M1 | fema-structural | M1-07, M1-08, M1-12, M1-13, M1-14 | M | 8 |
| M1-16 | Stress/strain recovery to nodes | M1 | fema-structural | M1-10, M1-11, M1-18 | M | 7 |
| M1-17 | Reaction forces & moments | M1 | fema-structural | M1-15 | S | 9 |
| M1-18 | Derived stress quantities (von Mises, principal, SF) | M1 | fema-post | M0-03 | S | 3 |
| M1-19 | VTU writer | M1 | fema-post | M0-15 | M | 6 |
| M1-20 | Gmsh MSH 4.1 ASCII parser | M1 | fema-geometry | M0-03 | M | 3 |
| M1-21 | Gmsh import scripts & runner (STEP/STL) | M1 | fema-geometry | M0-10, M0-11, M1-22 | M | 5 |
| M1-22 | STL reading, scaling & watertight check | M1 | fema-geometry | M0-03 | S | 3 |
| M1-23 | GeometryModel from surface mesh | M1 | fema-geometry | M1-20, M1-21 | M | 6 |
| M1-24 | Mesh .geo generation with size controls | M1 | fema-mesh | M0-06, M1-21 | S | 6 |
| M1-25 | Gmsh Tet10 meshing & MSH→Mesh conversion | M1 | fema-mesh | M1-20, M1-24 | M | 7 |
| M1-26 | Mesh quality metrics & report | M1 | fema-mesh | M1-04 | S | 6 |
| M1-27 | Structural static results packaging | M1 | fema-structural | M1-15, M1-16, M1-17, M1-18, M0-15 | S | 10 |
| M1-28 | Pipeline skeleton & mesh stage | M1 | fema-pipeline | M0-07, M0-11, M0-15, M1-23, M1-25, M1-26 | M | 8 |
| M1-29 | Pipeline structural static stage + VTK output | M1 | fema-pipeline | M1-28, M1-27, M1-19 | M | 11 |
| M1-30 | CLI skeleton, progress printer & `fema check` | M1 | fema-cli | M0-07, M0-09, M0-10 | M | 6 |
| M1-31 | CLI `fema mesh` and `fema run` | M1 | fema-cli | M1-30, M1-29 | S | 12 |
| M1-32 | Benchmark: cantilever static (+convergence) | M1 | fema-validation | M1-15, M1-16, M1-18, M0-12, M0-14 | M | 9 |
| M1-33 | Benchmark: Lamé thick cylinder (+convergence) | M1 | fema-validation | M1-15, M1-16, M1-18, M0-13, M0-14 | M | 9 |
| M1-34 | Benchmark: plate with hole Kt (gmsh) | M1 | fema-validation | M1-25, M1-15, M1-16, M1-18, M0-14 | M | 9 |
| M1-35 | End-to-end CLI tests with gmsh (STEP & STL) | M1 | fema-cli | M1-31 | S | 13 |
| M1-36 | CI: gmsh job & release-mode validation job | M1 | (workspace) | M0-02, M1-35 | S | 14 |
| M2-01 | Consistent mass matrix (Tet10) | M2 | fema-structural | M1-04, M1-07 | S | 6 |
| M2-02 | Shift-invert Lanczos generalized eigensolver | M2 | fema-fem | M1-08 | L | 4 |
| M2-03 | Modal analysis driver | M2 | fema-structural | M2-01, M2-02, M1-15 | M | 9 |
| M2-04 | Effective mass participation | M2 | fema-structural | M2-03 | S | 10 |
| M2-05 | Modal results packaging & VTU | M2 | fema-structural | M2-04, M1-27, M1-19 | S | 11 |
| M2-06 | Orthotropic elasticity & rotation | M2 | fema-structural | M1-10 | S | 5 |
| M2-07 | Per-element material orientation plumbing | M2 | fema-structural | M2-06, M1-15 | S | 9 |
| M2-08 | Remote load: distributing (RBE3-style) | M2 | fema-structural | M1-14 | S | 8 |
| M2-09 | Remote load: rigid (RBE2-style) coupling | M2 | fema-structural | M1-15 | M | 9 |
| M2-10 | Built-in material library | M2 | fema-core | M0-05 | S | 4 |
| M2-11 | User materials file & `fema materials` | M2 | fema-cli | M2-10, M1-30 | S | 7 |
| M2-12 | Viz basics: colormap & skin extraction | M2 | fema-post | M0-04 | S | 4 |
| M2-13 | Software rasterizer for report images | M2 | fema-report | M2-12 | M | 5 |
| M2-14 | Report data model | M2 | fema-report | M0-15 | M | 6 |
| M2-15 | HTML report | M2 | fema-report | M2-13, M2-14 | M | 7 |
| M2-16 | PDF report via Typst | M2 | fema-report | M2-13, M2-14 | M | 7 |
| M2-17 | Report stage + `fema report` | M2 | fema-pipeline | M2-15, M2-16, M1-31 | S | 13 |
| M2-18 | Pipeline: modal, orthotropic & remote loads | M2 | fema-pipeline | M2-05, M2-07, M2-08, M2-09, M1-29 | S | 12 |
| M2-19 | CalculiX .inp exporter | M2 | fema-validation | M0-16, M1-14 | M | 8 |
| M2-20 | CalculiX runner & .dat parser | M2 | fema-validation | M0-11, M2-19 | S | 9 |
| M2-21 | CalculiX cross-check tests | M2 | fema-validation | M2-20, M2-03, M0-12, M0-13 | M | 10 |
| M2-22 | Benchmark: modal cantilever & SS plate | M2 | fema-validation | M2-04, M0-12, M0-14 | M | 11 |
| M2-23 | Benchmark: remote moment on cantilever | M2 | fema-validation | M2-08, M2-09, M0-12, M0-14 | S | 10 |
| M2-24 | Benchmark: rotated orthotropic bar | M2 | fema-validation | M2-07, M0-12, M0-14 | S | 10 |
| M2-25 | CI: CalculiX job | M2 | (workspace) | M2-21, M1-36 | S | 15 |
| M3-01 | Thermal conductivity element matrix | M3 | fema-thermal | M1-04, M0-05 | S | 6 |
| M3-02 | Thermal capacity matrix | M3 | fema-thermal | M1-04 | S | 6 |
| M3-03 | Thermal Dirichlet & source/flux loads | M3 | fema-thermal | M1-05, M1-09, M0-16, M0-17 | S | 7 |
| M3-04 | Convection face matrix & load | M3 | fema-thermal | M1-03, M1-01 | S | 5 |
| M3-05 | Radiation residual & tangent | M3 | fema-thermal | M1-03, M1-01 | S | 5 |
| M3-06 | Steady-state thermal solver (linear + Newton) | M3 | fema-thermal | M3-01, M3-03, M3-04, M3-05, M1-07, M1-08 | M | 8 |
| M3-07 | Transient θ-scheme solver (BE/CN) | M3 | fema-thermal | M3-06, M3-02 | M | 9 |
| M3-08 | Heat flux recovery | M3 | fema-thermal | M3-01 | S | 7 |
| M3-09 | Boundary heat flow per group | M3 | fema-thermal | M3-06 | M | 9 |
| M3-10 | Point locator & probe interpolation | M3 | fema-post | M1-02 | M | 5 |
| M3-11 | Thermal results packaging & time series VTU | M3 | fema-thermal | M3-07, M3-08, M3-09, M3-10, M1-19 | S | 10 |
| M3-12 | Pipeline thermal stages + report section | M3 | fema-pipeline | M3-11, M1-29, M2-17 | S | 14 |
| M3-13 | Benchmark: 1D slab conduction | M3 | fema-validation | M3-06, M3-09, M0-12, M0-14 | S | 10 |
| M3-14 | Benchmark: pin fin with convection | M3 | fema-validation | M3-06, M3-09, M3-10, M0-12, M0-14 | S | 10 |
| M3-15 | Benchmark: lumped-capacitance cooling | M3 | fema-validation | M3-07, M3-10, M0-12, M0-14 | S | 10 |
| M3-16 | Benchmark: semi-infinite solid | M3 | fema-validation | M3-07, M3-10, M0-12, M0-14 | S | 10 |
| M3-17 | Benchmark: radiating heated block | M3 | fema-validation | M3-06, M3-09, M0-12, M0-14 | S | 10 |
| M3-18 | Elmer mesh & SIF exporter | M3 | fema-validation | M0-16, M0-17 | M | 7 |
| M3-19 | Elmer runner & output parsing | M3 | fema-validation | M3-18, M0-11 | S | 8 |
| M3-20 | Elmer cross-check tests | M3 | fema-validation | M3-19, M3-07, M0-12 | M | 10 |
| M3-21 | CI: Elmer job | M3 | (workspace) | M3-20, M1-36 | S | 15 |
| M4-01 | GUI app skeleton & case open/save | M4 | fema-gui | M0-08 | M | 6 |
| M4-02 | Camera math | M4 | fema-gui | M0-01 | S | 2 |
| M4-03 | Offscreen wgpu 3D renderer | M4 | fema-gui | M4-01, M4-02 | L | 7 |
| M4-04 | Scene meshes from geometry / mesh | M4 | fema-gui | M4-03, M1-23, M2-12 | S | 8 |
| M4-05 | Face picking (BVH), hover & selection | M4 | fema-gui | M4-04 | M | 9 |
| M4-06 | View cube | M4 | fema-gui | M4-01, M4-02 | S | 7 |
| M4-07 | Plane slicing algorithm | M4 | fema-post | M2-12 | S | 5 |
| M4-08 | Section planes in viewport | M4 | fema-gui | M4-07, M4-04 | S | 9 |
| M4-09 | Mesh edges & element-quality view | M4 | fema-gui | M4-04, M1-26 | S | 9 |
| M4-10 | Model tree panel | M4 | fema-gui | M4-01 | S | 7 |
| M4-11 | Named groups panel | M4 | fema-gui | M4-05, M4-10 | S | 10 |
| M4-12 | Materials panel | M4 | fema-gui | M4-10, M2-10 | M | 8 |
| M4-13 | Boundary condition & load panels | M4 | fema-gui | M4-11 | M | 11 |
| M4-14 | Mesh settings panel & mesh run | M4 | fema-gui | M4-10, M4-16 | S | 10 |
| M4-15 | Analysis & solver settings panel | M4 | fema-gui | M4-10 | M | 8 |
| M4-16 | Background jobs, progress/log panel, cancel | M4 | fema-gui | M4-01, M1-28 | M | 9 |
| M4-17 | Results loading & field selector | M4 | fema-gui | M4-01, M0-15 | S | 7 |
| M4-18 | Contour plots with legend & range | M4 | fema-gui | M4-17, M4-04 | M | 9 |
| M4-19 | Deformed shape & mode animation | M4 | fema-gui | M4-18 | S | 10 |
| M4-20 | Vector glyph plots | M4 | fema-gui | M4-18 | S | 10 |
| M4-21 | Streamline integrator | M4 | fema-post | M0-15 | M | 6 |
| M4-22 | Streamline rendering & seeding | M4 | fema-gui | M4-21, M4-18 | S | 10 |
| M4-23 | Probe & convergence plots | M4 | fema-gui | M4-17 | S | 8 |
| M4-24 | Case round-trip & validation panel | M4 | fema-gui | M4-01, M0-07 | S | 7 |
| M4-25 | Viewport image export & report action | M4 | fema-gui | M4-18, M2-17 | S | 14 |
| M4-26 | `fema gui` subcommand | M4 | fema-cli | M4-01, M1-30 | S | 7 |
| M5-01 | OpenFOAM dictionary writer | M5 | fema-cfd | M0-03 | S | 3 |
| M5-02 | OpenFOAM environment & command runner | M5 | fema-cfd | M0-10, M0-11 | S | 5 |
| M5-03 | Surface STL export per group | M5 | fema-cfd | M1-23 | S | 7 |
| M5-04 | blockMeshDict generation | M5 | fema-cfd | M5-01, M0-06 | S | 5 |
| M5-05 | snappyHexMeshDict & surfaceFeatureExtractDict | M5 | fema-cfd | M5-01, M0-06 | M | 5 |
| M5-06 | checkMesh log parser | M5 | fema-cfd | M0-03, M0-15 | S | 6 |
| M5-07 | Fluid properties & constant/ dictionaries | M5 | fema-cfd | M5-01, M0-06 | S | 5 |
| M5-08 | Turbulence inlet quantities | M5 | fema-cfd | M0-03 | S | 3 |
| M5-09 | 0/ field files (incompressible) | M5 | fema-cfd | M5-01, M5-08, M0-06 | M | 5 |
| M5-10 | system/ dictionaries & function objects | M5 | fema-cfd | M5-01, M0-06 | M | 5 |
| M5-11 | Solver log parser | M5 | fema-cfd | M0-03 | S | 3 |
| M5-12 | postProcessing .dat parsers | M5 | fema-cfd | M0-03, M0-15 | S | 6 |
| M5-13 | Legacy VTK reader | M5 | fema-post | M0-15 | M | 6 |
| M5-14 | Case directory assembler | M5 | fema-cfd | M5-03, M5-04, M5-05, M5-07, M5-09, M5-10 | S | 8 |
| M5-15 | CFD run orchestration (mesh, solve, parallel, export) | M5 | fema-cfd | M5-14, M5-02, M5-06, M5-11 | M | 9 |
| M5-16 | CFD results import & key results | M5 | fema-cfd | M5-12, M5-13 | M | 7 |
| M5-17 | Compressible solver support | M5 | fema-cfd | M5-14 | M | 9 |
| M5-18 | Pipeline CFD stage + CLI + report section | M5 | fema-pipeline | M5-15, M5-16, M2-17, M1-29 | S | 14 |
| M5-19 | GUI CFD setup & result display | M5 | fema-gui | M5-16, M4-15, M4-18 | M | 10 |
| M5-20 | Benchmark: laminar pipe (Poiseuille) | M5 | fema-validation | M5-18 | M | 15 |
| M5-21 | Benchmark: sphere drag | M5 | fema-validation | M5-18 | M | 15 |
| M5-22 | CI: OpenFOAM job | M5 | (workspace) | M5-20, M5-21, M1-36 | S | 16 |

Totals: M0 17 · M1 36 · M2 25 · M3 21 · M4 26 · M5 22 = **147** (85 S, 59 M, 3 L).

## Parallel waves

- **Wave 1** (1): M0-01
- **Wave 2** (4): M0-02, M0-03, M1-01, M4-02
- **Wave 3** (12): M0-04, M0-05, M0-09, M0-10, M1-05, M1-08, M1-18, M1-20, M1-22, M5-01, M5-08, M5-11
- **Wave 4** (11): M0-06, M0-11, M0-12, M0-13, M1-02, M1-03, M1-06, M1-10, M2-02, M2-10, M2-12
- **Wave 5** (20): M0-07, M0-08, M0-14, M0-15, M0-16, M1-04, M1-07, M1-21, M2-06, M2-13, M3-04, M3-05, M3-10, M4-07, M5-02, M5-04, M5-05, M5-07, M5-09, M5-10
- **Wave 6** (18): M0-17, M1-09, M1-11, M1-13, M1-19, M1-23, M1-24, M1-26, M1-30, M2-01, M2-14, M3-01, M3-02, M4-01, M4-21, M5-06, M5-12, M5-13
- **Wave 7** (18): M1-12, M1-14, M1-16, M1-25, M2-11, M2-15, M2-16, M3-03, M3-08, M3-18, M4-03, M4-06, M4-10, M4-17, M4-24, M4-26, M5-03, M5-16
- **Wave 8** (11): M1-15, M1-28, M2-08, M2-19, M3-06, M3-19, M4-04, M4-12, M4-15, M4-23, M5-14
- **Wave 9** (17): M1-17, M1-32, M1-33, M1-34, M2-03, M2-07, M2-09, M2-20, M3-07, M3-09, M4-05, M4-08, M4-09, M4-16, M4-18, M5-15, M5-17
- **Wave 10** (18): M1-27, M2-04, M2-21, M2-23, M2-24, M3-11, M3-13, M3-14, M3-15, M3-16, M3-17, M3-20, M4-11, M4-14, M4-19, M4-20, M4-22, M5-19
- **Wave 11** (4): M1-29, M2-05, M2-22, M4-13
- **Wave 12** (2): M1-31, M2-18
- **Wave 13** (2): M1-35, M2-17
- **Wave 14** (4): M1-36, M3-12, M4-25, M5-18
- **Wave 15** (4): M2-25, M3-21, M5-20, M5-21
- **Wave 16** (1): M5-22

Waves are the *earliest* time a task can start. Milestone order (spec §14) is kept for
*integration and user-visible delivery*: M1's end-to-end CLI is the first milestone gate.
Leaf modules of later milestones (OpenFOAM dict writers, Lanczos, colormaps) can be built
early, because they only depend on M0 contracts and have their own fixture-based tests.

## Condensed dependency graph (key paths; full graph in `dependency-graph.md`)

```mermaid
flowchart LR
  M0_01[M0-01 scaffold] --> M0_03[M0-03 core prims]
  M0_03 --> M0_04[M0-04 Mesh] & M0_05[M0-05 Materials] & M0_09[M0-09 Progress] & M1_05[M1-05 DofMap] & M1_08[M1-08 LinSolver]
  M0_05 --> M0_06[M0-06 Case schema] --> M0_07[M0-07 Validation] & M0_16[M0-16 Groups]
  M0_09 --> M0_11[M0-11 Process]
  M0_04 --> M1_02[M1-02 Tet10 N] --> M1_04[M1-04 Iso map]
  M0_01 --> M1_01[M1-01 Quadrature] --> M1_04
  M1_05 --> M1_06[M1-06 Pattern] --> M1_07[M1-07 Assembly]
  M1_04 --> M1_11[M1-11 B] --> M1_12[M1-12 Ke]
  M1_04 --> M1_09[M1-09 Integration] --> M1_14[M1-14 Loads]
  M0_16 --> M1_13[M1-13 Supports]
  M1_07 & M1_08 & M1_12 & M1_13 & M1_14 --> M1_15[M1-15 Static solve]
  M1_15 --> M1_17[M1-17 Reactions] --> M1_27[M1-27 Packaging] --> M1_29[M1-29 Pipeline static] --> M1_31[M1-31 CLI run] --> M1_35[M1-35 E2E gmsh]
  M0_11 --> M1_21[M1-21 Gmsh import] --> M1_24[M1-24 Mesh geo] --> M1_25[M1-25 Meshing] --> M1_28[M1-28 Pipeline skeleton] --> M1_29
  M1_08 --> M2_02[M2-02 Lanczos] --> M2_03[M2-03 Modal]
  M1_15 --> M2_03 & M2_09[M2-09 RBE2]
  M2_14[M2-14 Report model] --> M2_15[M2-15 HTML] & M2_16[M2-16 PDF] --> M2_17[M2-17 Report stage]
  M1_07 --> M3_06[M3-06 Thermal steady] --> M3_07[M3-07 Transient]
  M4_01[M4-01 GUI skeleton] --> M4_03[M4-03 Renderer] --> M4_04[M4-04 Scene] --> M4_05[M4-05 Picking] & M4_18[M4-18 Contours]
  M5_01[M5-01 FoamDict] --> M5_14[M5-14 Case writer] --> M5_15[M5-15 Run] --> M5_18[M5-18 Pipeline CFD]
```
