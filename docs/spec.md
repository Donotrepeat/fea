# FEMA — Specification

**Version:** 0.1 (draft)
**Status:** Proposed

## 1. Overview

FEMA is a 3D finite element analysis tool for personal engineering use: checking parts and designs before building them. It supports four independent analysis types:

1. **Strength** — stress and safety factor
2. **Deflection** — displacement and natural frequencies
3. **Fluid / air dynamics** — internal and external flow
4. **Heat transfer** — steady and transient temperature fields

Each analysis runs **independently**; no data is passed between physics in v1.

| Aspect | Decision |
|---|---|
| Language | Rust |
| Platform | Linux |
| Interfaces | CLI (TOML case files) + desktop GUI |
| Structural / thermal solver | In-house FEM (Tet10 elements) |
| CFD solver | OpenFOAM (wrapped) |
| Meshing (FEM) | Gmsh (wrapped) |
| Meshing (CFD) | OpenFOAM `blockMesh` + `snappyHexMesh` |
| Linear algebra | `faer` (pure Rust), parallel via `rayon` |
| GUI | `eframe` / `egui` + `wgpu` |
| Units | SI only |

## 2. Goals and non-goals

### Goals

- Accurate linear structural and thermal results on quadratic tetrahedral meshes.
- Results verified against analytical solutions and cross-checked with CalculiX / Elmer.
- End-to-end workflow: import → mesh → set up → solve → visualize → report.
- CLI and GUI share the same TOML case format; anything set up in the GUI can be re-run from the CLI.
- Multi-threaded assembly and solving.

### Non-goals (v1)

- Coupled physics (thermal stress, fluid–structure interaction, conjugate heat transfer).
- Nonlinear structural analysis (plasticity, large deflection, contact).
- Buckling and fatigue analysis.
- Surface-to-surface radiation (view factors).
- 2D / axisymmetric analysis.
- GPU acceleration.
- Windows and macOS support.
- Certification-grade validation.

## 3. Architecture

Cargo workspace with the following crates:

| Crate | Responsibility |
|---|---|
| `fema-core` | Mesh data model, materials, case definition, shared types |
| `fema-geometry` | STEP / STL import via Gmsh; face IDs and named groups |
| `fema-mesh` | Gmsh wrapper producing Tet10 volume meshes with size controls |
| `fema-fem` | Element formulations, parallel assembly, sparse solvers (`faer`) |
| `fema-structural` | Linear static and modal analysis |
| `fema-thermal` | Steady / transient conduction, convection, radiation, heat sources |
| `fema-cfd` | OpenFOAM backend: case generation, meshing, execution, result import |
| `fema-post` | Derived quantities (von Mises, principal stresses, safety factor), result storage |
| `fema-report` | HTML and PDF report generation |
| `fema-cli` | `fema` command-line binary |
| `fema-gui` | Desktop application |

### External dependencies (runtime)

- **Gmsh** — geometry import and FEM meshing.
- **OpenFOAM** — CFD meshing (`blockMesh`, `snappyHexMesh`) and solving.

FEMA checks for these at startup / on first use and reports a clear error if missing.

## 4. Geometry and meshing

### 4.1 Geometry import

- **STEP**: imported through Gmsh's OpenCASCADE kernel. CAD faces are preserved as surface entities, giving stable face IDs for loads and supports.
- **STL**: imported through Gmsh; surfaces are classified and a volume is created. The STL must be closed and watertight; otherwise import fails with a descriptive error.

### 4.2 FEM meshing (Gmsh)

- Second-order tetrahedra (Tet10).
- Controls: global element size, per-face local size, curvature-based refinement.
- Mesh quality report: element count, node count, min/avg quality (e.g. scaled Jacobian), warnings for poor elements.

### 4.3 CFD meshing (OpenFOAM)

- The part geometry is exported as a triangulated surface (STL) for `snappyHexMesh`.
- `blockMesh` creates the background hex mesh:
  - **External flow**: a box domain generated around the part, with configurable upstream / downstream / lateral padding.
  - **Internal flow**: a background box enclosing the part; the fluid region is selected by a user-defined point inside the cavity (`locationInMesh`).
- `snappyHexMesh` performs castellation, snapping and boundary layer (prism) insertion.
- Controls: background cell size, surface refinement levels, refinement regions (boxes), number of boundary layers, layer expansion ratio, first layer thickness.
- `checkMesh` runs after meshing; results are summarized to the user.

### 4.4 Face selection

- **GUI**: faces are picked in the 3D viewport and saved as **named groups**.
- **CLI**: the TOML case file references faces by group name.
- Named groups are stored in the case file alongside the face IDs they contain.

## 5. Materials

### 5.1 Material models

- **Isotropic linear elastic**: Young's modulus E, Poisson's ratio ν, density ρ.
- **Orthotropic linear elastic**: E₁, E₂, E₃, G₁₂, G₂₃, G₁₃, ν₁₂, ν₂₃, ν₁₃, density ρ. Orientation defined by the global axes or a user-defined local coordinate system. Intended for 3D-printed parts (layer direction), wood and laminates.

### 5.2 Additional properties

- Yield strength (and optionally ultimate strength) for safety factor calculation.
- Thermal conductivity k (isotropic, or orthotropic k₁, k₂, k₃).
- Specific heat c_p.
- Emissivity ε.

### 5.3 Material library

- Built-in materials: structural steel, stainless steel 304, aluminium 6061-T6, aluminium 7075-T6, copper, PLA, PETG, ABS, nylon (PA12), and others.
- User-defined materials in `~/.config/fema/materials.toml`, using the same format as built-ins.
- Case files may also define materials inline.

## 6. Structural analysis

### 6.1 Analysis types

- **Linear static**: displacement, strain and stress under constant loads.
- **Modal**: first N natural frequencies and mode shapes (with or without supports).

### 6.2 Elements

- Tet10 (quadratic tetrahedron) with 4-point Gauss integration for stiffness and mass.
- Consistent mass matrix for modal analysis.

### 6.3 Boundary conditions

| Type | Description |
|---|---|
| Fixed | All translational DOFs constrained on a face, edge or vertex |
| Pinned / partial | Selected DOF components constrained (e.g. only Z) |

### 6.4 Loads

| Type | Description |
|---|---|
| Force | Total force vector distributed over a face |
| Pressure | Normal pressure on a face |
| Gravity / acceleration | Body load from a linear acceleration vector |
| Remote load / bolt load | Force **and moment** vector applied at a reference point, connected to a face through a rigid (RBE2-style) or distributing (RBE3-style) coupling |

### 6.5 Results

- Displacement (magnitude and components) with exaggerated deformed shape.
- Von Mises stress, principal stresses, stress tensor components.
- Strain (equivalent and components).
- **Safety factor** = yield strength / von Mises stress, with minimum value and location.
- Reaction forces and moments at supports.
- Modal: natural frequencies (Hz), mode shapes, effective mass participation.

### 6.6 Solvers

- Static: sparse Cholesky (`faer`).
- Modal: generalized eigenproblem K·φ = ω²·M·φ solved with shift-invert Lanczos built on `faer` factorizations.
- Element assembly parallelized with `rayon`.

## 7. Heat transfer

### 7.1 Analysis types

- **Steady-state conduction**.
- **Transient conduction**: implicit time integration (backward Euler default, Crank–Nicolson optional), fixed time step in v1.

### 7.2 Boundary conditions

| Type | Description |
|---|---|
| Fixed temperature | Prescribed temperature on a face |
| Heat flux | Prescribed flux (W/m²) on a face; zero flux (insulated) is the default |
| Convection | Heat transfer coefficient h (W/m²·K) and ambient temperature T∞ |
| Radiation to ambient | Emissivity ε and ambient temperature T_amb; nonlinear, solved with Newton iteration |

### 7.3 Heat sources

- Volumetric heat generation (W/m³) on a body.
- Surface heat generation (total W) on a face.

### 7.4 Results

- Temperature field.
- Heat flux vectors.
- Total heat flow through each boundary group.
- Transient: temperature history at probe points, field snapshots at chosen output times.

## 8. Fluid / air dynamics (OpenFOAM backend)

### 8.1 Flow regimes and solvers

| Regime | Steady | Transient |
|---|---|---|
| Incompressible | `simpleFoam` | `pimpleFoam` |
| Compressible | `rhoSimpleFoam` | `rhoPimpleFoam` |

### 8.2 Turbulence models

- Laminar
- k-ε (standard / realizable)
- k-ω SST

### 8.3 Case types

- **External flow**: flow around a part in an automatically generated domain.
- **Internal flow**: flow through the cavity of a part (pipes, ducts, enclosures).

### 8.4 Boundary conditions

- Velocity inlet (and mass flow inlet for compressible).
- Pressure outlet.
- No-slip wall (default for part surfaces).
- Slip / symmetry.
- Far field (compressible external flow).
- Inlet temperature and turbulence intensity / length scale.

### 8.5 Results

- Velocity, pressure, temperature (compressible), turbulence fields.
- Forces and moments on the part; drag and lift coefficients.
- Pressure drop between inlet and outlet groups.
- Residual and force convergence history.
- y⁺ on walls.

### 8.6 Integration

1. FEMA generates the OpenFOAM case directory (`system/`, `constant/`, `0/`) from the TOML case.
2. Runs `blockMesh`, `snappyHexMesh`, `checkMesh`, then the selected solver as subprocesses (optionally in parallel via `decomposePar` / `mpirun`).
3. Streams logs to show progress (residuals, iterations) in the CLI and GUI.
4. Imports results via `foamToVTK` for visualization and reporting.

## 9. Case file format

TOML, SI units only (m, kg, s, N, Pa, K, W). One case file per analysis.

### 9.1 Structural example

```toml
[case]
name = "bracket_static"
analysis = "structural.static"

[geometry]
file = "bracket.step"

[mesh]
size = 0.002            # m
order = 2

[[mesh.refine]]
group = "fillet"
size = 0.0005

[groups]
body = { volumes = [1] }
mount_holes = { faces = [12, 13] }
top_face = { faces = [4] }
bolt_face = { faces = [7] }

[[material]]
name = "Al6061-T6"
groups = ["body"]

[[bc]]
type = "fixed"
group = "mount_holes"

[[load]]
type = "force"
group = "top_face"
vector = [0.0, 0.0, -500.0]      # N

[[load]]
type = "remote"
group = "bolt_face"
point = [0.05, 0.0, 0.02]        # m
force = [100.0, 0.0, 0.0]        # N
moment = [0.0, 5.0, 0.0]         # N·m
coupling = "distributing"        # or "rigid"

[[load]]
type = "gravity"
vector = [0.0, 0.0, -9.81]       # m/s²

[output]
vtk = true
report = ["html", "pdf"]
```

### 9.2 Thermal example

```toml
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
h = 15.0              # W/m²·K
ambient = 293.15      # K

[[bc]]
type = "radiation"
group = "fins"
emissivity = 0.85
ambient = 293.15

[[load]]
type = "surface_heat"
group = "chip_contact"
power = 10.0          # W

[time]
initial_temperature = 293.15
end = 600.0           # s
step = 1.0
scheme = "backward_euler"

[[probe]]
name = "fin_tip"
point = [0.0, 0.0, 0.04]
```

### 9.3 CFD example

```toml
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
upstream = 1.0        # m
downstream = 3.0
lateral = 1.0

[cfd.mesh]
background_size = 0.05
surface_level = [3, 4]
layers = 5
expansion_ratio = 1.2

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]   # m/s

[[bc]]
type = "pressure_outlet"
pressure = 0.0                # Pa (gauge)

[solver]
iterations = 1000
processes = 8
# method = "auto"          # SPD linear solver: auto | direct | pcg
# max_memory_mb = 4096     # direct-factor memory cap
# pcg_tolerance = 1e-8     # PCG tolerance
# pcg_max_iterations = 5000
```

## 10. Command-line interface

```
fema run <case.toml>           # mesh + solve + post-process
fema mesh <case.toml>          # mesh only, print quality report
fema check <case.toml>         # validate case file and dependencies
fema report <results-dir>      # (re)generate report
fema materials [list|show]     # inspect material library
fema gui [case.toml]           # launch GUI
```

- Results written to `<case-name>.results/` next to the case file (mesh, fields, VTK, logs, report).
- Progress output with per-stage timing; non-zero exit code on failure.

## 11. GUI

- **Viewport**: orbit / pan / zoom, face highlighting on hover, click / shift-click to select faces, view cube, section planes.
- **Model tree**: geometry, groups, materials, boundary conditions, loads, mesh, results.
- **Property panels**: edit materials, BCs, loads, mesh and solver settings.
- **Mesh view**: show mesh edges and element quality.
- **Results**: contour plots with legend and adjustable range, deformed shape with scale factor, animated mode shapes, vector plots (heat flux, velocity), streamlines for CFD, probe plots for transient results.
- **Solve**: run in background with progress and log panel; cancellable.
- GUI reads and writes the same TOML case files as the CLI.

## 12. Reports

- **HTML** report containing:
  - Case summary and analysis type
  - Geometry and mesh statistics
  - Materials and properties
  - Boundary conditions and loads
  - Key results: max displacement, max von Mises stress, minimum safety factor with **pass / fail**, max temperature, natural frequencies, drag / lift, pressure drop
  - Result images rendered from the viewport
- **PDF** generated from the same content (via Typst).

## 13. Verification and validation

### 13.1 Analytical benchmarks

| Area | Benchmark |
|---|---|
| Structural | Cantilever beam tip deflection and root stress |
| Structural | Plate with circular hole (Kt ≈ 3) |
| Structural | Thick-walled cylinder under pressure (Lamé) |
| Structural | Remote moment on cantilever vs beam theory |
| Modal | Natural frequencies of cantilever beam and simply supported plate |
| Thermal | 1D steady conduction through a slab |
| Thermal | Fin with convection (analytical fin solution) |
| Thermal | Transient cooling (lumped capacitance, semi-infinite solid) |
| Thermal | Radiation to ambient from a heated block (energy balance) |
| CFD | Laminar flow between parallel plates / in a pipe (Poiseuille) |
| CFD | Drag on cylinder / sphere vs reference data |

### 13.2 Cross-checks

- Structural models compared against **CalculiX**.
- Thermal models compared against **Elmer**.
- Agreement within defined tolerances (target: < 2% on key quantities for converged meshes).

### 13.3 Mesh convergence

- Each benchmark runs on at least three mesh refinements; the error must decrease at the expected rate.

All benchmarks run as automated integration tests in CI.

## 14. Milestones

| Milestone | Scope |
|---|---|
| **M1 — Structural core** | STEP/STL import, Gmsh Tet10 meshing, linear static solver, fixed / force / pressure / gravity, CLI, VTK output, structural benchmarks |
| **M2 — Structural complete** | Modal analysis, orthotropic materials, remote loads (force + moment), material library, HTML/PDF reports, CalculiX cross-checks |
| **M3 — Thermal** | Steady and transient conduction, convection, radiation to ambient, heat sources, thermal benchmarks, Elmer cross-checks |
| **M4 — GUI** | Viewport, face picking and named groups, setup panels, background solving, result visualization |
| **M5 — CFD** | OpenFOAM backend, blockMesh + snappyHexMesh, incompressible steady/transient, then compressible, CFD benchmarks |
