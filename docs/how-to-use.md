# How to use FEMA

FEMA is a 3D finite-element analysis tool driven by a single TOML **case file** per
analysis. You can run it from the command line (`fema run`) or interactively in a
desktop GUI (`fema gui`). It supports:

| Physics | Analysis values (`[case] analysis`) |
|---|---|
| Linear structural, static | `structural.static` |
| Linear structural, modal | `structural.modal` |
| Steady heat conduction | `thermal.steady` |
| Transient heat conduction | `thermal.transient` |
| CFD (OpenFOAM), incompressible | `cfd.incompressible.steady`, `cfd.incompressible.transient` |
| CFD (OpenFOAM), compressible | `cfd.compressible.steady`, `cfd.compressible.transient` |

**All quantities are SI**: metres, kilograms, seconds, newtons, pascals, kelvin, watts,
joules. Geometry coordinates are metres too (scale an STL with `stl_scale` if it is in mm).
Angles in the case file are degrees.

## 1. Build and prerequisites

Build the workspace once:

```sh
cargo build --release
```

The binary is `target/release/fema`. Default features include the GUI and PDF reports;
`cargo build --release --no-default-features --features pdf` produces a headless binary
without the GUI.

External tools are only needed for the geometry/solver steps that use them:

| Tool | Needed for |
|---|---|
| **Gmsh** | Importing and meshing `.step`/`.stp`/`.stl` geometry. A `.msh` geometry file needs no Gmsh. |
| **OpenFOAM** | CFD analyses (`[cfd]`). |
| CalculiX (`ccx`), Elmer | Only the repository's optional validation tests, not normal use. |

FEMA finds tools in this order:

1. environment variables `FEMA_GMSH`, `FEMA_OPENFOAM_BASHRC`, `FEMA_CCX`, `FEMA_ELMER`;
2. `~/.config/fema/config.toml` (or `$XDG_CONFIG_HOME/fema/config.toml`):

   ```toml
   [tools]
   gmsh = "/usr/bin/gmsh"
   openfoam_bashrc = "/usr/lib/openfoam/openfoam2412/etc/bashrc"
   ```

3. auto-detection (`gmsh` on `PATH`; OpenFOAM via `$WM_PROJECT_DIR/etc/bashrc`, then
   `/usr/lib/openfoam/openfoam*/etc/bashrc`, then `/opt/openfoam*/etc/bashrc`).

The global `--config DIR` flag makes FEMA read the user material file from
`<DIR>/fema/materials.toml` and the tool config from `<DIR>/fema/config.toml`, which is
handy for keeping a project self-contained.

If a required tool is missing, `fema check` reports it and exits with code `3`.

## 2. Five-minute workflow

1. Put your CAD file (`bracket.step`, `part.stl`, …) and a case file `bracket.toml` in the
   same directory (relative paths in the case file are resolved against the case file's
   directory). See sections 3–4 for the file format.
2. Validate the file and its dependencies:

   ```sh
   fema check bracket.toml
   ```

   You get a ✓/✗ checklist, e.g. `case file parsed (bracket_static: structural.static)`,
   semantic validation errors, whether the geometry file exists, and whether the required
   tools were found.
3. Mesh only and inspect quality:

   ```sh
   fema mesh bracket.toml
   ```

   For structural/thermal cases this prints the Tet10 mesh quality report
   (node/element counts, quality histogram, warnings). For CFD it runs
   `blockMesh`/`snappyHexMesh`/`checkMesh` and prints the `checkMesh` summary.
4. Run the full analysis:

   ```sh
   fema run bracket.toml
   ```

   This meshes (if needed), solves, post-processes and writes
   `<case-name>.results/` next to the case file (override with `--results-dir DIR`).
   Key results are printed to stdout. Useful options:
   - `--threads N` — override FEM solver threads (`[solver] threads` or all cores);
   - `--results-dir DIR` — write results elsewhere;
   - `--no-report` — skip report generation even if `[output] report` requests it.
5. Open the results:

   ```sh
   fema gui bracket.toml     # interactive setup / results
   fema report bracket_static.results   # (re)generate reports from the stored case
   ```

   Or open the VTK files in `bracket_static.results/vtk/` with ParaView.

## 3. Case file reference

A case file is TOML. Top-level tables are described below; unknown keys are rejected
(syntax/semantic errors are reported with the offending key path, e.g. `bc[0].group`).

### 3.1 `[case]`

```toml
[case]
name = "bracket_static"          # [A-Za-z0-9_.-]+, used for <name>.results/
analysis = "structural.static"   # one of the values in the table at the top
description = "Bracket, tip load"  # optional, shown in reports
```

### 3.2 `[geometry]`

```toml
[geometry]
file = "bracket.step"     # relative to the case file; .step/.stp/.stl/.msh
# stl_scale = 0.001       # STL only: unit scale (e.g. mm STL -> m), default 1.0
# stl_feature_angle = 40.0  # STL only: feature edge detection angle [deg], default 40
```

The file extension determines the import path:

- **STEP** — imported through Gmsh's OpenCASCADE kernel; CAD surfaces are preserved and
  their surface/volume entity IDs become the group tags.
- **STL** — must be closed and watertight; Gmsh creates a volume. Use `stl_scale` if the
  STL is not in metres.
- **MSH** — an already meshed Gmsh file; no Gmsh run is needed. Its entity tags (from
  `$Entities` or the Tet10 block tags) are the group tags.

### 3.3 `[mesh]` (structural and thermal)

Required for `structural.*` and `thermal.*`; not used by CFD cases.

```toml
[mesh]
size = 0.002        # global max element size [m], > 0
order = 2           # must be 2 (Tet10 quadratic tetrahedra)
# min_size = 0.0005 # optional global minimum size [m], must be < size
# curvature = 24    # optional: elements per 2*pi of curvature, 0/absent = off
# optimize = true   # optional Gmsh optimization pass, default true

[[mesh.refine]]
group = "fillet"    # a FACE group to refine locally
size = 0.0005       # target size inside the group [m]
# transition = 0.006  # max transition distance [m], default 3 * global size
```

`[[mesh.refine]]` may be repeated; `group` must resolve to a face group.

### 3.4 `[groups]`

Named selectors over CAD entity tags. Each group selects any combination of entities:

```toml
[groups]
body = { volumes = [1] }
top_face = { faces = [4] }
mount_holes = { faces = [12, 13] }
```

Keys per group (all optional, default empty):

| Key | Selects |
|---|---|
| `faces` | CAD surface entity tags |
| `volumes` | CAD volume entity tags |
| `edges` | CAD curve entity tags |
| `vertices` | CAD vertex entity tags |

Notes:

- The implicit group **`all`** selects all volumes (usable wherever a group is referenced,
  e.g. `groups = ["all"]`). You cannot define a group literally named `all`.
- Tags are the CAD entity IDs from the imported geometry. For STEP they are the
  OpenCASCADE surface/volume IDs assigned during import. The practical way to find them is
  the GUI: load the case in `fema gui`, click faces in the viewport, then use **Named
  groups → Create group** to build a group from the selection; the tag list is written
  into the case file. (For `.msh` geometry the entity tags come from the file itself.)
- What a group must select depends on where it is used:
  - `[[material]] groups` → **volume** groups;
  - `[[bc]]` groups, `[[load]]` groups, `[[mesh.refine]] group` → **face** groups.
- For CFD external flow, some group names are reserved by the OpenFOAM patch layout:
  `inlet`, `outlet`, `sides`, `part`, `walls` (external) and `background`, `walls`
  (internal) cannot be used as `[[bc]] group` names.

### 3.5 `[[material]]`

Assigns a material to volume groups. There are two forms.

**Library material** — reference a name from the material library (built-in or user file);
only `name`, `groups` and optional `orientation` are allowed:

```toml
[[material]]
name = "Al6061-T6"
groups = ["body"]        # volume groups; empty/omitted = every volume ("all")
```

**Inline definition** — provide `model` plus the properties:

```toml
[[material]]
name = "CustomSteel"
groups = ["body"]
model = "isotropic"
density = 7850.0             # kg/m^3
youngs_modulus = 210e9       # Pa
poisson_ratio = 0.3          # -1 < nu < 0.5
yield_strength = 355e6       # Pa (optional; needed for the safety-factor verdict)
ultimate_strength = 510e6    # Pa (optional)
conductivity = 45.0          # W/(m*K); scalar or [k1, k2, k3]
specific_heat = 490.0        # J/(kg*K)
emissivity = 0.7             # 0..=1
```

For `model = "orthotropic"` supply nine elastic constants instead of `E`/`ν`:
`e1`, `e2`, `e3`, `g12`, `g23`, `g13`, `nu12`, `nu23`, `nu13`. An optional local axes
frame is given by two global directions; axis 2 is orthogonalized against axis 1 and
axis 3 is their cross product:

```toml
[[material]]
name = "CFRP"
groups = ["body"]
model = "orthotropic"
e1 = 135e9
e2 = 10e9
e3 = 10e9
g12 = 5e9
g23 = 3.8e9
g13 = 5e9
nu12 = 0.3
nu23 = 0.4
nu13 = 0.3
orientation = { axis1 = [1.0, 0.0, 0.0], axis2 = [0.0, 1.0, 0.0] }
```

See `fema materials list` for the built-in names: `Steel`, `StainlessSteel304`,
`Al6061-T6`, `Al7075-T6`, `Copper`, `Ti6Al4V`, `CastIron`, `Brass`, `Glass`,
`Polycarbonate`, `PEEK`, `PLA`, `PETG`, `ABS`, `NylonPA12`. Names are matched
case-insensitively.

### 3.6 `[[bc]]`

Boundary conditions are tagged by `type`. A group may carry only one thermal BC.

**Structural**

| `type` | Keys | Meaning |
|---|---|---|
| `fixed` | `group` | all three translations fixed |
| `pinned` (alias `partial`) | `group`, `dofs` | listed translations fixed, e.g. `dofs = ["z"]` (`"x"`, `"y"`, `"z"`) |

```toml
[[bc]]
type = "fixed"
group = "mount_holes"

[[bc]]
type = "pinned"
group = "bottom"
dofs = ["z"]
```

**Thermal**

| `type` | Keys | Meaning |
|---|---|---|
| `temperature` | `group`, `value` | prescribed temperature [K] |
| `heat_flux` | `group`, `flux` | heat flux [W/m²], positive **into** the body |
| `convection` | `group`, `h`, `ambient` | coefficient [W/(m²·K)], ambient temperature [K] |
| `radiation` | `group`, `emissivity` (optional), `ambient` | surface emissivity (default from material), enclosure temperature [K] |

`h` must be > 0; `emissivity` must be in `[0, 1]`; ambient temperatures are validated as
physical absolute temperatures. A steady thermal case must have at least one
`temperature`, `convection` or `radiation` BC, otherwise the field is undetermined.

```toml
[[bc]]
type = "temperature"
group = "hot_wall"
value = 373.15

[[bc]]
type = "convection"
group = "fins_conv"
h = 15.0
ambient = 293.15
```

**CFD**

| `type` | Keys | Meaning |
|---|---|---|
| `velocity_inlet` | `group` (optional for external flow), `velocity`, `temperature` (compressible), `turbulence_intensity`, `length_scale` | inflow velocity [m/s] |
| `mass_flow_inlet` | `group`, `mass_flow` [kg/s], `temperature` (compressible), `turbulence_intensity`, `length_scale` | mass-flow inlet |
| `pressure_outlet` | `group` (optional for external flow), `pressure` | static gauge pressure [Pa] |
| `wall` | `group`, `temperature` (optional, thermal CFD) | no-slip wall |
| `slip` | `group` | free-slip wall |
| `symmetry` | `group` | symmetry plane |
| `far_field` | `group` (optional for external), `velocity`, `pressure`, `temperature` | far-field boundary |

CFD validation rules:

- exactly **one** inlet BC (`velocity_inlet`, `mass_flow_inlet` or `far_field`);
- at least one outlet BC (`pressure_outlet` or `far_field`);
- external flow: omitted groups map to the synthetic patches `inlet` / `outlet`; the inlet
  velocity must be axis-aligned (parallel to x, y or z);
- internal flow: every inlet/outlet BC must name its face group;
- compressible analyses require a `temperature` on the inlet;
- turbulence intensity is a fraction (0.05 = 5 %).

```toml
[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]    # external flow: no group needed -> "inlet" patch

[[bc]]
type = "pressure_outlet"
pressure = 0.0                  # gauge pressure [Pa] -> "outlet" patch
```

### 3.7 `[[load]]`

**Structural**

| `type` | Keys | Meaning |
|---|---|---|
| `force` | `group`, `vector` | total force [N] distributed uniformly over the face group's area |
| `pressure` | `group`, `value` | pressure [Pa], positive pushes **into** the surface |
| `gravity` | `vector` | acceleration [m/s²]; applies body force ρ·vector to every material-assigned volume |
| `remote` | `group`, `point`, `force` (optional), `moment` (optional), `coupling` | remote point (RBE2) coupling on a face group; `point` [m], `force` [N], `moment` [N·m], `coupling = "distributing"` (default) or `"rigid"` |

```toml
[[load]]
type = "force"
group = "top_face"
vector = [0.0, 0.0, -500.0]

[[load]]
type = "remote"
group = "bolt_face"
point = [0.05, 0.0, 0.02]
force = [100.0, 0.0, 0.0]
moment = [0.0, 5.0, 0.0]
coupling = "rigid"
```

Structural static cases with no loads run with a warning. Loads are ignored (with a
warning) in modal analyses.

**Thermal**

| `type` | Keys | Meaning |
|---|---|---|
| `volume_heat` | `group` (volume group), `power_density` | volumetric heat generation [W/m³] |
| `surface_heat` | `group` (face group), `power` | total power [W], positive into the body |

```toml
[[load]]
type = "surface_heat"
group = "chip_contact"
power = 10.0
```

### 3.8 `[modal]` (only for `structural.modal`)

```toml
[modal]
modes = 6             # number of eigenmodes, default 6
# shift_hz = 10.0     # shift for the eigenvalue search [Hz]; default automatic, > 0
# tolerance = 1e-8    # eigen residual tolerance, default 1e-8
# free_free = false   # true: build without supports (rigid-body modes appear near 0 Hz)
```

### 3.9 `[time]` (transient thermal and transient CFD)

```toml
[time]
initial_temperature = 293.15   # [K]; required for thermal.transient
end = 600.0                    # end time [s], > 0
step = 1.0                     # fixed time step [s], 0 < step <= end
scheme = "backward_euler"      # or "crank_nicolson" (default backward_euler)
# output_times = [10.0, 60.0, 600.0]  # snapshot times [s] in (0, end]; t = 0 is always included
# output_every = 10                   # snapshot every N steps if output_times is empty
# write_interval = 1.0               # CFD: transient output interval [s], > 0
# max_courant = 0.5                  # CFD: max Courant number, enables adjustTimeStep
```

If neither `output_times` nor `output_every` is set, about 20 evenly spaced snapshots over
`[0, end]` are written. For CFD transient cases `[time] end`/`step` set the run duration
and initial step; `write_interval` and `max_courant` control output and adaptive stepping.

### 3.10 `[[probe]]`

Track the field at a named spatial point over a transient run (values are recorded at
every step, including `t = 0`; a probe inside the mesh interpolates the Tet10 field, an
outside point falls back to the nearest mesh node with a warning):

```toml
[[probe]]
name = "fin_tip"
point = [0.0, 0.0, 0.04]   # [m]
```

Probe final values appear in the run summary and plots are available in the GUI.

### 3.11 `[cfd]` (CFD analyses only)

```toml
[cfd]
type = "external"          # "external" (flow around a part) or "internal" (cavity/pipe)
turbulence = "kOmegaSST"   # kOmegaSST (default), kEpsilon, realizableKE, laminar
fluid = "air"              # "air" (default), "water", "custom"
# location_in_mesh = [0.0, 0.0, 0.0]  # REQUIRED for internal flow: a point inside the cavity

# fluid_properties = { density = 998.2, kinematic_viscosity = 1.004e-6 }  # required for fluid = "custom"

[cfd.domain]               # REQUIRED for external flow: domain padding around the bbox [m]
upstream = 1.0
downstream = 3.0
lateral = 1.0

[cfd.mesh]
background_size = 0.05     # background cell size [m], > 0
surface_level = [3, 4]     # snappyHexMesh (min, max) refinement level on part surfaces; min <= max
# feature_level = 4        # feature edge refinement level; default surface_level[1]
layers = 5                 # boundary-layer count (0 = no layers)
expansion_ratio = 1.2      # layer expansion ratio, default 1.2, must be >= 1
# first_layer_thickness = 0.0005  # absolute first-layer thickness [m]

[[cfd.mesh.region]]        # optional box refinement regions (repeatable)
min = [-0.1, -0.1, -0.1]
max = [0.2, 0.1, 0.1]
level = 2

[cfd.reference]            # optional force-coefficient reference quantities (all optional)
# area = 0.02              # [m²]; default = projected bbox area normal to the flow
# length = 0.1             # [m]; default = bbox extent along the flow
# velocity = 10.0          # [m/s]; default = inlet velocity
# center = [0.0, 0.0, 0.0] # moment reference point [m]; default bbox center
# lift_direction = [0.0, 0.0, 1.0]
# pressure = 101325.0      # absolute operating pressure [Pa] (compressible); default 101325
```

`fluid_properties` for `fluid = "custom"`: `density` [kg/m³], `kinematic_viscosity` [m²/s],
and optionally `specific_heat` [J/(kg·K)], `prandtl`, `molar_mass` [kg/kmol] for
compressible cases.

### 3.12 `[solver]`

All keys optional:

```toml
[solver]
# threads = 8                 # FEM rayon thread count; default all cores
# newton_tolerance = 1e-8     # thermal radiation Newton relative tolerance
# max_newton_iterations = 30  # max Newton iterations
# iterations = 1000           # CFD steady iterations
# processes = 8               # CFD MPI ranks (default 1 = serial)
# residual_tolerance = 1e-5   # CFD residualControl target
# method = "auto"             # SPD linear solver: "auto", "direct" or "pcg" (default auto)
# max_memory_mb = 4096        # direct-factor memory cap in MiB (default 70 % of available RAM)
# pcg_tolerance = 1e-8        # PCG relative residual tolerance
# pcg_max_iterations = 5000   # PCG iteration limit
```

`method = "auto"` estimates the sparse-Cholesky fill-in before solving and uses
direct Cholesky when it fits the memory budget, otherwise Jacobi-preconditioned
conjugate gradient (PCG). `"direct"` refuses an over-budget solve with a clear
`MemoryBudget` error; `"pcg"` always uses PCG (with a residual history in the log
and residual plot). Modal analysis still factorizes `K − σM`, so it uses the
budget guard but has no PCG mode. In the GUI, Solve/Mesh/Report jobs run in an
isolated worker process (a systemd user scope with a memory cap when available),
so a solver OOM kills only the worker and leaves the GUI and terminal alive.

### 3.13 `[output]`

```toml
[output]
vtk = true                  # write VTK files per result step (default true)
report = ["html", "pdf"]    # report formats to render (default none)
min_safety_factor = 1.0     # required safety factor for the PASS/FAIL verdict (default 1.0)
images = true               # render result images for reports (default true)
```

## 4. Complete examples

### 4.1 Structural static

```toml
[case]
name = "bracket_static"
analysis = "structural.static"

[geometry]
file = "bracket.step"

[mesh]
size = 0.002
order = 2

[[mesh.refine]]
group = "fillet"
size = 0.0005

[groups]
body = { volumes = [1] }
mount_holes = { faces = [12, 13] }
top_face = { faces = [4] }
bolt_face = { faces = [7] }
fillet = { faces = [9] }

[[material]]
name = "Al6061-T6"
groups = ["body"]

[[bc]]
type = "fixed"
group = "mount_holes"

[[load]]
type = "force"
group = "top_face"
vector = [0.0, 0.0, -500.0]

[[load]]
type = "remote"
group = "bolt_face"
point = [0.05, 0.0, 0.02]
force = [100.0, 0.0, 0.0]
moment = [0.0, 5.0, 0.0]
coupling = "distributing"

[[load]]
type = "gravity"
vector = [0.0, 0.0, -9.81]

[output]
vtk = true
report = ["html", "pdf"]
```

The run summary prints max displacement, max von Mises stress, the minimum safety factor
with a **PASS/FAIL** verdict against `min_safety_factor`, and reaction forces/moments per
fixed group. A FAIL verdict is still a successful run (exit code 0).

### 4.2 Structural modal

```toml
[case]
name = "bracket_modal"
analysis = "structural.modal"

[geometry]
file = "bracket.step"

[mesh]
size = 0.002

[groups]
body = { volumes = [1] }
mount_holes = { faces = [12, 13] }

[[material]]
name = "Al6061-T6"
groups = ["body"]

[[bc]]
type = "fixed"
group = "mount_holes"

[modal]
modes = 10
```

### 4.3 Thermal transient

Each face group may carry only one thermal BC, so convection and radiation use distinct
groups even when they cover the same physical fins.

```toml
[case]
name = "heatsink_transient"
analysis = "thermal.transient"

[geometry]
file = "heatsink.step"

[mesh]
size = 0.001

[groups]
body = { volumes = [1] }
fins_conv = { faces = [4, 5, 6] }
fins_rad = { faces = [7, 8] }
chip_contact = { faces = [9] }

[[material]]
name = "Al6061-T6"
groups = ["body"]

[[bc]]
type = "convection"
group = "fins_conv"
h = 15.0
ambient = 293.15

[[bc]]
type = "radiation"
group = "fins_rad"
emissivity = 0.85
ambient = 293.15

[[load]]
type = "surface_heat"
group = "chip_contact"
power = 10.0

[time]
initial_temperature = 293.15
end = 600.0
step = 1.0
scheme = "backward_euler"
output_every = 10

[[probe]]
name = "fin_tip"
point = [0.0, 0.0, 0.04]

[output]
vtk = true
report = ["html"]
```

### 4.4 CFD, external incompressible flow

CFD cases have no `[mesh]` table (the mesh is generated by OpenFOAM from `[cfd.mesh]`) and
no `[[material]]` (the working fluid comes from `[cfd] fluid`).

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
upstream = 1.0
downstream = 3.0
lateral = 1.0

[cfd.mesh]
background_size = 0.05
surface_level = [3, 4]
layers = 5
expansion_ratio = 1.2

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[solver]
iterations = 1000
processes = 8

[output]
report = ["html"]
```

The run summary reports iterations/convergence, forces, `Cd`, `Cl`, pressure drop and the
`y+` range; the OpenFOAM case is kept under `openfoam/` in the results directory and
converted CFD fields are under `vtk/cfd/`.

### 4.5 CFD, internal flow (sketch)

```toml
[case]
name = "pipe_flow"
analysis = "cfd.incompressible.steady"

[geometry]
file = "pipe.step"

[cfd]
type = "internal"
location_in_mesh = [0.0, 0.0, 0.0]   # point inside the fluid cavity

[cfd.mesh]
background_size = 0.01
surface_level = [2, 3]
layers = 3

[groups]
inlet_face = { faces = [1] }
outlet_face = { faces = [2] }
pipe_wall = { faces = [3] }

[[bc]]
type = "velocity_inlet"
group = "inlet_face"
velocity = [1.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
group = "outlet_face"
pressure = 0.0

[[bc]]
type = "wall"
group = "pipe_wall"
```

## 5. Command-line reference

Global flags work with every subcommand:

```
fema [-v|--verbose] [-q|--quiet] [--config DIR] <command> ...
```

- `-v/--verbose` — detailed progress and tool log output on stderr;
- `-q/--quiet` — errors only;
- `--config DIR` — use `DIR/fema/materials.toml` and `DIR/fema/config.toml`.
- `FEMA_LOG` sets the tracing filter for stderr (default `warn`).

| Command | What it does |
|---|---|
| `fema check <case.toml>` | Validates the case file, material library lookup and required tools; prints a ✓/✗ checklist. |
| `fema mesh <case.toml>` | Meshes only. Structural/thermal: creates the Tet10 mesh and prints the quality report. CFD: runs `blockMesh`/`snappyHexMesh`/`checkMesh` and prints the `checkMesh` summary. |
| `fema run <case.toml> [--threads N] [--results-dir DIR] [--no-report]` | Full pipeline: mesh if needed, solve, post-process, write results (and reports if requested). Prints the key-results summary and the results directory path. |
| `fema report <results-dir>` | (Re)generates reports for an existing results directory. Uses the stored `case.toml`; needs neither the original geometry nor a solver run. Formats come from `[output] report`; an empty list is a successful no-op. |
| `fema materials list` | Table of every material (name, source, E, ν, ρ, yield). |
| `fema materials show <name>` | All properties of one material and the file it came from. |
| `fema gui [case.toml] [--new]` | Launch the GUI, optionally opening a case. `--new` starts an empty document (cannot be combined with a case path). |

**Exit codes**

| Code | Meaning |
|---|---|
| `0` | Success (including a static FAIL safety verdict, and a tolerated PDF report failure). |
| `1` | Runtime/solver failure. |
| `2` | Usage error or case validation error. |
| `3` | A required external tool is missing. |
| `130` | Cancelled by Ctrl-C. |

**Ctrl-C** cancels cooperatively: the running external tool's process group gets SIGTERM
and, after a 2 s grace period, SIGKILL, so no solver is left orphaned. Further Ctrl-C
presses print a reminder instead of force-exiting the CLI.

## 6. Graphical interface (`fema gui`)

`fema gui` opens an empty document; `fema gui case.toml` opens an existing case (a load
failure is shown in the log panel as an empty document). A case that has invalid parts
still opens so you can fix them interactively.

- **Viewport navigation**: left-drag orbits, middle- or right-drag pans, the mouse wheel
  zooms, and double-click refits the view to the model. The view cube in the corner snaps
  the camera to standard views.
- **Face selection**: plain click selects a face; shift-click toggles it; clicking empty
  space clears the selection. The cursor highlights faces on hover.
- **Named groups**: select faces in the viewport and create a group from the selection in
  the **Named groups** panel (imports the selected face tags). This is the easiest way to
  discover entity tags for a STEP model.
- **Panels**: **Model tree** (navigate case objects), **Materials**, **Boundary conditions
  & loads**, **Mesh settings**, **Analysis & solver**, **CFD setup**, **Named groups**,
  **Validation**, **Log**, and **Results**. Editing a group or tree entry refreshes
  validation immediately.
- **Solve and report**: the Analysis panel has **Solve…** and **Report…** buttons. A
  button is disabled with a tooltip explaining the blocker when the case is unsaved/dirty,
  a job is already running, or the tools are not ready. Jobs run in the background on the
  saved case file with progress in the **Log** panel and can be cancelled there (or with
  Ctrl+C). **Report…** runs the pipeline through report generation and loads the results
  and report when it finishes.
- **Results**: the Results panel loads a results directory for contour plots (with a
  colour legend and adjustable range), undeformed/deformed shapes with scale control,
  animated mode shapes (the animation updates vertex positions in place for speed), vector
  plots (heat flux, velocity), streamlines, and transient probe plots.
- **Images in reports**: with results loaded, **Export image…** saves the current viewport
  as a PNG; **Use in report** writes it to `report/images/viewport_<n>.png` in the results
  directory and re-renders the report there in the background without re-running the
  solve. The viewport captures become the report's result images.
- **Shortcuts**: Ctrl+O open, Ctrl+S save (writes the TOML case file), Ctrl+C cancel the
  running job.

The GUI reads and writes the same TOML case files as the CLI, so you can set up in the GUI
and iterate from the terminal (or vice versa).

## 7. Material library

- Built-in materials are compiled in (see the list in §3.5). Inspect them with
  `fema materials list` / `fema materials show <name>`.
- The user file `~/.config/fema/materials.toml` (or `$XDG_CONFIG_HOME/fema/materials.toml`,
  or `<DIR>/fema/materials.toml` with `--config DIR`) is overlaid on the built-ins: a
  material with an existing name replaces the built-in, new names are added. It uses the
  same `[[material]]` table with a `name` field:

  ```toml
  [[material]]
  name = "Steel"
  description = "My heat-treated steel"
  model = "isotropic"
  density = 7850.0
  youngs_modulus = 210e9
  poisson_ratio = 0.3
  yield_strength = 900e6
  conductivity = 40.0
  specific_heat = 460.0
  emissivity = 0.6
  ```

  Include all the properties you want for the override — the user record replaces the
  built-in record. A malformed user file makes `fema materials`, `fema check` and runs
  fail with a reference to the bad field.

## 8. Results directory and reports

By default a run writes `<case-dir>/<case-name>.results/`:

```
<case-name>.results/
├── case.toml              # verbatim copy of the input case
├── summary.json           # key results (max stress, frequencies, temperatures, Cd/Cl, ...)
├── manifest.json          # index of every file from this run (authoritative)
├── mesh/                  # mesh arrays + mesh.json (+ quality.json, patches.json for CFD)
├── fields/<step>/<field>.f64   # raw little-endian field arrays
├── vtk/                   # static.vtu; mode_001.vtu... + modal.pvd;
│                          # final.vtu (steady thermal) or thermal_XXXXXX.vtu + thermal.pvd;
│                          # cfd/ (converted OpenFOAM results)
├── logs/                  # fema.log, openfoam/<tool>.log
├── report/                # report.html, report.pdf, images/*.png
└── openfoam/              # CFD working directory (the OpenFOAM case)
```

- An existing results directory is reused: matching files are overwritten, nothing is
  wiped. Files left over from an earlier run that the new run did not write (e.g. VTK
  snapshots from a case with more output times) remain on disk — **`manifest.json` is the
  authoritative list of the current run's files**.
- **Reports**: `[output] report = ["html"]` and/or `["pdf"]` write
  `report/report.html` and `report/report.pdf`; `[output] images = true` renders result
  images into `report/images/`. The report includes the case summary, analysis type,
  geometry/mesh stats, materials, BCs and loads, key results and the PASS/FAIL safety
  verdict, plus result images. Explicit GUI viewport captures (`report/images/viewport_*.png`)
  take precedence over generated images.
- `fema report <results-dir>` re-renders the report offline from the stored `case.toml`
  and results. A failed PDF render is logged and tolerated (exit 0) so the HTML report and
  results are still usable.
- VTK files can be opened directly in ParaView (`.vtu` files; `.pvd` files for multi-step
  series). For CFD, the converted VTK files are under `vtk/cfd/`.

## 9. Validation and common errors

`fema check` (and the GUI Validation panel) reports every issue with its TOML key path.
The most common ones:

| Message / symptom | Cause and fix |
|---|---|
| `geometry file '...' does not exist` | `[geometry] file` is resolved against the case file's directory; fix the path. |
| `unknown group 'x'` | The BC/load/material references a group name that is not in `[groups]`; add it or fix the spelling (suggestions are offered). |
| `material group 'x' must be a volume group` | `[[material]] groups` must name groups selecting `volumes`, not `faces`. |
| `unknown material 'x'` | `[[material]] name` is neither in the library nor an inline definition (an inline definition needs `model` and its properties). |
| `analysis '...' requires a [mesh] table` | Structural/thermal cases need `[mesh]` with `size` (and `order = 2` if set). |
| `only order = 2 (Tet10) is supported` | Leave `order` at 2. |
| `temperature field is not determined` | Steady thermal needs at least one `temperature`, `convection` or `radiation` BC. |
| `thermal.transient requires a [time] table` / `initial_temperature` | Add `[time]` with `end`, `step` and `initial_temperature`. |
| `exactly one inlet BC is required` / `at least one outlet BC is required` | CFD cases need one inlet (`velocity_inlet`, `mass_flow_inlet`, or `far_field`) and at least one outlet (`pressure_outlet` or `far_field`). |
| `external-flow inlet velocity ... must be parallel to a coordinate axis` | External inflow velocity must be axis-aligned. |
| `group '...' collides with a reserved external patch name` | Rename the group; `inlet`, `outlet`, `sides`, `part`, `walls` (and `background`, `walls` internally) are reserved by the OpenFOAM patch layout. |
| `'all' is a reserved group name` | Pick another name; `all` always means all volumes. |
| `unknown key ...` | TOML tables reject unknown keys; check the spelling against §3. |
| A group "references face N which does not exist" | The group tag is not present in the generated mesh/geometry; use the GUI to pick real face tags. |
| `Gmsh not found` / `OpenFOAM ... not found` | Install the tool or point to it via `[tools]` in `config.toml` or the `FEMA_*` environment variables (§1). |
| Static summary shows `verdict: FAIL` | The minimum safety factor is below `[output] min_safety_factor`; increase section/lower load or adjust the required factor. This is not a run failure (exit 0). |

Validation warnings (e.g. a structural static case with no loads, a remote coupling with
zero force and moment, or a modal case with loads that will be ignored) do not stop a run;
they are printed and stored in `logs/fema.log`.

## 10. Where to look next

- `docs/spec.md` — product specification, including short examples of each analysis.
- `docs/contracts.md` — binding internal interfaces, units, file formats and CLI exit
  codes.
- `docs/code-review-findings.md` — the engineering review notes and status.
- `crates/*/tests/` and `crates/fema-validation/` — executable examples of case setups
  and benchmark/cross-check tests.
