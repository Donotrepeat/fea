# FEMA — Task Status

> **2026-11-12 code-review remediation:** all 34 findings from `docs/code-review-findings.md`
> were fixed across fema-core, fema-geometry, fema-fem, fema-post, fema-cfd, fema-gui, and
> docs (contracts §13 FluidProperties disambiguation, README wave-3 list, task-doc reference
> numbers). Notable API changes: `Mesh::fix_orientation() -> Result<usize, MeshError>`,
> `ProcessError::Failed` gained `signal: Option<i32>`, `StructuralError::Group(GroupError)`,
> `ElementMaterials`/`ResolvedMaterial` moved to `fema_core::assign`,
> `GeometryError::StlNotWatertight` gained `inconsistent_edges`, MSH errors gained
> `InFile`/`NotUtf8` variants, unknown keys in material records are now parse errors,
> `DofMap::reduce_vector` asserts length, `tie()` rejects empty master lists, and
> `safety_factor`/`von_mises` propagate NaN instead of failing open. GUI: `Camera::fit_with_aspect`
> added (portrait-view clipping fix) and `pan()`/`ray_through()` gained degenerate-input guards.

| ID | Status | Notes |
|---|---|---|
| M0-01 | done | 14-crate Rust 2024 workspace, dependencies/features, and all module stubs; all acceptance checks pass (MSRV 1.95) |
| M0-02 | done | GitHub Actions fmt, Clippy, test, and release-build jobs with GUI dependencies |
| M0-03 | done | Primitive IDs/constants, Vec3 helpers, serde Aabb, and numeric unit tests |
| M0-04 | done | Mesh model, topology constants, orientation/boundary linking, validation tests |
| M0-05 | done | MaterialRecord/Conductivity/Elastic/Material + library container with builtins file, jaro-winkler suggest, user overlay; tests |
| M0-06 | done | Full contracts §5 schema, CaseError, LoadedCase::load/results_dir, 3 fixtures + 14 parse tests; validate/write stubbed for M0-07/M0-08 |
| M0-07 | done | Case::validate with 11 rule groups, path-addressed diagnostics, jaro-winkler suggestions; 48 tests |
| M0-08 | todo | |
| M0-09 | done | Progress events, sinks, CancelToken, RunContext; ToolPaths minimal until M0-10 |
| M0-10 | done | FemaConfig + ToolPaths::detect/detect_with (env > config > which), require with actionable messages, version probes |
| M0-11 | done | run_streaming with process-group kill, log tee, ProgressEvent::Log; ProcessOutput.pid added (documented additive ext) |
| M0-12 | done | Structured box Tet10 mesher with double-grid quadrature, Kuhn split, CAD face/curve/vertex tags |
| M0-13 | done | Parametric-space annulus via box_mesh + cylindrical map_nodes, 1% chord-volume benchmark, all 6 face tags |
| M0-14 | todo | Deferred to wave 5; M0-06 dependency approved because case builders require Case |
| M0-15 | todo | |
| M0-16 | todo | |
| M0-17 | todo | |
| M1-01 | done | Tet4/Tet14 and Tri3/Tri6 quadrature with full polynomial-exactness tests |
| M1-02 | done | Tet10 n/dn with compile-time edge-table derivation, Kronecker/PoU/FD/linear-field tests |
| M1-03 | done | Tri6 n/dn/Tri6Point/tri6_point, crate-root re-exports, flat/curved patch tests |
| M1-04 | done | Tet10Point/tet10_point/tet10_volume (tet14), gather, FemError::at_elem pinned by test |
| M1-05 | done | DofMap/builder with Free/Prescribed/Linear, virtual DOFs, conflict tests; FemError extracted early (M1-04 owns it) |
| M1-06 | done | Two-pass parallel SparsityPattern::build with per-thread markers, linear-dof masters, symmetric+diagonal box test |
| M1-07 | todo | |
| M1-08 | done | SparseFactor (faer SP LLᵀ / general LU), SparseFactor::solve_many_in_place, LinearOperator trait; tests |
| M1-09 | todo | |
| M1-10 | done | isotropic_d, Voigt helpers, ElasticityTable, StructuralError; ElementMaterials local per §4.3 until M0-17 |
| M1-11 | todo | |
| M1-12 | todo | |
| M1-13 | todo | |
| M1-14 | todo | |
| M1-15 | todo | |
| M1-16 | todo | |
| M1-17 | todo | |
| M1-18 | done | von Mises, trigonometric principal stresses, equivalent strain, SF, extrema |
| M1-19 | todo | |
| M1-20 | done | MSH 4.1 ASCII parse/parse_msh/write_msh_tet10 with sparse tags, parametric nodes, entity relations; box_mesh roundtrip |
| M1-21 | todo | |
| M1-22 | done | STL read (merged verts), check_watertight report, scale + flip logic, binary writer; module + integration tests |
| M1-23 | todo | |
| M1-24 | todo | |
| M1-25 | todo | |
| M1-26 | todo | |
| M1-27 | todo | |
| M1-28 | todo | |
| M1-29 | todo | |
| M1-30 | todo | |
| M1-31 | todo | |
| M1-32 | todo | |
| M1-33 | todo | |
| M1-34 | todo | |
| M1-35 | todo | |
| M1-36 | todo | |
| M2-01 | todo | |
| M2-02 | done | Shift-invert Lanczos with CGS2 reorthogonalization, SPD→LU fallback, restart breakdown handling, 8 tests |
| M2-03 | todo | |
| M2-04 | todo | |
| M2-05 | todo | |
| M2-06 | done | orthotropic_d (compliance inversion, PD validation) + rotate_d with Bond matrix verified against tensor rotation |
| M2-07 | todo | |
| M2-08 | todo | |
| M2-09 | todo | |
| M2-10 | done | 15 handbook built-ins in embedded TOML, case-insensitive lookups, BUILTIN_NAMES + range tests |
| M2-11 | todo | |
| M2-12 | done | Colormaps (Turbo table, Viridis poly, CoolWarm, Grayscale), ColorScale ticks, extract_skin with orientation check |
| M2-13 | todo | |
| M2-14 | todo | |
| M2-15 | todo | |
| M2-16 | todo | |
| M2-17 | todo | |
| M2-18 | todo | |
| M2-19 | todo | |
| M2-20 | todo | |
| M2-21 | todo | |
| M2-22 | todo | |
| M2-23 | todo | |
| M2-24 | todo | |
| M2-25 | todo | |
| M3-01 | todo | |
| M3-02 | todo | |
| M3-03 | todo | |
| M3-04 | todo | |
| M3-05 | todo | |
| M3-06 | todo | |
| M3-07 | todo | |
| M3-08 | todo | |
| M3-09 | todo | |
| M3-10 | todo | |
| M3-11 | todo | |
| M3-12 | todo | |
| M3-13 | todo | |
| M3-14 | todo | |
| M3-15 | todo | |
| M3-16 | todo | |
| M3-17 | todo | |
| M3-18 | todo | |
| M3-19 | todo | |
| M3-20 | todo | |
| M3-21 | todo | |
| M4-01 | todo | |
| M4-02 | done | +Z-up turntable camera, wgpu projection, picking rays, and seven math tests |
| M4-03 | todo | |
| M4-04 | todo | |
| M4-05 | todo | |
| M4-06 | todo | |
| M4-07 | todo | |
| M4-08 | todo | |
| M4-09 | todo | |
| M4-10 | todo | |
| M4-11 | todo | |
| M4-12 | todo | |
| M4-13 | todo | |
| M4-14 | todo | |
| M4-15 | todo | |
| M4-16 | todo | |
| M4-17 | todo | |
| M4-18 | todo | |
| M4-19 | todo | |
| M4-20 | todo | |
| M4-21 | todo | |
| M4-22 | todo | |
| M4-23 | todo | |
| M4-24 | todo | |
| M4-25 | todo | |
| M4-26 | todo | |
| M5-01 | done | FoamDict AST/renderer with v2312 banner, formatting and snapshot tests; test-openfoam-gated foamDictionary -expand parity test added in review pass |
| M5-02 | done | OpenfoamEnv discover/run_cmd/version with v2312 gate, process-group cancellation, gated blockMesh test |
| M5-03 | todo | |
| M5-04 | todo | |
| M5-05 | todo | |
| M5-06 | todo | Deferred to wave 6; needs CheckMeshSummary from M0-15 (same dependency-class correction as M0-14) |
| M5-07 | todo | |
| M5-08 | done | InletTurbulence math with C_μ, defaults 0.05/0.07·L_char, inlet_turbulence_checked warnings list |
| M5-09 | todo | |
| M5-10 | todo | |
| M5-11 | done | SolverLog batch + streaming parser, FOAM FATAL tail extraction, 3 fixture logs + 7 tests |
| M5-12 | todo | Deferred to wave 6; needs ForceResult/YPlusStats from M0-15 |
| M5-13 | todo | |
| M5-14 | todo | |
| M5-15 | todo | |
| M5-16 | todo | |
| M5-17 | todo | |
| M5-18 | todo | |
| M5-19 | todo | |
| M5-20 | todo | |
| M5-21 | todo | |
| M5-22 | todo | |
