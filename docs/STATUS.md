# FEMA — Task Status

> **2026-12-19 wave-16 complete + reviewed + remediated (1/1 task):** M5-22 done.
> Review: two axes (0 high, 1 medium, 2 low, 2 info — `docs/code-review-findings.md`
> "Wave 16 re-review"); all actionable fixed: W16-1 `openfoam` job enables
> `test-openfoam` for all owning crates (fema-cfd/pipeline/validation together;
> fema-cli `--no-default-features --features test-openfoam --test cfd` avoiding
> GUI/Typst in container); W16-2 rustup-init download/execute (no curl|sh pipe under
> container sh -e; comment corrected); W16-3 manual container rustup/cache rationale
> documented + unused rustfmt/clippy removed; W16-4 env.rs D10 notes cross-reference
> workflow; W16-5 nightly D18 gating recorded. All 16 waves / 147 tasks complete.
> Final gates: fmt, clippy workspace + feature compiles (test-openfoam/test-wgpu/
> test-gmsh,test-calculix,test-elmer), workspace tests (83 suites), headless CLI
> build/tests.

> **2026-12-19 wave-15 complete + reviewed + remediated (4/4 tasks):** M2-25, M3-21,
> M5-20, M5-21 done. Review: two axes (1 high, 2 medium, 8 low, 2 info —
> `docs/code-review-findings.md` "Wave 15 re-review"); all actionable fixed:
> W15-1 `foamToVTK -case '<dir>' -ascii -latestTime -legacy` (ESI v2312 XML-default
> rationale, fake scripts validate `-case`/`-legacy`, W15-1 high unblocks real OF
> legacy VTK import); W15-2 fema_post constants; W15-3 sphere resolves fluid via
> resolve_fluid deriving rho/nu/U/q + consistency tests; W15-4 shared common
> FieldBasis/field lookup/triangle-fan signed net flux helpers + fema_core::math;
> W15-5 strict Point|Cell location validation; W15-6 approx asserts + rationale
> comments; W15-7 fluid-resolved probe velocity + single reference computations;
> W15-8 summary pressure_drop gate ±15% vs entrance-inclusive Δp_fd+(K∞=1.529)·q
> plus ±8% developed gradient; W15-9 benchmark_report.txt diagnostics (+M5-22
> --nocapture note); W15-10 ungated duct/sphere geometry+plan/write tests passing
> locally; W15-11 doc arithmetic fixes; W15-12/W15-13 recorded. Notes: corrected
> physics resolutions (square-duct centerline ratio 2.096 vs task 1.795; Darcy
> 56.908 vs Fanning 14.227; mesh 6/4.5 mm vs unusable 0.05 m; sphere first-layer
> y+ estimate deviation; Elmer PPA fallback since Docker Hub 404; D18 schedule/
> dispatch CI gating). OpenFOAM/gmsh/ccx/Elmer absent locally → gated tests compile
> + missing-tool behavior verified, numerics pending CI. Post-remediation gates:
> fmt, clippy workspace + features, workspace tests, CLI no-default-features.

> **2026-12-19 wave-14 complete + reviewed + remediated (4/4 tasks):** M1-36, M3-12,
> M4-25, M5-18 done. Review: two axes (0 high, 4 medium, 10 low, 2 info —
> `docs/code-review-findings.md` "Wave 14 re-review"); all actionable fixed: W14-1 CI
> nightly/dispatch gating for gmsh+validation per D18; W14-2 CFD diagnostics actual
> entry paths; W14-3 logs relocated on success+failure with RunStep path rewrite;
> W14-4 fresh overlay-free capture (Renderer::capture_image, OverlayFlags::capture,
> capture_colors); W14-5 thermal probe error path/probe[i]/Stage::Solve; W14-6
> fema_gui::state::ExportAction pub; W14-7 geometry errors Stage::Geometry +
> geometry.json/openfoam created after plan_case; W14-8 shared thermal/cfd helpers;
> W14-9 RunOutcome.check_mesh typed summary + CLI mesh prints it; W14-10 use_in_report
> validates before write + cleans orphan PNG; W14-11 foamToVTK -case explicit;
> W14-12 fake-OpenFOAM images=true report integration test; W14-13
> ThermalSummary.energy_balance_w additive + report/CLI row; W14-14 CI headless
> no-default-features job; W14-15 natural numeric viewport image order; W14-16 info.
> Additive notes: contracts §15 RunOutcome.check_mesh, §12.3 energy_balance_w; GUI
> OverlayFlags/capture_colors/capture_image/update_*_with_capture. Tool-gated
> OpenFOAM/gmsh/wgpu runs pending CI. Post-remediation gates green (fmt, clippy
> workspace + features, workspace tests, CLI no-default-features).

> **2026-12-19 wave-13 complete + reviewed + remediated (2/2 tasks):** M1-35, M2-17 done.
> Review: two axes (0 high, 3 medium, 5 low, 1 info — `docs/code-review-findings.md`
> "Wave 13 re-review"); all fixed: W13-1 CLI report tests cfg-gated for pdf-off
> (`--no-default-features --test cli_report` green + PDF-off assertions); W13-2
> config-aware report APIs (`build_report_data_with_config`,
> `regenerate_report_with_config`, `regenerate_report_from_results`, `report_formats`)
> threading RunOptions.config_dir and CLI `--config` into reports; W13-3
> `ReportError::io(path,..)` path context across report errors/logs/summaries; W13-4
> tests for images=false, non-empty format override, FAIL+report, CLI empty-format/FAIL
> regeneration/PDF-off; W13-5 shared report_formats/single-load CLI; W13-6 report
> fixture moved to fema-testkit (gmsh script cross-crate duplication documented);
> W13-7 mtime-flake assertions removed; W13-8 write_report_images single-arg +
> unique_formats/relative_path/traversal unit tests; W13-9 "nothing written" vs
> "partial success" wording. Contracts §14/§15 updated with additive config-aware
> report APIs. Notes: M1-35 unrun locally (no gmsh); pdf feature forwarding
> cli→pipeline→report with Unavailable stub; manifest.report_files lists
> report/report.{html,pdf}; fema report empty formats no-op. Post-remediation gates
> green (fmt, clippy workspace+features, workspace tests, CLI no-default-features).

> **2026-12-19 wave-12 complete + reviewed + remediated (2/2 tasks):** M1-31, M2-18 done.
> Review: two axes (0 high, 2 medium, 9 low — `docs/code-review-findings.md` "Wave 12
> re-review"); all fixed: W12-1 `RunOptions.config_dir` + CLI `--config DIR` threaded
> through run/mesh with config-dir material tests; W12-2 additive
> `solve_modal_with_stats` (single model build, real SolveStats, assemble_s scope
> aligned, factor_s=0 documented, pipeline uses directly w/ measured nonzero timings,
> contracts §10/§12.3/§15 updated); W12-3 participation/post-solve in reported Solve
> stage with `"participation"` progress + ctx.check cancellation; W12-4 contracts §12.4
> `modal.pvd` + manifest.vtk_files PVD clarification; W12-5 FAIL-verdict CLI test +
> `run_options` forwarding tests; W12-6 orientation-on/off diff test + modal vtk=false
> test; W12-7 reactions table prints centroid note + `about [m]`; W12-8 test renames;
> W12-9 shared `write_results` helper; W12-10 tolerance rationale comments; W12-11
> README graph cli→post. Notes: modal pipeline writes `vtk/modal.pvd` alongside mode
> VTUs; modal SolveStats factor_s=0 (eigen factorization folded into solve_s);
> `--no-report` effect lands with M2-17. Post-remediation gates green: fmt, clippy
> workspace + feature compiles, 74 test suites 0 failures, CLI `--no-default-features`,
> no `.snap.new`.

> **2026-12-19 wave-11 complete + reviewed + remediated (4/4 tasks):** M1-29, M2-05,
> M2-22, M4-13 done. Review: two axes (0 high, 2 medium, 6 low, 1 info —
> `docs/code-review-findings.md` "Wave 11 re-review"); all fixed: W11-1 `StopAfter::Solve`
> threaded through dispatch/run_structural_static (solve-only returns summary None, no
> post/writes; test added); W11-2 checked `modal_result_set`/`modal_summary` APIs take
> `Arc<Mesh>`, real MeshStats/SolveStats, return Result with full length/node validation
> (no default-stats path/deep clone; mismatch + Arc-share tests); W11-3 contracts §12.2
> `MODE_SHAPE_MAG` row added; W11-4 plate flexural selector uses true M-weighted
> `u_zᵀMu_z/uᵀMu`; W11-5 entity-aware BC/load group targeting (face vs volume groups,
> VolumeHeat constraints/prefill rejection); W11-6 visible vector units (`m/s`, `N`,
> `m/s²`); W11-7 CFD wrong-physics load note says delete; W11-8 shared
> `panels/common.rs` widgets/path/test helpers across bcs_loads/materials/analysis/
> properties; W11-9 `group_from_selection` refreshes validation. Notes: M2-05/modal API
> signature amended per W11-2 (callers/tests updated; M2-18 should use checked API with
> real stats); M2-22 SS recipe overrides resolved edge group nodes + β2=4.6941
> documented; M4-13 covers CFD BCs too. Post-remediation gates green: fmt, clippy
> workspace + feature compiles, 72 test suites 0 failures, CLI `--no-default-features`,
> no `.snap.new`.

> **2026-12-18 wave-10 complete + reviewed + remediated (18/18 tasks; M2-04 done
> early in wave 9):** M1-27, M2-04, M2-21, M2-23, M2-24, M3-11, M3-13, M3-14, M3-15,
> M3-16, M3-17, M3-20, M4-11, M4-14, M4-19, M4-20, M4-22, M5-19 done. Review: two
> parallel axes (2 high, 5 medium, 9 low, 3 info — `docs/code-review-findings.md`
> "Wave 10 re-review"); all actionable fixed: W10-1 mounted tree_selection property
> panel host (`panels/properties.rs`) reaching Groups/Mesh/CFD/etc.; W10-2 RBE3
> degeneracy criterion changed to scale-free `λ_min(J) < 1e-12·λ_max(J)` + 0.02 m
> face test, loads.rs helper fixed, M2-23 restored to testkit 0.2×0.02×0.02 m
> unchanged errors (−1.27%/−1.30%, mutual 0.03%, convergence 2.378→1.274→0.903%);
> W10-3 Elmer radiation ignore explicit M3-20 opt-in reasoning + dup import removed;
> W10-4 overlay/streamline cache keys include result/skin identity + cleared on
> step/field; W10-5 groups errors surfaced + case-insensitive volume names; W10-6
> CFD selector exposes Cell/patch fields with spatial-grid sampling + aggregated
> patch names; W10-7 streamline scalar location/entity guards + Cell pressure
> sampling; W10-8 closed streamlines closing segment; W10-9 fema-post strict skin
> offsets + `remap_skin_to_internal_points` helper adopted by GUI/public scene
> helpers, contracts §12.6 updated; W10-10 mesh refine docs/positivity; W10-11
> fema-testkit dev-dep; W10-12 transient_result_set LengthMismatch validation;
> W10-13 shared math/colormap/field helpers + validation tests/common; W10-14
> tightened corrupted-SIF assertion; W10-15 ccx GP mapping assumption documented +
> first-real-ccx CI plan; W10-16 residual time propagated + M5-18 blocker documented
> (pipeline CFD stage remains wave 14); W10-17 CFD validation/plan cached + spatial
> grids; W10-18 stale GUI docs; W10-19 tool-unverified items recorded. Additive
> contracts: §16 streamline_cache/animate_hz/show_original/VectorSettings/
> StreamlineSettings/JobState residual fields + residual time accessors; §12.6
> strict skin + remap helper. Notes: M2-24 convergence min rate 0.3; M3-16 depth
> 6.5√(α t_end); M3-15 τ fit on CN; M3-20 radiation case ignored per task with
> transient fallback + flow comparison omitted; M1-27 adds fema-mesh dep; M3-11 PVD
> ParaView `timestep`; M5-19 adds fema-cfd dep. Post-remediation gates green: fmt,
> clippy workspace `-D warnings`, feature clippy (test-openfoam/test-wgpu/
> test-gmsh,test-calculix,test-elmer), 69 test suites 0 failures, CLI
> `--no-default-features`; no `.snap.new`. Tool-gated runs pending CI (no
> ccx/gmsh/elmer/openfoam/wgpu locally).

> **2026-12-18 wave-9 complete + reviewed + remediated (17/17 tasks done; M2-04 done
> early from wave 10):** M1-17, M1-32, M1-33, M1-34, M2-03, M2-04, M2-07, M2-09, M2-20,
> M3-07, M3-09, M4-05, M4-08, M4-09, M4-16, M4-18, M5-15, M5-17 done. Review: two
> parallel axes (0 high, 6 medium, 12 low, 1 info — `docs/code-review-findings.md`
> "Wave 9 re-review"); all actionable findings fixed: W9-1 `fema-testkit` dev-dep +
> `require_tool(Tool::OpenFoam)` in all 8 gated tests; W9-2 `plan_case` compressible
> inlet-temperature validation with case/entry path; W9-3 material names in orthotropic
> errors; W9-4 `free_free` modal panel checkbox/round-trip; W9-5 per-triangle radiation
> emissivity from owning tet material; W9-6 stale docs/comments + completed STATUS
> M1-17/M1-32 rows; W9-7 RBE2 setup errors carry load/group + early degenerate check;
> W9-8 shared tet-material + radiation-linearization helpers; W9-9 deterministic
> cfg(test) worker gate in job tests; W9-10 contracts §9.5 amended (up-to-6 negative-
> shift retries + eigen roundoff floor); W9-12 contour guards reject unstructured/
> Element/Cell/out-of-range fields with neutral colors + note; W9-13 gated rhoSimpleFoam
> subsonic smoke added (compiles); W9-14 ambient first-thermal-BC-per-face ownership +
> fema-core overlap validation (`bc[i].group`); W9-15 uniform t=0 snapshot/probes with
> Dirichlet from t=0+; W9-16 participation physical resolution documented (93.3% is the
> exact 3-mode bar-theory ceiling; lateral mass-fraction <1e-4 + ratio <5e-2);
> W9-17 coarse 1×1×2-cell rod test (12 Kuhn Tet10; literal 2-tet prismatic infeasible);
> W9-18 internal `location_in_mesh` strict inside-shell parity-ray validation;
> W9-19 `foamToVTK -ascii -latestTime`. W9-11 (real-ccx fixture confirmation) recorded
> and deferred to M2-21 gated CI (no ccx locally). Additive docs: contracts §16
> `AppState.log_auto_scroll` (M4-16), §13 `validate_patch_consistency` (M5-17), §9.5
> modal retry amendment (W9-10). Resolutions: M5-17 `p_ref` uses existing
> `[cfd.reference].pressure` (no new `[cfd] pressure_ref`); compressible energy file
> `0/T` with `fvSchemes div(phi,h) limitedLinear` (sensibleEnthalpy) + explicit
> `transonic false`; internal `plan_case` box padded one `background_size` cell; empty
> leftover `part`/`walls` omitted; M2-09 `add_rbe2` takes node coordinates. Post-
> remediation gates green: fmt, clippy workspace `-D warnings`, feature clippy
> (test-openfoam, test-wgpu, test-gmsh+test-calculix), 60 test suites 0 failures, CLI
> `--no-default-features`; no `.snap.new`. Unrun locally (tools absent): M1-34 Kt
> numerics (gmsh), M2-20 real-ccx fixture, M5-17 compressible smoke (OpenFOAM),
> M4-18 GPU smoke (wgpu).

> **2026-11-18 wave-8 review + remediation:** wave 8 (11 tasks) implemented, reviewed
> (0 high, 4 medium, 7 low, 9 info — `docs/code-review-findings.md` "Wave 8 re-review"),
> and all actionable findings fixed: fema-core spawn retry on ETXTBSY (fd-inheritance
> race, rust#114554 — flaky gmsh/elmer stub tests root-caused); fema-gui AppState::for_tests()
> hermetic seam (real-config reads removed), log-y default on, single-point probe layer,
> fluid_properties override kept, show_edges decoupled from scene gen, SkinMesh/base-scene
> cache by mesh identity, drag footnote/probe-visibility/output-time dedupe/doc syncs;
> fema-structural hook → Result + rbe3 debug_assert; fema-thermal newton NPD remap;
> fema-validation byte_order guard + shared NSET/ELSET registry; fema-pipeline stale allow
> dropped. Docs: README D9 corrected to centroid-transfer form; contracts §10 gained
> rbe3_traction, §16 gained the five additive AppState fields.

> **2026-11-18 wave-7 review + remediation:** wave 7 (18 tasks) implemented, reviewed
> (0 high, 5 medium, 6 low, 11 info — `docs/code-review-findings.md` "Wave 7 re-review"),
> and all actionable findings fixed: fema-gui (materials fallback to builtins + log mirror,
> stale save-confirm, anim request_repaint, with_case side-effect-free + gui_config_override,
> WGSL zero-normal guard, scene_version on step/field select); fema-cli/pipeline (--config
> plumbing into check + tool paths, exit-3 coverage); fema-fem/thermal/structural (guarded
> material index + MaterialTableIndex, shared PRESCRIBED_VALUE_TOLERANCE, shared Line3 rule);
> fema-validation (0-based case indices in Elmer errors, Body-Force gap comment);
> fema-report report_library fallback to builtins (orchestrator). contracts §15 note updated
> (check core → fema_pipeline). Recorded-only: S10–S12, N5–N11.

> **2026-11-17 wave-6 review + remediation:** wave 6 (18 tasks) implemented, reviewed
> (0 high, 1 medium, 8 low, 11 info — `docs/code-review-findings.md` "Wave 6 re-review"),
> and all actionable findings fixed: fema-post `(Tet10, Point)` field sizing + step-dir
> `unique_dir_name`; fema-gui `AppState.quality` per §16 + canonicalized recent files;
> fema-cfd forceCoeffs path comments + `.dat` tokenizer stray-paren/bare-paren handling
> + checkMesh verdict doc; fema-geometry `require_tool` unification; fema-thermal
> `InvalidInput` taxonomy + doc link; README CLI `FEMA_LOG` note. Recorded-only: N4/N6/N7,
> S7/S9–S13. Workspace green after remediation (fmt, clippy `-D warnings`, all suites 0 failures).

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
| M0-08 | done | Case::to_toml_string/save (atomic), toml_edit inline-table groups, bit-exact float round-trip; 10 round-trip tests |
| M0-09 | done | Progress events, sinks, CancelToken, RunContext; ToolPaths minimal until M0-10 |
| M0-10 | done | FemaConfig + ToolPaths::detect/detect_with (env > config > which), require with actionable messages, version probes |
| M0-11 | done | run_streaming with process-group kill, log tee, ProgressEvent::Log; ProcessOutput.pid added (documented additive ext) |
| M0-12 | done | Structured box Tet10 mesher with double-grid quadrature, Kuhn split, CAD face/curve/vertex tags |
| M0-13 | done | Parametric-space annulus via box_mesh + cylindrical map_nodes, 1% chord-volume benchmark, all 6 face tags |
| M0-14 | done | assert_rel, observed_rates/assert_convergence, require_tool (ToolPaths::detect().require exists), 11 analytic fns, cases builders validated against Case::validate; 61 tests |
| M0-15 | done | §12.1–12.4 results/names/summary/store; all Summary types home in fema-post (incl. GroupReaction/SolveStats/etc.); bitwise LE round-trip; StoreError paths; 55 tests |
| M0-16 | done | ResolvedGroup/ResolvedGroups/resolve_groups with tag pre-indexing, implicit all, jaro-winkler suggestions; 7 tests |
| M0-17 | done | contracts §4.3/§4.4: resolve_materials/AssignError + FemInput in fema-core; 12 integration + 4 in-module tests; inline-overrides-library warn, Overlap/Unassigned/TooMany checks |
| M1-01 | done | Tet4/Tet14 and Tri3/Tri6 quadrature with full polynomial-exactness tests |
| M1-02 | done | Tet10 n/dn with compile-time edge-table derivation, Kronecker/PoU/FD/linear-field tests |
| M1-03 | done | Tri6 n/dn/Tri6Point/tri6_point, crate-root re-exports, flat/curved patch tests |
| M1-04 | done | Tet10Point/tet10_point/tet10_volume (tet14), gather, FemError::at_elem pinned by test |
| M1-05 | done | DofMap/builder with Free/Prescribed/Linear, virtual DOFs, conflict tests; FemError extracted early (M1-04 owns it) |
| M1-06 | done | Two-pass parallel SparsityPattern::build with per-thread markers, linear-dof masters, symmetric+diagonal box test |
| M1-07 | done | AtomicU64 CAS parallel assemble/element_residual/spmv, rayon chunks + cancellation, missing-pattern panic; 11 tests |
| M1-08 | done | SparseFactor (faer SP LLᵀ / general LU), SparseFactor::solve_many_in_place, LinearOperator trait; tests |
| M1-09 | done | fema-fem integrate.rs: face/volume/line consistent-load integrators + FaceSetGeometry (area/centroid/polar); 13 tests; scalar-volume variant warns+skips bad tets (no error in signature) |
| M1-10 | done | isotropic_d, Voigt helpers, ElasticityTable, StructuralError; ElementMaterials local per §4.3 until M0-17 |
| M1-11 | done | fema-structural b_matrix(dndx) -> SMatrix<f64,6,30>, engineering shear, §10 table checked entry-exact; 5 tests |
| M1-12 | done | element_stiffness(coords, d) 30×30 tet4 rule, symmetrized, InvalidInput/NegativeJacobian; analytic nodal-force patch test; 9 tests |
| M1-13 | done | build_supports(input, &mut DofMapBuilder) -> SupportMap; Fixed/Pinned, first-BC-wins owner, empty/unknown-group errors name bc[i]; 8 tests |
| M1-14 | done | load_vector (force by area/per-length/per-vertex, pressure −p·n_out, gravity ρ·a w/ per-element density pre-resolve, remote→Unsupported match arm) + structural_mass; **StructuralModel/RemoteCoupling bootstrapped in model.rs for M1-15**; 16 tests |
| M1-15 | done | build_model (DofMap→supports→apply_rigid_couplings hook→pattern→ElasticityTable) + solve_static (parallel assemble, Cholesky, expand, D14 warn >1.5e6, NotPositiveDefinite→Unconstrained w/ rigid-body hint, SolveStats timings); uniaxial patch test 1e-9; 3 integration tests |
| M1-16 | done | recover_stress_strain (per-element tet4 B·u/σ=D·ε, corner extrapolation 1.92705/−0.30902, mid-edge avg, unweighted nodal mean D15, unaveraged max vM) + **fema_fem::extrapolate shared helper (additive)** with fema-thermal flux.rs refactored onto it; 11 tests |
| M1-17 | done | reactions.rs: reactions(input, model, solution) → GroupReaction per supported group (force = residual −K·u + f_ext at owned support DOFs, moment about group node centroid, equilibrium ratio/warn at 1e-6); tests: uniaxial patch force −1000 N, cantilever moment −20 N·m about y, unsupported load warns/empty, equilibrium_ratio math, length mismatch error |
| M1-18 | done | von Mises, trigonometric principal stresses, equivalent strain, SF, extrema |
| M1-19 | done | vtu.rs: write_vtu_tet10/unstructured, write_pvd, write_result_set_vtk (Base64+Ascii); **wave-5 review findings 1–3 fixed** (format_version check, field-name collision rejection both directions, offsets monotonicity); VtkError added; 17 lib + 13 integration tests |
| M1-20 | done | MSH 4.1 ASCII parse/parse_msh/write_msh_tet10 with sparse tags, parametric nodes, entity relations; box_mesh roundtrip |
| M1-21 | done | import_snippet/preview script/run_gmsh (Error-line classifier, streaming, cancellation), prepare_geometry_file, GeometryKind; 2 test-gmsh-gated |
| M1-22 | done | STL read (merged verts), check_watertight report, scale + flip logic, binary writer; module + integration tests |
| M1-23 | done | load_geometry/model_from_msh (tri3 faces, GeoEdge chains, $Entities adjacency, D8 .msh path), save/load_json; fixture + test-gmsh STEP test; **review finding 4 fixed** (available_parallelism via default_thread_count, rayon dep dropped); GeometryError::Json added additively |
| M1-24 | done | mesh_script(case, snippet, threads): Mesh.* block + Distance/Threshold refine fields + Min background; MeshGenError; 8 tests w/ inline insta snapshots |
| M1-25 | done | generate_mesh (prepare_geometry_file → mesh.geo → run_gmsh -3 → convert → normalize/validate, D8 .msh path) + mesh_from_msh (type 11/9/8/15 blocks, GMSH_TET10_TO_FEMA from fema_core::topology, node pruning); fixtures + test-gmsh STEP/STL tests; 9 convert + 3 mesher tests |
| M1-26 | done | element_quality/quality_report (q = √2·6V/(ℓaℓbℓc) min over corners, ratio over 4 Gauss + 10 node points), histogram, warnings; MeshQualityReport re-exported from fema-post; 8 tests |
| M1-27 | done | results.rs: static_result_set(FemInput, Arc<Mesh>, &StaticSolution, &NodalStressStrain, Vec<GroupReaction>, Option<&MeshQualityReport>) → ResultSet (step static/Static; fields displacement(3), displacement_magnitude, stress(6), strain(6 tensor shear = γ/2), von_mises, principal_stress(3), equivalent_strain, safety_factor (min yield/σvm over adjacent tets), material_id(Element), optional element_quality(Element)), Summary::StructuralStatic (extrema at node coords, reactions, remote_points, structural_mass, MeshStats, SolveStats, min_safety_factor/pass; no-yield omits SF + none); fema-mesh dep added for per-element quality; uniaxial patch test (vm=1e5, SF=2500, pass, XMAX max disp, shear γ/2) + no-yield + quality + length mismatch tests |
| M1-28 | done | fema_pipeline::run/run_loaded (LoadCase validate → ResultsDir + case.toml copy + FileLogSink [12.345s] [mesh] format → mesh stage w/ MeshTags re-validation → dispatch w/ local rayon pool, all analysis arms "not implemented yet", CFD skips); Prepared struct; 13 tests |
| M1-29 | done | pipeline/src/structural.rs + stages.rs dispatch arm: solve_static → recover_stress_strain → reactions → static_result_set (Arc<Mesh> clone) → ResultsDir::write_result_set, conditional [output].vtk (base64 vtu write + manifest vtk_files), PostProcess/WriteResults stages + StageTimingSink recording nested Assemble/Solve/post/write timings; tests/pipeline_static.rs: uniaxial bar max displacement 5e-7 (1e-6 rel, 2 mm×2 mm section documented) + vtk/static.vtu + manifest fields + stage order, vtk=false, cantilever gravity reactions = −weight; pipeline_mesh placeholder switched to modal |
| M1-30 | done | clap CLI (6 subcommands, -v/-q), ConsolePrinter ProgressSink (stages/spinner/residual throttle), Ctrl-C double-press, fema check ✓/✗ checklist + tool gating; exit-code map (PipelineError wiring noted for M1-28); 16 tests |
| M1-31 | done | CLI commands/run.rs + mesh.rs wired to fema_pipeline::run (StopAfter::All/Mesh); clap run options --threads N (positive), --results-dir DIR, --no-report (Some(vec![]) override for M2-17); print_summary(all Summary variants: static mm/MPa/SF PASS|FAIL/reactions/remote_points, modal table Hz+fractions, thermal K/°C/flows/probes, cfd iters/force/Cd/Cl/Δp/y+); mesh quality report Elements count/min/avg/10-bin histogram/warnings yellow; main exit_code maps PipelineError Validation/Case→2, Tool→3, Cancelled→130; tests/cli_run.rs assert_cmd (run PASS, mesh Elements 120, --results-dir/--threads/--no-report, invalid→2, threads 0→2); check.rs stale stub test removed; fema-post dep + fema-geometry/fema-testkit dev-deps W12-1/5/7/8: --config DIR wired via RunOptions.config_dir (shared run_options helper), FAIL-verdict exit-0 test, reactions about column, renamed tests. |
| M1-32 | done | tests/structural_cantilever.rs: release-mode benchmark vs Timoshenko beam theory (deflection 0.73 %, midspan bending stress 0.07 % at finest; assert_convergence rates ≥1.5), coarse debug smoke; 2 gated-by-release tests |
| M1-33 | done | tests/structural_lame.rs: quarter annulus [2,4,1]→[16,32,1], plane-strain rollers, inner pressure; u_r(ri) & σθ(ri)/σθ(ro) vs Lamé, release benchmark + debug coarse smoke; assert_convergence ≥1.5; **passes in release** |
| M1-34 | done | tests/structural_plate_hole.rs (gated test-gmsh): OCC script writes plate.step (Box 0.1×0.1×0.002, Cylinder r=0.005, BooleanDifference), load_geometry face classification (hole x²+y²=r², flats by centroid/normal), steel case, pinned symmetry supports, Pressure −1e7 on x=0.1; fema_mesh::generate_mesh size=0.004 + hole refine 0.001/0.0005/0.00025; Kt=max nodal σxx hole/σ0 asserts 2.85≤Kt≤3.15 finest + monotone |Kt−3|; require_tool(Tool::Gmsh); dev-deps fema-geometry/fema-mesh added. NOT RUN locally (no gmsh): numerical Kt unverified until CI/gmsh |
| M1-35 | done | tests/e2e_gmsh.rs (test-gmsh gated, require_tool(Tool::Gmsh)): OCC scripts generate STEP box 0.1×0.02×0.02 and mm STL (stl_scale 0.001), load_geometry face tags classify x≈0 fixed / x≈max load; writes steel cantilever case (force (0,0,−100), size 0.004); runs fema check/mesh/run asserting exit 0 + summary max disp within 5% of PL³/(3EI); broken STL (drop facet) → exit ≠0 + stderr "not watertight"; compiles under feature, unrun locally (no gmsh) |
| M1-36 | done | .github/workflows/ci.yml: added `gmsh` job (ubuntu-latest, timeout-minutes 60, installs gmsh + GUI deps for fema-cli, prints gmsh --version, rust cache, release tests for fema-geometry/mesh/pipeline/cli/validation with per-package test-gmsh features via --features pkg/test-gmsh,...) and `validation` job (release fema-validation tests, timeout 60, cache); existing jobs intact; YAML validated with PyYAML, package-qualified features confirmed via cargo metadata; gmsh unrun locally |
| M2-01 | done | element_mass (tet14, node-major 30×30), FemError::InvalidInput added additively for ρ ≤ 0; rigid-translation/PD/rank-10/two-tet tests; row-sum identity documented (−ρV/20 corners, ρV/5 mids — task sketch was fuzzy); 7 tests |
| M2-02 | done | Shift-invert Lanczos with CGS2 reorthogonalization, SPD→LU fallback, restart breakdown handling, 8 tests |
| M2-03 | done | solve_modal: build_model(!free_free) + ModalSolution (freqs, raw λ, mass-normalized expanded modes, participation, total_mass, rigid flags; MissingDensity/Eigen error variants); **shift retry ×100 on NotConverged for negative shifts** (tiny default shift makes K−σM ill-conditioned for free-free; free-free with σ0 stalled at res ~1e-6); **schema additively gained `[modal] free_free`** (+ is_false skip, updated 3 literals); eigen.rs: roundoff floor 1024·eps·‖K‖_F·‖φ‖ for numerical null pairs (rigid modes); 3 tests W9-17: coarse 1×1×2-cell rod test within 10% added (12 Kuhn Tet10; literal 2-tet prismatic rod infeasible, documented). |
| M2-04 | done | participation.rs: Γ_d = Σ_e ρ∫N·φ_d dV (tet14) → effective_mass = Γ², fraction = m_eff/total_mass, cumulative running sum; 2 tests (completeness 2% on 1×1×8 64 modes; bar-theory 8/π² first axial mode + 93.3% three-mode cumulative; lateral fractions < 1e-4) W9-16 resolution: 93.3% is the exact 3-mode bar-theory cumulative ceiling 8/π²·(1+1/9+1/25); >95% impossible; lateral acceptance is mass fraction <1e-4 + Γ_y/Γ_x <5e-2 (asymmetric Kuhn split coupling), documented in module docs. |
| M2-05 | done | results.rs modal_result_set/modal_summary: per-mode steps mode_001… with label `Mode N — F Hz` (one decimal; scientific {:.3e} above 1e4) + ` (rigid)` suffix, MODE_SHAPE (Node,3) + MODE_SHAPE_MAG (Node,1), display-normalized max magnitude 1 (zero mode safe), participation in ModalSummary only, MeshStats/SolveStats; fema_post::names MODE_SHAPE_MAG added; tests 2-mode fixture fields/labels/normalization/rigid/scientific/zero + serde JSON + ResultsDir VTU per mode integration (mode_001.vtu/mode_002.vtu). Note modal_result_set embeds default SolveStats (call modal_summary with real stats) W11-2: signature amended to modal_result_set(input, sol, mesh: Arc<Mesh>, mesh_stats, solve) -> Result<ResultSet, StructuralError> (+ checked modal_summary); real stats, Arc share, length validation. |
| M2-06 | done | orthotropic_d (compliance inversion, PD validation) + rotate_d with Bond matrix verified against tensor rotation |
| M2-07 | done | ElasticityTable::new → resolved_d: isotropic_d / orthotropic_d + rotate_d(orientation.rotation()) w/ warn when no orientation; d_of_material now orthotropic-capable; InvalidMaterial on bad axes; 4 tests (iso-equal card, mixed iso+ortho bar == all-iso & bar theory, E1∥z vs no-orientation, parallel-axis error); static driver already indexed table by tet_material[e] W9-3: InvalidMaterial enriched with material name in resolved_d/d_of_material. |
| M2-08 | done | rbe3_traction + Remote/Distributing arm in load_vector; **DEVIATION (physics): task formula t=F/A+(J_c⁻¹M)×(x−c) does not equilibrate for off-face c** — implemented moment transfer to patch centroid (M = M_c + (c−s)×F), exact equilibrium for every remote point; DegenerateRemoteGroup added; disjoint-patch union-find warn; debug-assert equilibrium; 11 tests W10-2: RBE3 inertia criterion now scale-free λ_min/λ_max < 1e-12 (0.02 m face accepted; sliver rejected; remote_input helper fixed to avoid implicit all). |
| M2-09 | done | rbe2.rs: add_rbe2 (6 virtual dofs u0+θ, tie u(x)=u0+θ×(x−c)); rbe2_loads (equivalent nodal forces f=B(BᵀB)⁻¹[F;M_c], Bᵀf=[F;M_c], pure moment net force 0); apply_rigid_couplings registers RemoteCoupling + RbeConflict{load_index,node}; loads.rs rigid branch; static_solve fills RemotePointResult from virtual dofs; 6 unit + 2 load-vector + 3 integration tests. Additive signature: add_rbe2 takes node coordinates `&[Vec3]` (needed for tie coefficients) W9-7: setup errors carry load[i]/group; degenerate non-collinear check before builder mutation. |
| M2-10 | done | 15 handbook built-ins in embedded TOML, case-insensitive lookups, BUILTIN_NAMES + range tests |
| M2-11 | done | MaterialLibrary::load_user(dirs) merge-onto-builtins (case-insensitive override + warn), fema materials list/show w/ --config flag; broken file → exit 2 w/ path+span; 13 tests. NOTE carried for M1-28: pipeline must use the merged library (load_default/load_user), not builtin() |
| M2-12 | done | Colormaps (Turbo table, Viridis poly, CoolWarm, Grayscale), ColorScale ticks, extract_skin with orientation check |
| M2-13 | done | render_images CPU rasterizer (z-buffer, Gouraud, legend w/ 5×7 font, 3 iso views, deformed variant), deterministic PNG; ReportError seeded; 15 tests |
| M2-14 | done | ReportData/build_report_data from ResultsDir+Case; per-kind key results, tables, Verdict; SI formatting (4 sig digits); required_safety_factor = existing [output].min_safety_factor (no schema change); 20 tests |
| M2-15 | done | write_html → report/report.html; minijinja template w/ inline CSS, base64 data URIs, badges, 50 MB warn; ReportError::Template added; 8 tests + insta snapshot |
| M2-16 | done | write_pdf via typst-as-lib 0.15 + typst-kit-embed-fonts, report/report.typ intermediate kept, typ_escape, images via static resolver; pdf feature default on, --no-default-features → Unavailable; flate2 zlib-rs pinned workspace-wide for snapshot determinism; 7 tests, PDF verified w/ pdftotext |
| M2-17 | done | report_stage.rs: regenerate_report(results_dir, formats, ctx) reads case.toml + ResultSet → build_report_data → render_images (if [output].images) into report/images/ → write_html/write_pdf per deduped formats → update manifest.report_files; PDF failure non-fatal (tracing::error!, StageFinished summary note/log, HTML kept, Ok); stages.rs wires report after StopAfter::All honoring RunOptions.report override + [output].report, Stage::Report timing; fema report CLI reads case.toml formats, prints written paths, exit 0 even FAIL verdict / PDF failure; pdf feature forwarding added; tests pipeline_report (HTML+PDF/images/manifest/stage, offline regen untouched artifacts, empty/override skip, injected PDF failure, --no-default-features PDF-off) + cli_report (run reports + offline fema report + --no-report); check.rs stub test replaced |
| M2-18 | done | pipeline/src/structural.rs + stages.rs: structural.modal arm solve_modal → modal_result_set (W11-2 checked API, real SolveStats from build_model + captured Assemble/Solve timings) → ResultsDir write + manifest + per-mode VTK (vtk/mode_001.vtu… + modal.pvd) respecting [output] vtk; StopAfter::Solve skips post/writes; ctx stages per phase; early fema-core validation modal.modes ≥1, modal.shift_hz >0 (case_validate tests); tests/pipeline_structural_modal.rs: fixed-base 6-mode rod VTUs/summary ascending positive + manifest/stages, M2-03 1×1×4 rod axial <5% via participation, solve-stop no writes, validation errors, static orthotropic rotated + rigid remote load end-to-end with summary.json remote_points; pipeline_mesh placeholder switched to thermal.steady W12-2/3: uses additive solve_modal_with_stats (single build, real stats, participation stage/cancel); W12-6 orientation+vk=false tests; W12-9 shared write_results. |
| M2-19 | done | write_inp: C3D10 unpermuted (**task text's "same as Gmsh" wrong** — ccx C3D10 mid-edge order = our §2.1; gated test validates vs solve_static), S# = our local face+1, **pressure exported +p unchanged (task said −p; ccx P positive = compressive into element = our convention)**, *DLOAD GRAV, CLOAD from load_vector, NSET/ELSET/ORTHO+ORIENTATION (pending real-ccx verification by M2-20), snapshot + parse-back + gated tests |
| M2-20 | done | run_calculix via run_streaming/Tool::CalculiX (Stage::Solve, `<job>.ccx.log`, exit 201 → Input w/ stderr, stale .dat removed before run, MissingOutput/DatParse/Read/Process/Tool errors); .dat parser by header keywords → displacements Vec<Vec3>, stress Voigt [xx,yy,zz,xy,yz,xz] raw GP order + 1-based gp_elems, forces ignored; write_inp adds `*EL PRINT, ELSET=Eall`/S (deck snapshot updated deliberately); synthetic format-accurate fixture tests/fixtures/calculix_static.dat (hand-computed cantilever values; pending confirmation by real ccx run); 10 parser/runner unit tests + gated cantilever parse test; modal *FREQUENCY future work W9-11: fixture provenance + pending real-ccx confirmation recorded in calculix.rs; replacement/tested-ccx-version confirmation deferred to M2-21 gated CI (no ccx locally). |
| M2-21 | done | tests/calculix_crosscheck.rs (test-calculix gated; plate case also test-gmsh): cantilever box (max displacement/max nodal 95th percentile von Mises 5%/reaction total), Lamé cylinder internal pressure (hoop stress + radial disp), plate-with-hole gated (shared .msh → write_inp), corrupted deck → ccx 201 → CalculixError::Input; requires_tool(Tool::CalculiX); comparison tables; compiles under feature, ccx/gmsh absent locally |
| M2-22 | done | tests/modal_benchmarks.rs: free-free box 6 rigid modes (0..1.85e-3 Hz) before first elastic 2626 Hz; cantilever L/h=10 f1/f2 ref 417.758/2618.047 Hz errors 1.47%/1.33% (f1 strictly decreasing rates 4.46,4.37,0.65; f2 one allowed non-improving step documented, increments converge), M-orthogonality 2.6e-16/4.4e-16; SS plate t/a=0.05 flexural f1 ref 1229.287 Hz error 0.65% (one allowed non-improving step, increments converge); SS recipe: perimeter nodes at z=t/2 z-pinned via group node override + 3 in-plane constraints at corners + flexural vertical-KE fraction >90% (documented); heavy tests release-gated, free-free/coarse smoke debug; release run 4/4 passed; f2 reference uses Euler–Bernoulli β2L=4.6941 (task literal 6.267²/(2π) typo documented) |
| M2-23 | done | tests/remote_moment_benchmark.rs: 0.5×0.05×0.05 m cantilever 4 layers through thickness, pure moment M=(0,10,0) distributing (M2-08) vs rigid (M2-09): theory errors −1.27% / −1.30% (within 3%), mutual 0.03% (within 2%), root stress −0.01% at x=L/4, offset load (F·d) vs force+moment superposition 0.00%, reactions balanced 1e-6, distributing 3-refinement errors 2.378%→1.274%→0.903%; geometry restored to testkit 0.2×0.02×0.02 m after W10-2 fixed RBE3 criterion to eigenvalue ratio (same errors) |
| M2-24 | done | tests/orthotropic_benchmark.rs: 30° rotated isotropic-equivalent orthotropic bar via Case TOML inline material+orientation round-trip → max |u diff|/max|u| = 4.55e-12 (<1e-3); genuine orthotropic E1=150 GPa, E2=E3=10 GPa axis1 along z, z-compression vs F·L/(E1·A): errors 0.07%→0.04%→0.03% (within 3%) + convergence |
| M2-25 | done | .github/workflows/ci.yml `calculix` job: D18 schedule/workflow_dispatch gate, ubuntu-latest, timeout-minutes 45, continue-on-error false, rust-cache; apt install calculix-ccx + gmsh; prints `(ccx --version || ccx -v) 2>&1`; runs `cargo test --release -p fema-validation --features test-calculix,test-gmsh`; YAML/shell validated; first CI run pending (ccx/gmsh absent locally) |
| M3-01 | done | conductivity_tensor (isotropic k·I / orthotropic Rᵀdiag(k)R, rotate_d convention) + element_conductivity (tet4, row-sum debug_assert); ThermalError::MissingProperty/InvalidOrientation added; 11 tests. NOTE: task text's "Rx(90°) swaps K[0,0]/K[2,2]" is mathematically impossible (Rx commutes with diag(10,1,1)); test uses the M2-06 axis-1→+Z rotation instead — flagged for the author |
| M3-02 | done | element_capacity (tet14, ρ·c_p per contract signature; property resolution = M3-07); closed-form barycentric-moment reference, PD, invalid-input via FemError::DofConflict (only free-form variant — noted); cross-crate element_mass equivalence test added; 10 tests |
| M3-03 | done | prescribe_fixed_temperature + thermal_loads (HeatFlux bc / SurfaceHeat / VolumeHeat); ThermalError::ConflictingBc/Group/Fem added; ThermalModel struct (build_thermal_model stays M3-06). DEVIATIONS: heat_flux is a BC per schema (not load); volume heat uses tet14 (integrate helper hardcodes it, documented) |
| M3-04 | done | face_mass/face_load/convection_face(+_checked), ThermalError::InvalidBc; slab steady test deferred to M3-06/M3-13 |
| M3-05 | done | radiation_face(+_checked), NegativeTemperature variant, Stefan-Boltzmann const reuse; FD tangent check 1e-4 |
| M3-06 | done | build_thermal_model + solve_steady (linear Cholesky / Newton w/ pattern reuse + per-iter refactorization, ε=0 initial guess, Underconstrained/NotConverged/Cancelled added). CONFLICT RESOLVED: task text said tol 1e-10/20 iters; binding contracts §5 [solver] defaults 1e-8 rel/30 — followed contracts. **M3-04's deferred slab-convection test FULFILLED** (two-resistance, ~0.2%); 68 lib tests |
| M3-07 | done | solve_transient (θ-scheme incremental A=C/Δt+θK; linear path assemble+factorize ONCE; radiation inner Newton on G=C(T−T_n)/Δt+θF(T_k)+(1−θ)F(T_n) w/ per-round refactorize; CN 50 K tripwire warn-once; snapshots/probes per §11). Finished in-context after agent hit usage limit: combined coef matrix fix, imports, nonlin RHS fix, test tweaks; 13 transient tests W9-15: t=0 snapshot/probes now uniform initial_temperature; Dirichlet imposed from t=0+ for step 1 (test updated); W9-8 shared linearized radiation helper. |
| M3-08 | done | recover_heat_flux (q=−k·∇T, tet4 gauss→corners via **fema_fem::gauss_to_nodes shared helper** — promoted by M1-16 in wave 7, flux.rs refactored onto it), mid-edge avg, volume-weighted nodal avg; ThermalError::LengthMismatch/KTensorIndex added; slab 1%/2% checks deferred to M3-06/M3-13; 9 tests |
| M3-09 | done | boundary_heat_flows: fixed_temperature reaction = −Σ full steady outflow residual (conduction+conv+rad−loads) at owned nodes (needed exact global balance incl. shared edge nodes), heat_flux = −q·A, convection/radiation tri6 face integrals; first-BC-wins face/node ownership; 5 tests (slab Q·V, conv=−fixed, rad balance 1%, sign, flux, length mismatch) W9-5 per-triangle emissivity from owning tet material; W9-14 deterministic first-thermal-BC-per-face ownership (resolve/loads/flows) + fema-core overlap validation bc[i].group; mixed-material/overlap tests. |
| M3-10 | done | PointLocator/ProbeLocation: uniform grid, corner-tet barycentrics + quadratic weights, nearest_node fallback; Send+Sync; 9 tests |
| M3-11 | done | results.rs: steady_result_set (step final/Steady state, TEMPERATURE Node,1 + HEAT_FLUX Node,3), transient_result_set (step per snapshot t_000000…/label t = <time> s/time some + probe histories in summary only), thermal_summary (ThermalSummary max/min extremums, final boundary GroupHeatFlows, ProbeHistory, mesh counts, solve stats, newton_iterations for radiation steady), write_thermal_result_set_vtk → vtk/final.vtu or vtk/thermal_*.vtu + thermal.pvd (ParaView timestep/group/part/file attrs); serde ResultsDir round-trip 1e-12 + PVD snapshot + summary JSON schema tests |
| M3-12 | done | pipeline/src/thermal.rs + stages.rs dispatch for thermal.steady/transient: build FemInput, pre-solve [[probe]] PointLocator validation failing fast with probe name/point, solve_steady/solve_transient, M3-11 steady_result_set/transient_result_set packaging under PostProcess, write results + thermal VTU/PVD under WriteResults honoring [output].vtk and StopAfter::Solve; fema-report thermal_section adds Probe temperatures table (name/point/final time/T); tests/pipeline_thermal.rs (steady final.vtu no pvd + heat-flow balance + report max temp, transient PVD/snapshot count/probe history, probe outside body error, StopAfter::Solve, vtk=false) + cli_run thermal steady run exit 0/report; pipeline_mesh CFD placeholder; energy balance via heat_flows (no new summary field) |
| M3-13 | done | tests/thermal_slab.rs: linear slab (1×1×N series) center T within 0.1 K, end-face flows 50 000 W/m²·A within 0.5%, zero net outflow, flux constancy across 4 refinements; quadratic volume-heat variant center within 0.1 K + profile + energy balance (affine Tet10 exact, convergence = flux constancy per task note) |
| M3-14 | done | tests/thermal_fin.rs: square-bar fin (L=0.1, a=0.004, k=200, h=50, base 400 K, convection sides+tip group), 5 axial PointLocator stations within 2 K, base Q vs 1D fin within 5% with decreasing error over [16,1,1]→[32,1,1]→[64,1,1], base-inflow = outflow within 0.5% |
| M3-15 | done | tests/thermal_lumped.rs: cube a=0.02 (Bi ≪ 0.1), center probe + convection all_faces group, 6 sample times over 2τ within 1%, monotone cooling, T→T∞, log-linear τ fit within 1.5%, CN vs BE sanity at Δt=τ/4 (documented BE effective-τ bias; τ fit on CN) |
| M3-16 | done | tests/thermal_semi_infinite.rs: step-T surface, erf profile at 3 times within 1 K (libm::erf), back-face probe within 0.01 K (depth 6.5√(α t_end), explained), surface energy absorbed vs analytic integral within 2% using M3-09 snapshot flows (t=0 singular panel handled explicitly) |
| M3-17 | done | tests/thermal_radiation.rs: radiation-only block (ε=0.8, T_amb=300, 8 Newton iters ≤10, surface T vs algebraic balance ≈1e-4 K, 0.5% energy balance); mixed radiation+convection on disjoint faces (4 iters, algebraic root, both outflows balance); ε=0 linear convection-only analytic path (0 iters); first-BC-per-face ownership respected |
| M3-18 | done | write_elmer_mesh/write_sif; **verified Elmer codes 510 (tet10) / 306 (tri6) — task text's 504/506 were wrong**; node ordering identity w/ our §2.1; Elmer Heat Flux positive-into-domain (copied as-is); `Radiation = Diffuse Gray` + `Heat Capacity` keywords verified vs HeatSolve.F90; ElmerError defined additively; SIF snapshot + 14 tests |
| M3-19 | done | run_elmer (serial ElmerSolver via run_streaming, ERROR::-line classifier w/ 30-line tail, Stage::Solve) + local minimal VTU reader (appended-raw/inline-base64/ASCII); **discovery: Elmer binary VTU is appended-raw, not base64**; SIF gains Solver 2 ResultOutput section (snapshot updated); node-order mapping; synthesized fixture pending first gated run; 52 tests |
| M3-20 | done | tests/elmer_crosscheck.rs (test-elmer gated): slab, fin, lumped transient temperature-extreme cross-checks at 2% via M3-19 Elmer runner + VTU reader; radiation case #[ignore]d with comment + transient lumped fallback; corrupted-SIF error-path test accepts parsed Elmer Log/Process errors; non-gated export-sanity fixtures; flow comparison omitted (run_elmer returns temperatures only, documented); require_tool(Tool::Elmer), not run locally |
| M3-21 | done | .github/workflows/ci.yml `elmer` job: D18 schedule/workflow_dispatch gate, ubuntu-24.04, timeout-minutes 45, continue-on-error false, rust-cache; Docker Hub elmerfem/elmerfem 404 → documented PPA fallback ppa:elmer-csc-ubuntu/elmer-csc-ppa (elmerfem-csc 9.0 provides /usr/bin/ElmerSolver); prints ElmerSolver --version; runs `cargo test --release -p fema-validation --features test-elmer`; YAML/shell validated; first CI run pending |
| M4-01 | done | FemaApp/AppState per §16 (+ recent_files additive), open/save/dirty/Ctrl+S·O, panels/ stubs ×10 (log panel functional), gui.toml recent-files; eframe 0.37 API (logic/ui, Panel); quality field deferred until M1-26 exists (additive TODO); 27 tests |
| M4-02 | done | +Z-up turntable camera, wgpu projection, picking rays, and seven math tests |
| M4-03 | done | render/: Renderer (own device/queue, 2 pipelines, 4× MSAA, readback→egui texture), mesh/lines WGSL, Viewport dirty-tracking + device-loss retry, SceneData::from_skin for M4-04, graceful no-GPU; test-wgpu feature w/ headless test (passed on real Vulkan); 36+1 tests |
| M4-04 | done | build_scene: extract_skin (mesh) / skin_from_geometry (GeometryModel), per-triangle vertex expansion (recolor-exactness), GROUP_PALETTE[12], hover×1.25/select-orange, first-group-wins, SceneData.face_ranges added additively, edge lines, update_scene call-site cache; 11 tests |
| M4-05 | done | picking.rs: FacePicker BVH (median split, leaf 8, slab AABB, Möller–Trumbore both-sided, epsilon from bounds), pick/nearest + clip-plane, pick_at_screen; hover → hovered_face w/o scene rebuild (renderer set_hover overlay, hover_target policy skips selected/unknown), click replace / shift-click toggle via apply_click; wired in app.rs. Finished in-context after agent hit usage limit; tests incl. BVH-vs-brute + 200k perf |
| M4-06 | done | viewcube.rs: draw(ui, camera, anim) → CameraAnim, CubeFace canonical views (TOP/BOTTOM = ±Z, ±89.9°), frontmost-by-area hit test, cubic ease, no event stealing; MAX_ELEVATION made pub in camera.rs; 13 tests |
| M4-07 | done | slice_tet10 (corner-tet plane clipping, isoparametric values, plane nudge) & slice_unstructured (tet/hex/wedge/pyramid, unsupported cells warned); distance-bounded vertex merge; CCW along plane normal; 18 tests |
| M4-08 | done | section.rs: apply_section Sutherland–Hodgman tri + segment clipping (f64 intersection, attr interpolation, flat layout, face_ranges rebuild, degenerate sliver drop), default_section/flip/unit_normal/fractions/model_bounds, show_controls (enable, origin fraction sliders, ±X/±Y/±Z presets, flip; touch_scene); app.rs SceneState.section tracking + new right panel + apply before FacePicker::new; picked clip already wired; 9 tests |
| M4-09 | done | scene.rs: edges from skin linear tris (wireframe <50k tris else feature edges = differing face-tag borders/open edges); quality_field (fema_mesh::element_quality per tet + CoolWarm min..max scale in SceneBase, cached by mesh id); finish_scene_with_view/build_scene_with_view (show_quality colors by parent tet, selection wins); app tracks quality_lit → touch_scene; new fema-mesh dep; 5 tests (box 72 wireframe / 24 feature, 100k grid feature-only, quality mapping, release perf <100ms passes) |
| M4-10 | done | panels/tree.rs: tree_items/section_counts/item_label pure helpers, add-from-selection/library/templates, remove w/ selection shift, Delete key, dirty+scene_version bumps; no undo v1 documented; 11 tests |
| M4-11 | done | panels/groups.rs: list groups (name/type/count), add-from-selection (groups.<name> = { faces = [...] } from Selection::faces, uniqueness case-insensitive), inline rename/delete, empty/duplicate/reserved-name inline errors, volume/body group creation from geometry volume ids; tree group selection sets Selection::faces highlight (documented v1 behavior); pure helper + TOML round-trip + selection wiring tests |
| M4-12 | done | panels/materials.rs: library dropdown, inline/library toggle w/ prefill, group chips w/ volume ⚠, DragValue SI fields (isotropic+orthotropic, scalar↔tensor k), orientation axis1/axis2 editors normalized-on-store (schema has no axis+angle — documented), live material[i] diagnostics via refresh_validation; 10 tests |
| M4-13 | done | panels/bcs_loads.rs: union BC/load panel for structural/thermal/CFD (all BcSpec/LoadSpec variants incl. CFD BCs, filtered type menus per analysis physics, group dropdowns + add-from-selection face group creation/reuse prefill, numeric/vector/point/optional emissivity editors with units, pinned DOF checkboxes, coupling dropdown, reorder up/down/delete, wrong-physics entries greyed w/ warning, entry-filtered live validation); pure helpers re-exported; 14 tests incl 8 insta TOML snapshots (generated .snap, no .snap.new) + behavior/render tests |
| M4-14 | done | panels/mesh.rs: global size, order 2 display-only, optimize toggle, refine rows add/edit/remove, live refine-size warning, geometry import + Mesh job buttons via jobs::start (StopAfter::Mesh), job progress, mesh quality summary/warnings; pure helpers + TOML round-trip tests |
| M4-15 | done | panels/analysis.rs: kind dropdown + inapplicable_entries note (never deletion), modal/time/solver/CFD sub-forms (output_times editor + every-N helper), threads/processes clamp ≥1, dirty discipline + filtered validation; [time] output_times/output_every already existed in schema (no additive change); free_free checkbox edits additive schema flag (M2-03/W9-4); 10 tests W9-4 remediation: modal free_free checkbox edits additive M2-03 schema flag (preserved by set_modal_fields, set_modal_free_free helper), help text, TOML round-trip true test. |
| M4-16 | done | jobs.rs + panels/log.rs: std::thread + crossbeam-channel events (Stage/Progress/Log/Done), RunContext reporter sink + shared CancelToken (Cancel button + Ctrl+C), one job at a time (refusal toast), Done applies mesh/quality/geometry or load_results→LoadedResults + scene bump; 5000-line log ring buffer w/ level colors, auto-scroll toggle, Copy; additive AppState.log_auto_scroll; 7 tests W9-9: deterministic cfg(test) case-keyed worker gate in job tests; W9-6 auto-load copy updated. |
| M4-17 | done | results_view.rs: load_results (ResultsDir→read_result_set→skin once→state, display=Result), field_list per §12.2 kind-aware order, step/field selectors (time slider for transient), tree Results hook; local patch_skin stand-in w/ documented deferral of §12.6 skin_from_unstructured; 12 tests |
| M4-18 | done | panels/results.rs + scene/app/render: contour_colors (nodal/component/magnitude, ColorScale clamp + bands), results-skin scene in Result mode, fast color-only GPU buffer update (Renderer::update_vertex_colors / Viewport::update_colors_for_version + upload tracker version recording), egui legend overlay (color bar, ColorScale::ticks labels, click toggles auto/manual, min/max DragValues), component/colormap/bands controls in results selectors; 12 new tests. Notes: component == usize::MAX (MAGNITUDE_COMPONENT) = magnitude; bands 0/1 continuous, >=2 quantized; section-clipped contours fall back to full rebuild; no GPU smoke locally (test-wgpu unrun) W9-12: contour_field_support rejects unstructured/patch-local skins, Element/Cell fields, invalid/out-of-range mappings; selector filters with note; neutral colors on rejection; 4 tests. |
| M4-19 | done | scene::deformed_positions(base,u,scale,phase) (phase 0 static, sin envelope), auto_deform_scale = 5% diagonal/max|u|, result-panel scale slider/raw+auto/Auto, animate mode shape with display-Hz 0.5–5 slider, show-original wireframe overlay; repaint request gating stops when animate toggled off (app test); additive ViewSettings.animate_hz/show_original; pure tests |
| M4-20 | done | glyphs.rs: GlyphData { line_vertices, indices, colors }, build_glyphs(field & Field, skin & SkinMesh, settings & VectorSettings) — uniform stride cap ≤2000 arrows, zero vectors skipped, length normalized by |v|max·scale, stable perpendicular 2-stroke arrowheads in v plane, solid/magnitude coloring, colored-line pipeline overlay + UI controls; pure tests incl. head-plane determinant |
| M4-21 | done | fema_post::streamlines: VelField trait (Tet10 isoparametric + Unstructured nearest-node grid approx), RK2 w/ arc-length steps, closed-loop marking (additive Streamline.closed), both-directions merge; locate_from hint added additively to PointLocator; 15 tests |
| M4-22 | done | streamlines_view.rs: build_streamline_scene generic over Tet10/Unstructured/ResultMesh sources, streamlines_to_lines colored per-point by scalar ColorScale, deterministic area-weighted face-group seeding (points on faces <1e-6), typed-point + plane-grid seeding, pressure scalar resampling, cache keyed by settings/step in AppState.streamline_cache, inline step-budget warning, rendered via colored line overlay; additive AppState.streamline_cache + VectorSettings/StreamlineSettings concrete fields + enums; tests |
| M4-23 | done | plots.rs: probe_plot/residual_plot/force_plot (egui_plot 0.38 — 0.37 mispaired with egui 0.37, pin corrected), downsample ≤5000 first/last-preserving, log-y w/ 1e-30 floor + note, stable series palette, NaN skipping, Results-section hook, AppState.probe_visibility additive; 13 tests |
| M4-24 | done | panels/validation.rs (chip+Validate, clickable diagnostics, tool status via new fema_pipeline::check, save-blocked-w/-Save-anyway modal, clear_derived clears pending confirm); jump_target(&Diagnostic)→TreeItem (deviation from &CaseError documented); **fema check core moved additively to fema_pipeline::check**, CLI output unchanged; 7-fixture round-trip battery |
| M4-25 | done | GUI export.rs + panels/results/app/render: capture_viewport(renderer) from last offscreen CPU frame → PNG (top-down preserved, no flip; text buffer already RGBA), capture_viewport_with_watermark (5×7 font case name+UTC date, toggle AppState.export_watermark), use_in_report(results_dir,png,state) writes report/images/viewport_<n>.png (1-based next unused) + regenerate_report_from_results(silent ctx, state.tools) returns report.html or first written; UI Export image… (rfd save) + Use in report (disabled until results) + Watermark toggle; AppState.export_request/ExportAction additive, Viewport::renderer(); report_stage read_viewport_images sorted viewport_*.png wins over rasterized images (rasterizer skipped), embedded even when output.images=false, existing files never deleted; tests export unit + test-wgpu capture (built, device lost locally), gui/tests/viewport_report.rs integration, pipeline read_viewport_images/order/override tests |
| M4-26 | done | fema gui [case] --new; fema_gui::run_with(Option<&Path>) + FemaApp::with_case (startup load failure → log line, not crash); gui feature default on, --no-default-features stub exit 1; stale M1-30 stub test fixed (must never launch a real window in CI); 3+2 tests |
| M5-01 | done | FoamDict AST/renderer with v2312 banner, formatting and snapshot tests; test-openfoam-gated foamDictionary -expand parity test added in review pass |
| M5-02 | done | OpenfoamEnv discover/run_cmd/version with v2312 gate, process-group cancellation, gated blockMesh test |
| M5-03 | done | export_surface_stl: one multi-solid ASCII STL, referenced groups → named solids, rest → part, overlap error, watertightness pre-check naming leak count, 9-sig-digit floats, round-trip vs fema-geometry reader; 11 tests. NOTE: task text's `NamedGroups` realized as `&BTreeMap<String, GroupDef>` (§5 concrete type — no NamedGroups type exists) |
| M5-04 | done | block_mesh_dict/write_block_mesh, bootstrapped CfdPlan/PatchPlan/CfdError/FluidProperties (§13), cells_for helper; blockMesh-gated test |
| M5-05 | done | snappy_dict/feature_extract_dict + writers (motorBike v2312 defaults); consumed existing [[cfd.mesh.region]] schema; 20 tests |
| M5-06 | done | parse_check_mesh -> fema_post::CheckMeshSummary; stem-based regex, decimal+scientific, fixture logs v2312 clean/failed; CfdError::NoMeshStats added; 11 tests |
| M5-07 | done | resolve_fluid/constant_dicts; ESI v2312 names verified (transportProperties/turbulenceProperties/thermophysicalProperties, realizableKE, RAS{RASModel}); CfdPlan gained turbulence field |
| M5-08 | done | InletTurbulence math with C_μ, defaults 0.05/0.07·L_char, inlet_turbulence_checked warnings list |
| M5-09 | done | field_files_0: U/p/k/epsilon|omega/nut/alphat, kinematic p/ρ conversion, Spalding nut wall fn (motorBike v2312), inlet-valued turbulence init |
| M5-10 | done | system_dicts (controlDict/fvSchemes/fvSolution/decomposeParDict, function objects), solution_fields pinned to log-parser names; foam_dict gained compound/quoted keys; 27 tests |
| M5-11 | done | SolverLog batch + streaming parser, FOAM FATAL tail extraction, 3 fixture logs + 7 tests |
| M5-12 | done | post_dat.rs: parse_forces (legacy nested-parens + v2312 split layout)/coeffs/yplus/field_min_max + additive parse_residuals; CfdError::DatParse/DatNoHeader; **additive M5-10 ext: forceCoeffs function object** (3 controlDict snapshots regenerated); fixtures ×6; 19 tests |
| M5-13 | done | vtk_legacy.rs: read_legacy_vtk/read_patch_vtk (UNSTRUCTURED_GRID + POLYDATA, streaming BufReader, SCALARS/VECTORS, line-numbered errors); fixtures ×3; 1M-point perf 0.29 s release; 27 tests. NOTE: skin_from_unstructured (§12.6) not yet implemented (M2-12 delivered extract_skin) — wave-review follow-up |
| M5-14 | done | write_case: system/constant/0 from system_dicts/constant_dicts (**no re-hardcoded names** — M5-07 output verbatim)/field_files_0 + mesh writers, STL via export_surface_stl into constant/triSurface, case.toml provenance, idempotent + dry self-check, 3 snapshots; compressible plans rejected pending M5-17; 9 tests + gated blockMesh test. **GAP FIXED in wave 9 (M5-17 row):** `plan_case` + `validate_patch_consistency` added to plan.rs |
| M5-15 | done | run.rs: run_case → discover env, OpenfoamRunner (CommandRunner trait seam) over run_cmd_lines; steps blockMesh/surfaceFeatureExtract/snappyHexMesh -overwrite/checkMesh→parse/solver (serial or decomposePar → mpirun -np N … -parallel w/ --oversubscribe retry → reconstructPar -latestTime)/foamToVTK -ascii; logs/openfoam/<tool>.log; live residuals via StreamingLogParser→ProgressEvent::Residuals; converged = last residuals ≤ [solver] residual_tolerance (read from case.toml provenance; transient = completed); final_time from last `Time =`; CfdError::Tool/Cancelled/RunStep added; 5 fake-runner tests + gated end-to-end test |
| M5-16 | done | import_results: volume VTK + patch files → ResultMesh::Unstructured w/ patches, §12.2 field filter, kinematic→Pa ×ρ, area-weighted Δp (48 vs plain-mean 93 pinned in test), forces/Cd/Cl/y+, CfdSummary w/ JSON schema test; CfdRunInfo bootstrapped in run.rs for M5-15; 9 integration tests |
| M5-17 | done | compressible.rs + plan.rs: `plan_case` (contracts §13: analysis→solver/flags, external domain padding along D11 axis-aligned flow, internal box +1 background_size, cells_for, patch naming incl group-less inlet/outlet/far_field→inlet/outlet/sides, leftover part/walls omitted if empty, reference defaults area/length/velocity/center/lift/pitch/p_ref, location_in_mesh downstream padding / user point, processes) + `validate_patch_consistency` (called by write_case); compressible 0/U,p(abs Pa = p_ref+gauge; dims [1 -1 -2]),T(K inlet init + wall temp fixedValue/adiabatic),alphat(compressible::alphatWallFunction Prt 0.85),k/epsilon|omega,nut; BCs fixedValue/flowRateInletVelocity(massFlowRate constant)/freestream/waveTransmissive/fixedValue abs pressure/inletOutlet; `p_ref` = existing `[cfd.reference].pressure` default 101325 (no new schema field); energy file 0/T while fvSchemes keeps div(phi,h) limitedLinear (sensibleEnthalpy M5-07); 13 new compressible tests incl 6 snapshots + 23 plan_case/consistency tests; case_writer now assembles compressible cases W9-2 compressible inlet temperature validated in plan_case with case path/bc[i].temperature; W9-6 fields docs; W9-13 gated rhoSimpleFoam subsonic smoke added (compiles); W9-18 internal location strictly inside closed shell via 3-ray parity; W9-19 foamToVTK -ascii -latestTime; W9-1 require_tool in all 8 test-openfoam tests + fema-testkit dev-dep. |
| M5-18 | done | pipeline/src/cfd.rs + stages.rs CFD branch: geometry via fema_geometry::load_geometry (mesh/geometry.json, no volume mesh) → plan_case (path-addressed errors→PipelineError::Validation exit 2) → write_case into results/openfoam → StopAfter::Mesh uses new fema-cfd run_case_mesh/_with (blockMesh/surfaceFeatureExtract/snappy/checkMesh, no solver) → full run run_case → import_results into ResultSet Unstructured + write_unstructured/write_result_set → summary.json CfdSummary, VTK moved into results/vtk/cfd + manifest vtk_files, logs relocated logs/openfoam/<tool>.log, report stage under StopAfter::All; fema-cli `fema mesh` prints parsed checkMesh summary for CFD; fema-cfd stage events CfdMesh/CfdSolve/CfdExport + foamToVTK path convention documented (cwd results/openfoam, output <case>/VTK copied), coefficient.dat alias fallback; fema-report cfd_section adds total force/converged/iterations/Cd/Cl/Δp key results + Residual summary table (y+/force tables kept); tests: fema-cli/tests/cfd.rs gated test-openfoam run/mesh + ungated wrong-inlet exit2 + fake-OpenFOAM end-to-end, pipeline_cfd.rs gated, fema-cfd mesh-only + coefficient.dat tests; tool-gated OpenFOAM unrun locally |
| M5-19 | done | panels/cfd.rs: CFD validation highlights (cfd/bc/time/solver diagnostics + plan_case/validate_patch_consistency, geometry-missing guidance), Run CFD via JobKind::Solve with blocker/start_cfd_job, live residuals (additive JobEvent::Residuals, JobState.residuals cap 2000, log streaming + residual_plot, 4 Hz repaint), CFD summary cards + y+ table wired into results; results_view unstructured skin_from_unstructured + coordinate remap to global point ids, patch names/tag exports, contour guard lifted for unstructured Point/Node fields (Cell/Element still rejected); scene_base_from_result_mesh/unstructured + patch palette groups; glyphs/streamlines tests; fema-post viz::skin_from_unstructured + NO_PARENT_TET exports; fema-gui fema-cfd dep; manual smoke checklist in cfd.rs docs; pure tests incl. patch coloring, CFD field list, residual event state |
| M5-20 | done | tests/cfd_pipe.rs (test-openfoam gated, require_tool(Tool::OpenFoam)): watertight 6-face duct geometry L=2 m D_h=0.02 m, internal laminar case Re=500 U≈0.379 m/s (plan_case→write_case→run_case→import_results), coarse/fine meshes 6/4.5 mm bg + 3 layers; assertions centerline Umax/Ubulk exact square-duct 2.096 ±5% (task 1.795 corrected), fully-developed second-half pressure gradient via Darcy f·Re=56.908 (task 14.227 is Fanning; conversion documented) ±8%, inlet/outlet flux ±1%, residuals 1e-4 logged, refinement monotonicity logged/soft; unrun locally (no OpenFOAM) |
| M5-21 | done | fema-testkit/src/sphere.rs additive icosphere helper (icosphere(center,radius,subdivisions)→SphereMesh{vertices,triangles}, to_ascii_stl, tests watertight/Euler/outward/volume/STL) + tests/cfd_sphere.rs (test-openfoam gated, require_tool): d=0.1 m Re=100 U=0.01516 m/s air, Clift-Grace-Weber Cd table Cd=1.08, icosphere level 3 (1280 tris) ASCII STL imported via M1-22 load_checked_stl (watertight assertions), external domain upstream 5d/downstream 10d/lateral 10d, bg 0.08 surface_level [4,4] 5 layers first 2e-4 wake refine box 3, laminar, 1500 iters residual 1e-4; asserts Cd ±8%, |Cl|/lift ≤2% drag, flux ±1%, y+ reported warn-only (first-layer y+ deviation documented); unrun locally |
| M5-22 | done | .github/workflows/ci.yml `openfoam` job: D18 schedule/workflow_dispatch gate, container `opencfd/openfoam-default:2312` (ESI v2312, Ubuntu 22.04, OpenMPI 4.1.2), ubuntu-latest, timeout-minutes 90, continue-on-error false; installs build-essential/ca-certificates/curl/git; minimal stable rustup downloaded to /tmp/rustup-init.sh and executed (no curl|sh pipe risk under container sh -e; no rustfmt/clippy), manual setup rationale documented (minimal image lacks git/curl/rustup, root/ephemeral HOME, pinned /usr/local CARGO_HOME/RUSTUP_HOME); actions/cache@v4 keyed on Cargo.lock (cargo registry/git + target); env FEMA_OPENFOAM_BASHRC=/usr/lib/openfoam/openfoam2312/etc/bashrc + OMPI_ALLOW_RUN_AS_ROOT/CONFIRM=1; early probe prints `blockMesh -help` first then WM_PROJECT_VERSION/mpirun --version; runs `cargo test --release -p fema-cfd -p fema-pipeline -p fema-validation --features fema-cfd/test-openfoam,fema-pipeline/test-openfoam,fema-validation/test-openfoam -- --nocapture` then `cargo test --release -p fema-cli --no-default-features --features test-openfoam --test cfd -- --nocapture` (W15-9 diagnostics; all owning crates, no GUI/PDF build deps); YAML/shell validated, both commands compile locally (--no-run), ungated CLI cfd suite passes (6 passed, 2 gated ignored), full OpenFOAM run pending first CI; fema-cfd env.rs D10 runner notes cross-ref workflow |
