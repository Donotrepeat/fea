//! Modal benchmarks — task M2-22.
//!
//! Four checks:
//!
//! 1. **Free-free box**: an unsupported box has six rigid-body modes flagged
//!    `rigid` before the first elastic mode (catches DOF-map/eigen mistakes
//!    cheaply).
//! 2. **Cantilever beam** (`L/h = 10`, fixed-free): first and second bending
//!    frequencies compared with Euler–Bernoulli beam theory
//!
//!    ```text
//!    f_n = β_n²/(2π) · √(E I / (ρ A L⁴)),  I = b h³/12, A = b h,
//!    ```
//!
//!    with the cantilever roots `β₁L = 1.8751…`, `β₂L = 4.6941…`
//!    (`β₂²/β₁² = 6.267`). The square section makes each bending mode a
//!    degenerate pair (y and z bending); the first frequency is `f₁` and the
//!    first frequency of the second pair is `f₂`. Acceptance on the finest
//!    mesh: `f₁` within 3 %, `f₂` within 8 % of beam theory (the tolerances
//!    cover the 3-D shear/rotary-inertia effects and finite-element
//!    discretization),
//!    with the errors improving under refinement (`fema_testkit::convergence`).
//! 3. **Simply-supported square plate** (`t/a = 0.05`): thin-plate reference
//!
//!    ```text
//!    f₁ = (π/2) · √(D / (ρ t)) · (1/a² + 1/b²),
//!    D = E t³ / (12 (1 − ν²)),  a = b.
//!    ```
//!
//!    The solid mesh cannot express a mid-surface edge group through the
//!    case-file group schema (`GroupDef` selects CAD faces/edges/vertices/
//!    volumes, not a mid-layer of side faces), so the simply-supported
//!    constraint recipe is implemented through the resolved node sets:
//!    every node on the plate perimeter at mid-thickness (`z = t/2`) is
//!    pinned in the vertical (`z`) direction only, and the three remaining
//!    in-plane rigid modes are removed by three scalar constraints at two
//!    bottom corners — `u_x = u_y = 0` at vertex 1 `(0, 0, 0)` and `u_y = 0`
//!    at vertex 2 `(a, 0, 0)`. This is the minimal 3-constraint in-plane
//!    support; it leaves cross-section rotation free while killing all six
//!    rigid modes. The lowest out-of-plane mode is selected by its vertical
//!    kinetic-energy fraction `φ_zᵀ M φ_z / φᵀ M φ` because the minimally
//!    constrained in-plane modes can fall below the flexural mode on finer
//!    meshes. Acceptance on
//!    the finest mesh: `f₁` within 5 % of the thin-plate reference (covering
//!    the 3-D shear/rotary-inertia reduction), with the errors improving
//!    under refinement except for the single allowed non-improving step.
//! 4. **Mode orthogonality**: the returned modes are mass-normalized and
//!    M-orthogonal (`φ₁ᵀ M φ₂ ≈ 0`), checked by assembling the element mass
//!    matrices for the finest cantilever mesh.
//!
//! For both benchmarks the 3-D solid limit lies slightly below the classical
//! beam / thin-plate reference because it includes transverse shear and
//! rotary inertia; the finite-element stiffness error is positive and
//! decreases with refinement, so the error against the classical reference
//! can cross zero once and has one permitted non-improving refinement step
//! near that crossing. The non-improving step is documented in the printed
//! table and the frequency increments are gated with `assert_convergence`.
//!
//! The full benchmarks are ignored in debug builds and run in CI with
//! `cargo test --release -p fema-validation`; the free-free check and a
//! coarse cantilever smoke check are cheap enough to run in debug as well.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use fema_core::case::{BcSpec, Case, Dof};
use fema_core::fem_input::FemInput;
use fema_core::groups::{GroupDef, ResolvedGroups, resolve_groups};
use fema_core::ids::Vec3;
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_core::{ElementMaterials, resolve_materials};
use fema_structural::{ModalSolution, element_mass, solve_modal};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, modal_case, steel};
use fema_testkit::convergence::{assert_convergence, observed_rates};

/// Young's modulus of the steel test material [Pa].
const E: f64 = 210.0e9;
/// Poisson's ratio of the steel test material.
const NU: f64 = 0.3;
/// Density of the steel test material [kg/m³].
const RHO: f64 = 7850.0;

/// Cantilever length [m] (`L/h = 10` with h = 0.02 m).
const L: f64 = 0.2;
/// Cantilever square-section side [m].
const SECTION: f64 = 0.02;
/// Cantilever second moment of area `I = b h³/12` [m⁴].
const I_MOI: f64 = SECTION * SECTION * SECTION * SECTION / 12.0;
/// Cantilever cross-section area `A = b h` [m²].
const AREA: f64 = SECTION * SECTION;
/// First cantilever bending root `β₁ L` of `cosh(βL) cos(βL) = −1`.
const BETA1: f64 = 1.875_104_068_711_961;
/// Second cantilever bending root `β₂ L`.
const BETA2: f64 = 4.694_091_132_974_175;
/// Allowed relative error on the first cantilever bending frequency.
const F1_TOL: f64 = 0.03;
/// Allowed relative error on the second cantilever bending frequency.
const F2_TOL: f64 = 0.08;
/// Allowed relative error on the simply-supported plate frequency.
const PLATE_TOL: f64 = 0.05;
/// Square plate side length [m].
const PLATE_A: f64 = 0.2;
/// Plate thickness [m] (`t/a = 0.05`).
const PLATE_T: f64 = 0.05 * PLATE_A;

/// Case + mesh + resolved groups/materials kept alive together for [`FemInput`].
struct Fixture {
    case: Case,
    mesh: Mesh,
    groups: ResolvedGroups,
    materials: ElementMaterials,
}

impl Fixture {
    fn new(case: Case, mesh: Mesh) -> Self {
        let groups = resolve_groups(&mesh, &case.groups).expect("box groups must resolve");
        let materials = resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
            .expect("inline steel must resolve");
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }

    fn input(&self) -> FemInput<'_> {
        FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
    }

    fn solve(&self) -> ModalSolution {
        let input = self.input();
        let ctx = RunContext::new_silent();
        solve_modal(&input, &ctx).expect("modal solve")
    }
}

/// Euler–Bernoulli cantilever bending frequency [Hz] for root `beta`.
fn cantilever_beam_theory(beta: f64) -> f64 {
    beta * beta / (2.0 * PI) * (E * I_MOI / (RHO * AREA * L.powi(4))).sqrt()
}

/// Thin-plate simply-supported square-plate fundamental frequency [Hz].
fn plate_theory() -> f64 {
    let d = E * PLATE_T.powi(3) / (12.0 * (1.0 - NU * NU));
    (PI / 2.0) * (d / (RHO * PLATE_T)).sqrt() * (2.0 / (PLATE_A * PLATE_A))
}

/// Cantilever modal case: fixed on XMIN, steel everywhere.
fn cantilever_case() -> Case {
    let groups = BTreeMap::from([("clamp".to_owned(), face_group(&[face::XMIN]))]);
    let mut case = modal_case(
        "cantilever_modal",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
    );
    if let Some(modal) = case.modal.as_mut() {
        modal.modes = 8;
    }
    case
}

/// Cantilever box mesh `[0, L] × [0, h] × [0, h]` with `divisions` cells.
fn cantilever_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, SECTION, SECTION],
        divisions,
    })
}

/// Simply-supported plate case with a corner-vertex group for the minimal
/// in-plane constraints and an edge-face group overridden to the mid-plane
/// perimeter in [`plate_fixture`].
fn plate_case() -> Case {
    let groups = BTreeMap::from([
        (
            "edges".to_owned(),
            face_group(&[face::XMIN, face::XMAX, face::YMIN, face::YMAX]),
        ),
        (
            "corner1".to_owned(),
            GroupDef {
                vertices: vec![1],
                ..GroupDef::default()
            },
        ),
        (
            "corner2".to_owned(),
            GroupDef {
                vertices: vec![2],
                ..GroupDef::default()
            },
        ),
    ]);
    let mut case = modal_case(
        "ss_plate_modal",
        groups,
        vec![steel(Vec::new())],
        vec![
            BcSpec::Pinned {
                group: "edges".to_owned(),
                dofs: vec![Dof::Z],
            },
            BcSpec::Pinned {
                group: "corner1".to_owned(),
                dofs: vec![Dof::X, Dof::Y],
            },
            BcSpec::Pinned {
                group: "corner2".to_owned(),
                dofs: vec![Dof::Y],
            },
        ],
    );
    if let Some(modal) = case.modal.as_mut() {
        modal.modes = 8;
    }
    case
}

/// Plate fixture with the "edges" group resolved to the mid-thickness
/// perimeter nodes only. `GroupDef` has no selector for a mid-layer of side
/// faces, so the resolved node list is replaced directly after normal group
/// resolution; this is test-only fixture construction.
fn plate_fixture(mesh: Mesh) -> Fixture {
    let case = plate_case();
    let mut groups = resolve_groups(&mesh, &case.groups).expect("plate groups must resolve");
    let tol = 1.0e-12;
    let mid = 0.5 * PLATE_T;
    let mid_nodes: Vec<u32> = (0..mesh.n_nodes())
        .filter(|&n| {
            let p = mesh.nodes[n];
            let on_perimeter = p[0].abs() < tol
                || (p[0] - PLATE_A).abs() < tol
                || p[1].abs() < tol
                || (p[1] - PLATE_A).abs() < tol;
            on_perimeter && (p[2] - mid).abs() < tol
        })
        .map(|n| n as u32)
        .collect();
    assert!(!mid_nodes.is_empty(), "mid-plane perimeter group is empty");
    groups
        .groups
        .get_mut("edges")
        .expect("edges group exists")
        .nodes = mid_nodes;

    let materials = resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
        .expect("inline steel must resolve");
    Fixture {
        case,
        mesh,
        groups,
        materials,
    }
}

/// Square plate mesh `[0, a] × [0, a] × [0, t]`.
fn plate_mesh(divisions: [usize; 2]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [PLATE_A, PLATE_A, PLATE_T],
        divisions: [divisions[0], divisions[1], 1],
    })
}

/// Lowers the out-of-plane (bending) fundamental frequency [Hz] of the
/// simply-supported plate. The minimal in-plane corner constraints leave
/// the plate essentially free in its own plane, so an in-plane elastic mode
/// can fall below the flexural mode on finer meshes; the flexural mode is
/// selected by its mass-weighted vertical kinetic-energy fraction
/// `u_zᵀ M u_z / uᵀ M u` (> 90 %), where `u_z` is `u` with the in-plane
/// components zeroed and `M` is assembled from `element_mass`.
fn plate_flexural_frequency(sol: &ModalSolution, mesh: &Mesh, rho: f64, what: &str) -> f64 {
    for (mode, &frequency) in sol.modes.iter().zip(&sol.frequencies_hz) {
        let total = mass_inner_product(mesh, rho, mode, mode);
        if total <= 0.0 {
            continue;
        }
        let mut vertical_only = vec![[0.0; 3]; mode.len()];
        for (uz, u) in vertical_only.iter_mut().zip(mode) {
            uz[2] = u[2];
        }
        let vertical = mass_inner_product(mesh, rho, &vertical_only, &vertical_only);
        if vertical / total > 0.9 {
            return frequency;
        }
    }
    panic!(
        "{what}: no out-of-plane mode found among {} modes",
        sol.modes.len()
    );
}

/// Mass inner product `uᵀ M v` assembled from the element mass matrices of
/// `mesh` with density `rho`. `u` and `v` are nodal displacement fields
/// (`per node`).
fn mass_inner_product(mesh: &Mesh, rho: f64, u: &[Vec3], v: &[Vec3]) -> f64 {
    let mut total = 0.0;
    for tet in &mesh.tets {
        let mut coords = [[0.0; 3]; 10];
        for (i, &node) in tet.iter().enumerate() {
            coords[i] = mesh.nodes[node as usize];
        }
        let me = element_mass(&coords, rho).expect("element mass matrix");
        let mut ul = [0.0; 30];
        let mut vl = [0.0; 30];
        for (i, &node) in tet.iter().enumerate() {
            let base = 3 * i;
            let a = u[node as usize];
            let b = v[node as usize];
            ul[base] = a[0];
            ul[base + 1] = a[1];
            ul[base + 2] = a[2];
            vl[base] = b[0];
            vl[base + 1] = b[1];
            vl[base + 2] = b[2];
        }
        for (row, &u_val) in ul.iter().enumerate() {
            let mut m_v = 0.0;
            for (col, &v_val) in vl.iter().enumerate() {
                m_v += me[(row, col)] * v_val;
            }
            total += u_val * m_v;
        }
    }
    total
}

/// Extracts the first and second bending frequencies from the modal solution.
/// With a square section the bending modes form degenerate pairs; modes 0/1
/// are the first pair and modes 2/3 the second pair.
fn cantilever_bending_frequencies(sol: &ModalSolution, what: &str) -> (f64, f64) {
    assert!(
        sol.frequencies_hz.len() >= 4,
        "{what}: need at least 4 modes, got {}",
        sol.frequencies_hz.len()
    );
    let f = &sol.frequencies_hz;
    let f1 = f[0];
    let f2 = f[2];
    assert!(
        (f[1] - f1).abs() <= 0.05 * f1,
        "{what}: expected degenerate first bending pair, got {} and {}",
        f1,
        f[1]
    );
    assert!(
        (f[3] - f2).abs() <= 0.05 * f2,
        "{what}: expected degenerate second bending pair, got {} and {}",
        f2,
        f[3]
    );
    assert!(
        f2 > 2.0 * f1,
        "{what}: second bending frequency {f2} should be far above f1 {f1}"
    );
    (f1, f2)
}

/// Relative error of `value` against `reference`.
fn rel_error(value: f64, reference: f64) -> f64 {
    (value - reference).abs() / reference.abs()
}

/// **Free-free box check** (runs in debug too): six rigid modes flagged
/// `rigid` before the first elastic mode.
#[test]
fn free_free_box_has_six_rigid_modes_before_elastic() {
    let groups = BTreeMap::new();
    let mut case = modal_case("free_free_box", groups, vec![steel(Vec::new())], Vec::new());
    if let Some(modal) = case.modal.as_mut() {
        modal.modes = 12;
        modal.free_free = true;
    }
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.02, 0.02],
        divisions: [4, 1, 1],
    });
    let fixture = Fixture::new(case, mesh);
    let sol = fixture.solve();

    assert_eq!(
        sol.frequencies_hz.len(),
        12,
        "requested 12 modes from free-free box"
    );
    for (i, &rigid) in sol.rigid.iter().take(6).enumerate() {
        assert!(
            rigid,
            "mode {} (f = {} Hz) must be flagged rigid",
            i + 1,
            sol.frequencies_hz[i]
        );
        assert!(
            sol.frequencies_hz[i] < 0.1,
            "rigid mode {} frequency {} Hz is not near zero",
            i + 1,
            sol.frequencies_hz[i]
        );
    }
    assert!(
        !sol.rigid[6],
        "mode 7 (f = {} Hz) must be the first elastic mode, not rigid",
        sol.frequencies_hz[6]
    );
    assert!(
        sol.frequencies_hz[6] > 1.0,
        "first elastic frequency {} Hz is suspiciously low",
        sol.frequencies_hz[6]
    );
    assert_eq!(
        sol.rigid.iter().filter(|&&r| r).count(),
        6,
        "expected exactly 6 rigid modes, flags = {:?}, frequencies = {:?}",
        sol.rigid,
        sol.frequencies_hz
    );
    println!(
        "free-free box: frequencies = {:?}, rigid = {:?}",
        sol.frequencies_hz, sol.rigid
    );
}

/// **Cantilever modal benchmark with mesh convergence** (M2-22).
///
/// Four refined meshes of the `L/h = 10` square-section steel cantilever:
/// finest mesh `f₁` within 3 %, `f₂` within 8 % of Euler–Bernoulli theory,
/// errors decreasing under refinement (the `f₂` error is allowed the single
/// documented non-improving step as the 3-D shear/rotary-inertia limit takes
/// over), and M-orthonormal mode shapes.
#[test]
#[cfg_attr(debug_assertions, ignore = "run with --release")]
fn cantilever_modal_converges_to_beam_theory() {
    let f1_ref = cantilever_beam_theory(BETA1);
    let f2_ref = cantilever_beam_theory(BETA2);
    println!(
        "Euler–Bernoulli cantilever reference: f1 = {f1_ref:.3} Hz, \
         f2 = {f2_ref:.3} Hz (f2/f1 = {:.3})",
        f2_ref / f1_ref
    );

    let divisions: [[usize; 3]; 4] = [[3, 1, 1], [4, 1, 1], [5, 1, 1], [5, 2, 2]];
    // Characteristic element size: cube root of the mean cell volume
    // `L·h·h / (nx·ny·nz)` (decreases under refinement in any direction).
    let hs: Vec<f64> = divisions
        .iter()
        .map(|d| (L * SECTION * SECTION / (d[0] * d[1] * d[2]) as f64).cbrt())
        .collect();
    let mut f1s = Vec::new();
    let mut f2s = Vec::new();
    let mut e1s = Vec::new();
    let mut e2s = Vec::new();
    let mut finest: Option<Fixture> = None;
    let mut finest_sol: Option<ModalSolution> = None;

    println!("mesh         h         f1 [Hz]     err1 %    f2 [Hz]      err2 %");
    for (i, div) in divisions.into_iter().enumerate() {
        let mesh = cantilever_mesh(div);
        let fixture = Fixture::new(cantilever_case(), mesh);
        let sol = fixture.solve();
        let (f1, f2) = cantilever_bending_frequencies(&sol, &format!("cantilever {div:?}"));
        let e1 = rel_error(f1, f1_ref);
        let e2 = rel_error(f2, f2_ref);
        println!(
            "{:>2}x{:x}x{:x}  {:.5}  {:10.3}  {:7.3}  {:11.3}  {:7.3}",
            div[0],
            div[1],
            div[2],
            hs[i],
            f1,
            100.0 * e1,
            f2,
            100.0 * e2
        );
        f1s.push(f1);
        f2s.push(f2);
        e1s.push(e1);
        e2s.push(e2);
        if i + 1 == hs.len() {
            finest = Some(fixture);
            finest_sol = Some(sol);
        }
    }

    let rates1 = observed_rates(&hs, &e1s);
    let rates2 = observed_rates(&hs, &e2s);
    println!("f1 observed rates: {rates1:?}");
    println!("f2 observed rates: {rates2:?}");
    let non_improving2 = e2s.windows(2).filter(|w| w[1] >= w[0]).count();
    println!("f2 non-improving refinement steps: {non_improving2}");

    let last = hs.len() - 1;
    assert!(
        e1s[last] <= F1_TOL,
        "finest f1 = {:.3} Hz off beam theory {:.3} Hz by {:.2} % (> 3 %)",
        f1s[last],
        f1_ref,
        100.0 * e1s[last]
    );
    assert!(
        e2s[last] <= F2_TOL,
        "finest f2 = {:.3} Hz off beam theory {:.3} Hz by {:.2} % (> 8 %)",
        f2s[last],
        f2_ref,
        100.0 * e2s[last]
    );
    // f1 error must improve strictly at every refinement.
    assert_convergence(&hs, &e1s, 0.1, "cantilever f1 error");
    // f2 error must improve except for at most the single allowed
    // non-improving step; near the shear/rotary-inertia limit the 3-D solid
    // crosses below the Euler–Bernoulli reference. The non-improving step
    // is only accepted when the frequency itself is still monotonically
    // converging (checked below).
    assert!(
        non_improving2 <= 1,
        "cantilever f2 error has {non_improving2} non-improving refinement steps (> 1 allowed): \
         errors = {e2s:?}"
    );
    let f1_decreasing = f1s.windows(2).all(|w| w[1] < w[0]);
    let f2_decreasing = f2s.windows(2).all(|w| w[1] < w[0]);
    assert!(
        f1_decreasing && f2_decreasing,
        "FE frequencies must decrease monotonically toward the 3-D limit: \
         f1 = {f1s:?}, f2 = {f2s:?}"
    );
    // The frequency increments must also strictly decrease (M0-14 helper).
    let diffs1: Vec<f64> = f1s.windows(2).map(|w| (w[0] - w[1]).abs()).collect();
    let diffs2: Vec<f64> = f2s.windows(2).map(|w| (w[0] - w[1]).abs()).collect();
    assert_convergence(&hs[..last], &diffs1, 0.1, "cantilever f1 increments");
    assert_convergence(&hs[..last], &diffs2, 0.1, "cantilever f2 increments");

    // Mode-shape M-orthonormality on the finest mesh.
    let fixture = finest.expect("finest fixture");
    let sol = finest_sol.expect("finest solution");
    let m11 = mass_inner_product(&fixture.mesh, RHO, &sol.modes[0], &sol.modes[0]);
    let m22 = mass_inner_product(&fixture.mesh, RHO, &sol.modes[1], &sol.modes[1]);
    let m12 = mass_inner_product(&fixture.mesh, RHO, &sol.modes[0], &sol.modes[1]);
    let m13 = mass_inner_product(&fixture.mesh, RHO, &sol.modes[0], &sol.modes[2]);
    println!(
        "mass inner products: M11 = {m11:.12e}, M22 = {m22:.12e}, M12 = {m12:.3e}, M13 = {m13:.3e}"
    );
    assert!(
        (m11 - 1.0).abs() <= 1.0e-6,
        "φ1ᵀMφ1 = {m11} should be 1 (mass-normalized)"
    );
    assert!(
        (m22 - 1.0).abs() <= 1.0e-6,
        "φ2ᵀMφ2 = {m22} should be 1 (mass-normalized)"
    );
    // Modes are mass-normalized, so orthogonality is measured directly in
    // the M inner product. 1e-6 is two decades above the default eigen
    // tolerance (1e-8) to cover mode expansion/assembly roundoff.
    for (value, name) in [(m12, "M12"), (m13, "M13")] {
        assert!(
            value.abs() <= 1.0e-6,
            "{name} = {value:.3e} exceeds mass-orthogonality tolerance 1e-6"
        );
    }
    assert_eq!(
        sol.participation.len(),
        sol.frequencies_hz.len(),
        "participation entries must match mode count"
    );
}

/// **Simply-supported square plate modal benchmark** (M2-22).
///
/// `t/a = 0.05` steel plate with the mid-plane perimeter pinned in z and the
/// minimal corner in-plane constraints documented at module level. Finest
/// mesh within 5 % of thin-plate theory; errors improve under refinement
/// except for the one documented non-improving step near the 3-D shear limit.
#[test]
#[cfg_attr(debug_assertions, ignore = "run with --release")]
fn simply_supported_plate_modal_matches_thin_plate_theory() {
    let f_ref = plate_theory();
    println!("thin-plate SS square reference: f1 = {f_ref:.3} Hz");

    let series: [[usize; 2]; 5] = [[4, 4], [5, 5], [6, 6], [7, 7], [8, 8]];
    let mut hs = Vec::new();
    let mut f1s = Vec::new();
    let mut errors = Vec::new();
    println!("mesh        h         f1 [Hz]     err %");
    for div in series {
        let mesh = plate_mesh(div);
        let fixture = plate_fixture(mesh);
        let sol = fixture.solve();
        assert!(
            sol.rigid.iter().all(|&r| !r),
            "supported plate must have no rigid modes: {:?}",
            sol.rigid
        );
        let f1 = plate_flexural_frequency(&sol, &fixture.mesh, RHO, &format!("plate {div:?}"));
        let h = PLATE_A / div[0] as f64;
        let err = rel_error(f1, f_ref);
        println!(
            "{:>2}x{:<2}     {:.5}  {:10.3}  {:7.3}",
            div[0],
            div[1],
            h,
            f1,
            100.0 * err
        );
        hs.push(h);
        f1s.push(f1);
        errors.push(err);
    }
    let rates = observed_rates(&hs, &errors);
    println!("plate observed rates: {rates:?}");
    let non_improving = errors.windows(2).filter(|w| w[1] >= w[0]).count();
    println!("plate non-improving refinement steps: {non_improving}");
    let last = hs.len() - 1;
    assert!(
        errors[last] <= PLATE_TOL,
        "finest plate f1 = {:.3} Hz off thin-plate {:.3} Hz by {:.2} % (> 5 %)",
        f1s[last],
        f_ref,
        100.0 * errors[last]
    );
    // The error improves except for the single documented non-improving step
    // as the 3-D shear/rotary-inertia limit takes over below thin-plate
    // theory; the frequency itself must decrease monotonically.
    assert!(
        non_improving <= 1,
        "plate error has {non_improving} non-improving refinement steps (> 1 allowed): \
         errors = {errors:?}"
    );
    assert!(
        f1s.windows(2).all(|w| w[1] < w[0]),
        "plate flexural frequency must decrease monotonically: {f1s:?}"
    );
    let diffs: Vec<f64> = f1s.windows(2).map(|w| (w[0] - w[1]).abs()).collect();
    assert_convergence(&hs[..last], &diffs, 0.1, "plate f1 increments");
}

/// **Debug-runnable modal smoke check**: a small supported cantilever gives
/// the right first-frequency ballpark; full convergence is release-only.
#[test]
fn coarse_cantilever_modal_is_in_the_right_ballpark() {
    let mesh = cantilever_mesh([4, 1, 1]);
    let fixture = Fixture::new(cantilever_case(), mesh);
    let sol = fixture.solve();
    let (f1, f2) = cantilever_bending_frequencies(&sol, "coarse cantilever");
    let f1_ref = cantilever_beam_theory(BETA1);
    let f2_ref = cantilever_beam_theory(BETA2);
    assert!(
        rel_error(f1, f1_ref) <= 0.25,
        "coarse f1 = {f1:.1} Hz off beam theory {f1_ref:.1} Hz by more than 25 %"
    );
    assert!(
        rel_error(f2, f2_ref) <= 0.35,
        "coarse f2 = {f2:.1} Hz off beam theory {f2_ref:.1} Hz by more than 35 %"
    );
    assert!(sol.rigid.iter().all(|&r| !r));
}
