//! Shared static-solve harness for the analytical benchmarks (task M1-32).
//!
//! The structural benchmarks (M1-32 cantilever, M1-33 Lamé cylinder, …) all
//! follow the same recipe: resolve a testkit [`Case`] + [`Mesh`] pair into a
//! [`FemInput`], run the linear static solve and recover nodal stresses.
//! [`run_static`] bundles those steps so each benchmark test stays focused
//! on its analytical reference values.

use fema_core::case::Case;
use fema_core::fem_input::FemInput;
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_core::{resolve_groups, resolve_materials};
use fema_structural::error::StructuralError;
use fema_structural::{NodalStressStrain, StaticSolution, recover_stress_strain, solve_static};

/// Resolves `case` + `mesh`, solves the linear static analysis and recovers
/// nodal stresses/strains (contracts §10).
///
/// The pieces are resolved with an empty material library (testkit cases use
/// inline material definitions) and the solve runs on a silent
/// [`RunContext`] — benchmarks only need the numbers.
///
/// # Errors
///
/// Every error of [`resolve_groups`], [`resolve_materials`],
/// [`solve_static`] and [`recover_stress_strain`].
pub fn run_static(
    mesh: &Mesh,
    case: &Case,
) -> Result<(StaticSolution, NodalStressStrain), StructuralError> {
    let groups = resolve_groups(mesh, &case.groups)?;
    let library = MaterialLibrary::empty();
    let materials = resolve_materials(case, mesh, &groups, &library)
        .map_err(|err| StructuralError::Invalid(err.to_string()))?;
    let input = FemInput::new(case, mesh, &groups, &materials);

    let ctx = RunContext::new_silent();
    let (model, solution) = solve_static(&input, &ctx)?;
    let stress = recover_stress_strain(&input, &model.elasticity, &solution.displacement)?;
    Ok((solution, stress))
}
