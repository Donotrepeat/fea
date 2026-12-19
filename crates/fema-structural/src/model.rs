//! Structural model container — contracts §10.
//!
//! [`StructuralModel`] bundles everything the static (task M1-15) and modal
//! (task M2-03) solvers and the load assembly (task M1-14) need: the
//! constraint-aware DOF map, the sparsity pattern of the global stiffness
//! matrix, the per-material elasticity matrices in global axes, the support
//! ownership map, and the remote (RBE2) couplings with their virtual DOFs.
//! `build_model` (task M1-15) populates it; [`load_vector`](crate::loads)
//! already consumes the DOF map to size the load vector.
//!
//! For every `remote` load with `coupling = "rigid"` (task M2-09) the
//! [`apply_rigid_couplings`] hook appends six virtual reference-point DOFs and
//! ties the group's nodes to them through the [RBE2 module](crate::rbe2);
//! the resulting [`RemoteCoupling`] entries are stored in
//! [`StructuralModel::remote`] so the static driver can report the solved
//! reference-point displacement and rotation.

use fema_core::case::{Coupling, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_fem::dofmap::{DofMap, DofMapBuilder};
use fema_fem::error::FemError;
use fema_fem::pattern::SparsityPattern;
use tracing::info;

use crate::constitutive::ElasticityTable;
use crate::error::StructuralError;
use crate::rbe2::add_rbe2_at;
use crate::supports::{SupportMap, build_supports};

/// One remote load coupling recorded while building the model (contracts §10).
///
/// A `remote` case load with `coupling = "rigid"` couples the nodes of a group
/// to a reference point whose 6 DOFs (3 translations + 3 rotations) live in
/// the *virtual* DOF range of the [`StructuralModel::dofmap`], starting at
/// [`RemoteCoupling::first_virtual_dof`]. Task M2-09 creates these entries in
/// [`apply_rigid_couplings`]; distributing (`rbe3`) loads need no virtual
/// DOFs and are absent from [`StructuralModel::remote`].
#[derive(Debug, Clone)]
pub struct RemoteCoupling {
    /// Zero-based index into `Case::loads` of the `remote` load that created
    /// the coupling.
    pub load_index: usize,
    /// Name of the group whose nodes are coupled to the reference point.
    pub group: String,
    /// Reference point location [m].
    pub point: Vec3,
    /// First of the coupling's 6 virtual DOFs in the DOF map
    /// (`first_virtual_dof..first_virtual_dof + 6`): three translations
    /// followed by three rotations.
    pub first_virtual_dof: usize,
}

/// The assembled-input state of a structural analysis (contracts §10).
///
/// Built once and reused by the static solve, the modal solve, the load
/// assembly and the reaction computation.
#[derive(Debug, Clone)]
pub struct StructuralModel {
    /// DOF map built from the case's structural BCs and remote couplings
    /// (structural DOF numbering `dof = 3·node + comp`, contracts §9.3;
    /// virtual DOFs appended after the physical ones).
    pub dofmap: DofMap,
    /// Sparsity pattern of the global stiffness matrix (element DOFs are the
    /// 30 nodes of each tet plus the virtual DOFs of remote couplings).
    pub pattern: SparsityPattern,
    /// Per-material elasticity matrix in global axes, indexed like the
    /// `materials` vector of `fema_core::assign::ElementMaterials`.
    pub elasticity: ElasticityTable,
    /// Which BC prescribed each physical structural DOF (first wins).
    pub supports: SupportMap,
    /// RBE2 couplings of the case's `remote` loads with `coupling = "rigid"`,
    /// in case order.
    pub remote: Vec<RemoteCoupling>,
}

/// Wraps a rigid-coupling setup failure in a contextual `FemError::InvalidInput`
/// naming the load path and group (conventions: errors say what and where).
fn rigid_setup_error(load_index: usize, group: &str, reason: String) -> StructuralError {
    StructuralError::Fem(FemError::InvalidInput(format!(
        "load[{load_index}] (remote, rigid, group '{group}'): {reason}"
    )))
}

/// Registers the RBE2 **rigid** remote couplings of a case (task M2-09).
///
/// Called by [`build_model`] between the support prescriptions and
/// [`DofMapBuilder::build`]. For every `remote` load of the case with
/// `coupling = "rigid"` it:
///
/// 1. resolves the load's group to its mesh nodes,
/// 2. appends six virtual reference-point DOFs
///    (3 translations + 3 rotations, [`crate::rbe2::add_rbe2`]) and ties all
///    three components of every group node to them with the rigid kinematics
///    `u(x) = u0 + θ × (x − point)`,
/// 3. records a [`RemoteCoupling`] entry carrying the load index, group,
///    point and first virtual DOF.
///
/// Distributing (`coupling = "distributing"`) remote loads are left to the
/// RBE3 traction of task M2-08 and create no virtual DOFs.
///
/// # Errors
/// * [`StructuralError::RbeConflict`] when a group node's DOF is already
///   prescribed by a support or tied by another rigid coupling (the error names
///   the load index and node; fix by removing the overlapping support/coupling).
/// * [`StructuralError::Fem`] with an `InvalidInput` message naming
///   `load[i]` and the group for any other setup failure: an unknown group,
///   an empty or degenerate (fewer than three non-collinear nodes) group, or
///   a group node outside the mesh.
pub fn apply_rigid_couplings(
    input: &FemInput,
    builder: &mut DofMapBuilder,
) -> Result<Vec<RemoteCoupling>, StructuralError> {
    let mut couplings = Vec::new();
    for (load_index, load) in input.case.loads.iter().enumerate() {
        let LoadSpec::Remote {
            group,
            point,
            coupling: Coupling::Rigid,
            ..
        } = load
        else {
            continue;
        };
        let resolved = input
            .groups
            .get(group)
            .map_err(|error| rigid_setup_error(load_index, group, error.to_string()))?;
        let first_virtual_dof = add_rbe2_at(builder, &input.mesh.nodes, &resolved.nodes, *point)
            .map_err(|(node, error)| match (node, error) {
                (Some(node), FemError::DofConflict(_)) => {
                    StructuralError::RbeConflict { load_index, node }
                }
                (_, FemError::InvalidInput(reason)) => rigid_setup_error(load_index, group, reason),
                (_, error) => rigid_setup_error(load_index, group, error.to_string()),
            })?;
        info!(
            load = load_index,
            group = %group,
            nodes = resolved.nodes.len(),
            first_virtual_dof,
            "rigid remote coupling"
        );
        couplings.push(RemoteCoupling {
            load_index,
            group: group.clone(),
            point: *point,
            first_virtual_dof,
        });
    }
    Ok(couplings)
}

/// Builds the structural model of the case (contracts §10).
///
/// The pipeline is:
///
/// 1. [`DofMapBuilder::new`] over `3 · n_nodes` physical structural DOFs
///    (`dof = 3·node + comp`, contracts §9.3),
/// 2. [`build_supports`] — the case's `Fixed`/`Pinned` BCs prescribe DOFs
///    (skipped when `with_supports` is `false`; the modal solver uses that
///    to build the free-free model, where [`StructuralModel::supports`]
///    stays empty),
/// 3. [`apply_rigid_couplings`] — appends the RBE2 virtual reference-point
///    DOFs and ties the nodes of every `remote` load with `coupling = "rigid"`
///    to them (task M2-09),
/// 4. [`DofMapBuilder::build`] — free DOFs are numbered in increasing DOF
///    order,
/// 5. [`SparsityPattern::build`] — the element DOFs are the 30 translation
///    DOFs of each Tet10 (node-major, contracts §10), expanded through the
///    DOF map, so prescribed DOFs and virtual-DOF couplings shape the
///    pattern,
/// 6. [`ElasticityTable::new`] — one global-axes `D` per resolved material.
///
/// # Errors
/// [`StructuralError::Group`] / [`StructuralError::Invalid`] from
/// [`build_supports`], [`StructuralError::RbeConflict`] / [`StructuralError::Fem`]
/// (contextual rigid-coupling setup failures) from [`apply_rigid_couplings`],
/// [`StructuralError::Fem`] from the DOF map builder, and
/// [`StructuralError::MissingProperty`] / [`StructuralError::InvalidMaterial`]
/// from [`ElasticityTable::new`] (invalid orthotropic elasticity/orientation;
/// orthotropic materials are supported since M2-07).
pub fn build_model(
    input: &FemInput,
    with_supports: bool,
) -> Result<StructuralModel, StructuralError> {
    let mut builder = DofMapBuilder::new(3 * input.mesh.n_nodes());

    let supports = if with_supports {
        build_supports(input, &mut builder)?
    } else {
        SupportMap::default()
    };

    // RBE2 couplings: virtual DOFs + slave ties for rigid remote loads. Runs
    // before `build()` so the virtual DOFs become part of the DOF map.
    let remote = apply_rigid_couplings(input, &mut builder)?;

    let dofmap = builder.build()?;
    let elasticity = ElasticityTable::new(input.materials)?;

    // Element DOFs = the 30 translation DOFs of each Tet10, node-major
    // (3·node + comp per local node, contracts §10 dof order).
    let tets = &input.mesh.tets;
    let pattern =
        SparsityPattern::build(&dofmap, input.mesh.n_tets(), &|e, buf: &mut Vec<usize>| {
            for &node in &tets[e] {
                let base = 3 * node as usize;
                buf.extend(base..base + 3);
            }
        });

    Ok(StructuralModel {
        dofmap,
        pattern,
        elasticity,
        supports,
        remote,
    })
}
