//! Thermal analysis errors (contracts §17).
//!
//! Later thermal tasks (M3-03, M3-06, ...) add their variants additively.
//! Existing variant names and fields must stay stable once published.

use fema_core::Cancelled;
use fema_core::groups::GroupError;
use fema_fem::error::FemError;
use fema_fem::solver::SolverError;

/// Errors produced by the thermal analysis crate.
#[derive(Debug, thiserror::Error)]
pub enum ThermalError {
    /// A boundary condition or load parameter is invalid (wrong sign, not a
    /// number, unknown group, ...). `group` names the affected case-file group
    /// and `reason` explains what is wrong.
    #[error("invalid boundary condition on group '{group}': {reason}")]
    InvalidBc {
        /// Case-file group the offending BC was applied to.
        group: String,
        /// What is wrong with the BC.
        reason: String,
    },
    /// A temperature is non-physical: absolute temperatures must be > 0 K
    /// (radiation evaluates T³/T⁴, which is meaningless at or below zero —
    /// and K is already an absolute scale).
    #[error(
        "non-physical temperature {value} K at node {node} (absolute temperatures must be positive)"
    )]
    NegativeTemperature {
        /// Node carrying the offending temperature. When raised from
        /// [`crate::radiation_face_checked`] this is the local face-node
        /// index (0–5); callers with the face's global connectivity can map
        /// it through their own node list.
        node: u32,
        /// The offending temperature [K].
        value: f64,
    },
    /// A material lacks a thermal property that this analysis needs
    /// (task M3-01: e.g. no `conductivity` for `conductivity_tensor`).
    #[error("material '{material}' is missing property '{property}'")]
    MissingProperty {
        /// Name of the offending material.
        material: String,
        /// The missing property, e.g. `"k"` (thermal conductivity).
        property: &'static str,
    },
    /// A material's orientation axes are invalid (zero vector, or axis2
    /// parallel to axis1), so the local→global rotation cannot be built.
    #[error("material '{material}': invalid orientation: {reason}")]
    InvalidOrientation {
        /// Name of the offending material.
        material: String,
        /// What is wrong with the orientation axes.
        reason: String,
    },
    /// Two `fixed temperature` BCs prescribe different temperatures at the
    /// same node (task M3-03). Repeating the *same* value is allowed; only a
    /// genuine disagreement is an error.
    #[error(
        "conflicting fixed temperatures at node {node}: bc[{first}] and \
         bc[{second}] prescribe different values"
    )]
    ConflictingBc {
        /// The mesh node (thermal DOF `= node`, contracts §9.3) where the two
        /// BCs disagree.
        node: u32,
        /// Zero-based index into `Case::bcs` of the first fixed-temperature BC.
        first: usize,
        /// Zero-based index into `Case::bcs` of the conflicting BC.
        second: usize,
    },
    /// A BC or load references a group that cannot be used (unknown name, or
    /// otherwise rejected by group resolution, contracts §3). `path` names the
    /// case-file location of the reference, e.g. `bc[0].group`.
    #[error("{path}: {source}")]
    Group {
        /// Case-file path of the offending group reference, e.g. `bc[1].group`.
        path: String,
        /// The underlying group-resolution error (with "did you mean" hint).
        #[source]
        source: GroupError,
    },
    /// A result array's length does not match the length required by the
    /// problem (task M3-08: nodal fields have one entry per mesh node; task
    /// M3-11: transient snapshots match `snapshot_times`, and probe histories
    /// match `probe_times` and the case's probes). The error names the
    /// mismatched array and both lengths.
    #[error("{field} has {got} entries, expected {expected}")]
    LengthMismatch {
        /// Name of the mismatched array, e.g. `"temperature"`,
        /// `"snapshots"` or `"probe_values"`.
        field: &'static str,
        /// Required length for the array (e.g. the mesh node count for
        /// `"temperature"`).
        expected: usize,
        /// Actual length of the passed array.
        got: usize,
    },
    /// An element references a material index outside the thermal model's
    /// conductivity-tensor table (task M3-08). The `ThermalModel` and the
    /// material table were built for different meshes or cases.
    #[error(
        "element {elem} uses material index {material}, but the thermal model \
         has only {n_tensors} conductivity tensor(s)"
    )]
    KTensorIndex {
        /// The offending tetrahedron index.
        elem: u32,
        /// The material index the element points at (`ElementMaterials::tet_material`).
        material: u16,
        /// Number of tensors actually present (`ThermalModel::k_tensors.len()`).
        n_tensors: usize,
    },
    /// An element has no entry in the per-tet material table (task M3-08):
    /// the `FemInput`'s material table was built for a different (shorter)
    /// mesh than the one being recovered.
    #[error(
        "the material table covers only {n_materials} tet(s), so it does \
         not cover element {elem}"
    )]
    MaterialTableIndex {
        /// The offending tetrahedron index.
        elem: u32,
        /// Length of the per-tet material table (`ElementMaterials::tet_material.len()`).
        n_materials: usize,
    },
    /// A FEM kernel error from the DOF map or an element routine (contracts
    /// §9.3/§9.4), e.g. a `DofMapBuilder` sized for a different mesh.
    #[error(transparent)]
    Fem(#[from] FemError),
    /// A sparse factorization or solve error from the FEM linear solver
    /// (contracts §9.5) that is not an underconstrained-model situation.
    #[error(transparent)]
    Solver(#[from] SolverError),
    /// The thermal model has nothing that anchors the temperature level: no
    /// fixed temperature, convection or radiation BC. The conductance matrix
    /// is then singular (constant temperature is a free mode) and the hint
    /// says how to fix the case file.
    #[error("the thermal model is underconstrained: {0}")]
    Underconstrained(String),
    /// The radiation Newton iteration did not converge within the allowed
    /// number of iterations (`[solver] max_newton_iterations`). `residual`
    /// is the last update norm ‖ΔT‖∞ [K].
    #[error(
        "thermal Newton did not converge in {iterations} iteration(s) \
         (last update |ΔT|∞ = {residual:.3e} K); increase [solver] \
         max_newton_iterations or check the boundary conditions"
    )]
    NotConverged {
        /// Number of Newton iterations that were performed.
        iterations: u32,
        /// Last update norm ‖ΔT‖∞ [K].
        residual: f64,
    },
    /// The `[time]` table is missing or invalid for a transient thermal
    /// analysis (task M3-07): no `[time]` at all, no
    /// `initial_temperature`, a non-physical start temperature, a `step`
    /// that does not divide `end` into whole steps, or an `output_every`
    /// of zero. Case validation (`fema-core`) checks the same rules; this
    /// defensive re-check keeps `solve_transient` safe on unvalidated
    /// input.
    #[error("invalid [time] table: {0}")]
    InvalidTime(String),
    /// The run was cancelled (contracts §6).
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
}
