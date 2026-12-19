//! Result summaries — contracts §12.3.
//!
//! [`Summary`] is serialized to `summary.json` in a results directory,
//! internally tagged by `kind`. The payload types referenced by summaries
//! from other crates ([`GroupReaction`], [`RemotePointResult`], [`SolveStats`],
//! [`ModeParticipation`], [`GroupHeatFlow`], [`MeshQualityReport`]) live here
//! too: this module is their home, so that the structural, thermal and mesh
//! crates can re-export them without creating dependency cycles (contracts
//! §8.3, §10 and §11 sketch them for readability only).

use fema_core::ids::{ElemIdx, Vec3};
use serde::{Deserialize, Serialize};

/// A scalar field extremum and the entity at which it occurs.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Extremum {
    /// Extreme scalar value in the field's SI unit.
    pub value: f64,
    /// Location of the extremum [m].
    pub location: Vec3,
    /// Zero-based index of the entity carrying the value.
    pub entity: u32,
}

/// Solver statistics shared by static, modal, thermal and CFD summaries
/// (contracts §10/§11).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SolveStats {
    /// Number of physical DOFs (nodes for thermal, 3 × nodes for structural).
    pub n_dofs: usize,
    /// Number of solver equations after applying constraints.
    pub n_eq: usize,
    /// Number of non-zero entries in the assembled matrix.
    pub nnz: usize,
    /// Assembly wall time [s].
    pub assemble_s: f64,
    /// Factorization wall time [s].
    pub factor_s: f64,
    /// Solve (including iterations) wall time [s].
    pub solve_s: f64,
}

/// Reaction force and moment of one constrained group (contracts §10).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct GroupReaction {
    /// Name of the constrained group.
    pub group: String,
    /// Total reaction force [N].
    pub force: Vec3,
    /// Reaction moment about [`GroupReaction::about`] [N·m].
    pub moment: Vec3,
    /// Point the moment is taken about [m] (the group's node centroid).
    pub about: Vec3,
}

/// Displacement and rotation at one RBE2 remote point (contracts §10).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RemotePointResult {
    /// Index into the case's load list of the `remote` load.
    pub load_index: usize,
    /// Remote coupling point [m].
    pub point: Vec3,
    /// Translational displacement of the point [m].
    pub displacement: Vec3,
    /// Rotation of the point [rad].
    pub rotation: Vec3,
}

/// Modal effective-mass participation of one mode (contracts §10).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ModeParticipation {
    /// Participation factors per direction (dimensionless, mass-normalized).
    pub factor: Vec3,
    /// Effective modal mass per direction [kg].
    pub effective_mass: Vec3,
    /// Effective mass as a fraction of the total mass per direction.
    pub fraction: Vec3,
    /// Cumulative [`ModeParticipation::fraction`] up to and including this mode.
    pub cumulative: Vec3,
}

/// Heat flow across one boundary group (contracts §11); positive = leaving
/// the body.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct GroupHeatFlow {
    /// Name of the boundary group.
    pub group: String,
    /// Boundary-condition type name (e.g. `"convection"`).
    pub bc_type: String,
    /// Net heat flow [W]; positive = leaving the body.
    pub watts: f64,
}

/// Mesh quality metrics of a generated Tet10 mesh (contracts §8.3; this
/// module is the type's home, see the module docs).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshQualityReport {
    /// Number of mesh nodes.
    pub n_nodes: usize,
    /// Number of quadratic tetrahedra.
    pub n_tets: usize,
    /// Number of boundary triangles.
    pub n_boundary_tris: usize,
    /// Minimum normalized corner scaled Jacobian (1 = regular).
    pub min_quality: f64,
    /// Mean normalized corner scaled Jacobian.
    pub avg_quality: f64,
    /// Minimum over elements of detJ_min / detJ_max (curved Tet10).
    pub min_jacobian_ratio: f64,
    /// Quality histogram, bins `[0, 0.1)`, ..., `[0.9, 1.0]`.
    pub histogram: [usize; 10],
    /// Number of poor elements (quality < 0.1 or jacobian ratio < 0.2).
    pub n_poor: usize,
    /// Number of inverted elements (any detJ ≤ 0).
    pub n_inverted: usize,
    /// Up to 20 worst elements as `(element index, quality)`.
    pub worst_elements: Vec<(ElemIdx, f64)>,
    /// Human-readable quality warnings.
    pub warnings: Vec<String>,
}

/// Mesh size statistics embedded in every analysis summary (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MeshStats {
    /// Number of mesh nodes.
    pub n_nodes: usize,
    /// Number of elements (tets for FEM, cells for CFD).
    pub n_elements: usize,
    /// Minimum element quality, if known.
    pub min_quality: Option<f64>,
    /// Mean element quality, if known.
    pub avg_quality: Option<f64>,
}

/// `summary.json` payload, internally tagged by `kind`
/// (contracts §12.3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Summary {
    /// `structural.static` analysis.
    StructuralStatic(StaticSummary),
    /// `structural.modal` analysis.
    StructuralModal(ModalSummary),
    /// Thermal analysis (steady or transient).
    Thermal(ThermalSummary),
    /// CFD analysis (any flow type).
    Cfd(CfdSummary),
}

/// Summary of a `structural.static` analysis (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StaticSummary {
    /// Maximum displacement magnitude and where it occurs.
    pub max_displacement: Extremum,
    /// Maximum nodal (averaged) von Mises stress and where it occurs.
    pub max_von_mises: Extremum,
    /// Maximum unaveraged (Gauss point) von Mises stress [Pa].
    pub max_von_mises_gauss: f64,
    /// Minimum safety factor, `None` if no yield strength is known.
    pub min_safety_factor: Option<Extremum>,
    /// Required minimum safety factor from `[output]`.
    pub required_safety_factor: f64,
    /// `Some(min_safety_factor >= required_safety_factor)`, `None` if the
    /// safety factor is unknown.
    pub pass: Option<bool>,
    /// Reaction forces and moments per constrained group.
    pub reactions: Vec<GroupReaction>,
    /// Displacements and rotations at RBE2 remote points.
    pub remote_points: Vec<RemotePointResult>,
    /// Total model mass [kg], `None` if no density is known.
    pub total_mass: Option<f64>,
    /// Mesh size statistics.
    pub mesh: MeshStats,
    /// Solver statistics.
    pub solve: SolveStats,
}

/// Summary of a `structural.modal` analysis (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ModalSummary {
    /// One entry per computed mode.
    pub modes: Vec<ModeInfo>,
    /// Total model mass [kg] (from the full mass matrix, translational).
    pub total_mass: f64,
    /// Mesh size statistics.
    pub mesh: MeshStats,
    /// Solver statistics.
    pub solve: SolveStats,
}

/// One computed mode of a [`ModalSummary`] (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ModeInfo {
    /// 1-based mode number.
    pub index: usize,
    /// Natural frequency [Hz].
    pub frequency_hz: f64,
    /// `true` if the mode is a rigid-body mode.
    pub rigid: bool,
    /// Effective-mass participation of the mode.
    pub participation: ModeParticipation,
}

/// Summary of a thermal analysis (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ThermalSummary {
    /// `true` for `thermal.transient`, `false` for `thermal.steady`.
    pub transient: bool,
    /// Maximum temperature [K] and where it occurs.
    pub max_temperature: Extremum,
    /// Minimum temperature [K] and where it occurs.
    pub min_temperature: Extremum,
    /// Net heat flow per boundary group (positive = leaving the body).
    pub heat_flows: Vec<GroupHeatFlow>,
    /// Net boundary energy balance [W]: sum of [`ThermalSummary::heat_flows`]
    /// (positive = leaving the body; near zero at steady state). Additive
    /// optional field so summaries written before it deserialize as `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub energy_balance_w: Option<f64>,
    /// Probe temperature histories.
    pub probes: Vec<ProbeHistory>,
    /// Number of radiation Newton iterations (steady state), `None` for a
    /// purely linear solve.
    pub newton_iterations: Option<u32>,
    /// Mesh size statistics.
    pub mesh: MeshStats,
    /// Solver statistics.
    pub solve: SolveStats,
}

/// Temperature history at one probe point (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ProbeHistory {
    /// Probe name from the case file.
    pub name: String,
    /// Probe point [m].
    pub point: Vec3,
    /// Sample times [s] (single time for steady state).
    pub times: Vec<f64>,
    /// Probe temperatures [K], parallel to [`ProbeHistory::times`].
    pub values: Vec<f64>,
}

/// Summary of a CFD analysis (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CfdSummary {
    /// Solver that ran (e.g. `"simpleFoam"`, `"pimpleFoam"`).
    pub solver: String,
    /// Number of outer time/iteration steps executed.
    pub iterations: u64,
    /// Whether the run converged before the iteration limit.
    pub converged: bool,
    /// Total aerodynamic force on all part wall patches, if computed.
    pub force: Option<ForceResult>,
    /// Drag coefficient, if a reference velocity/area is available.
    pub drag_coefficient: Option<f64>,
    /// Lift coefficient, if a reference velocity/area is available.
    pub lift_coefficient: Option<f64>,
    /// Static pressure drop [Pa]: inlet area average − outlet area average.
    pub pressure_drop: Option<f64>,
    /// Wall `y+` statistics, one entry per wall patch.
    pub y_plus: Vec<YPlusStats>,
    /// Residual history as `(iteration, residuals)` pairs.
    pub residual_history: Vec<(u64, Vec<(String, f64)>)>,
    /// Force history as `(time, force)` pairs [s, N].
    pub force_history: Vec<(f64, Vec3)>,
    /// `checkMesh` summary, if the mesh check ran.
    pub check_mesh: Option<CheckMeshSummary>,
    /// Mesh size statistics.
    pub mesh: MeshStats,
}

/// Total aerodynamic force decomposition on the part patches
/// (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ForceResult {
    /// Total force [N].
    pub total: Vec3,
    /// Pressure contribution [N].
    pub pressure: Vec3,
    /// Viscous contribution [N].
    pub viscous: Vec3,
    /// Moment about [`ForceResult::about`] [N·m].
    pub moment: Vec3,
    /// Moment reference point [m] (default: part bounding-box center).
    pub about: Vec3,
}

/// Wall `y+` statistics of one wall patch (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct YPlusStats {
    /// Patch name.
    pub patch: String,
    /// Minimum `y+` on the patch.
    pub min: f64,
    /// Maximum `y+` on the patch.
    pub max: f64,
    /// Area-weighted mean `y+` on the patch.
    pub average: f64,
}

/// `checkMesh` output summary (contracts §12.3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CheckMeshSummary {
    /// Number of cells.
    pub cells: u64,
    /// Number of faces.
    pub faces: u64,
    /// Number of points.
    pub points: u64,
    /// Maximum mesh non-orthogonality [deg].
    pub max_non_orthogonality: f64,
    /// Maximum face skewness (dimensionless).
    pub max_skewness: f64,
    /// Maximum cell aspect ratio.
    pub max_aspect_ratio: f64,
    /// Whether all checks passed (`checkMesh` "Mesh OK.").
    pub ok: bool,
    /// Number of failed checks.
    pub failed_checks: u32,
    /// Verbatim `checkMesh` messages.
    pub messages: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn summary_is_internally_tagged_by_kind() {
        let summary = Summary::StructuralStatic(StaticSummary {
            max_displacement: Extremum {
                value: 1.0,
                location: [0.0, 1.0, 2.0],
                entity: 3,
            },
            ..StaticSummary::default()
        });
        let json = serde_json::to_string(&summary).expect("serialization of a finite summary");
        assert!(json.contains(r#""kind":"structural_static""#), "{json}");
        let back: Summary = serde_json::from_str(&json).expect("deserialization");
        assert_eq!(back, summary);
    }

    #[test]
    fn cfd_summary_serializes_all_fields() {
        let summary = Summary::Cfd(CfdSummary {
            solver: "simpleFoam".to_owned(),
            iterations: 100,
            converged: true,
            force: Some(ForceResult {
                total: [1.0, 0.0, 0.0],
                ..ForceResult::default()
            }),
            drag_coefficient: Some(0.3),
            lift_coefficient: Some(0.01),
            pressure_drop: Some(12.5),
            y_plus: vec![YPlusStats {
                patch: "walls".to_owned(),
                min: 0.5,
                max: 30.0,
                average: 5.0,
            }],
            residual_history: vec![(1, vec![("Ux".to_owned(), 0.1)])],
            force_history: vec![(0.5, [1.0, 2.0, 3.0])],
            check_mesh: Some(CheckMeshSummary {
                cells: 1000,
                ..CheckMeshSummary::default()
            }),
            mesh: MeshStats {
                n_nodes: 500,
                n_elements: 1000,
                min_quality: Some(0.4),
                avg_quality: Some(0.8),
            },
        });
        let json = serde_json::to_string(&summary).expect("serialization");
        let back: Summary = serde_json::from_str(&json).expect("deserialization");
        assert_eq!(back, summary);
    }
}
