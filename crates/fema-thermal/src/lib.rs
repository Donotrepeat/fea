//! Steady and transient thermal analysis.

pub mod bcs;
pub use bcs::{prescribe_fixed_temperature, thermal_loads};

pub mod capacity;
pub use capacity::element_capacity;

pub mod conductivity;
pub use conductivity::{conductivity_tensor, element_conductivity};

pub mod convection;
pub use convection::{
    ConvectionContrib, convection_face, convection_face_checked, face_load, face_mass,
};

pub mod error;
pub use error::ThermalError;

pub mod flux;
pub use flux::recover_heat_flux;

pub mod heat_flow;
pub use heat_flow::boundary_heat_flows;

pub mod model;
pub use model::{ThermalModel, build_thermal_model};

pub mod radiation;
pub use radiation::{radiation_face, radiation_face_checked};

pub mod results;
pub use results::{
    steady_result_set, thermal_summary, transient_result_set, write_thermal_result_set_vtk,
};

pub mod steady;
pub use steady::{SteadySolution, solve_steady};

pub mod transient;
pub use transient::{TransientSolution, solve_transient};
