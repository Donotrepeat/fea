//! Result summaries — task M0-15.

use fema_core::ids::Vec3;
use serde::{Deserialize, Serialize};

/// A scalar field extremum and the entity at which it occurs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Extremum {
    /// Extreme scalar value in the field's SI unit.
    pub value: f64,
    /// Location of the extremum [m].
    pub location: Vec3,
    /// Zero-based index of the entity carrying the value.
    pub entity: u32,
}
