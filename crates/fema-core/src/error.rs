//! Crate-level error re-exports.
//!
//! Each module defines its own error type. Re-export those types here as the
//! corresponding modules are implemented, without wrapping them in another
//! crate-wide error enum.

pub use crate::assign::AssignError;
pub use crate::case::CaseError;
pub use crate::config::ConfigError;
pub use crate::groups::GroupError;
pub use crate::material::MaterialError;
pub use crate::tools::ToolError;
