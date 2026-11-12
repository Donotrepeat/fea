//! Case TOML writer — task M0-08.
//!
//! Stub for now: plain `toml::to_string_pretty`. M0-08 replaces this with
//! the canonical table layout (matching the documented case-file style).

use super::CaseError;
use super::schema::Case;

impl Case {
    /// Serializes the case back to TOML (contracts §5).
    ///
    /// # Stub
    /// Plain `toml::to_string_pretty`; task M0-08 writes the canonical
    /// case-file layout.
    ///
    /// # Errors
    /// [`CaseError::Serialize`] when the value cannot be serialized.
    pub fn to_toml_string(&self) -> Result<String, CaseError> {
        toml::to_string_pretty(self).map_err(|e| CaseError::Serialize(e.to_string()))
    }
}
