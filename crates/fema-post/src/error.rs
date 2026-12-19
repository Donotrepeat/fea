//! Post-processing errors — task M0-15.
//!
//! [`StoreError`] is the error type of the results-directory store
//! (contracts §12.4 and §17). All variants try to name the offending file.

use std::path::Path;

/// Errors from reading or writing a results directory (contracts §12.4).
#[derive(Debug, thiserror::Error)]
pub enum StoreError {
    /// A file or directory operation failed; the message names the file.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    /// A JSON file (manifest, summary, mesh header, patches) could not be
    /// parsed or serialized; the message names the file.
    #[error("json error: {0}")]
    Json(#[from] serde_json::Error),
    /// A stored file does not match the expected layout (wrong length,
    /// truncated raw array, unknown mesh kind, ...); the message names the
    /// file or the field/step involved.
    #[error("{0}")]
    Format(String),
}

/// Errors from writing VTK output files (contracts §12.4 `vtk/`, task M1-19).
///
/// All variants try to name the offending file or field.
#[derive(Debug, thiserror::Error)]
pub enum VtkError {
    /// A file could not be created or written; the message names the file.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    /// The mesh or a field does not match what the writer expects (invalid
    /// field location for the mesh kind, wrong field length, inconsistent
    /// offsets, ...); the message names the field or file involved.
    #[error("{0}")]
    Format(String),
}

impl VtkError {
    /// Builds a [`VtkError::Io`] whose message names `path`.
    pub fn io(path: &Path, source: std::io::Error) -> Self {
        VtkError::Io(std::io::Error::new(
            source.kind(),
            format!("{}: {}", path.display(), source),
        ))
    }

    /// Builds a [`VtkError::Format`] message naming `path`.
    pub fn format(path: &Path, message: impl std::fmt::Display) -> Self {
        VtkError::Format(format!("{}: {}", path.display(), message))
    }
}

impl StoreError {
    /// Builds a [`StoreError::Io`] whose message names `path`.
    pub fn io(path: &Path, source: std::io::Error) -> Self {
        StoreError::Io(std::io::Error::new(
            source.kind(),
            format!("{}: {}", path.display(), source),
        ))
    }

    /// Builds a [`StoreError::Json`] whose message names `path`.
    pub fn json(path: &Path, source: serde_json::Error) -> Self {
        StoreError::Json(serde_json::Error::io(std::io::Error::other(format!(
            "{}: {}",
            path.display(),
            source
        ))))
    }

    /// Builds a [`StoreError::Format`] message naming `path`.
    pub fn format(path: &Path, message: impl std::fmt::Display) -> Self {
        StoreError::Format(format!("{}: {}", path.display(), message))
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::{StoreError, VtkError};

    #[test]
    fn format_error_names_the_file() {
        let err = StoreError::format(Path::new("fields/static/p.f64"), "truncated");
        assert!(err.to_string().contains("fields/static/p.f64"));
        assert!(err.to_string().contains("truncated"));
    }

    #[test]
    fn io_error_names_the_file() {
        let err = StoreError::io(
            Path::new("mesh/nodes.f64"),
            std::io::Error::other("disk full"),
        );
        assert!(err.to_string().contains("mesh/nodes.f64"));
        assert!(err.to_string().contains("disk full"));
    }

    #[test]
    fn vtk_error_helpers_name_the_file() {
        let io = VtkError::io(
            Path::new("vtk/static.vtu"),
            std::io::Error::other("permission denied"),
        );
        assert!(io.to_string().contains("vtk/static.vtu"));
        assert!(io.to_string().contains("permission denied"));

        let format = VtkError::format(Path::new("vtk/static.vtu"), "bad field \"p\"");
        assert!(format.to_string().contains("vtk/static.vtu"));
        assert!(format.to_string().contains("bad field \"p\""));
    }
}
