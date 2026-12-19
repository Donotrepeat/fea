//! Report errors — task M2-14, seeded by task M2-13.
//!
//! [`ReportError`] is the error type of the report crate (contracts §17).
//! Task M2-13 (the report-image rasterizer) created the enum with the
//! variants it needs; later report tasks extend it **additively**.

use std::path::Path;

/// Errors from report generation (contracts §17).
#[derive(Debug, thiserror::Error)]
pub enum ReportError {
    /// A file or directory operation failed.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    /// Reading the results directory (manifest, summary, …) failed.
    #[error(transparent)]
    Store(#[from] fema_post::StoreError),
    /// A JSON file inside the results directory could not be parsed; `path`
    /// names the file (root-relative).
    #[error("failed to parse {path}: {message}")]
    Json {
        /// The JSON file that could not be parsed.
        path: String,
        /// Parse error message.
        message: String,
    },
    /// Encoding a report image to PNG failed.
    #[error("png encoding failed: {0}")]
    Png(#[from] png::EncodingError),
    /// Invalid arguments (e.g. a zero image size or an image too small to
    /// hold the color legend); the message says what to change.
    #[error("{0}")]
    Invalid(String),
    /// Rendering the embedded report template failed. The template is a
    /// compile-time constant, so this indicates an internal bug rather than
    /// bad user data; the message is the minijinja error.
    #[error("report template error: {0}")]
    Template(String),
    /// Compiling the Typst report or exporting it to PDF failed (task
    /// M2-16). The Typst source is kept next to the PDF (`report/report.typ`)
    /// and can be re-compiled with the `typst` CLI to reproduce the problem.
    #[error("typst PDF error: {0}")]
    Typst(String),
    /// The requested report writer is not available in this build (e.g.
    /// `write_pdf` with the crate's `pdf` cargo feature disabled).
    #[error("{0}")]
    Unavailable(&'static str),
}

impl ReportError {
    /// Builds a [`ReportError::Io`] whose message names `path` (wave 13,
    /// W13-3). Keeps the existing [`ReportError::Io`] variant shape while
    /// giving user-facing errors the offending file/directory (§17).
    #[must_use]
    pub fn io(path: &Path, source: std::io::Error) -> Self {
        Self::Io(std::io::Error::new(
            source.kind(),
            format!("{}: {source}", path.display()),
        ))
    }
}

impl From<minijinja::Error> for ReportError {
    fn from(err: minijinja::Error) -> Self {
        Self::Template(err.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_names_the_problem() {
        let err = ReportError::Invalid("width must be at least 1".to_owned());
        assert!(err.to_string().contains("width must be at least 1"));
    }

    #[test]
    fn io_helper_names_the_path() {
        let err = ReportError::io(
            Path::new("/tmp/results/report/report.html"),
            std::io::Error::new(std::io::ErrorKind::PermissionDenied, "permission denied"),
        );
        let message = err.to_string();
        assert!(
            message.contains("/tmp/results/report/report.html"),
            "path missing: {message}"
        );
        assert!(message.contains("permission denied"), "{message}");
    }
}
