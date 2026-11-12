//! FEMA user configuration file (`~/.config/fema/config.toml`, contracts §7).
//!
//! The file is optional. The only section defined so far is `[tools]`, which
//! pins paths to external tools (see [`crate::tools::ToolPaths`] for the
//! detection order: env var > config file > auto-detect).

use std::io;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::tools::ToolPaths;

/// Top-level FEMA user configuration (contracts §7).
///
/// Lives at `$XDG_CONFIG_HOME/fema/config.toml` (typically
/// `~/.config/fema/config.toml`). The file is optional; an absent file yields
/// the all-default configuration.
///
/// ```toml
/// [tools]
/// gmsh = "/usr/bin/gmsh"
/// openfoam_bashrc = "/usr/lib/openfoam/openfoam2412/etc/bashrc"
/// calculix = "ccx"
/// elmer = "ElmerSolver"
/// ```
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FemaConfig {
    /// External tool path overrides. Every entry is optional and may be a
    /// bare command name (resolved through `PATH` when the tool is spawned).
    #[serde(default)]
    pub tools: ToolPaths,
}

/// Error while reading or parsing the config file.
///
/// We distinguish *absent* (never an error) from *present but broken*.
#[derive(Debug, thiserror::Error)]
pub enum ConfigError {
    /// The file exists but is not valid TOML / has an invalid shape.
    #[error("invalid config file {path}: {source}")]
    Parse {
        /// Path of the offending file.
        path: String,
        /// The TOML parse error (includes line/column).
        #[source]
        source: toml::de::Error,
    },
    /// The file exists but could not be read (permissions, …).
    #[error("io error reading {path}: {source}")]
    Io {
        /// Path of the offending file.
        path: String,
        /// The underlying I/O error.
        #[source]
        source: io::Error,
    },
}

impl FemaConfig {
    /// Path of the config file: `$XDG_CONFIG_HOME/fema/config.toml`, falling
    /// back to `~/.config/fema/config.toml`.
    ///
    /// `None` if no config directory can be determined (in that case the
    /// config file is simply not used).
    #[must_use]
    pub fn path() -> Option<PathBuf> {
        dirs::config_dir().map(|dir| dir.join("fema").join("config.toml"))
    }

    /// Reads the config file. Returns the default configuration when the file
    /// does not exist (or no config directory is available); a present but
    /// unreadable/unparseable file is an error.
    ///
    /// # Errors
    /// [`ConfigError`] when the file exists but cannot be read or parsed.
    pub fn load() -> Result<Self, ConfigError> {
        match Self::path() {
            Some(path) => read_config(&path),
            None => Ok(Self::default()),
        }
    }

    /// Parses TOML text as a [`FemaConfig`].
    ///
    /// # Errors
    /// [`ConfigError::Parse`] when the text is not valid TOML for this type.
    pub fn from_toml_str(text: &str) -> Result<Self, ConfigError> {
        let path = Self::path()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "config.toml".to_owned());
        toml::from_str(text).map_err(|source| ConfigError::Parse { path, source })
    }
}

fn read_config(path: &Path) -> Result<FemaConfig, ConfigError> {
    match std::fs::read_to_string(path) {
        Ok(text) => FemaConfig::from_toml_str(&text),
        // Absent file = no user configuration at all — perfectly fine.
        Err(source) if source.kind() == io::ErrorKind::NotFound => Ok(FemaConfig::default()),
        Err(source) => Err(ConfigError::Io {
            path: path.display().to_string(),
            source,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"
        # FEMA user configuration
        [tools]
        gmsh = "/usr/bin/gmsh"
        openfoam_bashrc = "/usr/lib/openfoam/openfoam2412/etc/bashrc"
        calculix = "ccx"
        elmer = "ElmerSolver"
    "#;

    #[test]
    fn parses_sample_config() {
        let cfg = FemaConfig::from_toml_str(SAMPLE).expect("sample must parse");
        let tools = &cfg.tools;
        assert_eq!(tools.gmsh.as_deref(), Some(Path::new("/usr/bin/gmsh")));
        assert_eq!(
            tools.openfoam_bashrc.as_deref(),
            Some(Path::new("/usr/lib/openfoam/openfoam2412/etc/bashrc"))
        );
        assert_eq!(tools.calculix.as_deref(), Some(Path::new("ccx")));
        assert_eq!(tools.elmer.as_deref(), Some(Path::new("ElmerSolver")));
    }

    #[test]
    fn empty_and_partial_config_is_ok() {
        let cfg = FemaConfig::from_toml_str("").expect("empty config must parse");
        assert_eq!(cfg, FemaConfig::default());

        let cfg = FemaConfig::from_toml_str("[tools]\ngmsh = \"/usr/bin/gmsh\"\n")
            .expect("partial config must parse");
        assert!(cfg.tools.gmsh.is_some());
        assert!(cfg.tools.elmer.is_none());
    }

    #[test]
    fn unknown_keys_are_rejected() {
        // Typo catch: "gsmsh" instead of "gmsh".
        let err = FemaConfig::from_toml_str("[tools]\ngsmsh = \"/usr/bin/gmsh\"\n")
            .expect_err("unknown key must be rejected");
        let msg = err.to_string();
        assert!(msg.contains("unknown field"), "unexpected message: {msg}");
        assert!(msg.contains("gsmsh"), "unexpected message: {msg}");

        let err =
            FemaConfig::from_toml_str("[tooze]\n").expect_err("unknown table must be rejected");
        assert!(err.to_string().contains("unknown field"));
    }

    #[test]
    fn parse_error_reports_file_and_position() {
        let err = FemaConfig::from_toml_str("[tools]\ngmsh = no-quotes\n")
            .expect_err("invalid TOML must be rejected");
        let msg = err.to_string();
        assert!(msg.contains("config.toml"), "unexpected message: {msg}");
        assert!(
            msg.contains("line 2") && msg.contains("column 8"),
            "line/column missing from: {msg}"
        );
    }

    #[test]
    fn path_is_fema_config_toml() {
        // Not every environment has a config dir; if it does, the path layout
        // must be `<config>/fema/config.toml`.
        if let Some(path) = FemaConfig::path() {
            assert!(
                path.ends_with("fema/config.toml"),
                "unexpected path: {path:?}"
            );
        }
    }
}
