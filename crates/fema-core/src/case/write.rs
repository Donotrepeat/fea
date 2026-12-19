//! Case TOML writer — task M0-08 (contracts §5).
//!
//! [`Case::to_toml_string`] produces the documented case-file layout:
//! `[case]`, `[geometry]`, `[mesh]` (+ `[[mesh.refine]]`), `[groups]` (inline
//! tables), `[[material]]`, `[[bc]]`, `[[load]]`, `[modal]`, `[time]`,
//! `[[probe]]`, `[cfd]`…, `[solver]`, `[output]`, in that order. Sections
//! that are absent or hold only defaults are skipped, so the output
//! re-parses to an equal [`Case`]. Floats round-trip bit-exactly.
//!
//! Implementation: the serde model already carries the `skip_serializing_if`
//! attributes for the optional tables, so `toml::to_string` gets us most of
//! the way (it also emits the correct dotted headers for nested tables like
//! `[cfd.mesh]`, and one-line arrays). The serialized text is re-parsed with
//! `toml_edit` to (a) render `[groups]` entries as one-line inline tables,
//! (b) drop `[solver]`/`[output]` when nothing but their defaults would be
//! written, and (c) prepend the standard header comment. The user's original
//! comments and formatting are not preserved (out of scope in v1).

use std::path::Path;

use super::CaseError;
use super::schema::{Case, OutputSpec, SolverSpec};

/// First line of every written case file.
const HEADER: &str = "# FEMA case file (SI units)";

impl Case {
    /// Serializes the case back to TOML in the documented case-file layout
    /// (contracts §5).
    ///
    /// Absent and default-valued sections are skipped; `[groups]` entries are
    /// rendered as one-line inline tables (`name = { faces = [12, 13] }`).
    /// The output re-parses to an equal [`Case`]; every `f64` survives the
    /// parse → write → parse cycle bit-identically.
    ///
    /// # Errors
    /// [`CaseError::Serialize`] when a value cannot be represented in TOML,
    /// or when the intermediate document fails to re-parse (an internal
    /// invariant; serde's TOML output is always valid TOML).
    pub fn to_toml_string(&self) -> Result<String, CaseError> {
        let compact = toml::to_string(self).map_err(|e| CaseError::Serialize(e.to_string()))?;
        let mut doc: toml_edit::DocumentMut = compact
            .parse()
            .map_err(|e: toml_edit::TomlError| CaseError::Serialize(e.to_string()))?;

        // `[solver]` and `[output]` are struct-valued fields without
        // `skip_serializing_if` (they have non-trivial defaults), so the
        // serializer would always emit them. Drop the tables when they hold
        // nothing but defaults; they re-parse to the same `Case`.
        if self.solver == SolverSpec::default() {
            doc.remove("solver");
        }
        if self.output == OutputSpec::default() {
            doc.remove("output");
        }

        // `[groups]` must read like `name = { faces = [12, 13] }`, one line
        // per group, not as `[groups.name]` sub-tables. The keys carried
        // `[groups.name]` header decor, so they are auto-formatted back to
        // the default `key = value` spacing; `into_inline_table` auto-formats
        // the values the same way, making the rendering deterministic.
        if let Some(table) = doc
            .get_mut("groups")
            .and_then(|groups| groups.as_table_mut())
        {
            for (mut key, item) in table.iter_mut() {
                key.fmt();
                if item.is_table() {
                    let taken = std::mem::take(item);
                    if let toml_edit::Item::Table(group) = taken {
                        *item = toml_edit::Item::Value(group.into_inline_table().into());
                    }
                }
            }
        }

        let body = doc.to_string();
        let mut out = String::with_capacity(HEADER.len() + 1 + body.len());
        out.push_str(HEADER);
        out.push('\n');
        out.push_str(&body);
        Ok(out)
    }

    /// Writes the case to `path`, atomically.
    ///
    /// The TOML text is written to a temporary file in the same directory
    /// (so the final `rename` stays on one filesystem), flushed to disk, and
    /// then renamed over `path`. A crash mid-write can therefore never
    /// destroy an existing case file.
    ///
    /// # Errors
    /// [`CaseError::Serialize`] from [`Case::to_toml_string`]; [`CaseError::Io`]
    /// when creating or writing the temporary file, or renaming it, fails.
    pub fn save(&self, path: &Path) -> Result<(), CaseError> {
        let text = self.to_toml_string()?;
        let path_display = path.display().to_string();
        let dir = path.parent().unwrap_or_else(|| Path::new("."));
        let file_name = path.file_name().map_or_else(
            || "case.toml".to_owned(),
            |name| name.to_string_lossy().into_owned(),
        );
        // pid + nanos keeps concurrent saves to the same path from clobbering
        // each other's temporary file.
        let tmp = dir.join(format!(
            ".{file_name}.{}.{}.tmp",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos()),
        ));

        let write = || -> std::io::Result<()> {
            use std::io::Write as _;
            let mut file = std::fs::File::create(&tmp)?;
            file.write_all(text.as_bytes())?;
            file.sync_all()?;
            drop(file);
            std::fs::rename(&tmp, path)
        };
        if let Err(source) = write() {
            // Best effort: never leave the partial temp file behind.
            let _ = std::fs::remove_file(&tmp);
            return Err(CaseError::Io {
                path: path_display,
                source,
            });
        }
        Ok(())
    }
}
