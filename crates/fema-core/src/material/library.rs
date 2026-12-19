//! Material library container — contracts §4.2 (library files, user file,
//! built-ins, lookup by name).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock};

use serde::Serialize;
use tracing::{debug, warn};

use super::record::MaterialFile;
use super::{Material, MaterialError};

/// Names of the built-in materials, in `builtin_materials.toml` document
/// order. Used for stable `fema materials list` ordering (M2-11) and kept in
/// sync with the TOML by tests.
pub const BUILTIN_NAMES: &[&str] = &[
    "Steel",
    "StainlessSteel304",
    "Al6061-T6",
    "Al7075-T6",
    "Copper",
    "Ti6Al4V",
    "CastIron",
    "Brass",
    "Glass",
    "Polycarbonate",
    "PEEK",
    "PLA",
    "PETG",
    "ABS",
    "NylonPA12",
];

/// The built-in library, parsed once and shared as an `Arc`.
static BUILTIN: LazyLock<Arc<MaterialLibrary>> = LazyLock::new(|| {
    Arc::new(
        match MaterialLibrary::from_toml_str(
            include_str!("builtin_materials.toml"),
            MaterialSource::BuiltIn,
        ) {
            Ok(library) => library,
            Err(err) => panic!(
                "built-in material file `builtin_materials.toml` is invalid (this is a bug in fema): {err}"
            ),
        },
    )
});

/// Where a material in a [`MaterialLibrary`] came from (case diagnostics).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum MaterialSource {
    /// Shipped with fema in `builtin_materials.toml`.
    #[default]
    BuiltIn,
    /// Loaded from the user's `$XDG_CONFIG_HOME/fema/materials.toml`.
    User,
    /// Defined inline inside a case file.
    Inline,
}

/// Named material set used for case-file lookups: `name` → (material, source).
///
/// Entries are stored under their original casing but matched
/// case-insensitively on lookup (`get("al6061-t6")` finds `Al6061-T6`); names
/// differing only in case are not allowed to coexist.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MaterialLibrary {
    materials: BTreeMap<String, (Material, MaterialSource)>,
}

impl MaterialLibrary {
    /// A library with no materials at all.
    pub fn empty() -> Self {
        Self::default()
    }

    /// The library shipped with fema (`builtin_materials.toml`, embedded at
    /// compile time), parsed once and shared as an [`Arc`].
    ///
    /// Panics only if the embedded file is invalid — that would be a
    /// packaging bug in fema itself, never a user-input error.
    pub fn builtin() -> Arc<Self> {
        Arc::clone(&BUILTIN)
    }

    /// An owned clone of the built-in library (for callers that need a
    /// `MaterialLibrary` by value).
    pub fn builtin_owned() -> Self {
        Self::clone(&*Self::builtin())
    }

    /// Parses a `[[material]]`-based TOML document and validates every entry.
    ///
    /// Materials are stored under their names; for duplicate names (or names
    /// differing only in case) the later entry wins (with a warning).
    pub fn from_toml_str(s: &str, source: MaterialSource) -> Result<Self, MaterialError> {
        let file: MaterialFile =
            toml::from_str(s).map_err(|e| MaterialError::Parse(e.to_string()))?;

        let mut library = Self::empty();
        for named in file.materials {
            let material = Material::from_record(&named.name, &named.record)?;
            library.insert(material, source);
        }
        Ok(library)
    }

    /// Path of the user material file: `$XDG_CONFIG_HOME/fema/materials.toml`
    /// or `~/.config/fema/materials.toml` (via `dirs::config_dir()`).
    pub fn user_file_path() -> Option<PathBuf> {
        dirs::config_dir().map(|dir| dir.join("fema").join("materials.toml"))
    }

    /// The material set fema runs with by default: the built-ins overlaid with
    /// the user file (contracts §4.2). A missing user file is normal; a user
    /// file that exists but is unreadable or unparsable aborts with an error
    /// naming the file.
    pub fn load_default() -> Result<Self, MaterialError> {
        let dirs = dirs::config_dir();
        if dirs.is_none() {
            debug!("no user config directory; using built-in materials only");
        }
        Self::load_user(dirs.as_deref())
    }

    /// [`MaterialLibrary::builtin`] overlaid with the user material file under
    /// the config root `dirs` (`<dirs>/fema/materials.toml`) — the
    /// explicit-directory variant of [`MaterialLibrary::load_default`]. The
    /// CLI `--config <dir>` flag supplies `dirs` to override the default
    /// location (mostly for tests); `None` skips the user file entirely and
    /// yields the built-ins unchanged.
    ///
    /// User entries replace built-ins of the same name (case-insensitive,
    /// warned via `tracing`). A missing user file is normal; an existing but
    /// unreadable or unparsable file aborts with an error naming the file.
    pub fn load_user(dirs: Option<&Path>) -> Result<Self, MaterialError> {
        let Some(dirs) = dirs else {
            return Ok((*Self::builtin()).clone());
        };
        let path = dirs.join("fema").join("materials.toml");
        if !path.exists() {
            debug!(path = %path.display(), "no user material file; using built-ins only");
            return Ok((*Self::builtin()).clone());
        }
        let mut library = (*Self::builtin()).clone();
        library.load_user_overlay(&path)?;
        Ok(library)
    }

    /// Reads and merges one user file into `self`, replacing built-ins of the
    /// same name with a warning. Private seam so the merge rules are
    /// testable without rewriting `XDG_CONFIG_HOME`.
    fn load_user_overlay(&mut self, path: &Path) -> Result<(), MaterialError> {
        let text = std::fs::read_to_string(path)
            .map_err(|source| with_file_context(MaterialError::Io(source), path))?;
        let user = Self::from_toml_str(&text, MaterialSource::User)
            .map_err(|err| with_file_context(err, path))?;

        for (name, (material, _)) in user.materials {
            match self.lookup_key(&name).map(str::to_owned) {
                Some(existing) if existing == name => {
                    warn!("user material '{name}' overrides a built-in definition");
                }
                Some(existing) => {
                    warn!(
                        "user material '{name}' overrides built-in '{existing}' (differing only in case)"
                    );
                    self.materials.remove(&existing);
                }
                None => {}
            }
            self.materials
                .insert(name, (material, MaterialSource::User));
        }
        Ok(())
    }

    /// Adds (or replaces) a material under its own name.
    ///
    /// A later definition wins over an earlier one with the same name —
    /// including names differing only in case, whose earlier entry is removed
    /// so lookups stay unambiguous.
    pub fn insert(&mut self, material: Material, source: MaterialSource) {
        if let Some(existing) = self.lookup_key(&material.name).map(str::to_owned) {
            if existing != material.name {
                warn!(
                    "material '{}' is redefined as '{}' (differing only in case); the later definition wins",
                    existing, material.name
                );
                self.materials.remove(&existing);
            } else {
                warn!(
                    "material '{}' is defined more than once; the later definition wins",
                    material.name
                );
            }
        }
        self.materials
            .insert(material.name.clone(), (material, source));
    }

    /// Key under which `name` resolves: the exact key if present, otherwise
    /// the stored name differing only in ASCII case.
    fn lookup_key<'a>(&'a self, name: &'a str) -> Option<&'a str> {
        if self.materials.contains_key(name) {
            return Some(name);
        }
        self.materials
            .keys()
            .find(|key| key.eq_ignore_ascii_case(name))
            .map(String::as_str)
    }

    /// Looks up a material by name. An exact match wins; otherwise names are
    /// matched case-insensitively, so `get("al6061-t6")` finds `Al6061-T6`.
    pub fn get(&self, name: &str) -> Option<&Material> {
        let key = self.lookup_key(name)?;
        self.materials.get(key).map(|(material, _)| material)
    }

    /// Looks up where the named material came from, if it exists (same
    /// case-insensitive matching as [`MaterialLibrary::get`]).
    pub fn source(&self, name: &str) -> Option<MaterialSource> {
        let key = self.lookup_key(name)?;
        self.materials.get(key).map(|(_, source)| *source)
    }

    /// All material names, sorted alphabetically.
    pub fn names(&self) -> Vec<String> {
        self.materials.keys().cloned().collect()
    }

    /// Best fuzzy match for `name` among the library's materials, by
    /// Jaro–Winkler similarity `> 0.8` (case-insensitive); ties go to the
    /// alphabetically first candidate.
    pub fn suggest(&self, name: &str) -> Option<String> {
        let lowered = name.to_ascii_lowercase();
        let mut best: Option<(f64, &String)> = None;
        for key in self.materials.keys() {
            let score = strsim::jaro_winkler(&lowered, &key.to_ascii_lowercase());
            if score > 0.8 && best.is_none_or(|(best_score, _)| score > best_score) {
                best = Some((score, key));
            }
        }
        best.map(|(_, key)| key.clone())
    }
}

/// Attaches the path of the material file an error came from.
///
/// Every error raised while loading a material file (parse, validation and
/// I/O) is wrapped, so the user always learns *which* file is broken.
fn with_file_context(err: MaterialError, path: &Path) -> MaterialError {
    MaterialError::InFile {
        path: path.to_path_buf(),
        source: Box::new(err),
    }
}

#[cfg(test)]
mod tests {
    use tempfile::TempDir;

    use super::*;
    use crate::material::Elastic;
    use crate::material::record::{ElasticModel, MaterialFile, MaterialRecord};

    /// A two-material file (one isotropic, one orthotropic).
    const TWO_MATERIAL_TOML: &str = r#"
        [[material]]
        name = "Al6061-T6"
        model = "isotropic"
        youngs_modulus = 68.9e9
        poisson_ratio = 0.33
        conductivity = 167.0

        [[material]]
        name = "CFRP"
        model = "orthotropic"
        e1 = 150e9
        e2 = 10e9
        e3 = 10e9
        g12 = 5e9
        g23 = 3e9
        g13 = 5e9
        nu12 = 0.3
        nu23 = 0.3
        nu13 = 0.3
        conductivity = [4.0, 2.0, 2.0]
    "#;

    #[test]
    fn builtin_library_defines_all_builtins_in_document_order() {
        let library = MaterialLibrary::builtin();
        assert_eq!(library.names().len(), BUILTIN_NAMES.len());
        for name in BUILTIN_NAMES {
            assert!(library.get(name).is_some(), "built-in '{name}' is missing");
            assert_eq!(library.source(name), Some(MaterialSource::BuiltIn));
        }

        // BUILTIN_NAMES mirrors the TOML document order, and built-in names
        // are unique case-insensitively.
        let file: MaterialFile = toml::from_str(include_str!("builtin_materials.toml")).unwrap();
        let doc_names: Vec<&str> = file.materials.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(doc_names, BUILTIN_NAMES);

        let mut lowered: Vec<String> = doc_names.iter().map(|n| n.to_ascii_lowercase()).collect();
        lowered.sort();
        lowered.dedup();
        assert_eq!(
            lowered.len(),
            doc_names.len(),
            "built-in names must be unique case-insensitively"
        );
    }

    #[test]
    fn every_builtin_validates_and_round_trips() {
        // The real "parses" check: every record re-validated through
        // Material::from_record, matching the library's stored material, and
        // round-tripping back to an identical record.
        let library = MaterialLibrary::builtin();
        let file: MaterialFile = toml::from_str(include_str!("builtin_materials.toml")).unwrap();
        for named in &file.materials {
            let material = Material::from_record(&named.name, &named.record)
                .unwrap_or_else(|err| panic!("built-in '{}' must validate: {err}", named.name));
            assert_eq!(library.get(&named.name), Some(&material));
            assert_eq!(material.to_record(), named.record);
        }
    }

    #[test]
    fn builtin_materials_are_physical() {
        let library = MaterialLibrary::builtin();
        for name in BUILTIN_NAMES {
            let material = library.get(name).unwrap();
            let density = material
                .density
                .unwrap_or_else(|| panic!("built-in '{name}' has no density"));
            assert!(density > 0.0, "built-in '{name}': density = {density}");

            let Some(Elastic::Isotropic {
                youngs_modulus,
                poisson_ratio,
            }) = &material.elastic
            else {
                panic!(
                    "built-in '{name}' must be isotropic, got {:?}",
                    material.elastic
                );
            };
            assert!(
                youngs_modulus > &0.0,
                "built-in '{name}': E = {youngs_modulus}"
            );
            assert!(
                -1.0 < *poisson_ratio && *poisson_ratio < 0.5,
                "built-in '{name}': ν = {poisson_ratio}"
            );

            // Metals and plastics carry a yield strength; glass is the only
            // built-in without one (brittle, fails at the tensile strength;
            // grey cast iron uses its ultimate strength as the limit).
            if *name != "Glass" {
                let y = material
                    .yield_strength
                    .unwrap_or_else(|| panic!("built-in '{name}' has no yield strength"));
                assert!(y > 0.0, "built-in '{name}': yield_strength = {y}");
            }
        }
    }

    #[test]
    fn structural_steel_is_in_handbook_range() {
        let library = MaterialLibrary::builtin();
        let steel = library.get("Steel").unwrap();
        let Some(Elastic::Isotropic {
            youngs_modulus: e,
            poisson_ratio: nu,
        }) = &steel.elastic
        else {
            panic!("Steel must be isotropic");
        };
        assert!((200e9..=210e9).contains(e), "steel E = {e}");
        assert!((0.27..=0.31).contains(nu), "steel ν = {nu}");
        let density = steel.density.unwrap();
        assert!((7700.0..=7900.0).contains(&density), "steel ρ = {density}");
    }

    #[test]
    fn pla_density_is_below_1300() {
        let library = MaterialLibrary::builtin();
        let pla = library.get("PLA").unwrap();
        assert!(pla.density.unwrap() < 1300.0);
    }

    #[test]
    fn builtin_lookup_is_case_insensitive() {
        let library = MaterialLibrary::builtin();
        assert_eq!(
            library.get("al6061-t6").map(|m| m.name.as_str()),
            Some("Al6061-T6")
        );
        assert_eq!(
            library.get("AL6061-T6").map(|m| m.name.as_str()),
            Some("Al6061-T6")
        );
        assert_eq!(library.source("al6061-t6"), Some(MaterialSource::BuiltIn));
        assert!(library.get("plA").is_some());
        assert!(library.get("nope").is_none());
    }

    #[test]
    fn lookups_are_case_insensitive_for_any_library() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material::from_record("Al6061-T6", &built_in_steel()).unwrap(),
            MaterialSource::Inline,
        );
        assert_eq!(
            library.get("al6061-T6").map(|m| m.name.as_str()),
            Some("Al6061-T6")
        );
        assert_eq!(library.source("AL6061-t6"), Some(MaterialSource::Inline));
    }

    #[test]
    fn parses_two_materials_with_values_intact() {
        let library =
            MaterialLibrary::from_toml_str(TWO_MATERIAL_TOML, MaterialSource::User).unwrap();

        assert_eq!(
            library.names(),
            vec!["Al6061-T6".to_owned(), "CFRP".to_owned()]
        );
        assert_eq!(library.source("Al6061-T6"), Some(MaterialSource::User));
        assert_eq!(library.source("nope"), None);
        assert!(library.get("nope").is_none());

        // All values in these files are exact in binary floating point, so no
        // tolerance is needed.
        let al = library.get("Al6061-T6").unwrap();
        assert_eq!(
            al.elastic,
            Some(crate::material::Elastic::Isotropic {
                youngs_modulus: 68.9e9,
                poisson_ratio: 0.33,
            })
        );
        assert_eq!(
            al.conductivity,
            Some(crate::material::Conductivity::Isotropic(167.0))
        );

        let cfrp = library.get("CFRP").unwrap();
        assert_eq!(
            cfrp.elastic,
            Some(crate::material::Elastic::Orthotropic {
                e1: 150e9,
                e2: 10e9,
                e3: 10e9,
                g12: 5e9,
                g23: 3e9,
                g13: 5e9,
                nu12: 0.3,
                nu23: 0.3,
                nu13: 0.3,
            })
        );
        assert_eq!(
            cfrp.conductivity,
            Some(crate::material::Conductivity::Orthotropic([4.0, 2.0, 2.0]))
        );
    }

    #[test]
    fn empty_and_comment_only_files_parse() {
        for text in ["", "# just a comment\n"] {
            let library = MaterialLibrary::from_toml_str(text, MaterialSource::BuiltIn).unwrap();
            assert!(library.names().is_empty());
        }
    }

    #[test]
    fn unparsable_and_invalid_entries_are_reported() {
        // [[material]] without a `name` key: the serde error carries the row
        // context.
        let err = MaterialLibrary::from_toml_str(
            "[[material]]\nmodel = \"isotropic\"",
            MaterialSource::User,
        )
        .unwrap_err();
        assert!(matches!(err, MaterialError::Parse(_)));

        let err = MaterialLibrary::from_toml_str("not a material file", MaterialSource::User)
            .unwrap_err();
        assert!(matches!(err, MaterialError::Parse(ref msg) if msg.contains("material")));

        // Out-of-range values surface as validation errors naming the entry.
        let err = MaterialLibrary::from_toml_str(
            "[[material]]\nname = \"Bad\"\nmodel = \"isotropic\"\nyoungs_modulus = -1.0\npoisson_ratio = 0.3",
            MaterialSource::User,
        )
        .unwrap_err();
        assert!(matches!(err, MaterialError::Invalid { name, .. } if name == "Bad"));
    }

    #[test]
    fn user_entries_replace_builtins() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material::from_record("Steel", &built_in_steel()).unwrap(),
            MaterialSource::BuiltIn,
        );
        assert_eq!(library.source("Steel"), Some(MaterialSource::BuiltIn));

        let dir = TempDir::new().unwrap();
        let path = dir.path().join("materials.toml");
        std::fs::write(
            &path,
            r#"
            [[material]]
            name = "Steel"
            model = "isotropic"
            youngs_modulus = 200e9
            poisson_ratio = 0.3
            "#,
        )
        .unwrap();

        library.load_user_overlay(&path).unwrap();

        // The user definition wins and its values apply.
        let steel = library.get("Steel").unwrap();
        match &steel.elastic {
            Some(crate::material::Elastic::Isotropic { youngs_modulus, .. }) => {
                assert_eq!(*youngs_modulus, 200e9);
            }
            other => panic!("fixture material should be isotropic, got {other:?}"),
        }
        assert_eq!(library.source("Steel"), Some(MaterialSource::User));
    }

    #[test]
    fn user_entries_replace_builtins_case_insensitively() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material::from_record("Al6061-T6", &built_in_steel()).unwrap(),
            MaterialSource::BuiltIn,
        );

        let dir = TempDir::new().unwrap();
        let path = dir.path().join("materials.toml");
        std::fs::write(
            &path,
            r#"
            [[material]]
            name = "al6061-t6"
            model = "isotropic"
            youngs_modulus = 70e9
            poisson_ratio = 0.33
            "#,
        )
        .unwrap();

        library.load_user_overlay(&path).unwrap();

        // The case-variant built-in entry is gone; the user definition wins
        // for lookups in any casing.
        assert_eq!(library.names(), vec!["al6061-t6".to_owned()]);
        assert_eq!(
            library.get("Al6061-T6").map(|m| m.name.as_str()),
            Some("al6061-t6")
        );
        assert_eq!(library.source("AL6061-T6"), Some(MaterialSource::User));
    }

    #[test]
    fn bad_user_file_errors_with_the_file_path() {
        let dir = TempDir::new().unwrap();
        let path = dir.path().join("materials.toml");
        std::fs::write(&path, "this is not a material file").unwrap();

        let mut library = MaterialLibrary::empty();
        let err = library.load_user_overlay(&path).unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains(path.display().to_string().as_str()),
            "message should contain the file path: {message}"
        );
        // The parse error itself is kept, only the file context is added.
        assert!(
            matches!(&err, MaterialError::InFile { source, .. } if matches!(source.as_ref(), MaterialError::Parse(_))),
            "expected a wrapped parse error, got {err:?}"
        );
    }

    #[test]
    fn invalid_user_property_errors_with_the_file_path() {
        let dir = TempDir::new().unwrap();
        let path = dir.path().join("materials.toml");
        std::fs::write(
            &path,
            r#"
            [[material]]
            name = "Bad"
            model = "isotropic"
            youngs_modulus = -1.0
            poisson_ratio = 0.3
            "#,
        )
        .unwrap();

        let mut library = MaterialLibrary::empty();
        let err = library.load_user_overlay(&path).unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains(path.display().to_string().as_str()),
            "message should contain the file path: {message}"
        );
        assert!(
            message.contains("youngs_modulus"),
            "message should name the offending property: {message}"
        );
        // The validation error itself is kept, only the file context is added.
        assert!(
            matches!(&err, MaterialError::InFile { source, .. } if matches!(source.as_ref(), MaterialError::Invalid { .. })),
            "expected a wrapped validation error, got {err:?}"
        );
    }

    #[test]
    fn unreadable_user_file_errors_with_the_file_path() {
        let dir = TempDir::new().unwrap();
        let path = dir.path().join("materials.toml");
        // A directory cannot be read as a file: the I/O error must name it.
        std::fs::create_dir(&path).unwrap();

        let mut library = MaterialLibrary::empty();
        let err = library.load_user_overlay(&path).unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains(path.display().to_string().as_str()),
            "message should contain the file path: {message}"
        );
        assert!(
            matches!(&err, MaterialError::InFile { source, .. } if matches!(source.as_ref(), MaterialError::Io(_))),
            "expected a wrapped I/O error, got {err:?}"
        );
    }

    #[test]
    fn load_user_none_skips_the_user_file() {
        let library = MaterialLibrary::load_user(None).unwrap();
        for name in BUILTIN_NAMES {
            assert_eq!(library.source(name), Some(MaterialSource::BuiltIn));
        }
        assert_eq!(library.names().len(), BUILTIN_NAMES.len());
    }

    #[test]
    fn load_user_overrides_builtins_from_the_config_dir() {
        let dir = TempDir::new().unwrap();
        let fema = dir.path().join("fema");
        std::fs::create_dir(&fema).unwrap();
        std::fs::write(
            fema.join("materials.toml"),
            r#"
            [[material]]
            name = "Steel"
            model = "isotropic"
            youngs_modulus = 123e9
            poisson_ratio = 0.3
            "#,
        )
        .unwrap();

        let library = MaterialLibrary::load_user(Some(dir.path())).unwrap();

        // The user definition replaces the built-in and carries its values.
        assert_eq!(library.source("Steel"), Some(MaterialSource::User));
        match &library.get("Steel").unwrap().elastic {
            Some(crate::material::Elastic::Isotropic { youngs_modulus, .. }) => {
                assert_eq!(*youngs_modulus, 123e9);
            }
            other => panic!("Steel should be isotropic, got {other:?}"),
        }
        // All other built-ins survive the overlay untouched.
        assert_eq!(library.source("Copper"), Some(MaterialSource::BuiltIn));
        assert_eq!(library.names().len(), BUILTIN_NAMES.len());
    }

    #[test]
    fn load_user_overrides_builtins_case_insensitively() {
        let dir = TempDir::new().unwrap();
        let fema = dir.path().join("fema");
        std::fs::create_dir(&fema).unwrap();
        std::fs::write(
            fema.join("materials.toml"),
            r#"
            [[material]]
            name = "copper"
            model = "isotropic"
            youngs_modulus = 100e9
            poisson_ratio = 0.34
            "#,
        )
        .unwrap();

        let library = MaterialLibrary::load_user(Some(dir.path())).unwrap();

        assert_eq!(library.names().len(), BUILTIN_NAMES.len());
        assert_eq!(
            library.get("Copper").map(|m| m.name.as_str()),
            Some("copper")
        );
        assert_eq!(library.source("COPPER"), Some(MaterialSource::User));
    }

    #[test]
    fn load_user_without_a_file_gives_the_builtins() {
        let dir = TempDir::new().unwrap();
        let library = MaterialLibrary::load_user(Some(dir.path())).unwrap();
        assert_eq!(library.source("Steel"), Some(MaterialSource::BuiltIn));
        assert_eq!(library.names().len(), BUILTIN_NAMES.len());
    }

    #[test]
    fn load_user_broken_file_names_the_file() {
        let dir = TempDir::new().unwrap();
        let fema = dir.path().join("fema");
        std::fs::create_dir(&fema).unwrap();
        let path = fema.join("materials.toml");
        std::fs::write(&path, "not a material file").unwrap();

        let err = MaterialLibrary::load_user(Some(dir.path())).unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains(path.display().to_string().as_str()),
            "message should contain the file path: {message}"
        );
    }

    #[test]
    fn suggest_jaro_winkler() {
        let mut library = MaterialLibrary::empty();
        library.insert(
            Material::from_record("Al6061-T6", &built_in_steel()).unwrap(),
            MaterialSource::BuiltIn,
        );

        assert_eq!(library.suggest("Al6061").as_deref(), Some("Al6061-T6"));
        assert_eq!(library.suggest("zzzz"), None);

        // Exact names do not need suggestions; get() finds them directly.
        assert!(library.get("Al6061-T6").is_some());
    }

    #[test]
    fn user_file_path_matches_xdg_layout() {
        let Some(path) = MaterialLibrary::user_file_path() else {
            // config_dir is None on very unusual systems; skip there.
            return;
        };
        assert!(
            path.ends_with("fema/materials.toml"),
            "got {}",
            path.display()
        );
    }

    /// A plain isotropic record for library fixture entries.
    fn built_in_steel() -> MaterialRecord {
        MaterialRecord {
            model: Some(ElasticModel::Isotropic),
            youngs_modulus: Some(210e9),
            poisson_ratio: Some(0.3),
            ..MaterialRecord::default()
        }
    }
}
