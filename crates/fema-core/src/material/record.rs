//! On-disk material records — contracts §4.1.
//!
//! These types are a flat, all-optional serde mirror of one `[[material]]`
//! TOML table, used for library files, the user file and inline definitions
//! inside a case file. Validation happens in
//! [`Material::from_record`](super::Material::from_record).
//!
//! Unknown keys are rejected: a misspelled `group = [...]` (instead of
//! `groups = [...]`) would otherwise be dropped silently and the material
//! would be applied to *every* volume group (an empty `groups` list means
//! "all"). `#[serde(deny_unknown_fields)]` cannot be used here because the
//! record is flattened into other tables and serde filters the leftover keys
//! before the inner struct ever sees them, so the deserializers below walk
//! the raw key/value map themselves.

use std::fmt;

use serde::de::{Error as _, IgnoredAny, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};

/// Which elastic model a material uses (case file key: `model`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ElasticModel {
    /// Elasticity fully described by Young's modulus and Poisson's ratio.
    Isotropic,
    /// Full 3D orthotropic stiffness with nine moduli.
    Orthotropic,
}

/// Thermal conductivity, isotropic scalar or orthotropic diagonal.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Conductivity {
    /// Single isotropic value [W/(m·K)].
    Isotropic(f64),
    /// Diagonal of the conductivity tensor in the material axes [W/(m·K)].
    Orthotropic([f64; 3]),
}

/// Flat, all-optional serde mirror of one TOML material table (minus
/// assignment keys).
#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct MaterialRecord {
    /// Free-form description shown in listings.
    pub description: Option<String>,
    /// Isotropic or orthotropic; presence means this is a full inline definition.
    pub model: Option<ElasticModel>,
    /// Density [kg/m³].
    pub density: Option<f64>,
    /// Young's modulus [Pa] (isotropic).
    pub youngs_modulus: Option<f64>,
    /// Poisson's ratio (isotropic), −1 < ν < 0.5.
    pub poisson_ratio: Option<f64>,
    /// Young's modulus along local axis 1 [Pa] (orthotropic).
    pub e1: Option<f64>,
    /// Young's modulus along local axis 2 [Pa] (orthotropic).
    pub e2: Option<f64>,
    /// Young's modulus along local axis 3 [Pa] (orthotropic).
    pub e3: Option<f64>,
    /// Shear modulus in the 1–2 plane [Pa] (orthotropic).
    pub g12: Option<f64>,
    /// Shear modulus in the 2–3 plane [Pa] (orthotropic).
    pub g23: Option<f64>,
    /// Shear modulus in the 1–3 plane [Pa] (orthotropic).
    pub g13: Option<f64>,
    /// Poisson's ratio ν12 (orthotropic).
    pub nu12: Option<f64>,
    /// Poisson's ratio ν23 (orthotropic).
    pub nu23: Option<f64>,
    /// Poisson's ratio ν13 (orthotropic).
    pub nu13: Option<f64>,
    /// Yield strength [Pa].
    pub yield_strength: Option<f64>,
    /// Ultimate strength [Pa].
    pub ultimate_strength: Option<f64>,
    /// Thermal conductivity [W/(m·K)], scalar or `[k1, k2, k3]` (material axes).
    pub conductivity: Option<Conductivity>,
    /// Specific heat [J/(kg·K)].
    pub specific_heat: Option<f64>,
    /// Emissivity, in [0, 1].
    pub emissivity: Option<f64>,
}

/// Named record as stored in library files.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NamedMaterialRecord {
    /// Unique material name used for lookup.
    pub name: String,
    /// The material properties.
    #[serde(flatten)]
    pub record: MaterialRecord,
}

/// Top level of a `materials.toml` file: a list of `[[material]]` tables.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaterialFile {
    /// All `[[material]]` tables, in document order.
    #[serde(default, rename = "material")]
    pub materials: Vec<NamedMaterialRecord>,
}

/// Every key a material record accepts, in the order used in diagnostics.
const RECORD_KEYS: &[&str] = &[
    "description",
    "model",
    "density",
    "youngs_modulus",
    "poisson_ratio",
    "e1",
    "e2",
    "e3",
    "g12",
    "g23",
    "g13",
    "nu12",
    "nu23",
    "nu13",
    "yield_strength",
    "ultimate_strength",
    "conductivity",
    "specific_heat",
    "emissivity",
];

impl<'de> Deserialize<'de> for MaterialRecord {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        // `deserialize_map` (not `deserialize_struct`) is deliberate: when the
        // record is flattened into another table, serde hands the leftover
        // keys to a *filtered* accessor that only yields the keys the inner
        // struct declared. Going through `deserialize_map` yields every
        // leftover key, which is what lets unknown keys be rejected.
        deserializer.deserialize_map(MaterialRecordVisitor)
    }
}

impl<'de> Deserialize<'de> for NamedMaterialRecord {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_map(NamedMaterialRecordVisitor)
    }
}

/// Reads one material-record field from `map` into `record`.
///
/// Returns `false` when `key` is not a material-record key; in that case the
/// value is left unread and the caller decides what to do with it.
pub(crate) fn read_record_field<'de, A: MapAccess<'de>>(
    map: &mut A,
    key: &str,
    record: &mut MaterialRecord,
) -> Result<bool, A::Error> {
    match key {
        "description" => record.description = Some(map.next_value()?),
        "model" => record.model = Some(map.next_value()?),
        "density" => record.density = Some(map.next_value()?),
        "youngs_modulus" => record.youngs_modulus = Some(map.next_value()?),
        "poisson_ratio" => record.poisson_ratio = Some(map.next_value()?),
        "e1" => record.e1 = Some(map.next_value()?),
        "e2" => record.e2 = Some(map.next_value()?),
        "e3" => record.e3 = Some(map.next_value()?),
        "g12" => record.g12 = Some(map.next_value()?),
        "g23" => record.g23 = Some(map.next_value()?),
        "g13" => record.g13 = Some(map.next_value()?),
        "nu12" => record.nu12 = Some(map.next_value()?),
        "nu23" => record.nu23 = Some(map.next_value()?),
        "nu13" => record.nu13 = Some(map.next_value()?),
        "yield_strength" => record.yield_strength = Some(map.next_value()?),
        "ultimate_strength" => record.ultimate_strength = Some(map.next_value()?),
        "conductivity" => record.conductivity = Some(map.next_value()?),
        "specific_heat" => record.specific_heat = Some(map.next_value()?),
        "emissivity" => record.emissivity = Some(map.next_value()?),
        _ => return Ok(false),
    }
    Ok(true)
}

/// Builds the diagnostic message for an unknown key in a material table.
///
/// `material` is the name of the material the table belongs to, when known;
/// `extra_keys` are the keys of the enclosing table (e.g. `groups`).
pub(crate) fn unknown_key_message(
    key: &str,
    material: Option<&str>,
    extra_keys: &[&str],
) -> String {
    let mut known: Vec<&str> = extra_keys.to_vec();
    known.extend_from_slice(RECORD_KEYS);
    let known = known.join(", ");
    match material {
        Some(name) => format!("unknown key '{key}' in material '{name}' (known keys: {known})"),
        None => format!("unknown key '{key}' in material record (known keys: {known})"),
    }
}

/// Visitor for a bare [`MaterialRecord`] table.
struct MaterialRecordVisitor;

impl<'de> Visitor<'de> for MaterialRecordVisitor {
    type Value = MaterialRecord;

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str("a material record")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut record = MaterialRecord::default();
        let mut unknown: Option<String> = None;
        while let Some(key) = map.next_key::<String>()? {
            if !read_record_field(&mut map, &key, &mut record)? {
                if unknown.is_none() {
                    unknown = Some(key);
                }
                let _: IgnoredAny = map.next_value()?;
            }
        }
        if let Some(key) = unknown {
            return Err(A::Error::custom(unknown_key_message(&key, None, &[])));
        }
        Ok(record)
    }
}

/// Visitor for a `[[material]]` table of a library file (name + record).
struct NamedMaterialRecordVisitor;

impl<'de> Visitor<'de> for NamedMaterialRecordVisitor {
    type Value = NamedMaterialRecord;

    fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str("a named material record")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut name: Option<String> = None;
        let mut record = MaterialRecord::default();
        let mut unknown: Option<String> = None;
        while let Some(key) = map.next_key::<String>()? {
            if key == "name" {
                name = Some(map.next_value()?);
                continue;
            }
            if !read_record_field(&mut map, &key, &mut record)? {
                if unknown.is_none() {
                    unknown = Some(key);
                }
                let _: IgnoredAny = map.next_value()?;
            }
        }
        if let Some(key) = unknown {
            return Err(A::Error::custom(unknown_key_message(
                &key,
                name.as_deref(),
                &[],
            )));
        }
        let name = name.ok_or_else(|| A::Error::missing_field("name"))?;
        Ok(NamedMaterialRecord { name, record })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_the_documented_example() {
        let toml = r#"
            [[material]]
            name = "Al6061-T6"
            description = "Aluminium 6061-T6 (typical)"
            model = "isotropic"
            density = 2700.0
            youngs_modulus = 68.9e9
            poisson_ratio = 0.33
            yield_strength = 276e6
            ultimate_strength = 310e6
            conductivity = 167.0
            specific_heat = 896.0
            emissivity = 0.1

            [[material]]
            name = "CFRP"
            model = "orthotropic"
            density = 1600.0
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

        let file = toml::from_str::<MaterialFile>(toml).unwrap();
        assert_eq!(file.materials.len(), 2);

        let al = &file.materials[0];
        assert_eq!(al.name, "Al6061-T6");
        assert_eq!(
            al.record.description.as_deref(),
            Some("Aluminium 6061-T6 (typical)")
        );
        assert_eq!(al.record.model, Some(ElasticModel::Isotropic));
        assert_eq!(al.record.density, Some(2700.0));
        assert_eq!(al.record.youngs_modulus, Some(68.9e9));
        assert_eq!(al.record.poisson_ratio, Some(0.33));
        assert_eq!(al.record.yield_strength, Some(276e6));
        assert_eq!(al.record.ultimate_strength, Some(310e6));
        assert_eq!(al.record.conductivity, Some(Conductivity::Isotropic(167.0)));
        assert_eq!(al.record.specific_heat, Some(896.0));
        assert_eq!(al.record.emissivity, Some(0.1));

        let cfrp = &file.materials[1];
        assert_eq!(cfrp.name, "CFRP");
        assert_eq!(cfrp.record.model, Some(ElasticModel::Orthotropic));
        assert_eq!(cfrp.record.e1, Some(150e9));
        assert_eq!(cfrp.record.g23, Some(3e9));
        assert_eq!(cfrp.record.nu13, Some(0.3));
        assert_eq!(
            cfrp.record.conductivity,
            Some(Conductivity::Orthotropic([4.0, 2.0, 2.0]))
        );
    }

    #[test]
    fn conductivity_accepts_scalar_and_vector() {
        // Both untagged forms decode inside a TOML table; the component values
        // round-trip exactly, so no tolerance is needed.
        // (A bare value is not itself a valid TOML document, so parse in
        // a wrapping one-key table, like the `[material]` records do.)
        #[derive(serde::Deserialize)]
        struct Wrap {
            conductivity: Conductivity,
        }
        let w: Wrap = toml::from_str("conductivity = 167.0").unwrap();
        assert_eq!(w.conductivity, Conductivity::Isotropic(167.0));
        let w: Wrap = toml::from_str("conductivity = [1.0, 2.0, 3.0]").unwrap();
        assert_eq!(w.conductivity, Conductivity::Orthotropic([1.0, 2.0, 3.0]));
    }

    #[test]
    fn empty_file_parses_to_no_materials() {
        let file = toml::from_str::<MaterialFile>("").unwrap();
        assert!(file.materials.is_empty());
    }

    #[test]
    fn missing_name_is_a_parse_error() {
        // [[material]] without a `name` key is rejected at the serde level.
        assert!(toml::from_str::<MaterialFile>("[[material]]\nmodel = \"isotropic\"").is_err());
    }

    #[test]
    fn unknown_key_in_a_material_is_rejected() {
        // A misspelled key must not be silently dropped: it would leave the
        // material with default (empty) properties.
        let err = toml::from_str::<MaterialFile>(
            "[[material]]\nname = \"Al\"\nmodel = \"isotropic\"\nyoungs_modulus = 1.0\n\
             yongs_modulus = 2.0\n",
        )
        .unwrap_err();
        let message = err.to_string();
        assert!(
            message.contains("yongs_modulus"),
            "error must name the offending key: {message}"
        );
        assert!(
            message.contains("Al"),
            "error must name the material: {message}"
        );
    }

    #[test]
    fn unknown_top_level_key_in_a_material_file_is_rejected() {
        let err = toml::from_str::<MaterialFile>("[materials]\nname = \"Al\"\n").unwrap_err();
        assert!(
            err.to_string().contains("materials"),
            "error must name the offending table: {err}"
        );
    }

    #[test]
    fn round_trips_through_toml() {
        let file = MaterialFile {
            materials: vec![NamedMaterialRecord {
                name: "Al".to_owned(),
                record: MaterialRecord {
                    description: Some("aluminium".to_owned()),
                    model: Some(ElasticModel::Orthotropic),
                    conductivity: Some(Conductivity::Orthotropic([1.0, 2.0, 3.0])),
                    emissivity: Some(0.5),
                    ..MaterialRecord::default()
                },
            }],
        };

        let text = toml::to_string(&file).unwrap();
        let parsed = toml::from_str::<MaterialFile>(&text).unwrap();
        assert_eq!(parsed, file);
    }
}
