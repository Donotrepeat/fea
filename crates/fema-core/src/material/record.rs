//! On-disk material records — contracts §4.1.
//!
//! These types are a flat, all-optional serde mirror of one `[[material]]`
//! TOML table, used for library files, the user file and inline definitions
//! inside a case file. Validation happens in
//! [`Material::from_record`](super::Material::from_record).

use serde::{Deserialize, Serialize};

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
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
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
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedMaterialRecord {
    /// Unique material name used for lookup.
    pub name: String,
    /// The material properties.
    #[serde(flatten)]
    pub record: MaterialRecord,
}

/// Top level of a `materials.toml` file: a list of `[[material]]` tables.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct MaterialFile {
    /// All `[[material]]` tables, in document order.
    #[serde(default, rename = "material")]
    pub materials: Vec<NamedMaterialRecord>,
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
