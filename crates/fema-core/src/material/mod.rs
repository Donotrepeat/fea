//! Material types, records and library container — contracts §4.1–§4.2.
//!
//! [`record`] holds the flat on-disk representation, this module the validated
//! [`Material`] (with [`Elastic`]) plus [`Orientation`], and [`library`] the
//! [`MaterialLibrary`] container.

pub mod library;
pub mod record;

pub use library::{BUILTIN_NAMES, MaterialLibrary, MaterialSource};
pub use record::{Conductivity, ElasticModel, MaterialFile, MaterialRecord, NamedMaterialRecord};

use serde::{Deserialize, Serialize};

use crate::ids::Vec3;
use crate::math::{cross, dot, normalize, scale, sub};

/// Validated elastic model (contracts §4.2).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub enum Elastic {
    /// Two-parameter Hooke's law: E > 0 and −1 < ν < 0.5.
    Isotropic {
        /// Young's modulus [Pa].
        youngs_modulus: f64,
        /// Poisson's ratio, −1 < ν < 0.5.
        poisson_ratio: f64,
    },
    /// Orthotropic stiffness: all moduli positive, compliance matrix
    /// positive definite.
    Orthotropic {
        /// Young's modulus along local axis 1 [Pa].
        e1: f64,
        /// Young's modulus along local axis 2 [Pa].
        e2: f64,
        /// Young's modulus along local axis 3 [Pa].
        e3: f64,
        /// Shear modulus in the 1–2 plane [Pa].
        g12: f64,
        /// Shear modulus in the 2–3 plane [Pa].
        g23: f64,
        /// Shear modulus in the 1–3 plane [Pa].
        g13: f64,
        /// Poisson's ratio ν12.
        nu12: f64,
        /// Poisson's ratio ν23.
        nu23: f64,
        /// Poisson's ratio ν13.
        nu13: f64,
    },
}

/// Validated material.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Material {
    /// Unique material name used for lookup.
    pub name: String,
    /// Free-form description shown in listings.
    pub description: Option<String>,
    /// Density [kg/m³].
    pub density: Option<f64>,
    /// Validated elastic model; `None` for thermal-only materials.
    pub elastic: Option<Elastic>,
    /// Yield strength [Pa].
    pub yield_strength: Option<f64>,
    /// Ultimate strength [Pa].
    pub ultimate_strength: Option<f64>,
    /// Thermal conductivity [W/(m·K)], isotropic or material-axes diagonal.
    pub conductivity: Option<Conductivity>,
    /// Specific heat [J/(kg·K)].
    pub specific_heat: Option<f64>,
    /// Emissivity, in [0, 1].
    pub emissivity: Option<f64>,
}

/// Local material coordinate system for orthotropic properties (case file key:
/// `orientation`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Orientation {
    /// First global base direction for the local axes, need not be unit length.
    pub axis1: Vec3,
    /// Second global base direction, need not be unit length.
    pub axis2: Vec3,
}

impl Orientation {
    /// Rows = local axes e1, e2, e3 expressed in global coords.
    ///
    /// e1 = normalize(axis1), e2 = normalize(axis2 − (axis2·e1) e1),
    /// e3 = e1 × e2. Error if either axis is zero or they are parallel.
    pub fn rotation(&self) -> Result<[[f64; 3]; 3], MaterialError> {
        let e1 = normalize(self.axis1).ok_or_else(|| MaterialError::Invalid {
            name: String::new(),
            msg: "axis1 is a zero vector".to_owned(),
        })?;
        let projection = sub(self.axis2, scale(e1, dot(self.axis2, e1)));
        let e2 = normalize(projection).ok_or_else(|| MaterialError::Invalid {
            name: String::new(),
            msg: "axis2 is a zero vector or parallel to axis1".to_owned(),
        })?;
        let e3 = cross(e1, e2);
        Ok([e1, e2, e3])
    }
}

/// Errors from material validation and library files (contracts §4.2).
#[derive(Debug, thiserror::Error)]
pub enum MaterialError {
    /// A property is present but out of the physically valid range.
    #[error("material '{name}': {msg}")]
    Invalid {
        /// Material this error is about.
        name: String,
        /// What is wrong and why, with the offending value.
        msg: String,
    },
    /// A model-specific property is required but absent.
    #[error("material '{name}': missing property '{prop}'")]
    Missing {
        /// Material this error is about.
        name: String,
        /// Name of the absent TOML key.
        prop: &'static str,
    },
    /// A material file could not be parsed (message carries file context).
    #[error("material file parse error: {0}")]
    Parse(String),
    /// A material was looked up but is not defined.
    #[error("unknown material '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    Unknown {
        /// Name that was not found.
        name: String,
        /// Closest known material name, if any.
        suggestion: Option<String>,
    },
    /// I/O failure while reading a material file.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
}

/// Structural equality for tests; `Io` compares by display string since
/// `std::io::Error` has exact-equality only for the OS error it wraps.
impl PartialEq for MaterialError {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Invalid { name, msg }, rhs) => {
                matches!(rhs, Self::Invalid { .. }) && *name == rhs.name() && *msg == rhs.msg()
            }
            (Self::Missing { name, prop }, rhs) => {
                matches!(rhs, Self::Missing { .. }) && *name == rhs.name() && *prop == rhs.prop()
            }
            (Self::Parse(l), Self::Parse(r)) => l == r,
            (Self::Unknown { name, suggestion }, rhs) => {
                matches!(rhs, Self::Unknown { .. })
                    && name.as_str() == rhs.name()
                    && suggestion.as_deref() == rhs.suggestion()
            }
            (Self::Io(l), Self::Io(r)) => l.to_string() == r.to_string(),
            _ => false,
        }
    }
}

impl MaterialError {
    fn name(&self) -> &str {
        match self {
            Self::Invalid { name, .. }
            | Self::Missing { name, .. }
            | Self::Unknown { name, .. } => name,
            _ => "",
        }
    }

    fn msg(&self) -> &str {
        match self {
            Self::Invalid { msg, .. } => msg,
            _ => "",
        }
    }

    fn prop(&self) -> &str {
        match self {
            Self::Missing { prop, .. } => prop,
            _ => "",
        }
    }

    fn suggestion(&self) -> Option<&str> {
        match self {
            Self::Unknown { suggestion, .. } => suggestion.as_deref(),
            _ => None,
        }
    }
}

impl Material {
    /// Validates a raw record and builds a [`Material`].
    ///
    /// Rules: positive moduli/density/k/cp; isotropic −1 < ν < 0.5; orthotropic
    /// compliance matrix positive definite (determinant factor
    /// Δ = 1 − ν12ν21 − ν23ν32 − ν13ν31 − 2ν21ν32ν13 > 0, which together with
    /// positive moduli also implies ν_ij² < E_i/E_j); 0 ≤ emissivity ≤ 1;
    /// yield ≤ ultimate if both. Missing model-specific keys yield
    /// [`MaterialError::Missing`]. The `model` key is optional only when no
    /// elastic keys are present at all (thermal-only material); otherwise it
    /// is required.
    pub fn from_record(name: &str, rec: &MaterialRecord) -> Result<Material, MaterialError> {
        let elastic = match rec.model {
            Some(ElasticModel::Isotropic) => Some(Self::isotropic(name, rec)?),
            Some(ElasticModel::Orthotropic) => Some(Self::orthotropic(name, rec)?),
            None => {
                if let Some(key) = first_elastic_key(rec) {
                    return Err(MaterialError::Invalid {
                        name: name.to_owned(),
                        msg: format!("no 'model' given, but '{key}' is set"),
                    });
                }
                None
            }
        };

        let density = rec
            .density
            .map(|v| require_positive(name, "density", Some(v)))
            .transpose()?;

        if let (Some(yield_), Some(ultimate)) = (rec.yield_strength, rec.ultimate_strength) {
            // NaN compares false against everything, so the negated form is
            // deliberate: a NaN strength pair must be rejected too.
            #[allow(clippy::neg_cmp_op_on_partial_ord)]
            if !(yield_ <= ultimate) {
                return Err(MaterialError::Invalid {
                    name: name.to_owned(),
                    msg: format!(
                        "yield_strength = {yield_} exceeds ultimate_strength = {ultimate}"
                    ),
                });
            }
        }
        let yield_strength = rec
            .yield_strength
            .map(|v| require_positive(name, "yield_strength", Some(v)))
            .transpose()?;
        let ultimate_strength = rec
            .ultimate_strength
            .map(|v| require_positive(name, "ultimate_strength", Some(v)))
            .transpose()?;

        let conductivity = match &rec.conductivity {
            None => None,
            Some(Conductivity::Isotropic(k)) => Some(Conductivity::Isotropic(
                require_positive_given(name, "conductivity", *k)?,
            )),
            Some(Conductivity::Orthotropic(k)) => {
                for (i, &ki) in k.iter().enumerate() {
                    require_positive_given(name, CONDUCTIVITY_KEYS[i], ki)?;
                }
                Some(Conductivity::Orthotropic(*k))
            }
        };

        let specific_heat = rec
            .specific_heat
            .map(|v| require_positive(name, "specific_heat", Some(v)))
            .transpose()?;

        if let Some(emissivity) = rec.emissivity
            && !(0.0..=1.0).contains(&emissivity)
        {
            return Err(MaterialError::Invalid {
                name: name.to_owned(),
                msg: format!("emissivity = {emissivity} out of range [0, 1]"),
            });
        }

        Ok(Material {
            name: name.to_owned(),
            description: rec.description.clone(),
            density,
            elastic,
            yield_strength,
            ultimate_strength,
            conductivity,
            specific_heat,
            emissivity: rec.emissivity,
        })
    }

    /// Validates an isotropic record into an [`Elastic::Isotropic`].
    fn isotropic(name: &str, rec: &MaterialRecord) -> Result<Elastic, MaterialError> {
        let youngs_modulus = rec.youngs_modulus.ok_or(MaterialError::Missing {
            name: name.to_owned(),
            prop: "youngs_modulus",
        })?;
        let poisson_ratio = rec.poisson_ratio.ok_or(MaterialError::Missing {
            name: name.to_owned(),
            prop: "poisson_ratio",
        })?;

        require_positive_given(name, "youngs_modulus", youngs_modulus)?;
        if !(-1.0 < poisson_ratio && poisson_ratio < 0.5) {
            return Err(MaterialError::Invalid {
                name: name.to_owned(),
                msg: format!("poisson_ratio = {poisson_ratio} out of range (-1, 0.5)"),
            });
        }
        Ok(Elastic::Isotropic {
            youngs_modulus,
            poisson_ratio,
        })
    }

    /// Validates an orthotropic record into an [`Elastic::Orthotropic`], using
    /// the positive-definiteness criterion of contracts §4.2.
    fn orthotropic(name: &str, rec: &MaterialRecord) -> Result<Elastic, MaterialError> {
        let e1 = required(name, "e1", rec.e1)?;
        let e2 = required(name, "e2", rec.e2)?;
        let e3 = required(name, "e3", rec.e3)?;
        let g12 = required(name, "g12", rec.g12)?;
        let g23 = required(name, "g23", rec.g23)?;
        let g13 = required(name, "g13", rec.g13)?;
        let nu12 = required(name, "nu12", rec.nu12)?;
        let nu23 = required(name, "nu23", rec.nu23)?;
        let nu13 = required(name, "nu13", rec.nu13)?;

        for (prop, value) in [
            ("e1", e1),
            ("e2", e2),
            ("e3", e3),
            ("g12", g12),
            ("g23", g23),
            ("g13", g13),
        ] {
            require_positive_given(name, prop, value)?;
        }

        // Reciprocal Poisson's ratios from the major symmetry of the compliance
        // matrix.
        let nu21 = nu12 * e2 / e1;
        let nu32 = nu23 * e3 / e2;
        let nu31 = nu13 * e3 / e1;
        let det = 1.0 - nu12 * nu21 - nu23 * nu32 - nu13 * nu31 - 2.0 * nu21 * nu32 * nu13;
        // NaN determinant passes no positive-definiteness test, so the negated
        // comparison is deliberate.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(det > 0.0) {
            return Err(MaterialError::Invalid {
                name: name.to_owned(),
                msg: format!("compliance matrix is not positive definite ({det:.6} <= 0)"),
            });
        }
        Ok(Elastic::Orthotropic {
            e1,
            e2,
            e3,
            g12,
            g23,
            g13,
            nu12,
            nu23,
            nu13,
        })
    }

    /// Rebuilds the flat record representation; `to_record` → `from_record`
    /// round-trips for validated materials.
    pub fn to_record(&self) -> MaterialRecord {
        let mut rec = MaterialRecord {
            description: self.description.clone(),
            model: None,
            density: self.density,
            yield_strength: self.yield_strength,
            ultimate_strength: self.ultimate_strength,
            conductivity: self.conductivity.clone(),
            specific_heat: self.specific_heat,
            emissivity: self.emissivity,
            ..MaterialRecord::default()
        };
        match &self.elastic {
            Some(Elastic::Isotropic {
                youngs_modulus,
                poisson_ratio,
            }) => {
                rec.model = Some(ElasticModel::Isotropic);
                rec.youngs_modulus = Some(*youngs_modulus);
                rec.poisson_ratio = Some(*poisson_ratio);
            }
            Some(Elastic::Orthotropic {
                e1,
                e2,
                e3,
                g12,
                g23,
                g13,
                nu12,
                nu23,
                nu13,
            }) => {
                rec.model = Some(ElasticModel::Orthotropic);
                rec.e1 = Some(*e1);
                rec.e2 = Some(*e2);
                rec.e3 = Some(*e3);
                rec.g12 = Some(*g12);
                rec.g23 = Some(*g23);
                rec.g13 = Some(*g13);
                rec.nu12 = Some(*nu12);
                rec.nu23 = Some(*nu23);
                rec.nu13 = Some(*nu13);
            }
            None => {}
        }
        rec
    }
}

/// The `CONDUCTIVITY_KEYS` diagnostics for orthotropic conductivity.
const CONDUCTIVITY_KEYS: [&str; 3] = ["conductivity[0]", "conductivity[1]", "conductivity[2]"];

/// Validates an orthotropic property: present and fetched from `rec`.
fn required(name: &str, prop: &'static str, value: Option<f64>) -> Result<f64, MaterialError> {
    value.ok_or(MaterialError::Missing {
        name: name.to_owned(),
        prop,
    })
}

/// Returns the first elastic key present in `rec`, if any.
fn first_elastic_key(rec: &MaterialRecord) -> Option<&'static str> {
    if rec.youngs_modulus.is_some() {
        Some("youngs_modulus")
    } else if rec.poisson_ratio.is_some() {
        Some("poisson_ratio")
    } else if rec.e1.is_some() {
        Some("e1")
    } else if rec.e2.is_some() {
        Some("e2")
    } else if rec.e3.is_some() {
        Some("e3")
    } else if rec.g12.is_some() {
        Some("g12")
    } else if rec.g23.is_some() {
        Some("g23")
    } else if rec.g13.is_some() {
        Some("g13")
    } else if rec.nu12.is_some() {
        Some("nu12")
    } else if rec.nu23.is_some() {
        Some("nu23")
    } else if rec.nu13.is_some() {
        Some("nu13")
    } else {
        None
    }
}

/// Validates a property to be positive, naming the offending value.
fn require_positive(
    name: &str,
    prop: &'static str,
    value: Option<f64>,
) -> Result<f64, MaterialError> {
    let Some(value) = value else {
        return Err(MaterialError::Missing {
            name: name.to_owned(),
            prop,
        });
    };
    require_positive_given(name, prop, value)
}

/// Validates a property known to be present to be positive.
fn require_positive_given(
    name: &str,
    prop: &'static str,
    value: f64,
) -> Result<f64, MaterialError> {
    if value > 0.0 {
        return Ok(value);
    }
    Err(MaterialError::Invalid {
        name: name.to_owned(),
        msg: format!("{prop} = {value} must be positive"),
    })
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    /// Builds the record for the §4.1 Al6061-T6 example.
    fn aluminium() -> MaterialRecord {
        MaterialRecord {
            description: Some("Aluminium 6061-T6 (typical)".to_owned()),
            model: Some(ElasticModel::Isotropic),
            density: Some(2700.0),
            youngs_modulus: Some(68.9e9),
            poisson_ratio: Some(0.33),
            yield_strength: Some(276e6),
            ultimate_strength: Some(310e6),
            conductivity: Some(Conductivity::Isotropic(167.0)),
            specific_heat: Some(896.0),
            emissivity: Some(0.1),
            ..MaterialRecord::default()
        }
    }

    /// Builds a physically valid orthotropic CFRP-like record.
    fn cfrp() -> MaterialRecord {
        MaterialRecord {
            model: Some(ElasticModel::Orthotropic),
            density: Some(1600.0),
            e1: Some(150e9),
            e2: Some(10e9),
            e3: Some(10e9),
            g12: Some(5e9),
            g23: Some(3e9),
            g13: Some(5e9),
            nu12: Some(0.3),
            nu23: Some(0.3),
            nu13: Some(0.3),
            conductivity: Some(Conductivity::Orthotropic([4.0, 2.0, 2.0])),
            ..MaterialRecord::default()
        }
    }

    #[test]
    fn validates_the_documented_isotropic_example() {
        let material = Material::from_record("Al6061-T6", &aluminium()).unwrap();
        assert_eq!(material.name, "Al6061-T6");
        assert_eq!(material.density, Some(2700.0));
        assert_eq!(
            material.elastic,
            Some(Elastic::Isotropic {
                youngs_modulus: 68.9e9,
                poisson_ratio: 0.33,
            })
        );
        assert_eq!(material.yield_strength, Some(276e6));
        assert_eq!(material.ultimate_strength, Some(310e6));
        assert_eq!(material.conductivity, Some(Conductivity::Isotropic(167.0)));
        assert_eq!(material.specific_heat, Some(896.0));
        assert_eq!(material.emissivity, Some(0.1));
    }

    #[test]
    fn validates_a_valid_orthotropic_material() {
        let material = Material::from_record("CFRP", &cfrp()).unwrap();
        assert_eq!(
            material.elastic,
            Some(Elastic::Orthotropic {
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
    }

    #[test]
    fn missing_isotropic_keys_are_named() {
        // Start from the isotropic helper and the model key, then clear the
        // required keys one at a time (mut explicit fields, since
        // struct-update syntax copies them).
        let mut rec = aluminium();
        rec.model = Some(ElasticModel::Isotropic);
        rec.youngs_modulus = None;
        assert_eq!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Missing {
                name: "Al".to_owned(),
                prop: "youngs_modulus"
            })
        );

        let mut rec = aluminium();
        rec.model = Some(ElasticModel::Isotropic);
        rec.poisson_ratio = None;
        assert_eq!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Missing {
                name: "Al".to_owned(),
                prop: "poisson_ratio"
            })
        );
    }

    #[test]
    fn missing_ortho_keys_are_named_in_order() {
        let mut rec = cfrp();
        rec.e2 = None;
        assert_eq!(
            Material::from_record("CFRP", &rec),
            Err(MaterialError::Missing {
                name: "CFRP".to_owned(),
                prop: "e2"
            })
        );

        // With e2 restored, the first missing ν is named by its own key.
        rec.e2 = Some(10e9);
        rec.nu12 = None;
        assert_eq!(
            Material::from_record("CFRP", &rec),
            Err(MaterialError::Missing {
                name: "CFRP".to_owned(),
                prop: "nu12"
            })
        );
    }

    #[test]
    fn poisson_ratio_half_is_rejected() {
        let mut rec = aluminium();
        rec.poisson_ratio = Some(0.5);
        let err = Material::from_record("Al", &rec).unwrap_err();
        assert!(
            matches!(err, MaterialError::Invalid { msg, .. } if msg == "poisson_ratio = 0.5 out of range (-1, 0.5)")
        );

        rec.poisson_ratio = Some(-1.5);
        assert!(Material::from_record("Al", &rec).is_err());
    }

    #[test]
    fn negative_or_zero_moduli_are_rejected() {
        let mut rec = aluminium();
        rec.youngs_modulus = Some(0.0);
        let err = Material::from_record("Al", &rec).unwrap_err();
        assert!(
            matches!(err, MaterialError::Invalid { msg, .. } if msg == "youngs_modulus = 0 must be positive")
        );
    }

    #[test]
    fn non_positive_definite_orthotropic_is_rejected() {
        // ν12 = 0.9 with E1 = E2 = E3: ν21 = 0.9, ν32 = ν31 = 0.3, so
        // Δ = 1 − 0.81 − 0.09 − 0.09 − 2·0.9·0.3·0.3 = −0.152 < 0.
        let mut rec = cfrp();
        rec.e1 = Some(10e9);
        rec.nu12 = Some(0.9);
        let err = Material::from_record("CFRP", &rec).unwrap_err();
        assert!(
            matches!(err, MaterialError::Invalid { msg, .. } if msg.contains("positive definite"))
        );

        // Negative Poisson's ratios are legal (auxetic); Δ > 0 must hold.
        let mut rec = cfrp();
        rec.nu12 = Some(-0.3);
        rec.nu23 = Some(-0.3);
        rec.nu13 = Some(-0.3);
        assert!(Material::from_record("CFRP", &rec).is_ok());
    }

    #[test]
    fn no_model_with_elastic_keys_is_rejected() {
        let mut rec = aluminium();
        rec.model = None;
        assert!(matches!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("no 'model' given")
        ));

        let mut rec = cfrp();
        rec.model = None;
        assert!(matches!(
            Material::from_record("CFRP", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("no 'model' given")
        ));

        // Pure thermal keys + no model is fine: elastic is None.
        let mut rec = aluminium();
        rec.model = None;
        rec.youngs_modulus = None;
        rec.poisson_ratio = None;
        rec.yield_strength = None;
        rec.ultimate_strength = None;
        let material = Material::from_record("Al", &rec).unwrap();
        assert!(material.elastic.is_none());
        assert_eq!(material.specific_heat, Some(896.0));
        assert_eq!(material.density, Some(2700.0));

        // A completely empty record is accepted as an all-None material.
        let material = Material::from_record("Void", &MaterialRecord::default()).unwrap();
        assert!(material.elastic.is_none());
        assert!(material.density.is_none());
    }

    #[test]
    fn strength_and_thermal_keys_are_validated() {
        let mut rec = aluminium();
        rec.yield_strength = Some(400e6);
        assert!(matches!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("yield_strength")
        ));

        let mut rec = aluminium();
        rec.emissivity = Some(1.5);
        assert!(matches!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg == "emissivity = 1.5 out of range [0, 1]"
        ));

        let mut rec = aluminium();
        rec.specific_heat = Some(-1.0);
        assert!(matches!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("specific_heat")
        ));

        let mut rec = aluminium();
        rec.conductivity = Some(Conductivity::Orthotropic([1.0, 0.0, 3.0]));
        assert!(matches!(
            Material::from_record("Al", &rec),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("conductivity[1]")
        ));
    }

    #[test]
    fn orientation_gram_schmidt() {
        let orientation = Orientation {
            axis1: [0.0, 1.0, 0.0],
            axis2: [1.0, 0.0, 0.0],
        };
        let [e1, e2, e3] = orientation.rotation().unwrap();

        // Exact in binary floating point (90-degree rotation on unit axes).
        assert_eq!(e1, [0.0, 1.0, 0.0]);
        assert_eq!(e2, [1.0, 0.0, 0.0]);
        assert_eq!(e3, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn orientation_of_long_unnormalized_axes() {
        let orientation = Orientation {
            axis1: [0.0, 3.0, 0.0],
            axis2: [2.0, 1.0, 0.0],
        };
        let [e1, e2, e3] = orientation.rotation().unwrap();

        // e1 = (0,1,0); e2 = axis2 − (axis2·e1)e1 = (2,0,0) normalized.
        assert_relative_eq!(e1[0], 0.0, epsilon = 1e-15);
        assert_relative_eq!(e1[1], 1.0, epsilon = 1e-15);
        // (2,0,0)/2 = (1,0,0) is exact in binary floating point.
        assert_eq!(e2, [1.0, 0.0, 0.0]);
        assert_relative_eq!(e3[0], 0.0, epsilon = 1e-15);
        assert_relative_eq!(e3[1], 0.0, epsilon = 1e-15);
        assert_relative_eq!(e3[2], -1.0, epsilon = 1e-15);
    }

    #[test]
    fn orientation_rejects_zero_and_parallel_axes() {
        let zero_axis = Orientation {
            axis1: [0.0; 3],
            axis2: [1.0, 0.0, 0.0],
        };
        assert!(matches!(
            zero_axis.rotation(),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("axis1")
        ));

        let parallel = Orientation {
            axis1: [1.0, 0.0, 0.0],
            axis2: [5.0, 0.0, 0.0],
        };
        assert!(matches!(
            parallel.rotation(),
            Err(MaterialError::Invalid { msg, .. }) if msg.contains("parallel to axis1")
        ));

        let zero_axis2 = Orientation {
            axis1: [1.0, 0.0, 0.0],
            axis2: [0.0; 3],
        };
        assert!(zero_axis2.rotation().is_err());
    }

    #[test]
    fn record_round_trip() {
        let iso = Material::from_record("Al6061-T6", &aluminium()).unwrap();
        assert_eq!(
            Material::from_record("Al6061-T6", &iso.to_record()).unwrap(),
            iso
        );

        let ortho = Material::from_record("CFRP", &cfrp()).unwrap();
        assert_eq!(
            Material::from_record("CFRP", &ortho.to_record()).unwrap(),
            ortho
        );

        // Thermal-only material round-trips with elastic = None.
        let mut rec = aluminium();
        rec.model = None;
        rec.youngs_modulus = None;
        rec.poisson_ratio = None;
        rec.yield_strength = None;
        rec.ultimate_strength = None;
        let thermal = Material::from_record("Al", &rec).unwrap();
        assert_eq!(
            Material::from_record("Al", &thermal.to_record()).unwrap(),
            thermal
        );
    }
}
