//! Linear elasticity: Voigt helpers, [`isotropic_d`], [`orthotropic_d`],
//! [`rotate_d`], and the per-material [`ElasticityTable`] (contracts §10).
//!
//! Voigt order is `[xx, yy, zz, xy, yz, xz]` in both matrices and vectors.
//! Strains in Voigt form use **engineering shear** `γ_xy = 2 ε_xy`; the
//! constitutive matrix is consequently written so that `σ = D · ε_voigt`
//! with the shear rows on the diagonal, `D[3..6][3..6] = μ·I`.

use fema_core::material::Elastic;
use fema_core::material::Material;
use nalgebra::SMatrix;

use crate::error::StructuralError;

pub use fema_core::assign::{ElementMaterials, ResolvedMaterial};

/// Voigt-ordered stress or strain vector (contracts §10).
///
/// Order: `[xx, yy, zz, xy, yz, xz]`. Stresses converted through these helpers
/// are tensors; strain vectors use engineering shear (see crate docs).
pub type Voigt6 = [f64; 6];

/// Isotropic elasticity (stiffness) matrix in Voigt order.
///
/// With Lamé parameters `λ = E·ν/((1+ν)(1−2ν))` and `μ = E/(2(1+ν))`:
///
/// ```text
/// D = [[λ+2μ, λ,    λ,    0, 0, 0],
///      [λ,    λ+2μ, λ,    0, 0, 0],
///      [λ,    λ,    λ+2μ, 0, 0, 0],
///      [0,    0,    0,    μ, 0, 0],
///      [0,    0,    0,    0, μ, 0],
///      [0,    0,    0,    0, 0, μ]]
/// ```
///
/// Entries in [Pa]. E > 0 and −1 < ν < 0.5 make `D` symmetric positive definite.
#[must_use]
pub fn isotropic_d(e: f64, nu: f64) -> SMatrix<f64, 6, 6> {
    let mu = e / (2.0 * (1.0 + nu));
    let lambda = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let mut d = SMatrix::<f64, 6, 6>::zeros();
    for i in 0..3 {
        for j in 0..3 {
            d[(i, j)] = lambda;
        }
        d[(i, i)] += 2.0 * mu;
    }
    d[(3, 3)] = mu;
    d[(4, 4)] = mu;
    d[(5, 5)] = mu;
    d
}

/// Voigt index → symmetric tensor index pair: 0=xx, 1=yy, 2=zz, 3=xy, 4=yz,
/// 5=xz (contracts §10 order).
const VOIGT_PAIRS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2)];

/// Orthotropic elasticity (stiffness) matrix in LOCAL material axes
/// (contracts §10).
///
/// `el` must be [`Elastic::Orthotropic`]. The stored Poisson's ratios couple
/// loading direction to lateral strain as `ε_j = −ν_ij·ε_i` under uniaxial
/// stress along material axis `i` (`ν12`: 1→2, `ν23`: 2→3, `ν13`: 1→3), so the
/// compliance matrix in material axes is
///
/// ```text
/// S = [[ 1/E1,  −ν12/E1, −ν13/E1,  0,     0,     0    ],
///      [−ν12/E1,  1/E2,   −ν23/E2,  0,     0,     0    ],
///      [−ν13/E1, −ν23/E2,  1/E3,    0,     0,     0    ],
///      [ 0,       0,       0,      1/G12,  0,     0    ],
///      [ 0,       0,       0,       0,    1/G23,  0    ],
///      [ 0,       0,       0,       0,     0,    1/G13 ]],
/// ```
///
/// symmetric by the reciprocal relations (`ν12/E1 = ν21/E2` etc.), and
/// `D = S⁻¹` is returned. The off-diagonal coupling entries of the returned
/// matrix are symmetrized to remove floating-point asymmetry from the
/// inversion; the normal–shear coupling blocks are exactly zero.
///
/// # Errors
/// [`StructuralError::InvalidMaterial`] when `el` is not orthotropic, any
/// modulus is non-positive, any `|ν_ij| ≥ 0.5`, the compliance matrix is
/// singular, or the stiffness normal block is not positive definite
/// (Cholesky test). Because `Elastic` itself carries no name, the returned
/// error has an empty `material` field; callers that know the material name
/// ([`ElasticityTable::new`] via `resolved_d` and [`d_of_material`]) enrich
/// it before surfacing the error.
pub fn orthotropic_d(el: &Elastic) -> Result<SMatrix<f64, 6, 6>, StructuralError> {
    let Elastic::Orthotropic {
        e1,
        e2,
        e3,
        g12,
        g23,
        g13,
        nu12,
        nu23,
        nu13,
    } = el
    else {
        return Err(StructuralError::InvalidMaterial {
            material: String::new(),
            reason: "orthotropic_d requires an `Elastic::Orthotropic` model".to_owned(),
        });
    };

    for (prop, value) in [
        ("e1", *e1),
        ("e2", *e2),
        ("e3", *e3),
        ("g12", *g12),
        ("g23", *g23),
        ("g13", *g13),
    ] {
        // `!(v > 0.0)` also rejects NaN.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(value > 0.0) {
            return Err(StructuralError::InvalidMaterial {
                material: String::new(),
                reason: format!("{prop} must be positive, got {value}"),
            });
        }
    }
    for (prop, value) in [("nu12", *nu12), ("nu23", *nu23), ("nu13", *nu13)] {
        if !(-0.5 < value && value < 0.5) {
            return Err(StructuralError::InvalidMaterial {
                material: String::new(),
                reason: format!("{prop} must satisfy |ν| < 0.5, got {value}"),
            });
        }
    }

    let mut s = SMatrix::<f64, 6, 6>::zeros();
    s[(0, 0)] = 1.0 / e1;
    s[(1, 1)] = 1.0 / e2;
    s[(2, 2)] = 1.0 / e3;
    s[(0, 1)] = -nu12 / e1;
    s[(1, 0)] = s[(0, 1)];
    s[(0, 2)] = -nu13 / e1;
    s[(2, 0)] = s[(0, 2)];
    s[(1, 2)] = -nu23 / e2;
    s[(2, 1)] = s[(1, 2)];
    s[(3, 3)] = 1.0 / g12;
    s[(4, 4)] = 1.0 / g23;
    s[(5, 5)] = 1.0 / g13;

    let mut d = s
        .try_inverse()
        .ok_or_else(|| StructuralError::InvalidMaterial {
            material: String::new(),
            reason: "compliance matrix is singular (S not invertible)".to_owned(),
        })?;

    // Symmetrize against floating-point inversion asymmetry.
    for i in 0..6 {
        for j in i + 1..6 {
            let avg = 0.5 * (d[(i, j)] + d[(j, i)]);
            d[(i, j)] = avg;
            d[(j, i)] = avg;
        }
    }

    // Positive-definiteness of D: the shear block is diagonal and positive, so
    // it suffices to Cholesky-test the (symmetrized) 3×3 normal block.
    let mut normal = SMatrix::<f64, 3, 3>::zeros();
    for i in 0..3 {
        for j in 0..3 {
            normal[(i, j)] = 0.5 * (d[(i, j)] + d[(j, i)]);
        }
    }
    if normal.cholesky().is_none() {
        return Err(StructuralError::InvalidMaterial {
            material: String::new(),
            reason: "stiffness matrix is not positive definite".to_owned(),
        });
    }
    Ok(d)
}

/// Rotates a 6×6 Voigt elasticity matrix from LOCAL material axes into GLOBAL
/// axes (contracts §10).
///
/// `rot`'s **rows** are the local (material) axes expressed in global
/// coordinates — exactly the matrix `fema_core::material::Orientation::rotation()`
/// returns, so callers pass it through unchanged. Tensor stresses and strains
/// then transform as `t_global = rotᵀ · t_local · rot`, and the returned
/// stiffness is `D_global = A · D_local · Aᵀ`, where `A` is the 6×6 Bond stress
/// matrix (`σ_global = A · σ_local`, Voigt order, engineering shear on both
/// sides). The pairing matrix relation `AᵀN = I` holds against the
/// engineering-shear strain Bond matrix `N`, so the Voigt energy `σᵀε` is
/// preserved; note `A` itself is not orthogonal in the Voigt metric.
#[must_use]
pub fn rotate_d(d_local: &SMatrix<f64, 6, 6>, rot: &[[f64; 3]; 3]) -> SMatrix<f64, 6, 6> {
    let a = stress_bond_matrix(rot);
    a * d_local * a.transpose()
}

/// 6×6 Bond stress matrix for `rot` (rows = local axes in global coordinates):
/// `σ_global = A · σ_local` in Voigt order, derived from the tensor rotation
/// `σ_global = rotᵀ · σ_local · rot`. Because local Voigt slots pair symmetric
/// tensor entries, both orderings (k,l) and (l,k) of an off-diagonal tensor
/// pair share one Voigt column and their coefficients are summed.
fn stress_bond_matrix(rot: &[[f64; 3]; 3]) -> SMatrix<f64, 6, 6> {
    let mut a = SMatrix::<f64, 6, 6>::zeros();
    for (p, &(i, j)) in VOIGT_PAIRS.iter().enumerate() {
        for (q, &(k, l)) in VOIGT_PAIRS.iter().enumerate() {
            a[(p, q)] = if k == l {
                rot[k][i] * rot[k][j]
            } else {
                rot[k][i] * rot[l][j] + rot[l][i] * rot[k][j]
            };
        }
    }
    a
}

/// Expands a Voigt stress vector `[σxx, σyy, σzz, σxy, σyz, σxz]` into the
/// symmetric 3×3 Cauchy stress tensor.
#[must_use]
pub fn voigt_stress_to_tensor(s: &Voigt6) -> [[f64; 3]; 3] {
    [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]]
}

/// Packs the symmetric 3×3 Cauchy stress tensor into a Voigt stress vector
/// `[σxx, σyy, σzz, σxy, σyz, σxz]`.
#[must_use]
pub fn tensor_to_voigt_stress(t: &[[f64; 3]; 3]) -> Voigt6 {
    [t[0][0], t[1][1], t[2][2], t[0][1], t[1][2], t[0][2]]
}

/// Constitutive matrices (in GLOBAL axes) for structural elements, one entry
/// per entry of `ElementMaterials::materials` (contracts §10).
///
/// Isotropic materials need no orientation; `d` is shared by every tet that
/// references the material index.
#[derive(Debug, Clone)]
pub struct ElasticityTable {
    /// 6×6 Voigt-ordered elasticity matrix per material, in [Pa].
    pub d: Vec<SMatrix<f64, 6, 6>>,
}

impl ElasticityTable {
    /// Builds one Voigt `D` matrix per material of `m`, in **global axes**.
    ///
    /// * `Elastic::Isotropic` → [`isotropic_d`].
    /// * `Elastic::Orthotropic` → [`orthotropic_d`] in the material's local
    ///   axes, then [`rotate_d`] with the material's orientation
    ///   ([`Orientation::rotation`], task M2-07). The rotation's **rows**
    ///   are the local axes expressed in global coordinates
    ///   (`R e_local = e_global`), the classic transpose-sensitive
    ///   convention documented on [`rotate_d`]. Without an orientation the
    ///   local axes coincide with the global ones and a warning is logged
    ///   once per material.
    ///
    /// # Errors
    /// - [`StructuralError::MissingProperty`] when a material has no elastic model.
    /// - [`StructuralError::InvalidMaterial`] for an invalid orthotropic
    ///   elasticity (see [`orthotropic_d`]) or an orientation whose axes are
    ///   zero/parallel.
    pub fn new(m: &ElementMaterials) -> Result<Self, StructuralError> {
        let d = m
            .materials
            .iter()
            .map(resolved_d)
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self { d })
    }

    /// Convenience: all tet materials must already be resolved; this returns the
    /// count of per-material matrices.
    #[must_use]
    pub fn len(&self) -> usize {
        self.d.len()
    }

    /// True when the table has no per-material matrices.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.d.is_empty()
    }
}

/// Attaches `material` to an [`StructuralError::InvalidMaterial`] produced by
/// [`orthotropic_d`] (which only sees the unnamed [`Elastic`] model).
fn name_invalid_material(material: &str, error: StructuralError) -> StructuralError {
    match error {
        StructuralError::InvalidMaterial {
            material: ref existing,
            reason,
        } if existing.is_empty() => StructuralError::InvalidMaterial {
            material: material.to_owned(),
            reason,
        },
        other => other,
    }
}

/// Constitutive matrix for one resolved material in global axes: isotropic
/// without rotation, orthotropic rotated by its optional orientation
/// (task M2-07).
fn resolved_d(resolved: &ResolvedMaterial) -> Result<SMatrix<f64, 6, 6>, StructuralError> {
    let Some(elastic) = &resolved.material.elastic else {
        return Err(StructuralError::MissingProperty {
            material: resolved.material.name.clone(),
            property: "elastic model",
            needed_for: "structural analysis",
        });
    };
    match elastic {
        Elastic::Isotropic { .. } => d_of_material(&resolved.material),
        Elastic::Orthotropic { .. } => {
            let local = orthotropic_d(elastic)
                .map_err(|err| name_invalid_material(&resolved.material.name, err))?;
            match &resolved.orientation {
                Some(orientation) => {
                    let rot =
                        orientation
                            .rotation()
                            .map_err(|err| StructuralError::InvalidMaterial {
                                material: resolved.material.name.clone(),
                                reason: format!("invalid material orientation: {err}"),
                            })?;
                    Ok(rotate_d(&local, &rot))
                }
                None => {
                    tracing::warn!(
                        material = %resolved.material.name,
                        "orthotropic material has no orientation; its local axes \
                         coincide with the global axes (e1 = x, e2 = y, e3 = z)"
                    );
                    Ok(local)
                }
            }
        }
    }
}

/// Constitutive matrix for a single validated material, in global axes.
///
/// Isotropic materials need no orientation; an orthotropic material uses
/// its local axes as global axes here (use [`ElasticityTable::new`] to honor
/// a resolved [`Orientation`](fema_core::material::Orientation)).
///
/// # Errors
/// See [`ElasticityTable::new`].
pub fn d_of_material(material: &Material) -> Result<SMatrix<f64, 6, 6>, StructuralError> {
    let Some(elastic) = &material.elastic else {
        return Err(StructuralError::MissingProperty {
            material: material.name.clone(),
            property: "elastic model",
            needed_for: "structural analysis",
        });
    };
    match elastic {
        Elastic::Isotropic {
            youngs_modulus,
            poisson_ratio,
        } => Ok(isotropic_d(*youngs_modulus, *poisson_ratio)),
        Elastic::Orthotropic { .. } => {
            orthotropic_d(elastic).map_err(|err| name_invalid_material(&material.name, err))
        }
    }
}

/// Error resolving a tetrahedron's material through [`ElementMaterials`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum MaterialLookupError {
    /// `tet_material` has no entry for the tetrahedron.
    MissingAssignment { tet: usize, covered: usize },
    /// The material index lies outside a material or elasticity table.
    MissingTableEntry {
        tet: usize,
        material: usize,
        table: &'static str,
        entries: usize,
    },
}

impl std::fmt::Display for MaterialLookupError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingAssignment { tet, covered } => write!(
                f,
                "tetrahedron {tet} has no resolved material (the materials table covers {covered} tets)"
            ),
            Self::MissingTableEntry {
                tet,
                material,
                table,
                entries,
            } => write!(
                f,
                "tetrahedron {tet} references material index {material}, but the {table} has only {entries} entries"
            ),
        }
    }
}

impl MaterialLookupError {
    /// Maps to the `FemError` used by element assembly callbacks.
    pub(crate) fn into_fem(self) -> fema_fem::error::FemError {
        fema_fem::error::FemError::InvalidInput(self.to_string())
    }

    /// Maps to the `StructuralError` used by structural case loops.
    pub(crate) fn into_structural(self) -> StructuralError {
        StructuralError::Invalid(self.to_string())
    }
}

/// Resolves tetrahedron `tet` to its material index and [`ResolvedMaterial`].
pub(crate) fn tet_material(
    materials: &ElementMaterials,
    tet: usize,
) -> Result<(usize, &ResolvedMaterial), MaterialLookupError> {
    let material =
        *materials
            .tet_material
            .get(tet)
            .ok_or(MaterialLookupError::MissingAssignment {
                tet,
                covered: materials.tet_material.len(),
            })? as usize;
    let resolved =
        materials
            .materials
            .get(material)
            .ok_or(MaterialLookupError::MissingTableEntry {
                tet,
                material,
                table: "material table",
                entries: materials.materials.len(),
            })?;
    Ok((material, resolved))
}

/// Resolves tetrahedron `tet` to its global-axes elasticity matrix in `table`.
pub(crate) fn tet_elasticity<'a>(
    materials: &ElementMaterials,
    table: &'a ElasticityTable,
    tet: usize,
) -> Result<&'a SMatrix<f64, 6, 6>, MaterialLookupError> {
    let (material, _) = tet_material(materials, tet)?;
    table
        .d
        .get(material)
        .ok_or(MaterialLookupError::MissingTableEntry {
            tet,
            material,
            table: "elasticity table",
            entries: table.d.len(),
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use fema_core::material::{ElasticModel, MaterialRecord, MaterialSource};
    use nalgebra::SVector;

    /// σ = D·ε for the uniaxial strain state ε = [σ/E, −νσ/E, −νσ/E, 0, 0, 0]ᵀ.
    fn d_times(eps: &Voigt6, d: &SMatrix<f64, 6, 6>) -> Voigt6 {
        let s = d * SVector::<f64, 6>::from(*eps);
        *s.as_ref()
    }

    #[test]
    fn lame_parameters_match_reference_values() {
        let d = isotropic_d(210.0e9, 0.3);
        // λ = Eν/((1+ν)(1−2ν)), μ = E/(2(1+ν)) — reference values to 5 digits.
        assert_relative_eq!(d[(0, 0)], 121.1538e9 + 2.0 * 80.7692e9, max_relative = 1e-6);
        assert_relative_eq!(d[(0, 1)], 121.1538e9, max_relative = 1e-6);
        assert_relative_eq!(d[(1, 2)], 121.1538e9, max_relative = 1e-6);
        assert_relative_eq!(d[(3, 3)], 80.7692e9, max_relative = 1e-6);
        assert_relative_eq!(d[(4, 5)], 0.0, epsilon = 1e-6);
        assert_relative_eq!(d[(0, 3)], 0.0, epsilon = 1e-6);
    }

    #[test]
    fn uniaxial_strain_gives_uniaxial_stress() {
        let e_mod = 210.0e9;
        let nu = 0.3;
        let sigma = 100.0e6;
        let d = isotropic_d(e_mod, nu);
        let eps: Voigt6 = [
            sigma / e_mod,
            -nu * sigma / e_mod,
            -nu * sigma / e_mod,
            0.0,
            0.0,
            0.0,
        ];
        let s = d_times(&eps, &d);
        assert_relative_eq!(s[0], sigma, max_relative = 1e-9);
        for off_diagonal in s.iter().skip(1) {
            assert_relative_eq!(*off_diagonal, 0.0, epsilon = sigma * 1e-9);
        }
    }

    #[test]
    fn isotropic_d_is_symmetric_positive_definite() {
        for (e, nu) in [
            (210.0e9, 0.3),
            (68.9e9, 0.33),
            (3.0e9, 0.499),
            (1.0e9, -0.5 + 1e-9),
        ] {
            let d = isotropic_d(e, nu);
            assert!(d.cholesky().is_some(), "D not SPD for E={e}, ν={nu}");
        }
    }

    #[test]
    fn voigt_roundtrip() {
        let s: Voigt6 = [1.5, -2.25, 3.125, 0.5, -0.75, 2.0];
        let t = voigt_stress_to_tensor(&s);
        // Symmetric by construction.
        assert_eq!(t[0][1], t[1][0]);
        assert_eq!(t[1][2], t[2][1]);
        assert_eq!(t[0][2], t[2][0]);
        let back = tensor_to_voigt_stress(&t);
        assert_eq!(back, s);
    }

    #[test]
    fn dof_of_zero_shear_strain_uses_shear_block() {
        // Pure engineering shear γxy → σxy = μ·γxy, no coupling to normal rows.
        let d = isotropic_d(210.0e9, 0.3);
        let eps: Voigt6 = [0.0, 0.0, 0.0, 1e-3, 0.0, 0.0];
        let s = d_times(&eps, &d);
        assert_relative_eq!(s[0], 0.0, epsilon = 1e-6);
        assert_relative_eq!(s[3], 80.7692e9 * 1e-3, max_relative = 1e-6);
    }

    fn isotropic_resolved(e: f64, nu: f64) -> ResolvedMaterial {
        let rec = MaterialRecord {
            model: Some(ElasticModel::Isotropic),
            youngs_modulus: Some(e),
            poisson_ratio: Some(nu),
            ..MaterialRecord::default()
        };
        ResolvedMaterial {
            material: Material::from_record("Steel", &rec).expect("valid isotropic record"),
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    #[test]
    fn elasticity_table_isotropic() {
        let materials =
            ElementMaterials::new(vec![isotropic_resolved(210.0e9, 0.3)], vec![0, 0, 0]);
        let table = ElasticityTable::new(&materials).expect("isotropic table");
        assert_eq!(table.len(), 1);
        assert_relative_eq!(table.d[0][(0, 1)], 121.1538e9, max_relative = 1e-6);
        assert_relative_eq!(table.d[0][(3, 3)], 80.7692e9, max_relative = 1e-6);
    }

    #[test]
    fn elasticity_table_missing_elastic() {
        let rec = MaterialRecord {
            density: Some(2700.0),
            ..MaterialRecord::default()
        };
        let thermal_only = ResolvedMaterial {
            material: Material::from_record("Air", &rec).expect("thermal-only record"),
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        };
        let materials = ElementMaterials::new(vec![thermal_only], vec![0]);
        let err = ElasticityTable::new(&materials).expect_err("missing elastic");
        match err {
            crate::StructuralError::MissingProperty {
                material,
                property,
                needed_for,
            } => {
                assert_eq!(material, "Air");
                assert_eq!(property, "elastic model");
                assert_eq!(needed_for, "structural analysis");
            }
            other => panic!("wrong error: {other:?}"),
        }
    }

    /// M2-07: an orthotropic material without an orientation is supported —
    /// its local axes coincide with the global axes — so the table builds
    /// instead of erroring (the old M1-10 "unsupported" stub is gone).
    #[test]
    fn elasticity_table_orthotropic_without_orientation_uses_global_axes() {
        let rec = MaterialRecord {
            model: Some(ElasticModel::Orthotropic),
            e1: Some(100.0e9),
            e2: Some(20.0e9),
            e3: Some(10.0e9),
            g12: Some(5.0e9),
            g23: Some(3.0e9),
            g13: Some(4.0e9),
            nu12: Some(0.3),
            nu23: Some(0.4),
            nu13: Some(0.2),
            ..MaterialRecord::default()
        };
        let ortho = ResolvedMaterial {
            material: Material::from_record("CFRP", &rec).expect("valid orthotropic record"),
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        };
        let materials = ElementMaterials::new(vec![ortho], vec![0]);
        let table = ElasticityTable::new(&materials).expect("orthotropic table builds");
        let local = orthotropic_d(
            materials.materials[0]
                .material
                .elastic
                .as_ref()
                .expect("elastic"),
        )
        .expect("valid orthotropic card");
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (table.d[0][(i, j)] - local[(i, j)]).abs() <= 1.0e-9 * 100.0e9,
                    "D[{i},{j}] mismatch"
                );
            }
        }
    }

    /// A valid named orthotropic card (matching the test material "CFRP").
    fn cfrp_material() -> Material {
        let rec = MaterialRecord {
            model: Some(ElasticModel::Orthotropic),
            e1: Some(100.0e9),
            e2: Some(20.0e9),
            e3: Some(10.0e9),
            g12: Some(5.0e9),
            g23: Some(3.0e9),
            g13: Some(4.0e9),
            nu12: Some(0.3),
            nu23: Some(0.4),
            nu13: Some(0.2),
            ..MaterialRecord::default()
        };
        Material::from_record("CFRP", &rec).expect("valid orthotropic record")
    }

    /// W9-3: errors from `orthotropic_d` lose the material name; the two
    /// resolved-material entry points must enrich `InvalidMaterial` with the
    /// material name so users see `material 'CFRP'` instead of `material ''`.
    #[test]
    fn invalid_orthotropic_material_errors_name_the_material() {
        let mut bad_modulus = cfrp_material();
        bad_modulus.elastic = Some(Elastic::Orthotropic {
            e1: -1.0,
            e2: 20.0e9,
            e3: 10.0e9,
            g12: 5.0e9,
            g23: 3.0e9,
            g13: 4.0e9,
            nu12: 0.3,
            nu23: 0.4,
            nu13: 0.2,
        });
        let resolved = ResolvedMaterial {
            material: bad_modulus,
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        };
        let materials = ElementMaterials::new(vec![resolved], vec![0]);
        let err = ElasticityTable::new(&materials).expect_err("negative modulus");
        assert!(
            matches!(
                &err,
                StructuralError::InvalidMaterial { material, .. } if material == "CFRP"
            ),
            "expected named InvalidMaterial, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains("CFRP") && message.contains("e1 must be positive"),
            "error must name material and reason: {message}"
        );

        let mut bad_poisson = cfrp_material();
        bad_poisson.elastic = Some(Elastic::Orthotropic {
            e1: 100.0e9,
            e2: 20.0e9,
            e3: 10.0e9,
            g12: 5.0e9,
            g23: 3.0e9,
            g13: 4.0e9,
            nu12: 0.5,
            nu23: 0.4,
            nu13: 0.2,
        });
        let err = d_of_material(&bad_poisson).expect_err("unsafe Poisson ratio");
        assert!(
            matches!(
                &err,
                StructuralError::InvalidMaterial { material, .. } if material == "CFRP"
            ),
            "expected named InvalidMaterial, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains("CFRP") && message.contains("nu12"),
            "error must name material and reason: {message}"
        );
    }

    // --- M2-06: orthotropic elasticity & rotation ---------------------------

    /// Reference orthotropic material (stiff unidirectional fibres): passes the
    /// `fema-core` §4.2 validation and has `|ν_ij| < 0.5`.
    fn cfrp_like() -> Elastic {
        Elastic::Orthotropic {
            e1: 100.0e9,
            e2: 20.0e9,
            e3: 10.0e9,
            g12: 5.0e9,
            g23: 3.0e9,
            g13: 4.0e9,
            nu12: 0.3,
            nu23: 0.4,
            nu13: 0.2,
        }
    }

    /// Rows = local axes in global coordinates, via the same `Orientation`
    /// helper M2-07 will use for real material orientations.
    fn orientation_rot(axis1: [f64; 3], axis2: [f64; 3]) -> [[f64; 3]; 3] {
        fema_core::material::Orientation { axis1, axis2 }
            .rotation()
            .expect("test axes are linearly independent")
    }

    /// Unpacks an engineering-shear Voigt strain vector into a symmetric tensor.
    fn voigt_strain_to_tensor(e: &Voigt6) -> [[f64; 3]; 3] {
        [
            [e[0], e[3] / 2.0, e[5] / 2.0],
            [e[3] / 2.0, e[1], e[4] / 2.0],
            [e[5] / 2.0, e[4] / 2.0, e[2]],
        ]
    }

    /// Direct tensor rotation `t_global = rotᵀ · t_local · rot` for `rot` with
    /// rows = local axes in global coordinates — the ground truth the Bond
    /// closed form is tested against.
    fn rotate_tensor(rot: &[[f64; 3]; 3], t: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let mut out = [[0.0; 3]; 3];
        for (i, out_row) in out.iter_mut().enumerate() {
            for (j, entry) in out_row.iter_mut().enumerate() {
                let mut acc = 0.0;
                for (k, rot_k) in rot.iter().enumerate() {
                    for (l, rot_l) in rot.iter().enumerate() {
                        acc += rot_k[i] * t[k][l] * rot_l[j];
                    }
                }
                *entry = acc;
            }
        }
        out
    }

    /// The Bond stress matrix A and the corresponding engineering-shear strain
    /// matrix N satisfy AᵀN = I, so the Voigt energy pairing σᵀε — and hence
    /// strain energy — is preserved under rotation. (A itself is *not*
    /// orthogonal in the Voigt metric; that's a common misconception.)
    #[test]
    fn bond_matrices_preserve_voigt_energy_pairing() {
        let rotations = [
            (
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                "identity",
            ),
            ([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], "rx90"),
            (
                orientation_rot([1.0, 2.0, -0.5], [0.3, 1.0, 2.0]),
                "arbitrary",
            ),
        ];
        for (rot, name) in rotations {
            let a = stress_bond_matrix(&rot);
            // Strain matrix: shear rows are doubled (γ = 2ε) and shear columns
            // halved (the Voigt strain slot carries 2ε_kl), relative to the
            // tensor coefficient structure A shares.
            let mut n = SMatrix::<f64, 6, 6>::zeros();
            for (p, &(i, j)) in VOIGT_PAIRS.iter().enumerate() {
                for (q, &(k, l)) in VOIGT_PAIRS.iter().enumerate() {
                    let shear_row = if i == j { 1.0 } else { 2.0 };
                    let shear_col = if k == l { 1.0 } else { 0.5 };
                    n[(p, q)] = shear_row * shear_col * a[(p, q)];
                }
            }
            let err = (a.transpose() * n - SMatrix::<f64, 6, 6>::identity())
                .max()
                .abs();
            // Entries of A are products of two direction cosines; rounding of
            // the Gram products stays below 1e-14.
            assert!(err < 1e-14, "AᵀN ≠ I for {name}: {err}");
        }
    }

    /// Isotropic D must equal orthotropic D with E₁=E₂=E₃, G = E/(2(1+ν)),
    /// ν₁₂=ν₂₃=ν₁₃=ν. Tolerance 1e-9 relative (six orders above the
    /// double-precision inversion error) with an absolute floor of
    /// 1e-12·|D₀₀| Pa for entries that are exactly zero in exact arithmetic.
    #[test]
    fn orthotropic_with_equal_moduli_matches_isotropic_d() {
        let (e, nu) = (3.0e9, 0.35);
        let g = e / (2.0 * (1.0 + nu));
        let d_ortho = orthotropic_d(&Elastic::Orthotropic {
            e1: e,
            e2: e,
            e3: e,
            g12: g,
            g23: g,
            g13: g,
            nu12: nu,
            nu23: nu,
            nu13: nu,
        })
        .expect("isotropic-equivalent orthotropic record");
        let d_iso = isotropic_d(e, nu);
        let scale = d_iso[(0, 0)].abs();
        for p in 0..6 {
            for q in 0..6 {
                assert_relative_eq!(
                    d_ortho[(p, q)],
                    d_iso[(p, q)],
                    epsilon = scale * 1e-12,
                    max_relative = 1e-9
                );
            }
        }
    }

    /// Uniaxial loading along material axis 1: the strain state produced by
    /// stress σ = (σ,0,0,0,0,0) is ε = [σ/E₁, −ν₁₂σ/E₁, −ν₁₃σ/E₁, 0, 0, 0], and
    /// D·ε returns the uniaxial stress: σ₁ = E₁·ε₁, all other components 0.
    /// Tolerance 1e-12·σ: far above double-precision rounding of the 6×6
    /// product, far below any physical significance.
    #[test]
    fn orthotropic_uniaxial_stress_in_material_axis_1() {
        let d = orthotropic_d(&cfrp_like()).expect("valid orthotropic record");
        let (e1, nu12, nu13, sigma) = (100.0e9, 0.3, 0.2, 1.0e6);
        let eps1 = sigma / e1;
        let eps: Voigt6 = [eps1, -nu12 * eps1, -nu13 * eps1, 0.0, 0.0, 0.0];
        let s = d * SVector::<f64, 6>::from(eps);
        let s: Voigt6 = *s.as_ref();
        assert_relative_eq!(s[0], sigma, max_relative = 1e-12);
        assert_relative_eq!(s[0], e1 * eps1, max_relative = 1e-12);
        for lateral in s.iter().skip(1) {
            assert_relative_eq!(*lateral, 0.0, epsilon = sigma * 1e-12);
        }
    }

    /// Isotropy is rotation-invariant: any orthogonal `rot` must leave the
    /// isotropic D unchanged to 1e-12·|D₀₀| Pa. Absolute floor needed because
    /// the coupling blocks, exactly zero before rotation, reappear at rounding
    /// level (~1e-3 Pa on a 1e11 Pa matrix) through the Bond product
    /// cancellation.
    #[test]
    fn isotropic_d_invariant_under_rotation() {
        let d = isotropic_d(210.0e9, 0.3);
        let rotations = [
            (
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                "identity",
            ),
            ([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], "rx90"),
            (
                orientation_rot([1.0, 2.0, -0.5], [0.3, 1.0, 2.0]),
                "arbitrary",
            ),
        ];
        let scale = d[(0, 0)].abs();
        for (rot, name) in rotations {
            let d_rot = rotate_d(&d, &rot);
            for p in 0..6 {
                for q in 0..6 {
                    let diff = (d_rot[(p, q)] - d[(p, q)]).abs();
                    assert!(
                        diff <= scale * 1e-12,
                        "rotation {name} changed D[{p},{q}]: {} vs {}",
                        d_rot[(p, q)],
                        d[(p, q)]
                    );
                }
            }
        }
    }

    /// The Bond closed form must agree with a direct tensor rotation: for an
    /// arbitrary local strain state, D_global·ε_global must equal the stress
    /// tensor rotated component-wise. Tolerance 1e-9·|σ| (the two paths
    /// accumulate rounding over ~40 products of O(σ) terms).
    #[test]
    fn rotated_response_matches_direct_tensor_rotation() {
        let d_local = orthotropic_d(&cfrp_like()).expect("valid orthotropic record");
        let rotations = [
            ([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], "rx90"),
            (
                orientation_rot([1.0, 2.0, -0.5], [0.3, 1.0, 2.0]),
                "arbitrary",
            ),
        ];
        let eps_l: Voigt6 = [5.0e-4, -2.0e-4, 3.0e-4, 1.5e-4, -4.0e-5, 2.0e-4];
        for (rot, name) in rotations {
            let d_g = rotate_d(&d_local, &rot);
            let s_l = d_local * SVector::<f64, 6>::from(eps_l);
            let eps_g_t = rotate_tensor(&rot, &voigt_strain_to_tensor(&eps_l));
            let s_g_t = rotate_tensor(&rot, &voigt_stress_to_tensor(s_l.as_ref()));
            let eps_g: Voigt6 = [
                eps_g_t[0][0],
                eps_g_t[1][1],
                eps_g_t[2][2],
                2.0 * eps_g_t[0][1],
                2.0 * eps_g_t[1][2],
                2.0 * eps_g_t[0][2],
            ];
            let s_g = tensor_to_voigt_stress(&s_g_t);
            let predicted = d_g * SVector::<f64, 6>::from(eps_g);
            let scale = s_g.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            for p in 0..6 {
                let diff = (predicted[p] - s_g[p]).abs();
                assert!(
                    diff <= scale * 1e-9,
                    "rotation {name}: D_global·ε_global[{p}] = {} vs rotated tensor {}",
                    predicted[p],
                    s_g[p]
                );
            }
        }
    }

    /// Rotating so that material axis 1 → global +Z, axis 2 → global +Y and
    /// axis 3 → global −X (`rot` rows) must swap D[0,0] ↔ D[2,2] and permute
    /// the shear rows exactly: global xy ← local yz, global yz ← local xy,
    /// global xz ← local xz (sign flips cancel on the diagonal). Tolerance
    /// 1e-12·|D₀₀| Pa — pure products of direction cosines (±1 here), so only
    /// inversion rounding of D_local itself shows up.
    #[test]
    fn rotation_swaps_axes_1_and_3_exactly() {
        let d_local = orthotropic_d(&cfrp_like()).expect("valid orthotropic record");
        let rot = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
        let d_g = rotate_d(&d_local, &rot);
        let scale = d_local[(0, 0)].abs();
        let expect = |p: usize, q: usize, value: f64| {
            assert_relative_eq!(
                d_g[(p, q)],
                value,
                epsilon = scale * 1e-12,
                max_relative = 1e-12
            );
        };
        expect(0, 0, d_local[(2, 2)]); // global X carries material axis 3 (E₃)
        expect(2, 2, d_local[(0, 0)]); // global Z carries material axis 1 (E₁)
        expect(1, 1, d_local[(1, 1)]); // global Y keeps material axis 2
        expect(3, 3, d_local[(4, 4)]); // G₂₃
        expect(4, 4, d_local[(3, 3)]); // G₁₂
        expect(5, 5, d_local[(5, 5)]); // G₁₃
        // Normal coupling entries follow the same axis permutation.
        expect(0, 1, d_local[(1, 2)]);
        expect(0, 2, d_local[(0, 2)]);
        expect(1, 2, d_local[(0, 1)]);
    }

    /// FDM-printed PLA: stiffer within the print plane (E₁ = 2.5 GPa) than
    /// across the layers (E₃ = 2.0 GPa). Smoketest numbers only — the point is
    /// that realistic print-anisotropy values validate, stay SPD, and survive
    /// a 45° in-plane reorientation.
    #[test]
    fn printed_pla_smoketest() {
        let pla = Elastic::Orthotropic {
            e1: 2.5e9,
            e2: 2.5e9,
            e3: 2.0e9,
            g12: 0.91e9,
            g23: 0.74e9,
            g13: 0.74e9,
            nu12: 0.38,
            nu23: 0.35,
            nu13: 0.35,
        };
        let d = orthotropic_d(&pla).expect("valid PLA properties");
        // Symmetric (enforced exactly by orthotropic_d) and positive definite.
        assert_eq!(d[(0, 1)], d[(1, 0)]);
        assert_eq!(d[(0, 2)], d[(2, 0)]);
        assert_eq!(d[(1, 2)], d[(2, 1)]);
        assert!(d.cholesky().is_some(), "PLA D is not positive definite");
        // Layer-normal stiffness is the smallest normal entry.
        assert!(d[(2, 2)] < d[(0, 0)] && d[(2, 2)] < d[(1, 1)]);
        // 45° in-plane rotation of the material frame stays symmetric and SPD.
        let rot = orientation_rot([1.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        let d_g = rotate_d(&d, &rot);
        assert_eq!(d_g[(0, 1)], d_g[(1, 0)]);
        assert!(d_g.cholesky().is_some(), "rotated PLA D is not SPD");
    }

    /// Input validation: non-orthotropic model, non-positive modulus,
    /// |ν| ≥ 0.5, NaN, and a compliance matrix that is positive definite only
    /// in the diagonal terms (caught by the Cholesky test on D) must all yield
    /// `InvalidMaterial`.
    #[test]
    fn orthotropic_d_validates_inputs() {
        // Not an orthotropic elastic model.
        match orthotropic_d(&Elastic::Isotropic {
            youngs_modulus: 1.0e9,
            poisson_ratio: 0.3,
        }) {
            Err(StructuralError::InvalidMaterial { material, reason }) => {
                assert!(material.is_empty());
                assert!(reason.contains("Orthotropic"), "reason: {reason}");
            }
            other => panic!("expected InvalidMaterial, got {other:?}"),
        }

        // Non-positive Young's modulus.
        let Elastic::Orthotropic {
            e1,
            e2,
            e3,
            g12,
            g23,
            g13,
            nu12,
            nu23,
            nu13,
        } = cfrp_like()
        else {
            unreachable!()
        };
        let negative_e = Elastic::Orthotropic {
            e1: -e1,
            e2,
            e3,
            g12,
            g23,
            g13,
            nu12,
            nu23,
            nu13,
        };
        match orthotropic_d(&negative_e) {
            Err(StructuralError::InvalidMaterial { reason, .. }) => {
                assert!(reason.contains("e1"), "reason: {reason}");
            }
            other => panic!("expected InvalidMaterial, got {other:?}"),
        }

        // |ν| ≥ 0.5, and NaN.
        for (prop, bad_nu) in [("nu12", 0.5), ("nu23", f64::NAN)] {
            let bad = match prop {
                "nu12" => Elastic::Orthotropic {
                    e1,
                    e2,
                    e3,
                    g12,
                    g23,
                    g13,
                    nu12: bad_nu,
                    nu23,
                    nu13,
                },
                _ => Elastic::Orthotropic {
                    e1,
                    e2,
                    e3,
                    g12,
                    g23,
                    g13,
                    nu12,
                    nu23: bad_nu,
                    nu13,
                },
            };
            match orthotropic_d(&bad) {
                Err(StructuralError::InvalidMaterial { reason, .. }) => {
                    assert!(reason.contains(prop), "reason: {reason}");
                }
                other => panic!("expected InvalidMaterial for {prop}, got {other:?}"),
            }
        }

        // Compliant in one direction, stiff in another: |ν| < 0.5 everywhere
        // but the compliance matrix is not positive definite.
        let non_pd = Elastic::Orthotropic {
            e1: 1.0e9,
            e2: 100.0e9,
            e3: 1.0e9,
            g12: 1.0e9,
            g23: 1.0e9,
            g13: 1.0e9,
            nu12: 0.4,
            nu23: 0.4,
            nu13: 0.4,
        };
        match orthotropic_d(&non_pd) {
            Err(StructuralError::InvalidMaterial { reason, .. }) => {
                assert!(reason.contains("positive definite"), "reason: {reason}");
            }
            other => panic!("expected InvalidMaterial, got {other:?}"),
        }
    }
}
