//! Pure-Rust structured Tet10 mesher for annular sectors (task M0-13).
//!
//! [`annulus_mesh`] meshes a thick-walled cylinder sector — inner radius
//! [`AnnulusSpec::r_inner`], outer radius [`AnnulusSpec::r_outer`], angles
//! [`AnnulusSpec::theta0`]..[`AnnulusSpec::theta1`] and height
//! [`AnnulusSpec::height`] — with every mid-edge node on the true curved
//! geometry. It is used by the Lamé benchmark and the CalculiX cross-check.
//!
//! # Construction
//!
//! The mesh is the M0-12 [`box_mesh`] double-grid box built in parametric
//! space (r, θ, z) ∈ [ri, ro] × [θ0, θ1] × [0, h] and then mapped
//! isoparametrically with [`map_nodes`] via (x, y, z) = (r cos θ, r sin θ, z).
//! Because every Tet10 / Tri6 / Line3 mid-node sits at the parametric midpoint
//! of its edge, mapped mid-nodes land exactly on the cylindrical surfaces and
//! circular arcs of the sector.
//!
//! # Entity tagging (CAD-like, all tags ≥ 1)
//!
//! * **Volume:** tag `1`.
//! * **Faces** (see [`annulus_face`]): 1 = inner (r = ri), 2 = outer
//!   (r = ro), 3 = θ = θ0 plane, 4 = θ = θ1 plane, 5 = z = 0, 6 = z = h.
//!   The parametric box tags its faces x-min/x-max = ri/ro, y-min/y-max =
//!   θ0/θ1 and z-min/z-max — the same order — so the box face tags carry over
//!   unchanged and no re-tagging is needed.
//!
//! Full 360° sectors are out of scope (seam handling); benchmarks use
//! symmetry sectors with θ width < 2π.

use std::f64::consts::TAU;

use fema_core::mesh::Mesh;

use crate::box_mesh::{BoxMeshSpec, box_mesh, map_nodes};

/// CAD face tags of an annular sector, as used by [`annulus_mesh`].
pub mod annulus_face {
    /// The inner cylindrical surface r = ri.
    pub const INNER: u32 = 1;
    /// The outer cylindrical surface r = ro.
    pub const OUTER: u32 = 2;
    /// The flat face at θ = θ0.
    pub const THETA0: u32 = 3;
    /// The flat face at θ = θ1.
    pub const THETA1: u32 = 4;
    /// The flat face at z = 0.
    pub const ZMIN: u32 = 5;
    /// The flat face at z = h.
    pub const ZMAX: u32 = 6;
}

/// Description of the annular sector to mesh.
///
/// `divisions` is the number of structured cells along the r, θ and z
/// directions; every direction must have at least one division. The sector
/// must satisfy 0 < ri < ro, θ0 < θ1 < θ0 + 2π and h > 0 (violated specs
/// panic).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnnulusSpec {
    /// Inner radius ri [m].
    pub r_inner: f64,
    /// Outer radius ro [m].
    pub r_outer: f64,
    /// Start angle θ0 [rad].
    pub theta0: f64,
    /// End angle θ1 [rad], with θ0 < θ1 and θ1 − θ0 < 2π.
    pub theta1: f64,
    /// Height of the sector [m], extending from z = 0 to z = height.
    pub height: f64,
    /// Number of structured cells along the r, θ and z directions.
    pub divisions: [usize; 3],
}

/// Builds a quadratic Tet10 mesh of an annular sector.
///
/// See the [module documentation](self) for the construction and tagging.
/// Panics if `spec.divisions` contains a zero or the radii / angles / height
/// do not describe a non-degenerate sector narrower than a full turn.
pub fn annulus_mesh(spec: &AnnulusSpec) -> Mesh {
    let [nr, nt, nz] = spec.divisions;
    assert!(
        nr >= 1 && nt >= 1 && nz >= 1,
        "annulus_mesh: divisions must be at least 1 per axis, got {nr}x{nt}x{nz}"
    );
    assert!(
        spec.r_inner > 0.0 && spec.r_inner < spec.r_outer,
        "annulus_mesh: need 0 < r_inner < r_outer, got {}..{}",
        spec.r_inner,
        spec.r_outer
    );
    assert!(
        spec.theta0 < spec.theta1 && spec.theta1 - spec.theta0 < TAU,
        "annulus_mesh: need theta0 < theta1 with theta1 - theta0 < 2π, got {}..{}",
        spec.theta0,
        spec.theta1
    );
    assert!(
        spec.height > 0.0,
        "annulus_mesh: height must be positive, got {}",
        spec.height
    );

    // Box in parametric space: x ↔ r, y ↔ θ, z ↔ z. The box face tags line up
    // with [`annulus_face`] in the same order, so no re-tagging is needed.
    let mut mesh = box_mesh(&BoxMeshSpec {
        min: [spec.r_inner, spec.theta0, 0.0],
        max: [spec.r_outer, spec.theta1, spec.height],
        divisions: spec.divisions,
    });
    map_nodes(&mut mesh, |p| {
        let [r, theta, z] = p;
        [r * theta.cos(), r * theta.sin(), z]
    });
    // The cylindrical map is orientation-preserving for sector widths below
    // 2π, but normalize() is part of the mesher contract: it re-fixes tet
    // orientation and points all boundary Tri6 normals outward.
    mesh.normalize()
        .expect("mapped annulus mesh must normalize without errors");
    mesh
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::ids::ElemIdx;

    use super::*;

    /// The acceptance-criteria sector: quarter annulus, 4×8×1 cells.
    const QUARTER_ANNULUS: AnnulusSpec = AnnulusSpec {
        r_inner: 0.05,
        r_outer: 0.1,
        theta0: 0.0,
        theta1: std::f64::consts::FRAC_PI_2,
        height: 0.01,
        divisions: [4, 8, 1],
    };

    #[test]
    fn corner_volumes_approach_the_exact_volume() {
        let mesh = annulus_mesh(&QUARTER_ANNULUS);

        let volume: f64 = (0..mesh.n_tets())
            .map(|e| {
                let v = mesh.tet_corner_volume(e as ElemIdx);
                assert!(v > 0.0, "tet {e} is not positively oriented");
                v
            })
            .sum();

        let expected = std::f64::consts::FRAC_PI_4
            * (QUARTER_ANNULUS.r_outer.powi(2) - QUARTER_ANNULUS.r_inner.powi(2))
            * QUARTER_ANNULUS.height;
        // Corner volumes are linear chords: each θ-cell spans the chord
        // instead of the arc, giving sin(Δθ)/Δθ ≈ 1 − 0.64% at 8 divisions.
        // The task's 1% tolerance covers this chord shortfall.
        assert_relative_eq!(volume, expected, max_relative = 0.01);
    }

    #[test]
    fn inner_face_nodes_lie_on_the_inner_cylinder() {
        let mesh = annulus_mesh(&QUARTER_ANNULUS);

        for (tri, &tag) in mesh.tris.iter().zip(&mesh.tri_face) {
            if tag != annulus_face::INNER {
                continue;
            }
            for &node in tri {
                let [x, y, _] = mesh.nodes[node as usize];
                assert_relative_eq!(x.hypot(y), QUARTER_ANNULUS.r_inner, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn face_nodes_lie_on_their_surfaces() {
        let spec = AnnulusSpec {
            r_inner: 0.4,
            r_outer: 1.0,
            theta0: 0.3,
            theta1: 0.8,
            height: 2.0,
            divisions: [2, 3, 2],
        };
        let mesh = annulus_mesh(&spec);

        for (tri, &tag) in mesh.tris.iter().zip(&mesh.tri_face) {
            for &node in tri {
                let [x, y, z] = mesh.nodes[node as usize];
                match tag {
                    annulus_face::INNER => {
                        assert_relative_eq!(x.hypot(y), spec.r_inner, epsilon = 1e-12);
                    }
                    annulus_face::OUTER => {
                        assert_relative_eq!(x.hypot(y), spec.r_outer, epsilon = 1e-12);
                    }
                    annulus_face::THETA0 => {
                        assert_relative_eq!(y.atan2(x), spec.theta0, epsilon = 1e-12);
                    }
                    annulus_face::THETA1 => {
                        assert_relative_eq!(y.atan2(x), spec.theta1, epsilon = 1e-12);
                    }
                    annulus_face::ZMIN => {
                        assert_relative_eq!(z, 0.0, epsilon = 1e-12);
                    }
                    annulus_face::ZMAX => {
                        assert_relative_eq!(z, spec.height, epsilon = 1e-12);
                    }
                    other => panic!("unexpected face tag {other}"),
                }
            }
        }
    }

    #[test]
    fn validate_passes_with_contract_tags() {
        let mesh = annulus_mesh(&QUARTER_ANNULUS);

        mesh.validate().expect("annulus mesh must validate");
        assert_eq!(mesh.volume_tags(), vec![1]);
        assert_eq!(
            mesh.face_tags(),
            (annulus_face::INNER..=annulus_face::ZMAX).collect::<Vec<_>>()
        );
    }

    #[test]
    #[should_panic(expected = "divisions must be at least 1")]
    fn zero_divisions_panic() {
        annulus_mesh(&AnnulusSpec {
            divisions: [1, 0, 1],
            ..QUARTER_ANNULUS
        });
    }

    #[test]
    #[should_panic(expected = "0 < r_inner < r_outer")]
    fn degenerate_radii_panic() {
        annulus_mesh(&AnnulusSpec {
            r_inner: 0.1,
            r_outer: 0.1,
            ..QUARTER_ANNULUS
        });
    }

    #[test]
    #[should_panic(expected = "theta1 - theta0 < 2π")]
    fn full_turn_panic() {
        annulus_mesh(&AnnulusSpec {
            theta0: 0.0,
            theta1: TAU,
            ..QUARTER_ANNULUS
        });
    }

    #[test]
    #[should_panic(expected = "height must be positive")]
    fn zero_height_panic() {
        annulus_mesh(&AnnulusSpec {
            height: 0.0,
            ..QUARTER_ANNULUS
        });
    }
}
