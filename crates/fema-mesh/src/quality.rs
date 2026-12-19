//! Mesh quality metrics — task M1-26 (contracts §8.3).
//!
//! Two complementary quality measures are computed per Tet10 element:
//!
//! * **Shape quality** ([`element_quality`]): the normalized corner scaled
//!   Jacobian `q = min` over the 4 corners of `√2·6V / (ℓ_a·ℓ_b·ℓ_c)`, where
//!   `V` is the signed *linear* corner volume (contracts §2.2) and `ℓ_a`,
//!   `ℓ_b`, `ℓ_c` are the lengths of the three edges meeting at that corner.
//!   A regular tetrahedron has q = 1, a degenerate one q = 0, an inverted one
//!   q < 0.
//! * **Curvature quality** (the Jacobian ratio): `r = min det J / max det J`
//!   sampled at the 4 `tet4` Gauss points (contracts §9.1) and the 10 node
//!   natural points (contracts §2.1). Straight-sided elements have r = 1;
//!   r = −1 when max det J ≤ 0.
//!
//! An element is *poor* when q < 0.1 or r < 0.2, and *inverted* when any
//! sampled det J ≤ 0. [`quality_report`] aggregates both into a
//! [`MeshQualityReport`] (whose type lives in `fema_post::summary` and is
//! re-exported here per contracts §8.3).

use rayon::prelude::*;

use fema_core::ids::{ElemIdx, Vec3};
use fema_core::math::{norm, sub};
use fema_core::mesh::Mesh;
use fema_core::topology::TET10_EDGES;
use fema_fem::quadrature::tet4;
use fema_fem::shape::tet10::{self, NODE_NATURAL};

pub use fema_post::summary::MeshQualityReport;

/// Shape quality below which an element counts as poor.
const POOR_QUALITY: f64 = 0.1;
/// Jacobian ratio below which an element counts as poor.
const POOR_RATIO: f64 = 0.2;
/// Number of equal histogram bins covering the quality range [0, 1].
const N_BINS: usize = 10;
/// Maximum number of entries in [`MeshQualityReport::worst_elements`].
const MAX_WORST: usize = 20;

/// Indices into [`TET10_EDGES`] of the three edges meeting at each corner.
const CORNER_EDGES: [[usize; 3]; 4] = [[0, 2, 3], [0, 1, 4], [1, 2, 5], [3, 4, 5]];

/// Shape quality of one element: the minimum over the four corners of
/// `√2·6V / (ℓ_a·ℓ_b·ℓ_c)`, with `corner_volume6` the signed linear corner
/// volume times six and `lengths` the lengths of the six edges in
/// [`TET10_EDGES`] order. Regular tetrahedron → 1, degenerate → 0,
/// inverted < 0.
fn shape_quality(corner_volume6: f64, lengths: &[f64; 6]) -> f64 {
    CORNER_EDGES
        .iter()
        .map(|&edges| {
            let product = lengths[edges[0]] * lengths[edges[1]] * lengths[edges[2]];
            corner_volume6 * std::f64::consts::SQRT_2 / product
        })
        .fold(f64::INFINITY, f64::min)
}

/// Lengths of the six tetrahedron edges (corner-to-corner), in
/// [`TET10_EDGES`] order.
fn edge_lengths(mesh: &Mesh, e: usize) -> [f64; 6] {
    let tet = mesh.tets[e];
    TET10_EDGES.map(|[a, b, _]| {
        norm(sub(
            mesh.nodes[tet[b] as usize],
            mesh.nodes[tet[a] as usize],
        ))
    })
}

/// Shape quality of element `e` (see [`shape_quality`]).
fn element_shape_quality(mesh: &Mesh, e: usize) -> f64 {
    // `tet_corner_volume` already includes the factor 1/6, so multiply by 6.
    shape_quality(
        6.0 * mesh.tet_corner_volume(e as ElemIdx),
        &edge_lengths(mesh, e),
    )
}

/// det J of the isoparametric Tet10 map at a natural point, computed
/// directly so that inverted (det J ≤ 0) elements can be measured too —
/// [`fema_fem::tet10_point`] rejects them.
fn det_j(coords: &[Vec3; 10], xi: [f64; 3]) -> f64 {
    let dn_dxi = tet10::dn(xi);
    // J_ab = Σ_i x_{i,a} ∂N_i/∂ξ_b (row a = physical, column b = natural).
    let mut j = [[0.0; 3]; 3];
    for (i, &x) in coords.iter().enumerate() {
        for a in 0..3 {
            for b in 0..3 {
                j[a][b] += x[a] * dn_dxi[i][b];
            }
        }
    }
    j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
        - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])
}

/// Per-element metrics gathered by [`quality_report`].
#[derive(Debug, Clone, Copy)]
struct ElementMetrics {
    /// Normalized corner scaled Jacobian (see [`shape_quality`]).
    quality: f64,
    /// detJ_min / detJ_max over the sampled points; −1 when max det J ≤ 0.
    ratio: f64,
    /// Any sampled det J ≤ 0 (or non-finite).
    inverted: bool,
}

/// Shape quality, Jacobian ratio and inversion flag of element `e`.
///
/// `gauss` holds the 4 tet4 Gauss points; the Jacobian is additionally
/// sampled at the 10 node natural points [`NODE_NATURAL`].
fn element_metrics(mesh: &Mesh, e: usize, gauss: &[[f64; 3]]) -> ElementMetrics {
    let quality = element_shape_quality(mesh, e);

    let tet = mesh.tets[e];
    let coords: [Vec3; 10] = tet.map(|node| mesh.nodes[node as usize]);
    let mut det_min = f64::INFINITY;
    let mut det_max = f64::NEG_INFINITY;
    let mut finite = true;
    for xi in gauss.iter().chain(NODE_NATURAL.iter()) {
        let det = det_j(&coords, *xi);
        finite &= det.is_finite();
        det_min = det_min.min(det);
        det_max = det_max.max(det);
    }
    // max det J ≤ 0 means the element is inverted everywhere; a non-finite
    // Jacobian is treated the same way (contracts §8.3: ratio −1).
    let ratio = if !finite || det_max <= 0.0 {
        -1.0
    } else {
        det_min / det_max
    };
    // det_min ≤ 0 ⟺ some sampled det J ≤ 0 (NaN dets are caught by `finite`).
    let inverted = !finite || det_min <= 0.0;

    ElementMetrics {
        quality,
        ratio,
        inverted,
    }
}

/// Histogram bin of a quality value: ten equal bins over [0, 1]; values
/// below 0 (inverted elements) fall into bin 0, values above 1 into bin 9.
fn histogram_bin(quality: f64) -> usize {
    if quality <= 0.0 {
        0
    } else {
        ((quality * N_BINS as f64) as usize).min(N_BINS - 1)
    }
}

/// Normalized corner scaled Jacobian of every tetrahedron (contracts §8.3),
/// as an element field parallel to `mesh.tets`.
///
/// Regular tetrahedron → 1, degenerate → 0, inverted < 0. Elements are
/// processed in parallel with rayon.
pub fn element_quality(mesh: &Mesh) -> Vec<f64> {
    (0..mesh.tets.len())
        .into_par_iter()
        .map(|e| element_shape_quality(mesh, e))
        .collect()
}

/// Aggregated mesh quality report (contracts §8.3).
///
/// The Jacobian ratio of each element is evaluated at the 4 tet4 Gauss
/// points plus the 10 node natural points; elements are processed in
/// parallel with rayon. An empty mesh reports zero counts, zero
/// min/avg quality, zero Jacobian ratio and no warnings.
///
/// The poor-quality warning is emitted when any element has quality
/// < 0.1 and counts those elements (elements poor only by Jacobian ratio
/// are included in [`MeshQualityReport::n_poor`]); the inverted-elements
/// warning is emitted only when [`MeshQualityReport::n_inverted`] > 0.
/// Both are also logged via `tracing`.
pub fn quality_report(mesh: &Mesh) -> MeshQualityReport {
    let gauss = tet4().points;
    let metrics: Vec<ElementMetrics> = (0..mesh.tets.len())
        .into_par_iter()
        .map(|e| element_metrics(mesh, e, &gauss))
        .collect();

    let n_tets = metrics.len();
    let mut min_quality = f64::INFINITY;
    let mut min_ratio = f64::INFINITY;
    let mut quality_sum = 0.0;
    let mut histogram = [0usize; N_BINS];
    let mut n_poor = 0;
    let mut n_inverted = 0;
    let mut n_low_quality = 0;
    for m in &metrics {
        min_quality = min_quality.min(m.quality);
        min_ratio = min_ratio.min(m.ratio);
        quality_sum += m.quality;
        histogram[histogram_bin(m.quality)] += 1;
        if m.quality < POOR_QUALITY || m.ratio < POOR_RATIO {
            n_poor += 1;
        }
        if m.quality < POOR_QUALITY {
            n_low_quality += 1;
        }
        if m.inverted {
            n_inverted += 1;
        }
    }
    // No elements: report neutral zeros instead of an empty-set minimum.
    if n_tets == 0 {
        min_quality = 0.0;
        min_ratio = 0.0;
    }
    let avg_quality = if n_tets == 0 {
        0.0
    } else {
        quality_sum / n_tets as f64
    };

    // Up to MAX_WORST elements with the lowest quality, ascending (ties by
    // element index for determinism).
    let mut order: Vec<usize> = (0..n_tets).collect();
    order.sort_by(|&a, &b| {
        metrics[a]
            .quality
            .total_cmp(&metrics[b].quality)
            .then(a.cmp(&b))
    });
    order.truncate(MAX_WORST);
    let worst_elements: Vec<(ElemIdx, f64)> = order
        .iter()
        .map(|&e| (e as ElemIdx, metrics[e].quality))
        .collect();

    let mut warnings = Vec::new();
    if n_low_quality > 0 {
        warnings.push(format!(
            "{} elements have quality < 0.1 (worst {min_quality:.2} at element {})",
            n_low_quality, worst_elements[0].0,
        ));
    }
    if n_inverted > 0 {
        warnings.push(format!(
            "{n_inverted} inverted elements (negative Jacobian) — refine the mesh or disable curved high-order nodes"
        ));
    }
    for warning in &warnings {
        tracing::warn!("{warning}");
    }
    tracing::debug!(
        "mesh quality: n_tets {n_tets}, min {min_quality:.3}, avg {avg_quality:.3}, \
         jacobian ratio {min_ratio:.3}, poor {n_poor}, inverted {n_inverted}"
    );

    MeshQualityReport {
        n_nodes: mesh.n_nodes(),
        n_tets,
        n_boundary_tris: mesh.tris.len(),
        min_quality,
        avg_quality,
        min_jacobian_ratio: min_ratio,
        histogram,
        n_poor,
        n_inverted,
        worst_elements,
        warnings,
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use fema_core::mesh::Mesh;
    use fema_fem::tet10_point;

    /// Straight-mid Tet10 coordinates for four corners (contracts §2.1
    /// ordering: mids of edges (0,1),(1,2),(0,2),(0,3),(1,3),(2,3)).
    fn straight_tet(corners: [[f64; 3]; 4]) -> [Vec3; 10] {
        const MID_EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];

        let mut coords = [[0.0; 3]; 10];
        coords[..4].copy_from_slice(&corners);
        for (e, &[a, b]) in MID_EDGES.iter().enumerate() {
            for k in 0..3 {
                coords[e + 4][k] = 0.5 * (corners[a][k] + corners[b][k]);
            }
        }
        coords
    }

    /// A mesh whose tets are the given coordinate sets (10 nodes each,
    /// nodes numbered consecutively).
    fn mesh_with_tets(tets: &[[Vec3; 10]]) -> Mesh {
        let mut mesh = Mesh::default();
        let mut first = 0u32;
        for coords in tets {
            mesh.nodes.extend_from_slice(coords);
            mesh.tets.push(std::array::from_fn(|i| first + i as u32));
            first += 10;
        }
        mesh.tet_volume = vec![1; mesh.tets.len()];
        mesh
    }

    #[test]
    fn det_j_matches_published_tet10_point() {
        // Cross-check the private determinant against the published
        // isoparametric map (tolerance 1e-9: f64 summation round-off only).
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [0.0, 0.0, 4.0],
        ]);
        let rule = tet4();
        for xi in rule.points.iter().chain(NODE_NATURAL.iter()) {
            let expected = tet10_point(&coords, *xi).expect("valid element").det_j;
            assert_relative_eq!(det_j(&coords, *xi), expected, epsilon = 1.0e-9);
        }
    }

    #[test]
    fn regular_tet_has_perfect_quality() {
        // Edge length 1 regular tetrahedron with straight mids.
        let s3 = 3.0f64.sqrt();
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, s3 / 2.0, 0.0],
            [0.5, s3 / 6.0, (2.0f64 / 3.0).sqrt()],
        ]);
        let mesh = mesh_with_tets(&[coords]);

        // Every corner has three unit edges and 6V·√2 = 1, so q = 1; the
        // affine map has constant det J, so r = 1 (tolerance 1e-12: exact
        // corner geometry, only f64 round-off).
        assert_relative_eq!(element_quality(&mesh)[0], 1.0, epsilon = 1.0e-12);

        let report = quality_report(&mesh);
        assert_eq!(report.n_nodes, 10);
        assert_eq!(report.n_tets, 1);
        assert_eq!(report.n_boundary_tris, 0);
        assert_relative_eq!(report.min_quality, 1.0, epsilon = 1.0e-12);
        assert_relative_eq!(report.avg_quality, 1.0, epsilon = 1.0e-12);
        assert_relative_eq!(report.min_jacobian_ratio, 1.0, epsilon = 1.0e-12);
        assert_eq!(report.histogram, [0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
        assert_eq!(report.n_poor, 0);
        assert_eq!(report.n_inverted, 0);
        assert_eq!(report.worst_elements.len(), 1);
        assert_relative_eq!(report.worst_elements[0].1, 1.0, epsilon = 1.0e-12);
        assert!(report.warnings.is_empty());
    }

    #[test]
    fn reference_right_tet_quality_is_one_over_sqrt_two() {
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let mesh = mesh_with_tets(&[coords]);

        // Corner 0 sees three unit edges (q = √2); the other corners each
        // see edges 1, √2, √2 (q = √2/2 = 1/√2), which is the minimum.
        let expected = 1.0 / 2.0f64.sqrt();
        assert_relative_eq!(element_quality(&mesh)[0], expected, epsilon = 1.0e-12);

        let report = quality_report(&mesh);
        assert_relative_eq!(report.min_quality, expected, epsilon = 1.0e-12);
        // Straight mids → affine map → constant det J → ratio 1.
        assert_relative_eq!(report.min_jacobian_ratio, 1.0, epsilon = 1.0e-12);
        // 1/√2 ≈ 0.7071 falls into bin 7 ([0.7, 0.8)).
        assert_eq!(report.histogram[7], 1);
        assert_eq!(report.n_poor, 0);
        assert!(report.warnings.is_empty());
    }

    #[test]
    fn sliver_is_counted_as_poor() {
        // 4th corner lifted by 1e-4 over the base plane: a flat sliver.
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0e-4],
        ]);
        let mesh = mesh_with_tets(&[coords]);

        let quality = element_quality(&mesh)[0];
        assert!(quality < 0.01, "sliver quality {quality} should be < 0.01");

        let report = quality_report(&mesh);
        assert_eq!(report.n_poor, 1);
        // Positive orientation and straight mids: not inverted, but the
        // quality lands in the lowest histogram bin.
        assert_eq!(report.n_inverted, 0);
        assert_eq!(report.histogram[0], 1);
        assert_eq!(
            report.warnings,
            vec![format!(
                "1 elements have quality < 0.1 (worst {quality:.2} at element 0)"
            )]
        );
    }

    #[test]
    fn far_displaced_mid_node_inverts_the_element() {
        // Mid node 4 (edge 0–1) pushed far across the element: det J =
        // 1 + 4d·(L0 − L1) with d = −1.5, so det J = −5 at node 0 and +7 at
        // node 1 → ratio −5/7, inverted, and n_poor = 1 (ratio < 0.2).
        let mut coords = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        coords[4] = [-1.0, 0.0, 0.0];
        let mesh = mesh_with_tets(&[coords]);

        let report = quality_report(&mesh);
        assert_eq!(report.n_inverted, 1);
        assert_eq!(report.n_poor, 1);
        assert_relative_eq!(report.min_jacobian_ratio, -5.0 / 7.0, epsilon = 1.0e-12);
        // The corner geometry (volume and edge lengths) is unchanged, so the
        // shape quality is still the right-tet value 1/√2.
        assert_relative_eq!(report.min_quality, 1.0 / 2.0f64.sqrt(), epsilon = 1.0e-12);
        assert_eq!(
            report.warnings,
            vec![
                "1 inverted elements (negative Jacobian) — refine the mesh or disable curved high-order nodes"
            ]
        );
    }

    #[test]
    fn flipped_tet_is_inverted_with_negative_quality() {
        // Corners 1 and 2 swapped: negative corner volume and det J < 0 at
        // every sample point → ratio −1.
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let mesh = mesh_with_tets(&[coords]);

        assert!(element_quality(&mesh)[0] < 0.0);
        let report = quality_report(&mesh);
        assert_relative_eq!(report.min_jacobian_ratio, -1.0, epsilon = 1.0e-12);
        assert_eq!(report.n_inverted, 1);
        assert_eq!(report.n_poor, 1);
        assert_eq!(report.histogram[0], 1);
        assert!(report.warnings[0].contains("quality < 0.1"));
        assert_eq!(
            report.warnings[1],
            "1 inverted elements (negative Jacobian) — refine the mesh or disable curved high-order nodes"
        );
    }

    #[test]
    fn two_element_report_sorts_worst_elements() {
        let s3 = 3.0f64.sqrt();
        let regular = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, s3 / 2.0, 0.0],
            [0.5, s3 / 6.0, (2.0f64 / 3.0).sqrt()],
        ]);
        let sliver = straight_tet([
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0e-4],
        ]);
        let mesh = mesh_with_tets(&[regular, sliver]);

        let qualities = element_quality(&mesh);
        assert_eq!(qualities.len(), 2);
        assert_relative_eq!(qualities[0], 1.0, epsilon = 1.0e-12);
        assert!(qualities[1] < 0.01);

        let report = quality_report(&mesh);
        assert_eq!(report.n_nodes, 20);
        assert_eq!(report.n_tets, 2);
        // Worst first: the sliver (element 1), then the regular tet.
        assert_eq!(report.worst_elements[0].0, 1);
        assert_eq!(report.worst_elements[1].0, 0);
        assert_relative_eq!(
            report.avg_quality,
            (qualities[0] + qualities[1]) / 2.0,
            epsilon = 1.0e-12
        );
        assert_relative_eq!(report.min_quality, qualities[1], epsilon = 1.0e-12);
        assert_eq!(report.histogram[0], 1);
        assert_eq!(report.histogram[9], 1);
        assert_eq!(report.n_poor, 1);
        assert_eq!(report.n_inverted, 0);
    }

    #[test]
    fn empty_mesh_reports_neutral_zeros() {
        let mesh = Mesh::default();

        assert!(element_quality(&mesh).is_empty());
        let report = quality_report(&mesh);
        assert_eq!(report.n_nodes, 0);
        assert_eq!(report.n_tets, 0);
        assert_eq!(report.n_boundary_tris, 0);
        assert_eq!(report.min_quality, 0.0);
        assert_eq!(report.avg_quality, 0.0);
        assert_eq!(report.min_jacobian_ratio, 0.0);
        assert_eq!(report.histogram, [0; 10]);
        assert_eq!(report.n_poor, 0);
        assert_eq!(report.n_inverted, 0);
        assert!(report.worst_elements.is_empty());
        assert!(report.warnings.is_empty());
    }
}
