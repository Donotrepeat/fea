//! CPU face picking — task M4-05 (decision D16: picking is a **CPU BVH ray
//! cast**, not a GPU id buffer).
//!
//! [`FacePicker`] is built once from the [`SceneData`] the renderer displays
//! (per-triangle flat layout + `face_ranges`) and answers *which CAD face is
//! under a ray*:
//!
//! * the ray comes from [`Camera::ray_through`](crate::camera::Camera::ray_through)
//!   (mouse position → world ray),
//! * the ray is intersected against the scene triangles with Möller–Trumbore
//!   (both-sided, no backface culling for picking; the determinant/boundary
//!   epsilons are scaled to the scene size so small models stay robust),
//! * the triangles are organized in a bounding-volume hierarchy (AABBs,
//!   median split on triangle-centroid coordinates, leaf size 8) so a pick
//!   over a 200k-triangle skin stays well under the 5 ms budget.
//!
//! # Interface resolution (task notes)
//!
//! The task text mentions both `pick(point)` and `pick(ray)`; the *Interface*
//! section wins: [`FacePicker::pick`] / [`FacePicker::nearest`] are
//! **ray-based**, and [`FacePicker::pick_at_screen`] is the thin convenience
//! that builds the ray from a screen point via `Camera::ray_through`.
//!
//! # Clip planes (M4-08 coordination)
//!
//! Every query takes an optional [`ClipPlane`] (built from a
//! [`SectionPlane`](crate::state::SectionPlane) via
//! [`ClipPlane::from_section`]); triangles entirely on the plane's negative
//! side are ignored, so a hover through a section cut only reaches visible
//! faces.
//!
//! # Hover (renderer coordination, M4-03)
//!
//! Picking only *reports* the hovered face; the visual highlight is an
//! overlay pass in the renderer (`render::hover_overlay`, additively
//! extending M4-03), so a hover change neither rebuilds nor re-uploads the
//! scene — see `app.rs` for the wiring and the M4-04 hover-policy refactor.

use fema_core::ids::EntityTag;
use glam::{Vec2, Vec3};

use crate::camera::Camera;
use crate::render::SceneData;
use crate::state::{SectionPlane, Selection};

/// Maximum number of triangles in a BVH leaf.
const LEAF_SIZE: u32 = 8;

/// Relative epsilon scale for the ray-triangle determinant and the minimum
/// hit distance, applied to the scene's bounding-sphere-scale (diagonal).
/// Chosen small enough to keep grazing hits while still catching
/// degenerate/parallel cases.
const EPSILON_SCALE: f32 = 1.0e-9;

/// Click / shift-click selection policy (task M4-05): a plain click
/// **replaces** the selection with the clicked face, a shift-click **toggles**
/// the clicked face, a plain click on empty space clears the selection and a
/// shift-click on empty space keeps it. Ctrl-drag box-select is out of scope
/// in v1 (noted in the task).
pub fn apply_click(selection: &mut Selection, face: Option<EntityTag>, shift: bool) {
    match (face, shift) {
        (None, true) => {}
        (None, false) => selection.faces.clear(),
        (Some(face), false) => {
            selection.faces.clear();
            selection.faces.insert(face);
        }
        (Some(face), true) => {
            if !selection.faces.remove(&face) {
                selection.faces.insert(face);
            }
        }
    }
}

/// A clip plane for picking (M4-08 coordination): triangles lying entirely on
/// the plane's **negative** side are ignored, matching `SectionPlane`'s
/// "faces are clipped on its negative side" convention.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClipPlane {
    /// A point on the plane, in model units.
    pub origin: Vec3,
    /// Unit plane normal; the kept side is where `dot(p − origin, normal) ≥ 0`.
    pub normal: Vec3,
}

impl ClipPlane {
    /// Creates a clip plane, normalizing `normal`. `None` for a zero or
    /// non-finite normal.
    #[must_use]
    pub fn new(origin: Vec3, normal: Vec3) -> Option<Self> {
        if !normal.is_finite() || normal.length_squared() <= 0.0 {
            return None;
        }
        Some(Self {
            origin,
            normal: normal.normalize(),
        })
    }

    /// Builds the picking clip plane from a viewport
    /// [`SectionPlane`](crate::state::SectionPlane): `None` when the section
    /// is disabled or degenerate (so the picker sees the unclipped scene).
    #[must_use]
    pub fn from_section(section: &SectionPlane) -> Option<Self> {
        if !section.enabled {
            return None;
        }
        let origin = glam::vec3(
            section.origin[0] as f32,
            section.origin[1] as f32,
            section.origin[2] as f32,
        );
        let normal = glam::vec3(
            section.normal[0] as f32,
            section.normal[1] as f32,
            section.normal[2] as f32,
        );
        Self::new(origin, normal)
    }
}

/// One picking hit. The task's `(EntityTag, f32, Vec3)` tuple form plus the
/// scene triangle index (additive; lets callers verify the hit against
/// `SceneData::face_ranges` and lets tests check the hover round trip).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PickHit {
    /// CAD face id (`EntityTag`) of the hit triangle.
    pub face: EntityTag,
    /// Ray parameter of the hit (`point = origin + t · dir`).
    pub t: f32,
    /// Hit point in world/model coordinates.
    pub point: Vec3,
    /// Index of the hit triangle in the scene's flat triangle list.
    pub triangle: u32,
}

impl PickHit {
    /// The task's tuple form `(face, t, hit point)`.
    #[must_use]
    pub fn tuple(self) -> (EntityTag, f32, Vec3) {
        (self.face, self.t, self.point)
    }
}

/// Per-triangle picking data (corner positions, tight AABBs, centroids and
/// the CAD face tag of each triangle). `face == 0` marks an unmappable
/// triangle (no `face_ranges` entry) — such triangles are not pickable.
#[derive(Debug, Default)]
struct Triangles {
    corners: Vec<[Vec3; 3]>,
    min: Vec<[f32; 3]>,
    max: Vec<[f32; 3]>,
    centroid: Vec<Vec3>,
    face: Vec<EntityTag>,
    /// Scene triangle index (into the scene's flat triangle list) each
    /// picker triangle was built from — `PickHit::triangle` reports it so
    /// callers can verify hits against `SceneData::face_ranges`.
    scene_tri: Vec<u32>,
}

/// One BVH node. Internal nodes store their two child indices (`count == 0`),
/// leaves store the first triangle index and a positive count (`b == 0`).
#[derive(Debug, Clone, Copy)]
struct Node {
    min: [f32; 3],
    max: [f32; 3],
    a: u32,
    b: u32,
    count: u32,
}

/// CPU face picker over a [`SceneData`]: a BVH (AABB, median split on
/// triangle centroids, leaf size 8) over the scene's triangles plus the
/// per-triangle face map built from `SceneData::face_ranges`.
///
/// Built once per scene ([`FacePicker::new`]); rebuilt by the app only when
/// the scene rebuilds (`scene_version` bump), never on hover changes.
pub struct FacePicker {
    tris: Triangles,
    nodes: Vec<Node>,
    root: Option<u32>,
    /// Scene-size-scaled epsilon for the ray-triangle tests.
    epsilon: f32,
}

impl FacePicker {
    /// Builds the picker over `scene`. Triangles without a `face_ranges`
    /// entry and triangles with malformed indices or non-finite positions
    /// are not pickable (skipped, never panic).
    #[must_use]
    pub fn new(scene: &SceneData) -> Self {
        let n_scene_tris = scene.indices.len() / 3;

        // Reverse face map: scene triangle index → face tag (0 = unmapped).
        let mut face_of_scene_tri = vec![0_u32; n_scene_tris];
        for (&face, tris) in &scene.face_ranges {
            for &t in tris {
                let index = t as usize;
                if index < n_scene_tris {
                    face_of_scene_tri[index] = face;
                }
            }
        }

        let mut tris = Triangles::default();
        for (k, corners) in scene.indices.as_chunks::<3>().0.iter().enumerate() {
            if face_of_scene_tri[k] == 0 {
                continue; // no face_ranges entry: not pickable
            }
            let pt = |i: usize| {
                scene
                    .positions
                    .get(corners[i] as usize)
                    .copied()
                    .map(Vec3::from)
            };
            let (Some(a), Some(b), Some(c)) = (pt(0), pt(1), pt(2)) else {
                continue; // malformed index: skip instead of panicking
            };
            if !a.is_finite() || !b.is_finite() || !c.is_finite() {
                continue;
            }
            let min = [
                a.x.min(b.x).min(c.x),
                a.y.min(b.y).min(c.y),
                a.z.min(b.z).min(c.z),
            ];
            let max = [
                a.x.max(b.x).max(c.x),
                a.y.max(b.y).max(c.y),
                a.z.max(b.z).max(c.z),
            ];
            tris.corners.push([a, b, c]);
            tris.min.push(min);
            tris.max.push(max);
            tris.centroid.push((a + b + c) / 3.0);
            tris.face.push(face_of_scene_tri[k]);
            tris.scene_tri.push(k as u32);
        }

        let n = tris.corners.len();
        let mut this = Self {
            tris,
            nodes: Vec::new(),
            root: None,
            epsilon: Self::epsilon_of(&scene.bounds),
        };
        if n > 0 {
            let mut order: Vec<u32> = (0..n as u32).collect();
            let mut nodes = Vec::new();
            build_bvh(&this.tris, &mut order, 0, &mut nodes);
            // Permute the triangle data into the final BVH order, so leaf
            // ranges (`a..a+count`) index the permuted arrays directly.
            this.tris = permute_triangles(&this.tris, &order);
            this.nodes = nodes;
            this.root = Some(0);
        }
        this
    }

    /// Scene-size epsilon: `EPSILON_SCALE ×` the bounds diagonal, so tiny and
    /// huge models get proportionally robust ray tests. The bounds are the
    /// renderer's `SceneData::bounds` (f64); an empty/invalid bounds pair
    /// falls back to a tiny positive epsilon.
    fn epsilon_of(bounds: &fema_core::math::Aabb) -> f32 {
        let size = [
            (bounds.max[0] - bounds.min[0]) as f32,
            (bounds.max[1] - bounds.min[1]) as f32,
            (bounds.max[2] - bounds.min[2]) as f32,
        ];
        let diagonal = size.iter().map(|s| s * s).sum::<f32>().sqrt();
        (EPSILON_SCALE * diagonal).max(1.0e-30)
    }

    /// Whether the picker has no pickable triangles (e.g. an empty scene).
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.root.is_none()
    }

    /// Picks the closest face hit by `ray` (an `(origin, direction)` pair
    /// from `Camera::ray_through`), ignoring triangles behind the optional
    /// `clip` plane. Returns `(face, t, hit point)` per the task interface.
    #[must_use]
    pub fn pick(
        &self,
        ray: (Vec3, Vec3),
        clip: Option<ClipPlane>,
    ) -> Option<(EntityTag, f32, Vec3)> {
        self.cast(ray, f32::INFINITY, clip).map(PickHit::tuple)
    }

    /// Like [`FacePicker::pick`], but only accepts hits with `t <= max_t`
    /// (for later tasks that constrain picking to a range).
    #[must_use]
    pub fn nearest(
        &self,
        ray: (Vec3, Vec3),
        max_t: f32,
        clip: Option<ClipPlane>,
    ) -> Option<(EntityTag, f32, Vec3)> {
        self.cast(ray, max_t, clip).map(PickHit::tuple)
    }

    /// Like [`FacePicker::pick`], but returns the full [`PickHit`]
    /// (including the scene triangle index).
    #[must_use]
    pub fn pick_hit(&self, ray: (Vec3, Vec3), clip: Option<ClipPlane>) -> Option<PickHit> {
        self.cast(ray, f32::INFINITY, clip)
    }

    /// Convenience: builds the ray through a *screen point* (pixels from the
    /// viewport's top-left corner, same units as `viewport`) with
    /// [`Camera::ray_through`] and picks. This resolves the task's
    /// `pick(point)` wording onto the ray-based interface.
    #[must_use]
    pub fn pick_at_screen(
        &self,
        screen: Vec2,
        viewport: Vec2,
        camera: &Camera,
        clip: Option<ClipPlane>,
    ) -> Option<(EntityTag, f32, Vec3)> {
        let ray = camera.ray_through(screen, viewport);
        self.pick(ray, clip)
    }

    /// The BVH traversal: depth-first with a stack, pruning nodes whose
    /// closest possible hit is farther than the best hit found so far (and
    /// beyond `max_t`). Both-sided Möller–Trumbore in the leaves.
    fn cast(&self, ray: (Vec3, Vec3), max_t: f32, clip: Option<ClipPlane>) -> Option<PickHit> {
        let (origin, dir) = ray;
        if !origin.is_finite() || !dir.is_finite() || dir.length_squared() <= 0.0 {
            return None; // degenerate ray (e.g. eye on target with zero dir)
        }
        let root = self.root.as_ref().copied()?;
        let mut best: Option<(f32, u32)> = None;
        let mut stack = vec![root];
        while let Some(index) = stack.pop() {
            let Some(node) = self.nodes.get(index as usize) else {
                continue; // corrupted node index: ignore instead of panicking
            };
            let Some((tmin, tmax)) = slab(&node.min, &node.max, origin, dir) else {
                continue;
            };
            let entry = tmin.max(0.0);
            if tmax < entry {
                continue; // the box is entirely behind the ray origin
            }
            let limit = best.map_or(max_t, |(t, _)| t.min(max_t));
            if entry > limit {
                continue;
            }
            if node.count > 0 {
                self.scan_leaf(node, origin, dir, clip, max_t, &mut best);
            } else {
                stack.push(node.a);
                stack.push(node.b);
            }
        }
        best.map(|(t, k)| {
            let index = k as usize;
            PickHit {
                face: self.tris.face[index],
                t,
                point: origin + t * dir,
                triangle: self.tris.scene_tri[index],
            }
        })
    }

    /// Intersects the ray with every triangle of a leaf, updating `best`.
    fn scan_leaf(
        &self,
        node: &Node,
        origin: Vec3,
        dir: Vec3,
        clip: Option<ClipPlane>,
        max_t: f32,
        best: &mut Option<(f32, u32)>,
    ) {
        for k in node.a..node.a + node.count {
            let index = k as usize;
            let tag = self.tris.face[index];
            if tag == 0 {
                continue; // unmapped triangle: not pickable
            }
            if let Some(plane) = clip
                && self.tris.corners[index]
                    .iter()
                    .all(|p| (*p - plane.origin).dot(plane.normal) < 0.0)
            {
                continue; // entirely behind the section plane
            }
            let Some(t) = ray_triangle(origin, dir, self.tris.corners[index], self.epsilon) else {
                continue;
            };
            // Compare against the *current* best (not the leaf-entry limit):
            // a leaf holds several triangles, and an already-improved best
            // must not be overwritten by a worse (but still improving) hit.
            // Ties (t == best) keep the first hit found.
            let better = match *best {
                None => t <= max_t,
                Some((best_t, _)) => t < best_t,
            };
            if better {
                *best = Some((t, k));
            }
        }
    }
}

/// Ray–AABB slab test; `None` when the ray misses the box. Returns the entry
/// and exit parameters (the entry may be negative when the origin is inside).
fn slab(min: &[f32; 3], max: &[f32; 3], origin: Vec3, dir: Vec3) -> Option<(f32, f32)> {
    let mut tmin = f32::NEG_INFINITY;
    let mut tmax = f32::INFINITY;
    for axis in 0..3 {
        let d = dir[axis];
        let o = origin[axis];
        if d.abs() < f32::EPSILON {
            // Parallel to the slab pair: must lie within it.
            if o < min[axis] || o > max[axis] {
                return None;
            }
        } else {
            let (mut t1, mut t2) = ((min[axis] - o) / d, (max[axis] - o) / d);
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
    }
    Some((tmin, tmax))
}

/// Möller–Trumbore ray–triangle intersection, **both-sided** (no backface
/// culling for picking). `epsilon` scales with the scene size; the
/// barycentric bounds get a small relative slack so hits exactly on shared
/// edges stay robust for fine meshes.
fn ray_triangle(origin: Vec3, dir: Vec3, corners: [Vec3; 3], epsilon: f32) -> Option<f32> {
    let [a, b, c] = corners;
    let e1 = b - a;
    let e2 = c - a;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if !det.is_finite() || det.abs() < epsilon {
        return None; // ray parallel to the plane, or degenerate triangle
    }
    let inv_det = 1.0 / det;
    let svec = origin - a;
    let u = svec.dot(pvec) * inv_det;
    let qvec = svec.cross(e1);
    let v = dir.dot(qvec) * inv_det;
    // Relative boundary slack: the round-off of the dimensionless u/v grows
    // like f32::EPSILON · |s| / edge length, so scale the tolerance the same
    // way (16× safety factor) instead of using a fixed absolute epsilon.
    let edge = e1.length().min(e2.length());
    let slack = if edge > 0.0 {
        16.0 * f32::EPSILON * svec.length() / edge
    } else {
        f32::INFINITY
    };
    if u < -slack || v < -slack || u + v > 1.0 + slack {
        return None;
    }
    let t = e2.dot(qvec) * inv_det;
    if t <= epsilon {
        return None; // behind (or on) the ray origin
    }
    Some(t)
}

/// Builds the BVH over `order` (the triangle indices), pushing nodes into
/// `nodes` and returning the root index. `offset` is the absolute start
/// position of the `order` slice within the caller's full order array, so a
/// leaf can store the position its triangles occupy in the final order.
/// Median split: the triangle range is split at the count midpoint along the
/// widest AABB axis using `select_nth_unstable_by` (partial sort, no full
/// sort cost).
fn build_bvh(tris: &Triangles, order: &mut [u32], offset: usize, nodes: &mut Vec<Node>) -> u32 {
    // Node AABB = union of the contained triangles' AABBs.
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for &t in order.iter() {
        for axis in 0..3 {
            min[axis] = min[axis].min(tris.min[t as usize][axis]);
            max[axis] = max[axis].max(tris.max[t as usize][axis]);
        }
    }
    let index = nodes.len();
    nodes.push(Node {
        min,
        max,
        a: 0,
        b: 0,
        count: 0,
    });

    if order.len() as u32 <= LEAF_SIZE {
        *nodes
            .get_mut(index)
            .expect("the placeholder was just pushed") = Node {
            min,
            max,
            // Start *position* within the order array (the caller permutes
            // the triangle data into order afterwards).
            a: offset as u32,
            b: 0,
            count: order.len() as u32,
        };
        return index as u32;
    }

    let axis = (0..3)
        .max_by(|&x, &y| (max[x] - min[x]).total_cmp(&(max[y] - min[y])))
        .unwrap_or(0);
    let mid = order.len() / 2;
    order.select_nth_unstable_by(mid, |&x, &y| {
        tris.centroid[x as usize][axis].total_cmp(&tris.centroid[y as usize][axis])
    });
    let left = build_bvh(tris, &mut order[..mid], offset, nodes);
    let right = build_bvh(tris, &mut order[mid..], offset + mid, nodes);
    *nodes
        .get_mut(index)
        .expect("the placeholder was just pushed") = Node {
        min,
        max,
        a: left,
        b: right,
        count: 0,
    };
    index as u32
}

/// Reorders the triangle data into the final BVH order, so leaf ranges
/// (`node.a..node.a + node.count`) index the permuted arrays directly.
fn permute_triangles(tris: &Triangles, order: &[u32]) -> Triangles {
    Triangles {
        corners: order.iter().map(|&k| tris.corners[k as usize]).collect(),
        min: order.iter().map(|&k| tris.min[k as usize]).collect(),
        max: order.iter().map(|&k| tris.max[k as usize]).collect(),
        centroid: order.iter().map(|&k| tris.centroid[k as usize]).collect(),
        face: order.iter().map(|&k| tris.face[k as usize]).collect(),
        scene_tri: order.iter().map(|&k| tris.scene_tri[k as usize]).collect(),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};

    use approx::assert_relative_eq;
    use fema_testkit::box_mesh::{self, BoxMeshSpec, face};

    use super::*;
    use crate::scene::build_scene;

    /// The unit box [0,1]³ as a scene (skin triangles, per-face tags).
    fn unit_box_scene(divisions: [usize; 3]) -> SceneData {
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        });
        build_scene(Some(&mesh), None, &Selection::default(), &BTreeMap::new())
    }

    /// Deterministic pseudo-random f32 in 0..1 (xorshift64*, top 24 bits).
    struct Rng(u64);

    impl Rng {
        fn next_f32(&mut self) -> f32 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            (((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) & 0xFF_FFFF) as f32)
                / (1_u32 << 24) as f32
        }

        fn next_range(&mut self, lo: f32, hi: f32) -> f32 {
            lo + (hi - lo) * self.next_f32()
        }
    }

    /// Brute-force reference scan over all triangles, same per-triangle test
    /// as the BVH leaf scan (used to validate the BVH).
    fn brute_force(
        picker: &FacePicker,
        ray: (Vec3, Vec3),
        clip: Option<ClipPlane>,
    ) -> Option<PickHit> {
        let (origin, dir) = ray;
        let mut best: Option<(f32, u32)> = None;
        for k in 0..picker.tris.corners.len() {
            let tag = picker.tris.face[k];
            if tag == 0 {
                continue;
            }
            if let Some(plane) = clip
                && picker.tris.corners[k]
                    .iter()
                    .all(|p| (*p - plane.origin).dot(plane.normal) < 0.0)
            {
                continue;
            }
            let Some(t) = ray_triangle(origin, dir, picker.tris.corners[k], picker.epsilon) else {
                continue;
            };
            let limit = best.map_or(f32::INFINITY, |(bt, _)| bt);
            if t < limit {
                best = Some((t, k as u32));
            }
        }
        best.map(|(t, k)| {
            let index = k as usize;
            PickHit {
                face: picker.tris.face[index],
                t,
                point: origin + t * dir,
                triangle: picker.tris.scene_tri[index],
            }
        })
    }

    #[test]
    fn ray_through_the_center_hits_the_plus_z_face() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        let (f, t, point) = picker
            .pick((Vec3::new(0.5, 0.5, 5.0), Vec3::NEG_Z), None)
            .expect("the +z face must be hit");
        assert_eq!(f, face::ZMAX);
        assert_relative_eq!(t, 4.0, epsilon = 1.0e-6); // 5 → 1 along −z
        assert_relative_eq!(point.x, 0.5, epsilon = 1.0e-6);
        assert_relative_eq!(point.y, 0.5, epsilon = 1.0e-6);
        assert_relative_eq!(point.z, 1.0, epsilon = 1.0e-6);
    }

    #[test]
    fn ray_from_behind_hits_the_minus_z_face() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        let (f, t, point) = picker
            .pick((Vec3::new(0.5, 0.5, -5.0), Vec3::Z), None)
            .expect("the −z face must be hit from behind");
        assert_eq!(f, face::ZMIN);
        assert_relative_eq!(t, 5.0, epsilon = 1.0e-6); // −5 → 0 along +z
        assert_relative_eq!(point.z, 0.0, epsilon = 1.0e-6);
    }

    #[test]
    fn ray_missing_the_box_returns_none() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        // Parallel to the yz plane at x = −5, pointing down: misses.
        assert_eq!(
            picker.pick((Vec3::new(-5.0, 0.5, 0.5), Vec3::NEG_Z), None),
            None
        );
        // Directed at the box but stopping short (`nearest` with max_t).
        assert_eq!(
            picker.nearest((Vec3::new(0.5, 0.5, 5.0), Vec3::NEG_Z), 3.0, None),
            None,
            "the hit at t = 4 is beyond max_t = 3"
        );
        assert!(
            picker
                .nearest((Vec3::new(0.5, 0.5, 5.0), Vec3::NEG_Z), 4.1, None)
                .is_some()
        );
        // Degenerate ray.
        assert_eq!(picker.pick((Vec3::ZERO, Vec3::ZERO), None), None);
        // Empty scene.
        assert!(FacePicker::new(&SceneData::empty()).is_empty());
        assert_eq!(
            FacePicker::new(&SceneData::empty())
                .pick((Vec3::new(0.5, 0.5, 5.0), Vec3::NEG_Z), None),
            None
        );
    }

    #[test]
    fn a_45_degree_ray_hits_the_expected_face() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        // 45° in the xz plane, aimed at an interior point of the x-max face.
        let target = Vec3::new(1.0, 0.5, 0.25);
        let dir = Vec3::new(-1.0, 0.0, -1.0).normalize();
        let origin = target - 3.0 * dir;
        let (f, t, point) = picker.pick((origin, dir), None).expect("hit");
        assert_eq!(f, face::XMAX, "45° ray must hit the x-max face");
        assert_relative_eq!(t, 3.0, epsilon = 1.0e-6);
        assert_relative_eq!(point.x, target.x, epsilon = 1.0e-5);
        assert_relative_eq!(point.y, target.y, epsilon = 1.0e-5);
        assert_relative_eq!(point.z, target.z, epsilon = 1.0e-5);
    }

    /// The hover id round-trips through the face-range map: a pick returns a
    /// face whose `face_ranges` entry contains the hit triangle.
    #[test]
    fn hover_id_round_trips_through_the_face_range_map() {
        let scene = unit_box_scene([2, 2, 2]);
        let picker = FacePicker::new(&scene);
        let normals: [(EntityTag, Vec3); 6] = [
            (face::XMIN, Vec3::NEG_X),
            (face::XMAX, Vec3::X),
            (face::YMIN, Vec3::NEG_Y),
            (face::YMAX, Vec3::Y),
            (face::ZMIN, Vec3::NEG_Z),
            (face::ZMAX, Vec3::Z),
        ];
        for (tag, normal) in normals {
            // Face centroid of the unit box + 2 units outward, looking in.
            let origin = Vec3::new(0.5, 0.5, 0.5) + 1.5 * normal;
            let hit = picker.pick_hit((origin, -normal), None).expect("hit");
            assert_eq!(hit.face, tag, "face {tag} must be picked head-on");
            let tris = scene
                .face_ranges
                .get(&hit.face)
                .unwrap_or_else(|| panic!("face {} missing from face_ranges", hit.face));
            assert!(
                tris.contains(&hit.triangle),
                "the hit triangle {} must belong to face {}'s range {tris:?}",
                hit.triangle,
                hit.face
            );
        }
    }

    /// BVH correctness: brute force over 1000 random rays vs BVH pick — the
    /// same triangle in ≥ 99% of rays, distance always within 1e-6.
    #[test]
    fn bvh_matches_brute_force_on_random_rays() {
        let scene = unit_box_scene([4, 4, 4]); // 384 skin triangles
        let picker = FacePicker::new(&scene);
        let mut rng = Rng(0x5EED_1234_ABCD_0001);
        let mut same_triangle = 0_usize;
        let mut both_hit = 0_usize;
        let rays = 1000_usize;
        for _ in 0..rays {
            let origin = Vec3::new(
                rng.next_range(-1.5, 2.5),
                rng.next_range(-1.5, 2.5),
                rng.next_range(-1.5, 2.5),
            ) + Vec3::new(0.5, 0.5, 0.5) * 4.0;
            // Aim at a random point in/near the box.
            let target = Vec3::new(
                rng.next_range(-0.2, 1.2),
                rng.next_range(-0.2, 1.2),
                rng.next_range(-0.2, 1.2),
            );
            let dir = (target - origin).normalize_or_zero();
            if dir.length_squared() <= 0.0 {
                continue;
            }
            let bvh = picker.pick_hit((origin, dir), None);
            let brute = brute_force(&picker, (origin, dir), None);
            assert_eq!(bvh.is_some(), brute.is_some(), "hit/miss must agree");
            if let (Some(b), Some(r)) = (bvh, brute) {
                both_hit += 1;
                assert!(
                    (b.t - r.t).abs() <= 1.0e-6,
                    "distance must agree within 1e-6: bvh {} vs brute {}",
                    b.t,
                    r.t
                );
                if b.triangle == r.triangle {
                    same_triangle += 1;
                }
            }
        }
        assert!(
            both_hit > rays / 2,
            "most rays must hit the box, got {both_hit}/{rays}"
        );
        let ratio = same_triangle as f32 / both_hit as f32;
        assert!(
            ratio >= 0.99,
            "same triangle in {same_triangle}/{both_hit} hits (ratio {ratio})"
        );
    }

    /// Clip plane: triangles entirely behind the plane are not pickable.
    #[test]
    fn clip_plane_hides_triangles_behind_it() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        let plane = ClipPlane::new(Vec3::new(0.0, 0.0, 0.5), Vec3::Z).expect("valid plane");

        // From above, the +z face is in front of the plane: still picked.
        let (f, _, _) = picker
            .pick((Vec3::new(0.5, 0.5, 5.0), Vec3::NEG_Z), Some(plane))
            .expect("kept side stays pickable");
        assert_eq!(f, face::ZMAX);

        // From below, the −z face lies entirely behind the plane: clipped.
        // The clipped ray can still reach *kept* faces from inside (both-
        // sided picking, no occlusion query), so the assertion is on the
        // hidden face disappearing:
        assert_eq!(
            picker.nearest((Vec3::new(0.5, 0.5, -5.0), Vec3::Z), 5.5, Some(plane)),
            None,
            "the −z face hit at t = 5 must be clipped away"
        );
        let (f, _, _) = picker
            .pick((Vec3::new(0.5, 0.5, -5.0), Vec3::Z), Some(plane))
            .expect("the ray still reaches a kept face through the cut");
        assert_ne!(f, face::ZMIN, "the −z face itself must be hidden");
    }

    /// `pick_at_screen` routes a screen point through `Camera::ray_through`.
    #[test]
    fn pick_at_screen_picks_through_the_camera() {
        let scene = unit_box_scene([1, 1, 1]);
        let picker = FacePicker::new(&scene);
        let camera = Camera {
            target: Vec3::new(0.5, 0.5, 0.5),
            distance: 3.0,
            ..Camera::default()
        };
        let viewport = Vec2::new(800.0, 600.0);
        let (f, _, _) = picker
            .pick_at_screen(0.5 * viewport, viewport, &camera, None)
            .expect("the center ray must hit the box");
        assert!(
            [1, 2, 3, 4, 5, 6].contains(&f),
            "the hit must be one of the box faces, got {f}"
        );
    }

    /// Click policy: plain click replaces, shift-click toggles, empty-space
    /// clicks clear (plain) or keep (shift).
    #[test]
    fn apply_click_replaces_toggles_and_clears() {
        let mut selection = Selection::default();

        // Plain click selects exactly one face.
        apply_click(&mut selection, Some(3), false);
        assert_eq!(selection.faces, BTreeSet::from([3]));
        apply_click(&mut selection, Some(5), false);
        assert_eq!(selection.faces, BTreeSet::from([5]), "plain click replaces");

        // Shift-click toggles.
        apply_click(&mut selection, Some(2), true);
        assert_eq!(selection.faces, BTreeSet::from([2, 5]));
        apply_click(&mut selection, Some(5), true);
        assert_eq!(selection.faces, BTreeSet::from([2]), "shift-click removes");

        // Empty space: plain click clears, shift-click keeps.
        apply_click(&mut selection, None, false);
        assert!(selection.faces.is_empty());
        apply_click(&mut selection, Some(1), false);
        apply_click(&mut selection, None, true);
        assert_eq!(selection.faces, BTreeSet::from([1]), "shift keeps");
    }

    /// Perf smoke (release only, ignored in debug): picking a 200k-triangle
    /// skin must stay under the 5 ms median budget (task M4-05).
    #[test]
    #[cfg(not(debug_assertions))]
    fn picking_200k_triangles_stays_under_5_ms_median() {
        // Gently curved m×m grid: 2·(m−1)² triangles ≈ 200k for m = 317.
        let m = 317_usize;
        let n_cells = m - 1;
        let mut scene = SceneData::empty();
        scene.positions = Vec::with_capacity(m * m);
        for y in 0..m {
            for x in 0..m {
                let fx = x as f32 / n_cells as f32;
                let fy = y as f32 / n_cells as f32;
                scene
                    .positions
                    .push([fx, fy, 0.05 * (fx * 7.0).sin() + 0.05 * (fy * 5.0).cos()]);
            }
        }
        let mut tag = 1_u32;
        for y in 0..n_cells {
            for x in 0..n_cells {
                let v = |x: usize, y: usize| (y * m + x) as u32;
                let base = scene.indices.len() as u32;
                scene
                    .indices
                    .extend([v(x, y), v(x + 1, y), v(x + 1, y + 1)]);
                scene
                    .indices
                    .extend([v(x, y), v(x + 1, y + 1), v(x, y + 1)]);
                scene
                    .face_ranges
                    .entry(tag % 6 + 1)
                    .or_default()
                    .extend([base, base + 1]);
                tag += 1;
            }
        }
        // Per-vertex normal/color attributes (SceneData parallel arrays).
        scene.normals = vec![[0.0, 0.0, 1.0]; scene.positions.len()];
        scene.colors = vec![[0.8, 0.8, 0.8]; scene.positions.len()];
        assert_eq!(scene.indices.len() / 3, 200_448, "≈200k triangles");
        assert!(scene.is_consistent());

        let build_start = std::time::Instant::now();
        let picker = FacePicker::new(&scene);
        let build = build_start.elapsed();
        // 21 deterministic rays, median pick time.
        let mut rng = Rng(0xCAF0_F00D_2004_0505);
        let mut times = Vec::with_capacity(21);
        for _ in 0..21 {
            let origin = Vec3::new(
                rng.next_range(-0.5, 1.5),
                rng.next_range(-0.5, 1.5),
                2.0 + rng.next_range(0.0, 2.0),
            );
            let target = Vec3::new(rng.next_range(0.0, 1.0), rng.next_range(0.0, 1.0), 0.0);
            let dir = (target - origin).normalize_or_zero();
            let start = std::time::Instant::now();
            let hit = picker.pick((origin, dir), None);
            times.push(start.elapsed());
            assert!(hit.is_some(), "downward rays must hit the surface");
        }
        times.sort();
        let median = times[times.len() / 2];
        assert!(
            median.as_secs_f64() < 0.005,
            "picking 200k tris must take < 5 ms median, took {median:?} \
             (BVH build {build:?})"
        );
    }
}
