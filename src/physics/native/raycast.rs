//! Stackless triangle BVH traversal (physics function 151). Consecutive
//! suspension rays often encounter exactly the same nodes. Cache the outcome
//! only when interval tests prove every decision along that path still holds.

use super::Core;

type Vec3 = [f32; 3];

#[inline(always)]
fn xyz(bytes: &[u8]) -> Vec3 {
    [
        f32::from_le_bytes(bytes[0..4].try_into().unwrap()),
        f32::from_le_bytes(bytes[4..8].try_into().unwrap()),
        f32::from_le_bytes(bytes[8..12].try_into().unwrap()),
    ]
}

// The cache is derived data for one worker with immutable mesh topology.
// Discard it on a topology change or rewind, even if pointers are reused.
#[derive(Clone, Default)]
pub(super) struct RayCache {
    entries: [Traversal; 8],
    next: usize,
}

#[derive(Clone, Default)]
struct Traversal {
    tree: i32,
    base: i32,
    count: i32,
    visits: i32,
    // For each excluded subtree we keep a strict separating inequality.
    // Only the tightest bound on each side of each axis is needed.
    above: Vec3,
    below: Vec3,
    // Tightest slab boundaries of ALL accepted nodes, including leaves.
    min: Vec3,
    max: Vec3,
    leaves: [i32; 16],
    len: usize,
}

impl Traversal {
    #[inline]
    fn accepts(&self, tree: i32, base: i32, count: i32, ray: &Ray) -> bool {
        self.tree == tree
            && self.base == base
            && self.count == count
            && (ray.lower[0] > self.above[0])
                & (ray.lower[1] > self.above[1])
                & (ray.lower[2] > self.above[2])
                & (ray.upper[0] < self.below[0])
                & (ray.upper[1] < self.below[1])
                & (ray.upper[2] < self.below[2])
            && ray.intersects(self.min, self.max)
    }
}

struct Ray {
    from: Vec3,
    lower: Vec3,
    upper: Vec3,
    inverse: Vec3,
    length: f32,
}

impl Ray {
    #[inline]
    fn new(from: Vec3, to: Vec3) -> Self {
        let [x, y, z] = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let scale = 1.0 / (z * z + (x * x + y * y)).sqrt();
        let dir = [x * scale, y * scale, z * scale];
        let length = dir[2] * z + (dir[0] * x + y * dir[1]);
        Self {
            from,
            lower: std::array::from_fn(|i| if to[i] < from[i] { to[i] } else { from[i] }),
            upper: std::array::from_fn(|i| if to[i] > from[i] { to[i] } else { from[i] }),
            inverse: dir.map(|v| if v == 0.0 { 1.0e18 } else { 1.0 / v }),
            length,
        }
    }

    // Shrinking a slab can only increase its near distance and decrease
    // its far distance. For either direction, passing the combined test
    // implies every stored hit still passes the original f32 comparisons.
    // This remains sufficient even if the bounds cross on a single axis.
    #[inline(always)]
    fn intersects(&self, min: Vec3, max: Vec3) -> bool {
        let outside = (self.lower[0] > max[0])
            | (self.upper[0] < min[0])
            | (self.lower[1] > max[1])
            | (self.upper[1] < min[1])
            | (self.lower[2] > max[2])
            | (self.upper[2] < min[2]);
        !outside && self.slabs(min, max)
    }

    #[inline(always)]
    fn slabs(&self, min: Vec3, max: Vec3) -> bool {
        let slab = |i: usize| {
            let inv = self.inverse[i];
            let (near, far) = if inv < 0.0 {
                (max[i], min[i])
            } else {
                (min[i], max[i])
            };
            (inv * (near - self.from[i]), inv * (far - self.from[i]))
        };
        let (xn, xf) = slab(0);
        let (yn, yf) = slab(1);
        let near = if yn > xn { yn } else { xn };
        let far = if yf < xf { yf } else { xf };
        let (zn, zf) = slab(2);
        let entry = if near < zn { zn } else { near };
        let exit = if zf < far { zf } else { far };
        !((xn > yf) | (yn > xf) | (near > zf) | (zn > far)) & (entry < self.length) & (exit > 0.0)
    }
}

impl Core {
    pub(super) fn raycast(
        &mut self,
        tree: i32,
        callback: i32,
        start: i32,
        end: i32,
        low: i32,
        high: i32,
    ) {
        // The wheel callback updates only the result. Ray inputs and the
        // static BVH are immutable for this callback in the pinned build.
        const WHEEL_VTABLE: i32 = 11_412;
        let count = i32::from_le_bytes(self.read(tree, 56));
        if count <= 0
            || i32::from_le_bytes(self.read(callback, 0)) != WHEEL_VTABLE
            || xyz(&self.read::<12>(low, 0)) != [0.0; 3]
            || xyz(&self.read::<12>(high, 0)) != [0.0; 3]
        {
            return self.f151(tree, callback, start, end, low, high);
        }
        let ray = Ray::new(
            xyz(&self.read::<12>(start, 0)),
            xyz(&self.read::<12>(end, 0)),
        );
        if !(ray.length > 0.0
            && ray.length.is_finite()
            && ray.inverse.iter().all(|v| v.is_finite() && *v != 0.0))
        {
            return self.f151(tree, callback, start, end, low, high);
        }

        let base = i32::from_le_bytes(self.read(tree, 96));
        let slot = u32::from_le_bytes(self.read(WHEEL_VTABLE, 8)) as usize;
        let visited = if let Some(index) = self
            .ray_cache
            .entries
            .iter()
            .position(|e| e.accepts(tree, base, count, &ray))
        {
            let visits = self.ray_cache.entries[index].visits;
            for i in 0..self.ray_cache.entries[index].len {
                let ptr = self.ray_cache.entries[index].leaves[i];
                self.wheel_leaf(slot, callback, ptr);
            }
            visits
        } else {
            self.trace_wheel(tree, callback, base, count, slot, &ray)
        };
        const MAX_VISITS: i32 = 20_388;
        if visited > i32::from_le_bytes(self.read(MAX_VISITS, 0)) {
            self.write(MAX_VISITS, 0, visited.to_le_bytes());
        }
    }

    #[inline(always)]
    fn wheel_leaf(&mut self, slot: usize, callback: i32, ptr: i32) {
        let part = i32::from_le_bytes(self.read(ptr, 36));
        let triangle = i32::from_le_bytes(self.read(ptr, 40));
        if slot == 386 {
            self.wheel_triangle(callback, part, triangle);
        } else {
            Self::TABLE2[slot](self, callback, part, triangle);
        }
    }

    #[inline(never)]
    fn trace_wheel(
        &mut self,
        tree: i32,
        callback: i32,
        base: i32,
        count: i32,
        slot: usize,
        ray: &Ray,
    ) -> i32 {
        let mut path = Traversal {
            tree,
            base,
            count,
            min: [f32::NEG_INFINITY; 3],
            max: [f32::INFINITY; 3],
            above: [f32::NEG_INFINITY; 3],
            below: [f32::INFINITY; 3],
            ..Traversal::default()
        };
        let mut reusable = true;
        let mut index = 0_i32;
        while index < count {
            let ptr = base.wrapping_add(index.wrapping_mul(64));
            let addr = ptr as u32 as usize;
            let node = &self.heap[addr..addr + 36];
            let escape = i32::from_le_bytes(node[32..36].try_into().unwrap());
            let min = xyz(node);
            let max = xyz(&node[16..]);
            let mut hit = false;
            if ray.lower[1] > max[1] {
                path.above[1] = path.above[1].max(max[1]);
            } else if ray.lower[2] > max[2] {
                path.above[2] = path.above[2].max(max[2]);
            } else if ray.upper[2] < min[2] {
                path.below[2] = path.below[2].min(min[2]);
            } else if ray.lower[0] > max[0] {
                path.above[0] = path.above[0].max(max[0]);
            } else if ray.upper[0] < min[0] {
                path.below[0] = path.below[0].min(min[0]);
            } else if ray.upper[1] < min[1] {
                path.below[1] = path.below[1].min(min[1]);
            } else if ray.slabs(min, max) {
                hit = true;
                for axis in 0..3 {
                    reusable &= min[axis].is_finite() & max[axis].is_finite();
                    path.min[axis] = path.min[axis].max(min[axis]);
                    path.max[axis] = path.max[axis].min(max[axis]);
                }
                if escape == -1 {
                    if path.len < path.leaves.len() {
                        path.leaves[path.len] = ptr;
                        path.len += 1;
                    } else {
                        reusable = false;
                    }
                    self.wheel_leaf(slot, callback, ptr);
                }
            } else {
                // No separating axis for this miss. Recheck the whole path
                // next time to preserve the exact slab comparisons.
                reusable = false;
            }
            let step = if hit || escape == -1 { 1 } else { escape };
            index = index.wrapping_add(step);
            path.visits = path.visits.wrapping_add(1);
        }
        let visits = path.visits;
        if reusable {
            let cache = &mut self.ray_cache;
            cache.entries[cache.next] = path;
            cache.next = (cache.next + 1) % cache.entries.len();
        }
        visits
    }
}

#[cfg(test)]
#[test]
fn traversal_matches_translated_escape_counts() {
    // One internal node, two off-axis leaves. A root hit visits both leaves,
    // a miss skips them. The unaligned node base also exercises byte loads.
    let (tree, start, end, pad, nodes) = (32, 160, 176, 192, 257_i32);
    let mut world = Core {
        heap: vec![0; 24_000],
        stack: 24_000,
        ..Default::default()
    };
    let callback = 224;
    world.write(callback, 0, 11_412_i32.to_le_bytes());
    world.write(tree, 56, 3_i32.to_le_bytes());
    world.write(tree, 96, nodes.to_le_bytes());
    for i in 0..3 {
        let ptr = nodes + i * 64;
        let (lo, hi, escape) = if i == 0 {
            (-1_f32, 1_f32, 3_i32)
        } else {
            (40., 42., -1)
        };
        for axis in [0, 4, 8] {
            world.write(ptr, axis, lo.to_le_bytes());
            world.write(ptr, axis + 16, hi.to_le_bytes());
        }
        world.write(ptr, 32, escape.to_le_bytes());
    }
    for (i, (from, to)) in [
        ([-2_f32, 0., 0.], [2_f32, 0., 0.]),
        ([2., 2., 2.], [-2., -2., -2.]),
        ([0., 2., 0.], [0., 1.01, 0.]),
        ([0., 2., 0.], [0., 1., 0.]),
        ([0., 2., 0.], [0., 0.99999994, 0.]),
        ([0., 2., 0.], [0., -2., 0.]),
        ([f32::NAN, 2., 0.], [0., -2., 0.]),
        ([2., 2., 2.], [1., 1., 1.]),
        ([0., 2., -0.], [0., 2., 1.]),
        ([0.; 3], [0.; 3]),
        ([-1., 1., 0.], [1., 1., 0.]),
    ]
    .into_iter()
    .enumerate()
    {
        for axis in 0..3 {
            world.write(start, axis * 4, from[axis].to_le_bytes());
            world.write(end, axis * 4, to[axis].to_le_bytes());
        }
        // Reset just the counter to compare this ray while the cache stays warm.
        world.write(20_388, 0, 0_i32.to_le_bytes());
        let mut translated = world.clone();
        translated.f151(tree, callback, start, end, pad, pad);
        world.raycast(tree, callback, start, end, pad, pad);
        assert!(translated.heap == world.heap, "{from:?} -> {to:?}");
        if i < 2 {
            // The second ray changes direction but still proves the same path.
            assert_eq!(world.ray_cache.next, 1);
        }
    }
}

#[cfg(test)]
#[test]
fn disjoint_slabs_can_certify_a_ray_through_both_boxes() {
    // Only y is inverted. Crossing both plates in either direction is valid.
    let min = [-1.0, 2.0, -1.0];
    let max = [1.0, -1.0, 1.0];
    for (a, b) in [(4.0, -3.0), (-3.0, 4.0)] {
        let ray = Ray::new([0.0, a, 0.0], [0.0, b, 0.0]);
        assert!(ray.intersects(min, max));
    }
    // Stopping on the second plate fails the strict endpoint test.
    assert!(!Ray::new([0.0, 4.0, 0.0], [0.0, -1.0, 0.0]).intersects(min, max));
}
