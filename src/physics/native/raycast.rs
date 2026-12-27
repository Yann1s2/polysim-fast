//! Stackless traversal of the unquantized triangle BVH (physics function 151).
//! Each node occupies 64 bytes. A negative-one escape index marks a leaf.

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

struct Ray {
    lower: Vec3,
    upper: Vec3,
    inverse: Vec3,
    length: f32,
}

impl Ray {
    #[inline]
    fn new(from: Vec3, to: Vec3, low: Vec3, high: Vec3) -> Self {
        let [x, y, z] = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let scale = 1.0 / (z * z + (x * x + y * y)).sqrt();
        let dir = [x * scale, y * scale, z * scale];
        // Do not replace this projection with the norm: the rounding differs.
        let length = dir[2] * z + (dir[0] * x + y * dir[1]);
        Self {
            lower: std::array::from_fn(|i| {
                (if to[i] < from[i] { to[i] } else { from[i] }) + low[i]
            }),
            upper: std::array::from_fn(|i| {
                (if to[i] > from[i] { to[i] } else { from[i] }) + high[i]
            }),
            inverse: dir.map(|v| if v == 0.0 { 1.0e18 } else { 1.0 / v }),
            length,
        }
    }

    #[inline(always)]
    fn intersects(&self, node: &[u8], from: Vec3, low: Vec3, high: Vec3) -> bool {
        let min = xyz(node);
        let max = xyz(&node[16..]);
        // Most nodes miss. Test the swept box before doing any slab math.
        if self.lower[1] > max[1]
            || self.lower[2] > max[2]
            || self.upper[2] < min[2]
            || self.lower[0] > max[0]
            || self.upper[0] < min[0]
            || self.upper[1] < min[1]
        {
            return false;
        }

        let slab = |i: usize| {
            let inv = self.inverse[i];
            let a = min[i] - high[i];
            let b = max[i] - low[i];
            let (near, far) = if inv < 0.0 { (b, a) } else { (a, b) };
            (inv * (near - from[i]), inv * (far - from[i]))
        };
        let (xn, xf) = slab(0);
        let (yn, yf) = slab(1);
        if xn > yf || yn > xf {
            return false;
        }
        // Preserve the worker's operand order for ties and unordered values.
        let near = if yn > xn { yn } else { xn };
        let far = if yf < xf { yf } else { xf };
        let (zn, zf) = slab(2);
        if near > zf || zn > far {
            return false;
        }
        let entry = if near < zn { zn } else { near };
        let exit = if zf < far { zf } else { far };
        entry < self.length && exit > 0.0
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
        let mut count = i32::from_le_bytes(self.read(tree, 56));
        let mut visited = 0_i32;
        if count > 0 {
            let mut from = xyz(&self.read::<12>(start, 0));
            let mut min_pad = xyz(&self.read::<12>(low, 0));
            let mut max_pad = xyz(&self.read::<12>(high, 0));
            let ray = Ray::new(from, xyz(&self.read::<12>(end, 0)), min_pad, max_pad);
            let mut ptr = i32::from_le_bytes(self.read(tree, 96));
            let mut index = 0_i32;
            while index < count {
                // A single checked slice covers both padded vectors and the
                // escape index. Keep the leaf payload off the common path.
                let addr = ptr as u32 as usize;
                let node = &self.heap[addr..addr + 36];
                let escape = i32::from_le_bytes(node[32..36].try_into().unwrap());
                let hit = ray.intersects(node, from, min_pad, max_pad);
                if hit && escape == -1 {
                    let part = i32::from_le_bytes(self.read(ptr, 36));
                    let triangle = i32::from_le_bytes(self.read(ptr, 40));
                    let vtable = i32::from_le_bytes(self.read(callback, 0));
                    let slot = u32::from_le_bytes(self.read(vtable, 8)) as usize;
                    Self::TABLE2[slot](self, callback, part, triangle);
                    // The callback can change the heap. The broad-phase ray
                    // stays fixed but the narrow-phase arguments are live.
                    count = i32::from_le_bytes(self.read(tree, 56));
                    from = xyz(&self.read::<12>(start, 0));
                    min_pad = xyz(&self.read::<12>(low, 0));
                    max_pad = xyz(&self.read::<12>(high, 0));
                }
                let step = if hit || escape == -1 { 1 } else { escape };
                index = index.wrapping_add(step);
                ptr = ptr.wrapping_add(step.wrapping_mul(64));
                visited = visited.wrapping_add(1);
            }
        }

        // This counter is part of the heap and therefore of every snapshot.
        const MAX_VISITS: i32 = 20_388;
        if visited > i32::from_le_bytes(self.read(MAX_VISITS, 0)) {
            self.write(MAX_VISITS, 0, visited.to_le_bytes());
        }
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
    };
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
    for (from, to) in [
        ([-2_f32, 0., 0.], [2_f32, 0., 0.]),
        ([2., 2., 2.], [-2., -2., -2.]),
        ([2., 2., 2.], [1., 1., 1.]),
        ([0., 2., -0.], [0., 2., 1.]),
        ([0.; 3], [0.; 3]),
        ([-1., 1., 0.], [1., 1., 0.]),
    ] {
        for axis in 0..3 {
            world.write(start, axis * 4, from[axis].to_le_bytes());
            world.write(end, axis * 4, to[axis].to_le_bytes());
        }
        let mut translated = world.clone();
        let mut optimized = world.clone();
        translated.f151(tree, 0, start, end, pad, pad);
        optimized.raycast(tree, 0, start, end, pad, pad);
        assert!(translated.heap == optimized.heap, "{from:?} -> {to:?}");
    }
}
