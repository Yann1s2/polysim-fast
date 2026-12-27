//! Local supporting vertex without margin (physics function 80).
//! A Bullet vector occupies 16 bytes. Only its first three floats participate
//! in the dot product. Keep the original grouping to preserve contact selection.

type Point = [f32; 3];

#[inline]
fn xyz(bytes: &[u8]) -> Point {
    let (floats, _) = bytes.as_chunks::<4>();
    [
        f32::from_le_bytes(floats[0]),
        f32::from_le_bytes(floats[1]),
        f32::from_le_bytes(floats[2]),
    ]
}

#[inline]
fn projection(vertex: &[u8; 16], [dx, dy, dz]: Point) -> f32 {
    let [x, y, z] = xyz(vertex);
    z * dz + (x * dx + dy * y)
}

#[inline]
fn furthest(vertices: &[[u8; 16]], direction: Point) -> Option<Point> {
    // Four independent maxima avoid the serial dependency between successive
    // dot products. The final reduction must break ties by original index.
    let (groups, tail) = vertices.as_chunks::<4>();
    let mut scores = [f32::MIN, f32::MIN, f32::MIN, f32::MIN];
    let mut winning_group = [u32::MAX; 4];
    for (i, group) in groups.iter().enumerate() {
        let dots = group.each_ref().map(|p| projection(p, direction));
        for lane in 0..4 {
            if dots[lane] > scores[lane] {
                scores[lane] = dots[lane];
                winning_group[lane] = i as u32;
            }
        }
    }

    // Assign the same group number to every winning lane in the loop to
    // enable vectorization. The sentinel maps outside any wasm32 point array.
    let indices: [u32; 4] = std::array::from_fn(|lane| (winning_group[lane] << 2) | lane as u32);
    let mut best = scores[0];
    let mut index = indices[0];
    for lane in 1..4 {
        let better = scores[lane] > best || (scores[lane] == best && indices[lane] < index);
        if better {
            best = scores[lane];
            index = indices[lane];
        }
    }
    for (i, vertex) in tail.iter().enumerate() {
        let dot = projection(vertex, direction);
        if dot > best {
            best = dot;
            index = (4 * groups.len() + i) as u32;
        }
    }
    vertices.get(index as usize).map(|vertex| xyz(vertex))
}

/// The pinned game registers one immutable car hull for the entire worker.
/// Its triangle list contains repeated corners. Keep the first occurrence
/// of each bit pattern, with coordinates packed for four-wide projections.
/// The original list stays in the heap for indices and all other operations.
#[derive(Clone)]
pub(super) struct CarHull {
    pub(super) shape: i32,
    x: [f32; 12],
    y: [f32; 12],
    z: [f32; 12],
}

impl CarHull {
    fn pack(shape: i32, points: &[[u8; 16]]) -> Option<Self> {
        if points.len() != 48 {
            return None;
        }
        let mut unique = [[0_u32; 3]; 12];
        let mut count = 0;
        for point in points {
            let bits = xyz(point).map(f32::to_bits);
            if !unique[..count].contains(&bits) {
                *unique.get_mut(count)? = bits;
                count += 1;
            }
        }
        if count != unique.len() {
            return None;
        }
        Some(Self {
            shape,
            x: unique.map(|p| f32::from_bits(p[0])),
            y: unique.map(|p| f32::from_bits(p[1])),
            z: unique.map(|p| f32::from_bits(p[2])),
        })
    }

    #[inline(always)]
    fn project(&self, [dx, dy, dz]: Point) -> Option<Point> {
        let scores: [f32; 12] =
            std::array::from_fn(|i| self.z[i] * dz + (self.x[i] * dx + dy * self.y[i]));
        // f32::max ignores NaNs. Match the original strict > -FLT_MAX
        // sentinel and pick the earliest equal projection, even for +/-0.
        let mut best = [f32::MIN; 4];
        for group in scores.as_chunks::<4>().0 {
            for i in 0..4 {
                best[i] = best[i].max(group[i]);
            }
        }
        let best = best[0].max(best[1]).max(best[2].max(best[3]));
        if best == f32::MIN {
            return None;
        }
        let mut w = 0;
        for i in (0..12).rev() {
            if scores[i] == best {
                w = i;
            }
        }
        Some([self.x[w], self.y[w], self.z[w]])
    }
}

impl super::Core {
    pub(super) fn prepare_car_hull(&self) -> Option<CarHull> {
        // Slot populated by init_car_collision_shape (function 291).
        let shape = i32::from_le_bytes(self.read(19_540, 0));
        if shape == 0 || i32::from_le_bytes(self.read(shape, 4)) != 4 {
            return None;
        }
        let count = u32::from_le_bytes(self.read(shape, 96)) as usize;
        let base = u32::from_le_bytes(self.read(shape, 104)) as usize;
        CarHull::pack(
            shape,
            self.heap.get(base..)?.as_chunks::<16>().0.get(..count)?,
        )
    }

    #[inline(always)]
    pub(super) fn hull_point(&self, shape: i32, [dx, dy, dz]: Point) -> Option<Point> {
        let hull = self.car_hull.as_ref()?;
        if hull.shape != shape {
            return None;
        }
        let [sx, sy, sz] = xyz(&self.read::<12>(shape, 12));
        let [x, y, z] = hull.project([dx * sx, dy * sy, dz * sz])?;
        Some([sx * x, sy * y, sz * z])
    }
}

impl super::Core {
    #[inline(always)]
    pub(super) fn triangle_point(&self, shape: i32, [dx, dy, dz]: Point) -> Point {
        let dot = |[x, y, z]: Point| dz * z + (dx * x + dy * y);
        let data = self.read::<44>(shape, 56);
        let a = xyz(&data);
        let b = xyz(&data[16..]);
        let c = xyz(&data[32..]);
        let (da, db) = (dot(a), dot(b));
        let (ab, score) = if da < db { (b, db) } else { (a, da) };
        if dot(c) > score { c } else { ab }
    }

    pub(super) fn support(&mut self, out: i32, shape: i32, dir: i32) {
        let kind = i32::from_le_bytes(self.read(shape, 4));
        let [x, y, z] = match kind {
            0 => {
                let [dx, dy, dz] = xyz(&self.read::<12>(dir, 0));
                let [x, y, z] = xyz(&self.read::<12>(shape, 28));
                [
                    if dx >= 0.0 { x } else { -x },
                    if dy >= 0.0 { y } else { -y },
                    if dz >= 0.0 { z } else { -z },
                ]
            }
            1 => self.triangle_point(shape, xyz(&self.read::<12>(dir, 0))),
            4 if self.car_hull.as_ref().is_some_and(|h| h.shape == shape) => {
                let Some(p) = self.hull_point(shape, xyz(&self.read::<12>(dir, 0))) else {
                    return self.f80(out, shape, dir);
                };
                p
            }
            4 | 5 => {
                let count = i32::from_le_bytes(self.read(shape, 96));
                // Hull owns its points. A point cloud uses an external array.
                let offset = if kind == 4 { 104 } else { 92 };
                let base = u32::from_le_bytes(self.read(shape, offset)) as usize;
                let Some(points) = self
                    .heap
                    .get(base..)
                    .and_then(|data| data.as_chunks::<16>().0.get(..count as usize))
                else {
                    return self.f80(out, shape, dir);
                };
                let [sx, sy, sz] = xyz(&self.read::<12>(shape, 12));
                let [dx, dy, dz] = xyz(&self.read::<12>(dir, 0));
                let Some([x, y, z]) = furthest(points, [dx * sx, dy * sy, dz * sz]) else {
                    // Preserve the module's sentinel handling on an empty
                    // array or if no dot product exceeded -FLT_MAX.
                    return self.f80(out, shape, dir);
                };
                [sx * x, sy * y, sz * z]
            }
            8 => [0.0; 3],
            _ => return self.f80(out, shape, dir),
        };
        self.write(out, 12, [0; 4]);
        self.write(out, 8, z.to_le_bytes());
        self.write(out, 4, y.to_le_bytes());
        self.write(out, 0, x.to_le_bytes());
    }
}

#[cfg(test)]
#[test]
fn support_matches_translated_function() {
    const SHAPE: i32 = 64;
    const DIR: i32 = 192;
    const POINTS: i32 = 256;
    const OUT: i32 = 16;
    let mut world = super::Core {
        stack: 4096,
        heap: vec![0; 4096],
        ..Default::default()
    };
    let vector = |world: &mut super::Core, address, values: Point| {
        for (i, value) in values.into_iter().enumerate() {
            world.write(address, 4 * i, value.to_le_bytes());
        }
    };
    vector(&mut world, SHAPE + 12, [1.3, -0.75, 2.45]);
    vector(&mut world, SHAPE + 28, [4.0, 5.0, 6.0]);
    for i in 0..3 {
        vector(&mut world, SHAPE + 56 + 16 * i, [i as f32, 2.0, -1.0]);
    }
    for i in 0..65 {
        // The equal maxima at 3 and 4 span two groups and different lanes.
        let x = if i == 3 || i == 4 {
            10.0
        } else {
            (i % 9) as f32
        };
        vector(&mut world, POINTS + i * 16, [x, i as f32, (i % 7) as f32]);
    }
    for kind in [0_i32, 1, 4, 5, 8] {
        world.write(SHAPE, 4, kind.to_le_bytes());
        if kind == 4 || kind == 5 {
            world.write(
                SHAPE,
                if kind == 4 { 104 } else { 92 },
                POINTS.to_le_bytes(),
            );
        }
        for count in [0_i32, 1, 2, 3, 4, 5, 6, 7, 8, 9, 31, 32, 65] {
            if kind == 4 || kind == 5 {
                world.write(SHAPE, 96, count.to_le_bytes());
            }
            for dir in [
                [1.0, 0.0, 0.0],
                [-0.0, 0.0, 0.0],
                [0.03, -0.51, -0.5],
                [f32::NAN, 1.0, 0.0],
            ] {
                vector(&mut world, DIR, dir);
                world.write(OUT, 0, [0xaa; 16]);
                let mut reference = world.clone();
                reference.f80(OUT, SHAPE, DIR);
                world.support(OUT, SHAPE, DIR);
                assert_eq!(world.stack, reference.stack);
                assert!(
                    world.heap == reference.heap,
                    "shape {kind}, {count} points, direction {dir:?}"
                );
            }
        }
    }
}

#[cfg(test)]
#[test]
fn packed_hull_keeps_first_ties_and_exact_vertex_bits() {
    let mut points = [[0_u8; 16]; 48];
    for (i, p) in points.iter_mut().enumerate() {
        let v = i % 12;
        let data = [
            if v == 0 { -0_f32 } else { 0.0 },
            (v % 3) as f32,
            (v / 3) as f32,
            i as f32,
        ]
        .map(f32::to_le_bytes);
        p.copy_from_slice(data.as_flattened());
    }
    let h = CarHull::pack(1, &points).unwrap();
    let mut state = 0x8230_7b95_u32;
    for dir in [
        [0.; 3],
        [1., 0., 0.],
        [0., 1., 0.],
        [f32::NAN, 1., 0.],
        [0., 0., f32::INFINITY],
    ]
    .into_iter()
    .chain((0..1024).map(|_| {
        std::array::from_fn(|_| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            f32::from_bits(state)
        })
    })) {
        assert_eq!(
            h.project(dir).map(|p| p.map(f32::to_bits)),
            furthest(&points, dir).map(|p| p.map(f32::to_bits)),
            "direction {dir:?}"
        );
    }
    // A new distinct bit pattern beyond twelve corners must use generic support.
    points[12][3] = 0;
    assert!(CarHull::pack(1, &points).is_none());
}
