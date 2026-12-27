//! GJK iteration for supported pairs in the pinned physics build (function 37).
//! The caller still initializes the solver, resolves penetration, and dispatches
//! the final contact callback. A fallback returns before making any changes.

use super::Core;

type Point = [f32; 3];

const REL_ERROR: f32 = f32::from_bits(897_988_541);
const EPSILON: f32 = f32::from_bits(872_415_232);
const INITIAL_DISTANCE: f32 = f32::from_bits(1_566_444_395);

#[inline(always)]
fn float(data: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(data[offset..offset + 4].try_into().unwrap())
}

#[inline(always)]
fn point(data: &[u8], offset: usize) -> Point {
    std::array::from_fn(|i| float(data, offset + 4 * i))
}

#[inline(always)]
fn store(data: &mut [u8], offset: usize, [x, y, z]: Point) {
    let bytes = [x, y, z, 0.0].map(f32::to_le_bytes);
    data[offset..offset + 16].copy_from_slice(bytes.as_flattened());
}

#[inline(always)]
fn squared([x, y, z]: Point) -> f32 {
    z * z + (x * x + y * y)
}

#[inline(always)]
fn difference(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

struct Transform {
    rows: [Point; 3],
    origin: Point,
}

impl Transform {
    #[inline(always)]
    fn read(frame: &[u8], offset: usize) -> Self {
        Self {
            rows: std::array::from_fn(|i| point(frame, offset + i * 16)),
            origin: point(frame, offset + 48),
        }
    }

    // The two local-space directions have different evaluation orders. Keep
    // the subtractions on A, including the original signed negation of x.
    #[inline(always)]
    fn direction_a(&self, [x, y, z]: Point) -> Point {
        let [r, s, t] = &self.rows;
        std::array::from_fn(|i| (r[i] * -x - s[i] * y) - t[i] * z)
    }

    #[inline(always)]
    fn direction_b(&self, [x, y, z]: Point) -> Point {
        let [r, s, t] = &self.rows;
        std::array::from_fn(|i| t[i] * z + (r[i] * x + y * s[i]))
    }

    #[inline(always)]
    fn world_point(&self, [x, y, z]: Point) -> Point {
        std::array::from_fn(|i| {
            let [rx, ry, rz] = self.rows[i];
            (z * rz + (x * rx + y * ry)) + self.origin[i]
        })
    }
}

// The three live vertices start at byte 4, with 16-byte stride. After a
// successful solve with four active vertices, the caller leaves the loop.
#[inline(always)]
fn duplicate(data: &[u8], count: usize, w: Point) -> bool {
    let epsilon = float(data, 308);
    let matches = |offset| squared(difference(w, point(data, offset))) <= epsilon;
    (count > 0 && matches(4))
        || (count > 1 && matches(20))
        || (count > 2 && matches(36))
        || (float(data, 304) == 0.0 && point(data, 292) == w)
}

impl Core {
    /// A zero reason goes directly to penetration handling. Other reasons
    /// continue through the ordinary distance computation in function 37.
    pub(super) fn gjk_loop(&mut self, pair: i32, input: i32, stack: i32) -> Option<(i32, f32)> {
        let solver = i32::from_le_bytes(self.read(pair, 24));
        let shape_a = i32::from_le_bytes(self.read(pair, 28));
        let shape_b = i32::from_le_bytes(self.read(pair, 32));
        // Only the registered hull against a triangle has these two pure
        // support mappings. Other pairs run the original generated loop.
        if self.car_hull.as_ref()?.shape != shape_a
            || i32::from_le_bytes(self.read(shape_b, 4)) != 1
        {
            return None;
        }
        let p = pair as u32 as usize;
        let s = solver as u32 as usize;
        let frame = stack as u32 as usize;
        let scratch = &self.heap[frame..frame + 192];
        let first = Transform::read(scratch, 128);
        let second = Transform::read(scratch, 64);
        let limit = f32::from_le_bytes(self.read(input, 128));
        let mut axis = point(&self.heap[p..p + 20], 4);
        let mut best = INITIAL_DISTANCE;
        let mut iterations = 0_i32;

        // Only the final two support points and query directions survive
        // the search. Neither supported shape observes the scratch area.
        let (mut da, mut db, mut pa, mut pb);
        let reason = loop {
            da = first.direction_a(axis);
            db = second.direction_b(axis);
            (pa, pb) = match self.hull_point(shape_a, da) {
                Some(a) => (a, self.triangle_point(shape_b, db)),
                _ => self.query_pair(stack, shape_a, shape_b, da, db),
            };
            let a = first.world_point(pa);
            let b = second.world_point(pb);
            let w = difference(a, b);
            let dot = axis[2] * w[2] + (axis[0] * w[0] + w[1] * axis[1]);
            if dot > 0.0 && dot * dot > best * limit {
                break 10;
            }
            let data = &mut self.heap[s..s + 357];
            let count = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
            if duplicate(data, count, w) {
                break 1;
            }
            let gain = best - dot;
            if gain <= best * REL_ERROR {
                break if gain <= 0.0 { 2 } else { 11 };
            }

            // Append the Minkowski difference and both witness points.
            let offset = count * 16;
            store(data, 292, w);
            store(data, 4 + offset, w);
            store(data, 84 + offset, a);
            store(data, 164 + offset, b);
            data[..4].copy_from_slice(&((count + 1) as u32).to_le_bytes());
            let next = if count == 0 {
                // Fuse the single-point solve with insertion. The reset in
                // function 37 already cleared the other weights and flags.
                data[356] = 0;
                data[312] = 1;
                data[336..340].copy_from_slice(&1.0_f32.to_le_bytes());
                store(data, 244, a);
                store(data, 260, b);
                store(data, 276, w);
                w
            } else {
                data[356] = 1;
                if self.simplex(solver) == 0 {
                    break 3;
                }
                point(&self.heap[s..s + 292], 276)
            };
            let distance = squared(next);
            if distance < REL_ERROR {
                axis = next;
                break 6;
            }
            if best - distance <= best * EPSILON {
                best = distance;
                break 12;
            }
            axis = next;
            iterations += 1;
            if iterations > 1001 {
                break 0;
            }
            if count == 3 && i32::from_le_bytes(self.read(solver, 0)) == 4 {
                break 13;
            }
            best = distance;
        };

        let scratch = &mut self.heap[frame..frame + 64];
        store(scratch, 48, da);
        store(scratch, 32, db);
        store(scratch, 16, pa);
        store(scratch, 0, pb);

        // The supported shape and simplex methods never read the detector.
        // Commit its final axis, iteration count and status before callbacks.
        let detector = &mut self.heap[p..p + 72];
        store(detector, 4, axis);
        detector[64..68].copy_from_slice(&iterations.to_le_bytes());
        if reason == 13 {
            detector[68..72].copy_from_slice(&13_i32.to_le_bytes());
            return Some((0, best));
        }
        Some((reason, best))
    }

    #[cold]
    fn query_pair(
        &mut self,
        stack: i32,
        shape_a: i32,
        shape_b: i32,
        da: Point,
        db: Point,
    ) -> (Point, Point) {
        let frame = stack as u32 as usize;
        let scratch = &mut self.heap[frame..frame + 64];
        store(scratch, 48, da);
        store(scratch, 32, db);
        self.support(stack + 16, shape_a, stack + 48);
        self.support(stack, shape_b, stack + 32);
        let scratch = &self.heap[frame..frame + 32];
        (point(scratch, 16), point(scratch, 0))
    }
}
