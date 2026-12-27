//! Closest-point cache and the point/segment cases of the GJK simplex solver
//! (function 77). More complex simplices use the translated solver unchanged.

use super::Core;

type Point = [f32; 3];

// Offsets within the solver, in bytes. Each vertex occupies four f32 lanes.
const VERTICES: usize = 4;
const SUPPORT_A: usize = 84;
const SUPPORT_B: usize = 164;
const CLOSEST_A: usize = 244;
const CLOSEST_B: usize = 260;
const DIFFERENCE: usize = 276;
const VALID: usize = 312;
const USED: usize = 332;
const WEIGHTS: usize = 336;
const DEGENERATE: usize = 352;
const DIRTY: usize = 356;

#[inline(always)]
fn point(data: &[u8], offset: usize) -> Point {
    std::array::from_fn(|i| {
        let p = offset + i * 4;
        f32::from_le_bytes(data[p..p + 4].try_into().unwrap())
    })
}

#[inline(always)]
fn store(data: &mut [u8], offset: usize, [x, y, z]: Point) {
    let bytes = [x, y, z, 0.0].map(f32::to_le_bytes);
    data[offset..offset + 16].copy_from_slice(bytes.as_flattened());
}

#[inline(always)]
fn interpolate(data: &[u8], offset: usize, t: f32) -> Point {
    let a = point(data, offset);
    let b = point(data, offset + 16);
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}

/// Return the second vertex's weight and the active vertex mask. Preserve
/// the original comparison order for zero-length edges and unordered values.
#[inline(always)]
fn project(a: Point, b: Point) -> (f32, u8) {
    let [x, y, z] = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let dot = z * (0.0 - a[2]) + (x * (0.0 - a[0]) + (0.0 - a[1]) * y);
    if dot > 0.0 {
        let norm = z * z + (x * x + y * y);
        if dot < norm {
            (dot / norm, 3)
        } else {
            (1.0, 2)
        }
    } else {
        (0.0, 1)
    }
}

impl Core {
    #[inline]
    pub(super) fn simplex(&mut self, ptr: i32) -> i32 {
        let start = ptr as u32 as usize;
        let data = &mut self.heap[start..=start + DIRTY];
        if data[DIRTY] == 0 {
            return i32::from(data[VALID] & 1);
        }
        let count = i32::from_le_bytes(data[..4].try_into().unwrap());
        if count != 1 && count != 2 {
            return self.f77(ptr);
        }

        data[DIRTY] = 0;
        data[USED] &= 0xf0;
        data[WEIGHTS..=DEGENERATE].fill(0);
        let (a, b) = if count == 1 {
            // Copy the padding too, as the original's two i64 loads do.
            data.copy_within(SUPPORT_A..SUPPORT_A + 16, CLOSEST_A);
            data.copy_within(SUPPORT_B..SUPPORT_B + 16, CLOSEST_B);
            data[WEIGHTS..WEIGHTS + 4].copy_from_slice(&1.0_f32.to_le_bytes());
            data[VALID] = 1;
            (point(data, CLOSEST_A), point(data, CLOSEST_B))
        } else {
            let (t, mask) = project(point(data, VERTICES), point(data, VERTICES + 16));
            let s = 1.0 - t;
            data[USED] |= mask;
            data[WEIGHTS..WEIGHTS + 4].copy_from_slice(&s.to_le_bytes());
            data[WEIGHTS + 4..WEIGHTS + 8].copy_from_slice(&t.to_le_bytes());
            data[VALID] = u8::from(s >= 0.0 && t >= 0.0);
            // Interpolate even at t = 0 or 1. Taking an endpoint directly
            // changes rounding on cancellation and signed zero.
            let a = interpolate(data, SUPPORT_A, t);
            let b = interpolate(data, SUPPORT_B, t);
            store(data, CLOSEST_A, a);
            store(data, CLOSEST_B, b);
            if mask != 3 {
                data[..4].copy_from_slice(&1_i32.to_le_bytes());
                if mask == 2 {
                    for base in [VERTICES, SUPPORT_A, SUPPORT_B] {
                        data.copy_within(base + 16..base + 32, base);
                    }
                }
            }
            (a, b)
        };
        store(data, DIFFERENCE, std::array::from_fn(|i| a[i] - b[i]));
        i32::from(data[VALID])
    }
}

#[cfg(test)]
#[test]
fn simplex_matches_translated_function() {
    // Use nonzero padding and an unaligned address to catch accidental
    // writes beyond the original fields, including the unused stack space.
    const PTR: i32 = 13;
    for (a, b) in [
        ([1.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
        ([2.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
        ([1.0, 2.0, 3.0], [-1.5, 0.25, -2.0]),
        ([3.0; 3], [3.0; 3]),
        ([-0.0; 3], [0.0; 3]),
        ([1.0; 3], [0.0; 3]),
        ([f32::NAN, 0.0, 1.0], [1.0; 3]),
    ] {
        for count in 0_i32..=4 {
            let mut actual = Core {
                heap: vec![0xa5; 1024],
                stack: 1024,
                ..Default::default()
            };
            actual.write(PTR, 0, count.to_le_bytes());
            for (offset, point) in [
                (VERTICES, a),
                (VERTICES + 16, b),
                (SUPPORT_A, [1.0e20, -7.5, 0.0123]),
                (SUPPORT_A + 16, [5.0, 0.0, 11.1]),
                (SUPPORT_B, [0.0, 0.325, -1.0]),
                (SUPPORT_B + 16, [-3.25, 4.0, 1.5]),
            ] {
                for (i, v) in point.into_iter().enumerate() {
                    actual.write(PTR, offset + i * 4, v.to_le_bytes());
                }
            }
            let mut reference = actual.clone();
            // The second query exercises the clean cache.
            for _ in 0..2 {
                assert_eq!(actual.simplex(PTR), reference.f77(PTR));
                assert_eq!(actual.stack, reference.stack);
                assert!(actual.heap == reference.heap, "count {count}, {a:?}, {b:?}");
            }
        }
    }
}
