//! Unpack the standard 32-bit wheel mesh directly into f144's stack frame.

use super::Core;

impl Core {
    #[inline]
    pub(super) fn wheel_triangle(&mut self, callback: i32, part: i32, triangle: i32) {
        let mesh = i32::from_le_bytes(self.read(callback, 4));
        let ray = i32::from_le_bytes(self.read(callback, 8));
        // In the pinned build, mesh table 13264 locks via f139 and unlocks
        // via f36 (empty). Ray table 9452 processes triangles via f315.
        if i32::from_le_bytes(self.read(mesh, 0)) != 13264
            || i32::from_le_bytes(self.read(ray, 0)) != 9452
        {
            return self.f144(callback, part, triangle);
        }
        let parts = i32::from_le_bytes(self.read(mesh, 32));
        let descriptor = parts.wrapping_add(part.wrapping_mul(32));
        let [
            faces,
            indices,
            index_stride,
            points,
            vertices,
            vertex_stride,
            int_ty,
            float_ty,
        ] = std::array::from_fn(|i| i32::from_le_bytes(self.read_span(descriptor, i * 4, 32)));
        if int_ty != 2 || float_ty != 0 || index_stride != 12 || vertex_stride != 16 {
            return self.f144(callback, part, triangle);
        }
        let frame = self.stack.wrapping_sub(80);
        self.stack = frame;
        // f139 writes eight words in this order, including the counts.
        for (i, word) in [
            int_ty,
            faces,
            index_stride,
            indices,
            vertex_stride,
            float_ty,
            points,
            vertices,
        ]
        .into_iter()
        .enumerate()
        {
            self.write_span(frame, i * 4, 80, word.to_le_bytes());
        }
        let face = indices.wrapping_add(triangle.wrapping_mul(12));
        let scale: [f32; 3] =
            std::array::from_fn(|i| f32::from_le_bytes(self.read_span(mesh, 4 + i * 4, 16)));
        for i in (0..3).rev() {
            let index = i32::from_le_bytes(self.read_span(face, 4 * i, 12));
            let vertex = vertices.wrapping_add(index.wrapping_mul(16));
            let dst = 32 + 16 * i;
            self.write_span(frame, dst + 12, 80, [0; 4]);
            for (j, &s) in scale.iter().enumerate() {
                let v = f32::from_le_bytes(self.read_span(vertex, 4 * j, 12));
                // Mirror f144's operand order, including NaN propagation.
                #[allow(clippy::if_same_then_else)]
                let value = if i == 0 { s * v } else { v * s };
                self.write_span(frame, dst + 4 * j, 80, value.to_le_bytes());
            }
        }
        self.f315(ray, frame.wrapping_add(32), part, triangle);
        self.stack = frame.wrapping_add(80);
    }
}
#[cfg(test)]
fn wheel_fixture() -> (Core, i32) {
    // Supply a real-shaped mesh descriptor with nonsequential indices and a
    // zero-length ray. The ray misses before its result callback is needed.
    let (cb, mesh, ray, parts, indices, points) = (32, 64_i32, 160_i32, 240_i32, 560_i32, 640_i32);
    let mut core = Core {
        heap: vec![0; 24000],
        stack: 8192,
        ..Default::default()
    };
    core.write(cb, 0, 11412_i32.to_le_bytes());
    core.write(11412, 8, 386_i32.to_le_bytes());
    core.write(cb, 4, mesh.to_le_bytes());
    core.write(cb, 8, ray.to_le_bytes());
    core.write(mesh, 0, 13264_i32.to_le_bytes());
    core.write(mesh, 32, parts.to_le_bytes());
    core.write(ray, 0, 9452_i32.to_le_bytes());
    core.write(13264, 16, 461_i32.to_le_bytes());
    core.write(13264, 24, 463_i32.to_le_bytes());
    core.write(9452, 8, 339_i32.to_le_bytes());
    for (i, word) in [2, indices, 12, 3, points, 16, 2, 0]
        .into_iter()
        .enumerate()
    {
        core.write(parts + 32, 4 * i, word.to_le_bytes());
    }
    for (i, index) in [1_i32, 2, 0].into_iter().enumerate() {
        core.write(indices, 12 + 4 * i, index.to_le_bytes());
    }
    for (i, scale) in [1.1_f32, -0.0, -3.4].into_iter().enumerate() {
        core.write(mesh, 4 + 4 * i, scale.to_le_bytes());
        for j in 0..3 {
            core.write(
                points,
                j * 16 + i * 4,
                ((j * 3 + i + 1) as f32).to_le_bytes(),
            );
        }
    }
    core.write(core.stack - 112, 0, [0xaa; 112]);
    (core, cb)
}

#[cfg(test)]
#[test]
fn wheel_triangle_matches_translated_stack_frame() {
    let (mut core, cb) = wheel_fixture();
    let mut original = core.clone();
    original.f144(cb, 1, 1);
    core.wheel_triangle(cb, 1, 1);
    assert_eq!(original.stack, core.stack);
    assert!(original.heap == core.heap);
}

#[cfg(test)]
#[test]
fn cached_leaves_preserve_callback_order() {
    let (mut core, cb) = wheel_fixture();
    let (tree, start, end, pad, nodes) = (1408, 1584, 1600, 1616, 1680_i32);
    core.write(tree, 56, 2_i32.to_le_bytes());
    core.write(tree, 96, nodes.to_le_bytes());
    for i in 0..2_i32 {
        let node = nodes + 64 * i;
        for axis in [0, 4, 8] {
            core.write(node, axis, (-1_f32).to_le_bytes());
            core.write(node, 16 + axis, 1_f32.to_le_bytes());
        }
        core.write(node, 32, (-1_i32).to_le_bytes());
        core.write(node, 36, 1_i32.to_le_bytes());
        core.write(node, 40, i.to_le_bytes());
    }
    core.write(start, 4, 2_f32.to_le_bytes());
    core.write(end, 4, (-2_f32).to_le_bytes());
    for x in [0_f32, 0.25, -0.25] {
        core.write(start, 0, x.to_le_bytes());
        // Each callback leaves its triangle in the same stack frame. Replaying
        // the first leaf last or skipping the last leaf changes these bytes.
        core.write(core.stack - 80, 0, [0xaa; 80]);
        let mut original = core.clone();
        original.f151(tree, cb, start, end, pad, pad);
        core.raycast(tree, cb, start, end, pad, pad);
        assert_ne!(original.read::<80>(original.stack - 80, 0), [0xaa; 80]);
        assert!(original.heap == core.heap);
    }
}
