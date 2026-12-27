//! Native Rust implementation for the verified 0.6.2/0.6.3 physics build.
//! The generated methods execute directly. Integer offsets are retained so
//! that allocation order, object identities and pointer-keyed containers agree.
mod gjk;
mod raycast;
mod simplex;
mod support;
mod triangle;
use super::{
    AddTrackPartConfigArgs, CreateCarModelArgs, InitCarCollisionShapeArgs, UpdateCarModelArgs,
};
use anyhow::{Result, ensure};

/// A private native physics world. No Wasmtime instance or runtime file access.
pub struct NativePhysics {
    core: Core,
    failed: bool,
}

pub(super) struct NativeSnapshot(Core);

#[derive(Clone, Default)]
struct Core {
    heap: Vec<u8>,
    stack: i32,
    car_hull: Option<support::CarHull>,
    ray_cache: Box<raycast::RayCache>,
}

// Only the generated code uses these machine-oriented naming conventions,
// redundant conversions and deliberately unreachable paths.
#[allow(clippy::all, unused)]
mod translated {
    use super::Core;
    include!(concat!(env!("OUT_DIR"), "/physics.rs"));
}

impl Core {
    #[inline(always)]
    fn read<const N: usize>(&self, addr: i32, offset: usize) -> [u8; N] {
        let start = addr as u32 as usize + offset;
        self.heap[start..start + N].try_into().unwrap()
    }

    #[inline(always)]
    fn write<const N: usize>(&mut self, addr: i32, offset: usize, bytes: [u8; N]) {
        let start = addr as u32 as usize + offset;
        self.heap[start..start + N].copy_from_slice(&bytes);
    }

    // Grouped bounds checks give LLVM one repeated guard per record and
    // allow it to vectorize adjacent accesses. No unaligned pointer casts.
    #[inline(always)]
    fn read_span<const N: usize>(&self, addr: i32, offset: usize, end: usize) -> [u8; N] {
        let p = addr as u32 as usize;
        self.heap[p..p + end][offset..offset + N]
            .try_into()
            .unwrap()
    }

    #[inline(always)]
    fn write_span<const N: usize>(&mut self, addr: i32, offset: usize, end: usize, bytes: [u8; N]) {
        let p = addr as u32 as usize;
        self.heap[p..p + end][offset..offset + N].copy_from_slice(&bytes);
    }

    fn copy(&mut self, dest: usize, src: i32, n: usize) {
        let src = src as u32 as usize;
        self.heap.copy_within(src..src + n, dest);
    }

    fn fill(&mut self, dest: usize, byte: i32, n: usize) {
        self.heap[dest..dest + n].fill(byte as u8);
    }

    // Match the reference host callbacks. Growth is in whole 64 KiB pages.
    fn resize(&mut self, desired: i32) -> i32 {
        let desired = desired as u32 as usize;
        if desired > Self::MAX {
            return 0;
        }
        let len = desired.next_multiple_of(65536);
        if len > self.heap.len() {
            if self.heap.try_reserve(len - self.heap.len()).is_err() {
                return 0;
            }
            self.heap.resize(len, 0);
        }
        1
    }
    #[cold]
    fn throw_exception(&mut self, ptr: i32, _: i32, _: i32) {
        panic!("physics exception at {ptr:#x}")
    }
    #[cold]
    fn assert_fail(&mut self, _: i32, _: i32, line: i32, _: i32) {
        panic!("physics assertion at line {line}")
    }
    #[cold]
    fn abort(&mut self) {
        panic!("physics aborted")
    }
    fn notify_growth(&mut self) {}
    fn exit(&mut self, _: i32) {}
    fn now(&mut self) -> f64 {
        0.0
    }
    fn set_timeout(&mut self, _: i32, _: f64) -> i32 {
        0
    }
    fn fd_write(&mut self, _: i32, _: i32, _: i32, _: i32) -> i32 {
        0
    }
}

impl NativeSnapshot {
    pub(super) fn byte_len(&self) -> usize {
        self.0.heap.len()
    }
    pub(super) fn spawn(&self) -> Result<NativePhysics> {
        Ok(NativePhysics {
            core: self.0.clone(),
            failed: false,
        })
    }
}

impl NativePhysics {
    /// Initialize a fresh heap and run the physics constructors.
    pub fn new() -> Result<Self> {
        let mut world = Self {
            core: Core {
                heap: vec![0; Core::INITIAL],
                ..Default::default()
            },
            failed: false,
        };
        world.invoke(Core::initialize)?;
        Ok(world)
    }

    // Channel traps into the worker API. A partially mutated world cannot
    // run another step until the caller restores a valid snapshot.
    #[inline]
    fn invoke<T>(&mut self, call: impl FnOnce(&mut Core) -> T) -> Result<T> {
        ensure!(!self.failed, "native physics needs restore after a trap");
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| call(&mut self.core))).map_err(
            |e| {
                self.failed = true;
                let msg = e
                    .downcast_ref::<&str>()
                    .copied()
                    .or_else(|| e.downcast_ref::<String>().map(String::as_str));
                anyhow::anyhow!("native physics trap: {}", msg.unwrap_or("unknown"))
            },
        )
    }

    pub(super) fn snapshot(&mut self) -> Result<NativeSnapshot> {
        ensure!(!self.failed, "cannot snapshot a trapped physics instance");
        Ok(NativeSnapshot(self.core.clone()))
    }
    pub(super) fn restore(&mut self, saved: &NativeSnapshot) -> Result<()> {
        self.core.heap.clone_from(&saved.0.heap);
        self.core.stack = saved.0.stack;
        *self.core.ray_cache = Default::default();
        self.core.car_hull.clone_from(&saved.0.car_hull);
        self.failed = false;
        Ok(())
    }

    pub(super) fn alloc_bytes(&mut self, data: &[u8]) -> Result<i32> {
        let len = i32::try_from(data.len())?;
        let ptr = self.invoke(|c| c.malloc(len))?;
        ensure!(ptr != 0, "physics allocator exhausted");
        let p = ptr as u32 as usize;
        self.core
            .heap
            .get_mut(p..p + data.len())
            .ok_or_else(|| anyhow::anyhow!("allocation outside physics heap"))?
            .copy_from_slice(data);
        Ok(ptr)
    }

    pub(super) fn free_wasm(&mut self, ptr: i32) -> Result<()> {
        self.invoke(|c| c.free(ptr))
    }

    pub(super) fn wasm_slice(&self, ptr: i32, len: usize) -> Result<&[u8]> {
        let p = ptr as u32 as usize;
        self.core
            .heap
            .get(p..)
            .and_then(|rest| rest.get(..len))
            .ok_or_else(|| anyhow::anyhow!("read outside physics heap"))
    }

    pub(super) fn init_car_collision_shape(
        &mut self,
        (m, p, n): InitCarCollisionShapeArgs,
    ) -> Result<()> {
        self.invoke(|c| {
            *c.ray_cache = Default::default();
            c.init_car_collision_shape(m, p, n);
            c.car_hull = c.prepare_car_hull();
        })
    }

    pub(super) fn add_track_part_config(&mut self, args: AddTrackPartConfigArgs) -> Result<()> {
        let (id, p, n, det, cx, cy, cz, sx, sy, sz, start, x, y, z) = args;
        self.invoke(|c| {
            *c.ray_cache = Default::default();
            c.add_track_part_config(id, p, n, det, cx, cy, cz, sx, sy, sz, start, x, y, z)
        })
    }

    pub(super) fn create_car_model(&mut self, args: CreateCarModelArgs) -> Result<()> {
        let (id, mp, mn, mx, my, mz, tp, tn, x, y, z, qx, qy, qz, qw) = args;
        self.invoke(|c| {
            *c.ray_cache = Default::default();
            c.create_car_model(id, mp, mn, mx, my, mz, tp, tn, x, y, z, qx, qy, qz, qw)
        })
    }

    pub(super) fn delete_car_model(&mut self, id: i32) -> Result<()> {
        self.invoke(|c| {
            *c.ray_cache = Default::default();
            c.delete_car_model(id)
        })
    }

    pub(super) fn update_car_model(&mut self, args: UpdateCarModelArgs, ticks: u32) -> Result<()> {
        let (id, up, right, down, left, reset, out) = args;
        self.invoke(|c| {
            for _ in 0..ticks {
                c.update_car_model(id, up, right, down, left, reset, out);
            }
        })
    }

    pub(super) fn test_determinism(&mut self) -> Result<i32> {
        self.invoke(|c| {
            *c.ray_cache = Default::default();
            let result = c.test_determinism();
            *c.ray_cache = Default::default();
            result
        })
    }
}
