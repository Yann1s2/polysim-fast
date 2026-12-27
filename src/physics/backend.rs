//! Dispatch complete worker operations. A batch of ticks stays in one backend.

use anyhow::Result;

#[cfg(feature = "native")]
use super::native::{NativePhysics, NativeSnapshot};
use super::{
    AddTrackPartConfigArgs, CreateCarModelArgs, InitCarCollisionShapeArgs, UpdateCarModelArgs,
};
#[cfg(feature = "wasmtime-backend")]
use super::{Exports, PhysicsSnapshot, PolyTrackPhysics};

/// Physics instance accepted by [`SimulationWorker::new`](crate::simulation::SimulationWorker::new).
/// Pass the loaded instance directly. The worker converts it into this type.
pub struct PhysicsBackend(Backend);

#[cfg(polysim_decomp)]
impl From<super::DecompPhysics> for PhysicsBackend {
    fn from(sim: super::DecompPhysics) -> Self {
        Self(Backend::Decomp(Box::new(sim)))
    }
}

enum Backend {
    #[cfg(polysim_decomp)]
    Decomp(Box<super::DecompPhysics>),
    #[cfg(feature = "wasmtime-backend")]
    Wasmtime(Box<WasmtimeInstance>),
    #[cfg(feature = "native")]
    Native(NativePhysics),
}

#[cfg(feature = "wasmtime-backend")]
struct WasmtimeInstance {
    physics: PolyTrackPhysics,
    exports: Exports,
}

#[cfg(feature = "wasmtime-backend")]
impl From<PolyTrackPhysics> for PhysicsBackend {
    fn from(physics: PolyTrackPhysics) -> Self {
        let exports = physics.exports();
        Self(Backend::Wasmtime(Box::new(WasmtimeInstance {
            physics,
            exports,
        })))
    }
}

#[cfg(feature = "native")]
impl From<NativePhysics> for PhysicsBackend {
    fn from(physics: NativePhysics) -> Self {
        Self(Backend::Native(physics))
    }
}

#[cfg(feature = "native")]
impl super::PolyTrackPhysics {
    /// Create a fresh instance of the physics engine compiled into this binary.
    pub fn native() -> Result<NativePhysics> {
        NativePhysics::new()
    }
}

pub(crate) struct BackendSnapshot(Snapshot);

enum Snapshot {
    #[cfg(feature = "wasmtime-backend")]
    Wasmtime(PhysicsSnapshot),
    #[cfg(feature = "native")]
    Native(NativeSnapshot),
}

impl BackendSnapshot {
    pub(crate) fn spawn(&self) -> Result<PhysicsBackend> {
        match &self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Snapshot::Wasmtime(saved) => Ok(saved.spawn()?.into()),
            #[cfg(feature = "native")]
            Snapshot::Native(saved) => Ok(saved.spawn()?.into()),
        }
    }

    pub(crate) fn byte_len(&self) -> usize {
        match &self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Snapshot::Wasmtime(saved) => saved.byte_len(),
            #[cfg(feature = "native")]
            Snapshot::Native(saved) => saved.byte_len(),
        }
    }
}

// These exports all take one typed argument tuple and return no value.
macro_rules! export {
    ($name:ident, $args:ty) => {
        pub(crate) fn $name(&mut self, args: $args) -> Result<()> {
            match &mut self.0 {
                #[cfg(feature = "wasmtime-backend")]
                Backend::Wasmtime(w) => w.physics.call(&w.exports.$name, args).map_err(Into::into),
                #[cfg(feature = "native")]
                Backend::Native(n) => n.$name(args),
                #[cfg(polysim_decomp)]
                Backend::Decomp(_) => anyhow::bail!("unexpected heap export on local C++ backend"),
            }
        }
    };
}

impl PhysicsBackend {
    #[cfg(polysim_decomp)]
    pub(crate) fn decomp(&mut self) -> Option<&mut super::DecompPhysics> {
        if let Backend::Decomp(sim) = &mut self.0 {
            Some(sim)
        } else {
            None
        }
    }

    pub(crate) fn allocate_state(&mut self) -> Result<i32> {
        use anyhow::Context;
        #[cfg(polysim_decomp)]
        if self.decomp().is_some() {
            return Ok(0);
        }
        self.alloc_bytes(&[0; 227])
            .context("allocate shared car state buffer")
    }
    export!(init_car_collision_shape, InitCarCollisionShapeArgs);
    export!(add_track_part_config, AddTrackPartConfigArgs);
    export!(create_car_model, CreateCarModelArgs);
    pub(crate) fn delete_car_model(&mut self, id: i32) -> Result<()> {
        match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => w
                .physics
                .call(&w.exports.delete_car_model, id)
                .map_err(Into::into),
            #[cfg(feature = "native")]
            Backend::Native(n) => n.delete_car_model(id),
            #[cfg(polysim_decomp)]
            Backend::Decomp(n) => n.delete_car_model(id),
        }
    }

    #[inline]
    pub(crate) fn update_car_model(&mut self, args: UpdateCarModelArgs, ticks: u32) -> Result<()> {
        match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => {
                for _ in 0..ticks {
                    w.physics.call(&w.exports.update_car_model, args)?;
                }
                Ok(())
            }
            #[cfg(feature = "native")]
            Backend::Native(n) => n.update_car_model(args, ticks),
            #[cfg(polysim_decomp)]
            Backend::Decomp(n) => n.update_car_model(args, ticks),
        }
    }

    pub(crate) fn test_determinism(&mut self) -> Result<i32> {
        match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => w
                .physics
                .call(&w.exports.test_determinism, ())
                .map_err(Into::into),
            #[cfg(feature = "native")]
            Backend::Native(n) => n.test_determinism(),
            #[cfg(polysim_decomp)]
            Backend::Decomp(n) => n.test_determinism(),
        }
    }

    pub(crate) fn alloc_bytes(&mut self, data: &[u8]) -> Result<i32> {
        match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => w.physics.alloc_bytes(data).map_err(Into::into),
            #[cfg(feature = "native")]
            Backend::Native(n) => n.alloc_bytes(data),
            #[cfg(polysim_decomp)]
            Backend::Decomp(_) => anyhow::bail!("C++ backend does not allocate a linear heap"),
        }
    }

    pub(crate) fn free_wasm(&mut self, ptr: i32) -> Result<()> {
        match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => w.physics.free_wasm(ptr).map_err(Into::into),
            #[cfg(feature = "native")]
            Backend::Native(n) => n.free_wasm(ptr),
            #[cfg(polysim_decomp)]
            Backend::Decomp(_) => anyhow::bail!("C++ backend does not allocate a linear heap"),
        }
    }

    #[inline]
    pub(crate) fn wasm_slice(&self, ptr: i32, len: usize) -> Result<&[u8]> {
        match &self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => w.physics.wasm_slice(ptr, len).map_err(Into::into),
            #[cfg(feature = "native")]
            Backend::Native(n) => n.wasm_slice(ptr, len),
            #[cfg(polysim_decomp)]
            Backend::Decomp(n) => n
                .output
                .get(ptr as usize..)
                .and_then(|b| b.get(..len))
                .ok_or_else(|| anyhow::anyhow!("read outside state buffer")),
        }
    }

    pub(crate) fn snapshot(&mut self) -> Result<BackendSnapshot> {
        Ok(BackendSnapshot(match &mut self.0 {
            #[cfg(feature = "wasmtime-backend")]
            Backend::Wasmtime(w) => Snapshot::Wasmtime(w.physics.snapshot()?),
            #[cfg(feature = "native")]
            Backend::Native(n) => Snapshot::Native(n.snapshot()?),
            #[cfg(polysim_decomp)]
            Backend::Decomp(_) => anyhow::bail!("snapshots require the Rust or Wasmtime backend"),
        }))
    }

    pub(crate) fn restore(&mut self, saved: &BackendSnapshot) -> Result<()> {
        match (&mut self.0, &saved.0) {
            #[cfg(feature = "wasmtime-backend")]
            (Backend::Wasmtime(w), Snapshot::Wasmtime(s)) => {
                w.physics.restore(s)?;
                // Restoring after heap growth can replace the entire store.
                w.exports = w.physics.exports();
                Ok(())
            }
            #[cfg(feature = "native")]
            (Backend::Native(n), Snapshot::Native(s)) => n.restore(s),
            #[cfg(any(polysim_decomp, all(feature = "native", feature = "wasmtime-backend")))]
            _ => anyhow::bail!("snapshot belongs to a different physics backend"),
        }
    }
}

#[cfg(all(test, feature = "native", feature = "wasmtime-backend"))]
#[test]
#[ignore = "requires the original physics.wasm"]
fn snapshots_cannot_cross_backends() -> Result<()> {
    let (physics, _) =
        PolyTrackPhysics::from_file(&super::create_engine(), env!("POLYSIM_BUILD_WASM"))?;
    let mut wasm = PhysicsBackend::from(physics);
    let mut native = PhysicsBackend::from(PolyTrackPhysics::native()?);
    let wasm_snapshot = wasm.snapshot()?;
    let native_snapshot = native.snapshot()?;
    assert!(wasm.restore(&native_snapshot).is_err());
    assert!(native.restore(&wasm_snapshot).is_err());
    wasm.restore(&wasm_snapshot)?;
    native.restore(&native_snapshot)?;
    Ok(())
}
