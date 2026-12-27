//! Choose the physics engine for a [`SimulationWorker`](crate::simulation::SimulationWorker).
//!
//! # Single-car replays
//!
//! With the default features, use `DrivePhysics` for single-car replay speed.
//! It selects the bundled runtime on Apple Silicon and native Rust elsewhere.
//! Choose `NativePhysics` explicitly for snapshots and parallel search.
//!
//! # Native Rust
//!
//! The default `native` feature uses the original 0.6.2/0.6.3 physics file at build time.
//! The build script fetches the pinned module into Cargo’s build directory once
//! if no local module or pretranslated source is available. To supply the module
//! offline, use `physics.wasm` in the crate directory or set `POLYSIM_WASM` to its
//! absolute path. The resulting binary runs without loading the file again.
//!
//! ```no_run
//! # #[cfg(feature = "native")]
//! # {
//! use polysim::physics::PolyTrackPhysics;
//!
//! let physics = PolyTrackPhysics::native()?;
//! # }
//! # Ok::<(), anyhow::Error>(())
//! ```
//!
//! # Wasmtime
//!
//! With `wasmtime-backend`, compile the module once and reuse it for
//! independent workers. Each instance owns its own memory.
//!
//! ```no_run
//! # #[cfg(feature = "wasmtime-backend")]
//! # {
//! use polysim::physics::{PolyTrackPhysics, create_engine};
//!
//! let engine = create_engine();
//! let (first, module) = PolyTrackPhysics::from_file(&engine, "physics.wasm")?;
//! let second = PolyTrackPhysics::from_module(&engine, &module)?;
//! # }
//! # Ok::<(), anyhow::Error>(())
//! ```
//!
//! To [save a worker](crate::simulation::SimulationWorker::snapshot), use native
//! physics or load the verified bytes through `from_file` or `from_bytes`.
//! A precompiled Wasmtime module alone lacks the original bytes needed for
//! verification. Use [`SimulationSnapshot::spawn`](crate::simulation::SimulationSnapshot::spawn)
//! to start additional workers that can also take snapshots.

#[cfg(feature = "wasmtime-backend")]
mod engine;
mod error;
mod exports;
#[cfg(feature = "wasmtime-backend")]
mod host;
#[cfg(feature = "wasmtime-backend")]
mod instance;

#[cfg(feature = "wasmtime-backend")]
pub use engine::create_engine;
pub use error::PhysicsError;
pub use exports::{
    AddTrackPartConfigArgs, CreateCarModelArgs, InitCarCollisionShapeArgs, UpdateCarModelArgs,
};
#[cfg(feature = "wasmtime-backend")]
pub use host::HostState;
#[cfg(feature = "wasmtime-backend")]
pub use instance::{PhysicsLinker, PolyTrackPhysics, create_linker};

#[cfg(feature = "wasmtime-backend")]
pub(crate) use instance::PhysicsSnapshot;

#[cfg(polysim_decomp)]
mod decomp;
#[cfg(polysim_decomp)]
pub use decomp::DecompPhysics;
/// Single-car engine selected at build time. Use NativePhysics for snapshots.
#[cfg(polysim_decomp)]
pub use decomp::DecompPhysics as DrivePhysics;
/// Single-car engine on targets without a bundled or custom runtime.
#[cfg(all(feature = "native", not(polysim_decomp)))]
pub use native::NativePhysics as DrivePhysics;
mod backend;
pub(crate) use backend::BackendSnapshot;
pub use backend::PhysicsBackend;
#[cfg(feature = "wasmtime-backend")]
pub use exports::Exports;
#[cfg(feature = "native")]
mod native;
#[cfg(feature = "native")]
pub use native::NativePhysics;
#[cfg(all(feature = "native", not(feature = "wasmtime-backend")))]
pub use native::NativePhysics as PolyTrackPhysics;
