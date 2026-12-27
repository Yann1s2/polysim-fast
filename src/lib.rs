//! Headless PolyTrack simulation for replays, input search and AI training.
//!
//! Choose a [physics backend](physics), decode a track once with
//! [`PreparedTrack`](simulation::PreparedTrack), then drive one or more cars
//! with a [`SimulationWorker`](simulation::SimulationWorker).
//!
//! # A first run on Summer 1
//!
//! The default `native` feature compiles the verified physics to Rust at build time.
//! The `wasmtime-backend` feature lets you load the module at runtime.
//! [`PhysicsBackend::for_search`](physics::PhysicsBackend::for_search) selects
//! native Rust whenever available. The [example tracks](tracks) come with the library.
//!
//! ```no_run
//! use polysim::{
//!     physics::PhysicsBackend,
//!     simulation::{PlayerController, PreparedTrack, SimulationWorker},
//! };
//!
//! fn main() -> anyhow::Result<()> {
//!     let track = PreparedTrack::from_export_string(polysim::tracks::SUMMER_1)?;
//!     let mut worker = SimulationWorker::new(PhysicsBackend::for_search()?, track)?;
//!     worker.init()?;
//!     worker.create_car(0)?;
//!     worker.set_car_controls(0, PlayerController { up: true, ..Default::default() })?;
//!     let state = worker.advance_car(0, 1_000)?;
//!     println!("Speed after 1000 ticks is {:.1} km/h", state.speed_kmh);
//!     Ok(())
//! }
//! ```
//!
//! Use [`update_car`](simulation::SimulationWorker::update_car) to inspect every
//! tick or [`advance_car`](simulation::SimulationWorker::advance_car) to hold
//! the same inputs and read just the final state. The [simulation module](simulation)
//! shows how to compare several steering choices from a shared starting point.

#[cfg(not(any(feature = "native", feature = "wasmtime-backend")))]
compile_error!("enable either native or wasmtime-backend");

pub mod data_reader;
pub mod physics;
pub mod simulation;
pub mod tracks;
