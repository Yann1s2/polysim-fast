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
//! This example selects native physics when both are enabled.
//!
//! ```no_run
//! use polysim::{
//!     physics::PolyTrackPhysics,
//!     simulation::{PlayerController, PreparedTrack, SimulationWorker},
//! };
//!
//! #[cfg(feature = "native")]
//! let physics = PolyTrackPhysics::native()?;
//! #[cfg(not(feature = "native"))]
//! let (physics, _) = PolyTrackPhysics::from_file(
//!     &polysim::physics::create_engine(), "physics.wasm",
//! )?;
//!
//! let code = std::fs::read_to_string("examples/summer1.txt")?;
//! let track = PreparedTrack::from_export_string(code.trim())?;
//! let mut worker = SimulationWorker::new(physics, track)?;
//! worker.init()?;
//! worker.create_car(0)?;
//! worker.set_car_controls(0, PlayerController { up: true, ..Default::default() })?;
//! let state = worker.advance_car(0, 1000)?;
//! println!("Speed after 1000 ticks is {:.1} km/h", state.speed_kmh);
//! # Ok::<(), anyhow::Error>(())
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
