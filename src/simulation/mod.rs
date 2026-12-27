//! Run cars on a prepared track and compare input sequences.
//!
//! Create a [`SimulationWorker`] with either [physics backend](crate::physics).
//! Call [`init`](SimulationWorker::init) once, then [create a car](SimulationWorker::create_car)
//! for each ID you want to drive. Each car keeps its own [`PlayerController`]
//! until you change its inputs or recreate it.
//!
//! # Compare three steering choices
//!
//! Start with an initialised worker containing car 0. Drive straight for
//! 1,000 ticks, then evaluate left, straight and right for 400 ticks each.
//! Every candidate starts at the same snapshot. The original worker stays
//! at the point where the snapshot was taken.
//!
//! ```no_run
//! use polysim::simulation::{PlayerController, SimulationWorker};
//!
//! fn compare(worker: &mut SimulationWorker) -> anyhow::Result<Vec<[f32; 3]>> {
//!     let forward = PlayerController { up: true, ..Default::default() };
//!     worker.set_car_controls(0, forward)?;
//!     worker.advance_car(0, 1000)?;
//!     let saved = worker.snapshot()?;
//!     let choices = [
//!         PlayerController { left: true, ..forward },
//!         forward,
//!         PlayerController { right: true, ..forward },
//!     ];
//!     saved.evaluate(&choices, 3, |branch, &input| {
//!         branch.set_car_controls(0, input)?;
//!         Ok(branch.advance_car(0, 400)?.position)
//!     })
//! }
//! ```
//!
//! [`SimulationSnapshot::evaluate`] returns results in input order. For repeated
//! single runs, use [`SimulationWorker::restore`] to rewind an existing worker.

mod car_state;
mod prepared;
mod track;
mod types;
mod worker;

pub use car_state::{CarState, CollisionImpulses, WheelContact};
pub use prepared::PreparedTrack;
pub use types::{PlayerController, StartTransform};
pub use worker::{SimulationSnapshot, SimulationWorker};
