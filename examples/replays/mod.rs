//! Identical controls, setup and timing for both single-car benchmarks.
use std::{hint::black_box, time::Instant};

use anyhow::Result;
use polysim::simulation::{PlayerController, PreparedTrack, SimulationWorker};

pub fn worker(
    physics: impl Into<polysim::physics::PhysicsBackend>,
    track: PreparedTrack,
) -> Result<SimulationWorker> {
    let mut worker = SimulationWorker::new(physics, track)?;
    worker.init()?;
    worker.create_car(0)?;
    Ok(worker)
}

pub fn mixed(tick: usize) -> PlayerController {
    // Mirror each successive steering sequence. Reset here is a controller
    // input, distinct from deleting and recreating the car between samples.
    let t = tick % 6_500;
    let braking = (3_900..4_500).contains(&t);
    let mut input = PlayerController {
        up: !braking,
        right: (1_200..1_600).contains(&t),
        down: braking,
        left: (2_500..3_300).contains(&t),
        reset: t == 5_100,
    };
    if tick % 13_000 >= 6_500 {
        std::mem::swap(&mut input.left, &mut input.right);
    }
    input
}

pub fn measure_ms(worker: &mut SimulationWorker, inputs: &[PlayerController]) -> Result<f64> {
    worker.reset_car(0)?;
    let start = Instant::now();
    for &input in inputs {
        worker.set_car_controls(0, input)?;
        black_box(worker.update_car(0)?);
    }
    Ok(start.elapsed().as_secs_f64() * 1_000.0)
}
