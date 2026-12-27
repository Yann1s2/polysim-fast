//! Try 16 steering timings from one shared run on Summer 1.

use std::time::Instant;

use polysim::{
    physics::PolyTrackPhysics,
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};

fn main() -> anyhow::Result<()> {
    #[cfg(feature = "native")]
    let physics = PolyTrackPhysics::native()?;
    #[cfg(not(feature = "native"))]
    let (physics, _) = PolyTrackPhysics::from_file(
        &polysim::physics::create_engine(),
        env!("POLYSIM_BUILD_WASM"),
    )?;
    let track = PreparedTrack::from_export_string(include_str!("summer1.txt").trim())?;
    let mut sim = SimulationWorker::new(physics, track)?;
    sim.init()?;
    sim.create_car(0)?;
    let forward = PlayerController {
        up: true,
        ..Default::default()
    };
    sim.set_car_controls(0, forward)?;
    sim.advance_car(0, 1000)?;
    let saved = sim.snapshot()?;

    // Every candidate gets the same 1,500 ticks after the snapshot.
    // Change only the start of the 400-tick right turn.
    let delays: Vec<u32> = (1..=16).map(|i| i * 25).collect();
    let start = Instant::now();
    let speeds = saved.evaluate(&delays, 4, |worker, &delay| {
        worker.advance_car(0, delay)?;
        worker.set_car_controls(
            0,
            PlayerController {
                right: true,
                ..forward
            },
        )?;
        worker.advance_car(0, 400)?;
        worker.set_car_controls(0, forward)?;
        Ok(worker.advance_car(0, 1100 - delay)?.speed_kmh)
    })?;
    let elapsed = start.elapsed();
    let best = speeds
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap();
    println!(
        "{} candidates in {elapsed:.1?}, {:.1} MiB per saved heap",
        delays.len(),
        saved.heap_bytes() as f64 / 1048576.0
    );
    println!(
        "Highest speed at tick 2500 was {:.2} km/h with steering at tick {}",
        best.1,
        1000 + delays[best.0]
    );
    Ok(())
}
