//! Drive from start to finish in one native worker.
use std::time::Instant;

use anyhow::{Result, ensure};
use polysim::physics::DrivePhysics;
use polysim::simulation::{PlayerController, PreparedTrack, SimulationWorker};

fn main() -> Result<()> {
    let track = PreparedTrack::from_export_string(include_str!("winter-sprint.txt").trim())?;
    let mut sim = SimulationWorker::new(DrivePhysics::new()?, track)?;
    sim.init()?;
    sim.create_car(0)?;
    sim.set_car_controls(
        0,
        PlayerController {
            up: true,
            ..Default::default()
        },
    )?;

    let engine = if cfg!(polysim_decomp) {
        "optimized C++"
    } else {
        "native Rust"
    };
    let start = Instant::now();
    for tick in 1..=7_000 {
        let state = sim.update_car(0)?;
        if let Some(finish) = state.finish_frames {
            let ms = start.elapsed().as_secs_f64() * 1_000.0;
            ensure!(
                finish == 3_623 && tick == finish,
                "unexpected finish at {tick}"
            );
            println!(
                "Winter Sprint · {engine} · {tick} ticks · {:.3} s in game · {ms:.2} ms wall time · {:.1} km/h at finish",
                f64::from(finish) / 1_000.0,
                state.speed_kmh
            );
            return Ok(());
        }
    }
    anyhow::bail!("car did not finish")
}
