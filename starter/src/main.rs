//! Drive a built-in course or read a PolyTrack export from a text file.
use std::path::Path;

use anyhow::{Context, Result, ensure};
use polysim::{
    physics::NativePhysics,
    simulation::{CarState, PlayerController, PreparedTrack, SimulationWorker},
    tracks::WINTER_SPRINT,
};

fn full_throttle(_tick: u32) -> PlayerController {
    PlayerController {
        up: true,
        ..Default::default()
    }
}

fn drive(code: &str, controls: impl Fn(u32) -> PlayerController) -> Result<CarState> {
    let track = PreparedTrack::from_export_string(code.trim())
        .context("Expected a PolyTrack v5 or v6 track export in plain text")?;
    let mut sim = SimulationWorker::new(NativePhysics::new()?, track)?;
    sim.init()?;
    sim.create_car(0)?;

    let mut step = |tick| {
        sim.set_car_controls(0, controls(tick))?;
        sim.update_car(0)
    };

    // A car driving straight may miss the finish. Stop after ten simulated seconds.
    let mut state = step(0)?;
    for tick in 1..10_000 {
        if state.finish_frames.is_some() {
            break;
        }
        state = step(tick)?;
    }
    Ok(state)
}

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let path = args.next();
    ensure!(args.next().is_none(), "Usage: my-driver [track.txt]");
    let state = match path.as_deref() {
        Some(arg) if arg == "--help" || arg == "-h" => {
            println!(
                "Usage: my-driver [track.txt]\nDrive Winter Sprint or a track export for up to 10,000 ticks."
            );
            return Ok(());
        }
        Some(path) => {
            let code = std::fs::read_to_string(path)
                .with_context(|| format!("Could not read {}", Path::new(path).display()))?;
            drive(&code, full_throttle)?
        }
        None => drive(WINTER_SPRINT, full_throttle)?,
    };
    match state.finish_frames {
        Some(tick) => println!("Finished at tick {tick} | {:.1} km/h", state.speed_kmh),
        None => println!("No finish in 10000 ticks | {:.1} km/h", state.speed_kmh),
    }
    Ok(())
}

#[test]
fn winter_sprint() -> Result<()> {
    let state = drive(WINTER_SPRINT, full_throttle)?;
    assert_eq!(state.finish_frames, Some(3_623));
    assert_eq!(format!("{:.1}", state.speed_kmh), "216.8");
    Ok(())
}
