//! Feed one drive at a time to benches/compare_native.py. Keep both builds
//! warm and run them alternately. Only the physics loop is timed.
mod replays;

use std::io::{self, BufRead, Write};

use anyhow::{Result, bail};
#[cfg(polysim_decomp)]
use polysim::physics::DecompPhysics as DrivePhysics;
#[cfg(not(polysim_decomp))]
use polysim::physics::NativePhysics as DrivePhysics;
use polysim::simulation::{PlayerController, PreparedTrack};
use sha2::{Digest, Sha256};

fn main() -> Result<()> {
    let forward = PlayerController {
        up: true,
        ..Default::default()
    };
    let summer = include_str!("summer1.txt");
    let mut commands = io::stdin().lock().lines();
    for (name, code, ticks) in [
        ("winter", include_str!("winter-sprint.txt"), 3623),
        ("forward", summer, 1000),
        ("barrier", summer, 14500),
        ("mixed", summer, 26000),
        ("desert", include_str!("desert-ridge.txt"), 14000),
        ("bank", include_str!("high-bank.txt"), 4000),
        ("ramp", include_str!("ramp-gap.txt"), 5989),
    ] {
        let inputs = if name == "mixed" {
            (0..ticks).map(replays::mixed).collect()
        } else {
            vec![forward; ticks]
        };
        let track = PreparedTrack::from_export_string(code.trim())?;
        let mut sim = replays::worker(DrivePhysics::new()?, track)?;
        // Verify even the unused output bytes once, outside the timed loop.
        let mut hash = Sha256::new();
        for &input in &inputs {
            sim.set_car_controls(0, input)?;
            hash.update(sim.update_car_raw(0)?);
        }
        println!("{name} {ticks} {:x}", hash.finalize());
        io::stdout().flush()?;
        while let Some(line) = commands.next().transpose()? {
            match line.as_str() {
                "next" => break,
                "run" => println!("{}", replays::measure_ms(&mut sim, &inputs)?),
                _ => bail!("expected run or next"),
            }
            io::stdout().flush()?;
        }
    }
    Ok(())
}
