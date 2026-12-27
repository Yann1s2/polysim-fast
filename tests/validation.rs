//! Driving inputs excluded from PGO training. Recreate the byte streams with
//! node tools/reference.mjs <game-directory> --validation.
#![cfg(feature = "native")]

#[cfg(polysim_decomp)]
use polysim::physics::DecompPhysics as DrivePhysics;
#[cfg(not(polysim_decomp))]
use polysim::physics::NativePhysics as DrivePhysics;

use polysim::simulation::{PlayerController, PreparedTrack, SimulationWorker};
use sha2::{Digest, Sha256};

#[allow(dead_code)]
#[path = "../examples/replays/mod.rs"]
mod replays;
#[allow(dead_code)]
#[path = "support/traces.rs"]
mod traces;

fn drive(
    name: &str,
    code: &str,
    ticks: usize,
    mut control: impl FnMut(usize) -> PlayerController,
) -> anyhow::Result<String> {
    let track = PreparedTrack::from_export_string(code.trim())?;
    let mut sim: SimulationWorker = replays::worker(DrivePhysics::new()?, track)?;
    let mut trace = traces::Trace::new(name)?;
    for tick in 0..ticks {
        sim.set_car_controls(0, control(tick))?;
        trace.push(sim.update_car_raw(0)?);
    }
    Ok(trace.finish())
}

#[test]
#[ignore = "additional million updates, generate raw traces with --validation"]
fn held_out_drives() -> anyhow::Result<()> {
    let tracks = [
        include_str!("../examples/summer1.txt"),
        traces::SPRINT,
        traces::DESERT,
        include_str!("../examples/high-bank.txt"),
        include_str!("../examples/ramp-gap.txt"),
    ];
    let mut digest = Sha256::new();
    for run in 0..20 {
        let mut bits = 0x7f4a_7c15_u32.wrapping_mul(run as u32 + 1);
        let mut next = 0;
        let hash = drive(
            &format!("validation-{run}"),
            tracks[run % tracks.len()],
            50_000,
            |tick| {
                let change = tick == next;
                if change {
                    bits = bits.wrapping_mul(22_695_477).wrapping_add(1);
                    next += 1 + ((bits >> 12) & 511) as usize;
                }
                PlayerController {
                    up: bits >> 29 >= 2,
                    down: (bits >> 26) & 7 == 0,
                    right: (bits >> 24) & 3 == 1,
                    left: (bits >> 22) & 3 == 1,
                    reset: change && (bits >> 6) & 63 == 0,
                }
            },
        )?;
        digest.update(hash.as_bytes());
    }
    assert_eq!(
        format!("{:x}", digest.finalize()),
        "7201921bd782b35dee863dadb6e04dc5205899e67f0df4442e5c7207dccf9d01"
    );
    Ok(())
}

#[test]
#[ignore = "generate raw traces with --validation"]
fn benchmark_mixed_controls() -> anyhow::Result<()> {
    assert_eq!(
        drive(
            "benchmark-mixed",
            include_str!("../examples/summer1.txt"),
            26_000,
            replays::mixed
        )?,
        "11ebfb5d0c564efd37ab984664b4e4adb02b622549351b74d457e79ff7e6f97b"
    );
    Ok(())
}
