//! Compiled unchanged in two temporary source trees by benchmark_upstream.py.
//! Only the engine constructor differs. The original has no feature named native.
#![allow(unexpected_cfgs)]

use std::hint::black_box;
use std::io::{self, BufRead, Write};
use std::time::Instant;

use anyhow::{Result, bail};
use polysim::simulation::{PlayerController, PreparedTrack, SimulationWorker};

fn controls(name: &str, tick: usize) -> PlayerController {
    let mut input = PlayerController {
        up: true,
        ..Default::default()
    };
    if name == "grid" {
        // SpideyZac's benches/sim.rs::bench_multi_car, 16 cars, 500 ticks.
        input.up = tick > 10;
    } else if name == "mixed" {
        // Same mirrored steering sequence as examples/replays/mod.rs.
        let t = tick % 6_500;
        input.down = (3_900..4_500).contains(&t);
        input.up = !input.down;
        input.right = (1_200..1_600).contains(&t);
        input.left = (2_500..3_300).contains(&t);
        input.reset = t == 5_100;
        if tick % 13_000 >= 6_500 {
            std::mem::swap(&mut input.left, &mut input.right);
        }
    }
    input
}

fn main() -> Result<()> {
    #[cfg(not(feature = "native"))]
    let physics = {
        use polysim::physics::{PolyTrackPhysics, create_engine};
        let engine = create_engine();
        let (_, module) = PolyTrackPhysics::from_file(&engine, "physics.wasm")?;
        move || PolyTrackPhysics::from_module(&engine, &module)
    };
    #[cfg(polysim_decomp)]
    let physics = polysim::physics::DecompPhysics::new;
    #[cfg(all(feature = "native", not(polysim_decomp)))]
    let physics = polysim::physics::NativePhysics::new;

    let mut commands = io::stdin().lock().lines();
    let mut out = io::stdout().lock();
    while let Some(line) = commands.next().transpose()? {
        let parts: Vec<_> = line.split_whitespace().collect();
        let [name, file, ticks, cars] = parts[..] else {
            bail!("expected name, track, ticks and cars");
        };
        let ticks: usize = ticks.parse()?;
        let cars: u32 = cars.parse()?;
        let code = std::fs::read_to_string(file)?;
        let track = PreparedTrack::from_export_string(code.trim())?;
        let mut sim = SimulationWorker::new(physics()?, track.clone())?;
        sim.init()?;
        for id in 0..cars {
            sim.create_car(id)?;
        }
        let inputs: Vec<_> = (0..ticks).map(|t| controls(name, t)).collect();
        loop {
            let Some(cmd) = commands.next().transpose()? else {
                return Ok(());
            };
            if cmd == "next" {
                break;
            }
            if name == "clone" {
                let start = Instant::now();
                for _ in 0..ticks {
                    drop(black_box(black_box(&track).clone()));
                }
                writeln!(out, "{}", start.elapsed().as_nanos())?;
            } else {
                for id in 0..cars {
                    sim.reset_car(id)?;
                }
                match cmd.as_str() {
                    "verify" => {
                        for &input in &inputs {
                            for id in 0..cars {
                                sim.set_car_controls(id, input)?;
                                out.write_all(&sim.update_car_raw(id)?)?;
                            }
                        }
                    }
                    "run" => {
                        let start = Instant::now();
                        for &input in &inputs {
                            for id in 0..cars {
                                sim.set_car_controls(id, input)?;
                                black_box(sim.update_car(id)?);
                            }
                        }
                        writeln!(out, "{}", start.elapsed().as_nanos())?;
                    }
                    _ => bail!("expected verify, run or next"),
                }
            }
            out.flush()?;
        }
    }
    Ok(())
}
