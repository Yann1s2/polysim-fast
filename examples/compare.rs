//! Compare one car on Summer 1 and Winter Sprint with identical inputs and decoded output.
//! Run `cargo run --release --features native,wasmtime-backend --example compare`.
//! Append `-- --check` for just the byte-for-byte verification.

use std::{hint::black_box, time::Instant};

use anyhow::{Context, Result, bail};
use polysim::{
    physics::{PolyTrackPhysics, create_engine},
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};

const WARMUPS: usize = 2;
const PAIRS: usize = 12;

fn worker(
    physics: impl Into<polysim::physics::PhysicsBackend>,
    track: PreparedTrack,
) -> Result<SimulationWorker> {
    let mut worker = SimulationWorker::new(physics, track)?;
    worker.init()?;
    worker.create_car(0)?;
    Ok(worker)
}

fn mixed(tick: usize) -> PlayerController {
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

fn verify(
    name: &str,
    inputs: &[PlayerController],
    wasm: &mut SimulationWorker,
    native: &mut SimulationWorker,
) -> Result<()> {
    for (i, &input) in inputs.iter().enumerate() {
        let tick = i + 1;
        wasm.set_car_controls(0, input)?;
        native.set_car_controls(0, input)?;
        let expected = wasm
            .update_car_raw(0)
            .with_context(|| format!("{name} tick {tick} in Wasmtime"))?;
        let actual = native
            .update_car_raw(0)
            .with_context(|| format!("{name} tick {tick} in native physics"))?;
        if let Some(offset) = expected.iter().zip(&actual).position(|(a, b)| a != b) {
            bail!(
                "{name} tick {tick}, byte offset {offset}, Wasmtime 0x{:02x}, native 0x{:02x}, input {input:?}",
                expected[offset],
                actual[offset],
            );
        }
    }
    println!(
        "{name:<12} all {} ticks matched ({} bytes)",
        inputs.len(),
        inputs.len() * 227,
    );
    Ok(())
}

fn measure_ms(worker: &mut SimulationWorker, inputs: &[PlayerController]) -> Result<f64> {
    worker.reset_car(0)?;
    let start = Instant::now();
    for &input in inputs {
        worker.set_car_controls(0, input)?;
        black_box(worker.update_car(0)?);
    }
    Ok(start.elapsed().as_secs_f64() * 1_000.0)
}

fn median(mut samples: [f64; PAIRS]) -> f64 {
    samples.sort_unstable_by(f64::total_cmp);
    (samples[(PAIRS - 1) / 2] + samples[PAIRS / 2]) * 0.5
}

fn benchmark(
    name: &str,
    inputs: &[PlayerController],
    wasm: &mut SimulationWorker,
    native: &mut SimulationWorker,
) -> Result<()> {
    let mut wasm_ms = [0.0; PAIRS];
    let mut native_ms = [0.0; PAIRS];
    let mut wins = 0;
    for round in 0..WARMUPS + PAIRS {
        // AB, BA pairs balance the effect of which backend runs first.
        let (w, n) = if round.is_multiple_of(2) {
            (measure_ms(wasm, inputs)?, measure_ms(native, inputs)?)
        } else {
            let n = measure_ms(native, inputs)?;
            (measure_ms(wasm, inputs)?, n)
        };
        if round >= WARMUPS {
            wasm_ms[round - WARMUPS] = w;
            native_ms[round - WARMUPS] = n;
            wins += usize::from(n < w);
        }
    }
    let w = median(wasm_ms);
    let n = median(native_ms);
    println!(
        "{name:<12} {:>6} ticks  Wasmtime {w:>8.3} ms  native {n:>8.3} ms  {:.3}×  native faster in {wins}/{PAIRS} pairs",
        inputs.len(),
        w / n,
    );
    Ok(())
}

fn main() -> Result<()> {
    let check_only = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [] => false,
        [arg] if arg == "--check" => true,
        _ => bail!("usage: compare [--check]"),
    };
    let track = PreparedTrack::from_export_string(include_str!("summer1.txt").trim())?;
    let engine = create_engine();
    let (physics, module) = PolyTrackPhysics::from_file(&engine, "physics.wasm")?;
    let mut wasm = worker(physics, track.clone())?;
    let mut native = worker(PolyTrackPhysics::native()?, track)?;
    let throttle = PlayerController {
        up: true,
        ..Default::default()
    };
    let drives = [
        ("forward", vec![throttle; 1_000]),
        // Straight ahead hits a barrier around tick 1,784 and stays in
        // contact for most of the second half of the reference drive.
        ("collisions", vec![throttle; 14_500]),
        ("mixed", (0..26_000).map(mixed).collect()),
    ];

    // Check every output byte, including the ID and unused tail, before
    // printing any timing claims. The measured pass uses only update_car.
    for (index, (name, inputs)) in drives.iter().enumerate() {
        if index != 0 {
            wasm.reset_car(0)?;
            native.reset_car(0)?;
        }
        verify(name, inputs, &mut wasm, &mut native)?;
    }
    // Winter Sprint ends at the original JavaScript worker's first finish tick.
    // Both engines run from a fresh start, without checkpoints being restored.
    let winter = PreparedTrack::from_export_string(include_str!("winter-sprint.txt").trim())?;
    let mut race_wasm = worker(
        PolyTrackPhysics::from_module(&engine, &module)?,
        winter.clone(),
    )?;
    let mut race_native = worker(PolyTrackPhysics::native()?, winter)?;
    let race = vec![throttle; 3_623];
    verify("winter", &race, &mut race_wasm, &mut race_native)?;
    if !check_only {
        println!("One car, median of {PAIRS} pairs after {WARMUPS} warmups, reset excluded");
        benchmark("winter", &race, &mut race_wasm, &mut race_native)?;
        for (name, inputs) in drives {
            benchmark(name, &inputs, &mut wasm, &mut native)?;
        }
    }
    Ok(())
}
