![PolySim — three open-wheel cars entering a banked turn](docs/polysim.webp)

<p align="center">
  <strong>Run PolyTrack physics in native Rust, one millisecond at a time.</strong><br>
  <a href="#first-drive">First drive</a> ·
  <a href="#read-a-replay">Replay telemetry</a> ·
  <a href="#compare-two-turns-in-rust">Rust example</a> ·
  <a href="#trust-me-bro-benchmarks">Benchmarks</a> ·
  <a href="docs/performance.md#replay-checks">Replay checks</a>
</p>

# 1.59× faster replays

On an **Apple M2**, this fork beat [SpideyZac’s original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) in **192 of 192** single-car comparisons. The 1.59× speedup is the geometric mean across six drives with byte-identical physics output. Each ran on one thread.

## Trust me, bro benchmarks

| Test | Original (ms) | Fork (ms) | Ratio |
| --- | ---: | ---: | ---: |
| Winter Sprint | 15.22 | 9.67 | **1.57×** |
| Brake with the wall | 129.96 | 81.49 | **1.60×** |
| Steer, brake, panic, reset | 229.98 | 138.38 | **1.65×** |
| 16 cars, one brain cell | 33.28 | 20.13 | **1.63×** |

**Time saved on the track?** Exactly 0.000 seconds. Both versions finished Winter Sprint in 3.623 s. Only the CPU set a personal best.

**We almost put 187× in the headline.** Then we remembered that cloning a track 4,096 times is a terrible way to win a race. The original copies the buffers. This fork shares them. The headline excludes both this test and the 16-car grid.

Each time is a median of 32 runs. Speedups use the median of the paired ratios. We excluded Desert Ridge because the physics outputs diverged at tick 7,834.

[Full results and method](docs/performance.md#original-polysim-vs-this-fork) · [Raw timings](docs/upstream.json) · [Run it yourself](docs/performance.md#reproduce-the-comparison)

## First drive

**In your browser**, [open a GitHub Codespace](https://codespaces.new/Yann1s2/polysim-fast). The [dev container](.devcontainer/devcontainer.json) includes Rust and builds the first example during setup. In its terminal, run `cargo run --locked --release --example drive`.

**On your computer**, use [Rust 1.94 or newer](https://rustup.rs/) and Git.

```sh
git clone https://github.com/Yann1s2/polysim-fast.git
cd polysim-fast
cargo run --locked --release --example drive
```

The tracks and collision data are in the repository. Cargo installs the Rust dependencies. The first native build automatically fetches the [396 KB physics module from Kodub](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm), verifies its SHA-256 and translates it to Rust. The compiled example runs offline. See [build options](docs/performance.md#save-the-translation) for caching and offline builds.

The [Winter Sprint driver](examples/drive.rs) holds the throttle through two checkpoints and reads the state after every tick. The car crosses the line at **216.8 km/h** on tick **3,623**. That’s 3.623 seconds of driving. The wall time in your terminal measures how long your machine took to simulate it.

## Read a replay

![Summer 1 speed over ten seconds. The car peaks at 209.6 km/h, returns to rest twice and ends at 109.7 km/h.](docs/summer1.svg)

Look at the first drop in speed. The car reaches **209.6 km/h at 3.673 s** and falls to 172.7 km/h one tick later. The driver is still on the throttle. Braking starts **226 ms later**.

This [ten-second test drive](tests/physics.rs) records 10,000 updates. The input sequence explains why the trace falls all the way to zero twice.

| Time | What happens |
| --- | --- |
| 0–3.9 s | Hold the throttle. Steer right from 1.2 to 1.6 s, then left from 2.5 to 3.3 s. |
| 3.9–4.5 s | Release the throttle and brake for 600 ms. |
| 4.5–10 s | Accelerate again and keep the throttle down through both resets. |
| 5.1 s | Tap the reset control to respawn at the last checkpoint. |
| 6.5 s | Call `reset_car` to recreate the car at the start. |

## Compare two turns in Rust

How much speed do you gain by turning **25 milliseconds earlier** on Summer 1? Run the [two-turn comparison](examples/turns.rs) to drive to the corner once, save the car’s state and try both turns from the same point.

```sh
cargo run --locked --release --example turns
```

```rust
use polysim::{
    physics::NativePhysics,
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};

fn main() -> anyhow::Result<()> {
    let code = include_str!("summer1.txt");
    let track = PreparedTrack::from_export_string(code.trim())?;
    let mut sim = SimulationWorker::new(NativePhysics::new()?, track)?;
    sim.init()?;
    sim.create_car(0)?;

    let gas = PlayerController {
        up: true,
        ..Default::default()
    };
    let turn = PlayerController { right: true, ..gas };
    sim.set_car_controls(0, gas)?;
    sim.advance_car(0, 1_000)?;
    let entry = sim.snapshot()?;

    for delay in [25, 50] {
        sim.restore(&entry)?;
        sim.advance_car(0, delay)?;
        sim.set_car_controls(0, turn)?;
        sim.advance_car(0, 400)?;
        sim.set_car_controls(0, gas)?;
        let exit = sim.advance_car(0, 1_100 - delay)?;
        println!("Turn at {} ms → {:.2} km/h", 1_000 + delay, exit.speed_kmh);
    }
    Ok(())
}
```

Both attempts spend 400 ms steering right. The earlier turn gets 25 ms more time driving straight afterwards, so the comparison always happens at tick 2,500.

```text
Turn at 1025 ms → 156.45 km/h
Turn at 1050 ms → 156.42 km/h
```

### Try 16 timings in parallel

The [search example](examples/search.rs) shares the same snapshot across several workers. Each runs its own copy of the physics without opening a browser or drawing the track.

```sh
cargo run --locked --release --example search
```

The search tries delays from 25 to 400 ms in steps of 25 ms. It splits the work across up to four workers and returns the speeds in input order. Steering at **1,025 ms** gives the highest speed of the 16 at the measurement point. To optimize for a finish time, follow each attempt to the line with `update_car`.

Each saved heap and each live worker uses about **22.3 MiB** for one car on Summer 1. For short runs, [replaying the opening](docs/performance.md#search-from-a-snapshot) can cost less than copying the heap.

| Goal | Method |
| --- | --- |
| Read each tick or stop at the finish | `update_car` |
| Hold an input for a fixed duration | `advance_car` runs every tick and decodes the final state. |
| Rewind every car and its inputs | `snapshot` and `restore` |
| Compare independent runs | `evaluate` on a saved snapshot |

### Use PolySim in another project

Add PolySim to your `Cargo.toml`. Cargo handles the same setup when you use the library as a dependency.

```toml
[dependencies]
anyhow = "1"
polysim = { git = "https://github.com/Yann1s2/polysim-fast.git" }
```

To drive your own track, replace `include_str!("summer1.txt")` in the example with your PolyTrack export string or `std::fs::read_to_string("track.txt")?`.

## Earlier builds and replay accuracy

On an Apple M2, the collision changes reduced median CPU time by about **24% on Winter Sprint** and **20% during sustained barrier contact on Summer 1** compared with the [previous native build](https://github.com/Yann1s2/polysim-fast/commit/8f22080). The [single-car benchmarks](docs/performance.md#benchmark-a-single-car) report elapsed time and CPU time separately, with [raw measurements](docs/single-car.json) for all seven drives.

Across five tracks, all **227 bytes per update** matched the original 0.6.3 worker for **1,140,123 tested updates**. Run `cargo test --locked --release` for the regular checks. The [replay guide](docs/performance.md#replay-checks) covers the extra million-update stress test, byte comparisons and the optional Wasmtime backend.

## Credits and license

PolySim is an unofficial project based on [SpideyZac’s original work](https://github.com/SpideyZac/polysim). [PolyTrack](https://www.crazygames.com/game/polytrack) is by [Kodub](https://www.kodub.com/). The Rust code is available under the [Apache License 2.0](LICENSE). The original physics module and its generated translation stay on your machine.
