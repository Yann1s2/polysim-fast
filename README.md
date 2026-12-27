![PolySim — three open-wheel cars entering a banked turn](docs/polysim.webp)

# PolySim Fast

With **PolyDecomp** enabled, PolySim Fast ran single-car replays **nearly four times as fast as [the original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc)**.

Across six PolyTrack drives on an Apple M2, we measured a **3.95× speedup**. That’s about a quarter of the computing time for the same drive.

On Winter Sprint, both versions crossed the finish line at **3.623 seconds** in the game. Simulating that drive took **14.68 ms** with the original PolySim and **3.45 ms** with PolyDecomp.

<p align="center">
  <a href="#first-drive">First drive</a> ·
  <a href="#read-a-replay">Replay telemetry</a> ·
  <a href="#compare-two-turns-in-rust">Rust example</a> ·
  <a href="#single-car-benchmarks">Benchmarks</a> ·
  <a href="docs/single-car.md#verify-the-outputs">Replay checks</a>
</p>

- **[Native Rust](#first-drive)** is the default. It supports snapshots and parallel input search. The [earlier benchmark](docs/performance.md#original-polysim-vs-this-fork) measured **1.59×**.
- **[PolyDecomp](docs/single-car.md#run-a-drive)** is the optional Rust + C++ build used for the **3.95×** result. It needs access to a separate private repository. It runs locally and does not support snapshots.

<a id="trust-me-bro-benchmarks"></a>

## Single-car benchmarks

Both versions used one CPU thread. The PolyDecomp build finished faster in **all 192 paired runs** across six drives.

| Drive | Original | With PolyDecomp | Speedup |
| --- | ---: | ---: | ---: |
| Winter Sprint to finish | 14.68 ms | 3.45 ms | **4.24×** |
| Summer 1, full throttle | 3.73 ms | 0.85 ms | **4.40×** |
| Summer 1, barrier contact | 119.34 ms | 38.62 ms | **3.09×** |
| Summer 1, mixed controls | 206.39 ms | 47.53 ms | **4.35×** |
| High Bank, oblique impact | 51.68 ms | 14.26 ms | **3.62×** |
| Ramp Gap to finish | 22.36 ms | 5.34 ms | **4.19×** |

Each row shows median times and the median of 32 paired ratios. The **3.95×** figure is the geometric mean of the six ratios. Desert Ridge is excluded because the original simulator diverges from the game at tick 7,834. The 5× goal is still open.

[Run the benchmark](docs/single-car.md#single-car-results) · [Raw timings](docs/single-car-release.json) · [Physics checks](docs/single-car.md#verify-the-outputs)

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

### Run the faster build

On Apple Silicon, start with the [PolyDecomp prerequisites and pinned revision](docs/single-car.md#run-a-drive). The first command trains the compiler and checks the results against recorded game outputs.

```sh
sh tools/build_profiled.sh /absolute/path/to/polydecomp
POLYSIM_DECOMP_LIB="$PWD/target/polydecomp-pgo/lib" cargo run --locked --release --example drive
```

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

<details>
<summary>Show the Rust example</summary>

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

</details>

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

## Replay accuracy

On five tracks, both engines matched all **227 bytes** of the original 0.6.3 worker output on **2,166,123 tested updates**. The tests include a million updates with irregular steering, braking and reset inputs held out of compiler training. [Reproduce the checks](docs/single-car.md#verify-the-outputs) or explore the [earlier collision benchmarks](docs/performance.md#benchmark-a-single-car).

## Credits and license

PolySim is an unofficial project based on [SpideyZac’s original work](https://github.com/SpideyZac/polysim). [PolyTrack](https://www.crazygames.com/game/polytrack) is by [Kodub](https://www.kodub.com/). The Rust code is available under the [Apache License 2.0](LICENSE). The optional [PolyDecomp engine](https://github.com/SpideyZac/polydecomp) is a separate project by SpideyZac. Its source, the original game files and generated physics code stay on your machine.
