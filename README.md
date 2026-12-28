![PolySim+ — an orange PolyTrack car leads a cyan and a purple car through a banked forest turn at sunset](docs/images/polysim.webp)

# PolySim+ · 4.02× speedup

PolySim+ is a Rust library that runs PolyTrack physics without a browser or renderer. Give a car steering and throttle inputs, inspect every millisecond of a replay or rewind a turn to try a different racing line.

On an Apple M2, the bundled engine took **about a quarter of the time** [SpideyZac’s original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) needed to simulate the same six single-car PolyTrack replays.

Winter Sprint went from **14.41 ms** to **3.34 ms** of compute time. Both cars crossed the line at 3.623 seconds. Your leaderboard gain? **0.000 seconds.** Sorry, speedrunners.

[Trust me, bro benchmarks](#trust-me-bro-benchmarks) · [First drive](#first-drive) · [Your project](#use-polysim-in-another-project) · [What got faster](#what-got-faster) · [Replay telemetry](#read-a-replay) · [Rust example](#compare-two-turns-in-rust) · [API](docs/api.md) · [AI agents](AGENTS.md) · [Help](#troubleshooting)

<a id="single-car-benchmarks"></a>

## Trust me, bro benchmarks

PolySim+ used less compute time in **all 192 pairs**. We ran one car on one Apple M2 CPU thread. With identical inputs, both versions returned the same 227 bytes at every tick. [Raw timings](docs/benchmarks/bundled-release.json) · [Reproduce the benchmark](docs/single-car.md#single-car-results)

![Median compute time for one second of driving. PolySim+ needs less time on all six drives. High Bank drops from 12.99 ms to 3.55 ms.](docs/images/replay-times.svg)

The graph scales each replay’s median time to **1,000 ticks**, one second of driving. On High Bank, PolySim+ saves **9.44 ms** per simulated second, the largest gap of the six. The table shows times for the **full replays**.

| Drive | Original PolySim | PolySim+ | Speedup |
| --- | ---: | ---: | ---: |
| Winter Sprint | 14.41 ms | 3.34 ms | **4.31×** |
| Summer 1, full throttle | 3.75 ms | 0.84 ms | **4.45×** |
| Summer 1, barrier contact | 124.20 ms | 39.88 ms | **3.17×** |
| Summer 1, mixed controls | 211.16 ms | 47.76 ms | **4.44×** |
| High Bank | 51.96 ms | 14.21 ms | **3.66×** |
| Ramp Gap | 25.03 ms | 5.85 ms | **4.27×** |

Each row shows median times and the median of 32 paired speedups. The headline is the geometric mean of the six speedups. Desert Ridge sits this one out because original PolySim diverges from the game at tick 7,834. The [Rust-only benchmark](docs/performance.md#original-polysim-vs-this-fork) measured **1.59×** on the same six drives.

**How much does tuning PolyDecomp help?** Our build ran seven single-car drives **2.67×** as fast as stock PolyDecomp through the same Rust driver. On PolyDecomp’s own 220,000-step C++ test, including setup and output checks, it was **1.30×** as fast. [Methods and raw results](docs/single-car.md#against-stock-polydecomp)

## First drive

With Git installed, run these commands in a terminal. **Windows** users can run the Cargo command below in place of `./drive`. Prefer a browser? [Open a Codespace](https://codespaces.new/Yann1s2/polysim-fast) and run `./drive`.

```sh
git clone https://github.com/Yann1s2/polysim-fast.git
cd polysim-fast
./drive
```

**Apple Silicon Macs** run the included Winter Sprint demo offline. No Rust installation, C++ build or private repository access required. Expect two checkpoints, **3,623 ticks** and **216.8 km/h** at the finish.

**Every Cargo build** needs [Rust 1.94+](https://rustup.rs/) and [build tools](#troubleshooting), including on Apple Silicon. **Linux and Intel Macs** build the Rust engine through `./drive`. On **Windows** or to build the demo from source on any platform, run this in the cloned folder.

```sh
cargo run --locked --release --example drive
```

All platforms include the tracks and collision data. You don’t need a separate PolyDecomp checkout. The first Cargo build can take a few minutes. It downloads dependencies and the [396 KB physics module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) automatically, checks the module’s SHA-256 and compiles it to Rust. [Offline build options](docs/performance.md#save-the-translation)

### Use PolySim in another project

The [starter](starter) is an independent Rust app that uses the public Git dependency. Copy its folder anywhere or run these commands from your clone with Rust 1.94+ and a C toolchain.

```sh
cd starter
cargo run --release
cargo test --locked --release
```

Expect `Finished at tick 3623 | 216.8 km/h` and one passing test.

To try your own course, save a PolyTrack track export as plain text in `track.txt` next to the starter’s `Cargo.toml`. Run `cargo run --locked --release -- track.txt`. The driver holds the throttle and stops at the finish or after ten simulated seconds. Return to the repository root with `cd ..` for the examples below. [Add steering](starter/README.md#try-your-track) · [Choose an engine](#choose-an-engine) · [Run two cars](docs/api.md#two-cars-in-one-worker)

<details>
<summary>Start from an empty Rust project or add PolySim to your app</summary>

Run `cargo new --bin my-driver` and `cd my-driver`, or open your project. Use [Rust 1.94+](https://rustup.rs/) on every platform, including Apple Silicon. Add the two entries under the existing `[dependencies]` heading in `Cargo.toml`.

```toml
[dependencies]
anyhow = "1"
polysim = { git = "https://github.com/Yann1s2/polysim-fast.git" }
```

In a new project, put this in `src/main.rs` and run `cargo run --release`. In an existing app, save it as `examples/first.rs` and use `cargo run --release --example first`.

```rust
use polysim::{
    physics::NativePhysics,
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
    tracks::WINTER_SPRINT,
};

fn main() -> anyhow::Result<()> {
    let track = PreparedTrack::from_export_string(WINTER_SPRINT)?;
    let mut sim = SimulationWorker::new(NativePhysics::new()?, track)?;
    sim.init()?;
    sim.create_car(0)?;
    let gas = PlayerController {
        up: true,
        ..Default::default()
    };
    sim.set_car_controls(0, gas)?;
    let state = sim.advance_car(0, 3_623)?;
    let finish = state.finish_frames.ok_or_else(|| anyhow::anyhow!("No finish"))?;
    println!("Finished at tick {finish} | {:.1} km/h", state.speed_kmh);
    Ok(())
}
```

The [five sample tracks](src/tracks.rs) ship with the library. You can also copy [drive.rs](examples/drive.rs), [turns.rs](examples/turns.rs) or [search.rs](examples/search.rs) directly into your project. Keep your app’s generated `Cargo.lock` to reuse the same revision. [Migrating from the original PolySim](docs/api.md#migrating-from-the-original-polysim)

</details>

## What got faster

- **Four wheels, one search.** The wheels can now search the track together. Each wheel still checks its own triangles in the original order.
- **Fewer collision checks.** When the distance test proves a triangle is out of reach, the simulator skips the rest of that calculation. Close calls still get the full check.
- **Less wheel math.** The tire solver computes only the parts of the wheel rotation needed for grip. There’s no camera here to admire the rims.

### Choose an engine

| I want to… | Use | How it runs |
| --- | --- | --- |
| Replay one car as fast as possible | `DrivePhysics::new()?` | Bundled C++ on Apple Silicon (**4.02×** in the M2 benchmark), native Rust elsewhere. |
| Train an agent, rewind or compare inputs | `NativePhysics::new()?` | Rust on every platform. Supports snapshots and independent workers. The Rust-only single-car benchmark measured **1.59×** on the M2. |
| Load the original WASM at runtime | [Wasmtime](docs/api.md#migrating-from-the-original-polysim) | Opt in with the `wasmtime-backend` feature. |

The bundled C++ runtime serializes physics calls within one process and does not support snapshots. For parallel search, start with [this example](examples/search.rs). [Inside the engine](docs/single-car.md#what-changed)

## Read a replay

In the [Summer 1 telemetry test](tests/physics.rs), the car reaches **209.6 km/h at 3.673 s** and falls to 172.7 km/h one tick later. The driver is still on the throttle. Braking starts **226 ms later**.

The ten-second test covers 10,000 updates. Two different reset commands bring the car back to rest.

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
    let track = PreparedTrack::from_export_string(polysim::tracks::SUMMER_1)?;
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

## API at a glance

One tick is **1 ms**. Decode the track once with `PreparedTrack::from_export_string`, create the worker, call `init()` once, then `create_car(0)`. The five `PlayerController` buttons are `up`, `down`, `left`, `right` and `reset`. Each call to `set_car_controls` replaces all five buttons for that car. They stay pressed until you change them or recreate the car.

| What to read on `CarState` | Fields |
| --- | --- |
| Race and finish time | `has_started`, `frames`, `finish_frames` |
| Speed and direction | `speed_kmh`, `position`, `quaternion`, `steering` |
| Next target | `next_checkpoint_index`, `next_checkpoint_position`, `is_finishline_cp` |
| Contact with the track | `wheel_contacts`, `wheel_skid_info`, `collision_impulses` |

[All fields and controls](docs/api.md#carstate) · [Multiple cars](docs/api.md#two-cars-in-one-worker) · [Snapshots and search](docs/api.md#snapshots-and-parallel-search) · [Agent instructions](AGENTS.md)

## Replay accuracy

On five tracks, both engines matched all **227 bytes** of the original 0.6.3 worker output on **2,166,123 tested updates**. The tests include a million updates with irregular steering, braking and reset inputs held out of compiler training. [Reproduce the checks](docs/single-car.md#verify-the-outputs) or explore the [earlier collision benchmarks](docs/performance.md#benchmark-a-single-car).

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| Cargo is missing or the compiler is too old | Install [Rust](https://rustup.rs/), reopen the terminal and check `rustc --version` for 1.94 or later. With rustup, run `rustup update stable`. |
| A compiler or linker is missing | Install Xcode Command Line Tools on macOS, the C++ build tools and Windows SDK on Windows, or a C toolchain on Linux. On Debian and Ubuntu the packages are `build-essential`, `git` and `cmake`. |
| `ring` reports `MIN_STATIC_FEATURES` on an Apple Silicon VM | Run `export CARGO_BUILD_TARGET=aarch64-apple-darwin` in that terminal and retry. [Cargo](https://doc.rust-lang.org/cargo/reference/config.html#buildrustflags) then builds the host tools with the standard macOS CPU settings. |
| The first build cannot fetch the physics module | Download the [0.6.3 module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) and set `POLYSIM_WASM` to its absolute path. Cargo verifies its hash. [Offline instructions](docs/performance.md#save-the-translation) |
| A track fails to load | Use the plain v5 or v6 track export, remove surrounding whitespace with `code.trim()` and check for a start block. Try `polysim::tracks::WINTER_SPRINT` first. |
| The car never finishes | Many tracks require steering. Check `finish_frames` on every `update_car` and cap the number of ticks, as in the [starter](starter/src/main.rs). |
| A snapshot fails | Use `NativePhysics::new()?`. With Wasmtime, [load the verified bytes](docs/api.md#migrating-from-the-original-polysim) before taking a snapshot. |
| An older checkout cannot find `polysim::tracks` | Check that Cargo points to `Yann1s2/polysim-fast`. If you want to update your locked Git revision, run `cargo update -p polysim`. |

## Credits and license

[SpideyZac](https://github.com/SpideyZac) created [PolySim](https://github.com/SpideyZac/polysim) and the PolyDecomp engine behind the Apple Silicon runtime. [Kodub](https://www.kodub.com/) created [PolyTrack](https://kodub.itch.io/polytrack). This fork is unofficial.

[Apache 2.0 for PolySim](LICENSE) · [Native runtime notices](runtime/THIRD_PARTY_NOTICES.md) · [Demo notices](runtime/RUST_NOTICES.txt)

![A violet PolyTrack car follows the cyan and orange cars around a bend towards the setting sun](docs/images/last-light.webp)
