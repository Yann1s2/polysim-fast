![PolySim — headless physics in Rust](docs/polysim.svg)

Run a [PolyTrack](https://kodub.itch.io/polytrack) replay one millisecond at a time. This fork of [SpideyZac’s PolySim](https://github.com/SpideyZac/polysim) compiles the physics to **native Rust**. A single car runs on one CPU thread. You can also save a corner entry and test different steering inputs in parallel.

[Single drive](examples/drive.rs) · [Input search](examples/search.rs) · [Benchmarks](docs/performance.md) · [Replay checks](docs/performance.md#replay-checks) · [License](LICENSE)

On an Apple M2, the new collision code used **24% less CPU time** on Winter Sprint from start to finish and **20% less** during sustained barrier contact on Summer 1. [Single-car measurements](docs/performance.md#benchmark-a-single-car) compare against the preceding Rust build and include resetting the car.

For one car, the optional [profiled PolyDecomp build](docs/polydecomp.md) finished Winter Sprint in **5.97 ms** on an Apple M2. The original PolySim took **15.49 ms** and the default Rust engine took **9.93 ms** in the same comparison. The C++ backend needs a separate checkout and does not support snapshots.

## Drive Winter Sprint

Install [Rust 1.94+](https://rustup.rs/) and save the [original 0.6.3 physics module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) as `physics.wasm` in the repository root. The first build verifies the file and translates it locally. The resulting executable needs no game files or WASM runtime.

```sh
cargo run --locked --release --example drive
cargo run --locked --release --example search
```

The first example crosses two checkpoints and finishes on tick **3,623**. The second tries 16 steering timings on Summer 1 from a shared snapshot.

## Use it in Rust

Add the dependency and set `POLYSIM_WASM` to the absolute path of your module when building.

```toml
[dependencies]
polysim = { git = "https://github.com/Yann1s2/polysim-fast.git" }
```

```rust
use polysim::{physics::NativePhysics, simulation::*};

let code = std::fs::read_to_string("track.txt")?;
let track = PreparedTrack::from_export_string(code.trim())?;
let mut sim = SimulationWorker::new(NativePhysics::new()?, track)?;
sim.init()?;
sim.create_car(0)?;
sim.set_car_controls(0, PlayerController { up: true, ..Default::default() })?;
let state = sim.advance_car(0, 1_000)?;
```

Use `update_car` for every tick, `advance_car` for the final state, or `snapshot` and `restore` to rewind the entire worker.

![Summer 1 speed, throttle, steering, braking and resets over 10 seconds](docs/summer1.svg)

All 227 bytes per update matched the original 0.6.3 JavaScript worker across [1,140,123 tested updates](docs/performance.md#replay-checks) on five tracks, including jumps, barrier impacts and respawns. The original game files and the generated translation stay local.
