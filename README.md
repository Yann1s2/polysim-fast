![PolySim — headless physics in Rust](docs/polysim.svg)

Run a [PolyTrack](https://kodub.itch.io/polytrack) replay one millisecond at a time. This fork of [SpideyZac’s PolySim](https://github.com/SpideyZac/polysim) compiles the physics to **native Rust**. A single car runs on one CPU thread. You can also save a corner entry and test different steering inputs in parallel.

[Single drive](examples/drive.rs) · [Input search](examples/search.rs) · [Benchmarks](docs/performance.md) · [Replay checks](docs/performance.md#replay-checks) · [License](LICENSE)

In [single-car tests](docs/performance.md#benchmark-a-single-car) on an Apple M2, native Rust ran **1.13×** as fast as Wasmtime from start to finish on Winter Sprint and **1.26×** as fast during prolonged barrier contact on Summer 1.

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

All 227 bytes matched the original JavaScript worker across [130,123 tested updates](tests/physics.rs) on Summer 1, Winter Sprint and Desert Ridge. The original game files and the generated translation stay local.
