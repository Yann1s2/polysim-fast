![PolySim — headless physics in Rust](docs/polysim.svg)

Run [PolyTrack](https://kodub.itch.io/polytrack) offline, save a car mid-corner and try different inputs from the same tick. This fork of [SpideyZac’s PolySim](https://github.com/SpideyZac/polysim) runs the original physics WASM through Wasmtime. Rust handles track preparation, state decoding and parallel search.

[Search example](examples/search.rs) · [Benchmarks](docs/performance.md) · [Replay checks](docs/performance.md#replay-checks) · [License](LICENSE)

On an Apple M2, trying another 250-tick turn after 2,000 shared ticks took **2.60 ms** from a snapshot versus **12.41 ms** from the start.

## Try 16 steering timings

Use [Rust 1.94+](https://rustup.rs/) and save the [0.6.3 physics module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) as `physics.wasm` in the repository root.

```sh
cargo run --release --example search
```

The example drives the first second of Summer 1 once. Up to four workers then compare 16 ways to enter the turn and report the fastest car at tick 2,500.

## Use it in Rust

```toml
[dependencies]
polysim = { git = "https://github.com/Yann1s2/polysim-fast.git" }
```

With a [worker](src/simulation/worker.rs) and car 0 ready, save the approach and branch at the turn.

```rust
worker.set_car_controls(0, PlayerController { up: true, ..Default::default() })?;
worker.advance_car(0, 1000)?;
let entry = worker.snapshot()?;

let speeds = entry.evaluate(&[false, true], 2, |sim, &right| {
    sim.set_car_controls(0, PlayerController { up: true, right, ..Default::default() })?;
    Ok(sim.advance_car(0, 400)?.speed_kmh)
})?;
```

Use `update_car` for every tick, `advance_car` for the final state, or `restore` to rewind a whole worker. A Summer 1 snapshot holds about 22.3 MiB.

![Summer 1 telemetry showing speed, throttle, steering, braking and resets over 10 seconds](docs/summer1.svg)

The [reference tests](tests/physics.rs) cover 30,500 car updates on Summer 1, including collisions, checkpoint respawn and two interleaved cars. All 227 bytes per update matched the 0.6.3 JavaScript worker.
