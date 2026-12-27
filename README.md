![PolySim — three open-wheel cars entering a banked turn](docs/polysim.webp)

# PolySim Fast · 4.02× as fast as the original PolySim

On an Apple M2, the bundled engine took **about a quarter of the time** [SpideyZac’s original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) needed to simulate the same six single-car PolyTrack replays.

Winter Sprint went from **14.41 ms** to **3.34 ms** of compute time. Both cars crossed the line at 3.623 seconds. Your leaderboard gain? **0.000 seconds.** Sorry, speedrunners.

[First drive](#first-drive) · [Trust me, bro benchmarks](#trust-me-bro-benchmarks) · [What got faster](#what-got-faster) · [Replay telemetry](#read-a-replay) · [Rust example](#compare-two-turns-in-rust)

## First drive

```sh
git clone https://github.com/Yann1s2/polysim-fast.git
cd polysim-fast
./drive
```

**Apple Silicon Macs** run the included Winter Sprint demo offline. No Rust installation, C++ build or private repository access required. Expect two checkpoints, **3,623 ticks** and **216.8 km/h** at the finish.

**Linux and Intel Macs** use the Rust engine through the same command. Install [Rust 1.94+](https://rustup.rs/) first. On **Windows**, install Rust and use `cargo run --locked --release --example drive` in place of `./drive`. Or [open a Codespace](https://codespaces.new/Yann1s2/polysim-fast) and run `./drive`.

All platforms include the tracks and collision data. You don’t need a separate PolyDecomp checkout. The first Cargo build downloads dependencies and the [396 KB physics module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) automatically, checks the module’s SHA-256 and compiles it to Rust. [Offline build options](docs/performance.md#save-the-translation)

<a id="single-car-benchmarks"></a>

## Trust me, bro benchmarks

We did bring [the receipts](docs/bundled-release.json). One car, one CPU thread, 32 pairs per drive. Both versions got the same inputs and returned the same 227 bytes at every tick.

| Drive | Original PolySim | PolySim Fast | Speedup |
| --- | ---: | ---: | ---: |
| Winter Sprint | 14.41 ms | 3.34 ms | **4.31×** |
| Summer 1, full throttle | 3.75 ms | 0.84 ms | **4.45×** |
| Summer 1, barrier contact | 124.20 ms | 39.88 ms | **3.17×** |
| Summer 1, mixed controls | 211.16 ms | 47.76 ms | **4.44×** |
| High Bank | 51.96 ms | 14.21 ms | **3.66×** |
| Ramp Gap | 25.03 ms | 5.85 ms | **4.27×** |

Each row shows median times and the median of 32 paired speedups. The headline is the geometric mean of the six speedups. Desert Ridge sits this one out because original PolySim diverges from the game at tick 7,834. The [Rust-only benchmark](docs/performance.md#original-polysim-vs-this-fork) measured **1.59×** on the same six drives.

**How much does tuning PolyDecomp help?** Our build ran seven single-car drives **2.67×** as fast as stock PolyDecomp through the same Rust driver. On PolyDecomp’s own 220,000-step C++ test, including setup and output checks, it was **1.30×** as fast. [Methods and raw results](docs/single-car.md#against-stock-polydecomp)

## What got faster

- **Four wheels, one search.** The wheels can now search the track together. Each wheel still checks its own triangles in the original order.
- **Fewer collision checks.** When the distance test proves a triangle is out of reach, the simulator skips the rest of that calculation. Close calls still get the full check.
- **Less wheel math.** The tire solver computes only the parts of the wheel rotation needed for grip. There’s no camera here to admire the rims.

Use `DrivePhysics` for single-car runs. It selects the bundled engine on Apple Silicon and native Rust elsewhere. For snapshots, rewinding and parallel search, use `NativePhysics` on every platform. [Inside the engine](docs/single-car.md#what-changed)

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

[SpideyZac](https://github.com/SpideyZac) created [PolySim](https://github.com/SpideyZac/polysim) and the PolyDecomp engine behind the Apple Silicon runtime. [Kodub](https://www.kodub.com/) created [PolyTrack](https://kodub.itch.io/polytrack). This fork is unofficial.

[Apache 2.0 for PolySim](LICENSE) · [Native runtime notices](runtime/THIRD_PARTY_NOTICES.md) · [Demo notices](runtime/RUST_NOTICES.txt)
