# PolySim Fast Rust API

[Two cars](#two-cars-in-one-worker) · [Engines](#engines) · [Controls](#controls-and-ticks) · [CarState](#carstate) · [Parallel search](#snapshots-and-parallel-search) · [Migration](#migrating-from-the-original-polysim)

## Two cars in one worker

How much speed does braking for 200 ms cost? Give both cars a second at full throttle on [Winter Sprint](../examples/winter-sprint.txt), then brake only car 1. Each call steps the car you name. Advance both cars the same number of ticks to compare them at the same instant.

Use the [README dependencies](../README.md#use-polysim-in-another-project), paste this into `src/main.rs` and run `cargo run --release`. The library includes the track.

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

    let gas = PlayerController {
        up: true,
        ..Default::default()
    };
    let brake = PlayerController {
        down: true,
        ..Default::default()
    };
    for id in 0..2 {
        sim.create_car(id)?;
        sim.set_car_controls(id, gas)?;
    }
    for _ in 0..1_000 {
        sim.update_car(0)?;
        sim.update_car(1)?;
    }

    sim.set_car_controls(1, brake)?;
    let a = sim.advance_car(0, 200)?;
    let b = sim.advance_car(1, 200)?;
    println!("Braking cost {:.1} km/h", a.speed_kmh - b.speed_kmh);
    anyhow::ensure!(a.speed_kmh > b.speed_kmh);
    Ok(())
}
```

The worker decodes each result before reusing its output buffer. You can still read `a` after updating car 1.

## Engines

Choose an engine from [`polysim::physics`](../src/physics/mod.rs) and pass it to `SimulationWorker::new`. The worker owns the engine.

| Goal | Constructor | Behavior |
| --- | --- | --- |
| Run a single replay | `DrivePhysics::new()?` | Default builds use the bundled C++ engine on Apple Silicon and Rust elsewhere. Check `DrivePhysics::ENGINE_NAME` for the selection. The C++ engine serializes physics calls within a process and lacks snapshots. |
| Train a policy, rewind or compare inputs | `NativePhysics::new()?` | Native Rust on all supported targets. Each worker owns its physics memory. Supports snapshots. |
| Support both native and Wasmtime-only builds | `PhysicsBackend::for_search()?` | Uses Rust whenever enabled. With Wasmtime alone, set `POLYSIM_WASM` to the verified file at runtime or use the build-time path (default `physics.wasm`). |
| Load WASM at runtime | `PolyTrackPhysics::from_file(&engine, path)?` | Requires [`wasmtime-backend`](#migrating-from-the-original-polysim). Returns a physics instance and a compiled module. |

The default Cargo features are `native` and `bundled`. To use Rust alone, set `default-features = false, features = ["native"]` on the `polysim` dependency. See [offline builds](performance.md#save-the-translation) to supply the physics module locally.

## Controls and ticks

1. Decode a v5 or v6 track export with [`PreparedTrack::from_export_string(code.trim())`](../src/simulation/prepared.rs) or use one of the [five built-in tracks](../src/tracks.rs). Reuse `track.clone()` across workers to share geometry. Check `finish_block_count()` before a finish-time search. A `max_checkpoint()` of zero can mean either no checkpoints or just checkpoint zero.
2. Create a [`SimulationWorker`](../src/simulation/worker.rs), call `init()?` once, then call `create_car(id)?` for each car. Choose unique `u32` IDs from 0 through 65,535. Small consecutive IDs keep the car table compact. Use `delete_car(id)?` to release a car and reuse its ID.
3. Call `set_car_controls(id, input)?` before stepping. Each call replaces **all five buttons** for that car. [`PlayerController`](../src/simulation/types.rs) defaults to all released. Hold `up` to accelerate, `down` to brake or reverse, and `left` or `right` to steer. Controls persist until you replace them or recreate the car.

**One tick is 1 ms of simulation time.** Choose one stepping method for each interval.

| Call | What happens |
| --- | --- |
| `update_car(id)?` | Step once and return a `CarState`. To stop at the finish, check `finish_frames` after every step and cap the loop so a missed finish cannot hang your run. |
| `advance_car(id, ticks)?` | Run every tick with the current inputs, including ticks after the finish. Only the final state is decoded. Passing zero returns an error. |
| `update_car_raw(id)?` | Step once and return `[u8; 227]` including the four-byte car ID. Calling this after `update_car` advances a second tick. |

**Respawn, restart or rewind?** Tap `reset: true` for one tick and release it on the next input to respawn at a checkpoint. Use `reset_car(id)?` to recreate one car at the start with all buttons released. Use `restore(&saved)?` to rewind the entire worker.

## CarState

[`CarState`](../src/simulation/car_state.rs) describes one car after a step. To resume the simulation later, save a [worker snapshot](#snapshots-and-parallel-search).

| Field | Meaning |
| --- | --- |
| `has_started`, `frames` | Race timer status and tick count. For elapsed seconds use `f64::from(state.frames) / 1_000.0`. |
| `finish_frames` | `None` until the car finishes, then `Some(tick)`. Use this value to rank completed runs. |
| `speed_kmh`, `steering` | Speed in km/h and steering angle in radians. |
| `position`, `quaternion` | World coordinates `[x, y, z]` and orientation `[x, y, z, w]`. |
| `next_checkpoint_index`, `next_checkpoint_position` | Target index and world position. When the finish is next, the position is the nearest finish block. |
| `is_finishline_cp` | The finish is the next target. The car may still be driving toward it. |
| `has_checkpoint_to_respawn_at` | Whether a checkpoint is available for respawn. |
| `controls`, `brake_light_enabled` | Reported button state and brake light status. |
| `collision_impulses` | Up to four impulse magnitudes this tick. Read them with `.as_slice()` or check `.is_empty()`. |
| `wheel_contacts` | Four optional contacts. Each has a `position` and surface `normal`. An airborne wheel has `None`. |
| `wheel_suspension_lengths`, `wheel_suspension_velocities` | Per-wheel suspension lengths and rates of change. |
| `wheel_delta_rotations`, `wheel_skid_info` | Per-wheel rotation changes and skid data. |

## Snapshots and parallel search

Run the shared opening once with `NativePhysics`, then take `let saved = sim.snapshot()?;` just before the inputs diverge.

| Operation | Use it for |
| --- | --- |
| `sim.restore(&saved)?` | Retry on the same worker. Restores the track, all cars and their controls, including cars deleted after saving. |
| `saved.spawn()?` | Create an independent worker at the saved tick. It is already initialized. |
| `saved.evaluate(&inputs, 4, run)?` | Try each input from the saved state with up to four workers. The closure receives a mutable worker and an input reference and returns `anyhow::Result<R>`. Results follow input order. Use 1 for sequential evaluation. Zero returns an error. |
| `saved.heap_bytes()` | Measure the saved physics heap. Budget another heap per live worker. |

The [search example](../examples/search.rs) compares speed at a fixed tick. For race time, give each candidate a tick budget and compare its `finish_frames` only if it finished. For short openings, [measure the cost of restoring versus replaying](performance.md#search-from-a-snapshot).

## Migrating from the original PolySim

Keep the `polysim` crate name and your `polysim::simulation` imports. For native Rust, point Cargo at this fork, remove the WASM loading code and pass `NativePhysics::new()?` into the worker as above.

To keep `create_engine()` and `PolyTrackPhysics::from_file`, replace the old dependency under `[dependencies]` with this one.

```toml
polysim = { git = "https://github.com/Yann1s2/polysim-fast.git", default-features = false, features = ["wasmtime-backend"] }
```

This configuration skips the build-time physics download. Supply the [original physics module](performance.md#replay-checks) at runtime. Pass the first item of the returned tuple into the worker. For ordinary simulations, reuse the second item with `from_module` to save compilation time.

For [Wasmtime snapshots](../src/physics/instance.rs), load the verified module via `from_file` or `from_bytes`. A worker created directly with `from_module` cannot take snapshots. Use `saved.spawn()?` for extra workers that share the compiled module and can restore the same snapshot.
