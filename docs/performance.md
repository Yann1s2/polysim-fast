# Native physics and single-car performance

This page documents the **native Rust engine**. The [bundled Apple Silicon runtime](single-car.md) is selected automatically for single-car examples on that platform. To use the Rust engine there, unset `POLYSIM_DECOMP_LIB` and pass `--no-default-features --features native` to Cargo.

## Original PolySim vs this fork

We ran [SpideyZac/polysim at `7266c44`](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) and [Yann1s2/polysim-fast at `978931b`](https://github.com/Yann1s2/polysim-fast/tree/978931b9bf51399462dd1a880ee7abdf09759d8b) on an Apple M2 with macOS 27.2 and Rust 1.97.1. The original runs Wasmtime 47.0.3. The fork translates the same [physics module](#replay-checks) to native Rust at build time.

**1.59× the single-car replay speed** across six comparable drives. The fork finished first in all 192 measured pairs. These numbers describe a warm simulation loop on this machine. Building the library, loading a level and rendering graphics are outside the measurement.

| Drive (ticks) | Original (ms) | Fork (ms) | Ratio |
| --- | ---: | ---: | ---: |
| Winter Sprint to finish (3,623) | 15.22 | 9.67 | **1.57×** |
| Summer 1, full throttle (1,000) | 3.93 | 2.48 | **1.60×** |
| Summer 1, barrier contact (14,500) | 129.96 | 81.49 | **1.60×** |
| Summer 1, mixed controls (26,000) | 229.98 | 138.38 | **1.65×** |
| High Bank, oblique impact (4,000) | 54.39 | 33.20 | **1.63×** |
| Ramp Gap to finish (5,989) | 23.58 | 15.64 | **1.51×** |
| Desert Ridge, mountain contact (14,000) | — | — | — |

**Why the empty row?** On Desert Ridge the first differing byte appeared in update 7,834. The fork’s first-run digest matches the [0.6.3 reference test](../tests/support/traces.rs). We kept both digests in the [raw results](benchmarks/upstream.json) and skipped the timing because the cars were no longer doing identical work.

### Two extra tests

| Work on Summer 1 | Original | This fork | Speedup |
| --- | ---: | ---: | ---: |
| 16 cars × 500 ticks | 33.28 ms | 20.13 ms | **1.63×** |
| 4,096 track clones and drops | 3.322 ms | 0.0173 ms | **187.29×** |

The grid follows [SpideyZac’s multi-car workload](https://github.com/SpideyZac/polysim/blob/7266c446730196543bcd6336d671b3bdd613dbbc/benches/sim.rs). One worker updates all 16 cars in order. Every car waits 11 ticks before accelerating. All 8,000 raw updates matched. As with the single-car tests, we reset the cars outside the timer.

For the second test we prepare the track once and time a batch of 4,096 calls to `PreparedTrack::clone()`, dropping each copy immediately. The original duplicates the track buffers. The fork increments and decrements an `Arc` reference count. This measures the cost of sharing a prepared track between workers. No car moves during this test.

### Reproduce the comparison

From the repository root, with Git, Rust and Python 3.9 or newer installed, run

```sh
python3 benches/benchmark_upstream.py --pairs 32 > comparison.json
```

The [runner](../benches/benchmark_upstream.py) checks out both pinned revisions in temporary directories. It uses local Git history when available and fetches missing revisions from GitHub. The fork’s normal build supplies the verified module for both engines. To use a local copy, set `POLYSIM_WASM` to its absolute path. The first build may take several minutes.

1. Build the same [Rust driver](../benches/drivers/upstream.rs) twice with `cargo build --locked --release`. Both projects enable LTO, one codegen unit and `target-cpu=native`. Each retains its own lockfile and release settings, including the original’s abort-on-panic policy and the fork’s default unwinding.
2. Before timing, compare all 227 bytes returned by `update_car_raw` at every tick, first on a fresh worker and again after a complete drive and reset. The output buffer can retain trailing bytes, so compare each run with its counterpart. Recheck the warm trace after timing.
3. Keep both processes open. Discard four warm-up pairs per workload, then measure 32 pairs, alternating which version runs first. Only one engine drives at a time. Every timed tick sets the controls and decodes the state with `update_car`. The timer excludes resets, process communication and output verification.
4. Take the median elapsed time for each version. For speedup, divide original time by fork time **within each pair**, then take the median of those ratios. That can differ slightly from dividing the two displayed medians. The headline is the geometric mean of the six single-car ratios, giving each drive equal weight.

The [raw JSON](benchmarks/upstream.json) lists each pair in nanoseconds, original first regardless of run order. It also includes the commit IDs, trace hashes, win counts and unrounded results.

## How the native build works

The default `native` feature translates all 549 functions from the verified 0.6.3 module to Rust during the build. The [translator](../src/build/codegen) emits typed control flow, wrapping integer arithmetic, little-endian memory operations and typed function tables. [Nine Rust callbacks](../src/physics/native.rs) implement the headless host interface. The executable has no WASM interpreter or JIT.

The original memory layout keeps pointer-based ordering and snapshots reproducible. [Grouped bounds checks](../src/build/codegen/spans.rs) cover accesses sharing a base address within straight-line code. The collision paths use the original floating-point operation order and tie rules.

- [Wheel rays](../src/physics/native/raycast.rs) store up to eight recent paths through the bounding volume hierarchy (BVH). A path can be replayed only if the new ray passes every accepted node's slab test and still misses every excluded subtree. Each leaf runs the contact test again in the original order. Ambiguous misses and paths with more than 16 leaves bypass storage. Changes to mesh topology and restores clear the cache.
- [Triangle decoding](../src/physics/native/triangle.rs) unpacks the verified 32-bit mesh layout directly. The translated ray-triangle intersection still handles the geometry. Other layouts use the original decoder.
- [Hull support](../src/physics/native/support.rs) projects 12 bit-distinct corners instead of the 48 repeated vertices in the car mesh. Keeping the first occurrence of each corner preserves ties, including signed zero.
- [GJK](../src/physics/native/gjk.rs) keeps the search direction and support points in local variables for the registered car hull against a triangle. It handles the initial one-point solve during insertion. Other pairs follow the translated loop. [Simplex reduction](../src/physics/native/simplex.rs) handles points and segments directly and calls the translated solver for larger simplices.

## Benchmark a single car

### Collision changes versus the preceding native Rust build

Apple M2, macOS arm64, Rust 1.97.1, release profile. All seven drives produced matching output digests. Each run alternated the order of the two builds and discarded two warm-up pairs. With the machine under variable background load, the first run measured 12 pairs and the next two measured 16 each. The [raw measurements](benchmarks/single-car.json) include every measured pair.

The time columns show median elapsed milliseconds in the final run, from first input to last decoded state. Wall-time wins cover all 44 pairs. The last two runs also recorded process CPU time including the reset. CPU speedup is the median of the 32 paired CPU-time ratios, which limits the effect of time spent waiting for other processes.

| Drive | Ticks | Previous ms | New ms | Wall-time wins | CPU speedup | CPU wins |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Winter Sprint to finish | 3,623 | 28.40 | 21.88 | 39/44 | **1.32×** | 32/32 |
| Summer 1, forward | 1,000 | 6.62 | 4.75 | 40/44 | **1.21×** | 32/32 |
| Summer 1, barrier contact | 14,500 | 316.25 | 246.42 | 37/44 | **1.25×** | 32/32 |
| Summer 1, mixed controls | 26,000 | 299.55 | 246.50 | 36/44 | **1.28×** | 32/32 |
| Desert Ridge, mountains | 14,000 | 136.21 | 117.83 | 39/44 | **1.16×** | 32/32 |
| High Bank, oblique impact | 4,000 | 161.97 | 129.89 | 34/44 | **1.23×** | 32/32 |
| Ramp Gap to finish | 5,989 | 61.47 | 49.90 | 38/44 | **1.22×** | 32/32 |

To compare with [8f22080](https://github.com/Yann1s2/polysim-fast/commit/8f22080), use the same [driver](../examples/compare_native.rs) and tracks in both checkouts. These commands use separate default Cargo target directories and a verified `physics.wasm` at the root of this checkout.

```sh
git worktree add --detach ../polysim-before 8f22080
cp -R examples/replays examples/compare_native.rs examples/high-bank.txt examples/ramp-gap.txt ../polysim-before/examples/
export POLYSIM_WASM="$PWD/physics.wasm"
(cd ../polysim-before && cargo build --locked --release --example compare_native)
cargo build --locked --release --no-default-features --features native --example compare_native
python3 benches/compare_native.py ../polysim-before/target/release/examples/compare_native target/release/examples/compare_native --pairs 16 --mac-cpu
```

Omit `--mac-cpu` on other systems. Use `--pairs 12` without that flag to reproduce the first run.

The [comparison script](../benches/compare_native.py) first checks the SHA-256 of all raw output bytes per drive. It then alternates which version runs first. Both processes remain open, with only one car running at a time. A sample times one drive including setting controls and decoding each state. Each drive executes every millisecond of physics. Track preparation and initial car creation are outside both measurements. The wall timer excludes resets and communication. The macOS CPU counter includes the reset and the driver’s command handling.

### Earlier Rust port versus Wasmtime

The following table records the original port at [8f22080](https://github.com/Yann1s2/polysim-fast/commit/8f22080), before the collision changes above. Run the same comparison on the current checkout with the command below.

```sh
cargo run --locked --profile measure --all-features --example compare
```

The [benchmark](../examples/compare.rs) first compares every output byte on both engines. For timing it sets controls and decodes the state on every tick. Each pair alternates which engine runs first. Track initialization, car creation and resets between samples are excluded. No snapshot, parallel search or skipped physics step contributes to these times.

Apple M2, macOS arm64, Rust 1.97.1, Wasmtime 47.0.3. Three independent runs each used two warmup pairs followed by 12 measured pairs. The speedup is the median of the three within-run ratios of medians. Background load varied considerably, so the table includes every run. Each time cell shows **Wasmtime / Rust** in milliseconds.

| Single-car drive | Run 1 | Run 2 | Run 3 | Speedup | Rust wins |
| --- | ---: | ---: | ---: | ---: | ---: |
| Winter Sprint, 3,623 ticks to finish | 22.24 / 19.69 | 29.01 / 26.13 | 64.84 / 50.85 | **1.13×** | 29/36 |
| Summer 1, 1,000 forward ticks | 5.26 / 4.57 | 7.47 / 6.59 | 12.81 / 12.11 | **1.13×** | 29/36 |
| Summer 1, 14,500 ticks with barrier contact | 173.54 / 137.52 | 380.96 / 255.25 | 421.08 / 333.25 | **1.26×** | 35/36 |
| Summer 1, 26,000 mixed-input ticks | 325.06 / 282.51 | 732.35 / 567.88 | 374.09 / 287.51 | **1.29×** | 33/36 |

## Save the translation

The first native build downloads the [pinned 0.6.3 physics module](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) from Kodub over HTTPS unless you supply a local input. The build script checks the [SHA-256](#replay-checks) before caching the module in Cargo’s build output directory (`OUT_DIR`). A different build profile, a new target directory or `cargo clean` can trigger another download. The native executable runs without the module.

For an offline build, cache the Rust dependencies first. Put `physics.wasm` in the crate root or set `POLYSIM_WASM` to an absolute path, including when you use PolySim as a dependency. Set `CARGO_NET_OFFLINE=true` to prevent the build script from fetching a missing module.

On macOS or Linux you can also save the generated Rust source from a clean build for future offline builds.

```sh
cargo build --locked --release
mkdir -p native
cp target/release/build/polysim-*/out/physics.rs native/physics.rs
```

When the original is absent, the build accepts this local copy after checking its digest. Set `POLYSIM_NATIVE_RS` to its absolute path to select it explicitly. Neither input is included in this repository. Native trap recovery uses Rust’s default unwinding behavior. A downstream build using `panic = "abort"` exits on a trap.

## Search from a snapshot

If two inputs share the first two seconds, simulate those seconds once. Save the worker just before the first input changes, then call `restore` for each new attempt. Use [`evaluate`](../examples/search.rs) when several CPU cores are available. It returns results in input order and reuses each private heap across a chunk of candidates.

The following earlier measurements used the Wasmtime backend at [0be63cc](https://github.com/Yann1s2/polysim-fast/commit/0be63cc).

Summer 1, Apple M2, macOS arm64, Rust 1.97.1, Wasmtime 47.0.3, Criterion 0.8.2. Times are local estimates. The physics module was compiled once outside the timed loops.

| Work on this fork | First method | Second method | Speedup |
| --- | ---: | ---: | ---: |
| One additional 250-tick turn after 2,000 shared ticks | Replay from start, 12.41 ms | Restore, 2.60 ms | **4.77×** |
| 16 turns from the same snapshot | One worker, 45.12 ms | Four workers, 22.41 ms | **2.01×** |
| 1,000 forward ticks without reset | Read every state, 4.65 ms | Read final state, 4.61 ms | Within noise |

The first comparison includes the normal car reset on the replay path and the memory copy on the restore path. Creating the shared snapshot is a one-time cost outside both measurements. The batch benchmark includes worker creation and uses the same turn 16 times to hold the work constant. The [example](../examples/search.rs) varies steering timing. These are separate experiments.

## Choosing a method

- `PreparedTrack::clone()` shares immutable track buffers through an `Arc`. The mountain mesh is generated one ring at a time. The angle lookup now matches PolyTrack's whole-degree interpolation, correcting 5,061 of the 7,686 component values in the Summer 1 mesh.
- `update_car` reads each tick. `advance_car` holds every control, including reset, for the requested tick count and returns the final state. Use single steps for exact event timing or early stopping.
- `reset_car` respawns one car. `restore` rewinds the entire worker, including other cars, inputs, stack pointer and the shared output buffer. A snapshot and each live worker need their own heap, about 22.3 MiB each for one Summer 1 car. Short prefixes may cost less to replay than to copy.
- On Wasmtime, load the original module with `PolyTrackPhysics::from_file` or `from_bytes` for snapshots. The implementation checks the binary before relying on its memory layout. For a new thread, `snapshot.spawn()` shares compiled code and starts from the saved state. Workers created directly with `from_module` support ordinary simulation only.

## Replay checks

The [0.6.3 physics WASM](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) has the same SHA-256 as the 0.6.2 build.

```text
d4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e
```

```sh
cargo test --locked --profile measure
cargo run --locked --profile measure --all-features --example compare -- --check
```

The original 0.6.3 worker and native Rust matched on the following **1,140,123 updates** (258,807,921 bytes). The regular suite covers 140,123 updates. The opt-in stress test adds four 50,000-step attempts per course using 20 reproducible input streams. Some drives share initial inputs. The [extended validation](single-car.md#verify-the-outputs) adds another 1,026,000 updates for both backends.

The [integration tests](../tests/physics.rs) check each regular stream by SHA-256 and the 20 stress digests with one aggregate SHA-256. Both include the car identifier and trailing bytes. Each sample contains 227 bytes. The 1,000-tick forward prefix is checked separately and counted once.

| Course | Input sequence | Car updates |
| --- | --- | ---: |
| Summer 1 | Full throttle into the barrier | 14,500 |
| Summer 1 | Steering, braking, respawn and recreation | 10,000 |
| Summer 1 | Two interleaved cars | 6,000 |
| Summer 1 | Seeded inputs with 125 ms holds | 75,000 |
| Winter Sprint | Two checkpoints, respawn and finish | 7,000 |
| Winter Sprint | Uninterrupted start to finish | 3,623 |
| Desert Ridge | Single checkpoint, jump and mountain contact | 14,000 |
| High Bank | Oblique impact and single-wheel rebound | 4,000 |
| Ramp Gap | Airborne section, front-axle landing and finish | 6,000 |
| All five | 20 seeded runs, including throttle, steering, braking and respawns | 1,000,000 |

For a direct byte comparison, supply trusted local copies of `main.bundle.js`, `simulation_worker.bundle.js`, `lib/polytrack_physics.js` and `polytrack_physics.wasm` from PolyTrack 0.6.3. The [generator](../tools/reference.mjs) verifies all four file hashes, then runs the original worker under Node 22 with a controlled clock and PolySim’s collision catalogue.

```sh
node tools/reference.mjs /path/to/0.6.3 --stress
POLYSIM_REFERENCE_DIR="$PWD/target/reference" cargo test --locked --release --test physics -- --include-ignored
```

Omit both `--stress` and `-- --include-ignored` for the shorter suite. The longer run writes roughly 259 MB of local traces. A mismatch reports the first differing update and byte offset. Agreement on these traces covers the tested inputs, tracks, build and hardware. Other inputs or architectures require separate validation.

The [heap test](../src/simulation/worker.rs) checks the complete linear memory against the original WASM at three points per course and once more after restoring and replaying from tick 100. The full heap matched at all 20 comparisons. The separate `compare --check` run matched 45,123 raw updates across four drives. With both backends enabled, these checks reuse the module selected by the native build. If you build from pretranslated Rust alone, supply the module too for this comparison.

```sh
cargo test --locked --all-features --lib collision_heaps_match_original -- --ignored
```

### Wasmtime compatibility

The optional `wasmtime-backend` preserves the original runtime-loading API. Use `default-features = false, features = ["wasmtime-backend"]` to build without any game files. A Wasmtime-only build skips the automatic download. Supply `physics.wasm` in the repository root or set `POLYSIM_WASM` when running its simulation tests.

```sh
cargo test --locked --profile measure --no-default-features --features wasmtime-backend
cargo test --locked --profile measure --no-default-features --features wasmtime-backend --test physics -- --ignored
```
