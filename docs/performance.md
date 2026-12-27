# Native physics and single-car performance

The default `native` feature translates all 549 functions from the verified 0.6.3 module to Rust during the build. The [translator](../codegen) emits typed control flow, wrapping integer arithmetic, little-endian memory operations and typed function tables. [Nine Rust callbacks](../src/physics/native.rs) implement the headless host interface. The executable has no WASM interpreter or JIT.

The original memory layout keeps pointer-based ordering and snapshots reproducible. [Grouped bounds checks](../codegen/spans.rs) cover accesses sharing a base address within straight-line code. Three collision routines have handwritten Rust paths.

- [Convex support](../src/physics/native/support.rs) compares four vertices at a time and chooses the original first index for tied scores.
- [Ray traversal](../src/physics/native/raycast.rs) rejects distant bounding boxes before testing each axis.
- [Simplex reduction](../src/physics/native/simplex.rs) handles cached results, points and segments directly, with the translated solver covering larger simplices.

## Benchmark a single car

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

The default build reads `physics.wasm` from the repository root. For a dependency, set `POLYSIM_WASM` to an absolute path. On macOS or Linux you can save the generated Rust source from a clean build for future offline builds.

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

The original 0.6.3 worker and native Rust matched on 130,123 updates across the seven runs below (29,537,921 bytes). Some runs share an initial input sequence.

The [native integration tests](../tests/physics.rs) check the SHA-256 of each full stream, including the car identifier and trailing bytes. Each sample contains 227 bytes. The 1,000-tick forward prefix is checked separately and counted once.

| Course | Input sequence | Car updates |
| --- | --- | ---: |
| Summer 1 | Full throttle into the barrier | 14,500 |
| Summer 1 | Steering, braking, respawn and recreation | 10,000 |
| Summer 1 | Two interleaved cars | 6,000 |
| Summer 1 | Seeded inputs with 125 ms holds | 75,000 |
| Winter Sprint | Two checkpoints, respawn and finish | 7,000 |
| Winter Sprint | Uninterrupted start to finish | 3,623 |
| Desert Ridge | Single checkpoint, jump and mountain contact | 14,000 |

For a direct byte comparison, supply trusted local copies of `main.bundle.js`, `simulation_worker.bundle.js`, `lib/polytrack_physics.js` and `polytrack_physics.wasm` from PolyTrack 0.6.3. The [generator](../tools/reference.mjs) verifies all four file hashes, then runs the original worker under Node 22 with a controlled clock and PolySim’s collision catalogue.

```sh
node tools/reference.mjs /path/to/0.6.3
POLYSIM_REFERENCE_DIR="$PWD/target/reference" cargo test --locked --profile measure --test physics
```

A mismatch reports the first differing update and byte offset. Agreement on these traces covers the tested inputs, tracks, build and hardware. Other inputs or architectures require separate validation.

### Wasmtime compatibility

The optional `wasmtime-backend` preserves the original runtime-loading API. Use `default-features = false, features = ["wasmtime-backend"]` to build without any game files. Running its simulation tests requires `physics.wasm` in the repository root.

```sh
cargo test --locked --profile measure --no-default-features --features wasmtime-backend
cargo test --locked --profile measure --no-default-features --features wasmtime-backend --test physics -- --ignored
```
