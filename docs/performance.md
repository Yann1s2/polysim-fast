# Running faster searches

If two inputs share the first two seconds, simulate those seconds once. Save the worker just before the first input changes, then call `restore` for each new attempt. Use [`evaluate`](../examples/search.rs) when several CPU cores are available. It returns results in input order and reuses each private heap across a chunk of candidates.

## Measurements

Summer 1, Apple M2, macOS arm64, Rust 1.97.1, Wasmtime 47.0.3, Criterion 0.8.2. Times are local estimates. The physics module is compiled once outside the timed loops.

| Work on this fork | First method | Second method | Speedup |
| --- | ---: | ---: | ---: |
| One additional 250-tick turn after 2,000 shared ticks | Replay from start, 12.41 ms | Restore, 2.60 ms | **4.77×** |
| 16 turns from the same snapshot | One worker, 45.12 ms | Four workers, 22.41 ms | **2.01×** |
| 1,000 forward ticks without reset | Read every state, 4.65 ms | Read final state, 4.61 ms | Within noise |

The first comparison includes the normal car reset on the replay path and the memory copy on the restore path. Creating the shared snapshot is a one-time cost outside both measurements. The batch benchmark includes worker creation and uses the same turn 16 times to hold the work constant. The [example](../examples/search.rs) varies steering timing. These are separate experiments.

### Comparison with upstream

Each cell shows the two Criterion point estimates from a back-to-back comparison. The test order was fork, upstream, upstream, fork. The single-car results varied between runs, so there is no clear speedup for one uninterrupted drive.

| Work | Upstream | This fork |
| --- | ---: | ---: |
| One car, 1,000 ticks + reset | 5.30 / 5.31 ms | 5.42 / 5.19 ms |
| Four cars, 500 ticks each + resets | 13.72 / 13.54 ms | 13.57 / 13.33 ms |
| One car reset | 1.49 / 1.49 ms | 1.49 / 1.49 ms |
| Prepare Summer 1 | 49.17 / 46.74 µs | 42.75 / 42.48 µs |

The original [benchmarks](https://github.com/SpideyZac/polysim/blob/7266c446730196543bcd6336d671b3bdd613dbbc/benches/sim.rs) include a reset per car. The two separate 1,000-tick measurements above exclude resets. Every one-millisecond physics step still runs in WASM, so most of the benefit comes from avoiding duplicate simulation.

### Reproduce

Run from the repository root with the same `physics.wasm` in both checkouts. For the upstream comparison use commit [7266c44](https://github.com/SpideyZac/polysim/commit/7266c446730196543bcd6336d671b3bdd613dbbc). The upstream comparison and search group each use 10 samples. The isolated step benchmarks use 15.

```sh
cargo bench --locked --bench sim -- --noplot --warm-up-time 0.20 --measurement-time 1.0 --sample-size 10 '^(single_car/1000|multi_car/4|car_lifecycle/reset|track_decode)$'
cargo bench --locked --bench sim -- --noplot --warm-up-time 0.45 --measurement-time 1.6 --sample-size 15 '^(search/.*|track_clone|asset_decode|batch_1000|steps_1000)$'
```

## Choosing a method

- `PreparedTrack::clone()` shares immutable track buffers through an `Arc`. The mountain mesh is generated one ring at a time. The angle lookup now matches PolyTrack's whole-degree interpolation, correcting 5,061 of the 7,686 component values in the Summer 1 mesh.
- `update_car` reads each tick. `advance_car` holds every control, including reset, for the requested tick count and returns the final state. Use single steps for exact event timing or early stopping.
- `reset_car` respawns one car. `restore` rewinds the entire worker, including other cars, inputs, stack pointer and the shared output buffer. A snapshot and each live worker need their own heap, about 22.3 MiB each for one Summer 1 car. Short prefixes may cost less to replay than to copy.
- Load the original module with `PolyTrackPhysics::from_file` or `from_bytes` for snapshots. The implementation checks the binary before relying on its memory layout. For a new thread, `snapshot.spawn()` shares compiled code and starts from the saved state. Workers created directly with `from_module` support ordinary simulation only.

## Replay checks

The [0.6.3 physics WASM](https://app-polytrack.kodub.com/0.6.3/polytrack_physics.wasm) has the same SHA-256 as the 0.6.2 build.

```text
d4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e
```

```sh
cargo test --locked
cargo test --locked --test physics -- --ignored
```

The second command needs `physics.wasm`. The [tests](../tests/physics.rs) hash all 227 output bytes per update. The reference covers 14,500 throttle-only updates, 10,000 mixed inputs with braking, steering and both reset paths, and 3,000 pairs of interleaved updates for cars 0 and 7. The first 1,000 throttle-only updates are also checked separately. This verifies those runs on Summer 1.

To regenerate the reference streams, supply trusted local copies of `main.bundle.js`, `simulation_worker.bundle.js`, `lib/polytrack_physics.js` and `polytrack_physics.wasm` from PolyTrack 0.6.3. The [generator](../tools/reference.mjs) checks the file hashes and runs the worker under Node 22 with a controlled clock and PolySim's collision catalogue. It writes to `target/reference/`.

```sh
node tools/reference.mjs /path/to/0.6.3
```
