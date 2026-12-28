# First PolyDecomp experiment

These results describe [the earlier adapter at `851fd33`](https://github.com/Yann1s2/polysim-fast/tree/851fd33467819e734b1c6d4270e03a8f18f7a12b). Use that revision to reproduce the historical table. See [current build instructions and timings](single-car.md) for the optimized wheel and collision code.

Use this optional C++ backend for one car at a time. Keep native Rust for snapshots, branching and parallel input search. The C++ wrapper locks calls across all instances in one process because Bullet 2.82 shares mutable counters and a fixed body. The engine and its build products stay local.

## Measured speed

On an Apple M2, adding [PolyDecomp](https://github.com/SpideyZac/polydecomp) alone changed Winter Sprint from 9.93 to 9.74 ms and slowed down three contact-heavy drives. With collision optimizations and a profiled build it took **5.97 ms**, compared with **15.49 ms** for [original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc). A 5× improvement on that drive would require 3.10 ms. Across the six matching drives, the sum of the original medians divided by the sum of the tuned medians was **2.45×**.

The 4.6× result in PolyDecomp's README uses a different baseline, the original WASM on Node 24 under Windows x64.

| One car | Ticks | Original ms | Rust ms | Stock C++ ms | Tuned C++ ms | vs original | vs Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Winter Sprint to finish | 3,623 | 15.49 | 9.93 | 9.74 | 5.97 | 2.63× | 1.69× |
| Summer 1, forward | 1,000 | 4.11 | 2.61 | 2.58 | 1.50 | 2.74× | 1.74× |
| Summer 1, barrier | 14,500 | 126.94 | 80.62 | 96.42 | 52.01 | 2.44× | 1.55× |
| Summer 1, mixed | 26,000 | 219.90 | 134.25 | 162.06 | 88.53 | 2.48× | 1.51× |
| Desert Ridge | 14,000 | — | 33.05 | 28.21 | 19.26 | — | 1.71× |
| High Bank | 4,000 | 54.39 | 33.80 | 42.27 | 24.14 | 2.26× | 1.40× |
| Ramp Gap to finish | 5,989 | 23.83 | 16.11 | 15.50 | 9.66 | 2.46× | 1.67× |

[Raw measurements](benchmarks/polydecomp.jsonl) include all samples. Each time is a median. Each factor is the median of paired wall-time ratios. The [driver](../benches/compare_engines.py) keeps four processes warm, runs just one car at a time, discards two warm-ups and cycles through all 24 engine orders. Desert Ridge uses the six three-engine orders four times. The timer includes control changes, every physics tick and state decoding. Setup, reset, IPC and digest verification are outside the timer. The separate process CPU samples include the reset and command handling.

The builds use macOS arm64, Rust 1.97.1, Cargo profile `measure`, native CPU flags and Apple Clang 21 with strict floating-point arithmetic. Rust is [982003b](https://github.com/Yann1s2/polysim-fast/commit/982003b91501f91c5f538cd3f960a62f48c7e5ab). Both C++ builds use the checked API at PolyDecomp `e63abf88fa74e282e42d02078e1e4092a8d4cc16` with its pinned ammo.js submodule. The tuned version combines the collision optimizations below and Clang profile-guided optimization (PGO). The [training script](../tools/build_profiled.sh) records execution counts from 20 seeded stress runs of 50,000 updates each on the same five tracks. The seven timed input sequences are held out. The resulting binary has no instrumentation.

[Before PGO](benchmarks/polydecomp-unprofiled.jsonl), the tuned adapter reached 2.05–2.33× original PolySim. A [direct comparison](benchmarks/polydecomp-pgo.jsonl) of the same collision code with and without PGO found 15–17% more simulated ticks per second across the seven drives, using ten alternating pairs per drive.

## Correctness

The stock, tuned and profiled C++ builds each matched all 227 output bytes on each of 1,140,123 updates across five tracks in the [0.6.3 worker tests](performance.md#replay-checks). This includes impacts, resets, alternating cars, checkpoints and finish events. Coverage is limited to the inputs, hardware and builds tested.

The timing driver checks the entire raw output stream before timing. Original PolySim differed on Desert Ridge at tick 7,834, byte 72. Replacing only the mountain vertices in a separate [diagnostic](../benches/drivers/desert.rs) corrected all 14,000 updates. The original column excludes this drive. Rust and both C++ engines used the matching terrain.

The [adapter](../runtime/bridge/polydecomp.cpp) removes bit-identical repeated car vertices in first-occurrence order. [GJK](../runtime/bridge/support.inl) specializes hull and triangle support with the original tie rules. The [mesh cache](../runtime/bridge/cache.inl) reuses traversal decisions for static unquantized geometry only if bounds prove the same leaves will be visited. Every contact is recomputed in order. The build edits a generated Bullet copy. Tree lifetime changes invalidate saved paths.

## Run locally

A local build with the four prebuilt archives in `target/polydecomp-pgo/lib` can run immediately.

```sh
POLYSIM_DECOMP_LIB="$PWD/target/polydecomp-pgo/lib" cargo run --locked --profile measure --example drive
```

For a fresh build use a separate, authorized PolyDecomp checkout with submodules, Python 3, Ninja, CMake 3.20+, Clang with matching `llvm-profdata` and the [normal Rust prerequisites](../README.md#first-drive). These commands target Apple Silicon. For a native Linux build omit the macOS architecture option and the CPU timing flag. Other platforms have not been verified.

```sh
export POLYSIM_WASM="$PWD/physics.wasm"
export PD=/absolute/path/to/polydecomp
sh tools/build_profiled.sh "$PD"
export POLYSIM_DECOMP_LIB="$PWD/target/polydecomp-pgo/lib"
cargo run --locked --profile measure --example drive
unset POLYSIM_DECOMP_LIB
```

The script runs the full physics suite after training. Before starting the build, set `POLYSIM_REFERENCE_DIR` to the [generated worker traces](performance.md#replay-checks) for direct byte checks. Without those files the tests use the recorded digests. With the adapter enabled, pass `polysim::physics::DecompPhysics::new()?` to `SimulationWorker::new`. Selecting `NativePhysics` explicitly always uses Rust. Only the `drive` and `compare_native` examples switch automatically.

## Reproduce the table

Run from the repository root after building the tuned adapter. Leave `POLYSIM_WASM` and `PD` set as above. The [upstream build](../benches/build_upstream.sh) uses a temporary checkout with the same measurement driver, profile and tracks. The original library sources stay untouched.

```sh
unset POLYSIM_DECOMP_LIB CARGO_TARGET_DIR
upstream=$(sh benches/build_upstream.sh)
git worktree add --detach target/rust-base 982003b
(cd target/rust-base && cargo build --locked --profile measure --example compare_native)
cp target/rust-base/target/measure/examples/compare_native target/rust-driver
cmake -S runtime/bridge -B target/stock -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 -DPOLYDECOMP_DIR="$PD" -DPOLYSIM_TUNED=OFF
cmake --build target/stock --target polysim_adapter -j3
for variant in stock polydecomp-pgo; do
  POLYSIM_DECOMP_LIB="$PWD/target/$variant/lib" cargo build --locked --profile measure --example compare_native
  cp target/measure/examples/compare_native "target/$variant-driver"
done
python3 benches/compare_engines.py "$upstream" target/rust-driver target/stock-driver \
  target/polydecomp-pgo-driver --rounds 24 --mac-cpu > target/comparison.jsonl
```

For a build without PGO, repeat the stock CMake commands in a fresh `target/unprofiled` directory with `-DPOLYSIM_TUNED=ON`. Build the same driver against its `lib` directory and use `python3 benches/compare_native.py target/unprofiled-driver target/polydecomp-pgo-driver --pairs 10 --mac-cpu` to isolate PGO.

To isolate the Desert Ridge difference, run this diagnostic in the same shell.

```sh
checkout=${upstream%/target/measure/examples/compare_native}
cp benches/drivers/desert.rs "$checkout/examples/"
cp src/simulation/track.rs "$checkout/examples/fork_track.rs"
(cd "$checkout" && RUSTFLAGS=-Ctarget-cpu=native cargo run --target-dir target --profile measure --example desert)
```
