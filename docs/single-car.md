# Single-car physics

## Run a drive

Run `./drive` from the root of a fresh clone. On an Apple Silicon Mac (macOS 11+), this checks and runs the bundled Winter Sprint executable. No network connection or developer tools are needed once the clone is on disk. The executable and the linkable runtime are separate files. The demo is self-contained.

To build from Rust, run `cargo run --locked --release --example drive`. The first Cargo build uses the [normal Rust setup](performance.md#save-the-translation). The library offers two choices.

| Constructor | Use it for |
| --- | --- |
| `polysim::physics::DrivePhysics::new()?` | A single car. With the default features this uses the packaged runtime on `aarch64-apple-darwin` and Rust elsewhere. |
| `polysim::physics::NativePhysics::new()?` | Native Rust on every target, including snapshots, branching and parallel input search. |

The packaged C++ runtime serializes Bullet calls across workers within a process and does not support snapshots. Cargo verifies the [static library](../runtime/macos-arm64/libpolysim_runtime.a) before linking. Use `cargo run --locked --release --no-default-features --features native --example drive` to build without it. Unset `POLYSIM_DECOMP_LIB` first if you selected a custom build.

## Single-car results

We tested the [packaged engine](https://github.com/Yann1s2/polysim-fast/tree/0f0b457bc3e7e16032e649474735645fd06b539f) against [original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) on an Apple M2 with macOS 27.2, Rust 1.97.1 and Apple Clang 21. The result was **4.02×** across six matching drives, with **192 of 192** faster pairs. [Raw measurements](benchmarks/bundled-release.json) include every timing, replay digest and the checksum of the bundled runtime.

| Drive | Ticks | Original (ms) | Bundled (ms) | Speedup |
| --- | ---: | ---: | ---: | ---: |
| Winter Sprint | 3,623 | 14.41 | 3.34 | **4.31×** |
| Summer 1, full throttle | 1,000 | 3.75 | 0.84 | **4.45×** |
| Summer 1, barrier contact | 14,500 | 124.20 | 39.88 | **3.17×** |
| Summer 1, mixed controls | 26,000 | 211.16 | 47.76 | **4.44×** |
| High Bank | 4,000 | 51.96 | 14.21 | **3.66×** |
| Ramp Gap | 5,989 | 25.03 | 5.85 | **4.27×** |

The [benchmark](../benches/benchmark_upstream.py) uses the [same driver](../benches/drivers/upstream.rs) and [paired timing method](performance.md#reproduce-the-comparison) as the 1.59× Rust comparison. The timer covers setting the controls, advancing physics and decoding the state every millisecond. Setup, resets between samples and validation are outside it. The engine recomputes every tick, including repeated input sequences. Four warm-up pairs precede 32 measured pairs in alternating order. Each row reports two median times and the median of the 32 within-pair ratios. The geometric mean weights each matching drive equally.

On Desert Ridge the original library uses different mountain vertices. The first difference appears at tick 7,834. Our 14,000 updates match the game worker. The [terrain diagnostic](../benches/drivers/desert.rs) and [earlier experiment](polydecomp.md#correctness) explain the exclusion.

From a checkout on Apple Silicon, run the following to compare the checked-in runtime to original PolySim. The first build can take several minutes.

```sh
python3 benches/benchmark_upstream.py --bundled --pairs 32 > comparison.json
```

The [first run](benchmarks/bundled-first.json) measured 4.05×. Its opening samples overlapped the end of a compiler check. We repeated all 32 pairs with the same executables after the build jobs finished and used that second run for the headline.

For comparison, our [earlier machine-specific build](benchmarks/single-car-release.json) measured **3.95×** using the same method. The [original Rust-only comparison](performance.md#original-polysim-vs-this-fork) measured **1.59×**. The goal is 5× on the same six drives. That would take another 19.6% reduction in geometric mean runtime.

## Against stock PolyDecomp

The comparison uses the optimized, checked native API at `e63abf88fa74e282e42d02078e1e4092a8d4cc16`. Stock uses its normal optimized code with native CPU tuning and link-time optimization. The package adds the [changes below](#what-changed) and profile-guided optimization. Both sides disable fast math and floating-point contraction.

**Single car through Rust.** The same [Rust driver](../examples/compare_native.rs) runs on both sides. Only the linked engine changes. Both processes stay warm. The [runner](../benches/compare_native.py) checks the raw output digest per drive and alternates the order, discarding two warm-up pairs. Wall time includes controls, physics and state decoding. All seven drives match, including Desert Ridge. The geometric mean of the seven median paired speedups is **2.67×**. The bundled runtime won [all 224 pairs](benchmarks/bundled-vs-stock.jsonl).

| Drive | PolyDecomp (ms) | PolySim Fast (ms) | Speedup |
| --- | ---: | ---: | ---: |
| Winter Sprint | 9.07 | 3.37 | **2.69×** |
| Summer 1, full throttle | 2.43 | 0.86 | **2.77×** |
| Summer 1, barrier contact | 91.45 | 38.88 | **2.35×** |
| Summer 1, mixed controls | 172.56 | 54.56 | **3.23×** |
| Desert Ridge | 29.92 | 13.37 | **2.23×** |
| High Bank | 46.77 | 16.19 | **2.81×** |
| Ramp Gap | 14.28 | 5.24 | **2.73×** |

**Standalone C++ replay.** We also ran PolyDecomp’s own `all.pttrace` through its direct `pt::Simulation` API and the packaged adapter, without Rust. The trace includes setup, multiple cars, error handling and output checks across 220,000 updates. We exclude process startup and reading the trace from disk. After two warm-ups the median paired speedup was **1.30×** over 12 alternating pairs. Median times were 587.30 ms for stock and 462.87 ms for the package. [C++ benchmark](../benches/drivers/compare_engine.cpp) · [Raw results](benchmarks/engine-trace.json)

The [initial C++ run](benchmarks/engine-first.json) measured 1.30× during another build. The reported C++ times come from the repeat after the build jobs finished. The workloads and timing boundaries differ, so each speedup has its own baseline. Only the six drives against original PolySim count toward the README headline.

## Rebuild the engine

Only maintainers recreating the package, auditing the solver or running the two stock comparisons need a separate, authorized [PolyDecomp](https://github.com/SpideyZac/polydecomp) checkout at the revision above, including its ammo.js submodule. Use Rust 1.94+, Python 3.9+, Ninja, CMake 3.20+ and Xcode command line tools with Apple Clang and `llvm-profdata`. The following commands target Apple Silicon.

```sh
export PD=/absolute/path/to/polydecomp
sh tools/build_profiled.sh "$PD"
sh tools/package_macos.sh "$PD"
```

The [build](../tools/build_profiled.sh) works on generated copies of the physics sources. It trains Clang on 20 seeded stress drives, rebuilds without instrumentation and runs the physics tests. The seven timed input sequences are separate. The [packager](../tools/package_macos.sh) targets the M1 instruction set, keeps only the required objects, strips private symbols and checks the export list. For a new release, verify the archive, replace it in `runtime/macos-arm64`, update the checksum in `build.rs`, then run `sh tools/package_demo.sh` and update the executable and [launcher checksum](../drive). [Native notices](../runtime/THIRD_PARTY_NOTICES.md) · [Demo notices](../runtime/RUST_NOTICES.txt)

To select a locally trained build, set `POLYSIM_DECOMP_LIB="$PWD/target/polydecomp-pgo/lib"` for that Cargo command. To reproduce the stock comparisons, leave that variable unset and run the following.

```sh
unset POLYSIM_DECOMP_LIB CARGO_TARGET_DIR
cmake -S runtime/bridge -B target/stock -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 -DPOLYDECOMP_DIR="$PD" -DPOLYSIM_TUNED=OFF
cmake --build target/stock --target polysim_adapter -j3
POLYSIM_DECOMP_LIB="$PWD/target/stock/lib" cargo build --locked --release --example compare_native
cp target/release/examples/compare_native target/stock-driver
cargo build --locked --release --example compare_native
python3 benches/compare_native.py target/stock-driver target/release/examples/compare_native \
  --pairs 32 --mac-cpu > target/stock.jsonl
python3 benches/benchmark_engine.py "$PD" > target/trace.json
```

## What changed

- [Wheel rays](../runtime/bridge/wheel_rays.inl) share a traversal on ARM64. Each wheel keeps its own ordered list of triangles. The [cache](../runtime/bridge/cache.inl) reuses static geometry only when all four bounds tests still prove the same path. A ninth triangle or unsupported layout takes the ordinary ray path.
- [Hull support](../runtime/bridge/support.inl) projects four vertices at a time, retaining the first equal projection. The [separation test](../runtime/bridge/probe.inl) only skips a triangle when the original distance checks rule out contact. Existing contact manifolds and uncertain cases go through Bullet.
- [Tires](../runtime/bridge/tires.inl) compute the required parts of the wheel transform. The [vehicle update](../runtime/bridge/vehicle.inl) applies impulses in wheel order. A [free body](../runtime/bridge/free_body.inl) can skip constraint setup when there are no joints or contacts.
- Clang uses strict floating-point arithmetic with contraction disabled. The dominant remaining costs depend on the drive. On sustained impacts the full convex distance calculation is expensive. On straight sections the wheel queries and tire forces dominate.

## Verify the outputs

Both builds matched all **227 bytes per update** across **2,166,123 updates** on five tracks. The [existing suite](performance.md#replay-checks) covers 1,140,123. The [additional tests](../tests/validation.rs) add 26,000 updates with the timed mixed controls and a million held-out updates with irregular input durations and simultaneous buttons. These tests cover the measured builds and inputs. Other hardware, tracks and controls can expose differences.

To check the raw bytes, supply the four [PolyTrack 0.6.3 files](performance.md#replay-checks) and use Node 22+. Without `POLYSIM_REFERENCE_DIR` the tests compare recorded digests.

```sh
node tools/reference.mjs /path/to/0.6.3 --stress --validation
export POLYSIM_REFERENCE_DIR="$PWD/target/reference"
cargo test --locked --profile measure --lib --test physics --test validation -- --include-ignored
```

Maintainers with the [engine checkout](#rebuild-the-engine) can also enable the audit build on Apple Silicon. It reruns rejected triangles through the full solver and checks each packet hit against an individual Bullet ray. The [standalone test](../runtime/bridge/check_wheels.cpp) also covers winding, equal-distance hits, signed zero, near-edge coordinates and repeated mesh replacement.

```sh
cmake -S runtime/bridge -B target/audit -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 -DPOLYDECOMP_DIR="$PD" -DPOLYSIM_AUDIT=ON
cmake --build target/audit --target polysim_adapter check_wheels -j3
target/audit/check_wheels
POLYSIM_DECOMP_LIB="$PWD/target/audit/lib" cargo test --locked --profile measure \
  --test physics --test validation -- --include-ignored
```
