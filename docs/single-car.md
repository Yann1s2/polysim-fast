# Single-car physics with PolyDecomp

For long drives with one car, PolySim can call a local build of [SpideyZac’s PolyDecomp](https://github.com/SpideyZac/polydecomp). Access to the separate repository is required. The default [native Rust engine](performance.md) still supports snapshots, rewinding and parallel search. The C++ adapter serializes Bullet calls in one process and does not implement snapshots.

## Run a drive

These commands target Apple Silicon. Install Rust 1.94+, Python 3.9+, Ninja, CMake 3.20+ and Xcode command line tools with Apple Clang and `llvm-profdata`. From the PolySim repository, point `PD` at a separate checkout of PolyDecomp **e63abf88fa74e282e42d02078e1e4092a8d4cc16** with its pinned ammo.js submodule.

```sh
export PD=/absolute/path/to/polydecomp
sh tools/build_profiled.sh "$PD"
export POLYSIM_DECOMP_LIB="$PWD/target/polydecomp-pgo/lib"
cargo run --locked --release --example drive
```

The [build](../tools/build_profiled.sh) modifies generated sources inside the build directory. It trains Clang on 20 seeded stress drives, then rebuilds without instrumentation and runs the physics tests. The seven timed input sequences are separate. Keep build directories local and rebuild after changing CPU, compiler, adapter or engine.

With the variable set, the `drive` and `compare_native` examples use the adapter. In your own code, pass `polysim::physics::DecompPhysics::new()?` to `SimulationWorker::new`. The explicit `NativePhysics` constructor always selects Rust. Run `unset POLYSIM_DECOMP_LIB` to return to a standard build.

## Single-car results

The profiled [PolySim build at `4785a60`](https://github.com/Yann1s2/polysim-fast/tree/4785a6054f208253bd12df29b82a744dc66cacd8) reached **3.95×** the speed of [original PolySim](https://github.com/SpideyZac/polysim/tree/7266c446730196543bcd6336d671b3bdd613dbbc) across six matching drives. It ran faster in all 192 measured pairs on an Apple M2 with macOS 27.2, Rust 1.97.1 and Apple Clang 21. [Raw results](single-car-release.json) include every pair and the first and warm replay digests.

| Drive | Ticks | Original (ms) | PolyDecomp build (ms) | Speedup |
| --- | ---: | ---: | ---: | ---: |
| Winter Sprint to finish | 3,623 | 14.68 | 3.45 | **4.24×** |
| Summer 1, full throttle | 1,000 | 3.73 | 0.85 | **4.40×** |
| Summer 1, barrier contact | 14,500 | 119.34 | 38.62 | **3.09×** |
| Summer 1, mixed controls | 26,000 | 206.39 | 47.53 | **4.35×** |
| High Bank, oblique impact | 4,000 | 51.68 | 14.26 | **3.62×** |
| Ramp Gap to finish | 5,989 | 22.36 | 5.34 | **4.19×** |

To reach 5× on the same inputs, the optimized build would need to cut its current geometric mean runtime by another **21.0%**. At the observed original times, Winter Sprint would need to finish in 2.94 ms and the barrier test in 23.87 ms. Splitting the samples by which engine ran first gives 3.95× in both groups.

The [benchmark](../tools/benchmark_upstream.py) uses the [same driver](../tools/upstream.rs) and [paired timing method](performance.md#reproduce-the-comparison) as the 1.59× Rust comparison. The timer covers setting the controls, advancing physics and decoding the state every millisecond. Setup, resets between samples and validation are outside it. The engine recomputes every tick, including repeated input sequences. Four warm-up pairs precede 32 measured pairs in alternating order. Each row reports two median times and the median of the 32 within-pair ratios. The geometric mean weights each matching drive equally.

On Desert Ridge the original library uses different mountain vertices. The first difference appears at tick 7,834. Our 14,000 updates match the game worker. The [terrain diagnostic](../tools/desert.rs) and [earlier experiment](polydecomp.md#correctness) explain the exclusion.

After building the adapter above, run the following from a clean checkout. The command compares the current commit against original PolySim `7266c44`. Use an adapter built from the same commit.

```sh
python3 tools/benchmark_upstream.py --decomp "$POLYSIM_DECOMP_LIB" --pairs 32 > target/comparison.json
```

## What changed

- [Wheel rays](../bridge/wheel_rays.inl) share a traversal on ARM64. Each wheel keeps its own ordered list of triangles. The [cache](../bridge/cache.inl) reuses static geometry only when all four bounds tests still prove the same path. A ninth triangle or unsupported layout takes the ordinary ray path.
- [Hull support](../bridge/support.inl) projects four vertices at a time, retaining the first equal projection. The [separation test](../bridge/probe.inl) only skips a triangle when the original distance checks rule out contact. Existing contact manifolds and uncertain cases go through Bullet.
- [Tires](../bridge/tires.inl) compute the required parts of the wheel transform. The [vehicle update](../bridge/vehicle.inl) applies impulses in wheel order. A [free body](../bridge/free_body.inl) can skip constraint setup when there are no joints or contacts.
- Clang uses strict floating-point arithmetic with contraction disabled. The dominant remaining costs depend on the drive. On sustained impacts the full convex distance calculation is expensive. On straight sections the wheel queries and tire forces dominate.

## Verify the outputs

Both builds matched all **227 bytes per update** across **2,166,123 updates** on five tracks. The [existing suite](performance.md#replay-checks) covers 1,140,123. The [additional tests](../tests/validation.rs) add 26,000 updates with the timed mixed controls and a million held-out updates with irregular input durations and simultaneous buttons. These tests cover the measured builds and inputs. Other hardware, tracks and controls can expose differences.

To check the raw bytes, supply the four [PolyTrack 0.6.3 files](performance.md#replay-checks) and use Node 22+. Without `POLYSIM_REFERENCE_DIR` the tests compare recorded digests.

```sh
node tools/reference.mjs /path/to/0.6.3 --stress --validation
export POLYSIM_REFERENCE_DIR="$PWD/target/reference"
cargo test --locked --profile measure --lib --test physics --test validation -- --include-ignored
```

For a slower, independent check on Apple Silicon, enable the audit build. It reruns rejected triangles through the full solver and checks each packet hit against an individual Bullet ray. The [standalone test](../bridge/check_wheels.cpp) also covers winding, equal-distance hits, signed zero, near-edge coordinates and repeated mesh replacement.

```sh
cmake -S bridge -B target/audit -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 -DPOLYDECOMP_DIR="$PD" -DPOLYSIM_AUDIT=ON
cmake --build target/audit --target polysim_adapter check_wheels -j3
target/audit/check_wheels
POLYSIM_DECOMP_LIB="$PWD/target/audit/lib" cargo test --locked --profile measure \
  --test physics --test validation -- --include-ignored
```
