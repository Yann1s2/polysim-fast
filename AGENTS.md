# Working with PolySim Fast

PolySim Fast simulates PolyTrack cars in Rust. One update advances one car by one millisecond. The crate name is `polysim`. Use the [Rust API guide](docs/api.md) for state fields, controls, multi-car code and Wasmtime compatibility.

## Integrate the library into an app

- Start with [starter/Cargo.toml](starter/Cargo.toml) and [starter/src/main.rs](starter/src/main.rs). In an existing app, merge the dependencies and put the example in `examples/first.rs` to avoid overwriting the app’s entry point.
- In a copy of `starter/`, run `cargo run --release` once, then `cargo test --locked --release`. Expect `Finished at tick 3623 | 216.8 km/h`. The starter follows the public Git dependency on its first run. Keep the generated lockfile in your app.
- Use Rust 1.94+ and a C toolchain. The first default Cargo build needs network access to the registry and the verified physics module. For a prepared offline environment, set `POLYSIM_WASM` to the absolute path of the verified module and `CARGO_NET_OFFLINE=true`. [Other build options](docs/performance.md#save-the-translation)
- Track strings are built in under `polysim::tracks`. For an external track, pass a trimmed v5 or v6 export to `PreparedTrack::from_export_string`. Keep feature selection inside the library. Consumer packages can use the public constructors without defining their own Cargo features or build variables.

## Simulate a run

1. Choose `NativePhysics::new()?` for AI training, snapshots and parallel search. For a single replay, `DrivePhysics::new()?` selects the bundled C++ engine on Apple Silicon and native Rust elsewhere. The C++ engine serializes physics calls within a process and cannot take snapshots.
2. Prepare the track once and clone the handle for additional workers. Call `init()` once on each new worker, then `create_car(id)`. A worker returned by `snapshot.spawn()` is already initialized.
3. Set all five controls together. They persist until replaced. Call `update_car(id)` once per tick and car. Check `finish_frames` and impose a tick limit. Use `advance_car(id, ticks)` for a fixed positive count if intermediate events do not matter. `update_car_raw` also steps the car.
4. For branches, take a snapshot after the common inputs. Restore it before each attempt, or call `saved.evaluate` with a positive worker limit. The [search example](examples/search.rs) optimizes speed at tick 2,500. A finish-time objective needs a bounded loop and a policy for unfinished runs.

## Find the implementation

- [src/build/](src/build/) contains the Cargo build script and the WASM-to-Rust translator. [runtime/](runtime/) holds the collision data, C++ adapter and packaged Apple Silicon binaries.
- [benches/](benches/) contains the benchmark scripts and drivers. Keep the [raw results](docs/benchmarks/) separate from [README images](docs/images/). Run `python3 benches/plot_benchmarks.py` to regenerate the chart.
- [tools/](tools/) contains the setup checks, packaging scripts and reference worker. The [asset converters](tools/assets/) take an input path followed by an output path.

## Verify changes to this checkout

Run these from the repository root. The Apple Silicon `./drive` command runs a packaged demo. Use Cargo to exercise local Rust edits.

```sh
cargo run --locked --release --example drive
cargo run --locked --release --example turns
cargo run --locked --release --example search
cargo test --locked --profile measure
```

Winter Sprint should finish at tick 3,623. Turns should print 156.45 and 156.42 km/h. Search should select tick 1,025 among 16 candidates. Wall times vary.

- For README, starter, example or API changes, run `python3 tools/check_onboarding.py` with Python 3.9+. This builds an isolated consumer against the working tree and exercises the documented programs. Use `--published` after publication to check the public Git dependency.
- For physics changes, run `cargo test --locked --profile measure -- --include-ignored` and `cargo run --locked --profile measure --all-features --example compare -- --check`. The longer tests check recorded digests. [Reference worker instructions](docs/single-car.md#verify-the-outputs) explain direct byte comparisons.
- Keep replay output and asset verification intact. Investigate unexpected digests before updating references. Keep benchmark numbers tied to the measured hardware, backend, inputs and revision. The [4.02× result](docs/single-car.md#single-car-results) covers six single-car replays on an M2.

## Check GitHub Actions

[Onboarding](.github/workflows/onboarding.yml) runs the replay suite and consumer app on Linux, Windows and Intel macOS. The Mac also verifies the packaged demo and cross-compiles the ARM64 tests and examples.

[Apple Silicon](.github/workflows/apple-silicon.yml) runs the demo, the four additional C++ tests and the full onboarding suite natively for code, runtime and test changes and for version tags (`v*`). To check a specific revision when ARM64 runners are busy, use **Actions → Apple Silicon → Run workflow** and select an available image. For a local run on Apple Silicon, export `CARGO_BUILD_TARGET=aarch64-apple-darwin`, run `./drive`, then run the full replay and onboarding checks above.
