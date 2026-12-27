# Your first PolySim driver

Copy this folder anywhere. It is an independent Rust app with a [Cargo manifest](Cargo.toml) and [one source file](src/main.rs). It uses the public Git dependency and the track exports included in the library. There are no relative paths into the parent repository.

With [Rust 1.94+](https://rustup.rs/) and a C toolchain installed, open a terminal in this folder. The first build needs internet access and can take a few minutes.

```sh
cargo run --release
cargo test --locked --release
```

Expect `Finished at tick 3623 | 216.8 km/h` and one passing test. Keep the generated `Cargo.lock` in your own project to reuse the same library revision.

## Try your track

Save a PolyTrack v5 or v6 **track export** as plain text in `track.txt` next to `Cargo.toml`. For a ready-made file, try [Summer 1](https://raw.githubusercontent.com/Yann1s2/polysim-fast/main/examples/summer1.txt).

```sh
cargo run --locked --release -- track.txt
```

The car holds the throttle. If it misses the finish, the program stops after 10,000 ticks (10 simulated seconds) and reports its speed.

To steer on your own track, replace `drive(&code, full_throttle)?` in `src/main.rs` with this expression.

```rust
drive(&code, |tick| PlayerController {
    right: (1_200..1_600).contains(&tick),
    ..full_throttle(tick)
})?
```

You now steer right for 400 ticks, then continue straight. The [API guide](https://github.com/Yann1s2/polysim-fast/blob/main/docs/api.md) covers other controls, checkpoints, multiple cars and parallel search. Read the [setup tips](https://github.com/Yann1s2/polysim-fast#troubleshooting) if a build or track fails.
