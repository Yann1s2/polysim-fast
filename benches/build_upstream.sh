#!/bin/sh
# From the fork root run "sh benches/build_upstream.sh".
# Run the resulting binary there, or set POLYSIM_WASM to a local module.
set -eu
revision=7266c446730196543bcd6336d671b3bdd613dbbc
tmp=${TMPDIR:-/tmp}
work=$(mktemp -d "${tmp%/}/polysim-upstream.XXXXXXXX")
git init -q "$work"
git -C "$work" fetch -q --depth=1 https://github.com/SpideyZac/polysim.git "$revision"
git -C "$work" checkout -q --detach FETCH_HEAD
mkdir -p "$work/examples/replays"
cp examples/*.txt "$work/examples/"
sed 's/impl Into<polysim::physics::PhysicsBackend>/polysim::physics::PolyTrackPhysics/' \
    examples/replays/mod.rs > "$work/examples/replays/mod.rs"
sed -e '/^#\[cfg(.*polysim_decomp/d' -e '/^use polysim::physics::DecompPhysics/d' \
    -e 's/NativePhysics as DrivePhysics/{PolyTrackPhysics, create_engine}/' \
    -e '/^fn main() -> Result<()> {/a\
    let engine = create_engine();\
    let path = std::env::var_os("POLYSIM_WASM").unwrap_or_else(|| "physics.wasm".into());\
    let module = wasmtime::Module::from_file(&engine, path)?;
' -e 's/DrivePhysics::new()?/PolyTrackPhysics::from_module(\&engine, \&module)?/' \
    examples/compare_native.rs > "$work/examples/compare_native.rs"
cat >> "$work/Cargo.toml" <<'TOML'

[dev-dependencies.sha2]
version = "0.10.9"

[profile.measure]
inherits = "release"
lto = false
codegen-units = 12
TOML
cd "$work"
RUSTFLAGS=-Ctarget-cpu=native cargo build --target-dir target --example compare_native --profile measure -j3
printf '%s\n' "$work/target/measure/examples/compare_native"
