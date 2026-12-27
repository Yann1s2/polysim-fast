#!/bin/sh
# Build the offline demo separately from the normal host-optimized examples.
set -eu
test "$(uname -sm)" = "Darwin arm64" || { echo "Build on Apple Silicon" >&2; exit 1; }
unset POLYSIM_DECOMP_LIB RUSTFLAGS
export MACOSX_DEPLOYMENT_TARGET=11.0
target=${CARGO_TARGET_DIR:-"$PWD/target"}/demo
export CARGO_ENCODED_RUSTFLAGS
CARGO_ENCODED_RUSTFLAGS=$(printf '%s\037%s\037%s\037%s' '-Ctarget-cpu=apple-m1' '-Cstrip=symbols' \
    "--remap-path-prefix=$PWD=polysim" "--remap-path-prefix=$HOME=local")
cargo build --locked --release --example drive --target-dir "$target" --target aarch64-apple-darwin -j3
exe="$target/aarch64-apple-darwin/release/examples/drive"
codesign --verify --strict "$exe"
if strings -a "$exe" | grep -Eq '/Users/|/private/tmp/|/Volumes/'; then
    echo 'Review embedded paths before distributing' >&2
    exit 1
fi
"$exe"
shasum -a 256 "$exe"
