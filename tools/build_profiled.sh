#!/bin/sh
# Run from the PolySim root, with a local PolyDecomp checkout as argument.
# Build the C++ libraries twice. Train on stress inputs only, then run the
# regular uninstrumented parity tests separately before using the result.
set -eu
source_dir=${1:?expected an absolute path to PolyDecomp}
build=${POLYSIM_PROFILE_DIR:-"$PWD/target/polydecomp-pgo"}
case "$build" in /*) ;; *) echo 'use an absolute build directory' >&2; exit 1 ;; esac
case "$(uname -s)" in
  Darwin) profdata=$(xcrun --find llvm-profdata) ;;
  *) profdata=${LLVM_PROFDATA:-llvm-profdata} ;;
esac
configure_profile() {
    set -- -S runtime/bridge -B "$build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DPOLYDECOMP_DIR="$source_dir" -DPOLYSIM_TUNED=ON -DCMAKE_CXX_FLAGS="$1"
    if [ "$(uname -s)" = Darwin ]; then
        set -- "$@" "-DCMAKE_OSX_ARCHITECTURES=$(uname -m)"
    fi
    CC=clang CXX=clang++ cmake "$@"
    cmake --build "$build" --target polysim_adapter -j3
}

configure_profile -fprofile-generate
export POLYSIM_DECOMP_LIB="$build/lib"
cargo rustc --locked --profile measure --test physics --message-format=json-render-diagnostics \
    -j3 -- -C linker=clang -C link-arg=-fprofile-generate > "$build/compiler.jsonl"
trainer=$(python3 - "$build/compiler.jsonl" <<'PY'
import json
import sys

with open(sys.argv[1]) as lines:
    for row in map(json.loads, lines):
        if row.get("executable") and row["target"]["name"] == "physics":
            print(row["executable"])
            break
    else:
        sys.exit("training binary unavailable")
PY
)
LLVM_PROFILE_FILE="$build/stress.profraw" "$trainer" decomp::collision_stress --exact --ignored --test-threads=1
"$profdata" merge -output="$build/stress.profdata" "$build/stress.profraw"
configure_profile "-fprofile-use=$build/stress.profdata"
cargo test --locked --profile measure -j3 --lib --test physics --test validation -- --include-ignored --test-threads=2
printf 'Profiled libraries in %s/lib\n' "$build"
