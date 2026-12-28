#!/bin/sh
# Repackage a trained adapter as machine code for Apple Silicon.
# Run from the repository root after sh tools/build_profiled.sh "$PD".
set -eu
pd=${1:?supply the absolute path to the engine checkout}
profile=${POLYSIM_PROFILE_DIR:-"$PWD/target/polydecomp-pgo"}/stress.profdata
test -f "$profile" || { echo "Missing $profile" >&2; exit 1; }
test "$(uname -sm)" = "Darwin arm64" || { echo "Build on Apple Silicon" >&2; exit 1; }
case "$pd" in /*) ;; *) echo "Use an absolute path" >&2; exit 1 ;; esac
export MACOSX_DEPLOYMENT_TARGET=11.0
mkdir -p target
dir=$(mktemp -d "$PWD/target/pack.XXXXXXXX")
src="$PWD/runtime/bridge"
cd "$dir"
CC=clang CXX=clang++ cmake -S "$src" -B build -DPT_NATIVE_ARCH=OFF -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=11.0 -DPOLYDECOMP_DIR="$pd" \
    -DCMAKE_CXX_FLAGS="-mcpu=apple-m1 -fprofile-use=\"$profile\" -ffile-prefix-map=\"$dir\"=. -ffile-prefix-map=\"$src\"=. -ffile-prefix-map=\"$pd\"=." \
    -DCMAKE_C_FLAGS="-mcpu=apple-m1 -ffile-prefix-map=\"$pd\"=."
if grep -q -- '-march=native' build/build.ninja; then
    echo "Unexpected host-specific compiler flags" >&2
    exit 1
fi
cmake --build build --target polysim_adapter -j2
printf '%s\n' _ps_pd_car _ps_pd_delete _ps_pd_drop _ps_pd_hull _ps_pd_new _ps_pd_part _ps_pd_step _ps_pd_test > exports.txt
set --
while read -r fn; do set -- "$@" "-Wl,-u,$fn"; done < exports.txt
clang++ -arch arm64 -mmacosx-version-min=11.0 -r -nostdlib -Wl,-exported_symbols_list,exports.txt \
    -Wl,-map,runtime.map "$@" -Lbuild/lib -lpolysim_adapter -lpolytrack_physics -lpt_bullet -lpt_detmath -o selected.o
strip -x -o polysim_arm64.o selected.o
ZERO_AR_DATE=1 ar rcs libpolysim_runtime.a polysim_arm64.o
nm -gjU polysim_arm64.o | LC_ALL=C sort | diff -u exports.txt -
otool -l polysim_arm64.o > sections.txt
grep -q 'minos 11.0' sections.txt
if grep -Eq '__LLVM|__DWARF|__bitcode' sections.txt || grep -iEq 'gimpact|dantzig' runtime.map ||
   strings -a libpolysim_runtime.a | grep -iEq '/Users/|/Volumes/|/tmp/|/Applications/|^[[:alnum:]_/-]+\.(c|cpp|h|cc|hpp)$'; then
    echo "Review archive contents before use" >&2
    exit 1
fi
shasum -a 256 "$dir/libpolysim_runtime.a"
