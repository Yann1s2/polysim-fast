"""Compare the stock PolyDecomp C++ API and the packaged runtime on its own native trace."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
import sys
from subprocess import check_output, run
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
TRACE = "0d95fbab3282f62fcde1f4b74397590c24be4f520eebccb3147b7fac7e6ae78b"
REVISION = "e63abf88fa74e282e42d02078e1e4092a8d4cc16"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("engine", type=Path, help="PolyDecomp checkout with submodules")
    parser.add_argument("--pairs", type=int, default=12)
    args = parser.parse_args()
    if args.pairs < 2 or args.pairs % 2:
        parser.error("use an even positive number of pairs")
    pd = args.engine.resolve()
    trace = pd / "test/traces/all.pttrace"
    if sha256(trace.read_bytes()).hexdigest() != TRACE:
        parser.error("unexpected trace file")
    if check_output(["git", "rev-parse", "HEAD"], cwd=pd, text=True).strip() != REVISION:
        parser.error("expected PolyDecomp " + REVISION)
    runtime = ROOT / "runtime/macos-arm64/libpolysim_runtime.a"
    with TemporaryDirectory() as tmp:
        build = Path(tmp)
        run(["cmake", "-S", ROOT / "runtime/bridge", "-B", build, "-G", "Ninja",
             "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_OSX_ARCHITECTURES=arm64",
             "-DPOLYSIM_TUNED=OFF", f"-DPOLYDECOMP_DIR={pd}"], check=True, stdout=sys.stderr)
        run(["cmake", "--build", build, "--target", "polytrack_physics", "-j3"], check=True, stdout=sys.stderr)
        common = ["clang++", "-Wl,-dead_strip", "-std=c++17", "-O3", "-ffp-contract=off",
                  "-fno-fast-math", "-march=native", "-DNDEBUG", "-I" + str(pd / "src/optimized/include"),
                  "-I" + str(pd / "test/native"), ROOT / "benches/drivers/compare_engine.cpp"]
        stock, bundled = build / "stock", build / "bundled"
        run(common + ["-DPT_REPLAY_SIMULATION", "-L" + str(build / "lib"), "-lpolytrack_physics",
                      "-lpt_bullet", "-lpt_detmath", "-o", stock], check=True, stdout=sys.stderr)
        run(common + [runtime, "-o", bundled], check=True, stdout=sys.stderr)
        samples = []
        for i in range(args.pairs + 2):
            times = [0, 0]
            for side in (i % 2, 1 - i % 2):
                times[side] = int(check_output([(stock, bundled)[side], trace]))
            if i >= 2:
                samples.append(times)
    ratios = [a / b for a, b in samples]
    print(json.dumps(dict(polydecomp=REVISION, trace_sha256=TRACE, frames=220000,
                          runtime_sha256=sha256(runtime.read_bytes()).hexdigest(),
                          columns=["stock_cpp", "bundled"], warmups=2, pairs_ns=samples,
                          median_ms=[median(v) / 1e6 for v in zip(*samples)],
                          wins=sum(r > 1 for r in ratios), speedup=median(ratios)), indent=2))


if __name__ == "__main__":
    main()
