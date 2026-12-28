"""Compare the pinned Rust revisions or a local profiled engine against original PolySim."""
import argparse
from contextlib import ExitStack
from hashlib import sha256
import json
import os
from pathlib import Path
import platform
from shutil import copyfile
from statistics import geometric_mean, median
from subprocess import PIPE, Popen, check_output, run
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
REVISIONS = {
    "SpideyZac/polysim": "7266c446730196543bcd6336d671b3bdd613dbbc",
    "Yann1s2/polysim-fast": "978931b9bf51399462dd1a880ee7abdf09759d8b",
}
MODULE = "d4ef02676973d41afc34b23b5248f6950b35dc4cc7e3047e3a9c6bd88e4c180e"
WARMUPS = 4
# Keep the seven drives from compare_native.rs. Two extra tests get separate scores.
DRIVES = [
    ("winter", "winter-sprint", 3623),
    ("forward", "summer1", 1000),
    ("barrier", "summer1", 14500),
    ("mixed", "summer1", 26000),
    ("desert", "desert-ridge", 14000),
    ("bank", "high-bank", 4000),
    ("ramp", "ramp-gap", 5989),
]
BONUS = [("grid", "summer1", 500), ("clone", "summer1", 4096)]


def build(directory, repo, commit, adapter=None):
    # Both commits are in the fork's history. Fall back to GitHub for shallow clones.
    source = ROOT
    if run(["git", "cat-file", "-e", commit], cwd=ROOT, stderr=PIPE).returncode:
        source = f"https://github.com/{repo}.git"
    run(["git", "init", "-q", directory], check=True)
    run(["git", "fetch", "-q", "--depth=1", source, commit], cwd=directory, check=True)
    run(["git", "checkout", "-q", "--detach", commit], cwd=directory, check=True)
    driver = directory / "src/bin/timed_replay.rs"
    driver.parent.mkdir()
    copyfile(ROOT / "benches/drivers/upstream.rs", driver)
    target = directory / "target"
    env = dict(os.environ, CARGO_TARGET_DIR=str(target))
    env.pop("POLYSIM_NATIVE_RS", None)
    env.pop("POLYSIM_DECOMP_LIB", None)
    if adapter:
        env["POLYSIM_DECOMP_LIB"] = str(adapter)
    if "POLYSIM_WASM" in env or (ROOT / "physics.wasm").exists():
        env["POLYSIM_WASM"] = str(Path(env.get("POLYSIM_WASM", ROOT / "physics.wasm")).resolve())
    run(["cargo", "build", "--locked", "--release", "--bin", "timed_replay"],
        cwd=directory, env=env, check=True)
    return target / "release" / ("timed_replay.exe" if os.name == "nt" else "timed_replay")


def send(child, message):
    child.stdin.write((message + "\n").encode())
    child.stdin.flush()


def trace(child, updates):
    send(child, "verify")
    data = child.stdout.read(227 * updates)
    if len(data) != 227 * updates:
        raise RuntimeError("incomplete replay output")
    return data


def measure(children, name, track, count, pairs):
    cars = 16 if name == "grid" else 1
    row = dict(name=name, track=track, iterations=count)
    for child in children:
        send(child, f"{name} examples/{track}.txt {count} {cars}")
    if name != "clone":
        row["cars"] = cars
        # The reusable output buffer can retain trailing bytes after a reset.
        # Compare like with like, both on first use and after one complete drive.
        for stage in ("first", "warm"):
            a, b = [trace(child, count * cars) for child in children]
            row[stage + "_sha256"] = [sha256(data).hexdigest() for data in (a, b)]
            if a != b:
                pos = next(i for i in range(len(a)) if a[i] != b[i])
                row["first_different_update"] = pos // 227 + 1
                return row
    samples = []
    for i in range(WARMUPS + pairs):
        times = [0, 0]
        for side in (i % 2, 1 - i % 2):
            send(children[side], "run")
            times[side] = int(children[side].stdout.readline())
            if times[side] <= 0:
                raise RuntimeError("invalid timing")
        if i >= WARMUPS:
            samples.append(times)
    if name != "clone":
        for child, expected in zip(children, (a, b)):
            if trace(child, count * cars) != expected:
                raise RuntimeError(f"{name} output changed after repeated resets")
    ratios = [a_ns / b_ns for a_ns, b_ns in samples]
    row.update(median_ms=[median(side) / 1e6 for side in zip(*samples)],
               speedup=median(ratios), wins=sum(r > 1 for r in ratios), pairs_ns=samples)
    return row


def benchmark(binaries, working_dir, pairs, revisions=REVISIONS, decomp=False):
    digest = sha256((working_dir / "physics.wasm").read_bytes()).hexdigest()
    if digest != MODULE:
        raise RuntimeError("unexpected physics module")
    results = []
    with ExitStack() as stack:
        children = [stack.enter_context(Popen([exe], cwd=working_dir, stdin=PIPE, stdout=PIPE))
                    for exe in binaries]
        try:
            for case in (DRIVES if decomp else DRIVES + BONUS):
                row = measure(children, *case, pairs)
                for child in children:
                    send(child, "next")
                results.append(row)
                print({k: v for k, v in row.items() if k != "pairs_ns" and not k.endswith("_sha256")},
                      file=sys.stderr, flush=True)
            for child in children:
                child.stdin.close()
                if child.wait():
                    raise RuntimeError("driver exited with an error")
        finally:
            for child in children:
                if child.poll() is None:
                    child.terminate()
    comparable = [r for r in results[:len(DRIVES)] if "speedup" in r]
    if decomp and [r["name"] for r in comparable] != [n for n, _, _ in DRIVES if n != "desert"]:
        raise RuntimeError("unexpected set of matching replays")
    if decomp:
        desert = next(r for r in results if r["name"] == "desert")
        if desert.get("first_different_update") != 7834 or desert.get("first_sha256") != [
            "d76a059bd5ff82cb26cdd45b178e470e57d233f273fcbd9b03cf091de1e2c276",
            "088bec2ba95c8cc8a904ed8bdeffdab33e2c753082dc3be4fa5c04930b2c4b32",
        ]:
            raise RuntimeError("unexpected Desert Ridge trajectory")
    return dict(revisions=revisions, module_sha256=digest,
                backend="polydecomp" if decomp else "native",
                rustc=check_output(["rustc", "-V"], text=True).strip(),
                platform=platform.platform(), machine=platform.machine(),
                cpu=check_output(["sysctl", "-n", "machdep.cpu.brand_string"], text=True).strip()
                if sys.platform == "darwin" else platform.processor(),
                warmup_pairs=WARMUPS, measured_pairs=pairs,
                columns=["original", "fork"], single_car_drives=[r["name"] for r in comparable],
                geometric_mean_speedup=geometric_mean(r["speedup"] for r in comparable),
                results=results)


def report(data):
    # Keep each pair together when reviewing the raw measurements on GitHub.
    import re
    print(re.sub(r"\[\s+(\d+),\s+(\d+)\s+\]", r"[\1, \2]", json.dumps(data, indent=2)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=int, default=32)
    engine = parser.add_mutually_exclusive_group()
    engine.add_argument("--bundled", action="store_true",
                        help="compare HEAD using its bundled Apple Silicon runtime")
    engine.add_argument("--decomp", type=Path, metavar="LIB_DIR",
                        help="test HEAD with the prebuilt PolyDecomp adapter (single-car only)")
    args = parser.parse_args()
    if args.bundled and (sys.platform != "darwin" or platform.machine() != "arm64"):
        parser.error("--bundled requires an Apple Silicon Mac")
    fast = bool(args.decomp or args.bundled)
    if args.pairs < 2 or args.pairs % 2:
        parser.error("use a positive even number of pairs")
    with TemporaryDirectory(prefix="polysim-") as tmp:
        base = Path(tmp)
        revisions = REVISIONS.copy()
        if fast:
            revisions["Yann1s2/polysim-fast"] = check_output(
                ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
        original, fork = [
            build(base / repo.split("/")[1], repo, sha,
                  args.decomp.resolve() if args.decomp and repo == "Yann1s2/polysim-fast" else None)
            for repo, sha in revisions.items()
        ]
        working_dir = base / "polysim-fast"
        local = Path(os.environ.get("POLYSIM_WASM", ROOT / "physics.wasm"))
        # Use the native build's verified module for the original Wasmtime engine too.
        if not local.exists():
            local = next((working_dir / "target/release/build").glob("polysim-*/out/polytrack-0.6.3.wasm"))
        copyfile(local, working_dir / "physics.wasm")
        result = benchmark([original, fork], working_dir, args.pairs, revisions, fast)
        if args.bundled:
            result["runtime_sha256"] = sha256(
                (working_dir / "runtime/macos-arm64/libpolysim_runtime.a").read_bytes()
            ).hexdigest()
        report(result)


if __name__ == "__main__":
    main()
