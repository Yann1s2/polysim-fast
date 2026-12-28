"""Time matching single-car drives, interleaving four independent processes."""
from contextlib import ExitStack
from itertools import permutations
from subprocess import Popen, PIPE
import argparse
import json

from compare_native import mac_cpu_clock


def benchmark(paths, n, cpu):
    with ExitStack() as stack:
        programs = {
            name: stack.enter_context(Popen([path], stdin=PIPE, stdout=PIPE, text=True))
            for name, path in paths.items()
        }
        try:
            cases = []
            for line in programs["rust"].stdout:
                headers = {name: (line if name == "rust" else p.stdout.readline()).split()
                           for name, p in programs.items()}
                case, ticks, digest = headers["rust"]
                cases.append(case)
                if any(headers[k] != headers["rust"] for k in ("stock", "candidate")):
                    raise ValueError(f"candidate mismatch: {headers}")
                active = list(programs)
                if headers["upstream"] != headers["rust"]:
                    # Upstream uses different mountain interpolation. Never
                    # report an upstream ratio for a different trajectory.
                    if (case != "desert" or ticks != "14000"
                            or digest != "088bec2ba95c8cc8a904ed8bdeffdab33e2c753082dc3be4fa5c04930b2c4b32"
                            or headers["upstream"][:2] != [case, ticks]
                            or headers["upstream"][2] != "d76a059bd5ff82cb26cdd45b178e470e57d233f273fcbd9b03cf091de1e2c276"):
                        raise ValueError(f"upstream mismatch: {headers}")
                    active.remove("upstream")
                wall = {k: [] for k in active}
                work = {k: [] for k in active}
                orders = list(permutations(active))
                for i in range(-2, n):
                    for name in orders[i % len(orders)]:
                        p = programs[name]
                        if cpu:
                            begin = cpu(p.pid)
                        print("run", file=p.stdin, flush=True)
                        ms = float(p.stdout.readline())
                        if i >= 0:
                            wall[name].append(ms)
                            if cpu:
                                work[name].append(cpu(p.pid) - begin)
                result = dict(drive=case, ticks=int(ticks), sha256=digest, wall_ms=wall)
                if cpu:
                    result["cpu_with_reset_ms"] = work
                if "upstream" not in active:
                    result["excluded_upstream_sha256"] = headers["upstream"][2]
                print(json.dumps(result), flush=True)
                for p in programs.values():
                    print("next", file=p.stdin, flush=True)
            if cases != ["winter", "forward", "barrier", "mixed", "desert", "bank", "ramp"]:
                raise RuntimeError(f"unexpected drives: {cases}")
            for p in programs.values():
                if p.stdout.readline() or p.wait():
                    raise RuntimeError("unequal scenario count or benchmark failure")
        finally:
            for p in programs.values():
                if p.poll() is None:
                    p.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for engine in ["upstream", "rust", "stock", "candidate"]:
        parser.add_argument(engine)
    parser.add_argument("--rounds", type=int, default=24)
    parser.add_argument("--mac-cpu", action="store_true")
    args = parser.parse_args()
    if args.rounds < 24 or args.rounds % 24:
        parser.error("rounds must be a positive multiple of 24")
    benchmark(dict(upstream=args.upstream, rust=args.rust, stock=args.stock, candidate=args.candidate),
              args.rounds, mac_cpu_clock() if args.mac_cpu else None)
