"""Compare two release builds of examples/compare_native.rs, one car at a time."""
import argparse
import json
import sys
from contextlib import ExitStack
from statistics import median
from subprocess import PIPE, Popen


def mac_cpu_clock():
    """Read CPU time of our two waiting child processes in milliseconds."""
    import ctypes as c

    # Darwin rusage_info_v0 starts with a UUID followed by user and system
    # time in Mach ticks. The timebase depends on the processor.
    proc = c.CDLL("/usr/lib/libproc.dylib", use_errno=True)
    system = c.CDLL("/usr/lib/libSystem.B.dylib")
    scale = (c.c_uint32 * 2)()
    if system.mach_timebase_info(c.byref(scale)):
        raise RuntimeError("could not read the Mach clock timebase")
    ms_per_tick = scale[0] / scale[1] / 1_000_000

    def read(pid):
        info = (c.c_uint64 * 12)()
        if proc.proc_pid_rusage(pid, 0, c.byref(info)):
            raise OSError(c.get_errno(), "could not read child CPU time")
        return (info[2] + info[3]) * ms_per_tick

    return read


def comparison(samples):
    ratios = [a / b for a, b in zip(*samples)]
    return dict(
        before_ms=median(samples[0]), after_ms=median(samples[1]),
        speedup=median(ratios), wins=sum(r > 1 for r in ratios),
        samples_ms=samples,
    )


def compare(before, after, pairs, clock=None):
    with ExitStack() as stack:
        engines = [
            stack.enter_context(Popen([binary], stdin=PIPE, stdout=PIPE, text=True))
            for binary in (before, after)
        ]
        try:
            for line in engines[0].stdout:
                name, ticks, digest = line.split()
                if engines[1].stdout.readline() != line:
                    raise ValueError(f"{name}: different drives or output bytes")
                samples = [[], []]
                cpu = [[], []]
                for n in range(pairs + 2):
                    # AB then BA. Discard one warm-up in each order.
                    for side in (n % 2, 1 - n % 2):
                        engine = engines[side]
                        if clock:
                            begin = clock(engine.pid)
                        print("run", file=engine.stdin, flush=True)
                        ms = float(engine.stdout.readline())
                        if n >= 2:
                            samples[side].append(ms)
                            if clock:
                                cpu[side].append(clock(engine.pid) - begin)
                row = dict(drive=name, ticks=int(ticks), sha256=digest, **comparison(samples))
                if clock:
                    row["cpu_including_reset"] = comparison(cpu)
                print(json.dumps(row), flush=True)
                for engine in engines:
                    print("next", file=engine.stdin, flush=True)
            if engines[1].stdout.readline():
                raise ValueError("different number of drives")
            if any(p.wait() for p in engines):
                raise RuntimeError("benchmark process failed")
        finally:
            for p in engines:
                if p.poll() is None:
                    p.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before")
    parser.add_argument("after")
    parser.add_argument("--pairs", type=int, default=36)
    parser.add_argument("--mac-cpu", action="store_true",
                        help="also measure child CPU time including the car reset (macOS)")
    args = parser.parse_args()
    if args.mac_cpu and sys.platform != "darwin":
        parser.error("--mac-cpu requires macOS")
    if args.pairs < 2 or args.pairs % 2:
        parser.error("--pairs must be positive and even")
    compare(args.before, args.after, args.pairs, mac_cpu_clock() if args.mac_cpu else None)
