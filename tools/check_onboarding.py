#!/usr/bin/env python3
"""Exercise the published instructions in a separate Cargo package (Python 3.9+)."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FINISH = "Finished at tick 3623 | 216.8 km/h"


def blocks(path, language):
    text = (ROOT / path).read_text(encoding="utf-8")
    return re.findall(rf"^```{language}\n(.*?)^```", text, re.MULTILINE | re.DOTALL)


def check(app, args, *expected, success=True):
    print("cargo", *args, flush=True)
    result = subprocess.run(
        ["cargo", *args], cwd=app, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        encoding="utf-8", errors="replace", timeout=900,
    )
    if (result.returncode == 0) != success or any(s not in result.stdout for s in expected):
        raise SystemExit(result.stdout + f"\nUnexpected result. Expected {expected} (success={success})")


def exercise(app, published):
    manifest = (ROOT / "starter/Cargo.toml").read_text(encoding="utf-8")
    dependencies, = blocks("README.md", "toml")
    if not manifest.endswith(dependencies):
        raise SystemExit("The README and starter dependencies disagree")
    if not published:
        # Test the current working tree, including uncommitted changes, with no
        # repository-local features, cargo config, build variables or track files.
        source = 'git = "https://github.com/Yann1s2/polysim-fast.git"'
        if source not in manifest:
            raise SystemExit("Unexpected starter dependency")
        manifest = manifest.replace(source, "path = " + json.dumps(ROOT.as_posix()))
    (app / "Cargo.toml").write_text(manifest, encoding="utf-8")
    shutil.copytree(ROOT / "starter/src", app / "src")
    check(app, ["run", "--release"], FINISH)
    check(app, ["test", "--locked", "--release"], "winter_sprint ... ok")
    run = ["run", "--locked", "--release"]
    check(app, run + ["--", "--help"], "Usage: my-driver")
    track = app / "my track.txt"
    track.write_bytes((ROOT / "examples/summer1.txt").read_bytes())
    check(app, run + ["--", track.name], "No finish in 10000 ticks")
    steering, = blocks("starter/README.md", "rust")
    main = app / "src/main.rs"
    source = main.read_text(encoding="utf-8")
    before = "drive(&code, full_throttle)?"
    if source.count(before) != 1:
        raise SystemExit("Update the steering instructions in starter/README.md")
    main.write_text(source.replace(before, steering.strip()), encoding="utf-8")
    check(app, run + ["--", track.name], "10000 ticks")
    check(app, ["test", "--locked", "--release"], "winter_sprint ... ok")
    track.write_text("invalid export", encoding="utf-8")
    check(app, run + ["--", track.name], "Expected a PolyTrack", success=False)
    track.unlink()
    check(app, run + ["--", track.name], "Could not read", success=False)

    # Load the actual fenced programs, not a copy maintained just for testing.
    first, turns = blocks("README.md", "rust")
    two_cars, = blocks("docs/api.md", "rust")
    examples = app / "examples"
    examples.mkdir()
    for name, source in [("first", first), ("readme_turns", turns), ("two_cars", two_cars)]:
        (examples / f"{name}.rs").write_text(source, encoding="utf-8")
    for name in ["drive", "turns", "search"]:
        shutil.copyfile(ROOT / "examples" / f"{name}.rs", examples / f"{name}.rs")

    check(app, run + ["--example", "first"], FINISH)
    check(app, run + ["--example", "two_cars"], "Braking cost")
    check(app, run + ["--example", "drive"], "3623 ticks", "216.8 km/h at finish")
    for name in ["turns", "readme_turns"]:
        check(app, run + ["--example", name], "156.45 km/h", "156.42 km/h")
    check(app, run + ["--example", "search"], "16 candidates", "156.45 km/h", "tick 1025")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--published", action="store_true", help="use GitHub instead of the local checkout")
    args = parser.parse_args()
    os.environ.setdefault("CARGO_TARGET_DIR", str(ROOT / "target/onboarding"))
    with tempfile.TemporaryDirectory(prefix="polysim-") as directory:
        exercise(Path(directory), args.published)
    print("Starter, custom tracks, README, API guide and copied examples passed.")
