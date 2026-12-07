#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The test fixtures in tests/data/, from open-crank's own run.

  tools/fixtures.py <open-crank build dir>           write them
  tools/fixtures.py <open-crank build dir> --check   exit 1 if a fresh run differs

Runs open-crank's `open-crank-run --machine crane
scenarios/crane/movements_light.csv` (in memory, the reference controller) with
--trace and --frames, keeps the trace whole and, of the frame log, only the
three messages the puppet reads (OC_CRANE_SENSORS, OC_CRANE_VALVES, EEC1), and
gzips both without a timestamp (gzip -n), so the files are reproducible.
The build must be open-crank v1.0.0; its source tree is the build's parent
unless --src says otherwise.
"""
import argparse
import gzip
import os
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from ohm import codec  # noqa: E402

DATA = ROOT / "tests" / "data"
SCENARIO = "scenarios/crane/movements_light.csv"
KEEP = {codec.PGN_CRANE_SENSORS, codec.PGN_CRANE_VALVES, codec.PGN_EEC1}


def run(build, src):
    with tempfile.TemporaryDirectory() as tmp:
        trace, frames = os.path.join(tmp, "t.csv"), os.path.join(tmp, "f.csv")
        subprocess.run([os.path.join(build, "open-crank-run"), "--machine", "crane", SCENARIO,
                        "--trace", trace, "--frames", frames],
                       cwd=src, check=True, stdout=subprocess.DEVNULL)
        kept = []
        for line in open(frames):
            if line.startswith(("#", "t_s,")) or codec.pgn_of(int(line.split(",")[4], 16)) in KEEP:
                kept.append(line)
        return open(trace).read(), "".join(kept)


def gz(text):
    return gzip.compress(text.encode(), compresslevel=9, mtime=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("build")
    ap.add_argument("--src", default=None)
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    build = os.path.abspath(a.build)
    src = os.path.abspath(a.src or os.path.join(build, ".."))
    trace, frames = run(build, src)
    files = {"movements_light.trace.csv.gz": trace, "movements_light.frames.csv.gz": frames}
    bad = 0
    for name, text in files.items():
        path = DATA / name
        if a.check:
            same = path.exists() and gzip.decompress(path.read_bytes()).decode() == text
            print(f"  {'ok  ' if same else 'DIFF'} {name}")
            bad += not same
        else:
            DATA.mkdir(parents=True, exist_ok=True)
            path.write_bytes(gz(text))
            print(f"  wrote {name}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
