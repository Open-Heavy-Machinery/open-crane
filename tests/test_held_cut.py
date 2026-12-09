#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""tools/held_cut.py on a short candump with one reopened cut and one held cut (tests/data/README.md).

1. The excerpt from open-crank v1.2.0 (the demo's run4, 2026-12-08): luffing down into the limiter's stop,
   the lever held; the stop released and the luff spool opened again: one episode, one reopening, the spool
   to 100 %.
2. The excerpt from open-crank v1.3.0 (the demo again, run1): the same, but the cut held (SR-43): one
   episode, the limiter out of its stop for part of it, and no reopening.
3. The whole file gives the sum, and the same lines as the copy kept with the measurement it was written
   for (docs/measurements/2026-12-08-lmb-hold-board/held_cut.py).

Exit 0 and "ALL OK" if every check passes. Standard library only.
"""
import lzma
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from tools import held_cut  # noqa: E402

LOG = os.path.join(HERE, "data", "held_cut.candump.log.xz")
EVIDENCE = os.path.join(ROOT, "docs", "measurements", "2026-12-08-lmb-hold-board", "held_cut.py")
FAILS = []


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        FAILS.append(what)


def excerpts():
    """The file's two excerpts, split at the gap between them (hours; the bus runs every 10 ms)."""
    with lzma.open(LOG, "rt") as f:
        lines = f.readlines()
    times = [float(line.split()[0].strip("()")) for line in lines]
    cut = next(i for i in range(1, len(times)) if times[i] - times[i - 1] > 60.0)
    return lines[:cut], lines[cut:]


def main():
    v120, v130 = excerpts()
    print("1. open-crank v1.2.0: the cut reopened while the lever was held")
    r = held_cut.analyse(v120)["luff down"]
    check(r["episodes"] == 1 and r["reopen"] == 1, f"one episode, one reopening ({r['episodes']}, {r['reopen']})")
    check(r["max_spool"] == 100.0, f"the luff spool opened to {r['max_spool']:.1f} %")
    check(r["held_out_of_stop_s"] > 1.0, f"the limiter out of its stop {r['held_out_of_stop_s']:.1f} s of it")

    print("2. open-crank v1.3.0: the cut held (SR-43)")
    r = held_cut.analyse(v130)["luff down"]
    check(r["episodes"] == 1 and r["reopen"] == 0 and r["max_spool"] == 0.0,
          f"one episode, no reopening, the spool shut ({r['episodes']}, {r['reopen']}, {r['max_spool']:.1f} %)")
    check(r["held_out_of_stop_s"] > 1.0,
          f"though the limiter left its stop for {r['held_out_of_stop_s']:.1f} s of it while the lever was held")
    for name in ("hoist up", "tele out"):
        check(held_cut.analyse(v120 + v130)[name]["episodes"] == 0, f"{name}: no episode in either")

    print("3. the whole file, and the measurement's own copy")
    out = subprocess.run([sys.executable, "-I", os.path.join(ROOT, "tools", "held_cut.py"), LOG],
                         capture_output=True, text=True, check=True).stdout.splitlines()
    check(out[2] == "  luff down episodes  2  held outside STOP    8.0 s  reopenings   1  max spool 100.0 %",
          f"two episodes, one reopening: {out[2].strip()}")
    old = subprocess.run([sys.executable, "-I", EVIDENCE, LOG], capture_output=True, text=True, check=True).stdout
    check(old.splitlines()[1:] == out[1:], "the same lines as docs/measurements/2026-12-08-lmb-hold-board/held_cut.py")
    if FAILS:
        print(f"{len(FAILS)} FAILED")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
