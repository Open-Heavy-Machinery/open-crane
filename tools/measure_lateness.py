#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""ROADMAP v0.3 criterion 2, from the lateness file of a paced run.

  measure_lateness.py <lateness.csv> [--out summary.txt]

<lateness.csv> is what `open-crank-accept --lateness` or `open-crank-sil
--lateness` (open-crank v1.1) wrote: one row per bench step, `step,late_us`,
how late the step woke up after its wall-clock deadline. It prints, and with
--out writes, the steps, p50, p99 and max in ms, the steps later than 1 ms,
and PASS or FAIL against the criterion: p99 below 1 ms and max below 10 ms.
Exit 0 met, 1 not met, 2 the file is not a lateness file. Standard library only.
"""
import argparse
import csv
import sys

P99_MAX_MS = 1.0
MAX_MS = 10.0


def quantile(sorted_vals, f):
    return sorted_vals[min(len(sorted_vals) - 1, int(f * len(sorted_vals)))]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("lateness")
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    try:
        rows = list(csv.DictReader(open(args.lateness, newline="")))
        late = sorted(float(r["late_us"]) / 1e3 for r in rows)
    except (OSError, KeyError, ValueError) as e:
        print(f"measure_lateness: {args.lateness}: not a lateness file ({e})", file=sys.stderr)
        return 2
    if not late:
        print(f"measure_lateness: {args.lateness}: no steps", file=sys.stderr)
        return 2
    p99, worst = quantile(late, 0.99), late[-1]
    ok_p99, ok_max = p99 < P99_MAX_MS, worst < MAX_MS
    text = "\n".join([
        f"steps: {len(late)}",
        f"lateness, ms: p50 {quantile(late, 0.50):.3f}, p99 {p99:.3f}, max {worst:.3f}",
        f"steps later than 1 ms: {sum(x > 1.0 for x in late)}",
        f"{'PASS' if ok_p99 else 'FAIL'} p99 {p99:.3f} ms < {P99_MAX_MS:.0f} ms",
        f"{'PASS' if ok_max else 'FAIL'} max {worst:.3f} ms < {MAX_MS:.0f} ms",
    ]) + "\n"
    sys.stdout.write(text)
    if args.out:
        with open(args.out, "w") as fh:
            fh.write(text)
    return 0 if ok_p99 and ok_max else 1


if __name__ == "__main__":
    raise SystemExit(main())
