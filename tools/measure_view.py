#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""ROADMAP v0.1 criterion 5 and v0.3 criterion 3, from the files a live run of
the view leaves.

  measure_view.py <poses.csv> <view.log> [--out summary.txt]

<poses.csv> is what `ohm_view.py --can IFACE --log poses.csv` or
`ohm_view.py --state udp --log poses.csv` wrote: one row per pose, with the
kernel's receive time of the frame or datagram (t_src, SO_TIMESTAMP) and the
wall time the model was posed (t_posed). A --state log has no clipped
columns: its model is posed as it is. <view.log> is the view's
standard output, whose last line `ohm_view: ...; fps N` the window prints when
it ends: at --duration, or stopped by Ctrl+C or SIGTERM in a free run
(`ohm_view: stopped by SIGINT; ...; fps N`).

It prints, and with --out writes:
  - the lag from a frame's kernel timestamp to its pose: p50, p99, max, n
    (criterion: p99 below 50 ms);
  - the window's frames per second over the run (criterion: 30 or more);
  - the poses that were clipped (--can only), and the gaps between poses above 100 ms
    (the view would have shown STALE);
  - PASS or FAIL for each threshold.
The lag stops at the pose: drawing and the swap to the screen come after it.
Exit 0 both thresholds met, 1 one is not, 2 the files are not what a live run
writes. Standard library only.
"""
import argparse
import csv
import re
import sys

LAG_P99_MAX_MS = 50.0
FPS_MIN = 30.0
GAP_S = 0.100   # the HUD's STALE threshold (ohm/sources.py STALE_S)


def bad(msg):
    print(f"measure_view: {msg}", file=sys.stderr)
    sys.exit(2)


def quantile(sorted_vals, f):
    return sorted_vals[min(len(sorted_vals) - 1, int(f * len(sorted_vals)))]


def read_poses(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows or "t_src" not in rows[0] or "t_posed" not in rows[0]:
        bad(f"{path}: no poses with t_src and t_posed (a --log of ohm_view.py?)")
    return rows


def read_fps(path):
    fps = None
    with open(path) as f:
        for line in f:
            m = re.search(r"^ohm_view: .*; fps ([0-9.]+)\s*$", line)
            if m:
                fps = float(m.group(1))
    if fps is None:
        bad(f"{path}: no 'fps' line; was the view run with a window, and ended by --duration, Esc, "
            "Ctrl+C or SIGTERM (an older ohm_view.py printed it at --duration only)?")
    return fps


def main(argv=None):
    ap = argparse.ArgumentParser(description="ROADMAP v0.1 criterion 5 from a live run's files")
    ap.add_argument("poses", help="ohm_view.py --log CSV")
    ap.add_argument("view_log", help="ohm_view.py's standard output (a window, ended by --duration or Ctrl+C)")
    ap.add_argument("--out", help="also write the summary to this file")
    args = ap.parse_args(argv)

    rows = read_poses(args.poses)
    fps = read_fps(args.view_log)
    t_src = [float(r["t_src"]) for r in rows]
    lags = sorted((float(r["t_posed"]) - t) * 1e3 for r, t in zip(rows, t_src))
    if lags[0] < 0:
        bad(f"a pose before its frame ({lags[0]:.3f} ms): "
            "t_src is not the kernel's wall-clock timestamp")
    gaps = [b - a for a, b in zip(t_src, t_src[1:]) if b - a > GAP_S]
    # the puppet's log flags clipped poses; the state view's (--state) has nothing to clip
    clipped = {k: sum(int(r[f"{k}_clipped"]) for r in rows) for k in ("luff", "boom", "hang")
               if f"{k}_clipped" in rows[0]}
    p99 = quantile(lags, 0.99)
    lag_ok, fps_ok = p99 < LAG_P99_MAX_MS, fps >= FPS_MIN

    lines = [
        f"poses: {len(rows)} over {t_src[-1] - t_src[0]:.1f} s of frames",
        f"lag from the frame's kernel timestamp to its pose, ms: p50 {quantile(lags, 0.50):.2f}, "
        f"p99 {p99:.2f}, max {lags[-1]:.2f} (n {len(lags)})",
        f"window: {fps:.1f} frames per second",
        f"gaps between poses above {GAP_S * 1e3:.0f} ms: {len(gaps)}"
        + (f" (longest {max(gaps) * 1e3:.1f} ms)" if gaps else ""),
        "clipped poses: " + (", ".join(f"{k} {n}" for k, n in clipped.items()) if clipped else "none (a --state log)"),
        f"{'PASS' if lag_ok else 'FAIL'} lag p99 {p99:.2f} ms < {LAG_P99_MAX_MS:.0f} ms",
        f"{'PASS' if fps_ok else 'FAIL'} {fps:.1f} fps >= {FPS_MIN:.0f}",
    ]
    text = "\n".join(lines) + "\n"
    sys.stdout.write(text)
    if args.out:
        with open(args.out, "w") as f:
            f.write(text)
    return 0 if lag_ok and fps_ok else 1


if __name__ == "__main__":
    sys.exit(main())
