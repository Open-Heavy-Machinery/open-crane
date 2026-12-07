#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Z6 offline: pairs each OC_CRANE_VALVES utilisation the board sent with the
oracle's utilisation from the last OC_CRANE_SENSORS and from the one before.

  z6_offline.py <oracle_util binary> <frames.csv[.xz]>

Frames after 4.5 s only (where Z6 starts). Prints, per pairing, n, p50, p99,
max of |board - oracle| in % and how many exceed 1 %.
"""
import csv, lzma, subprocess, sys

def main(util_bin, path):
    fh = lzma.open(path, "rt", newline="") if path.endswith(".xz") else open(path, newline="")
    rows = [r for r in csv.reader(fh) if r and not r[0].startswith("#")][1:]
    sens, ev = [], []
    for t, _tb, _d, _link, fid, _fl, _n, data, *_ in rows:
        v = int.from_bytes(bytes.fromhex(data), "little") if data else 0
        if fid == "18FF52FC":
            if (v >> 16) & 0xFFF > 0xFAF or (v >> 52) & 0xFFF > 0xFAF:
                continue
            sens.append((((v >> 16) & 0xFFF) * 0.025 - 5, ((v >> 28) & 0xFFF) * 0.02, ((v >> 52) & 0xFFF) * 0.1))
            ev.append(("s", len(sens) - 1))
        elif fid == "0CFF5127":
            u = (v >> 48) & 0xFF
            if u <= 250:
                ev.append(("v", float(t), u * 0.5))
    out = subprocess.run([util_bin], input="".join(f"{a} {b} {c}\n" for a, b, c in sens),
                         capture_output=True, text=True, check=True).stdout.split()
    util = [min(125.0, float(x)) for x in out]
    last, e0, e1, eb = None, [], [], []
    for e in ev:
        if e[0] == "s":
            last = e[1]
            continue
        if last is None or e[1] < 4.5:
            continue
        d0 = abs(e[2] - util[last])
        d1 = abs(e[2] - util[last - 1]) if last else d0
        e0.append(d0); e1.append(d1); eb.append(min(d0, d1))
    q = lambda x, f: sorted(x)[min(len(x) - 1, int(f * len(x)))]
    for name, x in (("the last sensors", e0), ("the sensors before", e1), ("the nearer of the two", eb)):
        print(f"  {name:22s} n {len(x)}  p50 {q(x, .5):.2f}  p99 {q(x, .99):.2f}  max {max(x):.2f}  over 1 %: {sum(v > 1 for v in x)}")

if __name__ == "__main__":
    main(*sys.argv[1:3])
