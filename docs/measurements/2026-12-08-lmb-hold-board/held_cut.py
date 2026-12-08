#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Held-cut analysis (open-crank v1.3.0, SR-43) of a candump -L log: per cut axis, episodes from STOP with the lever
that way until the lever leaves that way; within them, time outside STOP and spool reopenings.

Usage: held_cut.py <candump -L log, plain or .xz>...   (levers from the cab at 0x31, valves from 0x27)
Standard library only."""
import lzma, sys
AX = [("hoist up", 0, +1), ("luff down", 1, -1), ("tele out", 2, +1)]
def u(data, start, n):
    v = int.from_bytes(data, "little"); return (v >> start) & ((1 << n) - 1)
def run(path):
    op = lzma.open if path.endswith(".xz") else open
    lever = [0.0] * 4; lev_ok = False
    ep = [None] * 3; res = {a[0]: dict(episodes=0, held_out_of_stop_s=0.0, reopen=0, max_spool=0.0) for a in AX}
    last_t = None; spool_open = [False] * 3
    with op(path, "rt") as f:
        for line in f:
            p = line.split()
            if len(p) < 3 or "#" not in p[2]: continue
            t = float(p[0].strip("()")); cid, hexd = p[2].split("#"); cid = int(cid, 16)
            d = bytes.fromhex(hexd)
            pgn = (cid >> 8) & 0xFFFF; sa = cid & 0xFF
            if pgn == 0xFF50 and sa == 0x31 and len(d) == 8:
                lever = [u(d, 16 * i, 16) * 0.01 - 320 for i in range(4)]; lev_ok = True
            elif pgn == 0xFF51 and sa == 0x27 and len(d) == 8 and lev_ok:
                spool = [u(d, 12 * i, 12) * 0.05 - 100 for i in range(4)]
                state = u(d, 56, 2)
                dt = 0.0 if last_t is None else min(t - last_t, 0.05); last_t = t
                for k, (name, i, sgn) in enumerate(AX):
                    that_way = lever[i] * sgn >= 1.0
                    r = res[name]
                    if ep[k] is None and state == 2 and that_way:
                        ep[k] = t; r["episodes"] += 1; spool_open[k] = False
                    elif ep[k] is not None and not that_way:
                        ep[k] = None
                    if ep[k] is not None:
                        if state != 2: r["held_out_of_stop_s"] += dt
                        sp = spool[i] * sgn
                        if sp > 0.1:
                            if not spool_open[k]: r["reopen"] += 1
                            spool_open[k] = True; r["max_spool"] = max(r["max_spool"], sp)
                        else:
                            spool_open[k] = False
    return res
for path in sys.argv[1:]:
    print("==", path.split("/")[-2])
    for name, r in run(path).items():
        print(f"  {name:9s} episodes {r['episodes']:2d}  held outside STOP {r['held_out_of_stop_s']:6.1f} s  reopenings {r['reopen']:3d}  max spool {r['max_spool']:5.1f} %")
