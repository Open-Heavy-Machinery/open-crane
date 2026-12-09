#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The limiter's held cut (open-crank v1.3.0, SR-43), measured from a `candump -L` log of a run.

  held_cut.py <candump -L log, plain or .xz>... [--cab 0x31]

For each movement the limiter cuts (hoist up, luff down, telescope out), an **episode** starts when the
controller's OC_CRANE_VALVES reads the limiter's STOP while the cab's lever for that movement is pushed the
way the cut stops (1 % or more). It ends when that lever leaves that way: inside the 1 % dead band, or the
other way. Within its episodes, for each movement:
  - the time the limiter spent outside STOP (with the hold, the state follows the utilisation as sent, and
    may leave STOP while the lever is held);
  - the **reopenings**: how often the cut spool opened that way again (more than 0.1 %, two bits), each
    counted once until it closes;
  - the widest the spool opened.

With open-crank v1.3.0 a held lever never reopens its cut; with v1.2.0 it did, as the limiter left its stop
(docs/cab.md, "What the cab showed"). The levers are read from the cab's address (0x31 by default), the
valves from the controller's (0x27). Standard library only.

It was written for the measurement in docs/measurements/2026-12-08-lmb-hold-board/, whose copy stays there
as that measurement's evidence; this one gives the same figures (tests/test_held_cut.py checks it).
"""
import argparse
import lzma
import sys

CONTROLLER = 0x27
PGN_LEVERS = 0xFF50
PGN_VALVES = 0xFF51
STOP = 2                 # OC_CRANE_VALVES' limiter state: 0 normal, 1 warning, 2 stop
THAT_WAY_PCT = 1.0       # a lever at 1 % or more that way
OPEN_PCT = 0.1           # a spool open: more than 0.1 % (two bits of 0.05 %)
MAX_DT_S = 0.05          # a gap in the valves longer than this counts as 50 ms

# (movement, lever and spool index, the sign the cut stops)
AXES = (("hoist up", 0, +1), ("luff down", 1, -1), ("tele out", 2, +1))


def bits(data, start, n):
    return (int.from_bytes(data, "little") >> start) & ((1 << n) - 1)


def frames(lines):
    """(time, 29-bit id, data) from `candump -L` lines: `(t) iface ID#DATA`."""
    for line in lines:
        p = line.split()
        if len(p) < 3 or "#" not in p[2]:
            continue
        cid, hexd = p[2].split("#", 1)
        yield float(p[0].strip("()")), int(cid, 16), bytes.fromhex(hexd)


def analyse(lines, cab=0x31):
    """{movement: {episodes, held_out_of_stop_s, reopen, max_spool}} over one log."""
    lever = [0.0] * 4
    have_levers = False
    episode = [None] * len(AXES)
    spool_open = [False] * len(AXES)
    res = {name: dict(episodes=0, held_out_of_stop_s=0.0, reopen=0, max_spool=0.0) for name, _i, _s in AXES}
    last_t = None
    for t, cid, d in frames(lines):
        pgn, sa = (cid >> 8) & 0xFFFF, cid & 0xFF
        if pgn == PGN_LEVERS and sa == cab and len(d) == 8:
            lever = [bits(d, 16 * i, 16) * 0.01 - 320 for i in range(4)]
            have_levers = True
        elif pgn == PGN_VALVES and sa == CONTROLLER and len(d) == 8 and have_levers:
            spool = [bits(d, 12 * i, 12) * 0.05 - 100 for i in range(4)]
            state = bits(d, 56, 2)
            dt = 0.0 if last_t is None else min(t - last_t, MAX_DT_S)
            last_t = t
            for k, (name, i, sign) in enumerate(AXES):
                that_way = lever[i] * sign >= THAT_WAY_PCT
                r = res[name]
                if episode[k] is None and state == STOP and that_way:
                    episode[k] = t
                    r["episodes"] += 1
                    spool_open[k] = False
                elif episode[k] is not None and not that_way:
                    episode[k] = None
                if episode[k] is None:
                    continue
                if state != STOP:
                    r["held_out_of_stop_s"] += dt
                opened = spool[i] * sign
                if opened > OPEN_PCT:
                    if not spool_open[k]:
                        r["reopen"] += 1
                    spool_open[k] = True
                    r["max_spool"] = max(r["max_spool"], opened)
                else:
                    spool_open[k] = False
    return res


def report(res):
    return [f"  {name:9s} episodes {r['episodes']:2d}  held outside STOP {r['held_out_of_stop_s']:6.1f} s  "
            f"reopenings {r['reopen']:3d}  max spool {r['max_spool']:5.1f} %" for name, r in res.items()]


def main(argv=None):
    ap = argparse.ArgumentParser(description="the limiter's held cut, from candump -L logs")
    ap.add_argument("logs", nargs="+", help="candump -L logs, plain or .xz")
    ap.add_argument("--cab", type=lambda s: int(s, 0), default=0x31, help="the cab's source address (default 0x31)")
    args = ap.parse_args(argv)
    for path in args.logs:
        opener = lzma.open if path.endswith(".xz") else open
        with opener(path, "rt") as f:
            res = analyse(f, args.cab)
        print("==", path.replace("\\", "/").split("/")[-2] if "/" in path else path)
        print("\n".join(report(res)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
