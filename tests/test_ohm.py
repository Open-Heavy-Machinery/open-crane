#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Headless checks of the puppet view (open-crane v0.1), no bus needed.

1. The codec on hand-made frames, from open-crank's tests/test_crane_msgs.c
   at v1.0.0: the layout, "not available", saturation.
2. The codec on open-crank's own frames (tests/data, movements_light at
   v1.0.0): every OC_CRANE_SENSORS, OC_CRANE_VALVES and EEC1 frame decodes to
   its trace row within half its resolution.
3. Replay (ROADMAP criterion 1): at every row of the trace, the posed slew,
   luff, boom length and hook hang equal the trace's within 0.01 deg / 0.01 m,
   or are flagged as clipped; the luffing cylinder stays closed.
4. Stale (criterion 3): raised within 100 ms plus one 20 ms period after the
   last sensors frame, never while they arrive.
5. The boundary (the maintainer's decision of 2026-12-07): open-crane's core
   never imports the OHM adapter or opens a socket, and the adapter has no
   call that sends.
6. ohm_view.py --trace --headless writes one pose per row, the same as 3.
7. tools/measure_view.py (criterion 5's figures) on made-up logs in
   ohm_view.py's own format: it reads the lag and the fps, passes and fails
   at the thresholds, and refuses a log without the fps line.
8. v0.3's tools: tools/measure_lateness.py (criterion 2) passes and fails at
   each threshold and refuses a file that is not a lateness file;
   tools/measure_view.py reads a --state log, which has no clipped columns.
9. tests/check_vcan.py tells a frame read in another step (the wall clock) from
   any other difference, on open-crank's own frames with one of them changed.

Exit 0 and "ALL OK" if every check passes.
"""
import ast
import csv
import gzip
import io
import math
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(1, HERE)

from check_vcan import moved_frame  # noqa: E402
from ohm import codec  # noqa: E402
from ohm.pose import BOOM_RETRACTED_M, Puppet, Target  # noqa: E402
from ohm.sources import STALE_S, State, TraceSource  # noqa: E402
from ohm.view import LOG_COLUMNS, Session  # noqa: E402

TRACE = os.path.join(HERE, "data", "movements_light.trace.csv.gz")
FRAMES = os.path.join(HERE, "data", "movements_light.frames.csv.gz")
FAILS = []


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        FAILS.append(what)


def frame(fields):
    """8 bytes from {start_bit: (length, raw)}; unused bits are ones, as open-crank sends them."""
    word = (1 << 64) - 1
    for start, (length, raw) in fields.items():
        word &= ~(((1 << length) - 1) << start)
        word |= raw << start
    return word.to_bytes(8, "little")


def test_codec_vectors():
    print("1. the codec on hand-made frames (open-crank tests/test_crane_msgs.c, v1.0.0)")
    check(codec.pgn_of(0x18FF52FC) == codec.PGN_CRANE_SENSORS and codec.pgn_of(0x0CFF5127) == codec.PGN_CRANE_VALVES
          and codec.pgn_of(0x0CF00400) == codec.PGN_EEC1, "identifiers 0x18FF52FC, 0x0CFF5127, 0x0CF00400 -> PGNs")
    # valves: hoist 100 % is raw 4000 = 0xFA0; luff -100 % raw 0; 97.5 % is byte 6 = 195; warning is 01
    d = frame({0: (12, 4000), 12: (12, 0), 24: (12, 2001), 36: (12, 1333), 48: (8, 195), 56: (2, 1)})
    check(d[0] == 0xA0 and d[1] & 0x0F == 0x0F and d[1] & 0xF0 == 0 and d[2] == 0, "valves: layout bytes 0-2 as open-crank's test")
    v = codec.decode(0x0CFF5127, d)
    check(isinstance(v, codec.CraneValves) and abs(v.spool_pct[0] - 100.0) < 1e-9 and abs(v.spool_pct[1] + 100.0) < 1e-9
          and abs(v.spool_pct[2] - 0.05) < 1e-9 and abs(v.spool_pct[3] + 33.35) < 1e-9,
          "valves: spools 100, -100, 0.05, -33.35 %")
    check(v.utilisation_pct == 97.5 and v.lmb == "warning", "valves: utilisation 97.5 %, state warning")
    sat = codec.decode(0x0CFF5127, frame({0: (12, 0xFAF), 12: (12, 0), 48: (8, 250), 56: (2, 2)}))
    check(abs(sat.spool_pct[0] - 100.75) < 1e-9 and sat.utilisation_pct == 125.0 and sat.lmb == "stop",
          "valves: saturation 100.75 % and 125 % still valid, state stop")
    na = codec.decode(0x0CFF5127, frame({12: (12, 2000), 36: (12, 2000), 56: (2, 3)}))
    check(na.spool_pct[0] is None and na.spool_pct[1] == 0.0 and na.spool_pct[2] is None
          and na.utilisation_pct is None and na.lmb == "n/a", "valves: fields left out are not available")
    # sensors: 359.99 deg, 81.975 deg, 60 m, 249.9 m, 280.3 bar
    s = codec.decode(0x18FF52FC, frame({0: (16, 35999), 16: (12, 3479), 28: (12, 3000), 40: (12, 2499), 52: (12, 2803)}))
    check(isinstance(s, codec.CraneSensors) and abs(s.slew_deg - 359.99) < 1e-6 and abs(s.luff_deg - 81.975) < 1e-6
          and abs(s.boom_m - 60.0) < 1e-6 and abs(s.rope_m - 249.9) < 1e-6 and abs(s.cylinder_bar - 280.3) < 1e-6,
          "sensors: 359.99 deg, 81.975 deg, 60 m, 249.9 m, 280.3 bar")
    low = frame({0: (16, 0), 16: (12, 248), 28: (12, 635), 40: (12, 20), 52: (12, 0)})
    check(low[2] == 248 and low[3] & 0x0F == 0 and abs(codec.decode(0x18FF52FC, low).luff_deg - 1.2) < 1e-9,
          "sensors: luff 1.2 deg is raw 248, the -5 deg offset")
    part = codec.decode(0x18FF52FC, frame({16: (12, 2000), 40: (12, 100)}))
    check(part.slew_deg is None and part.luff_deg == 45.0 and part.boom_m is None and part.rope_m == 10.0
          and part.cylinder_bar is None, "sensors: fields left out are not available")
    e = codec.decode(0x0CF00401, bytes([0xF0, 125, 125, 0x00, 0x19, 0x27, 0xFF, 0xFF]))
    check(isinstance(e, codec.Eec1) and e.source == 1 and e.rpm == 800.0, "EEC1: 0x1900 is 800 rpm, from engine B")
    check(codec.decode(0x18FF52FC, bytes(7)) is None and codec.decode(0x18FF50FC, bytes(8)) is None,
          "a short frame and another PGN (OC_CRANE_LEVERS) are not decoded")


def read_trace():
    with gzip.open(TRACE, "rt", newline="") as f:
        return list(csv.DictReader(f))


def test_codec_on_open_crank_frames(rows):
    print("2. the codec on open-crank's own frames (movements_light, v1.0.0)")
    by_t = {round(float(r["t_s"]), 3): r for r in rows}
    with gzip.open(FRAMES, "rt", newline="") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    n = {"sensors": 0, "valves": 0, "eec1": 0}
    worst = {"slew": 0.0, "luff": 0.0, "boom": 0.0, "rope": 0.0, "util": 0.0, "rpm": 0.0}
    for fr in csv.DictReader(io.StringIO("".join(lines))):
        cid = int(fr["id"], 16)
        msg = codec.decode(cid, bytes.fromhex(fr["data"]))
        r = by_t[round(float(fr["t_s"]), 3)]
        if isinstance(msg, codec.CraneSensors):
            n["sensors"] += 1
            for k, col, attr in (("slew", "crane.slew_deg", "slew_deg"), ("luff", "crane.luff_deg", "luff_deg"),
                                 ("boom", "crane.boom_m", "boom_m"), ("rope", "crane.rope_m", "rope_m")):
                worst[k] = max(worst[k], abs(getattr(msg, attr) - float(r[col])))
        elif isinstance(msg, codec.CraneValves):
            n["valves"] += 1
            worst["util"] = max(worst["util"], abs(msg.utilisation_pct - float(r["crane.lmb_pct"])))
        elif isinstance(msg, codec.Eec1):
            n["eec1"] += 1
            col = "rpm" if msg.source == 0 else "engine2.rpm"
            worst["rpm"] = max(worst["rpm"], abs(msg.rpm - float(r[col])))
    check(n["sensors"] >= 1700 and n["valves"] >= 3500 and n["eec1"] >= 7000,
          f"frames decoded: {n['sensors']} sensors, {n['valves']} valves, {n['eec1']} EEC1")
    # half the frame's resolution, plus half the last digit the trace prints
    # (3 decimals for the crane's joints, 2 for rpm, 1 for crane.lmb_pct)
    bound = {"slew": 0.005 + 0.0005, "luff": 0.0125 + 0.0005, "boom": 0.01 + 0.0005, "rope": 0.05 + 0.0005,
             "util": 0.25 + 0.05, "rpm": 0.0625 + 0.005}
    for k, h in bound.items():
        check(worst[k] <= h + 1e-9, f"{k}: worst {worst[k]:.4f} within half the resolution and the trace's rounding ({h:g})")


def test_replay(rows):
    print("3. replay (criterion 1): every row posed within 0.01 deg / 0.01 m, or flagged")
    p = Puppet()
    worst = {"slew": 0.0, "luff": 0.0, "boom": 0.0, "hang": 0.0, "cyl": 0.0}
    clipped = unflagged = 0
    for r in rows:
        t = Target(float(r["crane.slew_deg"]), float(r["crane.luff_deg"]), float(r["crane.boom_m"]),
                   float(r["crane.rope_m"]), int(r["crane.reeving"]))
        q = p.pose(t)
        dslew = abs((q.slew_deg - t.slew_deg + 180.0) % 360.0 - 180.0)
        worst["slew"] = max(worst["slew"], dslew)
        worst["luff"] = max(worst["luff"], abs(q.luff_deg - t.luff_deg))
        worst["cyl"] = max(worst["cyl"], p.cylinder_error_m())
        if t.boom_m < BOOM_RETRACTED_M:
            clipped += 1
            unflagged += not q.boom_clipped
        else:
            worst["boom"] = max(worst["boom"], abs(q.boom_m - t.boom_m))
        if not q.hang_clipped:
            worst["hang"] = max(worst["hang"], abs(q.hang_m - t.rope_m / t.reeving))
    check(len(rows) == 3600, f"{len(rows)} rows")
    for k in ("slew", "luff"):
        check(worst[k] <= 0.01, f"{k}: worst {worst[k]:.2e} deg")
    for k in ("boom", "hang"):
        check(worst[k] <= 0.01, f"{k}: worst {worst[k]:.2e} m")
    check(unflagged == 0, f"rows below {BOOM_RETRACTED_M} m: {clipped}, all flagged as clipped")
    check(worst["cyl"] < 1e-6, f"the luffing cylinder closed at every row (worst {worst['cyl']:.1e} m)")
    q = p.pose(Target(10.0, 40.0, 12.7, 30.0, 1))
    check(q.boom_clipped and abs(q.boom_m - BOOM_RETRACTED_M) < 1e-9, "boom60's 12.7 m is drawn at 14.8 m and flagged")
    q = p.pose(Target(10.0, 40.0, 40.0, 1.0, 1))
    check(q.hang_clipped and abs(q.hang_m - 2.2) < 1e-6, "a hang shorter than the hoist's 2.2 m is clipped and flagged")


def test_stale():
    print("4. stale (criterion 3)")
    st = State()
    check(st.stale(0.0), "stale before the first frame")
    s = codec.CraneSensors(0.0, 45.0, 40.0, 30.0, 0.0)
    t, worst_running = 0.0, False
    while t < 1.0 + 1e-9:
        st.take(s, t)
        for k in range(20):                          # every millisecond until the next frame
            worst_running |= st.stale(t + k * 1e-3)
        t += 0.020
    last = st.sensors_t
    check(not worst_running, "never stale while a frame arrives every 20 ms")
    check(not st.stale(last + STALE_S - 1e-3), "not stale 99 ms after the last frame")
    check(st.stale(last + STALE_S + 0.020), "stale 100 ms plus one period after the last frame")


CORE = ("crane_core.py", "drive_crane.py", "gen_crane.py", "test_crane.py")
SENDS = {"send", "sendall", "sendto", "sendmsg", "sendfile"}   # the socket methods that transmit


def test_boundary():
    print("5. the boundary: the core does not know the adapter; the adapter does not send")
    for name in CORE:
        tree = ast.parse(open(os.path.join(ROOT, name)).read())
        mods = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                mods |= {a.name.split(".")[0] for a in node.names}
            elif isinstance(node, ast.ImportFrom) and node.module:
                mods.add(node.module.split(".")[0])
        check(not mods & {"ohm", "socket", "can"}, f"{name} imports neither ohm nor socket ({', '.join(sorted(mods))})")
    sends = []
    files = [os.path.join(ROOT, "ohm", n) for n in sorted(os.listdir(os.path.join(ROOT, "ohm"))) if n.endswith(".py")]
    for path in files + [os.path.join(ROOT, "ohm_view.py")]:
        for node in ast.walk(ast.parse(open(path).read())):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in SENDS:
                sends.append(f"{os.path.basename(path)}:{node.lineno} .{node.func.attr}()")
    check(not sends, f"no call that sends in ohm/ or ohm_view.py {sends}")


def test_headless_cli(rows):
    print("6. ohm_view.py --trace --headless --log")
    with tempfile.TemporaryDirectory() as tmp:
        log = os.path.join(tmp, "poses.csv")
        r = subprocess.run([sys.executable, "-E", "-s", os.path.join(ROOT, "ohm_view.py"), "--trace", TRACE,
                            "--headless", "--log", log], capture_output=True, text=True)
        check(r.returncode == 0, f"exit {r.returncode} {r.stderr.strip()[-200:]}")
        out = list(csv.DictReader(open(log))) if os.path.exists(log) else []
    check(len(out) == len(rows), f"{len(out)} poses for {len(rows)} rows")
    if out:
        worst = max(abs(float(o["luff_deg"]) - float(r["crane.luff_deg"])) for o, r in zip(out, rows))
        check(worst <= 0.01, f"the logged luff follows the trace (worst {worst:.2e} deg)")
        check(all(o["stale"] == "0" for o in out), "no row stale during a replay")


def test_measure_view():
    print("7. tools/measure_view.py on made-up logs of a live run")
    tool = os.path.join(ROOT, "tools", "measure_view.py")

    def run(lag_ms, fps_line):
        with tempfile.TemporaryDirectory() as tmp:
            poses, log = os.path.join(tmp, "poses.csv"), os.path.join(tmp, "view.log")
            with open(poses, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(LOG_COLUMNS)
                for k in range(500):   # 10 s of OC_CRANE_SENSORS; lag_ms(k) after each frame
                    t = 1.8e9 + 0.020 * k
                    row = dict.fromkeys(LOG_COLUMNS, "0")
                    row.update(t_src=f"{t:.6f}", t_posed=f"{t + lag_ms(k) / 1e3:.6f}", boom_clipped="1")
                    w.writerow(row[c] for c in LOG_COLUMNS)
            with open(log, "w") as f:
                f.write("ohm_view: poses 500; frames received 2000; lag ms p50 1 p99 2 max 3"
                        + (f"; fps {fps_line}" if fps_line is not None else "") + "\n")
            r = subprocess.run([sys.executable, "-E", "-s", tool, poses, log], capture_output=True, text=True)
            return r.returncode, r.stdout + r.stderr

    code, out = run(lambda k: 5.0 + (40.0 if k % 100 == 0 else 0.0), "59.8")
    check(code == 0 and "p99 45.00" in out and "59.8 frames" in out and "boom 500" in out,
          f"p99 45 ms at 59.8 fps passes ({code}: {out.strip().splitlines()[1:3]})")
    code, out = run(lambda k: 5.0 + (55.0 if k % 50 == 0 else 0.0), "59.8")
    check(code == 1 and "FAIL lag p99 60.00" in out, f"p99 60 ms fails ({code})")
    code, out = run(lambda k: 5.0, "29.9")
    check(code == 1 and "FAIL 29.9 fps" in out, f"29.9 fps fails ({code})")
    code, out = run(lambda k: 5.0, None)
    check(code == 2, f"a log without the fps line is refused ({code})")


def test_v03_tools():
    print("8. tools/measure_lateness.py and measure_view.py on a --state log")
    tool = os.path.join(ROOT, "tools", "measure_lateness.py")

    def lateness(late_us):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "lateness.csv")
            with open(path, "w") as f:
                f.write("step,late_us\n" + "".join(f"{k},{late_us(k)}\n" for k in range(1000)))
            r = subprocess.run([sys.executable, "-E", "-s", tool, path], capture_output=True, text=True)
            return r.returncode, r.stdout + r.stderr

    code, out = lateness(lambda k: 5000 if k == 7 else 100 + k % 50 * 10)   # p99 0.59 ms, max 5 ms
    check(code == 0 and "p99 0.590" in out and "max 5.000" in out and "later than 1 ms: 1" in out,
          f"p99 0.59 ms, max 5 ms passes ({code})")
    code, out = lateness(lambda k: 1200 if k % 50 == 0 else 100)            # 2 % at 1.2 ms
    check(code == 1 and "FAIL p99 1.200" in out, f"p99 1.2 ms fails ({code})")
    code, out = lateness(lambda k: 12000 if k == 3 else 100)
    check(code == 1 and "FAIL max 12.000" in out and "PASS p99" in out, f"max 12 ms fails ({code})")
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "x.csv")
        with open(path, "w") as f:
            f.write("t_s,x\n0,1\n")
        r = subprocess.run([sys.executable, "-E", "-s", tool, path], capture_output=True, text=True)
        check(r.returncode == 2, f"a file without late_us is refused ({r.returncode})")

    from ohm.state import LOG_COLUMNS as STATE_COLUMNS
    with tempfile.TemporaryDirectory() as tmp:
        poses, log = os.path.join(tmp, "poses.csv"), os.path.join(tmp, "view.log")
        with open(poses, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(STATE_COLUMNS)
            for k in range(1000):   # 10 s of states, 4 ms after each
                t = 1.8e9 + 0.010 * k
                row = dict.fromkeys(STATE_COLUMNS, "0")
                row.update(k=str(k), t_src=f"{t:.6f}", t_posed=f"{t + 0.004:.6f}")
                w.writerow(row[c] for c in STATE_COLUMNS)
        with open(log, "w") as f:
            f.write("ohm_view: poses 1000; datagrams received 1000; not drawn 0; lag ms p50 4 p99 4 max 4; fps 120.0\n")
        r = subprocess.run([sys.executable, "-E", "-s", os.path.join(ROOT, "tools", "measure_view.py"), poses, log],
                           capture_output=True, text=True)
        out = r.stdout + r.stderr
        check(r.returncode == 0 and "none (a --state log)" in out and "120.0 frames" in out,
              f"a --state log passes, with no clipped columns ({r.returncode})")


def test_moved_frame():
    print("9. tests/check_vcan.py: a controller's frame read in another step")
    with gzip.open(FRAMES, "rt") as f:
        frames = list(csv.DictReader(ln for ln in f if not ln.startswith("#")))
    k = next(i for i, fr in enumerate(frames) if fr["dir"] == "from_dut" and float(fr["t_s"]) > 20.0)
    t, can_id = float(frames[k]["t_s"]), frames[k]["id"]

    def changed(**fields):
        return frames[:k] + [dict(frames[k], **fields)] + frames[k + 1:]

    later = changed(t_s=f"{t + 0.01:.9f}")
    check(moved_frame(frames, frames, t) is None, "equal logs: none")
    m = moved_frame(frames, later, t + 0.01)
    check(m is not None and m[0] == can_id and abs(m[1] - t) < 1e-9 and abs(m[2] - t - 0.01) < 1e-9,
          f"read one step later, before the traces part: found ({m})")
    check(moved_frame(later, frames, t + 0.01) is not None, "the same in the other run: found")
    check(moved_frame(frames, later, t - 0.01) is None, "after the traces part: not a cause")
    check(moved_frame(frames, changed(data="00" * 8), t + 0.01) is None, "other data in the same step: not the clock")
    check(moved_frame(frames, changed(t_s=f"{t + 0.01:.9f}", data="00" * 8), t + 0.01) is None, "moved, with other data: not the clock")


def main():
    rows = read_trace()
    test_codec_vectors()
    test_codec_on_open_crank_frames(rows)
    test_replay(rows)
    test_stale()
    test_boundary()
    test_headless_cli(rows)
    test_measure_view()
    test_v03_tools()
    test_moved_frame()
    print()
    print("ALL OK" if not FAILS else f"{len(FAILS)} FAILED")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
