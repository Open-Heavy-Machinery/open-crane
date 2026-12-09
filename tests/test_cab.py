#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Headless checks of the virtual cab's core (open-crane v0.4), no bus needed.

1. The frames it sends, against open-crank's layout (docs/bus-interface.md at v1.2.0): OC_CRANE_LEVERS
   and OC_OPERATOR, their identifiers from the cab's address, saturation, "not set".
2. The address: 0x31 by default; the bench's, the controller's, an engine's and the null and global
   addresses refused.
3. The period: two frames every 20 ms, no burst after a pause.
4. A quiet page (criterion 2, the logic): the controls are sent while the page is heard, then neutral
   levers and no fault reset once it has been quiet for 150 ms, so that they are on the bus within 200 ms;
   the hand throttle is kept.
5. The instruments (criterion 3, the logic) from hand-made frames: EEC1, ET1, EFL/P1, OC_CRANE_VALVES,
   OC_CRANE_SENSORS, DM1 in one frame and as a BAM, from engine A and from the controller; frames from other
   sources ignored; "not available"; the buzzer.
6. The instruments from open-crank's own frames (tests/data, movements_light at v1.0.0): engine speed,
   the limiter and the sensors equal their trace rows within the bus's resolution, and the radius the cab
   computes equals the plant's within that resolution's effect.
7. The load the cab computes from the cylinder's pressure, against open-crank's own formula: the free
   scenario's 20 t at 30 m and 60 degrees.
8. Stale: each message after its own threshold (100 ms for 20 ms or faster, three periods for the slower
   ones), never while it arrives.
9. The page: four sliders, the keys of the two master switches, the hand throttle, the fault reset, the
   buzzer, every instrument; it loads nothing from outside.
10. The boundary: the view still sends nothing (ohm_view.py, ohm/view.py, ohm/state.py), and nothing in ohm/
    sends; ohm_cab.py binds the page to 127.0.0.1 only.
11. One page controls the cab (F-156): the first page heard has the controls; another page's controls are
    refused and change nothing, however often it posts; it takes them by asking, and starts from neutral
    levers with the hand throttle kept; the controls pass by themselves only after the controlling page has
    been silent for 2 s.
12. A silent controller (F-157): lost before any frame from 0x27, and after 300 ms without one; any frame
    from it counts, other sources do not.

Exit 0 and "ALL OK" if every check passes.
"""
import ast
import csv
import gzip
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from ohm import boom60, cab  # noqa: E402

TRACE = os.path.join(HERE, "data", "movements_light.trace.csv.gz")
FRAMES = os.path.join(HERE, "data", "movements_light.frames.csv.gz")
FAILS = []


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        FAILS.append(what)


def near(a, b, tol):
    return a is not None and b is not None and abs(a - b) <= tol + 1e-9


def frame(fields):
    """8 bytes from {start_bit: (length, raw)}; unused bits are ones, as open-crank sends them."""
    word = (1 << 64) - 1
    for start, (length, raw) in fields.items():
        word &= ~(((1 << length) - 1) << start)
        word |= raw << start
    return word.to_bytes(8, "little")


def test_frames():
    print("1. the frames the cab sends (open-crank docs/bus-interface.md, v1.2.0)")
    cid, data = cab.levers_frame(0x31, [0.0, 50.0, -100.0, 100.0])
    check(cid == 0x18FF5031, f"OC_CRANE_LEVERS from 0x31: 0x{cid:08X}")
    check(data[0:2] == (0x7D00).to_bytes(2, "little"), "a lever at 0 % is raw 0x7D00, as open-crank's table says")
    check(data[2:4] == (37000).to_bytes(2, "little") and data[4:6] == (22000).to_bytes(2, "little")
          and data[6:8] == (42000).to_bytes(2, "little"), "50, -100 and 100 % are raw 37000, 22000 and 42000")
    check(cab.decode_levers(cab.levers_frame(0x31, [150.0, -150.0, 0.0, 0.0])[1])[:2] == (100.0, -100.0),
          "levers beyond +-100 % are sent at +-100 %")
    cid, data = cab.operator_frame(0x31, 1200.0, True)
    check(cid == 0x18FF2031, f"OC_OPERATOR from 0x31: 0x{cid:08X}")
    check(data == bytes([0x80, 0x25, 0xFF, 0xFD, 0xFF, 0xFF, 0xFF, 0xFF]),
          f"hand throttle 1200 rpm (raw 9600), the hoist lever not available, fault reset pressed: {data.hex()}")
    _, data = cab.operator_frame(0x31, None, False)
    check(data[:4] == bytes([0xFF, 0xFF, 0xFF, 0xFC]), "no hand throttle is 0xFFFF; reset released is 00")
    _, data = cab.operator_frame(0x31, 5000.0, False)
    check(int.from_bytes(data[:2], "little") * 0.125 == cab.THROTTLE_MAX_RPM, "the hand throttle is held to 2100 rpm")


def test_address():
    print("2. the source address")
    check(cab.CAB_ADDRESS == 0x31 and cab.Cab().address == 0x31, "0x31 by default (Cab Controller - Primary)")
    for addr in (0xFC, 0x27, 0x00, 0x01, 0xFE, 0xFF):
        try:
            cab.Cab(addr)
            check(False, f"{addr:#04x} refused")
        except ValueError as e:
            check(True, f"{addr:#04x} refused: {e}")
    check(cab.Cab(0x80).address == 0x80, "another free address is taken (0x80)")


def test_period():
    print("3. the period")
    c = cab.Cab()
    c.control({"levers": [0, 0, 0, 0]}, 0.0)
    sent = [t for t in [i * 0.001 for i in range(1000)] if c.due(t)]
    gaps = [b - a for a, b in zip(sent, sent[1:])]
    check(len(sent) == 50 and all(abs(g - 0.020) < 1.5e-3 for g in gaps), f"50 periods in 1 s, 20 ms apart ({len(sent)})")
    check(len(c.due(sent[-1] + 0.020)) == 2, "two frames each period: OC_CRANE_LEVERS and OC_OPERATOR")
    n = len(c.due(5.0)) + len(c.due(5.001)) + len(c.due(5.010))
    check(n == 2, f"after a 4 s pause, one period, not a burst ({n // 2})")


def test_quiet():
    print("4. a quiet page (criterion 2, the logic)")
    c = cab.Cab()
    c.control({"levers": [10, 20, -30, 40], "throttle_rpm": 1300, "reset": True}, 1.0)
    c.next_tx = None
    f = c.due(1.10)
    check(f and cab.decode_levers(f[0][1]) == (10.0, 20.0, -30.0, 40.0) and f[1][1][3] & 3 == 1,
          "heard 100 ms ago: the controls are sent, the reset pressed")
    c.next_tx = None
    f = c.due(1.0 + cab.QUIET_S + 0.001)
    check(f and cab.decode_levers(f[0][1]) == (0.0, 0.0, 0.0, 0.0) and f[1][1][3] & 3 == 0,
          f"quiet for more than {cab.QUIET_S * 1000:.0f} ms: neutral levers, the reset released")
    check(int.from_bytes(f[1][1][:2], "little") * 0.125 == 1300.0, "the hand throttle is kept")
    check(cab.QUIET_S + cab.PERIOD_S <= 0.200, "quiet threshold plus one period within 200 ms")
    fresh = cab.Cab()
    fresh.next_tx = None
    f = fresh.due(0.0)
    check(cab.decode_levers(f[0][1]) == (0.0, 0.0, 0.0, 0.0), "a page never heard: neutral from the start")
    c.heartbeat(2.0)
    c.next_tx = None
    f = c.due(2.05)
    check(cab.decode_levers(f[0][1]) == (10.0, 20.0, -30.0, 40.0), "a heartbeat alone brings the controls back")
    for bad in ({"levers": [1, 2, 3]}, {"levers": [0, 0, 0, float("nan")]}, {"levers": "x"}):
        try:
            c.control(bad, 3.0)
            check(False, f"refused: {bad}")
        except (ValueError, TypeError):
            check(True, f"refused: {bad}")


def test_instruments():
    print("5. the instruments from hand-made frames (criterion 3, the logic)")
    c = cab.Cab()
    t = 10.0
    c.take(0x0CF00400, frame({24: (16, 12345)}), t)                          # EEC1 from engine A: 1543.125 rpm
    c.take(0x0CF00401, frame({24: (16, 8000)}), t)                           # engine B: ignored
    c.take(0x18FEEE00, bytes([125, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]), t)   # ET1: 85 degC
    c.take(0x18FEEF00, bytes([0xFF, 0xFF, 0xFF, 100, 0xFF, 0xFF, 0xFF, 0xFF]), t)   # EFL/P1: 400 kPa
    c.take(0x0CFF5127, frame({0: (12, 2000), 12: (12, 3000), 24: (12, 2000), 36: (12, 2000), 48: (8, 185), 56: (2, 1)}), t)
    c.take(0x18FF52FC, frame({0: (16, 9000), 16: (12, 2600), 28: (12, 1500), 40: (12, 600), 52: (12, 1500)}), t)
    v = c.snapshot(t)["values"]
    check(v["rpm"] == 1543.125, f"EEC1 from engine A, engine B's ignored: {v['rpm']} rpm")
    check(v["coolant_c"] == 85.0 and v["oil_kpa"] == 400.0, f"ET1 {v['coolant_c']} degC, EFL/P1 {v['oil_kpa']} kPa")
    check(v["utilisation_pct"] == 92.5 and v["lmb"] == "warning" and near(v["spools_pct"][1], 50.0, 1e-9),
          "OC_CRANE_VALVES: 92.5 %, warning, the luff spool at 50 %")
    check(near(v["slew_deg"], 90.0, 1e-9) and near(v["luff_deg"], 60.0, 1e-9) and near(v["boom_m"], 30.0, 1e-9)
          and near(v["rope_m"], 60.0, 1e-9) and near(v["cylinder_bar"], 150.0, 1e-9),
          "OC_CRANE_SENSORS: slew 90, luff 60, boom 30, rope 60, cylinder 150 bar")
    check(near(v["radius_m"], 14.0, 1e-9), f"the radius computed: 30 cos 60 - 1 = 14 m ({v['radius_m']})")
    s = c.snapshot(t)
    check(not s["buzzer"], "no buzzer at a warning")
    c.take(0x0CFF5127, frame({0: (12, 2000), 48: (8, 202), 56: (2, 2)}), t)
    check(c.snapshot(t)["buzzer"], "the buzzer at the limiter's stop")
    c.take(0x0CFF5127, frame({0: (12, 2000), 48: (8, 160), 56: (2, 0)}), t)
    # DM1 in one frame: engine A, amber on (bits 3-2 = 01); the controller, red on (bits 5-4 = 01)
    c.take(0x18FECA00, bytes([0x04, 0xFF, 110, 0, 0x10, 1, 0xFF, 0xFF]), t)
    c.take(0x18FECA27, bytes([0x10, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]), t)
    v = c.snapshot(t)["values"]
    check(v["engine_amber"] and not v["engine_red"] and v["controller_red"] and not v["controller_amber"],
          "DM1 in one frame: the engine's amber, the controller's red")
    check(c.snapshot(t)["buzzer"], "the buzzer at the controller's red lamp")
    c.take(0x18FECA27, bytes([0x00, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]), t)
    # DM1 as a BAM from engine A (two codes): TP.CM to global, then two TP.DT; red and amber on
    c.take(0x18ECFF00, bytes([32, 10, 0, 2, 0xFF, 0xCA, 0xFE, 0x00]), t)
    c.take(0x18EBFF00, bytes([1, 0x14, 0xFF, 100, 0, 0x01, 1, 110]), t)
    c.take(0x18EBFF00, bytes([2, 0, 0x10, 1, 0xFF, 0xFF, 0xFF, 0xFF]), t)
    v = c.snapshot(t)["values"]
    check(v["engine_amber"] and v["engine_red"], "DM1 as a BAM: the engine's red and amber")
    c.take(0x18ECFF00, bytes([32, 10, 0, 2, 0xFF, 0xCA, 0xFE, 0x00]), t)
    c.take(0x18EBFF00, bytes([2, 0x00, 0xFF, 100, 0, 0x01, 1, 110]), t)           # out of sequence: dropped
    v = c.snapshot(t)["values"]
    check(v["engine_amber"] and v["engine_red"], "a BAM out of sequence changes nothing")
    c.take(0x18FECA00, bytes([0x00, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]), t)
    v = c.snapshot(t)["values"]
    check(not v["engine_amber"] and not v["engine_red"], "the engine's lamps off again")
    c.take(0x18FEEE00, bytes([0xFE] + [0xFF] * 7), t)
    check(c.snapshot(t)["values"]["coolant_c"] is None, "a coolant temperature not available is n/a")
    n = sum(c.inst.counts.values())
    c.take(0x18FF5031, cab.levers_frame(0x31, [1, 2, 3, 4])[1], t)
    c.take(0x18FEEE05, bytes([125] + [0xFF] * 7), t)
    check(sum(c.inst.counts.values()) == n, "its own frames and ET1 from another node are not taken")


def test_open_crank_frames():
    print("6. the instruments from open-crank's own frames (movements_light, v1.0.0)")
    with gzip.open(TRACE, "rt", newline="") as fh:
        rows = {round(float(r["t_s"]), 3): r for r in csv.DictReader(fh)}
    c = cab.Cab()
    # Each frame updates only its own instruments; they are compared with the trace's row at the frame's time.
    fields = {"F004": (("rpm", "rpm"),), "FF51": (("utilisation_pct", "crane.lmb_pct"),),
              "FF52": (("slew_deg", "crane.slew_deg"), ("luff_deg", "crane.luff_deg"), ("boom_m", "crane.boom_m"),
                       ("rope_m", "crane.rope_m"), ("radius_m", "crane.radius_m"))}
    worst = {k: 0.0 for f in fields.values() for k, _ in f}
    n = 0
    with gzip.open(FRAMES, "rt", newline="") as fh:
        for f in csv.DictReader(ln for ln in fh if not ln.startswith("#")):
            t = float(f["t_s"])
            cid = int(f["id"], 16)
            c.take(cid, bytes.fromhex(f["data"]), t)
            kind = f["id"][2:6]
            if kind not in fields or (kind == "F004" and cid & 0xFF != 0):
                continue
            v, r = c.snapshot(t)["values"], rows[round(t, 3)]
            n += 1
            for k, col in fields[kind]:
                worst[k] = max(worst[k], abs(v[k] - float(r[col])))
    check(n >= 7000, f"{n} frames compared")
    # Half the frame's resolution, plus half the last digit the trace prints (3 decimals for the crane, 2 for
    # rpm, 1 for crane.lmb_pct), as tests/test_ohm.py. The radius: the boom's and the luff's half steps
    # (0.01 m, and 0.0125 deg over the boom, 60 m at most), plus the trace's rounding.
    bound = {"rpm": 0.0625 + 0.005, "utilisation_pct": 0.25 + 0.05, "slew_deg": 0.005 + 0.0005,
             "luff_deg": 0.0125 + 0.0005, "boom_m": 0.01 + 0.0005, "rope_m": 0.05 + 0.0005,
             "radius_m": 0.01 + math.radians(0.0125) * 60.0 + 0.0005}
    for k, h in bound.items():
        check(worst[k] <= h + 1e-9, f"{k}: worst {worst[k]:.4f} within half the resolution and the trace's rounding ({h:.4g})")


def test_load():
    print("7. the load computed from the cylinder, against open-crank's limiter")
    b = boom60.load()
    luff, boom = math.radians(60.0), 30.0
    arm = boom * math.cos(luff)
    # The pressure that 20 t on the hook gives at rest, from open-crank's crane.c (moment about the pivot).
    bar = (boom60.G * 1000.0 * (20.0 * arm + b.boom_mass_t * b.boom_cg_frac * arm)) / (b.luff_m3_per_rad * 1e5)
    raw = round(bar / 0.1)
    c = cab.Cab()
    c.take(0x18FF52FC, frame({0: (16, 0), 16: (12, round((60.0 + 5.0) / 0.025)), 28: (12, round(30.0 / 0.02)),
                              40: (12, 600), 52: (12, raw)}), 0.0)
    v = c.snapshot(0.0)["values"]
    # Half the pressure's 0.1 bar step, as load at this arm.
    tol = 0.05 * 1e5 * b.luff_m3_per_rad / (boom60.G * 1000.0 * arm)
    check(near(v["load_t"], 20.0, tol), f"20 t at 30 m and 60 deg: {v['load_t']:.3f} t, within {tol:.3f} t")


def test_stale():
    print("8. stale, each message after its own threshold")
    c = cab.Cab()
    s = c.snapshot(0.0)
    check(all(s["stale"].values()), "before any frame, every message is stale")
    feeds = {"eec1": (0x0CF00400, frame({24: (16, 8000)})), "valves": (0x0CFF5127, frame({48: (8, 0), 56: (2, 0)})),
             "sensors": (0x18FF52FC, frame({0: (16, 0)})), "et1": (0x18FEEE00, bytes([100] + [0xFF] * 7)),
             "efl_p1": (0x18FEEF00, bytes([0xFF] * 3 + [80] + [0xFF] * 4)),
             "dm1_engine": (0x18FECA00, bytes([0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF])),
             "dm1_controller": (0x18FECA27, bytes([0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]))}
    for k, (cid, data) in feeds.items():
        c.take(cid, data, 0.0)
    for k, lim in cab.STALE_S.items():
        check(not c.snapshot(lim - 0.001)["stale"][k] and c.snapshot(lim + 0.001)["stale"][k],
              f"{k}: fresh at {lim * 1000 - 1:.0f} ms, stale at {lim * 1000 + 1:.0f} ms")
    check(cab.STALE_S["et1"] == 3 * 1.0 and cab.STALE_S["efl_p1"] == 3 * 0.5 and cab.STALE_S["sensors"] == 0.1,
          "ET1 three of its 1000 ms, EFL/P1 three of its 500 ms, the 20 ms messages 100 ms")
    c.take(0x0CFF5127, frame({48: (8, 210), 56: (2, 2)}), 0.0)
    check(c.snapshot(0.05)["buzzer"] and not c.snapshot(0.2)["buzzer"], "a stale stop does not hold the buzzer")


def test_page():
    print("9. the page")
    page = open(os.path.join(ROOT, "ohm", "cab_page.html")).read()
    for axis in cab.AXES:
        check(f'id="{axis}" type="range"' in page, f"a slider for {axis}")
    for key in ("KeyW", "KeyS", "KeyA", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"):
        check(key in page, f"the key {key}")
    for ident in ("thr-up", "thr-down", "thr-off", "reset", "l-warn", "l-stop", "l-eamber", "l-ered", "l-cred",
                  "g-rpm", "AudioContext", "EventSource(\"/events\")", "\"/control\"", 'id="take"', 'id="b-bus"',
                  'id="b-ctrl"', "r.status === 409", "body.lost"):
        check(ident in page, f"the page has {ident}")
    for k in ("load_t", "radius_m", "luff_deg", "boom_m", "slew_deg", "rope_m", "coolant_c", "oil_kpa"):
        check(f'data-k="{k}"' in page, f"an instrument for {k}")
    check(not re.search(r"""(src|href)=["']?(https?:)?//""", page) and "@import" not in page,
          "the page loads nothing from outside")


SENDS = {"send", "sendall", "sendto", "sendmsg", "sendfile"}


def test_boundary():
    print("10. the boundary")
    sends = []
    files = [os.path.join(ROOT, "ohm", n) for n in sorted(os.listdir(os.path.join(ROOT, "ohm"))) if n.endswith(".py")]
    for path in files + [os.path.join(ROOT, "ohm_view.py")]:
        for node in ast.walk(ast.parse(open(path).read())):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in SENDS:
                sends.append(f"{os.path.basename(path)}:{node.lineno}")
    check(not sends, f"no call that sends in ohm/ (the cab's core included) or ohm_view.py {sends}")
    src = open(os.path.join(ROOT, "ohm_cab.py")).read()
    check('HOST = "127.0.0.1"' in src and "ThreadingHTTPServer((HOST," in src and "--host" not in src,
          "ohm_cab.py serves the page on 127.0.0.1 only, with no option to change it")


def test_pages():
    print("11. one page controls the cab (F-156)")
    c = cab.Cab()
    check(c.control({"page": "A", "levers": [0, -60, 0, 0], "throttle_rpm": 1200}, 1.0), "page A, first heard: it has the controls")
    refused = [c.control({"page": "B", "levers": [0, 0, 0, 0]}, 1.0 + 0.05 * i) for i in range(1, 40)]
    check(not any(refused) and c.controls.levers == [0.0, -60.0, 0.0, 0.0] and c.refused == 39,
          "page B posting neutral every 50 ms while A is silent up to 2 s: refused 39 times, A's luff lever kept")
    check(c.control({"page": "A", "levers": [0, -60, 0, 0]}, 2.9), "page A goes on")
    check(c.snapshot(2.9)["control"] == {"owned": True, "handovers": 1, "refused": 39}, "the snapshot counts it")
    check(not c.heartbeat(2.95, "B"), "a heartbeat from B is refused too")
    check(c.control({"page": "B", "take": True, "levers": [0, 0, 0, 0], "throttle_rpm": 1200}, 3.0), "page B takes the controls")
    check(c.controls.levers == [0.0] * 4 and c.controls.throttle_rpm == 1200.0, "from neutral levers, the hand throttle kept")
    check(not c.control({"page": "A", "levers": [0, -60, 0, 0]}, 3.05) and c.controls.levers == [0.0] * 4,
          "page A is now read-only: its luff lever is refused")
    check(c.snapshot(3.0 + cab.RELEASE_S)["control"]["owned"], f"B heard {cab.RELEASE_S:.0f} s ago: still owned")
    check(not c.snapshot(3.0 + cab.RELEASE_S + 0.01)["control"]["owned"], f"B silent past {cab.RELEASE_S:.0f} s: no page owns")
    check(c.control({"page": "A", "levers": [0, 0, 0, 0]}, 5.1), "then A may claim them again without asking")
    check([how for _t, how in c.handovers] == ["first", "taken", "released"], f"three handovers: {c.handovers}")
    try:
        c.control({"page": "x" * 65}, 6.0)
        check(False, "a page id of 65 characters refused")
    except ValueError:
        check(True, "a page id of 65 characters refused")
    q = cab.Cab()
    q.control({"levers": [10, 0, 0, 0]}, 0.0)
    check(q.control({"levers": [20, 0, 0, 0]}, 0.1) and q.controls.levers[0] == 20.0,
          "controls with no page id are one page (scripts and tests/cab_check.py)")


def test_controller_lost():
    print("12. a silent controller (F-157)")
    c = cab.Cab()
    s = c.snapshot(0.0)["controller"]
    check(s["lost"] and s["age_s"] is None, "before any frame from 0x27: lost, never heard")
    c.take(0x0CFF5127, frame({48: (8, 0), 56: (2, 0)}), 1.0)
    check(not c.snapshot(1.0 + cab.CONTROLLER_LOST_S - 0.001)["controller"]["lost"], "heard 299 ms ago: not lost")
    check(c.snapshot(1.0 + cab.CONTROLLER_LOST_S + 0.001)["controller"]["lost"], "silent past 300 ms: lost")
    c.take(0x18FECA27, bytes([0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]), 2.0)
    check(not c.snapshot(2.1)["controller"]["lost"], "its DM1 counts as hearing it")
    c.take(0x0CF00400, frame({24: (16, 8000)}), 2.5)
    c.take(0x18FF52FC, frame({0: (16, 0)}), 2.5)
    check(c.snapshot(2.5)["controller"]["lost"], "engine A's and the bench's frames do not")


if __name__ == "__main__":
    test_frames()
    test_address()
    test_period()
    test_quiet()
    test_instruments()
    test_open_crank_frames()
    test_load()
    test_stale()
    test_page()
    test_boundary()
    test_pages()
    test_controller_lost()
    if FAILS:
        print(f"{len(FAILS)} FAILED")
        sys.exit(1)
    print("ALL OK")
