#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The virtual cab live on a virtual CAN bus; run by tests/cab_vcan_check.sh, with ohm_cab.py running.

  cab_check.py instruments <iface> <port>   criterion 3: frames sent with known values; every instrument
                                            in the page's event stream shows the value sent within its
                                            message's resolution; then each message flagged stale after its
                                            own threshold
  cab_check.py quiet <iface> <port>         criterion 2: the page's controls stop; the cab's first frame
                                            with neutral levers is on the bus within 200 ms, ten times
  cab_check.py pages <iface> <port>        F-156 and F-157: page A holds a lever while page B posts neutral
                                            levers every 50 ms; B is refused and the bus carries A's lever
                                            only; B takes the controls, A becomes read-only; after 2 s of
                                            silence a third page claims them. Then frames from the
                                            controller's address stop: "controller lost" within 400 ms
  cab_check.py bus <iface> <port>          F-150: vcan0 deleted and created again, then set down and up, in
                                            the middle of a run: the page shows the bus down, the cab
                                            reopens its socket, and its frames are on the bus again
  cab_check.py drive <iface> <port> <dir>   criteria 1 and 4, with open-crank's controller and
                                            open-crank-accept --cab running: each slider moves its spool in
                                            OC_CRANE_VALVES within 40 ms of the cab's first frame carrying
                                            it; then the boom luffed down into overload: the warning from
                                            90 %, the cut and the buzzer at 100 %, the luff spool cut while
                                            its lever is held, luffing up still allowed

The controls go through the page's own interface (POST /control), and the instruments are read from its
event stream (GET /events), as the browser does. Exit 0 if the check passes.
"""
import json
import math
import os
import random
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from ohm import boom60, cab, codec  # noqa: E402

CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")
SO_TIMESTAMP = getattr(socket, "SO_TIMESTAMP", 29)
TIMEVAL = struct.Struct("@ll")
FAILS = []


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}", flush=True)
    if not cond:
        FAILS.append(what)


class Page:
    """What the browser does: POST the controls every 50 ms, read the event stream."""

    def __init__(self, port):
        self.base = f"http://127.0.0.1:{port}"
        self.snap = {}
        self.events = []          # (monotonic time received, snapshot)
        self.levers = [0.0, 0.0, 0.0, 0.0]
        self.posting = threading.Event()
        self.lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._post_loop, daemon=True).start()
        t_end = time.monotonic() + 5.0
        while not self.snap and time.monotonic() < t_end:
            time.sleep(0.01)
        if not self.snap:
            raise SystemExit("no event from ohm_cab.py within 5 s")

    def _read(self):
        with urllib.request.urlopen(self.base + "/events") as f:
            for line in f:
                if line.startswith(b"data: "):
                    s = json.loads(line[6:])
                    with self.lock:
                        self.snap = s
                        self.events.append((time.monotonic(), s))

    def post(self, levers=None, throttle_rpm=None, reset=False):
        body = {"levers": list(self.levers if levers is None else levers), "throttle_rpm": throttle_rpm, "reset": reset}
        req = urllib.request.Request(self.base + "/control", json.dumps(body).encode(), {"Content-Type": "application/json"})
        urllib.request.urlopen(req).read()
        return time.monotonic()

    def _post_loop(self):
        while True:
            if self.posting.is_set():
                self.post()
            time.sleep(0.05)

    def wait(self, cond, timeout):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self.lock:
                s = self.snap
            if cond(s):
                return s
            time.sleep(0.005)
        return None


def can_socket(iface, timestamps=False):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    if timestamps:
        s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMP, 1)
    s.bind((iface,))
    return s


def send(sock, can_id, data):
    sock.send(FRAME.pack(can_id | CAN_EFF_FLAG, len(data), data))


def bits(fields):
    """8 bytes from {start_bit: (length, raw)}; unused bits ones."""
    word = (1 << 64) - 1
    for start, (length, raw) in fields.items():
        word &= ~(((1 << length) - 1) << start)
        word |= raw << start
    return word.to_bytes(8, "little")


# instruments ---------------------------------------------------------------------------------------------

def instruments(iface, port):
    print("instruments (criterion 3): known values on the bus, read back from the page's event stream")
    page = Page(port)
    tx = can_socket(iface)
    rng = random.Random(4)
    b = boom60.load()
    worst = {}
    n = {}
    last_sent = {}

    def sent_and_shown(msg, can_id, data, expect, timeout=1.0):
        """Send one frame, wait for the cab to count it, compare each expected value."""
        before = page.snap.get("counts", {}).get(msg, 0)
        send(tx, can_id, data)
        last_sent[msg] = time.monotonic()
        s = page.wait(lambda s: s.get("counts", {}).get(msg, 0) > before, timeout)
        if s is None:
            check(False, f"{msg}: the cab took the frame {can_id:08X} {data.hex()}")
            return
        for k, (want, tol) in expect.items():
            got = s["values"].get(k)
            if isinstance(want, (bool, str)):
                ok = got == want
            else:
                ok = got is not None and abs(got - want) <= tol + 1e-9
            if not ok:
                check(False, f"{k}: sent {want}, shown {got}, tolerance {tol}")
            elif not isinstance(want, (bool, str)):
                worst[k] = max(worst.get(k, 0.0), abs(got - want))
            n[k] = n.get(k, 0) + 1

    for _ in range(40):
        rpm = rng.uniform(0, 2500)
        sent_and_shown("eec1", 0x0CF00400, bits({24: (16, round(rpm / 0.125))}), {"rpm": (rpm, 0.0625)})
        coolant = rng.uniform(-40, 200)
        sent_and_shown("et1", 0x18FEEE00, bytes([round(coolant + 40)] + [0xFF] * 7), {"coolant_c": (coolant, 0.5)})
        oil = rng.uniform(0, 1000)
        sent_and_shown("efl_p1", 0x18FEEF00, bytes([0xFF] * 3 + [round(oil / 4)] + [0xFF] * 4), {"oil_kpa": (oil, 2.0)})
        util = rng.uniform(0, 125)
        state = rng.randrange(3)
        spools = [rng.uniform(-100, 100) for _ in range(4)]
        f = {12 * i: (12, round((sp + 100) / 0.05)) for i, sp in enumerate(spools)}
        f.update({48: (8, round(util / 0.5)), 56: (2, state)})
        sent_and_shown("valves", 0x0CFF5127, bits(f), {"utilisation_pct": (util, 0.25), "lmb": (codec.LMB_STATES[state], 0)})
        slew, luff, boom = rng.uniform(0, 359.9), rng.uniform(1.2, 82), rng.uniform(12.7, 60)
        rope, bar = rng.uniform(0, 400), rng.uniform(0, 400)
        raw = {"slew": round(slew / 0.01), "luff": round((luff + 5) / 0.025), "boom": round(boom / 0.02),
               "rope": round(rope / 0.1), "bar": round(bar / 0.1)}
        data = bits({0: (16, raw["slew"]), 16: (12, raw["luff"]), 28: (12, raw["boom"]), 40: (12, raw["rope"]),
                     52: (12, raw["bar"])})
        # The load and the radius, computed by the cab from the frame: compared with the same formulas at
        # the values sent, within what half a step of each input can change them.
        def radius(lf, bm):
            return bm * math.cos(math.radians(lf)) + b.pivot_offset_m

        def load(lf, bm, br):
            return boom60.load_from_cylinder_t(b, math.radians(lf), bm, br)
        corners = [(luff + dl, boom + db, bar + dp) for dl in (-0.0125, 0.0125) for db in (-0.01, 0.01) for dp in (-0.05, 0.05)]
        r_tol = max(abs(radius(lf, bm) - radius(luff, boom)) for lf, bm, _ in corners)
        l_tol = max(abs(load(*c) - load(luff, boom, bar)) for c in corners)
        sent_and_shown("sensors", 0x18FF52FC, data, {
            "slew_deg": (slew, 0.005), "luff_deg": (luff, 0.0125), "boom_m": (boom, 0.01), "rope_m": (rope, 0.05),
            "cylinder_bar": (bar, 0.05), "radius_m": (radius(luff, boom), r_tol), "load_t": (load(luff, boom, bar), l_tol)})
    # DM1: every combination of amber and red, one frame and as a BAM, from engine A and from the controller.
    for src, who, msg in ((0x00, "engine", "dm1_engine"), (0x27, "controller", "dm1_controller")):
        for amber in (False, True):
            for red in (False, True):
                byte0 = (0x10 if red else 0) | (0x04 if amber else 0)
                sent_and_shown(msg, 0x18FECA00 | src, bytes([byte0, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF]),
                               {f"{who}_amber": (amber, 0), f"{who}_red": (red, 0)})
                send(tx, 0x18ECFF00 | src, bytes([32, 10, 0, 2, 0xFF, 0xCA, 0xFE, 0x00]))
                sent_and_shown(msg, 0x18EBFF00 | src, bytes([1, byte0, 0xFF, 100, 0, 0x01, 1, 110]),
                               {f"{who}_amber": (amber, 0), f"{who}_red": (red, 0)})
                send(tx, 0x18EBFF00 | src, bytes([2, 0, 0x10, 1, 0xFF, 0xFF, 0xFF, 0xFF]))
    for k in sorted(n):
        w = worst.get(k)
        check(True, f"{k}: {n[k]} values shown" + (f", worst difference {w:.4g}" if w is not None else ", each as sent"))

    print("stale: nothing more is sent; each message flagged after its own threshold")
    time.sleep(max(cab.STALE_S.values()) + 0.5)
    first = {}
    with page.lock:
        evs = list(page.events)
    for k in cab.STALE_S:
        first[k] = next((t - last_sent[k] for t, ev in evs if t > last_sent[k] and ev["stale"][k]), None)
    for k, lim in cab.STALE_S.items():
        got = first.get(k)
        check(got is not None and lim - 0.02 <= got <= lim + 0.15,
              f"{k}: stale {got * 1000:.0f} ms after its last frame (threshold {lim * 1000:.0f} ms)" if got is not None
              else f"{k}: never flagged stale")


# quiet ---------------------------------------------------------------------------------------------------

def quiet(iface, port):
    print("quiet (criterion 2): the page stops; the cab's neutral levers on the bus within 200 ms")
    page = Page(port)
    addr = page.snap["address"]
    mon = can_socket(iface)
    mon.settimeout(0.5)
    want = cab.levers_frame(addr, [0, 0, 0, 0])[0]
    worst = 0.0
    for i in range(10):
        held = [50.0, -50.0, 25.0, -25.0]
        t_last = None
        t_end = time.monotonic() + 0.6
        while time.monotonic() < t_end:
            t_last = page.post(held)
            time.sleep(0.05)
        # The levers held are on the bus; then the first neutral one after the last POST.
        neutral_at = None
        last_held = None
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:
            try:
                raw = mon.recv(FRAME.size)
            except socket.timeout:
                break
            now = time.monotonic()
            cid, dlc, data = FRAME.unpack(raw)
            if cid & CAN_EFF_MASK != want:
                continue
            lv = cab.decode_levers(data)
            if lv == tuple(held):
                last_held = now
            elif lv == (0.0, 0.0, 0.0, 0.0) and now > t_last:
                neutral_at = now
                break
        dt = None if neutral_at is None else neutral_at - t_last
        if dt is not None:
            worst = max(worst, dt)
        check(dt is not None and dt <= 0.200 and last_held is not None,
              f"run {i + 1}: neutral levers {dt * 1000:.1f} ms after the last control" if dt is not None
              else f"run {i + 1}: no neutral levers within 1 s")
    check(worst <= 0.200, f"worst of ten: {worst * 1000:.1f} ms (within 200 ms)")


# pages ---------------------------------------------------------------------------------------------------

def post_as(port, page, levers, take=False):
    """One POST /control from a page with an id; the HTTP status (204 controls taken, 409 read-only)."""
    body = {"page": page, "take": take, "levers": levers, "throttle_rpm": None, "reset": False}
    req = urllib.request.Request(f"http://127.0.0.1:{port}/control", json.dumps(body).encode(),
                                 {"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def pages(iface, port):
    print("pages (F-156): one page has the controls, another is read-only")
    page = Page(port)
    addr = page.snap["address"]
    levers_id = cab.levers_frame(addr, [0] * 4)[0]
    mon = Monitor(iface)
    held, still = [0.0, -60.0, 0.0, 0.0], [0.0] * 4
    a = []
    for _ in range(10):
        a.append(post_as(port, "page-A", held))
        time.sleep(0.05)
    check(all(c == 204 for c in a), f"page A, first: its controls taken ({set(a)})")
    t0 = time.time()
    b = []
    for _ in range(40):           # 2 s: A goes on holding its lever, B posts neutral levers as F-156's old tab did
        a.append(post_as(port, "page-A", held))
        b.append(post_as(port, "page-B", still))
        time.sleep(0.05)
    t1 = time.time()
    check(all(c == 409 for c in b), f"page B refused all {len(b)} times (409)")
    sent = [cab.decode_levers(d) for t, cid, d in list(mon.frames) if cid == levers_id and t0 + 0.05 <= t <= t1]
    check(sent and all(lv == tuple(held) for lv in sent),
          f"the bus carried A's lever in all {len(sent)} of the cab's frames over those 2 s, never B's neutral")
    check(post_as(port, "page-B", still, take=True) == 204, "page B takes the controls")
    t2 = time.time()
    check(post_as(port, "page-A", held) == 409, "page A is read-only now")
    for _ in range(10):
        post_as(port, "page-B", still)
        time.sleep(0.05)
    sent = [cab.decode_levers(d) for t, cid, d in list(mon.frames) if cid == levers_id and t >= t2 + 0.05]
    check(sent and all(lv == tuple(still) for lv in sent), f"the bus carries B's neutral levers ({len(sent)} frames)")
    time.sleep(cab.RELEASE_S + 0.2)
    check(post_as(port, "page-C", still) == 204, f"B silent for {cab.RELEASE_S + 0.2:.1f} s: page C claims the controls")
    s = page.wait(lambda s: s["control"]["handovers"] == 3, 1.0)
    check(s is not None and s["control"]["refused"] >= 41,
          f"the page's stream counts 3 handovers and {s and s['control']['refused']} refusals")
    mon.stop.set()

    print("a silent controller (F-157): its frames stop; the page says so within 400 ms")
    tx = can_socket(iface)
    valves = 0x0CFF5127
    t_end = time.monotonic() + 0.5
    while time.monotonic() < t_end:
        send(tx, valves, bits({48: (8, 100), 56: (2, 0)}))
        t_last = time.monotonic()
        time.sleep(0.01)
    check(not page.snap["controller"]["lost"], "while the controller's OC_CRANE_VALVES arrive: not lost")
    s = page.wait(lambda s: s["controller"]["lost"], 1.0)
    dt = time.monotonic() - t_last
    check(s is not None and cab.CONTROLLER_LOST_S <= dt <= 0.400,
          f"its frames stopped: 'controller lost' on the page {dt * 1000:.0f} ms later")


# bus ------------------------------------------------------------------------------------------------------

def ip(*args):
    subprocess.run(["ip", "link", *args], check=True)


def bus(iface, port):
    print("bus (F-150): the interface goes away and comes back in the middle of a run")
    page = Page(port)
    addr = page.snap["address"]
    levers_id = cab.levers_frame(addr, [0] * 4)[0]
    page.levers = [25.0, 0.0, 0.0, 0.0]
    page.posting.set()
    ways = [("deleted and created again", [("del", iface)], [("add", "dev", iface, "type", "vcan"), ("set", "up", iface)]),
            ("set down and up", [("set", "down", iface)], [("set", "up", iface)])]
    for i, (how, down, up) in enumerate(ways, 1):
        mon = can_socket(iface)
        mon.settimeout(1.0)
        got = None
        try:
            while got is None:
                cid, dlc, data = FRAME.unpack(mon.recv(FRAME.size))
                if cid & CAN_EFF_MASK == levers_id and cab.decode_levers(data)[0] == 25.0:
                    got = True
        except socket.timeout:
            pass
        mon.close()
        check(got, f"{how}: before, the cab's levers on {iface}")
        t_down = time.monotonic()
        for a in down:
            ip(*a)
        s = page.wait(lambda s: not s["bus"]["up"] and s["bus"]["downs"] == i, 1.0)
        check(s is not None, f"{how}: the page shows the bus down {(time.monotonic() - t_down) * 1000:.0f} ms later"
              if s else f"{how}: the page never showed the bus down")
        time.sleep(1.0)
        t_up = time.monotonic()
        for a in up:
            ip(*a)
        s = page.wait(lambda s: s["bus"]["up"] and s["bus"]["reopens"] == i, 2.0)
        check(s is not None, f"{how}: the socket reopened, on the page {(time.monotonic() - t_up) * 1000:.0f} ms after "
              f"the interface came back" if s else f"{how}: never reopened")
        mon = can_socket(iface)
        mon.settimeout(1.0)
        t_frame = None
        try:
            while t_frame is None:
                cid, dlc, data = FRAME.unpack(mon.recv(FRAME.size))
                if cid & CAN_EFF_MASK == levers_id and cab.decode_levers(data)[0] == 25.0:
                    t_frame = time.monotonic()
        except socket.timeout:
            pass
        mon.close()
        check(t_frame is not None, f"{how}: the cab's levers back on the bus, {(t_frame - t_up) * 1000:.0f} ms after "
              f"the interface came back" if t_frame else f"{how}: no lever frame from the cab within 1 s")
    page.posting.clear()
    s = page.snap["bus"]
    check(s["downs"] == 2 and s["reopens"] == 2, f"the stream counts {s['downs']} falls and {s['reopens']} reopenings")


# drive ---------------------------------------------------------------------------------------------------

class Monitor:
    """Every frame on the bus with the kernel's receive time, in a thread."""

    def __init__(self, iface):
        self.sock = can_socket(iface, timestamps=True)
        self.sock.settimeout(0.2)
        self.frames = []
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self.stop.is_set():
            try:
                data, anc, _f, _a = self.sock.recvmsg(FRAME.size, socket.CMSG_SPACE(TIMEVAL.size))
            except socket.timeout:
                continue
            cid, dlc, payload = FRAME.unpack(data)
            t = None
            for level, kind, value in anc:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMP:
                    sec, usec = TIMEVAL.unpack(value[:TIMEVAL.size])
                    t = sec + usec * 1e-6
            self.frames.append((t, cid & CAN_EFF_MASK, payload[:dlc]))


def drive(iface, port, out):
    page = Page(port)
    addr = page.snap["address"]
    mon = Monitor(iface)
    page.posting.set()
    print("waiting for the engine (above 600 rpm) and the controller's valves, and for the criteria to open (4.5 s)")
    t0 = time.monotonic()
    s = page.wait(lambda s: (s["values"].get("rpm") or 0) > 600 and not s["stale"]["valves"], 20.0)
    check(s is not None, "engine A running and the controller's OC_CRANE_VALVES fresh")
    if s is None:
        return
    time.sleep(max(0.0, 6.0 - (time.monotonic() - t0)))

    print("levers to spools (criterion 1): each slider, then its spool in OC_CRANE_VALVES")
    steps = [(1, 50.0, "luff up"), (3, 40.0, "slew left"), (2, -50.0, "telescope in"), (0, 30.0, "hoist up"),
             (3, -40.0, "slew right")]
    marks = []
    for axis, value, name in steps:
        page.levers = [0.0] * 4
        page.levers[axis] = value
        marks.append((axis, value, name, time.time()))
        time.sleep(1.0)
        page.levers = [0.0] * 4
        time.sleep(1.0)
    levers_id = cab.levers_frame(addr, [0] * 4)[0]
    frames = list(mon.frames)
    for axis, value, name, t_mark in marks:
        t1 = next((t for t, cid, d in frames if t >= t_mark - 0.1 and cid == levers_id
                   and abs(cab.decode_levers(d)[axis] - value) < 1e-6), None)
        t2 = None
        spool = None
        if t1 is not None:
            for t, cid, d in frames:
                if t >= t1 and cid == 0x0CFF5127 and len(d) == 8:
                    sp = codec.decode_valves(d).spool_pct[axis]
                    if sp is not None and math.copysign(1, sp) == math.copysign(1, value) and abs(sp) > 0.05:
                        t2, spool = t, sp
                        break
        dt = None if t1 is None or t2 is None else t2 - t1
        check(dt is not None and dt <= 0.040,
              f"{name} ({value:+.0f} %): the {cab.AXES[axis]} spool at {spool:+.2f} % {dt * 1000:.1f} ms after the cab's "
              f"first frame carrying it" if dt is not None else f"{name}: no spool of its sign after the lever")

    print("into overload (criterion 4): the boom luffed down with 20 t on the hook")
    page.levers = [0.0, -100.0, 0.0, 0.0]
    warn = page.wait(lambda s: s["values"].get("lmb") in ("warning", "stop") and not s["stale"]["valves"], 60.0)
    check(warn is not None and warn["values"]["lmb"] == "warning" and 90.0 <= warn["values"]["utilisation_pct"] < 100.0
          and not warn["buzzer"],
          f"the warning first, at {warn['values']['utilisation_pct']} % (boom {warn['values']['luff_deg']:.2f} deg), "
          f"no buzzer" if warn else "no warning within 60 s")
    stop = page.wait(lambda s: s["values"].get("lmb") == "stop" and not s["stale"]["valves"], 60.0)
    check(stop is not None and stop["values"]["utilisation_pct"] >= 100.0 and stop["buzzer"],
          f"the cut at {stop['values']['utilisation_pct']} % (boom {stop['values']['luff_deg']:.2f} deg), the buzzer on"
          if stop else "no cut within 60 s")
    # Held into the cut for 2 s: at every event in the limiter's stop, the luff spool is 0 and the buzzer on.
    # From open-crank v1.3.0 the cut is held until the lever returns to neutral (SR-43): the luff spool stays
    # at 0 at every event, in the stop or not. Before it, with MuJoCo's dynamics, the stop released and the
    # spool opened again while the lever was held (docs/cab.md, "What the cab showed").
    with page.lock:
        i0 = len(page.events)
    time.sleep(2.0)
    with page.lock:
        held = [ev for _t, ev in page.events[i0:] if not ev["stale"]["valves"]]
    stops = [ev for ev in held if ev["values"]["lmb"] == "stop"]
    check(stops and all(ev["values"]["spools_pct"][1] == 0.0 and ev["buzzer"] for ev in stops),
          f"luffing down held at -100 % for 2 s: in each of {len(stops)} of {len(held)} events in the stop, "
          f"the luff spool at 0 and the buzzer on")
    check(all(ev["values"]["spools_pct"][1] == 0.0 for ev in held),
          f"luffing down held: the luff spool at 0 in all {len(held)} events, the cut held (SR-43)")
    states = [ev["values"]["lmb"] for ev in held]
    flips = sum(1 for a, b in zip(states, states[1:]) if a != b)
    opened = max([0.0] + [-(ev["values"]["spools_pct"][1] or 0.0) for ev in held])
    peak = max((ev["values"]["utilisation_pct"] or 0.0 for ev in held), default=0.0)
    print(f"  note the limiter's state changed {flips} times while the lever was held; the luff spool opened "
          f"down to {opened:.2f} %; the utilisation peaked at {peak:.1f} %", flush=True)
    page.levers = [0.0, 30.0, 0.0, 0.0]
    s = page.wait(lambda s: (s["values"]["spools_pct"][1] or 0) > 0.05, 2.0)
    check(s is not None, "luffing up, which lowers the moment, is still allowed, and releases the held cut"
          + (f" (spool {s['values']['spools_pct'][1]:+.2f} %)" if s else ""))
    time.sleep(2.0)
    page.levers = [0.0] * 4
    time.sleep(1.5)
    page.posting.clear()
    mon.stop.set()
    with open(os.path.join(out, "cab_events.jsonl"), "w") as f:
        with page.lock:
            for t, ev in page.events:
                f.write(json.dumps({"rx": t, **ev}) + "\n")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "instruments" and len(sys.argv) == 4:
        instruments(sys.argv[2], int(sys.argv[3]))
    elif cmd == "quiet" and len(sys.argv) == 4:
        quiet(sys.argv[2], int(sys.argv[3]))
    elif cmd == "pages" and len(sys.argv) == 4:
        pages(sys.argv[2], int(sys.argv[3]))
    elif cmd == "bus" and len(sys.argv) == 4:
        bus(sys.argv[2], int(sys.argv[3]))
    elif cmd == "drive" and len(sys.argv) == 5:
        drive(sys.argv[2], int(sys.argv[3]), sys.argv[4])
    else:
        sys.exit(__doc__)
    if FAILS:
        print(f"{len(FAILS)} FAILED")
        sys.exit(1)
    print("ALL OK")
