# SPDX-License-Identifier: Apache-2.0
"""The virtual cab's core (open-crane v0.4): its controls, its instruments and the frames it sends.

No socket here: ohm_cab.py puts this on a SocketCAN bus and serves the page. Everything in ohm/ only
listens, as the puppet view's boundary requires (tests/test_ohm.py, check 5). This module builds the
frames the cab sends and leaves the sending to ohm_cab.py.

What it speaks is open-crank's documented bus, at v1.3.0 (docs/bus-interface.md). It adds no message of
its own:
- **Out, every 20 ms, from the cab's own source address:**
  - OC_CRANE_LEVERS (PGN 0xFF50): hoist, luff, telescope, slew, 0.01 %/bit, offset -320 %;
  - OC_OPERATOR (PGN 0xFF20): the hand throttle (0.125 rpm/bit, 0xFFFF not set) and the fault reset.
- **In, the instruments:**
  - EEC1 (engine speed);
  - ET1 (coolant temperature);
  - EFL/P1 (oil pressure);
  - DM1's amber and red lamps, one frame or a BAM, from engine A and from the controller;
  - OC_CRANE_VALVES (the limiter's utilisation and state, the spools);
  - OC_CRANE_SENSORS (slew, luff, boom, rope, the luffing cylinder's pressure).

  The load and the radius are not on the bus. The cab computes them from OC_CRANE_SENSORS as open-crank's
  limiter does, with boom60's calibration (ohm/boom60.py).

**A quiet page.** If no control or heartbeat has come for QUIET_S (150 ms), the levers go to neutral, on the bus within 200 ms, and
the fault reset is released. The hand throttle keeps its setting.

**One page controls the cab.** Each page names itself in its controls (a random "page" id). The first page
heard takes the controls; any other page is read-only, and its controls are refused, until it asks to take
them ("take") or the controlling page has been silent for RELEASE_S (2 s: a closed tab, or a hidden one that
timers have slowed past once a second). A stale page that keeps posting neutral levers can no longer
override the operator's (F-156).

**A silent controller.** Every frame from the controller's address counts as hearing it. After
CONTROLLER_LOST_S (300 ms) without one, the snapshot says the controller is lost, and the page greys out what
only the controller can tell: the limiter's bar and lamps and the controller's fault lamp (F-157).
"""
import math
from dataclasses import dataclass, field
from typing import Optional

from . import boom60 as _boom60
from . import codec

PERIOD_S = 0.020          # OC_CRANE_LEVERS and OC_OPERATOR, as the bench sends them
QUIET_S = 0.150           # the page quiet: neutral levers, on the bus within 200 ms (ROADMAP v0.4, criterion 2)
RELEASE_S = 2.0           # the controlling page silent this long: another page may take the controls
CONTROLLER_LOST_S = 0.300 # no frame from the controller this long: "controller lost" (OC_CRANE_VALVES is every 10 ms)
PAGE_ID_MAX = 64          # characters of a page's id

# The cab's source address: 49 (0x31), "Cab Controller - Primary" in J1939's preferred-address table, as
# the ISO 11783 online data base lists it (https://www.isobus.net/isobus/sourceAddress). Not the bench's
# (0xFC), the controller's (0x27, Management Computer #1 in the same table) or an engine's (0x00, 0x01).
CAB_ADDRESS = 0x31
RESERVED = {0xFC: "the bench's", 0x27: "the controller's", 0x00: "engine A's", 0x01: "engine B's",
            0xFE: "the null address", 0xFF: "the global address"}

ADDR_ENGINE_A = 0x00
ADDR_CONTROLLER = 0x27

PGN_OPERATOR = 0xFF20
PGN_LEVERS = 0xFF50
PGN_ET1 = 0xFEEE
PGN_EFL_P1 = 0xFEEF
PGN_DM1 = 0xFECA
PGN_TP_CM = 0xEC00
PGN_TP_DT = 0xEB00

AXES = ("hoist", "luff", "tele", "slew")
THROTTLE_MIN_RPM, THROTTLE_MAX_RPM = 750.0, 2100.0   # the simulated engine clamps its setpoint there

# A message is stale when older than this: 100 ms for the messages of 20 ms or faster, as the puppet
# view's sensors (ohm/sources.py); three periods for the slower ones (ROADMAP v0.4).
STALE_S = {
    "eec1": 0.100,       # every 10 ms
    "valves": 0.100,     # every 10 ms
    "sensors": 0.100,    # every 20 ms
    "et1": 3.0,          # every 1000 ms
    "efl_p1": 1.5,       # every 500 ms
    "dm1_engine": 3.0,   # every 1000 ms, and at once on a change
    "dm1_controller": 3.0,
}

# The resolution of each instrument as it travels on the bus: what criterion 3 compares within.
RESOLUTION = {
    "rpm": 0.125, "coolant_c": 1.0, "oil_kpa": 4.0, "utilisation_pct": 0.5,
    "slew_deg": 0.01, "luff_deg": 0.025, "boom_m": 0.02, "rope_m": 0.1, "cylinder_bar": 0.1,
}


def check_address(addr: int) -> None:
    """Refuse an address the cab must not take."""
    if not 0 <= addr <= 0xFF:
        raise ValueError(f"source address {addr:#x} is not one byte")
    if addr in RESERVED:
        raise ValueError(f"source address {addr:#04x} is {RESERVED[addr]} address")


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def levers_frame(src: int, levers) -> tuple:
    """OC_CRANE_LEVERS: (29-bit identifier, 8 bytes). levers in %, hoist, luff, telescope, slew."""
    data = b"".join(round((_clamp(float(v), -100.0, 100.0) + 320.0) / 0.01).to_bytes(2, "little") for v in levers)
    return 0x18000000 | (PGN_LEVERS << 8) | src, data


def operator_frame(src: int, throttle_rpm: Optional[float], reset: bool) -> tuple:
    """OC_OPERATOR: the hand throttle (None: not set) and the fault reset; its hoist lever, ignored on the
    crane, is sent as not available (0xFF)."""
    raw = 0xFFFF if throttle_rpm is None else round(_clamp(throttle_rpm, THROTTLE_MIN_RPM, THROTTLE_MAX_RPM) / 0.125)
    data = raw.to_bytes(2, "little") + bytes([0xFF, 0xFC | (1 if reset else 0)]) + b"\xff" * 4
    return 0x18000000 | (PGN_OPERATOR << 8) | src, data


def decode_levers(data: bytes) -> tuple:
    """The inverse of levers_frame, for the tests."""
    return tuple(int.from_bytes(data[2 * i:2 * i + 2], "little") * 0.01 - 320.0 for i in range(4))


def lamps(byte0: int) -> dict:
    """DM1's byte 0: red stop (bits 5-4) and amber warning (3-2); 01 is on."""
    return {"red": ((byte0 >> 4) & 0x3) == 1, "amber": ((byte0 >> 2) & 0x3) == 1}


@dataclass
class Controls:
    levers: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    throttle_rpm: Optional[float] = None
    reset: bool = False


@dataclass
class Instruments:
    values: dict = field(default_factory=dict)     # name: value (None: not available)
    seen: dict = field(default_factory=dict)       # message: when it last arrived (s)
    counts: dict = field(default_factory=dict)     # message: frames taken


class Cab:
    """The cab's state. `control()` takes the page's controls, `take()` a frame from the bus,
    `due()` the frames to send now, `snapshot()` what the page shows."""

    def __init__(self, address: int = CAB_ADDRESS, boom=None):
        check_address(address)
        self.address = address
        self.boom = boom if boom is not None else _boom60.load()
        self.controls = Controls()
        self.inst = Instruments()
        self.last_heard: Optional[float] = None    # the controlling page's last control or heartbeat
        self.owner: Optional[str] = None           # the page that has the controls
        self.handovers = []                        # (t, how): "first", "taken" or "released", each time the controls pass
        self.refused = 0                           # controls refused from read-only pages
        self.controller_seen: Optional[float] = None
        self.next_tx: Optional[float] = None
        self.sent = 0
        self._bam = {}                             # source: (packets, bytes so far) of a DM1 BAM

    # The page ------------------------------------------------------------------------------------
    def owned(self, t: float) -> bool:
        """A page has the controls and has been heard within RELEASE_S."""
        return self.owner is not None and self.last_heard is not None and t - self.last_heard <= RELEASE_S

    def claim(self, page: str, t: float, take: bool = False) -> bool:
        """May this page control the cab now? It may if it already does, if no page does (none yet, or the
        last one silent for RELEASE_S), or if it asks to take the controls. A page that takes them starts
        from neutral levers and no fault reset; the hand throttle is kept."""
        if not isinstance(page, str) or len(page) > PAGE_ID_MAX:
            raise ValueError(f"page: a string of at most {PAGE_ID_MAX} characters")
        if page == self.owner and self.owned(t):
            return True
        if self.owned(t) and not take:
            self.refused += 1
            return False
        if page != self.owner:
            how = "first" if self.owner is None else "taken" if self.owned(t) else "released"
            if self.owner is not None:
                self.controls = Controls([0.0, 0.0, 0.0, 0.0], self.controls.throttle_rpm, False)
            self.handovers.append((t, how))
            self.owner = page
        return True

    def heartbeat(self, t: float, page: str = "") -> bool:
        if not self.claim(page, t):
            return False
        self.last_heard = t
        return True

    def control(self, msg: dict, t: float) -> bool:
        """One POST from a page: any of levers (four %), throttle_rpm (number or null), reset (bool), and
        page (its id; default "") and take (bool). Returns False, and changes nothing, for a read-only page."""
        page = msg.get("page", "")
        if not self.claim(page, t, take=bool(msg.get("take", False))):
            return False
        if "levers" in msg:
            lv = [float(v) for v in msg["levers"]]
            if len(lv) != 4 or not all(math.isfinite(v) for v in lv):
                raise ValueError("levers: four finite numbers")
            self.controls.levers = [_clamp(v, -100.0, 100.0) for v in lv]
        if "throttle_rpm" in msg:
            v = msg["throttle_rpm"]
            self.controls.throttle_rpm = None if v is None else _clamp(float(v), THROTTLE_MIN_RPM, THROTTLE_MAX_RPM)
        if "reset" in msg:
            self.controls.reset = bool(msg["reset"])
        self.last_heard = t
        return True

    def controller_lost(self, t: float) -> bool:
        return self.controller_seen is None or t - self.controller_seen > CONTROLLER_LOST_S

    def quiet(self, t: float) -> bool:
        return self.last_heard is None or t - self.last_heard > QUIET_S

    def sending(self, t: float) -> Controls:
        """What goes on the bus now: the controls, or neutral levers and no reset while the page is quiet."""
        if self.quiet(t):
            return Controls([0.0, 0.0, 0.0, 0.0], self.controls.throttle_rpm, False)
        return self.controls

    def due(self, t: float) -> list:
        """The frames to send at time t: both messages once per period, none in between."""
        if self.next_tx is None:
            self.next_tx = t
        if t < self.next_tx:
            return []
        self.next_tx += PERIOD_S
        if self.next_tx <= t:                      # fell behind (a paused process): no burst
            self.next_tx = t + PERIOD_S
        c = self.sending(t)
        self.sent += 1
        return [levers_frame(self.address, c.levers), operator_frame(self.address, c.throttle_rpm, c.reset)]

    # The bus -------------------------------------------------------------------------------------
    def _seen(self, name, t):
        self.inst.seen[name] = t
        self.inst.counts[name] = self.inst.counts.get(name, 0) + 1

    def _dm1(self, src, byte0, t):
        who = {ADDR_ENGINE_A: "engine", ADDR_CONTROLLER: "controller"}.get(src)
        if who is None:
            return
        lit = lamps(byte0)
        self.inst.values[f"{who}_amber"] = lit["amber"]
        self.inst.values[f"{who}_red"] = lit["red"]
        self._seen(f"dm1_{who}", t)

    def take(self, can_id: int, data: bytes, t: float) -> None:
        """One frame from the bus, with its receive time."""
        src = codec.source_of(can_id)
        if src == self.address:
            return
        if src == ADDR_CONTROLLER:
            self.controller_seen = t
        pgn = codec.pgn_of(can_id)
        v = self.inst.values
        if pgn == PGN_TP_CM and len(data) == 8 and data[0] == 32:
            if int.from_bytes(data[5:8], "little") == PGN_DM1:
                self._bam[src] = (data[3], b"")
            return
        if pgn == PGN_TP_DT and src in self._bam and len(data) == 8:
            packets, got = self._bam[src]
            if data[0] != len(got) // 7 + 1:      # out of sequence: drop the message
                del self._bam[src]
                return
            got += data[1:8]
            if data[0] == 1:
                self._dm1(src, got[0], t)          # the lamps are the first byte
            if data[0] >= packets:
                del self._bam[src]
            else:
                self._bam[src] = (packets, got)
            return
        if len(data) < 8:
            return
        if pgn == PGN_DM1:
            self._dm1(src, data[0], t)
            return
        if src == ADDR_ENGINE_A and pgn == PGN_ET1:
            v["coolant_c"] = None if data[0] > 0xFA else data[0] - 40.0
            self._seen("et1", t)
            return
        if src == ADDR_ENGINE_A and pgn == PGN_EFL_P1:
            v["oil_kpa"] = None if data[3] > 0xFA else data[3] * 4.0
            self._seen("efl_p1", t)
            return
        msg = codec.decode(can_id, data)
        if isinstance(msg, codec.Eec1) and msg.source == ADDR_ENGINE_A:
            v["rpm"] = msg.rpm
            self._seen("eec1", t)
        elif isinstance(msg, codec.CraneValves) and src == ADDR_CONTROLLER:
            v["utilisation_pct"] = msg.utilisation_pct
            v["lmb"] = msg.lmb
            v["spools_pct"] = list(msg.spool_pct)
            self._seen("valves", t)
        elif isinstance(msg, codec.CraneSensors):
            for k in ("slew_deg", "luff_deg", "boom_m", "rope_m", "cylinder_bar"):
                v[k] = getattr(msg, k)
            v.update(self.derived(msg))
            self._seen("sensors", t)

    def derived(self, s: codec.CraneSensors) -> dict:
        """The load and the radius, from the sensors, as open-crank's limiter computes them
        (machine_ctrl.c: the radius is the arm plus the pivot's offset; the load from the cylinder)."""
        if s.luff_deg is None or s.boom_m is None:
            return {"radius_m": None, "load_t": None}
        luff = math.radians(s.luff_deg)
        radius = s.boom_m * math.cos(luff) + self.boom.pivot_offset_m
        load = None if s.cylinder_bar is None else _boom60.load_from_cylinder_t(self.boom, luff, s.boom_m, s.cylinder_bar)
        return {"radius_m": radius, "load_t": load}

    # The page's view -----------------------------------------------------------------------------
    def snapshot(self, t: float) -> dict:
        ages = {k: (None if k not in self.inst.seen else t - self.inst.seen[k]) for k in STALE_S}
        stale = {k: (a is None or a > STALE_S[k]) for k, a in ages.items()}
        lmb = self.inst.values.get("lmb")
        v = self.inst.values
        alarm = (not stale["valves"] and lmb == "stop") or (not stale["dm1_engine"] and bool(v.get("engine_red"))) \
            or (not stale["dm1_controller"] and bool(v.get("controller_red")))
        c = self.sending(t)
        return {
            "t": t,
            "address": self.address,
            "values": dict(v),
            "ages_s": ages,
            "stale": stale,
            "buzzer": alarm,
            "quiet": self.quiet(t),
            "control": {"owned": self.owned(t), "handovers": len(self.handovers), "refused": self.refused},
            "controller": {"lost": self.controller_lost(t),
                           "age_s": None if self.controller_seen is None else t - self.controller_seen},
            "sending": {"levers": list(c.levers), "throttle_rpm": c.throttle_rpm, "reset": c.reset},
            "counts": dict(self.inst.counts),
        }
