# SPDX-License-Identifier: Apache-2.0
"""Where the puppet's pose comes from: the live bus or a trace.

- CanSource listens on a SocketCAN interface with Python's own AF_CAN socket
  (no python-can). It only receives: there is no send in this module, the
  socket is bound with a receive filter for the three PGNs it reads, and each
  frame keeps the kernel's receive time (SO_TIMESTAMP).
- TraceSource replays an open-crank trace CSV (one row per 10 ms step) at a
  chosen speed, 1x by default, with play and pause.

Both feed a State: the latest of each message and when it arrived. The pose is
stale when the last OC_CRANE_SENSORS is older than STALE_S (100 ms: five of its
20 ms periods), or when none has arrived.
"""
import csv
import gzip
import math
import socket
import struct
import time
from dataclasses import dataclass, field
from typing import Optional

from . import codec

STALE_S = 0.100

CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
_CAN_FRAME = struct.Struct("=IB3x8s")
_SO_TIMESTAMP = getattr(socket, "SO_TIMESTAMP", 29)
_TIMEVAL = struct.Struct("@ll")


@dataclass
class State:
    sensors: Optional[codec.CraneSensors] = None
    sensors_t: Optional[float] = None      # when the last sensors frame arrived (source clock, s)
    valves: Optional[codec.CraneValves] = None
    valves_t: Optional[float] = None
    rpm: Optional[float] = None            # engine A (0x00), the one that turns the pump
    rpm_t: Optional[float] = None
    reeving: Optional[int] = None          # from a trace; the bus does not carry it
    frames: int = 0
    counts: dict = field(default_factory=dict)

    def take(self, msg, t: float) -> None:
        self.frames += 1
        name = type(msg).__name__
        self.counts[name] = self.counts.get(name, 0) + 1
        if isinstance(msg, codec.CraneSensors):
            self.sensors, self.sensors_t = msg, t
        elif isinstance(msg, codec.CraneValves):
            self.valves, self.valves_t = msg, t
        elif isinstance(msg, codec.Eec1) and msg.source == codec.ADDR_ENGINE_A:
            self.rpm, self.rpm_t = msg.rpm, t

    def age(self, now: float) -> float:
        return math.inf if self.sensors_t is None else now - self.sensors_t

    def stale(self, now: float) -> bool:
        return self.age(now) > STALE_S


class CanSource:
    """Listen only. `poll()` drains what the kernel has queued."""

    # The three PGNs, matched on the identifier's PGN bits (24 to 8) of an
    # extended frame; any priority, any source.
    _PGNS = (codec.PGN_CRANE_SENSORS, codec.PGN_CRANE_VALVES, codec.PGN_EEC1)

    def __init__(self, iface: str):
        self.iface = iface
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        filters = b"".join(struct.pack("=II", CAN_EFF_FLAG | (pgn << 8), CAN_EFF_FLAG | 0x03FFFF00)
                           for pgn in self._PGNS)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        s.setsockopt(socket.SOL_SOCKET, _SO_TIMESTAMP, 1)
        s.bind((iface,))
        s.setblocking(False)
        self.sock = s

    def clock(self) -> float:
        """The clock the kernel stamps frames with (SO_TIMESTAMP is wall time)."""
        return time.time()

    def poll(self, state: State, log=None) -> int:
        n = 0
        while True:
            try:
                data, anc, _flags, _addr = self.sock.recvmsg(_CAN_FRAME.size, socket.CMSG_SPACE(_TIMEVAL.size))
            except BlockingIOError:
                return n
            can_id, dlc, payload = _CAN_FRAME.unpack(data)
            if not can_id & CAN_EFF_FLAG:
                continue
            t = None
            for level, kind, value in anc:
                if level == socket.SOL_SOCKET and kind == _SO_TIMESTAMP:
                    sec, usec = _TIMEVAL.unpack(value[:_TIMEVAL.size])
                    t = sec + usec * 1e-6
            if t is None:
                t = self.clock()
            cid = can_id & CAN_EFF_MASK
            msg = codec.decode(cid, payload[:dlc])
            if msg is not None:
                state.take(msg, t)
                if log is not None:
                    log(t, cid, payload[:dlc], msg)
                n += 1

    def close(self):
        self.sock.close()


def _open_text(path):
    return gzip.open(path, "rt", newline="") if path.endswith(".gz") else open(path, newline="")


def read_trace(path):
    """An open-crank trace: the rows the puppet needs, as floats."""
    rows = []
    with _open_text(path) as f:
        for r in csv.DictReader(f):
            def num(col, default=None):
                v = r.get(col)
                return default if v in (None, "") else float(v)
            rows.append({
                "t_s": num("t_s"),
                "slew_deg": num("crane.slew_deg"),
                "luff_deg": num("crane.luff_deg"),
                "boom_m": num("crane.boom_m"),
                "rope_m": num("crane.rope_m"),
                "reeving": int(num("crane.reeving", 1)),
                "rpm": num("rpm"),
                "lmb_pct": num("crane.lmb_pct"),
            })
    if not rows or rows[0]["slew_deg"] is None:
        raise ValueError(f"{path}: not a trace of the machine crane (no crane.slew_deg column)")
    return rows


class TraceSource:
    """Replays a trace at `speed` x real time. The state gets the row whose
    time has come; the source clock is the trace's own time."""

    def __init__(self, path: str, speed: float = 1.0, wall=time.monotonic):
        self.rows = read_trace(path)
        self.speed = speed
        self.wall = wall
        self.i = -1
        self.playing = True
        self.t = self.rows[0]["t_s"]
        self._w0 = wall()
        self._t0 = self.t

    @property
    def done(self) -> bool:
        return self.i >= len(self.rows) - 1

    def toggle(self) -> None:
        self.playing = not self.playing
        self._w0, self._t0 = self.wall(), self.t

    def clock(self) -> float:
        return self.t

    def step_to(self, t: float, state: State) -> int:
        """Feed every row up to trace time `t`."""
        n = 0
        while self.i + 1 < len(self.rows) and self.rows[self.i + 1]["t_s"] <= t + 1e-9:
            self.i += 1
            r = self.rows[self.i]
            state.take(codec.CraneSensors(r["slew_deg"], r["luff_deg"], r["boom_m"], r["rope_m"], None), r["t_s"])
            lmb = codec.CraneValves((None,) * 4, r["lmb_pct"], "n/a")
            state.take(lmb, r["t_s"])
            state.take(codec.Eec1(codec.ADDR_ENGINE_A, r["rpm"]), r["t_s"])
            state.reeving = r["reeving"]
            n += 1
        self.t = max(self.t, t)
        return n

    def poll(self, state: State, log=None) -> int:
        if not self.playing:
            return 0
        return self.step_to(self._t0 + (self.wall() - self._w0) * self.speed, state)
