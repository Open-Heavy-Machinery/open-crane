# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo crane's state, as ohm_cosim.py publishes it (open-crane v0.2).

Each bench step, after it has answered, the peer sends its model's whole qpos
in one UDP datagram to localhost, outside the lockstep: nothing waits for it
and a datagram lost is a frame not drawn. --record writes the same datagrams
to a file, one after the other.

    header  "<4sHHQ": b"OHMS", version 1, nq, the bench step k
    body    nq float64, little-endian: boom60.xml's qpos

StateSource listens: a UDP socket bound to localhost (receive only; each
datagram keeps the kernel's receive time, SO_TIMESTAMP), or a recorded file.
StateView poses boom60.xml from it: the qpos as it is, then the kinematics.
There is no physics here and no call that sends.
"""
import csv
import math
import os
import socket
import struct
import time

import mujoco

from . import boom60

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "..", "boom60.xml")

MAGIC = b"OHMS"
VERSION = 1
HEADER = struct.Struct("<4sHHQ")
PORT = 47820                       # ohm_cosim.py --state-port, ohm_view.py --state udp:PORT
_SO_TIMESTAMP = getattr(socket, "SO_TIMESTAMP", 29)
_TIMEVAL = struct.Struct("@ll")


def encode(k, qpos):
    return HEADER.pack(MAGIC, VERSION, len(qpos), k) + struct.pack(f"<{len(qpos)}d", *qpos)


def decode(msg):
    """(k, qpos) from one datagram; None when it is not one of ours."""
    if len(msg) < HEADER.size:
        return None
    magic, version, nq, k = HEADER.unpack_from(msg)
    if magic != MAGIC or version != VERSION or len(msg) != HEADER.size + 8 * nq:
        return None
    return k, struct.unpack_from(f"<{nq}d", msg, HEADER.size)


def read_file(path):
    """Every (k, qpos) of a file written by ohm_cosim.py --record."""
    out = []
    with open(path, "rb") as fh:
        data = fh.read()
    i = 0
    while i + HEADER.size <= len(data):
        _magic, _version, nq, _k = HEADER.unpack_from(data, i)
        n = HEADER.size + 8 * nq
        rec = decode(data[i:i + n])
        if rec is None:
            raise ValueError(f"{path}: not an ohm_cosim.py --record file at byte {i}")
        out.append(rec)
        i += n
    if i != len(data):
        raise ValueError(f"{path}: {len(data) - i} bytes left over at the end")
    return out


class UdpStateSource:
    """Listen only, on localhost. `poll()` drains the kernel's queue and keeps every datagram."""

    live = True

    def __init__(self, port=PORT):
        self.where = f"udp:{port}"
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, _SO_TIMESTAMP, 1)
        s.bind(("127.0.0.1", port))
        s.setblocking(False)
        self.sock = s

    def clock(self):
        return time.time()          # the clock SO_TIMESTAMP stamps with

    def poll(self):
        """[(t_received, k, qpos)] of what has arrived."""
        got = []
        while True:
            try:
                data, anc, _flags, _addr = self.sock.recvmsg(65536, socket.CMSG_SPACE(_TIMEVAL.size))
            except BlockingIOError:
                return got
            rec = decode(data)
            if rec is None:
                continue
            t = None
            for level, kind, value in anc:
                if level == socket.SOL_SOCKET and kind == _SO_TIMESTAMP:
                    sec, usec = _TIMEVAL.unpack(value[:_TIMEVAL.size])
                    t = sec + usec * 1e-6
            got.append((self.clock() if t is None else t, *rec))

    def close(self):
        self.sock.close()


class FileStateSource:
    """A recorded run, one bench step (10 ms) per record, replayed at 1x in a window (Space pauses), or all at
    once headless; the source clock is the step's time."""

    live = False

    def __init__(self, path, wall=time.monotonic):
        self.where = os.path.basename(path)
        self.records = read_file(path)
        if not self.records:
            raise ValueError(f"{path}: no record")
        self.wall = wall
        self.i = 0
        self.playing = True
        self._w0 = wall()
        self._t0 = 0.0
        self.t = 0.0

    def clock(self):
        return self.t

    def toggle(self):
        self.playing = not self.playing
        self._w0, self._t0 = self.wall(), self.t

    def all(self):
        return [(k * 0.010, k, q) for k, q in self.records]

    def poll(self):
        if not self.playing:
            return []
        self.t = self._t0 + (self.wall() - self._w0)
        got = []
        while self.i < len(self.records) and self.i * 0.010 <= self.t + 1e-9:
            k, q = self.records[self.i]
            got.append((k * 0.010, k, q))
            self.i += 1
        return got

    def close(self):
        pass


LOG_COLUMNS = ("k", "t_src", "t_posed", "slew_deg", "luff_deg", "boom_m", "hang_m", "hook_x", "hook_y", "hook_z")


class StateView:
    """boom60.xml posed from the peer's qpos."""

    def __init__(self, source, path=MODEL, wall=time.time):
        self.source = source
        self.m = mujoco.MjModel.from_xml_path(path)
        self.d = mujoco.MjData(self.m)
        self.wall = wall
        self.poses = 0
        self.received = 0
        self.skipped = 0          # datagrams that arrived but were not drawn: a newer one came with them
        self.lags = []
        self.k = None
        self._writer = self._log_file = None
        m = self.m
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        self._q = {n: m.jnt_qposadr[jid(n)] for n in ("slew", "luff", "hang")}
        self._tele = [m.jnt_qposadr[jid(f"tele{i}")] for i in range(1, 6)]
        self._hook = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hook")
        # the boom's length: the retracted length plus the five sections' extensions (gen_boom60.py)
        self._boom_min = boom60.load().boom_min_m

    def log_to(self, path):
        self._log_file = open(path, "w", newline="")
        self._writer = csv.writer(self._log_file)
        self._writer.writerow(LOG_COLUMNS)

    def close(self):
        if self._log_file is not None:
            self._log_file.close()

    def pose(self, t_src, k, qpos, live):
        if len(qpos) != self.m.nq:
            raise ValueError(f"the peer's qpos has {len(qpos)} values; boom60.xml has nq {self.m.nq}")
        self.d.qpos[:] = qpos
        mujoco.mj_kinematics(self.m, self.d)
        self.poses += 1
        self.k = k
        t_posed = self.wall()
        if live:
            self.lags.append(t_posed - t_src)
        if self._writer is not None:
            h = self.d.xpos[self._hook]
            self._writer.writerow((k, f"{t_src:.6f}", f"{t_posed:.6f}", f"{self.slew_deg():.6f}",
                                   f"{self.luff_deg():.6f}", f"{self.boom_m():.6f}", f"{self.hang_m():.6f}",
                                   f"{h[0]:.6f}", f"{h[1]:.6f}", f"{h[2]:.6f}"))

    def step(self, live=True):
        """Pose the newest record that has arrived (the rest are not drawn). Returns 1 if posed, else 0."""
        got = self.source.poll()
        if not got:
            return 0
        self.received += len(got)
        self.skipped += len(got) - 1
        self.pose(*got[-1], live=self.source.live)
        return 1

    def model(self):
        return self.m, self.d

    def replay_all(self, every=None):
        for i, rec in enumerate(self.source.all()):
            self.received += 1
            self.pose(*rec, live=False)
            if every is not None:
                every(i)

    def slew_deg(self):
        return math.degrees(self.d.qpos[self._q["slew"]])

    def luff_deg(self):
        return math.degrees(self.d.qpos[self._q["luff"]])

    def boom_m(self):
        return self._boom_min + sum(self.d.qpos[a] for a in self._tele)

    def hang_m(self):
        return self.d.qpos[self._q["hang"]]

    def hud(self):
        rows = [("Source", f"open-crane's peer, {self.source.where}"),
                ("Step", "none yet" if self.k is None else f"{self.k}  ({self.k * 0.010:.2f} s)")]
        if self.k is not None:
            rows += [("Slew", f"{self.slew_deg():.2f} deg"), ("Luff", f"{self.luff_deg():.2f} deg"),
                     ("Boom", f"{self.boom_m():.2f} m"), ("Hang", f"{self.hang_m():.2f} m")]
        rows.append(("Mode", "the peer's MuJoCo state: listens, sends nothing"))
        return "\n".join(r[0] for r in rows), "\n".join(r[1] for r in rows)


def summary(view, frames_drawn=None, seconds=None):
    lags = sorted(view.lags)
    out = [f"poses {view.poses}", f"datagrams received {view.received}", f"not drawn {view.skipped}"]
    if lags:
        q = lambda f: lags[min(len(lags) - 1, int(f * len(lags)))]
        out.append(f"lag ms p50 {q(0.50) * 1e3:.2f} p99 {q(0.99) * 1e3:.2f} max {lags[-1] * 1e3:.2f}")
    if frames_drawn is not None and seconds:
        out.append(f"fps {frames_drawn / seconds:.1f}")
    return "; ".join(out)
