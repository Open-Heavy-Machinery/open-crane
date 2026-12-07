# SPDX-License-Identifier: Apache-2.0
"""The puppet view's loop, without a window: take what the source has, pose
the model on each new OC_CRANE_SENSORS, and say what the HUD shows.

ohm_view.py draws it in a window or, with --headless, runs it for the tests.
"""
import csv
import time

from . import codec
from .pose import Puppet, Target
from .sources import State, STALE_S

LOG_COLUMNS = (
    "t_src", "t_posed", "slew_src_deg", "luff_src_deg", "boom_src_m", "rope_src_m", "reeving",
    "slew_deg", "luff_deg", "boom_m", "hang_m", "luff_clipped", "boom_clipped", "hang_clipped",
    "stale", "rpm", "lmb", "lmb_pct",
)


class Session:
    def __init__(self, source, reeving=None, puppet=None, wall=time.time):
        self.source = source
        self.state = State()
        self.puppet = puppet if puppet is not None else Puppet()
        self.reeving = reeving        # --reeving; a trace's own column wins when it has one
        self.wall = wall
        self.posed = None
        self.poses = 0
        self.lags = []                # seconds from a frame's receive time to its pose (live source)
        self._writer = None
        self._log_file = None
        self._last_t = None

    def log_to(self, path):
        self._log_file = open(path, "w", newline="")
        self._writer = csv.writer(self._log_file)
        self._writer.writerow(LOG_COLUMNS)

    def close(self):
        if self._log_file is not None:
            self._log_file.close()

    def _reeving(self):
        if self.state.reeving is not None:
            return self.state.reeving
        return self.reeving if self.reeving is not None else 1

    def _pose_now(self, s, t_src, live):
        if None in (s.slew_deg, s.luff_deg, s.boom_m, s.rope_m):
            return
        target = Target(s.slew_deg, s.luff_deg, s.boom_m, s.rope_m, self._reeving())
        self.posed = self.puppet.pose(target)
        self.poses += 1
        t_posed = self.wall()
        if live:
            self.lags.append(t_posed - t_src)
        if self._writer is not None:
            p, st = self.posed, self.state
            v = st.valves
            self._writer.writerow((
                f"{t_src:.6f}", f"{t_posed:.6f}", s.slew_deg, s.luff_deg, s.boom_m, s.rope_m, target.reeving,
                f"{p.slew_deg:.6f}", f"{p.luff_deg:.6f}", f"{p.boom_m:.6f}", f"{p.hang_m:.6f}",
                int(p.luff_clipped), int(p.boom_clipped), int(p.hang_clipped),
                int(st.stale(self.source.clock())), "" if st.rpm is None else st.rpm,
                "" if v is None else v.lmb, "" if v is None or v.utilisation_pct is None else v.utilisation_pct,
            ))

    def step(self, live=False):
        """Take what the source has; pose on every new sensors frame. Returns
        how many poses were made."""
        before = self.poses

        def on_frame(t, _cid, _data, msg):
            if isinstance(msg, codec.CraneSensors):
                self._pose_now(msg, t, live)

        if live:
            self.source.poll(self.state, log=on_frame)
        else:
            n0 = self.state.frames
            self.source.poll(self.state)
            if self.state.frames != n0 and self.state.sensors_t != self._last_t:
                self._last_t = self.state.sensors_t
                self._pose_now(self.state.sensors, self.state.sensors_t, live)
        return self.poses - before

    def replay_all(self, every_row=None):
        """A trace, row by row as fast as the CPU allows (headless): one pose
        per row. `every_row(i)` is called after each pose."""
        for i, r in enumerate(self.source.rows):
            self.source.step_to(r["t_s"], self.state)
            self._last_t = self.state.sensors_t
            self._pose_now(self.state.sensors, self.state.sensors_t, live=False)
            if every_row is not None:
                every_row(i)

    def model(self):
        return self.puppet.m, self.puppet.d

    def hud(self):
        """(left, right) columns of the overlay."""
        st, p = self.state, self.posed
        now = self.source.clock()
        age = st.age(now)
        rows = [
            ("Source", getattr(self.source, "iface", None) and f"CAN {self.source.iface}" or "trace"),
            ("Sensors age", "none yet" if age == float("inf") else f"{age * 1e3:.0f} ms"
             + ("  STALE" if st.stale(now) else "")),
        ]
        s = st.sensors
        if s is not None and p is not None:
            flag = lambda c: "  CLIPPED" if c else ""
            rows += [
                ("Slew", f"{s.slew_deg:.2f} deg"),
                ("Luff", f"{s.luff_deg:.2f} deg{flag(p.luff_clipped)}"),
                ("Boom", f"{s.boom_m:.2f} m (drawn {p.boom_m:.2f}){flag(p.boom_clipped)}"),
                ("Rope", f"{s.rope_m:.1f} m / {self._reeving()} fall(s), hang {p.hang_m:.1f} m{flag(p.hang_clipped)}"),
            ]
        rows.append(("Engine A", "-" if st.rpm is None else f"{st.rpm:.0f} rpm"))
        v = st.valves
        if v is not None:
            util = "-" if v.utilisation_pct is None else f"{v.utilisation_pct:.1f} %"
            if getattr(self.source, "iface", None):
                rows.append(("LMB (open-crank)", f"{util}  {v.lmb}"))
            else:   # a trace has the utilisation (crane.lmb_pct), not the state
                rows.append(("LMB (trace)", f"{util}"))
        rows.append(("Mode", "puppet: no physics, sends nothing"))
        return "\n".join(r[0] for r in rows), "\n".join(r[1] for r in rows)


def summary(session, frames_drawn=None, seconds=None):
    lags = sorted(session.lags)
    out = [f"poses {session.poses}", f"frames received {session.state.frames}"]
    if lags:
        q = lambda f: lags[min(len(lags) - 1, int(f * len(lags)))]
        out.append(f"lag ms p50 {q(0.50) * 1e3:.2f} p99 {q(0.99) * 1e3:.2f} max {lags[-1] * 1e3:.2f}")
    if frames_drawn is not None and seconds:
        out.append(f"fps {frames_drawn / seconds:.1f}")
    return "; ".join(out)


__all__ = ["Session", "summary", "LOG_COLUMNS", "STALE_S"]
