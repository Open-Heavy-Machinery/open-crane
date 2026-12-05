"""Control layer for crane.xml: operator commands, hydraulics ramps, the load
moment indicator (LMI), slings, ballast and scripted tasks (outrigger set-up,
pick-and-place demo). Used by drive_crane.py (viewer), gen_crane.py (keyframes)
and test_crane.py (headless checks). No rendering in here.
"""
import math

import mujoco
import numpy as np

G = 9.81
CTRL_DT = 0.01            # control tick (s)
OUTRIGGERS = ("FL", "FR", "RL", "RR")
SLAB_T = 20.0
N_SLABS = 7
HOOK_MASS_T = 3.5
LMI_LIMIT = 0.80          # tipping utilisation that trips the cut-off
LMI_SLOW = 0.55           # moment-increasing motions slow down from here


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def _hull(pts):
    """Convex hull (counter-clockwise) of 2D points."""
    p = sorted(map(tuple, pts))
    if len(p) < 3:
        return [np.array(x) for x in p]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for q in p:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], q) <= 0:
            hi.pop()
        hi.append(q)
    return [np.array(x) for x in lo[:-1] + hi[:-1]]


def _tip_utilisation(poly, cop):
    """For each tipping edge of the support polygon: how far the centre of
    pressure has moved from the polygon centroid toward that edge (0 = at the
    centroid, 1 = on the edge, i.e. tipping). Returns the worst edge."""
    poly = [np.asarray(p, float) for p in poly]
    c = np.mean(poly, axis=0)
    # orientation
    area = sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))
    sgn = 1.0 if area > 0 else -1.0
    worst = 0.0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        e = b - a
        n = sgn * np.array([e[1], -e[0]]) / max(np.linalg.norm(e), 1e-9)   # outward normal
        d_c = float(n @ (a - c))          # centroid to edge (positive)
        d_p = float(n @ (a - cop))        # cop to edge
        if d_c > 1e-6:
            worst = max(worst, 1.0 - d_p / d_c)
    return worst


class Crane:
    """Wraps model + data. Operator inputs live in `self.cmd` (normalised -1..1
    for hydraulic functions, physical units for drive/steer)."""

    AXES = ("slew", "luff", "telescope", "hoist")
    # max acceleration of each hydraulic function, in ctrl units per second
    ACCEL = {"slew": 0.03, "luff": 0.008, "telescope": 0.2, "hoist": 0.8,
             "beam": 1.0, "jack": 0.3}

    def __init__(self, model, data=None):
        self.m = model
        self.d = data if data is not None else mujoco.MjData(model)
        m = model
        a = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.aid = {n: a(n) for n in ("drive", "steer", "slew", "luff", "telescope", "hoist")}
        for t in OUTRIGGERS:
            self.aid["beam_" + t] = a("beam_" + t)
            self.aid["jack_" + t] = a("jack_" + t)
        self.integrators = [i for i in range(m.nu) if m.actuator_dyntype[i] == mujoco.mjtDyn.mjDYN_INTEGRATOR]
        sadr = lambda n: int(m.sensor_adr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, n)])
        self.sid = {n: sadr(n)
                    for n in ("rope_force", "hook_pos", "tip_pos", "luff_angle", "tele_ext", "slew_angle")}
        self.pad_sid = [sadr("pad_" + t) for t in OUTRIGGERS]
        self.body = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
                     for n in ("carrier", "superstructure", "ballast", "hook", "container", "boom_base")}
        self.site = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, n)
                     for n in ("boom_tip", "hook_point", "hook_top")}
        self.lift_sites = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"lift_{i}") for i in range(4)]
        self.slings = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, f"sling_{i}") for i in range(4)]
        self.sling_rgba = np.array([0.95, 0.35, 0.08, 1.0])
        self.tyre_geoms = set(i for i in range(m.ngeom) if (m.geom(i).name or "").startswith("tyre_"))
        self.tyre_side = {g: (1 if m.geom(g).name.endswith("L") else -1) for g in self.tyre_geoms}
        self.tyre_front = {g: int(m.geom(g).name[5]) <= 3 for g in self.tyre_geoms}
        self.pad_geoms = set(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "pad_" + t) for t in OUTRIGGERS)
        self.corner_wheels = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wheel_" + n) for n in ("1L", "1R", "6R", "6L")]
        self.jack_q = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "jack_" + t)] for t in OUTRIGGERS]
        self.beam_q = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "beam_" + t)] for t in OUTRIGGERS]
        self.pad_bodies = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "jack_" + t) for t in OUTRIGGERS]
        self.roll_dofs = [m.jnt_dofadr[j] for j in range(m.njnt) if (m.joint(j).name or "").startswith("roll_")]
        self.slab_geoms = {}
        for g in range(m.ngeom):
            n = m.geom(g).name or ""
            if n.startswith("ballast_"):
                self.slab_geoms.setdefault(int(n.split("_")[1]), []).append(g)
        self.slab_rgba = {g: m.mat_rgba[m.geom_matid[g]].copy() for gs in self.slab_geoms.values() for g in gs}
        self.total_mass = float(sum(m.body_mass))
        self.cmd = {}
        self.task = None
        self.task_name = ""
        self.lmi_override = False
        self._lmi_latched = False
        self.sway_assist = True
        self.attached = False
        self.ballast_t = 40.0
        self.lmi = {}
        self._ramped = {}
        self.clear_cmd()

    # ------------------------------------------------------------------ state
    def clear_cmd(self):
        self.cmd = {"slew": 0.0, "luff": 0.0, "telescope": 0.0, "hoist": 0.0,
                    "beam": [0.0] * 4, "jack": [0.0] * 4, "speed": 0.0, "steer": 0.0, "brake": True}
        self._ramped = {k: 0.0 for k in self.AXES}
        self._ramped.update({f"beam{i}": 0.0 for i in range(4)})
        self._ramped.update({f"jack{i}": 0.0 for i in range(4)})

    def reset(self, key="work"):
        m, d = self.m, self.d
        k = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, key) if key else -1
        if k >= 0:
            mujoco.mj_resetDataKeyframe(m, d, k)
            self.set_ballast(100 if key == "work" else 0)
        else:
            mujoco.mj_resetData(m, d)
            mujoco.mj_forward(m, d)
            self.sync_act()
        self.detach()
        self.clear_cmd()
        self.task = None
        self.task_name = ""
        mujoco.mj_forward(m, d)

    def sync_act(self):
        """Make every hydraulic integrator hold the current position."""
        mujoco.mj_forward(self.m, self.d)
        for i in self.integrators:
            lo, hi = self.m.actuator_actrange[i]
            self.d.act[self.m.actuator_actadr[i]] = _clip(self.d.actuator_length[i], lo, hi)

    def hold_all(self):
        self.clear_cmd()

    def snapshot(self):
        return {"qpos": self.d.qpos.copy(), "act": self.d.act.copy()}

    def place_hook_under_tip(self, rope):
        m, d = self.m, self.d
        mujoco.mj_forward(m, d)
        tip = d.site_xpos[self.site["boom_tip"]].copy()
        top_off = m.site_pos[self.site["hook_top"]]
        adr = m.jnt_qposadr[m.body_jntadr[self.body["hook"]]]
        d.qpos[adr:adr + 3] = tip - np.array([0, 0, rope]) - top_off
        d.qpos[adr + 3:adr + 7] = [1, 0, 0, 0]
        d.qvel[m.jnt_dofadr[m.body_jntadr[self.body["hook"]]]:][:6] = 0
        self.sync_act()

    def set_ballast(self, tonnes):
        m = self.m
        n = int(round(_clip(tonnes, 0, SLAB_T * N_SLABS) / SLAB_T))
        self.ballast_t = n * SLAB_T
        b = self.body["ballast"]
        slab_h = None
        for k, gs in self.slab_geoms.items():
            for g in gs:
                m.geom_rgba[g] = self.slab_rgba[g] if k < n else (0, 0, 0, 0)
            if slab_h is None:
                slab_h = 2 * m.geom_size[gs[0]][2] + 0.02
        mass = max(self.ballast_t, 0.05) * 1000
        hz = max(n, 0.05) * slab_h / 2
        hx, hy = 1.1, 1.5
        m.body_mass[b] = mass
        m.body_ipos[b] = (0, 0, hz)
        m.body_inertia[b] = (mass / 3 * (hy * hy + hz * hz), mass / 3 * (hx * hx + hz * hz), mass / 3 * (hx * hx + hy * hy))

        self.total_mass = float(sum(m.body_mass))

    # ------------------------------------------------------------- slings
    def attach(self):
        if self.attached:
            return True, "already attached"
        d = self.d
        hp = d.site_xpos[self.site["hook_point"]]
        dist = [np.linalg.norm(d.site_xpos[s] - hp) for s in self.lift_sites]
        if max(dist) > 6.5:
            return False, f"hook too far from the load ({max(dist):.1f} m > 6.5 m)"
        for t, L in zip(self.slings, dist):
            self.m.tendon_range[t] = (0.0, max(L, 2.0))
            self.m.tendon_rgba[t] = self.sling_rgba
        self.attached = True
        return True, "slings attached"

    def detach(self):
        for t in self.slings:
            self.m.tendon_range[t] = (0.0, 1000.0)
            self.m.tendon_rgba[t] = (0, 0, 0, 0)
        was = self.attached
        self.attached = False
        return was

    # ------------------------------------------------------------- LMI
    def compute_lmi(self):
        m, d = self.m, self.d
        pads = np.array([max(d.sensordata[s], 0.0) for s in self.pad_sid])
        f6 = np.zeros(6)
        tyre_total = 0.0
        cop = np.zeros(2)
        total = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            g = c.geom1 if (c.geom1 in self.tyre_geoms or c.geom1 in self.pad_geoms) else \
                c.geom2 if (c.geom2 in self.tyre_geoms or c.geom2 in self.pad_geoms) else -1
            if g < 0:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            fn = abs(f6[0])
            total += fn
            cop += fn * c.pos[:2]
            if g in self.tyre_geoms:
                tyre_total += fn
        pad_total = pads.sum()
        pad_pts = [d.xpos[b][:2] for b in self.pad_bodies]          # FL FR RL RR
        wheel_pts = [d.xpos[b][:2] for b in self.corner_wheels]     # 1L 1R 6R 6L
        if total > 1 and pad_total > 0.9 * total:
            mode = "outriggers"
            poly = [pad_pts[0], pad_pts[1], pad_pts[3], pad_pts[2]]
        elif total > 1:
            mode = "wheels" if pad_total < 0.05 * total else "mixed"
            poly = _hull(wheel_pts + (pad_pts if mode == "mixed" else []))
        else:
            mode, poly = "airborne", None
        if poly is not None:
            cop /= total
            util = _tip_utilisation(poly, cop)
        else:
            util = 1.0
        rope = max(-d.sensordata[self.sid["rope_force"]], 0.0)
        sup = d.xpos[self.body["superstructure"]]
        tip = d.site_xpos[self.site["boom_tip"]]
        hook = d.site_xpos[self.site["hook_point"]]
        cq = d.xquat[self.body["carrier"]]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, cq)
        R = R.reshape(3, 3)
        tilt = math.degrees(math.acos(_clip(R[2, 2], -1, 1)))
        lin = d.qvel[m.jnt_dofadr[m.body_jntadr[self.body["carrier"]]]:][:3]
        fwd = float(R[:, 0] @ lin)
        self.lmi = dict(
            mode=mode, util=float(_clip(util, 0, 1.5)), cop=cop.copy(), pads=pads / G / 1000, tyres_t=tyre_total / G / 1000,
            rope_t=rope / G / 1000, load_t=max(rope / G / 1000 - HOOK_MASS_T, 0.0),
            radius=float(np.hypot(*(tip[:2] - sup[:2]))), tip_h=float(tip[2]), hook_h=float(hook[2]),
            luff_deg=math.degrees(d.sensordata[self.sid["luff_angle"]]),
            boom_len=14.8 + 6 * d.sensordata[self.sid["tele_ext"]],
            slew_deg=math.degrees(d.sensordata[self.sid["slew_angle"]]) % 360,
            tilt_deg=tilt, speed_kmh=fwd * 3.6, ballast_t=self.ballast_t,
            total_t=total / G / 1000)
        return self.lmi

    def lmi_blocks(self):
        """Motions that increase the load moment are cut off near the tipping line."""
        if self.lmi_override or not self.lmi:
            return set()
        # latched cut-off with hysteresis: a swinging load must not let the
        # operator creep past the limit between swings
        if self.lmi["util"] > LMI_LIMIT:
            self._lmi_latched = True
        elif self.lmi["util"] < LMI_LIMIT - 0.10:
            self._lmi_latched = False
        return {"hoist+", "luff-", "telescope+"} if self._lmi_latched else set()

    def lmi_scale(self):
        """Proportional slow-down of moment-increasing motions near the limit."""
        if self.lmi_override or not self.lmi:
            return 1.0
        return _clip((LMI_LIMIT - self.lmi["util"]) / (LMI_LIMIT - LMI_SLOW), 0.0, 1.0)

    # ------------------------------------------------------------- control
    SWAY_K = 0.6   # tip follows the hook: damping of the rope pendulum (1/s)

    def sway_terms(self):
        """Slew/luff commands (normalised) that move the boom tip toward the
        hook so the pendulum is damped. Our own assist, not a vendor feature."""
        m, d = self.m, self.d
        tip = d.site_xpos[self.site["boom_tip"]]
        hook = d.xpos[self.body["hook"]]
        sup = d.xpos[self.body["superstructure"]]
        e = (hook - tip)[:2]
        rv = (tip - sup)[:2]
        r = float(np.linalg.norm(rv))
        if r < 1.0 or tip[2] - hook[2] < 1.0:
            return 0.0, 0.0
        ur = rv / r
        ut = np.array([-ur[1], ur[0]])
        v = self.SWAY_K * e
        th = d.sensordata[self.sid["luff_angle"]]
        L = self.compute_lmi()["boom_len"] if not self.lmi else self.lmi["boom_len"]
        slew_rate = float(v @ ut) / r
        luff_rate = -float(v @ ur) / max(L * math.sin(max(th, 0.15)), 1.0)
        return (slew_rate / self.m.actuator_ctrlrange[self.aid["slew"]][1],
                luff_rate / self.m.actuator_ctrlrange[self.aid["luff"]][1])

    def apply(self, dt=CTRL_DT):
        """Turn self.cmd into actuator ctrl with acceleration-limited ramps."""
        m, d = self.m, self.d
        blocks = self.lmi_blocks()
        scale = self.lmi_scale()
        add = {"slew": 0.0, "luff": 0.0}
        if self.sway_assist and self.lmi.get("mode") == "outriggers":
            add["slew"], add["luff"] = self.sway_terms()

        def ramp(key, target, accel):
            cur = self._ramped[key]
            cur += _clip(target - cur, -accel * dt, accel * dt)
            self._ramped[key] = cur
            return cur

        for ax in self.AXES:
            i = self.aid[ax]
            vmax = m.actuator_ctrlrange[i][1]
            c = _clip(self.cmd[ax] + add.get(ax, 0.0), -1, 1)
            # hoist: +cmd = hook up = rope shorter (negative ctrl)
            sign = -1.0 if ax == "hoist" else 1.0
            if (ax == "hoist" and c > 0) or (ax == "luff" and c < 0) or (ax == "telescope" and c > 0):
                c *= scale
                if (ax == "hoist" and "hoist+" in blocks) or (ax == "luff" and "luff-" in blocks) or \
                   (ax == "telescope" and "telescope+" in blocks):
                    c = 0.0
            v = ramp(ax, sign * c * vmax, self.ACCEL[ax])
            d.ctrl[i] = v
        for k, t in enumerate(OUTRIGGERS):
            for kind in ("beam", "jack"):
                i = self.aid[f"{kind}_{t}"]
                vmax = m.actuator_ctrlrange[i][1]
                d.ctrl[i] = ramp(f"{kind}{k}", _clip(self.cmd[kind][k], -1, 1) * vmax, self.ACCEL[kind] * vmax)
        r = 0.74
        d.ctrl[self.aid["drive"]] = self.cmd["speed"] / r
        d.ctrl[self.aid["steer"]] = self.cmd["steer"]
        damp = 1.5e5 if self.cmd["brake"] else 40.0
        for dof in self.roll_dofs:
            m.dof_damping[dof] = damp

    def control_tick(self):
        if self.task is not None:
            try:
                next(self.task)
            except StopIteration:
                self.task = None
                self.task_name = ""
        self.compute_lmi()
        self.apply(CTRL_DT)

    def step(self, seconds=CTRL_DT):
        n_ctrl = max(1, int(round(seconds / CTRL_DT)))
        sub = max(1, int(round(CTRL_DT / self.m.opt.timestep)))
        for _ in range(n_ctrl):
            self.control_tick()
            mujoco.mj_step(self.m, self.d, nstep=sub)

    def run(self, seconds):
        self.step(seconds)

    def start(self, task, name):
        self.clear_cmd()
        self.task = task
        self.task_name = name

    def run_task(self, task, max_time):
        self.start(task, "task")
        t0 = self.d.time
        while self.task is not None and self.d.time - t0 < max_time:
            self.step(CTRL_DT)
        if self.task is not None:
            raise RuntimeError(f"task did not finish in {max_time} s")

    def ok(self):
        d = self.d
        return bool(np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel)) and np.abs(d.qvel).max() < 1e3)

    # ------------------------------------------------------------- tasks
    def _pads_loaded(self, thresh_t=0.5):
        return [d >= thresh_t for d in (np.array([self.d.sensordata[s] for s in self.pad_sid]) / G / 1000)]

    def _jack_corner_heights(self):
        return np.array([self.d.xpos[b][2] for b in self.pad_bodies])

    def task_outriggers_deploy(self, lift=0.10):
        d = self.d
        # 1. beams out
        while min(d.qpos[q] for q in self.beam_q) < self.m.jnt_range[self.m.joint("beam_FL").id][1] - 0.02:
            self.cmd["beam"] = [1.0] * 4
            yield
        self.cmd["beam"] = [0.0] * 4
        # 2. jacks to the ground, each one until its pad is loaded
        while not all(self._pads_loaded(1.0)):
            loaded = self._pads_loaded(1.0)
            self.cmd["jack"] = [0.0 if l else 1.0 for l in loaded]
            yield
        # 3. lift the carrier together, keeping it level, until the tyres are free
        z0 = d.xpos[self.body["carrier"]][2]
        while True:
            self.compute_lmi()
            lifted = self.lmi["tyres_t"] < 0.2 and d.xpos[self.body["carrier"]][2] - z0 > lift
            h = self._jack_corner_heights()
            corr = -(h - h.mean()) * 8.0
            if lifted:
                self.cmd["jack"] = list(np.clip(corr, -0.6, 0.6))
                if np.ptp(h) < 0.01:
                    break
            else:
                self.cmd["jack"] = list(np.clip(0.8 + corr, 0, 1))
            yield
        # 4. fine levelling plus diagonal load equalisation (a 4-point support
        #    is statically indeterminate: level alone can leave it twisted)
        yield from self.task_level(4.0)

    def task_level(self, seconds=4.0):
        for _ in range(int(seconds / CTRL_DT)):
            h = self._jack_corner_heights()
            p = np.array([self.d.sensordata[s] for s in self.pad_sid])
            twist = ((p[0] + p[3]) - (p[1] + p[2])) / max(p.sum(), 1.0)
            corr = -(h - h.mean()) * 8.0 + np.array([-1, 1, 1, -1]) * twist * 3.0
            self.cmd["jack"] = list(np.clip(corr, -0.5, 0.5))
            yield
        self.cmd["jack"] = [0.0] * 4

    def task_outriggers_stow(self):
        d = self.d
        while max(d.qpos[q] for q in self.jack_q) > 0.01:
            self.cmd["jack"] = [-1.0] * 4
            yield
        self.cmd["jack"] = [0.0] * 4
        while max(d.qpos[q] for q in self.beam_q) > 0.01:
            self.cmd["beam"] = [-1.0] * 4
            yield
        self.cmd["beam"] = [0.0] * 4

    def auto_setup(self, deploy=True, max_time=120):
        self.run_task(self.task_outriggers_deploy() if deploy else self.task_outriggers_stow(), max_time)

    def _servo(self, axis, err, gain, deadband):
        """P-control of one hydraulic function, returns True when within deadband."""
        self.cmd[axis] = _clip(gain * err, -1, 1) if abs(err) > deadband else 0.0
        return abs(err) <= deadband

    def _slew_err_to(self, xy):
        d = self.d
        sup = d.xpos[self.body["superstructure"]]
        R = d.xmat[self.body["superstructure"]].reshape(3, 3)
        want = math.atan2(xy[1] - sup[1], xy[0] - sup[0])
        have = math.atan2(R[1, 0], R[0, 0])
        return (want - have + math.pi) % (2 * math.pi) - math.pi, float(np.hypot(xy[0] - sup[0], xy[1] - sup[1]))

    def _radius_err(self, r_want):
        return self.compute_lmi()["radius"] - r_want

    def _sway(self):
        """Horizontal distance between hook and boom tip (m)."""
        return float(np.linalg.norm((self.d.xpos[self.body["hook"]] - self.d.site_xpos[self.site["boom_tip"]])[:2]))

    def _hook_speed(self):
        adr = self.m.jnt_dofadr[self.m.body_jntadr[self.body["hook"]]]
        return float(np.linalg.norm(self.d.qvel[adr:adr + 3]))

    def task_goto(self, xy, hook_z=None, luff_deg=None, tele=None, settle=True, timeout=120):
        """Bring the hook above `xy` (world), optionally at hook height `hook_z`."""
        d = self.d
        t0 = d.time
        while d.time - t0 < timeout:
            done = True
            if tele is not None:
                done &= self._servo("telescope", tele - d.sensordata[self.sid["tele_ext"]], 3.0, 0.03)
            if luff_deg is not None:
                done &= self._servo("luff", math.radians(luff_deg) - d.sensordata[self.sid["luff_angle"]], 15.0, 0.004)
            if xy is not None:
                e, r = self._slew_err_to(xy)
                done &= self._servo("slew", e, 6.0, 0.004)
                if luff_deg is None and abs(e) < 0.3:
                    done &= self._servo("luff", self._radius_err(r), 0.6, 0.05)
            if hook_z is not None:
                ez = hook_z - d.site_xpos[self.site["hook_point"]][2]
                done &= self._servo("hoist", ez, 0.5, 0.15)
            if done and (not settle or self._sway() < 0.25):
                break
            yield
        for ax in self.AXES:
            self.cmd[ax] = 0.0

    def task_demo(self):
        """Pick the blue container and set it on the yellow target."""
        d = self.d
        if self.compute_lmi()["mode"] != "outriggers":
            yield from self.task_outriggers_deploy()
        # boom up and out
        yield from self.task_goto(None, luff_deg=58, tele=2.6, settle=False)
        cont = self.body["container"]
        top = d.xpos[cont][2] + 1.3
        yield from self.task_goto(d.xpos[cont][:2].copy(), hook_z=top + 8.0)
        yield from self.task_goto(d.xpos[cont][:2].copy(), hook_z=top + 3.2)
        ok, _ = self.attach()
        if not ok:
            return
        for _ in range(100):
            yield
        yield from self.task_goto(d.xpos[cont][:2].copy(), hook_z=top + 9.0, settle=False)
        target = np.array([6.0, 15.0])
        yield from self.task_goto(target, hook_z=None)
        # lower until the container sits (rope tension drops to the hook block alone)
        while True:
            lmi = self.compute_lmi()
            if lmi["load_t"] < 0.6 and d.xpos[cont][2] < 1.6:
                break
            self.cmd["hoist"] = -0.35 if d.xpos[cont][2] > 3.0 else -0.12
            yield
        self.cmd["hoist"] = 0.0
        for _ in range(50):
            yield
        self.detach()
        yield from self.task_goto(None, hook_z=d.site_xpos[self.site["hook_point"]][2] + 6.0, settle=False)
