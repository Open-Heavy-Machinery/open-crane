# SPDX-License-Identifier: Apache-2.0
"""boom60 in MuJoCo, as open-crank's external crane sees it (open-crane v0.2).

MjCrane advances the model of boom60.xml (gen_boom60.py) by one bench step,
10 ms, in five substeps of 2 ms, from what open-crank's bench sends each step
(its OC_LOAD_EXTERNAL, in open-crank's sim/runtime/include/opencrank/runtime/
load.h): per movement a speed target and the largest force its actuator may
give, the hook's mass, the falls and the pose to start from. It answers per
movement the position, the speed and the actuator's force, and the hook's
offset from the boom's head and its height. It never reads a clock.

Each movement is a velocity actuator whose force MuJoCo clamps to the limit
the bench sent, so a stall against relief happens in the physics. Its control
is a speed with a position correction, set each substep:

    ctrl = v + omega (x - q),  x += v dt       force = kv (v - qdot) + kv omega (x - q)

where x is where the movement should be: the hydraulic motor's flow sets a
speed and the oil holds a position (a brake valve holds a load still). While
the force is at its limit, x follows q, so nothing winds up.

A movement that raises its load and meets its limit stops: its brake valve
holds the load where it is, up to HOLD_FACTOR times the limit (open-crank's
OC_EXTERNAL_HOLD_FACTOR, there times relief), rather than let it run back. The
force it answers is then above the limit, so the bench sees the pressure above
relief, stalls the movement and sends its hold limit from the next step on.

Units at the link are open-crank's (load.h): the rope a single line's (m, m/s,
N; > 0 raising the hook), luff rad and N m (> 0 raising the boom), the boom's
length m and N, slew rad and N m. Here: the drum in metres of hang (rope / falls),
tele1 a fifth of the extension.
"""
import math
import os

import mujoco
import numpy as np

from . import boom60

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "..", "boom60.xml")

SUBSTEPS = 5          # 5 x 2 ms = the bench's 10 ms
OMEGA = 10.0          # 1/s: the position correction's bandwidth (kp = kv x OMEGA)
N_SEC = 5
HOOK_R = 0.45         # gen_boom60.py: the hook block's radius
AXES = ("hoist", "luff", "tele", "slew")   # open-crank's CraneAxis order
HOLD_FACTOR = 1.5     # load.h, OC_EXTERNAL_HOLD_FACTOR


def _quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


class MjCrane:
    def __init__(self, path=MODEL, crane=None):
        self.b = crane if crane is not None else boom60.load()
        self.m = mujoco.MjModel.from_xml_path(path)
        self.d = mujoco.MjData(self.m)
        m = self.m
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.j = {n: jid(n) for n in ("slew", "luff", "swing", "hang", "drum")}
        self.tele = [jid(f"tele{k}") for k in range(1, N_SEC + 1)]
        self.qadr = {n: m.jnt_qposadr[i] for n, i in self.j.items()}
        self.vadr = {n: m.jnt_dofadr[i] for n, i in self.j.items()}
        self.tele_q = [m.jnt_qposadr[i] for i in self.tele]
        self.tele_v = [m.jnt_dofadr[i] for i in self.tele]
        self.act = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in AXES]
        # the joint each actuator drives: drum, luff, tele1, slew
        self.act_q = [self.qadr["drum"], self.qadr["luff"], self.tele_q[0], self.qadr["slew"]]
        self.act_v = [self.vadr["drum"], self.vadr["luff"], self.tele_v[0], self.vadr["slew"]]
        self.hook_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hook")
        self.parent_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"tele{N_SEC}")
        self.head_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "head")
        self.sec_ext = (self.b.boom_max_m - self.b.boom_min_m) / N_SEC
        self.kv = np.array([m.actuator_gainprm[a][0] for a in self.act])
        self.target = np.zeros(4)
        self.v = np.zeros(4)
        self.fmax = np.ones(4)
        self.braked = [False] * 4
        self.falls = 1.0
        self.hook_t = None
        self.pose = None
        self.steps = 0

    # ---- inputs --------------------------------------------------------------------------------------------
    def set_hook_t(self, hook_t):
        """The hook's mass with its load [t]: the hook body's mass, as a point (its inertia tiny)."""
        hook_t = max(hook_t, 0.05)
        if hook_t != self.hook_t:
            self.hook_t = hook_t
            self.m.body_mass[self.hook_body] = hook_t * 1000.0
            self.m.body_inertia[self.hook_body] = (hook_t * 1000.0 * 0.01,) * 3

    def set_falls(self, falls):
        falls = max(float(falls), 1.0)
        if falls != self.falls:
            self.falls = falls
            self.m.jnt_range[self.j["drum"]] = (self.b.hook_min_hang_m, self.b.rope_max_m / falls)

    def set_pose(self, rope_m, luff_deg, boom_m, slew_deg):
        """The crane at rest at a pose (open-crank's crane.pose.*): the hook hanging straight down from the head,
        or resting on the ground with the rope slack; each actuator holding what it carries."""
        b, m, d = self.b, self.m, self.d
        mujoco.mj_resetData(m, d)
        d.qpos[self.qadr["slew"]] = math.radians(slew_deg)
        lo, hi = math.radians(b.luff_min_deg), math.radians(b.luff_max_deg)
        d.qpos[self.qadr["luff"]] = min(max(math.radians(luff_deg), lo), hi)
        ext = min(max((boom_m - b.boom_min_m) / N_SEC, 0.0), self.sec_ext)
        for a in self.tele_q:
            d.qpos[a] = ext
        drum = min(max(rope_m / self.falls, b.hook_min_hang_m), b.rope_max_m / self.falls)
        d.qpos[self.qadr["drum"]] = drum
        d.qpos[self.qadr["swing"]:self.qadr["swing"] + 4] = (1, 0, 0, 0)
        mujoco.mj_kinematics(m, d)
        # the swing's frame world-aligned, so that hang points straight down
        d.qpos[self.qadr["swing"]:self.qadr["swing"] + 4] = _quat_conj(d.xquat[self.parent_body])
        head_z = d.site_xpos[self.head_site][2]
        d.qpos[self.qadr["hang"]] = min(drum, max(head_z - HOOK_R, 0.0))
        mujoco.mj_forward(m, d)
        # each actuator's target where it stands, offset by the force that holds the crane still
        hold = self._static_forces()
        for i in range(4):
            self.target[i] = d.qpos[self.act_q[i]] + hold[i] / (self.kv[i] * OMEGA)
        self.braked = [False] * 4
        self.pose = (rope_m, luff_deg, boom_m, slew_deg)

    def _static_forces(self):
        """The forces each actuator needs to hold the crane at rest (gravity, from MuJoCo's own bias forces):
        the drum the rope's tension, luff and tele the gravity of what they carry."""
        m, d = self.m, self.d
        rope_taut = d.qpos[self.qadr["hang"]] >= d.qpos[self.qadr["drum"]] - 1e-9
        mass = m.body_mass[self.hook_body]
        tension = mass * 9.81 if rope_taut else 0.0
        if not rope_taut:
            # the hook rests on the ground: the boom does not carry it (MuJoCo's bias counts every body below)
            m.body_mass[self.hook_body] = 1.0   # a kilogram, not 0: a massless body makes M singular
            mujoco.mj_forward(m, d)
        luff = d.qfrc_bias[self.vadr["luff"]]
        tele = sum(d.qfrc_bias[v] for v in self.tele_v)
        if not rope_taut:
            m.body_mass[self.hook_body] = mass
            mujoco.mj_forward(m, d)
        return (-tension, luff, tele, 0.0)

    # ---- one bench step -------------------------------------------------------------------------------------
    def step(self, speed, fmax):
        """Advance 10 ms. speed, fmax: per movement in open-crank's units (hoist single line, luff, boom, slew)."""
        falls = self.falls
        # to the actuators' joints
        self.v = np.array([-speed[0] / falls, speed[1], speed[2] / N_SEC, speed[3]])
        self.fmax = np.array([fmax[0] * falls, fmax[1], fmax[2] * N_SEC, fmax[3]])
        lo = [self.m.jnt_range[self.j["drum"]][0], math.radians(self.b.luff_min_deg), 0.0, -math.inf]
        hi = [self.m.jnt_range[self.j["drum"]][1], math.radians(self.b.luff_max_deg), self.sec_ext, math.inf]
        dt = self.m.opt.timestep
        d = self.d
        # a raising movement's direction at its joint (hoist, luff, tele; slew has no load to raise)
        raise_dir = [np.sign(self.v[i]) if (i < 3 and speed[i] > 0.0) else 0.0 for i in range(4)]
        for _ in range(SUBSTEPS):
            for i, a in enumerate(self.act):
                f, qd = d.actuator_force[a], d.qvel[self.act_v[i]]
                r = raise_dir[i]
                braked = r != 0.0 and r * f >= self.fmax[i] * (1.0 - 1e-6) and r * qd <= 0.0
                if braked:
                    # the brake valve: hold where it stands, up to HOLD_FACTOR times the limit
                    self.target[i] = d.qpos[self.act_q[i]] if not self.braked[i] else self.target[i]
                    self.m.actuator_forcerange[a] = (-HOLD_FACTOR * self.fmax[i], HOLD_FACTOR * self.fmax[i])
                    d.ctrl[a] = OMEGA * (self.target[i] - d.qpos[self.act_q[i]])
                else:
                    self.m.actuator_forcerange[a] = (-self.fmax[i], self.fmax[i])
                    self.target[i] = min(max(self.target[i] + self.v[i] * dt, lo[i]), hi[i])
                    d.ctrl[a] = self.v[i] + OMEGA * (self.target[i] - d.qpos[self.act_q[i]])
                self.braked[i] = braked
            mujoco.mj_step(self.m, d)
            for i, a in enumerate(self.act):
                if not self.braked[i] and abs(d.actuator_force[a]) >= self.fmax[i] * (1.0 - 1e-9):
                    self.target[i] = d.qpos[self.act_q[i]]   # at its limit: no wind-up
        self.steps += 1

    # ---- outputs --------------------------------------------------------------------------------------------
    def boom_m(self):
        return self.b.boom_min_m + sum(self.d.qpos[a] for a in self.tele_q)

    def hook_offset(self):
        """The hook's offset from the boom's head: along the boom's horizontal direction, across it (> 0 to
        the left), and the hook's height above the ground."""
        d = self.d
        delta = d.xpos[self.hook_body] - d.site_xpos[self.head_site]
        phi = d.qpos[self.qadr["slew"]]
        c, s = math.cos(phi), math.sin(phi)
        return c * delta[0] + s * delta[1], -s * delta[0] + c * delta[1], d.xpos[self.hook_body][2]

    def answer(self):
        """The 15 values open-crank's bench reads back (load.h, OC_EXTERNAL_TO_BENCH), in its order."""
        d, falls = self.d, self.falls
        f = [d.actuator_force[a] for a in self.act]
        dx, dy, z = self.hook_offset()
        return [
            d.qpos[self.qadr["drum"]] * falls,
            d.qpos[self.qadr["luff"]],
            self.boom_m(),
            d.qpos[self.qadr["slew"]],
            -d.qvel[self.vadr["drum"]] * falls,
            d.qvel[self.vadr["luff"]],
            sum(d.qvel[v] for v in self.tele_v),
            d.qvel[self.vadr["slew"]],
            -f[0] / falls,
            f[1],
            f[2] / N_SEC,
            f[3],
            dx, dy, z,
        ]


# The link's names, as open-crank's load.h declares them (OC_EXTERNAL_TO_PEER, OC_EXTERNAL_TO_BENCH).
TO_PEER = ["hoist.speed_m_s", "hoist.fmax_n", "luff.speed_rad_s", "luff.fmax_nm", "tele.speed_m_s",
           "tele.fmax_n", "slew.speed_rad_s", "slew.fmax_nm", "hook_t", "reeving",
           "pose.rope_m", "pose.luff_deg", "pose.boom_m", "pose.slew_deg"]
TO_BENCH = ["rope_m", "luff_rad", "boom_m", "slew_rad", "hoist.speed_m_s",
            "luff.speed_rad_s", "tele.speed_m_s", "slew.speed_rad_s", "hoist.force_n", "luff.torque_nm",
            "tele.force_n", "slew.torque_nm", "hook.dx_m", "hook.dy_m", "hook.z_m"]


def exchange(crane, k, values):
    """One step of the link: the bench's values in, the crane's out (the peer's step function)."""
    (hs, hf, ls, lf, ts, tf, ss, sf, hook_t, reeving, rope, luff, boom, slew) = values
    crane.set_falls(reeving)
    crane.set_hook_t(hook_t)
    pose = (rope, luff, boom, slew)
    if crane.pose != pose:
        crane.set_pose(*pose)
    crane.step((hs, ls, ts, ss), (hf, lf, tf, sf))
    return crane.answer()
