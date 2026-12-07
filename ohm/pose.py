# SPDX-License-Identifier: Apache-2.0
"""Pose open-crane's model from open-crank's crane (`boom60`), kinematics only.

The puppet never steps the physics (no mj_step): it writes joint positions and
calls mj_forward, so what is drawn is what open-crank computed. open-crane's
own control layer (crane_core: LMI, ramps, sway assist) does not run here; the
load moment limiter shown is open-crank's, read from OC_CRANE_VALVES.

The mapping (open-crane ROADMAP v0.1, the maintainer's decision of 2026-12-07):
- slew phi (deg, anticlockwise seen from above) -> joint `slew` (rad), same sign;
- luff theta (deg above the horizontal)          -> joint `luff` (rad), clipped
  to the joint's range;
- boom length L (m) -> each of `tele1`..`tele6` = (L - 14.8) / 6, clipped to
  [0, 9.2]: open-crane's boom is 14.8 m retracted and 70 m out, boom60's
  12.7 to 60 m, so a boom shorter than 14.8 m is drawn at 14.8 m and flagged;
- the hook hangs rope / reeving below the boom tip, clipped to the hoist's
  range (2.2 to 140 m); the bus does not carry the reeving, so it is a
  parameter (`--reeving`, default 1).
The luffing cylinder, a `connect` equality in the model, is closed here by
geometry, since mj_forward does not move joints to meet an equality.
"""
import math
import os
from dataclasses import dataclass

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(HERE, "crane.xml")

BOOM_RETRACTED_M = 14.8
TELE_SECTIONS = 6
TELE_MAX_M = 9.2
HANG_MIN_M = 2.2
HANG_MAX_M = 140.0


@dataclass(frozen=True)
class Target:
    """What is to be drawn, in boom60's terms; None where not known."""
    slew_deg: float
    luff_deg: float
    boom_m: float
    rope_m: float
    reeving: int = 1


@dataclass(frozen=True)
class Posed:
    """What was drawn, read back from the model, with the clip flags."""
    slew_deg: float
    luff_deg: float
    boom_m: float
    hang_m: float
    luff_clipped: bool
    boom_clipped: bool
    hang_clipped: bool


def _clip(x, lo, hi):
    y = min(max(x, lo), hi)
    return y, y != x


class Puppet:
    def __init__(self, model=None, key="work"):
        self.m = model if model is not None else mujoco.MjModel.from_xml_path(MODEL)
        self.d = mujoco.MjData(self.m)
        m = self.m
        kid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, key)
        if kid < 0:
            raise ValueError(f"no keyframe '{key}' in the model")
        mujoco.mj_resetDataKeyframe(m, self.d, kid)
        j = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        q = lambda n: int(m.jnt_qposadr[j(n)])
        self.q_slew, self.q_luff = q("slew"), q("luff")
        self.q_tele = [q(f"tele{i}") for i in range(1, TELE_SECTIONS + 1)]
        self.q_barrel, self.q_rod = q("luff_barrel"), q("luff_rod")
        self.luff_range = tuple(m.jnt_range[j("luff")])
        hook_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hook")
        self.q_hook = int(m.jnt_qposadr[m.body_jntadr[hook_body]])
        self.site_tip = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "boom_tip")
        self.site_hook_top = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "hook_top")
        self.tendon_hoist = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, "hoist")
        # The luffing cylinder: the rod's end (anchor, in the rod's frame) meets
        # a fixed point of the boom's base, found at the keyframe's pose.
        eq = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "luff_cylinder")
        self.b_rod, self.b_base = int(m.eq_obj1id[eq]), int(m.eq_obj2id[eq])
        self.b_barrel = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "luff_barrel")
        self.anchor_rod = np.array(m.eq_data[eq][:3])
        mujoco.mj_kinematics(m, self.d)
        p = self._world(self.b_rod, self.anchor_rod)
        self.anchor_base = self.d.xmat[self.b_base].reshape(3, 3).T @ (p - self.d.xpos[self.b_base])
        mujoco.mj_forward(m, self.d)

    def _world(self, body, local):
        return self.d.xpos[body] + self.d.xmat[body].reshape(3, 3) @ local

    def cylinder_error_m(self):
        """How far the rod's end is from its point on the boom (should be ~0)."""
        return float(np.linalg.norm(self._world(self.b_rod, self.anchor_rod)
                                    - self._world(self.b_base, self.anchor_base)))

    def _close_cylinder(self):
        """Turn the barrel to point at the boom's anchor and extend the rod to it."""
        m, d = self.m, self.d
        for _ in range(3):   # the barrel's hinge and the rod are solved exactly; repeat for safety
            mujoco.mj_kinematics(m, d)
            target = self._world(self.b_base, self.anchor_base)
            R = d.xmat[self.b_barrel].reshape(3, 3)
            v = R.T @ (target - d.xpos[self.b_barrel])     # in the barrel's current frame
            # hinge about the barrel's +y: a positive angle turns +x towards -z
            d.qpos[self.q_barrel] += -math.atan2(v[2], v[0])
            d.qpos[self.q_rod] = math.hypot(v[0], v[2]) - self.anchor_rod[0]

    def pose(self, t: Target) -> Posed:
        m, d = self.m, self.d
        d.qpos[self.q_slew] = math.radians(t.slew_deg)
        luff, luff_clip = _clip(math.radians(t.luff_deg), *self.luff_range)
        d.qpos[self.q_luff] = luff
        tele, boom_clip = _clip((t.boom_m - BOOM_RETRACTED_M) / TELE_SECTIONS, 0.0, TELE_MAX_M)
        for a in self.q_tele:
            d.qpos[a] = tele
        self._close_cylinder()
        hang, hang_clip = _clip(t.rope_m / max(int(t.reeving), 1), HANG_MIN_M, HANG_MAX_M)
        mujoco.mj_kinematics(m, d)
        tip = d.site_xpos[self.site_tip].copy()
        top_off = m.site_pos[self.site_hook_top]
        d.qpos[self.q_hook:self.q_hook + 3] = tip - np.array([0.0, 0.0, hang]) - top_off
        d.qpos[self.q_hook + 3:self.q_hook + 7] = (1.0, 0.0, 0.0, 0.0)
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        return Posed(
            slew_deg=math.degrees(d.qpos[self.q_slew]),
            luff_deg=math.degrees(d.qpos[self.q_luff]),
            boom_m=BOOM_RETRACTED_M + TELE_SECTIONS * float(d.qpos[self.q_tele[0]]),
            hang_m=float(d.ten_length[self.tendon_hoist]),
            luff_clipped=luff_clip, boom_clipped=boom_clip, hang_clipped=hang_clip,
        )
