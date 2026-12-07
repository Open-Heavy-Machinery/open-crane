#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate boom60.xml: open-crank's crane boom60 in MuJoCo, with the look of
this repository's crane (open-crane v0.2, phase b).

The shape is boom60's, read from its profile (ohm/vendor/boom60.yml, pinned):
the boom's pivot 3.0 m high and 1.0 m behind the slewing axis, the boom 12.7
to 60 m, luffing 1.2 to 82 degrees, the boom 25 t with its centre of gravity
at 0.4 of its length at every length, the superstructure's inertia about the
slewing axis, the slewing ring's and the sections' friction. The machine
controller's load moment limiter is calibrated for that crane (open-crank's
MC_CRANE), so the MuJoCo crane matches it by construction.

The look is gen_crane.py's: its materials and textures (read from crane.xml),
its carrier and its superstructure (from its own functions, imported, with the
wheels' and outriggers' joints taken out: the carrier is fixed to the ground
in v0.2), and its oval boom sections. gen_crane.py and crane.xml are read,
never changed.

The mechanics, for the peer (ohm_cosim.py):
  slew   hinge about z, the superstructure's inertia, friction as boom60's
  luff   hinge at the pivot, the boom's base section (8.33 t)
  tele1..tele5  five nested sections sliding along the boom, each 3.33 t, kept
         equal by equality constraints, so the boom's length is 12.7 m plus
         five times tele1 and its centre of gravity stays at 0.4 of it
  swing  a ball joint at the boom's head, on its axis (where open-crank's
         limiter puts the hook's weight); hang, a slide down from it: the hook
         is a pendulum, so it sways
  drum   the winch, a slide of its own; the rope is a fixed tendon hang - drum
         limited to at most 0: the hook hangs no lower than the drum has paid
         out, and a hook on the ground leaves the rope slack
Each of hoist (on the drum), luff, tele (on tele1) and slew has a velocity
actuator; the peer sets its force limit each step and its control each substep.

Run:  python gen_boom60.py          -> writes boom60.xml
      python gen_boom60.py --check  -> exit 1 if boom60.xml is not what it would write
"""
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gen_crane as dc  # noqa: E402  (David's generator: its look, read only)
from ohm import boom60  # noqa: E402

OUT = os.path.join(HERE, "boom60.xml")
CRANE_XML = os.path.join(HERE, "crane.xml")

N_SEC = 5                 # telescopic sections (BAL 1.02 §2.10, as boom60.yml's note)
SEC_FRAC_BASE = 1.0 / 3.0  # the base section's share of the boom's mass: the rest moves, 1/3 of it per section
HOOK_R = 0.45             # the hook block's radius: it rests on the ground at this height
TIMESTEP = 0.002


def f(*v):
    return dc.f(*v)


def look_from_crane_xml():
    """The <visual>, the textures and materials, and the default classes of crane.xml, as text."""
    xml = open(CRANE_XML).read()
    visual = re.search(r"  <visual>.*?</visual>\n", xml, re.S).group(0)
    asset_lines = [ln for ln in re.search(r"<asset>(.*?)</asset>", xml, re.S).group(1).splitlines()
                   if ln.strip().startswith(("<texture", "<material"))]
    default = re.search(r"  <default>.*?\n  </default>\n", xml, re.S).group(0)
    return visual, "\n".join(asset_lines), default


def static(xml):
    """gen_crane.py's carrier parts with their joints taken out: fixed to the carrier."""
    return re.sub(r"\s*<(?:free)?joint\b[^>]*/>", "", xml)


def build(b):
    """The model's XML for the crane b (ohm.boom60.Boom60)."""
    visual, materials, default = look_from_crane_xml()
    dc.meshes.clear()
    car, wheels, outr = dc.carrier_xml()
    sup = dc.superstructure_xml()

    carrier_z = dc.CARRIER_Z + 0.06            # gen_crane.py's carrier origin above the ground
    turntable_z = carrier_z + dc.SLEW_Z        # the superstructure's frame: on the slewing axis, at the turntable
    pivot = (b.pivot_offset_m, 0.0, b.pivot_height_m - turntable_z)
    L0 = b.boom_min_m
    sec_ext = (b.boom_max_m - b.boom_min_m) / N_SEC
    boom_kg = b.boom_mass_t * 1000.0
    base_kg = boom_kg * SEC_FRAC_BASE
    sec_kg = (boom_kg - base_kg) / N_SEC
    # Every section's centre of gravity at cg_frac of the retracted boom, in its own frame: section k moves
    # k x tele1, so the boom's centre of gravity is cg_frac x (L0 + N_SEC x tele1) when the moving sections
    # weigh boom x cg_frac x N_SEC / sum(1..N_SEC)... which the masses above give for N_SEC = 5 and a
    # base of one third (checked by tests/test_cosim.py, and asserted here).
    moving = sum(sec_kg * k / N_SEC for k in range(1, N_SEC + 1))
    assert abs(moving - b.boom_cg_frac * boom_kg) < 1e-6, "the sections' masses do not keep the CG at cg_frac"
    cg = b.boom_cg_frac * L0

    def rod_inertia(m, length, half_w=0.5):
        return f(m * half_w * half_w / 2, m * length * length / 12, m * length * length / 12)

    # The boom's look: gen_crane.py's oval profile, one size smaller per section.
    meshes = []
    p0 = dc.PROF0
    base_mesh = dc.boom_mesh("b60_base", p0[0], p0[1], p0[2], -0.8, L0, taper=0.97)
    secs = []
    for k in range(1, N_SEC + 1):
        w, a, d = (p0[0] - k * dc.PROF_STEP, p0[1] - k * dc.PROF_STEP, p0[2] - k * dc.PROF_STEP)
        x0 = 1.0 + 0.2 * k
        secs.append((dc.boom_mesh(f"b60_sec{k}", w, a, d, x0, L0 - 0.15 * k, taper=0.97), w, a, d))

    head = (
        f'<site name="head" pos="{f(L0, 0, 0)}" size="0.08"/>'
        f'<geom class="vis" type="cylinder" pos="{f(L0 + 0.15, 0, -0.1)}" euler="1.5708 0 0" size="0.45 0.3" material="dark"/>'
        f'<geom class="vis" type="box" pos="{f(L0 - 0.2, 0, -0.1)}" size="0.5 0.36 0.5" material="yellow_dk"/>'
    )
    hook = (
        f'<body name="swing" pos="{f(L0, 0, 0)}">'
        f'<joint name="swing" type="ball" damping="100"/>'
        f'<inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>'
        f'<body name="hook">'
        f'<joint name="hang" type="slide" axis="0 0 -1" range="0 300"/>'
        f'<inertial pos="0 0 0" mass="1000" diaginertia="1 1 1"/>'
        f'<geom name="hook" type="sphere" size="{HOOK_R}" contype="2" conaffinity="1" group="0" material="hook" '
        f'friction="0.8 0.02 0.001" condim="3"/>'
        f'<geom class="vis" type="box" pos="0 0 0.25" size="0.42 0.22 0.35" material="yellow"/>'
        f'<geom class="vis" type="capsule" fromto="0 0 -0.3 0 0 -0.8" size="0.09" material="hook"/>'
        f'<site name="hook_top" pos="0 0 0.6" size="0.05"/>'
        f'<site name="hook_point" pos="0 0 0" size="0.06"/>'
        f'</body></body>'
    )
    inner = head + hook
    for k in range(N_SEC, 0, -1):
        mesh, w, a, d = secs[k - 1]
        inner = (
            f'<body name="tele{k}">'
            f'<joint name="tele{k}" type="slide" axis="1 0 0" range="0 {sec_ext:.6g}"'
            + (f' frictionloss="{b.tele_friction_kn * 1000.0:.6g}"' if k == 1 else "") + '/>'
            f'<inertial pos="{f(cg, 0, 0)}" mass="{sec_kg:.6g}" diaginertia="{rod_inertia(sec_kg, L0)}"/>'
            f'<geom class="vis" type="mesh" mesh="{mesh}" material="{"yellow" if k % 2 else "yellow_b"}"/>'
            + inner + '</body>'
        )
    boom = (
        f'<body name="boom_base" pos="{f(*pivot)}">'
        f'<joint name="luff" type="hinge" axis="0 -1 0" range="{math.radians(b.luff_min_deg):.9g} '
        f'{math.radians(b.luff_max_deg):.9g}"/>'
        f'<inertial pos="{f(cg, 0, 0)}" mass="{base_kg:.6g}" diaginertia="{rod_inertia(base_kg, L0)}"/>'
        f'<geom class="vis" type="mesh" mesh="{base_mesh}" material="yellow"/>'
        f'<geom class="vis" type="cylinder" pos="0 0 0" euler="1.5708 0 0" size="0.35 0.75" material="steel"/>'
        + inner + '</body>'
    )

    eq = "".join(f'<joint joint1="tele{k}" joint2="tele1" polycoef="0 1 0 0 0" solref="0.005 1"/>'
                 for k in range(2, N_SEC + 1))
    actuators = (
        '<velocity name="hoist" joint="drum" kv="1e6" forcelimited="true" forcerange="-1 1"/>'
        '<velocity name="luff" joint="luff" kv="5e7" forcelimited="true" forcerange="-1 1"/>'
        '<velocity name="tele" joint="tele1" kv="5e6" forcelimited="true" forcerange="-1 1"/>'
        '<velocity name="slew" joint="slew" kv="1e7" forcelimited="true" forcerange="-1 1"/>'
    )
    mesh_xml = "\n    ".join(dc.meshes)
    return f'''<!-- GENERATED by gen_boom60.py from ohm/vendor/boom60.yml: edit the generator, not this file. -->
<mujoco model="boom60">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{TIMESTEP}" integrator="implicitfast" solver="Newton" iterations="50" ls_iterations="20"/>
  <size memory="16M"/>
  <statistic extent="40" center="0 0 8"/>

{visual}
  <asset>
{materials}
    {mesh_xml}
  </asset>

{default}
  <worldbody>
    <light name="sun" pos="30 25 90" dir="-0.3 -0.25 -0.92" directional="true" castshadow="true" diffuse="0.75 0.73 0.68" specular="0.3 0.3 0.3"/>
    <light name="fill" pos="-30 -30 50" dir="0.4 0.4 -0.8" directional="true" castshadow="false" diffuse="0.18 0.2 0.25"/>
    <geom name="ground" type="plane" size="0 0 0.1" material="ground" contype="1" conaffinity="1" group="0" friction="1.0 0.02 0.001"/>
    <camera name="overview" pos="38 -36 26" xyaxes="0.69 0.72 0 -0.33 0.31 0.89" fovy="45"/>

    <body name="carrier" pos="{f(-dc.SLEW_X, 0, carrier_z)}">
      {static(car)}
      {static(wheels)}
      {static(outr)}
    </body>

    <body name="superstructure" pos="{f(0, 0, turntable_z)}">
      <inertial pos="0 0 0.6" mass="16000" diaginertia="{f(1e5, 1e5, b.base_inertia_kgm2)}"/>
      <joint name="slew" type="hinge" axis="0 0 1" frictionloss="{b.slew_friction_knm * 1000.0:.6g}"/>
      <geom class="vis" type="cylinder" pos="0 0 -0.12" size="1.3 0.12" material="steel"/>
      {sup}
      {boom}
    </body>

    <body name="drum" pos="0 0 -20">
      <joint name="drum" type="slide" axis="1 0 0" range="{b.hook_min_hang_m:.6g} {b.rope_max_m:.6g}"/>
      <inertial pos="0 0 0" mass="500" diaginertia="1 1 1"/>
    </body>
  </worldbody>

  <tendon>
    <fixed name="rope" limited="true" range="-1000 0" solreflimit="0.005 1">
      <joint joint="hang" coef="1"/>
      <joint joint="drum" coef="-1"/>
    </fixed>
    <spatial name="rope_look" width="0.1" material="rope"><site site="head"/><site site="hook_top"/></spatial>
  </tendon>

  <equality>
    {eq}
  </equality>

  <actuator>
    {actuators}
  </actuator>
</mujoco>
'''


def main(argv):
    b = boom60.load()
    xml = build(b)
    if "--check" in argv:
        current = open(OUT).read() if os.path.exists(OUT) else ""
        if current != xml:
            sys.exit("gen_boom60: boom60.xml is not what gen_boom60.py writes; run it")
        print("gen_boom60: boom60.xml is current")
        return
    with open(OUT, "w") as fh:
        fh.write(xml)
    import mujoco
    m = mujoco.MjModel.from_xml_path(OUT)
    print(f"gen_boom60: wrote {OUT}: nq {m.nq}, nv {m.nv}, nu {m.nu}, bodies {m.nbody}")


if __name__ == "__main__":
    main(sys.argv[1:])
