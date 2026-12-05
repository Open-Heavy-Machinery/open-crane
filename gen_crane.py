#!/usr/bin/env python3
"""Generate crane.xml: a 6-axle all-terrain mobile crane in the class of the
Liebherr LTM 1400-6.1.

Published figures used (liebherr.com, LTM 1400-6.1 product page and the
2024-06-13 press release):
  * telescopic boom 14.8 m retracted, 70.0 m fully extended
  * 140 t total ballast (100 t basic + 40 t additional)
  * 6 axles, 12 t axle load, 17.8 m overall length, tyres 525/80 R25
Everything else (masses, axle spacing, outrigger spread, cylinder geometry,
hydraulic gains) is an engineering estimate chosen to look and behave right.

Run:  python gen_crane.py            -> writes crane.xml (with keyframes)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "crane.xml")

# ----------------------------------------------------------------------------
# Parameters (SI units, carrier frame: x forward, y left, z up)
# ----------------------------------------------------------------------------
CARRIER_Z = 1.20          # carrier body origin height above ground
TYRE_R, TYRE_HW = 0.74, 0.26   # 525/80 R25: D ~ 1.48 m, width ~ 0.53 m
TRACK_Y = 1.12            # tyre centre y
AXLES_X = [6.40, 4.75, 3.10, -1.40, -3.05, -4.70]
STEER_PIVOT_X = -2.20     # centre of all-wheel steering
DRIVEN_AXLES = [2, 3, 4, 5]   # 12x8
STEER_MAX = 0.60
SUSP_K, SUSP_C = 1.2e6, 6.0e4
OUTRIG_X = {"F": 1.50, "R": -6.70}
BEAM_LEN, BEAM_EXT = 3.6, 3.45
JACK_EXT = 1.15
SLEW_X = -2.60            # slewing ring centre in carrier frame
SLEW_Z = 0.65             # turntable top in carrier frame (1.85 m above ground)
BOOM_PIVOT = (-1.8, 0.0, 1.70)  # in superstructure frame
LUFF_MAX = math.radians(83)
BASE_LEN_BEHIND = 0.8     # base section reaches 0.8 m behind the pivot
BASE_TIP = 13.0           # base section tip (boom frame)
SEC_LEN = 12.0
N_SEC = 6
SEC_EXT = (70.0 - 14.8) / N_SEC   # 9.2 m per section
# section profiles: half width, height above axis, depth below axis
PROF0 = (0.58, 0.55, 0.80)
PROF_STEP = 0.06
LUFF_ATTACH = 7.5         # luff cylinder eye along the base section
LUFF_BARREL_PIVOT = (0.8, 0.0, 0.35)
BALLAST_SLAB_T = 20.0     # 7 x 20 t = 140 t
BALLAST_N = 7
BALLAST_DEFAULT_T = 40.0  # compiled default; crane_core changes it at runtime
BALLAST_BOX = (-5.6, -3.4, 1.5)   # x0, x1, half width y
BALLAST_SLAB_H = BALLAST_SLAB_T * 1000 / 7850 / ((BALLAST_BOX[1] - BALLAST_BOX[0]) * 2 * BALLAST_BOX[2])
HOOK_MASS = 3500.0
CONTAINER = dict(pos=(14.0, -9.0), size=(3.03, 1.22, 1.295), mass=12000.0)
TARGET = (6.0, 15.0)

# collision bits: 1 = ground, 2 = vehicle hull
# ground: contype 1 conaffinity 1
# wheels / pads: contype 0 conaffinity 1  -> touch ground (and hook/load) only
# hull: contype 0 conaffinity 3            -> touched by ground and hook/load
# hook / load: contype 3 conaffinity 1     -> touch everything above


def f(*v):
    return " ".join(f"{x:.6g}" for x in v)


def box_inertia(m, hx, hy, hz):
    return (m / 3 * (hy * hy + hz * hz), m / 3 * (hx * hx + hz * hz), m / 3 * (hx * hx + hy * hy))


def inertial(m, pos=(0, 0, 0), half=(0.5, 0.5, 0.5)):
    return f'<inertial pos="{f(*pos)}" mass="{m:.6g}" diaginertia="{f(*box_inertia(m, *half))}"/>'


def boxg(x0, x1, y0, y1, z0, z1, mat, cls="vis", extra=""):
    return (f'<geom class="{cls}" type="box" pos="{f((x0+x1)/2, (y0+y1)/2, (z0+z1)/2)}" '
            f'size="{f(abs(x1-x0)/2, abs(y1-y0)/2, abs(z1-z0)/2)}" material="{mat}" {extra}/>')


meshes = []


def hull_mesh(name, pts):
    meshes.append(f'<mesh name="{name}" vertex="{" ".join(f(*p) for p in pts)}"/>')
    return name


def oval_profile(w, a, b, n=10):
    c = 0.18 * w
    pts = [(-w + c, a), (w - c, a), (w, a - c), (w, 0.0)]
    for k in range(1, n):
        th = math.pi * k / n
        pts.append((w * math.cos(th), -b * math.sin(th)))
    pts += [(-w, 0.0), (-w, a - c)]
    return pts


def boom_mesh(name, w, a, b, x0, x1, taper=1.0):
    pts = []
    for (y, z) in oval_profile(w, a, b):
        pts.append((x0, y, z))
    for (y, z) in oval_profile(w, a * taper, b * taper):
        pts.append((x1, y, z))
    return hull_mesh(name, pts)


def cab_mesh(name, x0, x1, y0, y1, z0, z1, slope=0.45, roof=0.12):
    return hull_mesh(name, [
        (x0, y0, z0), (x1, y0, z0), (x0, y1, z0), (x1, y1, z0),
        (x1, y0, z0 + 0.55 * (z1 - z0)), (x1, y1, z0 + 0.55 * (z1 - z0)),
        (x1 - slope, y0, z1), (x1 - slope, y1, z1), (x0 + roof, y0, z1), (x0 + roof, y1, z1),
        (x0, y0, z1 - roof), (x0, y1, z1 - roof)])


def glass_quad(name, p0, p1, p2, p3, n, t=0.02):
    n = np.asarray(n, float) / np.linalg.norm(n)
    pts = []
    for p in (p0, p1, p2, p3):
        p = np.asarray(p, float)
        pts.append(p + n * t)
        pts.append(p + n * 2 * t)
    return hull_mesh(name, pts)


# ----------------------------------------------------------------------------
# Carrier
# ----------------------------------------------------------------------------
def wheel_xml(i, side):
    s = 1 if side == "L" else -1
    x = AXLES_X[i]
    tag = f"{i+1}{side}"
    zc = TYRE_R - CARRIER_Z + 0.05
    lug = "".join(
        f'<geom class="vis" type="cylinder" size="0.035 0.02" pos="{f(0.3*math.cos(k*math.pi/5), s*(TYRE_HW+0.015), 0.3*math.sin(k*math.pi/5))}" zaxis="0 1 0" material="steel"/>'
        for k in range(10))
    return f'''
      <body name="susp_{tag}" pos="{f(x, s*TRACK_Y, zc)}">
        {inertial(350, half=(0.2, 0.2, 0.2))}
        <joint name="susp_{tag}" type="slide" axis="0 0 1" range="-0.15 0.15" stiffness="{SUSP_K:g}" damping="{SUSP_C:g}" armature="50"/>
        <geom class="vis" type="cylinder" size="0.11 0.25" pos="0 {f(-s*0.25)} 0" zaxis="0 1 0" material="dark"/>
        <body name="steer_{tag}">
          {inertial(120, half=(0.15, 0.15, 0.15))}
          <joint name="steer_{tag}" type="hinge" axis="0 0 1" range="{f(-STEER_MAX, STEER_MAX)}" damping="2000" armature="80"/>
          <body name="wheel_{tag}">
            <inertial pos="0 0 0" mass="900" diaginertia="150 230 150"/>
            <joint name="roll_{tag}" type="hinge" axis="0 1 0" damping="40"/>
            <geom name="tyre_{tag}" class="tyre" type="cylinder" size="{f(TYRE_R, TYRE_HW)}" zaxis="0 1 0"/>
            <geom class="vis" type="cylinder" size="{f(TYRE_R*0.985, TYRE_HW*0.8)}" zaxis="0 1 0" material="rubber_side"/>
            <geom class="vis" type="cylinder" size="0.44 {f(TYRE_HW+0.008)}" zaxis="0 1 0" material="rim"/>
            <geom class="vis" type="cylinder" size="0.2 {f(TYRE_HW+0.03)}" zaxis="0 1 0" material="steel"/>
            {lug}
          </body>
        </body>
      </body>'''


def outrigger_xml(pos, side):
    s = 1 if side == "L" else -1
    tag = pos + side
    x = OUTRIG_X[pos] + (0.24 if side == "L" else -0.24)
    y_out = s * 1.38
    z = -0.18
    beam_geom = (f'<geom class="vis" type="box" pos="0 {f(-s*BEAM_LEN/2)} 0" size="0.2 {f(BEAM_LEN/2)} 0.22" material="yellow"/>')
    stripes = "".join(
        f'<geom class="vis" type="box" pos="{f(0, s*0.012, -0.18 + k*0.09)}" size="0.205 0.012 0.045" material="{"red" if k%2==0 else "white"}"/>'
        for k in range(5))
    return f'''
      <body name="beam_{tag}" pos="{f(x, y_out, z)}">
        {inertial(1300, pos=(0, -s*BEAM_LEN/2, 0), half=(0.2, BEAM_LEN/2, 0.22))}
        <joint name="beam_{tag}" type="slide" axis="0 {s} 0" range="0 {BEAM_EXT}" damping="2e4" armature="2000"/>
        {beam_geom}
        {stripes}
        <geom class="vis" type="cylinder" pos="0 {f(-s*0.3)} 0.3" size="0.24 0.5" material="yellow"/>
        <body name="jack_{tag}" pos="0 {f(-s*0.3)} 0.3">
          {inertial(600, pos=(0, 0, -0.5), half=(0.3, 0.3, 0.5))}
          <joint name="jack_{tag}" type="slide" axis="0 0 -1" range="0 {JACK_EXT}" damping="5e4" armature="2e4"/>
          <geom class="vis" type="cylinder" pos="0 0 -0.12" size="0.16 0.5" material="chrome"/>
          <geom class="vis" type="sphere" pos="0 0 -0.62" size="0.18" material="dark"/>
          <geom name="pad_{tag}" class="pad" type="cylinder" pos="0 0 -0.68" size="0.45 0.06"/>
          <site name="pad_{tag}" pos="0 0 -0.74" size="0.46 0.46 0.08" type="box" rgba="0 0 0 0"/>
        </body>
      </body>'''


def carrier_xml():
    w = []
    # chassis main frame and deck
    w.append(boxg(-7.7, 7.7, -0.55, 0.55, -0.35, 0.35, "yellow"))
    w.append(boxg(-7.85, 7.6, -1.45, 1.45, 0.33, 0.45, "dark"))   # deck plate
    # fenders over the axle groups
    for (x0, x1) in ((AXLES_X[2] - 0.95, AXLES_X[0] + 0.95), (AXLES_X[5] - 0.95, AXLES_X[3] + 0.95)):
        for s in (1, -1):
            w.append(boxg(x0, x1, s * 0.6, s * 1.5, 0.30, 0.58, "yellow"))
            w.append(boxg(x0, x1, s * 1.47, s * 1.51, -0.05, 0.30, "yellow"))
    # side storage boxes between the groups
    for s in (1, -1):
        w.append(boxg(-0.5, 0.9, s * 0.6, s * 1.45, -0.45, 0.30, "yellow"))
        w.append(boxg(2.1, 2.2, s * 0.6, s * 1.45, -0.45, 0.30, "dark"))
        w.append(boxg(-7.85, -5.7, s * 0.6, s * 1.45, -0.25, 0.33, "yellow"))
    # axles
    for x in AXLES_X:
        w.append(f'<geom class="vis" type="capsule" fromto="{f(x, -0.95, TYRE_R-CARRIER_Z+0.05, x, 0.95, TYRE_R-CARRIER_Z+0.05)}" size="0.13" material="dark"/>')
    # outrigger boxes
    for x in OUTRIG_X.values():
        w.append(boxg(x - 0.55, x + 0.55, -1.40, 1.40, -0.45, 0.10, "yellow_dk"))
    # front bumper, lights
    w.append(boxg(7.6, 7.95, -1.45, 1.45, -0.75, -0.15, "dark"))
    for s in (1, -1):
        w.append(boxg(7.95, 7.98, s * 1.05, s * 1.35, -0.45, -0.3, "lamp_white"))
        w.append(boxg(-7.88, -7.85, s * 1.05, s * 1.35, -0.2, -0.05, "lamp_red"))
        w.append(boxg(-7.89, -7.86, s * 0.75, s * 1.0, -0.2, -0.05, "lamp_amber"))
    # rear bumper with warning stripes
    for k in range(8):
        y0 = -1.45 + k * 2.9 / 8
        w.append(boxg(-7.95, -7.85, y0, y0 + 2.9 / 8, -0.55, -0.3, "red" if k % 2 == 0 else "white"))
    # driver cab: front left
    cab = cab_mesh("drv_cab", 0, 1.6, -0.43, 0.43, 0, 2.05, slope=0.40)
    w.append(f'<geom class="vis" type="mesh" mesh="{cab}" pos="6.3 1.05 0.05" material="yellow"/>')
    gq = glass_quad("drv_ws", (7.9, 0.66, 1.25), (7.9, 1.44, 1.25), (7.5, 1.44, 2.08), (7.5, 0.66, 2.08), (2.05 - 1.15, 0, 0.4))
    w.append(f'<geom class="vis" type="mesh" mesh="{gq}" material="glass"/>')
    w.append(boxg(6.5, 7.6, 1.48, 1.50, 1.05, 1.9, "glass"))
    w.append(boxg(6.5, 7.6, 0.60, 0.62, 1.05, 1.9, "glass"))
    w.append(boxg(7.55, 7.6, 1.48, 1.85, 1.45, 1.75, "dark"))         # mirror arm
    w.append(boxg(7.5, 7.62, 1.85, 1.92, 1.1, 1.7, "dark"))           # mirror
    w.append(f'<geom class="vis" type="cylinder" pos="6.9 1.05 2.18" size="0.09 0.06" material="beacon"/>')
    # boom rest and right-hand front box under the boom
    w.append(boxg(6.3, 7.6, -1.40, -0.62, 0.45, 1.15, "yellow"))
    w.append(boxg(5.2, 5.6, -0.6, 0.6, 0.45, 1.5, "yellow_dk"))
    w.append(boxg(5.1, 5.7, -0.62, 0.62, 1.45, 1.53, "rubber"))
    # exhaust
    w.append(f'<geom class="vis" type="cylinder" pos="5.9 -1.25 1.6" size="0.09 0.5" material="steel"/>')
    # slewing ring base
    w.append(f'<geom class="vis" type="cylinder" pos="{f(SLEW_X, 0, SLEW_Z-0.12)}" size="1.38 0.12" material="dark"/>')
    w.append(boxg(SLEW_X - 1.6, SLEW_X + 1.6, -1.3, 1.3, 0.45, SLEW_Z - 0.22, "yellow"))
    # collision hulls (invisible group 3)
    w.append(boxg(-7.9, 7.9, -1.4, 1.4, -0.45, 0.55, "hull", cls="hull"))
    w.append(boxg(6.3, 7.9, 0.6, 1.5, 0.45, 2.1, "hull", cls="hull"))
    wheels = "".join(wheel_xml(i, s) for i in range(6) for s in "LR")
    outr = "".join(outrigger_xml(p, s) for p in "FR" for s in "LR")
    return "\n      ".join(w), wheels, outr


# ----------------------------------------------------------------------------
# Superstructure and boom
# ----------------------------------------------------------------------------
def prof(k):
    w, a, b = PROF0
    return (w - k * PROF_STEP, a - k * PROF_STEP, b - k * PROF_STEP)


def luff_cylinder_geometry():
    px, _, pz = BOOM_PIVOT
    bx, _, bz = LUFF_BARREL_PIVOT
    b0 = PROF0[2]

    def attach(th):
        # boom frame point (LUFF_ATTACH, 0, -b0) rotated by luff angle about -y
        x = LUFF_ATTACH * math.cos(th) + b0 * math.sin(th)
        z = LUFF_ATTACH * math.sin(th) - b0 * math.cos(th)
        return px + x, pz + z

    ax0, az0 = attach(0.0)
    d0 = math.hypot(ax0 - bx, az0 - bz)
    ax1, az1 = attach(LUFF_MAX)
    d1 = math.hypot(ax1 - bx, az1 - bz)
    ang = math.atan2(az0 - bz, ax0 - bx)
    return d0, d1, ang


def boom_xml():
    px, py, pz = BOOM_PIVOT
    d0, d1, ang = luff_cylinder_geometry()
    stroke = d1 - d0
    barrel_len = d0 - 0.35
    rod_len = stroke + 0.7
    assert rod_len < barrel_len + 0.2, (d0, d1)
    w0, a0, b0 = PROF0
    base_mesh = boom_mesh("boom_0", w0, a0, b0, -BASE_LEN_BEHIND, BASE_TIP)

    # nested telescopic sections
    secs = []
    for k in range(1, N_SEC + 1):
        w, a, b = prof(k)
        mesh = boom_mesh(f"boom_{k}", w, a, b, 0.0, SEC_LEN)
        m = 3600 - (k - 1) * 450
        pos_x = (BASE_TIP + 0.2 - SEC_LEN) if k == 1 else 0.2
        extra = ""
        if k == N_SEC:
            hx = SEC_LEN
            extra = f'''
            <geom class="vis" type="box" pos="{f(hx+0.25, 0, -0.05)}" size="0.45 {f(w+0.02)} {f(max(a, b)*0.9)}" material="yellow"/>
            <geom class="vis" type="cylinder" pos="{f(hx+0.35, 0, -b-0.05)}" size="0.55 {f(w-0.04)}" zaxis="0 1 0" material="steel"/>
            <geom class="vis" type="cylinder" pos="{f(hx+0.35, 0, -b-0.05)}" size="0.2 {f(w+0.06)}" zaxis="0 1 0" material="dark"/>
            <geom class="vis" type="cylinder" pos="{f(hx-0.1, 0, a+0.12)}" size="0.3 0.12" zaxis="0 1 0" material="steel"/>
            <geom class="vis" type="box" pos="{f(hx+0.5, 0, a+0.05)}" size="0.08 0.08 0.08" material="beacon"/>
            <site name="boom_tip" pos="{f(hx+0.35, 0, -b-0.6)}" size="0.08"/>
            <site name="rope_head" pos="{f(hx-0.1, 0, a+0.42)}" size="0.04"/>
            <site name="head_fall_0" pos="{f(hx+0.0, 0.16, -b-0.55)}" size="0.03"/>
            <site name="head_fall_1" pos="{f(hx+0.7, 0.16, -b-0.55)}" size="0.03"/>
            <site name="head_fall_2" pos="{f(hx+0.0, -0.16, -b-0.55)}" size="0.03"/>
            <site name="head_fall_3" pos="{f(hx+0.7, -0.16, -b-0.55)}" size="0.03"/>
            <geom class="hull" type="box" pos="{f(hx+0.3, 0, -0.1)}" size="{f(0.6, w+0.05, max(a,b)+0.1)}"/>
            <camera name="boom_cam" pos="{f(hx+0.6, 0, -b-0.4)}" xyaxes="0 -1 0 1 0 0" fovy="70"/>'''
        secs.append((k, mesh, m, pos_x, w, a, b, extra))

    inner = ""
    for (k, mesh, m, pos_x, w, a, b, extra) in reversed(secs):
        mat = "yellow" if k % 2 else "yellow_b"
        inner = f'''
          <body name="boom_sec{k}" pos="{f(pos_x, 0, 0)}">
            {inertial(m, pos=(SEC_LEN/2, 0, 0), half=(SEC_LEN/2, w, (a+b)/2))}
            <joint name="tele{k}" type="slide" axis="1 0 0" range="0 {SEC_EXT:.4g}" damping="2e4" armature="1500"/>
            <geom class="vis" type="mesh" mesh="{mesh}" material="{mat}"/>
            <geom class="hull" type="box" pos="{f(SEC_LEN/2, 0, (a-b)/2)}" size="{f(SEC_LEN/2, w, (a+b)/2)}"/>{extra}{inner}
          </body>'''

    stripes = "".join(
        f'<geom class="vis" type="box" pos="{f(-BASE_LEN_BEHIND - 0.01, -w0 + (k + 0.5) * 2 * w0 / 6, 0)}" size="0.012 {f(w0/6)} 0.35" material="{"red" if k%2==0 else "white"}"/>'
        for k in range(6))
    base = f'''
        <body name="boom_base" pos="{f(px, py, pz)}">
          {inertial(7500, pos=(5.5, 0, -0.1), half=(7.0, w0, (a0+b0)/2))}
          <joint name="luff" type="hinge" axis="0 -1 0" range="{f(-0.02, LUFF_MAX)}" damping="2e6" armature="1e6"/>
          <geom class="vis" type="mesh" mesh="{base_mesh}" material="yellow"/>
          <geom class="vis" type="cylinder" pos="0 0 0" size="0.35 {f(w0+0.18)}" zaxis="0 1 0" material="steel"/>
          <geom class="vis" type="box" pos="{f(LUFF_ATTACH, 0, -b0-0.05)}" size="0.35 0.32 0.12" material="yellow_dk"/>
          <geom class="vis" type="cylinder" pos="{f(1.0, 0, a0+0.12)}" size="0.22 0.1" zaxis="0 1 0" material="steel"/>
          <site name="rope_foot" pos="{f(1.0, 0, a0+0.34)}" size="0.04"/>
          {stripes}
          <geom class="hull" type="box" pos="{f((BASE_TIP-BASE_LEN_BEHIND)/2, 0, (a0-b0)/2)}" size="{f((BASE_TIP+BASE_LEN_BEHIND)/2, w0, (a0+b0)/2)}"/>{inner}
        </body>'''

    bpx, bpy, bpz = LUFF_BARREL_PIVOT
    cyl = f'''
        <body name="luff_barrel" pos="{f(bpx, bpy, bpz)}" euler="0 {f(-ang)} 0">
          {inertial(300, pos=(barrel_len/2, 0, 0), half=(barrel_len/2, 0.3, 0.3))}
          <joint name="luff_barrel" type="hinge" axis="0 1 0" damping="500"/>
          <geom class="vis" type="cylinder" fromto="0 0 0 {f(barrel_len)} 0 0" size="0.30" material="yellow_dk"/>
          <geom class="vis" type="cylinder" fromto="{f(barrel_len-0.15)} 0 0 {f(barrel_len)} 0 0" size="0.33" material="dark"/>
          <geom class="vis" type="cylinder" pos="0 0 0" size="0.22 0.36" zaxis="0 1 0" material="steel"/>
          <body name="luff_rod">
            {inertial(150, pos=(d0 - rod_len/2, 0, 0), half=(rod_len/2, 0.2, 0.2))}
            <joint name="luff_rod" type="slide" axis="1 0 0" damping="500"/>
            <geom class="vis" type="cylinder" fromto="{f(d0-rod_len)} 0 0 {f(d0)} 0 0" size="0.2" material="chrome"/>
            <geom class="vis" type="cylinder" pos="{f(d0)} 0 0" size="0.2 0.3" zaxis="0 1 0" material="steel"/>
          </body>
        </body>'''
    return base, cyl, d0


def superstructure_xml():
    w = []
    w.append(f'<geom class="vis" type="cylinder" pos="0 0 -0.12" size="1.3 0.12" material="steel"/>')
    w.append(boxg(-3.3, 2.3, -1.0, 1.0, 0.0, 0.7, "yellow"))
    w.append(boxg(-3.3, 2.3, -1.55, 1.55, 0.0, 0.18, "dark"))   # walkway
    # boom pivot side plates
    for s in (1, -1):
        w.append(hull_mesh_geom(f"plate_{'L' if s > 0 else 'R'}", [
            (-2.8, s * 0.70, 0.6), (1.2, s * 0.70, 0.6), (-1.0, s * 0.70, 2.3), (-2.6, s * 0.70, 2.3),
            (-2.8, s * 0.80, 0.6), (1.2, s * 0.80, 0.6), (-1.0, s * 0.80, 2.3), (-2.6, s * 0.80, 2.3)], "yellow"))
    # operator cab, left
    w.append(f'<geom class="vis" type="mesh" mesh="{cab_mesh("op_cab", 0, 1.9, -0.38, 0.38, 0, 1.9, slope=0.55)}" pos="0.55 1.18 0.55" material="yellow"/>')
    gq = glass_quad("op_ws", (2.45, 0.84, 1.6), (2.45, 1.52, 1.6), (1.9, 1.52, 2.45), (1.9, 0.84, 2.45), (0.85, 0, 0.55))
    w.append(f'<geom class="vis" type="mesh" mesh="{gq}" material="glass"/>')
    w.append(boxg(0.8, 2.2, 1.56, 1.575, 0.9, 2.1, "glass"))
    w.append(f'<geom class="vis" type="cylinder" pos="1.2 1.18 2.5" size="0.08 0.05" material="beacon"/>')
    # engine / hydraulic housing, right
    w.append(boxg(-3.1, 0.8, -1.55, -0.85, 0.18, 1.55, "yellow"))
    for k in range(6):
        w.append(boxg(-2.6 + k * 0.4, -2.35 + k * 0.4, -1.56, -1.55, 0.6, 1.3, "dark"))
    # hoist winch
    w.append(f'<geom class="vis" type="cylinder" pos="-3.0 0 1.35" size="0.45 0.55" zaxis="0 1 0" material="dark"/>')
    w.append(f'<geom class="vis" type="cylinder" pos="-3.0 0 1.35" size="0.38 0.5" zaxis="0 1 0" material="rope"/>')
    w.append(boxg(-3.5, -2.5, 0.6, 0.66, 0.6, 1.9, "yellow_dk"))
    w.append(boxg(-3.5, -2.5, -0.66, -0.6, 0.6, 1.9, "yellow_dk"))
    w.append('<site name="winch" pos="-3.0 0 1.8" size="0.04"/>')
    # ballast tray
    x0, x1, hy = BALLAST_BOX
    w.append(boxg(x0, x1 + 0.1, -hy, hy, 0.0, 0.25, "dark"))
    for k in range(BALLAST_N):
        z0 = 0.25 + k * BALLAST_SLAB_H
        hid = '' if k < BALLAST_DEFAULT_T / BALLAST_SLAB_T else ' rgba="0 0 0 0"'
        w.append(boxg(x0, x1, -hy, hy, z0 + 0.01, z0 + BALLAST_SLAB_H - 0.01, "ballast", extra=f'name="ballast_{k}"{hid}'))
        for j in range(7):
            yy = -hy + (j + 0.5) * 2 * hy / 7
            w.append(boxg(x0 - 0.012, x0, yy - hy / 7, yy + hy / 7, z0 + 0.06, z0 + BALLAST_SLAB_H - 0.06,
                          "red" if (j + k) % 2 == 0 else "white", extra=f'name="ballast_{k}_s{j}"{hid}'))
    w.append(boxg(-3.3, 2.3, -1.0, 1.0, 0.0, 0.7, "hull", cls="hull"))
    w.append(f'<camera name="operator" pos="1.6 1.18 2.1" xyaxes="0 -1 0 0.25 0 1" fovy="75"/>')
    return "\n        ".join(w)


def ballast_inertial(tonnes):
    n = max(tonnes / BALLAST_SLAB_T, 0.05)
    hz = n * BALLAST_SLAB_H / 2
    return inertial(max(tonnes, 0.05) * 1000, pos=(0, 0, hz), half=((BALLAST_BOX[1]-BALLAST_BOX[0])/2, BALLAST_BOX[2], hz))


def hull_mesh_geom(name, pts, mat):
    hull_mesh(name, pts)
    return f'<geom class="vis" type="mesh" mesh="{name}" material="{mat}"/>'


# ----------------------------------------------------------------------------
# Hook block, load, scenery
# ----------------------------------------------------------------------------
def hook_xml(pos):
    hook_arc = []
    r, cz = 0.32, -1.55
    prev = None
    for k in range(10):
        th = math.radians(-20 + k * 30)
        p = (r * math.sin(th), 0, cz - r * math.cos(th))
        if prev:
            hook_arc.append(f'<geom class="vis" type="capsule" fromto="{f(*prev, *p)}" size="0.075" material="hook"/>')
        prev = p
    falls = "".join(f'<site name="hook_fall_{i}" pos="{f(x, y, 0.55)}" size="0.03"/>'
                    for i, (x, y) in enumerate(((-0.35, 0.16), (0.35, 0.16), (-0.35, -0.16), (0.35, -0.16))))
    return f'''
    <body name="hook" pos="{f(*pos)}">
      <freejoint name="hook"/>
      <inertial pos="0 0 -0.3" mass="{HOOK_MASS:g}" diaginertia="900 900 300"/>
      <geom name="hook_block" class="payload" type="box" pos="0 0 0.1" size="0.32 0.5 0.55" material="yellow"/>
      <geom class="vis" type="box" pos="0 0.51 0.1" size="0.34 0.02 0.5" material="red"/>
      <geom class="vis" type="box" pos="0 -0.51 0.1" size="0.34 0.02 0.5" material="red"/>
      <geom class="vis" type="cylinder" pos="0 0 0.25" size="0.42 0.36" zaxis="0 1 0" material="steel"/>
      <geom class="vis" type="cylinder" pos="0 0 -0.62" size="0.14 0.14" material="steel"/>
      <geom class="vis" type="capsule" fromto="0 0 -0.6 0 0 -1.2" size="0.09" material="hook"/>
      <geom name="hook_bowl" class="payload" type="capsule" fromto="0 0 -0.6 0 0 -1.75" size="0.14" group="3" rgba="0 0 0 0"/>
      {"".join(hook_arc)}
      <geom class="vis" type="box" pos="0.12 0 -1.15" size="0.12 0.02 0.04" euler="0 0.6 0" material="dark"/>
      <site name="hook_top" pos="0 0 0.65" size="0.05"/>
      <site name="hook_point" pos="0 0 -1.78" size="0.06" rgba="1 0.3 0.1 0.6"/>
      {falls}
    </body>'''


def container_xml():
    (x, y), (hx, hy, hz), m = CONTAINER["pos"], CONTAINER["size"], CONTAINER["mass"]
    ribs = "".join(
        f'<geom class="vis" type="box" pos="{f(-hx + 0.25 + k * (2*hx-0.5)/14, s*(hy+0.01), 0)}" size="0.05 0.012 {f(hz-0.1)}" material="cont_dk"/>'
        for k in range(15) for s in (1, -1))
    corners = []
    sites = []
    i = 0
    for sx in (1, -1):
        for sy in (1, -1):
            for sz in (1, -1):
                corners.append(f'<geom class="vis" type="box" pos="{f(sx*(hx-0.09), sy*(hy-0.06), sz*(hz-0.06))}" size="0.1 0.08 0.07" material="cont_dk"/>')
            sites.append(f'<site name="lift_{i}" pos="{f(sx*(hx-0.1), sy*(hy-0.08), hz+0.02)}" size="0.06"/>')
            i += 1
    return f'''
    <body name="container" pos="{f(x, y, hz + 0.02)}" euler="0 0 0.35">
      <freejoint name="container"/>
      {inertial(m, half=(hx, hy, hz))}
      <geom name="container" class="payload" type="box" size="{f(hx, hy, hz)}" material="container"/>
      {ribs}
      {"".join(corners)}
      {"".join(sites)}
    </body>'''


def scenery_xml():
    w = []
    tx, ty = TARGET
    w.append(f'<geom class="decal" type="box" pos="{f(tx, ty, 0.005)}" size="3.6 1.8 0.005" material="target"/>')
    w.append(f'<geom class="decal" type="box" pos="{f(tx, ty, 0.006)}" size="3.3 1.5 0.005" material="ground"/>')
    # concrete barriers
    for k in range(6):
        w.append(f'<geom class="static" type="box" pos="{f(-12 + k*2.1, -16, 0.45)}" size="1.0 0.3 0.45" material="concrete"/>')
    # stacked containers in the yard
    cols = ["container_r", "container_g", "container"]
    for k in range(3):
        w.append(f'<geom class="static" type="box" pos="{f(30, -22 + k*2.6, 1.3)}" size="3.03 1.22 1.295" material="{cols[k]}"/>')
    w.append(f'<geom class="static" type="box" pos="30 -19.4 3.9" size="3.03 1.22 1.295" material="container_g"/>')
    # steel beams on dunnage
    for k in range(4):
        w.append(f'<geom class="static" type="box" pos="{f(18, 10 + k*0.6, 0.35)}" size="5 0.2 0.25" material="steel_paint"/>')
    # light poles
    for (x, y) in ((-20, 20), (30, 20), (-20, -25)):
        w.append(f'<geom class="static" type="cylinder" pos="{f(x, y, 6)}" size="0.15 6" material="steel"/>')
        w.append(f'<geom class="static" type="box" pos="{f(x, y, 12.1)}" size="0.6 0.3 0.12" material="lamp_white"/>')
    return "\n    ".join(w)


# ----------------------------------------------------------------------------
# Assemble
# ----------------------------------------------------------------------------
def build_xml(keyframes=""):
    meshes.clear()
    car, wheels, outr = carrier_xml()
    sup = superstructure_xml()
    boom, cyl, d0 = boom_xml()
    hook = hook_xml((SLEW_X + BOOM_PIVOT[0] + 14.15, 0, CARRIER_Z + SLEW_Z + BOOM_PIVOT[2] - 0.8 - 0.6 - 2.3))
    cont = container_xml()
    scen = scenery_xml()

    roll = [f"roll_{i+1}{s}" for i in range(6) for s in "LR"]
    driven = [f"roll_{i+1}{s}" for i in DRIVEN_AXLES for s in "LR"]
    steer_eq = []
    for i in range(6):
        c = (AXLES_X[i] - STEER_PIVOT_X) / (AXLES_X[0] - STEER_PIVOT_X)
        for s in "LR":
            if i == 0 and s == "L":
                continue
            steer_eq.append(f'<joint joint1="steer_{i+1}{s}" joint2="steer_1L" polycoef="0 {c:.4f} 0 0 0" solref="0.01 1"/>')
    tele_eq = [f'<joint joint1="tele{k}" joint2="tele1" polycoef="0 1 0 0 0" solref="0.01 1"/>' for k in range(2, N_SEC + 1)]
    sl = [f'<spatial name="sling_{i}" limited="true" range="0 1000" width="0.035" rgba="0.9 0.35 0.1 0"><site site="hook_point"/><site site="lift_{i}"/></spatial>' for i in range(4)]
    falls = [f'<spatial name="fall_{i}" width="0.022" material="rope"><site site="head_fall_{i}"/><site site="hook_fall_{i}"/></spatial>' for i in range(4)]

    def hyd(name, target, ttype, kp, kv, vmax, lo, hi, frc=None):
        fr = f' forcelimited="true" forcerange="{f(*frc)}"' if frc else ""
        return (f'<general name="{name}" {ttype}="{target}" dyntype="integrator" gaintype="fixed" biastype="affine" '
                f'gainprm="{kp:g}" biasprm="0 {-kp:g} {-kv:g}" ctrllimited="true" ctrlrange="{f(-vmax, vmax)}" '
                f'actlimited="true" actrange="{f(lo, hi)}" actearly="true"{fr}/>')

    acts = [
        f'<velocity name="drive" tendon="drive" kv="6e5" ctrlrange="-30 30" forcelimited="true" forcerange="-4e5 4e5"/>',
        f'<position name="steer" joint="steer_1L" kp="1.5e6" kv="3e4" ctrlrange="{f(-STEER_MAX, STEER_MAX)}" forcelimited="true" forcerange="-2e5 2e5"/>',
    ]
    for t in ("FL", "FR", "RL", "RR"):
        acts.append(hyd(f"beam_{t}", f"beam_{t}", "joint", 3e6, 1e5, 0.4, 0, BEAM_EXT))
    for t in ("FL", "FR", "RL", "RR"):
        acts.append(hyd(f"jack_{t}", f"jack_{t}", "joint", 3e8, 3e6, 0.08, 0, JACK_EXT, frc=(-3e6, 3e6)))
    acts += [
        hyd("slew", "slew", "joint", 1.5e9, 1.5e8, 0.15, -1e3, 1e3, frc=(-3e7, 3e7)),
        hyd("luff", "luff", "joint", 6e9, 6e8, 0.02, -0.02, LUFF_MAX, frc=(-1.5e8, 1.5e8)),
        hyd("telescope", "tele1", "joint", 6e7, 2e6, 0.18, 0, SEC_EXT, frc=(-3e6, 3e6)),
        hyd("hoist", "hoist", "tendon", 4e6, 1.5e5, 1.6, 2.2, 140, frc=(-3e6, 0)),
    ]
    sensors = [
        '<actuatorfrc name="rope_force" actuator="hoist"/>',
        '<tendonpos name="rope_length" tendon="hoist"/>',
        '<jointpos name="slew_angle" joint="slew"/>',
        '<jointpos name="luff_angle" joint="luff"/>',
        '<jointpos name="tele_ext" joint="tele1"/>',
        '<framepos name="hook_pos" objtype="site" objname="hook_point"/>',
        '<framepos name="tip_pos" objtype="site" objname="boom_tip"/>',
        '<framequat name="carrier_quat" objtype="body" objname="carrier"/>',
        '<framepos name="carrier_pos" objtype="body" objname="carrier"/>',
        '<velocimeter name="carrier_vel" site="carrier_imu"/>',
    ] + [f'<touch name="pad_{t}" site="pad_{t}"/>' for t in ("FL", "FR", "RL", "RR")]

    return f'''<!-- GENERATED by gen_crane.py: edit the generator, not this file. -->
<mujoco model="ltm1400_class_mobile_crane">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" solver="Newton" iterations="60" ls_iterations="20" cone="elliptic" impratio="2">
    <flag multiccd="enable"/>
  </option>
  <size memory="64M"/>
  <statistic extent="40" center="0 0 6"/>

  <visual>
    <global offwidth="1920" offheight="1080" fovy="45" azimuth="135" elevation="-22"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.32 0.32 0.34" diffuse="0.35 0.35 0.35" specular="0.1 0.1 0.1"/>
    <map znear="0.002" zfar="25" haze="0.3" shadowclip="1.3" shadowscale="0.6" stiffness="300"/>
    <rgba haze="0.78 0.85 0.93 1" fog="0.78 0.85 0.93 1"/>
    <scale framelength="1" framewidth="0.05"/>
  </visual>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.42 0.62 0.86" rgb2="0.94 0.95 0.97" width="512" height="3072"/>
    <texture name="ground" type="2d" builtin="checker" rgb1="0.47 0.47 0.45" rgb2="0.42 0.42 0.41" width="512" height="512"/>
    <texture name="target" type="2d" builtin="checker" rgb1="0.95 0.75 0.05" rgb2="0.08 0.08 0.08" width="64" height="64"/>
    <material name="ground" texture="ground" texuniform="true" texrepeat="0.2 0.2" reflectance="0.0" specular="0.05"/>
    <material name="target" texture="target" texrepeat="6 3" specular="0.1"/>
    <material name="yellow" rgba="0.97 0.74 0.04 1" specular="0.6" shininess="0.6" reflectance="0.04"/>
    <material name="yellow_b" rgba="0.94 0.70 0.03 1" specular="0.6" shininess="0.6" reflectance="0.04"/>
    <material name="yellow_dk" rgba="0.80 0.58 0.03 1" specular="0.4" shininess="0.4"/>
    <material name="dark" rgba="0.16 0.17 0.18 1" specular="0.3" shininess="0.3"/>
    <material name="rubber" rgba="0.05 0.05 0.05 1" specular="0.1" shininess="0.1"/>
    <material name="rubber_side" rgba="0.09 0.09 0.09 1" specular="0.15" shininess="0.2"/>
    <material name="rim" rgba="0.72 0.72 0.70 1" specular="0.7" shininess="0.6"/>
    <material name="steel" rgba="0.55 0.57 0.60 1" specular="0.8" shininess="0.8" reflectance="0.1"/>
    <material name="steel_paint" rgba="0.36 0.20 0.14 1" specular="0.2"/>
    <material name="chrome" rgba="0.86 0.88 0.90 1" specular="1" shininess="1" reflectance="0.3"/>
    <material name="glass" rgba="0.12 0.20 0.27 0.75" specular="1" shininess="1" reflectance="0.25"/>
    <material name="rope" rgba="0.13 0.13 0.13 1" specular="0.4"/>
    <material name="hook" rgba="0.2 0.2 0.22 1" specular="0.6"/>
    <material name="red" rgba="0.82 0.08 0.06 1" specular="0.3"/>
    <material name="white" rgba="0.95 0.95 0.95 1" specular="0.3"/>
    <material name="ballast" rgba="0.30 0.31 0.33 1" specular="0.3"/>
    <material name="lamp_white" rgba="1 1 0.92 1" emission="0.9"/>
    <material name="lamp_red" rgba="0.9 0.05 0.05 1" emission="0.6"/>
    <material name="lamp_amber" rgba="1 0.55 0 1" emission="0.6"/>
    <material name="beacon" rgba="1 0.5 0.0 1" emission="0.8"/>
    <material name="concrete" rgba="0.62 0.62 0.60 1" specular="0.05"/>
    <material name="container" rgba="0.08 0.30 0.55 1" specular="0.3"/>
    <material name="container_r" rgba="0.62 0.14 0.10 1" specular="0.3"/>
    <material name="container_g" rgba="0.12 0.42 0.24 1" specular="0.3"/>
    <material name="cont_dk" rgba="0.06 0.18 0.34 1" specular="0.3"/>
    <material name="hull" rgba="0.2 0.8 1 0.25"/>
    {chr(10).join("    " + m for m in meshes)}
  </asset>

  <default>
    <geom contype="0" conaffinity="0" group="1"/>
    <default class="vis"><geom contype="0" conaffinity="0" group="1" density="0"/></default>
    <default class="decal"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="hull"><geom contype="0" conaffinity="3" group="3" density="0" material="hull" friction="0.5"/></default>
    <default class="tyre"><geom contype="0" conaffinity="1" group="0" density="0" material="rubber" friction="1.0 0.02 0.001" condim="3" solref="0.01 1" priority="1"/></default>
    <default class="pad"><geom contype="0" conaffinity="1" group="0" density="0" material="steel" friction="1.0 0.02 0.001" condim="3"/></default>
    <default class="payload"><geom contype="3" conaffinity="1" group="0" density="0" friction="0.8 0.02 0.001" condim="4"/></default>
    <default class="static"><geom contype="1" conaffinity="1" group="0"/></default>
  </default>

  <worldbody>
    <light name="sun" pos="30 25 90" dir="-0.3 -0.25 -0.92" directional="true" castshadow="true" diffuse="0.75 0.73 0.68" specular="0.3 0.3 0.3"/>
    <light name="fill" pos="-30 -30 50" dir="0.4 0.4 -0.8" directional="true" castshadow="false" diffuse="0.18 0.2 0.25"/>
    <geom name="ground" type="plane" size="0 0 0.1" material="ground" contype="1" conaffinity="1" group="0" friction="1.0 0.02 0.001"/>
    <camera name="overview" pos="38 -36 26" xyaxes="0.69 0.72 0 -0.33 0.31 0.89" fovy="45"/>
    {scen}

    <body name="carrier" pos="0 0 {CARRIER_Z + 0.06:.4g}">
      <freejoint name="carrier"/>
      <inertial pos="0.6 0 0.05" mass="17000" diaginertia="{f(*box_inertia(17000, 7.8, 1.3, 0.6))}"/>
      <site name="carrier_imu" pos="0 0 0" size="0.05"/>
      <camera name="chase" mode="trackcom" pos="-26 -18 14" xyaxes="0.57 -0.82 0 0.3 0.21 0.93" fovy="50"/>
      <camera name="driver" pos="7.4 1.05 1.75" xyaxes="0 -1 0 0.15 0 1" fovy="80"/>
      {car}
      {wheels}
      {outr}

      <body name="superstructure" pos="{f(SLEW_X, 0, SLEW_Z)}">
        {inertial(16000, pos=(-0.9, -0.1, 0.6), half=(2.8, 1.3, 0.8))}
        <joint name="slew" type="hinge" axis="0 0 1" damping="5e6" armature="5e5"/>
        {sup}
        <body name="ballast" pos="{f((BALLAST_BOX[0]+BALLAST_BOX[1])/2, 0, 0.25)}">
          {ballast_inertial(BALLAST_DEFAULT_T)}
        </body>
        {cyl}
        {boom}
      </body>
    </body>
    {hook}
    {cont}
  </worldbody>

  <tendon>
    <spatial name="hoist" width="0.03" rgba="0.1 0.1 0.1 0"><site site="boom_tip"/><site site="hook_top"/></spatial>
    <spatial name="rope_lead" width="0.025" material="rope"><site site="winch"/><site site="rope_foot"/><site site="rope_head"/></spatial>
    {chr(10).join("    " + x for x in falls)}
    {chr(10).join("    " + x for x in sl)}
    <fixed name="drive">{"".join(f'<joint joint="{j}" coef="{1/len(driven):.5f}"/>' for j in driven)}</fixed>
  </tendon>

  <equality>
    <connect name="luff_cylinder" body1="luff_rod" body2="boom_base" anchor="{d0:.5f} 0 0" solref="0.01 1"/>
    {chr(10).join("    " + x for x in steer_eq)}
    {chr(10).join("    " + x for x in tele_eq)}
  </equality>

  <actuator>
    {chr(10).join("    " + a for a in acts)}
  </actuator>

  <sensor>
    {chr(10).join("    " + s for s in sensors)}
  </sensor>
{keyframes}
</mujoco>
'''


# ----------------------------------------------------------------------------
# Settle into keyframes
# ----------------------------------------------------------------------------
def make_keyframes(xml):
    import mujoco
    sys.path.insert(0, HERE)
    from crane_core import Crane

    m = mujoco.MjModel.from_xml_string(xml)
    crane = Crane(m)
    d = crane.d
    crane.reset(None)
    crane.set_ballast(0)
    crane.run(1.0)
    crane.run_task(crane.task_goto(None, luff_deg=12, settle=False), 30)
    crane.place_hook_under_tip(2.4)
    crane.run(5.0)
    assert crane.ok(), "transport settle failed"
    kf_transport = crane.snapshot()

    crane.auto_setup(deploy=True, max_time=90)
    crane.set_ballast(100)          # ballast goes on after the crane is on its outriggers
    crane.run(1.0)
    crane.run_task(crane.task_level(5.0), 10)
    crane.run(2.0)
    assert crane.ok(), "work settle failed"
    kf_work = crane.snapshot()

    def kf(name, s):
        return (f'    <key name="{name}" time="0" qpos="{f(*s["qpos"])}" act="{f(*s["act"])}" '
                f'ctrl="{f(*np.zeros(m.nu))}"/>')
    return "  <keyframe>\n" + kf("transport", kf_transport) + "\n" + kf("work", kf_work) + "\n  </keyframe>"


if __name__ == "__main__":
    xml = build_xml()
    with open(OUT, "w") as fh:   # first pass so crane_core can be used even without keyframes
        fh.write(xml)
    keys = make_keyframes(xml)
    with open(OUT, "w") as fh:
        fh.write(build_xml(keys))
    print("wrote", OUT)
