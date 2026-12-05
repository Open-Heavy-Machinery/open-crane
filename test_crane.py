#!/usr/bin/env python3
"""Headless checks for crane.xml + crane_core.py.

    python test_crane.py            # run all checks
    python test_crane.py --shots D  # also save PNG frames to directory D (needs EGL/OSMesa)
"""
import argparse
import math
import os
import sys
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from crane_core import Crane  # noqa: E402

ALLOWED_CONTACT_BODIES = {"world", "hook", "container"}
failures = []


def check(cond, msg):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        failures.append(msg)


def self_contacts(c):
    """Contacts where neither side is the ground, the hook or the load."""
    m, d = c.m, c.d
    bad = set()
    for i in range(d.ncon):
        b1 = m.body(m.geom_bodyid[d.contact[i].geom1]).name
        b2 = m.body(m.geom_bodyid[d.contact[i].geom2]).name
        if b1 not in ALLOWED_CONTACT_BODIES and b2 not in ALLOWED_CONTACT_BODIES:
            bad.add((b1, b2))
    return bad


def run_watch(c, seconds, watch):
    """Step and collect worst-case values and any self contact."""
    worst = {"util": 0.0, "tilt": 0.0}
    bad = set()
    t0 = c.d.time
    while c.d.time - t0 < seconds:
        c.step()
        l = c.lmi
        worst["util"] = max(worst["util"], l["util"])
        worst["tilt"] = max(worst["tilt"], l["tilt_deg"])
        bad |= self_contacts(c)
        if watch:
            watch()
    return worst, bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shots")
    args = ap.parse_args()
    m = mujoco.MjModel.from_xml_path(os.path.join(HERE, "crane.xml"))
    c = Crane(m)
    d = c.d
    shot = None
    if args.shots:
        os.environ.setdefault("MUJOCO_GL", "egl")
        from PIL import Image
        os.makedirs(args.shots, exist_ok=True)
        r = mujoco.Renderer(m, 720, 1280)

        def shot(name, lookat, dist, az, el):
            cam = mujoco.MjvCamera()
            cam.lookat[:] = lookat
            cam.distance, cam.azimuth, cam.elevation = dist, az, el
            r.update_scene(d, cam)
            Image.fromarray(r.render()).save(os.path.join(args.shots, name + ".png"))
    wall = time.time()

    print("1. transport keyframe at rest")
    c.reset("transport")
    w, bad = run_watch(c, 3.0, None)
    check(c.ok(), "finite and calm")
    check(c.lmi["mode"] == "wheels", f"standing on wheels ({c.lmi['mode']})")
    check(w["tilt"] < 0.5, f"level (max tilt {w['tilt']:.2f} deg)")
    check(not bad, f"no self contacts {sorted(bad)}")

    print("2. driving: accelerate, steer, brake")
    x0 = d.xpos[c.body["carrier"]].copy()
    c.cmd["brake"] = False
    c.cmd["speed"] = 6.0
    w, bad = run_watch(c, 8.0, None)
    v = c.lmi["speed_kmh"]
    check(v > 15, f"reaches speed ({v:.1f} km/h)")
    c.cmd["steer"] = 0.35
    yaw0 = math.atan2(d.xmat[c.body["carrier"]][3], d.xmat[c.body["carrier"]][0])
    w2, bad2 = run_watch(c, 6.0, None)
    yaw1 = math.atan2(d.xmat[c.body["carrier"]][3], d.xmat[c.body["carrier"]][0])
    check(yaw1 - yaw0 > 0.3, f"turns left with +steer (yaw change {math.degrees(yaw1 - yaw0):.0f} deg)")
    if shot:
        p = d.xpos[c.body["carrier"]]
        shot("drive_turn", p + [0, 0, 2], 30, 200, -20)
    c.cmd.update(speed=0.0, steer=0.0, brake=True)
    w3, bad3 = run_watch(c, 6.0, None)
    check(abs(c.lmi["speed_kmh"]) < 1.0, f"brakes to a stop ({c.lmi['speed_kmh']:.2f} km/h)")
    dist = np.linalg.norm(d.xpos[c.body["carrier"]][:2] - x0[:2])
    check(dist > 30, f"travelled {dist:.0f} m")
    check(max(w["tilt"], w2["tilt"], w3["tilt"]) < 6, f"no rollover (max tilt {max(w['tilt'], w2['tilt'], w3['tilt']):.1f} deg)")
    check(not (bad | bad2 | bad3), f"no self contacts while driving {sorted(bad | bad2 | bad3)}")

    print("3. outrigger set-up from transport")
    c.reset("transport")
    c.run_task(c.task_outriggers_deploy(), 120)
    c.set_ballast(100)
    c.run(2.0)
    l = c.compute_lmi()
    check(l["mode"] == "outriggers" and l["tyres_t"] < 0.1, f"on outriggers, tyres free ({l['tyres_t']:.2f} t)")
    check(l["tilt_deg"] < 0.2, f"levelled ({l['tilt_deg']:.3f} deg)")

    print("4. boom up, full slew with 100 t ballast")
    c.reset("work")
    c.run_task(c.task_goto(None, luff_deg=65, tele=4.0, settle=False), 120)
    check(abs(c.lmi["luff_deg"] - 65) < 1.0, f"luff {c.lmi['luff_deg']:.1f} deg")
    check(abs(c.lmi["boom_len"] - 38.8) < 0.3, f"boom length {c.lmi['boom_len']:.1f} m")
    c.cmd["slew"] = 1.0
    w, bad = run_watch(c, 2 * math.pi / 0.15 + 3, None)
    c.cmd["slew"] = 0.0
    check(c.ok(), "finite and calm after slewing")
    check(w["util"] < 0.9, f"stable through 360 deg (max utilisation {w['util']:.2f})")
    check(not bad, f"no self contacts {sorted(bad)}")
    if shot:
        shot("boom_up", [0, 0, 18], 75, 140, -12)

    print("5. LMI cut-off: lift the container, then try to boom down")
    c.reset("work")
    c.run_task(c.task_goto(None, luff_deg=78, tele=9.2, settle=False), 200)
    cont = c.body["container"]
    top = d.xpos[cont][2] + 1.3
    c.run_task(c.task_goto(d.xpos[cont][:2].copy(), hook_z=top + 3.2), 300)
    ok, why = c.attach()
    check(ok, f"slings attached ({why})")
    c.run_task(c.task_goto(None, hook_z=50.0, settle=False), 200)
    check(c.lmi["load_t"] > 10, f"container hanging high ({c.lmi['load_t']:.1f} t on the hook, hook at {c.lmi['hook_h']:.0f} m)")
    c.cmd["luff"] = -1.0
    w, bad = run_watch(c, 120.0, None)
    l = c.compute_lmi()
    cz = d.xpos[cont][2]
    check(cz > 10, f"load still airborne, so the boom was stopped by the LMI (load at {cz:.0f} m)")
    check(w["util"] < 1.0 and w["tilt"] < 0.3 and l["mode"] == "outriggers",
          f"never tipped (max utilisation {w['util']:.2f}, max tilt {w['tilt']:.2f} deg)")
    check(l["luff_deg"] > 35, f"boom held at {l['luff_deg']:.1f} deg, radius {l['radius']:.1f} m")
    check(not bad, f"no self contacts {sorted(bad)}")
    c.cmd["luff"] = 0.0
    if shot:
        shot("lmi_limit", [10, -5, 15], 75, 120, -10)

    print("6. demo: pick the container and land it on the target")
    c.reset("work")
    t0 = d.time
    c.start(c.task_demo(), "demo")
    snaps = {"attached": False, "lifted": False}
    worst = 0.0
    bad = set()
    while c.task is not None and d.time - t0 < 400:
        c.step()
        worst = max(worst, c.lmi["util"])
        bad |= self_contacts(c)
        if shot and c.attached and not snaps["attached"]:
            snaps["attached"] = True
            shot("demo_attach", d.xpos[c.body["container"]] + [0, 0, 4], 28, 200, -20)
        if shot and c.attached and not snaps["lifted"] and d.xpos[c.body["container"]][2] > 8:
            snaps["lifted"] = True
            shot("demo_lifted", [4, 0, 12], 60, 160, -15)
    cpos = d.xpos[c.body["container"]]
    err = np.linalg.norm(cpos[:2] - np.array([6.0, 15.0]))
    check(c.task is None, f"demo finished in {d.time - t0:.0f} s of sim time")
    check(err < 2.0, f"container on target (error {err:.2f} m)")
    check(abs(cpos[2] - 1.3) < 0.1, f"container resting on the ground (z {cpos[2]:.2f})")
    check(worst < 0.92, f"stable during the lift (max utilisation {worst:.2f})")
    check(not bad, f"no self contacts {sorted(bad)}")
    if shot:
        shot("demo_done", [4, 6, 4], 45, 200, -25)

    print(f"\nsim done in {time.time() - wall:.1f} s wall")
    if failures:
        print(f"{len(failures)} FAILED")
        sys.exit(1)
    print("ALL OK")


if __name__ == "__main__":
    main()
