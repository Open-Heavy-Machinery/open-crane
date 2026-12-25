#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""open-crane's view of open-crank's crane: the puppet (v0.1, phase a) and the
MuJoCo crane's own state (v0.2, phase b).

The puppet, crane.xml, is posed from open-crank's crane joints, live from the
bus or from a trace. With --state, boom60.xml is posed from the qpos that
ohm_cosim.py, the peer of open-crank's crane_mj, publishes each step. Either
way it only listens: it sends nothing and runs no physics.

  ohm_view.py --can vcan0                      live, from a SocketCAN interface
  ohm_view.py --trace movements_light.csv      replay an open-crank trace at 1x
  ohm_view.py --trace t.csv --headless --log poses.csv [--frames DIR]
  ohm_view.py --can vcan0 --headless --duration 40 --log poses.csv
  ohm_view.py --state udp                      live, the peer's state on localhost (udp:PORT for another port)
  ohm_view.py --state run.ohms --headless --log poses.csv   replay ohm_cosim.py --record's file

The window prints its summary, frames per second included, when it ends: at --duration, Esc, closed,
or stopped by Ctrl+C or SIGTERM (a free run), for tools/measure_view.py.

Window keys: Space play/pause (trace), Tab HUD on/off, Esc quit. Mouse: left
drag orbits, right drag pans, wheel zooms. --selftest drives each of them once.
"""
import argparse
import os
import signal
import sys
import time

import mujoco

from ohm import pinned  # noqa: F401  (first: refuses another MuJoCo)
from ohm import state
from ohm.pose import Puppet
from ohm.sources import CanSource, TraceSource
from ohm.view import Session, summary as puppet_summary


def parse(argv):
    ap = argparse.ArgumentParser(description="open-crane's puppet view of open-crank's crane")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--can", metavar="IFACE", help="listen on a SocketCAN interface (never sends)")
    src.add_argument("--trace", metavar="CSV", help="replay an open-crank trace (.csv or .csv.gz)")
    src.add_argument("--state", metavar="SRC",
                     help="the MuJoCo crane's state from ohm_cosim.py: udp (localhost, port "
                          f"{state.PORT}), udp:PORT, or a file written by ohm_cosim.py --record")
    ap.add_argument("--reeving", type=int, default=None,
                    help="falls of rope on the hook, for --can (the bus does not carry it; default 1)")
    ap.add_argument("--speed", type=float, default=1.0, help="trace replay speed (default 1x)")
    ap.add_argument("--headless", action="store_true", help="no window: for tests and logging")
    ap.add_argument("--log", metavar="CSV", help="write one row per pose")
    ap.add_argument("--frames", metavar="DIR", help="headless: save PNG frames (EGL)")
    ap.add_argument("--frame-every", type=int, default=100, metavar="N", help="headless: a frame every N poses")
    ap.add_argument("--duration", type=float, default=None, metavar="S",
                    help="stop after S seconds (the window, or --can --headless)")
    ap.add_argument("--screenshot", metavar="PNG", help="window: save the last frame drawn, HUD included")
    ap.add_argument("--selftest", action="store_true",
                    help="window: drive every input callback once (drags, wheel, keys), check the camera moved, "
                         "and close after 5 s unless --duration says otherwise")
    ap.add_argument("--key", default="work", help="the model's keyframe to start from (default work)")
    return ap.parse_args(argv)


def headless(args, session):
    renderer = cam = None
    shots = 0
    if args.frames:
        os.environ.setdefault("MUJOCO_GL", "egl")
        from PIL import Image
        os.makedirs(args.frames, exist_ok=True)
        renderer = mujoco.Renderer(session.model()[0], 720, 1280)
        cam = mujoco.MjvCamera()
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (0, 0, 12), 75, 140, -15

    def maybe_shot():
        nonlocal shots
        if renderer is not None and session.poses % args.frame_every == 1:
            renderer.update_scene(session.model()[1], cam)
            Image.fromarray(renderer.render()).save(os.path.join(args.frames, f"pose_{session.poses:06d}.png"))
            shots += 1

    t0 = time.time()
    replay = args.trace or (args.state and not isinstance(session.source, state.UdpStateSource))
    if replay:
        session.replay_all(lambda _i: maybe_shot())
    else:
        end = None if args.duration is None else t0 + args.duration
        while end is None or time.time() < end:
            if session.step(live=True):
                maybe_shot()
            time.sleep(0.001)
    if renderer is not None:
        renderer.close()
    print(f"ohm_view: {summary(session)}; frames saved {shots}; {time.time() - t0:.1f} s", flush=True)


def window(args, session):
    import glfw

    m, d = session.model()
    if not glfw.init():
        sys.exit("ohm_view: glfw could not start (no display?); try --headless")
    title = ("open-crane: the MuJoCo crane's state (ohm_cosim.py)" if args.state
             else "open-crane: puppet view of open-crank's crane")
    win = glfw.create_window(1600, 900, title, None, None)
    glfw.make_context_current(win)
    glfw.swap_interval(1)
    scn = mujoco.MjvScene(m, maxgeom=20000)
    ctx = mujoco.MjrContext(m, mujoco.mjtFontScale.mjFONTSCALE_150)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = (0, 0, 12), 75, 140, -15
    opt = mujoco.MjvOption()
    ui = {"hud": True, "button": None, "x": 0.0, "y": 0.0}

    def on_key(_w, key, _sc, action, _mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(win, True)
        elif key == glfw.KEY_SPACE and hasattr(session.source, "toggle"):
            session.source.toggle()
        elif key == glfw.KEY_TAB:
            ui["hud"] = not ui["hud"]

    def on_button(_w, button, action, _mods):
        ui["button"] = button if action == glfw.PRESS else None
        ui["x"], ui["y"] = glfw.get_cursor_pos(win)

    def on_move(_w, x, y):
        if ui["button"] is None:
            return
        dx, dy = x - ui["x"], y - ui["y"]
        ui["x"], ui["y"] = x, y
        _, h = glfw.get_window_size(win)
        action = (mujoco.mjtMouse.mjMOUSE_ROTATE_V if ui["button"] == glfw.MOUSE_BUTTON_LEFT
                  else mujoco.mjtMouse.mjMOUSE_MOVE_V)
        mujoco.mjv_moveCamera(m, action, dx / h, dy / h, cam)   # mujoco 3.17.0: no scene argument (F-82)

    def on_scroll(_w, _dx, dy):
        mujoco.mjv_moveCamera(m, mujoco.mjtMouse.mjMOUSE_ZOOM, 0.0, -0.05 * dy, cam)

    glfw.set_key_callback(win, on_key)
    glfw.set_mouse_button_callback(win, on_button)
    glfw.set_cursor_pos_callback(win, on_move)
    glfw.set_scroll_callback(win, on_scroll)

    def selftest_inputs():
        """Every callback once, as a user would: F-82's lesson (a binding whose
        signature changed broke only on the first mouse drag)."""
        cam0 = (cam.azimuth, cam.elevation, cam.distance, tuple(cam.lookat))
        for button in (glfw.MOUSE_BUTTON_LEFT, glfw.MOUSE_BUTTON_RIGHT):
            on_button(win, button, glfw.PRESS, 0)
            x, y = ui["x"], ui["y"]
            for k in range(1, 6):
                on_move(win, x + 12.0 * k, y + 5.0 * k)
            on_button(win, button, glfw.RELEASE, 0)
        on_move(win, 0.0, 0.0)              # a move with no button held does nothing
        on_scroll(win, 0.0, 1.0)
        on_scroll(win, 0.0, -2.0)
        for key in (glfw.KEY_TAB, glfw.KEY_TAB, glfw.KEY_SPACE, glfw.KEY_SPACE):
            on_key(win, key, 0, glfw.PRESS, 0)
            on_key(win, key, 0, glfw.RELEASE, 0)
        cam1 = (cam.azimuth, cam.elevation, cam.distance, tuple(cam.lookat))
        if cam1 == cam0:
            raise RuntimeError("selftest: the camera did not move")
        if not ui["hud"]:
            raise RuntimeError("selftest: Tab twice should leave the HUD on")
        print(f"ohm_view: selftest inputs ok: azimuth {cam0[0]:.1f} -> {cam1[0]:.1f}, "
              f"elevation {cam0[1]:.1f} -> {cam1[1]:.1f}, distance {cam0[2]:.1f} -> {cam1[2]:.1f}", flush=True)

    if args.selftest and args.duration is None:
        args.duration = 5.0
    # Ctrl+C or SIGTERM ends the loop as --duration does, so a free run prints its fps too (F-151).
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda signum, _f: stop.append(signal.Signals(signum).name))
    drawn, t0 = 0, time.time()
    live = args.can is not None or (args.state is not None and getattr(session.source, "live", False))
    rect = None
    while not glfw.window_should_close(win) and not stop:
        if args.duration is not None and time.time() - t0 >= args.duration:
            break
        session.step(live=live)
        w, h = glfw.get_framebuffer_size(win)
        rect = mujoco.MjrRect(0, 0, w, h)
        mujoco.mjv_updateScene(m, d, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scn)
        mujoco.mjr_render(rect, scn, ctx)
        if ui["hud"]:
            left, right = session.hud()
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, rect, left, right, ctx)
        glfw.swap_buffers(win)
        glfw.poll_events()
        drawn += 1
        if args.selftest and drawn == 10:
            selftest_inputs()
    seconds = time.time() - t0
    if args.screenshot and rect is not None:
        import numpy as np
        from PIL import Image
        rgb = np.zeros((rect.height, rect.width, 3), dtype=np.uint8)
        glfw.swap_buffers(win)          # the last frame drawn is the back buffer again
        mujoco.mjr_readPixels(rgb, None, rect, ctx)
        Image.fromarray(np.flipud(rgb)).save(args.screenshot)
    glfw.terminate()
    print(f"ohm_view: {'stopped by ' + stop[0] + '; ' if stop else ''}{summary(session, drawn, seconds)}", flush=True)


def summary(session, frames_drawn=None, seconds=None):
    if isinstance(session, state.StateView):
        return state.summary(session, frames_drawn, seconds)
    return puppet_summary(session, frames_drawn, seconds)


def state_source(spec):
    if spec == "udp":
        return state.UdpStateSource()
    if spec.startswith("udp:"):
        return state.UdpStateSource(int(spec[4:]))
    return state.FileStateSource(spec)


def main(argv=None):
    args = parse(sys.argv[1:] if argv is None else argv)
    if args.frames and not args.headless:
        sys.exit("ohm_view: --frames needs --headless")
    if args.state is not None:
        source = state_source(args.state)
        session = state.StateView(source)
    else:
        source = CanSource(args.can) if args.can else TraceSource(args.trace, speed=args.speed)
        session = Session(source, reeving=args.reeving, puppet=Puppet(key=args.key))
    if args.log:
        session.log_to(args.log)
    try:
        (headless if args.headless else window)(args, session)
    except KeyboardInterrupt:
        print(f"ohm_view: interrupted; {summary(session)}", flush=True)
    finally:
        session.close()
        if args.can or args.state:
            source.close()


if __name__ == "__main__":
    main()
