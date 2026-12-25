#!/usr/bin/env python3
"""Interactive viewer for crane.xml (LTM 1400-6.1 class all-terrain crane).

Own GLFW window instead of mujoco.viewer: the stock viewer binds most letters
and the digits 0-5 to its own toggles and only reports key presses, so a held
key could not act like a joystick. Here every function moves while its key is
held and stops (with a hydraulic ramp) when released.

    python drive_crane.py            # start on outriggers ("work")
    python drive_crane.py transport  # start ready to drive
"""
import sys
import time

import glfw
import mujoco
import numpy as np

import pinned_mujoco  # noqa: F401  (stops here with another MuJoCo than requirements.txt's)
from crane_core import CTRL_DT, LMI_LIMIT, Crane

HELP = [
    ("DRIVE", ""),
    ("W / S", "accelerate / brake, reverse"),
    ("A / D", "steer (all-wheel)"),
    ("Space", "brake"),
    ("OUTRIGGERS", ""),
    ("1 / 2", "beams out / in"),
    ("3 / 4", "jacks down / up"),
    ("Z", "automatic set-up / stow"),
    ("CRANE", ""),
    ("J / L", "slew left / right"),
    ("I / K", "boom up / down"),
    ("U / O", "telescope out / in"),
    ("Y / H", "hoist up / down"),
    ("Shift", "fine control (30 %)"),
    ("G", "attach / release slings"),
    ("B", "ballast 0/40/100/140 t"),
    ("N", "sway assist on/off"),
    ("M", "LMI override (careful)"),
    ("P", "demo: pick and place"),
    ("SIM", ""),
    ("V", "camera"),
    ("F1 / F2", "reset: transport / work"),
    ("Bksp", "reset current"),
    ("Pause", "Enter"),
    ("Tab", "hide help"),
]
CAMERAS = ["orbit", "follow carrier", "follow hook", "operator cab", "boom head", "driver cab"]
BALLASTS = [0, 40, 100, 140]


class App:
    def __init__(self, key, selftest=None):
        self.selftest = selftest
        self.fake_keys = set()
        self.m = mujoco.MjModel.from_xml_path("crane.xml")
        self.crane = Crane(self.m)
        self.d = self.crane.d
        self.key = key
        self.crane.reset(key)
        self.paused = False
        self.show_help = True
        self.msg, self.msg_t = "", 0.0
        self.speed_target = 0.0
        self.steer = 0.0
        self.cam_mode = 0

        glfw.init()
        glfw.window_hint(glfw.SAMPLES, 8)
        if selftest:
            glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
        self.win = glfw.create_window(1600, 900, "LTM 1400-6.1 class crane - MuJoCo", None, None)
        glfw.make_context_current(self.win)
        glfw.swap_interval(1)
        self.scn = mujoco.MjvScene(self.m, maxgeom=20000)
        self.opt = mujoco.MjvOption()
        self.pert = mujoco.MjvPerturb()
        self.ctx = mujoco.MjrContext(self.m, mujoco.mjtFontScale.mjFONTSCALE_100)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.lookat[:] = (0, 0, 4)
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 45, 135, -22
        self.opt.geomgroup[3] = 0  # collision hulls hidden
        self.last_x = self.last_y = 0.0
        self.buttons = [False, False, False]
        glfw.set_key_callback(self.win, self.on_key)
        glfw.set_cursor_pos_callback(self.win, self.on_move)
        glfw.set_mouse_button_callback(self.win, self.on_button)
        glfw.set_scroll_callback(self.win, self.on_scroll)

    # ------------------------------------------------------------ input
    def say(self, text):
        self.msg, self.msg_t = text, time.time()

    def held(self, k):
        return k in self.fake_keys or glfw.get_key(self.win, k) == glfw.PRESS

    def on_key(self, win, key, sc, action, mods):
        if action != glfw.PRESS:
            return
        c = self.crane
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(win, True)
        elif key == glfw.KEY_ENTER:
            self.paused = not self.paused
        elif key == glfw.KEY_TAB:
            self.show_help = not self.show_help
        elif key == glfw.KEY_V:
            self.cam_mode = (self.cam_mode + 1) % len(CAMERAS)
            self.apply_camera()
            self.say("camera: " + CAMERAS[self.cam_mode])
        elif key in (glfw.KEY_F1, glfw.KEY_F2, glfw.KEY_BACKSPACE):
            if key != glfw.KEY_BACKSPACE:
                self.key = "transport" if key == glfw.KEY_F1 else "work"
            c.reset(self.key)
            self.speed_target = self.steer = 0.0
            self.say("reset: " + self.key)
        elif key == glfw.KEY_G:
            if c.attached:
                c.detach()
                self.say("slings released")
            else:
                ok, why = c.attach()
                self.say(why)
        elif key == glfw.KEY_B:
            i = (BALLASTS.index(c.ballast_t) + 1) % len(BALLASTS) if c.ballast_t in BALLASTS else 0
            c.set_ballast(BALLASTS[i])
            self.say(f"ballast {c.ballast_t:.0f} t")
        elif key == glfw.KEY_N:
            c.sway_assist = not c.sway_assist
            self.say("sway assist " + ("ON" if c.sway_assist else "OFF"))
        elif key == glfw.KEY_M:
            c.lmi_override = not c.lmi_override
            self.say("LMI OVERRIDE - the crane can tip!" if c.lmi_override else "LMI active")
        elif key == glfw.KEY_P:
            if c.task_name == "demo":
                c.task, c.task_name = None, ""
                c.clear_cmd()
                self.say("demo cancelled")
            else:
                c.start(c.task_demo(), "demo")
                self.say("demo: pick the blue container, set it on the yellow pad")
        elif key == glfw.KEY_Z:
            if c.task is not None:
                return
            deployed = c.lmi.get("mode") == "outriggers"
            if deployed and c.ballast_t > 0:
                self.say("take the ballast off first (B) before stowing")
                return
            c.start(c.task_outriggers_stow() if deployed else c.task_outriggers_deploy(),
                    "stow" if deployed else "set-up")
            self.say("outriggers: " + c.task_name)

    def on_button(self, win, button, action, mods):
        if 0 <= button < 3:
            self.buttons[button] = action == glfw.PRESS
        self.last_x, self.last_y = glfw.get_cursor_pos(win)

    def on_move(self, win, x, y):
        dx, dy = x - self.last_x, y - self.last_y
        self.last_x, self.last_y = x, y
        if not any(self.buttons):
            return
        if self.cam.type == mujoco.mjtCamera.mjCAMERA_FIXED:
            self.cam_mode = 0
            self.apply_camera()
        w, h = glfw.get_window_size(win)
        shift = self.held(glfw.KEY_LEFT_SHIFT) or self.held(glfw.KEY_RIGHT_SHIFT)
        if self.buttons[0]:
            act = mujoco.mjtMouse.mjMOUSE_ROTATE_H if shift else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        elif self.buttons[1]:
            act = mujoco.mjtMouse.mjMOUSE_MOVE_H if shift else mujoco.mjtMouse.mjMOUSE_MOVE_V
        else:
            act = mujoco.mjtMouse.mjMOUSE_ZOOM
        mujoco.mjv_moveCamera(self.m, act, dx / h, dy / h, self.cam)

    def on_scroll(self, win, dx, dy):
        mujoco.mjv_moveCamera(self.m, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * dy, self.cam)

    def apply_camera(self):
        mode = CAMERAS[self.cam_mode]
        cam = self.cam
        if mode == "orbit":
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        elif mode in ("follow carrier", "follow hook"):
            cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam.trackbodyid = self.crane.body["carrier" if mode == "follow carrier" else "hook"]
            cam.distance = 40 if mode == "follow carrier" else 18
        else:
            name = {"operator cab": "operator", "boom head": "boom_cam", "driver cab": "driver"}[mode]
            cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            cam.fixedcamid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, name)

    def read_controls(self, dt):
        c = self.crane
        h = self.held
        fine = 0.3 if (h(glfw.KEY_LEFT_SHIFT) or h(glfw.KEY_RIGHT_SHIFT)) else 1.0

        def axis(pos, neg):
            return fine * ((1.0 if h(pos) else 0.0) - (1.0 if h(neg) else 0.0))
        manual = {
            "slew": axis(glfw.KEY_J, glfw.KEY_L),
            "luff": axis(glfw.KEY_I, glfw.KEY_K),
            "telescope": axis(glfw.KEY_U, glfw.KEY_O),
            "hoist": axis(glfw.KEY_Y, glfw.KEY_H),
        }
        beams = axis(glfw.KEY_1, glfw.KEY_2)
        jacks = axis(glfw.KEY_3, glfw.KEY_4)
        touched = any(v != 0 for v in manual.values()) or beams or jacks
        if c.task is not None and touched:
            c.task, c.task_name = None, ""
            self.say("automatic sequence stopped: operator took over")
        if c.task is None:
            for k, v in manual.items():
                c.cmd[k] = v
            c.cmd["beam"] = [beams] * 4
            c.cmd["jack"] = [jacks] * 4

        # driving
        fwd, back, brake = h(glfw.KEY_W), h(glfw.KEY_S), h(glfw.KEY_SPACE)
        v = c.lmi.get("speed_kmh", 0.0) / 3.6
        if brake:
            self.speed_target = 0.0
        elif fwd:
            self.speed_target = min(self.speed_target + 2.0 * dt * fine, 22.0)
        elif back:
            if self.speed_target > 0:
                self.speed_target = max(self.speed_target - 6.0 * dt, 0.0)
            else:
                self.speed_target = max(self.speed_target - 1.0 * dt * fine, -4.0)
        else:
            self.speed_target -= np.sign(self.speed_target) * min(abs(self.speed_target), 0.4 * dt)
        steer_max = 0.6 / (1.0 + abs(v) / 8.0)
        if h(glfw.KEY_A):
            self.steer = min(self.steer + 0.6 * dt * fine, steer_max)
        elif h(glfw.KEY_D):
            self.steer = max(self.steer - 0.6 * dt * fine, -steer_max)
        else:
            self.steer -= np.sign(self.steer) * min(abs(self.steer), 0.4 * dt)
        self.steer = float(np.clip(self.steer, -steer_max, steer_max))
        c.cmd["speed"] = self.speed_target
        c.cmd["steer"] = self.steer
        c.cmd["brake"] = brake or (abs(self.speed_target) < 0.05 and not (fwd or back))

    # ------------------------------------------------------------ HUD
    def hud(self, viewport):
        c, l = self.crane, self.crane.lmi
        if not l:
            return
        font = mujoco.mjtFont.mjFONT_NORMAL
        if self.show_help:
            mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
                               "\n".join(k for k, _ in HELP), "\n".join(v for _, v in HELP), self.ctx)
        state = "OVERRIDE" if c.lmi_override else ("STOP" if c.lmi_blocks() else "ok")
        labels = ["LMI", "Support", "Load on hook", "Radius", "Boom", "Hook height", "Slew",
                  "Ballast", "Pads FL FR RL RR", "Speed", "Sway assist", "Slings", "Auto"]
        values = [f"{100 * l['util']:.0f} %  {state}", l["mode"],
                  f"{l['load_t']:.1f} t  (rope {l['rope_t']:.1f} t)", f"{l['radius']:.1f} m",
                  f"{l['boom_len']:.1f} m  at {l['luff_deg']:.1f} deg", f"{l['hook_h']:.1f} m",
                  f"{l['slew_deg']:.0f} deg", f"{l['ballast_t']:.0f} t",
                  " ".join(f"{p:.0f}" for p in l["pads"]) + " t", f"{l['speed_kmh']:.1f} km/h",
                  "ON" if c.sway_assist else "off", "attached" if c.attached else "-",
                  c.task_name or "-"]
        mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_TOPRIGHT, viewport,
                           "\n".join(labels), "\n".join(values), self.ctx)
        # LMI bar
        W, H = viewport.width, viewport.height
        bw, bh = int(W * 0.25), 18
        x0, y0 = W - bw - 20, 20
        mujoco.mjr_rectangle(mujoco.MjrRect(x0 - 2, y0 - 2, bw + 4, bh + 4), 0.1, 0.1, 0.1, 0.8)
        u = min(l["util"], 1.0)
        col = (0.2, 0.75, 0.25) if u < 0.55 else (0.95, 0.75, 0.1) if u < LMI_LIMIT else (0.9, 0.15, 0.1)
        mujoco.mjr_rectangle(mujoco.MjrRect(x0, y0, max(int(bw * u), 1), bh), *col, 0.95)
        xl = x0 + int(bw * LMI_LIMIT)
        mujoco.mjr_rectangle(mujoco.MjrRect(xl, y0 - 4, 2, bh + 8), 1, 1, 1, 0.9)
        bottom = f"t = {self.d.time:6.1f} s   camera: {CAMERAS[self.cam_mode]}   " + ("PAUSED   " if self.paused else "")
        if self.msg and time.time() - self.msg_t < 5:
            bottom += self.msg
        mujoco.mjr_overlay(font, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, viewport, bottom, "", self.ctx)

    # ------------------------------------------------------------ loop
    def run(self):
        last = time.time()
        acc = 0.0
        frame = 0
        while not glfw.window_should_close(self.win):
            now = time.time()
            dt = min(now - last, 0.05)
            last = now
            if self.selftest:          # scripted keys, fixed time step
                dt = 1 / 60
                t = frame * dt
                self.fake_keys = {glfw.KEY_J, glfw.KEY_I} if 0.5 < t < 4.0 else {glfw.KEY_Y} if t < 6 else set()
                if frame == 10:        # exercise every mouse path and one-shot key
                    for btn in range(3):
                        self.on_button(self.win, btn, glfw.PRESS, 0)
                        self.on_move(self.win, self.last_x + 15, self.last_y + 8)
                        self.on_button(self.win, btn, glfw.RELEASE, 0)
                    self.on_scroll(self.win, 0, 1)
                    for k in (glfw.KEY_V,) * len(CAMERAS) + (glfw.KEY_G, glfw.KEY_B, glfw.KEY_B, glfw.KEY_B,
                              glfw.KEY_B, glfw.KEY_N, glfw.KEY_N, glfw.KEY_M, glfw.KEY_M, glfw.KEY_P,
                              glfw.KEY_P, glfw.KEY_Z, glfw.KEY_TAB, glfw.KEY_TAB, glfw.KEY_ENTER,
                              glfw.KEY_ENTER, glfw.KEY_F1, glfw.KEY_F2):
                        self.on_key(self.win, k, 0, glfw.PRESS, 0)
                    self.crane.task, self.crane.task_name = None, ""
            self.read_controls(dt)
            if not self.paused:
                acc += dt
                while acc >= CTRL_DT:   # real time: one control tick per 10 ms
                    self.crane.step(CTRL_DT)
                    acc -= CTRL_DT
                if not self.crane.ok():
                    self.say("simulation unstable: reset")
                    self.crane.reset(self.key)
            w, h = glfw.get_framebuffer_size(self.win)
            vp = mujoco.MjrRect(0, 0, w, h)
            mujoco.mjv_updateScene(self.m, self.d, self.opt, self.pert, self.cam,
                                   mujoco.mjtCatBit.mjCAT_ALL, self.scn)
            mujoco.mjr_render(vp, self.scn, self.ctx)
            self.hud(vp)
            frame += 1
            if self.selftest and frame == 420:
                rgb = np.zeros((h, w, 3), dtype=np.uint8)
                mujoco.mjr_readPixels(rgb, None, vp, self.ctx)
                from PIL import Image
                Image.fromarray(np.flipud(rgb)).save(self.selftest)
                l = self.crane.lmi
                print(f"selftest ok: slew {l['slew_deg']:.1f} deg, luff {l['luff_deg']:.1f} deg, frame {w}x{h}")
                break
            glfw.swap_buffers(self.win)
            glfw.poll_events()
        glfw.terminate()


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    shot = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--selftest=")), None)
    App(args[0] if args else "work", selftest=shot).run()
