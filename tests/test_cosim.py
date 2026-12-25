#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Headless checks of the MuJoCo crane as open-crank's peer (open-crane v0.2).

0. The pins: the maintainer's drive_crane.py, crane_core.py, gen_crane.py
   and crane.xml are as at v0.1.0 (criterion 1); ohm/vendor's files match
   their SHA-256 (SOURCES.md), and boom60.xml is what gen_boom60.py makes
   from them (gen_boom60.py --check).
1. Geometry and masses against open-crank's boom60 (ROADMAP v0.2 criterion 1),
   with the tolerances written here before measuring: lengths and heights
   0.01 m, angles 0.01 deg, masses 0.5 %, the boom's CG 0.5 % of its length at
   every extension.
2. Quasi-static (criterion 2): with the crane held still at five poses, the load
   open-crank's LMB computes from the luffing moment the peer answers is within
   2 % of hook_t.
3. Sway (criterion 3): after a slew stops, the hook's period is within 5 % of
   2 pi sqrt(hang / g), at two hangs.
4. The view (criterion 4): ohm_view.py --state follows the peer, live on UDP
   and from a --record file, pose for pose; it has no call that sends.
5. The peer's own run (criterion 5's figures): driven through open-tick's
   protocol by a bench written here (otk_cosim's encoders), two runs give the
   same bytes; the real-time factor is printed and must be at least 10; the
   run's SHA-256 is printed, to compare across machines (criterion 6).

OHM_TEST_OUT=DIR keeps check 4's run there (slew_stop.ohms and the view's logs).

Exit 0 and "ALL OK" if every check passes.
"""
import ast
import csv
import hashlib
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import mujoco  # noqa: E402

from ohm import boom60, state, vendor  # noqa: E402
from ohm.mj_crane import TO_BENCH, TO_PEER, MjCrane  # noqa: E402
from ohm.vendor import otk_cosim  # noqa: E402

FAILS = []
G = 9.81
TOL_M, TOL_DEG, TOL_MASS, TOL_CG = 0.01, 0.01, 0.005, 0.005       # criterion 1, written before measuring
LMB_PCT, SWAY_PCT, RTF_MIN = 2.0, 5.0, 10.0                        # criteria 2, 3 and 5 (ROADMAP v0.2)


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        FAILS.append(what)


def fmax_hold(b):
    """The limits open-crank's bench sends while every movement holds (load.h: 1.5 x relief x displacement;
    boom60's pump relieves at 300 bar), and the slew's at pmax (280 bar)."""
    hold = 1.5 * 300e5
    return [hold * 3.08e-3, hold * b.luff_m3_per_rad, hold * 12e-3, 280e5 * 130e-3 / (2 * math.pi)]


# The maintainer's files that v0.2 does not change (criterion 1): their SHA-256 at v0.1.0.
ORIGINALS = {
    "drive_crane.py": "936706e41e1c41dbebdbc198c4e6e6299cd65a74680c30c15731ba5cb5063d9c",
    "crane_core.py": "47870ab8b1d36937085c916c6be45ccd04f2fd293aa3bc74c31ee1f79638a274",
    "gen_crane.py": "a697bf03e7eed474491df6312122615179971c2030209510e4f87fabac49b824",
    "crane.xml": "780d9f122b4debec0467ff75a166a7eb9fdff3add814b4812f8813893561a39a",
}


# Lines added to them since, with the maintainer's approval (2026-12-25). The rest must still be v0.1.0's.
APPROVED = {"drive_crane.py": "import pinned_mujoco  # noqa: F401  (stops here with another MuJoCo than requirements.txt's)\n"}


def sha256(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def test_pins():
    print("0. the pins")
    for name, want in ORIGINALS.items():
        added = APPROVED.get(name, "")
        with open(os.path.join(ROOT, name), "rb") as fh:
            original = fh.read().replace(added.encode(), b"", 1)
        check(hashlib.sha256(original).hexdigest() == want,
              f"{name} is as at v0.1.0{' but for the approved line' if added else ''}")
    stale = vendor.check()
    check(not stale, f"ohm/vendor matches its SHA-256 pins {stale}")
    r = subprocess.run([sys.executable, "-E", "-s", os.path.join(ROOT, "gen_boom60.py"), "--check"],
                       capture_output=True, text=True)
    check(r.returncode == 0, f"boom60.xml is gen_boom60.py's ({r.stdout.strip()[-120:]} {r.stderr.strip()[-200:]})")


def test_geometry():
    print("1. geometry and masses against boom60 (open-crank v1.0.0's profile)")
    b = boom60.load()
    c = MjCrane()
    m, d = c.m, c.d
    body = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    luff_j = c.j["luff"]
    for luff_deg, boom_m in ((1.2, 12.7), (45.0, 36.35), (82.0, 60.0)):
        c.set_falls(1)
        c.set_hook_t(1.0)
        c.set_pose(2.0, luff_deg, boom_m, 0.0)
        pivot = d.xanchor[luff_j]
        head = d.site_xpos[c.head_site]
        length = math.dist(pivot, head)
        check(abs(pivot[2] - b.pivot_height_m) <= TOL_M, f"pivot height {pivot[2]:.4f} m (boom60 {b.pivot_height_m})")
        check(abs(pivot[0] - b.pivot_offset_m) <= TOL_M,
              f"pivot offset from the slewing axis {pivot[0]:.4f} m (boom60 {b.pivot_offset_m})")
        check(abs(length - boom_m) <= TOL_M, f"boom {boom_m} m: pivot to head {length:.4f} m")
        elev = math.degrees(math.atan2(head[2] - pivot[2], head[0] - pivot[0]))
        check(abs(elev - luff_deg) <= TOL_DEG, f"luff {luff_deg} deg: the boom's elevation {elev:.4f} deg")
        # the boom's mass and CG: every body from boom_base down, the hook block and its swing left out
        boom_ids = [body("boom_base")] + [body(f"tele{k}") for k in range(1, 6)]
        mass = sum(m.body_mass[i] for i in boom_ids)
        cg = sum(m.body_mass[i] * d.xipos[i] for i in boom_ids) / mass
        along = math.dist(pivot[[0, 2]], cg[[0, 2]])
        check(abs(mass / 1000.0 - b.boom_mass_t) <= TOL_MASS * b.boom_mass_t, f"boom mass {mass / 1000:.3f} t")
        check(abs(along - b.boom_cg_frac * boom_m) <= TOL_CG * boom_m,
              f"boom CG {along:.3f} m from the pivot ({b.boom_cg_frac} x {boom_m} = {b.boom_cg_frac * boom_m:.3f})")
    lo, hi = (math.degrees(x) for x in m.jnt_range[luff_j])
    check(abs(lo - b.luff_min_deg) <= TOL_DEG and abs(hi - b.luff_max_deg) <= TOL_DEG,
          f"luff range {lo:.3f} to {hi:.3f} deg (boom60 {b.luff_min_deg} to {b.luff_max_deg})")
    sec = [m.jnt_range[j][1] for j in c.tele]
    check(all(abs(b.boom_min_m + 5 * s - b.boom_max_m) <= TOL_M for s in sec),
          f"the five sections reach {b.boom_min_m + 5 * sec[0]:.3f} m (boom60 {b.boom_max_m})")
    c.set_falls(1)
    lo, hi = m.jnt_range[c.j["drum"]]
    check(abs(lo - b.hook_min_hang_m) <= TOL_M and abs(hi - b.rope_max_m) <= TOL_M,
          f"the hang from {lo} m (hook_min_hang_m) to {hi} m of rope on one fall (rope_max_m)")
    izz = m.body_inertia[body("superstructure")][2]
    check(abs(izz - b.base_inertia_kgm2) <= TOL_MASS * b.base_inertia_kgm2,
          f"the superstructure's inertia about the slewing axis {izz:.0f} kg m2 (base_inertia_kgm2)")
    check(m.body_jntnum[body("carrier")] == 0, "the carrier is fixed to the ground (no joint)")


POSES = ((20, 4, 60, 30, 60), (5, 2, 40, 45, 40), (40, 8, 70, 15, 40), (2, 1, 30, 60, 20), (10, 4, 75, 20, 60))


def test_quasi_static():
    print(f"2. quasi-static: the LMB's load from the luffing moment within {LMB_PCT} % of hook_t")
    for hook_t, falls, luff, boom, rope in POSES:
        c = MjCrane()
        b = c.b
        c.set_falls(falls)
        c.set_hook_t(hook_t)
        c.set_pose(rope, luff, boom, 0.0)
        for _ in range(200):     # 2 s held still
            c.step((0, 0, 0, 0), fmax_hold(b))
        a = c.answer()
        cylinder_bar = a[9] / b.luff_m3_per_rad / 1e5
        lmb = boom60.load_from_cylinder_t(b, a[1], a[2], cylinder_bar)
        err = 100.0 * (lmb - hook_t) / hook_t
        check(abs(err) <= LMB_PCT, f"{hook_t} t on {falls} falls, luff {luff} deg, boom {boom} m: LMB {lmb:.3f} t "
                                   f"({err:+.2f} %); held at {math.degrees(a[1]):.3f} deg, {a[2]:.3f} m")
        pull = a[8] * falls / (G * 1000.0)
        check(abs(pull - hook_t) <= 0.01 * hook_t, f"  the rope's pull carries {pull:.3f} t")


def test_sway():
    print(f"3. sway: the period within {SWAY_PCT} % of 2 pi sqrt(hang / g)")
    for hang in (10.0, 25.0):
        c = MjCrane()
        b = c.b
        c.set_falls(4)
        c.set_hook_t(10)
        c.set_pose(4 * hang, 60, 30, 0)
        hold = fmax_hold(b)
        for _ in range(50):
            c.step((0, 0, 0, 0), hold)
        for _ in range(100):    # slew 1 s at 0.1 rad/s, then stop: the hook swings across the boom
            c.step((0, 0, 0, 0.1), hold)
        ys = []
        for _ in range(4500):   # 45 s: four periods at 25 m
            c.step((0, 0, 0, 0), hold)
            ys.append(c.answer()[13])
        up = [k for k in range(1, len(ys)) if ys[k - 1] < 0.0 <= ys[k]]
        period = (up[-1] - up[0]) / (len(up) - 1) * 0.010
        length = c.d.qpos[c.qadr["hang"]]
        want = 2 * math.pi * math.sqrt(length / G)
        err = 100.0 * (period / want - 1.0)
        check(len(up) >= 5 and abs(err) <= SWAY_PCT,
              f"hang {length:.2f} m: period {period:.3f} s, 2 pi sqrt(L/g) {want:.3f} s ({err:+.2f} %), "
              f"{len(up) - 1} periods, amplitude {max(ys[-500:]):.2f} m")


# ---- a bench in Python: open-tick's protocol, the bench's side --------------------------------------------------
def drive(record=None, port=0, steps=600, paced=False):
    """Start ohm_cosim.py as open-crank's bench would and run `steps` steps: hold 0.5 s, slew 2 s, hold; paced,
    one step each 10 ms as open-crank-sil does. Returns (the replies, the seconds the peer took)."""
    b = boom60.load()
    bench, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    cmd = [sys.executable, "-E", "-s", os.path.join(ROOT, "ohm_cosim.py"), "--state-port", str(port)]
    if record:
        cmd += ["--record", record]
    env = dict(os.environ, OTK_COSIM_FD=str(peer.fileno()))
    proc = subprocess.Popen(cmd, env=env, pass_fds=(peer.fileno(),))
    peer.close()
    bench.send(otk_cosim.encode_decl(otk_cosim.HELLO, 10_000_000, TO_PEER, TO_BENCH))
    reply = bench.recv(otk_cosim.MSG_MAX)
    assert otk_cosim.parse_header(reply)[1] == otk_cosim.ACCEPT, "the peer did not accept"
    hold = fmax_hold(b)
    out = []
    t0 = time.perf_counter()
    busy = 0.0
    for k in range(steps):
        if paced:
            time.sleep(max(0.0, t0 + k * 0.010 - time.perf_counter()))
        ts = time.perf_counter()
        slew = 0.05 if 50 <= k < 250 else 0.0
        values = [0.0, hold[0], 0.0, hold[1], 0.0, hold[2], slew, hold[3], 10.0, 4.0, 60.0, 60.0, 30.0, 0.0]
        bench.send(otk_cosim.encode_values(otk_cosim.STEP, k, values))
        out.append(otk_cosim.decode_values(bench.recv(otk_cosim.MSG_MAX), otk_cosim.REPLY, k, len(TO_BENCH)))
        busy += time.perf_counter() - ts
    seconds = busy
    bench.send(otk_cosim.encode_bye(steps))
    code = proc.wait(timeout=30)
    bench.close()
    assert code == 0, f"ohm_cosim.py exited {code}"
    return out, seconds


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_view():
    print("4. ohm_view.py --state follows the peer and sends nothing")
    with tempfile.TemporaryDirectory() as tmp:
        keep = os.environ.get("OHM_TEST_OUT")     # CI keeps the recorded run, for the window and the frames
        out_dir = keep if keep else tmp
        os.makedirs(out_dir, exist_ok=True)
        rec = os.path.join(out_dir, "slew_stop.ohms")
        live_log, rec_log = (os.path.join(out_dir, n) for n in ("live.csv", "replay.csv"))
        port = free_port()
        view = subprocess.Popen([sys.executable, "-E", "-s", os.path.join(ROOT, "ohm_view.py"), "--state",
                                 f"udp:{port}", "--headless", "--duration", "30", "--log", live_log],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        time.sleep(2.0)         # the view binds its socket
        drive(record=rec, port=port, paced=True)
        time.sleep(0.5)
        view.send_signal(signal.SIGINT)      # the view prints its summary on an interrupt
        out = view.communicate(timeout=10)[0]
        r = subprocess.run([sys.executable, "-E", "-s", os.path.join(ROOT, "ohm_view.py"), "--state", rec,
                            "--headless", "--log", rec_log], capture_output=True, text=True)
        check(r.returncode == 0, f"the replay of a --record file: exit {r.returncode} {r.stderr.strip()[-200:]}")
        recorded = {row["k"]: row for row in csv.DictReader(open(rec_log))}
        live = list(csv.DictReader(open(live_log))) if os.path.exists(live_log) else []
        check(len(recorded) == 600, f"the replay posed every step ({len(recorded)} of 600)")
        check("datagrams received 600;" in out, f"the live view received the run's 600 states ({out.strip()[-160:]})")
        check(len(live) >= 570, f"paced, the live view posed {len(live)} of them (at least 95 %)")
        cols = ("slew_deg", "luff_deg", "boom_m", "hang_m", "hook_x", "hook_y", "hook_z")
        worst = max((abs(float(row[c]) - float(recorded[row["k"]][c])) for row in live for c in cols), default=1.0)
        check(worst == 0.0, f"live and replayed poses are the same, pose for pose (worst {worst:g})")
        swing = max(abs(float(row["hook_y"])) for row in recorded.values())
        check(swing > 0.05, f"the replay shows the hook's swing after the slew ({swing:.2f} m)")
    SENDS = {"send", "sendall", "sendto", "sendmsg", "sendfile"}
    found = []
    for path in (os.path.join(ROOT, "ohm", "state.py"), os.path.join(ROOT, "ohm_view.py")):
        for node in ast.walk(ast.parse(open(path).read())):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in SENDS:
                found.append(f"{os.path.basename(path)}:{node.lineno}")
    check(not found, f"no call that sends in ohm/state.py or ohm_view.py {found}")


def test_peer_run():
    print("5. the peer's own run: deterministic, and its real-time factor")
    with tempfile.TemporaryDirectory() as tmp:
        a, b = os.path.join(tmp, "a.ohms"), os.path.join(tmp, "b.ohms")
        ra, sa = drive(record=a)
        rb, sb = drive(record=b)
        check(open(a, "rb").read() == open(b, "rb").read() and ra == rb,
              "two runs: the same replies and the same states, bit for bit")
        # across machines (criterion 6): compared by hand between CI's and the maintainer's (docs/cosim.md)
        print(f"  info the run's states, SHA-256 {sha256(a)}; mujoco {mujoco.__version__}, "
              f"numpy {__import__('numpy').__version__}, {os.uname().machine}")
        rtf = 600 * 0.010 / min(sa, sb)
        check(rtf >= RTF_MIN, f"real-time factor {rtf:.1f}x (6 s of crane in {min(sa, sb):.2f} s, the link included; "
                              f"at least {RTF_MIN:.0f}x)")


def main():
    test_pins()
    test_geometry()
    test_quasi_static()
    test_sway()
    test_view()
    test_peer_run()
    print()
    print("ALL OK" if not FAILS else f"{len(FAILS)} FAILED")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
