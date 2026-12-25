# Troubleshooting

Symptoms seen while running open-crane, with their cause and the fix. Each was met at least once while building it. To check that everything works, run the checks in [CONTRIBUTING.md](../CONTRIBUTING.md#check-that-the-simulation-works).

## First: which Python and which MuJoCo?

Most problems come from running the scripts with another Python than the virtual environment's. Activate it, and check what it loads:

```bash
source .venv/bin/activate      # set up as in the README
python -c "import mujoco, numpy; print(mujoco.__version__, numpy.__version__, mujoco.__file__)"   # 3.17.0 1.26.4 …/.venv/…
```

Without it, `python3 drive_crane.py` uses whatever MuJoCo the system Python finds, often an older one in `~/.local`.

## Symptoms

### `TypeError: mjv_moveCamera(): incompatible function arguments` on the first mouse drag or wheel turn

- **Cause:** a MuJoCo whose Python bindings have another signature. In mujoco 3.1.6, `mjv_moveCamera` takes the scene (`m, action, dx, dy, scn, cam`); in 3.17.0, the version pinned here, it does not (`m, action, dx, dy, cam`). The window opens and draws fine; only the first input fails.
- **Fix:** run in the virtual environment (above). When writing code, check a binding's signature on the installed version (`python -c "import mujoco; print(mujoco.mjv_moveCamera.__doc__)"`), and drive every input callback in a self-test (`drive_crane.py --selftest`, `ohm_view.py --selftest`).

### `ModuleNotFoundError: No module named 'crane_core'` (or `'ohm'`)

- **Cause:** Python started with `-I`, which leaves the script's own directory out of `sys.path`.
- **Fix:** leave `-I` out, and run from the repository's root: `python drive_crane.py`.

### `pip` finds no matching version of numpy or mujoco

- **Cause:** the virtual environment's Python is not 3.10 to 3.12. numpy 1.26.4 publishes wheels up to CPython 3.12, and mujoco 3.17.0 from 3.10.
- **Fix:** make the environment with one of those: `python3.12 -m venv .venv`.

### The right Python, the wrong MuJoCo: `PYTHONPATH` (ROS, or `~/.local` in `~/.bashrc`)

- **Cause:** Python searches `PYTHONPATH` before the venv's own packages. ROS's `setup.bash` sets it, and a line such as `export PYTHONPATH=~/.local/lib/python3.10/site-packages:$PYTHONPATH` puts an older MuJoCo (and its numpy, glfw) first. `ohm_view.py` and `ohm_cosim.py` then stop with `open-crane needs MuJoCo 3.17.0, but Python loaded …`; `drive_crane.py` fails on the first drag with the `mjv_moveCamera` `TypeError` above.
- **Fix:** `unset PYTHONPATH`, then `pip install -r requirements.txt` again: if `PYTHONPATH` was set during the first install, pip counted its packages as installed and left them out of the environment. CI checks the message with a fake `mujoco` put first on `PYTHONPATH`.

### The window does not open: `glfw could not start (no display?)`, or a GLX error

- **Cause:** no display (SSH, CI, a container).
- **Fix:** run headless: `ohm_view.py … --headless` (with `--frames DIR` and `MUJOCO_GL=egl` for images), or under a virtual display: `xvfb-run -a -s "-screen 0 1920x1080x24" python drive_crane.py --selftest=out.png`. On Ubuntu, Xvfb and Mesa come from `sudo apt-get install xvfb libgl1-mesa-dri libegl1`.

### An `EGLError` traceback when a headless script exits

- **Cause:** a `mujoco.Renderer` freed by the garbage collector after the EGL context is gone. The images are already saved.
- **Fix:** close the renderer explicitly (`renderer.close()`), as `ohm_view.py` does.

### The puppet view says **STALE** and does not move

- **Cause:** no OC_CRANE_SENSORS frame for more than 100 ms. Either nothing sends them (open-crank's SIL not running, or not running the machine `crane`), or the view listens on another interface.
- **Check:** `candump vcan0 | grep 18FF52FC` (can-utils) should show a frame every 20 ms. open-crank sends the crane's messages only with `--machine crane`.
- **Fix:** start open-crank's controller and SIL on the same interface as the view, as in [docs/puppet-view.md](puppet-view.md).

### `vcan0` does not exist, or `ip link add … type vcan` fails

- **Cause:** the `vcan` kernel module is not loaded, or creating an interface needs root.
- **Fix:** `sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0`. Without root, once the module is loaded, inside a network namespace of your own: `unshare -rn tests/vcan_check.sh <open-crank build> python` (the test creates `vcan0` there). On Ubuntu 24.04, AppArmor may block unprivileged namespaces: `sudo sysctl -w kernel.apparmor_restrict_unprivileged_userns=0`.

### open-crank's SIL never ends

- **Cause:** `open-crank-sil` runs until Ctrl+C; it does not stop at the scenario's `end`.
- **Fix:** stop it with Ctrl+C, or in a script with `timeout -s INT <seconds> open-crank-sil …`.

### The boom is drawn shorter than open-crank's, or the HUD says CLIPPED

- **Cause:** not a fault. This model is LTM 1400-6.1 class, boom 14.8 to 70 m; open-crank's crane is LTM 1130-5.1 class, boom 12.7 to 60 m. A boom below 14.8 m is drawn at 14.8 m and flagged; a hook hang below 2.2 m or above 140 m likewise. See [the mapping](puppet-view.md#the-mapping).

### The hook goes through the ground in the puppet view

- **Cause:** not a fault of the view. It hangs the hook at rope / reeving below the tip, as open-crank says. With the wrong `--reeving` (the bus does not carry it), or more rope than this model's tip height, the hook ends below ground.
- **Fix:** give the scenario's reeving: `--reeving N` (a trace carries it in `crane.reeving`).

### The luffing cylinder looks detached from the boom (in code that poses the model)

- **Cause:** `mj_forward` computes forces; it does not move joints to meet an equality. The cylinder is a `connect` equality.
- **Fix:** close it by geometry, as `ohm/pose.py` does (`_close_cylinder`); `tests/test_ohm.py` checks the gap at every pose.
