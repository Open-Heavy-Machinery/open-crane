# The puppet view (v0.1, phase a)

`ohm_view.py` poses open-crane's model from the crane that [open-crank](https://github.com/Open-Heavy-Machinery/open-crank) simulates and controls, live from the CAN bus or from one of open-crank's traces. It only listens: it sends no frame and runs no physics. What it draws is what open-crank's bench computed.

open-crane stays usable on its own: `drive_crane.py`, with its own LMI, sway assist, ballast and slings, is the default way to use it and does not need open-crank. The puppet view is an optional layer on top (see [The boundary](#the-boundary)).

## Running it

```bash
source .venv/bin/activate   # set up as in the README

# replay a trace at 1x (Space pauses)
python ohm_view.py --trace tests/data/movements_light.trace.csv.gz

# live, from open-crank's SIL on a virtual bus (open-crank's "Running on a virtual CAN bus")
python ohm_view.py --can vcan0 --reeving 1

# headless, for tests and logs: one row per pose
python ohm_view.py --trace t.csv --headless --log poses.csv
python ohm_view.py --can vcan0 --headless --duration 40 --log poses.csv
MUJOCO_GL=egl python ohm_view.py --trace t.csv --headless --frames frames/ --frame-every 100
```

Window: left drag orbits, right drag pans, the wheel zooms, Tab hides the HUD, Esc quits. `--duration S` closes the window after S seconds and prints the frames per second, and `--screenshot PNG` saves the last frame with its HUD. `--selftest` drives every input callback once (both drags, the wheel, Tab and Space), checks that the camera moved, and closes after 5 s; CI runs it under `xvfb-run`.

## What it reads

From open-crank's messages, as [docs/bus-interface.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.0.0/docs/bus-interface.md) defines them at `v1.0.0` (open-crank's stable API from 1.0.0). The decoder is [`ohm/codec.py`](../ohm/codec.py):

| Message | Identifier | Period | What the view takes |
|---|---|---|---|
| OC_CRANE_SENSORS | `0x18FF52FC` | 20 ms | slewing angle, luffing angle, boom length, rope paid out |
| OC_CRANE_VALVES | `0x0CFF5127` | 10 ms | the load moment limiter's utilisation and state |
| EEC1 | `0x0CF00400` | 10 ms | engine A's speed (the engine that turns the crane's pump) |

`--can` uses Python's own `AF_CAN` socket (no `python-can`), with a receive filter for those three PGNs, and keeps the kernel's receive time of each frame (`SO_TIMESTAMP`). `--trace` reads `crane.slew_deg`, `crane.luff_deg`, `crane.boom_m`, `crane.rope_m`, `crane.reeving`, `rpm` and `crane.lmb_pct`.

## The mapping

The two cranes are not the same: this model is LTM 1400-6.1 class (boom 14.8 to 70 m), open-crank's `boom60` is LTM 1130-5.1 class (boom 12.7 to 60 m, luffing 1.2° to 82°). [`ohm/pose.py`](../ohm/pose.py):

| open-crank | open-crane | Limit |
|---|---|---|
| slewing angle φ, anticlockwise seen from above | joint `slew`, same sign and zero | none |
| luffing angle θ above the horizontal | joint `luff` | the joint's range, −1.15° to 83.0°; boom60's whole range fits |
| boom length L | each of `tele1`…`tele6` = (L − 14.8 m) / 6 | 0 to 9.2 m each: a boom shorter than 14.8 m is drawn at 14.8 m and flagged **clipped** |
| rope paid out R, reeving n | the hook block hangs R / n below the boom tip | the hoist's 2.2 to 140 m, flagged when clipped |

- **The reeving is not on the bus.** Live, it is `--reeving` (default 1). A trace carries it in `crane.reeving`.
- **The luffing cylinder** is a `connect` equality in the model. `mj_forward` does not move joints to meet an equality, so the view turns the barrel and extends the rod by geometry. The tests check it stays closed (below 1 µm) at every pose.
- **Criteria are on the joints, not on the radius.** The two cranes' pivots differ, so the radius drawn is not boom60's `crane.radius_m`.

## Limits

- **No physics in puppet mode.** The view writes joint positions and calls `mj_forward`. It never calls `mj_step`, so open-crane's own LMI, ramps and sway assist do not run. The load moment limiter shown is open-crank's: its state from OC_CRANE_VALVES live, its utilisation from `crane.lmb_pct` in a trace.
- **The hook hangs straight down** under the boom tip: open-crank's crane has no hook sway, and the view adds none. The hook can go through the ground when open-crank's rope is paid out further than this model's tip height.
- **Stale:** the HUD says STALE when the last OC_CRANE_SENSORS is older than 100 ms (five of its periods), and the pose stays at the last frame.
- **The carrier** stays as the model's `work` keyframe, on its outriggers. open-crank does not model the carrier.

## The boundary

open-crane's core (`crane_core.py`, `drive_crane.py`, `gen_crane.py`, `test_crane.py`) does not import the OHM adapter (`ohm/`, `ohm_view.py`) or open a socket. The adapter imports the core's model, never the other way round, and has no call that sends. `tests/test_ohm.py` checks both on every CI run (the maintainer's decision of 2026-12-07).

## Tests

| Test | What it checks | Where |
|---|---|---|
| `tests/test_ohm.py` | the codec on hand-made frames and on open-crank's own; replay of every row (criterion 1); stale (criterion 3); the boundary; the headless CLI; `tools/measure_view.py` | CI, every push |
| `tests/vcan_check.sh` | passive on a quiet bus; stale from the kernel's receive times; open-crank's trace byte-identical with the view attached (criterion 4); the view's poses frame by frame against the trace (criterion 2) | CI's `vcan` job, in `unshare -rn`, against open-crank `v1.0.0` built there |
| `tools/measure_view.py` | criterion 5's figures from a live run's files: the lag's p99 and the window's frames per second against their thresholds, the gaps, the clipped poses ([how to run it on the board](measurements/README.md#criterion-5-the-puppet-view-on-the-board)) | by hand, on the bench; `tests/test_ohm.py` checks it on made-up logs |
| `tools/fixtures.py --check` | the fixtures in `tests/data/` equal a fresh run of open-crank `v1.0.0` | CI's `vcan` job |

`tests/vcan_check.sh` needs the `vcan` kernel module loaded on the host. Inside `unshare -rn` it needs no root: `unshare -rn tests/vcan_check.sh <open-crank build> python`.

**A known flake of the byte-identical check** (found on 2026-12-07, [run 47843685361](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47843685361), attempt 1; the rerun passed). `open-crank-sil` is paced by the wall clock and the controller is another process: when a step wakes late, a controller frame sent near a step's boundary is read one step earlier or later, and the two runs part from there (that run: 11.20 s, the controller's frames read in step 11.20 in run A and in step 11.21 in run B, 2680 of 3801 rows different after it). The listener did not cause it. Since 2026-12-25 the check tells the two apart: when the traces part, it looks in both frame logs for a controller frame that was read in another step, with the same data, before that point. If there is one, it says which, and `tests/vcan_check.sh` repeats both runs, three tries at most, and then fails as INVALID. If there is none, it fails at once.
