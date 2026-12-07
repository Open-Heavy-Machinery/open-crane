# Roadmap

open-crane is the MuJoCo crane of the Open Heavy Machinery family. Its first job in the family is to show the machine that [open-crank](https://github.com/Open-Heavy-Machinery/open-crank) simulates and controls, moving in real time from what is on the CAN bus. Later it computes physics that goes back to open-crank's engines. **There are no dates:** a milestone is done when its exit criteria are met.

## At a glance

| Version | Theme | Status |
|---|---|---|
| Sandbox | The drivable crane, its LMI and the pick-and-place demo (this repository's first files) | done |
| **v0.1** | Phase (a): the puppet view. open-crank's crane, posed in MuJoCo from the bus or from a trace | done, [`v0.1.0`](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.1.0) (2026-12-07): built and tested in CI ([docs/puppet-view.md](docs/puppet-view.md)), and on the board ([evidence](docs/measurements/2026-12-07-board-view/)) |
| Phase (b) | Co-simulation: MuJoCo's crane returns torque to open-crank's engine through its load port | *(planned)*, design to come |

## v0.1: the puppet view (phase a)

**Goal.** See open-crank's crane move in MuJoCo, live or replayed, with nothing in the loop changed. MuJoCo draws what open-crank's bench computes and does no physics of its own for the crane's joints.

**What it reads.**
- **The live bus** (`vcan` or a real CAN interface), listening only. From open-crank's own messages ([bus-interface.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.0.0/docs/bus-interface.md), part of its stable API since `v1.0.0`):
  - OC_CRANE_SENSORS (every 20 ms): the slewing angle, the luffing angle, the boom's length and the rope paid out;
  - OC_CRANE_VALVES (every 10 ms): the load moment limiter's state and utilisation;
  - EEC1: engine A's speed.
- **A trace CSV** from open-crank (`crane.slew_deg`, `crane.luff_deg`, `crane.boom_m`, `crane.rope_m`), replayed at 1×.

No new transport and no new contract: the bus is the contract, and open-tick does not change.

**In scope.**
- A viewer with the two sources. It sets the model's slew, luff and telescope joints and the hook block's position from open-crank's values, and never steps the physics in this mode.
- A small codec for those three messages, with vectors from open-crank's codec tests.
- The mapping, written down. This model is an LTM 1400-6.1-class crane (boom 14.8 to 70 m); open-crank's crane is LTM 1130-5.1 class (boom 12.7 to 60 m, luffing 1.2° to 82°). Every pose fits except a boom shorter than 14.8 m, which is clipped and flagged. The hook hangs at the rope over the reeving, given as `--reeving` because the bus does not carry it.
- A HUD: the source, the age of the last sensor frame (stale from 100 ms), the four joints, the clipped flags, the engine's speed, and the limiter's state.
- A headless mode for the tests.
- A reproducible installer: everything in `~/.cache/open-crane/`, its own venv, every dependency pinned by SHA-256, the Python range checked, no sudo.
- CI for this repository.

**Out of scope.** Phase (b); the model's own physics driven by the valves; a model shaped like open-crank's crane; reeving on the bus; any change to open-crank, open-tick or open-rig code. `drive_crane.py`, `crane_core.py`, `gen_crane.py` and `crane.xml` are not changed by v0.1.

**Exit criteria.**
- [x] 1. **Replay (CI, headless):** with open-crank `v1.0.0`'s `movements_light` trace, at every row the posed slew, luff, boom length and hook hang equal the trace's within 0.01° and 0.01 m. Rows below 14.8 m are flagged as clipped. *`tests/test_ohm.py`: 3600 rows, worst 1.4e-14° and 7.1e-15 m; the trace's boom stays above 40 m, so the clipping is checked on a pose of the test's own ([run 47742113710](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47742113710)).*
- [x] 2. **Live on `vcan` (CI):** `open-crank-sil` runs a `crane` scenario; the viewer's poses match the trace within OC_CRANE_SENSORS' resolution (0.01°, 0.025°, 0.02 m, 0.1 m) on at least 99 % of frames. *`tests/vcan_check.sh` with `movements_light`: 1900 of 1900 poses within the resolution; lag from the kernel's receive time to the pose p99 1.31 ms on CI's `vcan` ([run 47742113710](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47742113710)).*
- [x] 3. **Stale:** when the sender stops, the viewer flags it within 100 ms plus one period (a test). *`tests/test_ohm.py`, and live on `vcan` from the kernel's receive times: raised 100.3 ms after the last frame ([run 47742113710](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47742113710)).*
- [x] 4. **Passive:** the viewer sends no frame (a test), and open-crank's traces are byte-identical with it attached. *On a quiet `vcan`, 0 frames with the viewer alone; `movements_light`'s 3600 rows byte-identical with and without it; no call that sends in `ohm/` or `ohm_view.py` ([run 47742113710](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47742113710)).*
- [x] 5. **On the board:** open-crank's `crane_l2` on a real bus, with two NUCLEO-G431KBs and the Tang Nano 20K; the view follows; the lag from a frame's kernel timestamp to its pose is below 50 ms at p99, at 30 frames per second or more. Evidence in `docs/measurements/`. *`crane_l2/hoist_and_slew_heavy` with open-crank `v1.0.0`, two runs, 12 of 12 criteria each: 1150 of 1150 poses, lag p99 28.68 and 24.42 ms, 34.5 and 40.5 fps on a laptop's integrated GPU, no gap above 100 ms ([docs/measurements/2026-12-07-board-view/](docs/measurements/2026-12-07-board-view/)). The frame rate is the narrow margin.*
- [x] 6. **The installer** meets the rules above, and CI is green on a clean machine. *`tools/install.sh` and `tools/requirements.lock` ([#2](https://github.com/Open-Heavy-Machinery/open-crane/pull/2)), CPython 3.10 to 3.12, CI on Ubuntu 22.04 and 24.04.*
- [x] 7. **Docs:** the README and this ROADMAP, with the limits: the two crane classes, the clipping, `--reeving`, no physics in puppet mode. *The README's section "With open-crank: the puppet view" (added with the maintainer's permission) points to [docs/puppet-view.md](docs/puppet-view.md): the mapping, the limits, the boundary and the tests.*

## Phase (b): co-simulation *(planned)*

MuJoCo's crane computes physics that goes back to open-crank: the torque on engine A, through open-crank's load port ([ARCHITECTURE §4.6](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.0.0/ARCHITECTURE.md), "What an external physics engine would need from the port"). It gets a design of its own after v0.1. Already known:
- **This model has no hydraulics.** Its actuators are velocity servos; there is no pump, flow or pressure, so nothing yet gives a torque on an engine's shaft. A hydraulic layer is needed first.
- **A lockstep exchange** at open-crank's 10 ms step: open-tick owns the bridges, so the exchange is open-tick's, pulled by an open-crank milestone.
- **Determinism:** one scripted run gave the same state hash in two processes on one machine (MuJoCo 3.17.0, 2026-12-07). Whether it holds across machines is not measured.
- **SIL at a fixed step first.** The board only if a design shows it fits the hard loop's budget.

## Later, not numbered

- A model shaped like open-crank's crane, so that its radius matches too.
- The view in a browser, with primitive shapes (open-rig) and a live bridge (open-tick's Track V): deferred by the maintainer until after v0.1, not dropped.
