# Roadmap

open-crane is the MuJoCo crane of the Open Heavy Machinery family. Its first job in the family is to show the machine that [open-crank](https://github.com/Open-Heavy-Machinery/open-crank) simulates and controls, moving in real time from what is on the CAN bus. Later it computes physics that goes back to open-crank's engines. **There are no dates:** a milestone is done when its exit criteria are met.

## At a glance

| Version | Theme | Status |
|---|---|---|
| Sandbox | The drivable crane, its LMI and the pick-and-place demo (this repository's first files) | done |
| **v0.1** | Phase (a): the puppet view. open-crank's crane, posed in MuJoCo from the bus or from a trace | done, [`v0.1.0`](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.1.0) (2026-12-07): built and tested in CI ([docs/puppet-view.md](docs/puppet-view.md)), and on the board ([evidence](docs/measurements/2026-12-07-board-view/)) |
| **v0.2** | Phase (b), cut 1: open-crank's crane in MuJoCo, in lockstep with its bench (SIL, CI) | done, [`v0.2.0`](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.2.0) (2026-12-08): [#6](https://github.com/Open-Heavy-Machinery/open-crane/pull/6), with open-crank [`v1.1.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.1.0) ([docs/cosim.md](docs/cosim.md)) |
| **v0.3** | Phase (b), cut 2: the controller's board on a real bus against MuJoCo in real time, the demo | done, [`v0.3.0`](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.3.0) (2026-12-08): [#8](https://github.com/Open-Heavy-Machinery/open-crane/pull/8), with open-crank [#95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95); measured on the board ([evidence](docs/measurements/2026-12-08-board-cosim/)) |
| **v0.4** | The virtual cab: operate open-crank's crane from a page, with the instruments a cab shows, as a node of its own on the bus | done, [`v0.4.0`](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.4.0) (2026-12-08): [#11](https://github.com/Open-Heavy-Machinery/open-crane/pull/11), with open-crank [`v1.2.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.2.0); on `vcan` in CI ([docs/cab.md](docs/cab.md)); `v0.4.1` (2026-12-09): [#18](https://github.com/Open-Heavy-Machinery/open-crane/pull/18), the demo's frictions (bus down, one page in control, controller lost, the board's steps), with open-crank [`v1.3.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.3.0); `v0.4.2` (2026-12-22): [#23](https://github.com/Open-Heavy-Machinery/open-crane/pull/23), `tools/try.sh`, the cab and MuJoCo's crane in one command, for OHM 1.0; `v0.4.3` (2026-12-25): [#24](https://github.com/Open-Heavy-Machinery/open-crane/pull/24), a standard `.venv` instead of `tools/install.sh` |
| v0.5 | This model brought to the LTM 1400-6.1's published specifications | *(planned)*, design to come |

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

MuJoCo computes the crane's mechanics and open-crank turns them into torque on engine A, through its load port ([ARCHITECTURE §4.6](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.0.0/ARCHITECTURE.md), "What an external physics engine would need from the port"). Designed with the maintainer on 2026-12-07. Its parts:
- **open-crank v1.1** adds a machine whose crane joints MuJoCo alone owns, with an external load kind. The hydraulics (the pump, the flow sharing, relief, the torque on the engine) stay in open-crank's C; MuJoCo gets only mechanics: per movement, a velocity target and a force limit (relief times the movement's displacement, so a stall against relief is physical), and it returns positions, velocities and forces. open-crank's machine `crane`, its controller and its embedded API do not change.
- **open-tick v0.6** carries the exchange: a lockstep link over a local socket, with a Python reference peer. open-crank's bench owns time; this repository's peer advances exactly 10 ms (5 MuJoCo steps of 2 ms) per exchange and reads no clock. Measured before designing it: a round trip of 4.5 µs at p50 between two processes, against 420 µs for 10 ms of this model.
- **This repository** gives the peer and a model shaped like open-crank's crane (`boom60`, LTM 1130-5.1 class), so that open-crank's load moment limiter, calibrated for `boom60`, reads it correctly. `drive_crane.py`, `crane_core.py`, `gen_crane.py` and `crane.xml` do not change: the peer sets the actuators directly, so `crane_core`'s ramps and its own LMI do not run.

### v0.2: cut 1, lockstep in SIL

**Status:** done, released as `v0.2.0` (2026-12-08): [#6](https://github.com/Open-Heavy-Machinery/open-crane/pull/6). All seven exit criteria are met. Stated limits: the boom is rigid and the carrier fixed; the actuators' gains are a choice for stability at 2 ms, not a hydraulic model; the brake valve's 1.5 is an estimate; determinism across machines is measured on x86_64 only ([docs/cosim.md](docs/cosim.md#limits)).

**In scope.**
- A generator for the `boom60`-shaped model, with this crane's look: pivot 3.0 m high and 1.0 m behind the slewing axis, boom 12.7 to 60 m, luffing 1.2° to 82°, boom 25 t with its centre of gravity at 0.4 of its length, slew friction from `boom60`'s parameters. The carrier is fixed to the ground.
- The peer (`ohm_cosim.py`, name settled when building): it loads the model, answers open-tick's link, and publishes its full state each step over UDP to localhost, outside the lockstep, without waiting for anyone.
- A third source for the view, `--state`, listening only, which shows the hook's sway that the bus does not carry; it also replays a recorded state headless.
- Determinism: two runs byte-identical on one machine; against a reference trace, the same verdicts and the columns within a tolerance written before building. MuJoCo pinned by SHA-256. Across machines: measured and recorded.

**Exit criteria.**
- [x] 1. The model matches `boom60`'s geometry and masses within stated tolerances (a test). `drive_crane.py`, `crane_core.py`, `gen_crane.py` and `crane.xml` are unchanged. *`tests/test_cosim.py` 0 and 1: pivot, lengths, elevation, the boom's 25 t and its CG at 0.4 of its length at 12.7, 36.35 and 60 m, within 0.01 m, 0.01° and 0.5 %; the four files' SHA-256 as at v0.1.0 ([run 47843685361](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47843685361)).*
- [x] 2. With the hook at rest, the pressure from MuJoCo's luffing force gives open-crank's limiter the load within 2 % of the hook's mass at the poses tested. *Five poses, 2 to 40 t: worst +0.33 % (2 t on a 60 m boom), the others within 0.05 %.*
- [x] 3. After a slew stop with a load, the hook's swing is recorded, and its period is within 5 % of 2π√(hang/g). *+0.99 % at 10 m and +0.29 % at 25 m of hang; through open-crank, `crane.hook_dy_m` in `slew_stop_sway`'s trace (up to 3.05 m).*
- [x] 4. `--state`: the view follows the peer and sends nothing; a headless replay in CI. *A paced run: 600 of 600 states received and posed, identical pose for pose to the replay of its `--record` file, lag p99 1.1 ms on CI; no call that sends in `ohm/state.py` or `ohm_view.py`; CI draws the replay in a window (xvfb) and with EGL ([run 47843685361](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47843685361)).*
- [x] 5. The real-time factor is measured in CI and on the maintainer's machine: at least 10× in SIL. *The peer through the link: 40 to 52× on `david-asus`, 38.6× (Ubuntu 22.04) and 68.1× (24.04) on CI; a whole `open-crank-run --machine crane_mj`, 30 to 43× on `david-asus` ([docs/cosim.md](docs/cosim.md#tests-and-measurements)).*
- [x] 6. Determinism across machines measured and recorded. *The same run's states have one SHA-256 on `david-asus` and on CI's Ubuntu 22.04 and 24.04 (x86_64, MuJoCo 3.17.0); open-crank's eight `crane_mj` traces on CI are identical byte for byte to the reference from `david-asus` ([open-crank run 47844115857](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47844115857)). ARM and other MuJoCo builds are not measured.*
- [x] 7. The installer meets the rules of v0.1, and CI is green on a clean machine; README, this ROADMAP and `docs/cosim.md`. *No new dependency: the lock is unchanged and checked against PyPI (`update_lock.py --check`); CI green on Ubuntu 22.04 and 24.04 ([run 47843685361](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47843685361)). The README's section "With open-crank: the MuJoCo crane as its peer" points to [docs/cosim.md](docs/cosim.md).*

### v0.3: cut 2, the board against MuJoCo in real time

**Status:** done, released as `v0.3.0` (2026-12-08): [#8](https://github.com/Open-Heavy-Machinery/open-crane/pull/8). All four exit criteria are met, measured on 2026-12-08 ([evidence](docs/measurements/2026-12-08-board-cosim/)). The runner is `open-crank-accept`, not `open-crank-sil`: it is the one that grades a device under test on the bus. Criterion 1 needed open-crank [#95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95), on its `main` after `v1.1.0`: on a real bus, Z6 compared the board's utilisation with sensors it could not yet have read. The demo recording was not made; it is the maintainer's choice.

**In scope.** open-crank's Level 1 controller board (`demo-crane`) on a real CAN bus, against `open-crank-sil` paced at the 10 ms step with this repository's peer. The Tang Nano 20K's 1 ms hard loop is not in it. A step of MuJoCo costs about 0.42 ms of the 10 ms.

**Exit criteria.**
- [x] 1. The scenarios chosen pass their acceptance files with the board on the bus. *All eight `crane_mj` scenarios, 101 of 101 criteria, with open-crank #95. At open-crank `1df0366`, four failed only Z6; that series is kept, with the offline analysis.*
- [x] 2. Each step's lateness, per run: p99 below 1 ms, max below 10 ms. *p99 0.218 to 0.247 ms, max 0.297 to 2.560 ms; 0 to 3 steps over 1 ms per run (`tools/measure_lateness.py`).*
- [x] 3. The view, from `--state`, at 30 frames per second or more on the maintainer's machine, lag p99 below 50 ms (as v0.1). *115.6 to 133.7 fps on a 144 Hz display; lag p99 8.81 to 9.80 ms, max 12.00 ms; no gap above 100 ms.*
- [x] 4. Evidence in `docs/measurements/`. *[2026-12-08-board-cosim/](docs/measurements/2026-12-08-board-cosim/): both series, every file with its md5, serials masked; the procedure in [docs/measurements/README.md](docs/measurements/README.md#v03-the-board-against-mujoco-in-real-time), with `tools/board_cosim.sh`. What Level 2 will have to resolve (the 10 ms step against the 1 ms hard loop) is written there.*

**Out of phase (b).** The LTM 1400-6.1 (v0.5); a configurable calibration in open-crank's controller; the Tang and Level 2 in the loop with MuJoCo; the carrier on its outriggers with contact and tipping (after v0.3, deferred by the maintainer, not dropped); tipping fed back into the limiter.

## v0.4: the virtual cab

**Status:** done, released as `v0.4.0` (2026-12-08): [#11](https://github.com/Open-Heavy-Machinery/open-crane/pull/11), with `ohm_cab.py`, its page and [docs/cab.md](docs/cab.md). All six exit criteria are met on `vcan`, against open-crank `v1.2.0`'s free operation, with `crane` and with `crane_mj` and this repository's peer ([run 47993298216](https://github.com/Open-Heavy-Machinery/open-crane/actions/runs/47993298216)). On the board, the demo's own session follows. **`v0.4.1`** (2026-12-09, a patch): the frictions the demo found on the board, [#18](https://github.com/Open-Heavy-Machinery/open-crane/pull/18). The page shows "bus down" and the cab reopens its socket; one page has the controls; "controller lost"; the view's frame rate on Ctrl+C; the steps "On the board" in [docs/cab.md](docs/cab.md#on-the-board); and `tools/held_cut.py`. **`v0.4.2`** (2026-12-22, a patch): [#23](https://github.com/Open-Heavy-Machinery/open-crane/pull/23), `tools/try.sh`, which sets up open-crank `v1.3.0` and this repository's Python in `~/.cache/open-crane` without sudo and starts the controller, the cab and the free run with MuJoCo's crane; part of [OHM 1.0](https://github.com/Open-Heavy-Machinery/.github/blob/main/releases/ohm-1.0.md). **`v0.4.3`** (2026-12-25, a patch): [#24](https://github.com/Open-Heavy-Machinery/open-crane/pull/24) installs with a standard virtual environment (`.venv` and `requirements.txt`) instead of `tools/install.sh`, and [#25](https://github.com/Open-Heavy-Machinery/open-crane/pull/25) stops `drive_crane.py` with a message if Python loads another MuJoCo.

**Goal.** A person operates open-crank's crane as from a cab: levers, a hand throttle and a fault reset on a page, and the instruments a real cab shows, all through the CAN bus. It is the first cut of the maintainer's demo: a person operates the crane, its controller is a real board on a real bus, its mechanics are MuJoCo's, and when the load is too much the board's load moment limiter stops the movement. It needs open-crank [`v1.2.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.2.0), whose free operation (`--cab`) leaves the levers to another node and grades the run on what holds whatever the operator does ([acceptance.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.2.0/docs/acceptance.md#free-operation-v12)).

**The boundary.** Any CAN node that speaks open-crank's documented messages can operate the crane. The cab is one such node, and it needs nothing from open-crank's `portable/`. It uses no message of its own: OC_CRANE_LEVERS and OC_OPERATOR out, and only what the bus already carries in ([bus-interface.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.2.0/docs/bus-interface.md)).

**In scope.**
- **The node:** one Python process (`ohm_cab.py`, name settled when building), on the bus through SocketCAN, at a source address of its own.
  - **The address** comes from J1939's preferred-address table. It must not be the bench's (`0xFC`), the controller's (`0x27`) or an engine's (`0x00`, `0x01`).
  - **What it sends:** OC_CRANE_LEVERS (four axes) and OC_OPERATOR (the hand throttle and the fault reset), every 20 ms.
  - **When the page goes quiet** (no heartbeat for 150 ms), it sends neutral levers and no fault reset; with one 20 ms period, they are on the bus within criterion 2's 200 ms. When the process closes it stops sending, and the controller already counts levers older than 200 ms as 0.
- **The page:** served on `localhost` only. The state reaches the page by Server-Sent Events and the controls come back by POST, all with Python's standard library.
  - **Controls:** four sliders and keyboard keys for the two master switches. A held key ramps to full and returns to 0 when released. Also the hand throttle and the fault reset.
  - **Instruments, from the bus only:**
    - engine speed (EEC1), coolant temperature (ET1) and oil pressure (EFL/P1);
    - the DM1 amber and red lamps;
    - the LMI's utilisation bar, with the warning at 90 % and the cut at 100 % with a buzzer, taken from the controller's own state in OC_CRANE_VALVES;
    - load, radius, the boom's angle and length, slew and rope (OC_CRANE_SENSORS);
    - each message's age, with a stale flag. Messages of 20 ms or faster are stale after 100 ms, as in the view. The slower ones are stale after three periods: ET1 3 s, EFL/P1 1.5 s, DM1 3 s. A flat 100 ms would mark ET1, sent every second, stale nine tenths of the time.
  - **The layout** follows manuals of real cabs, read and cited, with no brand's design copied. Without a citable source the figure is estimated and marked as such.
- **The view stays passive:** `ohm_view.py` and `ohm/view.py` send nothing, as v0.1's criterion 4 requires.
- **No new dependency:** the lock is unchanged, and the installer and CI work as in v0.1.

**Out of scope.**
- A key and the engine's start from the cab. In this cut the engine starts from open-crank's scenario; a key waits for a message of its own in open-crank.
- Physical controls and instruments, and the EEPROM. Both belong to the demo's second cut, which gets a design session of its own.
- A repository for the HMIs of every machine. It is in the backlog, after this cab.
- Any change to open-crank, open-tick or open-rig.
- Any change to `drive_crane.py`, `crane_core.py`, `gen_crane.py` or `crane.xml`.

**Exit criteria.**
- [x] 1. **Levers to spools:** on `vcan`, with open-crank `v1.2.0`'s free scenario and its reference controller, a slider moved in a headless test makes that spool's command in the controller's OC_CRANE_VALVES move, with the slider's sign and beyond its 0.05 % resolution, within two lever periods (40 ms) of the cab's first frame carrying it. *`tests/cab_vcan_check.sh`, measured on the bus's own receive times: each of the four levers, and slew both ways, in 9.0 to 9.3 ms on `crane` and 1.6 to 1.7 ms on `crane_mj`; the first luff step is +0.50 %. `tests/cab_browser_check.py` moves the page's slider and holds its keys in headless Chrome, and the cab sends them.*
- [x] 2. **A quiet page:** the cab sends neutral levers within 200 ms of the page's last heartbeat (a test). *Ten runs on `vcan`, 150.2 to 168.9 ms; closing the page in headless Chrome gives the same.*
- [x] 3. **Instruments:** every instrument shows the bus's value within the message's resolution. A test decodes the event stream and compares it with the frames. *40 random values per message, each within half its step. The load and the radius, which the cab computes, are within what half a step of their inputs allows. DM1's lamps match in every combination, in one frame and as a BAM. Each message is flagged stale after its own threshold. `tests/test_cab.py` also checks the cab against open-crank's own frames.*
- [x] 4. **The LMI:** a run into overload, driven by the cab's own controls, lights the warning at 90 %, then the cut and the buzzer at 100 %. *Luffing down with 20 t: on `crane`, the warning at 90.0 % and the cut at 100.0 % with the buzzer; on `crane_mj`, the warning at 90.5 % and the cut with the buzzer. In every event in the stop, the luff spool is 0. Each run, stopped with Ctrl+C, passes open-crank's 15 criteria. With MuJoCo the cut can release and return while the lever is held ([docs/cab.md](docs/cab.md#what-the-cab-showed)).*
- [x] 5. **No new dependency,** and CI green on Ubuntu 22.04 and 24.04. `ohm_view.py` and `ohm/view.py` still send nothing. *`ohm_cab.py` uses Python's standard library only, and the lock is unchanged. The CI job `cab` runs the live checks on Ubuntu 24.04, and `tests/test_cab.py` runs on both. No call that sends in `ohm/` (the cab's core included) or `ohm_view.py`.*
- [x] 6. **Docs:** the README, this ROADMAP and `docs/cab.md`. *The README's section "With open-crank: the virtual cab" points to [docs/cab.md](docs/cab.md): running it, the address, the controls and instruments, the sources and the estimates, what the cab showed, the tests and the limits.*

## Later, not numbered

- The view in a browser, with primitive shapes (open-rig) and a live bridge (open-tick's Track V): deferred by the maintainer until after v0.1, not dropped.
