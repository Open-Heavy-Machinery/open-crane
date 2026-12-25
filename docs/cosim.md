# The MuJoCo crane as open-crank's peer (v0.2)

open-crane v0.2 is phase (b), cut 1, of the coupling with [open-crank](https://github.com/Open-Heavy-Machinery/open-crank): MuJoCo computes the mechanics of open-crank's crane, in lockstep with open-crank's bench, while the hydraulics, the controller and its load moment limiter stay open-crank's. This page says how to run it, what the model is, what crosses the link, how the view draws it, and what the tests measured.

## Running it

```bash
source .venv/bin/activate                                 # set up as in the README
python ohm_view.py --state udp &                          # optional: the view, listening on localhost
<open-crank>/build/open-crank-run --machine crane_mj <open-crank>/scenarios/crane_mj/slew_stop_sway.csv \
    --peer "python $PWD/ohm_cosim.py" --trace sway.csv
```

open-crank (v1.1 or later) starts `ohm_cosim.py` itself: `--peer` is the command, run with `sh -c`. Every open-crank runner takes it (`open-crank-run`, `-sil`, `-accept`, `-accept-loop`); its CI job `crane_mj` runs this repository at a pinned commit. `ohm_cosim.py`'s own options:

| Option | Default | What it does |
|---|---|---|
| `--state-port N` | 47820 | the UDP port on localhost the state goes to each step; 0 sends none |
| `--record FILE` | none | also writes each state datagram to FILE, for `ohm_view.py --state FILE` |

To replay a recorded run: `python ohm_view.py --state run.ohms` (a window at 1×, Space pauses) or `--headless --log poses.csv [--frames DIR]`.

## The model: `boom60.xml`

`gen_boom60.py` writes it; edit the generator, not the XML (`gen_boom60.py --check` says whether they agree). Every figure of its shape is read from open-crank's `profiles/cranes/boom60.yml`, copied to [`ohm/vendor/`](../ohm/vendor/SOURCES.md) from open-crank `v1.0.0` and pinned by SHA-256, so the controller's calibration (`MC_CRANE`, boom60) fits it by construction. The look (carrier, superstructure, materials, sky) is `gen_crane.py`'s, imported and not changed.

| Part | In the model | From `boom60.yml` |
|---|---|---|
| Carrier | fixed to the ground, no joint | (v0.2 leaves the outriggers and tipping out) |
| Superstructure | a hinge about the slewing axis, inertia about it 200 000 kg·m², friction loss 20 kN·m | `base_inertia_kgm2`, `slew_friction_knm` |
| Boom | luffing hinge 3.0 m high and 1.0 m behind the slewing axis, 1.2° to 82° | `pivot_height_m`, `pivot_offset_m`, `luff_min_deg`, `luff_max_deg` |
| Sections | a base and five telescopic sections, 12.7 to 60 m; sections 2 to 5 follow section 1 by equality constraints, so the actuator drives a fifth of the extension; friction loss 20 kN | `boom_min_m`, `boom_max_m`, `tele_friction_kn` |
| Masses | 25 t: the base 1/3, each section 2/15, every centre of mass at 0.4 × 12.7 m in its own frame, so the boom's CG is at 0.4 of its length at every extension | `boom_mass_t`, `boom_cg_frac` |
| Hook | a ball joint at the boom's head and a slide down it (the hang); its mass is `crane.hook_t`, set each step | |
| Rope | a one-sided tendon `hang − drum ≤ 0` to a drum slide (the hang in metres of one fall, 2 m to 250 m / falls), so the hook can rest on the ground with the rope slack | `hook_min_hang_m`, `rope_max_m` |

**The actuators.** Each movement (the drum, luffing, section 1, slewing) is a velocity actuator whose force MuJoCo clamps to the limit the bench sends each step, so a stall against relief happens in the physics. Its control, set each 2 ms substep, is a speed with a position correction:

    ctrl = v + ω (x − q),   x += v dt        force = kv (v − q̇) + kv ω (x − q),   ω = 10 1/s

where x is where the movement should be: the oil a hydraulic motor's flow sends holds a position. While the force is at its limit, x follows q, so nothing winds up. The gains (`kv`: hoist 1e6, luff 5e7, tele 5e6, slew 1e7) are the stiffest that stay stable at 2 ms with these masses; a hundred times stiffer, a static load diverged within 3 s. At a pose (`set_pose`), each actuator's x starts offset by the force that holds the crane still, from MuJoCo's own bias forces, so a run starts at rest; a hook resting on the ground is left out of the boom's load.

**The brake valve.** A movement that raises its load and meets its limit stops: the load is held where it is, up to 1.5 times the limit (open-crank's `OC_EXTERNAL_HOLD_FACTOR`, there times relief), rather than run back. The force answered is then above the limit, so open-crank sees the pressure above relief, stalls the movement and sends its holding limit from the next step on.

## The link

open-tick v0.6.0's lockstep co-simulation (`ohm/vendor/otk_cosim.py`, pinned; the protocol is open-tick's `docs/cosim-protocol.md`): the bench starts the peer with the link's socket, both declare the step (10 ms) and the values' names, and then the bench sends one STEP per bench step and waits for the REPLY. The peer advances exactly five MuJoCo steps of 2 ms per STEP and reads no clock: a run is as deterministic as MuJoCo's arithmetic.

The values are open-crank's `OC_LOAD_EXTERNAL` (`sim/runtime/include/opencrank/runtime/load.h`), in `ohm/mj_crane.py`'s `TO_PEER` and `TO_BENCH`:

| To the peer | | To the bench | |
|---|---|---|---|
| `hoist.speed_m_s`, `hoist.fmax_n` | a single line's, > 0 raising the hook | `rope_m`, `luff_rad`, `boom_m`, `slew_rad` | the positions |
| `luff.speed_rad_s`, `luff.fmax_nm` | > 0 raising the boom | `hoist.speed_m_s`, `luff.speed_rad_s`, `tele.speed_m_s`, `slew.speed_rad_s` | the speeds |
| `tele.speed_m_s`, `tele.fmax_n` | > 0 extending | `hoist.force_n`, `luff.torque_nm`, `tele.force_n`, `slew.torque_nm` | the actuators' forces (the pull of a single line) |
| `slew.speed_rad_s`, `slew.fmax_nm` | > 0 anticlockwise from above | `hook.dx_m`, `hook.dy_m` | the hook's offset from the head: along the boom, across it (> 0 left) |
| `hook_t`, `reeving` | the hook's mass, the falls | `hook.z_m` | the hook's height |
| `pose.rope_m`, `pose.luff_deg`, `pose.boom_m`, `pose.slew_deg` | the pose to start from, set at step 0 and on each change | | |

The peer turns a single line's rope into the hang with the falls, and the boom's length into a fifth for section 1, and back. It writes each actuator's control itself: none of `crane_core.py`'s ramps, LMI or sway assist run.

## The state and the view

After each REPLY, `ohm_cosim.py` sends the model's whole `qpos` (13 values) in one UDP datagram to `127.0.0.1`, outside the lockstep: nothing waits for it, and a datagram lost is a frame not drawn. The format (`ohm/state.py`): a header `<4sHHQ` (`OHMS`, version 1, nq, the step) and nq little-endian float64.

`ohm_view.py --state udp` (or `udp:PORT`, or a recorded file) poses `boom60.xml` from it with `mj_kinematics`, never `mj_step`, and draws the newest state that has arrived; it shows the hook's sway, which the bus does not carry. `ohm/state.py` and `ohm_view.py` have no call that sends (a test). `--log` writes one row per pose with the kernel's receive time.

## Tests and measurements

`tests/test_cosim.py` (CI on Ubuntu 22.04 and 24.04; `OHM_TEST_OUT=DIR` keeps its recorded run) checks ROADMAP v0.2's criteria. Its tolerances are written in the test, before measuring.

| Criterion | Check | Measured on `david-asus` (2026-12-07) |
|---|---|---|
| 1. Shape | pivot, boom length, elevation, the boom's mass and CG at 12.7, 36.35 and 60 m; ranges; inertia; the carrier fixed. 0.01 m, 0.01°, 0.5 % | every one within 1e-4 of `boom60` |
| 1. Originals | `drive_crane.py`, `crane_core.py`, `gen_crane.py`, `crane.xml` as at v0.1.0 (SHA-256) | unchanged; since 2026-12-25, `drive_crane.py` has one approved line more, the MuJoCo version check |
| 2. Static load | held still 2 s at five poses (2 to 40 t, 1 to 8 falls, 30° to 75°, 15 to 60 m): open-crank's limiter's load from the luffing moment within 2 % of `hook_t` | worst +0.33 % (2 t on 60 m); the others within 0.05 % |
| 3. Sway | after a slew stops, the period within 5 % of 2π√(hang/g), at 10 and 25 m | +0.99 % and +0.29 % |
| 4. `--state` | a run paced at 10 ms: the view receives every state and poses at least 95 %, pose for pose as the replay of its `--record` file | 600 of 600 received and posed; identical to the replay; lag p99 1.6 ms |
| 5. Real-time factor | 600 steps driven through the link by a bench in Python, at least 10× | 40 to 52×; CI 38.6× (22.04) and 68.1× (24.04) |
| 6. Determinism | two runs identical; the run's SHA-256 printed | identical; `5ccdddc4…ba84` |

Through open-crank's bench (`open-crank-run --machine crane_mj`, the controller and the peer's start included), a scenario runs at 30 to 43× real time on `david-asus` (`all_four_heavy`, `movements_light`, `slew_stop_sway`).

**Determinism across machines** (criterion 6, a finding, not a requirement). The same run's states have the same SHA-256, `5ccdddc4b99530142b9c274cfeaef28d0e81950fd41e6fde207fe1f84d70ba84`, on `david-asus` (Ubuntu 22.04, CPython 3.10), on CI's Ubuntu 22.04 (3.10) and on CI's Ubuntu 24.04 (3.12), all x86_64 with MuJoCo 3.17.0 and NumPy 1.26.4 from the lock. Through open-crank, its CI's eight `crane_mj` traces on Ubuntu 24.04 are identical byte for byte to the reference recorded on `david-asus` ([open-crank run 47844115857](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47844115857)). Other CPUs (ARM) and other MuJoCo builds are not measured.

**What open-crank's acceptance found** with this crane (open-crank's `docs/acceptance.md`, "The crane with MuJoCo"): a load swinging behind the head while the boom luffs down makes the luffing cylinder read about 2 % under the load, so the limiter stops the boom at 53.3° instead of before 54°; and the slack rope of a load on the ground keeps it there while the limiter stops the hoist at 100 %. Two of open-crank's criteria were rewritten for it, by the maintainer's decision.

## Limits

- The boom is rigid and the carrier fixed: no deflection, no outriggers, no tipping (after v0.3, deferred by the maintainer).
- The rope is a one-sided constraint (`solreflimit` 5 ms), not an elastic line; its stretch is not modelled. Its drawn line (`rope_look`) is only the look.
- The brake valve holds up to 1.5 times the limit, an estimate, as open-crank's factor is.
- The peak of the cylinder's pressure when a movement stops depends on the actuators' gains, which are a choice for stability at 2 ms, not a hydraulic model.
- The model is `boom60`'s class (LTM 1130-5.1), not this repository's LTM 1400-6.1 (`crane.xml`); v0.5 brings that one to its published specifications.
