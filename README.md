# Mobile crane in MuJoCo (LTM 1400-6.1 class)

A drivable 6-axle all-terrain mobile crane for MuJoCo 3.x, in the class of the
Liebherr LTM 1400-6.1. You can drive it, set it up on its outriggers, slew,
luff, telescope and hoist, and pick up a 12 t container with slings. A load
moment indicator (LMI) stops motions before the crane tips. Without the LMI,
it really does tip.

![crane_boom](./docs/images/boom_up.png)
![crane_demo_attach](./docs/images/demo_attach.png)
![crane_viewer](./docs/images/viewer.png)

It is a sandbox for the wider Open Heavy Machinery project. It is not a
replica of the real machine: no logos, and most numbers are estimates (see
[Sources and estimates](#sources-and-estimates)).

## Quick start

```bash
PY=$(tools/install.sh)            # installs once into ~/.cache/open-crane, then only checks
"$PY" drive_crane.py              # starts on outriggers ("work")
"$PY" drive_crane.py transport    # starts on wheels, ready to drive
```

Press **P** for the automatic pick-and-place demo, or **Tab** to hide the
on-screen help.

Requirements: CPython 3.10 to 3.12. `tools/install.sh` installs `mujoco`
3.17.0, `glfw`, `numpy` and `Pillow`, pinned by SHA-256 in
`tools/requirements.lock`, without sudo.

## With open-crank: the puppet view

open-crane can also show the crane that
[open-crank](https://github.com/Open-Heavy-Machinery/open-crank)
simulates, live from the CAN bus or from one of its traces. It only
listens and runs no physics: the LMI shown is open-crank's.
open-crane's own driving, LMI and demo above do not need open-crank.

```bash
"$PY" ohm_view.py --trace tests/data/movements_light.trace.csv.gz
"$PY" ohm_view.py --can vcan0 --reeving 1
```

The mapping between the two cranes, the limits and the tests are in
[docs/puppet-view.md](docs/puppet-view.md).

## With open-crank: the MuJoCo crane as its peer

From v0.2, open-crank's machine `crane_mj` hands its crane's mechanics to
MuJoCo: open-crank's bench starts `ohm_cosim.py` and steps it in lockstep,
while the hydraulics, the controller and its load moment limiter stay
open-crank's. The model, `boom60.xml`, is shaped as open-crank's crane
`boom60` with this crane's look (`gen_boom60.py`). `ohm_view.py --state`
draws it, the hook's sway included, and only listens.

```bash
"$PY" ohm_view.py --state udp &
<open-crank>/build/open-crank-run --machine crane_mj <open-crank>/scenarios/crane_mj/slew_stop_sway.csv \
    --peer "$PY $PWD/ohm_cosim.py"
```

The model, the link, the view and what the tests measured are in
[docs/cosim.md](docs/cosim.md); `tests/test_cosim.py` checks them.

## With open-crank: the virtual cab

From v0.4 you can operate open-crank's crane from a page in your browser.
`ohm_cab.py` is a node of its own on the CAN bus (`0x31`, "Cab Controller -
Primary" in J1939's address table) and sends the levers, the hand throttle and
the fault reset. The page shows the instruments a cab shows, all read from the
bus: engine speed, coolant, oil pressure, the engine's and the controller's
lamps, and the load moment limiter's bar with its warning, its cut and a
buzzer. It is served on this machine only, with Python's standard library.

What you need:
- open-crank `v1.3.0`, checked out next to this repository (`../open-crank`);
- a virtual CAN bus;
- four terminals.

Start each terminal in this repository's folder.

**1. Once: build open-crank `v1.3.0` and this repository's Python.**

```bash
git clone https://github.com/Open-Heavy-Machinery/open-crank ../open-crank   # if it is not there yet
git -C ../open-crank checkout v1.3.0
git -C ../open-crank submodule update --init --recursive
(cd ../open-crank && external/open-tick/tools/profile/install.sh)
cmake -S ../open-crank -B ../open-crank/build -DCMAKE_BUILD_TYPE=Release
cmake --build ../open-crank/build -j --target open-crank-accept open-crank-mc
tools/install.sh
```

**2. Once per boot: a virtual CAN bus, `vcan0`.**

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

**3. Terminal 1: the controller.** open-crank's reference controller stands in
for the board. Leave it running.

```bash
../open-crank/build/open-crank-mc vcan0 --claim --crane
```

**4. Terminal 2: the 3D view.** This step is optional. A window opens and stays
still until step 6.

```bash
PY=$(tools/install.sh)
"$PY" ohm_view.py --state udp
```

**5. Terminal 3: the cab.** The page opens at `http://127.0.0.1:8765/`.
Click **Enable buzzer** on it.

```bash
PY=$(tools/install.sh)
"$PY" ohm_cab.py vcan0 --open
```

**6. Terminal 4: the run.** This starts MuJoCo's crane and the engine (the
engine starts at 0.5 s). The crane starts with 20 t on a 30 m boom at 60°.
open-crank's oracle grades the run as it goes.

```bash
PY=$(tools/install.sh)
../open-crank/build/open-crank-accept vcan0 ../open-crank/scenarios/crane_mj/free_operation.csv \
    --machine crane_mj --peer "$PY $PWD/ohm_cosim.py" --cab 0x31 --verdicts verdicts.csv
```

**7. Operate.** Click on the page first, so that it has the keyboard.

| Keys | Master switch | Movement |
|---|---|---|
| `←` `→` | right | boom up, boom down |
| `↑` `↓` | right | hook down, hook up |
| `W` `S` | left | telescope out, in |
| `A` `D` | left | slew left, right |

The sliders do the same. `Space` returns every lever to 0, and `R` is the fault
reset. Hold `→` (boom down) to reach the limiter: its pre-warning comes on
from 90 %, and the cut and the buzzer at 100 %.

**8. Stop.** Press Ctrl+C in terminal 4 first. It prints the verdict of each
criterion and writes `verdicts.csv`. Then press Ctrl+C in terminals 3 and 1,
and close the view. To remove the bus, run `sudo ip link delete vcan0`.

Without MuJoCo, use `--machine crane` in step 6 and leave out `--peer`. The
crane is then open-crank's own kinematic one, and the 3D view stays still.

The controls, the instruments, where the layout comes from and what the tests
measured are in [docs/cab.md](docs/cab.md).

## Files

| File | What it does |
| --- | --- |
| `gen_crane.py` | Parametric generator. Writes `crane.xml`, then simulates the set-up to store settled `transport` and `work` keyframes. **Edit this, not the XML.** |
| `crane.xml` | Generated MJCF model (do not edit by hand). |
| `crane_core.py` | Control layer, no rendering: hydraulic ramps, LMI, sway assist, slings, ballast, automatic outrigger set-up/stow and the demo. Shared by the viewer, the generator and the tests. |
| `drive_crane.py` | Interactive viewer (own GLFW window, HUD, cameras). |
| `test_crane.py` | Headless checks (see [Tests](#tests)). |

After changing any parameter in `gen_crane.py`, run
`"$PY" gen_crane.py` so the keyframes are settled again.

## Controls

Every hydraulic function moves **while its key is held** and stops with a
ramp when released, like a joystick. Hold **Shift** for fine control (30 %).

| Keys | Action |
| --- | --- |
| **Driving** | |
| W / S | accelerate / brake, then reverse |
| A / D | steer (all-wheel); self-centres when released |
| Space | brake |
| **Outriggers** | |
| 1 / 2 | beams out / in |
| 3 / 4 | jacks down / up |
| Z | automatic set-up (beams out, jacks down, lift, level) or stow |
| **Crane** | |
| J / L | slew left / right |
| I / K | boom up / down (luff) |
| U / O | telescope out / in |
| Y / H | hoist up / down |
| G | attach / release the slings (hook within 6.5 m of the container corners) |
| B | ballast 0 → 40 → 100 → 140 t |
| N | sway assist on / off |
| M | LMI override: the crane **can tip** |
| P | demo: pick the blue container and set it on the yellow pad (any crane key takes over) |
| **Simulation** | |
| V | camera: orbit, follow carrier, follow hook, operator cab, boom head, driver cab |
| Mouse | left drag rotate, right drag pan, middle drag or wheel zoom (Shift = horizontal variants) |
| F1 / F2 | reset to transport / work |
| Backspace | reset the current keyframe |
| Enter | pause |
| Tab | hide help |
| Esc | quit |

Hints:
- Set up the outriggers (**Z**) before adding ballast; 100 t on wheels tips
  the crane backwards, as it would in reality. Stowing asks for 0 t ballast.
- The HUD (top right) shows LMI utilisation, support mode, hook load, radius,
  boom length and angle, hook height, slew, ballast, pad loads (t) and speed.
  The bar at the bottom right is the LMI: green, yellow from 55 %, red past
  the 80 % cut-off (white mark).

## The model

### Carrier
- 6 axles at x = 6.40, 4.75, 3.10, −1.40, −3.05, −4.70 m. Track 2.24 m.
  Tyres R 0.74 m, half width 0.26 m (525/80 R25).
- Each wheel: suspension slide (k = 1.2 MN/m, c = 60 kN·s/m) → steering hinge
  → rolling hinge.
- **All-wheel steering**: the master joint is `steer_1L`; every other wheel is
  coupled by equality constraints with a gain proportional to its distance
  from the turning centre at x = −2.2 m (front axles steer one way, the rear
  ones the other). Max 0.6 rad; the viewer reduces it with speed.
- **Drive 12x8** (axles 3–6): one velocity actuator on a fixed tendon that
  averages the driven wheel speeds, so the wheels can differ like an open
  differential. Brakes act through wheel joint damping (on when braking or
  standing still).
- Carrier body 17 t; the whole crane without hook block and ballast is 79.9 t (the real one: 72 t at 12 t axle load).

### Outriggers
- Four beams (FL, FR at x = 1.5 m; RL, RR at x = −6.7 m), 3.45 m stroke each,
  so the pads end up about 9.1 m apart sideways and 8.2 m lengthwise.
- Jacks with 1.15 m stroke. The pads clear the ground by about 0.5 m in
  transport.
- A touch sensor on each pad (`pad_FL` …) gives the support reaction.
- Automatic set-up: beams out → each jack down until its pad carries load →
  all jacks lift together, kept level, until the tyres are free plus 0.10 m →
  levelling and **diagonal load equalisation** (a 4-point support is
  statically indeterminate: level alone can leave it twisted). Result in the
  tests: level within 0.03°.

### Superstructure and boom
- Slewing ring at x = −2.6 m, endless slew (0.15 rad/s max).
- Ballast: 7 slabs of 20 t (0–140 t). Changing it at runtime updates the
  ballast body mass, inertia and centre of mass, and shows or hides the slabs.
- Boom: base plus 6 telescopic sections with an oval profile (convex-hull
  meshes), **14.8 m retracted to 70.0 m** (9.2 m per section). All sections
  move together: equality constraints tie them to `tele1`.
- Luffing −1° to 83°. The luffing cylinder (barrel + rod) is a closed loop
  closed by a `connect` equality, so it follows the boom; the luff itself is
  actuated at the boom hinge.
- Cab on the left of the boom; winch at the rear with a visual rope over the
  boom to the head; four visual rope falls between head and hook block.

### Hook, rope and load
- Hook block 3.5 t on a free joint.
- **The hoist rope can only pull**: an integrator actuator on a spatial
  tendon, force limited to [−3 MN, 0]. Rope stiffness 4 MN/m, damping
  150 kN·s/m. Lowering the hook onto the ground leaves the rope slack;
  minimum rope 2.2 m (anti two-block).
- 20 ft container, 12 t, with four lifting points. **Slings** are four spatial
  tendons from the hook point to the corners. Attaching sets each one's
  maximum length to the current distance (no jerk) and makes it visible.
  They are unilateral, so the load hangs and tilts like a real slung load.

### Hydraulics
Every crane function is a MuJoCo `general` actuator with integrator dynamics:
the control is a **velocity**, the activation is the target position, and a
stiff PD (with implicit damping) tracks it. Releasing a key holds the
position. On top of that, `crane_core` limits acceleration:

| Function | Max speed | Max accel | kp / kv |
| --- | --- | --- | --- |
| slew | 0.15 rad/s | 0.03 rad/s² | 1.5e9 / 1.5e8 |
| luff | 0.02 rad/s | 0.008 rad/s² | 6e9 / 6e8 |
| telescope (per section) | 0.18 m/s | 0.2 m/s² | 6e7 / 2e6 |
| hoist | 1.6 m/s | 0.8 m/s² | 4e6 / 1.5e5 (pull only) |
| outrigger beam | 0.4 m/s | ramped | 3e6 / 1e5 |
| outrigger jack | 0.08 m/s | ramped | 3e8 / 3e6 |

Luff speed and acceleration are low on purpose: with a 70 m boom, 0.03 rad/s
is over 2 m/s at the tip, and faster ramps made the load bounce from 12 to
15 t, enough to tip the crane.

### Load moment indicator (LMI)
- Collects the normal force and position of every pad and tyre contact, and
  computes the **centre of pressure (CoP)**.
- The **support polygon** is the four pads on outriggers, or the corner wheels
  on tyres (convex hull of both while setting up).
- **Utilisation**, per tipping edge: how far the CoP has moved from the
  polygon centroid toward that edge (0 = centroid, 1 = on the edge, tipping).
  The worst edge counts.
- From 55 % on, motions that increase the load moment (hoist up, boom down,
  telescope out) slow down proportionally. At 80 % they are **cut off and
  latched** until utilisation drops below 70 %, so a swinging load cannot
  creep past the limit between swings.
- An earlier version used "side load" and was wrong: with the load on a
  diagonal, the opposite pad lifts at 0.77 and the index jumped to 1.0.
- **M** overrides it. With the override, the test scenario tips the crane
  (3.6°, load hits the ground).
- The limits are our own choice for a sandbox, not a certified rating or the
  real load chart.

### Sway assist
Our own feature, not a vendor function: the boom tip follows the hook
(tip velocity = 0.6 s⁻¹ × horizontal hook offset), turned into slew and luff
commands. It damps the rope pendulum. It is active on outriggers and can be
switched off with **N**. The demo needs it to settle the hook over the load.

### Collisions
No part of the crane collides with another part of itself:

| Class | contype | conaffinity | Touches |
| --- | --- | --- | --- |
| ground, static scenery | 1 | 1 | everything below |
| tyres, pads | 0 | 1 | ground, hook, load |
| hull (hidden, group 3) | 0 | 3 | ground, hook, load |
| hook block, container | 3 | 1 | ground, hull, tyres, pads, each other |

Visual geoms (group 1) have no collision and no mass; every moving body has
an explicit `<inertial>`.

### Sensors
`rope_force`, `rope_length`, `slew_angle`, `luff_angle`, `tele_ext`,
`hook_pos`, `tip_pos`, `carrier_quat`, `carrier_pos`, `carrier_vel` and
`pad_FL/FR/RL/RR` (touch). They are meant as the signals a future bus
interface could publish.

### Rendering
- Gradient sky, checker ground (2 m squares), sun with 8192 shadow map, fill
  light, haze.
- `<statistic extent="40">` matters: `znear`, `zfar` and `shadowclip` are
  scaled by the model extent. Without it the shadows were pixelated.
- The sun is fairly vertical (`dir -0.3 -0.25 -0.92`) to avoid shadow acne on
  the distant ground. A little remains.

## Tests

```bash
"$PY" test_crane.py              # ~30 s
"$PY" test_crane.py --shots DIR  # also saves PNG frames (EGL)
"$PY" drive_crane.py --selftest=out.png   # viewer, hidden window
```

`test_crane.py` checks, with no self contacts anywhere:
1. Transport keyframe at rest: on wheels, level, calm.
2. Driving: reaches 21.6 km/h, turns left with +steer (83° in 6 s), brakes to
   a stop, more than 30 m travelled, no rollover.
3. Automatic set-up from transport: tyres free, level within 0.2°.
4. Boom up (65°, 38.8 m) and a full 360° slew with 100 t ballast (max
   utilisation 0.53).
5. LMI: container hoisted to 50 m, then boom down: stopped by the LMI at
   45.8 m radius with the load still in the air, max utilisation 0.89, tilt
   0.02°.
6. Demo: container on the target within 2 m (0.34 m), resting on the ground.

The viewer self-test runs a hidden window, holds keys, drags with every mouse
button, scrolls and presses every one-shot key, then saves a frame.

## Pitfalls found while building it

- **`mj_setConst(m, d)` overwrites the state in `d`.** It is not needed to
  change `body_mass` at runtime; calling it made the hook spin at 7 rad/s.
- **`mujoco.viewer` key conflicts**: the stock viewer binds digits 0–5 and
  many letters (I, J, U, O, Y, H, C, A, T…) to its own toggles and only
  reports presses, not releases. Hence the own GLFW window.
- **API of MuJoCo 3.17**: `mjv_moveCamera(m, action, dx, dy, cam)` takes no
  scene, and `mjr_rectangle(rect, r, g, b, a)` takes no context.
- **Several EGL renderers in one process** corrupt each other: render
  variants in separate processes.
- `sensordata` is indexed by `sensor_adr`, not by the sensor id.
- A position actuator on a tendon pushes as well as pulls: a rope needs
  `forcerange="-F 0"`.

## Known limits

- In transport the boom is raised 12° so the hook can hang without touching
  the ground; on the real crane the hook block is detached for the road.
- Outrigger spread, axle spacing, masses and hydraulic gains are estimates.
  The LMI is a stability index, not the manufacturer's load chart.
- Rope stiffness does not change with rope length; there is one hoist rope,
  and the falls are only drawn.
- Some shadow acne remains on the far ground.
- Only flat ground.

## Sources and estimates

Published figures used (Liebherr):
- telescopic boom 14.8–70.0 m, 140 t total ballast (100 + 40 t), 6 axles,
  12 t axle load, 17.8 m overall length, tyres 525/80 R25.

Sources:
- [Liebherr LTM 1400-6.1 product page](https://www.liebherr.com/en-us/mobile-and-crawler-cranes/mobile-cranes/ltm-mobile-cranes/ltm-1400-6-1-6910741)
- [Liebherr press release, 2024-06-13](https://liebherr.com/shared/media/corporate/news/news_2024/06/13/lwe/liebherr-presseinformation-ltm1400-6-1-englisch-20240613.pdf)

Everything else is an engineering estimate chosen to look and behave right:
axle spacing, outrigger geometry, every mass (carrier 17 t, superstructure
16 t, boom ~21 t, hook block 3.5 t), the luffing cylinder geometry, tyre and
suspension parameters, and all actuator gains and speeds.
