# open-crane with open-crank

> Moved here from the README unchanged; the commands run from the repository's root.

## With open-crank: the puppet view

open-crane can also show the crane that
[open-crank](https://github.com/Open-Heavy-Machinery/open-crank)
simulates, live from the CAN bus or from one of its traces. It only
listens and runs no physics: the LMI shown is open-crank's.
open-crane's own driving, LMI and demo above do not need open-crank.

```bash
python ohm_view.py --trace tests/data/movements_light.trace.csv.gz
python ohm_view.py --can vcan0 --reeving 1
```

The mapping between the two cranes, the limits and the tests are in
[docs/puppet-view.md](puppet-view.md).

## With open-crank: the MuJoCo crane as its peer

From v0.2, open-crank's machine `crane_mj` hands its crane's mechanics to
MuJoCo: open-crank's bench starts `ohm_cosim.py` and steps it in lockstep,
while the hydraulics, the controller and its load moment limiter stay
open-crank's. The model, `boom60.xml`, is shaped as open-crank's crane
`boom60` with this crane's look (`gen_boom60.py`). `ohm_view.py --state`
draws it, the hook's sway included, and only listens.

```bash
python ohm_view.py --state udp &
<open-crank>/build/open-crank-run --machine crane_mj <open-crank>/scenarios/crane_mj/slew_stop_sway.csv \
    --peer "python $PWD/ohm_cosim.py"
```

The model, the link, the view and what the tests measured are in
[docs/cosim.md](cosim.md); `tests/test_cosim.py` checks them.

## With open-crank: the virtual cab

From v0.4 you can operate open-crank's crane from a page in your browser.
`ohm_cab.py` is a node of its own on the CAN bus (`0x31`, "Cab Controller -
Primary" in J1939's address table) and sends the levers, the hand throttle and
the fault reset. The page shows the instruments a cab shows, all read from the
bus: engine speed, coolant, oil pressure, the engine's and the controller's
lamps, and the load moment limiter's bar with its warning, its cut and a
buzzer. It is served on this machine only, with Python's standard library.

**In one command.** `tools/try.sh` does steps 1 to 6 below by itself, with
MuJoCo's crane, and leaves you at step 7. It clones and builds open-crank
`v1.3.0` in `~/.cache/open-crane` and installs this repository's Python in
`.venv`, without sudo. Then it checks for `vcan0` and starts the controller, the cab
and the run. If `vcan0` is missing, it prints the three `sudo` lines of step 2
and runs none of them. Ctrl+C ends the run with the oracle's verdicts. CI runs
it from an empty cache on every push (`tests/try_check.sh`).

```bash
tools/try.sh              # --kinematic: no MuJoCo; --view: the 3D view too; --help for the rest
```

The same steps one terminal each, to see every piece:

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
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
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
source .venv/bin/activate
python ohm_view.py --state udp
```

**5. Terminal 3: the cab.** The page opens at `http://127.0.0.1:8765/`.
Click **Enable buzzer** on it.

```bash
source .venv/bin/activate
python ohm_cab.py vcan0 --open
```

**6. Terminal 4: the run.** This starts MuJoCo's crane and the engine (the
engine starts at 0.5 s). The crane starts with 20 t on a 30 m boom at 60°.
open-crank's oracle grades the run as it goes.

```bash
source .venv/bin/activate
../open-crank/build/open-crank-accept vcan0 ../open-crank/scenarios/crane_mj/free_operation.csv \
    --machine crane_mj --peer "python $PWD/ohm_cosim.py" --cab 0x31 --verdicts verdicts.csv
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
measured are in [docs/cab.md](cab.md).
