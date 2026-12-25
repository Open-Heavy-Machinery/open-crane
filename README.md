# open-crane

A drivable mobile crane in MuJoCo, in the class of the Liebherr LTM 1400-6.1, and the crane of Open Heavy Machinery. On its own, you drive it, set it up on its outriggers, slew, luff, telescope and hoist. Its load moment indicator stops a motion before the crane tips; without the indicator, it really does tip. With [open-crank](https://github.com/Open-Heavy-Machinery/open-crank), MuJoCo computes the mechanics of open-crank's crane while a controller (yours, or one on a board) drives it, and a cab in your browser lets a person operate it. It is part of [Open Heavy Machinery](https://open-heavy-machinery.github.io) ([open-crane's page](https://open-heavy-machinery.github.io/open-crane/)).

![The crane in its viewer: on outriggers with 100 t of ballast, the help on the left, the load moment indicator and the pad loads on the right](docs/images/viewer.png)

## Try it

With CPython 3.10 to 3.12:

```bash
python3 -m venv .venv && source .venv/bin/activate
```

Your prompt now starts with `(.venv)`. If it does not, stop: `pip` would install into your own Python. Activate it again in every new terminal.

```bash
pip install -r requirements.txt
python drive_crane.py             # starts on outriggers ("work")
```

Press **P** for the automatic pick-and-place demo. `requirements.txt` pins MuJoCo 3.17.0 and the rest by SHA-256. If your shell sets up ROS, run `unset PYTHONPATH` first ([why](docs/troubleshooting.md#the-right-python-the-wrong-mujoco-pythonpath-ros-or-local-in-bashrc)). Every key and the model itself are in [docs/model.md](docs/model.md). The wiki's demos have [the crane on its own](https://open-heavy-machinery.github.io/open-wiki/demos/#2a-drive-the-mujoco-crane) and [the cab driving open-crank's crane](https://open-heavy-machinery.github.io/open-wiki/demos/#3b-operate-the-crane-from-a-cab-in-the-browser), step by step.

## How it fits

```mermaid
flowchart LR
    fw["<b>Your firmware</b><br/>you write this"]
    bus(["<b>CAN bus</b>, J1939<br/>virtual or real wires"])
    subgraph sim ["The simulated machine, on the PC"]
        engine["Diesel engine + hydraulics<br/><i>open-crank</i>"]
        crane["Crane physics in MuJoCo<br/><i>open-crane</i>"]
        clock["Clock, scenarios, faults<br/><i>open-tick</i>"]
    end
    cab["Cab in the browser<br/><i>open-crane</i>"]
    oracle["Oracle: PASS or FAIL<br/><i>open-tick</i>"]
    rig["Replay in the browser<br/><i>open-rig</i>"]
    fw <-- "run at 1500 rpm / running at 1500 rpm" --> bus
    bus <--> engine
    engine <-. "lockstep, every 10 ms" .-> crane
    clock -.- engine
    cab <--> bus
    bus -. listens .-> oracle
    oracle -- files --> rig
    classDef yours fill:#f0883e33,stroke:#f0883e,stroke-width:3px
    classDef here stroke:#8b949e,stroke-width:4px
    class fw yours
    class crane,cab here
    style sim fill:#4493f811,stroke:#4493f8,stroke-dasharray:6 6
```

The crane in MuJoCo needs nothing else. In Open Heavy Machinery it does three jobs for open-crank, which keeps the hydraulics, the engines, the controller and its load moment limiter:

- **The crane's mechanics** (`ohm_cosim.py`). open-crank's machine `crane_mj` starts it and steps it in lockstep through [open-tick](https://github.com/Open-Heavy-Machinery/open-tick)'s co-simulation link. At every 10 ms step, open-crank's bench sends each movement's speed target and the force its hydraulics can give. MuJoCo answers with the positions, speeds and forces after one step, the hook's sway included. The lockstep keeps the controller's cycle and MuJoCo's crane at the same simulated time. That is why a controller on a real board can be graded against it in real time: all eight `crane_mj` scenarios passed every criterion, with each step late by at most 0.25 ms at p99 ([the measurement](docs/measurements/2026-12-08-board-cosim/README.md)). A crane with dynamics also catches what a kinematic one cannot. For example, open-crank's controller without the held cut (SR-43) passes on its own kinematic crane and fails on this one. The model, `boom60.xml`, is shaped as open-crank's crane `boom60`. It uses two files of its siblings, each copied at a tag and pinned by SHA-256 (`ohm/vendor/`): open-tick's `otk_cosim.py` and open-crank's `boom60.yml`.
- **The puppet view** (`ohm_view.py`) draws open-crank's crane from the CAN bus or from a trace. It only listens and runs no physics.
- **The virtual cab** (`ohm_cab.py`) is a node of its own on the bus. A person operates the crane from a page in the browser, with the cab's instruments read from the bus, while open-crank's oracle grades the run (`--cab`, open-crank's free operation).

How to run each one with open-crank is in [docs/with-open-crank.md](docs/with-open-crank.md).

## Documents

| To… | Read |
|---|---|
| drive the crane: keys, the model, its tests, its limits, its sources | [docs/model.md](docs/model.md) |
| run it with open-crank: the puppet view, the MuJoCo crane as its peer, the virtual cab | [docs/with-open-crank.md](docs/with-open-crank.md) |
| know each of those in detail | [docs/cosim.md](docs/cosim.md), [docs/puppet-view.md](docs/puppet-view.md), [docs/cab.md](docs/cab.md) |
| fix what goes wrong | [docs/troubleshooting.md](docs/troubleshooting.md) |
| contribute, follow the milestones, see the measurements | [docs/README.md](docs/README.md#for-developers) |

**Status:** the latest release is [v0.4.3](https://github.com/Open-Heavy-Machinery/open-crane/releases/tag/v0.4.3), a standard virtual environment to install it. It is not a replica of the real machine: no logos, and most numbers are estimates ([sources](docs/model.md#sources-and-estimates)). Its maturity in [OHM 1.0](https://github.com/Open-Heavy-Machinery/.github/blob/main/releases/ohm-1.0.md): the cab, the co-simulation peer and `tools/try.sh` are *tested*, run by CI on every push; the crane's numbers are *experimental*. Apache-2.0 ([LICENSE](LICENSE)).
