# 2026-12-08: the board against MuJoCo in real time (v0.3)

[ROADMAP v0.3](../../../ROADMAP.md#v03-cut-2-the-board-against-mujoco-in-real-time), criteria 1 to 4. open-crank's Level 1 controller board (`oc-stm32g4-demo-crane`) on `can0`, against `open-crank-accept --machine crane_mj`, paced at the 10 ms step. This repository's `ohm_cosim.py` was the crane's peer, and `ohm_view.py --state` drew it in a window. Run as [`../README.md`, "v0.3"](../README.md#v03-the-board-against-mujoco-in-real-time) says, with `tools/board_cosim.sh`.

**Result: met, in the second series (`runs/`).** All eight `crane_mj` scenarios passed every criterion: 101 of 101.
- **Criterion 2:** lateness p99 was 0.218 to 0.247 ms and max 0.297 to 2.560 ms.
- **Criterion 3:** the view drew at 115.6 to 133.7 frames per second, with lag p99 8.81 to 9.80 ms.

The first series (`first-1df0366/`) failed Z6 in four scenarios. That was an artefact of the oracle on a real bus, and open-crank fixed it ([open-crank #95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95), see below). The first series is kept whole.

## The figures (`runs/`)

Copied from each scenario's `accept.log`, `lateness.txt` (`tools/measure_lateness.py`) and `view.txt` (`tools/measure_view.py`):

| Scenario | Criteria | Steps | Lateness p50 / p99 / max, ms | Steps over 1 ms | Poses | Lag p50 / p99 / max, ms | fps |
|---|---|---|---|---|---|---|---|
| `movements_light` | 15 of 15 | 3600 | 0.085 / 0.227 / 2.560 | 3 | 3502 | 4.23 / 9.68 / 10.83 | 115.6 |
| `hoist_step_heavy` | 13 of 13 | 2000 | 0.099 / 0.237 / 0.366 | 0 | 1983 | 4.27 / 9.45 / 10.11 | 120.7 |
| `hoist_and_slew_heavy` | 13 of 13 | 2000 | 0.139 / 0.247 / 0.324 | 0 | 1972 | 3.87 / 8.81 / 10.02 | 129.1 |
| `all_four_heavy` | 11 of 11 | 1800 | 0.075 / 0.237 / 1.501 | 1 | 1778 | 4.25 / 9.29 / 10.66 | 123.2 |
| `luff_down_overload` | 13 of 13 | 2800 | 0.070 / 0.224 / 0.297 | 0 | 2782 | 4.46 / 9.31 / 10.75 | 117.5 |
| `tele_out_overload` | 13 of 13 | 4500 | 0.095 / 0.233 / 1.147 | 2 | 4343 | 3.95 / 9.80 / 12.00 | 122.4 |
| `hoist_over_chart` | 12 of 12 | 2300 | 0.094 / 0.231 / 2.039 | 1 | 2243 | 4.04 / 9.66 / 10.99 | 126.4 |
| `slew_stop_sway` | 11 of 11 | 3200 | 0.098 / 0.218 / 2.372 | 2 | 3153 | 3.78 / 9.49 / 11.06 | 133.7 |

Thresholds: lateness p99 below 1 ms and max below 10 ms; view lag p99 below 50 ms, at 30 fps or more. No step was late by the bench's own count (`0 late steps`), and no gap between poses was above 100 ms.

- **Poses below steps.** The view received every state datagram (`view.log`: datagrams received equals steps). It poses only the newest one that has arrived each time it draws. In `runs/`, 0.6 to 3.5 % of the states were never drawn; in the first series, at its lower frame rate, 7 to 16 %.
- **The lag** runs from the datagram's kernel receive time to its pose. It covers the window's wait for its next frame, about half a display period at these rates. It does not cover the bus: the state comes from the peer on the same host.
- **The frame rate** was 88 to 100 fps in the first series and 115 to 134 fps in the second, on the same 144 Hz display. The cause was not investigated; both are well above 30.

## The first series: Z6 on a real bus (`first-1df0366/`)

The first series used open-crank `1df0366`, as merged with v1.1. Criteria 2 and 3 were met: lateness p99 0.214 to 0.244 ms and max 0.393 to 2.925 ms; 87.8 to 100.2 fps with lag p99 9.81 to 10.28 ms. Four scenarios failed only Z6, the controller's utilisation within 1 % of the oracle's from the same sensors:

| Scenario | Criteria | Z6's first violation | `lmb_err_pct` there |
|---|---|---|---|
| `all_four_heavy` | 10 of 11 | 6.90 s | 9.85 % |
| `luff_down_overload` | 12 of 13 | 18.20 s | 1.56 % |
| `tele_out_overload` | 12 of 13 | 32.02 s | 1.50 % |
| `hoist_over_chart` | 11 of 12 | 13.02 s | 4.09 % |

Z6 had never been graded on a board before: open-crank's `crane_l2` has no Z6, and its `bench.sh` has no crane. The oracle compared the board's utilisation (OC_CRANE_VALVES, every 10 ms) with the utilisation it computed from the newest OC_CRANE_SENSORS (every 20 ms). On a real bus the board may send its valves after the newest sensors have reached the oracle, but before its own loop has read them. With MuJoCo's crane, the utilisation moves up to 50 % in one sensor period: at 6.88 s in `all_four_heavy` it falls from 71 % to 20 %, in the in-memory reference as well as here.

**Offline check** (`z6/`). `z6_offline.py` decodes every frame and recomputes the oracle's utilisation with the oracle's own functions, built from open-crank (`oracle_util.c`). It then pairs each of the board's utilisations with the last sensors, with the sensors before, and with whichever of the two is nearer. In both series and all eight scenarios, the nearer one was within 0.25 % every time, which is OC_CRANE_VALVES' half bit (`z6_offline.txt`). Against the last sensors only, `all_four_heavy` reached 20.81 % (first series) and 29.51 % (second). The board computed correctly; the oracle had paired it with sensors it could not yet have read.

**The fix**, by the maintainer's decision: [open-crank #95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95) (`70a3e11`) makes `lmb_err_pct` the nearer of the two. Its test fails on the old oracle. In memory nothing changes: open-crank's eight `crane_mj` references keep their verdicts. The second series ran `open-crank-accept` built from that commit. The board's firmware was the same image in both series.

To rerun the check (`<open-crank build>` is a build directory of open-crank's CMake project, which writes `compile_commands.json`):

```bash
B=<open-crank build>
gcc -O1 $(grep -o '\-I[^ ]*' $B/compile_commands.json | sort -u) z6/oracle_util.c -o /tmp/oracle_util \
    $B/sim/libopencrank_sim.a $B/portable/libopencrank_portable.a $B/open-tick/libopentick_host.a $B/open-tick/libopentick_core.a -lm
python3 -I z6/z6_offline.py /tmp/oracle_util runs/all_four_heavy/frames.csv.xz
```

## What Level 2 will have to resolve

Here the bench steps every 10 ms against the wall clock, and the peer has the whole step: MuJoCo's five 2 ms substeps cost about 0.42 ms of it. Level 2 runs open-tick's hard loop at 1 ms, with the Tang turning the engine ECU. Bringing this crane into that loop leaves these open:

- **The step.** The worst lateness here was 2.9 ms (first series), more than a whole 1 ms step. A Python peer in lockstep with the 1 ms loop would miss deadlines, so the crane cannot be stepped there as it is here.
- **Decoupling.** The crane could stay at 10 ms beside the 1 ms loop, with its pressures and the pump's torque held between steps. That gives up the lockstep, and with it the determinism measured in v0.2. What the engine's plant would then see of the crane, and when, must be stated.
- **The budget.** If the peer must keep a deadline, its share of open-tick's budget and what happens when it is late (open-tick's `degraded`) have to be defined, as for the engine's plant.

These are for the Level 2 design, after v0.3. Nothing here decides them.

## The set-up

- **open-crank**: `1df0366` for `first-1df0366/`, `70a3e11` ([#95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95)) for `runs/`. `open-crank-accept` was built in Release with `-DOC_WERROR=ON`. open-tick v0.6.0 is its submodule.
- **The Level 1 board**: a NUCLEO-G431KB (ST-LINK `<L1 serial>`) running `oc-stm32g4-demo-crane`. It was built at `1df0366` with Arm GNU Toolchain 14.2.rel1 (Debug) and programmed with `tools/board/flash.sh demo-crane --serial <L1 serial>`. The `.bin`'s md5 is `25f97c268255d89e4de5b2526609ed9f`. `board_cosim.sh` reset the board before each scenario (`reset.log`).
- **The bus**: a CANable 2 on `can0` at 250 kbit/s, with the board's MCP2562FD. The Level 2 board (ST-LINK `<L2 serial>`) stayed wired but halted (OpenOCD `reset halt`). The Tang was plugged in and not used.
- **open-crane**: `40e6af5` (v0.2) with this PR's `tools/board_cosim.sh`, `tools/measure_lateness.py` and `tools/measure_view.py`. `ohm_cosim.py`, `ohm_view.py` and `boom60.xml` were as at v0.2. MuJoCo 3.17.0, NumPy 1.26.4 and CPython 3.10.12 came through `tools/install.sh`.
- **The machine**: `david-asus`, Ubuntu 22.04.5, Linux 6.8.0-149-generic, X11, a 1920×1080 display at 144 Hz. The window was not touched during either series.

## Files

- **`runs/<scenario>/` and `first-1df0366/<scenario>/`**:
  - `accept.log`: the runner's output;
  - `verdicts.csv`;
  - `trace.csv.xz`;
  - `frames.csv.xz`: every frame, with the kernel's bus timestamps;
  - `lateness.csv.xz`: `step,late_us`;
  - `lateness.txt`;
  - `poses.csv.xz`: the view's `--log`;
  - `view.log`;
  - `view.txt`;
  - `reset.log`.
- **`z6/`**: `z6_offline.py`, `oracle_util.c` and `z6_offline.txt`.
- **`md5.txt`**: the md5 of every file above.
