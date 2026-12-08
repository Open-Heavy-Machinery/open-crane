# 2026-12-08: the demo again, with open-crank v1.3.0 on the board

The demo of [2026-12-08-demo-cut1-board](../2026-12-08-demo-cut1-board/README.md), recorded again with open-crank v1.3.0. In that one, the load moment limiter's cut came and went while a lever was held (F-144). v1.3.0 holds the cut of a movement until its lever goes back to neutral (open-crank SR-43, [#101](https://github.com/Open-Heavy-Machinery/open-crank/pull/101)), and drives the limiter's LEDs on the Level 1 board.

The set-up is the same: open-crank's Level 1 controller board (`oc-stm32g4-demo-crane`) on `can0`, against `open-crank-accept --machine crane_mj` in free operation (`--cab 0x31`), with MuJoCo's crane as the peer (`ohm_cosim.py`). `ohm_view.py --state` drew the crane and `ohm_cab.py` was the cab, all on the same PC. The maintainer operated from the cab's page and recorded the screen and the board during run1. The recordings are the maintainer's and are not here.

**Result: run4 passed every criterion with no late step, and no movement reopened while its lever was held, in any of the four runs with a single cab page.** The cut held for 62 s (luffing down), 139 s (hoisting up) and 44 s (telescoping out) in run4, and for up to 218 s in run1. run1, the recorded run, passed every criterion but is INVALID: one step was late. run2 and run3 had something wrong on the bench, explained below.

## The runs

From each run's `accept.log`, `lateness.txt` (`tools/measure_lateness.py`), `view.log` and `held_cut_run1_to_run4.txt`:

| Run | Length | Criteria | Lateness p50 / p99 / max, ms | Steps over 1 ms | LMB max | Lag p50 / p99 / max, ms | View fps | Reopenings |
|---|---|---|---|---|---|---|---|---|
| `run1` | 557.24 s | 15 of 15, INVALID (1 late step) | 0.083 / 0.219 / 3.601 | 46 | 119.5 % | 4.02 / 9.28 / 12.08 | 126.0 | 0 |
| `run2` | 376.21 s | 10 of 15 (see below) | 0.067 / 0.214 / 1.432 | 2 | 110.8 % | 4.51 / 9.55 / 10.53 | 112.9 | 10 |
| `run3` | 374.41 s | 15 of 15 | 0.066 / 0.209 / 1.613 | 1 | 120.3 % | 4.76 / 9.61 / 10.43 | 107.3 | 5 |
| `run4` | 309.10 s | 15 of 15 | 0.068 / 0.220 / 0.976 | 0 | 110.8 % | 4.13 / 8.51 / 10.24 | 129.2 | 0 |

- **The criteria** are `free_operation.accept.csv`'s: Z1, Z2, Z6 to Z10 and C1 to C8 (SR-38 to SR-40, SR-42). Each run ended with Ctrl+C, graded up to there.
- **A late step** is a step that started after its deadline (open-tick's pacer, `otk_pacer_wait`). It makes a run INVALID even if every criterion passed. run1's single late step is the PC's, not the board's: the screen was being recorded, and the lateness of every step stayed under 4 ms.
- **LMB max** is the highest `crane.lmb_pct` in `trace.csv`, the oracle's utilisation.
- **The view's fps** is the line that `ohm_view.py --duration` prints at its end (F-151). The view ran for 900 s in run1, longer than the run, and for 300 s in run2 to run4, which stopped it before the run ended. Its fps and lag cover those 300 s.
- **Reopenings** counts the times a movement's spool opened that way while its lever was held that way after the limiter's stop had cut it (`held_cut.py`, from [2026-12-08-lmb-hold-board](../2026-12-08-lmb-hold-board/held_cut.py)). With v1.2.0, run3 and run4 of the earlier demo reopened 15 and 10 times.

## What the recording shows

The maintainer recorded run1, from 22:38:32.750 JST (the screen recording's `creation_time`) for 156 s. `run1/led_transitions.txt` lists each change of the board's LEDs with its wall-clock time (JST).

In the recording, the cut holds while the lever is held: the boom stays still at the limit. The LEDs and the cab's limiter bar follow the limiter's state, which SR-39 leaves as the sensors say. With the cut held, the LED may go back to red blinking or green while the boom stays still. That is correct: the state shows the utilisation, and the hold is on the spool.

`led_transitions.txt` is computed by `led_transitions.py`, from OC_CRANE_VALVES and DM1 in `candump.log`, with the rules of the board's `leds_update()`. In FAULT (its DM1's red stop lamp), red steady. While the controller waits for its engine, both off: it sends STOP then, so the LEDs are off until its first OC_CRANE_VALVES not in STOP. After that, its limiter's state: green, red blinking, red steady. On the earlier demo's run4, it gives that run's `led_transitions.txt` line for line.

## run2: the bus cable pulled out, on purpose

- **The controller started in FAULT.** The board was not reset between run1 and run2. When run1 stopped, the controller lost its engine and its cab, and latched its fault (SR-7). It sent its red stop lamp from the start of run2 until the maintainer's fault reset from the cab (OC_OPERATOR, 88.09 s into the capture; the lamp went off at 88.59 s). Z1 fails from 4.5 s for that reason alone. From run3, the board was reset through its ST-LINK before each run.
- **Then the maintainer unplugged the Level 1 board's CAN cable twice,** to see the crane stop on a controller fault: for 4.1 s (accept time 254.79 to 258.91 s) and for 7.3 s (287.93 to 295.22 s). Z6, Z8, Z9 and Z10 fail there: the oracle had no limiter state from the controller to grade.
- **The crane stopped.** The bench sets the spools to 0 when the controller's OC_CRANE_VALVES stop arriving. The boom only swayed, by about 0.2°, with the load.
- **The controller saw the loss.** It lost its engine and its cab, and went to FAULT. It could not say so on a bus it was not on: its first DM1 after each reconnection had the red stop lamp.
- **The cab did not show it.** The page went on showing the controller's last lamps and the last limiter bar while the controller was silent. It has no timeout on the controller's frames. A real cab's display would show that the controller is lost.
- **The levers also flickered,** as in run3 (below).

## run3: two cab pages

In run2 and run3, every few frames the cab sent neutral levers in the middle of a held lever: 3934 and 2930 times, against 3 in run1 and 1 in run4. Most likely, two pages of the cab were open. `ohm_cab.py --open` opened a new browser tab at each run, on the same port. An old tab sent neutral levers every 50 ms beside the operator's, and the cab sent whichever came last.

A fresh neutral lever releases SR-43's hold, as specified. Each of run3's five reopenings came one frame after a neutral lever, so the board did what it should. For run4, the cab was started without `--open`, and the maintainer closed every old tab and opened one page.

## The set-up

- **open-crank**: `open-crank-accept` built at v1.3.0 (`cb9201f`), in Release. open-tick v0.6.0 is its submodule.
- **The Level 1 board**: a NUCLEO-G431KB (ST-LINK `<L1 serial>`), programmed with `tools/board/flash.sh demo-crane --serial <L1 serial>` from v1.3.0 (Arm GNU Toolchain 14.2.rel1, Debug). `oc-stm32g4-demo-crane.bin` md5 `a93118e4a959f7a0d858f28ae2f0c5c0`. Reset through its ST-LINK (OpenOCD `reset run`) before run3 and run4.
- **The LEDs**: green on PB4, red on PB6, each through 1 kΩ to the LED and on to GND.
- **The bus**: a CANable 2 on `can0` at 250 kbit/s, with the board's MCP2562FD. The Level 2 board (ST-LINK `<L2 serial>`) was plugged in and running at the start of the session: its ECU sent EEC1 from `0x00` at 100 Hz (F-149). It was halted (OpenOCD `reset halt`) before run1. Before run1, run3 and run4, `candump` showed only the Level 1 board (`0x27`) on the bus (not checked before run2). The Tang was plugged in and not used.
- **open-crane**: `dd350cc` (`main` after #16). MuJoCo 3.17.0, NumPy 1.26.4 and CPython 3.10.12 came through `tools/install.sh`.
- **The commands**, from open-crank's directory, each run in its own folder:
  ```bash
  candump -L can0 > candump.log &
  "$PY" ohm_view.py --state udp --log poses.csv --duration 900 &   # 300 from run2
  "$PY" ohm_cab.py can0 --log cab.csv --open &                     # without --open in run4
  build/open-crank-accept can0 scenarios/crane_mj/free_operation.csv --machine crane_mj \
      --peer "$PY <open-crane>/ohm_cosim.py" --cab 0x31 \
      --verdicts verdicts.csv --trace trace.csv --frames frames.csv --lateness lateness.csv
  ```
- **The machine**: `david-asus`, Ubuntu 22.04.5, Linux 6.8.0-149-generic, X11.

## Files

Per run: `accept.log`, `verdicts.csv`, `trace.csv.xz`, `frames.csv.xz`, `lateness.csv.xz`, `lateness.txt`, `candump.log.xz` (`candump -L`, every frame on `can0` from before the run to after it), `poses.csv.xz` and `view.log` (the view), `cab.csv.xz` and `cab.log` (every frame the cab sent), and `led_transitions.txt`. Here: `held_cut_run1_to_run4.txt` and `led_transitions.py`. The md5 of every file is in `md5.txt`. ST-LINK serials are masked, and paths are relative.
