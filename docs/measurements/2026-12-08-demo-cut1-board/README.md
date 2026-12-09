# 2026-12-08: the demo's cut 1 on the board

The virtual cab ([v0.4](../../cab.md)) operating open-crank's crane with the controller on its board. open-crank's Level 1 controller board (`oc-stm32g4-demo-crane`) ran on `can0`, against `open-crank-accept --machine crane_mj` in free operation (open-crank v1.2.0, `--cab 0x31`). MuJoCo's crane was the peer (`ohm_cosim.py`), `ohm_view.py --state` drew it, and `ohm_cab.py` was the cab, all on the same PC. The maintainer operated from the cab's page and took the crane into the load moment limiter's cut, while recording the screen and the board. The recordings are the maintainer's and are not here.

This is the eight steps of ["With open-crank: the virtual cab"](../../with-open-crank.md#with-open-crank-the-virtual-cab) (in the README when this was recorded), with `can0` in place of `vcan0` and the board in place of `open-crank-mc`.

**Result: three of the four runs passed every criterion.** run1, run3 and run4 passed 15 of 15, with no late step. run2 is invalid, for a reason on the bench, not in the software (see below).

## The runs

Copied from each run's `accept.log`, `lateness.txt` (`tools/measure_lateness.py`) and `view.log`:

| Run | Board firmware | Length | Criteria | Lateness p50 / p99 / max, ms | Steps over 1 ms | LMB max | Poses / states | Lag p50 / p99 / max, ms |
|---|---|---|---|---|---|---|---|---|
| `run1` | v1.2.0 | 144.02 s | 15 of 15 | 0.085 / 0.219 / 4.714 | 23 | 124.9 % | 14040 / 14403 | 4.32 / 9.69 / 12.95 |
| `run2` | LEDs | 109.99 s | 13 of 15, INVALID (5 late steps) | 0.094 / 0.593 / 5.647 | 77 | n/a | 10631 / 11000 | 3.97 / 9.65 / 14.28 |
| `run3` | LEDs | 151.36 s | 15 of 15 | 0.067 / 0.212 / 6.846 | 9 | 175.5 % | 15033 / 15137 | 3.71 / 9.11 / 11.32 |
| `run4` | LEDs | 141.93 s | 15 of 15 | 0.083 / 0.217 / 3.288 | 14 | 134.8 % | 14132 / 14194 | 3.98 / 8.92 / 11.42 |

- **The criteria** are `free_operation.accept.csv`'s: Z1, Z2, Z6 to Z10 and C1 to C8 (SR-38 to SR-40, SR-42). Each run ended with Ctrl+C, graded up to there.
- **LMB max** is the highest `crane.lmb_pct` in `trace.csv`, the oracle's utilisation.
- **The view's frame rate** is not given. `tools/measure_view.py` reads it from the line that `ohm_view.py --duration` prints at its end, and here the view was stopped with Ctrl+C.
- **"LEDs"** is open-crank [#100](https://github.com/Open-Heavy-Machinery/open-crank/pull/100) (`11e1232`): `demo-crane` with the limiter on two LEDs, which the maintainer wired for this session. The board alone shows nothing on video, so the LEDs show that the board is the controller: green below 90 %, red blinking from 90 %, red steady at the cut.

## What the recordings show

In run3 and run4 the maintainer saw the LEDs follow the cab's limiter bar and the crane. Both recordings are of run4. `led_transitions.txt` lists each change of the board's limiter state, from OC_CRANE_VALVES in `candump.log`, with its wall-clock time (JST). Its first line is from before the run: the controller waits for its engine and sends STOP, with the LEDs off.

**The cut comes and goes while a lever is held** (F-144), in a cycle of about 8 s: warning, cut, warning, normal. With MuJoCo's dynamics the stop releases below 100 % and the boom moves again. This is expected until the cut is held (open-crane #11 P1, accepted, not built). When the maintainer slewed and stopped on purpose, the hook swung widely, as MuJoCo's pendulum does.

## run2: the bus, not the software

- **The Level 2 board was running.** It had been halted at the start of the session. From 19:37:02 at the latest, eleven minutes before the run, its ECU sent EEC1 at `0x00` at 100 Hz with no bench running, and then next to the bench's engine A. It had restarted in between, most likely when it was unplugged and plugged back in. The Level 1 controller never reached RUN: it sent its limiter as "not available" from 4.5 s, so Z6 and Z10 failed and the crane did not answer the levers.
- **Then the PC stopped receiving.** At 19:48:04 the `can0` RX counter stopped moving, with 48 455 frames dropped, while the PC's own frames still went out. The Level 1 board kept sending, with its transmit and receive error counters at 0, so its frames were still acknowledged on the wire. What stopped was the CANable's path to the PC, not the bus. Around then the Level 2 board was unplugged.
- **Not the terminator.** We first suspected that unplugging the Level 2 board had taken away a terminator. A test at 20:31 refuted it. The terminator at that end is a loose 120 Ω resistor, which needs no power. With the Level 2 board unplugged, the bus ran clean: 3013 frames from the Level 1 board in 10 s, none dropped. A scripted `luff_down_overload` then passed 13 of 13 on the board, with no frame dropped in 39 s.
- **The cause is not known.** Two explanations fit and were not told apart: the CANable or `slcan` hung under the extra load of the Level 2 board's ECU traffic (hence the dropped frames), or the unplugging hung it. It did not happen again.
- **What fixed it:** restarting `slcand`. The Level 2 board was plugged back in at the same time and halted again (OpenOCD `reset halt`).
- **The cab** lost its receive thread when `can0` went down (`OSError: [Errno 100] Network is down`, `run2/cab.log`). It kept serving the page, sent nothing more, and reported 0 send errors at the end.

## The set-up

- **open-crank**: `open-crank-accept` built at v1.2.0 (`c6c08bb`), in Release. open-tick v0.6.0 is its submodule.
- **The Level 1 board**: a NUCLEO-G431KB (ST-LINK `<L1 serial>`), programmed with `tools/board/flash.sh demo-crane --serial <L1 serial>` (Arm GNU Toolchain 14.2.rel1, Debug):
  - for run1, v1.2.0's `oc-stm32g4-demo-crane`, `.bin` md5 `25f97c268255d89e4de5b2526609ed9f`, the same image as in [the v0.3 series](../2026-12-08-board-cosim/README.md);
  - from run2, #100's `11e1232`, `.bin` md5 `3fc0a7c7606b9c810c87d722767adfe2`. The board was reset through its ST-LINK before run3 and run4.
- **The LEDs**: green on PB4, red on PB6, each through 1 kΩ to the LED and on to GND.
- **The bus**: a CANable 2 on `can0` at 250 kbit/s, with the board's MCP2562FD. The Level 2 board (ST-LINK `<L2 serial>`) was halted (OpenOCD `reset halt`) and stayed plugged in; the bus works without it too (see run2). The Tang was plugged in and not used.
- **open-crane**: `174b075` (`main` after #13; the code as at v0.4.0). MuJoCo 3.17.0, NumPy 1.26.4 and CPython 3.10.12 came through `tools/install.sh`.
- **The commands**, from open-crank's directory, each run in its own folder:
  ```bash
  candump -L can0 > candump.log &
  "$PY" ohm_view.py --state udp --log poses.csv &
  "$PY" ohm_cab.py can0 --log cab.csv &
  build/open-crank-accept can0 scenarios/crane_mj/free_operation.csv --machine crane_mj \
      --peer "$PY <open-crane>/ohm_cosim.py" --cab 0x31 \
      --verdicts verdicts.csv --trace trace.csv --frames frames.csv --lateness lateness.csv
  ```
- **The machine**: `david-asus`, Ubuntu 22.04.5, Linux 6.8.0-149-generic, X11.

## Files

Per run: `accept.log`, `verdicts.csv`, `trace.csv.xz`, `frames.csv.xz`, `lateness.csv.xz`, `lateness.txt`, `candump.log.xz` (`candump -L`, every frame on `can0` from before the run to after it), `poses.csv.xz` and `view.log` (the view), `cab.csv.xz` and `cab.log` (every frame the cab sent). run3 and run4 add `led_transitions.txt`. `run1/view.first.log` is from a first window that sat idle behind others, unseen, and was closed before the run. The md5 of every file is in `md5.txt`. ST-LINK serials are masked, and paths are relative.
