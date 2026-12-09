# Measurements

Evidence for the ROADMAP's exit criteria that CI cannot run. Each measurement gets a folder of its own, `<date>-<topic>/`, with its logs, its summary and a README that says how it was run.

## v0.3: the board against MuJoCo in real time

[ROADMAP v0.3](../../ROADMAP.md#v03-cut-2-the-board-against-mujoco-in-real-time): open-crank's Level 1 controller board (`oc-stm32g4-demo-crane`) on `can0`, against `open-crank-accept --machine crane_mj` paced at the 10 ms step, with this repository's `ohm_cosim.py` as the crane's peer and `ohm_view.py --state` drawing it. Criteria 1 to 3: every scenario passes its acceptance file; each step's lateness has p99 below 1 ms and max below 10 ms; the view draws at 30 frames per second or more, with lag p99 below 50 ms.

**Measured on 2026-12-08, met** with open-crank at its Z6 fix ([2026-12-08-board-cosim/](2026-12-08-board-cosim/)). This section says how it was run.

### What is measured

- **The verdicts**, from `open-crank-accept --verdicts`: open-crank's oracle reads the frames the board sends and receives, as on `vcan`.
- **The lateness** of each bench step, from `--lateness` (open-crank v1.1): how late the step woke after its wall-clock deadline. `tools/measure_lateness.py` gives the p50, p99 and max.
- **The view**, as for criterion 5 below, but from the state datagrams `ohm_cosim.py` sends to `127.0.0.1` after each step: the lag runs from the datagram's kernel receive time to its pose. The datagrams never wait for the view, and the view never waits for them.

### On the bench

One NUCLEO-G431KB, the Level 1 board, with its MCP2562FD on the bus and the PC's adapter (`can0`, 250 kbit/s). The Tang and the Level 2 board are not used: if the Level 2 board is on the bus, halt it first (OpenOCD `init; reset halt; shutdown` through its ST-LINK), so that only the Level 1 board answers. Find the ST-LINK serials in `/dev/serial/by-id/`.

1. **Build and flash**, in open-crank's directory: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --target open-crank-accept`, then `tools/board/flash.sh demo-crane --serial <L1 serial>`.
2. **The series**, in open-crane's directory, at the desk, without touching the window:
   ```bash
   tools/board_cosim.sh <open-crank> <open-crank>/build <L1 serial> docs/measurements/<date>-board-cosim/runs \
       movements_light hoist_step_heavy hoist_and_slew_heavy all_four_heavy \
       luff_down_overload tele_out_overload hoist_over_chart slew_stop_sway
   ```
   For each scenario it opens the view, resets the board, runs it, and prints the verdict and both tools' figures. It leaves, per scenario, `accept.log`, `verdicts.csv`, `trace.csv`, `frames.csv`, `lateness.csv`, `lateness.txt`, `poses.csv`, `view.log`, `view.txt` and `reset.log`. `VIEW=0` leaves the window out (criteria 1 and 2 only). Exit 0 means every scenario passed and every figure met its threshold.
3. **The folder**: the runs, with the large CSVs `xz`-compressed, and a README with the commits, the set-up, the figures and the md5 of each file. ST-LINK serials are masked, and paths are relative.

## Criterion 5: the puppet view on the board

[ROADMAP v0.1](../../ROADMAP.md#v01-the-puppet-view-phase-a), criterion 5: open-crank's `crane_l2` on a real bus, with two NUCLEO-G431KBs and the Tang Nano 20K; the view follows; the lag from a frame's kernel timestamp to its pose is below 50 ms at p99, at 30 frames per second or more.

**Measured on 2026-12-07, met:** two runs, lag p99 28.68 and 24.42 ms, 34.5 and 40.5 fps ([2026-12-07-board-view/](2026-12-07-board-view/)). This section says how it was run.

### What is measured

- **The lag**, per pose: from the kernel's receive time of an OC_CRANE_SENSORS frame (`SO_TIMESTAMP`, column `t_src` of `ohm_view.py --log`) to the moment the model was posed from it (`t_posed`). Both are the same machine's wall clock. The window takes what the kernel has queued once per frame it draws, so with vsync the lag includes up to one display period of waiting. Drawing the frame and swapping it to the screen come after the pose and are not in the figure.
- **The frames per second** of the window, over its `--duration`: the last line the view prints.
- On the board bench, OC_CRANE_SENSORS comes from the host: `open-crank-hil` plays the crane and sends it on `can0`. The view on the same host sees it through the CAN driver's local echo, so its timestamp is when the kernel delivered that echo, not a time measured on the wire.

### On the bench

The bench is open-crank `v1.0.0`'s two-board bench ([docs/porting.md, "The two-board bench"](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.0.0/docs/porting.md#the-two-board-bench-v10)): the Level 2 board running the claiming reference ECU, the Level 1 board running `oc-stm32g4-demo-crane`, the Tang running open-tick's bridge, `can0` up at 250 kbit/s. Check the wiring first (open-crank `tools/board/wirecheck.py`) and put the Tang on a root USB port, not behind a hub.

1. **The view first**, listening on `can0`, in open-crane's directory. `crane_l2`'s scenarios hang the hook on 8 falls (`crane.reeving,8` in the scenario), and the bus does not carry the reeving:
   ```bash
   PY=$(tools/install.sh)
   OUT=docs/measurements/<date>-board-view; mkdir -p "$OUT"
   "$PY" ohm_view.py --can can0 --reeving 8 --duration 180 --log "$OUT/poses.csv" > "$OUT/view.log" 2>&1 &
   ```
   `--duration` must outlast the run in step 2, its bitstream load and a retry included. If the window closes first, run both steps again with a longer one.
2. **One `crane_l2` scenario**, in open-crank `v1.0.0`'s directory, as its two-board measurement runs it:
   ```bash
   tools/board/hilrun.py --mc-board --machine crane --scenarios crane_l2/hoist_and_slew_heavy \
       --l2-serial <L2 serial> --l1-serial <L1 serial> \
       --hil build/open-crank-hil --bitstream <open-tick>/build-gateware/bridge.fs --out <open-crane>/$OUT/hilrun
   ```
   Watch the window while it runs, without touching it: the slewing and the hoisting should be seen to follow. Handling the window can stall its loop and lose frames (rehearsal run 1 below).
3. **The figures**, when the window has closed:
   ```bash
   "$PY" -E -s tools/measure_view.py "$OUT/poses.csv" "$OUT/view.log" --out "$OUT/summary.txt"
   ```
   It prints the lag's p50, p99 and max, the frames per second, the gaps between poses above 100 ms (when the view would have shown STALE), the clipped poses, and PASS or FAIL against the two thresholds. `crane_l2`'s boom is 12.7 m, shorter than this model's 14.8 m, so every pose is flagged boom-clipped: that is expected ([the mapping](../puppet-view.md#the-mapping)).
4. **The folder**: `poses.csv`, `view.log`, `summary.txt`, `hilrun/` and a README with the set-up (open-crank, open-tick and open-crane commits, the bitstream's md5, the display's refresh rate), the figures copied from `summary.txt`, and the md5 of each file. ST-LINK, adapter and Tang serial numbers are masked, and paths are relative.

### A rehearsal on `vcan`, without the board

The same view and the same script, with open-crank's Level 2 runner on the host in place of the board (`open-crank-l2-run`, as open-crank's `tools/accept_vcan.sh` runs `crane_l2`). It checks the procedure, not criterion 5. In a network namespace of its own (`unshare -rn`, no root once the `vcan` module is loaded), from open-crank `v1.0.0`'s directory with `open-crank-mc` and `open-crank-l2-run` built (`cmake --build build --target open-crank-mc open-crank-l2-run`), `$CRANE` pointing to open-crane and `$PY` set as above:

```bash
OUT=$(mktemp -d)
unshare -rn bash -c '
  PY=$1 CRANE=$2 OUT=$3
  ip link add dev vcan0 type vcan && ip link set up vcan0
  "$PY" "$CRANE/ohm_view.py" --can vcan0 --reeving 8 --duration 30 --log "$OUT/poses.csv" > "$OUT/view.log" 2>&1 &
  sleep 2
  build/open-crank-mc vcan0 --claim --crane > "$OUT/mc.log" 2>&1 & MC=$!
  sleep 0.5
  build/open-crank-l2-run scenarios/crane_l2/hoist_and_slew_heavy.csv --machine crane --can vcan0 \
      --criteria scenarios/crane_l2/hoist_and_slew_heavy.accept.csv
  kill -INT $MC; wait' _ "$PY" "$CRANE" "$OUT"
"$PY" -E -s "$CRANE/tools/measure_view.py" "$OUT/poses.csv" "$OUT/view.log"
```

The block above, run three times on a developer's desktop (2026-12-07, X11, a 60 Hz display, open-crank `v1.0.0`). `open-crank-l2-run` passed 12 of 12 criteria each time; the figures are copied from `measure_view.py`'s output:

| Run | Poses | Lag p50 / p99 / max | fps | Gaps above 100 ms | Verdict |
|---|---|---|---|---|---|
| 1 | 898 | 8.42 / 5490.13 / 5648.61 ms | 48.5 | 1 (longest 5060.1 ms) | FAIL lag |
| 2 | 1150 | 9.71 / 17.28 / 37.32 ms | 59.8 | 0 | PASS |
| 3 | 1150 | 9.31 / 16.78 / 17.06 ms | 59.8 | 0 | PASS |

In run 1 the window stopped taking frames for 5.7 s, 7.2 s into the scenario. About 250 OC_CRANE_SENSORS frames were lost meanwhile (898 poses, not 1150): the socket's receive buffer overflowed, and the last frames it held were posed up to 5.6 s late. The window was touched during that run, which is the likely cause; it did not happen again in runs 2 and 3. This is why `measure_view.py` counts the gaps, and why a run on the board is kept whole, failures included.

## The demo's cut 1 on the board

The virtual cab ([v0.4](../cab.md)) operating open-crank's crane, with the Level 1 board as the controller, in free operation against MuJoCo's crane. The maintainer drove it into the limiter's cut. Measured on 2026-12-08: three of four runs passed 15 of 15 criteria; the fourth was invalid for a bus fault on the bench ([2026-12-08-demo-cut1-board/](2026-12-08-demo-cut1-board/)).

## The limiter's cut held, on the board (open-crank v1.3.0)

open-crank v1.3.0 holds the limiter's cut until the lever returns to neutral (SR-43). On the Level 1 board against MuJoCo's crane: nine scenarios, 113 of 113 criteria; the control without the hold fails H1; and operated from the cab, a held cut never reopened, where the demo's runs saw it reopen 10 and 15 times ([2026-12-08-lmb-hold-board/](2026-12-08-lmb-hold-board/)).

## The demo again, with open-crank v1.3.0

The demo of cut 1 recorded again, with the limiter's cut held (SR-43) and the LEDs on the Level 1 board. Measured on 2026-12-08: four runs; with a single cab page, no held cut reopened. run4 passed 15 of 15 with no late step. run1, the recorded run, passed 15 of 15 but had one late step. run2 pulled the board's CAN cable out on purpose, and run3 had two cab pages open, whose neutral levers released the hold as specified ([2026-12-08-demo-v130-board/](2026-12-08-demo-v130-board/)).

## Tools for a run's candump

- **`tools/held_cut.py`**: the limiter's held cut, from a `candump -L` log (plain or `.xz`). For hoist up, luff down and telescope out, it counts the episodes, from the limiter's stop with the lever pushed the way it cuts until the lever leaves that way. Within them, it measures the time out of the stop, the reopenings of the cut spool and the widest it opened. With open-crank v1.3.0 a held lever never reopens its cut (SR-43). Run it as `python3 -I tools/held_cut.py <run>/candump.log.xz...`; `--cab` gives another cab address. It was written for [2026-12-08-lmb-hold-board/](2026-12-08-lmb-hold-board/), whose copy stays there as evidence. `tests/test_held_cut.py` checks that both give the same lines, on a short candump with one reopened cut and one held cut (`tests/data/held_cut.candump.log.xz`).
- **`docs/measurements/2026-12-08-demo-v130-board/led_transitions.py`**: each change of the Level 1 board's LEDs, from a candump, to map them onto a video.
