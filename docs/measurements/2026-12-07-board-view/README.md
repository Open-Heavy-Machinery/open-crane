# 2026-12-07: the puppet view on the board (criterion 5)

[ROADMAP v0.1](../../../ROADMAP.md#v01-the-puppet-view-phase-a), criterion 5: open-crank's `crane_l2` on a real bus, with two NUCLEO-G431KBs and the Tang Nano 20K; the view follows; the lag from a frame's kernel timestamp to its pose is below 50 ms at p99, at 30 frames per second or more. Run as [`../README.md`, "On the bench"](../README.md#on-the-bench) says.

**Result: met, in two runs.** Both passed `hilrun.py`'s 12 criteria and both thresholds of `measure_view.py`. Run 2 followed the procedure exactly. Run 1 did not quite (see below), and is kept.

## The figures

Copied from each run's `summary.txt` (`measure_view.py`) and `hilrun/summary.txt`:

| Run | Poses | Lag p50 / p99 / max | fps | Gaps above 100 ms | `hilrun.py` | Verdict |
|---|---|---|---|---|---|---|
| 1 | 1150 | 13.83 / 28.68 / 31.17 ms | 34.5 | 0 | 12 of 12, hard run ok | PASS |
| 2 | 1150 | 12.11 / 24.42 / 25.61 ms | 40.5 | 0 | 12 of 12, hard run ok | PASS |

The view followed: in both runs the posed slew went from 0 to 46° (46.04 and 46.22), the rope paid out from 100.0 to 90.3 m on 8 falls (the hook's hang from 12.5 to 11.287 m), engine A's speed reached 1900 rpm, and no pose was stale (`poses.csv`). The luff stayed at 70°: the scenario does not luff. Every pose is boom-clipped, as expected: `crane_l2`'s boom is 12.7 m, shorter than the model's 14.8 m ([the mapping](../../puppet-view.md#the-mapping)).

## The frame rate is the narrow margin

The window drew 34.5 and 40.5 frames per second, averaged over its 180 s, on a 144 Hz display with vsync on (`glfw.swap_interval(1)`). It did not keep up with the display: the rehearsal on `vcan` reached 59.8 fps on a 60 Hz display on another machine. Here the renderer is a laptop's integrated GPU. The lag's p50 (12 to 14 ms) is about half a frame at that rate, which fits a window that takes frames once per drawn frame. The cause of the low rate was not investigated. Both runs pass 30 fps, by 4.5 and 10.5 fps. A slower GPU, or a larger window, could fail the criterion where this one passed. The per-frame swap log accepted for after `v0.1.0` (open-crane #3, Proposal 3) would show the rate second by second.

## Run 1: the view started later than the procedure says

In run 1 the installer (`tools/install.sh`) created the venv for the first time on this machine. The command line sent the installer and the view to the background together, so `hilrun.py` started 3 s later, while the installer was still running. The view opened after the installer finished, while `hilrun.py` was programming the boards, before the scenario started: it posed all 1150 OC_CRANE_SENSORS frames of the 23 s scenario. Run 2 was the procedure as written: the view first, then `hilrun.py` 3 s later.

## The set-up

- **open-crank** `v1.0.0` (`fcfba734fbe08cfe92ea4a854f59ad9b0cacc040`), `build/open-crank-hil` in Release; the Level 2 board on `oc-stm32g4-ecu-claim`, the Level 1 board on `oc-stm32g4-demo-crane`, both programmed by `hilrun.py`.
- **open-tick** `v0.5.0` (`8dcef669f77e204333b7b142a5baaae5beb5244c`, open-crank's submodule); `bridge.fs` rebuilt with `gateware/tang_nano_20k/build.sh`, md5 `6659c249a3a8c779c0f7bb9cac6e6fa5`; bridge fidelity md5 `78ff50486eab89f867ad22190348c263` (`hilrun/meta.txt`).
- **open-crane** at `9d8fdbd84a65263fafff4a35ee68b0efcba70e1e` (the view and `tools/measure_view.py`), MuJoCo 3.17.0, CPython 3.10.12, through the launcher `tools/install.sh` prints.
- **The host:** Linux 6.8, X11, display eDP-1 at 1920×1080 and 144.06 Hz, renderer Mesa Intel Graphics (ADL GT2). `can0`: the CANable 2 (slcan) at 250 kbit/s.
- **The Tang** on a root USB port, `3-4`, no hub between the root and the BL616 (`hilrun/meta.txt`; F-23's rule).
- **The harness**, checked just before: open-crank `tools/board/wirecheck.py`, every line ok (`wirecheck/`). The analog lines are not wired, as since 2026-12-06.
- **The window** was watched and not touched during either run.
- The ST-LINK serial numbers are masked (`<L1 serial>`, `<L2 serial>`); the bus logs are gzipped (`candump.log.gz`).

## The files

- `runN/poses.csv`, `runN/view.log`: `ohm_view.py --can can0 --reeving 8 --duration 180 --log`.
- `runN/summary.txt`: `measure_view.py`.
- `runN/hilrun/`: `hilrun.py --mc-board --machine crane --scenarios crane_l2/hoist_and_slew_heavy` (trace, verdicts, frames, jitter, budget, both boards' USART2, the bus log, `meta.txt`, `summary.txt`).
- `wirecheck/`: `wirecheck.py`'s output (`stdout.txt`, as printed), the NUCLEO's log and the probe's.
- `md5.txt`: the md5 of every other file in this folder.
