# 2026-12-08: the limiter's cut held, on the board

open-crank [v1.3.0](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.3.0) holds the load moment limiter's cut until the lever returns to neutral (SR-43, [open-crank #101](https://github.com/Open-Heavy-Machinery/open-crank/pull/101)). Before it, with MuJoCo's crane, a held lever chattered into the cut and out of it ([the demo's cut 1](../2026-12-08-demo-cut1-board/README.md), "What the recordings show"). These runs check the fix on the Level 1 board, against this repository's MuJoCo crane.

**Result: the cut holds.**
- **Scripted:** the eight `crane_mj` scenarios and the new `luff_down_held` pass 113 of 113 criteria on the board, with no late step.
- **The control:** on open-crank v1.2.0's firmware, without the hold, `luff_down_held` fails H1.
- **Operated:** with the maintainer operating from the virtual cab (`run5`), a cut movement held that way for two minutes in all never reopened. In the demo's run3 and run4, without the hold, it reopened 10 and 15 times.

## The scripted series (`runs/`)

`tools/board_cosim.sh` with `VIEW=0`, as [`../README.md`, "v0.3"](../README.md#v03-the-board-against-mujoco-in-real-time) describes. The board ran `oc-stm32g4-demo-crane` built from open-crank #101's `21a7607`, the code of v1.3.0: v1.3.0 adds only `version.h` and documents. From `series.log`:

| Scenario | Criteria | Lateness p50 / p99 / max, ms |
|---|---|---|
| `movements_light` | 15 of 15 | 0.160 / 0.259 / 0.371 |
| `hoist_step_heavy` | 13 of 13 | 0.101 / 0.248 / 0.391 |
| `hoist_and_slew_heavy` | 13 of 13 | 0.104 / 0.234 / 0.291 |
| `all_four_heavy` | 11 of 11 | 0.093 / 0.231 / 0.280 |
| `luff_down_overload` | 13 of 13 | 0.078 / 0.230 / 1.862 |
| `tele_out_overload` | 13 of 13 | 0.083 / 0.227 / 2.751 |
| `hoist_over_chart` | 12 of 12 | 0.124 / 0.233 / 0.401 |
| `slew_stop_sway` | 11 of 11 | 0.090 / 0.241 / 1.805 |
| `luff_down_held` | 12 of 12 | 0.069 / 0.221 / 1.666 |

No step was late by the bench's own count.

**The control (`control-main-fw/`):** `luff_down_held` with open-crank `main` before #101 on the board (#100's `demo-crane`, without the hold) fails H1 at 18.00 s, `spool_luff = -15.1`. Every other criterion passes (11 of 12).

## Operated from the cab (`run5`)

Free operation (`free_operation.csv`, `--cab 0x31`), as in [the demo's cut 1](../2026-12-08-demo-cut1-board/README.md), with this firmware. The maintainer followed a script:
1. boom down, held into the cut and about 15 s more;
2. released, then boom down again;
3. boom up, out of the cut;
4. telescope out, held into its cut;
5. free operation, the slew's sway included.

- **The verdicts:** PASS 15 of 15, 211.82 s, 0 late steps.
- **Lateness:** p50 0.066 ms, p99 0.213 ms, max 1.628 ms.
- **The view:** lag p50 4.06 ms, p99 8.50 ms, max 10.98 ms. There is no frame rate: the view was stopped before its `--duration`.

**The held cut, from the candump** (`held_cut.py`, `held_cut_run3_run4_run5.txt`). An episode starts when the board's limiter reads STOP with a lever pushed in a direction it cuts. It ends when that lever leaves that direction (inside the 1 % dead band, or the other way). Within the episodes the script counts the time outside STOP and how often the cut spool opened again (more than 0.1 %, two bits).

| Run | Firmware | Held that way, outside STOP | Reopenings | Largest reopening |
|---|---|---|---|---|
| run3 (demo) | v1.2.0 | luff down 30.9 s | 15 | 100 % |
| run4 (demo) | v1.2.0 | hoist up 5.5 s, luff down 18.3 s | 3 + 7 | 55.2 %, 100 % |
| run5 | the hold | hoist up 45.6 s, luff down 71.6 s, telescope out 5.9 s | 0 | 0 % |

The maintainer, watching, saw the boom and the telescope stay stopped while the lever was held.

To check it: `python3 -I held_cut.py run5/candump.log.xz ../2026-12-08-demo-cut1-board/run3/candump.log.xz ../2026-12-08-demo-cut1-board/run4/candump.log.xz`.

## The set-up

- **open-crank:** `open-crank-accept` built from #101's `fd0049a` (the code of v1.3.0) in Release.
- **The Level 1 board:** a NUCLEO-G431KB (ST-LINK `<L1 serial>`) with the limiter's LEDs, running `oc-stm32g4-demo-crane` built from `21a7607` (`.bin` md5 `a93118e4a959f7a0d858f28ae2f0c5c0`). The control used #100's build (`.bin` md5 `3fc0a7c7606b9c810c87d722767adfe2`).
- **The bus:** a CANable 2 on `can0` at 250 kbit/s. The Level 2 board was unplugged, and the bus runs clean without it (see the demo's run2). The Tang was plugged in and not used.
- **open-crane:** `174b075` (the code of v0.4.0); MuJoCo 3.17.0, NumPy 1.26.4 and CPython 3.10.12 through `tools/install.sh`.
- **The machine:** `david-asus`, Ubuntu 22.04.5, Linux 6.8.0-149-generic, X11.

## Files

- `runs/<scenario>/` and `control-main-fw/luff_down_held/`: `board_cosim.sh`'s files, with the large CSVs `xz`-compressed.
- `run5/`: as in the demo's runs.
- `series.log` and `control.log`: what `board_cosim.sh` printed.
- `held_cut.py`: the analysis, standard library only.

ST-LINK serials are masked, and paths are relative or masked. The md5 of every file is in `md5.txt`.
