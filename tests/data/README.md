# Test fixtures

Both files come from one run of open-crank `v1.0.0` (`fcfba73`), in memory, with its reference controller:

```bash
./build/open-crank-run --machine crane scenarios/crane/movements_light.csv --trace t.csv --frames f.csv
```

open-crank was built with `-DCMAKE_BUILD_TYPE=Release` (gcc 11.4). `tools/fixtures.py <open-crank build>` writes them, and `--check` compares them with a fresh run (CI's `vcan` job does).

| File | What | md5 of the uncompressed file |
|---|---|---|
| `movements_light.trace.csv.gz` | the trace, whole: 3600 rows, one per 10 ms | `c4d96b3669bae0e36740763869be9a7d` |
| `movements_light.frames.csv.gz` | the frame log, only OC_CRANE_SENSORS, OC_CRANE_VALVES and EEC1 (12,524 frames) | `bc68695e877f05d14f855192aefff359` |
| `held_cut.candump.log.xz` | two excerpts of `candump -L` logs recorded on the Level 1 board, only the cab's OC_CRANE_LEVERS (`0x31`) and the controller's OC_CRANE_VALVES (`0x27`): 3437 frames, below | `45504b476d43dbb81c67dbabaf3b6776` |

Both are gzipped without a timestamp (`gzip -n`), so the same content gives the same bytes. `movements_light` moves one lever at a time with a light hook: hoist, luff, telescope, then slew. Its boom stays between 40.0 and 40.553 m, its luff between 75.0° and 79.922°, and it slews from 0° to 77.055°, so none of its rows is clipped; `tests/test_ohm.py` checks the clipping on a pose of its own.

`held_cut.candump.log.xz` is for `tests/test_held_cut.py`. Its frames are copied from the recordings, unchanged, in time order:
1. **open-crank v1.2.0**, 67.8 to 79.3 s of [the demo's run4](../../docs/measurements/2026-12-08-demo-cut1-board/README.md) (1726 frames). The boom is luffed down into the limiter's stop with the lever held. The stop releases and the luff spool opens again, to 100 %: one episode, one reopening.
2. **open-crank v1.3.0**, 134.4 to 145.8 s of [the demo's run1 on v1.3.0](../../docs/measurements/2026-12-08-demo-v130-board/README.md) (1711 frames). The same movement, with the cut held (SR-43): the limiter leaves its stop for 4.3 s while the lever is held, and the spool stays shut.

The windows above are in seconds from the start of each recording's `candump.log.xz`. The frames keep the recordings' own wall-clock timestamps, so the two excerpts are hours apart, and the test splits them at that gap.
