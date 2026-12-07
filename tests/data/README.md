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

Both are gzipped without a timestamp (`gzip -n`), so the same content gives the same bytes. `movements_light` moves one lever at a time with a light hook: hoist, luff, telescope, then slew. Its boom stays between 40.0 and 40.553 m, its luff between 75.0° and 79.922°, and it slews from 0° to 77.055°, so none of its rows is clipped; `tests/test_ohm.py` checks the clipping on a pose of its own.
