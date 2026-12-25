#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The puppet view live on a virtual CAN bus, against open-crank (ROADMAP v0.1
# criteria 2 and 4, and the passive and stale checks).
#
#   unshare -rn tests/vcan_check.sh <open-crank build dir> [python]
#
# Run it inside a network namespace of its own (unshare -rn: no root needed
# once the vcan module is loaded), where it creates vcan0. The build must be
# open-crank v1.0.0 with open-crank-sil and open-crank-mc; its source tree is
# the build's parent. python defaults to $PY, then python3.
#
# 1. passive: the listener alone on the bus; a monitor sees no frame.
# 2. stale: frames every 20 ms, then none; stale from the kernel's times.
# 3. run A: open-crank's reference controller and its SIL run the crane's
#    movements_light, wall-clock paced, without the listener.
# 4. run B: the same with ohm_view.py --can vcan0 --headless attached.
# 5. compare: A and B byte-identical; the listener's poses against B's trace.
#    If the frame logs show that the wall clock, not the listener, parted the
#    traces, 3 to 5 are repeated, TRIES times at most; then it fails.
# Output and logs go to $VCAN_OUT (default a temporary directory).
set -euo pipefail

BUILD=$(cd "$1" && pwd)
PYTHON=${2:-${PY:-python3}}
SRC=$(cd "$BUILD/.." && pwd)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
OUT=${VCAN_OUT:-$(mktemp -d)}
SCENARIO=scenarios/crane/movements_light.csv
TRIES=3
RUN_S=38          # the scenario ends at 36 s; open-crank-sil runs until interrupted
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)   # absolute: the runs below cd into open-crank's tree

ip link add dev vcan0 type vcan
ip link set up vcan0

PIDS=()
trap 'for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done' EXIT

"$PYTHON" -E -s "$HERE/check_vcan.py" passive vcan0
"$PYTHON" -E -s "$HERE/check_vcan.py" stale vcan0

run() {   # run <name> [listener]
    local name=$1 listener=${2:-} view=""
    if [[ -n $listener ]]; then
        "$PYTHON" -E -s "$ROOT/ohm_view.py" --can vcan0 --reeving 1 --headless --duration $((RUN_S + 2)) \
            --log "$OUT/$name.poses.csv" > "$OUT/$name.view.log" 2>&1 &
        view=$!
        PIDS+=($view)
        sleep 1   # the listener is up before the first frame
    fi
    (cd "$SRC" && exec "$BUILD/open-crank-mc" vcan0 --claim --crane) > "$OUT/$name.mc.log" 2>&1 &
    local mc=$!
    PIDS+=($mc)
    sleep 0.3
    # --foreground: one SIGINT, not two; open-crank-sil can die of the second before it closes its files.
    (cd "$SRC" && exec timeout --foreground -s INT $RUN_S "$BUILD/open-crank-sil" vcan0 "$SCENARIO" --machine crane \
        --trace "$OUT/$name.trace.csv" --frames "$OUT/$name.frames.csv") > "$OUT/$name.sil.log" 2>&1 || true
    kill -INT "$mc" 2>/dev/null || true
    wait "$mc" 2>/dev/null || true
    if [[ -n $listener ]]; then
        wait "$view" || { echo "the listener failed:"; cat "$OUT/$name.view.log"; exit 1; }
        cat "$OUT/$name.view.log"
    fi
}

for ((try = 1; try <= TRIES; try++)); do
    echo "run A: open-crank alone ($SCENARIO, ${RUN_S} s)"
    run A
    echo "run B: open-crank with the listener attached"
    run B listener
    rc=0
    "$PYTHON" -E -s "$HERE/check_vcan.py" compare "$OUT/A.trace.csv" "$OUT/B.trace.csv" \
        "$OUT/A.frames.csv" "$OUT/B.frames.csv" "$OUT/B.poses.csv" || rc=$?
    if ((rc == 0)); then
        echo "vcan check: ALL OK (try $try of $TRIES; logs in $OUT)"
        exit 0
    elif ((rc != 3)); then   # 3: the two runs' timing differs (check_vcan.py)
        exit "$rc"
    fi
    echo "try $try of $TRIES: not comparable"
    for f in "$OUT"/[AB].*; do mv "$f" "$OUT/try$try.${f##*/}"; done   # kept, to be looked at
done
echo "vcan check: INVALID: the runs' timing differed in each of $TRIES tries"
exit 1
