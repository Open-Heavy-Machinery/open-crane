#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The virtual cab live on a virtual CAN bus, against open-crank v1.3.0 (ROADMAP v0.4 criteria 1 to 4).
#
#   unshare -rn tests/cab_vcan_check.sh <open-crank build dir> [python] [machine...]
#
# Run it inside a network namespace of its own (unshare -rn: no root needed once the vcan module is
# loaded), where it brings up the loopback (the page) and creates vcan0. The build must be open-crank
# v1.3.0 with open-crank-accept and open-crank-mc; its source tree is the build's parent. python defaults
# to $PY, then python3. machine: crane (the default), crane_mj (with this repository's ohm_cosim.py as the
# peer, which needs MuJoCo: the python from tools/install.sh), or both.
#
# 1. instruments: ohm_cab.py alone; tests/cab_check.py sends known frames and reads the page's events
#    (criterion 3), then the stale flags.
# 2. quiet: the page's controls stop; neutral levers on the bus within 200 ms (criterion 2).
# 3. the page in headless Chrome, if installed: a slider, the keys, the reset, the throttle, the page
#    closed (tests/cab_browser_check.py).
# 3b. pages: one page has the controls, another is read-only until it takes them (F-156); a silent
#    controller shown as lost (F-157).
# 3c. the bus: vcan0 deleted and created again, then set down and up, with the cab running; it reopens its
#    socket and its frames come back; its summary counts two falls and two reopenings (F-150).
# 4. per machine: open-crank's reference controller, open-crank-accept with the free scenario and
#    --cab 0x31, and the cab; tests/cab_check.py drives it through the page (criteria 1 and 4); Ctrl+C
#    ends the run, which must pass every criterion.
# Output and logs go to $CAB_OUT (default a temporary directory).
set -euo pipefail

BUILD=$(cd "$1" && pwd)
PYTHON=${2:-${PY:-python3}}
shift $(($# < 2 ? $# : 2))
MACHINES=("${@:-crane}")
SRC=$(cd "$BUILD/.." && pwd)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
OUT=${CAB_OUT:-$(mktemp -d)}
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
SCENARIO=scenarios/crane_mj/free_operation.csv
CAB=0x31
PORT=8765

ip link set lo up
ip link add dev vcan0 type vcan
ip link set up vcan0

PIDS=()
trap 'for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done' EXIT

start_cab() {   # start_cab <name>
    "$PYTHON" -E -s "$ROOT/ohm_cab.py" vcan0 --address "$CAB" --port "$PORT" --log "$OUT/$1.cab.csv" \
        > "$OUT/$1.cab.log" 2>&1 &
    CAB_PID=$!
    PIDS+=("$CAB_PID")
    for _ in $(seq 50); do grep -q "the page at" "$OUT/$1.cab.log" && return; sleep 0.1; done
    echo "ohm_cab.py did not start:"; cat "$OUT/$1.cab.log"; exit 1
}
stop_cab() {
    kill -INT "$CAB_PID"
    wait "$CAB_PID" || { echo "ohm_cab.py exited with an error:"; cat "$OUT/$1.cab.log"; exit 1; }
    cat "$OUT/$1.cab.log"
}

echo "== 1. the instruments (criterion 3)"
start_cab instruments
"$PYTHON" -E -s "$HERE/cab_check.py" instruments vcan0 "$PORT"
stop_cab instruments

echo "== 2. a quiet page (criterion 2)"
start_cab quiet
"$PYTHON" -E -s "$HERE/cab_check.py" quiet vcan0 "$PORT"
stop_cab quiet

echo "== 3. the page in a headless browser (criteria 1 and 2, from the page itself)"
start_cab browser
rc=0
"$PYTHON" -E -s "$HERE/cab_browser_check.py" "$PORT" "$OUT/cab-page.png" || rc=$?
if [[ $rc -eq 77 ]]; then
    echo "  skipped: no Chrome or Chromium on this machine"
elif [[ $rc -ne 0 ]]; then
    exit 1
fi
stop_cab browser

echo "== 3b. one page controls the cab (F-156), a silent controller (F-157)"
start_cab pages
"$PYTHON" -E -s "$HERE/cab_check.py" pages vcan0 "$PORT"
stop_cab pages
grep -q "the controls passed 3 times {'first': 1, 'taken': 1, 'released': 1}" "$OUT/pages.cab.log" \
    || { echo "  FAIL the cab's summary does not count the three handovers"; exit 1; }
echo "  ok   the cab's log names each handover and its summary counts them"

echo "== 3c. the bus goes away and comes back (F-150)"
start_cab bus
"$PYTHON" -E -s "$HERE/cab_check.py" bus vcan0 "$PORT"
stop_cab bus
grep -q "vcan0 down 2 times, reopened 2 times" "$OUT/bus.cab.log" \
    || { echo "  FAIL the cab's summary does not count two falls and two reopenings"; exit 1; }
echo "  ok   the cab's summary counts two falls and two reopenings"

for machine in "${MACHINES[@]}"; do
    echo "== 4. driving the crane from the cab: $machine (criteria 1 and 4)"
    peer=()
    if [[ $machine == crane_mj ]]; then
        peer=(--peer "$PYTHON -E -s $ROOT/ohm_cosim.py")
    fi
    (cd "$SRC" && exec "$BUILD/open-crank-mc" vcan0 --claim --crane) > "$OUT/$machine.mc.log" 2>&1 &
    mc=$!
    PIDS+=("$mc")
    sleep 0.3
    start_cab "$machine"
    (cd "$SRC" && exec "$BUILD/open-crank-accept" vcan0 "$SCENARIO" --machine "$machine" "${peer[@]}" --cab "$CAB" \
        --verdicts "$OUT/$machine.verdicts.csv" --trace "$OUT/$machine.trace.csv") \
        > "$OUT/$machine.accept.out" 2> "$OUT/$machine.accept.err" &
    acc=$!
    PIDS+=("$acc")
    "$PYTHON" -E -s "$HERE/cab_check.py" drive vcan0 "$PORT" "$OUT" || { tail -20 "$OUT/$machine.accept.out"; exit 1; }
    mv "$OUT/cab_events.jsonl" "$OUT/$machine.cab_events.jsonl"
    kill -INT "$acc"
    rc=0
    wait "$acc" || rc=$?
    stop_cab "$machine"
    kill -INT "$mc" 2>/dev/null || true
    wait "$mc" 2>/dev/null || true
    n=$(grep -c '^[A-Z][A-Z0-9]*,' "$SRC/${SCENARIO%.csv}.accept.csv")
    if [[ $rc -eq 0 ]] && grep -q "PASS ($n of $n criteria)" "$OUT/$machine.accept.out"; then
        echo "  ok   open-crank-accept --machine $machine --cab $CAB: $(grep -o 'stopped by Ctrl+C at [0-9.]* s' "$OUT/$machine.accept.out"), PASS ($n of $n criteria)"
    else
        echo "  FAIL open-crank-accept --machine $machine exited $rc"
        cat "$OUT/$machine.accept.out" "$OUT/$machine.accept.err"
        exit 1
    fi
done
echo "cab vcan check: ALL OK (logs in $OUT)"
