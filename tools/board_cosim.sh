#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# ROADMAP v0.3: open-crank's Level 1 board against MuJoCo in real time. For
# each crane_mj scenario named, in this order:
#   1. ohm_view.py --state udp in a window, logging its poses (criterion 3);
#   2. the board reset through its ST-LINK (open-crank tools/board/reset.sh);
#   3. open-crank-accept on the CAN interface, paced by the wall clock, with
#      ohm_cosim.py as the crane's peer: verdicts, trace, frames and each
#      step's lateness (criteria 1 and 2);
#   4. the figures: tools/measure_lateness.py and tools/measure_view.py.
#
# Usage: tools/board_cosim.sh <open-crank checkout> <its build dir> <L1 ST-LINK serial> <out dir> <scenario>...
#   <scenario>  a name in <open-crank>/scenarios/crane_mj/, without .csv
#   CAN_IFACE   the interface (default can0), up at 250 kbit/s, the board on it
#   VIEW=0      no window: criteria 1 and 2 only
#
# The board must run oc-stm32g4-demo-crane (open-crank tools/board/flash.sh
# demo-crane --serial <L1 serial>), and nothing else may talk on the bus.
# Install, build and flash before: this script measures, nothing else.
# Exit 0 every scenario passed and every figure met its criterion, 1 otherwise.
set -uo pipefail

[[ $# -ge 5 ]] || { sed -n 4,22p "$0" | sed 's/^# \{0,1\}//'; exit 2; }
CRANK=$(cd "$1" && pwd); BUILD=$(cd "$2" && pwd); SERIAL=$3; OUT=$4; shift 4
HERE=$(cd "$(dirname "$0")/.." && pwd)
IFACE=${CAN_IFACE:-can0}
PY=$HERE/.venv/bin/python
[[ -x $PY ]] || { echo "board_cosim: no $PY: set up .venv first (README)" >&2; exit 2; }
unset PYTHONPATH   # ROS sets one, and it would come before .venv's packages
mkdir -p "$OUT" && OUT=$(cd "$OUT" && pwd)   # absolute: open-crank-accept runs in $CRANK
fail=0

for name in "$@"; do
    scen=$CRANK/scenarios/crane_mj/$name.csv
    [[ -f $scen ]] || { echo "board_cosim: no $scen" >&2; exit 2; }
    end=$(awk -F, '$2 == "end" { print int($1) + 1 }' "$scen")
    d=$OUT/$name; mkdir -p "$d"
    echo "== $name ($end s)"
    view=
    if [[ ${VIEW:-1} != 0 ]]; then
        { "$PY" "$HERE/ohm_view.py" --state udp --duration $((end + 6)) --log "$d/poses.csv" > "$d/view.log" 2>&1 & }
        view=$!
        sleep 3   # the window opens and binds its socket before the first state
    fi
    OC_STLINK_SERIAL=$SERIAL "$CRANK/tools/board/reset.sh" > "$d/reset.log" 2>&1 || { echo "  reset failed" >&2; fail=1; }
    (cd "$CRANK" && "$BUILD/open-crank-accept" "$IFACE" "scenarios/crane_mj/$name.csv" --machine crane_mj \
        --peer "$PY $HERE/ohm_cosim.py" --verdicts "$d/verdicts.csv" --trace "$d/trace.csv" \
        --frames "$d/frames.csv" --lateness "$d/lateness.csv") > "$d/accept.log" 2>&1
    rc=$?
    tail -1 "$d/accept.log" | sed 's/^/  /'
    [[ $rc == 0 ]] || fail=1
    "$PY" -E -s "$HERE/tools/measure_lateness.py" "$d/lateness.csv" --out "$d/lateness.txt" | sed 's/^/  /' || fail=1
    if [[ -n $view ]]; then
        wait "$view"
        "$PY" -E -s "$HERE/tools/measure_view.py" "$d/poses.csv" "$d/view.log" --out "$d/view.txt" | sed 's/^/  /' || fail=1
    fi
done
exit $fail
