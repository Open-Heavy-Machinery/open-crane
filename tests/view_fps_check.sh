#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The view's frame rate from a free run, not only from --duration (F-151).
#
#   unshare -rn xvfb-run -a -s "-screen 0 1920x1080x24" tests/view_fps_check.sh [python]
#
# In a network namespace of its own, with an X server, it creates vcan0 and replays
# tests/data/movements_light.frames.csv.gz on it while the puppet view (ohm_view.py --can vcan0, a window)
# runs three ways: with --duration, stopped by SIGINT (Ctrl+C), and stopped by SIGTERM. Each must exit 0,
# print its `ohm_view: ...; fps N` line, and give tools/measure_view.py what it needs: the lag and the
# frames per second. The thresholds are not checked here (software OpenGL under Xvfb is slow); that
# measure_view.py reads the run is. python defaults to $PY, then python3. Logs go to $FPS_OUT.
set -euo pipefail

PYTHON=${1:-${PY:-python3}}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
OUT=${FPS_OUT:-$(mktemp -d)}
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
RUN_S=5

ip link add dev vcan0 type vcan
ip link set up vcan0
FAIL=0

for how in duration SIGINT SIGTERM; do
    extra=()
    [[ $how == duration ]] && extra=(--duration "$RUN_S")
    "$PYTHON" -E -s "$ROOT/ohm_view.py" --can vcan0 "${extra[@]}" --log "$OUT/$how.poses.csv" \
        > "$OUT/$how.view.log" 2>&1 &
    view=$!
    sleep 1   # the window is up before the first frame
    "$PYTHON" -E -s "$HERE/check_vcan.py" replay vcan0 "$ROOT/tests/data/movements_light.frames.csv.gz" "$RUN_S" &
    feed=$!
    if [[ $how != duration ]]; then
        sleep "$RUN_S"
        kill -s "${how#SIG}" "$view"
    fi
    rc=0
    wait "$view" || rc=$?
    wait "$feed" || true
    tail -1 "$OUT/$how.view.log"
    mrc=0
    "$PYTHON" -E -s "$ROOT/tools/measure_view.py" "$OUT/$how.poses.csv" "$OUT/$how.view.log" \
        --out "$OUT/$how.summary.txt" > /dev/null || mrc=$?
    fps=$(grep -o 'window: [0-9.]* frames per second' "$OUT/$how.summary.txt" 2>/dev/null || true)
    want="fps"
    [[ $how != duration ]] && want="stopped by $how;"
    if [[ $rc -eq 0 && $mrc -ne 2 && -n $fps ]] && grep -q "$want" "$OUT/$how.view.log"; then
        echo "  ok   $how: the view exited 0 and printed its fps; measure_view.py read the run ($fps, exit $mrc)"
    else
        echo "  FAIL $how: the view exited $rc, measure_view.py exited $mrc"
        cat "$OUT/$how.view.log"
        FAIL=1
    fi
done
[[ $FAIL -eq 0 ]] && echo "view fps check: ALL OK (logs in $OUT)" || { echo "view fps check: FAILED"; exit 1; }
