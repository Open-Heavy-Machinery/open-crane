#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# tools/try.sh as a newcomer runs it, in CI, with an empty cache:
#   1. a missing bus, from the empty cache: everything set up, then exit 3 with the
#      sudo lines printed and nothing started; it prints how long the setup took;
#   2. the start on vcan0 with MuJoCo's crane: the cab's page
#      answers, the bus carries the controller's and the cab's frames, and the
#      run, stopped after its --duration as Ctrl+C would stop it, passes every
#      criterion;
#   3. a second start skips every setup step.
# Usage: tests/try_check.sh <can interface that is up>   (needs curl and python3)
set -uo pipefail
IF=$1
ROOT=$(cd "$(dirname "$0")/.." && pwd)
W=$(mktemp -d)
fails=0
ok() { echo "PASS  $1"; }
bad() { echo "FAIL  $1"; fails=$((fails + 1)); }

# 1. a bus that is not there
"$ROOT/tools/try.sh" --iface vcan9 --no-open >"$W/nobus.out" 2>&1
rc=$?
if [[ $rc == 3 ]] && grep -q 'sudo ip link add dev vcan9 type vcan' "$W/nobus.out" && ! pgrep -f open-crank-mc >/dev/null; then
    ok "a missing bus: exit 3, the sudo lines printed, nothing started"
else
    bad "a missing bus: exit $rc"; cat "$W/nobus.out"
fi

# 2. the run, the page and the bus
(cd "$W" && "$ROOT/tools/try.sh" --iface "$IF" --no-open --duration 40 >"$W/run.out" 2>&1; echo $? >"$W/run.rc") &
runner=$!
page=000
for _ in $(seq 1 120); do
    if grep -q 'Running (' "$W/run.out" 2>/dev/null; then
        sleep 3
        page=$(curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:8765/ || true)
        python3 -I - "$IF" >"$W/ids.txt" <<'PY'
import socket, struct, sys, time
s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.bind((sys.argv[1],))
s.settimeout(0.5)
ids, end = set(), time.time() + 2
while time.time() < end:
    try:
        can_id = struct.unpack("=I", s.recv(16)[:4])[0] & 0x1FFFFFFF
        ids.add("%08X" % can_id)
    except socket.timeout:
        pass
print(" ".join(sorted(ids)))
PY
        break
    fi
    sleep 1
done
wait "$runner"
rc=$(cat "$W/run.rc" 2>/dev/null || echo none)
# The first call (the missing bus) is the one that set everything up from the empty cache.
sed -n 's/^\[ *\([0-9]*\)s\] 4\/5.*/the first start, from an empty cache, to the bus check: \1 s/p' "$W/nobus.out"
sed -n 's/^\[ *\([0-9]*\)s\] Running.*/the next start, to running: \1 s/p' "$W/run.out"
[[ $page == 200 ]] && ok "the cab's page answers on 127.0.0.1:8765" || bad "the cab's page: HTTP $page"
ids=$(cat "$W/ids.txt" 2>/dev/null)
grep -q '0CFF5127' <<<"$ids" && grep -q '18FF5031' <<<"$ids" &&
    ok "on $IF: the controller's valves (0CFF5127) and the cab's levers (18FF5031)" ||
    bad "on $IF, the frames seen: $ids"
summary=$(grep -o 'PASS ([0-9]* of [0-9]* criteria)' "$W/run.out" | tail -1)
n=$(sed -n 's/PASS (\([0-9]*\) of \([0-9]*\) criteria)/\1 \2/p' <<<"$summary")
if [[ $rc == 0 && -n $n && ${n% *} == "${n#* }" && -s $W/verdicts.csv ]]; then
    ok "the run, stopped after 40 s: exit 0, $summary, verdicts.csv written"
else
    bad "the run: exit $rc, '$summary'"; cat "$W/run.out"
fi

# 3. the second start
start=$SECONDS
"$ROOT/tools/try.sh" --iface "$IF" --setup-only >"$W/again.out" 2>&1
rc=$?
if [[ $rc == 0 ]] && ! grep -q 'building\|Downloading\|Cloning' "$W/again.out"; then
    ok "a second start sets nothing up again ($((SECONDS - start)) s)"
else
    bad "a second start: exit $rc"; cat "$W/again.out"
fi
pkill -f "ohm_cab.py $IF" 2>/dev/null || true
echo "$fails failure(s)"
[[ $fails == 0 ]]
