#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Try Open Heavy Machinery in one command, with no hardware: drive open-crank's
# crane from the cab in your browser, with MuJoCo computing the crane, over a
# virtual CAN bus. Linux only.
#
# Usage:
#   tools/try.sh                 set up what is missing, then start everything
#   tools/try.sh --kinematic     open-crank's own kinematic crane, no MuJoCo peer
#   tools/try.sh --view          also open the 3D view of the crane (needs a display)
#   tools/try.sh --no-open       do not open the page in a browser
#   tools/try.sh --duration S    stop after S seconds (as Ctrl+C would)
#   tools/try.sh --iface NAME    another CAN interface than vcan0
#   tools/try.sh --setup-only    set up, check the bus, start nothing
#
# Nothing needs sudo, except creating the virtual bus once per boot: the script
# checks for it and, when it is missing, prints the three lines to run, and
# runs none of them.
#
# Everything goes to $OPEN_CRANE_DIR, or ${XDG_CACHE_HOME:-~/.cache}/open-crane:
#   open-crank-v1.3.0/   open-crank, cloned at its tag and checked by commit, built (Release)
# This repository's Python packages (MuJoCo) go to .venv, as in the README, and
# open-tick's profile compiler to ~/.cache/open-tick/profile. Each step is
# skipped when it is already done, so the second start takes seconds.
#
# Ctrl+C ends the run: open-crank's oracle prints the verdict of every criterion
# and writes verdicts.csv in the current directory; then everything stops.
set -euo pipefail

OPEN_CRANK_TAG=v1.3.0
OPEN_CRANK_COMMIT=cb9201fd55b322b8bde195e2216e8318df589ec9
OPEN_CRANK_URL=https://github.com/Open-Heavy-Machinery/open-crank
CAB_ADDRESS=0x31

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DIR=${OPEN_CRANE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/open-crane}
OC=$DIR/open-crank-$OPEN_CRANK_TAG

iface=vcan0
kinematic=0
view=0
open_page=1
duration=
setup_only=0
while [[ $# -gt 0 ]]; do
    case $1 in
        --kinematic)  kinematic=1 ;;
        --view)       view=1 ;;
        --no-open)    open_page=0 ;;
        --duration)   duration=${2:?--duration needs seconds}; shift ;;
        --iface)      iface=${2:?--iface needs a name}; shift ;;
        --setup-only) setup_only=1 ;;
        -h|--help)    sed -n '4,28p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)            echo "try.sh: unknown argument '$1' (see --help)" >&2; exit 2 ;;
    esac
    shift
done

t0=$SECONDS
step() { printf '\n[%3ds] %s\n' "$((SECONDS - t0))" "$*" >&2; }
die() { echo "try.sh: $*" >&2; exit 1; }

# ---- 1. What the machine needs ---------------------------------------------
step "1/5 Checking the tools this needs"
[[ $(uname -s) == Linux ]] || die "this needs Linux: the virtual CAN bus is part of the Linux kernel (SocketCAN)."
missing=()
for tool in git cmake make cc python3 ip; do
    command -v "$tool" >/dev/null || missing+=("$tool")
done
if [[ ${#missing[@]} -gt 0 ]]; then
    echo "  missing: ${missing[*]}" >&2
    echo "  On Debian or Ubuntu they come with (run it yourself):" >&2
    echo "    sudo apt-get install git cmake build-essential python3 python3-venv iproute2" >&2
    exit 1
fi
echo "  ok       git, cmake, make, cc, python3, ip" >&2

# ---- 2. open-crank, at its tag ---------------------------------------------
step "2/5 open-crank $OPEN_CRANK_TAG (the engine, the bench and the reference controller)"
mkdir -p "$DIR"
if [[ ! -d $OC/.git ]]; then
    git clone --quiet --depth 1 --branch "$OPEN_CRANK_TAG" --recurse-submodules --shallow-submodules \
        "$OPEN_CRANK_URL" "$OC.partial"
    mv "$OC.partial" "$OC"
fi
got=$(git -C "$OC" rev-parse HEAD)
[[ $got == "$OPEN_CRANK_COMMIT" ]] ||
    die "$OC is at $got, not $OPEN_CRANK_TAG ($OPEN_CRANK_COMMIT): remove that directory and start again."
"$OC/external/open-tick/tools/profile/install.sh" >/dev/null
if [[ ! -x $OC/build/open-crank-accept || ! -x $OC/build/open-crank-mc ]]; then
    echo "  building (Release), once: about a minute" >&2
    cmake -S "$OC" -B "$OC/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
    cmake --build "$OC/build" -j "$(nproc)" --target open-crank-accept open-crank-mc >/dev/null
fi
echo "  ok       $OC/build" >&2

# ---- 3. this repository's Python (MuJoCo) -----------------------------------
step "3/5 open-crane's Python packages (MuJoCo), in $here/.venv"
unset PYTHONPATH   # ROS sets one, and it would come before .venv's packages
PY=$here/.venv/bin/python
if [[ ! -x $PY ]]; then
    python3 -c 'import sys; sys.exit(not (3, 10) <= sys.version_info[:2] <= (3, 12))' ||
        die "$(python3 --version) cannot install the pinned packages: CPython 3.10 to 3.12 is needed."
    python3 -m venv "$here/.venv"
fi
"$PY" -m pip install --quiet --disable-pip-version-check -r "$here/requirements.txt"
echo "  ok       $here/.venv" >&2

# ---- 4. the virtual CAN bus ------------------------------------------------
step "4/5 The CAN bus: $iface"
if ! ip link show "$iface" >/dev/null 2>&1 || ! ip link show "$iface" | grep -q '[<,]UP[,>]'; then
    echo "  $iface is missing or down. Creating it needs sudo, once per boot; run:" >&2
    if [[ $iface == vcan* ]]; then
        echo "    sudo modprobe vcan" >&2
        ip link show "$iface" >/dev/null 2>&1 || echo "    sudo ip link add dev $iface type vcan" >&2
    fi
    echo "    sudo ip link set up $iface" >&2
    echo "  then start tools/try.sh again: everything else is ready." >&2
    exit 3
fi
echo "  ok       $iface is up" >&2
if [[ $setup_only == 1 ]]; then
    step "Set up in $((SECONDS - t0)) s. Start it with tools/try.sh"
    exit 0
fi

# ---- 5. start the nodes ----------------------------------------------------
step "5/5 Starting the controller, the cab and the crane"
logs=$(mktemp -d)
pids=()
stop_all() {
    for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done
    wait 2>/dev/null || true
}
trap stop_all EXIT

"$OC/build/open-crank-mc" "$iface" --claim --crane >"$logs/controller.log" 2>&1 &
pids+=($!)

cab_args=("$iface" --address "$CAB_ADDRESS")
[[ $open_page == 1 ]] && cab_args+=(--open)
"$PY" "$here/ohm_cab.py" "${cab_args[@]}" >"$logs/cab.log" 2>&1 &
pids+=($!)

if [[ $view == 1 ]]; then
    "$PY" "$here/ohm_view.py" --state udp >"$logs/view.log" 2>&1 &
    pids+=($!)
fi
sleep 0.5
for p in "${pids[@]}"; do
    kill -0 "$p" 2>/dev/null || { cat "$logs"/*.log >&2; die "a node did not start (logs above)."; }
done

if [[ $kinematic == 1 ]]; then
    machine=(--machine crane)
else
    state_port=()
    [[ $view == 1 ]] || state_port=(--state-port 0)
    machine=(--machine crane_mj --peer "$PY $here/ohm_cosim.py ${state_port[*]}")
fi

cat >&2 <<EOF

  The cab:  http://127.0.0.1:8765/   (click on the page first, so that it has the keyboard)
    arrows  boom up / down, hook down / up      W S  telescope out / in
    A D     slew left / right                   Space  every lever to 0
    Hold → (boom down) to reach the load moment limiter: pre-warning at 90 %, cut at 100 %.
  Watch the frames:  candump $iface   (from can-utils, in another terminal)
  Ctrl+C ends the run and prints the oracle's verdicts.   Logs: $logs
EOF
step "Running ($((SECONDS - t0)) s to here)"

run=("$OC/build/open-crank-accept" "$iface" "$OC/scenarios/crane_mj/free_operation.csv"
     "${machine[@]}" --cab "$CAB_ADDRESS" --verdicts verdicts.csv)
rc=0
if [[ -n $duration ]]; then
    timeout --foreground --preserve-status -s INT "$duration" "${run[@]}" || rc=$?
else
    "${run[@]}" || rc=$?
fi
echo >&2
if [[ $rc == 0 ]]; then
    echo "try.sh: every criterion passed; verdicts in $PWD/verdicts.csv" >&2
else
    echo "try.sh: the run ended with status $rc; verdicts in $PWD/verdicts.csv, logs in $logs" >&2
fi
exit "$rc"
