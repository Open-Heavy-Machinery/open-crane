#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# open-crane's Python, reproducible and without sudo: a venv of its own with
# MuJoCo, NumPy, glfw and Pillow, every file pinned by SHA-256
# (tools/requirements.lock, pip --require-hashes, wheels only). The system
# Python, ~/.local and the system packages are never touched.
#
# Usage:
#   tools/install.sh           install what is missing, then print the venv's python
#   tools/install.sh --check   install nothing; exit 1 if the venv is missing or stale
#
# The directory is $OPEN_CRANE_DIR, or ${XDG_CACHE_HOME:-~/.cache}/open-crane:
#   venv/          the venv; venv/.lock.sha256 names the requirements.lock it was built from
#   python         the launcher: the venv's python with -E -s, so that PYTHONPATH
#                  (ROS sets one; some shells add ~/.local) and the user's
#                  site-packages cannot put another MuJoCo before the venv's
#   MANIFEST.txt   what was installed, from which pins
# Messages go to stderr; stdout is only the launcher's path, so
#   PY=$(tools/install.sh) && "$PY" drive_crane.py
#
# Needs CPython 3.10 to 3.12: python3 on PATH, or the one named by
# $OPEN_CRANE_PYTHON. The lock has the wheels for those (see its header).
set -euo pipefail

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DIR=${OPEN_CRANE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/open-crane}
LOCK=$here/requirements.lock
VENV=$DIR/venv
PY=${OPEN_CRANE_PYTHON:-python3}

check=0
for arg in "$@"; do
    case $arg in
        --check)   check=1 ;;
        -h|--help) sed -n '4,23p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)         echo "install.sh: unknown argument '$arg'" >&2; exit 2 ;;
    esac
done

# Every Python call runs isolated from the user's environment: no PYTHONPATH
# (ROS sets one), no user site-packages, no pip configuration files.
py_clean() { env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 PIP_CONFIG_FILE=/dev/null "$@"; }

sha256() { if command -v sha256sum >/dev/null; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi; }
lock_sha=$(sha256 "$LOCK")

venv_ok() {
    [[ -f $VENV/.lock.sha256 && $(cat "$VENV/.lock.sha256") == "$lock_sha" && -x $VENV/bin/python ]] &&
        py_clean "$VENV/bin/python" -I -c 'import mujoco, numpy, glfw, PIL' 2>/dev/null
}

if venv_ok; then
    echo "  ok       venv $VENV (requirements.lock ${lock_sha:0:12}…)" >&2
elif [[ $check == 1 ]]; then
    echo "  MISSING  venv $VENV, or it was built from another requirements.lock: run tools/install.sh" >&2
    exit 1
else
    command -v "$PY" >/dev/null || { echo "install.sh: $PY not found; CPython 3.10 to 3.12 is needed" >&2; exit 2; }
    pyv=$(py_clean "$PY" -I -c 'import sys; print("%s %d.%d" % (sys.implementation.name, *sys.version_info[:2]))')
    case $pyv in
        "cpython 3.10"|"cpython 3.11"|"cpython 3.12") ;;
        *) echo "install.sh: $PY is $pyv; the lock has wheels for CPython 3.10 to 3.12 (set OPEN_CRANE_PYTHON or put one first on PATH)" >&2; exit 2 ;;
    esac
    echo "install.sh: creating $VENV from requirements.lock (${pyv#* })" >&2
    mkdir -p "$DIR"
    # Built in place (a venv's scripts hard-code its path). The marker is
    # written last: an interrupted install has none and is rebuilt.
    rm -rf "$VENV"
    py_clean "$PY" -I -m venv "$VENV"
    py_clean "$VENV/bin/python" -I -m pip install --isolated --disable-pip-version-check --no-input \
        --require-hashes --only-binary :all: -r "$LOCK" >&2
    {
        echo "date=$(date '+%Y-%m-%d %H:%M:%S %z')"
        echo "python=$("$VENV/bin/python" -c 'import sys; print(sys.version.split()[0])')"
        echo "requirements.lock_sha256=$lock_sha"
        py_clean "$VENV/bin/python" -I -m pip freeze --isolated --disable-pip-version-check | sed 's/^/pip: /'
    } > "$DIR/MANIFEST.txt"
    echo "$lock_sha" > "$VENV/.lock.sha256"
    echo "  ok       venv $VENV" >&2
fi
# The launcher, rewritten on every run so that an older venv gets it too.
LAUNCHER=$DIR/python
want="#!/bin/sh
# open-crane's Python (tools/install.sh): the venv's, isolated from PYTHONPATH
# and the user's site-packages, which can hold another MuJoCo.
exec \"$VENV/bin/python\" -E -s \"\$@\""
if [[ ! -x $LAUNCHER || $(cat "$LAUNCHER") != "$want" ]]; then
    printf '%s\n' "$want" > "$LAUNCHER.tmp" && chmod +x "$LAUNCHER.tmp" && mv "$LAUNCHER.tmp" "$LAUNCHER"
fi
echo "$LAUNCHER"
