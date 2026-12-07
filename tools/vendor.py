#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare ohm/vendor's copies with the repositories they come from (ohm/vendor/SOURCES.md).

    tools/vendor.py --check <open-tick checkout> <open-crank checkout>

For each pinned file: the file at its tag in that repository (git show), its
SHA-256 against the pin, and the copy here against the pin. Exit 0 when all
three agree for every file, 1 otherwise. Standard library only; it reads the
repositories, never writes them.
"""
import argparse
import hashlib
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from ohm import vendor  # noqa: E402


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", nargs=2, metavar=("OPEN_TICK", "OPEN_CRANK"), required=True)
    args = ap.parse_args(argv)
    repos = {"open-tick": args.check[0], "open-crank": args.check[1]}
    bad = 0
    for name, (repo, tag, path, pin) in vendor.PINS.items():
        r = subprocess.run(["git", "-C", repos[repo], "show", f"{tag}:{path}"], capture_output=True)
        if r.returncode != 0:
            print(f"  FAIL {name}: {repo} has no {path} at {tag} ({r.stderr.decode().strip()})")
            bad += 1
            continue
        theirs = hashlib.sha256(r.stdout).hexdigest()
        ours = vendor.sha256(name)
        ok = theirs == pin == ours
        bad += not ok
        print(f"  {'ok  ' if ok else 'FAIL'} {name}: {repo} {tag} {theirs[:12]}…, pin {pin[:12]}…, copy {ours[:12]}…")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
