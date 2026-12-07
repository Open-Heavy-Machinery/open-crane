# SPDX-License-Identifier: Apache-2.0
"""Files of the family pinned by SHA-256 (SOURCES.md)."""
import hashlib
import os

HERE = os.path.dirname(os.path.abspath(__file__))

PINS = {
    "otk_cosim.py": ("open-tick", "v0.6.0", "tools/cosim/otk_cosim.py",
                     "1e30396c8c2efc9bfd6ad49592e8cbf234e01a7608886530bbf6f2e9c33b2c88"),
    "boom60.yml": ("open-crank", "v1.0.0", "profiles/cranes/boom60.yml",
                   "c651da5b2841f33dcd1a619c48fa93ef39b59fbddbfb569c0822111d5cb905a5"),
}


def sha256(name):
    with open(os.path.join(HERE, name), "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def check():
    """The names whose file does not match its pin; empty when all do."""
    return [n for n, pin in PINS.items() if sha256(n) != pin[3]]
