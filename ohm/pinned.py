# SPDX-License-Identifier: Apache-2.0
"""Refuses to start with another MuJoCo than requirements.txt's.

MuJoCo's Python bindings change between versions, and PYTHONPATH (ROS sets one)
puts its packages before a virtual environment's own. Without this check, a wrong
version opens the window and fails later. Import it before anything uses MuJoCo.
"""
import pathlib
import sys

import mujoco

_WANTED = next(line.split("==")[1].split()[0]
               for line in (pathlib.Path(__file__).parents[1] / "requirements.txt").read_text(encoding="utf-8").splitlines()
               if line.startswith("mujoco=="))
if mujoco.__version__ != _WANTED:
    sys.exit(f"open-crane needs MuJoCo {_WANTED}, but Python loaded {mujoco.__version__} from {mujoco.__file__}.\n"
             "Activate the virtual environment. If it is active, PYTHONPATH (ROS sets it) is hiding its packages: "
             "run `unset PYTHONPATH`, then `pip install -r requirements.txt` again.")
