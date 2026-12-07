# SPDX-License-Identifier: Apache-2.0
"""open-crank's crane boom60, read from its profile (ohm/vendor/boom60.yml).

Every number of the MuJoCo crane's shape comes from here, not from memory:
the generator (gen_boom60.py), the peer (ohm_cosim.py) and the tests read the
same file, pinned by SHA-256 (ohm/vendor/SOURCES.md).

The profile is open-tick's profile format (YAML, one `value:` per field). This
reads only that shape, with the standard library: a field is a key at two
spaces under `crane:`, its value the `value:` line under it (a number or a
list of [x, y] points).
"""
import ast
import os
from dataclasses import dataclass

from .vendor import HERE as VENDOR

PROFILE = os.path.join(VENDOR, "boom60.yml")


def read_profile(path=PROFILE):
    """The crane section's fields: {name: value}."""
    fields, key, in_crane = {}, None, False
    with open(path) as fh:
        for raw in fh:
            line = raw.rstrip("\n")
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            if not line.startswith(" "):
                in_crane = line.strip() == "crane:"
                continue
            if not in_crane:
                continue
            if line.startswith("  ") and not line.startswith("   ") and line.strip().endswith(":"):
                key = line.strip()[:-1]
            elif key is not None and line.strip().startswith("value:"):
                fields[key] = ast.literal_eval(line.strip()[len("value:"):].strip())
    return fields


@dataclass(frozen=True)
class Boom60:
    pivot_height_m: float
    pivot_offset_m: float
    luff_min_deg: float
    luff_max_deg: float
    boom_min_m: float
    boom_max_m: float
    rope_max_m: float
    hook_min_hang_m: float
    boom_mass_t: float
    boom_cg_frac: float
    base_inertia_kgm2: float
    tele_friction_kn: float
    slew_friction_knm: float
    luff_l_per_deg: float
    chart_moment_tm: tuple
    chart_max_t: tuple

    @property
    def luff_m3_per_rad(self):
        """The luffing cylinder's displacement per radian (open-crank's crane.c, luff_m3_per_rad())."""
        return self.luff_l_per_deg * 1e-3 * 180.0 / 3.14159265358979323846


def load(path=PROFILE):
    f = read_profile(path)
    names = Boom60.__dataclass_fields__
    missing = [n for n in names if n not in f]
    if missing:
        raise ValueError(f"{path}: no {', '.join(missing)} in its crane section")
    return Boom60(**{n: (tuple(tuple(p) for p in f[n]) if isinstance(f[n], list) else float(f[n])) for n in names})


G = 9.81  # m/s², as open-crank's crane.c


def load_from_cylinder_t(b, luff_rad, boom_m, cylinder_bar):
    """The load [t] open-crank's limiter computes from the luffing cylinder's pressure (crane.c,
    crane_load_from_cylinder_t(); the controller's MC_CRANE is the same calibration)."""
    import math
    arm = boom_m * math.cos(luff_rad)
    if not arm > 1e-6:
        return 0.0
    moment = cylinder_bar * 1e5 * b.luff_m3_per_rad
    boom = G * 1000.0 * b.boom_mass_t * b.boom_cg_frac * arm
    return max((moment - boom) / (G * 1000.0 * arm), 0.0)
