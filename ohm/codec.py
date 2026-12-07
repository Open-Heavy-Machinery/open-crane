# SPDX-License-Identifier: Apache-2.0
"""Decoder for the three open-crank frames the puppet view reads.

Written from open-crank's docs/bus-interface.md at v1.0.0 ("EEC1" and "The
crane's interface (v0.9)"); open-crank keeps these messages under Semantic
Versioning from 1.0.0. The view only listens, so there is a decoder and no
encoder here; the tests carry a small encoder of their own.

- OC_CRANE_SENSORS, PGN 0xFF52, from the bench, every 20 ms: slew, luff, boom,
  rope, the luffing cylinder's pressure.
- OC_CRANE_VALVES, PGN 0xFF51, from the controller, every 10 ms: four spools,
  the load moment limiter's utilisation and state.
- EEC1, PGN 61444, from each engine, every 10 ms: the engine speed.

A field above J1939's valid range for its width (0xFA, 0xFAF, 0xFAFF) is "not
available" and decodes as None.
"""
from dataclasses import dataclass
from typing import Optional

PGN_EEC1 = 0xF004
PGN_CRANE_VALVES = 0xFF51
PGN_CRANE_SENSORS = 0xFF52

ADDR_ENGINE_A = 0x00   # the superstructure's engine, which turns the crane's pump

LMB_STATES = ("normal", "warning", "stop", "n/a")

_MAX_VALID = {8: 0xFA, 12: 0xFAF, 16: 0xFAFF}


def pgn_of(can_id: int) -> int:
    """The PGN of a 29-bit J1939 identifier, the destination stripped for PDU1."""
    pgn = (can_id >> 8) & 0x3FFFF
    if ((pgn >> 8) & 0xFF) < 240:
        pgn &= 0x3FF00
    return pgn


def source_of(can_id: int) -> int:
    return can_id & 0xFF


def _bits(data: bytes, start: int, length: int) -> int:
    """A field packed least significant bit first, across bytes."""
    return (int.from_bytes(data[:8], "little") >> start) & ((1 << length) - 1)


def _value(data: bytes, start: int, length: int, res: float, offset: float = 0.0) -> Optional[float]:
    raw = _bits(data, start, length)
    if raw > _MAX_VALID[length]:
        return None
    return raw * res + offset


@dataclass(frozen=True)
class CraneSensors:
    slew_deg: Optional[float]      # 0 to 360, anticlockwise seen from above
    luff_deg: Optional[float]
    boom_m: Optional[float]
    rope_m: Optional[float]        # rope paid out
    cylinder_bar: Optional[float]


@dataclass(frozen=True)
class CraneValves:
    spool_pct: tuple               # hoist, luff, telescope, slew; None where not available
    utilisation_pct: Optional[float]
    lmb: str                       # one of LMB_STATES


@dataclass(frozen=True)
class Eec1:
    source: int
    rpm: Optional[float]


def decode_sensors(data: bytes) -> CraneSensors:
    return CraneSensors(
        slew_deg=_value(data, 0, 16, 0.01),
        luff_deg=_value(data, 16, 12, 0.025, -5.0),
        boom_m=_value(data, 28, 12, 0.02),
        rope_m=_value(data, 40, 12, 0.1),
        cylinder_bar=_value(data, 52, 12, 0.1),
    )


def decode_valves(data: bytes) -> CraneValves:
    return CraneValves(
        spool_pct=tuple(_value(data, 12 * i, 12, 0.05, -100.0) for i in range(4)),
        utilisation_pct=_value(data, 48, 8, 0.5),
        lmb=LMB_STATES[_bits(data, 56, 2)],
    )


def decode_eec1(can_id: int, data: bytes) -> Eec1:
    return Eec1(source=source_of(can_id), rpm=_value(data, 24, 16, 0.125))


def decode(can_id: int, data: bytes):
    """One frame: a CraneSensors, CraneValves or Eec1, or None if it is none
    of the three or is shorter than 8 bytes."""
    if len(data) < 8:
        return None
    pgn = pgn_of(can_id)
    if pgn == PGN_CRANE_SENSORS:
        return decode_sensors(data)
    if pgn == PGN_CRANE_VALVES:
        return decode_valves(data)
    if pgn == PGN_EEC1:
        return decode_eec1(can_id, data)
    return None
