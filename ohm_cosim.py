#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""open-crane's MuJoCo crane as open-crank's external crane (v0.2, phase b).

open-crank's bench starts it as the peer of its machine crane_mj and owns
time: each 10 ms bench step it sends a STEP, this advances boom60.xml five
substeps of 2 ms (ohm/mj_crane.py) and answers. It reads no clock, so a run is
as deterministic as MuJoCo's arithmetic.

    open-crank-run --machine crane_mj scenario.csv \\
        --peer "python ohm_cosim.py"

The link is open-tick v0.6.0's lockstep co-simulation (ohm/vendor/otk_cosim.py,
pinned); the values are open-crank's OC_LOAD_EXTERNAL (load.h), named in
ohm/mj_crane.py's TO_PEER and TO_BENCH. The peer writes each actuator's
control itself: no ramp, no limiter and no sway assist of crane_core.py; the
crane's hydraulics and its controller are open-crank's.

After each answer it sends its whole qpos in one UDP datagram to localhost
(ohm/state.py), outside the lockstep, for ohm_view.py --state to draw:

  --state-port N   the port (default 47820); 0 sends none
  --record FILE    also write each datagram to FILE, for a replay
                   (ohm_view.py --state FILE --headless)
"""
import argparse
import os
import socket
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from ohm import pinned  # noqa: E402,F401  (first: refuses another MuJoCo)
from ohm import state, vendor  # noqa: E402
from ohm.mj_crane import TO_BENCH, TO_PEER, MjCrane, exchange  # noqa: E402
from ohm.vendor import otk_cosim  # noqa: E402

STEP_NS = 10_000_000


class Publisher:
    """The state, fire and forget: a datagram that cannot go is dropped, never waited for."""

    def __init__(self, port, record):
        self.sock = None
        if port:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            self.addr = ("127.0.0.1", port)
        self.rec = open(record, "wb") if record else None
        self.dropped = 0

    def publish(self, k, qpos):
        msg = state.encode(k, qpos)
        if self.sock is not None:
            try:
                self.sock.sendto(msg, self.addr)
            except OSError:
                self.dropped += 1
        if self.rec is not None:
            self.rec.write(msg)

    def close(self):
        if self.sock is not None:
            self.sock.close()
        if self.rec is not None:
            self.rec.close()


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--state-port", type=int, default=state.PORT, metavar="N")
    ap.add_argument("--record", metavar="FILE")
    args = ap.parse_args(argv)
    stale = vendor.check()
    if stale:
        print(f"ohm_cosim: {', '.join(stale)} do not match their pins (ohm/vendor/SOURCES.md)", file=sys.stderr)
        return 4
    crane = MjCrane()
    pub = Publisher(args.state_port, args.record)

    def step(k, values):
        out = exchange(crane, k, values)
        pub.publish(k, crane.d.qpos)
        return out

    peer = otk_cosim.Peer(step_ns=STEP_NS, to_peer=TO_PEER, to_bench=TO_BENCH)
    try:
        return peer.run(step)
    finally:
        pub.close()


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
