#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The puppet view on a virtual CAN bus; run by tests/vcan_check.sh.

  check_vcan.py passive <iface>     the listener alone on a quiet bus: no frame appears
  check_vcan.py stale <iface>       sensors frames every 20 ms for 1 s, then none:
                                    stale within 100 ms plus one period, from the
                                    kernel's receive times (criterion 3, live)
  check_vcan.py replay <iface> <frames.csv[.gz]> <seconds>
                                    an open-crank frame log sent again at its own pace,
                                    from its start, for that long (tests/view_fps_check.sh)
  check_vcan.py compare <run A trace> <run B trace> <run A frames> <run B frames> <poses log>
      criterion 4: open-crank's trace with the listener attached (B) is
      byte-identical to the one without (A), up to the scenario's end;
      criterion 2: the k-th pose the listener logged is the k-th OC_CRANE_SENSORS
      on the bus, and matches the trace's row at that frame's time within the
      frame's resolution, on at least 99 % of frames.
      The runs are paced by the wall clock, so a late wake-up can make
      open-crank read a controller's frame one step later in one of them. If
      the traces part and the frame logs show such a frame first, the runs
      cannot be compared: exit 3, and tests/vcan_check.sh repeats them.
Exit 0 if the check passes, 1 if it fails.
"""
import csv
import gzip
import os
import socket
import struct
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from ohm import codec  # noqa: E402
from ohm.sources import CAN_EFF_FLAG, STALE_S, CanSource, State  # noqa: E402

RES = {"slew": 0.01, "luff": 0.025, "boom": 0.02, "rope": 0.1}
FAILS = []
NOT_COMPARABLE = 3   # exit code: the two runs' timing differs, so their traces say nothing


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}", flush=True)
    if not cond:
        FAILS.append(what)


def raw_socket(iface):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((iface,))
    return s


def passive(iface):
    print("passive: the listener alone, 2 s, a monitor counts every frame on the bus")
    mon = raw_socket(iface)
    mon.settimeout(0.05)
    src, st = CanSource(iface), State()
    seen, end = 0, time.time() + 2.0
    while time.time() < end:
        src.poll(st)
        try:
            mon.recv(16)
            seen += 1
        except socket.timeout:
            pass
    check(seen == 0, f"frames on the bus while only the listener was on it: {seen}")


def sensors_frame():
    word = (1 << 64) - 1
    for start, length, raw in ((0, 16, 4500), (16, 12, 2000), (28, 12, 2000), (40, 12, 300), (52, 12, 1000)):
        word &= ~(((1 << length) - 1) << start)
        word |= raw << start
    return struct.pack("=IB3x8s", CAN_EFF_FLAG | 0x18FF52FC, 8, word.to_bytes(8, "little"))


def stale(iface):
    print("stale, live: 50 frames 20 ms apart, then silence")
    tx = raw_socket(iface)
    src, st = CanSource(iface), State()
    f = sensors_frame()
    stale_while_sending = False
    t_next = time.time()
    for _ in range(50):
        tx.send(f)                       # the test's own sender, not the listener
        t_next += 0.020
        while time.time() < t_next:
            src.poll(st)
            if st.sensors_t is not None:
                stale_while_sending |= st.stale(src.clock())
            time.sleep(0.0005)
    last = None
    raised = None
    end = time.time() + 0.5
    while time.time() < end:
        src.poll(st)
        last = st.sensors_t
        if raised is None and st.stale(src.clock()):
            raised = src.clock()
        time.sleep(0.0005)
    check(st.counts.get("CraneSensors", 0) == 50, f"the listener received {st.counts.get('CraneSensors', 0)} of 50")
    check(not stale_while_sending, "never stale while frames arrive every 20 ms")
    after = None if raised is None else raised - last
    check(after is not None and STALE_S <= after <= STALE_S + 0.020,
          f"stale raised {after * 1e3 if after is not None else float('nan'):.1f} ms after the last frame's "
          "kernel time (100 ms plus one 20 ms period at most)")


def rows_until(path, t_end):
    with open(path) as f:
        lines = f.readlines()
    keep = [lines[0]] + [ln for ln in lines[1:] if float(ln.split(",", 1)[0]) <= t_end + 1e-9]
    return "".join(keep), len(keep) - 1


def read_frames(path):
    with open(path) as f:
        return list(csv.DictReader(ln for ln in f if not ln.startswith("#")))


def moved_frame(frames_a, frames_b, t_parted):
    """The first frame of the controller that the two runs read in different steps, with the same
    data, no later than t_parted: (id, step in A, step in B), or None."""
    by_id = [{}, {}]
    for seqs, frames in zip(by_id, (frames_a, frames_b)):
        for fr in frames:
            if fr["dir"] == "from_dut":
                seqs.setdefault(fr["id"], []).append((float(fr["t_s"]), fr["data"]))
    moved = []
    for can_id, seq_a in by_id[0].items():
        for (t_a, data_a), (t_b, data_b) in zip(seq_a, by_id[1].get(can_id, [])):
            if (t_a, data_a) != (t_b, data_b):
                if data_a == data_b and min(t_a, t_b) <= t_parted + 1e-9:
                    moved.append((min(t_a, t_b), can_id, t_a, t_b))
                break   # only the first difference: what follows it is its consequence
    return min(moved)[1:] if moved else None


def compare(trace_a, trace_b, frames_a, frames_b, poses):
    """Returns whether the two runs could be compared."""
    frames = read_frames(frames_b)
    sensors_t = []
    for fr in frames:
        if codec.pgn_of(int(fr["id"], 16)) == codec.PGN_CRANE_SENSORS:
            sensors_t.append(round(float(fr["t_s"]), 3))
    t_end = 36.0
    a, na = rows_until(trace_a, t_end)
    b, nb = rows_until(trace_b, t_end)
    print(f"criterion 4: open-crank's trace without and with the listener, rows to t = {t_end} s")
    check(na == nb == 3600, f"rows: {na} and {nb}")
    moved = None
    if a != b:
        t_parted = next((float(y.split(",", 1)[0]) for x, y in zip(a.splitlines()[1:], b.splitlines()[1:]) if x != y), None)
        moved = moved_frame(read_frames(frames_a), frames, t_parted) if t_parted is not None else None
    if moved:
        print(f"  not comparable: the traces part at t = {t_parted:.3f} s, after open-crank read the controller's frame "
              f"{moved[0]} in step {moved[1]:.3f} without the listener and {moved[2]:.3f} with it")
    else:
        check(a == b, "byte-identical")

    print("criterion 2: the listener's poses against the trace, frame by frame")
    rows = {round(float(r["t_s"]), 3): r for r in csv.DictReader(open(trace_b))}
    logged = list(csv.DictReader(open(poses)))
    sensors_t = [t for t in sensors_t if t in rows]
    check(len(logged) >= len(sensors_t) > 1700,
          f"poses logged {len(logged)}, OC_CRANE_SENSORS frames in the trace's span {len(sensors_t)}")
    good = 0
    worst = {k: 0.0 for k in RES}
    for k, t in enumerate(sensors_t[:len(logged)]):
        p, r = logged[k], rows[t]
        reev = int(p["reeving"])
        err = {
            "slew": abs((float(p["slew_deg"]) - float(r["crane.slew_deg"]) + 180.0) % 360.0 - 180.0),
            "luff": abs(float(p["luff_deg"]) - float(r["crane.luff_deg"])),
            "boom": abs(float(p["boom_m"]) - float(r["crane.boom_m"])),
            "rope": abs(float(p["hang_m"]) * reev - float(r["crane.rope_m"])),
        }
        for key in RES:
            worst[key] = max(worst[key], err[key])
        good += all(err[key] <= RES[key] + 1e-6 for key in RES)
    share = good / max(len(sensors_t), 1)
    check(share >= 0.99, f"{good} of {len(sensors_t)} poses within the frame's resolution ({100 * share:.2f} %)")
    print("  worst: " + ", ".join(f"{k} {v:.4f}" for k, v in worst.items()))
    lags = sorted(float(p["t_posed"]) - float(p["t_src"]) for p in logged)
    if lags:
        q = lambda f: lags[min(len(lags) - 1, int(f * len(lags)))] * 1e3
        print(f"  lag from the kernel's receive time to the pose, on vcan: p50 {q(0.5):.2f} ms, "
              f"p99 {q(0.99):.2f} ms, max {lags[-1] * 1e3:.2f} ms")
    return moved is None


def replay(iface, path, seconds):
    s = raw_socket(iface)
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", newline="") as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    t0 = time.monotonic()
    n = 0
    for r in rows:
        t = float(r["t_s"]) - float(rows[0]["t_s"])
        if t > seconds:
            break
        wait = t0 + t - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        data = bytes.fromhex(r["data"])
        s.send(struct.pack("=IB3x8s", int(r["id"], 16) | CAN_EFF_FLAG, len(data), data))
        n += 1
    print(f"replay: {n} frames sent over {time.monotonic() - t0:.1f} s", flush=True)


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    comparable = True
    if cmd == "passive" and len(sys.argv) == 3:
        passive(sys.argv[2])
    elif cmd == "stale" and len(sys.argv) == 3:
        stale(sys.argv[2])
    elif cmd == "replay" and len(sys.argv) == 5:
        replay(sys.argv[2], sys.argv[3], float(sys.argv[4]))
    elif cmd == "compare" and len(sys.argv) == 7:
        comparable = compare(*sys.argv[2:])
    else:
        sys.exit(__doc__)
    sys.exit(1 if FAILS else 0 if comparable else NOT_COMPARABLE)


if __name__ == "__main__":
    main()
