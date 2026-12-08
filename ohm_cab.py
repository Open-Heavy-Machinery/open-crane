#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""open-crane's virtual cab (v0.4): operate open-crank's crane from a page in your browser.

One process. It is a node of its own on a SocketCAN bus, and it serves the page on this machine only.
- **On the bus**, from its own source address (default 0x31, "Cab Controller - Primary" in J1939's
  preferred-address table): OC_CRANE_LEVERS and OC_OPERATOR every 20 ms. It reads the instruments from
  what the bus already carries.
- **The page**, at http://127.0.0.1:PORT/: the controls go back by POST, and the state comes to the page
  by Server-Sent Events, 20 times a second. Python's standard library only.

If the page goes quiet for 150 ms (closed, hidden, or its tab frozen), the cab sends neutral levers. If
this process stops, it sends nothing, and the controller counts levers older than 200 ms as 0.

  ohm_cab.py vcan0                       the cab at 0x31, the page at http://127.0.0.1:8765/
  ohm_cab.py can0 --address 0x32 --port 8800 --open

With open-crank v1.2.0's free operation (docs/cab.md):
  open-crank-accept vcan0 scenarios/crane_mj/free_operation.csv --machine crane_mj --peer "..." --cab 0x31
"""
import argparse
import json
import os
import select
import signal
import socket
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from ohm import cab as cabcore

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "ohm", "cab_page.html")
HOST = "127.0.0.1"          # the page is served on this machine only, by design
EVENT_PERIOD_S = 0.050      # the state to the page: 20 times a second

CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")


def parse(argv):
    ap = argparse.ArgumentParser(description="open-crane's virtual cab for open-crank's crane")
    ap.add_argument("iface", help="SocketCAN interface, such as vcan0 or can0")
    ap.add_argument("--address", type=lambda s: int(s, 0), default=cabcore.CAB_ADDRESS,
                    help=f"the cab's source address (default {cabcore.CAB_ADDRESS:#04x}); give the same to "
                         "open-crank's --cab")
    ap.add_argument("--port", type=int, default=8765, help="the page's port on 127.0.0.1 (0: any free one)")
    ap.add_argument("--open", action="store_true", help="open the page in your browser")
    ap.add_argument("--duration", type=float, default=None, metavar="S", help="stop after S seconds")
    ap.add_argument("--log", metavar="CSV", help="write every frame the cab sends: t_s, id, data")
    return ap.parse_args(argv)


class Node:
    """The cab on the bus: a thread that sends on time and takes what it reads."""

    def __init__(self, iface, cab, log=None):
        self.cab = cab
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.log = log
        self.errors = 0
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
        s.bind((iface,))
        s.setblocking(False)
        self.sock = s

    def run(self):
        while not self.stop.is_set():
            now = time.monotonic()
            with self.lock:
                frames = self.cab.due(now)
                wait = max(0.0, min(self.cab.next_tx - time.monotonic(), 0.005))
            for can_id, data in frames:
                try:
                    self.sock.send(FRAME.pack(can_id | CAN_EFF_FLAG, len(data), data))
                    if self.log:
                        self.log.write(f"{now:.6f},{can_id:08X},{data.hex()}\n")
                except OSError:
                    self.errors += 1   # a full queue or a bus-off: the next period tries again
            ready, _, _ = select.select([self.sock], [], [], wait)
            while ready:
                try:
                    raw = self.sock.recv(FRAME.size)
                except BlockingIOError:
                    break
                can_id, dlc, data = FRAME.unpack(raw)
                if can_id & CAN_EFF_FLAG:
                    with self.lock:
                        self.cab.take(can_id & CAN_EFF_MASK, data[:dlc], time.monotonic())


def handler_for(node, port_ref):
    page = open(PAGE, "rb").read()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def _host_ok(self):
            # Only this machine's own names: a page elsewhere cannot reach the cab through a name that
            # resolves here (DNS rebinding).
            host = self.headers.get("Host", "")
            return host in (f"127.0.0.1:{port_ref[0]}", f"localhost:{port_ref[0]}")

        def _reply(self, code, body=b"", ctype="text/plain; charset=utf-8"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self._host_ok():
                return self._reply(403, b"only from this machine\n")
            if self.path in ("/", "/index.html"):
                return self._reply(200, page, "text/html; charset=utf-8")
            if self.path == "/events":
                return self._events()
            return self._reply(404, b"not found\n")

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.close_connection = True
            try:
                while not node.stop.is_set():
                    with node.lock:
                        snap = node.cab.snapshot(time.monotonic())
                    self.wfile.write(b"data: " + json.dumps(snap).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(EVENT_PERIOD_S)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            if not self._host_ok():
                return self._reply(403, b"only from this machine\n")
            # JSON only: a form posted by another site cannot carry it without a preflight, which is
            # never answered here.
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                return self._reply(415, b"application/json only\n")
            n = int(self.headers.get("Content-Length", "0") or 0)
            body = self.rfile.read(min(n, 4096))
            try:
                msg = json.loads(body or b"{}")
                if not isinstance(msg, dict):
                    raise ValueError("an object")
                with node.lock:
                    if self.path == "/control":
                        node.cab.control(msg, time.monotonic())
                    elif self.path == "/heartbeat":
                        node.cab.heartbeat(time.monotonic())
                    else:
                        return self._reply(404, b"not found\n")
            except (ValueError, TypeError) as e:
                return self._reply(400, f"{e}\n".encode())
            return self._reply(204)

    return Handler


def main(argv=None):
    args = parse(sys.argv[1:] if argv is None else argv)
    try:
        cab = cabcore.Cab(args.address)
    except ValueError as e:
        print(f"ohm_cab.py: {e}", file=sys.stderr)
        return 2
    log = open(args.log, "w") if args.log else None
    if log:
        log.write("t_s,id,data\n")
    try:
        node = Node(args.iface, cab, log)
    except OSError as e:
        print(f"ohm_cab.py: {args.iface}: {e}", file=sys.stderr)
        return 2
    port_ref = [args.port]
    server = ThreadingHTTPServer((HOST, args.port), handler_for(node, port_ref))
    server.daemon_threads = True
    port_ref[0] = server.server_address[1]
    url = f"http://{HOST}:{port_ref[0]}/"
    print(f"ohm_cab.py: the cab at {args.address:#04x} on {args.iface}; the page at {url}", flush=True)

    threads = [threading.Thread(target=node.run, daemon=True), threading.Thread(target=server.serve_forever, daemon=True)]
    for th in threads:
        th.start()
    if args.open:
        import webbrowser
        webbrowser.open(url)

    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    done.wait(args.duration)
    node.stop.set()
    server.shutdown()
    threads[0].join(1.0)
    node.sock.close()
    if log:
        log.close()
    print(f"ohm_cab.py: stopped; {cab.sent} periods sent, {node.errors} send errors, frames read "
          f"{sum(cab.inst.counts.values())} {dict(sorted(cab.inst.counts.items()))}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
