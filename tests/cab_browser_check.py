#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The cab's page in a real browser, headless; run by tests/cab_vcan_check.sh with ohm_cab.py running.

  cab_browser_check.py <port> [<screenshot.png>]   (and <screenshot>.readonly.png, the read-only page)

It opens the page in headless Chrome (or Chromium) and drives it through the DevTools protocol: a slider
moved as a person would (its value set and its input event fired), the keys of both master switches held
and released, the fault reset key, the hand throttle; another page taking the controls (this one read-only,
its keys ignored) and "Take control" taking them back (F-156); "controller not heard" with no controller on
the bus (F-157); then the page closed. What the cab sends is read
from its own event stream ("sending"), which is what goes on the bus each 20 ms (tests/cab_check.py
checks the bus itself). Standard library only: the DevTools socket is a minimal WebSocket client.

Exit 0 if the check passes, 77 if no Chrome is installed (the shell reports it as skipped).
"""
import base64
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

FAILS = []


def check(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}", flush=True)
    if not cond:
        FAILS.append(what)


class DevTools:
    """Just enough of the Chrome DevTools protocol: one page, commands and their results."""

    def __init__(self, chrome, debug_port):
        self.profile = tempfile.mkdtemp()
        self.proc = subprocess.Popen([chrome, "--headless=new", "--no-sandbox", "--disable-gpu", "--hide-scrollbars",
                                      "--window-size=1280,820", f"--remote-debugging-port={debug_port}",
                                      f"--user-data-dir={self.profile}", "about:blank"],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        tabs = None
        for _ in range(100):
            try:
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{debug_port}/json"))
                break
            except OSError:
                time.sleep(0.1)
        if tabs is None:
            raise SystemExit("the browser's DevTools did not answer")
        url = [t for t in tabs if t["type"] == "page"][0]["webSocketDebuggerUrl"]
        hostport, path = url[len("ws://"):].split("/", 1)
        host, port = hostport.split(":")
        self.sock = socket.create_connection((host, int(port)))
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall(f"GET /{path} HTTP/1.1\r\nHost: {hostport}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                          f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode())
        self.buf = b""
        while b"\r\n\r\n" not in self.buf:
            self.buf += self.sock.recv(4096)
        self.buf = self.buf.split(b"\r\n\r\n", 1)[1]
        self.id = 0
        self.errors = []

    def _send(self, obj):
        data = json.dumps(obj).encode()
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x81]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack(">H", n))
        self.sock.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _need(self, n):
        while len(self.buf) < n:
            self.buf += self.sock.recv(65536)

    def _recv(self):
        self._need(2)
        n, off = self.buf[1] & 0x7F, 2
        if n == 126:
            self._need(4)
            n, off = struct.unpack(">H", self.buf[2:4])[0], 4
        elif n == 127:
            self._need(10)
            n, off = struct.unpack(">Q", self.buf[2:10])[0], 10
        self._need(off + n)
        data, self.buf = self.buf[off:off + n], self.buf[off + n:]
        return json.loads(data)

    def call(self, method, **params):
        self.id += 1
        self._send({"id": self.id, "method": method, "params": params})
        while True:
            r = self._recv()
            if r.get("id") == self.id:
                return r.get("result", {})
            if r.get("method") == "Runtime.exceptionThrown":
                self.errors.append(r["params"]["exceptionDetails"].get("text", "?"))

    def eval(self, js):
        return self.call("Runtime.evaluate", expression=js, returnByValue=True).get("result", {}).get("value")

    def key(self, kind, code, key, vk):
        self.call("Input.dispatchKeyEvent", type=kind, code=code, key=key, windowsVirtualKeyCode=vk)

    def close(self):
        self.proc.terminate()
        self.proc.wait(5)
        shutil.rmtree(self.profile, ignore_errors=True)


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    port = int(sys.argv[1])
    chrome = shutil.which("google-chrome") or shutil.which("chromium") or shutil.which("chromium-browser")
    if chrome is None:
        print("  skip no Chrome or Chromium installed")
        return 77
    base = f"http://127.0.0.1:{port}"
    snaps = []

    def read():
        with urllib.request.urlopen(base + "/events") as f:
            for line in f:
                if line.startswith(b"data: "):
                    snaps.append(json.loads(line[6:]))
    threading.Thread(target=read, daemon=True).start()

    def sending(after=0.25):
        time.sleep(after)      # the page posts every 50 ms; the stream comes every 50 ms
        return snaps[-1]["sending"], snaps[-1]["quiet"]

    print("the page in headless Chrome, driven as a person would")
    dt = DevTools(chrome, port + 1000)
    try:
        dt.call("Runtime.enable")
        dt.call("Page.navigate", url=base + "/")
        for _ in range(50):
            if dt.eval("document.getElementById('addr').textContent") not in (None, "–"):
                break
            time.sleep(0.1)
        check(dt.eval("document.getElementById('addr').textContent") == "0x31",
              "the page loaded and shows the cab's address from the event stream")
        s, quiet = sending()
        check(not quiet and s["levers"] == [0, 0, 0, 0], f"the page is heard, levers neutral ({s['levers']})")

        # A slider, moved as a person would: its value, then its input event.
        dt.eval("(() => { const e = document.getElementById('luff'); e.value = 60; "
                "e.dispatchEvent(new Event('input')); })()")
        s, _ = sending()
        check(s["levers"] == [0, 60, 0, 0], f"the luff slider at 60: the cab sends {s['levers']}")
        dt.eval("document.getElementById('neutral').click()")
        s, _ = sending()
        check(s["levers"] == [0, 0, 0, 0], f"Neutral: {s['levers']}")

        # Both master switches by their keys: a held key ramps to full, a released one springs back.
        dt.key("keyDown", "ArrowLeft", "ArrowLeft", 37)
        dt.key("keyDown", "KeyW", "w", 87)
        s, _ = sending(0.5)
        check(20 <= s["levers"][1] <= 80 and 20 <= s["levers"][2] <= 80,
              f"<- and W held 0.5 s: luff and telescope ramping ({s['levers'][1]:.0f}, {s['levers'][2]:.0f} %)")
        s, _ = sending(1.0)
        check(s["levers"] == [0, 100, 100, 0], f"held 1.5 s: at full ({s['levers']})")
        dt.key("keyUp", "ArrowLeft", "ArrowLeft", 37)
        dt.key("keyUp", "KeyW", "w", 87)
        s, _ = sending()
        check(s["levers"] == [0, 0, 0, 0], f"released: back to 0 ({s['levers']})")
        for code, key, vk, axis, sign in (("ArrowDown", "ArrowDown", 40, 0, 1), ("ArrowUp", "ArrowUp", 38, 0, -1),
                                          ("ArrowRight", "ArrowRight", 39, 1, -1), ("KeyS", "s", 83, 2, -1),
                                          ("KeyA", "a", 65, 3, 1), ("KeyD", "d", 68, 3, -1)):
            dt.key("keyDown", code, key, vk)
            s, _ = sending(0.3)
            dt.key("keyUp", code, key, vk)
            ok = s["levers"][axis] * sign > 0 and all(v == 0 for i, v in enumerate(s["levers"]) if i != axis)
            check(ok, f"{code}: only lever {axis} moves, with sign {sign:+d} ({s['levers']})")
        sending()

        dt.key("keyDown", "KeyR", "r", 82)
        s, _ = sending()
        dt.key("keyUp", "KeyR", "r", 82)
        check(s["reset"], "R held: the fault reset pressed")
        s, _ = sending()
        check(not s["reset"], "R released: the fault reset released")
        dt.eval("document.getElementById('thr-up').click()")
        dt.eval("document.getElementById('thr-up').click()")
        s, _ = sending()
        check(s["throttle_rpm"] == 1050, f"the hand throttle on, then +50: {s['throttle_rpm']} rpm")
        dt.eval("document.getElementById('thr-off').click()")
        s, _ = sending()
        check(s["throttle_rpm"] is None, "the hand throttle off")

        # Another page takes the controls: this one turns read-only, and its keys move nothing.
        check(dt.eval("document.getElementById('b-ctrl').classList.contains('on') && "
                      "document.getElementById('b-ctrl').textContent") == "controller not heard",
              "no controller on the bus: the page says 'controller not heard'")
        check(dt.eval("getComputedStyle(document.getElementById('bar')).filter") == "grayscale(1)",
              "the limiter's bar greyed out")
        body = json.dumps({"page": "other-page", "take": True, "levers": [0, 0, 0, 0]}).encode()
        req = urllib.request.Request(base + "/control", body, {"Content-Type": "application/json"})
        check(urllib.request.urlopen(req).status == 204, "another page takes the controls")
        for _ in range(20):
            if dt.eval("document.body.classList.contains('readonly')"):
                break
            time.sleep(0.05)
        check(dt.eval("document.body.classList.contains('readonly') && document.getElementById('luff').disabled"),
              "this page is read-only: its banner shown, its sliders disabled")
        dt.key("keyDown", "ArrowLeft", "ArrowLeft", 37)
        s, _ = sending(0.4)
        dt.key("keyUp", "ArrowLeft", "ArrowLeft", 37)
        check(s["levers"] == [0, 0, 0, 0] and dt.eval("lever.luff") == 0,
              f"a key held on the read-only page moves nothing ({s['levers']})")
        if len(sys.argv) == 3:
            shot = dt.call("Page.captureScreenshot", format="png")
            with open(sys.argv[2][:-4] + ".readonly.png", "wb") as f:
                f.write(base64.b64decode(shot["data"]))
        dt.eval("document.getElementById('take').click()")
        for _ in range(20):
            if not dt.eval("document.body.classList.contains('readonly')"):
                break
            time.sleep(0.05)
        check(not dt.eval("document.body.classList.contains('readonly')"), "'Take control': the page has the controls again")
        req = urllib.request.Request(base + "/control", json.dumps({"page": "other-page", "levers": [0, 0, 0, 0]}).encode(),
                                     {"Content-Type": "application/json"})
        try:
            code = urllib.request.urlopen(req).status
        except urllib.error.HTTPError as e:
            code = e.code
        check(code == 409, f"and the other page is read-only ({code})")

        dt.eval("(() => { const e = document.getElementById('hoist'); e.value = -40; "
                "e.dispatchEvent(new Event('input')); })()")
        s, _ = sending()
        check(s["levers"][0] == -40, f"a lever held from the page ({s['levers']})")
        if len(sys.argv) == 3:
            shot = dt.call("Page.captureScreenshot", format="png")
            with open(sys.argv[2], "wb") as f:
                f.write(base64.b64decode(shot["data"]))
        dt.call("Page.navigate", url="about:blank")
        s, quiet = sending(0.4)
        check(quiet and s["levers"] == [0, 0, 0, 0], f"the page closed: quiet, neutral levers ({s['levers']})")
        check(not dt.errors, f"no error in the page's script {dt.errors}")
    finally:
        dt.close()
    if FAILS:
        print(f"{len(FAILS)} FAILED")
        return 1
    print("ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
