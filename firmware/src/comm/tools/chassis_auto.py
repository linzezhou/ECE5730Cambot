#!/usr/bin/env python3
"""chassis_auto.py - automatic chassis test, no questions asked.

Before running: car LIFTED (wheels free), phone web page CLOSED, VS Code serial monitor CLOSED.
    python chassis_auto.py COM8
Drives a few short moves through the serial console and records encoders, duty, speed and stall
messages. Writes chassis_auto_log.txt (everything the robot printed) and chassis_auto_result.json
next to this script.
"""
import json
import re
import sys
import threading
import time
from pathlib import Path

import serial

HERE = Path(__file__).resolve().parent
ENC_RE = re.compile(r"(DUTY|SPEED)\s+enc L=(-?\d+) R=(-?\d+)\s+speed L=([+-]?[\d.]+) R=([+-]?[\d.]+)"
                    r" \(target ([+-]?[\d.]+) ([+-]?[\d.]+)\) rad/s\s+duty L=([+-]?[\d.]+) R=([+-]?[\d.]+)")
STALL_RE = re.compile(r"motion stopped: (LEFT )?(RIGHT )?at full duty.*\(([+-]?[\d.]+) / ([+-]?[\d.]+)")

TESTS = [
    ("forward slow",  "go 0.08 0 2"),
    ("backward slow", "go -0.08 0 2"),
    ("spin left",     "spin 1.0 2"),
    ("spin right",    "spin -1.0 2"),
    ("forward 0.2",   "go 0.20 0 2"),
]


class Robot:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.log = open(HERE / "chassis_auto_log.txt", "w", encoding="utf-8")
        self.lock = threading.Lock()
        self.samples = []      # (t, mode, encL, encR, spdL, spdR, tgtL, tgtR, dutyL, dutyR)
        self.stalls = []       # (t, left, right, spdL, spdR)
        self.other = []        # (t, line) for '!!', '?', 'ok' lines
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while True:
            try:
                buf += self.ser.read(512)
            except serial.SerialException:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                t = time.time()
                self.log.write(f"{t:.2f} {line}\n")
                self.log.flush()
                with self.lock:
                    m = ENC_RE.search(line)
                    if m:
                        g = m.groups()
                        self.samples.append((t, g[0], int(g[1]), int(g[2])) + tuple(float(x) for x in g[3:]))
                    s = STALL_RE.search(line)
                    if s:
                        self.stalls.append((t, bool(s.group(1)), bool(s.group(2)), float(s.group(3)), float(s.group(4))))
                    elif line.startswith(("!!", "? ", "ok ")):
                        self.other.append((t, line))

    def send(self, cmd):
        self.log.write(f"{time.time():.2f} >>> {cmd}\n")
        self.ser.write((cmd + "\r\n").encode())

    def last_enc_after(self, t0, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                for s in reversed(self.samples):
                    if s[0] > t0:
                        return s
            time.sleep(0.05)
        return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM8"
    r = Robot(port)
    print(f"[auto] port {port}; waiting for the robot ...")
    r.send("stop")
    base = r.last_enc_after(time.time(), 4)
    if base is None:
        out = {"error": "no 'enc L=.. R=..' line in 4 s (wrong port, monitor open, firmware not running?)"}
        (HERE / "chassis_auto_result.json").write_text(json.dumps(out, indent=2))
        print("[auto]", out["error"])
        return
    results = []
    for name, cmd in TESTS:
        print(f"[auto] {name}: {cmd}")
        before = r.last_enc_after(time.time(), 3)
        t0 = time.time()
        r.send(cmd)
        time.sleep(2.6)
        r.send("stop")
        after = r.last_enc_after(time.time(), 3)
        t1 = time.time()
        with r.lock:
            win = [s for s in r.samples if t0 <= s[0] <= t1]
            st = [s for s in r.stalls if t0 <= s[0] <= t1]
            oth = [l for (t, l) in r.other if t0 <= t <= t1 and not l.startswith("!! motion stopped")]
        res = {
            "test": name, "cmd": cmd,
            "enc_delta": [after[2] - before[2], after[3] - before[3]] if before and after else None,
            "max_abs_speed": [max((abs(s[4]) for s in win), default=0), max((abs(s[5]) for s in win), default=0)],
            "max_abs_duty": [max((abs(s[8]) for s in win), default=0), max((abs(s[9]) for s in win), default=0)],
            "targets_seen": sorted({(s[6], s[7]) for s in win}),
            "stalls_left": sum(1 for s in st if s[1]), "stalls_right": sum(1 for s in st if s[2]),
            "messages": oth,
        }
        results.append(res)
        print(f"        enc delta {res['enc_delta']}  stalls L/R {res['stalls_left']}/{res['stalls_right']}"
              f"  max duty {res['max_abs_duty']}")
        time.sleep(1.0)
    r.send("stop")
    out = {"port": port, "baseline": base[1:4], "tests": results}
    (HERE / "chassis_auto_result.json").write_text(json.dumps(out, indent=2))
    print("[auto] done -> chassis_auto_result.json, chassis_auto_log.txt")


if __name__ == "__main__":
    main()
