#!/usr/bin/env python3
"""chassis_diag.py - find out why the wheels stop after a moment ("wheel stalled").

Talks to the robot's USB serial console (the same port as the serial monitor), so:
  * CLOSE the serial monitor in VS Code first (only one program can open the port),
  * CLOSE the web page on the phone (with a page connected the car ignores the console),
  * LIFT the car so the wheels spin freely.

Usage:
    python chassis_diag.py COM8          (pip install pyserial, if missing)

Steps:
  1. hand test : you turn each wheel forward by hand -> do the encoders count, and the right way?
  2. motor test: the car drives each way for 2 s     -> do the wheels turn, do encoders follow?
Then it prints a diagnosis. Everything the robot printed goes to chassis_diag_log.txt.
"""
import re
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: run  pip install pyserial")

ENC_RE = re.compile(r"enc L=(-?\d+) R=(-?\d+)\s+speed L=([+-]?[\d.]+) R=([+-]?[\d.]+)"
                    r" \(target ([+-]?[\d.]+) ([+-]?[\d.]+)\) rad/s\s+duty L=([+-]?[\d.]+) R=([+-]?[\d.]+)")
STALL_RE = re.compile(r"motion stopped: (LEFT )?(RIGHT )?at full duty")


class Robot:
    """Reads the serial port in the background and keeps the newest wheel line."""

    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.log = open("chassis_diag_log.txt", "w", encoding="utf-8")
        self.lock = threading.Lock()
        self.enc = None          # (L, R) from the newest "enc L=.. R=.." line (printed every 1 s)
        self.enc_t = 0.0
        self.duty_max = [0.0, 0.0]
        self.stalls = [0, 0]
        self.lines = []
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while True:
            try:
                buf += self.ser.read(256)
            except serial.SerialException:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                self.log.write(line + "\n")
                self.log.flush()
                with self.lock:
                    self.lines.append(line)
                    m = ENC_RE.search(line)
                    if m:
                        self.enc = (int(m.group(1)), int(m.group(2)))
                        self.enc_t = time.time()
                        for i in (0, 1):
                            self.duty_max[i] = max(self.duty_max[i], abs(float(m.group(7 + i))))
                    s = STALL_RE.search(line)
                    if s:
                        if s.group(1): self.stalls[0] += 1
                        if s.group(2): self.stalls[1] += 1

    def send(self, cmd):
        self.ser.write((cmd + "\r\n").encode())
        self.log.write(f">>> {cmd}\n")

    def fresh_enc(self, after, timeout=3.0):
        """Wait for a wheel line printed after time `after`; return (L, R) or None."""
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.enc is not None and self.enc_t > after:
                    return self.enc
            time.sleep(0.05)
        return None

    def reset_counters(self):
        with self.lock:
            self.duty_max = [0.0, 0.0]
            self.stalls = [0, 0]
            self.lines = []

    def saw(self, text):
        with self.lock:
            return any(text in l for l in self.lines)


def ask_yes(q):
    return input(q + " [y/n] ").strip().lower().startswith("y")


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: python chassis_diag.py COM8")
    r = Robot(sys.argv[1])
    print("Connected. Waiting for the robot's 1-second wheel line ...")
    r.send("stop")
    if r.fresh_enc(time.time(), 4) is None:
        sys.exit("No 'enc L=.. R=..' line within 4 s. Right port? Serial monitor closed? Firmware running?")

    # ---------- 1. hand test ----------
    print("\n=== 1. Hand test (encoders) — car lifted, motors off ===")
    hand = {}
    for side, idx in (("LEFT", 0), ("RIGHT", 1)):
        before = r.fresh_enc(time.time(), 3)
        input(f"Turn the {side} wheel FORWARD by hand about 2 full turns, then press Enter ...")
        after = r.fresh_enc(time.time(), 3)
        d = (after[0] - before[0], after[1] - before[1])
        hand[side] = d
        print(f"  {side}: encoder change L={d[0]:+d}  R={d[1]:+d}   (2 turns ≈ +2900 counts expected)")

    # ---------- 2. motor test ----------
    print("\n=== 2. Motor test — the wheels will spin for 2 s each ===")
    motor = {}
    for name, cmd in (("forward", "go 0.10 0 2"), ("turn left", "spin 1.5 2")):
        input(f"Press Enter to drive {name} ({cmd}) ...")
        r.reset_counters()
        before = r.fresh_enc(time.time(), 3)
        r.send(cmd)
        time.sleep(2.5)
        after = r.fresh_enc(time.time(), 3)
        d = (after[0] - before[0], after[1] - before[1])
        turned = ask_yes("  Did BOTH wheels visibly turn (for more than a moment)?")
        motor[name] = dict(d=d, stalls=list(r.stalls), duty=list(r.duty_max), turned=turned,
                           refused=r.saw("? "))
        print(f"  encoder change L={d[0]:+d} R={d[1]:+d}   stalls L={r.stalls[0]} R={r.stalls[1]}"
              f"   max duty L={r.duty_max[0]:.2f} R={r.duty_max[1]:.2f}")
    r.send("stop")

    # ---------- diagnosis ----------
    print("\n=== Diagnosis ===")
    problems = 0
    for side, idx in (("LEFT", 0), ("RIGHT", 1)):
        own = hand[side][idx]
        if abs(own) < 100:
            problems += 1
            pin = "GP10/GP11" if idx == 0 else "GP12/GP13"
            print(f"* {side} encoder does not count (changed {own:+d}). Check its 3.3 V, GND and the "
                  f"A/B wires on {pin}.")
        elif own < 0:
            problems += 1
            print(f"* {side} encoder counts BACKWARD when the wheel turns forward. Flip ENC_{side[0]}_INVERT "
                  f"(0 <-> 1) in firmware/src/robot.h.")
    fwd = motor["forward"]
    if any(m["refused"] for m in motor.values()):
        print("* The console refused a command ('? ...' in the log): see chassis_diag_log.txt.")
    if not fwd["turned"]:
        problems += 1
        print("* The motors did not really turn although duty went to "
              f"{max(fwd['duty']):.2f}. Motor power: battery switched on? TB6612 VM wired to the battery?"
              " STBY (GP8), PWMA/PWMB (GP2/GP3) connected? Battery charged?")
    else:
        for side, idx in (("LEFT", 0), ("RIGHT", 1)):
            d = fwd["d"][idx]
            if fwd["stalls"][idx] and abs(d) < 100 and abs(hand[side][idx]) >= 100:
                problems += 1
                print(f"* {side}: the wheel turned but its encoder did not follow while driving, although it "
                      "counted by hand -> loose encoder wire or connector, check it while the motor runs.")
            elif d < -100:
                problems += 1
                print(f"* {side} motor turns BACKWARD on a forward command. Flip MOTOR_{side[0]}_INVERT "
                      "in firmware/src/robot.h (or swap that motor's two wires).")
    if problems == 0:
        if sum(fwd["stalls"]) == 0:
            print("No problem found: encoders count forward, motors follow, no stall. "
                  "Try again on the floor at low speed.")
        else:
            print("Wiring looks right, but it still stalled: the motors cannot reach the target speed. "
                  "Battery low or supply too weak (USB alone cannot drive the motors), or a wheel rubs.")
    print("\nFull robot output: chassis_diag_log.txt")


if __name__ == "__main__":
    main()
