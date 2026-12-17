#!/usr/bin/env python3
"""Drive the car over UDP from a PC. Join the PicoCar access point first.

  python3 test_udp.py

Type a command and press Enter:
  w forward   s back   a left   d right   x zero speed (heartbeat continues)
  q quit (sending stops -> the car must stop within 200 ms: tests the link timeout)
Sends the current command at 20 Hz and prints status frames from the car.
"""
import socket
import struct
import threading
import time

CAR = ("192.168.4.1", 4242)
STATE = {0: "NORMAL", 1: "BACKING", 2: "HOLD", 3: "TIMEOUT"}

def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def encode(seq: int, typ: int, payload: bytes = b"") -> bytes:
    body = bytes([seq & 0xFF, typ, len(payload)]) + payload
    return b"\xAA\x55" + body + struct.pack(">H", crc16(body))

def decode(pkt: bytes):
    if len(pkt) < 7 or pkt[:2] != b"\xAA\x55":
        return None
    n = pkt[4]
    if len(pkt) != 7 + n or crc16(pkt[2:5 + n]) != struct.unpack(">H", pkt[5 + n:])[0]:
        return None
    return pkt[3], pkt[5:5 + n]


def status_text(p: bytes) -> str:
    """STATUS payload -> one line of text. Handles payload lengths 4 / 10 / 12 / 13."""
    st, fl, dist = struct.unpack("<BBH", p[:4])
    d = "--" if dist == 0xFFFF else f"{dist} mm"
    out = (f"{STATE.get(st, st)}  link={'Y' if fl & 1 else 'N'}  obstacle={'Y' if fl & 2 else 'N'}  "
           f"front={d}  side={'BLOCKED' if fl & 8 else 'clear'}")
    if len(p) >= 10:
        raw, filt, phone, tof = struct.unpack("<bbHH", p[4:10])
        if filt != 127:
            out += f"  rssi={filt} dBm  phone={phone / 100:.2f} m"
        if tof != 0xFFFF:
            out += f"  tof={tof} mm"
    if len(p) >= 12:
        right_cm, rear_mm = p[10], p[11]
        out += f"  right={'--' if right_cm == 255 else str(right_cm) + ' cm'}"
        out += f"  rear={'--' if rear_mm == 255 else str(rear_mm) + ' mm'}{' (BLOCKED)' if fl & 32 else ''}"
    if len(p) >= 13 and p[12] != 0:
        names = ["off", "measuring", "driving", "turning", "detour", "ARRIVED", "no BLE signal", "gave up"]
        out += f"  recall={names[p[12]] if p[12] < len(names) else p[12]}"
    return out

def vel_frame(seq, v_mps, w_radps):
    return encode(seq, 0x01, struct.pack("<hh", int(v_mps * 1000), int(w_radps * 1000)))

cmd = [0.0, 0.0]
running = True
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.settimeout(0.2)

def sender():
    seq = 0
    while running:
        sock.sendto(vel_frame(seq, *cmd), CAR)
        seq += 1
        time.sleep(0.05)

def receiver():
    last_shown = None
    while running:
        try:
            pkt, _ = sock.recvfrom(64)
        except (socket.timeout, OSError):
            continue
        r = decode(pkt)
        if not (r and r[0] == 0x81):
            continue
        st, fl, dist = struct.unpack("<BBH", r[1][:4])
        # round distance to 5 cm before comparing so small jitter does not flood the screen
        key = (st, fl, None if dist == 0xFFFF else dist // 50)
        if key == last_shown:
            continue                      # print only on change
        last_shown = key
        print(f"\n  [car] {status_text(r[1])}\n> ", end="", flush=True)

KEYS = {"w": (0.2, 0.0), "s": (-0.2, 0.0), "a": (0.0, 1.5), "d": (0.0, -1.5), "x": (0.0, 0.0)}

threading.Thread(target=sender, daemon=True).start()
threading.Thread(target=receiver, daemon=True).start()
print(__doc__)
try:
    while True:
        try:
            k = input("> ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            break
        if k == "q":
            break
        if k in KEYS:
            cmd[:] = KEYS[k]
            print(f"  sending v={cmd[0]:.2f} m/s  w={cmd[1]:.2f} rad/s  (20 Hz)")
finally:
    running = False
    time.sleep(0.1)
