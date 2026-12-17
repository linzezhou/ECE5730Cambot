#!/usr/bin/env python3
"""Dual-link test: the same command with the same seq goes out on Wi-Fi and BLE at once.

Needs: pip install bleak
Before running: PC on the PicoCar Wi-Fi, Bluetooth on (no pairing needed; the script connects).

  python test_dual.py            # Wi-Fi + BLE
  python test_dual.py --ble      # BLE only
  python test_dual.py --wifi     # Wi-Fi only

Type a command and press Enter:
  w/s/a/d  forward/back/left/right     x  zero speed (heartbeat continues)
  1  toggle Wi-Fi sending (simulates Wi-Fi dropping)
  2  toggle BLE sending (simulates BLE dropping)
  r  toggle recall (the car homes in on this PC's BLE signal; any w/s/a/d/x ends it)
  q  quit
Watch the [comm] wifi=.. ble=.. dup=.. active=.. line on the serial console.
"""
import argparse
import asyncio
import socket
import struct
import sys
import threading

from bleak import BleakClient, BleakScanner

CAR_IP = ("192.168.4.1", 4242)
BLE_NAME = "PicoCar"
RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # phone -> car (write)
TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # car -> phone (notify)
STATE = {0: "NORMAL", 1: "BACKING", 2: "HOLD", 3: "TIMEOUT"}
KEYS = {"w": (0.2, 0.0), "s": (-0.2, 0.0), "a": (0.0, 1.5), "d": (0.0, -1.5), "x": (0.0, 0.0)}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def vel_frame(seq: int, v: float, w: float) -> bytes:
    body = bytes([seq & 0xFF, 0x01, 4]) + struct.pack("<hh", int(v * 1000), int(w * 1000))
    return b"\xAA\x55" + body + struct.pack(">H", crc16(body))


def recall_frame(seq: int) -> bytes:
    body = bytes([seq & 0xFF, 0x03, 0])
    return b"\xAA\x55" + body + struct.pack(">H", crc16(body))


RECALL = ["off", "measuring", "driving", "turning", "detour", "ARRIVED", "no BLE signal", "gave up"]


def decode_status(pkt: bytes):
    """Returns (state, flags, dist, extra_text). Handles 4-byte (old) and longer status payloads."""
    if len(pkt) < 11 or pkt[:2] != b"\xAA\x55" or pkt[3] != 0x81:
        return None
    n = pkt[4]
    if len(pkt) != 7 + n or n < 4 or crc16(pkt[2:5 + n]) != struct.unpack(">H", pkt[5 + n:7 + n])[0]:
        return None
    p = pkt[5:5 + n]
    st, fl, dist = struct.unpack("<BBH", p[:4])
    extra = f" side={'BLOCKED' if fl & 8 else 'clear'}"
    if n >= 10:
        raw, filt, phone, tof = struct.unpack("<bbHH", p[4:10])
        if filt != 127:
            extra += f" rssi={filt}dBm phone={phone / 100:.2f}m"
        if tof != 0xFFFF:
            extra += f" tof={tof}mm"
    if n >= 12:
        right_cm, rear_mm = p[10], p[11]
        extra += f" right={'--' if right_cm == 255 else str(right_cm) + 'cm'}"
        extra += f" rear={'--' if rear_mm == 255 else str(rear_mm) + 'mm'}{'(BLOCKED)' if fl & 32 else ''}"
    if n >= 13 and p[12] != 0:
        extra += f" recall={RECALL[p[12]] if p[12] < len(RECALL) else p[12]}"
    return st, fl, dist, extra


class State:
    def __init__(self, wifi, ble):
        self.cmd = (0.0, 0.0)
        self.recall = False
        self.wifi_on = wifi
        self.ble_on = ble
        self.running = True
        self.last_status = {}


def show_status(src, pkt, st: State):
    r = decode_status(bytes(pkt))
    if not r:
        return
    s, fl, dist, extra = r
    key = (s, fl)
    if st.last_status.get(src) == key:
        return
    st.last_status[src] = key
    d = "--" if dist == 0xFFFF else f"{dist} mm"
    print(f"\n  [car via {src}] {STATE.get(s, s)} link={'Y' if fl & 1 else 'N'} "
          f"obstacle={'Y' if fl & 2 else 'N'} dist={d}{extra}\n> ", end="", flush=True)


def keyboard(st: State):
    print(__doc__)
    while st.running:
        try:
            k = input("> ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            k = "q"
        if k == "q":
            st.running = False
        elif k in KEYS:
            st.recall = False
            st.cmd = KEYS[k]
            print(f"  sending v={st.cmd[0]:.2f} w={st.cmd[1]:.2f}")
        elif k == "1":
            st.wifi_on = not st.wifi_on
            print(f"  Wi-Fi sending {'ON' if st.wifi_on else 'OFF'}")
        elif k == "r":
            st.recall = not st.recall
            print(f"  recall {'ON' if st.recall else 'OFF'}")
        elif k == "2":
            st.ble_on = not st.ble_on
            print(f"  BLE sending {'ON' if st.ble_on else 'OFF'}")


async def main(use_wifi: bool, use_ble: bool):
    st = State(use_wifi, use_ble)

    sock = None
    if use_wifi:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)

    client = None
    if use_ble:
        print(f"scanning for {BLE_NAME} ...")
        dev = await BleakScanner.find_device_by_name(BLE_NAME, timeout=10.0)
        if dev is None:
            print("BLE: PicoCar not found (is the car powered? is PC Bluetooth on?)")
            if not use_wifi:
                return
            st.ble_on = False
        else:
            client = BleakClient(dev)
            await client.connect()
            print(f"BLE connected: {dev.address}")
            await client.start_notify(TX_UUID, lambda _h, data: show_status("ble", data, st))

    threading.Thread(target=keyboard, args=(st,), daemon=True).start()

    seq = 0
    try:
        while st.running:
            frame = recall_frame(seq) if st.recall else vel_frame(seq, *st.cmd)   # same frame and seq on both links
            if sock and st.wifi_on:
                sock.sendto(frame, CAR_IP)
            if client and client.is_connected and st.ble_on:
                await client.write_gatt_char(RX_UUID, frame, response=False)
            if sock:
                try:
                    while True:
                        pkt, _ = sock.recvfrom(64)
                        show_status("wifi", pkt, st)
                except (BlockingIOError, OSError):
                    pass
            seq = (seq + 1) & 0xFF
            await asyncio.sleep(0.05)                      # 20 Hz
    finally:
        if client and client.is_connected:
            await client.disconnect()
        if sock:
            sock.close()
        print("stopped")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--wifi", action="store_true", help="only Wi-Fi")
    ap.add_argument("--ble", action="store_true", help="only Bluetooth")
    a = ap.parse_args()
    both = not a.wifi and not a.ble
    try:
        asyncio.run(main(a.wifi or both, a.ble or both))
    except KeyboardInterrupt:
        sys.exit(0)
