"""
Serial terminal + data logger for foc_control.        pip install pyserial

  python serial_log.py COM4                       # interactive, log pitch + roll
  python serial_log.py COM4 -a pitch              # only pitch data  (sends "l 1")
  python serial_log.py COM4 -a roll -t J0.9       # roll data, tag in the folder name
  python serial_log.py COM4 -a none               # terminal only, no data stream
  python serial_log.py COM4 -a pitch --run "s; j 0.9 10; w 0.5; sleep 3; w 2; sleep 3; s"

Interactive: type commands + Enter as usual; "quit" or Ctrl+C to stop.
--run: send the commands in order ("sleep <s>" waits), then stop by itself.

Every run makes a new folder, old runs are kept:
  logs/YYYYmmdd_HHMMSS[_tag]/
     serial.txt   everything except data rows (status, echo, ">>> commands sent")
     pitch.csv    t_ms,mode,target_vel,speed,uq,angle,pos_target,imu,base,base_other
                  (base = base IMU angle of this axis in the gimbal frame, base_other = the other axis)
     roll.csv     same columns
     commands.csv t_ms,cmd   commands sent, t_ms = board time of the last data row received
Plot it with:  python plot_log.py   (commands are drawn as vertical lines)
"""
import argparse
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

AXES = {"none": 0, "pitch": 1, "roll": 2, "all": 3}          # value of the "l" command
DATA = re.compile(r"D,([pr]),(.*)$")                          # data row (may follow a prompt)
HEADER = "t_ms,mode,target_vel,speed,uq,angle,pos_target,imu,base,base_other\n"
LOG_DIR = Path(__file__).resolve().parent / "logs"


class LineRouter:
    """Received text -> data rows to pitch.csv / roll.csv, everything else to screen + serial.txt."""

    def __init__(self, folder, out=sys.stdout):
        self.folder = folder
        self.out = out
        self.txt = open(folder / "serial.txt", "a", encoding="utf-8", newline="")
        self.cmds = open(folder / "commands.csv", "w", encoding="utf-8", newline="")
        self.cmds.write("t_ms,cmd\n")
        self.csv = {}
        self.rows = {"p": 0, "r": 0}
        self.last_t = None      # board t_ms of the last data row (to place commands on the plot)
        self.pending = ""       # current line, not finished yet
        self.shown = 0          # chars of pending already on screen

    def _csv(self, ax):
        if ax not in self.csv:
            name = "pitch.csv" if ax == "p" else "roll.csv"
            self.csv[ax] = open(self.folder / name, "w", encoding="utf-8", newline="")
            self.csv[ax].write(HEADER)
        return self.csv[ax]

    def _line(self, ln):
        ln = ln.rstrip("\r")
        m = DATA.search(ln)
        text = ln[:m.start()] if m else ln
        if m:
            self._csv(m.group(1)).write(m.group(2) + "\n")
            self.rows[m.group(1)] += 1
            t = m.group(2).split(",", 1)[0]
            if t.isdigit():
                self.last_t = int(t)
        if text or not m:
            self.txt.write(text + "\n")
            self.out.write(text[self.shown:] + "\n")
            self.out.flush()

    def feed(self, s):
        self.pending += s
        while "\n" in self.pending:
            ln, self.pending = self.pending.split("\n", 1)
            self._line(ln)
            self.shown = 0
        # unfinished line (prompt / echo): show it now, unless it may become a data row
        if "D" not in self.pending and len(self.pending) > self.shown:
            self.out.write(self.pending[self.shown:])
            self.out.flush()
            self.shown = len(self.pending)

    def note(self, s):
        self.txt.write(f"{datetime.now():%H:%M:%S.%f}"[:-3] + f" {s}\n")

    def command(self, cmd):
        """a command was sent: serial.txt (host time) + commands.csv (board time, empty if no data yet)"""
        self.note(">>> " + cmd)
        t = "" if self.last_t is None else str(self.last_t)
        self.cmds.write(f"{t},{cmd}\n")
        self.cmds.flush()

    def flush(self):
        self.txt.flush()
        for f in self.csv.values():
            f.flush()

    def close(self):
        self.txt.close()
        self.cmds.close()
        for f in self.csv.values():
            f.close()


def new_run_folder(tag):
    name = datetime.now().strftime("%Y%m%d_%H%M%S")
    if tag:
        name += "_" + re.sub(r"[^\w.\-]+", "-", tag)
    folder = LOG_DIR / name
    k = 1
    while folder.exists():                    # two runs in the same second
        folder = LOG_DIR / f"{name}_{k}"
        k += 1
    folder.mkdir(parents=True)
    return folder


def run_script(script, send):
    """ "s; w 1; sleep 2; w 0" -> send each command, "sleep <s>" waits """
    for step in re.split(r"[;\n]", script):
        step = step.strip()
        if not step:
            continue
        m = re.fullmatch(r"(?:sleep|wait)\s+([\d.]+)", step)
        if m:
            print(f"[sleep {m.group(1)} s]")
            time.sleep(float(m.group(1)))
        else:
            print(f">>> {step}")
            send(step)
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description="foc_control serial terminal + data logger")
    ap.add_argument("port", help="serial port, e.g. COM4")
    ap.add_argument("--integrated", action="store_true", help="send gimbal commands through the combined CamBot console")
    ap.add_argument("-a", "--axis", choices=AXES, default="all", help="data to log (default all)")
    ap.add_argument("-t", "--tag", help="name tag added to the run folder")
    ap.add_argument("--run", help='command script, e.g. "w 1; sleep 2; w 0"')
    a = ap.parse_args()

    import serial                             # pip install pyserial

    folder = new_run_folder(a.tag)
    ser = serial.Serial(a.port, 115200, timeout=0.05)   # DTR on: Pico USB stdio needs it
    router = LineRouter(folder)
    router.note(f"port {a.port} | axis {a.axis} | run {a.run!r}")
    print(f"logging {a.axis} -> {folder}   (quit / Ctrl+C to stop)")

    stop = threading.Event()

    def reader():
        last = time.time()
        while not stop.is_set():
            data = ser.read(4096)
            if data:
                router.feed(data.decode("ascii", errors="replace"))
            if time.time() - last > 0.5:
                router.flush()
                last = time.time()

    t = threading.Thread(target=reader, daemon=True)
    t.start()

    def send(cmd):
        router.command(cmd)
        prefix = "g " if a.integrated else ""
        ser.write((prefix + cmd + "\r").encode("ascii"))

    try:
        time.sleep(0.3)
        send(f"l {AXES[a.axis]}")
        # wait for the first data row, so every command gets a board time on the plot
        t_wait = time.time()
        while AXES[a.axis] and router.last_t is None and time.time() - t_wait < 1.0:
            time.sleep(0.01)
        if a.run:
            run_script(a.run, send)
            time.sleep(0.5)                   # let the last rows arrive
        else:
            while True:
                line = input().strip()
                if line in ("quit", "exit"):
                    break
                if line:
                    send(line)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        send("l 0")
        time.sleep(0.3)
        stop.set()
        t.join(1)
        router.close()
        ser.close()
        print(f"\nsaved {folder}  (pitch rows {router.rows['p']}, roll rows {router.rows['r']})")


if __name__ == "__main__":
    main()
