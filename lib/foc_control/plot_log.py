"""
Plot a run recorded by serial_log.py.        pip install matplotlib

  python plot_log.py                          # latest run in logs/
  python plot_log.py logs/20261128_153012_J0.9
  python plot_log.py -a pitch                 # one axis only
  python plot_log.py --save run.png           # also save here, and don't open a window
(the figure is always saved in the run folder too: plot.png, or plot_pitch.png / plot_roll.png with -a)
  python plot_log.py --stats                  # statistics only (no matplotlib needed)
  python plot_log.py --list                   # list all runs
  python plot_log.py --imu-fit                # fit IMU scale / offset against AS5600 (mode 3 holds, |angle| <= 60)
  python plot_log.py --base-fit               # fit base IMU axis / direction / scale (mode 3, tilt the base by hand)

Per axis: speed vs target speed, Uq, angle / IMU / position target (deg).
Commands sent during the run (commands.csv) are drawn as dotted vertical lines with their text.
Every target step gets a box: t95 (95% response time), Ts (settling, 2% band), OS (overshoot),
RMSE (steady-state error) and p-p (steady ripple); dot = t95 point, triangle = settled.
"""
import argparse
import csv
import re
import sys
from pathlib import Path

LOG_DIR = Path(__file__).resolve().parent / "logs"
FILES = {"pitch": "pitch.csv", "roll": "roll.csv"}
FOC_H = Path(__file__).resolve().parent / "foc.h"


def runs():
    return sorted(p for p in LOG_DIR.glob("*") if p.is_dir()) if LOG_DIR.exists() else []


def load(path):
    """csv -> dict of float lists"""
    with open(path, newline="", encoding="utf-8") as f:
        r = csv.DictReader(f)
        d = {k: [] for k in r.fieldnames}
        for row in r:
            try:
                vals = {k: float(v) for k, v in row.items()}
            except (TypeError, ValueError):
                continue                      # cut-off last line
            for k, v in vals.items():
                d[k].append(v)
    return d


def rms(v):
    return (sum(x * x for x in v) / len(v)) ** 0.5 if v else 0.0


def stats(name, d):
    n = len(d["t_ms"])
    if n == 0:
        return f"{name}: no rows"
    t = d["t_ms"]
    gaps = sum(1 for a, b in zip(t, t[1:]) if b - a > 1.5)
    err_v = [s - g for s, g in zip(d["speed"], d["target_vel"])]
    # position feedback: IMU in mode 4, AS5600 level angle in mode 3
    err_p = [(i if m == 4 else a) - p
             for m, a, i, p in zip(d["mode"], d["angle"], d["imu"], d["pos_target"]) if m in (3, 4)]
    mean_s = sum(d["speed"]) / n
    std_s = rms([s - mean_s for s in d["speed"]])
    out = (f"{name}: {n} rows, {(t[-1] - t[0]) / 1000:.1f} s, gaps {gaps}, modes {sorted(set(int(m) for m in d['mode']))}\n"
           f"  speed        mean {mean_s:.3f}  std {std_s:.3f} rad/s\n"
           f"  speed error  rms {rms(err_v):.3f} rad/s\n"
           f"  Uq           min {min(d['uq']):.2f}  max {max(d['uq']):.2f} V")
    if err_p:
        out += f"\n  angle error  rms {rms(err_p):.2f}  max |e| {max(abs(e) for e in err_p):.2f} deg (mode 3 / 4)"
    return out


BAND_PCT = 2.0          # settling band, % of the step
BAND_MIN = {"pos": 0.5, "vel": 0.2}     # band floor: deg / rad/s (dead band 0.3 deg, speed noise)
STEP_MIN = {"pos": 1.0, "vel": 0.2}     # ignore smaller steps


def step_metrics(d):
    """
    One entry per target step, from the data itself (works on old runs too):
      mode 3 / 4 : position step, feedback = AS5600 angle (3) or IMU (4), deg
      mode 5     : speed step,    feedback = speed, rad/s
    A step lasts until the target or the mode changes.
      t95   95 % response time   first time (y - y0) / step >= 0.95
      ts    settling time        after this y stays inside target +- band
      os    overshoot            max excursion past the target / |step|
      rmse  steady-state RMSE    y - target over the steady window
      pp    peak-to-peak ripple  max - min of y over the steady window
    steady window = the last 1 s of the step, but not before ts
    """
    n = len(d["t_ms"])
    out, i = [], 1
    while i < n:
        m = d["mode"][i]
        if m in (3, 4):
            kind, tgt = "pos", d["pos_target"]
            y = d["imu"] if m == 4 else d["angle"]
        elif m == 5:
            kind, tgt, y = "vel", d["target_vel"], d["speed"]
        else:
            i += 1
            continue
        if tgt[i] == tgt[i - 1] and d["mode"][i - 1] == m:
            i += 1
            continue
        # step at row i: find its end
        j = i + 1
        while j < n and d["mode"][j] == m and tgt[j] == tgt[i]:
            j += 1
        target, y0 = tgt[i], y[i - 1]
        step = target - y0
        t = [(d["t_ms"][k] - d["t_ms"][i]) / 1000.0 for k in range(i, j)]
        ys = y[i:j]
        if abs(step) >= STEP_MIN[kind] and t[-1] > 0.2:
            band = max(BAND_PCT / 100.0 * abs(step), BAND_MIN[kind])
            t95 = next((t[k] for k in range(len(ys)) if (ys[k] - y0) / step >= 0.95), None)
            last_out = max((k for k in range(len(ys)) if abs(ys[k] - target) > band), default=-1)
            ts = None if last_out == len(ys) - 1 else t[last_out + 1]
            os = max(0.0, max((v - target) * (1 if step > 0 else -1) for v in ys)) / abs(step) * 100.0
            w0 = max(t[-1] - 1.0, ts if ts is not None else 0.0)
            win = [ys[k] for k in range(len(ys)) if t[k] >= w0] or ys[-1:]
            out.append({"kind": kind, "t_ms": d["t_ms"][i], "t_end_ms": d["t_ms"][j - 1],
                        "y0": y0, "step": step, "target": target,
                        "t95": t95, "ts": ts, "band": band, "os": os,
                        "rmse": rms([v - target for v in win]), "pp": max(win) - min(win)})
        i = j
    return out


def metric_text(s):
    u = "deg" if s["kind"] == "pos" else "rad/s"
    f = lambda v: "-" if v is None else f"{v:.2f}s"
    return (f"t95 {f(s['t95'])}\nTs  {f(s['ts'])} +-{s['band']:.2f}\nOS  {s['os']:.1f}%\n"
            f"RMSE {s['rmse']:.2f}\np-p  {s['pp']:.2f} {u}")


def load_commands(folder):
    """commands.csv -> [(t_ms, cmd)], only commands with a board time, "l ..." (logging) left out"""
    path = folder / "commands.csv"
    if not path.exists():
        return []
    out = []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            cmd = (row.get("cmd") or "").strip()
            if row.get("t_ms") and cmd and not cmd.startswith("l "):
                t = float(row["t_ms"])
                if out and t - out[-1][0] < 100:          # sent together -> one label
                    out[-1] = (out[-1][0], out[-1][1] + "; " + cmd)
                else:
                    out.append((t, cmd))
    return out


def plot(folder, data, cmds, save, metrics=None):
    import matplotlib
    if save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.transforms import blended_transform_factory

    t0 = min(d["t_ms"][0] for d in data.values())
    cols = len(data)
    fig, axes = plt.subplots(3, cols, sharex=True, squeeze=False, figsize=(7 * cols, 8),
                             gridspec_kw={"height_ratios": [2, 1, 2]})
    for c, (name, d) in enumerate(data.items()):
        t = [(x - t0) / 1000.0 for x in d["t_ms"]]
        ax = axes[0][c]
        ax.plot(t, d["speed"], lw=0.8, label="speed")
        ax.plot(t, d["target_vel"], lw=1.2, label="target speed")
        ax.set_title(name, loc="left")
        ax.set_ylabel("rad/s")
        ax.legend(loc="upper right")
        ax.grid(alpha=0.3)

        ax = axes[1][c]
        ax.plot(t, d["uq"], lw=0.8, color="tab:red")
        ax.set_ylabel("Uq (V)")
        ax.grid(alpha=0.3)

        ax = axes[2][c]
        ax.plot(t, d["angle"], lw=1.0, label="angle (AS5600, level)")
        ax.plot(t, d["imu"], lw=1.0, ls="--", label="IMU")
        if d.get("base"):
            ax.plot(t, d["base"], lw=1.0, ls=":", color="tab:purple", label="base IMU")
        ax.plot(t, d["pos_target"], lw=1.2, label="position target")
        ax.set_ylabel("deg")
        ax.set_xlabel("time (s)")
        ax.legend(loc="upper right")
        ax.grid(alpha=0.3)

        # step metrics: text box in the middle of each step, on the side away from the target
        for sm in (metrics or {}).get(name, []):
            ax = axes[2][c] if sm["kind"] == "pos" else axes[0][c]
            xs, xe = (sm["t_ms"] - t0) / 1000.0, (sm["t_end_ms"] - t0) / 1000.0
            if sm["t95"] is not None:
                ax.plot(xs + sm["t95"], sm["y0"] + 0.95 * sm["step"], "o", ms=4, color="black")
            if sm["ts"] is not None:
                ax.plot(xs + sm["ts"], sm["target"], "v", ms=5, color="tab:purple")
            up = sm["step"] > 0
            ax.text((xs + xe) / 2, 0.03 if up else 0.97, metric_text(sm),
                    transform=blended_transform_factory(ax.transData, ax.transAxes),
                    ha="center", va="bottom" if up else "top", fontsize=7, family="monospace",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="lightgray", alpha=0.85))

        # commands: a dotted line on every row, the text above the first row
        for tc, cmd in cmds:
            x = (tc - t0) / 1000.0
            for r in range(3):
                axes[r][c].axvline(x, color="gray", ls=":", lw=0.9)
            top = axes[0][c]
            top.text(x, 1.02, cmd, transform=blended_transform_factory(top.transData, top.transAxes),
                     rotation=30, va="bottom", ha="left", fontsize=8, color="dimgray", clip_on=False)

    fig.suptitle(folder.name, fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.92 if cmds else 1))
    # always keep a copy next to the data: logs/<run>/plot.png (plot_pitch.png for one axis)
    own = folder / ("plot.png" if len(data) > 1 else f"plot_{next(iter(data))}.png")
    fig.savefig(own, dpi=150)
    print(f"saved {own}")
    if save:
        fig.savefig(save, dpi=150)
        print(f"saved {save}")
    else:
        plt.show()


def foc_define(name, default, header=None):
    """read a float #define from foc.h (or another header next to it)"""
    try:
        path = FOC_H if header is None else FOC_H.parent / header
        m = re.search(rf"#define\s+{name}\s+(-?[\d.]+)f?", path.read_text(encoding="utf-8"))
        return float(m.group(1)) if m else default
    except OSError:
        return default


def lsq(xs, ys):
    """least squares y = s * x + o"""
    k = len(xs)
    mx, my = sum(xs) / k, sum(ys) / k
    sxx = sum((x - mx) ** 2 for x in xs)
    s = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return s, my - s * mx


def base_fit(name, d):
    """
    Base IMU axis / direction / scale against the gimbal.
    Mode 3 locks the motor, so the camera tilts with the base:  true base tilt t = imu - angle
    (camera IMU is calibrated against AS5600, angle = motor level angle).
    Holds = 0.5 s windows in mode 3 with mean |speed| < 0.15 and base / tilt std < 0.5 deg,
    neighbours within 1 deg merged. Fit  base = s * t + o  and  base_other = s2 * t + o2.
      |s2| > |s|  -> the base IMU axes are swapped (BASE_IMU_SWAP_AXES 1)
      s < 0       -> direction reversed;  |s| != 1 -> scale
    """
    if not d.get("base"):
        print(f"\n{name} base fit: no base column (log recorded before the base IMU was logged)")
        return
    n, w = len(d["t_ms"]), 500
    holds = []
    for i in range(0, n - w, w):
        seg = range(i, i + w)
        # speed noise in mode 3 is ~+-0.2 rad/s, so judge stillness by the mean |speed| and the angle spread
        if any(d["mode"][k] != 3 for k in seg) or sum(abs(d["speed"][k]) for k in seg) / w > 0.15:
            continue
        t = [d["imu"][k] - d["angle"][k] for k in seg]
        b = [d["base"][k] for k in seg]
        bo = [d["base_other"][k] for k in seg]
        mt, mb, mo = sum(t) / w, sum(b) / w, sum(bo) / w
        if rms([x - mt for x in t]) > 0.5 or rms([x - mb for x in b]) > 0.5:
            continue
        if holds and abs(mt - holds[-1][0]) < 1.0 and abs(mb - holds[-1][1]) < 1.0:
            pt, pb, po, pn = holds[-1]
            holds[-1] = ((pt * pn + mt) / (pn + 1), (pb * pn + mb) / (pn + 1), (po * pn + mo) / (pn + 1), pn + 1)
        else:
            holds.append((mt, mb, mo, 1))
    print(f"\n{name} base fit ({len(holds)} holds):")
    for t, b, o, k in holds:
        print(f"  true tilt {t:7.2f}   base {b:7.2f}   base_other {o:7.2f} deg   ({k * 0.5:.1f} s)")
    ts = [h[0] for h in holds]
    if len(holds) < 2 or max(ts) - min(ts) < 5:
        print("  need >= 2 holds at least 5 deg apart: tilt the base about this axis and hold each tilt ~3 s")
        return
    s, o = lsq(ts, [h[1] for h in holds])
    s2, _ = lsq(ts, [h[2] for h in holds])
    left = max(abs(h[1] - (s * h[0] + o)) for h in holds)
    print(f"  base = {s:+.4f} * tilt {o:+.3f}   (residual max {left:.2f} deg)   base_other slope {s2:+.4f}")
    if abs(s2) > abs(s):
        print("  ! base_other follows this axis more than base: axes look swapped -> "
              "#define BASE_IMU_SWAP_AXES 1, rebuild, redo the zero (offsets swap too) and this fit")
        return
    up = name.upper()
    D = foc_define(f"BASE_IMU_{up}_DIR", 1.0, "base_imu.h")
    S = foc_define(f"BASE_IMU_{up}_SCALE", 1.0, "base_imu.h")
    O = foc_define(f"BASE_IMU_{up}_OFFSET_DEG", 0.0, "base_imu.h")
    ds_new = D * S / s                      # want DIR' * SCALE' * (raw - OFFSET') = true tilt
    print(f"  base_imu.h now : DIR {D:+.0f}  SCALE {S:.4f}  OFFSET {O:.3f}")
    print(f"  base_imu.h new : #define BASE_IMU_{up}_DIR     {1 if ds_new > 0 else -1}")
    print(f"                   #define BASE_IMU_{up}_SCALE   {abs(ds_new):.4f}f")
    print(f"                   #define BASE_IMU_{up}_OFFSET_DEG  {O + o / (D * S):.3f}f")


PERF_C1 = re.compile(r"perf c1 \| loop (\d+)/(\d+) \| imu (\d+)/(\d+) \| sens (\d+)/(\d+) \| "
                     r"ctrl (\d+)/(\d+) \| log (\d+)/(\d+)")
PERF_C0 = re.compile(r"perf c0 \| isr ([\d.]+)/(\d+) us load ([\d.]+)% \| log print ([\d.]+)% \| "
                     r"ram static (\d+) heap (\d+)/(\d+) \| stack c0 (\d+)/(\d+) c1 (\d+)/(\d+)")


def perf_report(folder):
    """CPU time / RAM from the once-per-second "perf c1" / "perf c0" status lines in serial.txt"""
    path = folder / "serial.txt"
    if not path.exists():
        return
    c1, c0 = [], []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = PERF_C1.search(line)
        if m:
            c1.append([int(v) for v in m.groups()])
        m = PERF_C0.search(line)
        if m:
            c0.append([float(v) for v in m.groups()])
    if not c1 and not c0:
        print("\nperformance: no perf lines in serial.txt (firmware without CPU / RAM report?)")
        return

    def avg(col, rows, skip0=False):
        v = [r[col] for r in rows if not (skip0 and r[col] == 0)]
        return sum(v) / len(v) if v else 0.0

    print(f"\nperformance ({max(len(c1), len(c0))} s of status lines):")
    if c1:
        loop_avg, loop_max = avg(0, c1), max(r[1] for r in c1)
        print(f"  core1 loop   avg {loop_avg:.0f} us ({1e6 / loop_avg if loop_avg else 0:.0f} Hz)   worst {loop_max} us")
        parts = []
        for name, col in (("imu", 2), ("sens", 4), ("ctrl", 6), ("log", 8)):
            a = avg(col, c1, skip0=True)
            parts.append(f"{name} {a:.0f}/{max(r[col + 1] for r in c1)}")
        print("  core1 parts  avg/max us   " + "   ".join(parts))
        if loop_avg:
            busy = (avg(4, c1) + avg(6, c1)) / loop_avg * 100
            print(f"               sensors + control = {busy:.0f}% of an average loop")
        if loop_max > 2 * 1000:
            print(f"  ! worst core1 loop {loop_max} us > 2 ms: the 1 kHz speed loop missed periods (I2C stall / IMU recovery?)")
    if c0:
        last = c0[-1]
        print(f"  core0 PWM ISR  avg {avg(0, c0):.2f} us  max {max(r[1] for r in c0):.0f} us  load {avg(2, c0):.1f}%"
              f"   data stream printing {avg(3, c0):.1f}% of core0")
        stack0 = max(r[7] for r in c0)
        stack1 = max(r[9] for r in c0)
        print(f"  RAM          static {last[4] / 1024:.1f} KB   heap used {last[5] / 1024:.1f} / {last[6] / 1024:.0f} KB"
              f"   stack high-water c0 {stack0:.0f}/{last[8]:.0f} B  c1 {stack1:.0f}/{last[10]:.0f} B")
        for core, used, size in (("c0", stack0, last[8]), ("c1", stack1, last[10])):
            if size and used / size > 0.8:
                print(f"  ! stack {core} {used / size * 100:.0f}% used: close to overflow")


def imu_fit(name, d, rng):
    """
    AS5600 level angle is the reference (base must stay still and level).
    Holds = mode 3, |speed| < 0.05, same position target for >= 0.5 s; use the last half of each hold.
    Fit  imu = s * angle + o  over holds with |angle| <= rng, then turn it into new foc.h values:
      imu = S_old * (raw - O_old)  and we want  S_new * (raw - O_new) = angle
      -> S_new = S_old / s ,  O_new = O_old + o / S_old
    """
    holds, start = [], 0
    n = len(d["t_ms"])
    for i in range(1, n + 1):
        if i == n or d["pos_target"][i] != d["pos_target"][start] or d["mode"][i] != 3:
            seg = [k for k in range(start, i) if d["mode"][k] == 3 and abs(d["speed"][k]) < 0.05]
            if seg and d["t_ms"][seg[-1]] - d["t_ms"][seg[0]] >= 500:
                seg = seg[len(seg) // 2:]
                a = sum(d["angle"][k] for k in seg) / len(seg)
                m = sum(d["imu"][k] for k in seg) / len(seg)
                if abs(a) <= rng:
                    holds.append((a, m))
            start = i
    print(f"\n{name} IMU fit ({len(holds)} holds, |angle| <= {rng}):")
    for a, m in holds:
        print(f"  angle {a:7.2f}   imu {m:7.2f}   error {m - a:+6.2f} deg")
    if len(holds) < 2:
        print("  need >= 2 holds at different angles (e.g. a -60 / -30 / 0 / 30 / 60, 3 s each)")
        return
    k = len(holds)
    ma = sum(a for a, _ in holds) / k
    mm = sum(m for _, m in holds) / k
    sxx = sum((a - ma) ** 2 for a, _ in holds)
    if sxx < 1e-6:
        print("  all holds at the same angle")
        return
    s = sum((a - ma) * (m - mm) for a, m in holds) / sxx
    o = mm - s * ma
    up = name.upper()
    s_old = foc_define(f"IMU_{up}_SCALE", 1.0)
    o_old = foc_define(f"IMU_{up}_OFFSET_DEG", 0.0)
    s_new, o_new = s_old / s, o_old + o / s_old
    left = max(abs(m - (s * a + o)) for a, m in holds)
    print(f"  imu = {s:.4f} * angle {o:+.3f}   (fit residual max {left:.2f} deg)")
    print(f"  foc.h now : IMU_{up}_SCALE {s_old:.4f}   IMU_{up}_OFFSET_DEG {o_old:.3f}")
    print(f"  foc.h new : #define IMU_{up}_SCALE        {s_new:.4f}f")
    print(f"              #define IMU_{up}_OFFSET_DEG   {o_new:.3f}f")


def main():
    ap = argparse.ArgumentParser(description="Plot a serial_log.py run")
    ap.add_argument("run", nargs="?", help="run folder (default: latest in logs/)")
    ap.add_argument("-a", "--axis", choices=["pitch", "roll", "all"], default="all")
    ap.add_argument("--save", help="save the figure to this file")
    ap.add_argument("--stats", action="store_true", help="only print statistics")
    ap.add_argument("--list", action="store_true", help="list runs")
    ap.add_argument("--imu-fit", action="store_true", help="fit IMU scale / offset against AS5600")
    ap.add_argument("--base-fit", action="store_true", help="fit base IMU axis / direction / scale (mode 3, tilt the base)")
    ap.add_argument("--range", type=float, default=60.0, help="--imu-fit: use holds with |angle| <= range")
    a = ap.parse_args()

    if a.list:
        for p in runs():
            print(p.name, " ".join(n for n, f in FILES.items() if (p / f).exists()))
        return

    if a.run:
        folder = Path(a.run)
    else:
        if not runs():
            sys.exit(f"no runs in {LOG_DIR}")
        folder = runs()[-1]
    names = list(FILES) if a.axis == "all" else [a.axis]
    data = {n: load(folder / FILES[n]) for n in names if (folder / FILES[n]).exists()}
    data = {n: d for n, d in data.items() if d.get("t_ms")}
    if not data:
        sys.exit(f"no data in {folder}")

    cmds = load_commands(folder)
    t0 = min(d["t_ms"][0] for d in data.values())
    print(folder)
    if cmds:
        print("  commands: " + " | ".join(f"{(tc - t0) / 1000:.2f}s {c}" for tc, c in cmds))
    metrics = {}
    for n, d in data.items():
        print(stats(n, d))
        metrics[n] = step_metrics(d)
        if metrics[n]:
            print(f"  steps ({BAND_PCT:.0f}% band):   t     step    t95     Ts     OS%    RMSE    p-p")
        for sm in metrics[n]:
            f = lambda v: "     -" if v is None else f"{v:6.2f}"
            u = "deg" if sm["kind"] == "pos" else "rad/s"
            print(f"    {sm['kind']:3s} {(sm['t_ms'] - t0) / 1000:7.2f}s {sm['step']:+7.2f} {f(sm['t95'])} {f(sm['ts'])}"
                  f" {sm['os']:6.1f} {sm['rmse']:7.3f} {sm['pp']:6.3f} {u}")
    perf_report(folder)                       # CPU time / RAM, printed only (no figure)
    if a.base_fit:
        for n, d in data.items():
            base_fit(n, d)
        return
    if a.imu_fit:
        for n, d in data.items():
            imu_fit(n, d, a.range)
        return
    if not a.stats:
        plot(folder, data, cmds, a.save, metrics)


if __name__ == "__main__":
    main()
