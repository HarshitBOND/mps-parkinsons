#!/usr/bin/env python3
"""Live plot of the firmware telemetry (hardware-in-the-loop checks).

    .venv/bin/python tools/serial_plot.py                 # auto-detect port
    .venv/bin/python tools/serial_plot.py --port /dev/cu.usbmodem1101 --save run1.csv

Top: handle gyro (deg/s). Bottom: joint commands vs measured joint angles (deg).
"""
import argparse
import collections
import glob

import matplotlib.pyplot as plt
import numpy as np
import serial
from matplotlib.animation import FuncAnimation

COLS = "t_ms,state,gx,gy,gz,q1,q2,q3,qc1,qc2,qc3,vbat,head".split(",")
N = 1000  # 10 s at 100 Hz


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--save")
    a = ap.parse_args()
    port = a.port or (sorted(glob.glob("/dev/cu.usbmodem*")) + sorted(glob.glob("/dev/cu.usbserial*")) + [None])[0]
    if not port:
        raise SystemExit("No ESP32 found. Plug it in or pass --port.")
    ser = serial.Serial(port, a.baud, timeout=0.05)
    log = open(a.save, "w") if a.save else None
    buf = {c: collections.deque(maxlen=N) for c in COLS}
    status = {"state": "", "head": "", "vbat": 0.0}

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    g_lines = [ax1.plot([], [], label=f"g{k}")[0] for k in "xyz"]
    q_lines = [ax2.plot([], [], label=f"q{k + 1}")[0] for k in range(3)]
    c_lines = [ax2.plot([], [], "--", label=f"cmd{k + 1}")[0] for k in range(3)]
    ax1.set_ylabel("gyro (deg/s)")
    ax2.set_ylabel("joint (deg)")
    ax2.set_xlabel("time (s)")
    ax1.legend(loc="upper left")
    ax2.legend(loc="upper left", ncol=2)

    def update(_):
        for raw in ser.readlines():
            line = raw.decode(errors="ignore").strip()
            if not line or line.startswith("#") or line.startswith("t_ms"):
                if line.startswith("#"):
                    print(line)
                continue
            parts = line.split(",")
            if len(parts) != len(COLS):
                continue
            if log:
                log.write(line + "\n")
            for c, v in zip(COLS, parts):
                buf[c].append(v)
            status.update(state=parts[1], head=parts[12], vbat=float(parts[11]))
        if not buf["t_ms"]:
            return []
        t = np.array(buf["t_ms"], float) / 1000
        for k, ln in zip("xyz", g_lines):
            ln.set_data(t, np.rad2deg(np.array(buf["g" + k], float)))
        for k in range(3):
            q_lines[k].set_data(t, np.rad2deg(np.array(buf[f"q{k + 1}"], float)))
            c_lines[k].set_data(t, np.rad2deg(np.array(buf[f"qc{k + 1}"], float)))
        for ax in (ax1, ax2):
            ax.relim()
            ax.autoscale_view()
        ax1.set_title(f"{status['state']}  |  head: {status['head']}  |  battery {status['vbat']:.2f} V")
        return g_lines + q_lines + c_lines

    _ani = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
