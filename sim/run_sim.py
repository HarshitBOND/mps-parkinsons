#!/usr/bin/env python3
"""Run the software-in-the-loop simulation and report how much tremor reaches the spoon tip.

    .venv/bin/python sim/run_sim.py                 # all scenarios
    .venv/bin/python sim/run_sim.py --scenario cup  # one scenario
    .venv/bin/python sim/run_sim.py --f0 6.5 --amp 4

For every scenario it compares a RIGID tool (handle + head locked at the posed angle, i.e. what
the patient has today) with the STABILISED tool (firmware Controller + motor model).
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, str(Path(__file__).parent))
from plant import FS, make_patient, write_imu_csv  # noqa: E402

ROOT = Path(__file__).resolve().parent
BUILD = ROOT / "build"
OUT = ROOT / "out"

# name: (head resistor ohms, posed joint angles deg, description)
SCENARIOS = {
    "spoon": (1000, (0, 0, 0), "Spoon, head straight in line with the handle"),
    "cup": (15000, (0, 0, 90), "Cup, head bent 90 deg, level-hold on"),
    "spoon_tilted": (1000, (10, -15, 30), "Spoon, user-chosen odd pose"),
}
HEAD_LEN = 0.10   # m, joint to tip
TREMOR_BAND = (3.0, 12.0)
VOLUNTARY_BAND = (0.05, 1.0)


def build():
    BUILD.mkdir(exist_ok=True)
    subprocess.run(["cmake", "-S", str(ROOT), "-B", str(BUILD), "-DCMAKE_BUILD_TYPE=Release"],
                   check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(BUILD), "-j"], check=True, stdout=subprocess.DEVNULL)
    return BUILD / "sim_runner"


def band_power(x, lo, hi):
    f, p = signal.welch(x, fs=FS, nperseg=4096, axis=0)
    m = (f >= lo) & (f <= hi)
    return np.trapezoid(p[m], f[m], axis=0).sum()


def tip_positions(r_handle, q):
    r_tool = r_handle * R.from_euler("XYZ", q)  # intrinsic X-Y-Z == Rx*Ry*Rz
    return r_tool.apply([HEAD_LEN, 0, 0])


def run(name, runner, f0, amp):
    ohms, pose_deg, desc = SCENARIOS[name]
    t, r_handle, gyro, accel = make_patient(f0=f0, amp_deg=amp)
    OUT.mkdir(exist_ok=True)
    imu = OUT / f"{name}_imu.csv"
    res = OUT / f"{name}_out.csv"
    write_imu_csv(imu, t, gyro, accel)
    info = subprocess.run([str(runner), str(imu), str(res), str(ohms), *map(str, pose_deg)],
                          check=True, capture_output=True, text=True).stdout.strip()

    out = np.genfromtxt(res, delimiter=",", names=True, dtype=None, encoding=None)
    state = out["state"]
    q = np.column_stack([out["q1"], out["q2"], out["q3"]])
    q_home = np.deg2rad(pose_deg)
    stab_idx = np.where(state == "STABILIZE")[0]
    if len(stab_idx) == 0:
        print(f"[{name}] never reached STABILIZE: {info}")
        return None
    t_stab = t[stab_idx[0]]

    tip_rigid = tip_positions(r_handle, np.tile(q_home, (len(t), 1)))
    tip_stab = tip_positions(r_handle, q)

    win = (t > t_stab + 3.0)
    p_rigid = band_power(tip_rigid[win], *TREMOR_BAND)
    p_stab = band_power(tip_stab[win], *TREMOR_BAND)
    att_db = 10 * np.log10(p_stab / p_rigid)
    v_rigid = band_power(tip_rigid[win], *VOLUNTARY_BAND)
    v_stab = band_power(tip_stab[win], *VOLUNTARY_BAND)
    vol_db = 10 * np.log10(v_stab / v_rigid)

    sos = signal.butter(4, TREMOR_BAND, btype="band", fs=FS, output="sos")
    rms_rigid = np.sqrt(np.mean(np.sum(signal.sosfiltfilt(sos, tip_rigid[win], axis=0) ** 2, axis=1))) * 1000
    rms_stab = np.sqrt(np.mean(np.sum(signal.sosfiltfilt(sos, tip_stab[win], axis=0) ** 2, axis=1))) * 1000

    # ---- plot ----
    fig, ax = plt.subplots(3, 1, figsize=(11, 10))
    z0 = int((t_stab + 12) * FS)
    z1 = z0 + int(4 * FS)
    ax[0].plot(t[z0:z1], tip_rigid[z0:z1, 2] * 1000, label="rigid tool (no stabiliser)", color="#c0392b")
    ax[0].plot(t[z0:z1], tip_stab[z0:z1, 2] * 1000, label="MPS stabilised", color="#1f77b4")
    ax[0].set_ylabel("tip height (mm)")
    ax[0].set_title(f"{desc}  |  tremor {f0} Hz, {amp} deg")
    ax[0].legend(loc="upper right")
    for lab, tip, c in (("rigid", tip_rigid, "#c0392b"), ("stabilised", tip_stab, "#1f77b4")):
        f, p = signal.welch(tip[win], fs=FS, nperseg=4096, axis=0)
        ax[1].semilogy(f, p.sum(axis=1), label=lab, color=c)
    ax[1].axvspan(*TREMOR_BAND, color="0.9")
    ax[1].set_xlim(0, 15)
    ax[1].set_xlabel("Hz")
    ax[1].set_ylabel("tip PSD (m²/Hz)")
    ax[1].legend()
    for k in range(3):
        ax[2].plot(t, np.rad2deg(q[:, k]), label=f"joint {k + 1}")
    ax[2].axvline(t_stab, color="k", ls="--", lw=0.8)
    ax[2].text(t_stab, ax[2].get_ylim()[1], " stabilise on", va="top")
    ax[2].set_xlabel("time (s)")
    ax[2].set_ylabel("joint angle (deg)")
    ax[2].legend(loc="upper left")
    fig.tight_layout()
    png = OUT / f"{name}.png"
    fig.savefig(png, dpi=110)
    plt.close(fig)

    print(f"[{name}] {info}")
    print(f"    tremor at tip : {rms_rigid:5.2f} mm rms -> {rms_stab:5.2f} mm rms   ({att_db:+.1f} dB, "
          f"{100 * (1 - rms_stab / rms_rigid):.0f}% reduction)")
    print(f"    voluntary pass: {vol_db:+.2f} dB (0 dB = hand motion fully kept; level-hold heads reduce tilt on purpose)")
    print(f"    plot          : {png}")
    return att_db, vol_db


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", choices=list(SCENARIOS), action="append")
    ap.add_argument("--f0", type=float, default=5.0, help="patient tremor frequency (Hz)")
    ap.add_argument("--amp", type=float, default=3.0, help="tremor amplitude (deg)")
    ap.add_argument("--min-att-db", type=float, default=-10.0, help="fail if attenuation is worse")
    a = ap.parse_args()
    runner = build()
    ok = True
    for name in a.scenario or SCENARIOS:
        r = run(name, runner, a.f0, a.amp)
        if r is None or r[0] > a.min_att_db:
            ok = False
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
