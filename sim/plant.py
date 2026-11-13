"""Synthetic patient: voluntary arm motion + Parkinson's tremor -> handle IMU readings.

The handle orientation is R_handle(t) = R_voluntary(t) * Exp(tremor(t)) where the tremor is a
body-frame rotation of a few degrees at 4-6 Hz with slowly drifting frequency and amplitude.
Gyro = body angular velocity (plus noise and bias), accel = gravity in the body frame (plus noise).
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

FS = 1000.0


def make_patient(duration_s: float = 70.0, f0: float = 5.0, amp_deg: float = 3.0,
                 axis_mix=(1.0, 0.6, 0.3), voluntary_deg: float = 25.0, seed: int = 1):
    rng = np.random.default_rng(seed)
    t = np.arange(0, duration_s, 1.0 / FS)

    # Tremor: frequency wanders +/-0.3 Hz, amplitude +/-30 %, each axis with its own phase.
    f_inst = f0 + 0.3 * np.sin(2 * np.pi * 0.05 * t + 1.0)
    phase = 2 * np.pi * np.cumsum(f_inst) / FS
    amp = np.deg2rad(amp_deg) * (1 + 0.3 * np.sin(2 * np.pi * 0.11 * t))
    trem = np.stack([amp * axis_mix[i] * np.sin(phase + i * 0.9) for i in range(3)], axis=1)

    # Voluntary: repeated reach-to-mouth (pitch) + some wrist roll/yaw, all below ~0.5 Hz.
    # Starts after 30 s so the calibration window (5..30 s) is the "hold still" phase.
    ramp = np.clip((t - 32.0) / 2.0, 0, 1)
    vol = np.stack([
        np.deg2rad(8) * np.sin(2 * np.pi * 0.17 * t) * ramp,
        np.deg2rad(voluntary_deg) * (0.5 - 0.5 * np.cos(2 * np.pi * 0.25 * t)) * ramp,
        np.deg2rad(10) * np.sin(2 * np.pi * 0.12 * t + 0.5) * ramp,
    ], axis=1)

    r_handle = R.from_rotvec(vol) * R.from_rotvec(trem)

    # Body angular velocity from consecutive orientations.
    dq = r_handle[:-1].inv() * r_handle[1:]
    w = dq.as_rotvec() * FS
    w = np.vstack([w, w[-1]])

    gyro = w + rng.normal(0, np.deg2rad(0.3), w.shape) + np.deg2rad([0.8, -0.5, 0.3])
    g_world = np.array([0, 0, 9.81])
    accel = r_handle.inv().apply(g_world) + rng.normal(0, 0.05, w.shape)
    return t, r_handle, gyro, accel


def write_imu_csv(path, t, gyro, accel):
    data = np.column_stack([t, gyro, accel])
    np.savetxt(path, data, delimiter=",", header="t,gx,gy,gz,ax,ay,az", comments="", fmt="%.6f")
