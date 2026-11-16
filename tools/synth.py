#!/usr/bin/env python3
"""
Generate a synthetic EuRoC-format IMU sequence with exact ground truth.

    python3 tools/synth.py data/synth_a --seed 1

Writes  <out>/imu0/data.csv   (EuRoC IMU format)
        <out>/groundtruth.txt (TUM format, one pose per IMU row)

This is a stand-in for EuRoC / TUM-VI so the pipeline can be tested end to end
before the real datasets are on disk. It is not a substitute for them: real
flights have rotor vibration and motion statistics this does not reproduce.
"""
import argparse
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

G = 9.81
T0_NS = 1403636579758555392


def wander(t, rng, amp, n=4, fmin=0.03, fmax=0.35):
    y = np.zeros_like(t)
    for _ in range(n):
        f = rng.uniform(fmin, fmax)
        ph = rng.uniform(0, 2 * np.pi)
        y += amp / n * rng.uniform(0.5, 1.5) * (np.sin(2 * np.pi * f * t + ph) - np.sin(ph))
    return y


def make(duration, rate, seed, static_s, scale):
    rng = np.random.default_rng(seed)
    over = 10
    dt = 1.0 / (rate * over)
    t = np.arange(int(round(duration * rate)) * over + 1) * dt
    s = np.clip((t - static_s) / 4.0, 0, 1)
    s = s * s * s * (s * (6 * s - 15) + 10)            # C2 start-up envelope

    p = np.stack([wander(t, rng, 3 * scale), wander(t, rng, 3 * scale), wander(t, rng, scale)], 1) * s[:, None]
    eul = np.stack([wander(t, rng, 1.5, fmin=0.01, fmax=0.1),
                    wander(t, rng, 0.35), wander(t, rng, 0.35)], 1) * s[:, None]
    mount = Rot.random(random_state=seed)              # unknown gravity alignment
    r_wb = Rot.from_euler("ZYX", eul) * mount

    v = np.gradient(p, dt, axis=0)
    a = np.gradient(v, dt, axis=0)
    w_mid = (r_wb[:-1].inv() * r_wb[1:]).as_rotvec() / dt
    w = np.vstack([w_mid[:1], 0.5 * (w_mid[:-1] + w_mid[1:]), w_mid[-1:]])
    f = r_wb.inv().apply(a + np.array([0, 0, G]))      # specific force, body frame

    idx = np.arange(0, len(t), over)
    return t[idx], p[idx], r_wb[idx].as_quat(), w[idx], f[idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--duration", type=float, default=120.0)
    ap.add_argument("--rate", type=float, default=200.0)
    ap.add_argument("--static", type=float, default=2.0, help="seconds at rest before moving")
    ap.add_argument("--scale", type=float, default=1.0, help="size of the motion")
    ap.add_argument("--ideal", action="store_true", help="no sensor noise or bias at all")
    args = ap.parse_args()

    t, p, q, w, f = make(args.duration, args.rate, args.seed, args.static, args.scale)
    rng = np.random.default_rng(args.seed + 1000)
    if not args.ideal:                                  # a healthy consumer-grade IMU
        w = w + rng.normal(0, 0.0015, w.shape) + rng.normal(0, 0.003, 3)
        f = f + rng.normal(0, 0.02, f.shape) + rng.normal(0, 0.03, 3)

    ts = T0_NS + np.round(t * 1e9).astype(np.int64)
    os.makedirs(os.path.join(args.out, "imu0"), exist_ok=True)
    with open(os.path.join(args.out, "imu0", "data.csv"), "w") as fh:
        fh.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                 "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        for i in range(len(ts)):
            fh.write("%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n" % (ts[i], *w[i], *f[i]))
    with open(os.path.join(args.out, "groundtruth.txt"), "w") as fh:
        fh.write("# timestamp tx ty tz qx qy qz qw\n")
        for i in range(len(ts)):
            fh.write("%d.%09d %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n" % (
                ts[i] // 10**9, ts[i] % 10**9, *p[i], *q[i]))
    print("%s: %d samples, %.0f s at %.0f Hz, path length %.1f m" % (
        args.out, len(ts), args.duration, args.rate, np.linalg.norm(np.diff(p, axis=0), axis=1).sum()))


if __name__ == "__main__":
    main()
