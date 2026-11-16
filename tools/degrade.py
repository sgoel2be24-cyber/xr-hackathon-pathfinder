#!/usr/bin/env python3
"""
Stand-in for the organizers' degradation script.

    python3 tools/degrade.py data/synth_a data/synth_a_medium --level medium

Applies what the Track 3 brief describes: noise that escalates over the mission,
bias drift, dropouts of up to 2 s, then total IMU failure for the final 5 s.
The exact magnitudes and the way dropouts appear in the file are GUESSES until
the official script is available - replace this with it as soon as it is.

Reads  <in>/imu0/data.csv  and copies <in>/groundtruth.txt unchanged.
Writes <out>/imu0/data.csv, <out>/groundtruth.txt, <out>/degradation.json
"""
import argparse
import json
import os
import shutil

import numpy as np

LEVELS = {   # sigma reached at the end of the mission; bias reached at the end
    "mild":   dict(gyro_noise=0.01, acc_noise=0.2, gyro_bias=0.005, acc_bias=0.05, dropouts=2),
    "medium": dict(gyro_noise=0.03, acc_noise=0.6, gyro_bias=0.015, acc_bias=0.15, dropouts=4),
    "severe": dict(gyro_noise=0.10, acc_noise=2.0, gyro_bias=0.040, acc_bias=0.40, dropouts=6),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--level", choices=sorted(LEVELS), default="medium")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--blind", type=float, default=5.0, help="seconds of total failure at the end")
    ap.add_argument("--dropout-mode", choices=("remove", "nan", "hold"), default="remove",
                    help="how a dropout shows up in the CSV")
    ap.add_argument("--blind-mode", choices=("truncate", "nan"), default="truncate",
                    help="truncate = the file simply ends; nan = rows present but empty")
    args = ap.parse_args()
    lv = LEVELS[args.level]
    rng = np.random.default_rng(args.seed)

    header, ts, data = "", [], []
    with open(os.path.join(args.src, "imu0", "data.csv")) as fh:
        for line in fh:
            if line.startswith("#"):
                header = line
                continue
            parts = line.strip().split(",")
            if len(parts) < 7:
                continue
            ts.append(int(parts[0]))
            data.append([float(x) for x in parts[1:7]])
    ts = np.array(ts, dtype=np.int64)
    data = np.array(data)
    n = len(ts)
    t = (ts - ts[0]) * 1e-9
    total = t[-1]
    blind_start = total - args.blind
    u = np.clip(t / blind_start, 0, 1)                 # mission progress 0..1

    # escalating white noise
    ramp = (u ** 2)[:, None]
    data[:, 0:3] += rng.normal(0, 1, (n, 3)) * lv["gyro_noise"] * ramp
    data[:, 3:6] += rng.normal(0, 1, (n, 3)) * lv["acc_noise"] * ramp
    # bias drift: steady ramp in a random direction plus a random walk
    dt = np.median(np.diff(t))
    for cols, key in ((slice(0, 3), "gyro_bias"), (slice(3, 6), "acc_bias")):
        d = rng.normal(0, 1, 3)
        d /= np.linalg.norm(d)
        walk = np.cumsum(rng.normal(0, 1, (n, 3)), axis=0) * lv[key] * 0.3 * np.sqrt(dt / total)
        data[:, cols] += d * lv[key] * u[:, None] + walk

    # dropouts, 0.2 - 2 s, in the later two thirds of the mission
    keep = np.ones(n, dtype=bool)
    bad = np.zeros(n, dtype=bool)
    drops = []
    for _ in range(lv["dropouts"]):
        for _try in range(50):
            dur = rng.uniform(0.2, 2.0)
            start = rng.uniform(total / 3, blind_start - dur - 3.0)
            if all(start > e + 3.0 or start + dur < s - 3.0 for s, e in drops):
                drops.append((start, start + dur))
                break
    drops.sort()
    for s, e in drops:
        m = (t >= s) & (t < e)
        if args.dropout_mode == "remove":
            keep &= ~m
        else:
            bad |= m
    if args.dropout_mode == "hold":
        last = None
        for i in range(n):
            if bad[i] and last is not None:
                data[i] = data[last]
            else:
                last = i
        bad[:] = False

    blind = t >= blind_start
    if args.blind_mode == "truncate":
        keep &= ~blind
    else:
        bad |= blind

    os.makedirs(os.path.join(args.out, "imu0"), exist_ok=True)
    with open(os.path.join(args.out, "imu0", "data.csv"), "w") as fh:
        fh.write(header)
        for i in range(n):
            if not keep[i]:
                continue
            if bad[i]:
                fh.write("%d,nan,nan,nan,nan,nan,nan\n" % ts[i])
            else:
                fh.write("%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n" % (ts[i], *data[i]))
    shutil.copyfile(os.path.join(args.src, "groundtruth.txt"), os.path.join(args.out, "groundtruth.txt"))
    t0 = ts[0] * 1e-9
    info = dict(level=args.level, seed=args.seed, dropout_mode=args.dropout_mode,
                blind_mode=args.blind_mode, blind_start=t0 + blind_start,
                dropouts=[[t0 + s, t0 + e] for s, e in drops], t0_ns=int(ts[0]),
                rows_in=int(n), rows_out=int(keep.sum()),
                magnitudes=lv)
    with open(os.path.join(args.out, "degradation.json"), "w") as fh:
        json.dump(info, fh, indent=2)
    print("%s: level=%s, %d -> %d rows, %d dropouts (%s), blind last %.0f s (%s)" % (
        args.out, args.level, n, keep.sum(), len(drops), args.dropout_mode, args.blind, args.blind_mode))


if __name__ == "__main__":
    main()
