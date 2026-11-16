#!/usr/bin/env python3
"""
Score an estimated trajectory against ground truth, the way the Track 3 brief describes.

    python3 tools/evaluate.py data/synth_a_medium estimated_trajectory.txt

<dataset>/groundtruth.txt is required; <dataset>/degradation.json (from tools/degrade.py)
adds the per-tier breakdown; <dataset>/imu0/data.csv is used for the one-pose-per-row check.

Metrics
  ATE RMSE   position error after a rigid (rotation + translation, no scale) alignment,
             equivalent to `evo_ape tum gt est -a`
  RPE        drift over a fixed time step (default 1 s), translation and rotation,
             equivalent to `evo_rpe tum gt est --delta 1 --delta_unit s` up to pair selection
  Tiers      T1 mission (before failure), T2 blind final seconds, T3 inside dropouts.
             T2 and T3 reuse the T1 alignment, so they measure prediction, not re-fitting.
"""
import argparse
import json
import os
import sys

import numpy as np

# numpy 2.0 on Apple Silicon raises spurious floating-point warnings from matmul
np.seterr(divide="ignore", over="ignore", invalid="ignore")

from scipy.spatial.transform import Rotation as Rot


def load_tum(path):
    ts, rows, bad = [], [], 0
    with open(path) as fh:
        for line in fh:
            if not line.strip() or line[0] == "#":
                continue
            a = line.split()
            if len(a) != 8:
                bad += 1
                continue
            ts.append(float(a[0]))
            rows.append([float(x) for x in a[1:]])
    return np.array(ts), np.array(rows), bad


def imu_timestamps(path):
    out = []
    with open(path) as fh:
        for line in fh:
            if line and line[0] != "#":
                try:
                    out.append(int(line.split(",")[0]))
                except ValueError:
                    pass
    return np.array(out, dtype=np.int64)


def associate(t_gt, t_est, tol):
    i = np.clip(np.searchsorted(t_gt, t_est), 1, len(t_gt) - 1)
    j = np.where(np.abs(t_est - t_gt[i - 1]) <= np.abs(t_gt[i] - t_est), i - 1, i)
    ok = np.abs(t_gt[j] - t_est) <= tol
    return np.nonzero(ok)[0], j[ok]


def umeyama(src, dst):
    """Rigid R, t minimising |dst - (R src + t)|."""
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - md).T @ (src - ms))
    d = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        d[2, 2] = -1
    r = u @ d @ vt
    return r, md - r @ ms


def rmse(x):
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float("nan")


def rpe(t, p_gt, q_gt, p_est, q_est, delta):
    dt = np.median(np.diff(t))
    k = max(1, int(round(delta / dt)))
    if len(t) <= k:
        return float("nan"), float("nan")
    i = np.arange(0, len(t) - k)
    ok = np.abs((t[i + k] - t[i]) - delta) < 0.5 * delta      # skip pairs that straddle gaps
    i = i[ok]
    if not len(i):
        return float("nan"), float("nan")
    rg, re = Rot.from_quat(q_gt), Rot.from_quat(q_est)
    dg = rg[i].inv().apply(p_gt[i + k] - p_gt[i])
    de = re[i].inv().apply(p_est[i + k] - p_est[i])
    rel_g = rg[i].inv() * rg[i + k]
    rel_e = re[i].inv() * re[i + k]
    e_t = np.linalg.norm(rel_g.inv().apply(de - dg), axis=1)
    e_r = np.degrees((rel_g.inv() * rel_e).magnitude())
    return rmse(e_t), rmse(e_r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("estimate")
    ap.add_argument("--tol", type=float, default=0.003, help="timestamp match tolerance, s")
    ap.add_argument("--delta", type=float, default=1.0, help="RPE step, s")
    ap.add_argument("--blind", type=float, default=5.0, help="used when degradation.json is absent")
    ap.add_argument("--json", help="write the numbers here")
    args = ap.parse_args()

    t_gt, gt, _ = load_tum(os.path.join(args.dataset, "groundtruth.txt"))
    t_est, est, malformed = load_tum(args.estimate)
    res = {}
    problems = []
    if malformed:
        problems.append("%d rows do not have exactly 8 columns" % malformed)
    if len(t_est) and np.any(np.diff(t_est) < 0):
        problems.append("timestamps are not increasing")
    if len(est):
        qn = np.linalg.norm(est[:, 3:7], axis=1)
        if np.any(np.abs(qn - 1) > 1e-3):
            problems.append("%d quaternions are not unit length" % int(np.sum(np.abs(qn - 1) > 1e-3)))
        if not np.all(np.isfinite(est)):
            problems.append("non-finite values in the estimate")

    imu_csv = os.path.join(args.dataset, "imu0", "data.csv")
    if os.path.isfile(imu_csv):
        t_imu = imu_timestamps(imu_csv) * 1e-9
        res["imu_rows"] = int(len(t_imu))
        res["est_rows"] = int(len(t_est))
        m = min(len(t_imu), len(t_est))
        if len(t_est) < len(t_imu):
            problems.append("fewer poses (%d) than IMU rows (%d)" % (len(t_est), len(t_imu)))
        elif np.max(np.abs(t_est[:m] - t_imu[:m])) > 1e-6:
            problems.append("pose timestamps do not match the IMU rows one-to-one")
        res["rows_after_last_imu"] = int(len(t_est) - len(t_imu))

    info = {}
    dj = os.path.join(args.dataset, "degradation.json")
    if os.path.isfile(dj):
        with open(dj) as fh:
            info = json.load(fh)
    blind_start = info.get("blind_start", t_gt[-1] - args.blind)

    ie, ig = associate(t_gt, t_est, args.tol)
    if len(ie) < 10:
        sys.exit("only %d poses could be matched to ground truth" % len(ie))
    t = t_gt[ig]
    p_gt, q_gt = gt[ig, 0:3], gt[ig, 3:7]
    p_est, q_est = est[ie, 0:3], est[ie, 3:7]
    res["matched_poses"] = int(len(ie))
    res["gt_poses"] = int(len(t_gt))

    mission = t < blind_start
    blind = ~mission

    # whole file, aligned on everything (what a plain `evo_ape -a` on the file reports)
    r, tr = umeyama(p_est, p_gt)
    res["ate_all"] = rmse(np.linalg.norm(p_gt - (p_est @ r.T + tr), axis=1))

    # T1: mission, aligned on the mission only
    r, tr = umeyama(p_est[mission], p_gt[mission])
    err = np.linalg.norm(p_gt - (p_est @ r.T + tr), axis=1)
    res["t1_ate"] = rmse(err[mission])
    res["t1_stay_still_ate"] = rmse(np.linalg.norm(p_gt[mission] - p_gt[mission].mean(0), axis=1))
    res["t1_rpe_trans"], res["t1_rpe_rot_deg"] = rpe(
        t[mission], p_gt[mission], q_gt[mission], p_est[mission], q_est[mission], args.delta)
    # orientation: remove the best constant rotation offset (heading is unobservable from an
    # IMU), fitted on orientations alone so it does not depend on the position alignment
    rg, re = Rot.from_quat(q_gt), Rot.from_quat(q_est)
    off = (rg[mission] * re[mission].inv()).mean()
    r_err = (rg.inv() * (off * re)).magnitude()
    res["t1_orientation_deg"] = float(np.degrees(np.sqrt(np.mean(r_err[mission] ** 2))))

    # T2: blind seconds, same alignment
    if blind.any():
        res["t2_blind_seconds_covered"] = float(t[blind][-1] - t[blind][0])
        res["t2_blind_ate"] = rmse(err[blind])
        res["t2_blind_final_error"] = float(err[blind][-1])
        last = p_gt[mission][-1]
        res["t2_hold_position_ate"] = rmse(np.linalg.norm(p_gt[blind] - last, axis=1))
    else:
        problems.append("no poses in the blind window (last %.1f s)" % (t_gt[-1] - blind_start))

    # T3: inside dropouts (plus 1 s of recovery), same alignment
    drops = info.get("dropouts", [])
    if drops:
        m = np.zeros(len(t), dtype=bool)
        for s, e in drops:
            m |= (t >= s) & (t < e + 1.0)
        res["t3_dropout_ate"] = rmse(err[m]) if m.any() else float("nan")
        res["t3_dropout_pose_coverage"] = float(m.sum()) / max(
            1, int(sum(((t_gt >= s) & (t_gt < e + 1.0)).sum() for s, e in drops)))

    res["problems"] = problems

    def show(label, key, unit="m", ref=None):
        if key in res:
            extra = "   (%s %.3f %s)" % (ref[0], res[ref[1]], unit) if ref and ref[1] in res else ""
            print("  %-34s %9.3f %s%s" % (label, res[key], unit, extra))

    print("%s  vs  %s" % (args.estimate, args.dataset))
    print("  matched %d of %d ground-truth poses" % (res["matched_poses"], res["gt_poses"]))
    show("ATE RMSE, whole file", "ate_all")
    show("T1 mission ATE RMSE", "t1_ate", ref=("staying still scores", "t1_stay_still_ate"))
    show("T1 RPE translation / %.0f s" % args.delta, "t1_rpe_trans")
    show("T1 RPE rotation / %.0f s" % args.delta, "t1_rpe_rot_deg", "deg")
    show("T1 orientation RMSE", "t1_orientation_deg", "deg")
    show("T2 blind ATE RMSE", "t2_blind_ate", ref=("holding last position scores", "t2_hold_position_ate"))
    show("T2 blind final-point error", "t2_blind_final_error")
    show("T3 dropout ATE RMSE", "t3_dropout_ate")
    for p in problems:
        print("  FORMAT PROBLEM: " + p)
    if not problems:
        print("  format checks passed")
    if args.json:
        with open(args.json, "w") as fh:
            json.dump(res, fh, indent=2)


if __name__ == "__main__":
    main()
