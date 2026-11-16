#!/usr/bin/env python3
"""
Path Finder (XR Hackathon 2026, Track 3)
Degraded IMU CSV (EuRoC format)  ->  6-DoF trajectory (TUM format).

    python3 src/main.py <imu0/data.csv | dataset folder | dataset.zip> -o estimated_trajectory.txt

Design constraints this file is written around:
  * <= 8 MB peak RAM      -> standard library only, one row in memory at a time
  * <= 20 ms per 1 s IMU  -> a single pass of scalar arithmetic per sample
  * single CPU thread, fully offline
  * exactly one output pose per input IMU row, same timestamps (ns -> s)

Pipeline per sample:
  1. validity check   NaN / missing fields / frozen (sample-and-hold) / all-zero / out-of-range
  2. attitude         gyro integration + accelerometer tilt correction (Mahony), gated on |a| ~ g
  3. translation      gravity-removed world acceleration -> band-limited double integration
  4. degradation      a running noise estimate lowers trust in the IMU as jamming escalates
  5. dropouts         timestamp gaps and invalid rows are bridged by dead reckoning
  6. blind phase      after the last row, dead-reckon --extrapolate seconds (default 5)
"""
import argparse
import io
import json
import math
import os
import platform
import sys
import time
import zipfile
from itertools import chain

INF = float("inf")

# Placeholder values from a sweep on synthetic data (tools/synth.py). They must be
# re-tuned on EuRoC / TUM-VI with the organizers' degradation script.
DEFAULTS = dict(
    g=9.81,            # gravity magnitude, m/s^2
    init_s=0.5,        # window used to find the initial gravity direction
    kp=0.2,            # tilt correction gain, 1/s
    ki=0.005,          # gyro-bias integral gain
    gate=0.5,          # accel is trusted for tilt when | |a| - g | is within ~this, m/s^2
    tau_a=2.0,         # s, slow world-acceleration offset (bias + gravity leakage) removal
    tau_v=0.5,         # s, velocity leak
    tau_p=2.0,         # s, position leak
    tau_blind=4.0,     # s, velocity persistence while dead reckoning
    tau_rate=1.0,      # s, body-rate persistence while dead reckoning
    noise_max=16.0,    # cap on the noise ratio used to de-weight the IMU
    w_max=35.0,        # rad/s, anything larger is treated as a corrupt row
    a_max=160.0,       # m/s^2, same
    still_w=0.01,      # rad/s, rotation below this ...
    still_s=1.0,       # ... for this long counts as standing still (0 disables)
)


def open_imu(path):
    """Accept a data.csv, a dataset folder, or a zipped dataset."""
    if os.path.isdir(path):
        for rel in ("imu0/data.csv", "mav0/imu0/data.csv", "data.csv"):
            p = os.path.join(path, rel)
            if os.path.isfile(p):
                return open(p, "r", newline="")
        raise SystemExit("no imu0/data.csv found under %s" % path)
    if not os.path.isfile(path):
        raise SystemExit("input not found: %s" % path)
    if zipfile.is_zipfile(path):
        z = zipfile.ZipFile(path)
        names = [n for n in z.namelist() if not n.startswith("__MACOSX")]
        hits = [n for n in names if n.endswith("imu0/data.csv")] or \
               [n for n in names if n.endswith("data.csv")]
        if not hits:
            raise SystemExit("no imu0/data.csv inside %s" % path)
        return io.TextIOWrapper(z.open(hits[0]), encoding="utf-8", newline="")
    return open(path, "r", newline="")


def read_rows(f):
    """Yield (ts_ns, wx, wy, wz, ax, ay, az, ok). Rows whose timestamp cannot be read are skipped."""
    for line in f:
        if not line or line[0] == "#":
            continue
        parts = line.split(",")
        try:
            ts = int(parts[0])
        except ValueError:
            try:
                ts = int(float(parts[0]))
            except ValueError:
                continue
        try:
            wx = float(parts[1]); wy = float(parts[2]); wz = float(parts[3])
            ax = float(parts[4]); ay = float(parts[5]); az = float(parts[6])
        except (ValueError, IndexError):
            yield ts, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False
            continue
        s = wx + wy + wz + ax + ay + az
        yield ts, wx, wy, wz, ax, ay, az, (s - s == 0.0)   # False for NaN / inf


def dead_reckon(q0, q1, q2, q3, px, py, pz, vx, vy, vz, wx, wy, wz, dt, tau_v, tau_w):
    """Propagate with no measurement: velocity and body rate persist, then fade."""
    if dt <= 0.0:
        return q0, q1, q2, q3, px, py, pz, vx, vy, vz, wx, wy, wz
    wn = math.sqrt(wx * wx + wy * wy + wz * wz)
    if wn > 1e-9:
        # angle travelled while the rate decays exponentially
        ang = wn * tau_w * (1.0 - math.exp(-dt / tau_w)) if tau_w < INF else wn * dt
        s = math.sin(0.5 * ang) / wn
        c = math.cos(0.5 * ang)
        d1 = wx * s; d2 = wy * s; d3 = wz * s
        n0 = q0 * c - q1 * d1 - q2 * d2 - q3 * d3
        n1 = q0 * d1 + q1 * c + q2 * d3 - q3 * d2
        n2 = q0 * d2 - q1 * d3 + q2 * c + q3 * d1
        n3 = q0 * d3 + q1 * d2 - q2 * d1 + q3 * c
        inv = 1.0 / math.sqrt(n0 * n0 + n1 * n1 + n2 * n2 + n3 * n3)
        q0 = n0 * inv; q1 = n1 * inv; q2 = n2 * inv; q3 = n3 * inv
        if tau_w < INF:
            dw = math.exp(-dt / tau_w)
            wx *= dw; wy *= dw; wz *= dw
    if tau_v < INF:
        dv = math.exp(-dt / tau_v)
        k = tau_v * (1.0 - dv)
        px += vx * k; py += vy * k; pz += vz * k
        vx *= dv; vy *= dv; vz *= dv
    else:
        px += vx * dt; py += vy * dt; pz += vz * dt
    return q0, q1, q2, q3, px, py, pz, vx, vy, vz, wx, wy, wz


def run(rows, out, cfg, extrapolate_s):
    g = cfg["g"]
    kp = cfg["kp"]; ki = cfg["ki"]
    inv_gate = 1.0 / cfg["gate"]
    tau_a = cfg["tau_a"]; tau_v = cfg["tau_v"]; tau_p = cfg["tau_p"]
    tau_blind = cfg["tau_blind"]; tau_rate = cfg["tau_rate"]
    noise_max = cfg["noise_max"]
    w_max = cfg["w_max"]; a_max = cfg["a_max"]
    still_w2 = cfg["still_w"] ** 2; still_s = cfg["still_s"]

    # ---------------------------------------------------------------- initial window
    buf = []
    init_ns = int(cfg["init_s"] * 1e9)
    for r in rows:
        buf.append(r)
        if r[0] - buf[0][0] >= init_ns or len(buf) >= 4000:
            break
    if not buf:
        return dict(rows=0, imu_seconds=0.0)

    diffs = sorted(b[0] - a[0] for a, b in zip(buf, buf[1:]) if b[0] > a[0])
    dt_nom_ns = diffs[len(diffs) // 2] if diffs else 5000000
    dt_nom = dt_nom_ns * 1e-9
    gap_thr = 1.5 * dt_nom

    good = [r for r in buf if r[7] and (r[4] * r[4] + r[5] * r[5] + r[6] * r[6]) > 1.0]
    q0, q1, q2, q3 = 1.0, 0.0, 0.0, 0.0
    bgx = bgy = bgz = 0.0
    if good:
        n = float(len(good))
        m = [sum(r[i] for r in good) / n for i in range(1, 7)]
        sd = [math.sqrt(sum((r[i] - m[i - 1]) ** 2 for r in good) / n) for i in range(1, 7)]
        an = math.sqrt(m[3] ** 2 + m[4] ** 2 + m[5] ** 2)
        ux, uy, uz = m[3] / an, m[4] / an, m[5] / an
        # shortest rotation taking the measured "up" (body) onto world +Z
        if uz > -0.999999:
            q0 = 1.0 + uz; q1 = uy; q2 = -ux; q3 = 0.0
            inv = 1.0 / math.sqrt(q0 * q0 + q1 * q1 + q2 * q2)
            q0 *= inv; q1 *= inv; q2 *= inv
        else:
            q0, q1, q2, q3 = 0.0, 1.0, 0.0, 0.0
        # standing still at the start -> the mean gyro reading is its bias
        if len(good) >= 20 and max(sd[0:3]) < 0.01 and max(sd[3:6]) < 0.1 and abs(an - g) < 0.4:
            bgx, bgy, bgz = m[0], m[1], m[2]

    # ---------------------------------------------------------------- state
    px = py = pz = 0.0
    vx = vy = vz = 0.0
    bax = bay = baz = 0.0          # slow world-frame acceleration offset
    wlx = wly = wlz = 0.0          # low-passed body rate, carried into dropouts
    na = 0.0                       # running accel noise power (from first differences)
    ref_sum = 0.0; ref_n = 0; inv_ref = 0.0
    ref_from = buf[0][0] + 1000000000
    ref_to = buf[0][0] + 6000000000
    rs = 1.0                       # sqrt(noise ratio) >= 1
    pwx = pwy = pwz = pax = pay = paz = None
    pawx = pawy = pawz = 0.0
    prev_ok = False
    still = 0.0
    tp = None
    n_rows = n_bad = n_gap = 0
    kn = dt_nom / 1.0              # noise tracker, 1 s
    kw = min(1.0, dt_nom / 0.05)   # held-rate low-pass, 50 ms
    sqrt = math.sqrt
    exp = math.exp
    write = out.write
    ts = buf[0][0]

    for ts, wx, wy, wz, ax, ay, az, ok in chain(buf, rows):
        n_rows += 1
        if tp is None:
            dt = dt_nom
        else:
            dt = (ts - tp) * 1e-9
            if dt < 0.0:
                dt = 0.0
        tp = ts

        # ------------------------------------------------------------ validity
        if ok:
            if wx == pwx and wy == pwy and wz == pwz and ax == pax and ay == pay and az == paz:
                ok = False                                   # frozen sample-and-hold
            elif wx == 0.0 and wy == 0.0 and wz == 0.0 and ax == 0.0 and ay == 0.0 and az == 0.0:
                ok = False                                   # zero-filled row
            elif not (-w_max < wx < w_max and -w_max < wy < w_max and -w_max < wz < w_max and
                      -a_max < ax < a_max and -a_max < ay < a_max and -a_max < az < a_max):
                ok = False                                   # corrupt magnitude

        # ------------------------------------------------------------ dropout bridging
        gap = dt > gap_thr
        if gap or not ok:
            if gap:
                n_gap += 1
            tb = dt if not ok else dt - dt_nom
            (q0, q1, q2, q3, px, py, pz, vx, vy, vz, wlx, wly, wlz) = dead_reckon(
                q0, q1, q2, q3, px, py, pz, vx, vy, vz, wlx, wly, wlz, tb, tau_blind, tau_rate)
            still = 0.0
            if not ok:
                n_bad += 1
                prev_ok = False
                write("%d.%09d %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n" % (
                    ts // 1000000000, ts % 1000000000, px, py, pz, q1, q2, q3, q0))
                continue
            dt = dt_nom
            prev_ok = False

        # ------------------------------------------------------------ noise level
        cont = prev_ok                 # previous row was valid and adjacent
        if cont:
            dx = ax - pax; dy = ay - pay; dz = az - paz
            na += (0.5 * (dx * dx + dy * dy + dz * dz) - na) * kn
            if inv_ref:
                r = na * inv_ref
                rs = 1.0 if r <= 1.0 else (sqrt(r) if r < noise_max else sqrt(noise_max))
            elif ts >= ref_from:
                ref_sum += na; ref_n += 1
                if ts >= ref_to:
                    inv_ref = ref_n / ref_sum if ref_sum > 0.0 else 0.0
            # midpoint rate over the interval just ended
            cx = 0.5 * (wx + pwx) - bgx; cy = 0.5 * (wy + pwy) - bgy; cz = 0.5 * (wz + pwz) - bgz
        else:
            cx = wx - bgx; cy = wy - bgy; cz = wz - bgz

        # ------------------------------------------------------------ attitude
        gx = wx - bgx; gy = wy - bgy; gz = wz - bgz
        wlx += (gx - wlx) * kw; wly += (gy - wly) * kw; wlz += (gz - wlz) * kw
        an = sqrt(ax * ax + ay * ay + az * az)
        if an > 1.0 and kp > 0.0:
            inv = 1.0 / an
            # estimated "up" in the body frame (third row of R)
            u0 = 2.0 * (q1 * q3 - q0 * q2); u1 = 2.0 * (q2 * q3 + q0 * q1); u2 = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
            # measured up x estimated up
            ex = (ay * u2 - az * u1) * inv
            ey = (az * u0 - ax * u2) * inv
            ez = (ax * u1 - ay * u0) * inv
            d = (an - g) * inv_gate
            w_acc = exp(-d * d) / rs
            k = kp * w_acc
            cx += k * ex; cy += k * ey; cz += k * ez
            k = ki * w_acc * dt
            bgx -= k * ex; bgy -= k * ey; bgz -= k * ez

        hx = 0.5 * dt * cx; hy = 0.5 * dt * cy; hz = 0.5 * dt * cz
        h2 = hx * hx + hy * hy + hz * hz
        c = 1.0 - 0.5 * h2
        s = 1.0 - h2 / 6.0
        hx *= s; hy *= s; hz *= s
        n0 = q0 * c - q1 * hx - q2 * hy - q3 * hz
        n1 = q0 * hx + q1 * c + q2 * hz - q3 * hy
        n2 = q0 * hy - q1 * hz + q2 * c + q3 * hx
        n3 = q0 * hz + q1 * hy - q2 * hx + q3 * c
        inv = 1.0 / sqrt(n0 * n0 + n1 * n1 + n2 * n2 + n3 * n3)
        q0 = n0 * inv; q1 = n1 * inv; q2 = n2 * inv; q3 = n3 * inv

        # ------------------------------------------------------------ translation
        # world acceleration at this sample, then trapezoid with the previous one
        awx = (1.0 - 2.0 * (q2 * q2 + q3 * q3)) * ax + 2.0 * (q1 * q2 - q0 * q3) * ay + 2.0 * (q1 * q3 + q0 * q2) * az
        awy = 2.0 * (q1 * q2 + q0 * q3) * ax + (1.0 - 2.0 * (q1 * q1 + q3 * q3)) * ay + 2.0 * (q2 * q3 - q0 * q1) * az
        awz = 2.0 * (q1 * q3 - q0 * q2) * ax + 2.0 * (q2 * q3 + q0 * q1) * ay + (1.0 - 2.0 * (q1 * q1 + q2 * q2)) * az - g
        if cont:
            mx = 0.5 * (awx + pawx); my = 0.5 * (awy + pawy); mz = 0.5 * (awz + pawz)
        else:
            mx = awx; my = awy; mz = awz
        pawx = awx; pawy = awy; pawz = awz
        k = dt / tau_a
        bax += (mx - bax) * k; bay += (my - bay) * k; baz += (mz - baz) * k
        k = 1.0 - dt * rs / tau_v
        if k < 0.0:
            k = 0.0
        nvx = vx * k + (mx - bax) * dt
        nvy = vy * k + (my - bay) * dt
        nvz = vz * k + (mz - baz) * dt
        k = 1.0 - dt / tau_p
        hdt = 0.5 * dt
        px = (px + (vx + nvx) * hdt) * k
        py = (py + (vy + nvy) * hdt) * k
        pz = (pz + (vz + nvz) * hdt) * k
        vx = nvx; vy = nvy; vz = nvz
        pwx = wx; pwy = wy; pwz = wz; pax = ax; pay = ay; paz = az
        prev_ok = True

        # ------------------------------------------------------------ standing still
        # An IMU cannot tell rest from steady straight flight, so this is deliberately strict.
        if still_s > 0.0 and gx * gx + gy * gy + gz * gz < still_w2 and na < 0.02 and -0.3 < an - g < 0.3:
            still += dt
            if still > still_s:
                vx = vy = vz = 0.0
                k = dt / 2.0
                bgx += gx * k; bgy += gy * k; bgz += gz * k
        else:
            still = 0.0

        write("%d.%09d %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n" % (
            ts // 1000000000, ts % 1000000000, px, py, pz, q1, q2, q3, q0))

    # ---------------------------------------------------------------- blind phase
    n_extra = int(round(extrapolate_s / dt_nom)) if extrapolate_s > 0 else 0
    for _ in range(n_extra):
        ts += dt_nom_ns
        (q0, q1, q2, q3, px, py, pz, vx, vy, vz, wlx, wly, wlz) = dead_reckon(
            q0, q1, q2, q3, px, py, pz, vx, vy, vz, wlx, wly, wlz, dt_nom, tau_blind, tau_rate)
        write("%d.%09d %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n" % (
            ts // 1000000000, ts % 1000000000, px, py, pz, q1, q2, q3, q0))

    return dict(
        rows=n_rows,
        invalid_rows=n_bad,
        timestamp_gaps=n_gap,
        extrapolated_rows=n_extra,
        imu_rate_hz=round(1.0 / dt_nom, 3),
        imu_seconds=(ts - buf[0][0]) * 1e-9,
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description="Degraded IMU CSV -> 6-DoF TUM trajectory")
    ap.add_argument("input", help="imu0/data.csv, a dataset folder, or a dataset .zip")
    ap.add_argument("-o", "--output", default="estimated_trajectory.txt")
    ap.add_argument("--extrapolate", type=float, default=5.0,
                    help="seconds to dead-reckon after the last IMU row (0 disables)")
    ap.add_argument("--metadata", help="write runtime / memory figures to this JSON file")
    ap.add_argument("--trace-memory", action="store_true",
                    help="also record the Python heap peak with tracemalloc (slows the run)")
    ap.add_argument("--mode", choices=("filter", "raw"), default="filter",
                    help="raw = plain strapdown integration, for comparison only")
    for name, val in DEFAULTS.items():
        ap.add_argument("--" + name.replace("_", "-"), type=float, default=val)
    args = ap.parse_args(argv)

    cfg = {k: getattr(args, k) for k in DEFAULTS}
    if args.mode == "raw":
        cfg.update(kp=0.0, ki=0.0, tau_a=INF, tau_v=INF, tau_p=INF, tau_blind=INF,
                   tau_rate=INF, noise_max=1.0, still_s=0.0)

    if args.trace_memory:
        import tracemalloc
        tracemalloc.start()

    t0 = time.perf_counter()
    f = open_imu(args.input)
    out_dir = os.path.dirname(os.path.abspath(args.output))
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    with open(args.output, "w") as out:
        out.write("# timestamp tx ty tz qx qy qz qw\n")
        stats = run(read_rows(f), out, cfg, args.extrapolate)
    f.close()
    wall = time.perf_counter() - t0

    stats["wall_seconds"] = round(wall, 4)
    imu_s = stats.get("imu_seconds", 0.0)
    stats["imu_seconds"] = round(imu_s, 3)
    stats["ms_per_imu_second"] = round(1000.0 * wall / imu_s, 4) if imu_s > 0 else None
    try:
        import resource
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        stats["peak_rss_mb"] = round(rss / (1048576.0 if sys.platform == "darwin" else 1024.0), 2)
    except ImportError:
        pass
    if args.trace_memory:
        stats["python_heap_peak_mb"] = round(tracemalloc.get_traced_memory()[1] / 1048576.0, 3)
        stats["note"] = "timings taken with tracemalloc on are slower than a normal run"
    stats["mode"] = args.mode
    stats["params"] = {k: (v if v != INF else "inf") for k, v in cfg.items()}
    stats["python"] = platform.python_version()
    stats["machine"] = "%s %s" % (platform.system(), platform.machine())
    stats["threads"] = 1

    if args.metadata:
        with open(args.metadata, "w") as m:
            json.dump(stats, m, indent=2)
            m.write("\n")
    sys.stderr.write("%s: %d poses (%d invalid rows, %d gaps, %d extrapolated), "
                     "%.2f ms per IMU-second, peak RSS %s MB\n" % (
                         args.output, stats["rows"] + stats.get("extrapolated_rows", 0),
                         stats.get("invalid_rows", 0), stats.get("timestamp_gaps", 0),
                         stats.get("extrapolated_rows", 0),
                         stats["ms_per_imu_second"] or 0.0, stats.get("peak_rss_mb", "?")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
