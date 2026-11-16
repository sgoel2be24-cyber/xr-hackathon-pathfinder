# Path Finder — degraded IMU to 6-DoF trajectory

XR Hackathon 2026, Track 3. Status: working baseline, not yet tuned on real data.

## Run

No dependencies beyond Python 3.8+.

```bash
python3 src/main.py <input> -o estimated_trajectory.txt --metadata metadata.json
```

`<input>` is an `imu0/data.csv` file, a dataset folder containing one, or the zipped dataset.

Output is TUM format, `timestamp tx ty tz qx qy qz qw`, one pose per IMU row with the same
timestamps converted from nanoseconds to seconds. After the last row the script dead-reckons
5 more seconds at the IMU rate (`--extrapolate 0` turns that off).

## How it works

One pass over the file, one row in memory at a time, scalar arithmetic only.

1. **Validity** — rows that are NaN, incomplete, frozen, zero-filled or out of range are rejected.
2. **Attitude** — midpoint gyro integration, corrected toward gravity by the accelerometer only
   when its magnitude is close to g.
3. **Translation** — gravity-removed acceleration, double integrated with leaks so sensor error
   cannot grow without bound.
4. **Degradation** — a running noise estimate reduces trust in the IMU as noise escalates.
5. **Dropouts and blind phase** — bridged by dead reckoning with fading velocity and body rate.

`--mode raw` runs plain strapdown integration for comparison.

## Testing without the real datasets

These need numpy and scipy.

```bash
python3 tools/synth.py data/synth_1 --seed 1
python3 tools/degrade.py data/synth_1 data/synth_1_medium --level medium
python3 src/main.py data/synth_1_medium -o out/est.txt
python3 tools/evaluate.py data/synth_1_medium out/est.txt
```

`tools/degrade.py` is a stand-in for the organizers' degradation script; its magnitudes and the
way dropouts appear in the file are guesses.
