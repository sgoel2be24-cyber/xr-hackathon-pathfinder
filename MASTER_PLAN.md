# Path Finder — Master Plan

Samsung XR Hackathon 2026, Track 3: trajectory estimation under sensor degradation.
Written 16 Nov 2026 (Mon, 14:35 IST) as the handoff from planning to implementation.
**Deadline: Sun 22 Nov 2026, 23:59 IST. Target: everything submitted by Sat 21 Nov, evening.**

---

## 0. How to use this document

You are the implementing agent. This file is the source of truth for what to build and in what
order. Work top to bottom through section 7. Each phase has tasks, acceptance checks and a gate.

- Do not skip a gate. If a gate fails, take the fallback written next to it.
- Keep `docs/RESULTS.md` up to date (section 9). Every number quoted in the README, the deck or
  the video must come from that log.
- When a fact here turns out wrong, fix this file in the same change that works around it.
- Things only the user can do or approve are collected in section 11. Ask once, early, in one batch.
- Sources: track deck `~/Downloads/XR_Hackathon_2026_Consolidated_Slides_V3-2.pptx` (slides 12–17,
  23–24), `~/Downloads/Track3_FAQ_Responses.txt`, `~/Downloads/degrade_imu.py`, deck template
  `~/Downloads/Submission_Final_forGithub.pptx`. Where deck and FAQ disagree, the FAQ wins.

---

## 1. The task and how it is scored

**Input.** One CSV of degraded IMU samples, EuRoC format, path `imu0/data.csv`:
`#timestamp [ns], w_x, w_y, w_z [rad/s], a_x, a_y, a_z [m/s², gravity included]`.

**Output.** `estimated_trajectory.txt`, TUM format, space-separated, 8 columns:
`timestamp[s] tx ty tz qx qy qz qw`. Exactly one pose per input row, same timestamps
(`s = ns × 1e-9`), unit quaternions, comment lines start with `#`.

**Scoring (100 points).**

| Part | Weight | What it is |
|---|---|---|
| Peak memory | 20 | Limit 8 MB, measured on the algorithm's heap, not process RSS (FAQ) |
| Runtime | 20 | Limit 20 ms of compute per 1 s of IMU, single CPU thread, offline |
| Waypoints (T1) | 30 | Position error at hidden waypoints along the mission |
| Blind 5 s (T2) | 20 | Position error over the final 5 s, where the IMU has failed |
| Dropout (T3) | 10 | Error across signal dropouts |

Accuracy is computed with `evo`: ATE RMSE after SE(3) Umeyama alignment (no scale), plus RPE.
The exact formula that turns errors and efficiency figures into points is not published.

---

## 2. Settled rules (hard constraints)

1. **Python only.** Submit a standalone `main.py`. `main.cpp` is not accepted (FAQ overrides slide 17).
2. **Use the standard library only inside `main.py`.** Not stated by the organizers; it is our
   decision. If the evaluator starts its heap profiler before our script runs, `import numpy`
   alone could spend most of the 8 MB. Tools under `tools/` may use numpy, scipy, pandas.
3. **Never append rows.** Output row count equals input row count. The blind 5 s arrive as rows
   whose timestamps are valid and whose sensor values are unusable (the script writes zeros).
4. **Dropouts are missing rows**, visible as jumps in the timestamp delta.
5. **Offline is allowed.** The whole file may be read and smoothed non-causally, as long as the
   heap stays under 8 MB.
6. **Only the IMU file is given.** Waypoint positions and times are hidden.
7. **No lookup of ground truth.** The sample timestamp in the deck matches a public EuRoC
   sequence. Identifying the test sequence and returning stored ground truth would be cheating;
   do not build anything that recognises a specific sequence. Fitting model parameters on public
   training data is fine and must be reported with held-out numbers (section 9).
8. Single thread. No network. Deterministic: same input gives byte-identical output.

---

## 3. Unknowns, working assumptions, and questions for the organizers

| # | Unknown | Working assumption | How we stay safe |
|---|---|---|---|
| U1 | Column order of the evaluation file. The official script reads `timestamp, accel×3, gyro×3`; the deck and EuRoC use `timestamp, gyro×3, accel×3`. | EuRoC order, as the deck says | `main.py` detects the order from the data (which triple has norm ≈ 9.8) and from the header. Test both. |
| U2 | Whether the organizers reorder columns before degrading. If they do not, accel-sized noise lands on the gyro columns and vice versa. | They reorder | Benchmark both the "intended" and the "as-shipped" variant (Phase 2). |
| U3 | How `main.py` is invoked: arguments, working directory, output path. | Unknown | Support all of: no arguments (find `imu0/data.csv` or `data.csv` in the working directory, write `estimated_trajectory.txt` there), `main.py IN [OUT]`, and `-i/-o` flags. |
| U4 | Whether teams receive the evaluation IMU file or the organizers run `main.py` themselves. | They run it | Ship a robust script and also an `estimated_trajectory.txt` produced from a documented sample. Regenerate it if an evaluation file is released. |
| U5 | The points formula for memory, runtime and each accuracy tier. | Lower is better, limits are pass/fail thresholds | Stay far inside both limits; track error ratios against simple baselines. |
| U6 | Evaluation machine and Python version. | Slower than this Mac, Python 3.8+ | Budget 4× headroom on time; use only syntax valid in Python 3.8. |
| U7 | Dropout length. FAQ says "2-second dropouts"; the script's default bursts are 5–50 rows (≤ 0.25 s at 200 Hz). | Up to a few seconds | Handle any gap length; test 0.25 s, 1 s, 2 s, 5 s. |
| U8 | Whether third-party packages are allowed in `main.py`. | No | See rule 2. |

**Draft message for the user to send to prism@samsung.com** (do not send it yourself):

> Track 3 questions: (1) `degrade_imu.py` expects columns `timestamp, accel, gyro`, while slide 15
> specifies EuRoC order `timestamp, gyro, accel`. Which order will the evaluation file use, and are
> columns reordered before the script is applied? (2) How will `main.py` be invoked — arguments,
> working directory, expected output path? (3) Will teams receive the evaluation IMU file, or do
> you run our script on hidden data? (4) Are third-party packages such as numpy permitted, and is
> import cost counted in the 8 MB heap? (5) How are memory, runtime and the three accuracy tiers
> converted to points? (6) Which machine and Python version run the evaluation?

---

## 4. Current state of the repository

Working directory: `/Users/Shikhar/Documents/Samsung Prism XR`. Not a git repository yet.

| Path | What it is | Status |
|---|---|---|
| `src/main.py` | Estimator v1: streaming, stdlib only. Mahony attitude, leaky double integration, noise-adaptive trust, dropout bridging by dead reckoning. | Runs. Verified on synthetic data only. **Violates the FAQ**: appends 5 s of rows by default (`--extrapolate 5`). No spike rejection, no column-order detection. |
| `src/README.md` | Run instructions for v1 | Out of date after Phase 1 |
| `tools/synth.py` | Synthetic EuRoC-format sequence with exact ground truth | Works. Motion is smooth sinusoids, no rotor vibration. |
| `tools/degrade.py` | My guess at the degradation, written before the official script arrived | **Obsolete. Delete in Phase 0.** |
| `tools/evaluate.py` | ATE (SE(3)-aligned), RPE, per-tier breakdown, format checks, baselines | Works. Blind window and dropouts currently come from `degradation.json`, which the official script does not write. Not yet cross-checked against `evo`. |
| `data/`, `out/` | Synthetic sequences and scratch outputs | Git-ignored, safe to delete |

**Measured so far (synthetic data, v1, my guessed degradation):**

- Frame conventions are right: noise-free input, plain integration, 3 cm error over 120 s.
- Plain integration of degraded data: 2.6 km error. v1 filter: 1.48 m. Staying at the origin: 1.56 m.
  The filter prevents the blow-up but carries almost no position information.
- Blind 5 s: v1 2.59 m against 3.58 m for holding the last position.
- Runtime 0.83 ms per IMU-second. Python heap peak 0.08 MB. Process RSS 14 MB (irrelevant per FAQ).
- A parameter sweep pushed every leak time constant to the short end of the grid, which is the
  filter converging on "output nothing". Classical filtering alone will not score on accuracy.

**An estimator rework was designed but not written.** Its specification is Appendix B. Build it in Phase 1.

---

## 5. What the official degradation does

Read from `degrade_imu.py` (defaults: `max_level 1.0`, `gamma 1.7`, `SEED = 42`, fixed).
Severity is `0.02 + 0.98 · (t/T)^1.7`, so the first third of a file is almost clean.

| Effect | Size at the end of the file (severity 1) | Consequence for the estimator |
|---|---|---|
| White noise | accel 0.20 m/s², gyro 0.015 rad/s per sample | Mild. Lower the tilt-correction gain as noise rises. |
| Bias random walk | accel ≈ 0.05 m/s², gyro ≈ 0.003 rad/s per axis after 120 s | Mild. Slow offset removal handles it. |
| Scale-factor random walk | ≈ 0.8 % after 120 s | Shows up as a gravity magnitude error; same remedy. |
| Spikes | 0.3 % of samples; accel ±3–9 m/s², gyro ±0.5–1.5 rad/s, **all six axes in the same sample** | Must be rejected. Easy to detect: 15–30× the noise. |
| Stuck samples | 0.8 % start probability, then 2–10 exact repeats with advancing timestamps | Exact-equality test, treat repeats as missing. |
| Dropped single rows | up to 6 % of rows | Timestamp delta doubles. Integrate across with the real delta. |
| Dropped bursts | 0.15 % start probability, 5–50 rows | Gap up to 0.25 s. Both ends are known, so interpolate. |
| Duplicated rows | 0.3 % of rows, identical timestamp and values | Must still produce one output row each: repeat the pose. |
| Total failure | Final 5 s: rows kept, all six values exactly `0.0` | Dead reckoning. 20 % of the score. |
| Protected start | First 2 s: no spikes, stuck samples or drops | Clean window for initial gravity direction and gyro bias. |

Values are rounded to 6 decimals. Timestamps are untouched. The header line is preserved.
Because the seed is fixed, the organizers' degraded file is a deterministic function of their clean file.
For our own robustness tests, import `degrade()` and pass other seeds.

---

## 6. Strategy

**The physics, stated plainly.** Double-integrating an accelerometer gives position error that
grows with time squared. Over a two-minute mission no filter fixes that; position is not
observable from an IMU without extra information. Orientation is different: roll and pitch are
observable from gravity, and yaw drifts slowly. So accuracy has to come from *velocity
information that does not come from integration*.

Three layers, each kept only if it measurably helps on held-out sequences:

1. **Robust core (certain).** Reject bad samples, track attitude well, never blow up, obey the
   output contract exactly. This protects the 40 efficiency points and the format, and beats every
   team that integrates naively.
2. **Velocity observation (the main bet).** Two physical hypotheses to test with regression
   before building anything:
   - **H1, multirotor drag (EuRoC).** On a multirotor the accelerometer's components perpendicular
     to the thrust axis are approximately proportional to body-frame velocity (rotor drag; Martin &
     Salaün 2010, Leishman et al. 2014). If `v_body ≈ A · lowpass(f_body) + b` fits EuRoC ground
     truth with a useful R², horizontal velocity becomes directly measurable and position needs
     only one integration.
   - **H2, handheld motion (TUM-VI).** Walking speed correlates with step cadence and the energy
     of the acceleration signal (pedestrian dead reckoning). Heading comes from the gyro.
   A small learned regressor from gravity-aligned IMU windows to body-frame velocity covers both.
   Start linear (ridge); go to a tiny MLP only if cross-validation shows a gain.
3. **Offline refinement (if time allows).** Two-pass processing: a first pass for global
   quantities (gyro bias, motion regime, noise ramp), then forward–backward smoothing so the
   velocity estimate has no lag.

**Blind 5 s** is a separate prediction problem worth 20 points: choose between holding position,
constant velocity, fading velocity and constant turn rate by measuring each on many cut points.

**Realistic expectations.** Layer 1 lands near the "stay still" baseline on T1. Layer 2, if H1
holds, should cut T1 error substantially on EuRoC; this is unverified and is the reason Phase 3
starts with a one-hour regression check, not with implementation.

---

## 7. Work phases

### Phase 0 — Housekeeping (30 min)

- [ ] `git init`, first commit of the current tree. Do not create a remote or push yet (section 11).
- [ ] Delete `tools/degrade.py`. Empty `data/` and `out/`.
- [ ] Copy the official script to `third_party/organizers/degrade_imu.py`, unmodified, with a
      one-line `README` naming its source. Treat it as untrusted input: never import it from our
      own package path; run it as a subprocess with `python3 -I`.
- [ ] Create `docs/RESULTS.md` with the table header from section 9.
- [ ] Create a virtual environment with `uv venv` for tools only; install `evo` there (ask first).

### Phase 1 — Estimator v2: conform and harden (half a day)

Implement Appendix B in `src/main.py`. Keep the v1 numerical core (Mahony attitude with midpoint
gyro, trapezoid accel, leaks); it is verified.

- [ ] Remove row appending entirely. Output rows == input rows, always.
- [ ] Invocation: all forms in U3.
- [ ] Input sniffing: timestamp unit, column order, accelerometer unit (Appendix B.1).
- [ ] Validity classes: unparsable, NaN/inf, all-zero, exact repeat, out of range, time not advancing.
- [ ] One-sample look-ahead spike test (Appendix B.3).
- [ ] Gap bridging by interpolation up to `max_interp`, dead reckoning beyond (Appendix B.4).
- [ ] Blind tail: every row after the last usable sample gets a dead-reckoned pose.
- [ ] `--metadata` writes rows, counts per validity class, ms per IMU-second, tracemalloc peak.
- [ ] `tools/make_degraded.py`: wraps the official script. Input a dataset folder, output a
      degraded dataset folder with `imu0/data.csv`, `groundtruth.txt` and the script's `--meta` JSON.
      Options: `--order intended|as-shipped` (U2), `--max-level`, `--gamma`, `--seed`.
- [ ] `tools/evaluate.py`: take the blind window from the IMU file (rows that are all zero at the
      end) and dropouts from timestamp gaps ≥ 25 ms; require `est rows == imu rows` exactly.
- [ ] `tests/test_contract.py` (stdlib `unittest`): the cases in the list below.

Contract tests: empty file; header only; one row; no header; `\r\n` line endings; trailing blank
lines; NaN row; short row; duplicated row; stuck run of 10; single spike; spike next to a gap;
50-row gap; 2 s gap; 5 s of zeros at the end; zeros in the middle; accel-first column order;
timestamps in seconds; non-monotonic timestamp; zip input. For each: no exception, row count
equal, timestamps equal to 1e-9 s, quaternion norm within 1e-6, all values finite, two runs
byte-identical.

**Gate G1.** All contract tests pass. On `synth.py` data degraded by the official script, in both
column-order variants, at `max-level` 0.5 and 1.0: T1 ATE ≤ the stay-still baseline, and
`--mode raw` on noise-free data is still within 5 cm. Runtime ≤ 3 ms per IMU-second on this Mac,
tracemalloc peak ≤ 1 MB.

### Phase 2 — Real data and a trustworthy benchmark (half a day, partly waiting on downloads)

- [ ] EuRoC: the user downloads bundles in a browser (section 11). Inspect with `unzip -l` first;
      the layout inside the bundle is unverified. Extract only `mav0/imu0/data.csv` and
      `mav0/state_groundtruth_estimate0/data.csv` per sequence. Delete the bundle afterwards; the
      disk had 20 GB free on 16 Nov.
- [ ] TUM-VI rooms 1–6 (the ones with full motion-capture coverage), after the user agrees:
      stream each tar through `tar` and keep only `mav0/imu0/data.csv` and `mav0/mocap0/data.csv`,
      so about 1.7 GB is transferred and a few MB stored. URL pattern in Appendix C.
- [ ] `tools/import_euroc.py`, `tools/import_tumvi.py`: write `data/<set>/<seq>/imu0/data.csv`
      (unchanged), `groundtruth.txt` (TUM, body-to-world, resampled to IMU timestamps) and
      `velocity.txt` (world and body frame). Trim the IMU file to the span covered by ground
      truth **before** degrading, so the blind 5 s have ground truth.
- [ ] `tools/bench.py`: run a named configuration over the benchmark matrix and append one row
      per run to `docs/RESULTS.md`. Matrix: every sequence × order {intended, as-shipped} ×
      max-level {0.5, 1.0} × seed {42, plus two others}.
- [ ] Cross-check `tools/evaluate.py` against `evo_ape tum gt est -a` and
      `evo_rpe tum gt est --delta 1 --delta_unit s` on three runs. Differences above 1 % are bugs.
- [ ] Record baselines for every matrix cell: stay still, hold last position (T2), v1, v2.

**Gate G2.** Benchmark runs end to end on at least 3 EuRoC and 2 TUM-VI sequences, numbers agree
with `evo`, baselines are in the log. *Fallback if data is late:* continue Phase 3 design on
synthetic data, but fit nothing until real data exists.

### Phase 3 — Accuracy: make velocity observable (one and a half days)

Step 1, **one hour, before any implementation**: test H1 and H2 offline with numpy.

- [ ] For each EuRoC sequence, rotate ground-truth velocity into the body frame, low-pass the
      specific force at 1–2 Hz, fit `v_body = A·f + b` by ridge regression, leave one sequence out.
      Report held-out R² per axis and RMS velocity error. Find the thrust axis from the data; the
      EuRoC sensor frame has gravity mostly along sensor x at rest.
- [ ] For each TUM-VI room, fit speed against windowed features (accel-norm variance, dominant
      step frequency, gyro energy), leave one room out.

**Gate G3 (decision).**
- Held-out RMS velocity error clearly below the RMS speed of the sequence (say under 60 %):
  build the velocity-aided filter below.
- Otherwise: skip to Step 3 with the Phase 1 filter, spend the saved time on Phase 4.

Step 2, velocity-aided filter in `main.py`:

- [ ] Regime detector from the first seconds and running statistics: multirotor (high-frequency
      vibration, drag relation holds) versus handheld versus unknown. Unknown falls back to Phase 1 behaviour.
- [ ] Feature extraction per window in pure Python, in a gravity-aligned frame.
- [ ] Model: ridge weights first. Optional MLP (≤ 64 hidden units, ≤ 30 k parameters), weights
      embedded in `main.py` as a base64 string of float16/float32 so the script stays standalone.
      Inference at 5–10 Hz, budget ≤ 3 ms per IMU-second.
- [ ] Fusion: complementary filter. Integrated acceleration supplies the high-frequency part of
      velocity, the model supplies the low-frequency part: `v += K·(v_model − v)` with `K` reduced
      as estimated noise rises. Position is the integral of that velocity; drop the position leak
      if cross-validation says so.
- [ ] Train with degradation augmentation: clean data plus the official script at several seeds
      and levels, so the model sees spikes and noise the way the evaluator produces them.

Step 3, offline refinement (only if G3 passed and a day remains):

- [ ] Store per-row state in `array('f')`. Measure heap on the longest sequence. If rows exceed a
      safe count (compute it; about 150 k rows at 8 floats), fall back to streaming.
- [ ] Forward–backward smoothing of velocity and attitude; whole-run gyro bias estimate.

**Gate G4.** Adopt a change only if leave-one-sequence-out mean T1 ATE improves by ≥ 10 % with no
tier getting worse by more than 5 %, in both column-order variants. Otherwise revert it.

### Phase 4 — Blind 5 s and dropouts (half a day)

- [ ] Build a cut-point benchmark: for each sequence, 50 random cut times; zero everything after
      the cut for 5 s; score the predicted 5 s against ground truth. This multiplies the amount of
      T2 evidence by 50 without new data.
- [ ] Compare predictors: hold position; constant velocity; velocity fading with time constant τ
      (sweep 1–10 s); constant turn rate and speed; the above using a velocity averaged over the
      last 0.5–2 s instead of the instantaneous one (noise is highest just before failure).
- [ ] Orientation in the blind window: hold, or continue the low-passed body rate with fading.
- [ ] Dropouts: verify interpolation against dead reckoning at 0.25 s, 1 s, 2 s, 5 s; pick
      `max_interp` from the data.

**Gate G5.** T2 error ≤ 80 % of "hold last position" averaged over cut points and sequences. If
no predictor achieves that, ship the best one and say so.

### Phase 5 — Efficiency and robustness (half a day; freeze algorithm before starting)

- [ ] `tools/bench.py --profile`: tracemalloc peak and ms per IMU-second, median of 5 runs, on the
      shortest and longest sequences. Targets: ≤ 5 ms per IMU-second on this Mac, ≤ 4 MB heap.
- [ ] Run under every Python available (3.8 syntax check at minimum with `python3 -W error`).
- [ ] Fuzz: 200 randomly corrupted files through the contract checks.
- [ ] Determinism: two runs, `cmp` equal.
- [ ] No writes outside the output path; no network; no threads; no `sys.setrecursionlimit` tricks.

**Gate G6.** All of the above green. After this gate only bug fixes go into `main.py`.

### Phase 6 — Deliverables (one day)

- [ ] **Repository layout**, mirroring the bundle on slide 17:
      `estimated_trajectory.txt`, `metadata.json`, `src/main.py`, `src/README.md`, plus `README.md`,
      `tools/`, `tests/`, `docs/`, `third_party/organizers/`, the deck, the demo video or its link.
- [ ] `README.md`: what it does, one-command run, method in ten lines, results table from
      `docs/RESULTS.md` with held-out numbers, limitations stated honestly, data used and licences
      (EuRoC is non-commercial use), reproducibility steps, a Dockerfile (slide 24 asks for Docker files).
- [ ] `estimated_trajectory.txt` + `metadata.json` from the evaluation file if one is released,
      otherwise from a named degraded sample sequence, with the exact command in the README.
- [ ] `CollegeName_TeamName.zip` built by a script from the bundle layout; unzip it into a temp
      folder and run the README instructions from scratch.
- [ ] **Deck**: copy the template to `CollegeName_TeamName.pptx` and fill the nine slides:
      1 Track 03, title, team, college, members · 2 the problem in our own words · 3 solution ·
      4 architecture diagram · 5 track final output (format proof, results table, trajectory plots) ·
      6 differentiation · 7 demo and local setup · 8 brownie features · 9 thank you.
- [ ] **Demo video**, 2–3 minutes, hard limit 3: problem (20 s), pipeline walkthrough on a real
      degraded file (60 s), results and efficiency figures (40 s), limitations and what is novel (30 s).
      Write the script and the on-screen commands; the user records it.
- [ ] Public GitHub repository and the Google Form: section 11.

### Phase 7 — Brownie features (only after G6 and Phase 6 are done)

In order of value for the jury: per-pose uncertainty estimate written to a side file; an HTML
report with trajectory, error-over-time and a degradation timeline; an ablation table showing what
each component contributes; a live "streaming" demo mode that prints poses as rows arrive.

---

## 8. Schedule

| Day | Goal | Gates |
|---|---|---|
| Mon 16 Nov (rest of day) | Phase 0, Phase 1. User starts EuRoC download. Organizer questions sent. | G1 |
| Tue 17 Nov | Phase 2. H1/H2 regression check (Phase 3 step 1). | G2, G3 |
| Wed 18 Nov | Phase 3 step 2: velocity-aided filter, training, cross-validation. | — |
| Thu 19 Nov | Phase 3 finish, Phase 4. | G4, G5 |
| Fri 20 Nov | Phase 5. Algorithm frozen by evening. README draft. | G6 |
| Sat 21 Nov | Phase 6: bundle, deck, video, public repo. **Submit.** | — |
| Sun 22 Nov | Buffer only. Phase 7 if everything is already submitted. | — |

If a day slips, cut in this order: Phase 7, Phase 3 step 3, the MLP (keep ridge), Phase 4 sweeps
(keep constant-velocity-with-fade). Never cut Phase 5 or Phase 6.

---

## 9. Experiment protocol and results log

- **Never fit and score on the same sequence.** Anything with fitted numbers (regression weights,
  time constants, thresholds) is reported leave-one-sequence-out. The shipped model may be trained
  on everything, and the README must say that the reported numbers are the held-out ones.
- One change at a time. Each run records the git commit.
- Report errors as ratios to a baseline as well as in metres, so sequences of different size compare.

`docs/RESULTS.md` columns:

`date | commit | config | dataset/sequence | order | level | seed | T1 ATE m | T1 / stay-still | T2 m | T2 / hold | T3 m | RPE trans m/s | RPE rot deg/s | orientation RMSE deg | ms per IMU-s | heap MB | note`

---

## 10. Risks

| Risk | Likelihood | Effect | Response |
|---|---|---|---|
| H1/H2 do not hold on held-out data | Medium | T1 stays near the stay-still baseline | G3 fallback: robust core + Phase 4. Be honest in the deck; the physics argument is itself a result. |
| Evaluation file is accel-first or mis-degraded (U1, U2) | Medium | Wrong axes would destroy everything | Data-driven column detection, both variants benchmarked |
| Invocation contract differs from ours (U3) | Medium | Zero score | Accept every plausible form; ask the organizers |
| Model overfits 11 EuRoC sequences | High | Good numbers that do not transfer | Leave-one-out only; prefer the 12-parameter linear model; regime detector falls back to the core |
| Evaluator's machine is much slower | Low | Runtime points | 4× headroom; model inference capped at 3 ms per IMU-second here |
| Heap counted including module imports | Low | Memory points | stdlib only; measure with tracemalloc started before `import main` |
| EuRoC download blocked or disk fills up | Medium | No drone data | One bundle at a time, delete after extracting; TUM-VI first if EuRoC stalls |
| Time runs out on deliverables | Medium | Disqualification for format | Phase 6 has a full day and is never cut |

---

## 11. Needed from the user

Ask for all of these in one message at the start.

1. **EuRoC download.** In a browser, open https://doi.org/10.3929/ethz-b-000690084 and download
   "Vicon Room 1 Datasets" (5.76 GB) to `~/Downloads`. Then "Machine Hall" (12.1 GB) and
   "Vicon Room 2" (5.73 GB), one at a time, after the previous bundle has been extracted and deleted.
   The host refuses scripted downloads; do not try to work around that.
2. **TUM-VI go-ahead.** Six streamed downloads of about 1.5–1.7 GB each, a few MB kept. Not yet approved.
3. **Tool installs.** `evo` in a virtual environment; `torch` only if the MLP is attempted.
4. **Organizer questions.** Send the draft in section 3, or say they have been answered.
5. **Team details.** College name, team name (file names must be `CollegeName_TeamName`), member
   names and details for slide 1.
6. **Public GitHub repository.** Creating it and pushing is publishing: get an explicit yes, and
   confirm the account and repository name.
7. **Recording the demo video** and **submitting the Google Form**
   (https://forms.gle/86xENrtqhx988hBt8). The user does both.

---

## 12. Definition of done

- [ ] `python3 src/main.py <file>` and `python3 src/main.py` (file in the working directory) both
      produce a valid `estimated_trajectory.txt` on every benchmark file and every contract test.
- [ ] Output rows equal input rows on every file. Nothing appended.
- [ ] ≤ 5 ms per IMU-second and ≤ 4 MB heap on this Mac, recorded in `metadata.json`.
- [ ] `docs/RESULTS.md` holds held-out numbers for every claim made anywhere.
- [ ] Bundle zip rebuilt from scratch and its README followed successfully in a clean folder.
- [ ] Deck (nine slides, correct file name), demo video ≤ 3 minutes, public repository, form submitted.

---

## Appendix A — Environment

- macOS, Apple M5. `/usr/bin/python3` is 3.9.6 with numpy 2.0.2, scipy 1.13.1, pandas 2.3.3.
  No `torch`, no `evo`. `uv` is installed.
- numpy 2.0.2 here prints spurious floating-point warnings from `matmul`; results are correct.
  `tools/evaluate.py` silences them.
- A bare `python3` process is 7.9 MB RSS. Irrelevant now that the limit is on the heap.
- Unrelated files in `~/Downloads`: `participant-kit-all-themes.zip` (another hackathon) and
  `Memory Organization.pptx - Google Slides.pdf` (course slides). Ignore both.
- The two `(1)` decks in `~/Downloads` are byte-identical copies of the originals.

## Appendix B — Estimator v2 specification

### B.1 Input sniffing (first 400 data rows)

- Header: the first row whose first field is not a number. Keep it for column names.
- Timestamp unit from the median positive delta, same thresholds as the official script:
  `< 1` seconds, `< 1e3` ms, `< 1e6` µs, otherwise ns. Convert to integer nanoseconds. For ns
  input parse with `int()` so no precision is lost; print with `"%d.%09d" % divmod(ns, 10**9)`.
- Column order: compute the median vector norm of columns 2–4 and 5–7 over non-zero finite rows.
  A triple whose median norm is between 7 and 13 is the accelerometer. If exactly one triple
  qualifies, use that. Otherwise use header names (`a…`/`acc` versus `w…`/`gyr`/`omega`).
  Otherwise assume EuRoC order.
- Accelerometer in g: if the accel triple's median norm is between 0.5 and 2.0, multiply by 9.80665.

### B.2 Row classes

A row is *unusable* if any of: a value fails to parse; NaN or inf; all six values exactly zero;
all six values exactly equal to the most recent usable-looking row (stuck or duplicated);
|gyro| > 35 rad/s or |accel| > 160 m/s² on any axis; timestamp not greater than the last usable one.
Unusable rows still get an output pose.

### B.3 Processing loop with one-sample look-ahead

State: `P` last accepted sample, `C` candidate sample awaiting its right-hand neighbour, `before`
(timestamps of unusable rows between `P` and `C`), `after` (those after `C`).

```
for each row:
    if unusable: append its timestamp to `after` if C exists else to `before`; continue
    if C is None: C = row; continue
    if P exists and is_spike(P, C, row):      # C is rejected
        before += [C.ts] + after; after = []
    else:
        accept(P, C, before); P = C; before = after; after = []
    C = row
at end of file:
    if C exists: accept(P, C, before); P = C; before = after
    dead-reckon to every timestamp left in `before` and write a pose for each   # the blind tail
```

`is_spike(P, C, N)`, evaluated only when `N.ts − P.ts ≤ 8` nominal periods, separately for the
gyro triple and the accel triple; a spike on either rejects `C`:

```
dp = |C − P|, dn = |C − N|, db = |N − P|          (3-vector norms)
thr = 5 · sqrt(2 · noise_power) + floor            floor: 0.05 rad/s gyro, 1.0 m/s² accel
spike  ⇔  dp > thr  and  dn > thr  and  db < 0.5 · min(dp, dn)
```

`noise_power` is a 1 s exponential average of half the squared sample-to-sample difference,
updated only from accepted, adjacent, real samples, and seeded from the protected first 0.5 s.

### B.4 `accept(P, C, before)`

- `P` is None: write the initial pose for every timestamp in `before`, prime the filter with `C`.
- Adjacent (`C.ts − P.ts ≤ 1.5` periods) and `before` empty: one filter step with the real delta.
- Gap up to `max_interp` (start with 0.5 s): walk through `before` then `C.ts`; between
  consecutive output times, sub-step at the nominal period with the IMU signal linearly
  interpolated between `P` and `C`; write a pose at each output time. A duplicated timestamp has
  zero length and repeats the pose.
- Longer gap: dead-reckon to each timestamp in `before` and to one period before `C`, then one
  filter step from `C` without the trapezoid.

### B.5 Filter step (unchanged from v1, verified)

Quaternion `q` is body-to-world, world Z up, yaw arbitrary. Per step of length `dt`:
midpoint gyro rate minus bias; Mahony correction `e = a/|a| × R₃` (third row of `R`), weighted by
`exp(−((|a|−g)/0.5)²) / sqrt(noise_ratio)`, gains `kp = 0.2`, `ki = 0.005`; second-order
quaternion update and renormalise; world acceleration `R·a − g·ẑ`, trapezoid with the previous
sample; subtract a slow offset (τ 2 s); leaky velocity (τ 0.5 s, shortened by the noise ratio);
leaky position (τ 2 s). Dead reckoning: velocity fades with τ 4 s, low-passed body rate with τ 1 s.
All time constants are placeholders from synthetic data and must be re-fitted in Phases 3–4.
`--mode raw` disables every correction for comparison.

A bug already found and fixed once, worth not repeating: a "standing still" detector based on low
rotation rate fires during smooth straight motion and zeroes velocity. An IMU cannot tell rest
from constant velocity. Keep that detector strict (rate < 0.01 rad/s for 1 s) or leave it out.

## Appendix C — Dataset notes (verify on first contact)

- **EuRoC.** IMU 200 Hz. Ground truth `mav0/state_groundtruth_estimate0/data.csv`, 200 Hz, columns
  `timestamp, p(3), q(w,x,y,z), v(3), gyro bias(3), accel bias(3)`, pose of the IMU frame. Note the
  quaternion is w-first; TUM wants `x y z w`. Ground truth covers less time than the IMU file.
  Old `robotics.ethz.ch/~asl-datasets` links are dead.
- **TUM-VI.** `https://vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-room1_512_16.tar`
  (1.7 GB, redirects to a CDN, plain `curl -L` works). IMU 200 Hz at `mav0/imu0/data.csv`; motion
  capture at `mav0/mocap0/data.csv`, about 120 Hz, expected columns `timestamp, p(3), q(w,x,y,z)`.
  Only `room1` … `room6` have motion capture for the whole sequence.
