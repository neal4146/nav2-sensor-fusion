# Experiment register

The questions this project asks, how each is answered, and what would count as
a *no*.

---

## Status board — what is known right now

**Last updated: 2026-07-31** · *Update this table in the same edit that
records any result. If the board disagrees with the register below, the board
is stale and is the bug.*

| ID | Question | Status | Current answer |
|---|---|---|---|
| **E1** | Does the sim produce the IMU noise density declared? | **done — PASS** | All 6 axes within ±7.3% of BMI088 density, N=180001 @ 200Hz. No bias floor. |
| **E2** | What is the per-axis GPS error? | **done** | σ_N=2.1211±0.011m, σ_E=1.6494±0.0085m, N=72002. Ratio matches cos(lat) to 0.21%. |
| **E3** | Is the derived wheel-odometry covariance correct? | **done — see FINDING** | slope=1.000001, residual~2μm. Sim has NO encoder-noise model; derived R stands for real hardware regardless. |
| **E4** | Does the IMU lever arm produce a measurable signal? | **done — centripetal PASS** | Fitted lever arm 0.1506m matches design 0.15m to 0.4%. Tangential check inconclusive. |
| **E5** | Does fusion help under wheel slip? | **blocked (P1)** | Patch cannot induce slip as configured. Needs a decision. |
| **E6** | What happens during/after GPS dropout? | **needs decision (P2)** | Predicted null result — corridor too short to degrade anything. |
| **E7** | How long until heading converges from bad init? | not started | Needs M4. Highest value per P3. |
| **E8** | Does fusion reduce ATE/RPE? *(headline)* | not started | Needs M4 + a scripted trajectory driver. |
| **E9** | Does the filter track an injected IMU bias ramp? | not started | Needs M4. |

### Settled — established, not expected to change

These came from building rather than from designed experiments, so their
detail lives in `ENGINEERING_LOG.md`. Listed here so this file is a single
place to see everything currently known.

| Finding | Confidence | Detail |
|---|---|---|
| `sdformat_urdf` lumps fixed-joint chains; sensors on lumped links attach to the wrong body | settled — fixed and verified | log, M3 FINDING |
| gz-sim 8.11.0 applies NavSat horizontal noise in **degrees**, not metres | settled — confirmed by calibration run (1:1 ratio) | log, M3 FINDING |
| xacro's scientific notation (`1.9e-05`) is parsed as `0` by this SDF parser | settled — decimal literal required | log, M3 FINDING |
| GPS horizontal error is **anisotropic**; no single degrees-value is exact on both axes | settled — measured, N=72002 (E2) | log, M3 corrections + M3.5 |
| Caster had no friction override and was dragging | settled — `mu=0` added, verified via `gz sdf -p` | log, M3 corrections |
| Exactly-zero friction (`mu=0`) + a coarse physics step is a real ODE instability, not a caster-fix bug | settled — reproduced and fixed by reverting step size | log, M3.5 E4 |
| gz-sim's DiffDrive has NO encoder-noise model — odometry is exact | settled — confirmed via plugin binary + E3 residual (1.7e-6 m) | log, M3.5 E3 |
| `ground_truth/odometry` occasionally emits one corrupted sample (repeats an impossible value a few times) | settled — filtered via median, not investigated further | log, M3.5 E4 |
| IMU lever-arm prediction must use only the horizontal offset component for a pure-yaw spin, not the full 3D magnitude | settled — geometry, confirmed against measured data (E4) | log, M3.5 E4 |
| DiffDrive achieves ~1.111× commanded angular velocity | observed, repeatable, **not yet explained** | log, M3.5 E4 open item |
| Slip threshold on the patch (0.785 m/s²) is below the drive's accel limit (0.8) | arithmetic settled; **decision pending** | P1 below |
| 6 m GPS denial produces less error than the GPS it replaces | arithmetic settled; **decision pending** | P2 below |
| Heading is gyro-**bias**-limited, not noise-limited (~700× at 100 s) | arithmetic settled | P3 below |

### Open decisions that block work

1. **P1** — how to make the patch actually induce slip. Blocks E5.
2. **P2** — extend the GPS corridor, move the patch into it, or report the
   null result deliberately. Shapes E6.
3. **Scripted trajectory driver** does not exist. Blocks E5, E6, E8, E9.

---

## Why this file exists separately from the log

There are two kinds of finding in this repo and they need different handling:

| | Incidental findings | Designed experiments |
|---|---|---|
| Example | "gz-sim applies NavSat noise in degrees" | "does fusion reduce ATE, and by how much" |
| Discovered | while building something else | by asking on purpose |
| Written | in `ENGINEERING_LOG.md`, when it happens | **here, before the run** |
| Risk | forgetting it | post-hoc rationalisation |

The log handles the first kind well. This file exists for the second kind, and
the reason it must be written **before** the runs is specific: if the
hypothesis is recorded after seeing the data, any result can be narrated as a
success. A prediction written down in advance can be wrong, and being able to
say "I predicted X, measured Y, and here's why they differ" is worth more in
an interview than any plot.

**Rule:** an experiment's Prediction and Falsification rows are filled in
before the run. Results are appended, never overwriting them.

---

## The top-level question

> **Does fusing IMU + wheel odometry + GPS actually produce a better pose
> estimate than wheel odometry alone — where, by how much, and under what
> conditions does it stop helping?**

Not "does the EKF run." The claim in the README is that the fusion was
*measured*, so every sub-question below has to be answerable with a number.

Two supporting questions have to be settled first, because the headline
question is meaningless if either fails:

- **Is the simulator producing the noise I declared?** (E1, E2) — if not, the
  covariances are describing a fiction.
- **Are my derived covariances right?** (E3) — a derivation nobody checked is
  a guess with extra steps.

---

## Pre-experiment analysis — three problems the arithmetic already shows

Worked before running anything, which is the point. Each of these would have
cost a day of confused debugging if discovered mid-experiment.

### P1 — The low-friction patch will almost certainly not produce slip

Maximum accelerating force a wheel can transmit is `μ·m·g`, so the maximum
achievable acceleration is `μ·g`, independent of mass:

```
patch:    μ = 0.08  →  a_max = 0.08 × 9.807 = 0.785 m/s²
baseline: μ = 0.90  →  a_max = 8.83 m/s²
```

The DiffDrive plugin's `max_linear_acceleration` is **0.8 m/s²**. That is
*2% above* the patch's slip threshold and an order of magnitude below the
baseline's.

Consequences:

1. **Driving across the patch at constant velocity produces no slip at all.**
   Steady-state rolling needs almost no traction. The wheels only break loose
   under acceleration.
2. Even at maximum commanded acceleration, the margin is 2% — well inside the
   noise. Slip would be intermittent and irreproducible.

**This invalidates the wheel-slip experiment (E5) as currently set up**, and
E5 is the experiment that justifies the entire project's premise. Options, to
be decided and recorded:

| Option | Effect | Cost |
|---|---|---|
| Lower patch μ to ~0.02 | `a_max` = 0.196 m/s², slip at any brisk accel | changes "ice" to "polished ice"; still physical |
| Raise `max_linear_acceleration` | more headroom above threshold | less representative of a real 12 kg UGV's motors |
| Command a **spin in place** on the patch | needs lateral traction; much easier to break | most realistic slip mode for a diff-drive robot |
| Command hard accel *and* a turn on the patch | combines both | best coverage, most complex trajectory |

Recommendation to evaluate: lower μ to ~0.02 **and** include a spin-in-place,
because a differential-drive robot's characteristic slip failure is skidding
during rotation, not wheelspin in a straight line.

### P2 — The GPS-denied corridor is too short to degrade anything

Wheel-odometry drift is dominated by the wheel-radius scale error, ~1.25%
(§4.4 of the M3.5 chapter):

```
corridor length 6 m  →  dead-reckoning drift ≈ 0.075 m
```

Meanwhile the filter's *effective* GPS position uncertainty, after averaging
10 Hz fixes over the same window, is roughly:

```
σ_eff ≈ 2.12 / √(10 × t)
   t = 12 s (6 m at 0.5 m/s)  →  σ_eff ≈ 0.19 m
```

**Dead reckoning over the corridor is ~2.5× more accurate than the GPS it
replaces.** Losing GPS there should produce no measurable degradation at all.
The crossover — where dead-reckoning drift finally exceeds averaged GPS
uncertainty — sits at:

```
0.19 m / 0.0125  ≈ 15 m of continuous denial
2.12 m / 0.0125  ≈ 170 m against instantaneous GPS noise
```

So the corridor needs to be **at least 2–3× longer**, or traversed much more
slowly, or combined with a condition that also corrupts the odometry — which
points at the interesting version of the experiment:

> **The compelling failure case is GPS denial *and* wheel slip together**,
> because that removes the absolute reference at exactly the moment dead
> reckoning stops being trustworthy. Neither alone is dramatic; together they
> are the case that motivates fusion.

Consider moving the low-friction patch *inside* the corridor, or adding a
second patch there. That is a world-design decision with a clear
justification, which is exactly what CLAUDE.md asks the world's layout to
have.

**Note this does not make the current corridor useless.** "GPS dropout of this
duration is a non-event, and here is the arithmetic for when it starts to
matter" is a legitimate reported result — and a more honest one than most
projects produce. But it should be a *deliberate* finding, not an accident.

### P3 — Heading is entirely gyro-bias-limited, not noise-limited

Two contributions to heading error from the IMU alone:

| Source | Magnitude | Error after 100 s |
|---|---|---|
| Angle random walk (0.014 °/s/√Hz) | grows as `N√t` | **0.14°** |
| Turn-on bias (1 °/s, BMI088 ZRO) | grows as `b·t` | **100°** |

The bias term is ~700× larger at 100 s and the gap widens linearly. **Gyro
noise is irrelevant to heading; turn-on bias is everything.**

This makes E7 (observability) the highest-value experiment in the set, not a
footnote:

- The filter *must* estimate gyro bias, or heading is worthless within a
  minute.
- Gyro bias is only observable through an absolute heading reference. There is
  no magnetometer on this robot, so the only source is GPS course-over-ground
   — which requires the robot to be **translating**.
- Therefore: heading is unobservable while stationary, and bias estimation
  cannot begin until the robot moves. The initial transient is the whole
  story.

It also means the M3 decision to leave `dynamic_bias_stddev` at zero matters
more than it looked: the sim has a constant turn-on bias with no drift, which
is the *easy* case. Real in-run drift would make this harder, and that
limitation belongs in the report.

---

## Protocol standards

Applies to every experiment below, so runs are comparable.

**A run is reproducible only if the trajectory is scripted.** Teleop is not
reproducible, and comparing four configurations across four hand-driven runs
compares the driving, not the filters. **This is currently the single biggest
blocker** — see "What to do next".

```bash
# Standard recording. Same topic set every time, no exceptions.
ros2 bag record -o runs/<exp-id>_<config>_<NNN> \
  /clock /imu /gps/fix /gps/fix_raw /wheel/odometry \
  /ground_truth/odometry /joint_states /tf /tf_static \
  /odometry/filtered /odometry/filtered/global
```

- **Naming:** `runs/E5_ekf-gps_003/`. Experiment ID, configuration, replicate.
- **Replicates:** ≥ 5 per configuration for anything reporting a mean. Noise
  is random; a single run of each config compares seeds, not filters.
- **Fixed seed where possible**, so a run can be re-examined rather than
  re-rolled.
- **Ground truth is recorded in every run**, including ones where it isn't
  the point. It costs nothing and its absence cannot be repaired later.
- **Every run gets a line in the log** with its ID, git commit, and anything
  unusual observed.

### The four standard configurations

| ID | Configuration | Isolates |
|---|---|---|
| `raw` | wheel odometry alone | the baseline being beaten |
| `ekf` | local EKF: IMU + wheel odom | what the IMU alone buys |
| `ekf-gps` | dual EKF: + GPS | what absolute position buys |
| `ekf-gps-deg` | dual EKF under injected degradation | whether it survives |

### The two metrics

**ATE — Absolute Trajectory Error.** Align the estimated trajectory to ground
truth, take the RMSE of position differences. Answers *"how far off was I,
overall?"* Sensitive to accumulated drift; one large excursion dominates it.

**RPE — Relative Pose Error.** Error in relative motion over a fixed interval
Δ (use Δ = 1 m and Δ = 5 m). Answers *"how fast do I accumulate error?"*
Insensitive to global alignment, so it isolates drift rate from a single bad
correction.

Report both. They disagree in an informative way: a filter that drifts slowly
but suffers one GPS-induced jump has good RPE and bad ATE, and knowing which
you have determines whether you fix the tuning or the outlier rejection.

---

## The register

Status: `planned` · `running` · `done` · `blocked`

---

### E1 — Does the simulated IMU produce the noise density it was told to?

**Status:** done — PASS · **Blocked:** E3, E4, and every covariance in M4 (now unblocked)

**Question.** Is the Allan deviation of a static IMU run consistent with the
BMI088 figures declared in `fusion_bot.gazebo.xacro`?

**Why it matters.** Every `R` for the IMU is taken from those declared values.
M3 already found one case where gz-sim silently ignored a declared noise
parameter. Assuming it works here, having caught it failing there, would be
negligent.

**Prediction.**

| Quantity | Predicted |
|---|---|
| σ_A(τ = 1 s), gyro | 0.014 °/s (= 0.84 °/√hr) |
| σ_A(τ = 1 s), accel | 150 µg |
| Slope, short τ | −1/2, clean |
| Bias-instability floor | **absent** (`dynamic_bias_stddev` = 0) |
| Rate-random-walk region | **absent** |

**Method.** ≥ 2 h sim time stationary, headless at high RTF. Confirm
stationarity from `/ground_truth/odometry` rather than assuming. Overlapping
Allan deviation per axis (6 total), `allantools`. Remove the mean from accel z
first (it reads ≈ +9.81 at rest — an accelerometer measures the reaction to
gravity). Validate the analysis pipeline against a synthetic white-noise
sequence of known density before trusting it on real data.

**Falsified if** σ_A(1 s) differs from declared by > 10%, or a flat floor
appears where no in-run bias was configured.

**Result:** PASS. All 6 axes within ±7.3% of declared BMI088 density
(gyro: +2.9%, +7.3%, −0.6%; accel: +4.0%, +5.9%, +3.1%), well inside the
10% falsification bound. Slopes −0.42 to −0.55 (expect −0.5), N=180001 @
genuine 200Hz over 900s. No flattening at large τ in any axis — no bias
floor, as predicted. Full detail + a real methodology bug (a coarse physics
step silently throttled the sensor to 20Hz on the first attempt) in the
log's M3.5 entry.

---

### E2 — What is the actual per-axis GPS error?

**Status:** done · N = 72,002 (superseded the N=100 preliminary)

**Question.** What are σ_east and σ_north in metres, and does their ratio
match `cos(latitude)`?

**Why it matters.** M4's `R` for the GPS update is built from this and it is
anisotropic. A preliminary N = 100 check confirmed the mechanism but is too
small to set a covariance from — a stdev estimate at N = 100 carries ~10%
relative standard error.

**Prediction.**

| Axis | Theory | Preliminary (N = 100) |
|---|---|---|
| North | 2.1233 m | 2.2727 m |
| East | 1.6479 m | 1.8268 m |
| Ratio E/N | 0.7760 = cos(39.0997°) | 0.804 |

**Method.** Long stationary run of `/gps/fix_raw` (target N ≥ 10,000, i.e.
~17 min at 10 Hz). Convert geodetic → local ENU metres about the world's
declared origin. Per-axis stdev with confidence intervals. Test the ratio
against `cos(latitude)`.

**Falsified if** the ratio differs from `cos(latitude)` by more than its
confidence interval — which would mean the mechanism is not what the M3
finding claims.

**Result:** NOT falsified — confirmed cleanly. σ_north = 2.1211±0.0110m
(theory 2.1233m), σ_east = 1.6494±0.0085m (theory 1.6478m), N=72002 over
2h sim time. Ratio 0.7777 vs cos(39.0997°)=0.7760, only +0.21% off, well
inside the CI. M4's GPS `R` uses these measured values directly.

---

### E3 — Is the derived wheel-odometry covariance correct?

**Status:** done — see FINDING (sim has no encoder-noise model)

**Question.** Does the residual between `/wheel/odometry` and ground truth, on
good ground with no slip, match the covariance derived from encoder
quantisation and dimensional tolerance?

**Why it matters.** This is the repo's flagship derivation. A derivation that
was never checked against data is not evidence of anything. **This experiment
is what converts it from an argument into a result.**

**Prediction.** From the propagation in the M3.5 chapter:

| Term | σ_v at 1 m/s | Note |
|---|---|---|
| Encoder quantisation | 8.86e-5 m/s | zero-mean, white |
| Radius tolerance (1.25%) | 1.25e-2 m/s | **~140× larger**, and a *bias* |

So the prediction has two distinguishable parts, and separating them is the
experiment:

1. The **white** part of the velocity residual should have σ ≈ 8.9e-5 m/s.
2. There should be a **constant multiplicative offset** in distance travelled,
   *not* zero-mean noise — because a wrong wheel radius is a scale error.
   Over a 20 m straight run: ≈ 0.25 m of systematic over- or under-reporting.

**Method.** Straight-line run on μ = 0.9 ground, constant velocity, no
turning, ≥ 20 m. Compare integrated wheel odometry against ground truth.
Regress reported distance on true distance: the **slope** gives the effective
radius error, the **residual scatter** gives the noise term.

**Falsified if** the residual scatter is orders of magnitude off the predicted
8.9e-5 m/s, or if the distance error is zero-mean rather than a consistent
scale factor.

**This experiment also produces the calibration** — the fitted slope is the
effective wheel radius, which on real hardware is exactly how you would
calibrate it.

**Result:** Falsified in the interesting direction — residual scatter
(1.71e-6 m) is *six orders of magnitude* below the predicted 8.9e-5 m/s, not
merely off. Slope = 1.000001 (no simulated radius error either). Cause:
confirmed via `strings` on the plugin binary that gz-sim's DiffDrive has no
encoder-noise model at all — it computes odometry directly from the
continuous joint angle. So this doesn't falsify the *derivation*, it
falsifies the premise that the simulator would reproduce it: there's no sim
noise floor to check the derivation against. `R_wheel_odom` still stands,
for real hardware, regardless. (First attempt also caught a real test-setup
bug — driving immediately after a spin test without resetting heading — see
log.)

---

### E4 — Does the IMU lever arm produce a measurable signal?

**Status:** done — centripetal PASS, tangential inconclusive

**Question.** During a pure spin, do the IMU's x/y accelerometer readings
match `ω²r` (centripetal) and `αr` (tangential) for the designed 0.309 m lever
arm?

**Why it matters.** M2 claims the off-centre IMU mount makes lever-arm terms
non-negligible. That claim is currently an argument, not a measurement. It is
also a check that `preserveFixedJoint` actually worked — if `imu_link` were
still being lumped into the chassis, this signal would be wrong.

**Prediction.** With `r = 0.309 m`, accel noise σ = 0.0208 m/s²:

| ω (rad/s) | Centripetal `ω²r` | vs noise σ |
|---|---|---|
| 0.5 | 0.077 m/s² | 3.7× |
| 1.0 | 0.309 m/s² | 15× |
| 2.0 | 1.236 m/s² | **59×** |

Tangential at α = 1.5 rad/s²: 0.463 m/s², 22× the noise.

> **Correction found during the run (see log):** for a PURE YAW spin, only
> the horizontal component of the IMU offset (0.15m) contributes —
> `ω×(ω×r)` and `α×r` both kill the z-component of `r` for a z-axis
> rotation. The table above (r=0.309m) overstates the predicted magnitude by
> roughly 2×; the correct lever arm for this specific experiment is 0.15m.

**Method.** Command a spin in place at each ω, on high-friction ground, at
steady state. Compare measured accel x/y against prediction. Repeat with a
commanded angular acceleration for the tangential term.

**Falsified if** the readings are at the noise floor — which would mean the
sensor is effectively mounted at the origin, i.e. the fixed-joint fix did not
take.

**Result:** NOT at the noise floor — centripetal signal clearly present
(2.2×, 8.9×, 35.6× the noise at ω=0.56, 1.11, 2.22 rad/s measured). A naive
`-ω²·0.15` fit didn't match cleanly (implied r varied 1.76→0.55→0.25m,
not constant), but fitting `accel_x = -(A + B·ω²)` across the three points
gives `B=0.1506m` — matching the design lever arm to 0.4% — plus a constant
`A=0.496 m/s²`, consistent with a small (~2.9°) chassis tilt during active
spinning now that the caster is frictionless (nothing resists the wheel
reaction torque). Confirms `preserveFixedJoint` took and the lever arm is
real, once the tilt term is separated out. Tangential/angular-acceleration
check was inconclusive — finite-differencing noisy ground-truth ω over a
short ramp amplifies noise past usefulness; needs a better method. Full
derivation, and two more real bugs caught along the way (a physics
instability from an unreverted coarse step size + exact-zero friction, and
occasional corrupted ground-truth samples), in the log.

---

### E5 — Does fusion help under wheel slip?

**Status:** **blocked by P1** — the patch cannot currently induce slip

**Question.** On a low-friction surface, how much does each configuration's
position error grow, and does the IMU limit it?

**Why it matters.** This is the experiment that justifies the project. It is
the case where wheel odometry is not merely noisy but *lying*.

**Prediction — and this one is deliberately not the obvious answer.**

Slip is **model failure, not measurement noise**. The encoder measures wheel
rotation perfectly; the assumption that wheel rotation implies ground motion
is what breaks. A Kalman filter handles noise, not a wrong model. So:

| Config | Predicted behaviour under slip |
|---|---|
| `raw` | large over-reported distance; unbounded |
| `ekf` (IMU, no GPS) | **still over-reports.** The accelerometer bounds the *rate* of divergence but cannot observe absolute velocity; the filter blends a lying velocity measurement with a drifting integrated one. Heading should hold up much better than position. |
| `ekf-gps` | **recovers.** GPS is the only absolute position reference and is unaffected by slip. |

The interesting, non-obvious claim is the middle row: **IMU + wheel odom is
not expected to fix slip**, only to slow the bleeding. If the experiment shows
`ekf` performing much better than predicted, the reason (probably `R` on the
odometry velocity being large enough that the filter is effectively ignoring
it) is itself the finding.

**Method.** Blocked until P1 is resolved. Once the patch reliably induces
slip: identical scripted trajectory across all four configs, ≥ 5 replicates
each, ATE/RPE plus a time-series plot of position error through the patch.

**Falsified if** `ekf` recovers as well as `ekf-gps` without GPS — which would
mean the velocity is observable from the IMU in a way this prediction says it
isn't.

**Result:** *(blocked)*

---

### E6 — What happens during and after GPS dropout?

**Status:** planned (M6) · **see P2 — expect a null result as configured**

**Question.** How much does the global estimate drift during denial, how large
is the `map → odom` discontinuity on re-acquisition, and does Nav2 tolerate
that jump?

**Why it matters.** The discontinuity is the practical consequence of the
dual-EKF architecture. It is *permitted* on `map → odom` by REP-105, but
"permitted" and "harmless to the local planner" are different claims.

**Prediction.**

- Drift during a 6 m / 12 s denial: **≈ 0.075 m** — smaller than the GPS noise
  it replaced (P2). Expect **no measurable ATE degradation**.
- Re-acquisition jump: bounded by the accumulated drift plus one GPS sample's
  noise, so ~0.1–2 m, dominated by the GPS noise rather than the drift.
- **The jump on re-entry may be larger than the error during denial.** That
  is the counter-intuitive result to look for, and it is an argument about
  outlier rejection, not about dead reckoning.

**Method.** Scripted traverse through the corridor, all four configs. Plot
position error and the `map → odom` transform against time. Measure the
maximum single-step discontinuity in `map → odom`.

**Falsified if** drift during denial substantially exceeds 0.075 m — which
would mean the odometry error model (E3) is wrong.

**Result:** *(pending)*

---

### E7 — How long until heading converges from a bad initialisation?

**Status:** planned (M4) · **highest-value experiment per P3**

**Question.** Starting with a deliberate yaw error, how far must the robot
translate before heading converges, and does it converge at all while
stationary?

**Why it matters.** Per P3, heading is bias-limited, and gyro bias is only
observable through GPS course-over-ground, which requires translation. This
is the observability discussion CLAUDE.md asks for, made into a measurement
instead of an assertion.

**Prediction.**

- **Stationary: no convergence.** Yaw error stays at its initial value (or
  worsens with bias). GPS position alone cannot determine which way a
  stationary robot points.
- **On translation: convergence**, with a time constant set by how quickly
  course-over-ground becomes precise relative to GPS noise — i.e. the robot
  must travel far enough that its displacement is large compared to 2.1 m.
  Expect a distinct improvement once displacement exceeds roughly 3–5× the GPS
  σ, so on the order of **6–10 m**.
- Convergence should be **faster at higher speed**, since displacement per
  unit time is what makes heading observable. This is a sharp, testable
  prediction.

**Method.** Initialise the global EKF with yaw errors of 10°, 45°, 90°. Hold
stationary 60 s (measure: does it converge? predicted no). Then drive straight
at 0.25, 0.5 and 1.0 m/s. Record yaw error against distance travelled.

**Falsified if** yaw converges while stationary — which would mean something
other than GPS course is supplying heading, and that something needs
identifying.

**Result:** *(pending)*

---

### E8 — The headline: does fusion reduce trajectory error?

**Status:** planned (M6) · depends on E1–E3 for defensible covariances

**Question.** ATE and RPE for all four configurations over the full course.

**Prediction — including the uncomfortable part.**

| Config | Predicted ATE | Reasoning |
|---|---|---|
| `raw` | grows with distance, ~1.25% | radius scale error dominates |
| `ekf` | **possibly no better than `raw`** on good ground | the IMU adds no absolute reference; it improves *heading*, but heading is bias-limited (P3), so it may make things *worse* over long runs |
| `ekf-gps` | bounded, ~GPS σ / √(averaging) | the only config with an absolute reference |
| `ekf-gps-deg` | between the two | depends on degradation severity |

**The honest prediction is that `ekf` may not beat `raw` on good ground**, and
might lose to it. That is worth stating in advance, because the tempting
narrative is "fusion always helps" and the arithmetic doesn't support it here.
If that's what the data shows, it is a *better* result than a clean win: it
demonstrates that fusion helps where a sensor's model fails (slip, E5) and
where absolute reference is needed (drift, E8), not everywhere and not for
free.

**Falsified if** `ekf-gps` fails to bound error growth — which would indicate
a tuning or TF problem, not a fusion problem.

**Result:** *(pending)*

---

### E9 — IMU bias ramp

**Status:** planned (M6)

**Question.** Under an injected, growing gyro bias, does the filter track and
compensate it, and at what rate does it fail?

**Why it matters.** The sim currently has **no in-run bias** (`dynamic_bias_stddev`
= 0), so the filter is never asked to track a drifting bias — the easy case.
Real hardware always has one. This experiment injects the missing difficulty.

**Prediction.** With GPS, bias is observable while translating (E7), so the
filter should track a slow ramp and fail once the ramp outpaces the rate at
which course-over-ground constrains heading. Without GPS, it should fail
immediately and unboundedly.

**Method.** Republishing node that adds a ramp of configurable slope to
`/imu`, mirroring `gps_denial_node.py`'s pattern (subscribe raw, republish
modified — do not edit the sensor). Sweep the slope. Record where tracking
breaks.

**Result:** *(pending)*

---

## What to do next, in order

### 1. ~~Run E1, E2, E3, E4 (M3.5)~~ — done

All four complete; results above and full detail in the log's M3.5 entry.
The covariance table M4 consumes is in the log.

### 2. Resolve P1 — the slip experiment cannot currently run

Decide between lowering the patch μ, raising the acceleration limit, adding a
spin-in-place to the trajectory, or some combination. Record the decision and
the rejected alternatives in the engineering log. **This blocks E5, which is
the experiment the project's premise rests on.**

### 3. Decide on P2 — corridor length

Either extend the GPS-denied corridor to ≥ 15 m, or move the low-friction
patch inside it, or deliberately keep it as-is and report the null result with
the crossover arithmetic. All three are defensible; silently keeping it and
being surprised is not.

### 4. Build the scripted trajectory driver

**This blocks every comparative experiment.** Four configurations driven by
hand compare the driving, not the filters. What's needed is a node or bag that
issues a fixed, repeatable `cmd_vel` sequence — traverse the patch, spin, cross
the corridor, return. Small piece of work, unblocks E5, E6, E8, E9.

### 5. Then M4 (dual EKF, using M3.5's measured covariances), then E7, then M6's E5/E6/E8/E9

---

## What is not yet decided

- **Where results live.** Proposal: numeric results and plots land in this
  file's Result rows; the README's results table pulls the headline ATE/RPE
  numbers only; plots commit to `docs/plots/`. Raw bags are **not** committed
   — they are large and regenerable; their configuration is what's committed.
- **Replicate count.** ≥ 5 is asserted above; the honest number depends on the
  observed run-to-run variance, which E8's first few runs will reveal.
- **Whether `ekf` (no GPS) losing to `raw`** should change the filter design or
  be reported as a finding. Decide *after* measuring, and record the reasoning
  either way.
