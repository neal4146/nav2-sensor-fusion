# fusion_bot — IMU + wheel odometry + GPS fusion for Nav2

A ROS 2 Jazzy / Gazebo Harmonic study of multi-sensor state estimation on a
differential-drive UGV: `robot_localization` dual-EKF in 3D mode, fed by an
IMU, wheel encoders and a simulated GPS, feeding Nav2.

> **Thesis of this repo:** every covariance is derived from a physical
> parameter, and I measured whether the fusion actually helped.

That constraint is what the project is *for*. Getting a robot to navigate is
not hard; getting it to navigate with a filter whose every tuning parameter
you can defend, and with a number attached to how much the fusion improved
things, is the interesting part.

**Status: in progress.** Milestones M1–M3.5 complete; M4 (dual EKF) next.
Every sensor covariance below is now measured or derived, not assumed — see
[Simulator findings](#simulator-findings). Results tables below are
placeholders until M6. See [`docs/ENGINEERING_LOG.md`](docs/ENGINEERING_LOG.md)
for the full build record.

---

## Table of contents

- [Architecture](#architecture)
- [Repository layout](#repository-layout)
- [Quick start](#quick-start)
- [Design decisions](#design-decisions)
- [Simulator findings](#simulator-findings)
- [Results](#results)
- [Known limitations](#known-limitations)
- [What would change on real hardware](#what-would-change-on-real-hardware)
- [Documentation](#documentation)

---

## Architecture

### Data flow

```
                    Gazebo Harmonic (fusion_world.sdf)
                                 │
   ┌──────────────┬──────────────┼──────────────┬────────────────────┐
   │              │              │              │                    │
 DiffDrive    JointState        IMU          NavSat          OdometryPublisher
   │              │              │              │                    │
wheel/odometry  joint_states    imu       gps/fix_raw    ground_truth/odometry
   │              │              │              │                    │
   └──────────────┴──── ros_gz_bridge (bridge.yaml) ─────────────────┘
                  │              │              │                    │
                  │              │       gps_denial_node             │
                  │              │              │                    │
                  │              │          gps/fix                  │
                  │              │              │                    │
                  ▼              ▼              ▼                    │
        robot_state_publisher    │      navsat_transform_node   [M6 eval only:
                  │              │              │                never fused]
                  │              └──────┬───────┘
                  │                     │
                  │        ┌────────────┴────────────┐
                  │        │                         │
                  │   local EKF                  global EKF
                  │   (IMU + wheel odom)         (+ GPS)
                  │        │                         │
                  │  /odometry/filtered      /odometry/filtered/global
                  │  odom → base_link        map → odom
                  │        │                         │
                  └────────┴────────────┬────────────┘
                                        │
                                      Nav2
```

Everything downstream of the bridge in the lower half is M4/M5 and is not
implemented yet.

### TF tree

```
map  ──(global EKF, M4)──▶  odom  ──(local EKF, M4)──▶  base_footprint
                                                             │
                                                        (base_joint)
                                                             ▼
                                                         base_link
                                                             │
              ┌──────────────┬───────────┬──────────────┬────┴────────┐
              ▼              ▼           ▼              ▼             ▼
       left_wheel_link  right_wheel  caster_link    imu_link      gps_link
```

**Exactly one publisher per edge.** This is enforced by construction, not by
convention: every Gazebo plugin that *could* publish TF has its `<tf_topic>`
omitted, and `bridge.yaml` bridges no TF-carrying topic. All robot TF comes
from `robot_state_publisher`. `ground_truth` and `wheel_odom` are message
`frame_id`s only — nothing publishes a transform for either, deliberately, so
they can never compete with the real chain.

---

## Repository layout

```
src/
  fusion_bot_description/     robot model only — no sim dependencies
    urdf/
      fusion_bot.urdf.xacro     links, joints, physical parameters
      fusion_bot.gazebo.xacro   sensors, plugins, noise models
      inertial_macros.xacro     closed-form inertia tensors
      materials.xacro           rviz colours
    launch/display.launch.py    rviz-only verification, no physics
    rviz/fusion_bot.rviz

  fusion_bot_bringup/         composition — sim + bridge + EKF + Nav2
    worlds/fusion_world.sdf     purpose-built test world
    config/bridge.yaml          explicit gz ↔ ROS topic map
    launch/sim.launch.py        full simulation bringup
    scripts/gps_denial_node.py  covered-corridor GPS dropout

docs/
  ENGINEERING_LOG.md          build record, decisions, findings
  LEARNING_GUIDE.md           study-guide index
  learning/                   per-milestone deep dives
SETUP.md                      environment install + WSL2 build notes
CLAUDE.md                     working agreement for AI assistants
```

The two-package split is deliberate: `fusion_bot_description` depends on
nothing sim-specific, so a real-hardware bringup could reuse it unchanged.

---

## Quick start

Full install instructions, including the WSL2 build-location caveat, are in
[`SETUP.md`](SETUP.md).

```bash
# build (on ext4, not /mnt/c — see SETUP.md)
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

# robot model only, no physics
ros2 launch fusion_bot_description display.launch.py

# full simulation
ros2 launch fusion_bot_bringup sim.launch.py

# headless, for CI or batch evaluation runs
ros2 launch fusion_bot_bringup sim.launch.py headless:=true use_rviz:=false

# drive it (install first: sudo apt install ros-jazzy-teleop-twist-keyboard)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

The robot spawns at the origin and drives in +X through a low-friction patch
at x ≈ 5.5 and a GPS-denied corridor at x ∈ [10, 16].

---

## Design decisions

Each entry states the alternative and why it was rejected. Fuller reasoning,
including the numbers, is in the engineering log.

### 3D EKF rather than 2D

**Chosen:** `robot_localization` in 3D mode, fusing full roll/pitch/yaw.

**Alternative:** 2D mode (`two_d_mode: true`), which pins z, roll and pitch to
zero.

**Why:** 2D mode is correct only on a perfectly flat plane. The moment the
robot pitches — accelerating, crossing the patch edge, hitting any
irregularity — the IMU's accelerometer measures a gravity component along its
body x-axis. A 2D filter has no state to attribute that to, so it appears as
spurious forward acceleration. The cost of 3D mode is a larger state vector
and more covariance to justify, and z/roll/pitch are weakly observable with
this sensor set. Nav2 still plans in SE(2); the 3D estimate is projected down.

### Dual EKF rather than a single EKF

**Chosen:** two EKF instances — a local one (IMU + wheel odom → `odom →
base_link`) and a global one (+ GPS → `map → odom`).

**Alternative:** one EKF fusing everything and publishing `odom → base_link`.

**Why:** REP-105 requires `odom → base_link` to be *continuous* — it may
drift without bound, but it must never jump. Nav2's local controller and the
local costmap depend on that. A GPS correction is by nature a discontinuous
jump. Fusing GPS into the local filter puts jumps where they are forbidden.
The dual-EKF pattern confines discontinuity to `map → odom`, exactly where
REP-105 permits it. Cost: two filters to configure and two sets of
covariances to defend.

### EKF rather than UKF

**Chosen:** EKF.

**Alternative:** UKF (`robot_localization` ships one).

**Why:** the UKF's advantage is on strongly nonlinear measurement or process
models, where linearising about the mean is a poor approximation. Here, the
process model is a near-constant-velocity kinematic model and the
nonlinearity is the SO(3) rotation composition, which is mild at the
attitudes and rates this robot sees. The EKF's Jacobian linearisation is
adequate, it costs ~2n+1 fewer sigma-point propagations per step, and it is
what the field defaults to for ground robots. Worth revisiting if the
observability analysis in M4 shows heading estimates that are poorly
conditioned near initialisation.

### Gazebo Harmonic rather than Classic

Classic is EOL and unpackaged for Jazzy. The practical consequence is that
almost every online tutorial — written against `gazebo_ros` plugins — does
not transfer: plugin names, SDF syntax and topic types are all different, and
every topic must be explicitly bridged rather than appearing automatically.

### Sensors mounted deliberately off-centre

The IMU sits ~0.31 m from `base_link`; the GPS antenna ~0.34 m. Mounting them
at the origin, as tutorials do, makes the lever-arm terms vanish and hides an
effect present on every physical robot.

- **IMU:** during rotation the accelerometer measures the centripetal term
  `ω × (ω × r)` and the tangential term `α × r` in addition to true
  acceleration.
- **GPS:** a *position* sensor, so the error is heading-dependent.
  `navsat_transform_node` rotates the antenna offset into the world frame
  using the current yaw estimate; a yaw error `ψ_err` injects roughly
  `L·sin(ψ_err)` of position error. At L = 0.34 m, a 5° heading error alone
  is ~3 cm — before GPS noise. This is why heading initialisation gets its
  own section in the M4 observability discussion.

### Noise from datasheets, not from tuning

IMU noise is a Bosch BMI088 spec; GPS noise is a u-blox NEO-M8N spec. Gazebo
samples noise per output tick rather than as a continuous process, so
datasheet densities are converted to per-sample sigmas as
`σ_sample = density × √(rate)`:

| Quantity | Source | Declared | Measured (M3.5) |
|---|---|---|---|
| Gyro noise density | BMI088 | 2.4435e-4 rad/s/√Hz | 2.51–2.62e-4 (+2.9% to +7.3%) |
| Gyro σ @ 200 Hz | derived | 3.456e-3 rad/s | — |
| Gyro turn-on bias σ | BMI088 ZRO | 1 °/s → 1.745e-2 rad/s | consistent (all axes < 1.6σ) |
| Accel noise density | BMI088 | 1.4711e-3 m/s²/√Hz | 1.52–1.56e-3 (+3.1% to +5.9%) |
| Accel σ @ 200 Hz | derived | 2.080e-2 m/s² | — |
| Accel turn-on bias σ | BMI088 zero-g | 20 mg → 1.961e-1 m/s² | consistent (all axes < 0.6σ) |
| GPS σ_north | NEO-M8N | 2.1233 m | 2.1211 ± 0.011 m (N=72002) |
| GPS σ_east | DOP × cos(lat) | 1.6478 m | 1.6494 ± 0.0085 m |
| GPS σ_up | DOP argument | 4.2466 m | 4.2434 m |
| GPS velocity | NEO-M8N class | 0.05 m/s horizontal | — |
| Wheel odom quantisation σ_v | encoder derivation | 8.856e-5 m/s | not simulated (no encoder-noise model) |

CEP50 → σ uses the Rayleigh relation `CEP50 = 1.1774 σ`. Vertical σ is set to
2× horizontal because every visible satellite is above the horizon, so
sky-hemisphere geometry gives systematically worse VDOP than HDOP — a
physically-argued estimate, labelled as such rather than dressed up as
measured.

In-run bias (`dynamic_bias_stddev`, `dynamic_bias_correlation_time`) is
deliberately left at **zero** rather than guessed: those parameters describe a
first-order Gauss-Markov process, and choosing a correlation time without
data would be precisely the hand-tuning this project argues against. M3.5's
Allan-deviation run confirmed no bias-instability floor appears through
τ=90s, consistent with that choice — there is currently no in-run bias for
M4's EKF to estimate.

### A world built for failure modes

| x range | feature | tests |
|---|---|---|
| 0 – 4 | open ground | baseline |
| 4 – 7 | low-friction patch, μ = 0.08 | wheel slip — where fusion earns its keep |
| 10 – 16 | covered corridor | GPS dropout and recovery |
| > 16 | open ground | post-zone recovery |

Baseline friction is μ = 0.9 on both the ground and the wheels — set
explicitly rather than left at ODE's silent default of 1.0, so the patch's
contrast is against a real number.

### GPS denial in software, not geometry

gz-sim's NavSat sensor has no line-of-sight or occlusion model, so the roof is
set dressing on its own. `gps_denial_node.py` watches ground truth and, inside
the corridor footprint, republishes the fix with `STATUS_NO_FIX` and
`COVARIANCE_TYPE_UNKNOWN`. It republishes at the sensor rate rather than
dropping messages so the denial window has an unambiguous start and end in a
recorded bag, instead of being indistinguishable from a dropped message.

---

## Simulator findings

Two of these are gz-sim behaviours, established experimentally, that are not
documented upstream. Full experimental detail in the engineering log.

### Fixed-joint lumping silently detaches sensors

`sdformat_urdf` lumps chains of `fixed`-jointed links into one rigid body.
`imu_link` and `gps_link` were being merged into the chassis, so both sensors
ended up on the wrong body with miscomputed lever arms — presenting as a GPS
fix that jumped by tens of degrees while driving straight.
`<preserveFixedJoint>true</preserveFixedJoint>` on the sensor joints fixes it.
Not applied to `base_joint`, because `base_footprint` has no inertial block by
design and SDF requires dynamic links to have mass.

### NavSat horizontal noise is applied in degrees, not metres

gz-sim 8.11.0 applies `<position_sensing><horizontal><stddev>` as a raw
degrees value, skipping the metres-per-degree conversion its own schema
documents. Confirmed by calibration: input 0.001 produced an empirical output
stdev of ~0.00109 deg, a 1:1 ratio.

Compounding it, xacro renders small magnitudes in scientific notation
(`1.9074e-05`) and this SDF parser reads that as `0`. The horizontal stddev
is therefore hardcoded as the plain decimal literal `0.0000190740` — with a
comment giving the conversion for recomputation:

```
degrees_stddev = meters_stddev / 111320
```

This is calibrated on the **latitude** axis specifically (see next finding)
so the constant has no reference-latitude dependency and can't go stale if
the world's reference point ever changes. **Measured (M3.5, N = 72,002 over
2h): σ_north = 2.1211 ± 0.011 m against a 2.1233 m target** — a tight,
confident confirmation superseding the earlier N=100 preliminary check.

### The resulting GPS error is genuinely non-isotropic

A constant error in degrees maps to different distances along north and
east, because a degree of longitude shrinks with `cos(latitude)` while a
degree of latitude does not — and there is no single degrees-value that is
exact on both axes simultaneously. This project's constant is calibrated
exact on the latitude/north axis; the longitude/east axis comes out smaller
by a factor of `cos(latitude)` — theory 1.6478m, **measured 1.6494 ± 0.0085m**
at this world's 39.0997° N reference (N=72,002). Ratio σ_east/σ_north =
0.7777 vs `cos(39.0997°) = 0.7760` theory, 0.21% off.

The correct response was not to fudge the number to hide that asymmetry —
real GPS error is not isotropic either, since it depends on the visible
satellite geometry at the time of the fix, which gz-sim's per-axis model
cannot represent at all. The simulator produced, by accident, a more
realistic error structure than the one requested.

M4 therefore sets `R` for the GPS position update **anisotropically**, using
these measured values directly, and the "why GPS covariance is not isotropic
in practice" discussion has a measured result behind it rather than a
textbook assertion. See the engineering log's "M3 — Post-review corrections"
and "M3.5" entries for the full derivation.

### A coarse physics step silently throttles sensor rate

Bumping the physics engine's `max_step_size` to speed up a long
characterisation run (12.5× real-time achieved) silently capped the IMU's
declared 200Hz `<update_rate>` to 20Hz — a sensor can't update faster than
once per physics step. The per-sample noise magnitude itself was still
correct (checked at the true smallest τ), but the *effective* continuous-time
noise density it represented was inflated by √10×, since fewer, equally-noisy
samples imply a noisier underlying process. Re-run at a step size that
preserves the declared rate before trusting any sensor characterisation.

### gz-sim's DiffDrive has no encoder-noise model

Confirmed two ways: a straight-line validation run showed wheel-odometry
residual scatter at the *micron* level (1.7e-6 m) against a derived
quantisation-noise prediction of 8.9e-5 m/s — six orders of magnitude off —
and `strings` on the plugin binary itself turns up no noise-related symbols
at all. The plugin computes odometry directly from the continuous simulated
joint angle. This doesn't invalidate the encoder-quantisation derivation
(§ above); it means the simulator can't be used to *validate* it, since
there's no simulated noise floor to check it against. The derived,
physically-argued `R_wheel_odom` is used in M4's EKF regardless, because it
describes what real hardware would produce, not what this simulator happens
to inject.

### The IMU lever-arm prediction needed a geometry correction

For a pure yaw spin (rotation about `base_link`'s Z axis only), only the
*horizontal* component of a sensor's offset contributes to the
centripetal/tangential terms — the cross products that produce them kill the
Z-component of the offset entirely for a Z-axis rotation. The IMU's design
offset is 0.309m in 3D but only 0.15m horizontally, so early back-of-envelope
predictions using the full 3D magnitude overstated the expected signal by
roughly 2×. Confirmed against measured spin-test data: fitting the
centripetal response recovers a lever arm of 0.1506m — matching the corrected
0.15m prediction to 0.4%, not the original 0.309m one.

---

## Results

*Placeholder — populated by M6. Questions, predictions and methods are
recorded in advance in [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md); this
section carries only the headline numbers once they exist.*

Absolute Trajectory Error and Relative Pose Error against Gazebo ground truth,
across four configurations:

| Configuration | ATE RMSE (m) | RPE (m/s) | Final drift (m) |
|---|---|---|---|
| Raw wheel odometry | — | — | — |
| EKF, no GPS | — | — | — |
| EKF + GPS | — | — | — |
| EKF + GPS, degraded | — | — | — |

Failure-injection runs, each with a plot of divergence and recovery:

- GPS dropout through the covered corridor
- Wheel slip on the low-friction patch
- IMU bias ramp

---

## Known limitations

- **Uniform-density inertia tensors.** A real hub-motor wheel concentrates
  mass at the rim and motor, so its true `Izz` exceeds the solid-cylinder
  value. Only the physics engine sees these; the EKF does not.
- **Kinematic differential drive.** The DiffDrive plugin commands wheel
  velocity rather than motor torque. No motor electrical dynamics, no
  detailed slip model beyond the contact friction coefficient.
- **Caster modelled as a frictionless sphere** (`mu=0`), rather than a
  steered swivel with real, direction-dependent rolling/skidding resistance
  of its own.
- **Zone bounds duplicated** between `fusion_world.sdf` and `sim.launch.py`;
  they must be kept in sync by hand.
- **No scripted trajectory yet.** Driving is external (teleop). M6 needs a
  repeatable command sequence for runs to be comparable.
- **GPS denial is binary** — full fix or no fix. Real urban-canyon degradation
  is a graduated loss of accuracy and satellite count, not a step function.
- **In-run IMU bias is not simulated** — confirmed by M3.5's Allan-deviation
  run (no bias-instability floor through τ=90s), not just assumed from the
  config. The filter is not currently being asked to track a drifting bias.
- **Wheel odometry has no simulated noise floor.** gz-sim's DiffDrive plugin
  computes odometry directly from the continuous joint angle — confirmed via
  the plugin binary and an empirical residual six orders of magnitude below
  the derived encoder-quantisation prediction. `R_wheel_odom` is used in the
  EKF anyway, since it represents real hardware, not this simulator.
- **DiffDrive's commanded-vs-achieved angular velocity ratio (~1.111×) is
  unexplained.** Repeatable, measured, not yet root-caused. Doesn't block M4
  (which uses measured, not commanded, quantities) but worth resolving before
  M6 needs a precise scripted trajectory.

---

## What would change on real hardware

- Encoder covariance would come from measured tick counts and a measured
  wheel radius under load, not from a nominal spec — tyre deformation alone
  shifts the effective rolling radius by a few percent.
- IMU noise would come from an actual Allan-deviation run on the physical
  chip; datasheet numbers are typical values, not per-unit guarantees.
- In-run bias would have to be modelled and estimated; it is the dominant
  error source over minute-scale integration and is currently absent.
- Time synchronisation becomes a real problem. Sim gives a single `/clock`;
  hardware gives sensors on separate clocks with unknown latency, which shows
  up as a correlated pose error at speed.
- GPS would need real multipath and fix-quality handling, not a binary
  denial zone, and the covariance would come from the receiver's own reported
  covariance and DOP rather than from a datasheet CEP figure.
- Magnetometer or dual-antenna GPS would probably be needed for absolute
  heading, since yaw is unobservable from GPS position alone until the robot
  translates.

---

## Documentation

| File | Purpose |
|---|---|
| [`README.md`](README.md) | this file — the engineering report |
| [`SETUP.md`](SETUP.md) | environment install, WSL2 build caveats |
| [`docs/ENGINEERING_LOG.md`](docs/ENGINEERING_LOG.md) | dated build record: decisions, experiments, findings |
| [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) | experiment register: questions, predictions, methods, results |
| [`docs/LEARNING_GUIDE.md`](docs/LEARNING_GUIDE.md) | study-guide index |
| [`docs/learning/`](docs/learning/) | per-milestone deep dives — every file and line explained |
| [`CLAUDE.md`](CLAUDE.md) | working agreement for AI assistants on this repo |

## Milestones

- [x] **M1** — Workspace scaffold + dependency install
- [x] **M2** — Robot URDF/xacro + TF tree
- [x] **M3** — Gazebo sim, sensors, bridge, purpose-built world
- [x] **M3.5** — Sensor characterisation (Allan deviation, encoder propagation)
- [ ] **M4** — Dual EKF + `navsat_transform_node` + observability writeup
- [ ] **M5** — Nav2 bringup + dynamic obstacle avoidance
- [ ] **M6** — Evaluation: ATE/RPE + failure injection
- [ ] **M7** — Final engineering report + CI smoke test

## License

MIT
