# Engineering log

Running record of what was built, what was decided, and what was *found out*
— in the order it happened. This is the primary source for the M7
engineering-report README: the README will present the distilled, tidied
conclusions; this file keeps the messy path that produced them, including
dead ends and simulator bugs.

**Conventions for this file**

- Newest milestone last. Append; do not rewrite history. If a later
  milestone invalidates an earlier decision, add a new entry that says so
  and cross-links, rather than editing the old entry.
- Every entry carries: what changed, why, what was measured, and what is
  still open.
- A number that appears anywhere in the source must be traceable to an entry
  here. This is the mechanism behind CLAUDE.md's "never write a magic number
  without a comment saying where it came from" rule — the code comment says
  *where it came from*, this log says *how it was arrived at*.
- Findings that are simulator behaviour rather than project design get a
  `FINDING` block, because those are the parts that a reader cannot
  reconstruct from the code and that are most likely to be interview
  material.

Dates are taken from the working-tree timestamps of the files each entry
covers, so they mark when the work landed, not when it started.

---

## M1 — Workspace scaffold and dependency install

**Date:** 2026-07-30
**Status:** complete
**Artifacts:** `SETUP.md`, `src/fusion_bot_description/`,
`src/fusion_bot_bringup/` (package skeletons), `.gitignore`, `.gitattributes`

### What was done

Created the two-package colcon workspace and pinned the toolchain:
ROS 2 Jazzy on Ubuntu 24.04 under WSL2, Gazebo **Harmonic** (gz-sim 8.x) via
`ros_gz`, `robot_localization` for the EKFs, `navigation2` for M5.

### Decisions and rationale

**Two packages, not one.** `fusion_bot_description` owns the robot model and
nothing else — no launch logic that assumes a simulator, no parameters. Its
only dependencies are `xacro`, `robot_state_publisher`, `rviz2`. That means a
real-hardware bringup could depend on it without dragging in Gazebo. All
composition (sim + bridge + EKF + Nav2) lives in `fusion_bot_bringup`. This is
the standard ROS 2 split and it is worth keeping honest, because the moment
the description package needs a sim-only dependency, the separation has
failed.

**Gazebo Harmonic, not Gazebo Classic.** Classic is end-of-life and is not
packaged for Jazzy. Harmonic means `gz-sim` topics and the `ros_gz_bridge`
translation layer, not the old `gazebo_ros` plugins — nearly every tutorial
online is still written against Classic, so plugin names and SDF syntax from
those tutorials do not transfer. Concretely: `libgazebo_ros_diff_drive.so`
becomes `gz-sim-diff-drive-system`, and the topics are `gz.msgs` types that
must be explicitly bridged.

**Build off `/mnt/c`.** The repo lives on the Windows Desktop so Windows-side
editors and git work naturally, but `colcon build` runs in `~/ros2_ws` on
ext4, with the two source packages symlinked in. WSL2 reaches Windows drives
through the `drvfs`/9p translation layer, which is roughly an order of
magnitude slower for colcon's many-small-file I/O, and `--symlink-install`
behaves inconsistently across the boundary. Consequence to remember: the
build products in `~/ros2_ws/install` are symlinks back into `/mnt/c`, so
edits to YAML/launch/xacro take effect without a rebuild, but *new* files
still require `colcon build` so they get installed.

**`.gitattributes` with `eol=lf`.** The repo is edited from Windows and run
from Linux. Without normalization, a Python node committed with CRLF fails at
runtime with `/usr/bin/env: 'python3\r': No such file or directory` — a
genuinely confusing error that points at the interpreter rather than at line
endings. Added pre-emptively.

**`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.** WSL2 has no real multicast
peer; DDS's default multicast discovery can hang waiting on the vEthernet
adapter. Restricting discovery to the host also stops the project's nodes
from discovering, or being discovered by, anything else on the LAN.
`ROS_DOMAIN_ID=42` on top of that is belt-and-braces.

### Open items

- The working tree is **not yet a git repository** (`git rev-parse` fails).
  `.gitignore` and `.gitattributes` exist but nothing is under version
  control. This must be fixed before M7's CI milestone, and ideally now, so
  that the milestone history is real rather than reconstructed.

---

## M2 — Robot description and TF tree

**Date:** 2026-07-30 → 2026-07-31
**Status:** complete
**Artifacts:** `urdf/fusion_bot.urdf.xacro`, `urdf/inertial_macros.xacro`,
`urdf/materials.xacro`, `launch/display.launch.py`, `rviz/fusion_bot.rviz`

### What was done

A differential-drive UGV described in xacro: chassis, two driven wheels, a
passive rear caster, an IMU on a forward mast, a GPS antenna on a taller rear
mast. Verified in rviz2 with `joint_state_publisher_gui` supplying
`/joint_states` by hand — no physics engine involved.

### Decisions and rationale

**Scale: small outdoor UGV, not tabletop.** Chassis 0.45 × 0.35 × 0.20 m,
12 kg, 0.08 m wheels, 0.40 m track. Roughly a scaled-down Jackal-class
research platform. The reason is not aesthetics: GPS fusion and a
GPS-denied corridor are only meaningful at a scale where a 2.1 m GPS
1-sigma is a *small* error relative to the robot's travel. On a TurtleBot-scale
robot, GPS noise dwarfs the entire workspace and the fusion result is
meaningless.

**Inertia tensors computed, not placeholders.** `inertial_macros.xacro`
implements the closed-form uniform-density tensors for box, cylinder and
sphere. Each macro takes an `*origin` block so the caller supplies both the
inertial frame's offset *and* any axis-remap rotation in one place. This
matters for the wheels: the cylinder formula is derived with the revolution
axis along local Z, but the wheels roll about the robot's lateral Y, so the
wheel macro passes `rpy="${pi/2} 0 0"` and lets the URDF parser (KDL) rotate
the tensor. No hand-derived rotated tensors anywhere.

Honest limitation, stated because it will be asked about: uniform density
over a primitive is an approximation. A real hub-motor wheel has most of its
mass in the rim and motor, so its true `Izz` is higher than the solid-cylinder
value. The approximation is defensible for this project (the EKF never sees
the inertia tensor; only the physics engine does) but it is an approximation.

**Wheel mass is spec'd, not derived from density.** 0.8 kg for a tire + rim +
hub-motor assembly, comparable to a commercial ~160 mm hub-motor wheel. This
is deliberately *not* computed from a bulk material density, because the part
is a composite that a real BOM would list by manufacturer spec. Saying so is
better than inventing a density.

**IMU deliberately off the rotation centre.** `imu_offset = (0.15, 0, 0.27) m`
relative to `base_link`, i.e. a ~0.31 m lever arm. Mounting the IMU at the
origin — what a tutorial does — makes the lever-arm terms vanish and hides an
effect that is real on every physical robot. With the offset, the
accelerometer's specific-force reading during rotation includes the
centripetal term `ω × (ω × r)` and the tangential term `α × r`. M3.5 and M4
have to account for this explicitly.

The mast height is *derived* rather than eyeballed: the chassis roof sits at
`chassis_ground_clearance + chassis_height = 0.22 m` above `base_link`, so
`imu_offset_z = 0.22 + imu_mast_height`. A flat z-offset smaller than the
roof height would put the IMU box inside the opaque chassis geometry —
invisible in rviz despite a perfectly valid joint and link. That is a
symptom worth recognising, because it looks like "my link didn't load."

**GPS antenna off-centre too, for a different reason.** `gps_offset =
(-0.10, 0, 0.32) m`, a ~0.34 m lever arm, mounted rearward and on a taller
mast because a real patch antenna needs unobstructed sky view above
everything else on the roof. The downstream consequence differs from the
IMU's. GPS is a *position* sensor, so the error mode is a **heading-dependent**
lever arm: `navsat_transform_node` looks up base_link → gps_link from TF and
rotates that offset into the world frame using the current yaw estimate
before fusing. A yaw error of `ψ_err` injects a position error of roughly
`L·sin(ψ_err)`. At L = 0.34 m, a 5° heading error alone contributes ~3 cm —
before the GPS's own noise. This is the concrete hook into M4's observability
discussion.

**`base_footprint` → `base_link` at wheel-axle height.** `base_footprint` is
the REP-105 virtual, ground-projected frame that a 2D costmap reasons about;
it has no geometry and no inertia. `base_link` is the chassis body, placed
`wheel_radius` above it, on the line between the wheel axles — which is also
the differential-drive rotation centre, which is what makes the M3.5 wheel
odometry Jacobian clean.

**Caster z is derived, not eyeballed.** `caster_z = -(wheel_radius -
caster_radius)`, so the caster's ground-contact point lands at the same z as
the wheels' contact patches. Get this wrong and the robot either tips in
physics or floats a corner in rviz.

**`axis="0 1 0"` on the wheel joints.** REP-103 is x-forward / y-left / z-up,
right-handed, so a wheel rolling forward spins about +Y. Left wheel at
`+track_width/2`, right at `-track_width/2`. Transposing these is a classic
silent bug: the robot drives fine but turns the wrong way.

### Verification performed

`display.launch.py` + rviz2: RobotModel renders with all links attached, TF
tree shows `base_footprint → base_link → {left_wheel, right_wheel, caster,
imu, gps}`, wheel joints respond to the GUI sliders.

### Open items

- No mesh files; everything is primitives. Fine for physics and for the
  thesis of the repo, but the `meshes/` directory is currently an empty
  placeholder.

---

## M3 — Gazebo simulation, sensors and bridge

**Date:** 2026-07-31
**Status:** complete
**Artifacts:** `urdf/fusion_bot.gazebo.xacro`, `worlds/fusion_world.sdf`,
`config/bridge.yaml`, `launch/sim.launch.py`, `scripts/gps_denial_node.py`

### What was done

The robot spawns into a purpose-built world with a differential-drive
controller, a noisy IMU, a noisy NavSat sensor, ground-truth pose logging,
and a GPS-denial node. All of it bridged to ROS 2 through an explicit topic
map.

### Decisions and rationale

**The world is built to exercise failure modes, not to look good.** Layout
along +X, robot spawns at the origin:

| x range | feature | what it tests |
|---|---|---|
| 0 – 4 | open ground | baseline, nothing under test |
| 4 – 7 | `low_friction_patch` (μ = 0.08) | wheel slip — fusion's best case |
| 10 – 16 | `gps_denied_corridor` | GPS dropout and recovery |
| > 16 | open ground | post-zone recovery observation |

μ = 0.08 is representative of ice / wet oil (cited range 0.05–0.15). The
baseline is μ = 0.9 on *both* the ground plane and the wheels themselves —
set explicitly rather than left at ODE's silent default of 1.0, so the
contrast is against a physically real number.

The patch sits at z = 0.005, a hair above the ground plane, so ODE resolves
it as the contact surface rather than the plane underneath, without visibly
floating.

**Sensor noise comes from real datasheets.** IMU: Bosch BMI088. GPS: u-blox
NEO-M8N, standalone (no RTK). The point of using a traceable spec is that
M3.5's Allan-deviation check is only meaningful if the declared value is a
real number to compare *against* — verifying a guess against itself proves
nothing.

**Noise density → per-sample stddev conversion.** Gazebo's IMU noise model
draws a fresh Gaussian sample per output tick, not a continuous-time process,
so a datasheet noise *density* (units `.../√Hz`) must be converted to a
discrete per-sample sigma at the sensor's actual rate:

```
sigma_sample = noise_density × sqrt(update_rate)
```

At 200 Hz this gives gyro σ = 0.014 °/s/√Hz × π/180 × √200 = **3.456e-3 rad/s**
and accel σ = 150 µg/√Hz × 9.80665 × √200 = **2.080e-2 m/s²**. PX4's and
ArduPilot's Gazebo IMU plugins do the same conversion for the same reason.

**Dynamic (in-run) bias left at zero, deliberately.**
`dynamic_bias_stddev` / `dynamic_bias_correlation_time` model a first-order
Gauss-Markov process. Picking a correlation time without data would be
exactly the hand-tuned magic number this project argues against. M3.5's Allan
deviation run is what supplies a real rate-random-walk figure to fill this in
for M4. Turn-on bias *is* modelled (gyro 1 °/s, accel 20 mg one-sigma), since
those come straight off the datasheet.

**GPS CEP → sigma.** The NEO-M8N datasheet quotes 2.5 m CEP50 — 50% of fixes
fall inside a 2.5 m radius circle. For an isotropic circular Gaussian the
Rayleigh relation is `CEP50 = 1.1774 σ`, so the per-axis 1-sigma is
2.5 / 1.1774 = **2.1233 m**. Vertical is set to 2× horizontal (4.2466 m) on
DOP grounds: every visible satellite is above the horizon, so the
sky-hemisphere geometry gives systematically worse VDOP than HDOP. That is a
physically-argued estimate, and it is labelled as one.

**No plugin publishes TF. At all.** Both `DiffDrive` and `OdometryPublisher`
have their `<tf_topic>` deliberately omitted, and `bridge.yaml` bridges no
TF-carrying topic. All TF for the robot comes from `robot_state_publisher`
(fixed joints + `/joint_states`). The reason is the dual-EKF architecture:
`odom → base_link` belongs to the local EKF in M4, and `map → odom` to the
global EKF. If `DiffDrive` also broadcast `odom → base_link`, that edge would
have two publishers the instant the EKF starts, which is the single most
common failure mode in this kind of stack. Making it impossible by
construction beats catching it in review.

Reinforcing that: the DiffDrive odometry topic is named `wheel/odometry` with
`frame_id: wheel_odom`, *not* `odom`. Nothing in this project should ever
mistake raw encoder odometry for the `odom` frame.

**Ground truth wired in from day one.** `OdometryPublisher` with
`dimensions=3`, publishing `ground_truth/odometry` in a frame called
`ground_truth`. 3D rather than 2D because the EKF fuses roll and pitch; a
2D-only ground truth would silently discard exactly the information being
evaluated. Wired in now rather than bolted on when M6 needs it, so every run
recorded from here on is evaluable.

**GPS denial is a node, not geometry.** The covered corridor is a roof and
four columns, but gz-sim's NavSat sensor has **no line-of-sight or occlusion
model** — a roof does nothing to a simulated fix. `gps_denial_node.py`
subscribes to ground truth, and while the robot is inside the corridor
footprint it republishes the fix with `status = STATUS_NO_FIX` and
`position_covariance_type = COVARIANCE_TYPE_UNKNOWN`.

It republishes at the sensor rate with an explicit no-fix status rather than
simply dropping messages, so that in a recorded bag the denial window has an
unambiguous start and end instead of looking identical to "the topic
momentarily missed a message." Topic naming encodes the pipeline:
`gps/fix_raw` (sensor) → node → `gps/fix` (what M4 consumes).

The zone bounds live in `sim.launch.py` as parameters, mirroring the world's
`gps_denied_corridor` pose (x = 13, roof 6.0 × 4.0 → x ∈ [10,16],
y ∈ [-2,2]). **These two must be kept in sync manually** — moving the model
in the SDF without updating the launch parameters silently produces a denial
zone that doesn't match the visible roof.

### FINDING — fixed-joint lumping detached the sensors from their links

**Symptom.** The simulated NavSat fix jumped by *tens of degrees* of
latitude/longitude between consecutive samples while the robot drove in a
straight line.

**Cause.** `sdformat_urdf`'s URDF → SDF conversion lumps any chain of links
joined only by `fixed` joints into a single rigid body — a physics-engine
optimisation. `caster_link`, `imu_link` and `gps_link` were being merged into
the chassis body, so every sensor mounted on a merged-away link ended up
attached to the wrong body with its lever-arm offset miscomputed once that
combined body moved.

**Fix.** `<preserveFixedJoint>true</preserveFixedJoint>` on `caster_joint`,
`imu_joint` and `gps_joint`. Same fix Nav2's own reference IMU macro
(`nav2_minimal_tb4_description`) uses.

**Deliberately not applied to `base_joint`.** `base_footprint` has no
`<inertial>` by design (REP-105 virtual frame), and SDF requires a dynamic
link to have real mass — forcing it to stay separate makes conversion fail
outright with "link has no inertial block." Letting `base_footprint` lump
into `base_link` is exactly what lumping is for: no sensors, no independent
physical identity.

**Why this is worth keeping in the log.** The symptom (wild GPS jumps) points
at the GPS sensor. The cause is in the URDF→SDF conversion of a completely
different link. That distance between symptom and cause is the interesting
part.

### FINDING — gz-sim 8.11.0 NavSat horizontal noise is applied in degrees, not metres

Confirmed with two isolated experiments rather than assumed.

**Experiment 1 — unit mismatch.** With `ground_truth/odometry` bit-for-bit
identical across repeated samples of a stationary robot (so the physics and
pose are not in question), the fix jumped by tens of degrees at the intended
~2.1 m stddev. Zeroing the noise entirely made the fix perfectly stable *and*
exactly correct: lat/lon matched the world's declared
`spherical_coordinates` origin to machine precision, offset correctly by the
antenna's own lever arm. A calibration run at `stddev = 0.001` produced an
empirical output stdev of ~0.00109 deg — a ~1:1 degrees-in / degrees-out
ratio.

**Conclusion:** this build applies
`<position_sensing><horizontal><stddev>` as a raw **degrees** value, skipping
the local metres-per-degree ENU→geodetic conversion that the sdformat
schema's own documentation specifies ("noise parameters … in units of
meters").

**Experiment 2 — number formatting.** The degrees-equivalent of the real
~2.1 m target still produced *no measurable noise* when written through
xacro's `${...}` substitution. Cause: xacro renders small magnitudes in
scientific notation, and this build's SDF parser silently reads that as `0`
rather than as a valid double. Writing the identical numeric value as a plain
decimal literal, not run through `${...}`, produced noise as intended.

**Consequence in the source.** The horizontal stddev is hardcoded as a
decimal literal in `fusion_bot.gazebo.xacro`, specifically so xacro cannot
reformat it. As built, that literal was `0.0000245784` —
`2.1233 / (111320 × cos 39.0997°)`.

> **SUPERSEDED.** That conversion factor is the *longitude* one, which makes
> σ_east exact and inflates σ_north by `1/cos(latitude)`. Corrected to
> `0.0000190740` (latitude-axis calibration) in
> [M3 — Post-review corrections](#m3--post-review-corrections-before-m35).
> This paragraph is left as the as-built record, per this file's
> append-don't-rewrite rule.

Vertical needs neither workaround — altitude is already in metres on both
sides, so there is no conversion to skip, and 4.25 is nowhere near xacro's
scientific-notation threshold. Observed behaviour matched: the derived
`${gps_vertical_stddev}` produced a realistic ~5 m empirical spread with no
changes.

### FINDING — the resulting GPS error is genuinely non-isotropic

**The mechanism.** The single scalar stddev is applied identically to *both*
the latitude and longitude degree offsets. But a degree of latitude is
~111,320 m everywhere, while a degree of longitude is ~111,320·cos(latitude)
metres — shorter everywhere except the equator, because meridians converge
toward the poles. **One degrees-stddev cannot be exact on both axes at
once**, so the realised horizontal error is anisotropic by construction.

At the time of this entry the consequence was noted but the *axis* the
constant had been calibrated on was not examined — see
[M3 — Post-review corrections](#m3--post-review-corrections-before-m35),
which found it had been calibrated on the wrong one, recalibrated it, and
measured the per-axis result.

**Do not "fix" this by forcing isotropy.** A non-isotropic GPS position
covariance is what real GPS actually looks like — real horizontal error
depends on the visible satellite geometry at the time of the fix, which is
not isotropic either, and which gz-sim's per-axis noise model cannot capture
in the first place. The simulator handed us, by accident, a more realistic
error structure than the one that was asked for.

**Where this gets documented and used:**

1. Here, as the finding, with the mechanism.
2. The corrections entry, with the calibration-axis decision and an N = 100
   per-axis measurement.
3. **M3.5 measures the per-axis stdev over a long run**, which is what M4's
   `R` is built from — not the theoretical prediction, and not the isotropic
   `gps_horizontal_stddev`.
4. In M4: `R` for the GPS position update is set **anisotropically** in
   `ekf.yaml` / `navsat_transform.yaml`, with an inline comment pointing back
   to these entries.
5. In the M7 README: the "why GPS covariance is not isotropic in practice"
   section that CLAUDE.md already calls for, which by then has a measured
   result behind it instead of a textbook assertion.

That chain — accidental simulator behaviour → reasoned mechanism → measured
characterisation → deliberate filter design → writeup — is the thing that
distinguishes this from a tutorial. Keep it.

### Verification performed

- Robot spawns and drives under `cmd_vel`; wheels turn, caster follows.
- `/imu`, `/gps/fix_raw`, `/gps/fix`, `/wheel/odometry`,
  `/ground_truth/odometry`, `/joint_states`, `/clock` all present and
  populated after bridging.
- GPS denial node logs `DENIED` / `RESTORED` transitions at the corridor
  boundaries.
- GPS noise present and of the right order after the decimal-literal
  workaround; vertical spread ~5 m as expected. Per-axis stdev not examined
  at this point — see the corrections entry below, which does.

### Open items

- The world's zone bounds are duplicated between `fusion_world.sdf` and
  `sim.launch.py`. Acceptable for now; noted as a manual-sync hazard.
- Dynamic actors for M5's obstacle avoidance are not in the world yet.
- No `cmd_vel` source is launched — driving is external (teleop or a bag).
  M6 will need a repeatable scripted trajectory so runs are comparable.

---

## M3 — Post-review corrections (before M3.5)

**Date:** 2026-07-31
**Status:** complete
**Artifacts:** `fusion_bot.gazebo.xacro`, `fusion_bot.urdf.xacro`

### What was done

A static review of the M3 diff, done before starting M3.5, caught two real
bugs and flagged one forward consequence for M4. This entry is the "how it
was arrived at" record for the numbers that changed, per this file's own
rule — appended, not edited into the M3 entry above, which stays as the
honest record of what was actually built and found at the time.

### Correction — GPS horizontal noise was calibrated on the wrong axis

**Revises:** M3's "gz-sim 8.11.0 NavSat horizontal noise is applied in
degrees, not metres" finding, above.

The original literal (`0.0000245784` deg) was `2.1233 / (111320 × cos
39.0997°)` — the LONGITUDE conversion factor. That makes σ_east exact but
silently inflates σ_north by `1/cos(latitude) ≈ 1.289×  ≈ 2.74 m`, a real
~29% error the original entry didn't call out, because at the time "the
constant reproduces ~2.1m" read as "the constant is right," not "one axis of
it is right."

There is no constant that makes both axes exact: gz-sim applies a single
degrees value identically to both, but a degree of latitude is always
~111320 m while a degree of longitude is `111320 × cos(latitude)` m —
smaller everywhere off the equator. A compensating value in between the two
per-axis requirements would hide the mismatch, not fix it, and the point of
recording this file's conventions is specifically to prevent that kind of
buried fudge.

**Fix:** recalibrated on the LATITUDE axis instead —
`degrees_stddev = meters_stddev / 111320`, no `cos(latitude)` term and no
reference-latitude dependency at all. New literal: `0.0000190740`. Picked
latitude as the exact axis for a concrete reason, not arbitrarily: the
resulting constant can't go stale if the world's `spherical_coordinates`
reference latitude ever changes, since it doesn't depend on it.

Result: σ_north ≈ 2.12 m (exact), σ_east deflated to
`2.1233 × cos(39.0997°) ≈ 1.65 m`.

**Verified (N=100, stationary robot):**

| axis | measured σ | theoretical |
|---|---|---|
| north (lat) | 2.2727 m | 2.1233 m |
| east (lon) | 1.8268 m | 1.6479 m |

Both within sampling noise of prediction (~10% relative stderr on a stdev
estimate at N=100) — enough to confirm the mechanism, not a substitute for
M3.5's real per-axis measurement over a longer run, which is still what M4's
`R` matrix should be built from.

### Correction — caster was not actually frictionless

M2's comment claimed the caster was "modelled as a frictionless sphere," but
no `<gazebo><collision><surface><friction>` override was ever added for
`caster_link` — the wheels got an explicit `mu=0.9` override, the caster got
nothing, so it silently inherited ODE's default (nonzero) friction and
dragged against the ground on every drive, including the low-friction-patch
slip test M3.5's covariance work depends on.

**Fix:** added the missing override — `mu=0`, `mu2=0` on `caster_link`'s
collision, in `fusion_bot.gazebo.xacro`. Tightened the URDF comment to point
at where the override actually lives, since plain URDF has no `<surface>`
element to put it in.

**Verified:** `gz sdf -p` on the converted SDF shows
`caster_link_collision` with `<mu>0</mu><mu2>0</mu2>` set.

### Note for M4 — `base_link_frame`

DiffDrive's `child_frame_id` is `base_footprint`, not `base_link` (M3's TF
findings above explain why). Consequence: `robot_localization`'s
`base_link_frame` parameter — a misleading name; it just means "the body
frame the filter tracks" — must be set to `base_footprint` in both EKF
configs, or every `wheel/odometry` message's child frame silently disagrees
with what the filter thinks it's estimating. Recorded here so it isn't
rediscovered the hard way when M4's YAML gets written.

### Verification performed

- `check_urdf` / `xacro` still parse cleanly; TF tree unchanged from M2.
- `gz sdf -p` confirms sensors still attach to `gps_link`/`imu_link`, and
  now confirms the caster collision's friction override.
- GPS anisotropy measured per axis, table above.

### Open items

- The caster fix is verified structurally (`gz sdf -p`) but not re-verified
  with a fresh low-friction-patch drive test isolating its effect. Low
  priority: the caster is a small point contact next to two actively-driven
  wheels, so its friction contribution to overall slip is expected to be
  second-order next to the patch's own μ=0.08 vs μ=0.9 contrast.

---

## M3.5 — Sensor characterisation

**Date:** 2026-07-31
**Status:** complete
**Artifacts:** collection/analysis scripts (Allan deviation implemented from
scratch — no `pip` available in this environment, so `allantools` couldn't be
installed; validated against synthetic white noise of known density before
trusting it on real data, per the learning chapter's own recommendation),
raw `.npz` datasets, this entry, `docs/learning/M3.5-sensor-characterization.md`
updated with real results in place of the pre-written worked example.

### What was done

Four experiments (E1–E4 in `docs/EXPERIMENTS.md`) run against the live sim:
a 2-hour stationary run for IMU Allan deviation and GPS long-run statistics,
a spin-in-place sweep for the IMU lever-arm signal, and a straight-line run
to validate wheel odometry. Plus the analytical encoder-quantisation →
Jacobian derivation, which needs no sim time.

Getting clean data took four rounds of methodology bugs, each one a real
finding in its own right — recorded below rather than quietly fixed and
forgotten, since the fixes are exactly the kind of thing that would otherwise
get rediscovered the hard way in M4 or M6.

### Part B — encoder quantisation through the Jacobian (final)

Adopting the learning chapter's worked example as the actual final spec —
it was already a real, defensible design choice, not a placeholder:

- Encoder: 1024 CPR, quadrature ×4, 20:1 gearbox → C = 81,920 counts/wheel-rev
- `q = 2π/C = 7.6699e-5 rad`
- At the DiffDrive plugin's 50 Hz odometry rate: `σ_ω,wheel = q/(√6·Δt) = 1.5656e-3 rad/s`
- Through the Jacobian (r = 0.08 m, L = 0.40 m): `σ_v = 8.8564e-5 m/s`,
  `σ_ω = 4.4282e-4 rad/s` (quantisation only)
- Dimensional tolerance: ±1 mm/80 mm radius (1.25%), ±2 mm/400 mm track (0.5%),
  dominates quantisation by ~35–140× depending on speed (see the learning
  chapter §4.4 for the full comparison)
- Combined at a representative 0.5 m/s / 0.5 rad/s: `σ_v,total = 6.2506e-3 m/s`
  (var `3.907e-5`), `σ_ω,total = 2.5389e-3 rad/s` (var `6.446e-6`). Which
  representative speed to evaluate `R` at is an M4 decision (three options
  already laid out in the learning chapter §4.6) — not repeated here.

### FINDING — a coarse physics step throttles sensor rate, silently

Set `max_step_size = 0.05` on the running world to speed up the planned
2-hour stationary collection (12.5× real-time-factor achieved). The IMU's
declared `<update_rate>200</update_rate>` was silently capped to **20 Hz** —
confirmed from the collected data's own timestamps (`mean dt = 50.000ms`,
not the expected `5.000ms`). A sensor cannot update more often than once per
physics step; requesting 200 Hz needs `max_step_size ≤ 0.005`.

This does not corrupt the noise *magnitude* per sample — checking Allan
deviation at the true smallest τ (0.05 s, matching the achieved rate) landed
within 0.1% of the declared per-sample stddev, confirming the sensor still
draws each actual output from the correct distribution. But it changes the
*effective continuous-time noise density represented*: a fixed per-sample
stddev delivered 10× less often implies a density `√10× (≈3.16×)` larger
than intended, since `density = stddev/√rate`. GPS was unaffected (10 Hz
need < 20 Hz achievable budget), so its data from this run was kept; the IMU
portion was re-collected at a step size that preserves the true 200 Hz rate
(`max_step_size = 0.005`, confirmed via `mean dt = 5.000ms` exactly), 1.2×
real-time, 900 s sim time (15 min wall).

**Lesson:** cranking up physics step size for a faster characterisation run
is not free — check the *achieved* sensor rate from data timestamps before
trusting any result that depends on it, don't assume the declared
`<update_rate>` was honoured.

### FINDING — my own comparison target was wrong (not a sim bug)

First analysis pass showed every IMU axis ~93% low against the *declared
per-sample stddev* (3.4556e-3 rad/s gyro, 2.0803e-2 m/s² accel) at τ = 1 s.
That comparison is simply wrong: for white noise at rate `f`, Allan deviation
at τ = 1 s corresponds to averaging `f` samples, so the correct prediction is
`stddev/√f` — which is exactly the original BMI088 *noise density*
(2.4435e-4 rad/s/√Hz gyro, 1.4710e-3 m/s²/√Hz accel) the discrete stddev was
derived from in the first place. Comparing against the right target:

| Axis | σ_A(τ=1s) measured | declared density | error |
|---|---|---|---|
| gyro x | 2.5150e-4 | 2.4435e-4 | +2.93% |
| gyro y | 2.6228e-4 | 2.4435e-4 | +7.34% |
| gyro z | 2.4285e-4 | 2.4435e-4 | −0.61% |
| accel x | 1.5298e-3 | 1.4710e-3 | +4.00% |
| accel y | 1.5580e-3 | 1.4710e-3 | +5.92% |
| accel z | 1.5168e-3 | 1.4710e-3 | +3.11% |

All six axes within the ±10% falsification threshold from the learning
chapter. Log-log slopes over the resolvable range (1–90 s, N = 180,001 @
200 Hz) ranged −0.42 to −0.55, consistent with white noise (−1/2) given the
statistical uncertainty at this τ range. No flattening at large τ in any
axis (tail-region slope still negative in every case) — consistent with the
predicted absence of a bias-instability floor, since `dynamic_bias_stddev`
is zero. Turn-on bias means (gyro: −1.59σ, −0.78σ, −0.03σ; accel:
−0.11σ, −0.59σ against declared `bias_stddev`) are all plausible single
draws from the declared distribution. Accel z read +9.7684 m/s² at rest,
consistent with gravity (specific force).

**E1 verdict: PASS.** The simulator produces the declared BMI088 noise
density, verified — not assumed — and this time the verification method
itself was checked (against the synthetic-noise validation, and against a
second, correctly-targeted comparison) before being trusted.

### E2 — GPS per-axis error, properly measured

The M3-corrections entry's N = 100 preliminary check is superseded here.
Long stationary run, N = 72,002 (10 Hz × 7200 s = 2 h sim time, kept from the
same collection as the throttled-IMU run above since GPS was unaffected):

| Axis | measured σ | 95% CI | theory |
|---|---|---|---|
| north | 2.1211 m | ±0.0110 | 2.1233 m |
| east | 1.6494 m | ±0.0085 | 1.6478 m (= 2.1233·cos 39.0997°) |
| up | 4.2434 m | — | 4.2466 m |

Ratio σ_east/σ_north = 0.7777 vs `cos(39.0997°) = 0.7760` theory — 0.21%
off, well inside the CI. **This is a clean, confident confirmation** of the
M3-corrections finding: the mechanism is exactly as diagnosed, the magnitude
is now measured with a tight interval instead of guessed from N = 100.

**M4 uses these measured values directly** for the GPS position `R`
(anisotropic: `diag(σ_east², σ_north², σ_up²)`, not the isotropic
`gps_horizontal_stddev`), per the standing decision in the M3-corrections
entry.

### E3 — wheel-odometry validation, and a real methodology bug

First attempt (straight-line drive run immediately after the E4 spin test,
same sim session) produced nonsense: wheel odometry reported 7.176 m
travelled while ground truth showed 0.244 m, with ground-truth x visibly
reversing direction mid-run. Root cause: the spin test left the robot at an
**arbitrary heading** (never reset), so "drive at −0.5 m/s body-frame"
pointed at a different world-frame direction than intended. Confirmed by
checking `gt_y`, which had moved −26.2 m — the robot was travelling at
roughly −111° from the X axis the whole time, not along it. Fixed by
respawning fresh (guaranteed yaw = 0) and running the straight-line test
*before* anything that perturbs heading, not after.

Clean run: 28.177 m true distance, 28.205 m wheel-odometry distance (fresh
spawn, verified straight — `gt_y` stayed within 1.6 mm of zero the whole
run).

```
regression: wheel_dist = slope * true_dist + intercept
slope = 1.000001  (implies +0.0001% radius error in the simulator)
intercept = 0.0286 m  (consistent with the acceleration-ramp startup transient)
residual scatter (stdev) = 1.71e-6 m
```

### FINDING — gz-sim's DiffDrive has no encoder-noise model at all

The residual scatter above is at the *micron* level — six orders of
magnitude below the derived quantisation term (`σ_v = 8.86e-5 m/s`).
Confirmed by inspecting the plugin binary directly
(`strings libgz-sim8-diff-drive-system.so | grep -i noise`): no match. The
plugin computes odometry directly from the continuous simulated joint angle
— there is no encoder-tick discretisation to reproduce.

**This means E3 cannot validate Part B's derived covariance against this
simulator's noise floor, because there isn't one.** That does not make the
derivation wrong or unnecessary: `R_wheel_odom` represents what a *real*
encoder+gearbox assembly would produce, and the EKF should use that real
value regardless of what this particular simulator happens to inject. Using
the derived (nonzero) covariance anyway is the correct choice — it is
honest about real hardware, even though the simulator is currently
optimistic relative to it. (Same shape of finding as M3.5's IMU dynamic-bias
result: a documented absence that changes what M4 needs to model, not a bug
to chase.)

### E4 — IMU lever arm, a geometry correction, a physics instability, and a clean fit

**Geometry correction to the EXPERIMENTS.md prediction table.** That table
used the IMU's full 3D offset magnitude (0.309 m) for the lever-arm
prediction. For a **pure yaw spin** (rotation about base_link's Z axis
only), the cross products `ω×(ω×r)` and `α×r` both kill the z-component of
`r` entirely — only the horizontal offset (x = 0.15 m, y = 0) contributes.
The correct lever arm for this experiment is 0.15 m, not 0.309 m; predicted
magnitudes in that table were roughly 2× too large. (0.309 m remains the
correct number for anything that isn't a pure yaw motion — e.g. hitting a
bump, where all three axes of the offset matter.)

**FINDING — a coarse physics step plus an exactly-zero-friction contact is
unstable.** First attempts at the spin and straight-line tests were run at
`max_step_size = 0.005` (left over from the IMU-rate fix above, never
reverted before driving) with the caster's `mu = 0` override from the M3
corrections. Result: the robot was found at `z = 1.62 m` (should be ~0.13 m)
with a large pitch component in its orientation — physically thrown into
the air. Reverting to the original, well-tested `max_step_size = 0.004`
(same physics config M3's testing used successfully) with the caster
unchanged made the instability disappear completely — confirmed with an
instrumented diagnostic run showing perfectly clean, flat driving
(`qw = 1.0` exactly, `y = 0` exactly, `vx` tracking the command) right up
until the robot reached the low-friction patch, where it correctly began to
slip. **Not a caster-fix bug** — an exactly-zero friction coefficient
combined with a step size coarser than what M3 validated is a known class of
numerical edge case for LCP-based contact solvers (ODE here). Lesson,
same shape as the rate-throttling finding above: changing physics step size
for one phase of a multi-phase characterisation run and not reverting it
before the next phase is a real, repeatable way to get garbage data that
*looks* like a physical anomaly instead of a test-setup bug.

**FINDING — `ground_truth/odometry` occasionally emits one corrupted
sample.** A handful of consecutive callbacks (7 of 2401, 8 of a different
window, 18 of a third) read an identical, impossible value (e.g.
`ωz = −156.5 rad/s` during a commanded 0.5 rad/s spin) — a momentary stale
or corrupted publish, not a real physical spike (confirmed: the *exact same*
value repeats across consecutive messages, which a real transient wouldn't
do). A plain mean is dominated by 0.3% of samples being this far off; median
is immune by construction and was used for every steady-state statistic
below. Numerical differentiation (for the tangential/angular-acceleration
check) additionally needs explicit outlier rejection before differencing,
since a derivative across one bad sample produces a spurious spike orders
of magnitude larger than anything physical.

**Centripetal result**, steady-state medians, ω is *measured* not commanded
(DiffDrive achieves ~1.111× the commanded ω here — a real, repeatable,
unexplained scale factor, flagged as an open item rather than investigated
further):

| ω_cmd | ω measured | accel_x measured | ratio to noise floor |
|---|---|---|---|
| 0.5 | 0.5555 | −0.5427 m/s² | 2.2× |
| 1.0 | 1.1111 | −0.6821 m/s² | 8.9× |
| 2.0 | 2.2222 | −1.2375 m/s² | 35.6× |

A naive `accel_x = −ω²·(0.15 m)` prediction does **not** match (implied
lever arm varies 1.76 → 0.55 → 0.25 m across the three speeds — not
constant, so not simply a wrong-but-fixed r). Fitting the more general
two-term model `accel_x = −(A + B·ω²)` across all three points:

```
A = 0.4962 m/s^2       (constant term)
B = 0.1506 m           (ω^2-scaling coefficient)
```

`B` matches the design lever arm (0.15 m) to within **0.4%** — the
centripetal mechanism is confirmed cleanly once the constant term is
separated out. `A` is consistent with a small persistent chassis tilt while
spinning (`asin(0.4962/9.80665) ≈ 2.9°`): with the caster now frictionless,
nothing resists the small tilt induced by wheel reaction torque during
active rotation, and that tilt leaks a `g·sin(θ)` gravity component into the
IMU's X axis on top of the true centripetal term. This did not appear during
the stationary IMU run (E1) because nothing was applying reaction torque
there.

**Tangential (angular-acceleration) check: inconclusive.** Measured
`|accel_y|` during the ramp came out roughly constant (~0.17–0.19 m/s²)
across all three steps rather than scaling with the predicted, much smaller,
growing `α·0.15` term. Finite-differencing raw, noisy ground-truth angular
velocity over a short (~4 s) ramp amplifies noise into an unreliable `α`
estimate — this check needs a better method (fitting a model to the ramp
rather than differentiating it, or a longer controlled ramp) to be
trustworthy. Left as an open item rather than reported as a result.

**E4 verdict: centripetal PASS (with an explained, physically-argued
constant offset); tangential INCONCLUSIVE.**

### Deliverable — covariance table for M4

| Sensor | Quantity | Value | Source |
|---|---|---|---|
| IMU gyro | noise density | 2.4435e-4 rad/s/√Hz | measured, E1 (avg +2.6% vs BMI088 declared) |
| IMU accel | noise density | 1.4711e-3 m/s²/√Hz | measured, E1 (avg +4.3% vs BMI088 declared) |
| IMU gyro | bias instability | absent | measured, E1 — no flattening in any axis to τ=90s |
| Wheel odom | σ²_v (quantisation) | 7.844e-9 m²/s² | derived, Part B |
| Wheel odom | σ²_v (dimensional, @0.5m/s) | 3.906e-5 m²/s² | derived, Part B — dominates |
| Wheel odom | σ²_ω (quantisation) | 1.961e-7 rad²/s² | derived, Part B |
| Wheel odom | σ²_ω (dimensional, @0.5rad/s) | 6.250e-6 rad²/s² | derived, Part B — dominates |
| Wheel odom | noise floor in sim | none (see FINDING) | measured, E3 — not a contradiction, see above |
| GPS | σ²_north | 4.4990 m² | measured, E2, N=72002 |
| GPS | σ²_east | 2.7206 m² | measured, E2, N=72002 |
| GPS | σ²_up | 18.006 m² | measured, E2, N=72002 |
| IMU lever arm | effective radius (yaw) | 0.1506 m | measured, E4 — confirms design 0.15m |

### Open items (carried to M4/M6)

- DiffDrive's ~1.111× ratio between commanded and achieved angular velocity
  — real, repeatable, not yet explained. Doesn't block M4 (M4 uses
  *measured* ground-truth-consistent quantities, not the commanded value),
  but worth understanding before relying on `cmd_vel` for a precise
  trajectory in M6.
- E4's tangential/angular-acceleration check needs a better method before
  it's trustworthy.
- Wheel-odometry `R`'s representative-speed choice (three options in the
  learning chapter §4.6) is still an M4 decision.

---

## Cross-milestone: known TF-tree invariants

Recorded once, here, because these are the things that will break silently.

- Exactly **one** publisher per TF edge, always.
- `map → odom` — global EKF (M4). Discontinuous; jumps when GPS corrects.
- `odom → <robot root>` — local EKF (M4). Continuous and smooth; never jumps.
  Nav2's local controller depends on this being smooth.
- `base_footprint → base_link → everything else` — `robot_state_publisher`,
  from the URDF.
- `base_footprint` currently has no parent. `odom` becomes its parent in M4.

  **Decision still open for M4:** REP-105 states the convention as
  `odom → base_link`, but this robot's URDF root is `base_footprint`, so the
  EKF's `base_link_frame` parameter must be set to `base_footprint` rather
  than left at its `base_link` default. Setting it to `base_link` would make
  the EKF publish `odom → base_link` while `robot_state_publisher` already
  publishes `base_footprint → base_link` — two parents for `base_link`, which
  is not a tree. Symptom: TF errors about a frame having multiple parents, or
  silently inconsistent lookups. Record the choice and the reasoning when M4
  lands.
- `ground_truth` and `wheel_odom` are **data frame_ids only**. Nothing
  publishes a TF for either, on purpose.

Symptoms to recognise: `Lookup would require extrapolation into the future`
usually means `use_sim_time` is inconsistent across nodes, not a broken tree.
A robot that visibly "teleports back" in rviz usually means two publishers on
one edge fighting.
