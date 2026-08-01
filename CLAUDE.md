# Nav2 Sensor Fusion

ROS2 sensor fusion + Nav2 portfolio piece.

## Session protocol — do this first, every time

This file is the only document loaded automatically. Everything else is just a
file on disk and will not be seen unless it is opened. So:

**At the start of any work session, before writing code or answering a design
question, read:**

1. `docs/EXPERIMENTS.md` — the **status board at the top** tells you what is
   already known, what is predicted-but-unmeasured, and what is blocked.
   Skipping this risks re-deriving an answer that exists, or contradicting a
   prediction that was already recorded.
2. `docs/ENGINEERING_LOG.md` — the **last two entries**, for what changed most
   recently and what was left open. Read further back only if the task touches
   an earlier milestone.

**At the end of any work session, before saying you're done:**

1. Append an entry to `docs/ENGINEERING_LOG.md`. A milestone is not complete
   until its entry exists.
2. If a question from `docs/EXPERIMENTS.md` was answered, fill in that
   experiment's **Result** row *and* update the status board at the top of the
   file. Do not leave the answer only in the log.
3. If a new question came up that is worth asking on purpose, add it to the
   register **with its prediction**, before it gets run.
4. If a decision or finding became final, update `README.md`.

**When Neal asks a question that one of these files already answers, answer
from the file and say which one** — rather than re-reasoning it from scratch
and possibly landing somewhere different.

## Goal

Fuse IMU + wheel odometry + simulated GPS via `robot_localization` (EKF, 3D
mode) to produce accurate odometry, then feed that into Nav2 for path planning
around dynamic obstacles on a wheeled ground robot. This is a portfolio piece —
code quality and clear rationale for design decisions matter as much as "it
works."

## Environment

- ROS 2 **Jazzy** on **WSL2 (Ubuntu 24.04)**
- **Gazebo Harmonic** (gz-sim 8.x) via `ros_gz` — not Gazebo Classic (EOL)
- rviz2 for visualization/debugging

### Build location (important)

The git repo lives on the Windows filesystem at
`/mnt/c/Users/Acer/Desktop/Nav2 Sensor Fusion`. **Do not run `colcon build`
there** — drvfs is slow for colcon's many-small-file I/O and `--symlink-install`
is unreliable across the boundary.

The colcon workspace is `~/ros2_ws`, with the source packages symlinked in:

```bash
~/ros2_ws/src/fusion_bot_description -> /mnt/c/.../src/fusion_bot_description
~/ros2_ws/src/fusion_bot_bringup     -> /mnt/c/.../src/fusion_bot_bringup
```

Build with:

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

Edit sources in the repo; build artifacts stay on ext4.

## Packages

- `fusion_bot_description` — URDF/xacro, meshes, Gazebo sensor plugin
  declarations. No runtime logic. Kept separate so a real-hardware bringup
  could reuse it without sim dependencies.
- `fusion_bot_bringup` — launch files, parameter YAML, Gazebo worlds, rviz
  configs. Composes sim + bridge + EKF + Nav2.

## Technical scope

- `robot_localization` EKF in **3D mode** (fuse full roll/pitch/yaw from IMU,
  not yaw-only).
- Dual-EKF pattern: local EKF publishes `odom -> base_link` (IMU + wheel odom,
  continuous/smooth); global EKF publishes `map -> odom` (+ GPS, discontinuous).
- `navsat_transform_node` for GPS -> odom frame.
- Nav2: 2D planning/costmaps (SE(2)) consuming `/odometry/filtered`. Dynamic
  obstacle avoidance via costmap layers + local controller.

## Working with the author

Neal is a Mechanical Engineering + CS minor. Comfortable with Python,
controls/dynamics theory, and general software engineering.

- **ROS2 is new to him.** Explain ROS2-specific concepts and idioms when they
  come up — node lifecycle, launch file patterns, TF tree semantics, QoS
  settings, ament/colcon behavior. Don't assume prior knowledge.
- **Do NOT dumb down the math.** Kalman filtering, covariance, process noise,
  sensor noise models, observability — he has the background. Be rigorous.

## How to help

- Prefer **full YAML blocks** he can drop in, with inline comments explaining
  non-obvious parameters — especially covariance matrices, process noise, and
  sensor timeouts. He needs to understand these well enough to defend them in
  an interview.
- **Proactively flag TF tree issues** (`map -> odom -> base_link`). This is the
  most common failure mode in this kind of setup and he won't necessarily
  recognize the symptoms yet. In particular: exactly one publisher per edge.
- When something is a ROS2 **convention/idiom** rather than project-specific,
  briefly say *why* it's done that way, not just what to type.
- Keep code changes **scoped to what's actually discussed**. Don't assume or
  modify unseen parts of the workspace.
- When a design choice has real tradeoffs (2D vs 3D EKF, EKF vs UKF, fusion
  rate, DWB vs MPPI), **lay out the tradeoff** rather than picking silently.
  He wants to be able to explain these decisions later.
- Work **milestone by milestone**: implement one stage, have him verify it runs,
  then move on. Don't scaffold ahead.

## Documentation — where things get written down

Documentation is not a milestone-end activity in this repo. It is written
*while* the work happens, because the value of this project is the reasoning,
and reasoning reconstructed weeks later is reconstructed wrong.

There are four destinations and they do not overlap:

| File | Audience | Contains | Written when |
|---|---|---|---|
| `docs/ENGINEERING_LOG.md` | Neal, later | Dated, append-only record: what changed, why, what was measured, what's still open. Includes dead ends, simulator bugs, and rejected approaches. | During/immediately after every work session |
| `docs/EXPERIMENTS.md` | Neal, later | The experiment register: the questions being asked, each with its prediction, method, falsification criterion and result. | Question + prediction **before** the run; result appended after |
| `README.md` | GitHub / recruiters / interviewers | The distilled engineering report. Decisions with their rejected alternatives, findings, results tables, limitations. No dead ends, no chronology. | Updated when a decision or finding becomes final |
| `docs/learning/` | Neal, studying | Teaching material. Line-by-line code walkthroughs, first-principles concept explanations, interview Q&A. | When a milestone completes |
| Inline code comments | whoever reads the file | Why *this* number, *this* line. Points outward to the log for the derivation. | Always, with the code |

### Rules

- **The engineering log is updated as part of every milestone, not after.**
  A milestone is not complete until its log entry exists. Treat "update the
  log" as the last step of the implementation, in the same way tests are.
- **Every magic number is traceable through two hops.** The code comment says
  where the number came from; the log entry says how it was arrived at,
  including the experiment if there was one. A number that cannot survive
  both hops does not go in the code.
- **Two kinds of finding, two destinations.** Things stumbled into while
  building (simulator bugs, conversion quirks) go in the log as they happen.
  Things asked *on purpose* go in `docs/EXPERIMENTS.md`, and their question,
  prediction and falsification criterion are written **before the run**. A
  hypothesis recorded after seeing the data can always be narrated as a
  success, which is why the ordering is a rule and not a preference.
- **Work the arithmetic before running the experiment.** Predicted magnitudes
  routinely show that an experiment cannot answer its question as designed —
  see EXPERIMENTS.md's P1/P2/P3. Catching that on paper is free; catching it
  mid-run is not.
- **Findings that are simulator behaviour, not project design, get a
  `FINDING` block in the log.** These are the parts a reader cannot
  reconstruct from the source and are the most likely interview material.
  They then get a distilled paragraph in the README's "Simulator findings"
  section.
- **Never delete from the log.** If a later milestone invalidates an earlier
  decision, append a new entry saying so and cross-link. The README is where
  history gets tidied away; the log is where it is kept.
- **When something surprising happens, that goes in the log before it gets
  fixed.** The non-isotropic GPS covariance is the model case: an accidental
  simulator behaviour became a measured characterisation, which became a
  deliberate filter-design choice in M4, which becomes a README section. That
  chain is only writable if the first link was recorded when it happened.
- **Do not put results in the README before they exist.** Placeholder tables
  are fine and are marked as such. Fabricated numbers are not.

## Originality requirements

This is a portfolio piece whose whole point is that it must **not** read as
tutorial output. The thesis of the repo, stated in the README, is:

> Every covariance in this repo is derived from a physical parameter, and I
> measured whether the fusion actually helped.

Assistants working on this repo must uphold that thesis. Concretely:

### Never do these (tutorial tells)

- Do not use TurtleBot3, `sam_bot`, or any stock robot model.
- Do not copy the `robot_localization` README's example `ekf.yaml` diagonal.
  The `1e-9` / `0.05` / `0.06` values are in thousands of GitHub repos and are
  instantly recognizable.
- Do not ship `nav2_params.yaml` unmodified from `nav2_bringup`. Every value
  that differs from default must be deliberate; every value left at default
  must be left there knowingly.
- Do not use `turtlebot3_world`, `empty.sdf`, or a bare ground plane.
- Never write a magic number without a comment saying where it came from.

### Do these (the differentiators)

1. **Derive noise, don't guess it.** Sensor covariances `R` come from measured
   or physically-argued quantities:
   - Wheel odometry: propagate encoder quantization (ticks/rev, gear ratio)
     and wheel-radius/track-width tolerance through the differential-drive
     Jacobian to get a velocity covariance. This is an ME-flavored derivation
     and is the strongest single differentiator in the repo.
   - IMU: record a long static run, compute the Allan deviation, read off the
     angle/velocity random walk, and compare against the noise density
     declared in the SDF. Verifying that the sim actually produces the noise
     you asked for is itself a result worth reporting.
   - GPS: set from the declared horizontal position noise, and discuss why
     GPS position covariance is not isotropic in practice.
   - Process noise `Q`: justified against the motion model and the expected
     unmodeled-acceleration magnitude, not hand-tuned until the plot looks
     nice. If it *is* hand-tuned, say so and say what it traded off.

2. **Quantitative evaluation against ground truth.** Gazebo publishes true
   pose; log it. Report ATE and RPE for at least four configurations:
   raw wheel odom / EKF without GPS / EKF with GPS / EKF with GPS under
   degradation. Committed plots and a results table, not a demo GIF.

3. **Failure injection.** Tutorials show the happy path. Deliberately break
   things and show the filter's response:
   - GPS dropout through a covered/urban-canyon section of the world.
   - Wheel slip via a low-friction patch in the world SDF — this is the case
     where fusion earns its keep, since wheel odom lies and the IMU doesn't.
   - IMU bias ramp.
   Each one gets a plot showing divergence and recovery.

4. **Observability discussion.** Which states are observable under which
   sensor subsets, and why. Yaw is unobservable from GPS position alone until
   the robot translates; heading initialization matters. A short rigorous
   section here signals estimation literacy that no tutorial conveys.

5. **A purpose-built world.** The world exists to exercise the failure modes
   above: a GPS-denied stretch, a low-friction patch, and dynamic actors for
   the Nav2 milestone. Its layout should be justified by what it tests.

6. **Physically coherent robot.** Real wheel radius, track width, mass and
   inertia tensors computed from geometry — not `ixx="1.0"` placeholders.
   Mount the IMU deliberately off the rotation centre and account for the
   lever-arm term.

7. **Engineering-report README.** Design decisions with their alternatives and
   why they were rejected, the results table, the plots, known limitations,
   and what would change on real hardware.

8. **CI.** A GitHub Action that builds the workspace and runs a headless
   smoke test. Rare in robotics portfolios; cheap to add; reads as maturity.

## Milestones

- [x] **M1** — Workspace scaffold + dependency install (see `SETUP.md`)
- [x] **M2** — Robot URDF/xacro + TF tree. Inertia tensors computed from
      geometry, IMU deliberately offset from rotation centre. Verify in rviz2
      with no sim.
- [x] **M3** — Gazebo sim, sensor plugins (diff drive, IMU, NavSat), ros_gz
      bridge. Purpose-built world with GPS-denied zone + low-friction patch.
      Ground-truth pose logged from the start.
- [x] **M3.5** — **Sensor characterization.** Static IMU run, Allan deviation,
      encoder quantization propagation. Produces the numbers M4 consumes.
      This milestone is what makes the covariances defensible.
- [ ] **M4** — Dual-EKF + `navsat_transform_node`. Covariances from M3.5, each
      commented with its derivation. Observability writeup.
      **Starting M4? Read these three things before writing any YAML:**
      (1) the covariance table at the end of `docs/ENGINEERING_LOG.md`'s
      "M3.5" entry — every `R` value M4 needs is there, already derived;
      (2) that same file's final section, "Cross-milestone: known TF-tree
      invariants" — it has an *open decision* on `base_link_frame` that must
      be resolved when M4's EKF YAML is written, with the failure mode
      spelled out; (3) `docs/learning/M3.5-sensor-characterization.md` §4.6
      for the three options on evaluating the speed-dependent wheel-odometry
      `R` — M4 has to pick one and record why.
- [ ] **M5** — Nav2 bringup + dynamic obstacle avoidance.
- [ ] **M6** — **Evaluation.** `fusion_bot_eval` package (ament_python): ATE /
      RPE against Gazebo ground truth across the four configurations, plus the
      failure-injection runs. Committed plots + results table.
- [ ] **M7** — Engineering-report README + CI smoke test.

Each milestone is done when the code runs *and* its `docs/ENGINEERING_LOG.md`
entry and `docs/learning/` chapter exist. M7 is not "write the README from
scratch" — by then the README should already be current, and M7 is the final
edit pass plus CI.

Current documentation state: M1–M3.5 logged and taught. M4 is next.
