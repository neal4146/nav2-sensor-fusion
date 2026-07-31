# Learning guide — index and shared primer

This guide exists so you can explain this project from first principles — in
an interview, in a presentation, or to yourself six months from now — without
opening the source. Each milestone chapter is self-contained enough to read
alone, but they build on this shared primer.

**A note on scope.** The brief for this guide asked for "networking,
cybersecurity, Python and machine learning" concepts to be explained wherever
they appear. This is a robotics estimation project, so the concept areas that
actually appear are:

- **Distributed systems / networking** — ROS 2 is built on DDS, a
  publish-subscribe middleware. Discovery, quality of service, and time
  synchronisation are genuinely networking problems and are covered.
- **Python** — launch files and the GPS-denial node are Python. Every
  non-obvious idiom is explained.
- **Probability and estimation** — Kalman filtering, covariance, noise
  models, observability. This is the mathematical core, and it is the same
  toolkit that underlies a lot of machine learning (a Kalman filter *is*
  exact Bayesian inference for a linear-Gaussian state-space model). Treated
  rigorously, not simplified.
- **Cybersecurity** — barely applicable. The only place it touches is ROS 2's
  security story (SROS2, DDS-Security), noted where relevant but not a focus.

---

## Chapters

| Chapter | Milestone | Read it for |
|---|---|---|
| [M1 — Environment and workspace](learning/M1-environment.md) | complete | What ROS 2 actually *is*, colcon, packages, the ament index, WSL2 pitfalls |
| [M2 — The robot model](learning/M2-robot-model.md) | complete | URDF/xacro, TF trees, rigid-body inertia, why sensors are off-centre |
| [M3 — Simulation and sensors](learning/M3-simulation.md) | complete | Gazebo, SDF, sensor noise models, the ros_gz bridge, launch files, the denial node |
| [M3.5 — Sensor characterisation](learning/M3.5-sensor-characterization.md) | **planned** | Allan variance, encoder quantisation, error propagation — the theory before the code |

---

## Shared primer

Read this once. The chapters assume it.

### What ROS 2 actually is

ROS 2 is not an operating system and it is not a framework you inherit from.
It is three things bolted together:

1. **A message-passing middleware.** Independent OS processes ("nodes")
   exchange typed messages over named channels ("topics"). Under the hood
   this is DDS (Data Distribution Service), an industrial pub/sub standard.
   No central broker exists — nodes find each other by multicast discovery.
2. **A build and packaging convention.** `colcon` builds a workspace of
   packages; `ament` is the indexing scheme that lets a package find another
   package's installed files at runtime.
3. **A pile of reusable packages.** `robot_state_publisher`, `rviz2`,
   `robot_localization`, `nav2`, and so on.

The mental model that helps most: **a ROS 2 system is a graph of Unix
processes that talk over UDP.** Everything else — launch files, parameters,
lifecycle — is machinery for starting and configuring that graph.

**Consequence you will hit:** there is no "main". Nothing calls your node.
Nodes run independently and asynchronously, and a node that publishes to a
topic nobody subscribes to is perfectly happy, silently, forever. Most ROS 2
debugging is answering "is anything actually on that topic?"
(`ros2 topic hz`, `ros2 topic echo`) and "is anyone listening?"
(`ros2 topic info`).

### Topics, messages, publishers, subscribers

```
  Publisher node  ──▶  /topic_name  ──▶  Subscriber node
                       (typed: sensor_msgs/msg/Imu)
```

- **Topic** — a named channel. Just a string, e.g. `/imu`.
- **Message type** — the schema. `sensor_msgs/msg/Imu` has fields for
  orientation, angular velocity, linear acceleration, each with a covariance
  array, plus a `Header` (timestamp + `frame_id`).
- Publishers and subscribers must agree on the type or they simply never
  connect — and, importantly, **ROS 2 does not warn you about this**. A type
  mismatch looks exactly like "the publisher isn't running."

Analogy: topics are like a radio band. A transmitter broadcasts whether or
not anyone is tuned in; a receiver on the wrong band hears silence, not an
error.

### The `Header` and `frame_id` — the single most important idea

Nearly every sensor message carries:

```
std_msgs/Header header
  builtin_interfaces/Time stamp    # when this measurement was taken
  string frame_id                  # what coordinate frame it's expressed in
```

`frame_id` is what makes multi-sensor fusion possible. An accelerometer
reading of "0.3 m/s² in x" is meaningless until you know *which* x — the
IMU's own axes, which on this robot sit 0.31 m from the robot's rotation
centre. The `frame_id` names the frame, and TF (below) supplies the geometry
to convert between frames.

**If a sensor message has the wrong `frame_id`, nothing errors. The fusion
just quietly produces wrong answers.** This is why the IMU sensor in this
project explicitly sets `<gz_frame_id>imu_link</gz_frame_id>`.

### TF — the transform tree

TF is a distributed, time-stamped database of coordinate-frame relationships.
Nodes publish transforms ("`imu_link` is at (0.15, 0, 0.27) relative to
`base_link`"); any node can then ask "where was `imu_link` relative to `map`
at time t?" and TF walks the tree and composes the transforms.

Rules that matter, and that this project enforces deliberately:

1. **It must be a tree, not a graph.** Every frame has exactly one parent.
2. **Exactly one publisher per edge.** Two nodes publishing `odom →
   base_link` produces a robot that visibly jitters or teleports between two
   poses in rviz, with no error message anywhere.
3. **Transforms are time-stamped and interpolated.** Asking for a transform
   at a time TF hasn't received data for yet produces
   `Lookup would require extrapolation into the future` — which, nine times
   out of ten, means some node has `use_sim_time` set differently from the
   others, not that the tree is broken.

The standard frame convention is **REP-105**:

```
map          fixed to the world; may jump when a global correction arrives
 └── odom    continuous and smooth; drifts without bound, but NEVER jumps
      └── base_link   the robot body
```

The `odom → base_link` transform must be continuous because local motion
planning and control differentiate it. The `map → odom` transform absorbs all
the discontinuity. **This split is the entire reason this project uses two
EKFs instead of one.**

### REP-103 — axis conventions

- x forward, y **left**, z up. Right-handed.
- Rotations: roll about x, pitch about y, yaw about z.
- Units are SI: metres, radians, seconds, kilograms.

y-left surprises people coming from aerospace (NED: x-north, y-east, z-down).
Getting this wrong makes a robot turn the correct amount in the wrong
direction — a bug that looks like a sign error in the controller but is
actually a convention error in the model.

### Nodes, parameters, launch files

- **Node** — one process, one job. `robot_state_publisher` publishes TF from
  a URDF. `gps_denial_node` gates a GPS topic.
- **Parameter** — a named, typed configuration value owned by a node,
  declared at startup. Not a global variable — each node has its own
  namespace of them.
- **Launch file** — a Python (or XML/YAML) program that describes which nodes
  to start, with what parameters, under what conditions. It is *executed*,
  not merely parsed, which is why launch files can contain loops and
  conditionals — and why a bug in one produces a Python traceback.

### Quality of Service (QoS) — the networking part

Because ROS 2 rides on DDS over UDP, each publisher and subscriber declares a
QoS profile, and **they must be compatible or no connection forms**. The
knobs that matter:

- **Reliability** — `RELIABLE` (retransmit until delivered, like TCP) vs
  `BEST_EFFORT` (fire and forget, like UDP). High-rate sensor data is often
  best-effort; a subscriber demanding `RELIABLE` from a `BEST_EFFORT`
  publisher gets **nothing**, silently.
- **Durability** — `VOLATILE` (only new messages) vs `TRANSIENT_LOCAL`
  (late-joining subscribers get the last message). `/robot_description` and
  `/map` use transient-local, because a node starting late still needs them.
- **History / depth** — how many messages to buffer. The `10` in
  `create_subscription(..., 10)` is this depth.

**Symptom to recognise:** `ros2 topic echo /foo` shows messages, but your node
receives none. That is a QoS mismatch, not a bug in your callback.

### Time — `use_sim_time`

Every node has a `use_sim_time` parameter. When true, the node's clock reads
from the `/clock` topic that the simulator publishes rather than from the
system clock. Gazebo can run faster or slower than real time, so simulated
timestamps and wall-clock timestamps disagree.

**If even one node in the graph has this set differently from the others, TF
lookups fail with extrapolation errors and sensor fusion silently
mistimestamps everything.** This is why every `Node(...)` in this project's
launch files passes `use_sim_time` explicitly.

### The probability toolkit

Used from M3.5 onward; worth having straight now.

**Variance and standard deviation.** σ is the spread of a scalar random
variable in the variable's own units; σ² is its variance. For a Gaussian,
±1σ contains ~68% of samples, ±2σ ~95%.

**Covariance matrix.** For a vector-valued random variable, the matrix `P`
where `P[i][j] = E[(x_i - μ_i)(x_j - μ_j)]`. The diagonal holds the variances;
the off-diagonals encode correlation. Geometrically, `P` describes an
uncertainty ellipsoid: diagonal `P` means the ellipsoid's axes align with the
coordinate axes; off-diagonal terms tilt it.

**Isotropic vs anisotropic.** Isotropic = the same uncertainty in every
direction = a circle/sphere = `P = σ²I`. Anisotropic = an ellipse. Real GPS
error is anisotropic, because it depends on where the satellites happen to be
in the sky. This project ends up with an anisotropic GPS covariance for a
different reason (see the engineering log) and keeps it, because it is more
honest than the isotropic assumption.

**Noise density.** A continuous-time noise process is specified as a density
with units like `rad/s/√Hz`, because the variance you accumulate depends on
how long you integrate. To get a per-sample standard deviation at a discrete
sample rate:

```
σ_sample = density × √(sample_rate)
```

Intuition: sampling faster gives you more, noisier samples, but averaging
them recovers the same underlying precision — the noise *density* is the
rate-independent quantity, which is why datasheets quote it.

**Random walk.** Integrating white noise. If a gyro's rate has white noise of
density `N`, the integrated angle has error that grows as `N√t` — this is
"angle random walk", and it is exactly why dead-reckoned heading drifts
without bound and why an absolute heading reference matters.

**Bias.** A non-zero mean error. *Turn-on bias* is a constant offset that
differs run to run. *In-run bias* drifts slowly during operation, usually
modelled as a first-order Gauss-Markov process. Bias is worse than noise for
integration: white noise integrates to `√t` growth, but a constant bias
integrates to `t` growth, and a bias in acceleration integrates to `t²` in
position.

### The Kalman filter in one page

A Kalman filter maintains a Gaussian belief about the state — a mean `x` and
a covariance `P` — and alternates two steps.

**Predict** (runs on the process model, at the filter rate):

```
x⁻ = f(x)              propagate the state forward
P⁻ = F P Fᵀ + Q        propagate the uncertainty, and add process noise
```

`F` is the Jacobian of `f`. `Q` is **process noise**: how much you distrust
your own motion model. Prediction always *increases* uncertainty.

**Update** (runs when a measurement arrives):

```
y = z - h(x⁻)          innovation: measurement minus predicted measurement
S = H P⁻ Hᵀ + R        innovation covariance
K = P⁻ Hᵀ S⁻¹          Kalman gain
x = x⁻ + K y
P = (I - K H) P⁻
```

`R` is **measurement noise**: how much you distrust the sensor. Update always
*decreases* uncertainty.

The one thing to internalise: **`K` is a ratio of trusts.** If `R` is large
relative to `P`, `K → 0` and the measurement is ignored. If `R` is small,
`K → 1` and the estimate snaps to the measurement. Every tuning argument in
this project is ultimately an argument about the relative magnitudes of `Q`
and `R` — which is precisely why deriving them from physical quantities,
rather than hand-tuning until the plot looks nice, is the thesis of the repo.

**"Extended"** means the model is nonlinear, so `F` and `H` are Jacobians
evaluated at the current estimate — a first-order Taylor approximation. It
works when the nonlinearity is mild over the uncertainty's extent.

**Observability.** A state is observable if the measurements available
determine it uniquely. Non-observable states are the ones a filter cannot fix
no matter how long it runs. The canonical example in this project: **yaw is
not observable from GPS position alone while the robot is stationary.** A
GPS gives you where you are, not which way you point. Only once the robot
translates does the direction of motion constrain heading. This is why
heading initialisation matters and gets its own section in M4.

### Where to go next

Start with [M1](learning/M1-environment.md) if any of the above was new.
Start with [M2](learning/M2-robot-model.md) if you are comfortable with the
ROS 2 basics and want the robot itself.
