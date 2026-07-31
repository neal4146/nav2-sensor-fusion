# M3 — Simulation, sensors, bridge and world

[← M2](M2-robot-model.md) · [Index](../LEARNING_GUIDE.md) · Next: [M3.5 — Sensor characterisation](M3.5-sensor-characterization.md)

---

## 1. Objective

**Problem solved.** M2 produced a robot that exists geometrically but does
nothing. M3 makes it *move*, gives it sensors that produce realistically noisy
data, puts it in a world designed to break those sensors, and gets all of it
into ROS 2 where the EKF can consume it.

**Why it's the pivotal milestone.** Everything after M3 is analysis of data
that M3 produces. If the noise model is wrong, M3.5's characterisation
characterises a fiction. If ground truth isn't logged, M6 has nothing to
evaluate against. If a plugin publishes TF, M4's filters fight it.

**Difference from M2.** M2 had no physics, no time, no sensors, and a human
moving the wheels with sliders. M3 has a physics engine, simulated time, four
data-producing plugins, and a purpose-built world.

**Definition of done.** The robot spawns, drives under `/cmd_vel`, and all
sensor topics carry populated, appropriately noisy data in ROS 2. GPS denial
triggers at the corridor boundary.

---

## 2. Overall workflow

```
ros2 launch fusion_bot_bringup sim.launch.py
  │
  ├─ AppendEnvironmentVariable GZ_SIM_RESOURCE_PATH  ← so gz can find meshes
  │
  ├─ gz sim -r -s   (server: physics + sensors, headless-capable)
  ├─ gz sim -g      (GUI client, unless headless:=true)
  │       loads worlds/fusion_world.sdf
  │
  ├─ robot_state_publisher  ← publishes /robot_description + TF
  │
  ├─ ros_gz_sim create -topic robot_description
  │       reads /robot_description, converts URDF → SDF, spawns into gz
  │
  ├─ ros_gz_bridge parameter_bridge --config bridge.yaml
  │       translates gz transport ↔ ROS 2 topics
  │
  ├─ gps_denial_node.py     ← gps/fix_raw → gps/fix, gated on ground truth
  │
  └─ rviz2                  ← visualisation
```

**Why each step, in order:**

1. **Resource path first** — Gazebo resolves `package://` and mesh references
   through `GZ_SIM_RESOURCE_PATH`. Set after spawn, it's too late.
2. **Server and client are separate processes.** `-s` is server only, `-g` is
   GUI only. Splitting them is what makes `headless:=true` a one-flag change,
   which matters for CI and for batch evaluation runs in M6.
3. **`robot_state_publisher` before spawn** — the spawner reads the model
   *from the `/robot_description` topic*, so it must exist first.
4. **Spawn from the topic, not from a file.** One source of truth: the
   simulator and rviz render literally the same model string. Spawning from a
   file path allows the two to diverge.
5. **Bridge after spawn** — gz topics only exist once the model that
   advertises them is loaded.
6. **Denial node last** — it is a pure ROS-side node and depends only on
   bridged topics.

---

## 3. Implementation — file by file

| File | Role | Talks to |
|---|---|---|
| `urdf/fusion_bot.gazebo.xacro` | sensors, plugins, noise, friction, fixed-joint preservation | included by `fusion_bot.urdf.xacro`; consumed by Gazebo after URDF→SDF |
| `worlds/fusion_world.sdf` | the world: physics, geodetic origin, system plugins, terrain, test features | loaded by `gz sim`; its zone geometry is mirrored in `sim.launch.py` |
| `config/bridge.yaml` | explicit gz ↔ ROS topic map | read by `ros_gz_bridge`; topic names must match the xacro's `<topic>` elements |
| `launch/sim.launch.py` | composition and parameterisation | starts everything above |
| `scripts/gps_denial_node.py` | GPS dropout | subscribes `ground_truth/odometry` + `gps/fix_raw`, publishes `gps/fix` |

The coupling worth watching: **the corridor's footprint appears in two
places** — `fusion_world.sdf` (the physical roof) and `sim.launch.py` (the
denial node's parameters). Moving one without the other silently produces a
denial zone that doesn't match the visible roof.

---

## 4. Code walkthrough

### 4.1 `fusion_bot.gazebo.xacro` — preserving fixed joints

```xml
<gazebo reference="imu_joint">
  <preserveFixedJoint>true</preserveFixedJoint>
</gazebo>
```

**What `<gazebo reference="X">` means.** It attaches Gazebo-specific data to
element `X` of the URDF. URDF has no way to express sensors, plugins or
friction, so `<gazebo>` blocks are the extension mechanism. Any URDF parser
that doesn't know Gazebo — `check_urdf`, rviz's RobotModel — **ignores them
entirely**. That is why this file can be unconditionally included and M2's
no-simulator verification still worked.

**The problem this solves.** When Gazebo loads a URDF, `sdformat_urdf`
converts it to SDF, and that conversion **lumps any chain of links connected
only by `fixed` joints into a single rigid body**. It's a physics-engine
optimisation: a rigid assembly of five bodies with no relative motion is
cheaper solved as one body.

But a sensor mounted on a link that gets lumped away ends up attached to the
*wrong* body, with its offset miscomputed once the combined body moves. In
this project that produced a real, confirmed failure: **the NavSat fix jumped
by tens of degrees of latitude/longitude between consecutive samples while
the robot drove in a straight line.**

Note the distance between symptom and cause. The symptom points at the GPS
sensor. The cause is in the URDF→SDF conversion of link topology. That gap is
what makes this worth remembering.

`preserveFixedJoint` keeps the joint's child link as its own SDF body. Applied
to `caster_joint`, `imu_joint`, `gps_joint`. It's the same fix Nav2's own
reference IMU macro (`nav2_minimal_tb4_description`) uses.

**Why `base_joint` is deliberately excluded.** `base_footprint` has no
`<inertial>` block by design — it's REP-105's purely virtual frame. SDF
requires every dynamic link to have real mass, so forcing `base_footprint` to
survive as its own body makes conversion **fail outright** with "link has no
inertial block". Letting it lump into `base_link` is exactly what lumping is
for: no sensors, no independent physical identity.

### 4.2 The IMU noise model

```xml
<xacro:property name="imu_update_rate" value="200"/>
<xacro:property name="imu_gyro_noise_density" value="${0.014 * pi/180.0}"/>
<xacro:property name="imu_gyro_stddev"
                value="${imu_gyro_noise_density * sqrt(imu_update_rate)}"/>
```

**Where 0.014 comes from:** the Bosch BMI088 datasheet's gyro noise density,
0.014 °/s/√Hz. A real chip, a traceable spec. This matters because M3.5's
whole job is to *verify* the sim reproduces the declared spec — and verifying
a guess against itself proves nothing.

**The conversion, and why it's needed.** Datasheets quote noise as a
**density** with units `°/s/√Hz`, because the variance you accumulate depends
on how long you integrate. Gazebo's IMU model draws a fresh Gaussian sample
per output tick — a discrete process — so it needs a per-sample standard
deviation:

```
σ_sample = density × √(rate)
```

Working it through: 0.014 °/s/√Hz × (π/180) = 2.443e-4 rad/s/√Hz; × √200 =
**3.456e-3 rad/s** per sample.

*Intuition for the √rate:* sampling faster gives more samples, each noisier,
but averaging them recovers the same precision. The density is the
rate-independent quantity — which is exactly why datasheets quote it and why
this conversion is mandatory rather than optional. PX4's and ArduPilot's
Gazebo IMU plugins do the same thing for the same reason.

Accelerometer: 150 µg/√Hz × 9.80665 = 1.471e-3 m/s²/√Hz; × √200 =
**2.080e-2 m/s²**.

```xml
<xacro:property name="imu_gyro_bias_stddev" value="${1.0 * pi/180.0}"/>
<xacro:property name="imu_accel_bias_stddev" value="${20e-3 * 9.80665}"/>
```

**Bias vs noise — the distinction that matters most for an EKF.**

- **Noise** is zero-mean and uncorrelated sample to sample. Integrated over
  time, its error grows as √t — a random walk.
- **Bias** is a constant (or slowly varying) offset. Integrated once, error
  grows as t; integrated twice — accelerometer to position — as t².

So a small bias beats a large noise for ruining dead reckoning. A 20 mg accel
bias (0.196 m/s²) produces 0.098 m of position error after 1 s, and **9.8 m
after 10 s**. This is *the* reason IMU-only dead reckoning is hopeless and
why fusion exists.

`bias_stddev` here is *turn-on* bias: the offset is drawn once per run from
this distribution and then held constant. Run-to-run variation, which is what
the datasheet's zero-rate-output and zero-g-offset specs describe.

**In-run bias deliberately left at zero.** `dynamic_bias_stddev` and
`dynamic_bias_correlation_time` model a first-order Gauss-Markov process:

```
db/dt = -b/τ + w
```

where τ is the correlation time and `w` is driving noise. Picking τ without
data would be exactly the hand-tuned magic number this project argues
against. M3.5's Allan-deviation run supplies a real figure.

**Consequence worth stating:** the current sim has *no in-run bias to
estimate*, which changes what M4's filter needs to model. Confirming that
absence in M3.5 is itself a result.

### 4.3 The GPS noise model

```xml
<xacro:property name="gps_horizontal_cep50" value="2.5"/>
<xacro:property name="gps_horizontal_stddev" value="${gps_horizontal_cep50 / 1.1774}"/>
```

**CEP50 — Circular Error Probable.** The radius of the circle containing 50%
of fixes. u-blox NEO-M8N (standalone, no RTK) quotes 2.5 m.

**The conversion.** If per-axis errors are independent zero-mean Gaussians
with the same σ, the *radial* error follows a Rayleigh distribution, whose
median is `σ√(2 ln 2) = 1.1774σ`. So:

```
σ = CEP50 / 1.1774 = 2.5 / 1.1774 = 2.1233 m
```

That's the number the EKF's `R` wants in M4 — filters need per-axis variances,
not a radial percentile.

```xml
<xacro:property name="gps_vertical_stddev" value="${gps_horizontal_stddev * 2.0}"/>
```

**The DOP argument.** GPS position error = (ranging error) × (Dilution of
Precision), where DOP is set by satellite geometry. Every visible satellite is
*above* the horizon, so the constellation surrounds you well horizontally but
only ever pulls from one side vertically. VDOP is therefore systematically
worse than HDOP, characteristically by 1.5–2×. Using 2× is a
physically-argued estimate — labelled as such, not dressed up as measured.

### 4.4 The gz-sim NavSat bug — an experimental narrative

This is the most interview-worthy content in the milestone, because it
demonstrates debugging method, not just knowledge.

**Symptom.** At the intended ~2.1 m stddev, the fix jumped by *tens of
degrees* of lat/lon between consecutive samples.

**Experiment 1 — isolate the variable.** First confirm the physics isn't the
problem: `ground_truth/odometry` was bit-for-bit identical across repeated
samples of a stationary robot. So the pose is not moving; only the fix is.

Then zero the noise entirely. Result: the fix became perfectly stable *and
exactly correct* — lat/lon matched the world's declared
`spherical_coordinates` origin to machine precision, offset correctly by the
antenna's own lever arm. So the geodetic conversion works; only the noise
path is wrong.

Then calibrate: input `stddev = 0.001`, measure the empirical output stdev.
Result ≈ 0.00109 **degrees**. A ~1:1 degrees-in / degrees-out ratio.

**Conclusion.** This build applies
`<position_sensing><horizontal><stddev>` as a raw **degrees** value, skipping
the local metres-per-degree ENU→geodetic conversion that the sdformat schema's
own documentation specifies ("noise parameters … in units of meters"). A
declared 2.1233 "metres" was being applied as 2.1233 **degrees** — about
236 km. Hence the wild jumps.

**Experiment 2 — the obvious fix doesn't work either.** Compute the
degrees-equivalent and feed that instead. Result: **no measurable noise at
all.** Cause: xacro renders small magnitudes in scientific notation —
`1.9074e-05` — and this build's SDF parser silently reads that string as `0`.
No warning.

Writing the identical value as a plain decimal literal, *not* run through
`${...}`, immediately produced noise as intended.

**What's in the source, and why it looks wrong at first glance:**

```xml
<noise type="gaussian">
  <mean>0.0</mean>
  <stddev>0.0000190740</stddev>   <!-- NOT gps_horizontal_stddev -->
</noise>
```

A hardcoded literal in a repo whose thesis forbids magic numbers — which is
precisely why it carries a long comment giving the conversion formula and the
reason it can't be computed. **If the CEP changes, this must be recomputed by
hand.**

Vertical needs neither workaround: altitude is already in metres on both
sides, so there's no conversion to skip, and 4.25 is nowhere near the
scientific-notation threshold. Observed behaviour matched — the derived
`${gps_vertical_stddev}` gave a realistic ~5 m spread untouched.

### 4.4b The non-isotropy that falls out — and choosing which axis is exact

gz-sim applies **one** scalar, in degrees, to *both* the latitude and
longitude offsets. But:

```
1° of latitude  ≈ 111,320 m              everywhere
1° of longitude ≈ 111,320 · cos(lat) m   shorter off the equator
```

because meridians converge toward the poles. **No single degrees-value is
exact on both axes at once.** The realised horizontal error is anisotropic by
construction, and the only choice available is *which axis you make exact*.

The first attempt calibrated on **longitude**:
`2.1233 / (111320 · cos 39.0997°) = 2.4578e-5`. That makes σ_east exact and
silently inflates σ_north by `1/cos(lat) ≈ 1.289`, i.e. ≈ 2.74 m against a
2.12 m target — a ~29% error. It went unnoticed because "the constant
reproduces ~2.1 m" read as "the constant is right" rather than "*one axis* of
it is right." A good lesson: verifying a scalar summary can hide a per-axis
error.

The correction calibrates on **latitude**:

```
degrees_stddev = metres / 111320 = 2.1233 / 111320 = 1.90740e-5
```

Chosen for a concrete reason, not arbitrarily: there is no `cos(latitude)`
term, so the constant has **no dependence on the world's reference latitude**
and cannot go stale if `spherical_coordinates` ever moves.

| Axis | Theory | Measured (N = 100, stationary) |
|---|---|---|
| North (lat) | 2.1233 m | 2.2727 m |
| East (lon) | 1.6479 m | 1.8268 m |

Both within sampling noise of prediction — a stdev estimate at N = 100 carries
roughly 10% relative standard error — so this confirms the mechanism. It is
*not* a substitute for M3.5's longer per-axis run, which is what M4's `R`
should actually be built from.

**The rejected alternative:** a compensation constant splitting the difference
between the two axes' requirements. That is wrong on both axes instead of
right on one, and — worse — hides the asymmetry behind a fudge factor instead
of exposing it.

**And don't force isotropy at all.** Real GPS error isn't isotropic either —
it depends on where the satellites happen to be, which gz-sim's per-axis model
can't represent in the first place. The simulator handed over, by accident, a
more realistic error structure than the one requested. M4 therefore sets `R`
**anisotropically**, and the "why GPS covariance isn't isotropic in practice"
section of the report has a measured result behind it instead of a textbook
assertion.

### 4.5 The sensor blocks

```xml
<gazebo reference="imu_link">
  <sensor name="imu_sensor" type="imu">
    <always_on>true</always_on>
    <update_rate>200</update_rate>
    <topic>imu</topic>
    <gz_frame_id>imu_link</gz_frame_id>
    <imu> ... per-axis noise ... </imu>
  </sensor>
</gazebo>
```

- **`reference="imu_link"`** — attaches the sensor to that link, which is why
  the lever-arm effect needs no extra configuration: Gazebo computes the
  sensor's motion at the link's actual location and reports in the sensor's
  own frame. The centripetal and tangential terms fall out of the offset
  alone.
- **`<always_on>`** — produce data regardless of whether anyone subscribes.
  Important because gz and ROS subscribers are on different sides of a
  bridge.
- **`<gz_frame_id>`** — sets the `frame_id` in the emitted message. Without
  it, the bridged ROS message carries a wrong or empty `frame_id`, and
  everything downstream that does a TF lookup either fails or silently uses
  the wrong geometry.
- **`<topic>imu</topic>`** — explicitly named rather than left to gz's
  auto-generated scoped name (`/world/fusion_world/model/fusion_bot/link/...`),
  which is long, brittle, and changes if the model or world is renamed. Every
  topic in `bridge.yaml` matches a name set explicitly here.

The NavSat sensor's topic is `gps/fix_raw`, not `gps/fix` — the `_raw` encodes
that this is upstream of the denial node. Nothing downstream should ever
subscribe to it.

### 4.6 The DiffDrive plugin — and the TF decision

```xml
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
  <left_joint>left_wheel_joint</left_joint>
  <right_joint>right_wheel_joint</right_joint>
  <wheel_separation>${track_width}</wheel_separation>
  <wheel_radius>${wheel_radius}</wheel_radius>
  ...
  <topic>cmd_vel</topic>
  <odom_topic>wheel/odometry</odom_topic>
  <frame_id>wheel_odom</frame_id>
  <child_frame_id>base_footprint</child_frame_id>
  <odom_publish_frequency>50</odom_publish_frequency>
</plugin>
```

**What it does.** Subscribes to `cmd_vel` (a `Twist`: linear.x and angular.z),
inverts differential-drive kinematics to per-wheel angular velocities, and
commands the joints:

```
v_left  = (v - ω·L/2) / r
v_right = (v + ω·L/2) / r
```

Then it integrates the *actual* wheel rotation forward to produce odometry:

```
v = r(ω_R + ω_L)/2          ω = r(ω_R − ω_L)/L
```

**The key limitation, and it's the point of the whole project:** this
odometry is computed purely from wheel rotation. It has **no slip model**. On
the low-friction patch the wheels spin, the plugin faithfully integrates that
spin, and the reported odometry says the robot travelled several metres while
ground truth says it barely moved. Wheel odometry *lies*, confidently, and
the IMU doesn't. That's the case where fusion earns its keep.

**`wheel_separation` and `wheel_radius` reuse the same xacro properties the
geometry and inertia use.** So the controller's model can't silently drift out
of sync with the physical robot. If someone changes `wheel_radius`, all three
move together.

**No `<tf_topic>`, deliberately.** This is the most important line in the file
that *isn't there*. The plugin can broadcast `odom → base_link`. If it did,
the moment M4's local EKF starts publishing that same edge there would be two
publishers on it — the single most common failure mode in this kind of stack,
and one that produces no error, just a robot that visibly jitters between two
poses.

Reinforcing that: `frame_id` is `wheel_odom`, **not** `odom`, and the topic is
`wheel/odometry`, **not** `odom`. Nothing in this project can mistake raw
encoder odometry for the `odom` frame.

**Velocity and acceleration limits** are stated plainly as chosen for
controllable, demonstrable motion on a ~12 kg UGV — not derived from a motor
datasheet that doesn't exist. Saying that is better than pretending.

### 4.7 The ground-truth plugin

```xml
<plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
  <odom_frame>ground_truth</odom_frame>
  <robot_base_frame>base_footprint</robot_base_frame>
  <odom_topic>ground_truth/odometry</odom_topic>
  <odom_publish_frequency>50</odom_publish_frequency>
  <dimensions>3</dimensions>
</plugin>
```

Reads the physics engine's pose and twist directly — the *true* state, with no
sensor in the loop. This is the reference M6's ATE and RPE are computed
against, and it's why quantitative evaluation is possible at all. Having it in
simulation is a luxury that doesn't exist on hardware without a motion-capture
rig.

**`dimensions=3`** because the EKF fuses roll and pitch. A 2D-only ground
truth would silently discard exactly the information under evaluation.

**Again no `<tf_topic>`, and the frame is named `ground_truth`** — a name
nothing else will ever use for a real TF frame. This is a data stream for
plotting, and it must never compete with the real `map → odom → base_link`
chain. Being able to say "I deliberately did not publish ground truth as TF,
because then my evaluation would be measuring my own reference" is a good
answer to a good question.

### 4.8 `fusion_world.sdf`

```xml
<physics type="ode">
  <max_step_size>0.004</max_step_size>
  <real_time_factor>1.0</real_time_factor>
  <real_time_update_rate>250</real_time_update_rate>
</physics>
```

250 Hz physics (0.004 s per step). The tradeoff: smaller steps mean more
accurate contact and integration but more CPU. 250 Hz is fine for a wheeled
ground robot; it would be marginal for a legged robot or fast impacts. Note
the IMU runs at 200 Hz, below the physics rate — a sensor cannot meaningfully
sample faster than the physics that produces the signal.

```xml
<spherical_coordinates>
  <surface_model>EARTH_WGS84</surface_model>
  <world_frame_orientation>ENU</world_frame_orientation>
  <latitude_deg>39.0997</latitude_deg>
  <longitude_deg>-94.5786</longitude_deg>
  <elevation>250.0</elevation>
</spherical_coordinates>
```

**What this is for.** It anchors the world's local Cartesian frame to a point
on the Earth, which is what lets the NavSat sensor report a plausible lat/lon.
It has **no effect on physics** — the ground is still flat.

- **WGS84** is the ellipsoid model GPS uses.
- **ENU** = East-North-Up, matching REP-103's x-forward/y-left/z-up when the
  robot faces east. Gazebo's default is ENU; aerospace's NED (North-East-Down)
  is the other common convention, and confusing them flips signs everywhere.
- The specific coordinates are an arbitrary mid-latitude open field. They
  matter for exactly one reason: the metres-per-degree conversion in §4.4
  depends on `cos(latitude)`, so changing them invalidates the hardcoded
  stddev literal.

```xml
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
```

**A gz-sim gotcha worth knowing.** Declaring `<sensor type="imu">` on a link
is not enough — the *world* must load the corresponding system plugin that
actually processes IMU sensors. Miss it and the sensor exists in the SDF and
simply produces nothing, silently. Same for NavSat, contacts, and rendering
sensors.

**The world layout:**

| x range | model | μ | what it tests |
|---|---|---|---|
| 0 – 4 | ground plane | 0.9 | baseline |
| 4 – 7 | `low_friction_patch` | 0.08 | wheel slip |
| 10 – 16 | `gps_denied_corridor` | — | GPS dropout |
| > 16 | ground plane | 0.9 | recovery |

**Friction, concretely.** `mu` and `mu2` are Coulomb friction coefficients
along the two principal contact directions; friction force ≤ μN. Baseline
μ = 0.9 is rubber on dry packed earth (cited range 0.7–1.0), and it's set on
*both* the ground plane and the wheels — explicitly, rather than left at ODE's
silent default of 1.0 — so the patch's contrast is against a real number.
Patch μ = 0.08 is ice / wet oil territory (0.05–0.15).

The patch sits at `z = 0.005`, a hair above the ground plane, so ODE resolves
*it* as the contact surface rather than the plane underneath, without visibly
floating.

The corridor is an open-sided carport: four columns and a roof slab, 6 × 4 m
with 3 m clearance — deliberately tall and wide enough to be purely a
sky-occlusion feature, not an obstacle. Obstacle avoidance is M5's job and
gets its own dynamic actors.

### 4.9 `bridge.yaml` — the translation layer

```yaml
- ros_topic_name: "imu"
  gz_topic_name: "imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS
```

**Concept — why a bridge exists at all.** Gazebo Harmonic is an independent
program with its own middleware, **gz-transport**, and its own message types,
`gz.msgs.*` (Protocol Buffers). ROS 2 uses DDS and `sensor_msgs/*`. They do not
interoperate. `ros_gz_bridge` runs as a node with a foot in each, converting
messages field by field.

This is a real architectural difference from Gazebo Classic, where plugins
linked directly against ROS libraries and published ROS messages themselves.
The separation is cleaner — Gazebo doesn't depend on ROS — at the cost of
having to declare every topic you want.

**`direction`** matters: `GZ_TO_ROS` for sensor data, `ROS_TO_GZ` for
`cmd_vel` (commands flow the other way), `BIDIRECTIONAL` for both. Getting it
wrong gives a topic that exists and is permanently empty.

**`/clock` is the most important entry.** Gazebo publishes simulated time;
this bridges it into ROS 2, where every node with `use_sim_time: true` reads
from it. Without it, ROS nodes use wall-clock time while sensor data carries
simulated stamps, and TF lookups fail with extrapolation errors that look like
a broken transform tree.

**`joint_states` has an asymmetric type map:** `gz.msgs.Model` →
`sensor_msgs/msg/JointState`. gz encodes joint positions inside a model
message; the bridge extracts them. Type names on the two sides are frequently
not the "obvious" pair, which is why they're both spelled out.

**What is deliberately *not* bridged: anything carrying TF.** Combined with
the omitted `<tf_topic>` elements in the xacro, there is simply nothing to
bridge — the "exactly one publisher per edge" invariant holds by construction
rather than by remembering to be careful.

### 4.10 `gps_denial_node.py` — the only hand-written node

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry
```

The shebang lets the file be executed directly, which is why
`install(PROGRAMS ...)` puts it in `lib/<pkg>/` with the executable bit. (And
why `.gitattributes` enforcing LF matters: a CRLF shebang makes Linux hunt for
an interpreter named `python3\r`.)

`rclpy` is the ROS 2 Python client library — the bindings to the underlying
C library `rcl`.

```python
class GpsDenialNode(Node):
    def __init__(self):
        super().__init__('gps_denial_node')
```

Subclassing `Node` is the standard rclpy pattern. The string is the node's
default name in the graph. `super().__init__` does the real work: registering
with the middleware, creating the parameter interface, setting up the clock.

```python
        self.declare_parameter('zone_x_min', 10.0)
        ...
        self._x_min = self.get_parameter('zone_x_min').value
```

**Concept — ROS 2 parameters.** They must be *declared* before use (unlike
ROS 1). Declaration establishes the name, type and default; the value can then
be overridden from a launch file, a YAML, or the command line. `.value`
unwraps the typed `Parameter` object into a plain Python float.

Reading into `self._x_min` once at construction is a deliberate simplification
— it means later runtime changes to the parameter are ignored. Fine here (zone
bounds are fixed for a run); a node that needed live retuning would use a
parameter callback instead.

**Why parameters at all instead of constants?** So a different world can
override the zone without editing this file. The node describes *behaviour*;
the launch file supplies the *geometry*.

```python
        self._denied = False

        self.create_subscription(
            Odometry, 'ground_truth/odometry', self._ground_truth_cb, 10)
        self.create_subscription(
            NavSatFix, 'gps/fix_raw', self._fix_cb, 10)
        self._fix_pub = self.create_publisher(NavSatFix, 'gps/fix', 10)
```

`create_subscription(MsgType, topic, callback, qos_depth)`. The `10` is the
QoS history depth — how many messages buffer if callbacks fall behind.

**Topic names have no leading slash**, so they're *relative* and get the
node's namespace prepended. Launching this node under a namespace would
remap all three consistently. A leading `/` would make them absolute and
namespace-proof, which is usually not what you want for a reusable node.

```python
    def _ground_truth_cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        inside = self._x_min <= x <= self._x_max and self._y_min <= y <= self._y_max
        if inside != self._denied:
            state = 'DENIED (entering...)' if inside else 'RESTORED (leaving...)'
            self.get_logger().info(f'GPS {state} at x={x:.2f}, y={y:.2f}')
        self._denied = inside
```

**`msg.pose.pose.position.x` — the double `pose`.** `nav_msgs/Odometry`
contains a `PoseWithCovariance pose`, which itself contains a `Pose pose` and
a `float64[36] covariance`. The nesting exists so pose-plus-uncertainty can be
passed around as one unit. Same pattern for `twist.twist`.

**`self._x_min <= x <= self._x_max`** is Python's chained comparison, exactly
equivalent to the `and` of the two comparisons but evaluating `x` once.

**`if inside != self._denied`** is edge detection: log only on *transitions*,
not on every one of the 50 messages per second. Without it the log is
unusable, and — more importantly — a clean transition log is what makes a
recorded bag interpretable in M6.

**Why use ground truth to decide?** Because it's a *simulation artefact*
standing in for a physical effect. The real robot would lose GPS because a
roof blocks the sky; gz-sim has no line-of-sight model for NavSat, so the
occlusion must be faked, and faking it from true position is the honest way.
Using the *estimated* position would be circular: the estimate depends on GPS,
which would then depend on the estimate.

```python
    def _fix_cb(self, msg: NavSatFix) -> None:
        if self._denied:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self._fix_pub.publish(msg)
```

**The design decision that matters here: republish with a no-fix status
rather than drop the message.**

Dropping messages would be indistinguishable, in a recorded bag, from a
network hiccup or a busy subscriber. An explicit `STATUS_NO_FIX` at the
sensor's own rate gives the denial window an unambiguous start and end, which
is what makes M6's failure-injection plots readable.

It's also what a real GPS receiver does. A receiver that loses lock doesn't
stop talking — it reports no fix. Consumers like `navsat_transform_node` check
`status` and reject the message. Mimicking the real sensor's failure mode
means downstream code doesn't need special-casing.

`COVARIANCE_TYPE_UNKNOWN` closes the loophole: even a consumer that ignores
`status` sees that the covariance is meaningless.

```python
def main():
    rclpy.init()
    node = GpsDenialNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
```

**`rclpy.spin(node)`** blocks forever, processing incoming messages and
dispatching callbacks — the event loop. Without it, subscriptions are
registered but no callback ever fires.

**`try/finally`** guarantees cleanup on Ctrl-C. `spin` raises
`KeyboardInterrupt`; the `finally` still destroys the node and shuts down the
context, releasing middleware resources cleanly rather than leaving a stale
participant in DDS discovery.

### 4.11 `sim.launch.py` — the composition

```python
declare_headless_cmd = DeclareLaunchArgument('headless', default_value='false', ...)
```

Each `DeclareLaunchArgument` creates a `name:=value` command-line override
with a default and a description (shown by `ros2 launch ... --show-args`).

```python
set_env_resource_path = AppendEnvironmentVariable(
    'GZ_SIM_RESOURCE_PATH', description_share)
```

**Why append rather than set.** `GZ_SIM_RESOURCE_PATH` is Gazebo's model
search path. Overwriting it would remove any path already there — including
paths other packages added. Appending is the cooperative behaviour.

```python
gz_sim_server = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_gz_sim'),
                     'launch', 'gz_sim.launch.py')),
    launch_arguments={'gz_args': ['-r -s -v 2 ', world]}.items(),
)
```

**`IncludeLaunchDescription`** composes launch files, the way a function call
composes code. Rather than reimplementing how to start Gazebo, this reuses
`ros_gz_sim`'s own launch file and passes arguments to it. `.items()` is
needed because `launch_arguments` expects an iterable of pairs, not a dict.

**`gz_args`:** `-r` run immediately (don't start paused), `-s` server only,
`-v 2` verbosity. Note again the **trailing space** in `'-r -s -v 2 '` — the
list is concatenated directly, so without it the world path fuses onto the
verbosity flag.

```python
gz_sim_client = IncludeLaunchDescription(
    ..., condition=UnlessCondition(headless), launch_arguments={'gz_args': '-g -v 2'}.items())
```

**`condition=`** makes an action conditional. `IfCondition(x)` runs it when
`x` is true; `UnlessCondition(x)` when false. This is why `headless:=true`
suppresses only the GUI client while the server keeps running — the split that
makes headless CI and batch evaluation runs a one-flag change.

```python
spawn_robot_cmd = Node(
    package='ros_gz_sim', executable='create',
    arguments=['-name', 'fusion_bot', '-topic', 'robot_description',
               '-x', x_pose, '-y', y_pose, '-z', z_pose])
```

`create` is `ros_gz_sim`'s spawner. **`-topic robot_description`** rather than
`-file /path/to.urdf` is the important choice: the model comes from the same
`/robot_description` parameter rviz uses, so there is exactly one source of
truth. Spawning from a file lets the two silently diverge.

`z_pose` defaults to 0.05 — a small drop, so the robot settles onto the ground
under gravity rather than starting interpenetrating it, which ODE resolves by
launching it into the air.

```python
bridge_cmd = Node(
    package='ros_gz_bridge', executable='parameter_bridge',
    parameters=[{'config_file': os.path.join(bringup_share, 'config', 'bridge.yaml'),
                 'use_sim_time': use_sim_time}])
```

`parameter_bridge` can take pairs on the command line, but a config file is
better: version-controlled, commentable, and diffable.

```python
gps_denial_cmd = Node(
    package='fusion_bot_bringup', executable='gps_denial_node.py',
    parameters=[{'zone_x_min': 10.0, 'zone_x_max': 16.0,
                 'zone_y_min': -2.0, 'zone_y_max': 2.0,
                 'use_sim_time': use_sim_time}])
```

The zone bounds mirror `gps_denied_corridor`'s placement in the world: pose
x = 13, roof 6.0 × 4.0 → x ∈ [10, 16], y ∈ [−2, 2]. Kept in the launch file
rather than the node so a different world doesn't require touching source —
**at the cost of a manual-sync hazard**, which is noted in the source and in
the log.

```python
ld = LaunchDescription()
ld.add_action(declare_world_cmd)
...
return ld
```

Actions are added in a deliberate order. Launch doesn't guarantee strict
sequencing (there's no barrier), but ordering plus process startup latency is
enough here: `robot_state_publisher` gets `/robot_description` up before
`create` needs it. A production system would use `RegisterEventHandler` with
`OnProcessStart` for a real dependency guarantee. Worth knowing that's the
robust option and that this file uses the pragmatic one.

---

## 5. Concepts

### Simulated time

Gazebo publishes `/clock`. Nodes with `use_sim_time: true` read time from it
instead of the system clock. This matters because Gazebo may run faster or
slower than real time, and because pausing the sim must pause the whole
system's notion of time.

**Every node in `sim.launch.py` passes `use_sim_time` explicitly.** If one
node misses it, that node timestamps against wall clock while everything else
uses sim time, and TF lookups between them fail with `extrapolation into the
future` — a message that points at TF when the problem is time.

### The gz ↔ ROS boundary

```
   Gazebo Harmonic                    ROS 2
   ───────────────                    ─────
   gz-transport (own middleware)      DDS
   gz.msgs.* (protobuf)               sensor_msgs/*, nav_msgs/*
   plugins are gz systems             nodes
                    └── ros_gz_bridge ──┘
```

Consequences: every topic must be declared to be bridged; type names must be
correct on both sides; and there is a small latency and CPU cost per bridged
topic, which is one more reason not to bridge things you don't need.

### Why simulate at all

- **Ground truth exists.** Without it, quantitative evaluation would need a
  motion-capture rig.
- **Failure injection is repeatable.** An icy patch and a GPS-denied corridor
  are trivially reproducible in sim and expensive or dangerous in reality.
- **Iteration is fast.**

The honest limitation: **the simulator's noise is exactly the noise you asked
for.** Real sensors have temperature-dependent bias, vibration coupling,
multipath, and correlated errors that no simple Gaussian model captures. A
filter tuned only in sim is tuned to a model of reality, not reality. That's
why M3.5 verifies the sim reproduces its declared spec — it's the least you
can do, and it's more than most projects do.

---

## 6. Results and analysis

### What M3 produces

| Topic | Type | Rate | Contents |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | physics | simulated time |
| `/cmd_vel` | `geometry_msgs/Twist` | you | velocity command (ROS → gz) |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | wheel angles |
| `/wheel/odometry` | `nav_msgs/Odometry` | 50 Hz | encoder-only odometry, **no slip model** |
| `/ground_truth/odometry` | `nav_msgs/Odometry` | 50 Hz | true 3D pose and twist |
| `/imu` | `sensor_msgs/Imu` | 200 Hz | noisy angular rate + specific force |
| `/gps/fix_raw` | `sensor_msgs/NavSatFix` | 10 Hz | noisy fix, always valid |
| `/gps/fix` | `sensor_msgs/NavSatFix` | 10 Hz | same, `STATUS_NO_FIX` inside the corridor |

### How to check it's working

```bash
ros2 topic list
ros2 topic hz /imu                    # expect ~200
ros2 topic hz /gps/fix                # expect ~10
ros2 topic echo /imu --once           # frame_id must be imu_link
ros2 run tf2_tools view_frames        # one tree, no orphans

# quantitative: is the noise what you declared?
ros2 topic echo /gps/fix --field latitude | head -40   # compute stdev
```

**Good results:**

- Stationary robot: IMU angular velocity scatters at ~3.5e-3 rad/s around a
  small constant turn-on bias; linear acceleration z reads ≈ +9.81 (an
  accelerometer at rest measures the *reaction* to gravity, not gravity).
- GPS latitude scatter with an empirical stdev near 2.1 m and **longitude
  near 1.65 m** — the anisotropy of §4.4b, not a bug; altitude near 4.2 m.
- Driving forward: `wheel/odometry` and `ground_truth/odometry` agree closely
  on open ground.
- On the low-friction patch: they **diverge** — wheel odometry over-reports
  distance. This is the desired result, not a bug.
- Entering x ∈ [10, 16]: the node logs `DENIED`, and `/gps/fix` shows
  `status: -1`.

**Bad results and their causes:**

| Symptom | Cause |
|---|---|
| Sensor topic exists but is empty | the world is missing the corresponding system plugin (`Imu`, `NavSat`, `Sensors`) |
| GPS jumps by degrees | `preserveFixedJoint` missing, or noise stddev being applied in degrees |
| GPS has no noise at all | the stddev was written in scientific notation and parsed as 0 |
| TF extrapolation errors | some node's `use_sim_time` differs from the rest |
| Robot jitters between two poses in rviz | two publishers on one TF edge — check for a stray `<tf_topic>` |
| Robot launches into the air on spawn | spawn z too low; geometry interpenetrating the ground |
| Sensor `frame_id` empty or wrong | `<gz_frame_id>` missing |
| `cmd_vel` published, nothing moves | bridge `direction` wrong, or a topic-name mismatch |
| Wheels turn but the robot turns the wrong way | left/right `reflect` transposed in the URDF |

### Limitations

- Kinematic differential drive: wheel velocities are commanded, not motor
  torques. No motor electrical dynamics.
- GPS denial is binary. Real urban-canyon degradation is graduated — fewer
  satellites, worse DOP, multipath — not a step function.
- No in-run IMU bias, so the filter isn't yet being asked to track a drifting
  bias.
- Sphere caster with an explicit `mu = 0` override (set in
  `fusion_bot.gazebo.xacro`, *not* the URDF — URDF has no `<surface>`
  element), rather than a steered swivel with its own dynamics. The override
  was initially missing, so the caster silently inherited ODE's default
  nonzero friction and dragged; see the engineering log's post-review
  corrections.
- No `cmd_vel` source is launched; driving is external. M6 needs a repeatable
  scripted trajectory for runs to be comparable.
- Zone bounds are duplicated between the world and the launch file.

---

## 7. Key takeaways

1. **Fixed-joint lumping is real and silent.** A sensor on a lumped-away link
   attaches to the wrong body. `preserveFixedJoint` on sensor joints — but not
   on `base_joint`, because `base_footprint` has no inertia.
2. **Noise density → per-sample sigma requires `× √rate`.** Datasheets quote
   the rate-independent density; discrete simulators need the per-sample
   value.
3. **Bias is worse than noise for dead reckoning.** Noise integrates to √t;
   bias to t, and accelerometer bias to t² in position.
4. **CEP50 → σ is `/1.1774`** via the Rayleigh median.
5. **Never let a simulator plugin publish TF** if a filter will own that edge.
   Make it impossible by construction, not by review.
6. **Ground truth from day one**, as data only, never as TF.
7. **Trust but verify the simulator.** Two separate gz-sim bugs — degrees vs
   metres, and a scientific-notation parse failure — were only found by
   measuring the output against the declared input.
8. **Wheel odometry lies on low friction, and that's the point.** The
   low-friction patch is where fusion earns its keep.

### Interview questions

**Q: What was the hardest bug in this project?**
GPS fixes jumping by tens of degrees while the robot drove straight. I
isolated it by first confirming ground truth was bit-identical for a
stationary robot, so the physics wasn't at fault. It turned out to be two
independent problems stacked. First, `sdformat_urdf` lumps fixed-joint chains
into one rigid body, so `gps_link` was being merged into the chassis and the
sensor's lever arm was computed against the wrong body —
`preserveFixedJoint` fixed that. Second, gz-sim 8.11.0 applies the NavSat
horizontal noise stddev in *degrees* rather than metres, contrary to its own
schema docs. I confirmed that with a calibration run: input 0.001, empirical
output ~0.00109 degrees, a 1:1 ratio. The general lesson is that the symptom
pointed at the GPS sensor and the causes were in URDF conversion and unit
handling.

**Q: How do you know your simulated sensor noise is what you think it is?**
I measured it, and measuring it per-axis is what caught the real bug. Feeding
the degrees-equivalent of my 2.1233 m target through xacro produced *no*
noise, because xacro renders small numbers in scientific notation and the SDF
parser reads `1.9074e-05` as zero — so the value is a plain decimal literal.
More interestingly, my first constant used the *longitude* conversion factor,
which made east exact and inflated north by `1/cos(latitude)`, about 29%. A
single-number check hid that, because "it reproduces ~2.1 m" is true of one
axis. Measuring both axes separately at N = 100 gave 2.27 m north and 1.83 m
east against 2.12 and 1.65 theoretical — which confirmed the mechanism. That's
also the point of M3.5 — a static IMU run
and an Allan-deviation analysis to check the simulated IMU actually
reproduces the BMI088 spec I declared. Verifying a guess against itself proves
nothing, which is why the declared numbers come from real datasheets.

**Q: Why doesn't your DiffDrive plugin publish TF?**
Because `odom → base_link` belongs to the local EKF. If the plugin also
broadcast it, that edge would have two publishers the instant the EKF starts,
and TF would interleave two conflicting transforms with no error message —
just a robot that jitters. I make it impossible by construction: no plugin has
a `<tf_topic>`, and the bridge bridges no TF-carrying topic. I also named the
frame `wheel_odom` and the topic `wheel/odometry` rather than `odom`, so
nothing can mistake raw encoder odometry for the frame.

**Q: Why fake GPS denial in a node instead of using the roof?**
gz-sim's NavSat sensor has no line-of-sight or occlusion model, so a roof does
nothing to a simulated fix — it's set dressing. The node watches ground truth
and, inside the corridor footprint, republishes the fix with `STATUS_NO_FIX`.
I use ground truth rather than the estimate deliberately: using the estimate
would be circular, since the estimate depends on GPS. And I republish at the
sensor rate rather than dropping messages, so the denial window has an
unambiguous start and end in a recorded bag instead of looking like a dropped
message — which is also what a real receiver does when it loses lock.

**Q: What does the low-friction patch actually demonstrate?**
That wheel odometry lies confidently. The DiffDrive plugin integrates actual
wheel rotation with no slip model, so on μ = 0.08 the wheels spin, the plugin
reports metres of travel, and ground truth says the robot barely moved. The
IMU doesn't have that failure mode — it measures actual acceleration. So it's
the case where fusion earns its keep, and it's why the patch is in the world
at all. I set the baseline friction to 0.9 explicitly on both the wheels and
the ground rather than leaving ODE's default of 1.0, so the contrast is
against a physically real number.

**Q: Why is ground truth published as a topic and not as TF?**
Because it's my evaluation reference. If I published it as a TF frame it could
compete with the real `map → odom → base_link` chain, and worse, anything that
accidentally consumed it would make my evaluation measure itself. It's a data
stream for ATE and RPE, nothing more — and I named the frame `ground_truth`,
which nothing else in the project will ever use.

**Q: What's `use_sim_time` and why does it matter?**
It tells a node to read time from the `/clock` topic the simulator publishes
rather than from the system clock. It matters because Gazebo may not run at
real time, and because pausing the sim has to pause the system's notion of
time. If even one node has it set differently, that node timestamps against
wall clock while everything else uses sim time, and TF lookups start failing
with extrapolation errors — which looks like a broken transform tree but is
actually a clock mismatch.

**Q: Why do you need a bridge at all?**
Gazebo Harmonic is an independent program with its own middleware,
gz-transport, and its own protobuf message types. ROS 2 uses DDS and its own
messages. They don't interoperate, so `ros_gz_bridge` runs with a foot in
each and converts field by field. That's a change from Gazebo Classic, where
plugins linked directly against ROS. The separation is cleaner — Gazebo has no
ROS dependency — at the cost of having to declare every topic explicitly,
which in practice I treat as a feature, because it forced me to be
deliberate about what crosses the boundary and made "no TF crosses" trivial to
enforce.
