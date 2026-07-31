# M2 — The robot model: URDF, xacro, TF and inertia

[← M1](M1-environment.md) · [Index](../LEARNING_GUIDE.md) · Next: [M3 — Simulation](M3-simulation.md)

---

## 1. Objective

**Problem solved.** A robot has to be *described* before it can be simulated,
visualised, or reasoned about geometrically. M2 produces that description:
which rigid bodies exist, how they connect, where each sensor sits, and what
each body's mass distribution is.

**Why this matters more than it sounds.** The description is not decoration.
It is the source of three separate things the rest of the project depends on:

1. **The TF tree** — every sensor fusion operation is a coordinate transform.
   If `imu_link` is in the wrong place, the EKF fuses correct data with
   incorrect geometry and produces a confidently wrong answer.
2. **The physics model** — masses and inertia tensors determine how the robot
   accelerates, tips, and slips. M6's wheel-slip experiment is only
   meaningful if the robot has plausible dynamics.
3. **The lever arms** — the deliberate sensor offsets that make M3.5 and M4
   non-trivial.

**Difference from M1.** M1 produced empty packages. M2 fills the description
package with an actual robot and adds the first thing that runs
(`display.launch.py`).

**Definition of done.** rviz2 shows the complete robot, the TF tree is a
single connected tree with the expected frames, and dragging the joint
sliders spins the wheels. No physics engine involved — that is deliberate,
because it isolates "is the model right?" from "is the simulation right?"

---

## 2. Overall workflow

```
  fusion_bot.urdf.xacro           ← you write this
    ├── includes materials.xacro
    ├── includes inertial_macros.xacro
    └── includes fusion_bot.gazebo.xacro  (inert without a simulator)
                  │
          `xacro` expands macros and ${...} expressions
                  │
          plain URDF XML string
                  │
      published as the /robot_description parameter
                  │
        robot_state_publisher reads it
                  │
      ┌───────────┴────────────┐
      │                        │
 fixed joints            movable joints
 → static TF             → needs /joint_states
      │                        │
      │              joint_state_publisher_gui (M2)
      │              or Gazebo's JointStatePublisher (M3)
      └───────────┬────────────┘
                  │
              /tf, /tf_static
                  │
              rviz2 renders
```

**Why each step is necessary:**

- **xacro** — URDF is verbose and has no variables. Two wheels differing only
  by a sign would be 30 duplicated lines. xacro adds properties, expressions
  and macros, and expands to plain URDF.
- **`/robot_description` as a parameter** — this is the ROS 2 convention: the
  model is published once, and every node that needs it (rviz, the spawner,
  Nav2) reads the same string. There is one source of truth.
- **`robot_state_publisher`** — turns the model plus current joint positions
  into TF. Fixed joints become `/tf_static` (published once, latched);
  movable joints become `/tf` at the rate joint states arrive.
- **`joint_state_publisher_gui`** — stands in for the thing that would
  normally report wheel positions. In M2 there is no such thing, so a GUI
  with sliders provides them. In M3, Gazebo takes over this role.

---

## 3. Implementation — file by file

### `urdf/fusion_bot.urdf.xacro` — the robot

Structure, top to bottom: includes → physical parameters → links and joints →
Gazebo include (last).

**Why the Gazebo include is last.** xacro resolves `${...}` in definition
order. `fusion_bot.gazebo.xacro` references `wheel_radius`, `track_width` and
others, so those properties must already be defined. Putting it at the top
with the other includes fails with an undefined-property error.

### `urdf/inertial_macros.xacro` — mass distribution

Three macros: `box_inertia`, `cylinder_inertia`, `sphere_inertia`. Called by
every link.

### `urdf/materials.xacro` — rviz colours

Named colours referenced by `<material name="..."/>` in the links. The IMU is
deliberately orange and the GPS deliberately blue, because the off-centre
mounting is the point of the milestone and needs to be visible at a glance.

### `launch/display.launch.py` — verification without physics

Starts three nodes: `robot_state_publisher`, `joint_state_publisher_gui`,
`rviz2`. Nothing else.

### `rviz/fusion_bot.rviz` — saved rviz configuration

Which displays are enabled (RobotModel, TF, Grid), fixed frame, camera pose.
Committed so the verification view is reproducible rather than reconstructed
by hand each time.

---

## 4. Code walkthrough

### 4.1 The physical parameters

```xml
<xacro:property name="chassis_length" value="0.45"/>
<xacro:property name="chassis_width"  value="0.35"/>
<xacro:property name="chassis_height" value="0.20"/>
<xacro:property name="chassis_mass"   value="12.0"/>
```

`xacro:property` is a named constant. Referenced later as
`${chassis_length}`. `${...}` is xacro's expression syntax and evaluates
arithmetic: `${chassis_length/2.0 - 0.05}` is computed at expansion time.
`pi` and `sqrt()` are available.

**Why these values.** Small outdoor-UGV scale — roughly a scaled-down
Jackal-class research platform. The reasoning is not cosmetic: GPS fusion is
only meaningful when GPS noise (σ ≈ 2.1 m) is small relative to the distances
travelled. On a tabletop robot the noise dwarfs the workspace and the whole
study is meaningless.

### 4.2 Derived, not eyeballed

```xml
<xacro:property name="caster_z" value="${-(wheel_radius - caster_radius)}"/>
```

**Read this as a physical statement.** The wheels have radius 0.08 and their
axles are at `base_link` height, so their contact patch is 0.08 below
`base_link`. The caster is a sphere of radius 0.03; for *its* contact point to
also land 0.08 below `base_link`, its centre must sit at
`-(0.08 - 0.03) = -0.05`.

Getting this wrong is not a cosmetic bug: too low and the caster lifts the
drive wheels off the ground, so the robot spins its wheels in place; too high
and it never touches, so the chassis rocks on two contact points.

```xml
<xacro:property name="imu_offset_z"
  value="${chassis_ground_clearance + chassis_height + imu_mast_height}"/>
```

= 0.02 + 0.20 + 0.05 = **0.27 m**. Written as a sum of physical quantities
rather than as `0.27`, so that changing the chassis height moves the IMU
automatically. Had this been a flat number smaller than the roof height
(0.22), the IMU box would render *inside* the opaque chassis — invisible in
rviz despite a perfectly valid link and joint. That symptom looks like "my
link didn't load."

### 4.3 The `base_footprint` / `base_link` pair

```xml
<link name="base_footprint"/>

<joint name="base_joint" type="fixed">
  <parent link="base_footprint"/>
  <child  link="base_link"/>
  <origin xyz="0 0 ${wheel_radius}" rpy="0 0 0"/>
</joint>
```

`base_footprint` is a link with **no geometry and no inertia** — it is
literally one line. This is the REP-105 convention: a virtual frame sitting on
the ground directly below the robot, which 2D navigation reasons about. Nav2's
costmaps care about where the robot's footprint is on the floor, not where its
centre of mass is.

`base_link` is the body, `wheel_radius` above it — i.e. at wheel-axle height.
It sits at x = 0, y = 0 on the line between the two axles, which is the
differential-drive **instantaneous centre of rotation**. That choice is what
makes the wheel-odometry Jacobian in M3.5 clean: when the robot spins in
place, `base_link` does not translate.

Nothing publishes a parent for `base_footprint` yet. That becomes `odom`'s
job in M4.

### 4.4 A link, dissected

```xml
<link name="base_link">
  <visual>
    <origin xyz="0 0 ${chassis_ground_clearance + chassis_height/2.0}"/>
    <geometry><box size="0.45 0.35 0.20"/></geometry>
    <material name="chassis_grey"/>
  </visual>
  <collision> ... same box ... </collision>
  <xacro:box_inertia mass="12.0" x="0.45" y="0.35" z="0.20">
    <origin xyz="0 0 ${chassis_ground_clearance + chassis_height/2.0}"/>
  </xacro:box_inertia>
</link>
```

Three independent blocks, and they do **not** have to match:

| Block | Used by | Purpose |
|---|---|---|
| `<visual>` | rviz, Gazebo rendering | what it looks like |
| `<collision>` | physics engine | what it bumps into |
| `<inertial>` | physics engine | how it responds to force |

They are separate because in real projects they differ: a detailed mesh for
visual, a cheap convex primitive for collision (collision checking against a
50k-triangle mesh is slow), and an inertia tensor that reflects the real part.
Here all three use the same box, which is honest for a box-shaped chassis.

**Why `<origin>` is offset in all three.** The link's frame is at axle height,
but the chassis body sits above that. `chassis_ground_clearance +
chassis_height/2 = 0.02 + 0.10 = 0.12` puts the box's *centre* 0.12 m above
the link origin, so its underside sits 0.02 m above the axle line. This is
the standard URDF idiom: the link frame is wherever it is kinematically
convenient, and geometry is offset into place.

### 4.5 The wheel macro — xacro's real value

```xml
<xacro:macro name="wheel" params="prefix reflect">
  <link name="${prefix}_wheel_link">
    <visual>
      <origin xyz="0 0 0" rpy="${pi/2} 0 0"/>
      <geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry>
    </visual>
    ...
  </link>
  <joint name="${prefix}_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child  link="${prefix}_wheel_link"/>
    <origin xyz="0 ${reflect * track_width/2.0} 0"/>
    <axis xyz="0 1 0"/>
  </joint>
</xacro:macro>

<xacro:wheel prefix="left"  reflect="1"/>
<xacro:wheel prefix="right" reflect="-1"/>
```

**`params="prefix reflect"`** — the macro's arguments. `${prefix}` builds
names by string substitution, so the expansion yields `left_wheel_link` and
`right_wheel_link`.

**`reflect`** is ±1, so `${reflect * track_width/2.0}` gives +0.20 for the
left wheel and −0.20 for the right. Left is **positive y** because REP-103 is
x-forward, y-**left**, z-up.

**`rpy="${pi/2} 0 0"` on the geometry.** URDF's `<cylinder>` is always defined
with its axis along local Z. A wheel's axis must point along the robot's Y, so
the geometry is rotated +90° about X. `rpy` is roll-pitch-yaw in radians,
applied in the fixed-axis X-Y-Z convention.

**`type="continuous"`** — a revolute joint with no limits, i.e. it can spin
forever. A `revolute` joint would require `<limit lower= upper=>`; `fixed`
means no motion; `prismatic` slides.

**`<axis xyz="0 1 0"/>`** — the joint's rotation axis in the *child* link's
frame. Forward rolling about +Y follows from the right-hand rule under
REP-103. Transposing the left and right wheels is a classic silent bug: the
robot drives correctly but turns the wrong way, which looks like a controller
sign error.

### 4.6 The inertia macros

```xml
<xacro:macro name="box_inertia" params="mass x y z *origin">
  <inertial>
    <xacro:insert_block name="origin"/>
    <mass value="${mass}"/>
    <inertia
      ixx="${mass/12.0 * (y*y + z*z)}" ixy="0" ixz="0"
      iyy="${mass/12.0 * (x*x + z*z)}" iyz="0"
      izz="${mass/12.0 * (x*x + y*y)}"/>
  </inertial>
</xacro:macro>
```

**`*origin` — the starred parameter.** The `*` means "this parameter is an
entire XML block, not a string." The caller passes it as the macro's body:

```xml
<xacro:box_inertia mass="12.0" x="0.45" y="0.35" z="0.20">
  <origin xyz="0 0 0.12"/>      ← this whole element becomes *origin
</xacro:box_inertia>
```

and `<xacro:insert_block name="origin"/>` pastes it in. This is how a macro
accepts structured XML rather than a flat attribute.

**The physics.** The moment of inertia tensor `I` relates angular velocity to
angular momentum: `L = Iω`, and torque to angular acceleration: `τ = Iα`. It
is the rotational analogue of mass. For a solid box of uniform density, the
standard results are:

```
Ixx = m(y² + z²)/12       ← resistance to rotation about x, from the y and z extents
Iyy = m(x² + z²)/12
Izz = m(x² + y²)/12
```

The pattern is worth remembering: rotation about an axis is resisted by mass
distributed *away* from that axis, i.e. by the other two dimensions.
Off-diagonal products of inertia are zero because the box's own axes are its
principal axes — a symmetry argument, not an approximation.

Cylinder (axis along local z): `Ixx = Iyy = m(3r² + L²)/12`, `Izz = mr²/2`.
Sphere: `I = (2/5)mr²` on all three axes.

**The rotation trick — the cleverest part of this file.** The cylinder
formula above assumes the revolution axis is local Z. The wheels roll about
Y. Rather than re-deriving a rotated tensor by hand (`I' = R I Rᵀ`, easy to
get wrong), the wheel macro passes the *same* `rpy="${pi/2} 0 0"` used for the
visual geometry:

```xml
<xacro:cylinder_inertia mass="0.8" radius="0.08" length="0.04">
  <origin xyz="0 0 0" rpy="${pi/2} 0 0"/>
</xacro:cylinder_inertia>
```

URDF's `<inertia>` is *defined* as being expressed in the frame given by
`<origin>`. The parser (KDL) does the `R I Rᵀ` rotation into the link frame
itself. So the geometry and the inertia are guaranteed consistent, because
they use the identical rotation.

**Honest limitation.** Uniform density is an approximation. A real hub-motor
wheel puts most of its mass at the rim and in the motor, so its true `Izz`
exceeds the solid-cylinder value — meaning the sim's wheels spin up slightly
too easily. Defensible here (only the physics engine sees the tensor; the EKF
never does) but worth stating rather than hiding.

### 4.7 The sensor mounts

```xml
<xacro:property name="imu_offset_x" value="0.15"/>
<xacro:property name="imu_offset_z" value="0.27"/>   <!-- derived -->
```

**IMU lever arm:** √(0.15² + 0.27²) ≈ **0.31 m** from `base_link`.

An IMU measures **specific force** — the non-gravitational acceleration of
the sensor itself. For a sensor rigidly mounted at offset `r` from a body's
rotation centre, the acceleration at the sensor is:

```
a_sensor = a_centre  +  α × r  +  ω × (ω × r)
                       ↑          ↑
                  tangential   centripetal
```

Both extra terms are zero if `r = 0`, which is exactly what mounting the IMU
at the origin buys you and exactly what makes it a tutorial simplification.
With `r ≈ 0.31 m` and a spin rate of ω = 2 rad/s, the centripetal term alone
is `ω²r ≈ 1.24 m/s²` — an eighth of a g, far above the accelerometer's noise
floor (σ ≈ 0.021 m/s²). It is a real signal, and a filter that ignores it
will attribute it to translation.

```xml
<xacro:property name="gps_offset_x" value="-0.10"/>
<xacro:property name="gps_offset_z" value="0.32"/>   <!-- derived -->
```

**GPS lever arm:** √(0.10² + 0.32²) ≈ **0.34 m**, mounted rearward and higher
than the IMU, because a real patch antenna needs unobstructed sky view above
everything else on the roof. A physical siting constraint, not styling.

**The GPS error mode is different in kind from the IMU's.** GPS is a
*position* sensor, so what matters is a **heading-dependent** lever arm.
`navsat_transform_node` (M4) looks up base_link → gps_link from TF and
rotates that offset into the world frame using the *current yaw estimate*
before fusing. If yaw is off by `ψ_err`, the offset is rotated wrong by that
much and injects a position error of about:

```
error ≈ L · sin(ψ_err)
```

At L = 0.34 m, ψ_err = 5° gives ≈ 3 cm — before the GPS's own noise. This is
why heading initialisation quality gets its own section in M4's observability
discussion, and it is the concrete reason a robot with a well-sited antenna
still needs good heading.

Both masts also carry a thin support cylinder in the same link, so the sensor
does not render as a floating disconnected box. Lumped into the same link
rather than given its own joint, because a rigid permanent bracket has no
reason to have a degree of freedom.

### 4.8 `display.launch.py`, line by line

```python
from launch import LaunchDescription
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
```

A launch file is a Python module that defines `generate_launch_description()`
returning a `LaunchDescription`. The launch system imports it, calls that
function, and executes the resulting actions.

```python
xacro_file = PathJoinSubstitution(
    [FindPackageShare('fusion_bot_description'), 'urdf', 'fusion_bot.urdf.xacro']
)
```

**Concept — substitutions.** These are *deferred* values: objects that are
resolved when the launch runs, not when the Python executes. `FindPackageShare`
resolves to the package's `share/` directory in the install tree via the ament
index. `PathJoinSubstitution` is `os.path.join` for substitutions.

*Why not just `os.path.join(get_package_share_directory(...), ...)`?* Both
work. Substitutions compose with launch arguments that are not known until
runtime; plain Python strings do not. Using substitutions consistently means
a value can later be swapped for a launch argument without restructuring.
(`sim.launch.py` uses both styles — the plain form where the value is fixed
at launch-description construction time.)

```python
robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
```

Three things stacked:

1. **`Command([...])`** — a substitution that runs a shell command at launch
   time and substitutes its stdout. Here it runs `xacro <file>`, whose stdout
   is the expanded URDF XML.
2. **The trailing space in `'xacro '`** — the list elements are concatenated
   directly, so without it the command becomes `xacro/path/to/file`. A classic
   silent break.
3. **`ParameterValue(..., value_type=str)`** — forces launch to treat the
   result as a plain string. Launch otherwise infers parameter types from
   content, and a large XML blob can be mis-inferred. Being explicit removes
   the ambiguity.

```python
Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    name='robot_state_publisher',
    output='screen',
    parameters=[{'robot_description': robot_description,
                 'use_sim_time': use_sim_time}],
)
```

`package` + `executable` locate the binary in `install/<pkg>/lib/<pkg>/`.
`name` overrides the node's runtime name. `output='screen'` sends its stdout
to the terminal rather than only to a log file — without it, a node that
crashes on startup does so silently.

**What `robot_state_publisher` actually does:** parses the URDF, subscribes
to `/joint_states`, and publishes TF. Fixed joints go to `/tf_static` once
(latched via transient-local QoS, so nodes starting later still receive
them); movable joints go to `/tf` every time joint states arrive.

```python
Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', ...)
```

There is no controller and no simulator in M2, so nothing knows where the
wheels are. This GUI publishes `/joint_states` from slider positions. It is a
stand-in, and in M3 Gazebo's `JointStatePublisher` plugin replaces it. **Both
must never run at once** — two publishers on `/joint_states` makes the wheels
jitter between two conflicting positions.

```python
DeclareLaunchArgument('use_sim_time', default_value='false', ...)
```

Declares a launch argument, overridable as `ros2 launch ... use_sim_time:=true`.
Defaults to `false` here because there is no simulator publishing `/clock`. It
is declared anyway for consistency with the later launch files that reuse this
pattern.

---

## 5. Concepts

### URDF vs xacro vs SDF

| | URDF | xacro | SDF |
|---|---|---|---|
| What | ROS's robot description XML | a macro preprocessor for XML | Gazebo's scene description |
| Scope | one robot, tree-structured | any XML | whole worlds, arbitrary graphs |
| Variables | none | properties, expressions, macros | limited |
| Used here | the expansion target | what is actually written | the world, plus the conversion target |

xacro expands to URDF; `sdformat_urdf` converts URDF to SDF when Gazebo loads
the model. Two translation steps, each with its own failure modes — M3 hits
one of them.

**URDF's fundamental limitation:** it can only express a **tree**. Every link
has exactly one parent joint. Closed kinematic chains — a four-bar linkage, a
differential — cannot be represented. SDF can. Not a problem for this robot.

### The TF tree produced

```
base_footprint
    └── base_link                    (fixed, +0.08 z)
         ├── left_wheel_link         (continuous, y=+0.20)
         ├── right_wheel_link        (continuous, y=−0.20)
         ├── caster_link             (fixed, x=−0.175, z=−0.05)
         ├── imu_link                (fixed, x=+0.15, z=+0.27)
         └── gps_link                (fixed, x=−0.10, z=+0.32)
```

Everything except the wheels is a fixed joint, so almost the entire tree is
`/tf_static` — published once at startup and latched.

**Debugging commands worth memorising:**

```bash
ros2 run tf2_tools view_frames        # writes frames.pdf of the whole tree
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 topic echo /tf_static --once
check_urdf <(xacro fusion_bot.urdf.xacro)   # parse-check without ROS
```

### Why verify without physics

Isolating variables. If the model is verified in rviz first, then any problem
that appears in M3 is a *simulation* problem, not a model problem. Debugging
both at once means every symptom has two possible causes.

---

## 6. Results and analysis

**Output:** a `/robot_description` parameter, a complete TF tree, and a robot
rendered in rviz.

**Good result:**

- RobotModel shows chassis, two wheels, caster, an orange IMU box on a post
  and a blue GPS puck on a taller post. Nothing floating, nothing embedded.
- TF display shows one connected tree rooted at `base_footprint`.
- Dragging the sliders spins the wheels about the correct axis.
- `check_urdf` reports the expected link and joint counts with no warnings.

**Bad results, and what each means:**

| Symptom | Likely cause |
|---|---|
| A link is missing from rviz but present in `check_urdf` | geometry embedded inside another opaque body — check the z offset against the roof height |
| "No transform from [x] to [map]" | rviz's Fixed Frame is set to a frame nothing publishes; set it to `base_footprint` |
| Robot appears but wheels don't move | `joint_state_publisher_gui` not running, or `/joint_states` not reaching `robot_state_publisher` |
| Wheels spin about the wrong axis | `<axis>` or the geometry `rpy` wrong |
| Robot renders sunk into the grid | `base_joint` z offset ≠ `wheel_radius` |
| `check_urdf` complains about a disconnected link | typo in a parent/child name |
| Everything looks right but the robot turns the wrong way (M3) | left/right `reflect` transposed |

**Limitations:**

- Primitives only, no meshes.
- Uniform-density inertia.
- The caster is a sphere, not a steered swivel with its own dynamics — the
  usual simplification when caster dynamics are not under study.

  **Watch this one.** A sphere is not automatically frictionless. URDF has no
  `<surface>`/`<friction>` element at all, so without an explicit Gazebo-side
  override the collision inherits ODE's default *nonzero* friction and the
  caster drags like a fixed skid — corrupting exactly the clean
  differential-drive kinematics its placement is meant to stay out of the way
  of. That override (`mu = 0`, `mu2 = 0`) lives in
  `fusion_bot.gazebo.xacro` under `<gazebo reference="caster_link">`, because
  Gazebo-only physics data has no home in a plain URDF file. It was initially
  missing; see the engineering log's post-review corrections entry.

  General lesson worth carrying: **a comment describing intent is not the
  same as a parameter implementing it.** "Modelled as frictionless" was true
  as a design intent and false as a fact for as long as no `mu` was set, and
  nothing errored.
- No sensors are *simulated* yet; only their mounting frames exist.

---

## 7. Key takeaways

1. **The URDF is the source of the TF tree**, and TF geometry errors produce
   confidently wrong fusion, not error messages.
2. **`base_footprint` → `base_link`** is REP-105: a virtual ground-projected
   frame for 2D planning, above which sits the body at axle height, which is
   also the rotation centre.
3. **Visual, collision and inertial are independent** and, in real projects,
   different.
4. **Inertia tensors are computed from geometry**, with the rotation handled
   by passing the same `rpy` to the macro rather than re-deriving `R I Rᵀ`.
5. **The sensors are deliberately off-centre**, and the two offsets create
   *different kinds* of error: a specific-force lever arm for the IMU, a
   heading-dependent position lever arm for the GPS.
6. **Derived expressions beat literals** — `caster_z` and the mast heights are
   written as physical relationships so they stay correct when a dimension
   changes.

### Interview questions

**Q: Walk me through your TF tree.**
`base_footprint` at the root — a virtual, ground-projected frame with no
geometry, which is what 2D costmaps reason about, per REP-105. `base_link` is
fixed above it at wheel-radius height; it is the chassis body and also the
differential-drive rotation centre, so a spin in place doesn't translate it,
which keeps the odometry Jacobian clean. Off `base_link` hang the two
continuous wheel joints and three fixed joints for the caster, IMU and GPS.
Above `base_footprint`, `odom` and `map` get added in M4 by the two EKFs —
one publisher per edge, always.

**Q: Why is your IMU not at the robot's centre?**
Because on a real robot it never is, and mounting it at the origin hides the
lever-arm terms. An IMU measures specific force at its own location:
`a_sensor = a_centre + α × r + ω × (ω × r)`. With r ≈ 0.31 m and a 2 rad/s
spin, the centripetal term alone is about 1.24 m/s², roughly sixty times the
accelerometer's noise sigma. So it's a real signal my filter has to account
for, not a rounding error. The GPS antenna is offset too, but its error mode
is different — it's a position sensor, so the offset gets rotated into the
world frame using the current yaw estimate, which makes the resulting error
heading-dependent: about `L·sin(ψ_err)`, ~3 cm at 5° of heading error.

**Q: How did you compute your inertia tensors?**
Closed-form uniform-density formulas for box, cylinder and sphere, in xacro
macros, evaluated from the same dimension and mass properties the geometry
uses — so the two can't drift apart. For the wheels, the cylinder formula
assumes the revolution axis is local Z, but they roll about the robot's Y. I
pass the same `rpy` I use for the visual into the macro's origin block and let
the URDF parser do the `R I Rᵀ` rotation, rather than hand-deriving a rotated
tensor. The honest limitation is that uniform density is an approximation — a
real hub-motor wheel has its mass at the rim, so its true `Izz` is higher.

**Q: What's the difference between visual, collision and inertial?**
Visual is rendering, collision is what the physics engine tests contacts
against, inertial is mass and the inertia tensor. They're deliberately
separate because they usually differ in practice — a detailed mesh for
visual, a cheap convex primitive for collision because collision-checking a
50k-triangle mesh is slow, and an inertia tensor reflecting the real part.

**Q: What is `base_footprint` for?**
It's the REP-105 virtual frame projected onto the ground under the robot,
with no geometry or inertia. Nav2's 2D costmaps reason about where the robot's
footprint is on the floor, not where its centre of mass is, so having an
explicit ground-projected frame keeps the 2D planner and the 3D estimator
from having to agree about z.

**Q: Why xacro instead of writing URDF directly?**
URDF has no variables, expressions or macros. Two wheels differing only by a
sign would be duplicated blocks that can drift apart. With xacro, the wheel is
one macro instantiated twice with `reflect="1"` and `reflect="-1"`, and every
dimension is a named property used by the geometry, the inertia *and* the
Gazebo plugin config — so the differential-drive plugin's `wheel_radius` is
literally the same symbol as the one that drew the cylinder. They can't fall
out of sync.

**Q: You verified this without a simulator. Why?**
To isolate variables. Once the model is known-good in rviz, anything that
breaks in M3 is a simulation problem. If I'd brought both up together, every
symptom would have had two candidate causes.
