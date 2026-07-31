# M1 — Environment, workspace, packages

[← Learning guide index](../LEARNING_GUIDE.md) · Next: [M2 — The robot model](M2-robot-model.md)

Assumes the [shared primer](../LEARNING_GUIDE.md#shared-primer).

---

## 1. Objective

**Problem solved.** Before any robot exists, there has to be somewhere for it
to live: a build workspace, a dependency set, and a package structure that
won't need reorganising later. M1 produces an empty but *correct* skeleton.

**Why it was created as its own milestone.** Two reasons, both specific to
this project:

1. The WSL2 build-location problem (§5) is a genuine trap that costs hours if
   discovered at M3 instead of M1.
2. The two-package split is an architectural decision, not a formality. Doing
   it after code exists means moving files and fixing every path.

**Difference from "previous model":** there is no previous milestone. M1 is
the base case.

**Definition of done.** `ros2 pkg list | grep fusion_bot` prints both
packages. Nothing runs. That is the correct outcome.

---

## 2. Overall workflow

```
 1. Install ROS 2 Jazzy + Gazebo Harmonic + robot_localization + Nav2
                              │
 2. Create two packages:  fusion_bot_description   fusion_bot_bringup
                              │
 3. Put the colcon workspace on ext4 (~/ros2_ws), symlink sources in from /mnt/c
                              │
 4. colcon build --symlink-install
                              │
 5. source install/setup.bash  →  packages discoverable
                              │
 6. Configure the shell: ROS_DOMAIN_ID, discovery range, auto-source
```

**Why each step is necessary:**

- **Step 1** — every later milestone is composition of existing packages.
  Nothing here is written from scratch that already exists.
- **Step 2** — the split determines what can be reused on real hardware.
- **Step 3** — WSL2 crossing into the Windows filesystem is slow and
  symlink-unreliable. This is the single highest-value decision in M1.
- **Step 4** — colcon *installs* files; the source tree is not what runs.
- **Step 5** — `source` is what puts the install tree on the search paths.
  Skipping it is the most common "package not found" cause.
- **Step 6** — DDS discovery defaults do not suit WSL2.

---

## 3. Implementation — file by file

### `SETUP.md`

Not code — the reproducible install procedure. It exists so the environment
can be rebuilt, and so a reader can see the dependency reasoning (why
`ros-jazzy-ros-gz` is a metapackage, why `nav2-bringup` is installed but not
depended on at runtime).

### `src/fusion_bot_description/package.xml`

The package manifest. Declares name, version, maintainer, licence, build
type, and dependencies. `rosdep` reads this to install system packages;
`colcon` reads it to order the build.

```xml
<buildtool_depend>ament_cmake</buildtool_depend>

<exec_depend>xacro</exec_depend>
<exec_depend>robot_state_publisher</exec_depend>
<exec_depend>joint_state_publisher_gui</exec_depend>
<exec_depend>rviz2</exec_depend>
```

**Dependency kinds, and why this package uses only `exec_depend`:**

| Tag | Meaning |
|---|---|
| `buildtool_depend` | needed to *run the build* (the build system itself) |
| `build_depend` | needed at compile time (headers, libraries to link) |
| `exec_depend` | needed at *runtime* only |
| `test_depend` | needed only when running tests |

This package ships data files — xacro, meshes, rviz configs. Nothing is
compiled, so nothing is needed at build time; those packages merely have to
be present when something launches. Declaring them as `build_depend` would
work but would be a lie about the dependency structure, and would slow
parallel builds by adding false ordering constraints.

**Why the description package has no Gazebo dependency.** That is the whole
point of the split. If a real robot were built tomorrow, this package would
be used unchanged.

### `src/fusion_bot_description/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.8)
project(fusion_bot_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes rviz launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

Despite the name, this package compiles nothing. CMake is used purely as an
installer.

**The critical line is `install(DIRECTORY ...)`.** ROS 2 packages find each
other through the **ament index** and the `install/` tree, *not* the source
tree. Any file a launch file opens must be explicitly installed into
`share/<package_name>/`. Forgetting this produces the single most common
newcomer error: the file plainly exists in `src/`, and the launch file
insists it does not, because it was never copied to `install/`.

`ament_package()` must be the **last** call — it generates the index entries
and environment hooks, and anything after it is ignored.

### `src/fusion_bot_bringup/package.xml` and `CMakeLists.txt`

Same structure, different content. This package depends on
`fusion_bot_description`, `ros_gz_sim`, `ros_gz_bridge`, `rclpy`,
`robot_localization`, `navigation2` — i.e. everything sim- and
runtime-specific that the description package deliberately avoids.

Its `CMakeLists.txt` has one extra block:

```cmake
install(PROGRAMS
  scripts/gps_denial_node.py
  DESTINATION lib/${PROJECT_NAME}
)
```

**`install(PROGRAMS ...)` vs `install(DIRECTORY ...)`:** `PROGRAMS` sets the
executable bit. **`lib/<pkg>/` vs `share/<pkg>/`:** `ros2 run` and launch's
`Node(executable=...)` search `lib/<package>/` for executables; `share/` is
for data. Putting a script in `share/` makes `ros2 run` report it as not
found even though the file is installed.

Adding one Python node to a CMake package this way — rather than converting
the package to `ament_python` or adding `ament_cmake_python` — is the
lightweight idiom for a package that is mostly data with one script.

### `.gitignore`

`build/`, `install/`, `log/`, `__pycache__/`, bag directories. Build products
are reproducible; committing them bloats the repo and creates merge
conflicts on binaries.

### `.gitattributes`

```
* text=auto eol=lf
```

Line-ending normalisation. The repo is edited on Windows and executed on
Linux. Without this, a Python script can be committed with CRLF endings, and
its shebang line becomes `#!/usr/bin/env python3\r`. Linux then looks for an
interpreter literally named `python3\r` and reports:

```
/usr/bin/env: 'python3\r': No such file or directory
```

Worth recognising on sight — it points at the interpreter, but the problem is
the line ending.

---

## 4. Code walkthrough — the shell configuration

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

**What `source` does here.** These scripts set `AMENT_PREFIX_PATH`,
`PYTHONPATH`, `LD_LIBRARY_PATH`, `PATH` and the ament index location. Until
they run, `ros2` either does not exist or cannot see your packages. `source`
(not execution) is required because the variables must land in the *current*
shell, not a child process.

Order matters: the workspace overlay is sourced second so it takes precedence
over the system underlay for any package present in both.

```bash
export ROS_DOMAIN_ID=42
```

**Concept — DDS discovery.** ROS 2 has no master or broker. Nodes find each
other by broadcasting discovery packets. Every node sharing a domain ID on
the same network discovers every other one automatically. On a shared LAN
this means someone else's `/cmd_vel` could reach your robot. The domain ID
partitions the space (it maps to a UDP port offset). Pinning a non-default
value avoids crosstalk.

*This is the closest thing to a security consideration in the project.* ROS 2
does have a security layer (SROS2 / DDS-Security: authentication, access
control, encryption via certificates), but it is off by default and is not
used here — everything is on localhost. Worth knowing the answer exists if
asked.

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

WSL2's virtual network adapter has no real multicast peer. DDS's default
discovery can stall waiting on it — a hang with no error message, which is
the worst kind. Restricting discovery to the local host fixes it and, as a
bonus, guarantees isolation.

---

## 5. Concepts

### colcon, ament, and the three trees

```
~/ros2_ws/
  src/        symlinks → the git repo on /mnt/c    ← what you edit
  build/      intermediate CMake artifacts          ← disposable
  install/    what actually runs                    ← what ROS 2 searches
  log/        per-invocation build logs
```

`colcon build` walks `src/`, finds every `package.xml`, topologically sorts
by dependency, and builds each package into `build/` then installs it into
`install/`.

**`--symlink-install`** makes data files (launch, YAML, xacro) symlinks into
the source tree rather than copies. Editing a YAML then takes effect on the
next launch with no rebuild. Only compiled code and *newly added* files
require a rebuild. This is the standard development-time flag; production
builds omit it.

### Why the build must not run on `/mnt/c`

WSL2 reaches Windows drives through `drvfs`, a 9p-protocol translation layer.
Every file operation crosses a process boundary. colcon does an enormous
number of small file operations, so the penalty is roughly an order of
magnitude — and `--symlink-install` behaves inconsistently across the
boundary because Windows and Linux disagree about what a symlink is.

The arrangement used here:

```
/mnt/c/.../Nav2 Sensor Fusion/src/fusion_bot_description   ← real files, git, Windows editors
~/ros2_ws/src/fusion_bot_description                        ← symlink to the above
~/ros2_ws/{build,install,log}                               ← native ext4, fast
```

You get Windows-side editing and Linux-side build speed. The one thing to
remember: because `install/` symlinks back into `/mnt/c`, editing an existing
YAML needs no rebuild, but *adding* a file does.

### Package structure as an architectural claim

The split is a testable claim: "the robot description does not depend on the
simulator." It stays true only if enforced. The moment
`fusion_bot_description/package.xml` gains `<exec_depend>ros_gz_sim</exec_depend>`,
the claim is false and the split is decoration.

Note that `fusion_bot.gazebo.xacro` lives in the *description* package and
declares Gazebo plugins — but declaring them is not the same as depending on
them. URDF parsers that know nothing of Gazebo (`check_urdf`, rviz's
RobotModel display) ignore every `<gazebo>` element entirely, so the file is
inert without a simulator. This is why M2's rviz verification needed no
conditional include.

---

## 6. Results and analysis

**Output of M1:** two installed packages and a working build.

**How to verify:**

```bash
ros2 pkg list | grep fusion_bot
# fusion_bot_bringup
# fusion_bot_description

ros2 pkg prefix fusion_bot_description
# /home/<user>/ros2_ws/install/fusion_bot_description

ls $(ros2 pkg prefix fusion_bot_description)/share/fusion_bot_description
# launch  meshes  rviz  urdf        ← the install() worked
```

**Good result:** both packages listed; `share/` contains the installed
directories.

**Bad results and what they mean:**

| Symptom | Cause |
|---|---|
| `Package not found` | `install/setup.bash` not sourced, or the build failed |
| Package found, but a launch file can't open a data file | missing from `install(DIRECTORY ...)` |
| `ros2 run` says executable not found | script installed to `share/` instead of `lib/` |
| Build succeeds but is glacially slow | building on `/mnt/c` |
| `rosdep` fails on an unknown key | dependency name doesn't match a rosdep rule |

**Limitations of this milestone:** nothing runs. There is no robot, no
simulation, no test beyond "it builds". That is by design — the milestone
exists to make everything after it cheap.

**Open item:** the working tree is not yet a git repository. `.gitignore` and
`.gitattributes` are present but nothing is committed. This should be fixed
before the CI milestone.

---

## 7. Key takeaways

1. **ROS 2 runs from `install/`, not `src/`.** Any file a node opens must be
   explicitly installed.
2. **`--symlink-install` decouples data edits from rebuilds** — but not new
   files, and not compiled code.
3. **Executables go in `lib/<pkg>/`; data goes in `share/<pkg>/`.**
4. **Dependency tags encode when a dependency is needed**, and using the
   right one is a statement about architecture.
5. **DDS discovery is automatic and network-wide** — bound it deliberately.
6. **On WSL2, build on ext4 and edit on `/mnt/c`.**

### Interview questions

**Q: Why two packages rather than one?**
So the robot description carries no simulator dependency. `fusion_bot_description`
depends only on `xacro`, `robot_state_publisher` and `rviz2`, meaning a real
hardware bringup could reuse it unchanged. All composition — sim, bridge,
EKF, Nav2 — lives in `fusion_bot_bringup`. It is also a check on myself: the
day the description package needs a sim dependency, the separation has
failed.

**Q: What does `colcon build --symlink-install` actually do?**
colcon finds every `package.xml` under `src/`, topologically sorts them by
declared dependencies, and builds each into `build/` then installs into
`install/`. `--symlink-install` symlinks data files instead of copying them,
so editing a launch file or YAML takes effect on the next launch without a
rebuild. Compiled code and newly added files still need one.

**Q: A launch file can't find a file that's plainly there. What's wrong?**
It's in `src/` but not in `install/`. ROS 2 resolves package paths through
the ament index, which points at the install tree. The file needs to be in
the `install(DIRECTORY ...)` list in `CMakeLists.txt`, followed by a rebuild.

**Q: What's the difference between `build_depend` and `exec_depend`?**
`build_depend` is needed at compile time — headers, link libraries.
`exec_depend` is needed only when the code runs. A package that ships only
data files, like the description package here, needs no build dependencies at
all. Getting this right keeps the dependency graph honest and avoids false
build-ordering constraints.

**Q: How do ROS 2 nodes find each other, given there's no master?**
DDS discovery. Nodes broadcast participant announcements; anyone on the same
domain ID and network discovers them and negotiates QoS-compatible
connections. `ROS_DOMAIN_ID` partitions the space. On WSL2 I restrict
discovery to localhost, because the virtual adapter has no real multicast
peer and DDS can hang waiting on it.

**Q: Why is building on the Windows filesystem a problem under WSL2?**
Windows drives are reached through `drvfs`, a 9p translation layer, so every
file operation crosses a process boundary. colcon does a huge number of small
file operations, so the penalty is about an order of magnitude, and
`--symlink-install` is unreliable across the boundary. I keep the repo on
`/mnt/c` for git and Windows-side editing, and symlink the packages into a
colcon workspace on ext4.
