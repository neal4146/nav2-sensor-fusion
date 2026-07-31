# Milestone 1 — Environment setup

Target: ROS 2 Jazzy / Ubuntu 24.04 (WSL2) / Gazebo Harmonic.

## 1. Install dependencies

```bash
sudo apt update

# Gazebo Harmonic + the ROS<->gz bridge.
# ros-jazzy-ros-gz is a metapackage: it pulls ros_gz_sim (launch/spawn),
# ros_gz_bridge (topic translation) and ros_gz_interfaces (msg types).
# On Jazzy this resolves to Harmonic via the GZ_VERSION default.
sudo apt install -y ros-jazzy-ros-gz

# EKF / UKF state estimation + navsat_transform_node
sudo apt install -y ros-jazzy-robot-localization

# Nav2 stack. navigation2 = the servers; nav2-bringup = reference launch
# files and params we will read but not depend on at runtime.
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup

# Description-side tooling
sudo apt install -y ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
                    ros-jazzy-robot-state-publisher ros-jazzy-rviz2

# Build tooling
sudo apt install -y python3-colcon-common-extensions python3-rosdep
```

## 2. Verify

```bash
source /opt/ros/jazzy/setup.bash
gz sim --versions          # expect 8.x  (Harmonic)
ros2 pkg list | grep -E 'ros_gz|robot_localization|nav2_bringup'
```

## 3. Build location — important on WSL2

Keep the git repo here on the Windows Desktop (so Windows-side editors and
git work), but **do not run `colcon build` against `/mnt/c`**. WSL2 reaches
Windows drives through the `drvfs`/9p translation layer; it is roughly an
order of magnitude slower for the many-small-file I/O colcon does, and
symlink-install behaves inconsistently across the boundary.

Instead, put the colcon workspace on the native ext4 filesystem and symlink
the source packages in:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
ln -s "/mnt/c/Users/Acer/Desktop/Nav2 Sensor Fusion/src/fusion_bot_description" .
ln -s "/mnt/c/Users/Acer/Desktop/Nav2 Sensor Fusion/src/fusion_bot_bringup" .
```

`build/`, `install/` and `log/` then live in `~/ros2_ws`, off the Windows
filesystem, while the sources you edit stay in the repo.

## 4. First build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y -r      # -r: don't die on the
                                                        # exec_depends we haven't
                                                        # created content for yet
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep fusion_bot
```

`--symlink-install` symlinks data files (launch, YAML, xacro) into `install/`
instead of copying them. Edits to a YAML or launch file then take effect on
the next `ros2 launch` with no rebuild. Only C++/Python *code* changes still
need `colcon build`. This is the standard development-time flag.

## 5. Shell setup

Add to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

# Every ROS2 node on the LAN with a matching ROS_DOMAIN_ID discovers every
# other one automatically (DDS multicast discovery). Pinning a non-zero ID
# avoids crosstalk with anything else on the network.
export ROS_DOMAIN_ID=42

# WSL2 has no real multicast peer, so restrict discovery to this host.
# Also avoids a common WSL2 hang where DDS waits on the vEthernet adapter.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## Expected result

`ros2 pkg list | grep fusion_bot` prints both packages. Nothing runs yet —
the packages are empty shells at this point.
