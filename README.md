# aze_multipurpose_robot

Main ROS 2 workspace for the Aze robots. It holds the bringup, robot models,
simulator, localization and navigation packages. Feature packages (jump,
balance) and shared messages live in their own repos and are pulled into
`src/` with vcstool.

- ROS 2: Jazzy (Ubuntu 24.04)
- Simulator: Gazebo Harmonic

## Install dependencies

Every package lists what it needs in its `package.xml`. `rosdep` reads them all
and installs the missing ones with apt, in one go.

**0. ROS 2 itself** (rosdep can't install ROS): Ubuntu 24.04 + ROS 2 Jazzy from
the [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
(`ros-jazzy-ros-base` is enough; `ros-jazzy-desktop` adds RViz tools).
Gazebo Harmonic comes in through rosdep in step 2.

**Quick way:** after step 0, one script does steps 1 and 2 (and falls back to its own
apt list if rosdep fails):

```bash
./install_dependencies.sh          # rosdep, with the apt list as backup
./install_dependencies.sh --apt    # apt list only
```

Or by hand:

**1. Tools, first time on a machine only:**

```bash
sudo apt install python3-rosdep python3-vcstool python3-colcon-common-extensions
sudo rosdep init
rosdep update
```

**2. Everything the packages need**, from the workspace root. Run it again after
every `git pull` or `vcs import`, since packages can gain dependencies:

```bash
cd aze_multipurpose_robot
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy
```

If a key can't be resolved, rosdep stops and names it: fix that instead of
skipping it.

**Not covered by rosdep:** code that isn't released as apt packages (for example
the micro-ROS agent, Livox driver) is pulled in as source with vcstool and built
by colcon. Those steps will be listed here when they are added.

Rule for contributors: anything a package needs at build or run time goes in its
`package.xml` (`<depend>`, `<exec_depend>`, ...), never only in this README. Add the
apt name to `APT_PACKAGES` in `install_dependencies.sh` too, so the backup stays complete.

## Build

```bash
cd aze_multipurpose_robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch aze_interface main.launch.py                 # robot in RViz
ros2 launch aze_interface main.launch.py use_sim:=true   # in Gazebo (driving, sensors, navigation)
ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco   # in MuJoCo (leg control)
```

## Layout

```
aze_multipurpose_robot/
├── install_dependencies.sh   installs everything (rosdep + backup apt list)
├── docker/                   Docker setup (later)
└── src/                      ROS 2 packages
```
