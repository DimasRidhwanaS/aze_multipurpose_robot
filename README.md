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

First time on a machine only:

```bash
sudo apt install python3-rosdep python3-vcstool python3-colcon-common-extensions
sudo rosdep init
rosdep update
```

Then, from the workspace root (again whenever a package gains a dependency):

```bash
cd aze_multipurpose_robot
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

Rule for contributors: anything a package needs at build or run time goes in its
`package.xml` (`<depend>`, `<exec_depend>`, ...), never only in this README.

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
ros2 launch aze_interface main.launch.py use_sim:=true   # in Gazebo
```

## Layout

```
aze_multipurpose_robot/
├── docker/     Docker setup (later)
└── src/        ROS 2 packages
```
