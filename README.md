# aze_multipurpose_robot

Main ROS 2 workspace for the Aze robots. It holds the bringup, robot models,
simulator, localization and navigation packages. Feature packages (jump,
balance) and shared messages live in their own repos and are pulled into
`src/` with vcstool.

- ROS 2: Jazzy (Ubuntu 24.04)
- Simulator: Gazebo Harmonic

## Build

```bash
cd aze_multipurpose_robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Layout

```
aze_multipurpose_robot/
├── docker/     Docker setup (later)
└── src/        ROS 2 packages
```
