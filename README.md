# aze_multipurpose_robot

Main ROS 2 workspace for the Aze robots. It holds the bringup, robot models,
simulator, localization and navigation packages. Feature packages (jump,
balance) and shared messages live in their own repos and are pulled into
`src/` with vcstool.

- ROS 2: Jazzy (Ubuntu 24.04)
- Simulators: Gazebo Harmonic (driving, sensors, navigation), MuJoCo (leg control)

## Get the source

```bash
git clone https://github.com/DimasRidhwanaS/aze_multipurpose_robot.git
cd aze_multipurpose_robot
vcs import src < aze.repos      # aze_msgs, jump and balance features, micro-ROS agent
```

`aze.repos` lists the repos pulled into `src/`. Each stays its own git repo: commit and
push inside its folder. Update them all with `vcs pull src`. (`install_dependencies.sh`
also runs the import.)

## Install dependencies

Every package lists what it needs in its `package.xml`. `rosdep` reads them all
and installs the missing ones with apt, in one go.

**0. ROS 2 itself** (rosdep can't install ROS): Ubuntu 24.04 + ROS 2 Jazzy from
the [official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
(`ros-jazzy-ros-base` is enough; `ros-jazzy-desktop` adds RViz tools).
Gazebo Harmonic and MuJoCo come in through rosdep in step 2.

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
source install/setup.bash      # zsh: source install/setup.zsh
```

## Run

```bash
ros2 launch aze_interface main.launch.py                 # robot in RViz
ros2 launch aze_interface main.launch.py use_sim:=true   # in Gazebo (driving, sensors, navigation)
ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco   # in MuJoCo (leg control)
```

In Gazebo, localization (EKF + AMCL) and Nav2 start too: send a goal with RViz "2D Goal Pose".

Each robot's settings are in `src/aze_interface/config/<robot>/` (`common.yaml`, `hardware.yaml`,
`localization.yaml`, `navigation.yaml`, `features.yaml`).

### Making a map

Drive around with SLAM on (Nav2 goals or by hand), then save the map. AMCL loads it next time.

```bash
ros2 launch aze_interface main.launch.py use_sim:=true slam:=true      # build a map
ros2 run nav2_map_server map_saver_cli -f ~/aze_maps/room1              # save it (in another terminal)
ros2 launch aze_interface main.launch.py use_sim:=true map:=~/aze_maps/room1.yaml   # use it
```

In Gazebo the world's own exact map is used by default, so SLAM is only needed for new places
(and the real robot).

### Driving by hand

Manual commands override Nav2 while you send them; half a second after you stop, Nav2 carries
on. The safety layer still applies. In a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/cmd_vel_teleop
ros2 launch aze_interface main.launch.py use_sim:=true joystick:=true    # gamepad: hold LB, use the sticks
```

Emergency stop (and release with `false`):

```bash
ros2 topic pub --once /e_stop std_msgs/msg/Bool "{data: true}" --qos-durability transient_local
```

### Real robot

Without `use_sim`, `main.launch.py` connects the real robot through `hardware.launch.py`: the
micro-ROS agent talks to the ESP32 over USB serial, and relays copy the firmware's topics to the
names the rest of the stack uses. Port, baud rate and topic pairs are in
`config/<robot>/esp32.yaml`.

Not tested yet (no ESP32), so it is off by default:

```bash
ros2 launch aze_interface main.launch.py                         # no robot: standing pose in RViz
ros2 launch aze_interface main.launch.py use_hardware:=true      # real robot (ESP32 on /dev/ttyUSB0)
ros2 launch aze_interface main.launch.py use_hardware:=true device:=/dev/ttyACM0
```

The serial port needs your user in the `dialout` group (`sudo usermod -aG dialout $USER`, then log in again).

### Features

Features (jump, balance) live in their own repos and are started by `features.launch.py`
(included by `main.launch.py`; `use_features:=false` turns them off). Which ones start is set in
`config/<robot>/features.yaml`. A feature that isn't cloned and built is skipped with a message.

```bash
ros2 launch aze_interface features.launch.py only:=jump    # one feature on its own
```

A feature package `aze_<name>_feature` must provide `launch/aze_<name>_feature.launch.py` taking
`params_file` (its `config/<robot>/<name>.yaml`, or `''`), `use_sim_time` and `robot`.

## Layout

```
aze_multipurpose_robot/
├── aze.repos                 repos pulled into src/ (vcstool)
├── install_dependencies.sh   installs everything (rosdep + backup apt list)
├── docker/                   Docker setup (later)
└── src/
    ├── aze_interface/        bringup: main.launch.py, config/<robot>/
    ├── aze_models/           robot description (base, sensors, assembled robots)
    ├── aze_simulator/        methods/gazebo, methods/mujoco
    ├── aze_localization/     methods/odom_ekf, methods/amcl, methods/slam_toolbox
    ├── aze_navigation/       methods/nav2
    ├── aze_safety/           collision monitor, e-stop, command timeout
    ├── aze_teleop/           command mux, keyboard / joystick driving
    ├── aze_msgs/             (aze.repos) shared messages
    ├── aze_jump_feature/     (aze.repos)
    └── aze_balance_feature/  (aze.repos)
```
