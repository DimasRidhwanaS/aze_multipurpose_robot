#!/usr/bin/env bash
# Install everything aze_multipurpose_robot needs, in one go.
#
#   ./install_dependencies.sh            rosdep first, the apt list below as a backup
#   ./install_dependencies.sh --apt      skip rosdep, install the apt list directly
#
# Needs: Ubuntu 24.04 with ROS 2 Jazzy already installed (this script can't install ROS):
#   https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
#
# The main list of dependencies is each package's package.xml (rosdep reads those).
# APT_PACKAGES below is the backup copy: when a package.xml gains a dependency,
# add its apt name here too.
set -euo pipefail

ROS_DISTRO_WANTED=jazzy
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---------------------------------------------------------------- backup list
# Tools
TOOLS=(
  python3-rosdep
  python3-vcstool
  python3-colcon-common-extensions
)
# Everything the packages in src/ declare, as apt names
APT_PACKAGES=(
  # build
  ros-jazzy-ament-cmake
  # launch
  ros-jazzy-launch
  ros-jazzy-launch-ros
  ros-jazzy-ament-index-python
  python3-yaml
  # aze_robot_model / aze_interface: description + viewing
  ros-jazzy-xacro
  ros-jazzy-robot-state-publisher
  ros-jazzy-joint-state-publisher
  ros-jazzy-joint-state-publisher-gui
  ros-jazzy-rviz2
  # aze_core_simulator: Gazebo Harmonic + bridge
  ros-jazzy-ros-gz-sim
  ros-jazzy-ros-gz-bridge
  # aze_core_simulator: MuJoCo (model builder + viewer)
  ros-jazzy-mujoco-vendor
  ros-jazzy-rclpy
  ros-jazzy-std-msgs
  # aze_core_simulator: ros2_control in MuJoCo
  ros-jazzy-mujoco-ros2-control
  ros-jazzy-controller-manager
  ros-jazzy-joint-state-broadcaster
  ros-jazzy-imu-sensor-broadcaster
  ros-jazzy-position-controllers
  ros-jazzy-effort-controllers
  # aze_core_localization_2d
  ros-jazzy-robot-localization
  ros-jazzy-nav2-amcl
  ros-jazzy-nav2-map-server
  ros-jazzy-nav2-lifecycle-manager
  ros-jazzy-pointcloud-to-laserscan
  ros-jazzy-slam-toolbox
  ros-jazzy-nav2-rviz-plugins
  # aze_core_navigation_2d
  ros-jazzy-nav2-controller
  ros-jazzy-nav2-planner
  ros-jazzy-nav2-smoother
  ros-jazzy-nav2-behaviors
  ros-jazzy-nav2-bt-navigator
  ros-jazzy-nav2-waypoint-follower
  ros-jazzy-nav2-velocity-smoother
  ros-jazzy-nav2-costmap-2d
  ros-jazzy-nav2-navfn-planner
  ros-jazzy-nav2-regulated-pure-pursuit-controller
  # aze_core_safety
  ros-jazzy-nav2-collision-monitor
  # aze_teleop
  ros-jazzy-twist-mux
  ros-jazzy-teleop-twist-keyboard
  ros-jazzy-teleop-twist-joy
  ros-jazzy-joy
  # aze_interface hardware link (micro_ros_agent itself is source, from aze.repos)
  ros-jazzy-topic-tools
  ros-jazzy-micro-ros-msgs
)

# ---------------------------------------------------------------- checks
say() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
die() { printf '\n\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

. /etc/os-release
[ "${VERSION_ID:-}" = "24.04" ] || echo "WARNING: tested on Ubuntu 24.04, this is ${PRETTY_NAME:-unknown}"
[ -f "/opt/ros/${ROS_DISTRO_WANTED}/setup.bash" ] || die "ROS 2 ${ROS_DISTRO_WANTED} not found in /opt/ros. Install it first (see the link at the top of this file)."
# shellcheck disable=SC1090
set +u; source "/opt/ros/${ROS_DISTRO_WANTED}/setup.bash"; set -u

install_apt_list() {
  say "Installing the backup apt list (${#APT_PACKAGES[@]} packages)"
  sudo apt-get install -y "${APT_PACKAGES[@]}"
}

# ---------------------------------------------------------------- tools
say "Installing tools: ${TOOLS[*]}"
sudo apt-get update
sudo apt-get install -y "${TOOLS[@]}"

if [ "${1:-}" = "--apt" ]; then
  install_apt_list
  say "Done (apt list only)."
  exit 0
fi

# ---------------------------------------------------------------- source repos
if [ -f "${WS}/aze.repos" ]; then
  say "Pulling source repos listed in aze.repos into src/"
  # already-cloned repos are left as they are (update them with: vcs pull src)
  if ! vcs import --skip-existing "${WS}/src" < "${WS}/aze.repos"; then
    echo "WARNING: some repos in aze.repos could not be cloned (no access, or no commit on"
    echo "         the listed branch yet). Continuing with what is in src/."
  fi
fi

# ---------------------------------------------------------------- rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  say "First-time rosdep setup"
  sudo rosdep init
fi
say "Updating rosdep"
rosdep update --rosdistro "${ROS_DISTRO_WANTED}"

say "Installing what every package.xml in src/ declares"
if rosdep install --from-paths "${WS}/src" --ignore-src -y --rosdistro "${ROS_DISTRO_WANTED}"; then
  say "Done. Build with: cd ${WS} && colcon build --symlink-install"
else
  echo "rosdep could not install everything (see the message above). Falling back to the apt list."
  install_apt_list
  say "Done via the backup list. Tell the maintainers which rosdep key failed."
fi
