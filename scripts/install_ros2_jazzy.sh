#!/usr/bin/env bash
# Installs ROS 2 Jazzy (Ubuntu 24.04), Gazebo Harmonic, Nav2 and the tools this project needs.
# Run it yourself in a terminal (it asks for your sudo password):
#     bash scripts/install_ros2_jazzy.sh
# Follows the official guide: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
set -euo pipefail

if [[ "$(. /etc/os-release && echo "$VERSION_CODENAME")" != "noble" ]]; then
  echo "This script targets Ubuntu 24.04 (noble). Aborting." >&2
  exit 1
fi

free_gb=$(df --output=avail -BG / | tail -1 | tr -dc '0-9')
if (( free_gb < 10 )); then
  echo "Only ${free_gb} GB free on /. Free at least 10 GB before installing ROS 2." >&2
  exit 1
fi

echo "==> Enabling the 'universe' repository"
sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe

echo "==> Adding the ROS 2 apt source"
ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
rm -f /tmp/ros2-apt-source.deb

echo "==> Installing ROS 2 Jazzy, Gazebo Harmonic, Nav2 and build tools"
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  ros-jazzy-desktop \
  ros-dev-tools \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization \
  ros-jazzy-slam-toolbox \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-launch-testing-ament-cmake \
  libeigen3-dev \
  libgtest-dev \
  python3-pip

echo "==> Initialising rosdep"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

echo "==> Cleaning the apt download cache"
sudo apt-get clean

if ! grep -q "/opt/ros/jazzy/setup.bash" "$HOME/.bashrc"; then
  echo "source /opt/ros/jazzy/setup.bash" >> "$HOME/.bashrc"
  echo "Added 'source /opt/ros/jazzy/setup.bash' to ~/.bashrc"
fi

echo
echo "Done. Open a new terminal and check with:  ros2 doctor --report | head -20"
