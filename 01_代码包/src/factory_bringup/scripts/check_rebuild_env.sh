#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash

required_packages=(
  gazebo_ros
  robot_state_publisher
  xacro
  nav2_bringup
  slam_toolbox
  cv_bridge
  image_transport
)

optional_packages=(
  apriltag_ros
  apriltag_msgs
)

echo "[C15_REBUILD] Required ROS 2 packages"
for pkg in "${required_packages[@]}"; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
    echo "[OK] $pkg"
  else
    echo "[MISSING] $pkg"
  fi
done

echo
echo "[C15_REBUILD] Optional but recommended packages"
for pkg in "${optional_packages[@]}"; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
    echo "[OK] $pkg"
  else
    echo "[MISSING] $pkg"
  fi
done
