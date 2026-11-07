#!/usr/bin/env bash
set -euo pipefail
if [[ ${EUID} -eq 0 ]]; then
  RUN_AS_ROOT=()
else
  RUN_AS_ROOT=(sudo)
fi
"${RUN_AS_ROOT[@]}" apt-get update
"${RUN_AS_ROOT[@]}" apt-get install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-turtlebot3-navigation2 ros-jazzy-turtlebot3-description \
  ros-jazzy-turtlesim ros-jazzy-ros-gz ros-jazzy-tf2-ros \
  ros-jazzy-webots-ros2-driver ros-jazzy-webots-ros2-turtlebot python3-colcon-common-extensions python3-yaml \
  python3-matplotlib python3-pil python3-venv xvfb
