#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ ! -r /opt/ros/lyrical/setup.bash ]]; then
  printf 'ROS 2 Lyrical is required at /opt/ros/lyrical.\n' >&2
  exit 1
fi
unset PYTHONHOME PYTHONPATH
set +u
source /opt/ros/lyrical/setup.bash
set -u
cd "$project_root/ros2_ws"
exec colcon build --symlink-install --packages-select \
  robot_import_bringup "$@"
