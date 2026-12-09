#!/usr/bin/env bash
# Wine invokes this fixed host executable with the request directory as one argument.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export ROBOT_IMPORT_ROS_SETUP="${ROBOT_IMPORT_ROS_SETUP:-$here/../../ros2_ws/install/setup.bash}"
unset PYTHONHOME PYTHONPATH
exec /usr/bin/python3 "$here/wine_ros_bridge.py" "$@"
