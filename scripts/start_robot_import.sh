#!/usr/bin/env bash
# Start the importer with the course Python runtime from any working directory.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
import_python="${ROBOT_IMPORT_PYTHON:-$project_root/local/robot-import-env/bin/python}"
if [[ ! -x "$import_python" ]]; then
    printf 'Python-Umgebung für Roboter-Import fehlt. Anleitung: %s/tools/variant_b/README.md\n' "$project_root" >&2
    exit 1
fi
export ROBOT_IMPORT_ROS_SETUP="${ROBOT_IMPORT_ROS_SETUP:-$project_root/ros2_ws/install/setup.bash}"
exec "$import_python" "$project_root/tools/variant_b/app.py" "$@"
