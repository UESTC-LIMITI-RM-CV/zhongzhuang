#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_comm_prefix="/home/amov/workspace/ros2/install"
opencv_prefix="${HOME}/.local/opencv-4.14"
cv_bridge_prefix="${HOME}/.local/opencv414_bridge_ws/install"

if [[ ! -f "${ros_comm_prefix}/setup.bash" ]]; then
  echo "ROS communication workspace not found: ${ros_comm_prefix}/setup.bash" >&2
  exit 1
fi

if [[ ! -f "${project_dir}/install/setup.bash" ]]; then
  echo "Project workspace has not been built: ${project_dir}/install/setup.bash" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "${ros_comm_prefix}/setup.bash"
if [[ -f "${cv_bridge_prefix}/setup.bash" ]]; then
  source "${cv_bridge_prefix}/setup.bash"
fi

# The workspace was renamed in the past and its generated prefix aggregation
# still lists retired algorithm packages. Load only the two packages used by
# the current production entry point so stale paths cannot affect startup.
source "${project_dir}/install/reference_auto_aim/share/reference_auto_aim/package.bash"
source "${project_dir}/install/bringup/share/bringup/package.bash"

if [[ -d "${opencv_prefix}/lib" ]]; then
  export LD_LIBRARY_PATH="${opencv_prefix}/lib:${LD_LIBRARY_PATH:-}"
fi

exec ros2 launch bringup full_system.launch.py "$@"
