#!/usr/bin/env bash
# pixi run description <robot>   -> robot_state_publisher with robots/<robot>/<robot>.urdf.xacro (Ctrl+C to stop)
set -e; cd "$(dirname "$0")/.."
[[ -n "$1" ]] || { echo "usage: pixi run description <robot>  (one of: $(ls robots | tr '\n' ' '))"; exit 1; }
[[ -f ros2_ws/install/local_setup.bash ]] || pixi run build >/dev/null
. ros2_ws/install/local_setup.bash
r=$1; shift
exec ros2 launch offroad_sim_bringup robot_description.launch.py robot:="$r" "$@"
