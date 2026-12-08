#!/usr/bin/env bash
# pixi run sim <world> <robot> [sN] [launch args...]
#   pixi run sim w2 jackal            robot on the world's spawn pad
#   pixi run sim w4 warthog s3        robot at spawn point s3 of worlds/w4_*/nav/experiments.yaml
#   pixi run sim w6 jackal s2 headless:=true rviz:=true
set -e
cd "$(dirname "$0")/.."
if [[ $# -lt 2 ]]; then sed -n 2,5p "$0"; exit 1; fi
world=$1; robot=$2; shift 2
start=""; if [[ $1 =~ ^s[0-9]+$ ]]; then start=$1; shift; fi
if [[ ! -f ros2_ws/install/local_setup.bash ]]; then
  echo "[sim] first run: building ros2_ws"; pixi run build >/dev/null
fi
. ros2_ws/install/local_setup.bash
exec ros2 launch offroad_sim_bringup spawn.launch.py world:="$world" robot:="$robot" ${start:+start:=$start} "$@"
