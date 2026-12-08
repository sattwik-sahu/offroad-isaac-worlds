#!/usr/bin/env bash
# pixi run isaacsim [extra isaac-sim.sh args]
# Opens the normal Isaac Sim GUI ($ISAAC_SIM_PATH/isaac-sim.sh) with
#   * Isaac Sim's own bundled ROS 2 Jazzy libraries (nothing from pixi is put on PATH / LD_LIBRARY_PATH),
#   * AMENT_PREFIX_PATH pointing at the pixi environment, so "File > Import from ROS2 URDF Node" can resolve
#     package:// meshes of descriptions installed by pixi (clearpath_platform_description, ...),
#   * the same RMW and ROS_DOMAIN_ID as `pixi shell`, so ros2 CLI tools see Isaac Sim's topics.
# Nothing in the Isaac Sim installation is changed.
PREFIX="${CONDA_PREFIX:?run this through pixi: pixi run isaacsim}"
ISAAC="${ISAAC_SIM_PATH:-$HOME/isaacsim}"
strip() { local out="" p; IFS=: read -ra parts <<< "$1"; for p in "${parts[@]}"; do
  [[ -z "$p" || "$p" == "$PREFIX"* || "$p" == "$OFFROAD_ROOT/ros2_ws"* ]] || out="${out:+$out:}$p"; done; echo "$out"; }
export PATH="$(strip "$PATH")"
export LD_LIBRARY_PATH="$(strip "${LD_LIBRARY_PATH:-}")"
unset PYTHONPATH PYTHONHOME LD_PRELOAD CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PYTHON_VERSION ROS_VERSION
for v in $(env | grep -oE '^(CONDA|PIXI)[A-Z_]*'); do unset "$v"; done
export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:-$PREFIX}"   # pixi env + ros2_ws/install: package:// lookups only
unset ROS_DISTRO   # set = "a ROS is sourced": Isaac Sim would then skip its bundled Jazzy libraries
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec "$ISAAC/isaac-sim.sh" "$@"
