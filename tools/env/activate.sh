# Sourced by pixi on activation (see pixi.toml). Keeps every path inside the repository.
export OFFROAD_ROOT="${PIXI_PROJECT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/../.." && pwd)}"
export ISAAC_SIM_PATH="${ISAAC_SIM_PATH:-$HOME/isaacsim}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
# Isaac Sim's own ROS 2 libraries must not be mixed with pixi's: nothing from pixi is preloaded.
unset LD_PRELOAD
if [ -f "$OFFROAD_ROOT/ros2_ws/install/local_setup.bash" ] && [ -n "$BASH_VERSION" ]; then
  . "$OFFROAD_ROOT/ros2_ws/install/local_setup.bash"
elif [ -f "$OFFROAD_ROOT/ros2_ws/install/local_setup.sh" ]; then
  AMENT_CURRENT_PREFIX="$OFFROAD_ROOT/ros2_ws/install" . "$OFFROAD_ROOT/ros2_ws/install/local_setup.sh"
fi
