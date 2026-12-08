#!/usr/bin/env bash
# pixi run check : what is installed, what is missing, and the command that fixes it
cd "$(dirname "$0")/.."
ok() { printf '  \e[32mok\e[0m    %s\n' "$1"; }
no() { printf '  \e[31mmiss\e[0m  %s  ->  %s\n' "$1" "$2"; }
ISAAC=${ISAAC_SIM_PATH:-$HOME/isaacsim}
echo "Isaac Sim"
[[ -x $ISAAC/python.sh ]] && ok "$ISAAC" || no "Isaac Sim at $ISAAC" "export ISAAC_SIM_PATH=<your install>"
echo "ROS 2 (pixi)"
command -v ros2 >/dev/null && ok "ros2 ($ROS_DISTRO, $RMW_IMPLEMENTATION)" || no "ros2" "run this as: pixi run check"
[[ -f ros2_ws/install/local_setup.bash ]] && ok "ros2_ws built" || no "ros2_ws build" "pixi run build"
echo "Assets"
python tools/fetch_assets.py --list | sed 's/^/  /'
echo "Worlds"
n=0; for w in worlds/*/; do f=$w$(basename $w).usda; [[ -f $f ]] && { n=$((n+1)); ok "$f$([[ -f $w/nav/experiments.yaml ]] && echo '  (+ experiments.yaml)')"; }; done
[[ $n -gt 0 ]] || no "no built world" "pixi run world w2   (or pixi run fetch-assets --with worlds)"
echo "Robots"
m=0; for r in robots/*/; do n=$(basename $r); f=$(find $r -name "${n}_ros.usd*" 2>/dev/null | awk "{print length, \$0}" | sort -n | head -1 | cut -d" " -f2-); [[ -n $f ]] && { m=$((m+1)); ok "$f"; }; done
[[ $m -gt 0 ]] || no "no robot with ROS 2 graphs" "docs: Tutorials > Jackal (or pixi run fetch-assets --with robots)"
