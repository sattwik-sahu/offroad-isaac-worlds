#!/usr/bin/env bash
# Build one world:  tools/build_world.sh <world>|configs/<world>.yaml [--previews] [--bench] [--tour]
#   generate (USD layers, nav maps, experiments.yaml) -> PhysX settle of dynamic bodies
#   --previews  render still previews      --bench  60 s FPS benchmark (RTX camera + LiDAR)
#   --tour      fly-through video (only if tools/render_tour.py is present)
# Isaac Sim is taken from $ISAAC_SIM_PATH (default ~/isaacsim).
set -eo pipefail
cd "$(dirname "$0")/.."
CFG=$1
[[ -f "$CFG" ]] || CFG=$(ls configs/${1}*.yaml 2>/dev/null | head -1)
[[ -f "$CFG" ]] || { echo "usage: $0 <world name|configs/<world>.yaml> [--previews] [--bench] [--tour]"; exit 1; }
NAME=$(basename "$CFG" .yaml); W=worlds/$NAME
source tools/usd_env.sh
ISAAC=$ISAAC_SIM_PATH

opt() { [[ " ${ARGS} " == *" $1 "* ]]; }
ARGS="$*"
filt() { grep -E "$1" | grep -v "GoldenMalay\|PalmLeaves" || true; }
echo "== generate $NAME";   kpy tools/generate_world.py "$CFG" 2>&1 | filt "\[gen\] (layer|route check|obstacles|groundcover|easter|experiments|DONE)|Traceback|Error"
echo "== settle";           "$ISAAC/python.sh" tools/settle_dynamic.py "$W" 2>&1 | filt "\[settle\]|Traceback"
kpy tools/make_views.py "$W"
if opt --previews; then
  echo "== previews"
  "$ISAAC/python.sh" tools/render_views.py --stage "$W/$NAME.usda" --views "$W/nav/views.json" --out "$W/previews" --settle 200 --no-viewport 2>&1 | filt "Traceback|MDLC"
fi
if opt --tour && [[ -f tools/render_tour.py ]]; then
  echo "== tour"; "$ISAAC/python.sh" tools/render_tour.py "$W" 2>&1 | filt "\[tour\] (wrote|[0-9]+ spline)|Traceback"
fi
if opt --bench; then
  echo "== bench (1280x720 RTX camera + OS1-128 RTX LiDAR + physics)"
  "$ISAAC/python.sh" tools/render_views.py --stage "$W/$NAME.usda" --views "$W/nav/bench_views.json" --out "$W/nav" --settle 30 --bench-seconds 60 --lidar --play --no-viewport 2>&1 | filt "BENCH"
  rm -f "$W"/nav/b?_*.jpg "$W"/nav/spawn_robot_eye.jpg
fi
echo "== package (one self-contained file)"; kpy tools/package_world.py "$W" 2>&1 | filt "\[package\]"
echo "== done: $W/$NAME.usda  +  $W/$NAME.usdz (share this one)"
