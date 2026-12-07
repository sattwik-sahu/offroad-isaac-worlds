#!/usr/bin/env bash
# Full pipeline for one world:  tools/build_world.sh configs/<world>.yaml [--no-tour] [--no-bench] [--previews]
#   generate (USD layers + nav) -> PhysX settle of dynamic bodies -> preview renders -> spline tour video -> FPS bench
set -eo pipefail
cd "$(dirname "$0")/.."
CFG=$1; NAME=$(basename "$CFG" .yaml); W=worlds/$NAME
ISAAC=${ISAAC_SIM_DIR:-$HOME/isaacsim}
source tools/usd_env.sh
# claim the world (lets several build lanes share one queue)
mkdir -p worlds/.locks
mkdir "worlds/.locks/$NAME" 2>/dev/null || { echo "== skip $NAME (claimed by another lane)"; exit 0; }
filt() { grep -E "$1" | grep -v "GoldenMalay\|PalmLeaves" || true; }
echo "== generate $NAME";   kpy tools/generate_world.py "$CFG" 2>&1 | filt "\[gen\] (layer|route check|obstacles|groundcover|DONE)|Traceback|Error"
echo "== settle";           "$ISAAC/python.sh" tools/settle_dynamic.py "$W" 2>&1 | filt "\[settle\]|Traceback"
kpy tools/make_views.py "$W"
if [[ " $* " == *" --previews "* ]]; then echo "== previews";         "$ISAAC/python.sh" tools/render_views.py --stage "$W/$NAME.usda" --views "$W/nav/views.json" --out "$W/previews" --settle 200 --no-viewport 2>&1 | filt "Traceback|MDLC" ; ls "$W"/previews/*.jpg | wc -l; fi
if [[ " $* " != *" --no-tour "* && -f tools/render_tour.py ]]; then
  echo "== tour"; "$ISAAC/python.sh" tools/render_tour.py "$W" 2>&1 | filt "\[tour\] (wrote|[0-9]+ spline)|Traceback"
fi
if [[ " $* " == *" --no-bench "* ]]; then exit 0; fi
echo "== bench (1280x720 RTX camera + OS1-128 RTX LiDAR + physics)"
"$ISAAC/python.sh" tools/render_views.py --stage "$W/$NAME.usda" --views "$W/nav/bench_views.json" --out "$W/nav" --settle 30 --bench-seconds 60 --lidar --play --no-viewport 2>&1 | filt "BENCH"
rm -f "$W"/nav/b?_*.jpg "$W"/nav/spawn_robot_eye.jpg
