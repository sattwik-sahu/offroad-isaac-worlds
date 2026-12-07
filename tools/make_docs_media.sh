#!/usr/bin/env bash
# Regenerate the screenshots and GIFs used by the documentation site (docs/assets/media).
# Optional private layers (/World/EasterEggs) are switched off for every capture.
#
#   tools/make_docs_media.sh [jackal_usd] [warthog_usd]
set -e
cd "$(dirname "$0")/.."
ISAAC=${ISAAC_SIM_PATH:-$HOME/isaacsim}
JACKAL=${1:-robots/jackal/jackal_ros.usda}
WARTHOG=${2:-robots/warthog/warthog_ros.usda}
OUT=docs/assets/media
TMP=$(mktemp -d)
mkdir -p "$OUT"

# ---- world screenshots: overview + spawn + one route view per world   (SKIP_STILLS=1 to only redo the GIFs)
[ -n "$SKIP_STILLS" ] || for w in w1_subtropical_wet w2_woodland_dry w3_foothills_morning w4_forest_trail_fog w5_scrubland_windy w6_snow_conifer; do
  [ -f "worlds/$w/$w.usda" ] || continue
  "$ISAAC/python.sh" tools/render_views.py --stage "worlds/$w/$w.usda" --views "worlds/$w/nav/views.json" \
      --out "$TMP/$w" --width 1280 --height 720 --no-eggs --only overview_ne,spawn_elevated,route0_35,route2_70 \
      2>&1 | grep -E "^\[render_views\] saved|Traceback" || true
  for f in "$TMP/$w"/*.jpg "$TMP/$w"/*.png; do
    [ -f "$f" ] || continue
    python3 tools/docs_media.py still "$f" "$OUT/${w}_$(basename "${f%.*}").jpg"
  done
  cp "worlds/$w/nav/topdown.png" "$TMP/${w}_topdown.png" 2>/dev/null && \
    python3 tools/docs_media.py still "$TMP/${w}_topdown.png" "$OUT/${w}_topdown.jpg" --width 900 || true
done

# ---- chase-camera GIFs of the physics checks (the drive test writes JPEG frames, then we keep them as GIFs)
gif () {  # world robot scenarios wheel_radius track prefix
  local w=$1 robot=$2 sc=$3 wr=$4 tr=$5 pre=$6
  cp "worlds/$w/nav/drive_test.json" "$TMP/dt_backup.json" 2>/dev/null || true
  "$ISAAC/python.sh" tools/drive_test.py "worlds/$w" --robot "$robot" --wheel-radius "$wr" --track "$tr" \
      --scenarios "$sc" --no-eggs --frames "$TMP/fr_${pre}" 2>&1 | grep -E "^\[drive\] (terrain|tree|woody|rock|log|pothole) " || true
  cp "$TMP/dt_backup.json" "worlds/$w/nav/drive_test.json" 2>/dev/null || true   # keep the reference results
  for s in ${sc//,/ }; do
    ls "$TMP/fr_${pre}/${s}_"*.jpg >/dev/null 2>&1 && \
      python3 tools/docs_media.py gif "$TMP/fr_${pre}" "$s" "$OUT/${pre}_${s}.gif"
  done
}
gif w4_forest_trail_fog "$JACKAL"  terrain,tree,pothole 0.098 0.37  jackal_w4
gif w2_woodland_dry     "$JACKAL"  woody,rock           0.098 0.37  jackal_w2
gif w3_foothills_morning "$WARTHOG" terrain,rock,pothole 0.3   1.136 warthog_w3
gif w6_snow_conifer     "$WARTHOG" terrain,tree         0.3   1.136 warthog_w6
rm -rf "$TMP"
ls -la "$OUT"
