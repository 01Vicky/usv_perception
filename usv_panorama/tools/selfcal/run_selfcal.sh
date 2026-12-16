#!/usr/bin/env bash
# One-click panorama R/coverage self-calibration.
#
# Normal use:
#   ./usv_panorama/tools/selfcal/run_selfcal.sh /path/to/new/out
#
# It checks that the three cameras are already publishing image_raw, captures
# 12 synchronized triplets, runs the offline self-calibration, and writes a
# draft profile.  It never starts the camera launch and never overwrites
# usv_panorama/profiles/.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: run_selfcal.sh <output-dir>

The camera launch must already be running (image_raw on front/left/right).
This script does not start cameras and does not modify usv_panorama/profiles/.

Advanced environment overrides (normal use does not need them):
  SELF_CAL_SOURCE=pano|raw                       A=1280 pano (default), B=1920 raw
  SELF_CAL_TRIPLETS=/path/to/existing/triplets   skip capture (offline run)
  SELF_CAL_PROFILE=realboat_m8_20261211           profile name or directory
  SELF_CAL_CANVAS_FROM=/path/to/extrinsics.json  explicit canvas template
  SELF_CAL_DRIVER_CONFIG=/path/to/.../config    driver config directory
  SELF_CAL_MASKS_DIR=/path/to/masks             opt-in exclusion masks (default: none)
  SELF_CAL_NO_MASKS=1                            force masks off (default; compatibility)
  SELF_CAL_SKEW_MS=30                            capture skew threshold
  SELF_CAL_N=12                                  triplet count
  SELF_CAL_NAME=selfcal                          extrinsics output name
  SELF_CAL_PANO_WIDTH=1280
  SELF_CAL_PANO_HEIGHT=1024
  SELF_CAL_CONSENSUS_DEG=1.5                     max rotation distance from mean
  SELF_CAL_MIN_CONSENSUS=3                       minimum triplets in consensus
  SELF_CAL_MIN_INLIERS=30                        minimum mean inliers per pair
  SELF_CAL_MIN_CONSENSUS_RATIO=0.5               minimum consensus fraction
  SELF_CAL_MAX_CONSENSUS_STD_DEG=1.0             maximum consensus std
  SELF_CAL_ALLOW_LOW_QUALITY=1                   write draft even if gates fail
EOF
}

if [[ $# -ne 1 || "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
SOURCE_REPO="$(cd "$PACKAGE_ROOT/.." && pwd)"
OUT="$(realpath -m "$1")"

if [[ -e "$OUT" && ! -d "$OUT" ]]; then
  echo "ERROR: output path is not a directory: $OUT" >&2
  exit 2
fi
if [[ -d "$OUT" ]] && find "$OUT" -mindepth 1 -print -quit | grep -q .; then
  echo "ERROR: output directory already exists and is not empty: $OUT" >&2
  echo "Use a fresh directory; this tool does not overwrite existing results." >&2
  exit 2
fi
mkdir -p "$OUT"

if [[ -d "$SOURCE_REPO/usv_vision_gmsl_cpp/config" ]]; then
  RUN_MODE="source"
  PANO_ROOT="$PACKAGE_ROOT"
  DRIVER_CONFIG_DEFAULT="$SOURCE_REPO/usv_vision_gmsl_cpp/config"
else
  RUN_MODE="install"
  if ! command -v ros2 >/dev/null 2>&1; then
    echo "ERROR: installed mode requires ros2; source the ROS/workspace environment." >&2
    exit 2
  fi
  PANO_PREFIX="$(ros2 pkg prefix usv_panorama)"
  DRIVER_PREFIX="$(ros2 pkg prefix usv_vision_gmsl_cpp)"
  PANO_ROOT="$PANO_PREFIX/share/usv_panorama"
  DRIVER_CONFIG_DEFAULT="$DRIVER_PREFIX/share/usv_vision_gmsl_cpp/config"
fi
PROFILES_ROOT="$PANO_ROOT/profiles"
PANO_CONFIG_ROOT="$PANO_ROOT/config"

DRIVER_CONFIG="${SELF_CAL_DRIVER_CONFIG:-$DRIVER_CONFIG_DEFAULT}"
if [[ -n "${SELF_CAL_PROFILE:-}" ]]; then
  if [[ -d "$SELF_CAL_PROFILE" ]]; then
    PROFILE="$SELF_CAL_PROFILE"
  elif [[ -d "$PROFILES_ROOT/$SELF_CAL_PROFILE" ]]; then
    PROFILE="$PROFILES_ROOT/$SELF_CAL_PROFILE"
  else
    PROFILE="$SELF_CAL_PROFILE"
  fi
else
  PROFILE="$PROFILES_ROOT/realboat_m8_20261211"
fi

PANO_WIDTH="${SELF_CAL_PANO_WIDTH:-1280}"
PANO_HEIGHT="${SELF_CAL_PANO_HEIGHT:-1024}"
SOURCE="${SELF_CAL_SOURCE:-pano}"
SKEW_MS="${SELF_CAL_SKEW_MS:-30}"
TRIPLET_COUNT="${SELF_CAL_N:-12}"
NAME="${SELF_CAL_NAME:-selfcal}"
TRIPLETS="${SELF_CAL_TRIPLETS:-$OUT/triplets}"

if [[ -n "${SELF_CAL_CANVAS_FROM:-}" ]]; then
  CANVAS_FROM="$SELF_CAL_CANVAS_FROM"
elif [[ -d "$PROFILE" ]]; then
  CANVAS_FROM="$(find "$PROFILE" -maxdepth 1 -type f \
    -name 'panorama_extrinsics_*.json' -print -quit)"
elif [[ -f "$PANO_CONFIG_ROOT/panorama_extrinsics_boat_1280_full.json" ]]; then
  CANVAS_FROM="$PANO_CONFIG_ROOT/panorama_extrinsics_boat_1280_full.json"
elif [[ -f "$PANO_CONFIG_ROOT/panorama_extrinsics.json" ]]; then
  CANVAS_FROM="$PANO_CONFIG_ROOT/panorama_extrinsics.json"
else
  CANVAS_FROM=""
fi

echo "mode:        $RUN_MODE"
echo "package:     $PANO_ROOT"
echo "output:      $OUT"
echo "driver:      $DRIVER_CONFIG"
echo "profile:     $PROFILE"
echo "canvas from: ${CANVAS_FROM:-<derived from coverage>}"
echo "pano:        ${PANO_WIDTH}x${PANO_HEIGHT}"
echo "source:      $SOURCE"
echo "skew:        ${SKEW_MS} ms"
echo "triplets:    $TRIPLET_COUNT"

if ! command -v python3 >/dev/null 2>&1; then
  echo "ERROR: python3 not found" >&2
  exit 2
fi
if ! python3 - <<'PY'
import cv2  # noqa: F401
import numpy  # noqa: F401
import yaml  # noqa: F401
PY
then
  echo "ERROR: missing Python dependencies; install requirements.txt" >&2
  exit 2
fi
if [[ ! -d "$DRIVER_CONFIG" ]]; then
  echo "ERROR: driver config directory not found: $DRIVER_CONFIG" >&2
  exit 2
fi

if [[ -z "${SELF_CAL_TRIPLETS:-}" ]]; then
  if ! command -v ros2 >/dev/null 2>&1; then
    echo "ERROR: ros2 not found; source the ROS/workspace environment first." >&2
    exit 2
  fi

  missing=()
  for cam in front left right; do
    if [[ "$SOURCE" == "raw" ]]; then
      topic="/sensors/camera/${cam}/image_raw"
    else
      topic="/sensors/camera/${cam}/image_pano/compressed"
    fi
    if ! ros2 topic list 2>/dev/null | grep -qx "$topic"; then
      missing+=("$topic (no topic)")
      continue
    fi
    publishers="$(ros2 topic info "$topic" 2>/dev/null \
      | awk '/Publisher count:/ {print $3; exit}')"
    if [[ "${publishers:-0}" == "0" ]]; then
      missing+=("$topic (no publisher)")
    fi
  done

  if [[ ${#missing[@]} -gt 0 ]]; then
    echo "ERROR: camera is not ready:" >&2
    printf '  - %s\n' "${missing[@]}" >&2
    echo "Start the existing camera launch first; this tool does not start it." >&2
    if command -v pgrep >/dev/null 2>&1; then
      echo "Camera-related processes:" >&2
      pgrep -af 'usv_vision_gmsl|gmsl_camera|component_container' >&2 || true
    fi
    exit 2
  fi

  echo
  if [[ "$SOURCE" == "raw" ]]; then
    echo "==> B mode: capturing ${TRIPLET_COUNT} raw triplets; panorama_node must be stopped"
  else
    echo "==> A mode: capturing ${TRIPLET_COUNT} image_pano triplets"
  fi
  mkdir -p "$TRIPLETS"
  python3 "$SCRIPT_DIR/capture_triplets.py" \
    --out "$TRIPLETS" \
    --n "$TRIPLET_COUNT" \
    --source "$SOURCE" \
    --skew-ms "$SKEW_MS"
  cp "$TRIPLETS/meta.json" "$OUT/capture_meta.json"
else
  echo
  echo "==> using existing triplets: $TRIPLETS"
  if [[ -f "$TRIPLETS/meta.json" ]]; then
    cp "$TRIPLETS/meta.json" "$OUT/capture_meta.json"
  fi
fi

SELF_CAL_ARGS=(
  --triplets "$TRIPLETS"
  --out "$OUT"
  --name "$NAME"
  --driver-config "$DRIVER_CONFIG"
  --pano-width "$PANO_WIDTH"
  --pano-height "$PANO_HEIGHT"
  --max "$TRIPLET_COUNT"
)
if [[ -n "$CANVAS_FROM" ]]; then
  SELF_CAL_ARGS+=(--canvas-from "$CANVAS_FROM")
fi
if [[ "${SELF_CAL_NO_MASKS:-0}" == "1" ]]; then
  SELF_CAL_ARGS+=(--no-masks)
elif [[ -n "${SELF_CAL_MASKS_DIR:-}" ]]; then
  SELF_CAL_ARGS+=(--masks-dir "$SELF_CAL_MASKS_DIR")
fi
SELF_CAL_ARGS+=(
  --consensus-deg "${SELF_CAL_CONSENSUS_DEG:-1.5}"
  --min-consensus "${SELF_CAL_MIN_CONSENSUS:-3}"
  --min-inliers "${SELF_CAL_MIN_INLIERS:-30}"
  --min-consensus-ratio "${SELF_CAL_MIN_CONSENSUS_RATIO:-0.5}"
  --max-consensus-std-deg "${SELF_CAL_MAX_CONSENSUS_STD_DEG:-1.0}"
)
if [[ "${SELF_CAL_ALLOW_LOW_QUALITY:-0}" == "1" ]]; then
  SELF_CAL_ARGS+=(--allow-low-quality)
fi

echo
echo "==> running self-calibration"
python3 "$SCRIPT_DIR/panorama_selfcal.py" "${SELF_CAL_ARGS[@]}"

echo
echo "done: $OUT"
echo "review panorama_extrinsics_${NAME}.json, calib_report.json, report.md"
echo "usv_panorama/profiles/ was not modified."
