#!/bin/bash
# Save Cartographer state if running, convert pbstream to Nav2 yaml/pgm, register.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONVERT_BIN="${CONVERT_BIN:-/opt/ros/humble/lib/cartographer_ros/cartographer_pbstream_to_ros_map}"
OUTDIR="${HOME}/maps/cartographer"
RESOLUTION="${RESOLUTION:-0.05}"

mkdir -p "$OUTDIR"

PBSTREAM="${1:-}"

CARTO_PATTERN="^/opt/ros/humble/lib/cartographer_ros/cartographer_node"  # anchored: plain string also matches the GUI pgrep cmdline
CARTO_PIDS="$(pgrep -f "$CARTO_PATTERN" 2>/dev/null | tr "\n" " " || true)"
if [[ -n "${CARTO_PIDS// /}" ]]; then
  echo "Cartographer running (pattern ${CARTO_PATTERN}, pids: ${CARTO_PIDS}): saving current state."
  set +u
  # shellcheck source=native_ros_setup.bash
  source "$SCRIPT_DIR/native_ros_setup.bash"
  set -u
  MAP_ID="$(date +%Y%m%d_%H%M%S)"
  PBSTREAM="${OUTDIR}/${MAP_ID}.pbstream"
  echo "Writing Cartographer state -> ${PBSTREAM}"
  if ! timeout 25 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '${PBSTREAM}', include_unfinished_submaps: true}"; then
    echo "ERROR: /write_state failed"
    exit 1
  fi
  if [[ ! -f "$PBSTREAM" ]]; then
    echo "ERROR: pbstream was not written: ${PBSTREAM}"
    exit 1
  fi
fi

if [[ -z "$PBSTREAM" ]]; then
  # 2027-01-02 (Claude review): Cartographer is not running and no pbstream was given.
  # Do not fall back to the latest saved pbstream and re-register it (that changed updated_at at 02:03:06).
  echo "Cartographer not running (pattern ${CARTO_PATTERN}, pids: none) and no pbstream argument: not saving, not registering."
  exit 0
fi
if [[ -n "${CARTO_PIDS// /}" ]]; then
  echo "Cartographer was running (pattern ${CARTO_PATTERN}, pids: ${CARTO_PIDS}); saved and using pbstream ${PBSTREAM}"
else
  echo "Cartographer not running (pattern ${CARTO_PATTERN}, pids: none); using given pbstream ${PBSTREAM}"
fi

if [[ -z "$PBSTREAM" || ! -f "$PBSTREAM" ]]; then
  echo "ERROR: no Cartographer pbstream in ${OUTDIR}"
  exit 1
fi

STEM="${PBSTREAM%.pbstream}"
YAML_PATH="${STEM}.yaml"
PGM_PATH="${STEM}.pgm"

if [[ ! -f "$YAML_PATH" || ! -f "$PGM_PATH" ]]; then
  if [[ ! -x "$CONVERT_BIN" ]]; then
    echo "ERROR: missing ${CONVERT_BIN}"
    exit 1
  fi
  echo "Converting ${PBSTREAM} -> yaml/pgm"
  "$CONVERT_BIN" \
    -pbstream_filename "$PBSTREAM" \
    -map_filestem "$STEM" \
    -resolution "$RESOLUTION"
fi

if [[ ! -f "$YAML_PATH" ]]; then
  echo "ERROR: conversion produced no yaml: ${YAML_PATH}"
  exit 1
fi

python3 "$SCRIPT_DIR/map_registry.py" register \
  --id "$(basename "$STEM")" \
  --pbstream "$PBSTREAM" \
  --yaml "$YAML_PATH" \
  --pgm "$PGM_PATH"

echo "Saved Nav2 map: ${YAML_PATH}"
