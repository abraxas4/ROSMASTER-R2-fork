#!/bin/bash
# Watch a Nav2 stdout log for abort/timeout/rate lines and append timestamped
# markers. Read-only: does not publish, change parameters, or move the robot.
# Usage: nav_event_watcher.sh --log FILE --out FILE [--pid-file FILE]

set -u

LOG=""
OUT=""
PID_FILE="/tmp/r2_nav_event_watcher.pid"
PATTERN='Timed out|Aborting|Goal failed|collision ahead|Failed to make progress|missed its desired rate|Begin navigating|Received a goal|Setting pose|Running backup|Collision Ahead|Exceeded time allowance|Goal succeeded'

usage() {
  echo "Usage: $0 --log NAV2_LOG --out EVENTS_LOG [--pid-file FILE]" >&2
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --log)
      LOG="${2:-}"
      shift 2
      ;;
    --out)
      OUT="${2:-}"
      shift 2
      ;;
    --pid-file)
      PID_FILE="${2:-}"
      shift 2
      ;;
    --help|-h)
      usage
      exit 0
      ;;
    *)
      echo "오류: 알 수 없는 옵션: $1" >&2
      usage
      exit 1
      ;;
  esac
done

if [[ -z "$LOG" || -z "$OUT" ]]; then
  usage
  exit 1
fi

mkdir -p "$(dirname "$OUT")"

cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${PID_FILE}" && -f "${PID_FILE}" ]]; then
    stored="$(tr -dc '0-9' < "${PID_FILE}" 2>/dev/null || true)"
    if [[ "${stored}" == "$$" ]]; then
      rm -f "${PID_FILE}"
    fi
  fi
  # Kill tail/grep children only; this script should be in its own session
  # (started with setsid) so we do not signal the nav stack.
  pkill -P $$ 2>/dev/null || true
}

trap cleanup EXIT INT TERM

if [[ -n "${PID_FILE}" ]]; then
  echo "$$" > "${PID_FILE}"
fi

if [[ ! -e "$LOG" ]]; then
  # Wait until the start script creates this run's log. tail -F also retries,
  # but a short poll keeps the first events.
  waited=0
  while [[ ! -e "$LOG" && $waited -lt 60 ]]; do
    sleep 0.2
    waited=$((waited + 1))
  done
fi

{
  echo "# nav_event_watcher.sh log=${LOG}"
  echo "# patterns: ${PATTERN}"
} >> "$OUT"

# -n 0: do not dump historical lines (startup TF "Timed out" noise, prior runs).
# --line-buffered so a kill does not drop the last match.
# Drop costmap TF "Timed out waiting for transform" which buried Begin navigating
# / Failed to make progress. Other "Timed out" lines still match.
stdbuf -oL tail -n 0 -F "$LOG" 2>/dev/null \
  | stdbuf -oL grep --line-buffered -E "$PATTERN" \
  | stdbuf -oL grep --line-buffered -vE 'Timed out waiting for transform' \
  | while IFS= read -r line; do
      epoch_ms="$(date +%s%3N)"
      wall="$(date '+%Y-%m-%d %H:%M:%S.%3N %Z')"
      printf '%s\t%s\t%s\n' "${epoch_ms}" "${wall}" "${line}" >> "$OUT"
    done
