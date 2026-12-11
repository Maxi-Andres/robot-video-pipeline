#!/usr/bin/env bash
# nvr_yolo -> hec_shipper: the YOLO cameras for the NVR, and their summary for Splunk.
# Same pipe shape as robot-telemetry-agent/run.sh and robot-splunk-docs/te-poller/run.sh.
#
#   ./nvr_yolo/run.sh                 # foreground
#   systemctl --user start nvr-yolo   # as installed by ../install-service.sh
#
# Config: nvr_yolo/nvr-yolo.env (gitignored; copy nvr-yolo.env.example). Every key has a
# default in nvr_yolo.py, so the file is optional.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"

if [[ -f "$HERE/nvr-yolo.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$HERE/nvr-yolo.env"
  set +a
fi

PY="$HERE/.venv/bin/python"
[[ -x "$PY" ]] || { echo "no venv at $HERE/.venv: run ../setup.sh" >&2; exit 1; }
[[ -x "${FFMPEG:-$HERE/../bin/ffmpeg}" ]] || { echo "no ffmpeg: run ../setup.sh" >&2; exit 1; }

# The secret Pilot's backend sends with every /state. Created once, mode 600, never printed:
# the backend reads the same file (NVR_YOLO_TOKEN_FILE in AI-VL-backend).
export TOKEN_FILE="${TOKEN_FILE:-$HOME/.nvr_yolo_token}"
if [[ ! -s "$TOKEN_FILE" ]]; then
  (umask 077 && "$PY" -c 'import secrets; print(secrets.token_urlsafe(32), end="")' > "$TOKEN_FILE")
  echo "[nvr_yolo] created $TOKEN_FILE" >&2
fi

if [[ "${SPLUNK:-1}" != "1" ]]; then
  exec "$PY" "$HERE/nvr_yolo.py"
fi

SHIPPER="${SHIPPER:-$HERE/../../robot-telemetry-agent/shipper/hec_shipper.py}"
[[ -f "$SHIPPER" ]] || { echo "shipper not found at $SHIPPER (or set SPLUNK=0)" >&2; exit 1; }

# The robots' HEC token: these events go to the robots' own indexes (go2-robot-data,
# g1-robot-data), named per event, so the token must be allowed to write both.
if [[ -z "${HEC_TOKEN:-}" ]]; then
  HEC_TOKEN_FILE="${HEC_TOKEN_FILE:-$HOME/.splunk_hec_token}"
  [[ -f "$HEC_TOKEN_FILE" ]] || { echo "no HEC token: set HEC_TOKEN or write $HEC_TOKEN_FILE" >&2; exit 1; }
  HEC_TOKEN="$(cat "$HEC_TOKEN_FILE")"
fi
export HEC_TOKEN
export HEC_URL="${HEC_URL:-https://192.168.20.200:8088/services/collector/event}"
# The shipper's own health beats: the Go2's index, where the other shipper beats already are.
export HEC_INDEX="${HEC_INDEX:-go2-robot-data}"
export ROBOT_NAME="${ROBOT_NAME:-nvr-yolo}"
# 50 MB/day for both robots. The Summarizer's worst case is one ~0.5 KB event a second per
# robot, ~43 MB/day each with YOLO on around the clock; a busy office scene measured 0.7/s
# (2026-12-11). So a full day of YOLO on both robots can hit this cap, and that is the
# point: the licence is 500 MB/day and shared. Raise it in nvr-yolo.env if Splunk needs more.
export DAILY_BYTE_CAP="${DAILY_BYTE_CAP:-$((50 * 1024 * 1024))}"
export SPOOL_DIR="${SPOOL_DIR:-/var/tmp/nvr-yolo-spool}"
# The shipper's battery snapshot is for the robot's relay; nothing reads it here.
export BATTERY_FILE=""

# python3 explicitly, never the exec bit: hec_shipper.py lives in another repo, mode 644.
"$PY" "$HERE/nvr_yolo.py" | python3 "$SHIPPER"
