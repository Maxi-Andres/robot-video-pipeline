#!/usr/bin/env bash
# G1 only: bring the head camera back by itself when Unitree's videohub_pc4 hangs.
#
# WHY: the G1's head camera is a RealSense D435i on PC2's USB, read by Unitree's
# videohub_pc4 (/dev/video4), which everything else reads from — our robot-video pipeline
# AND Unitree's own app. On 2026-12-22 the D435i dropped off the bus by itself every ~7 min
# (kernel: "usb 2-3: USB disconnect" then an immediate re-enumerate; no librealsense running,
# temperature normal). master_service respawns videohub_pc4 about 1 s after the camera comes
# back, catches it half-initialised, and the respawned process runs forever delivering NO
# frames: the picture stays grey everywhere until someone kills it. Killing it by hand fixed
# it every time (master_service respawns it again, this time on a settled camera).
#
# This automates that kill. It is a workaround for a hardware fault (cable, connector or
# port of the head camera), not a fix: it turns a permanent grey into a ~10 s gap.
#
# Two triggers:
#   1. The camera re-enumerates (its USB devnum changes): wait SETTLE s, kill videohub_pc4.
#   2. Our reader starves: >= STARVED "no frames ... exiting for restart" lines from
#      robot-video in the last WINDOW s, no frame-progress line, camera present, and
#      videohub_pc4 older than WINDOW s. Covers a hang that started before this watchdog,
#      or one that did not come with a USB drop.
#
# Runs as root (videohub_pc4 is root's). DRY_RUN=1 only logs what it would do.
set -u

VENDOR=8086 PRODUCT=0b3a                       # Intel RealSense D435i
VIDEOHUB='^/unitree/module/video_hub_pc4/videohub_pc4 /dev/video4$'   # not the _chest one
SETTLE="${SETTLE:-3}"       # s to let the re-enumerated camera settle before the kill
POLL="${POLL:-2}"           # s between checks
WINDOW="${WINDOW:-30}"      # s of robot-video log looked at for starvation
STARVED="${STARVED:-2}"     # starvation lines in WINDOW that count as a hang
MIN_GAP="${MIN_GAP:-30}"    # s between two starvation-triggered kills
DRY_RUN="${DRY_RUN:-0}"

log(){ echo "[camera-watchdog] $*"; }

if [ ! -d /unitree/module/video_hub_pc4 ]; then
  log "no videohub_pc4 on this machine (not a G1 PC2) — nothing to watch"
  exit 0
fi

# "<usb path>:<devnum>" of the D435i, empty when it is off the bus. The devnum changes on
# every re-enumeration, so a change of this string is a USB drop-and-return.
camera_id(){
  local d
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = "$VENDOR" ] || continue
    [ "$(cat "$d/idProduct" 2>/dev/null)" = "$PRODUCT" ] || continue
    echo "${d##*/}:$(cat "$d/devnum" 2>/dev/null)"
    return
  done
}

videohub_pid(){ pgrep -f "$VIDEOHUB" | head -1; }

restart_videohub(){  # $1 = reason
  local pid; pid=$(videohub_pid)
  if [ -z "$pid" ]; then
    log "$1 — videohub_pc4 not running, master_service will start it"
    return
  fi
  if [ "$DRY_RUN" = 1 ]; then
    log "$1 — DRY_RUN: would kill videohub_pc4 pid $pid"
    return
  fi
  log "$1 — killing videohub_pc4 pid $pid, master_service respawns it"
  kill "$pid"
}

starved(){
  local logtxt n progress pid age
  logtxt=$(journalctl -u robot-video --since "-${WINDOW}s" --no-pager -o cat 2>/dev/null)
  n=$(grep -c 'no frames for .* exiting for restart' <<<"$logtxt")
  progress=$(grep -cE '\[videohub_jpeg_stream\] [0-9]+ frames' <<<"$logtxt")
  [ "$n" -ge "$STARVED" ] && [ "$progress" -eq 0 ] || return 1
  pid=$(videohub_pid)
  [ -n "$pid" ] || return 1
  age=$(ps -o etimes= -p "$pid" | tr -d ' ')
  [ "${age:-0}" -ge "$WINDOW" ]   # a fresh videohub gets time to deliver first
}

log "watching D435i ${VENDOR}:${PRODUCT} and robot-video (dry_run=$DRY_RUN)"
last_id=$(camera_id)
log "camera now: ${last_id:-absent}"
last_kill=0

while sleep "$POLL"; do
  id=$(camera_id)
  if [ "$id" != "$last_id" ]; then
    log "camera changed: ${last_id:-absent} -> ${id:-absent}"
    last_id=$id
    if [ -n "$id" ]; then
      sleep "$SETTLE"
      restart_videohub "camera re-enumerated"
      last_kill=$(date +%s)
    fi
    continue
  fi
  [ -n "$id" ] || continue
  now=$(date +%s)
  if [ $((now - last_kill)) -ge "$MIN_GAP" ] && starved; then
    restart_videohub "reader starved with the camera present"
    last_kill=$now
  fi
done
