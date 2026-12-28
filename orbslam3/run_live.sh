#!/bin/bash
# Live ORB-SLAM3 (monocular, boresight camera) on the Jetson. One command, Ctrl+C stops everything.
#
#   ./run_live.sh [SECONDS]      (default: runs until Ctrl+C)
#
# 1. starts the capture program with the SLAM feed (and stops a running capture program first, e.g. the one RigCapture started)
# 2. starts mono_live; it prints one line per second: speed, tracking time, skipped frames, state
#    Hold the rig and move it slowly SIDEWAYS (not only turning) until it says TRACKING.
# 3. Ctrl+C: SLAM stops and saves f_<name>.txt / kf_<name>.txt in ~/orbslam/live_out, the capture program is stopped.
#
# Options (environment variables):
#   STREAM=0       no preview video to the PC: no H.264 encoding, no preview rendering (use this on a headless platform)
#   SLAM_FPS=60    frames per second offered to SLAM (default 60 = every camera frame; SLAM takes the newest one it can handle)
#   CAMERA=/dev/video0   camera device      DEST=192.168.0.100   PC address for the preview stream (only with STREAM=1)
#   POSE_UDP=HOST:PORT   send the localisation result over the network (e.g. a wireless link), one small text message
#                  per tracked frame:  "P t_ns x y z qx qy qz qw"  (camera pose in the map), plus once per second
#                  "S state fps mean_ms skipped" and "N" when a new map starts. A few hundred bytes per frame.
#   G305=1         use the MC-G305 zoom camera instead of the boresight camera: 1920x1080 YUYV (Twiga box), zoom 1x
#                  (settings/g305/g305_01x.yaml). Set CAMERA too, e.g. CAMERA=/dev/video2.
#   G305_ZOOM=N    another zoom (1..30) instead of the default 1x; implies G305=1.
#                  The camera's zoom and focus must already be at that zoom and locked. 1x is the recommended zoom for SLAM.
# Without a terminal (e.g. started by the orbslam-live service) all output goes to ~/orbslam/logs/live_<name>.log.
set -u
HERE0="$(cd "$(dirname "$0")" && pwd)"
# optional settings file next to the repo's ./slam command (POSE_UDP=..., CAMERA=..., G305_ZOOM=...)
# (values given on the command line win over the file)
_env_cam="${CAMERA:-}"; _env_zoom="${G305_ZOOM:-}"; _env_udp="${POSE_UDP:-}"; _env_stream="${STREAM:-}"
[ -f "$HERE0/../slam.conf" ] && . "$HERE0/../slam.conf"
[ -n "$_env_cam" ] && CAMERA="$_env_cam"; [ -n "$_env_zoom" ] && G305_ZOOM="$_env_zoom"
[ -n "$_env_udp" ] && POSE_UDP="$_env_udp"; [ -n "$_env_stream" ] && STREAM="$_env_stream"
STREAM="${STREAM:-1}"
SLAM_FPS="${SLAM_FPS:-60}"
CAMERA="${CAMERA:-}"
DEST="${DEST:-192.168.0.100}"
POSE_UDP="${POSE_UDP:-}"
G305="${G305:-}"
G305_ZOOM="${G305_ZOOM:-}"
[ -n "$G305_ZOOM" ] && G305=1
# no camera given: the G305 if it is connected (/dev/zoomcam, or the only YUYV-but-not-UYVY camera, as in
# jetson-tracking-perception/run_zoom.sh), otherwise the boresight camera on /dev/video0
if [ -z "$CAMERA" ]; then
  if [ "$G305" != "0" ]; then
    if [ -e /dev/zoomcam ]; then CAMERA=/dev/zoomcam
    else
      tries=1; [ "$(cut -d. -f1 /proc/uptime)" -lt 120 ] && tries=5   # just after boot the camera can appear late
      for i in $(seq 1 $tries); do
        for d in /dev/video[0-9]; do
          [ -e "$d" ] || continue
          f=$(v4l2-ctl -d "$d" --list-formats 2>/dev/null)
          echo "$f" | grep -q "'YUYV'" && ! echo "$f" | grep -q "'UYVY'" && { CAMERA=$d; break; }
        done
        [ -n "$CAMERA" ] || [ "$i" = "$tries" ] && break; sleep 2
      done
    fi
    [ -n "$CAMERA" ] && G305=1
  fi
  [ -z "$CAMERA" ] && CAMERA=/dev/video0
  echo "camera: $CAMERA$([ "$G305" = 1 ] && echo ' (G305 zoom camera)')"
fi
[ "$G305" = "1" ] && G305_ZOOM="${G305_ZOOM:-1}"          # 1x is the default zoom for SLAM
CAM_ARGS=(--width 1280 --height 720 --format UYVY --set-ctrl exposure_auto=1 --set-ctrl exposure_absolute=40 --set-ctrl gain=1)
HERE="$(cd "$(dirname "$0")" && pwd)"
ORB_HOME="${ORB_HOME:-$HOME/orbslam}"
CAPTURE="${CAPTURE:-$HERE/../rigcapture/jetson/stereo_capture.py}"; [ -f "$CAPTURE" ] || CAPTURE="$ORB_HOME/wip/rigcapture_jetson/stereo_capture.py"
SETTINGS="${SETTINGS:-$HERE/settings/orbslam_mono_boresight_live.yaml}"; [ -f "$SETTINGS" ] || SETTINGS="$ORB_HOME/wip/settings/orbslam_mono_boresight_live.yaml"
if [ -n "$G305_ZOOM" ]; then
  SETTINGS="$HERE/settings/g305/$(printf 'g305_%02dx.yaml' "$G305_ZOOM")"
  [ -f "$SETTINGS" ] || { echo "no settings for G305 zoom $G305_ZOOM (1..30): $SETTINGS"; exit 1; }
  CAM_ARGS=(--width 1920 --height 1080 --format YUYV)
  echo "G305 zoom camera at ${G305_ZOOM}x: $SETTINGS"
fi
FEED=/dev/shm/rig_slam_cam0
OUT="$ORB_HOME/live_out"; mkdir -p "$OUT" "$ORB_HOME/logs"
SECS="${1:-0}"
[ -f "$CAPTURE" ] && [ -f "$SETTINGS" ] && [ -x "$ORB_HOME/apps/mono_live" ] || { echo "missing: $CAPTURE / $SETTINGS / $ORB_HOME/apps/mono_live"; exit 1; }

if pgrep -f "^python3 .*stereo_capture" > /dev/null; then
  echo "stopping the running capture program ..."
  python3 -c 'import socket; socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b"quit", ("127.0.0.1", 5010))'
  for i in $(seq 1 10); do pgrep -f "^python3 .*stereo_capture" > /dev/null || break; sleep 1; done
  pgrep -f "^python3 .*stereo_capture" > /dev/null && { echo "it did not stop - stop it by hand (close its window or: pkill -f stereo_capture.py)"; exit 1; }
fi
# at boot the camera can appear a few seconds after this script starts
for i in $(seq 1 60); do [ -e "$CAMERA" ] && break; [ "$i" = 1 ] && echo "waiting for $CAMERA ..."; sleep 1; done
[ -e "$CAMERA" ] || { echo "no camera at $CAMERA"; exit 1; }

if [ "$STREAM" = "0" ]; then
  STREAM_ARGS=(--no-stream)
else
  STREAM_ARGS=(--dest "$DEST" --left-port 5000 --preview-width 640 --preview-fps 15 --stream-kbps 3000)
fi
rm -f "$FEED"
cd "$(dirname "$CAPTURE")"
nohup python3 "$CAPTURE" --left "$CAMERA" --cameras 1 --control-port 5010 "${STREAM_ARGS[@]}" "${CAM_ARGS[@]}" \
    --record-fps 30 --imu-port auto --imu-rate 100 --slam-feed "$FEED" --slam-feed-fps "$SLAM_FPS" > "$ORB_HOME/logs/capture_live.log" 2>&1 &
CAP=$!
trap 'kill $CAP 2>/dev/null; sleep 1; echo "capture program stopped"' EXIT
for i in $(seq 1 20); do [ -e "$FEED" ] && break; sleep 0.5; done
[ -e "$FEED" ] || { echo "the camera feed did not start - see $ORB_HOME/logs/capture_live.log"; exit 1; }

n=$(ls "$OUT"/f_live_*.txt 2>/dev/null | wc -l); NAME="live_$((n + 1))"
echo ">>> SLAM starting (loading the vocabulary takes ~10 s). Move the rig slowly SIDEWAYS. Ctrl+C to stop. <<<"
cd "$OUT"
SECS_ARGS=(); [ "$SECS" != "0" ] && SECS_ARGS=(--seconds "$SECS")
[ -n "$POSE_UDP" ] && { SECS_ARGS+=(--udp "$POSE_UDP"); echo "sending poses to $POSE_UDP"; }
if [ -t 1 ]; then
  # grep must ignore Ctrl+C: if it dies first, mono_live is killed by the closed pipe before it saves the trajectory
  "$ORB_HOME/apps/mono_live" "$ORB_HOME/orbslam3/Vocabulary/ORBvoc.txt" "$SETTINGS" --shm "$FEED" --name "$NAME" "${SECS_ARGS[@]}" 2>&1 \
    | (trap '' INT; exec grep -a --line-buffered "\[live\]\|feed:")
else
  # no terminal: write straight to a file. (A pipe could close first when the service is stopped, and a write into a
  # closed pipe would kill mono_live before it saves the trajectory.)
  echo "SLAM log: $ORB_HOME/logs/live_$NAME.log"
  "$ORB_HOME/apps/mono_live" "$ORB_HOME/orbslam3/Vocabulary/ORBvoc.txt" "$SETTINGS" --shm "$FEED" --name "$NAME" "${SECS_ARGS[@]}" \
      > "$ORB_HOME/logs/live_$NAME.log" 2>&1
fi
ls -la "$OUT"/*"$NAME"* 2>/dev/null
