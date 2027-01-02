#!/bin/bash
# Live ORB-SLAM3 with a VectorNav IMU on the Jetson. Ctrl+C stops and saves in ~/orbslam/live_out.
#
#   ./run_live_imu.sh [ZOOM]               run SLAM: the G305 zoom camera (default 1x) if it is connected, else the boresight camera
#   ./run_live_imu.sh calib [SECONDS]      record camera + IMU together for the calibration (default 90 s), into ~/recordings
#   ./run_live_imu.sh test [FILE.csv]      only the IMU: check it, or record it
#
# Needs a settings file made once from YOUR calibration (docs/vectornav_imu.md).
# Options (environment or slam.conf): CAMERA=/dev/videoN   G305=0 (boresight camera)   G305_ZOOM=N   IMU_PORT=auto
#   POSE_UDP=HOST:PORT   SETTINGS=FILE   SECS=N (stop after N s)   DEST=PC address for the picture during calib
#   TEST_SOURCE, TEST_CAPTURE: simulated camera, for testing without hardware
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
_cam="${CAMERA:-}"; _g="${G305:-}"; _zoom="${G305_ZOOM:-}"; _udp="${POSE_UDP:-}"
[ -f "$HERE/../slam.conf" ] && . "$HERE/../slam.conf"
CAMERA="${_cam:-${CAMERA:-}}"; G305="${_g:-${G305:-}}"; G305_ZOOM="${_zoom:-${G305_ZOOM:-}}"; POSE_UDP="${_udp:-${POSE_UDP:-}}"
IMU_PORT="${IMU_PORT:-auto}"; SECS="${SECS:-0}"; DEST="${DEST:-192.168.0.100}"
ORB_HOME="${ORB_HOME:-$HOME/orbslam}"; APP="$ORB_HOME/apps/mono_inertial_vn"
[ -x "$APP" ] || { echo "$APP is missing: run build_orbslam3_jetson.sh again"; exit 1; }
MODE=run
case "${1:-}" in
  test)  exec "$APP" --imu-test ${2:+"$2"} --imu "$IMU_PORT" ;;
  calib) MODE=calib; SECS="${2:-90}" ;;
  "")    ;;
  *[!0-9]*) echo "usage: ./slam imu [ZOOM | calib [SECONDS] | test [FILE.csv]]"; exit 1 ;;
  *)     G305_ZOOM="$1" ;;
esac

# ---- camera: the G305 is /dev/zoomcam or the only camera with YUYV but not UYVY (same rule as run_live.sh)
is_g305() { local f; f=$(v4l2-ctl -d "$1" --list-formats 2>/dev/null); echo "$f" | grep -q "'YUYV'" && ! echo "$f" | grep -q "'UYVY'"; }
if [ -z "$CAMERA" ] && [ "$G305" != 0 ]; then
  if [ -e /dev/zoomcam ]; then CAMERA=/dev/zoomcam; G305=1
  else for d in /dev/video[0-9]; do [ -e "$d" ] && is_g305 "$d" && { CAMERA=$d; G305=1; break; }; done; fi
elif [ -n "$CAMERA" ] && [ -z "$G305" ]; then is_g305 "$CAMERA" && G305=1; fi
if [ "$G305" != 1 ] && [ "$G305" != 0 ] && [ -n "$_zoom$([ "$MODE" = run ] && echo "${1:-}")" ]; then echo "a zoom was given but no G305 is connected"; exit 1; fi
[ "$G305" = 1 ] && [ -z "$CAMERA" ] && { echo "no G305 found"; exit 1; }
CAMERA="${CAMERA:-/dev/video0}"
[ -e "$CAMERA" ] || { echo "no camera at $CAMERA"; exit 1; }

if [ "$G305" = 1 ]; then
  ZOOM="${G305_ZOOM:-1}"; TAG=$(printf 'g305_%02dx' "$((10#$ZOOM))"); W=1920; H=1080; FORMAT=YUYV
  BASE="$HERE/settings/g305/$TAG.yaml"
  [ -f "$BASE" ] || { echo "no G305 settings for zoom $ZOOM (1..30)"; exit 1; }
  SETTINGS="${SETTINGS:-$HERE/settings/orbslam_monoinertial_vectornav_$TAG.yaml}"
  # the interface board offers only the mode the camera is in
  FPS=$(v4l2-ctl -d "$CAMERA" --list-formats-ext 2>/dev/null | awk '/\[[0-9]+\]:/ {y = index($0, "YUYV") > 0} y && /Size:/ {s = $NF}
        y && s == "1920x1080" && /Interval:/ {sub(/.*\(/, ""); sub(/ fps.*/, ""); f = int($0 + 0.5); if (f > m) m = f} END {print m + 0}')
  [ "$FPS" -gt 0 ] || { echo "the G305 is not in a 1920x1080 mode (its calibration is for 1920x1080): switch it with jetson-tracking-perception/run_zoom.sh"; exit 1; }
  echo "camera: $CAMERA (G305 zoom camera, ${ZOOM}x, ${W}x$H at $FPS fps)"
else
  TAG=boresight; W=1280; H=720; FPS=60; FORMAT=UYVY
  SETTINGS="${SETTINGS:-$HERE/settings/orbslam_monoinertial_vectornav.yaml}"
  echo "camera: $CAMERA (boresight camera)"
fi
if [ "$MODE" = run ] && [ ! -f "$SETTINGS" ]; then echo "missing $SETTINGS - calibrate first: ./slam imu calib (docs/vectornav_imu.md)"; exit 1; fi

if pgrep -f "^python3 .*stereo_capture" > /dev/null; then
  echo "stopping the running capture program ..."
  python3 -c 'import socket; socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b"quit", ("127.0.0.1", 5010))'
  for i in $(seq 1 10); do pgrep -f "^python3 .*stereo_capture" > /dev/null || break; sleep 1; done
  pgrep -f "^python3 .*stereo_capture" > /dev/null && { echo "it did not stop - close its window"; exit 1; }
fi

CTRL=()
if [ "$G305" = 1 ]; then
  python3 "$HERE/g305_prepare.py" "$BASE" ${VISCA_DEV:+--port "$VISCA_DEV"}
  case $? in
    0) ;;
    1) echo "the G305 did not reach ${ZOOM}x"; exit 1 ;;
    *) echo "WARNING: cannot check the G305. Zoom must be at ${ZOOM}x, focus on manual and the stabiliser OFF, or the result is wrong." ;;
  esac
else                                                       # same exposure as run_live.sh: short, so moving images stay sharp
  CTRL=(exposure_auto=1 exposure_absolute=40 gain=1)
  for c in "${CTRL[@]}"; do v4l2-ctl -d "$CAMERA" --set-ctrl "$c" || echo "camera control $c not set"; done
fi

# ---- record camera + IMU for the calibration
if [ "$MODE" = calib ]; then
  CAPTURE="${CAPTURE:-$HERE/../rigcapture/jetson/stereo_capture.py}"
  REC_DIR="${REC_DIR:-$HOME/recordings}"; mkdir -p "$REC_DIR" "$ORB_HOME/logs"
  n=1; while [ -e "$REC_DIR/vn_${TAG}_$n" ]; do n=$((n + 1)); done
  NAME="vn_${TAG}_$n"; CSV="$REC_DIR/$NAME.csv"
  "$APP" --imu-test "$CSV" --imu "$IMU_PORT" > "$ORB_HOME/logs/calib_imu.log" 2>&1 & IMU_PID=$!
  trap 'kill $IMU_PID 2>/dev/null' EXIT
  sleep 4
  kill -0 $IMU_PID 2>/dev/null || { tail -3 "$ORB_HOME/logs/calib_imu.log"; exit 1; }
  echo ">>> RECORDING $SECS s. Board fixed and always in view; turn the rig about all axes and push it quickly left-right, up-down, forward-back. <<<"
  EXTRA=(); for c in "${CTRL[@]}"; do EXTRA+=(--set-ctrl "$c"); done
  # --imu-port none: its Cube search would send data into the G305's control port
  (cd "$(dirname "$CAPTURE")" && python3 "$CAPTURE" --left "$CAMERA" --cameras 1 --width $W --height $H --fps "$FPS" --format $FORMAT --record-fps 20 \
      --imu-port none --no-imu-record --dest "$DEST" --autostart --duration "$SECS" --out "$REC_DIR" --name "$NAME" \
      --note "vectornav $TAG" ${TEST_CAPTURE:-} ${EXTRA[@]+"${EXTRA[@]}"} < /dev/null > "$ORB_HOME/logs/calib_camera.log" 2>&1)
  kill $IMU_PID 2>/dev/null; wait $IMU_PID 2>/dev/null
  [ -f "$REC_DIR/$NAME/times.txt" ] || { tail -5 "$ORB_HOME/logs/calib_camera.log"; echo "the camera did not record"; exit 1; }
  mv "$CSV" "$REC_DIR/$NAME/vectornav.csv"
  echo "$TAG" > "$REC_DIR/$NAME/camera.txt"
  grep -a "\[imu\]" "$ORB_HOME/logs/calib_imu.log" | tail -1
  echo "recorded $(wc -l < "$REC_DIR/$NAME/times.txt") images and $(($(wc -l < "$REC_DIR/$NAME/vectornav.csv") - 1)) IMU samples in $REC_DIR/$NAME"
  echo "next: bash kalibr_noros/calibrate_imu_camera.sh $REC_DIR/$NAME"
  exit 0
fi

OUT="$ORB_HOME/live_out"; mkdir -p "$OUT"; cd "$OUT"
n=$(ls f_imu_*.txt 2>/dev/null | wc -l)
ARGS=(--camera "$CAMERA" --format $FORMAT --fps "$FPS" --imu "$IMU_PORT" --name "imu_$((n + 1))")
[ "$SECS" != 0 ] && ARGS+=(--seconds "$SECS")
[ -n "$POSE_UDP" ] && ARGS+=(--udp "$POSE_UDP")
echo ">>> SLAM starting (~10 s). Then move the rig: sideways, up and down, with some speed. Ctrl+C to stop. <<<"
# grep must ignore Ctrl+C: if it dies first, the program is killed by the closed pipe before it saves the trajectory
"$APP" "$ORB_HOME/orbslam3/Vocabulary/ORBvoc.txt" "$SETTINGS" "${ARGS[@]}" ${TEST_SOURCE:+--source "$TEST_SOURCE"} 2>&1 | (trap '' INT; exec grep -a --line-buffered "\[live\]\|\[imu\]\|IMU.T_b_c1")
ls -la "$OUT"/*"imu_$((n + 1)).txt" 2>/dev/null
