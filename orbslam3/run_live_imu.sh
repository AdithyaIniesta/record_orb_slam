#!/bin/bash
# Live ORB-SLAM3 with the boresight camera and a VectorNav IMU on the Jetson. Ctrl+C stops and saves in ~/orbslam/live_out.
#
#   ./run_live_imu.sh [SECONDS]            run SLAM
#   ./run_live_imu.sh test [FILE.csv]      only the IMU: check it, or record it for the Kalibr camera-IMU calibration
#
# Needs settings/orbslam_monoinertial_vectornav.yaml, made once from YOUR calibration (docs/vectornav_imu.md).
# Options (environment or slam.conf): CAMERA=/dev/video0   IMU_PORT=auto   POSE_UDP=HOST:PORT   SETTINGS=FILE
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
[ -f "$HERE/../slam.conf" ] && . "$HERE/../slam.conf"
CAMERA="${CAMERA:-/dev/video0}"; IMU_PORT="${IMU_PORT:-auto}"; POSE_UDP="${POSE_UDP:-}"
SETTINGS="${SETTINGS:-$HERE/settings/orbslam_monoinertial_vectornav.yaml}"
ORB_HOME="${ORB_HOME:-$HOME/orbslam}"; APP="$ORB_HOME/apps/mono_inertial_vn"
[ -x "$APP" ] || { echo "$APP is missing: run build_orbslam3_jetson.sh again"; exit 1; }
if [ "${1:-}" = test ]; then exec "$APP" --imu-test ${2:+"$2"} --imu "$IMU_PORT"; fi

[ -f "$SETTINGS" ] || { echo "missing $SETTINGS - see docs/vectornav_imu.md"; exit 1; }
if pgrep -f "^python3 .*stereo_capture" > /dev/null; then
  echo "stopping the running capture program ..."
  python3 -c 'import socket; socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b"quit", ("127.0.0.1", 5010))'
  for i in $(seq 1 10); do pgrep -f "^python3 .*stereo_capture" > /dev/null || break; sleep 1; done
  pgrep -f "^python3 .*stereo_capture" > /dev/null && { echo "it did not stop - close its window"; exit 1; }
fi
[ -e "$CAMERA" ] || { echo "no camera at $CAMERA"; exit 1; }
# same exposure as run_live.sh: short, so moving images stay sharp
for c in exposure_auto=1 exposure_absolute=40 gain=1; do v4l2-ctl -d "$CAMERA" --set-ctrl "$c" || echo "camera control $c not set"; done

OUT="$ORB_HOME/live_out"; mkdir -p "$OUT"; cd "$OUT"
n=$(ls f_imu_*.txt 2>/dev/null | wc -l)
ARGS=(--camera "$CAMERA" --imu "$IMU_PORT" --name "imu_$((n + 1))")
[ -n "${1:-}" ] && ARGS+=(--seconds "$1")
[ -n "$POSE_UDP" ] && ARGS+=(--udp "$POSE_UDP")
echo ">>> SLAM starting (~10 s). Then move the rig: sideways, up and down, with some speed. Ctrl+C to stop. <<<"
# grep must ignore Ctrl+C: if it dies first, the program is killed by the closed pipe before it saves the trajectory
"$APP" "$ORB_HOME/orbslam3/Vocabulary/ORBvoc.txt" "$SETTINGS" "${ARGS[@]}" 2>&1 | (trap '' INT; exec grep -a --line-buffered "\[live\]\|\[imu\]\|IMU.T_b_c1")
ls -la "$OUT"/*"imu_$((n + 1)).txt" 2>/dev/null
