#!/bin/bash
# Make the Jetson start live ORB-SLAM3 by itself at power-on, with no screen, keyboard or PC.
#
#   sudo ./install_platform_service.sh            install + enable (run ONCE, with the camera connected or not)
#   sudo ./install_platform_service.sh --remove   stop + uninstall
#
# What it sets up:
#   - nvpmodel -m 0 (MAXN, the fastest power mode; may ask for a reboot the first time)
#   - a systemd service "orbslam-live" that, at every boot:
#       1. runs jetson_clocks (CPU / GPU / memory clocks pinned to the maximum)
#       2. waits for the camera, then runs run_live.sh with STREAM=0: no preview video, no H.264 encoding,
#          no preview rendering - the CPU goes to the camera and SLAM only
#       3. restarts it if it ever crashes
#   - with POSE_UDP=HOST:PORT: every pose sent over the network (wireless link) as it is tracked
#   - trajectories in ~/orbslam/live_out (f_live_N.txt, kf_live_N.txt), logs in ~/orbslam/logs
#
# Day to day (over ssh, only if you want to look):
#   systemctl status orbslam-live          is it running?
#   tail -f ~/orbslam/logs/live_*.log      one line per second: speed, tracking time, skipped frames, state
#   sudo systemctl stop orbslam-live       stop (the trajectory is saved)      ...start  to start again
#   sudo systemctl disable orbslam-live    do not start at boot any more
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
SERVICE=/etc/systemd/system/orbslam-live.service

if [ "${1:-}" = "--remove" ]; then
  systemctl disable --now orbslam-live 2>/dev/null || true
  rm -f "$SERVICE"; systemctl daemon-reload
  echo "orbslam-live removed"; exit 0
fi

# where to send the localisation result (optional):  sudo POSE_UDP=192.168.1.50:5011 ./install_platform_service.sh
POSE_UDP="${POSE_UDP:-}"
# G305 zoom camera instead of the boresight camera (optional, 1x by default):  sudo G305=1 CAMERA=/dev/video2 ./install_platform_service.sh
# another zoom: add G305_ZOOM=N
G305="${G305:-}"; G305_ZOOM="${G305_ZOOM:-}"; CAMERA="${CAMERA:-/dev/video0}"
RUN_USER="${SUDO_USER:-}"
[ -n "$RUN_USER" ] && [ "$RUN_USER" != root ] || { echo "run as your normal user with sudo (not as root directly)"; exit 1; }
RUN_HOME="$(getent passwd "$RUN_USER" | cut -d: -f6)"
HERE="$(cd "$(dirname "$0")/.." && pwd)"                 # .../record_orb_slam/orbslam3
[ -x "$RUN_HOME/orbslam/apps/mono_live" ] || { echo "build first:  ./build_orbslam3_jetson.sh  (as $RUN_USER, no sudo)"; exit 1; }

# fastest power mode (persists across reboots)
if command -v nvpmodel >/dev/null; then
  echo "setting power mode MAXN (nvpmodel -m 0) - if it asks to reboot, answer yes"
  nvpmodel -m 0 || true
fi

cat > "$SERVICE" <<EOF
[Unit]
Description=Live ORB-SLAM3 (monocular), headless
After=multi-user.target network.target
Wants=network.target

[Service]
Type=simple
User=$RUN_USER
Environment=HOME=$RUN_HOME
Environment=STREAM=0
Environment=SLAM_FPS=60
Environment=POSE_UDP=$POSE_UDP
Environment=G305=$G305
Environment=G305_ZOOM=$G305_ZOOM
Environment=CAMERA=$CAMERA
WorkingDirectory=$HERE
# '+' = run this one step as root: pin all clocks to the maximum
ExecStartPre=+/usr/bin/jetson_clocks
ExecStart=/bin/bash $HERE/run_live.sh
Restart=on-failure
RestartSec=5
# stop = SIGTERM to every process; mono_live saves the trajectory on SIGTERM
KillSignal=SIGTERM
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable orbslam-live
echo
echo "Installed. It starts at every boot. Start it now with:  sudo systemctl start orbslam-live"
echo "Watch it (optional):  tail -f $RUN_HOME/orbslam/logs/live_*.log"
