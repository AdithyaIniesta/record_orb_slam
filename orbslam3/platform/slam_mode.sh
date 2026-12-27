#!/bin/bash
# Switch the Jetson between the two ways of running live ORB-SLAM3.
#
#   sudo ./slam_mode.sh platform   headless: SLAM starts by itself at every power-on, no preview video (mounted on the platform)
#   sudo ./slam_mode.sh desk       with a PC: auto-start off; use RigCapture (SLAM button, 3D view) or ./run_live.sh with preview
#   ./slam_mode.sh                 show the current mode
#
# Both modes share the same build, settings and output folder (~/orbslam/live_out).
# 'platform' needs install_platform_service.sh to have been run once.
set -u
SERVICE=orbslam-live
mode="${1:-}"

show() {
  if systemctl is-enabled --quiet "$SERVICE" 2>/dev/null; then
    echo "mode: PLATFORM (starts at power-on, headless)  - running now: $(systemctl is-active "$SERVICE")"
  else
    echo "mode: DESK (no auto-start; use RigCapture or ./run_live.sh)"
  fi
}

case "$mode" in
  "") show ;;
  platform)
    [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
    [ -f /etc/systemd/system/$SERVICE.service ] || { echo "install it once first: sudo ./install_platform_service.sh"; exit 1; }
    pkill -f "^python3 .*stereo_capture" 2>/dev/null; sleep 1        # free the camera if RigCapture's capture program has it
    systemctl enable --now "$SERVICE"; show ;;
  desk)
    [ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
    systemctl disable --now "$SERVICE" 2>/dev/null; show ;;
  *) echo "usage: sudo $0 platform | desk    (no argument: show the mode)"; exit 1 ;;
esac
