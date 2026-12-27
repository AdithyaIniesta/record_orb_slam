# Live SLAM on the Jetson - details

## Camera
`./slam` picks the G305 zoom camera at 1x if it is connected (`/dev/zoomcam`, or the only camera with YUYV but not UYVY),
otherwise the boresight camera on `/dev/video0`. `./slam 3` = G305 at 3x. Set the zoom and lock focus before starting.

G305 settings for 1x-30x: `orbslam3/settings/g305/` (1x-8x measured in-house, 9x-30x vendor design values, no distortion).
Rebuild: `python3 orbslam3/make_g305_settings.py <jetson-tracking-perception>/calibration`.
Use 1x: from about 4x the view is too narrow for monocular SLAM.

## slam.conf
Copy `slam.conf.example` to `slam.conf`. Read by `./slam` and the platform auto-start (no reinstall).
- `POSE_UDP=192.168.1.50:5011` send every pose to this address (wireless link)
- `CAMERA=/dev/video2` force a camera
- `G305_ZOOM=1` zoom for the platform auto-start

## Pose messages (UDP text)
- `P t_ns x y z qx qy qz qw` every tracked frame
- `S state fps mean_ms skipped` once a second
- `N` a new map started

Monocular: no real-world scale until the IMU is added.

## Platform mode
Starts at power-on, no preview video, full clocks (keep the fan connected), restarts if it crashes.

## Speed (Orin NX)
640x360, 1000-1500 features: about 30-45 fps, CPU only. Install problems and fixes: `orbslam3_jetson.md`.
