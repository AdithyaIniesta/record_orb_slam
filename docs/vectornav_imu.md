# Live SLAM with a VectorNav IMU

Camera: the **G305** at 1x if it is connected, otherwise the boresight camera (`G305=0 ./slam imu` forces that one).
IMU: VectorNav VN-100, 200 or 300 on a USB serial cable.

## 1. Build and check the sensor
```bash
./orbslam3/build_orbslam3_jetson.sh
./slam imu test
```
Still and flat, it must show about 200 Hz, `|a|` about 9.81, z about -9.8, `lost 0`.

- `mono_inertial_vn is missing`: `sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev`, then build again.
- No permission: `sudo usermod -aG dialout $USER`, then log in again.

## 2. Calibrate (once, and again whenever the IMU or camera is moved)
A Cube Orange calibration does **not** fit. Fix the AprilGrid (`kalibr_noros/inputs/`, measure a tag) to a wall, in bright light.
```bash
./slam imu calib
bash kalibr_noros/calibrate_imu_camera.sh ~/recordings/vn_g305_01x_1
```
The first command records 90 s: board always in view and sharp, turn about all axes, push quickly in all directions.
The second needs Kalibr (`docs/kalibr_noros.md`) and prints the name of the settings file it wrote. On a PC: copy the recording there, run it
there, and copy that settings file back to `orbslam3/settings/` on the Jetson.

Good: reprojection error below about 0.5 px. Check the lever arm with a ruler, Kalibr is only good to a few cm there.

## 3. Run
```bash
./slam imu
```
Move with some speed in all directions until it shows `TRACKING, metric`. Before that the scale is unknown.
The saved `f_imu_N.txt` holds poses of the **IMU** relative to where it started (sensor axes: z down), not of the camera.

## G305
- Each start moves the zoom to the calibrated position, switches digital zoom and the camera's own **stabiliser off** and holds the
  focus where it is. The stabiliser shifts the picture against the IMU, so it must stay off.
- The camera must be in a 1920x1080 mode, preferably 60 fps.
- Use 1x. `./slam imu 2` works the same way but needs its own calibration (`G305_ZOOM=2 ./slam imu calib`).
- The converter box delays the picture. Kalibr measures that delay (`IMU.TimeShift`, negative). It may change with the camera mode (60 or 30 fps):
  calibrate again after changing it.

## Which IMU data
Default: `UncompAccel` + `UncompGyro`: factory calibration applied (scale, alignment, temperature), Kalman filter not applied.
ORB-SLAM3 estimates the bias itself. `--imu-filtered` selects the Kalman-corrected values.
The program sets the output on every start and stores nothing in the sensor's flash.

## Times
The sensor's own clock is mapped to `CLOCK_MONOTONIC`, the clock of the camera frames. What remains is a constant shift
(`IMU.TimeShift`, t_imu = t_cam + shift).
