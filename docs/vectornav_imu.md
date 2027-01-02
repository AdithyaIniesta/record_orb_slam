# Live SLAM with a VectorNav IMU

Boresight camera + VectorNav (VN-100, 200, 300) on the Jetson. Files: `orbslam3/apps/vectornav_imu.h`, `vectornav_imu.cpp`, `mono_inertial_vn.cc`.

## 1. Build and check the sensor
```bash
./orbslam3/build_orbslam3_jetson.sh
./slam imu test
```
Still and flat, it must show about 200 Hz, `|a|` about 9.81, z about -9.8, `lost 0`.

If it says `mono_inertial_vn is missing`: `sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev`, then build again.

"No permission": `sudo usermod -aG dialout $USER`, then log in again.

## 2. Calibrate (once, and again whenever the IMU or camera is moved)
The Cube Orange's calibration does **not** fit: the VectorNav sits somewhere else.

1. Start a normal RigCapture recording in front of the AprilGrid. During it, on the Jetson:
   `./slam imu test ~/vn.csv` (start before, stop after the movement).
2. Copy both to the PC and run (from the repo folder):
```bash
VECTORNAV=vn.csv bash kalibr_noros/calibrate_imu_camera.sh RECORDING_DIR
cd orbslam3
python3 make_inertial_settings.py settings/orbslam_mono_boresight_live.yaml \
    ../kalibr_noros/results/NAME_cam0_vectornav/NAME_cam0_vectornav-camchain-imucam.yaml \
    ../kalibr_noros/inputs/imu_vectornav_200hz.yaml settings/orbslam_monoinertial_vectornav.yaml
```

## 3. Run
```bash
./slam imu
```
Move with some speed in all directions until it shows `TRACKING, metric`. Before that the scale is unknown.
The saved `f_imu_N.txt` holds poses of the **IMU** relative to where it started (sensor axes: z down), not of the camera.

## Which IMU data
Default: `UncompAccel` + `UncompGyro`: factory calibration applied (scale, alignment, temperature), Kalman filter not applied.
ORB-SLAM3 estimates the bias itself. `--imu-filtered` selects the Kalman-corrected values.
The program sets the output on every start and stores nothing in the sensor's flash.

## Times
The sensor's own clock is mapped to `CLOCK_MONOTONIC`, the clock of the camera frames. What remains is a constant shift, which
Kalibr measures (`IMU.TimeShift`).
