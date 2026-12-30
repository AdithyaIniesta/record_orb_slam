# record_orb_slam

Record camera + IMU on a Jetson rig, calibrate, run ORB-SLAM3.

| folder | what |
|---|---|
| `rigcapture/` | Windows recording app |
| `kalibr_noros/` | camera-IMU calibration (Kalibr without ROS) |
| `orbslam3/` | ORB-SLAM3 build, settings, live SLAM |

## Live SLAM on the Jetson

Once:
```bash
git clone git@github.com:AdithyaIniesta/record_orb_slam.git && cd record_orb_slam
sudo apt install -y libssl-dev libboost-serialization-dev libglew-dev libepoxy-dev
./orbslam3/build_orbslam3_jetson.sh
```

Every day:
```bash
./slam              # run now (Ctrl+C stops)
./slam 3            # G305 at 3x
./slam platform     # auto-start at power-on, no screen
./slam desk         # back to desk
./slam status | log | stop
```
Move the camera **sideways** until it tracks. Results: `~/orbslam/live_out/`. More: `docs/live_slam.md`.

**See a run in 3D:** open `orbslam3/trajectory_viewer.html` in a browser and pick `f_live_N.txt` and `kf_live_N.txt` together.

## Recording (Windows)
`rigcapture\build_gui.bat` once, then run `RigCapture.exe`: Jetson IP, **START RECORDING**, **Copy to PC**. Needs GStreamer.
More: `docs/rigcapture_notes.md`.

## Calibration (WSL / Ubuntu)
```bash
sudo ./kalibr_noros/setup_kalibr_noros.sh
./kalibr_noros/calibrate_imu_camera.sh RECORDING_DIR cam0
```
More: `docs/kalibr_noros.md`.

## ORB-SLAM3 on a recording (WSL / Ubuntu)
```bash
sudo ./orbslam3/build_orbslam3.sh
./orbslam3/run_mono.sh RECORDING_DIR orbslam3/settings/orbslam_mono_boresight.yaml
```

## Status
Done: recording, Kalibr, ORB-SLAM3 in WSL and live on Orin NX. Next: SLAM with the IMU.
