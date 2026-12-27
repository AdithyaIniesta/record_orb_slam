# record_orb_slam

Record camera + IMU data on a Jetson rig, calibrate camera-IMU, run ORB-SLAM3.

| folder | what | where it runs |
|---|---|---|
| `rigcapture/` | recording app (preview, record, copy) | Windows PC / laptop (+ capture program on the Jetson, uploaded by the app) |
| `kalibr_noros/` | Kalibr without ROS: camera-IMU calibration, printable board, results | WSL / Ubuntu |
| `orbslam3/` | ORB-SLAM3 build + run scripts and settings | WSL / Ubuntu (Jetson: next) |

## 1. RigCapture (Windows)
Needs: **GStreamer** (`gst-launch-1.0` on PATH), the Windows **OpenSSH client** (built in), same network as the Jetson.
```bat
cd rigcapture
build_gui.bat          :: once, needs Python 3.9+ and internet -> dist\RigCapture.exe  (or just copy the exe)
```
1. Double-click `RigCapture.exe`. Enter the Jetson **IP** and **SSH user**, press **Apply**.
2. **Set up Jetson login (once)**: type the Jetson password in the console that opens, then **Apply** again.
3. Jetson, once: Cube Orange on USB and `sudo usermod -aG dialout <user>`.
4. Pick the camera(s), **Save at 30** (two cameras) or 60 (one camera), press **START RECORDING**, **STOP**.
5. **Copy selected to this PC** -> `recordings\stereo_NNNN` (EuRoC layout, works with ORB-SLAM3 and Kalibr).

## 2. Kalibr without ROS (WSL / Ubuntu 22.04)
```bash
sudo ./kalibr_noros/setup_kalibr_noros.sh                       # once, 10-30 min
./kalibr_noros/calibrate_imu_camera.sh RECORDING_DIR cam0       # cam0 = 6 mm boresight, cam1 = 8 mm depression
```
Print `kalibr_noros/inputs/aprilgrid_kalibr_6x4_50mm_A3.pdf` at 100 %, fix it flat and still, measure a tag and set
`tagSize`. Record 60 s moving only the rig. Result: `kalibr_noros/results/<recording>_<cam>/` (`T_cam_imu`, time shift).
Details and what to trust: `docs/kalibr_noros.md`.

On the Jetson (JetPack 5, uses the CUDA OpenCV in `/opt/opencv-4.10.0-cuda`): `./kalibr_noros/setup_kalibr_jetson.sh` (no root; it prints
the one `sudo apt install` line it needs), then the same `calibrate_imu_camera.sh`. Not yet tested on a device.

## 3. ORB-SLAM3 (WSL / Ubuntu 22.04)
```bash
sudo ./orbslam3/build_orbslam3.sh                               # once, clones upstream, 20-40 min
./orbslam3/run_mono.sh RECORDING_DIR orbslam3/settings/orbslam_mono_boresight.yaml
python3 rigcapture/tools/replay_orbslam.py RECORDING_DIR RECORDING_DIR/orbslam_*/f_*.txt --out replay.mp4   # video of the run (needs numpy, matplotlib, opencv)
```
`run_mono.sh` prints how many frames got a pose. Monocular without IMU: arbitrary scale, needs sideways motion.

### Live SLAM on the Jetson (JetPack 5)

**Once, on a new Jetson**
```bash
git clone git@github.com:AdithyaIniesta/record_orb_slam.git && cd record_orb_slam
sudo apt install -y libssl-dev libboost-serialization-dev libglew-dev libepoxy-dev     # the only sudo step for the build
./orbslam3/build_orbslam3_jetson.sh                                                    # no root, 20-40 min, installs in ~/orbslam
```

**Everyday use - one command, from the `record_orb_slam` folder**
```bash
./slam              # run SLAM now (Ctrl+C stops and saves). Finds the camera itself: G305 at 1x if connected, else the boresight camera
./slam 3            # G305 at 3x instead (set the zoom and lock focus first)
./slam platform     # going on the platform: SLAM starts by itself at every power-on, no screen, no preview video
./slam desk         # back on the desk: no auto-start, RigCapture works again
./slam status       # which mode, is it running
./slam log          # watch it (platform)
./slam stop         # stop it (platform), the trajectory is saved
```
Settings you set once go in `slam.conf` (copy `slam.conf.example`): `POSE_UDP=192.168.1.50:5011` sends every pose over the
network / wireless link, `CAMERA=/dev/video2` forces a camera. The platform auto-start reads it too - no reinstall.
Results: `~/orbslam/live_out/` - logs: `~/orbslam/logs/`. Move the camera slowly **sideways** until it is TRACKING.

G305 settings for every zoom 1x-30x: `orbslam3/settings/g305/` (1x-8x measured, 9x-30x vendor design values); rebuild with
`python3 orbslam3/make_g305_settings.py <jetson-tracking-perception>/calibration`. Use 1x for SLAM: from about 4x the view is too
narrow for monocular SLAM to track reliably.

**Pose messages** (UDP text, one per line): `P t_ns x y z qx qy qz qw` per tracked frame, `S state fps mean_ms skipped` once a second,
`N` when a new map starts. Monocular: x y z have no real-world scale until the IMU is added.

Platform mode runs the Jetson at full clocks, which makes it hotter: keep the fan connected.

Speed on an Orin NX: 640x360 with 1000-1500 features, about 30-45 fps (CPU only, no CUDA). Problems met and their fixes: `docs/orbslam3_jetson.md`.

## Status
- Verified: RigCapture (Windows 11, exe builds from scratch, IMU 100 Hz, live SLAM button + 3D view), Kalibr camera-IMU on real recordings,
  ORB-SLAM3 in WSL and live on a Jetson Orin NX (JetPack 5.1.5).
- Not done yet: visual-inertial runs (Cube IMU into ORB-SLAM3), exact lever arm (measure with calipers), install on a second Jetson.
- More: `docs/rigcapture_notes.md` (IMU format, limits), `docs/kalibr_noros.md`, `docs/orbslam3_jetson.md`.
