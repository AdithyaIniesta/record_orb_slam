#!/usr/bin/env python3
"""Make ORB-SLAM3 settings files for the MC-G305 zoom camera, one per zoom level 1x..30x.

    python3 make_g305_settings.py PATH/TO/jetson-tracking-perception/calibration [--out settings/g305]

Sources (both in the jetson-tracking-perception calibration folder, branch feature/apriltag-layer):
  1x..8x   g305_zoom/<N>x_0x<VISCA>.json   MEASURED in-house on a ChArUco/AprilTag board (2026-11-06), 1920x1080.
                                         1x has real lens distortion; 2x..8x have distortion 0 and the principal
                                         point locked to the image centre.
  9x..30x  g305_zoom_intrinsics.json     VENDOR DESIGN values: fx = f_mm / 2.25 um, no distortion, centre (960, 540).
                                         Not measured (planar boards fail at these narrow fields of view).

Every file keeps the 1920x1080 intrinsics and asks ORB-SLAM3 to process at 640x360 (Camera.newWidth/newHeight);
ORB-SLAM3 scales the intrinsics itself. The zoom and focus must be locked at the file's zoom while SLAM runs.
"""
import argparse, glob, json, os, re

TEMPLATE = """%YAML:1.0

# MC-G305 zoom camera at {zoom}x (VISCA zoom position {hex}), {source}
# Lock zoom AND focus at this setting while SLAM runs; any zoom change makes these numbers wrong.
# Horizontal field of view {hfov:.2f} deg. {advice}

File.version: "1.0"

Camera.type: "PinHole"

Camera1.fx: {fx:.6f}
Camera1.fy: {fy:.6f}
Camera1.cx: {cx:.6f}
Camera1.cy: {cy:.6f}

Camera1.k1: {k1:.8f}
Camera1.k2: {k2:.8f}
Camera1.p1: {p1:.8f}
Camera1.p2: {p2:.8f}
Camera1.k3: {k3:.8f}

Camera.width: 1920
Camera.height: 1080

Camera.fps: 60

# gray images
Camera.RGB: 1

ORBextractor.nFeatures: 1500
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 8
ORBextractor.minThFAST: 3

Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0

# processing size: the program resizes with System::GetImageScale(); the intrinsics above stay those of the 1920x1080 image
Camera.newWidth: 640
Camera.newHeight: 360
"""


def advice(hfov):
    if hfov >= 30:
        return "Wide view: the recommended zoom for SLAM."
    if hfov >= 10:
        return "Narrow view: fewer features and weak parallax; SLAM works only with good texture and steady motion."
    return "Very narrow view: monocular SLAM is unlikely to initialise or track reliably here."


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("calibration_dir")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "settings", "g305"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    table = json.load(open(os.path.join(a.calibration_dir, "g305_zoom_intrinsics.json")))
    rows = {}
    for i, zoom in enumerate(table["nominal_zoom"]):
        dist = table["dist"][i] if isinstance(table["dist"][0], list) else table["dist"]
        rows[int(zoom)] = dict(fx=table["fx"][i], fy=table["fy"][i], cx=table["cx"][i], cy=table["cy"][i], dist=dist,
                               hex=table["zoom_position_hex"][i], hfov=table["hfov_deg"][i],
                               source="VENDOR DESIGN values (f_mm %.2f / pixel pitch 2.25 um), no distortion, not measured."
                                      % table["f_mm"][i])
    for path in glob.glob(os.path.join(a.calibration_dir, "g305_zoom", "*x_0x*.json")):
        m = json.load(open(path))
        zoom = int(re.match(r"(\d+)x_", os.path.basename(path)).group(1))
        rows[zoom] = dict(fx=m["fx"], fy=m["fy"], cx=m["cx"], cy=m["cy"], dist=m["distortion_coefficients"],
                          hex=m["zoom_position_hex"], hfov=m["hfov_deg"],
                          source="MEASURED in-house (%s, %d images, RMS %.2f px)."
                                 % (os.path.basename(path), m["num_images_used"], m["rms_reprojection_error_px"]))

    for zoom in sorted(rows):
        r = rows[zoom]
        k1, k2, p1, p2, k3 = (list(r["dist"]) + [0.0] * 5)[:5]
        text = TEMPLATE.format(zoom=zoom, hex=r["hex"], source=r["source"], hfov=r["hfov"], advice=advice(r["hfov"]),
                               fx=r["fx"], fy=r["fy"], cx=r["cx"], cy=r["cy"], k1=k1, k2=k2, p1=p1, p2=p2, k3=k3)
        with open(os.path.join(a.out, "g305_%02dx.yaml" % zoom), "w") as f:
            f.write(text)
        print("g305_%02dx.yaml  fx=%8.1f  hfov=%5.2f deg  %s" % (zoom, r["fx"], r["hfov"], r["source"].split(" (")[0]))


if __name__ == "__main__":
    main()
