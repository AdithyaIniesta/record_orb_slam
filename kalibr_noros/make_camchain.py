#!/usr/bin/env python3
"""Kalibr camera chain from an ORB-SLAM3 monocular settings file (e.g. orbslam3/settings/g305/g305_01x.yaml).

    python3 make_camchain.py SETTINGS.yaml OUT.yaml

Kalibr's radial-tangential model has k1,k2,p1,p2 but no k3, so the four are re-fitted to the five-coefficient model over the image.
"""
import re, sys
import numpy as np

text = open(sys.argv[1], encoding="utf-8").read()
v = {k: float(x) for k, x in re.findall(r"^(Camera1?\.\w+):\s*([-+.\deE]+)\s*$", text, re.M)}
fx, fy, cx, cy = (v["Camera1." + k] for k in ("fx", "fy", "cx", "cy"))
k1, k2, p1, p2, k3 = (v.get("Camera1." + k, 0.0) for k in ("k1", "k2", "p1", "p2", "k3"))
w, h = int(v["Camera.width"]), int(v["Camera.height"])


def basis(x, y):
    """Shift of a point per unit of k1, k2, p1, p2, k3 (the model is linear in them)."""
    r = x * x + y * y
    return (np.stack([x * r, x * r**2, 2 * x * y, r + 2 * x * x, x * r**3], -1),
            np.stack([y * r, y * r**2, r + 2 * y * y, 2 * x * y, y * r**3], -1))


full = np.array([k1, k2, p1, p2, k3])
u, q = np.meshgrid(np.linspace(0, w - 1, 65), np.linspace(0, h - 1, 37))
xd, yd = (u.ravel() - cx) / fx, (q.ravel() - cy) / fy
x, y = xd.copy(), yd.copy()
for _ in range(100):                                                                # undistort the image grid
    bx, by = basis(x, y)
    x, y = xd - bx @ full, yd - by @ full
bx, by = basis(x, y)
A = np.concatenate([fx * bx, fy * by])
four = np.linalg.lstsq(A[:, :4], A @ full, rcond=None)[0]
e = (A[:, :4] @ four - A @ full).reshape(2, -1)
err = np.hypot(e[0], e[1])
print("camera chain from %s: 4-coefficient fit differs by %.3f px on average, %.3f px at most (corner)" % (sys.argv[1].split("/")[-1], err.mean(), err.max()))
if err.mean() > 0.5:
    print("WARNING: that is a lot; calibrate the lens again with a 4-coefficient model")
with open(sys.argv[2], "w") as f:
    f.write("cam0:\n  camera_model: pinhole\n  intrinsics: [%.6f, %.6f, %.6f, %.6f]\n  distortion_model: radtan\n"
            "  distortion_coeffs: [%.8f, %.8f, %.8f, %.8f]\n  resolution: [%d, %d]\n  rostopic: /cam0/image_raw\n" % (fx, fy, cx, cy, *four, w, h))
