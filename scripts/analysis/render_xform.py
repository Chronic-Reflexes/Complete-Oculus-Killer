import json
import math
import os
import numpy as np

def load_obj(path):
    pts = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                pts.append([float(p[1]), float(p[2]), float(p[3])])
    return np.array(pts)

def fit_circle(pts):
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c)
    n = vt[-1] / np.linalg.norm(vt[-1])
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0.0, 1, 0])
    u = np.cross(n, a); u /= np.linalg.norm(u)
    v = np.cross(n, u)
    xy = np.stack([(pts - c) @ u, (pts - c) @ v], axis=1)
    A = np.c_[2 * xy, np.ones(len(xy))]
    b = (xy ** 2).sum(axis=1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    center = c + sol[0] * u + sol[1] * v
    return center, n

def unit(v):
    return v / np.linalg.norm(v)

def rot_a_to_b(a, b):
    a, b = unit(a), unit(b)
    v = np.cross(a, b)
    c = float(np.clip(a @ b, -1, 1))
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))

def rot_axis(axis, ang):
    axis = unit(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)

root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
for side in ("left", "right"):
    cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side, encoding="utf-8"))
    leds = np.array([v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()])
    face = unit(np.array([v[3:6] for v in cal["TrackedObject"]["ModelPoints"].values()]).mean(axis=0))
    lc, ln = fit_circle(leds)
    if ln @ face < 0:
        ln = -ln
    body = load_obj(os.path.join(root, "oculus_rifts_controller_%s" % side, "body.obj"))
    rad = np.linalg.norm(body[:, :2], axis=1)
    ring = body[(body[:, 2] >= 0.02) & (body[:, 2] <= 0.055) & (rad > 0.030)]
    rc, rn = fit_circle(ring)
    imu = np.array(cal["TrackedObject"]["ImuPosition"])
    best = None
    for sign in (1.0, -1.0):
        target = sign * rn
        R1 = rot_a_to_b(ln, target)
        def proj(v, n):
            return unit(v - n * (v @ n))
        a = proj(R1 @ lc, target)
        b = proj(rc, target)
        twist = math.atan2(float(target @ np.cross(a, b)), float(a @ b))
        R = rot_axis(target, twist) @ R1
        t = rc - R @ lc
        imu_r = R @ imu + t
        print(side, "sign", sign, "IMU render mm", np.round(imu_r * 1000, 1), "t mm", np.round(t * 1000, 2))
        if best is None or imu_r[2] > best[0]:
            best = (imu_r[2], R, t, imu_r)
    _, R, t, imu_r = best
    o = -R.T @ t
    print(" CHOSEN", side)
    print(" R")
    for row in R:
        print("  ", " ".join("% .6f" % x for x in row))
    print(" t mm", np.round(t * 1000, 2))
    print(" render origin in LED mm", np.round(o * 1000, 2))
    print(" IMU render mm", np.round(imu_r * 1000, 1))
    print(" det", round(float(np.linalg.det(R)), 5))
