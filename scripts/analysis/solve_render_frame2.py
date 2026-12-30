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
    radius = math.sqrt(max(0.0, sol[2] + sol[0] ** 2 + sol[1] ** 2))
    return center, n, radius


def unit(v):
    return v / np.linalg.norm(v)


def rot_a_to_b(a, b):
    a, b = unit(a), unit(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        # 180 deg: pick an orthogonal axis
        axis = unit(np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0]))
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        return np.eye(3) + 2 * K @ K
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))


def rot_axis(axis, ang):
    axis = unit(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)


root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
side = "left"
cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side, encoding="utf-8"))
leds = np.array([v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()])
led_n = np.array([v[3:6] for v in cal["TrackedObject"]["ModelPoints"].values()])
print("mean LED emission normal", np.round(unit(led_n.mean(axis=0)), 3))
lc, ln, lr = fit_circle(leds)
print("LED plane normal", np.round(ln, 3), "center", np.round(lc * 1000, 1))

body = load_obj(os.path.join(root, "oculus_rifts_controller_left", "body.obj"))
# radius from the handle axis (x=0,y=0) 
rad = np.linalg.norm(body[:, :2], axis=1)
print("body z percentiles", np.round(np.percentile(body[:, 2], [0, 10, 25, 50, 75, 90, 100]) * 1000, 1))
for z0, z1 in ((0.02, 0.045), (0.025, 0.055), (0.03, 0.06), (0.02, 0.07)):
    sel = body[(body[:, 2] >= z0) & (body[:, 2] <= z1) & (rad > 0.028)]
    if len(sel) < 20:
        continue
    c, n, r = fit_circle(sel)
    print("band", z0, z1, "n", len(sel), "center", np.round(c * 1000, 1), "normal", np.round(n, 3), "r", round(r * 1000, 1))

# Use the band that matches LED radius best.
ring = body[(body[:, 2] >= 0.02) & (body[:, 2] <= 0.055) & (rad > 0.030)]
rc, rn, rr = fit_circle(ring)
print("chosen render center", np.round(rc * 1000, 1), "n", np.round(rn, 3), "r", round(rr * 1000, 1), "count", len(ring))

# Align normals. LED emission mean tells the face direction.
face = unit(led_n.mean(axis=0))
if ln @ face < 0:
    ln = -ln
# Render ring faces -Z or +Z? Handle is at larger z than the ring, so the open face
# toward the user when pointing forward depends on the model. Try both.
for sign, label in ((1.0, "n"), (-1.0, "-n")):
    target_n = sign * rn
    R1 = rot_a_to_b(ln, target_n)
    # residual twist: align projected center directions
    c_rot = R1 @ lc
    def proj(v, n):
        return v - n * (v @ n)
    a = proj(c_rot, target_n)
    b = proj(rc, target_n)
    # if centers are not the rotation origin, projected centers still define twist
    # only if the origin is shared. Print the angle.
    a, b = unit(a), unit(b)
    twist = math.atan2(float(target_n @ np.cross(a, b)), float(a @ b))
    R = rot_axis(target_n, twist) @ R1
    mapped_c = R @ lc
    print(label, "twist deg", round(math.degrees(twist), 1))
    print("  mapped LED center", np.round(mapped_c * 1000, 1), "render center", np.round(rc * 1000, 1))
    print("  delta mm", np.round((rc - mapped_c) * 1000, 1))
    mapped = (R @ leds.T).T + (rc - mapped_c)
    # after shift, radial error
    err = []
    for p in mapped:
        d = p - rc
        d = d - target_n * (d @ target_n)
        err.append(abs(np.linalg.norm(d) - rr))
    print("  radial err after shift mm", round(float(np.mean(err)) * 1000, 2))
    print("  R\n", np.round(R, 4))
    # where does LED +Y and the IMU go
    imu = np.array(cal["TrackedObject"]["ImuPosition"])
    print("  mapped IMU mm", np.round(((R @ imu) + (rc - mapped_c)) * 1000, 1))
    print("  mapped +Y", np.round(R @ np.array([0, 1.0, 0]), 3))
    print("  mapped +Z", np.round(R @ np.array([0, 0, 1.0]), 3))
