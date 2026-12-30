# Fit the LED ring and the render-model ring, then the rotation that lines them up.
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


def fit_plane(pts):
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c)
    n = vt[-1]
    if n[1] < 0 and abs(n[1]) > abs(n[2]):
        n = -n
    return c, n


def fit_circle(pts, normal):
    # Project to plane, fit circle, return center in 3D and radius.
    n = normal / np.linalg.norm(normal)
    # basis
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(n, a)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    c0 = pts.mean(axis=0)
    xy = np.stack([(pts - c0) @ u, (pts - c0) @ v], axis=1)
    # algebraic circle fit
    A = np.c_[2 * xy, np.ones(len(xy))]
    b = (xy ** 2).sum(axis=1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    center2 = sol[:2]
    r = math.sqrt(sol[2] + center2 @ center2)
    center = c0 + center2[0] * u + center2[1] * v
    return center, r


def describe(name, pts):
    c, n = fit_plane(pts)
    center, r = fit_circle(pts, n)
    print(name)
    print("  plane centroid mm", np.round(c * 1000, 1), "normal", np.round(n, 3))
    print("  circle center mm", np.round(center * 1000, 1), "radius %.1f mm" % (r * 1000))
    print("  center dist from origin %.1f mm" % (np.linalg.norm(center) * 1000))
    return center, n, r


root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
for side in ("left", "right"):
    cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side, encoding="utf-8"))
    leds = np.array([v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()])
    lc, ln, lr = describe(side + " LED", leds)

    body = load_obj(os.path.join(root, "oculus_rifts_controller_%s" % side, "body.obj"))
    # Ring band: forward of the handle, away from the centerline.
    ring = body[(body[:, 2] < 0.060) & (np.linalg.norm(body[:, :2], axis=1) > 0.025)]
    rc, rn, rr = describe(side + " render ring", ring)

    # Handle direction: centroid of the far handle minus ring center.
    handle = body[body[:, 2] > 0.10]
    hc = handle.mean(axis=0)
    print("  handle centroid mm", np.round(hc * 1000, 1))
    print("  handle - ring center", np.round((hc - rc) * 1000, 1))
