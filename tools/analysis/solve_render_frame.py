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
    n = vt[-1]
    n = n / np.linalg.norm(n)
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


def ang(a, b):
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(a @ b)))))


def rot_between(a, b):
    # rotation taking unit a to unit b, then a second axis
    pass


root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
for side in ("left", "right"):
    cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side, encoding="utf-8"))
    leds = np.array([v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()])
    lc, ln, lr = fit_circle(leds)
    body = load_obj(os.path.join(root, "oculus_rifts_controller_%s" % side, "body.obj"))
    ring = body[(body[:, 2] < 0.060) & (np.linalg.norm(body[:, :2], axis=1) > 0.025)]
    rc, rn, rr = fit_circle(ring)
    handle = body[body[:, 2] > 0.10].mean(axis=0)
    print("===", side, "===")
    print("LED center", np.round(lc * 1000, 2), "normal", np.round(ln, 4), "r", round(lr * 1000, 1))
    print("RND center", np.round(rc * 1000, 2), "normal", np.round(rn, 4), "r", round(rr * 1000, 1))
    print("angle LED normal vs center", round(ang(ln, lc), 1), "render", round(ang(rn, rc), 1), "render flipped", round(ang(-rn, rc), 1))
    print("handle", np.round(handle * 1000, 1), "handle-center", np.round((handle - rc) * 1000, 1))

    # Build frames: Z = ring normal (sign chosen so handle is +something consistent),
    # Y = component of center direction orthogonal to normal.
    def frame(center, normal, handle_pt):
        z = normal / np.linalg.norm(normal)
        # flip normal so it points toward the handle side? handle is opposite the ring face maybe
        y = center - z * (center @ z)
        if np.linalg.norm(y) < 1e-6:
            y = np.array([0.0, 1, 0])
        y = y / np.linalg.norm(y)
        x = np.cross(y, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return np.stack([x, y, z], axis=1)  # columns

    # Try both normal signs for the render ring; keep the one whose mapped LEDs land nearer the render ring.
    best = None
    for sign in (1.0, -1.0):
        Fl = frame(lc, ln, None)
        Fr = frame(rc, sign * rn, handle)
        # R maps LED coords to render coords: Fr = R * Fl  => R = Fr * Fl^T
        R = Fr @ Fl.T
        mapped = (R @ leds.T).T
        # distance of mapped LED centroid to render ring center, and mean distance to ring plane/circle
        err_c = np.linalg.norm(mapped.mean(axis=0) - rc)
        # radial error in render ring plane
        n = sign * rn
        radial = []
        for p in mapped:
            d = p - rc
            d = d - n * (d @ n)
            radial.append(abs(np.linalg.norm(d) - rr))
        score = float(np.mean(radial))
        print(" sign", sign, "mean radial err mm", round(score * 1000, 2), "centroid err mm", round(err_c * 1000, 2))
        print("  R\n", np.round(R, 4))
        if best is None or score < best[0]:
            best = (score, sign, R, mapped)

    score, sign, R, mapped = best
    print("best sign", sign, "radial mm", round(score * 1000, 2))
    # If origins match, mapped LED center should equal render center. Residual is an origin shift.
    shift = rc - mapped.mean(axis=0)
    # mapped mean is not the circle center; use circle center of mapped points
    mc, mn, mr = fit_circle(mapped)
    print("mapped LED circle center mm", np.round(mc * 1000, 2), "render", np.round(rc * 1000, 2))
    print("origin shift render-minus-mapped mm", np.round((rc - mc) * 1000, 2))
    print("mapped radius", round(mr * 1000, 1))
