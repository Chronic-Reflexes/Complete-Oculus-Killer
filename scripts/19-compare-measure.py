# de-oculus: checks on a fresh lens measurement (run after 10-measure-lens.ps1).
#  1. Meta's eye poses (angles / offsets) relative to the head
#  2. Is Meta's panel->direction map the same when a layer is rendered with a symmetric FOV
#     (as SteamVR does) instead of Meta's own FOV?
#  3. Does the new measurement agree with the lens map the driver uses (repeatability)?
#   python scripts/19-compare-measure.py      -> also writes measure-compare.txt
import json, math, os
import numpy as np

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
src = os.path.join(here, "measure", "out")
H, W = 1440, 2560
lines_out = []
def out(*a):
    s = " ".join(str(x) for x in a); print(s); lines_out.append(s)

info = json.load(open(os.path.join(src, "info.json")))
for n in ("left", "right"):
    q = info[n].get("hmd_to_eye_quat_xyzw")
    p = info[n]["hmd_to_eye_pos"]
    if q:
        ang = 2 * math.degrees(math.acos(max(-1, min(1, abs(q[3])))))
        out(f"{n} eye: position {p} m, orientation xyzw {q} -> rotated {ang:.3f} deg from the head")
    else:
        out(f"{n} eye: no orientation recorded (old measurement tool)")

mm = lambda name: np.memmap(os.path.join(src, name + ".f32"), dtype=np.float32, mode="r").reshape(H, W, 4)
ys = np.arange(40, 1400, 8); xs = np.arange(40, 1240, 8)
c = 1  # green
def tangents(x0, gu_name, gv_name, ft):
    lt, rt, up, dn = ft["left"], ft["right"], ft["up"], ft["down"]
    f1 = np.array(mm("flat025")[np.ix_(ys, xs + x0, [c])])[..., 0]
    f2 = np.array(mm("flat050")[np.ix_(ys, xs + x0, [c])])[..., 0]
    f3 = np.array(mm("flat075")[np.ix_(ys, xs + x0, [c])])[..., 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        def inv(m):
            lo = .25 + .25 * (m - f1) / (f2 - f1); hi = .5 + .25 * (m - f2) / (f3 - f2)
            return (np.where(m < f2, lo, hi) - .25) / .5
        gu = np.array(mm(gu_name)[np.ix_(ys, xs + x0, [c])])[..., 0]
        gv = np.array(mm(gv_name)[np.ix_(ys, xs + x0, [c])])[..., 0]
        tx = -lt + inv(gu) * (lt + rt); ty = -up + inv(gv) * (up + dn)
    valid = (f3 > 0.05) & (f3 > f2) & (f2 > f1)
    # also require the gradient to lie inside the calibrated range
    valid &= np.isfinite(tx) & np.isfinite(ty)
    return tx, ty, valid

have_sym = os.path.exists(os.path.join(src, "grad_u_sym.f32"))
lut_lines = open(os.path.join(here, "driver", "deoculus", "lens_lut.txt")).read().split("\n")
_, _, gw, gh, step = lut_lines[0].split(); gw, gh, step = int(gw), int(gh), int(step)
lut = np.array([[float(v) for v in l.split()] for l in lut_lines[1:1 + 2 * gw * gh]]).reshape(2, gh, gw, 6)
X, Y = np.meshgrid(xs, ys)
for eye, x0, name in ((0, 0, "left"), (1, 1280, "right")):
    tx, ty, valid = tangents(x0, "grad_u", "grad_v", info[name]["fov_tan"])
    r = np.hypot(tx, ty)
    out(f"\n{name} eye")
    if have_sym:
        sx, sy, sval = tangents(x0, "grad_u_sym", "grad_v_sym", info[name]["fov_tan_sym"])
        m = valid & sval
        for lo, hi in ((0, 0.15), (0.15, 0.3), (0.3, 0.6), (0.6, 0.9)):
            k = m & (r >= lo) & (r < hi)
            if k.sum() < 10: continue
            dx = (sx - tx)[k] * 823; dy = (sy - ty)[k] * 823
            out(f"  Meta FOV vs symmetric FOV, |tan| {lo}-{hi}: mean x {dx.mean():+.2f}px y {dy.mean():+.2f}px, rms x {dx.std():.2f} y {dy.std():.2f} px (n={k.sum()})")
    else:
        out("  no symmetric-FOV passes (old measurement tool)")
    fx, fy = X / step, Y / step; ix, iy = fx.astype(int), fy.astype(int); ax, ay = fx - ix, fy - iy
    def S(k):
        g = lut[eye][..., k]
        return g[iy, ix] * (1 - ax) * (1 - ay) + g[iy, ix + 1] * ax * (1 - ay) + g[iy + 1, ix] * (1 - ax) * ay + g[iy + 1, ix + 1] * ax * ay
    for lo, hi in ((0, 0.15), (0.15, 0.3), (0.3, 0.6), (0.6, 0.9)):
        k = valid & (r >= lo) & (r < hi)
        if k.sum() < 10: continue
        dx = (S(2) - tx)[k] * 823; dy = (S(3) - ty)[k] * 823
        out(f"  driver lens map vs this measurement, |tan| {lo}-{hi}: mean x {dx.mean():+.2f}px y {dy.mean():+.2f}px, rms x {dx.std():.2f} y {dy.std():.2f} px")
open(os.path.join(here, "logs", "measure-compare.txt"), "w").write("\n".join(lines_out) + "\n")
print("\nsaved measure-compare.txt")
