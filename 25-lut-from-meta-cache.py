# de-oculus: build the driver's lens map from the distortion cache that Meta's runtime keeps
# for this headset (%LOCALAPPDATA%\Oculus\Distortion\oculus_vr_oculus_rift_s_<serial>.dime,
# a zip of per-eye 256x256 float4 grids of view-direction tangents, 11 variants each).
# Only the headset's own geometry is used; nothing of Meta's code. Needs numpy + scipy.
#   python 25-lut-from-meta-cache.py [path\to\file.dime] [variant]
# Keeps the per-colour (chromatic) offsets from the existing measured map, replaces the
# green geometry with Meta's, writes driver\deoculus\lens_lut.txt (old one kept as
# lens_lut_mirror.txt the first time).
import glob, os, shutil, sys, zipfile
import numpy as np
from scipy.optimize import least_squares

here = os.path.dirname(os.path.abspath(__file__))
lut_path = os.path.join(here, "driver", "deoculus", "lens_lut.txt")
backup = os.path.join(here, "driver", "deoculus", "lens_lut_mirror.txt")
if len(sys.argv) > 1 and sys.argv[1].endswith(".dime"):
    dime = sys.argv[1]
else:
    cands = glob.glob(os.path.join(os.environ.get("LOCALAPPDATA", ""), "Oculus", "Distortion", "*.dime"))
    if not cands:
        sys.exit("no .dime file found - run Meta's software with the headset once, or pass the path")
    dime = max(cands, key=os.path.getmtime)
variant = int(sys.argv[-1]) if len(sys.argv) > 1 and sys.argv[-1].isdigit() else 0
print("Meta distortion cache:", dime, "variant", variant)
z = zipfile.ZipFile(dime)
print(z.read("meta.json").decode())

if not os.path.exists(backup):
    shutil.copy(lut_path, backup)
lines = open(backup).read().split("\n")  # always start from the measured (mirror) map
_, _, gw, gh, step = lines[0].split(); gw, gh, step = int(gw), int(gh), int(step)
lut = np.array([[float(v) for v in l.split()] for l in lines[1:1 + 2 * gw * gh]]).reshape(2, gh, gw, 6)

def sample_grid(g, fx, fy):
    """bilinear sample of a (H, W, k) array at fractional (x, y)"""
    H, W = g.shape[:2]
    fx = np.clip(fx, 0, W - 1.001); fy = np.clip(fy, 0, H - 1.001)
    ix, iy = fx.astype(int), fy.astype(int); ax, ay = (fx - ix)[..., None], (fy - iy)[..., None]
    return g[iy, ix] * (1 - ax) * (1 - ay) + g[iy, ix + 1] * ax * (1 - ay) + g[iy + 1, ix] * (1 - ax) * ay + g[iy + 1, ix + 1] * ax * ay

r, c = np.mgrid[0:256, 0:256].astype(float)
out = np.zeros_like(lut)
for eye, name in ((0, "left"), (1, "right")):
    # Meta's grid stores (panel-native x, y); with the 90 degree panel rotation that is (eye y, eye x)
    P = np.frombuffer(z.read(f"{name}_pin.{variant}"), np.float32).reshape(256, 256, 4)[..., :2].astype(np.float64)
    T = P[..., ::-1].copy()
    # where does each Meta grid point sit on the eye image? fit an affine grid->pixel map
    # against the measured map inside Meta's default field of view (lens is rotationally
    # symmetric, so the fit is well conditioned)
    m = np.hypot(T[..., 0], T[..., 1]) < 1.0
    G = lut[eye][..., 2:4]
    zero = np.unravel_index(np.argmin(np.hypot(T[..., 0], T[..., 1])), (256, 256))
    zl = np.unravel_index(np.argmin(np.hypot(G[..., 0], G[..., 1])), G.shape[:2])
    best = None
    for sx in (16.0, -16.0):
        for sy in (16.0, -16.0):
            a0 = [sx, 0, zl[1] * step - sx * zero[1], 0, sy, zl[0] * step - sy * zero[0]]
            def resid(a):
                px = a[0] * c[m] + a[1] * r[m] + a[2]; py = a[3] * c[m] + a[4] * r[m] + a[5]
                s = sample_grid(G, px / step, py / step)
                return (s - T[m]).ravel() * 837
            sol = least_squares(resid, a0)
            rms = np.sqrt(np.mean(sol.fun ** 2) * 2)
            if best is None or rms < best[0]:
                best = (rms, sol.x)
    a = best[1]
    print(f"{name}: grid->pixel px = {a[0]:.3f}*col {a[1]:+.3f}*row {a[2]:+.1f}, py = {a[3]:.3f}*col {a[4]:+.3f}*row {a[5]:+.1f}; "
          f"measured map vs Meta: {best[0]:.2f} px rms")
    # invert the affine map: for every driver LUT point, which Meta grid point?
    M = np.array([[a[0], a[1]], [a[3], a[4]]]); Minv = np.linalg.inv(M)
    yy, xx = np.mgrid[0:gh, 0:gw].astype(float)
    px, py = xx * step - a[2], yy * step - a[5]
    gc = Minv[0, 0] * px + Minv[0, 1] * py
    gr = Minv[1, 0] * px + Minv[1, 1] * py
    green = sample_grid(T, gc, gr)
    out[eye][..., 2:4] = green
    # keep the measured colour fringe: red/blue relative to green
    out[eye][..., 0:2] = green + (lut[eye][..., 0:2] - lut[eye][..., 2:4])
    out[eye][..., 4:6] = green + (lut[eye][..., 4:6] - lut[eye][..., 2:4])
    d = (out[eye][..., 2:4] - lut[eye][..., 2:4]) * 837
    inside = np.hypot(G[..., 0], G[..., 1]) < 1.0
    print(f"  change vs measured map inside the main view: rms {np.sqrt(np.mean(np.sum(d[inside] ** 2, -1))):.2f} px, max {np.abs(d[inside]).max():.2f} px")

with open(lut_path, "w") as f:
    f.write(f"deoculus_lens_lut 1 {gw} {gh} {step}\n")
    for e in out:
        for row in e.reshape(-1, 6):
            f.write(" ".join(f"{v:.6f}" for v in row) + "\n")
print("wrote", lut_path, "(measured map kept as", backup + ")")
