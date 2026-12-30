# de-oculus: build the driver's lens map from the distortion cache that Meta's runtime keeps
# for this headset (%LOCALAPPDATA%\Oculus\Distortion\oculus_vr_oculus_rift_s_<serial>.dime,
# a zip of per-eye 256x256 float4 grids of view-direction tangents, 11 variants each).
# Only the headset's own geometry is used; nothing of Meta's code. Needs numpy + scipy.
#   python scripts/25-lut-from-meta-cache.py [path\to\file.dime] [variant]
# Keeps the per-colour (chromatic) offsets from the existing measured map, replaces the
# green geometry with Meta's, writes driver\deoculus\lens_lut.txt (old one kept as
# lens_lut_mirror.txt the first time).
import glob, json, os, shutil, sys, zipfile
import numpy as np
from scipy.optimize import least_squares

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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

if not os.path.exists(backup) and os.path.exists(lut_path):
    shutil.copy(lut_path, backup)
if os.path.exists(backup):
    lines = open(backup).read().split("\n")  # always start from the measured (mirror) map
    _, _, gw, gh, step = lines[0].split(); gw, gh, step = int(gw), int(gh), int(step)
    lut = np.array([[float(v) for v in l.split()] for l in lines[1:1 + 2 * gw * gh]]).reshape(2, gh, gw, 6)
else:
    # no measured map on this PC: line Meta's grid up with the driver's general Rift S lens model
    gw, gh, step = 81, 91, 16
    P0 = json.load(open(os.path.join(here, "driver", "deoculus", "tuning.default.json")))
    gy, gx = np.mgrid[0:gh, 0:gw] * float(step)
    lut = np.zeros((2, gh, gw, 6))
    for eye, side in ((0, "left"), (1, "right")):
        dx, dy = gx - P0[side + "_cx"], gy - P0[side + "_cy"]
        r2 = (dx * dx + dy * dy) / P0["norm_radius_px"] ** 2
        K = (1 + P0["k1"] * r2 + P0["k2"] * r2 ** 2 + P0["k3"] * r2 ** 3) / P0["focal_px"]
        for ch, ab in enumerate((P0["ab_red"], 1.0, P0["ab_blue"])):
            lut[eye][..., 2 * ch] = dx * K * ab
            lut[eye][..., 2 * ch + 1] = dy * K * ab

def sample_grid(g, fx, fy):
    """bilinear sample of a (H, W, k) array at fractional (x, y)"""
    H, W = g.shape[:2]
    fx = np.clip(fx, 0, W - 1.001); fy = np.clip(fy, 0, H - 1.001)
    ix, iy = fx.astype(int), fy.astype(int); ax, ay = (fx - ix)[..., None], (fy - iy)[..., None]
    return g[iy, ix] * (1 - ax) * (1 - ay) + g[iy, ix + 1] * ax * (1 - ay) + g[iy + 1, ix] * (1 - ax) * ay + g[iy + 1, ix + 1] * ax * ay

def sample_ext(g, fx, fy):
    """like sample_grid, but continues the edge cells instead of repeating the last value"""
    H, W = g.shape[:2]
    ix = np.clip(np.floor(fx).astype(int), 0, W - 2); iy = np.clip(np.floor(fy).astype(int), 0, H - 2)
    ax, ay = (fx - ix)[..., None], (fy - iy)[..., None]
    return g[iy, ix] * (1 - ax) * (1 - ay) + g[iy, ix + 1] * ax * (1 - ay) + g[iy + 1, ix] * (1 - ax) * ay + g[iy + 1, ix + 1] * ax * ay

r, c = np.mgrid[0:256, 0:256].astype(float)
out = np.zeros_like(lut)
for eye, name in ((0, "left"), (1, "right")):
    # Layout of Meta's grid: ROWS run along the eye image's x (row 0 = right edge, ~80 rows for 1280 px),
    # COLUMNS along its y (column 0 = bottom edge, ~90 columns for 1440 px). Channel 0 is the x tangent,
    # channel 1 the y tangent (y up; ours is y down).
    # An earlier version had rows and columns swapped. The lens is round, so the fit below couldn't tell,
    # but the shorter side then ran out before the bottom of the image and the last value was repeated
    # there (stretched strip at the bottom of the right eye).
    P = np.frombuffer(z.read(f"{name}_pin.{variant}"), np.float32).reshape(256, 256, 4)[..., :2].astype(np.float64)
    T = np.stack([P[..., 0], -P[..., 1]], -1)
    m = np.hypot(T[..., 0], T[..., 1]) < 1.0
    G = lut[eye][..., 2:4]
    zero = np.unravel_index(np.argmin(np.hypot(T[..., 0], T[..., 1])), (256, 256))
    zl = np.unravel_index(np.argmin(np.hypot(G[..., 0], G[..., 1])), G.shape[:2])
    # px = a0*row + a1, py = a2*col + a3 fitted against the measured map
    def resid(a):
        s = sample_grid(G, (a[0] * r[m] + a[1]) / step, (a[2] * c[m] + a[3]) / step)
        return (s - T[m]).ravel() * 837
    sol = least_squares(resid, [-16.0, zl[1] * step + 16.0 * zero[0], -16.0, zl[0] * step + 16.0 * zero[1]])
    a = sol.x
    print(f"{name}: px = {a[0]:.3f}*row {a[1]:+.1f}, py = {a[2]:.3f}*col {a[3]:+.1f}; "
          f"measured map vs Meta: {np.sqrt(np.mean(sol.fun ** 2) * 2):.2f} px rms")
    # which Meta grid point does every driver map point need?
    yy, xx = np.mgrid[0:gh, 0:gw].astype(float)
    gr, gc = (xx * step - a[1]) / a[0], (yy * step - a[3]) / a[2]
    if min(gr.min(), gc.min()) < -1:
        sys.exit(f"{name}: the map would need data outside Meta's grid - not writing anything")
    green = sample_ext(T, gc, gr)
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
print("wrote", lut_path)
