# Builds driver/deoculus/lens_lut.txt from the ovr_measure captures (measure/out).
# Per eye and colour channel, the measured panel-pixel -> view-tangent map is fitted with a
# degree-8 2D polynomial (smooths capture quantisation, fills areas outside the lens view),
# then sampled on a 16 px grid. Format: header line, then for eye 0 (left) and 1 (right),
# rows top->bottom, cols left->right: "Rx Ry Gx Gy Bx By" (tangents, x right, y down).
import numpy as np, json, sys, os
src = sys.argv[1]; dst = sys.argv[2]
H, W = 1440, 2560
L = lambda n: np.fromfile(os.path.join(src, n + '.f32'), dtype=np.float32).reshape(H, W, 4)[..., :3].astype(np.float64)
f1, f2, f3 = L('flat025'), L('flat050'), L('flat075')
gu, gv = L('grad_u'), L('grad_v')
info = json.load(open(os.path.join(src, 'info.json')))
with np.errstate(divide='ignore', invalid='ignore'):
    valid = (f3 > 0.05).all(-1) & (f3 > f2).all(-1) & (f2 > f1).all(-1)
    def inv(m):
        lo = .25 + .25 * (m - f1) / (f2 - f1)
        hi = .5 + .25 * (m - f2) / (f3 - f2)
        return (np.where(m < f2, lo, hi) - .25) / .5
    U, V = inv(gu), inv(gv)
from numpy.lib.stride_tricks import sliding_window_view
def basis(x, y, deg=8):
    return np.stack([(x ** i) * (y ** j) for i in range(deg + 1) for j in range(deg + 1 - i)], -1)
STEP = 16
gx = np.arange(0, 1280 + 1, STEP); gy = np.arange(0, 1440 + 1, STEP)
GX, GY = np.meshgrid(gx, gy)
Bg = basis((GX.ravel() - 640) / 640., (GY.ravel() - 720) / 720.)
out = []
for eye, x0, name in ((0, 0, 'left'), (1, 1280, 'right')):
    ft = info[name]['fov_tan']; lt, rt, up, dn = ft['left'], ft['right'], ft['up'], ft['down']
    m = sliding_window_view(np.pad(valid[:, x0:x0 + 1280], 3), (7, 7)).all((-1, -2))
    ys, xs = np.nonzero(m)
    sel = np.random.default_rng(1).choice(len(xs), min(120000, len(xs)), replace=False)
    xs, ys = xs[sel], ys[sel]
    B = basis((xs - 640) / 640., (ys - 720) / 720.)
    cols = []
    for c in range(3):
        tx = -lt + U[ys, xs + x0, c] * (lt + rt)
        ty = -up + V[ys, xs + x0, c] * (up + dn)
        for t in (tx, ty):
            coef, *_ = np.linalg.lstsq(B, t, rcond=None)
            cols.append(np.clip(Bg @ coef, -4, 4))
    out.append(np.stack(cols, -1))  # (gh*gw, 6)
with open(dst, 'w') as f:
    f.write(f"deoculus_lens_lut 1 {len(gx)} {len(gy)} {STEP}\n")
    for e in out:
        for row in e:
            f.write(" ".join(f"{v:.6f}" for v in row) + "\n")
print("wrote", dst, len(gx), "x", len(gy), "per eye")
