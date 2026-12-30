# de-oculus: ask SteamVR (as an app sees it) for the headset's display setup and check it
# against the measured lens map. Run with SteamVR + the de-oculus driver running:
#   python scripts/18-display-check.py
# Writes display-check.txt to recordings\.
import math, os, sys
import openvr

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out_lines = []
def out(*a):
    s = " ".join(str(x) for x in a)
    print(s)
    out_lines.append(s)

vrs = openvr.init(openvr.VRApplication_Utility)
try:
    ext = openvr.VRExtendedDisplay()
except Exception:
    ext = None  # not available to utility apps; skip the viewport query
w, h = vrs.getRecommendedRenderTargetSize()
out("recommended render target per eye:", w, h)
names = {openvr.Eye_Left: "left", openvr.Eye_Right: "right"}
for eye in (openvr.Eye_Left, openvr.Eye_Right):
    l, r, t, b = vrs.getProjectionRaw(eye)
    out(f"{names[eye]}: projection raw L {l:.4f} R {r:.4f} T {t:.4f} B {b:.4f}")
    m = vrs.getEyeToHeadTransform(eye)
    out(f"{names[eye]}: eye-to-head rows", [[round(m.m[i][j], 4) for j in range(4)] for i in range(3)])
    try:
        if ext is None: raise RuntimeError('not available to this kind of app')
        x, y, vw, vh = ext.getEyeOutputViewport(eye)
        out(f"{names[eye]}: output viewport x {x} y {y} w {vw} h {vh}")
    except Exception as e:
        out("viewport query failed:", e)
    pm = vrs.getProjectionMatrix(eye, 0.1, 100.0)
    out(f"{names[eye]}: projection matrix", [[round(pm.m[i][j], 4) for j in range(4)] for i in range(4)])

# lens map
lut_path = os.path.join(here, "driver", "deoculus", "lens_lut.txt")
lines = open(lut_path).read().split("\n")
_, _, gw, gh, step = lines[0].split(); gw, gh, step = int(gw), int(gh), int(step)
vals = [[float(v) for v in ln.split()] for ln in lines[1:1 + 2 * gw * gh]]
def lut(e, px, py, k=2):
    fx, fy = px / step, py / step
    ix, iy = min(int(fx), gw - 2), min(int(fy), gh - 2)
    ax, ay = fx - ix, fy - iy
    g = lambda X, Y: vals[e * gw * gh + Y * gw + X][k]
    return (g(ix, iy) * (1 - ax) * (1 - ay) + g(ix + 1, iy) * ax * (1 - ay) + g(ix, iy + 1) * (1 - ax) * ay + g(ix + 1, iy + 1) * ax * ay)

out("")
out("ComputeDistortion (green) vs what the measured map says, at sample points of the eye viewport:")
worst = 0
for eye in (openvr.Eye_Left, openvr.Eye_Right):
    e = 0 if eye == openvr.Eye_Left else 1
    l, r, t, b = vrs.getProjectionRaw(eye)
    for v in (0.1, 0.3, 0.5, 0.7, 0.9):
        row = []
        for u in (0.1, 0.3, 0.5, 0.7, 0.9):
            d = vrs.computeDistortion(eye, u, v)
            if isinstance(d, tuple): d = d[-1]
            gu, gv = d.rfGreen[0], d.rfGreen[1]
            # driver mapping: rotation 90 -> eye image x = v * 1280, y = (1 - u) * 1440
            px, py = v * 1280, (1 - u) * 1440
            tx, ty = lut(e, px, py, 2), lut(e, px, py, 3)
            eu, ev = (tx - l) / (r - l), (ty - t) / (b - t)
            err = max(abs(gu - eu), abs(gv - ev))
            worst = max(worst, err)
            row.append(f"({gu:.3f},{gv:.3f})")
        out(f"  {names[eye]} v={v}: " + " ".join(row))
out(f"largest difference from the measured map: {worst:.5f} (texture units)")
openvr.shutdown()
open(os.path.join(here, "logs", "display-check.txt"), "w").write("\n".join(out_lines) + "\n")
print("\nsaved display-check.txt")
