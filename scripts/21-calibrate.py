"""
de-oculus hand calibration of the lens correction, using your own eyes.
Run with SteamVR + the de-oculus driver running (close 09-lens-tuner.py first):
    py scripts/21-calibrate.py

One long line at a time is shown, fixed to the headset. Close your RIGHT eye and look at
the line's middle. If it looks bent, bend it the other way with the buttons (or arrow
keys) until it looks perfectly straight, then go to the next line. After all 10 lines,
press "Fit & apply": the driver gets a correction that removes the bending you measured
(the right eye uses the mirror image). Then "Check grid" shows a full grid to verify.
Repeat a round if lines still bend - each round adds to the previous correction.
"""
import json, math, os, time, tkinter as tk
from tkinter import ttk
import numpy as np
import openvr
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TUNING = os.path.join(HERE, "driver", "deoculus", "tuning.json")
RESULTS = os.path.join(HERE, "diagnostics", "calibration-lines.json")
IMG = os.path.join(HERE, "diagnostics", "calib-line.png")
os.makedirs(os.path.dirname(IMG), exist_ok=True)

DIST = 2.0                     # quad distance (m)
HALF = 1.0                     # quad covers tangents -1..+1 (+-45 deg)
N = 2048                       # texture size
A = math.tan(math.radians(30)) # lines run from -30 to +30 deg
POS = [math.tan(math.radians(d)) for d in (-20, -10, 0, 10, 20)]
LINES = [("h", p) for p in POS] + [("v", p) for p in POS]   # horizontal at elevation, vertical at azimuth
STEP = 0.0005                  # bend step (tangent units, ~0.03 deg)
KEYS = ["corr_b0", "corr_b1", "corr_b2", "corr_c0", "corr_c1", "corr_c2"]

def px(t):  # tangent -> texture pixel
    return (t / HALF + 1) / 2 * (N - 1)

def draw(kind, pos, bend, grid=False):
    im = Image.new("RGBA", (N, N), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    if grid:
        for i in range(-8, 9):
            t = i / 8 * HALF * 0.8
            d.line([(px(t), px(-0.8)), (px(t), px(0.8))], fill=(255, 255, 255, 255), width=3)
            d.line([(px(-0.8), px(t)), (px(0.8), px(t))], fill=(255, 255, 255, 255), width=3)
    else:
        pts = []
        for i in range(201):
            u = -A + 2 * A * i / 200
            off = bend * (1 - (u / A) ** 2)      # bend = how far the middle is moved
            if kind == "h":   # + bend = middle moved UP (image y points down)
                pts.append((px(u), px(pos - off)))
            else:             # + bend = middle moved RIGHT
                pts.append((px(pos + off), px(u)))
        d.line(pts, fill=(255, 255, 255, 255), width=4)
        # small reference ticks at the ends
        for u in (-A, A):
            if kind == "h":
                d.line([(px(u), px(pos) - 25), (px(u), px(pos) + 25)], fill=(255, 80, 80, 255), width=3)
            else:
                d.line([(px(pos) - 25, px(u)), (px(pos) + 25, px(u))], fill=(255, 80, 80, 255), width=3)
    im.save(IMG)

def read_tuning():
    try:
        return json.load(open(TUNING, encoding="utf-8"))
    except Exception:
        return {}

def write_tuning(d):
    tmp = TUNING + ".tmp"
    json.dump(d, open(tmp, "w", encoding="utf-8"), indent=2)
    os.replace(tmp, TUNING)

class App:
    def __init__(self, root):
        self.root = root
        root.title("de-oculus lens calibration")
        self.vrs = openvr.init(openvr.VRApplication_Overlay)
        self.ov = openvr.VROverlay()
        self.h = self.ov.createOverlay("deoculus.calib", "lens calibration")
        self.ov.setOverlayWidthInMeters(self.h, 2 * HALF * DIST)
        m = openvr.HmdMatrix34_t()
        for i in range(3):
            m.m[i][i] = 1.0
        m.m[2][3] = -DIST
        self.ov.setOverlayTransformTrackedDeviceRelative(self.h, openvr.k_unTrackedDeviceIndex_Hmd, m)
        self.bends = [0.0] * len(LINES)
        self.i = 0
        self.grid = False
        f = ttk.Frame(root, padding=12); f.pack()
        self.title = ttk.Label(f, font=("Segoe UI", 12, "bold")); self.title.grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(f, text="Close your RIGHT eye. Look at the middle of the line.").grid(row=1, column=0, columnspan=4, sticky="w")
        self.hint = ttk.Label(f); self.hint.grid(row=2, column=0, columnspan=4, sticky="w", pady=(0, 8))
        ttk.Button(f, text="<< bend", command=lambda: self.bump(-4)).grid(row=3, column=0)
        ttk.Button(f, text="< bend", command=lambda: self.bump(-1)).grid(row=3, column=1)
        ttk.Button(f, text="bend >", command=lambda: self.bump(1)).grid(row=3, column=2)
        ttk.Button(f, text="bend >>", command=lambda: self.bump(4)).grid(row=3, column=3)
        self.val = ttk.Label(f); self.val.grid(row=4, column=0, columnspan=4, pady=6)
        ttk.Button(f, text="Back", command=lambda: self.go(-1)).grid(row=5, column=0)
        ttk.Button(f, text="Next line", command=lambda: self.go(1)).grid(row=5, column=1)
        ttk.Button(f, text="Fit & apply", command=self.fit).grid(row=5, column=2)
        ttk.Button(f, text="Check grid", command=self.toggle_grid).grid(row=5, column=3)
        ttk.Button(f, text="Reset correction to zero", command=self.reset).grid(row=6, column=0, columnspan=2, pady=(10, 0), sticky="w")
        self.status = ttk.Label(f, wraplength=480); self.status.grid(row=7, column=0, columnspan=4, sticky="w", pady=(8, 0))
        root.bind("<Left>", lambda e: self.bump(-1)); root.bind("<Right>", lambda e: self.bump(1))
        root.bind("<Up>", lambda e: self.bump(1)); root.bind("<Down>", lambda e: self.bump(-1))
        root.bind("<Return>", lambda e: self.go(1))
        self.show()

    def show(self):
        kind, pos = LINES[self.i]
        draw(kind, pos, self.bends[self.i], self.grid)
        self.ov.setOverlayFromFile(self.h, IMG)
        self.ov.showOverlay(self.h)
        ang = math.degrees(math.atan(pos))
        if self.grid:
            self.title.config(text="Check grid - every line should look straight (both eyes)")
            self.hint.config(text="")
        elif kind == "h":
            where = "level" if abs(ang) < 1 else (f"{abs(ang):.0f} deg {'up' if ang < 0 else 'down'}")
            self.title.config(text=f"Line {self.i + 1}/10: horizontal line, {where}")
            self.hint.config(text="'bend >' / Up arrow moves the middle UP, '< bend' / Down moves it DOWN")
        else:
            where = "centre" if abs(ang) < 1 else (f"{abs(ang):.0f} deg {'left' if ang < 0 else 'right'}")
            self.title.config(text=f"Line {self.i + 1}/10: vertical line, {where}")
            self.hint.config(text="'bend >' / Right arrow moves the middle RIGHT, '< bend' / Left moves it LEFT")
        self.val.config(text=f"bend: {math.degrees(self.bends[self.i]):+.2f} deg at the middle")

    def bump(self, n):
        if self.grid: return
        self.bends[self.i] += n * STEP
        self.show()

    def go(self, d):
        self.grid = False
        self.i = (self.i + d) % len(LINES)
        self.show()

    def toggle_grid(self):
        self.grid = not self.grid
        self.show()

    def fit(self):
        # The display bends lines by the opposite of the bend that made a line look straight.
        # Horizontal (+bend = middle up = -y): error dy = bend*(1 - x^2/A^2) -> x^2 term b = -bend/A^2
        # Vertical (+bend = middle right = +x): error dx = -bend*(1 - y^2/A^2) -> y^2 term c = +bend/A^2
        # The driver adds exactly this error to the map, which cancels it.
        hs = [(p, -self.bends[k] / A ** 2) for k, (kind, p) in enumerate(LINES) if kind == "h"]
        vs = [(p, self.bends[k] / A ** 2) for k, (kind, p) in enumerate(LINES) if kind == "v"]
        def quad(points):
            x = np.array([p for p, _ in points]); y = np.array([v for _, v in points])
            B = np.stack([np.ones_like(x), x, x * x], 1)
            return np.linalg.lstsq(B, y, rcond=None)[0]
        b = quad(hs); c = quad(vs)
        t = read_tuning()
        for k, v in zip(KEYS, list(b) + list(c)):
            t[k] = float(t.get(k, 0.0)) + float(v)
        write_tuning(t)
        json.dump({"lines": [{"kind": k, "pos_tan": p, "bend_tan": bb} for (k, p), bb in zip(LINES, self.bends)],
                   "added": dict(zip(KEYS, map(float, list(b) + list(c)))),
                   "total": {k: t[k] for k in KEYS}, "time": time.ctime()},
                  open(RESULTS, "w"), indent=2)
        self.bends = [0.0] * len(LINES)
        self.status.config(text="Applied. Lines reset to straight - they should now LOOK straight. "
                                "Use 'Check grid', or go through the lines again to refine (each round adds on).")
        self.show()

    def reset(self):
        t = read_tuning()
        for k in KEYS:
            t[k] = 0.0
        write_tuning(t)
        self.status.config(text="Correction reset to zero (Meta's map only).")

if __name__ == "__main__":
    root = tk.Tk()
    app = App(root)
    try:
        root.mainloop()
    finally:
        openvr.shutdown()
