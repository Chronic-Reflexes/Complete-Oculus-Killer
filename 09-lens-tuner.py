"""
de-oculus tuner. Run while SteamVR is running with the de-oculus driver:
    py 09-lens-tuner.py
Changes apply within ~0.3 s and are saved as you go (driver\\deoculus\\tuning.json).

  IPD               - distance between your eyes; Meta's default is 63.5 mm.
  Overall size      - world turns slower/faster than your head (1 = Meta's measured map).
  Edge size         - straight lines bowing toward the edges of view (0 = Meta).
  Motion prediction - 1 = normal.
  Camera tracking   - 1 = position from the headset cameras, 0 = rotation only.
  Neck sliders      - only used when camera tracking is off.

Earlier experiments (map flips, scan-out, gravity strength, display tilt, eye offset)
are no longer shown; they are held at their neutral values.
"""
import json, os, tkinter as tk
from tkinter import ttk

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "driver", "deoculus", "tuning.json")
DEFAULTS = {"ipd_mm": 63.5, "map_scale": 1.0, "map_k1": 0.0, "map_k2": 0.0, "map_shift_y": 0.0, "map_shift_nasal": 0.0, "map_center": 0.0, "prediction_scale": 1.0, "gyro_gain": 1.016, "slam_position": 1,
            "neck_forward_m": 0.0, "neck_up_m": 0.0}
SLIDERS = [  # key, label, min, max, resolution
    ("ipd_mm", "IPD - distance between your pupils (mm), Meta default 63.5", 56.0, 72.0, 0.5),
    ("map_scale", "Lens map: overall size (1 = Meta)", 0.90, 1.10, 0.002),
    ("map_k1", "Lens map: k1 (r^2 term; - shrinks the centre bulge)", -0.20, 0.20, 0.002),
    ("map_k2", "Lens map: k2 (r^4 term; + pins the outer edges back)", -0.20, 0.20, 0.002),
    ("map_center", "Lens map: centre size (0 = Meta; + shrinks the middle)", -0.10, 0.10, 0.002),
    ("map_shift_y", "Lens map: centre shift up(+)/down(-) (px)", -40, 40, 1),
    ("map_shift_nasal", "Lens map: centre shift toward nose(+)/temples(-) (px)", -40, 40, 1),
    ("prediction_scale", "Motion prediction (1 = normal, 0 = off)", 0.0, 1.5, 0.05),
    ("gyro_gain", "Rotation speed (gyro scale, 1 = factory)", 0.95, 1.05, 0.001),
    ("slam_position", "Camera position tracking (1 = on, 0 = off: rotation only)", 0, 1, 1),
    ("neck_forward_m", "Neck model, camera tracking off: eyes in front of pivot (m)", 0.0, 0.20, 0.005),
    ("neck_up_m", "Neck model, camera tracking off: eyes above pivot (m)", 0.0, 0.20, 0.005),
]
# retired experiments: always written at their neutral values
FIXED = {"map_flip_x": 0, "map_flip_y": 0, "map_swap_eyes": 0, "scanout_ms": 0, "scanout_test_dps": 60,
         "gravity_gain": 1.0, "display_pitch_deg": 0.0, "display_yaw_deg": 0.0, "display_roll_deg": 0.0,
         "eye_forward_m": 0.0}

def load():
    try:
        with open(PATH, encoding="utf-8") as f:
            d = json.load(f)
        return {**DEFAULTS, **d}
    except Exception:
        return dict(DEFAULTS)

class App:
    def __init__(self, root):
        self.root = root
        root.title("de-oculus tuner")
        self.vals = load()
        self.vals.update(FIXED)  # retired experiments back to neutral
        self.vars = {}
        self.pending = None
        frm = ttk.Frame(root, padding=10)
        frm.pack(fill="both", expand=True)
        for row, (key, label, lo, hi, res) in enumerate(SLIDERS):
            ttk.Label(frm, text=label).grid(row=row, column=0, sticky="w", padx=(0, 8))
            if key.startswith("__"):
                continue
            var = tk.DoubleVar(value=self.vals[key])
            s = tk.Scale(frm, from_=lo, to=hi, resolution=res, orient="horizontal", length=420,
                         variable=var, command=lambda _v, k=key: self.changed(k))
            s.grid(row=row, column=1, sticky="we")
            self.vars[key] = var
        btns = ttk.Frame(frm)
        btns.grid(row=len(SLIDERS), column=0, columnspan=2, pady=(10, 0), sticky="w")
        ttk.Button(btns, text="Reset to defaults", command=self.reset).pack(side="left")
        self.status = ttk.Label(frm, text=f"Writing {PATH}")
        self.status.grid(row=len(SLIDERS) + 1, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.save()  # writes the retired experiments back to neutral straight away

    def changed(self, _key):
        if self.pending:
            self.root.after_cancel(self.pending)
        self.pending = self.root.after(150, self.save)

    def save(self):
        self.pending = None
        try:  # re-read the file so values written by other tools (e.g. 21-calibrate.py) are kept
            with open(PATH, encoding="utf-8") as f:
                self.vals.update({k: v for k, v in json.load(f).items() if k not in DEFAULTS})
        except Exception:
            pass
        out = {k: v for k, v in self.vals.items() if k not in DEFAULTS}
        out.update(FIXED)
        out.update({k: round(v.get(), 5) for k, v in self.vars.items()})
        tmp = PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)
        os.replace(tmp, PATH)
        self.status.config(text="Saved: IPD %.1f  size %.3f  edge %.3f" % (out["ipd_mm"], out["map_scale"], out["map_k1"]))

    def reset(self):
        for k, v in self.vars.items():
            v.set(DEFAULTS[k])
        self.save()

if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
