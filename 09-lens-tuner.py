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
  Passthrough (F8)  - shows the front cameras on a panel in the headset (needs: py -m pip install openvr pillow).
                      "Lights only" (F9) shows the short-exposure controller frames: only lights and LEDs.

Earlier experiments (map flips, scan-out, gravity strength, display tilt, eye offset)
are no longer shown; they are held at their neutral values.
"""
import ctypes, json, math, mmap, os, struct, threading, time, tkinter as tk
from tkinter import ttk

# ---------------- passthrough: the front cameras on a panel in the headset ----------------
# The driver copies the front-left and front-right views into the shared memory
# "deoculus_passthrough" while this viewer keeps a heartbeat in it (see PublishPassthrough in
# driver_main.cpp). A 2D debug view: raw fisheye images, not depth-correct.
PT_NAME, PT_HDR, PT_W, PT_H = "deoculus_passthrough", 64, 640, 480
PT_SIZE = PT_HDR + 2 * PT_W * PT_H
PT_PITCH = math.radians(20)  # the front cameras look ~20 degrees down; place the panel the same way
PT_DIST, PT_WIDTH = 1.0, 1.6  # metres

class Passthrough:
    def __init__(self):
        self.thread = None
        self.stop_evt = threading.Event()
        self.lights = False  # True: controller-exposure frames (only lights and LEDs show)
        self.stereo = True   # True: each eye sees its own camera; False: both side by side
        self.msg = ""        # status for the tuner window (read by the Tk thread)

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def toggle(self):
        if self.running():
            self.stop_evt.set()
        else:
            self.stop_evt.clear()
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    def _run(self):
        try:
            import openvr
            from PIL import Image
        except ImportError:
            self.msg = "Passthrough needs:  py -m pip install openvr pillow"
            return
        rot90 = getattr(getattr(Image, "Transpose", Image), "ROTATE_90")  # counter-clockwise
        try:
            openvr.init(openvr.VRApplication_Overlay)
        except Exception as e:
            self.msg = "Passthrough: SteamVR not reachable (%s)" % e
            return
        shm = ov = handle = None
        try:
            shm = mmap.mmap(-1, PT_SIZE, tagname=PT_NAME)
            tick = ctypes.windll.kernel32.GetTickCount64
            tick.restype = ctypes.c_uint64
            ov = openvr.VROverlay()
            # Two panels in the same place, used in turn: a new image goes into the hidden one and is
            # shown a frame later, once SteamVR has it (uploading into the visible one flashes blank).
            handle = []
            for k in range(2):
                key = "deoculus.passthrough.%d" % k
                try:
                    handle.append(ov.createOverlay(key, "de-oculus passthrough %d" % k))
                except Exception:
                    handle.append(ov.findOverlay(key))
            c, s_ = math.cos(PT_PITCH), math.sin(PT_PITCH)
            m = openvr.HmdMatrix34_t()
            R = [[1, 0, 0], [0, c, s_], [0, -s_, c]]
            t = [0.0, -s_ * PT_DIST, -c * PT_DIST]
            for i in range(3):
                for j in range(3):
                    m.m[i][j] = R[i][j]
                m.m[i][3] = t[i]
            for hd in handle:
                ov.setOverlayTransformTrackedDeviceRelative(hd, openvr.k_unTrackedDeviceIndex_Hmd, m)
                ov.setOverlayWidthInMeters(hd, PT_WIDTH)
                ov.setOverlaySortOrder(hd, 100)
                ov.hideOverlay(hd)
            back, pending = 0, False  # back: the hidden panel; pending: it holds an image not yet shown
            self.msg = "Passthrough on - waiting for camera frames"
            last_seq, last_frame, stereo_set, shown = -1, time.time(), None, 0
            while not self.stop_evt.is_set():
                struct.pack_into("<Q", shm, 24, tick())
                struct.pack_into("<I", shm, 32, 1 if self.lights else 0)
                if stereo_set != self.stereo:
                    for hd in handle:
                        ov.setOverlayFlag(hd, openvr.VROverlayFlags_SideBySide_Parallel, self.stereo)
                    stereo_set = self.stereo
                s1 = struct.unpack_from("<I", shm, 8)[0]
                if s1 & 1 or s1 == last_seq:
                    if time.time() - last_frame > 2:
                        self.msg = "Passthrough: no camera frames - is SteamVR running with camera tracking on?"
                    time.sleep(0.005)
                    continue
                data = shm[PT_HDR:PT_SIZE]
                if struct.unpack_from("<I", shm, 8)[0] != s1:
                    continue  # the driver wrote over it while we copied
                last_seq, last_frame = s1, time.time()
                n = PT_W * PT_H
                # the front cameras are mounted on their side: image right = up, image down = right
                left = Image.frombuffer("L", (PT_W, PT_H), data[:n], "raw", "L", 0, 1).transpose(rot90)
                right = Image.frombuffer("L", (PT_W, PT_H), data[n:], "raw", "L", 0, 1).transpose(rot90)
                both = Image.new("L", (2 * PT_H, PT_W))
                both.paste(left, (0, 0))
                both.paste(right, (PT_H, 0))
                raw = both.convert("RGBA").tobytes()
                buf = (ctypes.c_char * len(raw)).from_buffer_copy(raw)
                if pending:  # the image uploaded last time is ready: show it, hide the other
                    ov.showOverlay(handle[back])
                    ov.hideOverlay(handle[1 - back])
                    back = 1 - back
                ov.setOverlayRaw(handle[back], buf, 2 * PT_H, PT_W, 4)
                pending = True
                shown += 1
                if shown % 30 == 1:
                    ft, ex, gn = struct.unpack_from("<III", shm, 36)
                    self.msg = "Passthrough on - %s (exposure %d, gain %d)" % (
                        "lights only" if self.lights else "camera view", ex, gn)
        except Exception as e:
            self.msg = "Passthrough stopped: %s" % e
        finally:
            try:
                if ov is not None and handle:
                    for hd in handle:
                        ov.destroyOverlay(hd)
            except Exception:
                pass
            try:
                openvr.shutdown()
            except Exception:
                pass
            if shm is not None:
                shm.close()
            if self.msg.startswith("Passthrough on"):
                self.msg = "Passthrough off"

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "driver", "deoculus", "tuning.json")
DEFAULTS = {"ipd_mm": 63.5, "map_scale": 1.0, "map_k1": 0.0, "map_k2": 0.0, "map_shift_y": 0.0, "map_shift_nasal": 0.0, "map_center": 0.0, "prediction_scale": 1.0, "gyro_gain": 1.016, "slam_position": 1,
            "neck_forward_m": 0.0, "neck_up_m": 0.0, "controller_filter": 1, "controller_smoothing": 1.0, "auto_exposure": 1, "slam_mid_exposure": 1, "controller_dots": 1}
SLIDERS = [  # key, label, min, max, resolution
    ("ipd_mm", "IPD - distance between your pupils (mm), Meta default 63.5", 56.0, 72.0, 0.5),
    ("map_scale", "Lens map: overall size (1 = Meta)", 0.90, 1.10, 0.002),
    ("map_k1", "Lens map: k1 (r^2 term; - shrinks the centre bulge)", -0.20, 0.20, 0.002),
    ("map_k2", "Lens map: k2 (r^4 term; + pins the outer edges back)", -0.20, 0.20, 0.002),
    ("map_center", "Lens map: centre size (0 = Meta; + shrinks the middle)", -0.10, 0.10, 0.002),
    ("map_shift_y", "Lens map: centre shift up(+)/down(-) (px)", -40, 40, 1),
    ("map_shift_nasal", "Lens map: centre shift toward nose(+)/temples(-) (px)", -40, 40, 1),
    ("prediction_scale", "Motion prediction (1 = normal, 0 = off)", 0.0, 1.5, 0.05),
    ("gyro_gain", "Rotation speed (gyro scale; 1.016 measured against Meta)", 0.95, 1.05, 0.001),
    ("slam_position", "Camera position tracking (1 = on, 0 = off: rotation only)", 0, 1, 1),
    ("neck_forward_m", "Neck model, camera tracking off: eyes in front of pivot (m)", 0.0, 0.20, 0.005),
    ("neck_up_m", "Neck model, camera tracking off: eyes above pivot (m)", 0.0, 0.20, 0.005),
    ("controller_filter", "Controller tracking (1 = Kalman filter, 0 = previous method)", 0, 1, 1),
    ("slam_mid_exposure", "Head-tracking frame time (1 = middle of exposure, 0 = start)", 0, 1, 1),
    ("auto_exposure", "Head-tracking camera auto-exposure (1 = on, 0 = fixed)", 0, 1, 1),
    ("controller_dots", "Controller frames with only 2-4 LEDs visible (1 = used, 0 = ignored)", 0, 1, 1),
    ("controller_smoothing", "Controller jitter smoothing (1 = default; higher = smoother, lower = crisper)", 0.3, 4.0, 0.1),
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
        self.pt = Passthrough()
        self.pt_btn = ttk.Button(btns, text="Passthrough on (F8)", command=self.toggle_pt)
        self.pt_btn.pack(side="left", padx=(16, 0))
        self.pt_lights = tk.BooleanVar(value=False)
        ttk.Checkbutton(btns, text="Lights only (F9)", variable=self.pt_lights,
                        command=self.pt_options).pack(side="left", padx=(8, 0))
        self.pt_stereo = tk.BooleanVar(value=True)
        ttk.Checkbutton(btns, text="3D (each eye its own camera)", variable=self.pt_stereo,
                        command=self.pt_options).pack(side="left", padx=(8, 0))
        root.bind("<F8>", lambda _e: self.toggle_pt())
        root.bind("<F9>", lambda _e: (self.pt_lights.set(not self.pt_lights.get()), self.pt_options()))
        self.pt_msg = ""
        self.poll_pt()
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

    def toggle_pt(self):
        self.pt_options()
        self.pt.toggle()

    def pt_options(self):
        self.pt.lights = self.pt_lights.get()
        self.pt.stereo = self.pt_stereo.get()

    def poll_pt(self):  # passthrough status, shown from the Tk thread
        self.pt_btn.config(text="Passthrough off (F8)" if self.pt.running() else "Passthrough on (F8)")
        if self.pt.msg and self.pt.msg != self.pt_msg:
            self.pt_msg = self.pt.msg
            self.status.config(text=self.pt.msg)
        self.root.after(300, self.poll_pt)

    def reset(self):
        for k, v in self.vars.items():
            v.set(DEFAULTS[k])
        self.save()

if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
