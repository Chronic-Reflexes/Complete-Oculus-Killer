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
  Overlap panel (F10) - which cameras see each controller (LED counts); green where two camera
                      groups see it: the spots used to calibrate the cameras against each other.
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

# One SteamVR connection shared by the in-headset panels (opened by the first, closed by the last)
_vr_lock = threading.Lock()
_vr_refs = 0

def vr_acquire():
    global _vr_refs
    import openvr
    with _vr_lock:
        if _vr_refs == 0:
            openvr.init(openvr.VRApplication_Overlay)
        _vr_refs += 1

def vr_release():
    global _vr_refs
    import openvr
    with _vr_lock:
        _vr_refs -= 1
        if _vr_refs == 0:
            try:
                openvr.shutdown()
            except Exception:
                pass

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
            vr_acquire()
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
            vr_release()
            if shm is not None:
                shm.close()
            if self.msg.startswith("Passthrough on"):
                self.msg = "Passthrough off"

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "driver", "deoculus", "tuning.json")
DEFAULTS = {"ipd_mm": 63.5, "map_scale": 1.0, "map_k1": 0.0, "map_k2": 0.0, "map_shift_y": 0.0, "map_shift_nasal": 0.0, "map_center": 0.0, "prediction_scale": 1.0, "gyro_gain": 1.0, "slam_position": 1,
            "neck_forward_m": 0.0, "neck_up_m": 0.0, "controller_filter": 1, "controller_smoothing": 1.0, "auto_exposure": 1, "slam_mid_exposure": 0, "controller_dots": 1, "light_correction": 0, "eye_forward_m": 0.0, "max_motion_blur_px": 0, "pose_extra_ms": 0, "angular_accel": 1, "slam_orientation": 1, "head_filter": 1, "head_filter_accel_noise": 0.1, "head_filter_camera_noise_mm": 3.0, "camera_time_offset_ms": 0}
# Sliders by page: (page, [(key, label, min, max, resolution), ...])
PAGES = [
    ("Head rotation", [
        ("gyro_gain", "Rotation speed (gyro scale; 1.000 measured against a Vive tracker)", 0.95, 1.05, 0.001),
        ("prediction_scale", "Motion prediction (1 = normal, 0 = off)", 0.0, 1.5, 0.05),
        ("pose_extra_ms", "Extra age to predict over (ms; raise if the view trails your head)", 0, 20, 0.5),
        ("slam_orientation", "Camera tracking corrects head rotation (1 = on, 0 = off, for A/B tests)", 0, 1, 1),
        ("angular_accel", "Send angular acceleration to SteamVR's prediction (1 = on, 0 = off)", 0, 1, 1),
    ]),
    ("Head position", [
        ("slam_position", "Camera position tracking (1 = on, 0 = off: rotation only)", 0, 1, 1),
        ("head_filter", "Position filter (1 = Kalman filter, 0 = old bridge + glide, for A/B tests)", 0, 1, 1),
        ("head_filter_accel_noise", "Filter: doubt the accelerometer (higher = follows the cameras more)", 0.02, 1.0, 0.01),
        ("head_filter_camera_noise_mm", "Filter: doubt camera positions, mm (higher = smoother, leans on the IMU)", 1.0, 20.0, 0.5),
        ("eye_forward_m", "Eyes in front of headset origin (m) - camera tracking on (- = further back)", -0.08, 0.08, 0.005),
        ("light_correction", "Drift correction from room lights (0 = off - default, it made the position bounce; 1 = on)", 0, 1, 1),
        ("neck_forward_m", "Neck model, camera tracking off: eyes in front of pivot (m)", 0.0, 0.20, 0.005),
        ("neck_up_m", "Neck model, camera tracking off: eyes above pivot (m)", 0.0, 0.20, 0.005),
    ]),
    ("Head cameras", [
        ("slam_mid_exposure", "Frame time (0 = timestamp as is - correct; 1 = old: + half the exposure)", 0, 1, 1),
        ("camera_time_offset_ms", "Camera time offset vs the motion sensor (ms; click the slider, then arrow keys = 0.01 ms steps)", -15, 5, 0.01),
        ("auto_exposure", "Auto-exposure (1 = on, 0 = fixed)", 0, 1, 1),
        ("max_motion_blur_px", "Shorter exposure while turning - max smear in px (0 = off)", 0.0, 10.0, 0.5),
    ]),
    ("Controllers", [
        ("controller_filter", "Controller tracking (1 = Kalman filter, 0 = previous method)", 0, 1, 1),
        ("controller_dots", "Frames with only 2-4 LEDs visible (1 = used, 0 = ignored)", 0, 1, 1),
        ("controller_smoothing", "Jitter smoothing (1 = default; higher = smoother, lower = crisper)", 0.3, 4.0, 0.1),
    ]),
    ("Display & lens", [
        ("ipd_mm", "IPD - distance between your pupils (mm), Meta default 63.5", 56.0, 72.0, 0.5),
        ("map_scale", "Lens map: overall size (1 = Meta)", 0.90, 1.10, 0.002),
        ("map_k1", "Lens map: k1 (r^2 term; - shrinks the centre bulge)", -0.20, 0.20, 0.002),
        ("map_k2", "Lens map: k2 (r^4 term; + pins the outer edges back)", -0.20, 0.20, 0.002),
        ("map_center", "Lens map: centre size (0 = Meta; + shrinks the middle)", -0.10, 0.10, 0.002),
        ("map_shift_y", "Lens map: centre shift up(+)/down(-) (px)", -40, 40, 1),
        ("map_shift_nasal", "Lens map: centre shift toward nose(+)/temples(-) (px)", -40, 40, 1),
    ]),
]
SLIDERS = [sl for _page, items in PAGES for sl in items]
FIXED = {"map_flip_x": 0, "map_flip_y": 0, "map_swap_eyes": 0, "scanout_ms": 0, "scanout_test_dps": 60,
         "gravity_gain": 1.0, "display_pitch_deg": 0.0, "display_yaw_deg": 0.0, "display_roll_deg": 0.0}

# ---------------- camera-overlap panel (for camera calibration) ----------------
# Shows, per controller, how many of its LEDs each camera sees (from the driver's shared memory
# "deoculus_status"), and turns green when two camera groups each see 5 or more: the spots where
# cameras can be compared with each other.
ST_NAME, ST_SIZE = "deoculus_status", 256
CAM_NAMES = ["front-L", "front-R", "side-L", "side-R", "top"]

def overlap_groups(v):
    # groups: front pair (best of the two), side-left, side-right, top
    g = {"front": max(v[0], v[1]), "side-L": v[2], "side-R": v[3], "top": v[4]}
    return [k for k, n in g.items() if n >= 5]

class StatusPanel:
    def __init__(self):
        self.thread = None
        self.stop_evt = threading.Event()
        self.msg = ""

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
            from PIL import Image, ImageDraw, ImageFont
        except ImportError:
            self.msg = "Overlap panel needs:  py -m pip install openvr pillow"
            return
        try:
            vr_acquire()
        except Exception as e:
            self.msg = "Overlap panel: SteamVR not reachable (%s)" % e
            return
        def font(sz):
            for f in ("arialbd.ttf", "arial.ttf", "DejaVuSans.ttf"):
                try:
                    return ImageFont.truetype(f, sz)
                except Exception:
                    pass
            return ImageFont.load_default()
        f_big, f_small = font(34), font(26)
        W, H = 760, 300
        shm = ov = None
        handle = []
        try:
            shm = mmap.mmap(-1, ST_SIZE, tagname=ST_NAME)
            ov = openvr.VROverlay()
            for k in range(2):
                key = "deoculus.overlap.%d" % k
                try:
                    handle.append(ov.createOverlay(key, "de-oculus camera overlap %d" % k))
                except Exception:
                    handle.append(ov.findOverlay(key))
            m = openvr.HmdMatrix34_t()
            a = math.radians(15)  # below the view, tilted up toward the eyes
            R = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
            t = [0.0, -0.30, -0.85]
            for i in range(3):
                for j in range(3):
                    m.m[i][j] = R[i][j]
                m.m[i][3] = t[i]
            for hd in handle:
                ov.setOverlayTransformTrackedDeviceRelative(hd, openvr.k_unTrackedDeviceIndex_Hmd, m)
                ov.setOverlayWidthInMeters(hd, 0.42)
                ov.setOverlaySortOrder(hd, 110)
                ov.hideOverlay(hd)
            back, pending = 0, False
            self.msg = "Overlap panel on"
            while not self.stop_evt.is_set():
                magic, s1 = struct.unpack_from("<II", shm, 0)
                vals = [struct.unpack_from("<8i", shm, 8 + sd * 32) for sd in range(2)]
                if struct.unpack_from("<I", shm, 4)[0] != s1 or s1 & 1:
                    time.sleep(0.02)
                    continue
                im = Image.new("RGBA", (W, H), (10, 12, 16, 215))
                d = ImageDraw.Draw(im)
                if magic != 0x54534F44:
                    d.text((20, 20), "No data from the driver yet", font=f_big, fill=(255, 200, 80, 255))
                for sd, v in enumerate(vals):
                    y0 = 14 + sd * 142
                    tracked, mask, leds = v[0], v[1], v[2]
                    seen = v[3:8]
                    groups = overlap_groups(seen)
                    ok = len(groups) >= 2
                    col = (90, 230, 120, 255) if ok else (235, 235, 235, 255)
                    used = "+".join(CAM_NAMES[i] for i in range(5) if mask & (1 << i)) or "-"
                    head = "%s: %s" % ("LEFT" if sd == 0 else "RIGHT",
                                       ("BOTH VIEWS  " + " + ".join(groups)) if ok else
                                       ("tracked (%d LEDs, %s)" % (leds, used) if tracked else "not tracked"))
                    d.text((20, y0), head, font=f_big, fill=col)
                    x = 20
                    for i in range(5):
                        n = seen[i]
                        c = (90, 230, 120, 255) if n >= 5 else (230, 200, 90, 255) if n > 0 else (120, 120, 120, 255)
                        txt = "%s %d" % (CAM_NAMES[i], n)
                        d.text((x, y0 + 52), txt, font=f_small, fill=c)
                        x += 146
                raw = im.tobytes()
                buf = (ctypes.c_char * len(raw)).from_buffer_copy(raw)
                if pending:
                    ov.showOverlay(handle[back])
                    ov.hideOverlay(handle[1 - back])
                    back = 1 - back
                ov.setOverlayRaw(handle[back], buf, W, H, 4)
                pending = True
                time.sleep(0.15)
        except Exception as e:
            self.msg = "Overlap panel stopped: %s" % e
        finally:
            try:
                for hd in handle:
                    ov.destroyOverlay(hd)
            except Exception:
                pass
            vr_release()
            if shm is not None:
                shm.close()
            if self.msg.startswith("Overlap panel on"):
                self.msg = "Overlap panel off"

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
        # one tab per area, so only the sliders for what you're working on are on screen
        nb = ttk.Notebook(frm)
        nb.grid(row=0, column=0, columnspan=2, sticky="nsew")
        for page, items in PAGES:
            pg = ttk.Frame(nb, padding=8)
            nb.add(pg, text=page)
            for row, (key, label, lo, hi, res) in enumerate(items):
                ttk.Label(pg, text=label).grid(row=row, column=0, sticky="w", padx=(0, 8))
                var = tk.DoubleVar(value=self.vals[key])
                s = tk.Scale(pg, from_=lo, to=hi, resolution=res, orient="horizontal", length=420,
                             variable=var, command=lambda _v, k=key: self.changed(k))
                s.grid(row=row, column=1, sticky="we")
                # clicking a slider gives it the keyboard: arrow keys then step it by its resolution
                # (instead of the tab bar switching pages)
                s.bind("<Button-1>", lambda e, w=s: w.focus_set(), add="+")
                s.bind("<FocusIn>", lambda e, w=s: w.configure(highlightbackground="#3a7bd5", highlightthickness=2))
                s.bind("<FocusOut>", lambda e, w=s: w.configure(highlightthickness=0))

                def step(e, w=s, v=var, k=key, r=res, lo=lo, hi=hi, d=1):
                    v.set(round(min(hi, max(lo, v.get() + d * r)), 6))
                    self.changed(k)
                    return "break"
                s.bind("<Right>", step)
                s.bind("<Up>", step)
                s.bind("<Left>", lambda e, f=step: f(e, d=-1))
                s.bind("<Down>", lambda e, f=step: f(e, d=-1))
                self.vars[key] = var
        btns = ttk.Frame(frm)
        btns.grid(row=1, column=0, columnspan=2, pady=(10, 0), sticky="w")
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
        self.sp = StatusPanel()
        self.sp_btn = ttk.Button(btns, text="Camera overlap panel (F10)", command=self.sp.toggle)
        self.sp_btn.pack(side="left", padx=(16, 0))
        root.bind("<F10>", lambda _e: self.sp.toggle())
        self.sp_msg = ""
        root.bind("<F8>", lambda _e: self.toggle_pt())
        root.bind("<F9>", lambda _e: (self.pt_lights.set(not self.pt_lights.get()), self.pt_options()))
        self.pt_msg = ""
        self.poll_pt()
        self.status = ttk.Label(frm, text=f"Writing {PATH}")
        self.status.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))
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
        self.sp_btn.config(text="Camera overlap panel off (F10)" if self.sp.running() else "Camera overlap panel (F10)")
        if self.sp.msg and self.sp.msg != self.sp_msg:
            self.sp_msg = self.sp.msg
            self.status.config(text=self.sp.msg)
        self.root.after(300, self.poll_pt)

    def reset(self):
        for k, v in self.vars.items():
            v.set(DEFAULTS[k])
        self.save()

if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
