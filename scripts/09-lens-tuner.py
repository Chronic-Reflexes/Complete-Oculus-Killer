"""
de-oculus tuner. Run while SteamVR is running with the de-oculus driver:
    py scripts/09-lens-tuner.py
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
  Tracking visualizer - desktop view of those same head-tracking frames, with the points the
                      tracker is using drawn on them. Button at the bottom of this window.
                      Needs a driver rebuild and a SteamVR restart the first time.

Earlier experiments (map flips, scan-out, gravity strength, display tilt, eye offset)
are no longer shown; they are held at their neutral values.
"""
import ctypes, json, math, mmap, os, struct, threading, time, tkinter as tk
from tkinter import ttk, messagebox

# ---------------- passthrough: the front cameras on a panel in the headset ----------------
# The driver copies the front-left and front-right views into the shared memory
# "deoculus_passthrough" while this viewer keeps a heartbeat in it (see PublishPassthrough in
# driver_main.cpp). A 2D debug view: raw fisheye images, not depth-correct.
PT_NAME, PT_HDR, PT_W, PT_H = "deoculus_passthrough", 64, 640, 480
PT_SIZE = PT_HDR + 2 * PT_W * PT_H
PT_PITCH = math.radians(20)  # the front cameras look ~20 degrees down; place the panel the same way
PT_DIST, PT_WIDTH = 1.0, 1.6  # metres

# Tracking visualizer. The driver publishes "deoculus_trackvis" (see SlamTracker in slam_tracker.cpp).
# Header is 64 bytes, then two 640x480 images as the tracker sees them, then 256 points per camera
# (float u, float v, float inverse depth). TV_SIZE must stay 620608.
TV_NAME, TV_MAGIC = "deoculus_trackvis", 0x56544F44  # 'DOTV'
TV_W, TV_H, TV_HDR, TV_MAX = 640, 480, 64, 256
TV_FEAT = TV_HDR + 2 * TV_W * TV_H
TV_SIZE = TV_FEAT + 2 * TV_MAX * 12
assert TV_SIZE == 620608

def track_color(inv):
    """Yellow when the point is close, blue when it is far. inv is inverse depth (1/metres)."""
    if not math.isfinite(inv) or inv <= 0.05:
        return (170, 170, 170)
    t = (inv - 0.25) / (2.0 - 0.25)  # 0 at about 4 m, 1 at about 0.5 m
    if t < 0:
        t = 0.0
    elif t > 1:
        t = 1.0
    return (int(255 * t), int(70 + 160 * t), int(255 * (1 - t)))

def sensor_to_view(u, v, width=TV_W):
    """Sensor pixel to the upright view. The cameras are mounted on their side; this matches
    passthrough's 90-degree counter-clockwise turn: (u, v) -> (v, width - 1 - u)."""
    return int(round(v)), int(round((width - 1) - u))

def render_track_image(gray, points, width=TV_W, height=TV_H):
    """Upright camera image with one dot per tracked point. Returns image, drawn count, median metres."""
    from PIL import Image, ImageDraw
    rot90 = getattr(getattr(Image, "Transpose", Image), "ROTATE_90")
    im = Image.frombuffer("L", (width, height), gray, "raw", "L", 0, 1)
    im = im.transpose(rot90).convert("RGB")
    draw = ImageDraw.Draw(im)
    drawn = 0
    depths = []
    view_w, view_h = height, width  # 90 deg CCW swaps the sides
    for u, v, inv in points:
        if not (math.isfinite(u) and math.isfinite(v) and math.isfinite(inv)):
            continue
        if u < -5 or v < -5 or u >= width + 5 or v >= height + 5:
            continue
        x, y = sensor_to_view(u, v, width)
        if x < 0 or y < 0 or x >= view_w or y >= view_h:
            continue
        r = 4
        draw.ellipse((x - r, y - r, x + r, y + r), fill=track_color(inv), outline=(0, 0, 0))
        drawn += 1
        if inv > 0.05:
            depths.append(1.0 / inv)
    med = None
    if depths:
        depths.sort()
        med = depths[len(depths) // 2]
    return im, drawn, med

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

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PATH = os.path.join(HERE, "driver", "deoculus", "tuning.json")
DEFAULTS = {"ipd_mm": 63.5, "map_scale": 1.0, "map_k1": 0.0, "map_k2": 0.0, "map_shift_y": 0.0, "map_shift_nasal": 0.0, "map_center": 0.0, "prediction_scale": 1.0, "gyro_gain": 1.0, "slam_position": 1,
            "neck_forward_m": 0.08, "neck_up_m": 0.10, "controller_filter": 1, "controller_smoothing": 1.0, "auto_exposure": 1, "slam_mid_exposure": 0, "controller_dots": 1, "camera_blend": 1, "stick_deadzone": 0.08, "hand_tracking": 0, "hand_devices": 1, "hand_pitch_deg": 39, "room_map": 1, "light_correction": 0, "eye_forward_m": 0.0, "max_motion_blur_px": 0, "pose_extra_ms": 0, "angular_accel": 1, "slam_orientation": 1, "head_filter": 1, "head_filter_accel_noise": 0.1, "head_filter_camera_noise_mm": 3.0, "head_filter_look_noise_mm": 25.0, "camera_time_offset_ms": 0,
            "ctrl_left_rot_x_deg": 0.0, "ctrl_left_rot_y_deg": 0.0, "ctrl_left_rot_z_deg": 0.0,
            "ctrl_right_rot_x_deg": 0.0, "ctrl_right_rot_y_deg": 0.0, "ctrl_right_rot_z_deg": 0.0}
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
        ("room_map", "Room map: recognise the room, stop slow sliding (1 = on, 0 = off)", 0, 1, 1),
        ("head_filter", "Position filter (1 = Kalman filter, 0 = old bridge + glide, for A/B tests)", 0, 1, 1),
        ("head_filter_accel_noise", "Filter: doubt the accelerometer (higher = follows the cameras more)", 0.02, 1.0, 0.01),
        ("head_filter_camera_noise_mm", "Filter: doubt camera positions across the view, mm (higher = smoother, leans on the IMU)", 1.0, 20.0, 0.5),
        ("head_filter_look_noise_mm", "Filter: doubt forward camera distance while moving, mm (still ignores it)", 5.0, 80.0, 1.0),
        ("eye_forward_m", "Eyes in front of headset origin (m) - camera tracking on (- = further back)", -0.08, 0.08, 0.005),
        ("light_correction", "Drift correction from room lights (0 = off - default, it made the position bounce; 1 = on)", 0, 1, 1),
        ("neck_forward_m", "Neck pivot: eyes in front of it (m). A turn rotates about this point", 0.0, 0.20, 0.005),
        ("neck_up_m", "Neck pivot: eyes above it (m). A turn rotates about this point", 0.0, 0.20, 0.005),
    ]),
    ("Head cameras", [
        ("slam_mid_exposure", "Frame time (0 = timestamp as is - correct; 1 = old: + half the exposure)", 0, 1, 1),
        ("camera_time_offset_ms", "Camera time offset vs the motion sensor (ms; click the slider, then arrow keys = 0.01 ms steps)", -15, 5, 0.01),
        ("auto_exposure", "Auto-exposure (1 = on, 0 = fixed)", 0, 1, 1),
        ("max_motion_blur_px", "Shorter exposure while turning - max smear in px (0 = off)", 0.0, 10.0, 0.5),
    ]),
    ("Controllers", [
        ("controller_filter", "Controller tracking (1 = Kalman filter, 0 = previous method)", 0, 1, 1),
        ("camera_blend", "Blend all cameras in the controller filter (1 = on, 0 = previous method)", 0, 1, 1),
        ("controller_dots", "Frames with only 2-4 LEDs visible (1 = used, 0 = ignored)", 0, 1, 1),
        ("hand_tracking", "Bare hands when no controller is in use (1 = on, 0 = off; new and rough)", 0, 1, 1),
        ("hand_devices", "Bare hands are (1 = real hands with fingers, 0 = pretend controllers)", 0, 1, 1),
        ("hand_pitch_deg", "Pretend controllers only: pointing direction, up/down (deg)", -30, 90, 1),
        ("stick_deadzone", "Thumbstick dead zone (drift is learned by itself; 0 = no correction)", 0, 0.25, 0.01),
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

class TrackVisualizer:
    """Desktop window: both front cameras, with the pose's points drawn on the matching frame."""

    def __init__(self, root):
        self.root = root
        self.win = None
        self.mm = None
        self.after_id = None
        self.photos = [None, None]
        self.last_seq = -1
        self.seen = False
        self.ImageTk = None

    def open(self):
        if self.win is not None:
            try:
                if self.win.winfo_exists():
                    self.win.deiconify()
                    self.win.lift()
                    return
            except tk.TclError:
                self.win = None
        try:
            from PIL import Image, ImageTk
        except ImportError:
            messagebox.showinfo("Tracking visualizer", "This view needs Pillow:\n\npy -m pip install pillow")
            return
        self.ImageTk = ImageTk
        ctypes.windll.kernel32.GetTickCount64.restype = ctypes.c_uint64
        self.win = tk.Toplevel(self.root)
        self.win.title("Tracking visualizer")
        self.win.protocol("WM_DELETE_WINDOW", self.close)
        self.status = ttk.Label(self.win, text="Connecting…", wraplength=980)
        self.status.pack(anchor="w", padx=8, pady=(8, 0))
        pics = ttk.Frame(self.win)
        pics.pack(padx=8, pady=8)
        self.labels = []
        self.counts = []
        blank = Image.new("RGB", (TV_H, TV_W), (24, 24, 24))
        for col, name in enumerate(("Front left", "Front right")):
            box = ttk.Frame(pics)
            box.grid(row=0, column=col, padx=6)
            ttk.Label(box, text=name).pack()
            lbl = ttk.Label(box)
            lbl.pack()
            cnt = ttk.Label(box, text="")
            cnt.pack()
            photo = ImageTk.PhotoImage(blank, master=self.win)
            lbl.configure(image=photo)
            self.photos[col] = photo
            self.labels.append(lbl)
            self.counts.append(cnt)
        ttk.Label(
            self.win, wraplength=980,
            text="Head-tracking cameras, turned upright. These are the frames position tracking uses. "
                 "Each dot is a point the tracker is using for the pose. "
                 "Yellow is close (about 0.5 m). Blue is far (about 4 m).",
        ).pack(anchor="w", padx=8, pady=(0, 8))
        try:
            self.win.geometry("+%d+%d" % (self.root.winfo_rootx() + 24, self.root.winfo_rooty() + 24))
        except tk.TclError:
            pass
        self.last_seq = -1
        self.seen = False
        self.tick()

    def close(self):
        win, self.win = self.win, None
        if self.after_id is not None and win is not None:
            try:
                win.after_cancel(self.after_id)
            except tk.TclError:
                pass
        self.after_id = None
        try:
            self._beat(False)
        except Exception:
            pass
        if win is not None:
            try:
                win.destroy()
            except tk.TclError:
                pass
        if self.mm is not None:
            try:
                self.mm.close()
            except Exception:
                pass
            self.mm = None

    def tick(self):
        if self.win is None:
            return
        try:
            if not self.win.winfo_exists():
                return
        except tk.TclError:
            return
        try:
            self._beat(True)
            self._draw()
        except Exception as e:
            try:
                self.status.config(text="Tracking visualizer: %s" % e)
            except tk.TclError:
                return
        if self.win is not None:
            self.after_id = self.win.after(80, self.tick)

    def _ensure(self):
        if self.mm is not None:
            return True
        try:
            self.mm = mmap.mmap(-1, TV_SIZE, tagname=TV_NAME)
            return True
        except Exception as e:
            self.status.config(text="Could not open the tracking view (%s)." % e)
            return False

    def _beat(self, alive):
        if self.mm is None and alive:
            if not self._ensure():
                return
        if self.mm is None:
            return
        val = ctypes.windll.kernel32.GetTickCount64() if alive else 0
        struct.pack_into("<Q", self.mm, 40, int(val))

    def _snapshot(self):
        mm = self.mm
        for _ in range(4):
            seq = struct.unpack_from("<I", mm, 8)[0]
            if seq == 0 or seq & 1:
                if seq == 0:
                    return None
                continue
            hdr = bytes(mm[:TV_HDR])
            imgs = bytes(mm[TV_HDR:TV_FEAT])
            feats = bytes(mm[TV_FEAT:TV_SIZE])
            if struct.unpack_from("<I", mm, 8)[0] == seq:
                return hdr, imgs, feats, seq
        return None

    def _draw(self):
        if self.mm is None:
            return
        snap = self._snapshot()
        if snap is None:
            if not self.seen:
                magic = struct.unpack_from("<I", self.mm, 0)[0]
                if magic != TV_MAGIC:
                    self.status.config(text="Waiting for the driver. Rebuild it and restart SteamVR.")
                else:
                    self.status.config(text="Waiting for the first tracked frame.")
            return
        hdr, imgs, feats, seq = snap
        if seq == self.last_seq:
            return
        self.last_seq = seq
        self.seen = True
        magic, _ver, _seq, w, h, _cams = struct.unpack_from("<IIIIII", hdr, 0)
        _t_ns, n0, n1 = struct.unpack_from("<qII", hdr, 24)
        flags = struct.unpack_from("<I", hdr, 48)[0]
        if magic != TV_MAGIC or w != TV_W or h != TV_H:
            self.status.config(text="Waiting for the driver. Rebuild it and restart SteamVR.")
            return
        drawn_n = []
        for c, nfeat in enumerate((n0, n1)):
            n = nfeat if nfeat < TV_MAX else TV_MAX
            pts = []
            if n:
                raw = struct.unpack_from("<%df" % (n * 3), feats, c * TV_MAX * 12)
                pts = list(zip(raw[0::3], raw[1::3], raw[2::3]))
            im, drawn, med = render_track_image(imgs[c * TV_W * TV_H:(c + 1) * TV_W * TV_H], pts)
            photo = self.ImageTk.PhotoImage(im, master=self.win)
            self.photos[c] = photo
            self.labels[c].configure(image=photo)
            self.counts[c].config(text="%d points" % drawn if med is None else "%d points, about %.1f m" % (drawn, med))
            drawn_n.append(drawn)
        if not (flags & 1):
            self.status.config(text="Image is live. This driver is not sending tracked points.")
        elif drawn_n[0] + drawn_n[1] == 0:
            self.status.config(text="Image is live. No points on this frame yet.")
        else:
            self.status.config(text="Front left %d points, front right %d. Yellow is close, blue is far."
                               % (drawn_n[0], drawn_n[1]))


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
            if page == "Controllers":
                ttk.Button(pg, text="Controller rotation...", command=self.open_ctrl_rot).grid(
                    row=len(items), column=0, columnspan=2, sticky="w", pady=(10, 0))
        self.ctrl_rot_win = None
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
        self.track = TrackVisualizer(root)
        track_row = ttk.Frame(frm)
        track_row.grid(row=2, column=0, columnspan=2, pady=(8, 0), sticky="w")
        ttk.Button(track_row, text="Open tracking visualizer", command=self.track.open).pack(side="left")
        self.status = ttk.Label(frm, text=f"Writing {PATH}")
        self.status.grid(row=3, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.save()  # writes the retired experiments back to neutral straight away

    def open_ctrl_rot(self):
        if self.ctrl_rot_win is not None and self.ctrl_rot_win.winfo_exists():
            self.ctrl_rot_win.lift()
            return
        win = tk.Toplevel(self.root)
        win.title("Controller rotation")
        self.ctrl_rot_win = win
        rows = [
            ("Left", [("ctrl_left_rot_x_deg", "X"), ("ctrl_left_rot_y_deg", "Y"), ("ctrl_left_rot_z_deg", "Z")]),
            ("Right", [("ctrl_right_rot_x_deg", "X"), ("ctrl_right_rot_y_deg", "Y"), ("ctrl_right_rot_z_deg", "Z")]),
        ]
        r = 0
        for title, axes in rows:
            ttk.Label(win, text=title).grid(row=r, column=0, columnspan=2, sticky="w", padx=10, pady=(10, 0))
            r += 1
            for key, axis in axes:
                ttk.Label(win, text="%s  (− left, + right, 0 = now)" % axis).grid(row=r, column=0, sticky="w", padx=(10, 8))
                var = tk.DoubleVar(value=self.vals.get(key, 0.0))
                s = tk.Scale(win, from_=-180, to=180, resolution=0.5, orient="horizontal", length=360,
                             variable=var, command=lambda _v, k=key: self.changed(k))
                s.grid(row=r, column=1, sticky="we", padx=(0, 10))
                s.bind("<Button-1>", lambda e, w=s: w.focus_set(), add="+")
                def step(e, w=s, v=var, k=key, d=1):
                    v.set(round(min(180, max(-180, v.get() + d * 0.5)), 6))
                    self.changed(k)
                    return "break"
                s.bind("<Right>", step)
                s.bind("<Up>", step)
                s.bind("<Left>", lambda e, f=step: f(e, d=-1))
                s.bind("<Down>", lambda e, f=step: f(e, d=-1))
                self.vars[key] = var
                r += 1
        ttk.Button(win, text="Zero both controllers", command=self.zero_ctrl_rot).grid(
            row=r, column=0, columnspan=2, sticky="w", padx=10, pady=10)

    def zero_ctrl_rot(self):
        for key in ("ctrl_left_rot_x_deg", "ctrl_left_rot_y_deg", "ctrl_left_rot_z_deg",
                    "ctrl_right_rot_x_deg", "ctrl_right_rot_y_deg", "ctrl_right_rot_z_deg"):
            if key in self.vars:
                self.vars[key].set(0.0)
        self.save()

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
        # Rotation sliders live in the popup, so they are not in self.vars until it opens.
        for k in ("ctrl_left_rot_x_deg", "ctrl_left_rot_y_deg", "ctrl_left_rot_z_deg",
                  "ctrl_right_rot_x_deg", "ctrl_right_rot_y_deg", "ctrl_right_rot_z_deg"):
            if k not in self.vars:
                out[k] = round(float(self.vals.get(k, 0.0)), 5)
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
