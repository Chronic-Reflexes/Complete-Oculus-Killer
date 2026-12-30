"""
de-oculus SteamVR menu.

Started by the driver when SteamVR loads. Adds a de-oculus tab to the SteamVR
dashboard. Set Floor stays on that menu: put either Touch controller on the
floor, the same way Meta's floor setup works.

Needs: py -m pip install openvr pillow
"""
from __future__ import annotations

import ctypes
import math
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_PATH = os.path.join(HERE, "deoculus_menu.log")
MUTEX_NAME = "Local\\deoculus_menu_running"
DASH_KEY = "deoculus.menu"
DASH_NAME = "de-oculus"
APP_KEY = "deoculus.menu"
MANIFEST_PATH = os.path.join(HERE, "deoculus_menu.vrmanifest")
STEAMVR_MODELS = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"

DASH_W, DASH_H = 1024, 640
HUD_W, HUD_H = 1280, 720
RING_PX = 512

# Dashboard buttons, pixels from the top-left of the panel image.
BTN_SET = (80, 250, 944, 370)
BTN_CANCEL = (80, 500, 944, 590)

STILL_SPEED = 0.08  # m/s
STILL_SPIN = 0.8  # rad/s
STILL_HOLD_S = 0.55
AUTO_SET_S = 5.0
MIN_BELOW_HEAD_M = 0.45


def log(msg):
    line = time.strftime("%H:%M:%S ") + msg
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass


def claim_instance():
    kernel32 = ctypes.windll.kernel32
    handle = kernel32.CreateMutexW(None, False, MUTEX_NAME)
    if not handle:
        return None
    if kernel32.GetLastError() == 183:  # ERROR_ALREADY_EXISTS
        kernel32.CloseHandle(handle)
        return None
    return handle


def load_obj_vertices(path):
    verts = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
    return verts


def load_controller_meshes():
    meshes = {}
    for side, name in (("left", "oculus_rifts_controller_left"), ("right", "oculus_rifts_controller_right")):
        path = os.path.join(STEAMVR_MODELS, name, name + ".obj")
        if os.path.isfile(path):
            meshes[side] = load_obj_vertices(path)
    return meshes


def mat_point(m, p):
    x, y, z = p
    return (
        m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
        m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
        m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3],
    )


def lowest_world_y(pose_m, verts):
    ymin = 1e9
    for v in verts:
        y = pose_m[1][0] * v[0] + pose_m[1][1] * v[1] + pose_m[1][2] * v[2] + pose_m[1][3]
        if y < ymin:
            ymin = y
    return ymin


def pose_speed(pose):
    v = pose.vVelocity
    w = pose.vAngularVelocity
    lin = math.sqrt(v.v[0] ** 2 + v.v[1] ** 2 + v.v[2] ** 2)
    ang = math.sqrt(w.v[0] ** 2 + w.v[1] ** 2 + w.v[2] ** 2)
    return lin, ang


def font(size):
    from PIL import ImageFont

    for name in (r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arial.ttf"):
        if os.path.isfile(name):
            return ImageFont.truetype(name, size)
    return ImageFont.load_default()


def draw_button(draw, box, label, fill, outline, text, fnt):
    draw.rounded_rectangle(box, radius=18, fill=fill, outline=outline, width=3)
    x0, y0, x1, y1 = box
    bbox = draw.textbbox((0, 0), label, font=fnt)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    draw.text(((x0 + x1 - tw) / 2, (y0 + y1 - th) / 2 - 4), label, font=fnt, fill=text)


def in_box(x, y, box):
    return box[0] <= x <= box[2] and box[1] <= y <= box[3]


def overlay_mouse_xy(event, width, height):
    x, y = event.data.mouse.x, event.data.mouse.y
    if 0.0 <= x <= 1.5 and 0.0 <= y <= 1.5:
        px = x * width
        py = (1.0 - y) * height
    else:
        px = x
        py = height - y  # OpenVR mouse Y is bottom-up
    return px, py


def rgba_bytes(image):
    import ctypes as ct

    raw = image.convert("RGBA").tobytes()
    buf = (ct.c_char * len(raw)).from_buffer_copy(raw)
    return buf, image.size[0], image.size[1]


class _D3D11Texture2DDesc(ctypes.Structure):
    _fields_ = [
        ("Width", ctypes.c_uint),
        ("Height", ctypes.c_uint),
        ("MipLevels", ctypes.c_uint),
        ("ArraySize", ctypes.c_uint),
        ("Format", ctypes.c_uint),
        ("SampleCount", ctypes.c_uint),
        ("SampleQuality", ctypes.c_uint),
        ("Usage", ctypes.c_uint),
        ("BindFlags", ctypes.c_uint),
        ("CPUAccessFlags", ctypes.c_uint),
        ("MiscFlags", ctypes.c_uint),
    ]


class _D3D11Box(ctypes.Structure):
    _fields_ = [
        ("left", ctypes.c_uint),
        ("top", ctypes.c_uint),
        ("front", ctypes.c_uint),
        ("right", ctypes.c_uint),
        ("bottom", ctypes.c_uint),
        ("back", ctypes.c_uint),
    ]


def _com_call(obj, index, restype, argtypes, *args):
    vtbl = ctypes.cast(obj, ctypes.POINTER(ctypes.POINTER(ctypes.c_void_p)))[0]
    fn = ctypes.WINFUNCTYPE(restype, ctypes.c_void_p, *argtypes)(vtbl[index])
    return fn(obj, *args)


class SharedOverlayTexture:
    """One DirectX texture SteamVR can keep showing while pixels are rewritten.

    setOverlayRaw replaces the overlay image and blanks the panel for a frame.
    Updating this texture does not.
    """

    def __init__(self, width, height):
        self.width = width
        self.height = height
        self.device = ctypes.c_void_p()
        self.context = ctypes.c_void_p()
        self.texture = ctypes.c_void_p()
        d3d11 = ctypes.WinDLL("d3d11")
        create = d3d11.D3D11CreateDevice
        create.restype = ctypes.HRESULT
        create.argtypes = [
            ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_uint,
            ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint,
            ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p),
        ]
        hr = create(
            None, 1, None, 0, None, 0, 7,
            ctypes.byref(self.device), None, ctypes.byref(self.context))
        if hr != 0 or not self.device or not self.context:
            raise RuntimeError("D3D11CreateDevice failed: 0x%08x" % (hr & 0xFFFFFFFF))
        desc = _D3D11Texture2DDesc(
            width, height, 1, 1,
            28,  # DXGI_FORMAT_R8G8B8A8_UNORM
            1, 0,
            0,  # default usage
            0x8,  # shader resource
            0,
            0x2,  # shared, so the compositor can open it
        )
        hr = _com_call(
            self.device, 5, ctypes.HRESULT,
            [ctypes.POINTER(_D3D11Texture2DDesc), ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)],
            ctypes.byref(desc), None, ctypes.byref(self.texture))
        if hr != 0 or not self.texture:
            raise RuntimeError("CreateTexture2D failed: 0x%08x" % (hr & 0xFFFFFFFF))

    def update(self, rgba, box=None):
        pitch = self.width * 4
        dst_box = None
        if box is not None:
            left, top, right, bottom = box
            pitch = (right - left) * 4
            dst_box = _D3D11Box(left, top, 0, right, bottom, 1)
        src = (ctypes.c_char * len(rgba)).from_buffer_copy(rgba)
        _com_call(
            self.context, 48, None,
            [ctypes.c_void_p, ctypes.c_uint, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint],
            self.texture, 0,
            None if dst_box is None else ctypes.byref(dst_box),
            ctypes.cast(src, ctypes.c_void_p), pitch, 0)

    def bind(self, overlay, openvr, handle):
        tex = openvr.Texture_t()
        tex.handle = self.texture.value
        tex.eType = openvr.TextureType_DirectX
        tex.eColorSpace = openvr.ColorSpace_Gamma
        overlay.setOverlayTexture(handle, tex)

    def close(self):
        for obj in (self.texture, self.context, self.device):
            if obj:
                _com_call(obj, 2, ctypes.c_ulong, [])
        self.texture = self.context = self.device = None


class MenuApp:
    def __init__(self):
        import openvr

        self.openvr = openvr
        self.vrs = None
        self.ov = None
        self.chap = None
        self.dash = None
        self.thumb = None
        self.hud = None
        self.ring = None
        self.meshes = load_controller_meshes()
        self.mode = "menu"  # menu | calibrate | done
        self.hover = None
        self.status = "Put on the headset, then set the floor."
        self.last_floor = None
        self.still_since = None
        self.still_side = None
        self.candidate = None  # dict with floor_y, x, z, side
        self.trigger_was = {}
        self.dash_dirty = True
        self.hud_dirty = True
        self.quit = False
        self.done_at = 0.0
        self.dash_key = None
        self.hud_key = None
        self.ring_ready = None
        self.hud_placed = False
        self.dash_tex = None
        self.dash_bound = False
        self.dash_image = None
        self.hover_dirty = False
        self.hover_drawn = None

    def connect(self):
        openvr = self.openvr
        self.vrs = wait_for_steamvr()
        self.ov = openvr.VROverlay()
        self.chap = openvr.VRChaperoneSetup()
        register_manifest()
        try:
            self.dash, self.thumb = self.ov.createDashboardOverlay(DASH_KEY, DASH_NAME)
        except Exception:
            self.dash = self.ov.findOverlay(DASH_KEY)
            self.thumb = self.ov.findOverlay(DASH_KEY + ".thumb")
        self.ov.setOverlayInputMethod(self.dash, openvr.VROverlayInputMethod_Mouse)
        self.ov.setOverlayWidthInMeters(self.dash, 2.4)
        try:
            self.dash_tex = SharedOverlayTexture(DASH_W, DASH_H)
            log("dashboard texture: shared DirectX")
        except Exception as e:
            self.dash_tex = None
            log("dashboard texture fallback: %s" % e)
        # An earlier build pinned the floor instructions to the headset. Drop that
        # panel if it is still around, and keep the instructions on the menu.
        try:
            old_hud = self.ov.findOverlay("deoculus.menu.hud")
            self.ov.hideOverlay(old_hud)
            self.ov.destroyOverlay(old_hud)
        except Exception:
            pass
        self.hud = None
        self.ring = self._make_overlay("deoculus.menu.ring", "de-oculus floor ring")
        self.ov.setOverlayFlag(self.ring, openvr.VROverlayFlags_VisibleInDashboard, True)
        self.ov.setOverlayWidthInMeters(self.ring, 0.55)
        self.ov.hideOverlay(self.ring)
        self.refresh_floor_status()
        self.render_dashboard()
        log("menu ready; meshes left=%d right=%d" % (
            len(self.meshes.get("left", [])), len(self.meshes.get("right", []))))

    def _make_overlay(self, key, name):
        try:
            return self.ov.createOverlay(key, name)
        except Exception:
            return self.ov.findOverlay(key)

    def refresh_floor_status(self):
        try:
            poses = self.vrs.getDeviceToAbsoluteTrackingPose(
                self.openvr.TrackingUniverseStanding, 0, self.openvr.k_unMaxTrackedDeviceCount)
            hmd = poses[self.openvr.k_unTrackedDeviceIndex_Hmd]
            if hmd.bPoseIsValid:
                height = hmd.mDeviceToAbsoluteTracking.m[1][3]
                # Ignore small head bob so the panel is not redrawn for a 1 cm change.
                if (self.status.startswith("Headset is ") and self.last_floor is not None
                        and abs(height - self.last_floor) < 0.02):
                    return
                self.last_floor = height
                status = "Headset is %.2f m above the current floor." % height
                if status != self.status:
                    self.status = status
                    self.dash_dirty = True
        except Exception as e:
            log("floor status failed: %s" % e)

    def current_raw_poses(self):
        return self.vrs.getDeviceToAbsoluteTrackingPose(
            self.openvr.TrackingUniverseRawAndUncalibrated, 0, self.openvr.k_unMaxTrackedDeviceCount)

    def controller_side(self, index):
        role = self.vrs.getControllerRoleForTrackedDeviceIndex(index)
        if role == self.openvr.TrackedControllerRole_LeftHand:
            return "left"
        if role == self.openvr.TrackedControllerRole_RightHand:
            return "right"
        try:
            model = self.vrs.getStringTrackedDeviceProperty(index, self.openvr.Prop_RenderModelName_String)
        except Exception:
            model = ""
        if "left" in model:
            return "left"
        if "right" in model:
            return "right"
        return None

    def sample_floor_candidate(self):
        poses = self.current_raw_poses()
        hmd = poses[self.openvr.k_unTrackedDeviceIndex_Hmd]
        if not hmd.bPoseIsValid:
            return None, "Headset tracking is not ready."
        head_y = hmd.mDeviceToAbsoluteTracking.m[1][3]
        best = None
        seen = False
        now = time.time()
        for i in range(self.openvr.k_unMaxTrackedDeviceCount):
            if self.vrs.getTrackedDeviceClass(i) != self.openvr.TrackedDeviceClass_Controller:
                continue
            pose = poses[i]
            if not pose.bPoseIsValid or not pose.bDeviceIsConnected:
                continue
            side = self.controller_side(i)
            verts = self.meshes.get(side) if side else None
            if not verts:
                continue
            seen = True
            floor_y = lowest_world_y(pose.mDeviceToAbsoluteTracking.m, verts)
            lin, ang = pose_speed(pose)
            still = lin < STILL_SPEED and ang < STILL_SPIN
            below = (head_y - floor_y) > MIN_BELOW_HEAD_M
            origin = mat_point(pose.mDeviceToAbsoluteTracking.m, (0, 0, 0))
            item = {
                "index": i,
                "side": side,
                "floor_y": floor_y,
                "x": origin[0],
                "z": origin[2],
                "still": still,
                "below": below,
                "head_y": head_y,
            }
            if best is None or item["floor_y"] < best["floor_y"]:
                best = item
        if not seen:
            self.still_since = None
            self.still_side = None
            return None, "Wake a controller and look toward it so the cameras can see it."
        if best is None:
            return None, "No tracked controller yet."
        if not best["below"]:
            self.still_since = None
            self.still_side = None
            return best, "Place a controller on the floor, then look toward it."
        if not best["still"]:
            self.still_since = None
            self.still_side = None
            return best, "Hold the controller still on the floor."
        if self.still_side != best["side"] or self.still_since is None:
            self.still_side = best["side"]
            self.still_since = now
        held = now - self.still_since
        if held < STILL_HOLD_S:
            return best, "Hold still..."
        best["ready"] = True
        best["held"] = held
        left = max(0.0, AUTO_SET_S - held)
        return best, "Floor found. Hold %.0f s, or pull the other trigger." % math.ceil(left)

    def other_trigger_pressed(self, floor_index):
        # The controller on the floor is awkward to click. The other hand accepts now.
        pressed = False
        for i in range(self.openvr.k_unMaxTrackedDeviceCount):
            if self.vrs.getTrackedDeviceClass(i) != self.openvr.TrackedDeviceClass_Controller:
                continue
            if floor_index is not None and i == floor_index:
                # Keep the floor controller's edge state current without accepting it.
                self.trigger_pressed(i)
                continue
            if self.trigger_pressed(i):
                pressed = True
        return pressed

    def trigger_pressed(self, index):
        try:
            ok, state = self.vrs.getControllerState(index)
        except Exception:
            return False
        if not ok:
            return False
        mask = 1 << self.openvr.k_EButton_SteamVR_Trigger
        down = bool(state.ulButtonPressed & mask)
        was = self.trigger_was.get(index, False)
        self.trigger_was[index] = down
        return down and not was

    def apply_floor(self, floor_y):
        openvr = self.openvr
        self.chap.revertWorkingCopy()
        ok, standing = self.chap.getWorkingStandingZeroPoseToRawTrackingPose()
        if not ok:
            raise RuntimeError("SteamVR has no standing origin yet")
        old_y = standing.m[1][3]
        standing.m[1][3] = float(floor_y)
        self.chap.setWorkingStandingZeroPoseToRawTrackingPose(standing)
        self.chap.setWorkingSetupStandingZeroPoseToRawTrackingPose(standing)
        seated_ok, seated = self.chap.getWorkingSeatedZeroPoseToRawTrackingPose()
        if seated_ok:
            seated.m[1][3] += float(floor_y) - old_y
            self.chap.setWorkingSeatedZeroPoseToRawTrackingPose(seated)
        size_ok, sx, sz = self.chap.getWorkingPlayAreaSize()
        if (not size_ok) or sx < 0.5 or sz < 0.5:
            self.chap.setWorkingPlayAreaSize(2.0, 2.0)
        if not self.chap.commitWorkingCopy(openvr.EChaperoneConfigFile_Live, False):
            raise RuntimeError("SteamVR refused to save the new floor")
        log("floor set: raw Y %.4f (was %.4f)" % (floor_y, old_y))

    def start_calibration(self):
        self.mode = "calibrate"
        self.still_since = None
        self.still_side = None
        self.candidate = None
        self.status = "Place a controller on the floor."
        self.dash_dirty = True
        self.ring_ready = None
        log("calibration started")

    def stop_calibration(self, message):
        self.mode = "menu"
        self.candidate = None
        self.still_since = None
        self.status = message
        self.dash_dirty = True
        self.ov.hideOverlay(self.ring)
        self.ring_ready = None
        self.refresh_floor_status()

    def finish_calibration(self, floor_y):
        try:
            self.apply_floor(floor_y)
        except Exception as e:
            log("apply floor failed: %s" % e)
            self.stop_calibration("Could not set the floor: %s" % e)
            return
        self.mode = "done"
        self.done_at = time.time()
        self.status = "Floor set."
        self.dash_dirty = True
        self.ov.hideOverlay(self.ring)
        self.refresh_floor_status()
        self.status = "Floor set. Headset is %.2f m above the floor." % (self.last_floor or 0.0)
        self.dash_dirty = True
        log(self.status)

    def place_ring(self, cand):
        openvr = self.openvr
        m = openvr.HmdMatrix34_t()
        # Lay the overlay on the floor: local XY becomes world XZ.
        m.m[0][0], m.m[0][1], m.m[0][2], m.m[0][3] = 1, 0, 0, cand["x"]
        m.m[1][0], m.m[1][1], m.m[1][2], m.m[1][3] = 0, 0, 1, cand["floor_y"] + 0.004
        m.m[2][0], m.m[2][1], m.m[2][2], m.m[2][3] = 0, -1, 0, cand["z"]
        self.ov.setOverlayTransformAbsolute(self.ring, openvr.TrackingUniverseRawAndUncalibrated, m)
        self.ov.showOverlay(self.ring)

    def render_dashboard(self):
        from PIL import Image, ImageDraw

        im = Image.new("RGBA", (DASH_W, DASH_H), (16, 18, 24, 255))
        d = ImageDraw.Draw(im)
        d.text((64, 42), "de-oculus", font=font(54), fill=(240, 240, 245, 255))
        d.text((64, 112), "Play space", font=font(28), fill=(160, 170, 190, 255))
        d.text((64, 168), self.status, font=font(26), fill=(210, 214, 224, 255))
        if self.mode == "calibrate":
            draw_button(d, BTN_CANCEL, "Cancel floor setup", (70, 36, 36, 255), (200, 90, 90, 255),
                        (255, 230, 230, 255), font(32))
            d.text((64, 400), "Put a controller on the floor and look toward it.",
                   font=font(24), fill=(180, 186, 200, 255))
            d.text((64, 440), "Hold still 5 seconds, or pull the other controller's trigger. B / Y cancels.",
                   font=font(24), fill=(180, 186, 200, 255))
        elif self.mode == "done":
            d.text((64, 400), "The floor is saved. You can close this and keep playing.",
                   font=font(24), fill=(180, 186, 200, 255))
        else:
            draw_button(d, BTN_SET, "Set Floor", (36, 92, 168, 255), (120, 180, 255, 255),
                        (255, 255, 255, 255), font(40))
            d.text((64, 400), "Like Meta: put a controller on the floor.", font=font(24), fill=(180, 186, 200, 255))
            d.text((64, 440), "The lowest point of the controller becomes the floor.",
                   font=font(24), fill=(180, 186, 200, 255))
        d.text((64, 590), "SteamVR menu  ·  de-oculus", font=font(20), fill=(110, 118, 132, 255))
        key = (self.mode, self.status)
        if key != self.dash_key:
            if not self.upload_dashboard(im):
                self.dash_dirty = True
                return
            self.upload_overlay(self.thumb, im.resize((256, 160)))
            self.dash_key = key
            self.dash_image = im
            self.hover_drawn = None
        self.dash_dirty = False
        self.apply_hover()

    def upload_dashboard(self, image):
        if self.dash_tex is None:
            return self.upload_overlay(self.dash, image)
        try:
            self.dash_tex.update(image.convert("RGBA").tobytes())
            if not self.dash_bound:
                self.dash_tex.bind(self.ov, self.openvr, self.dash)
                self.dash_bound = True
            return True
        except Exception as e:
            log("dashboard texture update failed: %s" % e)
            return False

    def apply_hover(self):
        # Highlight only rewrites the button rectangle in the live texture.
        if self.dash_tex is None or self.dash_image is None:
            self.hover_dirty = False
            return
        if self.hover == self.hover_drawn and not self.hover_dirty:
            return
        box = None
        if self.hover_drawn == "set" or self.hover == "set":
            box = BTN_SET
        elif self.hover_drawn == "cancel" or self.hover == "cancel":
            box = BTN_CANCEL
        if box is not None:
            patch = self.dash_image.crop(box).convert("RGBA")
            if self.hover in ("set", "cancel"):
                from PIL import ImageDraw
                draw = ImageDraw.Draw(patch)
                local = (0, 0, box[2] - box[0], box[3] - box[1])
                if self.hover == "set":
                    draw_button(draw, local, "Set Floor", (52, 118, 204, 255), (160, 210, 255, 255),
                                (255, 255, 255, 255), font(40))
                else:
                    draw_button(draw, local, "Cancel floor setup", (110, 48, 48, 255), (230, 120, 120, 255),
                                (255, 230, 230, 255), font(32))
            try:
                self.dash_tex.update(patch.tobytes(), box)
                if not self.dash_bound:
                    self.dash_tex.bind(self.ov, self.openvr, self.dash)
                    self.dash_bound = True
            except Exception as e:
                log("hover update failed: %s" % e)
                return
        self.hover_drawn = self.hover
        self.hover_dirty = False

    def upload_overlay(self, handle, image):
        # setOverlayRaw replaces the visible texture in place; SteamVR blanks the
        # panel for a frame while it does that. Call this only when the picture changes.
        buf, w, h = rgba_bytes(image)
        try:
            self.ov.setOverlayRaw(handle, buf, w, h, 4)
            return True
        except Exception as e:
            log("overlay upload failed: %s" % e)
            return False

    def render_ring(self, ready):
        from PIL import Image, ImageDraw

        if self.ring_ready is ready:
            return
        im = Image.new("RGBA", (RING_PX, RING_PX), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        color = (80, 220, 120, 230) if ready else (80, 170, 255, 210)
        d.ellipse((24, 24, RING_PX - 24, RING_PX - 24), outline=color, width=18)
        d.ellipse((RING_PX // 2 - 10, RING_PX // 2 - 10, RING_PX // 2 + 10, RING_PX // 2 + 10), fill=color)
        if self.upload_overlay(self.ring, im):
            self.ring_ready = ready

    def click(self, x, y):
        if self.mode == "calibrate":
            if in_box(x, y, BTN_CANCEL):
                self.stop_calibration("Floor setup cancelled.")
            return
        if in_box(x, y, BTN_SET):
            self.start_calibration()

    def cancel_pressed(self):
        # B / Y on either Touch controller.
        for i in range(self.openvr.k_unMaxTrackedDeviceCount):
            if self.vrs.getTrackedDeviceClass(i) != self.openvr.TrackedDeviceClass_Controller:
                continue
            try:
                ok, state = self.vrs.getControllerState(i)
            except Exception:
                continue
            if not ok:
                continue
            # Left Touch menu button is the natural back/cancel control.
            if state.ulButtonPressed & (1 << self.openvr.k_EButton_ApplicationMenu):
                return True
        return False

    def pump_system_events(self):
        ev = self.openvr.VREvent_t()
        while self.vrs.pollNextEvent(ev):
            if ev.eventType in (self.openvr.VREvent_Quit, self.openvr.VREvent_ProcessQuit):
                log("SteamVR asked the menu to quit (event %d)" % ev.eventType)
                try:
                    self.vrs.acknowledgeQuit_Exiting()
                except Exception:
                    pass
                self.quit = True
                return

    def pump_overlay_events(self, handle, width, height, clickable):
        ev = self.openvr.VREvent_t()
        while True:
            got, ev = self.ov.pollNextOverlayEvent(handle, ev)
            if not got:
                break
            if ev.eventType == self.openvr.VREvent_MouseMove and clickable:
                x, y = overlay_mouse_xy(ev, width, height)
                hover = None
                if self.mode == "calibrate" and in_box(x, y, BTN_CANCEL):
                    hover = "cancel"
                elif self.mode != "calibrate" and in_box(x, y, BTN_SET):
                    hover = "set"
                if hover != self.hover:
                    self.hover = hover
                    self.hover_dirty = True
            elif ev.eventType == self.openvr.VREvent_MouseButtonDown and clickable:
                if ev.data.mouse.button & self.openvr.VRMouseButton_Left:
                    x, y = overlay_mouse_xy(ev, width, height)
                    self.click(x, y)

    def tick_calibration(self):
        cand, message = self.sample_floor_candidate()
        self.candidate = cand
        if message != self.status:
            self.status = message
            self.dash_dirty = True
        if cand:
            self.place_ring(cand)
            self.render_ring(bool(cand.get("ready")))
        else:
            self.ov.hideOverlay(self.ring)
        other_trigger = self.other_trigger_pressed(None if not cand else cand["index"])
        confirm = False
        if cand and cand.get("ready"):
            if other_trigger:
                confirm = True
            elif cand.get("held", 0) >= AUTO_SET_S:
                confirm = True
        if confirm:
            self.finish_calibration(cand["floor_y"])
            return
        if self.mode == "calibrate" and self.cancel_pressed():
            self.stop_calibration("Floor setup cancelled.")
            return

    def run(self):
        last_status = 0
        while not self.quit:
            self.pump_system_events()
            if self.quit:
                break
            self.pump_overlay_events(self.dash, DASH_W, DASH_H, True)
            if self.mode == "calibrate":
                self.tick_calibration()
            elif self.mode == "done":
                if time.time() - self.done_at > 4:
                    self.stop_calibration(self.status)
                    self.mode = "menu"
            if self.dash_dirty:
                self.render_dashboard()
            elif self.hover_dirty:
                self.apply_hover()
            if self.mode == "menu" and time.time() - last_status > 2.0:
                self.refresh_floor_status()
                last_status = time.time()
            time.sleep(0.03)

    def shutdown(self):
        try:
            if self.ov:
                if self.ring:
                    self.ov.destroyOverlay(self.ring)
        except Exception:
            pass
        try:
            if self.dash_tex:
                self.dash_tex.close()
                self.dash_tex = None
        except Exception:
            pass
        try:
            self.openvr.shutdown()
        except Exception:
            pass


def wait_for_steamvr():
    import openvr

    last = None
    for _ in range(120):
        try:
            return openvr.init(openvr.VRApplication_Overlay)
        except Exception as e:
            last = e
            time.sleep(0.5)
    raise RuntimeError("SteamVR did not start: %s" % last)


def register_manifest():
    import openvr

    try:
        apps = openvr.VRApplications()
        apps.addApplicationManifest(MANIFEST_PATH, False)
        try:
            apps.identifyApplication(os.getpid(), APP_KEY)
        except Exception as e:
            log("identifyApplication: %s" % e)
        try:
            if apps.isApplicationInstalled(APP_KEY):
                apps.setApplicationAutoLaunch(APP_KEY, True)
        except Exception as e:
            log("auto-launch: %s" % e)
        log("registered dashboard app %s" % APP_KEY)
    except Exception as e:
        log("manifest registration failed: %s" % e)


def steamvr_still_running():
    import openvr

    try:
        openvr.init(openvr.VRApplication_Overlay)
        openvr.shutdown()
        return True
    except Exception:
        return False


def self_test():
    meshes = load_controller_meshes()
    assert meshes.get("left") and meshes.get("right"), "controller meshes missing"
    # Identity pose: lowest mesh Y should match the OBJ bounds (~ -4.4 cm).
    ident = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0))
    left = lowest_world_y(ident, meshes["left"])
    right = lowest_world_y(ident, meshes["right"])
    assert -0.05 < left < -0.03, left
    assert -0.05 < right < -0.03, right
    # Lift the controller 1.2 m: floor contact follows.
    lifted = ((1, 0, 0, 0), (0, 1, 0, 1.2), (0, 0, 1, 0))
    assert abs(lowest_world_y(lifted, meshes["left"]) - (left + 1.2)) < 1e-6
    print("self-test ok: left %.4f right %.4f verts %d/%d" % (
        left, right, len(meshes["left"]), len(meshes["right"])))


def main():
    if "--self-test" in sys.argv:
        self_test()
        return
    mutex = claim_instance()
    if mutex is None:
        return
    log("starting")
    try:
        import openvr  # noqa: F401
        from PIL import Image  # noqa: F401
    except ImportError:
        log("needs: py -m pip install openvr pillow")
        return
    try:
        while True:
            app = MenuApp()
            crashed = False
            try:
                app.connect()
                app.run()
            except Exception:
                crashed = True
                log(traceback.format_exc())
            finally:
                app.shutdown()
            # SteamVR sometimes sends Quit to overlay apps while the dashboard is
            # still starting. Stay up if the runtime is still there.
            if (app.quit or crashed) and steamvr_still_running():
                log("SteamVR is still running; reconnecting the menu")
                time.sleep(1.0)
                continue
            break
    finally:
        log("stopped")
        ctypes.windll.kernel32.CloseHandle(mutex)


if __name__ == "__main__":
    main()
