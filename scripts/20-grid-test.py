# de-oculus: a large FLAT grid of straight lines, fixed in the world in front of you.
# On a correctly set up headset every line stays perfectly straight wherever you look
# and however you turn your head - unlike SteamVR's dashboard, which is curved.
# Run with SteamVR + the de-oculus driver running:
#   python scripts/20-grid-test.py          (grid 1.2 m away)
#   python scripts/20-grid-test.py 3        (grid 3 m away)
#   python scripts/20-grid-test.py 1.2 lock  (grid fixed to the HEADSET instead of the world - for
#                                     comparing through-the-lens photos between Meta and de-oculus)
# Keys (in this console): Enter = move the grid in front of you again, q = quit.
import math, msvcrt, os, sys, time
import openvr
from PIL import Image, ImageDraw

dist = float(sys.argv[1]) if len(sys.argv) > 1 else 1.2
headlocked = len(sys.argv) > 2 and sys.argv[2].lower().startswith("lock")
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
png = os.path.join(here, "diagnostics", "grid.png")
os.makedirs(os.path.dirname(png), exist_ok=True)

N = 2048
im = Image.new("RGBA", (N, N), (20, 20, 28, 235))
d = ImageDraw.Draw(im)
cells = 16
for i in range(cells + 1):
    p = round(i * (N - 1) / cells)
    w = 6 if i % 4 == 0 else 3
    col = (255, 255, 255, 255) if i != cells // 2 else (255, 80, 80, 255)
    d.line((p, 0, p, N), fill=col, width=w)
    d.line((0, p, N, p), fill=col, width=w)
d.ellipse((N / 2 - 14, N / 2 - 14, N / 2 + 14, N / 2 + 14), fill=(255, 80, 80, 255))
im.save(png)

def mat34(R, t):
    m = openvr.HmdMatrix34_t()
    for i in range(3):
        for j in range(3):
            m.m[i][j] = R[i][j]
        m.m[i][3] = t[i]
    return m

vrs = openvr.init(openvr.VRApplication_Overlay)
ov = openvr.VROverlay()
h = ov.createOverlay("deoculus.test.grid", "flat grid")
ov.setOverlayFromFile(h, png)
width = 2.0 * dist * math.tan(math.radians(50))  # covers about +-50 degrees
ov.setOverlayWidthInMeters(h, width)

def place_headlocked():
    R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    ov.setOverlayTransformTrackedDeviceRelative(h, openvr.k_unTrackedDeviceIndex_Hmd, mat34(R, (0, 0, -dist)))
    ov.showOverlay(h)
    print(f"grid fixed to the headset, {dist:.1f} m in front, {width:.1f} m wide")

def place():
    if headlocked:
        return place_headlocked()
    pose = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 1)[0]
    m = pose.mDeviceToAbsoluteTracking
    pos = (m[0][3], m[1][3], m[2][3])
    fwd = (-m[0][2], -m[1][2], -m[2][2])
    yaw = math.atan2(-fwd[0], -fwd[2])
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]  # level, facing you
    t = (pos[0] - sy * dist, pos[1], pos[2] - cy * dist)
    ov.setOverlayTransformAbsolute(h, openvr.TrackingUniverseStanding, mat34(R, t))
    ov.showOverlay(h)
    print(f"grid placed {dist:.1f} m in front of you, {width:.1f} m wide (red lines = where you were looking)")

time.sleep(0.5)
place()
print("Look around the grid. Every line should stay straight. Enter = re-place, q = quit.")
try:
    while True:
        if msvcrt.kbhit():
            k = msvcrt.getwch()
            if k in ("q", "Q"):
                break
            if k in ("\r", "\n"):
                place()
        time.sleep(0.05)
finally:
    ov.destroyOverlay(h)
    openvr.shutdown()
