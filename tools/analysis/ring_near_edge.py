# Where the LED ring's near edge sits, versus the reported controller origin.
import json
import math
import openvr

def load_leds(side):
    path = r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side
    pts = json.load(open(path, encoding="utf-8"))["TrackedObject"]["ModelPoints"]
    return [pts[k][:3] for k in pts]

vrs = openvr.init(openvr.VRApplication_Utility)
idx = {}
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
    idx[serial] = i
poses = vrs.getDeviceToAbsoluteTrackingPose(
    openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount
)
openvr.shutdown()

def unpack(serial):
    m = poses[idx[serial]].mDeviceToAbsoluteTracking
    p = (m[0][3], m[1][3], m[2][3])
    # columns are device axes
    axes = [(m[0][c], m[1][c], m[2][c]) for c in range(3)]
    return p, axes

def world_from_local(p, axes, local):
    return tuple(p[k] + sum(axes[c][k] * local[c] for c in range(3)) for k in range(3))

def dist(a, b):
    return math.sqrt(sum((a[k] - b[k]) ** 2 for k in range(3)))

hp, hax = unpack("DEOCULUS-RIFTS-1")
# headset forward is -Z
fwd = tuple(-hax[2][k] for k in range(3))
print("headset origin", tuple(round(x, 4) for x in hp))

for serial, side in (("DEOCULUS-TOUCH-L", "left"), ("DEOCULUS-TOUCH-R", "right")):
    p, axes = unpack(serial)
    leds = load_leds(side)
    worlds = [world_from_local(p, axes, led) for led in leds]
    # distance from headset origin, and along headset forward
    best = min(range(len(worlds)), key=lambda i: dist(worlds[i], hp))
    along = []
    for wpos in worlds:
        d = tuple(wpos[k] - hp[k] for k in range(3))
        along.append(sum(d[k] * fwd[k] for k in range(3)))
    origin_along = sum((p[k] - hp[k]) * fwd[k] for k in range(3))
    print(side)
    print("  origin distance %.1f mm, along forward %.1f mm" % (1000 * dist(p, hp), 1000 * origin_along))
    print("  nearest LED distance %.1f mm, along forward %.1f mm" % (1000 * dist(worlds[best], hp), 1000 * min(along)))
    print("  origin is %.1f mm farther along forward than the nearest LED" % (1000 * (origin_along - min(along))))
    print("  controller +Y", tuple(round(x, 3) for x in axes[1]))
