# Average a short still sample: Rift spacing vs the two Vive trackers.
import math
import time
import openvr

vrs = openvr.init(openvr.VRApplication_Utility)
want = {
    "DEOCULUS-RIFTS-1": "head",
    "DEOCULUS-TOUCH-L": "left",
    "DEOCULUS-TOUCH-R": "right",
    "LHR-67F62CCE": "tracker_a",
    "LHR-CF70C670": "tracker_b",
}
idx = {}
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
    if serial in want:
        idx[want[serial]] = i
print("devices", idx)
missing = [k for k in ("head", "left", "right", "tracker_a", "tracker_b") if k not in idx]
if missing:
    print("missing", missing)
    openvr.shutdown()
    raise SystemExit(1)

samples = []
t0 = time.perf_counter()
while time.perf_counter() - t0 < 2.0:
    poses = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseRawAndUncalibrated, 0, 8)
    row = {}
    ok = True
    for name, i in idx.items():
        p = poses[i]
        if not p.bPoseIsValid:
            ok = False
            break
        m = p.mDeviceToAbsoluteTracking
        row[name] = (
            (m[0][3], m[1][3], m[2][3]),
            ((m[0][0], m[1][0], m[2][0]), (m[0][1], m[1][1], m[2][1]), (m[0][2], m[1][2], m[2][2])),
        )
    if ok:
        samples.append(row)
    time.sleep(0.01)
openvr.shutdown()
print("samples", len(samples))


def mean_pos(name):
    n = len(samples)
    return tuple(sum(s[name][0][k] for s in samples) / n for k in range(3))


def dist(a, b):
    return math.sqrt(sum((a[k] - b[k]) ** 2 for k in range(3)))


def span(name):
    pts = [s[name][0] for s in samples]
    return tuple(1000 * (max(p[k] for p in pts) - min(p[k] for p in pts)) for k in range(3))


h, l, r = mean_pos("head"), mean_pos("left"), mean_pos("right")
ta, tb = mean_pos("tracker_a"), mean_pos("tracker_b")
print("span mm head", tuple(round(x, 2) for x in span("head")))
print("span mm left", tuple(round(x, 2) for x in span("left")))
print("span mm right", tuple(round(x, 2) for x in span("right")))
print("span mm tracker_a", tuple(round(x, 2) for x in span("tracker_a")))
print("span mm tracker_b", tuple(round(x, 2) for x in span("tracker_b")))
print("headset->left  %.3f m  dy %.3f" % (dist(h, l), l[1] - h[1]))
print("headset->right %.3f m  dy %.3f" % (dist(h, r), r[1] - h[1]))
print("left->right    %.3f m" % dist(l, r))
print("tracker_a->tracker_b %.3f m  dy %.3f" % (dist(ta, tb), tb[1] - ta[1]))
# controller position in the headset frame: columns of R are device axes
R = samples[-1]["head"][1]
def head_frame(p):
    d = tuple(p[k] - h[k] for k in range(3))
    return tuple(sum(R[c][k] * d[k] for k in range(3)) for c in range(3))
print("left in headset frame m", tuple(round(x, 3) for x in head_frame(l)))
print("right in headset frame m", tuple(round(x, 3) for x in head_frame(r)))
print("mean xyz head ", tuple(round(x, 4) for x in h))
print("mean xyz left ", tuple(round(x, 4) for x in l))
print("mean xyz right", tuple(round(x, 4) for x in r))
print("mean xyz trk a", tuple(round(x, 4) for x in ta))
print("mean xyz trk b", tuple(round(x, 4) for x in tb))
