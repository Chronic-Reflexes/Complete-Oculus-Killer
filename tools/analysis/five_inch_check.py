# Still sample: headset-to-controller distance against the ~5 inch placement.
import math
import time
import openvr

vrs = openvr.init(openvr.VRApplication_Utility)
idx = {}
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
    idx[serial] = i

samples = []
t0 = time.perf_counter()
while time.perf_counter() - t0 < 2.0:
    raw = vrs.getDeviceToAbsoluteTrackingPose(
        openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount
    )
    stand = vrs.getDeviceToAbsoluteTrackingPose(
        openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount
    )
    row = {"raw": {}, "stand": {}}
    ok = True
    for serial, i in idx.items():
        for key, poses in (("raw", raw), ("stand", stand)):
            p = poses[i]
            if not p.bPoseIsValid:
                ok = False
                break
            m = p.mDeviceToAbsoluteTracking
            row[key][serial] = {
                "p": (m[0][3], m[1][3], m[2][3]),
                "R": ((m[0][0], m[1][0], m[2][0]), (m[0][1], m[1][1], m[2][1]), (m[0][2], m[1][2], m[2][2])),
            }
        if not ok:
            break
    if ok:
        samples.append(row)
    time.sleep(0.01)
openvr.shutdown()
print("samples", len(samples))


def mean_p(universe, serial):
    n = len(samples)
    return tuple(sum(s[universe][serial]["p"][k] for s in samples) / n for k in range(3))


def dist(a, b):
    return math.sqrt(sum((a[k] - b[k]) ** 2 for k in range(3)))


def span_mm(universe, serial):
    pts = [s[universe][serial]["p"] for s in samples]
    return tuple(1000 * (max(p[k] for p in pts) - min(p[k] for p in pts)) for k in range(3))


head = "DEOCULUS-RIFTS-1"
left = "DEOCULUS-TOUCH-L"
right = "DEOCULUS-TOUCH-R"
trackers = [s for s in idx if s.startswith("LHR-")]

for universe in ("raw", "stand"):
    print("===", universe, "===")
    h, l, r = mean_p(universe, head), mean_p(universe, left), mean_p(universe, right)
    print("span mm head", tuple(round(x, 1) for x in span_mm(universe, head)))
    print("span mm left", tuple(round(x, 1) for x in span_mm(universe, left)))
    print("span mm right", tuple(round(x, 1) for x in span_mm(universe, right)))
    print("headset->left  %.1f mm (%.2f in)" % (1000 * dist(h, l), dist(h, l) / 0.0254))
    print("headset->right %.1f mm (%.2f in)" % (1000 * dist(h, r), dist(h, r) / 0.0254))
    print("left->right    %.1f mm (%.2f in)" % (1000 * dist(l, r), dist(l, r) / 0.0254))
    R = samples[-1][universe][head]["R"]

    def head_frame(p):
        d = tuple(p[k] - h[k] for k in range(3))
        return tuple(sum(R[c][k] * d[k] for k in range(3)) for c in range(3))

    print("left in headset frame mm", tuple(round(1000 * x, 1) for x in head_frame(l)))
    print("right in headset frame mm", tuple(round(1000 * x, 1) for x in head_frame(r)))
    print("mean head", tuple(round(x, 4) for x in h))
    print("mean left", tuple(round(x, 4) for x in l))
    print("mean right", tuple(round(x, 4) for x in r))
    for s in trackers:
        print("span mm", s, tuple(round(x, 1) for x in span_mm(universe, s)), "pos", tuple(round(x, 4) for x in mean_p(universe, s)))
    for i in range(len(trackers)):
        for j in range(i + 1, len(trackers)):
            a, b = mean_p(universe, trackers[i]), mean_p(universe, trackers[j])
            print("  %s -> %s  %.1f mm  dy %+.1f mm" % (trackers[i], trackers[j], 1000 * dist(a, b), 1000 * (b[1] - a[1])))
