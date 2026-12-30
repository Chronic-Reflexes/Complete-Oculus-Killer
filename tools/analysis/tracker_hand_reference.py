# Compare the Rift triangle (headset, left, right) with Vive trackers.
# One tracker is on the headset; the other two are held with the controllers.
# Lighthouse and Rift do not share a frame, so only distances within each
# system are compared. Trackers are matched to devices by motion correlation.
import math
import time
import openvr

DURATION = 4.0

vrs = openvr.init(openvr.VRApplication_Utility)
rift = {}
trackers = {}
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
    if serial == "DEOCULUS-RIFTS-1":
        rift["head"] = i
    elif serial == "DEOCULUS-TOUCH-L":
        rift["left"] = i
    elif serial == "DEOCULUS-TOUCH-R":
        rift["right"] = i
    elif serial.startswith("LHR-"):
        trackers[serial] = i

print("rift", rift)
print("trackers", trackers)
need = [k for k in ("head", "left", "right") if k not in rift]
if need or len(trackers) < 2:
    print("missing rift", need, "tracker count", len(trackers))
    openvr.shutdown()
    raise SystemExit(1)

names = list(rift.keys()) + list(trackers.keys())
index = {}
index.update(rift)
index.update(trackers)

samples = []
t0 = time.perf_counter()
while time.perf_counter() - t0 < DURATION:
    poses = vrs.getDeviceToAbsoluteTrackingPose(
        openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount
    )
    row = {}
    ok = True
    for name, i in index.items():
        p = poses[i]
        if not p.bPoseIsValid:
            ok = False
            break
        m = p.mDeviceToAbsoluteTracking
        row[name] = (m[0][3], m[1][3], m[2][3])
    if ok:
        samples.append(row)
    time.sleep(0.008)
openvr.shutdown()
print("samples", len(samples), "over %.2f s" % DURATION)
if len(samples) < 20:
    raise SystemExit(1)


def dist(a, b):
    return math.sqrt(sum((a[k] - b[k]) ** 2 for k in range(3)))


def span_mm(name):
    pts = [s[name] for s in samples]
    return tuple(1000 * (max(p[k] for p in pts) - min(p[k] for p in pts)) for k in range(3))


def series(name_a, name_b):
    return [dist(s[name_a], s[name_b]) for s in samples]


def stats(xs):
    n = len(xs)
    mu = sum(xs) / n
    var = sum((x - mu) ** 2 for x in xs) / n
    return mu, math.sqrt(var)


def corr(a, b):
    # Correlation of successive position deltas. Still devices score ~0.
    da, db = [], []
    for i in range(1, len(samples)):
        da.append(tuple(samples[i][a][k] - samples[i - 1][a][k] for k in range(3)))
        db.append(tuple(samples[i][b][k] - samples[i - 1][b][k] for k in range(3)))
    num = sum(da[i][k] * db[i][k] for i in range(len(da)) for k in range(3))
    na = math.sqrt(sum(v[k] ** 2 for v in da for k in range(3)))
    nb = math.sqrt(sum(v[k] ** 2 for v in db for k in range(3)))
    if na < 1e-6 or nb < 1e-6:
        return 0.0
    return num / (na * nb)


print("--- span mm (x, y, z) ---")
for name in names:
    print(" ", name, tuple(round(x, 1) for x in span_mm(name)))

print("--- rift distances (same frame) ---")
rift_edges = (("head", "left"), ("head", "right"), ("left", "right"))
rift_len = {}
for a, b in rift_edges:
    mu, sd = stats(series(a, b))
    rift_len[(a, b)] = mu
    print("  %s -> %s  %.1f mm  sd %.1f" % (a, b, 1000 * mu, 1000 * sd))

serials = list(trackers.keys())
print("--- tracker distances (lighthouse frame) ---")
trk_len = {}
for i in range(len(serials)):
    for j in range(i + 1, len(serials)):
        mu, sd = stats(series(serials[i], serials[j]))
        trk_len[(serials[i], serials[j])] = mu
        print("  %s -> %s  %.1f mm  sd %.1f" % (serials[i], serials[j], 1000 * mu, 1000 * sd))

print("--- motion correlation (tracker vs rift device) ---")
best = {}
for dev in ("head", "left", "right"):
    scores = []
    for serial in serials:
        c = corr(dev, serial)
        scores.append((c, serial))
        print("  %s vs %s  %.3f" % (dev, serial, c))
    scores.sort(reverse=True)
    best[dev] = scores[0]

print("--- assignment (highest correlation) ---")
used = {}
for dev, (c, serial) in best.items():
    flag = ""
    if serial in used:
        flag = "  CONFLICT with %s" % used[serial]
    else:
        used[serial] = dev
    print("  %s <- %s  corr %.3f%s" % (dev, serial, c, flag))

# If each rift device has a unique tracker, compare that edge to the rift edge.
assigned = {}
seen = set()
ok_assign = True
for dev, (c, serial) in best.items():
    if c < 0.4 or serial in seen:
        ok_assign = False
    seen.add(serial)
    assigned[dev] = serial

if ok_assign and len(assigned) == 3:
    print("--- matched distance error (rift minus trackers) ---")
    pairs = (("head", "left"), ("head", "right"), ("left", "right"))
    for a, b in pairs:
        ta, tb = assigned[a], assigned[b]
        key = (ta, tb) if (ta, tb) in trk_len else (tb, ta)
        delta = rift_len[(a, b)] - trk_len[key]
        print("  %s-%s  rift %.1f mm  trackers %.1f mm  delta %+.1f mm" % (
            a, b, 1000 * rift_len[(a, b)], 1000 * trk_len[key], 1000 * delta))
else:
    print("assignment weak (hold still was too still, or two devices matched one tracker)")
    print("compare the two triangles by eye from the distances above")
