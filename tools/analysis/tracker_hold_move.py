# 20 s raw-pose capture. Splits still vs moving, matches each Vive tracker
# to a Rift device by motion, and compares distances inside each frame.
import math
import time
import openvr

DURATION = 20.0
STILL_SPEED = 0.04  # m/s, all three Rift devices under this counts as still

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

index = {}
index.update(rift)
index.update(trackers)
serials = list(trackers.keys())

samples = []
t0 = time.perf_counter()
while time.perf_counter() - t0 < DURATION:
    now = time.perf_counter() - t0
    poses = vrs.getDeviceToAbsoluteTrackingPose(
        openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount
    )
    row = {"t": now}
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
if len(samples) < 50:
    raise SystemExit(1)


def dist(a, b):
    return math.sqrt(sum((a[k] - b[k]) ** 2 for k in range(3)))


def speed_at(i, name):
    dt = samples[i]["t"] - samples[i - 1]["t"]
    if dt <= 1e-4:
        return 0.0
    return dist(samples[i][name], samples[i - 1][name]) / dt


still = []
moving = []
for i in range(1, len(samples)):
    sp = {dev: speed_at(i, dev) for dev in ("head", "left", "right")}
    samples[i]["sp"] = sp
    if max(sp.values()) < STILL_SPEED:
        still.append(samples[i])
    else:
        moving.append(samples[i])


def span_mm(rows, name):
    if not rows:
        return (0.0, 0.0, 0.0)
    return tuple(1000 * (max(r[name][k] for r in rows) - min(r[name][k] for r in rows)) for k in range(3))


def stats(xs):
    n = len(xs)
    mu = sum(xs) / n
    var = sum((x - mu) ** 2 for x in xs) / n
    return mu, math.sqrt(var)


def edge_stats(rows, a, b):
    return stats([dist(r[a], r[b]) for r in rows])


def corr(rows, a, b):
    if len(rows) < 5:
        return 0.0
    num = na = nb = 0.0
    prev = rows[0]
    for r in rows[1:]:
        dt = r["t"] - prev["t"]
        if dt <= 1e-4 or dt > 0.05:
            prev = r
            continue
        da = tuple((r[a][k] - prev[a][k]) / dt for k in range(3))
        db = tuple((r[b][k] - prev[b][k]) / dt for k in range(3))
        num += sum(da[k] * db[k] for k in range(3))
        na += sum(v * v for v in da)
        nb += sum(v * v for v in db)
        prev = r
    if na < 1e-8 or nb < 1e-8:
        return 0.0
    return num / math.sqrt(na * nb)


def assign(rows):
    scores = {}
    for dev in ("head", "left", "right"):
        scores[dev] = sorted(((corr(rows, dev, s), s) for s in serials), reverse=True)
    print("  correlations")
    for dev in ("head", "left", "right"):
        for c, s in scores[dev]:
            print("    %s vs %s  %.3f" % (dev, s, c))
    # Greedy unique match, highest correlation first.
    pairs = []
    for dev in ("head", "left", "right"):
        for c, s in scores[dev]:
            pairs.append((c, dev, s))
    pairs.sort(reverse=True)
    used_dev, used_ser, chosen = set(), set(), {}
    for c, dev, s in pairs:
        if dev in used_dev or s in used_ser:
            continue
        chosen[dev] = (s, c)
        used_dev.add(dev)
        used_ser.add(s)
    return chosen


def report(label, rows, chosen):
    print("--- %s  n=%d ---" % (label, len(rows)))
    if len(rows) < 10:
        print("  too few samples")
        return
    t_span = rows[-1]["t"] - rows[0]["t"]
    print("  time %.2f-%.2f s (%.2f s)" % (rows[0]["t"], rows[-1]["t"], t_span))
    for name in ("head", "left", "right"):
        print("  span mm %s %s" % (name, tuple(round(x, 1) for x in span_mm(rows, name))))
    for s in serials:
        print("  span mm %s %s" % (s, tuple(round(x, 1) for x in span_mm(rows, s))))
    edges = (("head", "left"), ("head", "right"), ("left", "right"))
    rift_len = {}
    print("  rift")
    for a, b in edges:
        mu, sd = edge_stats(rows, a, b)
        rift_len[(a, b)] = mu
        print("    %s -> %s  %.1f mm  sd %.1f" % (a, b, 1000 * mu, 1000 * sd))
    trk_len = {}
    print("  trackers")
    for i in range(len(serials)):
        for j in range(i + 1, len(serials)):
            mu, sd = edge_stats(rows, serials[i], serials[j])
            trk_len[(serials[i], serials[j])] = mu
            print("    %s -> %s  %.1f mm  sd %.1f" % (serials[i], serials[j], 1000 * mu, 1000 * sd))
    if len(chosen) < 3:
        print("  no full assignment")
        return
    print("  matched rift minus trackers")
    for a, b in edges:
        ta, tb = chosen[a][0], chosen[b][0]
        key = (ta, tb) if (ta, tb) in trk_len else (tb, ta)
        delta = rift_len[(a, b)] - trk_len[key]
        print("    %s-%s  rift %.1f  trackers %.1f  delta %+.1f mm" % (
            a, b, 1000 * rift_len[(a, b)], 1000 * trk_len[key], 1000 * delta))


print("still samples", len(still), "moving samples", len(moving))
print("--- assignment from moving samples ---")
chosen = assign(moving if len(moving) >= 30 else samples)
for dev in ("head", "left", "right"):
    if dev in chosen:
        s, c = chosen[dev]
        print("  %s <- %s  corr %.3f" % (dev, s, c))
report("STATIONARY", still, chosen)
report("MOVING", moving, chosen)
