# de-oculus: find the camera-vs-IMU time offset for camera tracking, using a Vive tracker.
#
# Camera tracking (Basalt) needs to know exactly when each camera picture was taken relative to
# the motion sensor. If that is off, head position lags, moves too far and drifts. This tries
# several offsets in turn ("camera_time_offset_ms" in tuning.json; camera tracking restarts on
# each change) and records the headset against a Vive tracker fastened to it, as in
# 27-tracker-check.py.
#
# Run with SteamVR + de-oculus + the tracker running, headset on, tracker fixed to the front of
# the headset:  python scripts/28-camera-timing-sweep.py
# Keep moving the whole time (~3 minutes): slides left/right and forward/back, nods, turns, leans
# with sharp stops. Writes timing-sweep.csv; tuning.json gets back its original value at the end.
import csv, json, os, sys, time
import openvr

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
tuning = os.path.join(here, "driver", "deoculus", "tuning.json")
OFFSETS = [10, 0, -10, -5, -15, 5, -10, 0]  # repeats so differences in movement average out
SETTLE, RECORD, PRED = 8.0, 20.0, 0.025


def set_offset(v):
    with open(tuning) as f:
        d = json.load(f)
    d["camera_time_offset_ms"] = v
    tmp = tuning + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=2)
    os.replace(tmp, tuning)


with open(tuning) as f:
    original = json.load(f).get("camera_time_offset_ms", 0)

vrs = openvr.init(openvr.VRApplication_Utility)
tracker = None
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if vrs.getTrackedDeviceClass(i) == openvr.TrackedDeviceClass_GenericTracker and vrs.isTrackedDeviceConnected(i):
        tracker = i
        break
if tracker is None:
    print("No Vive tracker found - turn one on and make sure SteamVR shows it.")
    sys.exit(1)


def mat(p):
    m = p.mDeviceToAbsoluteTracking
    return [m[r][c] for r in range(3) for c in range(4)]


print("Put the headset on - starting in 15 s. Then keep moving until it says DONE (~%d s)."
      % (len(OFFSETS) * (SETTLE + RECORD)))
for left in range(15, 0, -1):
    print("  %d..." % left, flush=True)
    time.sleep(1)
rows = []
try:
    for n, off in enumerate(OFFSETS):
        set_offset(off)
        print("[%d/%d] offset %+d ms - keep moving (settling)..." % (n + 1, len(OFFSETS), off), flush=True)
        time.sleep(SETTLE)
        print("        recording...", flush=True)
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < RECORD:
            t = time.perf_counter() - t0
            now = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount)
            pred = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, PRED, openvr.k_unMaxTrackedDeviceCount)
            h, k = now[0], now[tracker]
            if h.bPoseIsValid and k.bPoseIsValid:
                rows.append([off, t] + mat(h) + mat(k) + mat(pred[0]) + mat(pred[tracker]))
            time.sleep(0.002)
finally:
    set_offset(original)
    openvr.shutdown()
print("DONE - camera_time_offset_ms set back to %s" % original)
path = os.path.join(here, "recordings", "timing-sweep.csv")
with open(path, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["offset_ms", "t"] + ["%s%d%d" % (n, r, c) for n in ("h", "k", "hp", "kp") for r in range(3) for c in range(4)])
    w.writerows(rows)
print("%d samples -> %s" % (len(rows), path))
