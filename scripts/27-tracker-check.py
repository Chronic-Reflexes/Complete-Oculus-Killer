# de-oculus: check the headset's tracking against a Vive tracker fixed to the headset.
#
# A Vive tracker is tracked by the base stations, independently of de-oculus. Fasten one firmly to
# the headset (strap, tape, velcro: it must not wobble), and the two should move as one rigid
# object. Whatever the de-oculus head pose does that the tracker doesn't - lag, overshoot after a
# stop, a correction a moment later, a sideways sway while turning - is a de-oculus error.
#
# Run with SteamVR + de-oculus + the tracker running (Space Calibrator alignment as usual), headset
# on your head, tracker fixed to it:
#   python scripts/27-tracker-check.py [seconds]        (default 30; starts after a 15 s countdown)
# Then move like you normally would when you see the problem (leans and sharp stops, head shakes).
# Writes tracker-check.csv to recordings\, and the driver writes driver\deoculus\slam\pipeline.csv
# (every stage of head tracking) for the same stretch.
import csv, math, os, sys, time
import openvr

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
PRED = 0.025  # also record the poses SteamVR predicts ~one frame + display delay ahead

vrs = openvr.init(openvr.VRApplication_Utility)
tracker = None
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if vrs.getTrackedDeviceClass(i) == openvr.TrackedDeviceClass_GenericTracker and vrs.isTrackedDeviceConnected(i):
        tracker = i
        break
if tracker is None:
    print("No Vive tracker found - turn one on and make sure SteamVR shows it.")
    sys.exit(1)
print("Tracker: device %d (%s)" % (tracker, vrs.getStringTrackedDeviceProperty(tracker, openvr.Prop_SerialNumber_String)))


def mat(p):
    m = p.mDeviceToAbsoluteTracking
    return [[m[r][c] for c in range(4)] for r in range(3)]


rows = []
print("Put the headset on - recording %.0f s starts in 15 s." % secs)
for left in range(15, 0, -1):
    print("  %d..." % left, flush=True)
    time.sleep(1)
# ask the driver to record its whole head-tracking pipeline for the same stretch
trig = os.path.join(here, "driver", "deoculus", "record_pipeline")
try:
    with open(trig + ".tmp", "w") as f:
        f.write(str(int(secs) + 3))
    os.replace(trig + ".tmp", trig)
    time.sleep(1.2)  # the driver checks for it once a second
except OSError:
    pass
print("RECORDING - slides left/right and forward/back without turning, nods, turns, hard leans with sharp stops")
t0 = time.perf_counter()
while time.perf_counter() - t0 < secs:
    t = time.perf_counter() - t0
    now = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount)
    pred = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, PRED, openvr.k_unMaxTrackedDeviceCount)
    h, k, hp, kp = now[0], now[tracker], pred[0], pred[tracker]
    if h.bPoseIsValid and k.bPoseIsValid:
        rows.append([t] + sum(mat(h), []) + sum(mat(k), []) + sum(mat(hp), []) + sum(mat(kp), []) + [int(time.perf_counter() * 1e6)])
    time.sleep(0.002)
openvr.shutdown()

path = os.path.join(here, "recordings", "tracker-check.csv")
with open(path, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t"] + ["%s%d%d" % (n, r, c) for n in ("h", "k", "hp", "kp") for r in range(3) for c in range(4)] + ["host_us"])
    w.writerows(rows)
print("%d samples -> %s" % (len(rows), path))
