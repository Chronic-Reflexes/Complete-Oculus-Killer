# Capture SteamVR poses of the headset and both Touch controllers.
# Usage: python tools/analysis/controller_still_capture.py [seconds]
import csv, math, os, sys, time
import openvr

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.dirname(os.path.dirname(here))
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
drv = os.path.join(root, "driver", "deoculus")

vrs = openvr.init(openvr.VRApplication_Utility)
print("devices:")
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    print(" ", i, vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String),
          vrs.getStringTrackedDeviceProperty(i, openvr.Prop_ModelNumber_String))

poses = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 8)
for i in (0, 1, 2):
    p = poses[i]
    m = p.mDeviceToAbsoluteTracking
    v = math.sqrt(p.vVelocity.v[0] ** 2 + p.vVelocity.v[1] ** 2 + p.vVelocity.v[2] ** 2)
    print("now", i, "valid", p.bPoseIsValid, "xyz", round(m[0][3], 4), round(m[1][3], 4), round(m[2][3], 4),
          "speed_mm_s", round(1000 * v, 1))

for name, n in (("record_ctrl", int(secs)), ("record_head", int(secs))):
    p = os.path.join(drv, name)
    with open(p + ".tmp", "w") as f:
        f.write(str(n))
    os.replace(p + ".tmp", p)
time.sleep(1.3)

rows = []
t0 = time.perf_counter()
while time.perf_counter() - t0 < secs:
    t = time.perf_counter() - t0
    now = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 8)
    pred = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0.025, 8)
    rec = [t]
    for src in (now, pred):
        for i in (0, 1, 2):
            p = src[i]
            m = p.mDeviceToAbsoluteTracking
            rec += [int(p.bPoseIsValid), m[0][3], m[1][3], m[2][3],
                    p.vVelocity.v[0], p.vVelocity.v[1], p.vVelocity.v[2],
                    p.vAngularVelocity.v[0], p.vAngularVelocity.v[1], p.vAngularVelocity.v[2]]
    rec.append(int(time.perf_counter() * 1e6))
    rows.append(rec)
    time.sleep(0.002)
openvr.shutdown()

path = os.path.join(root, "recordings", "controller-still-check.csv")
hdr = ["t"]
for tag in ("now", "pred"):
    for name in ("h", "l", "r"):
        hdr += ["%s_%s_%s" % (tag, name, k) for k in ("valid", "x", "y", "z", "vx", "vy", "vz", "wx", "wy", "wz")]
hdr.append("host_us")
with open(path, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(hdr)
    w.writerows(rows)
print("samples", len(rows), "->", path)
