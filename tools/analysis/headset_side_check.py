import openvr

vrs = openvr.init(openvr.VRApplication_Utility)
poses = vrs.getDeviceToAbsoluteTrackingPose(
    openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount
)
want = {}
for i in range(openvr.k_unMaxTrackedDeviceCount):
    if not vrs.isTrackedDeviceConnected(i):
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
    if serial in ("DEOCULUS-RIFTS-1", "DEOCULUS-TOUCH-L", "DEOCULUS-TOUCH-R"):
        want[serial] = i

def pose(serial):
    m = poses[want[serial]].mDeviceToAbsoluteTracking
    p = (m[0][3], m[1][3], m[2][3])
    # columns are device axes in the tracking frame
    axes = tuple((m[0][c], m[1][c], m[2][c]) for c in range(3))
    return p, axes

hp, hax = pose("DEOCULUS-RIFTS-1")
print("headset +X (right)", tuple(round(x, 3) for x in hax[0]))
print("headset +Y (up)   ", tuple(round(x, 3) for x in hax[1]))
print("headset +Z (back) ", tuple(round(x, 3) for x in hax[2]))
for name in ("DEOCULUS-TOUCH-L", "DEOCULUS-TOUCH-R"):
    p, ax = pose(name)
    d = tuple(p[k] - hp[k] for k in range(3))
    local = tuple(sum(hax[c][k] * d[k] for k in range(3)) for c in range(3))
    print(name, "local mm", tuple(round(1000 * x, 1) for x in local))
    print("  controller +Y", tuple(round(x, 3) for x in ax[1]), "+Z", tuple(round(x, 3) for x in ax[2]))
openvr.shutdown()
