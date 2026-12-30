# List connected SteamVR devices in raw tracking space.
import math
import openvr

vrs = openvr.init(openvr.VRApplication_Utility)
poses = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount)
print("idx class connected serial model valid x y z")
for i in range(openvr.k_unMaxTrackedDeviceCount):
    connected = vrs.isTrackedDeviceConnected(i)
    cls = vrs.getTrackedDeviceClass(i)
    if not connected and cls == 0:
        continue
    serial = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String) if connected else ""
    model = vrs.getStringTrackedDeviceProperty(i, openvr.Prop_ModelNumber_String) if connected else ""
    p = poses[i]
    m = p.mDeviceToAbsoluteTracking
    print("%d class %d connected %d %s | %s | valid %d  %.4f %.4f %.4f" % (
        i, cls, int(connected), serial, model, int(p.bPoseIsValid), m[0][3], m[1][3], m[2][3]))
openvr.shutdown()
