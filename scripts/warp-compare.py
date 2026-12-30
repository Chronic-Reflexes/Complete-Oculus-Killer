# de-oculus: record the same space drag on de-oculus and on Meta, to compare them. Changes no settings.
#   python warp-compare.py          (run it once on each; files are named after the headset driver)
# Same world, same avatar. 10 s to get ready, then:
#   1 beep  (5 s):  hold the headset and controllers still
#   2 beeps (10 s): lean forward and back
#   3 beeps (15 s): space drag forward and back, at your normal speed
# A long low beep means it's finished.
import csv, os, sys, time
import openvr

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARTS = [("still", 5.0), ("lean", 10.0), ("spacedrag", 15.0)]
SCALE = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0  # (for testing the script)
try:
    import winsound
except ImportError:
    winsound = None


def beep(n, hz=1000, ms=120):
    if winsound:
        for _ in range(n):
            winsound.Beep(hz, ms)
            time.sleep(0.06)


def m34(m):
    return [m[r][c] for r in range(3) for c in range(4)]


def main():
    openvr.init(openvr.VRApplication_Overlay)
    rows, frames, info = [], {}, []
    try:
        vrs, comp = openvr.VRSystem(), openvr.VRCompositor()

        def prop(fn, p):
            try:
                return fn(0, p)
            except Exception as e:
                return "(%s)" % type(e).__name__

        system = str(prop(vrs.getStringTrackedDeviceProperty, openvr.Prop_TrackingSystemName_String))
        tag = "".join(c for c in system if c.isalnum()) or "unknown"
        info.append("system = %s" % system)
        info.append("vsync_to_photons = %s" % prop(vrs.getFloatTrackedDeviceProperty, openvr.Prop_SecondsFromVsyncToPhotons_Float))
        info.append("refresh = %s" % prop(vrs.getFloatTrackedDeviceProperty, openvr.Prop_DisplayFrequency_Float))
        info.append("ipd = %s" % prop(vrs.getFloatTrackedDeviceProperty, openvr.Prop_UserIpdMeters_Float))
        info.append("render size = %s" % (tuple(vrs.getRecommendedRenderTargetSize()),))
        for name, eye in (("left", openvr.Eye_Left), ("right", openvr.Eye_Right)):
            info.append("projection %s = %s" % (name, tuple(vrs.getProjectionRaw(eye))))
            info.append("eye to head %s = %s" % (name, m34(vrs.getEyeToHeadTransform(eye))))
        print("Headset driver: %s. Get ready - starting in 10 s." % system)
        time.sleep(10.0 * SCALE)
        for k, (part, secs) in enumerate(PARTS):
            print("->", part, flush=True)
            beep(k + 1)
            L = vrs.getTrackedDeviceIndexForControllerRole(openvr.TrackedControllerRole_LeftHand)
            R = vrs.getTrackedDeviceIndexForControllerRole(openvr.TrackedControllerRole_RightHand)
            end = time.perf_counter() + secs * SCALE
            while time.perf_counter() < end:
                p = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseRawAndUncalibrated, 0, openvr.k_unMaxTrackedDeviceCount)
                now = int(time.perf_counter() * 1e6)
                z = vrs.getRawZeroPoseToStandingAbsoluteTrackingPose()
                row = [part, now] + m34(p[0].mDeviceToAbsoluteTracking) + m34(z)
                for i in (L, R):
                    if i < openvr.k_unMaxTrackedDeviceCount and p[i].bPoseIsValid:
                        q = p[i]
                        row += [int(q.eTrackingResult)] + m34(q.mDeviceToAbsoluteTracking) + [q.vVelocity[a] for a in range(3)]
                    else:
                        row += [0] + [0.0] * 15
                rows.append(row)
                ok, t = comp.getFrameTiming(0)
                if ok:
                    frames[t.m_nFrameIndex] = [part, now, t.m_nFrameIndex, t.m_nNumFramePresents, t.m_nNumDroppedFrames,
                                               t.m_nReprojectionFlags, t.m_flTotalRenderGpuMs, t.m_flClientFrameIntervalMs,
                                               t.m_nNumVSyncsToFirstView] + m34(t.m_HmdPose.mDeviceToAbsoluteTracking)
                time.sleep(0.001)
        beep(1, 500, 600)
    finally:
        openvr.shutdown()
    n = lambda p: ["%s%d%d" % (p, r, c) for r in range(3) for c in range(4)]
    v = lambda p: [p + "vx", p + "vy", p + "vz"]
    base = os.path.join(HERE, "recordings", "warp-compare-" + tag)
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "host_us"] + n("h") + n("z") + ["Lres"] + n("L") + v("L") + ["Rres"] + n("R") + v("R"))
        w.writerows(rows)
    with open(base + "-frames.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "host_us", "frame", "presents", "dropped", "flags", "gpu_ms", "client_ms", "vsyncs_to_view"] + n("p"))
        w.writerows(frames[k] for k in sorted(frames))
    with open(os.path.join(HERE, "logs", "warp-compare-" + tag + ".txt"), "w") as f:
        f.write("\n".join(info) + "\n")
    print("Saved warp-compare-%s. %d samples, %d game frames." % (tag, len(rows), len(frames)))


if __name__ == "__main__":
    main()
