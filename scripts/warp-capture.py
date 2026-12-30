# de-oculus: record what SteamVR does while you see the picture warp. Changes no settings.
#   python warp-capture.py
# Have VRChat running. You get 10 s to put the headset on, then beeps mark four 10 s parts:
#   1 beep: hold still | 2 beeps: lean forward/back | 3 beeps: space drag | 4 beeps: thumbstick
# A long low beep means it's finished. Writes warp-capture.csv and warp-capture.txt to recordings\ and logs\.
import csv, os, sys, time
import openvr

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARTS = ["still", "lean", "spacedrag", "thumbstick"]
SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
WAIT = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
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
    try:
        vrs, comp, st = openvr.VRSystem(), openvr.VRCompositor(), openvr.VRSettings()
        info = []
        for sec in ("steamvr", "steam.app.438100"):
            for key, fn in (("motionSmoothing", st.getBool), ("depthReprojection", st.getBool),
                            ("sceneRotationOnlyReprojection", st.getBool), ("disableAsync", st.getBool),
                            ("motionSmoothingOverride", st.getInt32), ("framesToThrottle", st.getInt32),
                            ("additionalFramesToPredict", st.getInt32), ("ipdOffset", st.getFloat),
                            ("worldScale", st.getFloat), ("supersampleScale", st.getFloat),
                            ("resolutionScale", st.getInt32), ("fieldOfView", st.getInt32)):
                try:
                    v = fn(sec, key)
                except Exception as e:
                    v = "(%s)" % type(e).__name__
                info.append("%s/%s = %s" % (sec, key, v))
        print("Put the headset on. Recording starts in %.0f s." % WAIT)
        time.sleep(WAIT)
        rows, frames = [], {}
        for part in PARTS:
            print("->", part, flush=True)
            beep(PARTS.index(part) + 1)
            end = time.perf_counter() + SECS
            while time.perf_counter() < end:
                raw = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseRawAndUncalibrated, 0, 1)[0]
                sta = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 1)[0]
                now = int(time.perf_counter() * 1e6)
                z = vrs.getRawZeroPoseToStandingAbsoluteTrackingPose()
                pl = list(vrs.getProjectionRaw(openvr.Eye_Left))[-4:]
                pr = list(vrs.getProjectionRaw(openvr.Eye_Right))[-4:]
                el, er = vrs.getEyeToHeadTransform(openvr.Eye_Left), vrs.getEyeToHeadTransform(openvr.Eye_Right)
                rows.append([part, now] + m34(raw.mDeviceToAbsoluteTracking) + m34(sta.mDeviceToAbsoluteTracking)
                            + m34(z) + pl + pr + m34(el) + m34(er))
                ok, t = comp.getFrameTiming(0)
                if ok:
                    frames[t.m_nFrameIndex] = [part, now, t.m_nFrameIndex, t.m_nNumFramePresents, t.m_nNumMisPresented,
                                               t.m_nNumDroppedFrames, t.m_nReprojectionFlags, t.m_flPreSubmitGpuMs,
                                               t.m_flTotalRenderGpuMs, t.m_flCompositorRenderGpuMs,
                                               t.m_flClientFrameIntervalMs, t.m_flNewPosesReadyMs,
                                               t.m_flNewFrameReadyMs] + m34(t.m_HmdPose.mDeviceToAbsoluteTracking)
                time.sleep(0.003)
        beep(1, 500, 600)
    finally:
        openvr.shutdown()
    names = lambda p: ["%s%d%d" % (p, r, c) for r in range(3) for c in range(4)]
    with open(os.path.join(HERE, "recordings", "warp-capture.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "host_us"] + names("raw") + names("sta") + names("zero")
                   + ["pL%d" % i for i in range(4)] + ["pR%d" % i for i in range(4)] + names("eL") + names("eR"))
        w.writerows(rows)
    with open(os.path.join(HERE, "recordings", "warp-frames.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "host_us", "frame", "presents", "mispresented", "dropped", "flags", "app_gpu_ms",
                    "total_gpu_ms", "comp_gpu_ms", "client_ms", "poses_ready_ms", "frame_ready_ms"] + names("pose"))
        w.writerows(frames[k] for k in sorted(frames))
    for p in PARTS:
        fr = [v for v in frames.values() if v[0] == p]
        if fr:
            info.append("%s: %d game frames in %.0f s, shown more than once %d%%, dropped %d, motion smoothing %d%%"
                        % (p, len(fr), SECS, 100 * sum(v[3] > 1 for v in fr) // len(fr), sum(v[5] for v in fr),
                           100 * sum(bool(v[6] & 8) for v in fr) // len(fr)))
    with open(os.path.join(HERE, "logs", "warp-capture.txt"), "w") as f:
        f.write("\n".join(info) + "\n")
    print("\n".join(info[-len(PARTS):]))
    print("Saved. Tell Claude it's done.")


if __name__ == "__main__":
    main()
