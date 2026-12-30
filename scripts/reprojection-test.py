# de-oculus: is SteamVR's reprojection what warps the picture when you move?
#
# Run it on the PC while SteamVR + VRChat are running and you see the warping:
#   python reprojection-test.py
#
# It shows SteamVR's current reprojection settings, then lets you switch between them live
# while you lean / space drag. It changes nothing until you press a key + Enter, and it puts
# every setting back when you quit, unless you choose to keep one.
import sys
import time

import openvr

SEC = "steamvr"
BOOLS = ["motionSmoothing", "depthReprojection", "depthReprojectionMesh",
         "sceneRotationOnlyReprojection", "disableAsync"]

MODES = {
    "1": ("rotation-only reprojection (nothing warps with position)",
          {"sceneRotationOnlyReprojection": True, "depthReprojection": False,
           "depthReprojectionMesh": False, "motionSmoothing": False}),
    "2": ("only motion smoothing off",
          {"motionSmoothing": False}),
    "3": ("only depth reprojection off",
          {"depthReprojection": False, "depthReprojectionMesh": False}),
}


def read(st, key):
    try:
        return bool(st.getBool(SEC, key))
    except Exception:
        return None  # this SteamVR has no such setting, or no default for it


def write(st, key, value):
    try:
        if value is None:
            st.removeKeyInSection(SEC, key)
        else:
            st.setBool(SEC, key, value)
        return True
    except Exception as e:
        print("   could not set %s: %s" % (key, type(e).__name__))
        return False


def restore(st, before):
    for k in BOOLS:
        if read(st, k) != before[k]:
            write(st, k, before[k])


def show(st):
    for k in BOOLS:
        v = read(st, k)
        print("   %-32s %s" % (k, "not set" if v is None else ("ON" if v else "off")))


def timing(comp, secs=3.0):
    """Watch real frame timing for a few seconds."""
    if comp is None:
        print("   (frame timing not available)")
        return
    seen = {}
    end = time.perf_counter() + secs
    while time.perf_counter() < end:
        try:
            ok, t = comp.getFrameTiming(0)
        except Exception as e:
            print("   (frame timing failed: %s)" % type(e).__name__)
            return
        if ok:
            seen[t.m_nFrameIndex] = (t.m_nNumFramePresents, t.m_nNumDroppedFrames,
                                     t.m_nReprojectionFlags, t.m_flTotalRenderGpuMs,
                                     t.m_flClientFrameIntervalMs)
        time.sleep(0.003)
    v = list(seen.values())
    if len(v) < 5:
        print("   (no frame timing - is a game running?)")
        return
    n = len(v)
    med = lambda i: sorted(x[i] for x in v)[n // 2]
    print("   %d frames in %.0f s (80 fps would be ~%d)" % (n, secs, int(80 * secs)))
    print("   shown more than once: %d%% | dropped: %d | motion smoothing used: %d%%"
          % (100 * sum(x[0] > 1 for x in v) // n, sum(x[1] for x in v),
             100 * sum(bool(x[2] & 0x08) for x in v) // n))
    print("   reprojected because of CPU: %d%%, GPU: %d%% | GPU %.1f ms, frame interval %.1f ms (median)"
          % (100 * sum(bool(x[2] & 0x01) for x in v) // n,
             100 * sum(bool(x[2] & 0x02) for x in v) // n, med(3), med(4)))


def main():
    try:
        openvr.init(openvr.VRApplication_Overlay)  # utility apps get no compositor access
    except openvr.OpenVRError as e:
        print("Start SteamVR first (%s)." % e)
        return 1
    st = openvr.VRSettings()
    try:
        comp = openvr.VRCompositor()
    except Exception as e:
        comp = None
        print("(frame timing not available: %s - the settings test still works)" % type(e).__name__)
    before = {k: read(st, k) for k in BOOLS}
    keep = False
    try:
        print("SteamVR's settings right now:")
        show(st)
        print("Frame timing (3 s) - keep the game running:")
        timing(comp)
        while True:
            print("\n0 = your original settings")
            for k, (name, _) in MODES.items():
                print("%s = %s" % (k, name))
            print("t = measure frame timing again | k = keep the current mode and quit | q = put everything back and quit")
            c = input("> ").strip().lower()
            if c == "q":
                break
            if c == "k":
                keep = True
                break
            if c == "t":
                timing(comp)
            elif c == "0":
                restore(st, before)
                show(st)
            elif c in MODES:
                restore(st, before)  # each mode is a change from your originals, not from the last one
                print("-> %s" % MODES[c][0])
                for k, v in MODES[c][1].items():
                    write(st, k, v)
                show(st)
                print("   Now lean and space drag. Better, worse, or the same?")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        if keep:
            print("Kept. Originals were: %s" % before)
        else:
            restore(st, before)
            print("Settings put back.")
        openvr.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
