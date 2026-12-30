# de-oculus: does a real 90 degree turn come out as 90 degrees?
# Put the headset on a table against something square (a book, a box, the table edge),
# press Enter, turn it exactly 90 degrees against the same square edge, press Enter again.
# Repeat a few times, both directions. Run with SteamVR + the de-oculus driver running:
#   python scripts/21-rotation-check.py        -> writes rotation-check.txt
import math, msvcrt, os, time
import openvr

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
vrs = openvr.init(openvr.VRApplication_Utility)
lines = []
def out(s):
    print(s); lines.append(s)

def ypr():
    m = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 1)[0].mDeviceToAbsoluteTracking
    fwd = (-m[0][2], -m[1][2], -m[2][2])
    yaw = math.degrees(math.atan2(-fwd[0], -fwd[2]))
    pitch = math.degrees(math.asin(max(-1, min(1, fwd[1]))))
    right = (m[0][0], m[1][0], m[2][0])
    roll = math.degrees(math.asin(max(-1, min(1, right[1]))))
    return yaw, pitch, roll

out("Enter = record the current heading, q = quit. Hold still for a second before each Enter.")
marks = []
total = 0.0
last_print = 0
try:
    global_total = None
    while True:
        if msvcrt.kbhit():
            k = msvcrt.getwch()
            if k in ("q", "Q"):
                break
            if k in ("\r", "\n"):
                # average half a second of samples
                s = [ypr() for _ in range(25) if not time.sleep(0.02)]
                y = math.degrees(math.atan2(sum(math.sin(math.radians(a[0])) for a in s), sum(math.cos(math.radians(a[0])) for a in s)))
                p = sum(a[1] for a in s) / len(s); r = sum(a[2] for a in s) / len(s)
                marks.append(y)
                msg = f"mark {len(marks)}: yaw {y:8.2f}  pitch {p:6.2f}  roll {r:6.2f}"
                if len(marks) > 1:
                    d = (marks[-1] - marks[-2] + 180) % 360 - 180
                    total += d
                    msg += f"   turned {d:+7.2f} deg since last mark, {total:+8.2f} in total"
                out(msg)
        now = time.time()
        if now - last_print > 0.25:
            y, p, r = ypr()
            print(f"\r  live: yaw {y:8.2f} pitch {p:6.2f} roll {r:6.2f}   ", end="", flush=True)
            last_print = now
        time.sleep(0.01)
finally:
    print()
    openvr.shutdown()
    open(os.path.join(here, "logs", "rotation-check.txt"), "w").write("\n".join(lines) + "\n")
    print("saved rotation-check.txt")
