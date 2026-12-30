# de-oculus: how far off is SteamVR's head-pose prediction while you move?
# SteamVR draws each frame for where it predicts your head will be when the frame lights
# up (~20-35 ms ahead). If that prediction is off, the world wobbles while you turn.
# This records the predicted pose and later compares it with where the head really was.
# Run with SteamVR + the de-oculus driver running, headset ON your head:
#   python scripts/22-prediction-check.py     -> 30 s of normal head movement, writes prediction-check.txt
import math, os, time, bisect
import openvr

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
vrs = openvr.init(openvr.VRApplication_Utility)
HORIZONS = (0.010, 0.020, 0.030, 0.040)

def quat(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i][i] - m[j][j] - m[k][k]) * 2
    q = [0, 0, 0, 0]
    q[i] = 0.25 * s
    q[j] = (m[j][i] + m[i][j]) / s
    q[k] = (m[k][i] + m[i][k]) / s
    q[3] = (m[k][j] - m[j][k]) / s
    return tuple(q)

def angle(a, b):
    d = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2 * math.acos(min(1.0, d)))

def pose(h):
    p = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, h, 1)[0]
    w = p.vAngularVelocity.v
    return quat(p.mDeviceToAbsoluteTracking), math.degrees(math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2))

print("Move your head around normally for 30 seconds: look around, turn, nod, stop and start.")
actual_t, actual_q, speed = [], [], []
pred = {h: [] for h in HORIZONS}
t0 = time.perf_counter()
while time.perf_counter() - t0 < 30:
    now = time.perf_counter()
    q, s = pose(0.0)
    actual_t.append(now); actual_q.append(q); speed.append(s)
    for h in HORIZONS:
        pred[h].append((now + h, pose(h)[0], s))
    time.sleep(0.002)
openvr.shutdown()

lines = []
def out(x):
    print(x); lines.append(x)
out(f"{len(actual_t)} samples over 30 s")
for h in HORIZONS:
    errs_moving, errs_all = [], []
    for target, pq, s in pred[h]:
        i = bisect.bisect_left(actual_t, target)
        if i <= 0 or i >= len(actual_t): continue
        a = actual_q[i]
        e = angle(pq, a)
        errs_all.append(e)
        if s > 30: errs_moving.append(e)
    for name, e in (("while turning (>30 deg/s)", errs_moving), ("all", errs_all)):
        if not e: continue
        e.sort()
        out(f"predict {h*1000:4.0f} ms ahead, {name:26s}: median {e[len(e)//2]:.2f} deg, 90% {e[int(len(e)*0.9)]:.2f} deg, worst {e[-1]:.2f} deg  (n={len(e)})")
open(os.path.join(here, "logs", "prediction-check.txt"), "w").write("\n".join(lines) + "\n")
print("saved prediction-check.txt")
