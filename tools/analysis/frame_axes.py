import json
import os

def load_obj(path):
    pts = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                pts.append((float(p[1]), float(p[2]), float(p[3])))
    return pts

root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels\oculus_rifts_controller_left\body.obj"
pts = load_obj(root)
ring = [p for p in pts if abs(p[0]) > 0.035]
print("left render |x|>35mm verts", len(ring))
print("  y %.1f .. %.1f mm" % (1000 * min(p[1] for p in ring), 1000 * max(p[1] for p in ring)))
print("  z %.1f .. %.1f mm" % (1000 * min(p[2] for p in ring), 1000 * max(p[2] for p in ring)))
# handle: verts near the centerline and far along z
handle = [p for p in pts if abs(p[0]) < 0.012 and abs(p[1]) < 0.020 and p[2] > 0.08]
print("handle-like verts", len(handle), "z %.1f .. %.1f mm" % (
    1000 * min(p[2] for p in handle), 1000 * max(p[2] for p in handle)))

cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_left_calibration.json", encoding="utf-8"))
leds = [v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()]
print("LED y %.1f .. %.1f mm" % (1000 * min(p[1] for p in leds), 1000 * max(p[1] for p in leds)))
print("LED z %.1f .. %.1f mm" % (1000 * min(p[2] for p in leds), 1000 * max(p[2] for p in leds)))
print("ImuPosition mm", tuple(round(1000 * x, 1) for x in cal["TrackedObject"]["ImuPosition"]))
