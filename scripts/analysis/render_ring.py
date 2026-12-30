# Ring vertices are the ones far from the handle axis. Compare their center
# with the LED-model ring so the two frames can be matched.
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

def mean(pts):
    n = len(pts)
    return tuple(sum(p[k] for p in pts) / n for k in range(3))

root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
for side in ("left", "right"):
    pts = load_obj(os.path.join(root, "oculus_rifts_controller_%s" % side, "body.obj"))
    ring = [p for p in pts if (p[0] ** 2 + p[1] ** 2) ** 0.5 > 0.030]
    print(side, "render ring-like verts", len(ring), "center mm", tuple(round(1000 * x, 1) for x in mean(ring)))
    # farthest vertex from origin
    far = max(pts, key=lambda p: p[0] ** 2 + p[1] ** 2 + p[2] ** 2)
    print("  farthest vertex mm", tuple(round(1000 * x, 1) for x in far))

    cal = json.load(open(r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side, encoding="utf-8"))
    leds = [v[:3] for v in cal["TrackedObject"]["ModelPoints"].values()]
    print("  LED center mm", tuple(round(1000 * x, 1) for x in mean(leds)))
    far_led = max(leds, key=lambda p: p[0] ** 2 + p[1] ** 2 + p[2] ** 2)
    print("  farthest LED mm", tuple(round(1000 * x, 1) for x in far_led))
