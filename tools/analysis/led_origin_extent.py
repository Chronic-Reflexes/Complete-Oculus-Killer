import json
import math

for side in ("left", "right"):
    path = r"E:\custom apps\de-oculus\driver\deoculus\controllers\controller_%s_calibration.json" % side
    j = json.load(open(path, encoding="utf-8"))
    pts = j["TrackedObject"]["ModelPoints"]
    xyz = [pts[k][:3] for k in sorted(pts, key=lambda s: int(s.replace("Point", "")))]
    xs, ys, zs = zip(*xyz)
    print(side, "leds", len(xyz))
    print("  x %.1f .. %.1f mm" % (1000 * min(xs), 1000 * max(xs)))
    print("  y %.1f .. %.1f mm" % (1000 * min(ys), 1000 * max(ys)))
    print("  z %.1f .. %.1f mm" % (1000 * min(zs), 1000 * max(zs)))
    # ring LEDs are the ones farthest from the handle; print each
    for i, p in enumerate(xyz):
        print("  P%d  %6.1f %6.1f %6.1f  r %.1f mm" % (i, 1000 * p[0], 1000 * p[1], 1000 * p[2], 1000 * math.sqrt(sum(v * v for v in p))))
