import os

def bounds(path):
    xs, ys, zs = [], [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                xs.append(float(p[1])); ys.append(float(p[2])); zs.append(float(p[3]))
    print(os.path.basename(os.path.dirname(path)), os.path.basename(path), "verts", len(xs))
    print("  x %.1f .. %.1f mm" % (1000 * min(xs), 1000 * max(xs)))
    print("  y %.1f .. %.1f mm" % (1000 * min(ys), 1000 * max(ys)))
    print("  z %.1f .. %.1f mm" % (1000 * min(zs), 1000 * max(zs)))

root = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\resources\rendermodels"
for side in ("left", "right"):
    bounds(os.path.join(root, "oculus_rifts_controller_%s" % side, "body.obj"))
