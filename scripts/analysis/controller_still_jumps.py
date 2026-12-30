# Show when a still-controller SteamVR pose jumps.
import csv, math, os

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
rows = list(csv.DictReader(open(os.path.join(root, "recordings", "controller-still-check.csv"))))


def stats(sel, label):
    pts = [(float(r["now_l_x"]), float(r["now_l_y"]), float(r["now_l_z"])) for r in sel]
    w = [math.sqrt(float(r["now_l_wx"]) ** 2 + float(r["now_l_wy"]) ** 2 + float(r["now_l_wz"]) ** 2) for r in sel]
    steps = [math.sqrt(sum((pts[i][k] - pts[i - 1][k]) ** 2 for k in range(3))) for i in range(1, len(pts))]
    span = tuple(round(1000 * (max(p[i] for p in pts) - min(p[i] for p in pts)), 2) for i in range(3))
    print(label, "n", len(pts), "span_mm", span, "step_max_mm", round(1000 * max(steps), 3),
          "angvel_max", round(max(w), 5))


stats(rows, "all")
stats([r for r in rows if float(r["t"]) < 7.5], "before jump")
prev = None
for r in rows:
    p = (float(r["now_l_x"]), float(r["now_l_y"]), float(r["now_l_z"]))
    if prev is not None:
        d = math.sqrt(sum((p[i] - prev[i]) ** 2 for i in range(3)))
        if d > 0.001:
            print("jump t=%.3f %.2f mm -> %.4f %.4f %.4f" % (float(r["t"]), 1000 * d, p[0], p[1], p[2]))
    prev = p
