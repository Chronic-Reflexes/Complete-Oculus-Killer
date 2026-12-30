# Analyze a still-controller capture: SteamVR poses, camera LED fixes, IMU, head pose.
import csv, math, os, sys

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
pose_path = os.path.join(root, "recordings", "controller-still-check.csv")
fix_path = os.path.join(root, "driver", "deoculus", "controllers", "rec_fixes.csv")
imu_path = os.path.join(root, "driver", "deoculus", "controllers", "rec_imu.csv")
head_path = os.path.join(root, "driver", "deoculus", "slam", "rec_head.csv")


def rms(vals):
    return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else 0.0


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def mean3(pts):
    n = len(pts)
    return tuple(sum(p[i] for p in pts) / n for i in range(3))


def jitter_stats(pts, label):
    if len(pts) < 3:
        print(label, "too few", len(pts))
        return
    m = mean3(pts)
    d = [dist(p, m) for p in pts]
    steps = [dist(pts[i], pts[i - 1]) for i in range(1, len(pts))]
    # detrend slow drift: residual after subtracting a 0.5 s moving average
    print(
        "%s n=%d rms=%.2f mm peak=%.2f mm p95=%.2f mm step_rms=%.3f mm step_max=%.2f mm"
        % (label, len(pts), 1000 * rms(d), 1000 * max(d), 1000 * sorted(d)[int(0.95 * (len(d) - 1))],
           1000 * rms(steps), 1000 * max(steps))
    )
    print("  mean xyz mm", tuple(round(1000 * x, 1) for x in m),
          "span xyz mm", tuple(round(1000 * (max(p[i] for p in pts) - min(p[i] for p in pts)), 1) for i in range(3)))


print("=== SteamVR poses ===")
rows = list(csv.DictReader(open(pose_path)))
print("samples", len(rows), "duration", float(rows[-1]["t"]) - float(rows[0]["t"]))
print("t     hx     hy     hz     lx     ly     lz     rx     ry     rz     hv    lv    rv")
last = -1.0
for r in rows:
    t = float(r["t"])
    if t - last < 0.25:
        continue
    last = t
    hv = math.sqrt(float(r["now_h_vx"]) ** 2 + float(r["now_h_vy"]) ** 2 + float(r["now_h_vz"]) ** 2)
    lv = math.sqrt(float(r["now_l_vx"]) ** 2 + float(r["now_l_vy"]) ** 2 + float(r["now_l_vz"]) ** 2)
    rv = math.sqrt(float(r["now_r_vx"]) ** 2 + float(r["now_r_vy"]) ** 2 + float(r["now_r_vz"]) ** 2)
    print("%5.2f %6.3f %6.3f %6.3f  %6.3f %6.3f %6.3f  %6.3f %6.3f %6.3f  %5.3f %5.3f %5.3f" % (
        t, float(r["now_h_x"]), float(r["now_h_y"]), float(r["now_h_z"]),
        float(r["now_l_x"]), float(r["now_l_y"]), float(r["now_l_z"]),
        float(r["now_r_x"]), float(r["now_r_y"]), float(r["now_r_z"]),
        hv, lv, rv))

# windows where reported controller speed stays under 5 cm/s
print("\n=== still-ish windows (controller speed < 50 mm/s) ===")
for name, vk in (("left", ("now_l_vx", "now_l_vy", "now_l_vz")),
                 ("right", ("now_r_vx", "now_r_vy", "now_r_vz"))):
    i = 0
    while i < len(rows):
        def spd(r):
            return math.sqrt(sum(float(r[k]) ** 2 for k in vk))
        if spd(rows[i]) >= 0.05:
            i += 1
            continue
        j = i
        while j < len(rows) and spd(rows[j]) < 0.05:
            j += 1
        dur = float(rows[j - 1]["t"]) - float(rows[i]["t"])
        if dur >= 0.4:
            pts = [(float(r["now_%s_x" % name[0]]), float(r["now_%s_y" % name[0]]), float(r["now_%s_z" % name[0]]))
                   for r in rows[i:j]]
            jitter_stats(pts, "  %s %.2f-%.2fs" % (name, float(rows[i]["t"]), float(rows[j - 1]["t"])))
        i = j

print("\n=== camera LED fixes ===")
fixes = list(csv.DictReader(open(fix_path)))
print("fixes", len(fixes))
for side, label in (("0", "left"), ("1", "right")):
    pts = [(float(r["px"]), float(r["py"]), float(r["pz"])) for r in fixes if r["side"] == side]
    jitter_stats(pts, label + " world fix")
    # head-relative: R_hw * (p_world - p_imu) wait, recording stores world pose and head IMU pose
    rel = []
    leds = []
    cams = []
    rms_px = []
    for r in fixes:
        if r["side"] != side:
            continue
        pw = (float(r["px"]), float(r["py"]), float(r["pz"]))
        ph = (float(r["hx"]), float(r["hy"]), float(r["hz"]))
        R = [float(r[k]) for k in ("h00", "h01", "h02", "h10", "h11", "h12", "h20", "h21", "h22")]
        d = (pw[0] - ph[0], pw[1] - ph[1], pw[2] - ph[2])
        # head <- world = R_wh^T, recording stores R_wh (world <- head)
        rh = (
            R[0] * d[0] + R[3] * d[1] + R[6] * d[2],
            R[1] * d[0] + R[4] * d[1] + R[7] * d[2],
            R[2] * d[0] + R[5] * d[1] + R[8] * d[2],
        )
        rel.append(rh)
        leds.append(int(r["leds"]))
        cams.append(int(r["cams"]))
        rms_px.append(float(r["rms_px"]))
    jitter_stats(rel, label + " head-frame fix")
    if leds:
        print("  leds min/avg/max", min(leds), round(sum(leds) / len(leds), 1), max(leds),
              "cams avg", round(sum(cams) / len(cams), 2),
              "rms_px avg/max", round(sum(rms_px) / len(rms_px), 2), round(max(rms_px), 2))
        # frame-to-frame jumps
        jumps = [dist(pts[i], pts[i - 1]) for i in range(1, len(pts))]
        if jumps:
            print("  world jump avg/max mm", round(1000 * sum(jumps) / len(jumps), 2), round(1000 * max(jumps), 2))
        jumps_h = [dist(rel[i], rel[i - 1]) for i in range(1, len(rel))]
        if jumps_h:
            print("  head-frame jump avg/max mm", round(1000 * sum(jumps_h) / len(jumps_h), 2), round(1000 * max(jumps_h), 2))

print("\n=== controller IMU while recorded ===")
imu = list(csv.DictReader(open(imu_path)))
print("imu samples", len(imu))
for side, label in (("0", "left"), ("1", "right")):
    gs, accs = [], []
    for r in imu:
        if r["side"] != side:
            continue
        gs.append(math.sqrt(float(r["gx"]) ** 2 + float(r["gy"]) ** 2 + float(r["gz"]) ** 2))
        accs.append(math.sqrt(float(r["ax"]) ** 2 + float(r["ay"]) ** 2 + float(r["az"]) ** 2))
    if gs:
        print("%s |gyro| mean/max %.4f %.4f rad/s  |accel| mean/min/max %.3f %.3f %.3f" % (
            label, sum(gs) / len(gs), max(gs), sum(accs) / len(accs), min(accs), max(accs)))

print("\n=== head poses sent ===")
if os.path.exists(head_path):
    hs = list(csv.DictReader(open(head_path)))
    pts = [(float(r["px"]), float(r["py"]), float(r["pz"])) for r in hs]
    jitter_stats(pts, "head")
    vs = [math.sqrt(float(r["vx"]) ** 2 + float(r["vy"]) ** 2 + float(r["vz"]) ** 2) for r in hs]
    print("  speed mean/max mm/s", round(1000 * sum(vs) / len(vs), 1), round(1000 * max(vs), 1))
