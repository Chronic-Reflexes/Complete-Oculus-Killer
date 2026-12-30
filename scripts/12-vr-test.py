"""
de-oculus in-headset test. Runs as a SteamVR overlay (no game needed).

Setup (once):   py -m pip install openvr pillow
Run (SteamVR running, headset on, THIS console window focused):
                py scripts/12-vr-test.py

Part 1 - alignment (about 2 minutes)
  A green crosshair is fixed to your view; a numbered target appears in the world.
  Turn your head until the crosshair sits on the centre of the target, hold still,
  press SPACE. The next target appears. BACKSPACE redoes the previous one.
  The last target is the first one again (measures drift).

Part 2 - motion recording (about 1 minute), follow the prompts:
  a) head pressed against a wall / high chair back, turn slowly left-right
  b) normal turning left-right while looking at the floor grid
  c) nodding up-down
  d) leaning / swaying side to side without turning
  Press SPACE to start each one; it records 10 s and beeps when done.

Everything is saved to diagnostics\\<date-time>\\ to recordings\; the driver
also writes its raw sensor log there (copied from driver\\deoculus\\imu_record.csv).
"""
import csv, json, math, msvcrt, os, shutil, sys, time, winsound

try:
    import openvr
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    sys.exit("Missing packages. Run:  py -m pip install openvr pillow")

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TUNING = os.path.join(HERE, "driver", "deoculus", "tuning.json")
IMU_LOG = os.path.join(HERE, "driver", "deoculus", "imu_record.csv")
OUT = os.path.join(HERE, "diagnostics", time.strftime("%Y%m%d-%H%M%S"))
os.makedirs(OUT, exist_ok=True)

# (yaw degrees, +left; pitch degrees, +up) relative to where you face at the start
TARGETS = [(0, 0), (30, 0), (60, 0), (90, 0), (-30, 0), (-60, 0), (-90, 0),
           (0, 25), (0, -25), (45, 20), (-45, -20), (30, -35), (0, 0)]
RADIUS = 2.0


# ---------------- images ----------------
def font(size):
    for name in ("arialbd.ttf", "arial.ttf", "segoeui.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()

def make_target(n, path):
    im = Image.new("RGBA", (512, 512), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.ellipse((16, 16, 496, 496), outline=(255, 255, 255, 255), width=10)
    d.ellipse((176, 176, 336, 336), outline=(255, 200, 0, 255), width=8)
    d.line((256, 40, 256, 472), fill=(255, 60, 60, 255), width=6)
    d.line((40, 256, 472, 256), fill=(255, 60, 60, 255), width=6)
    d.ellipse((248, 248, 264, 264), fill=(255, 60, 60, 255))
    d.text((60, 50), str(n), font=font(90), fill=(255, 255, 255, 255))
    im.save(path)

def make_crosshair(path):
    im = Image.new("RGBA", (256, 256), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.line((128, 10, 128, 100), fill=(0, 255, 0, 255), width=4)
    d.line((128, 156, 128, 246), fill=(0, 255, 0, 255), width=4)
    d.line((10, 128, 100, 128), fill=(0, 255, 0, 255), width=4)
    d.line((156, 128, 246, 128), fill=(0, 255, 0, 255), width=4)
    d.ellipse((122, 122, 134, 134), outline=(0, 255, 0, 255), width=3)
    im.save(path)

def make_text(text, path):
    im = Image.new("RGBA", (1024, 256), (0, 0, 0, 170))
    d = ImageDraw.Draw(im)
    d.multiline_text((30, 30), text, font=font(48), fill=(255, 255, 255, 255), spacing=12)
    im.save(path)


# ---------------- math ----------------
def mat34(R, t):
    m = openvr.HmdMatrix34_t()
    for i in range(3):
        for j in range(3):
            m.m[i][j] = R[i][j]
        m.m[i][3] = t[i]
    return m

def rot_yaw_pitch(yaw, pitch):
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    Ry = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]
    Rx = [[1, 0, 0], [0, cp, -sp], [0, sp, cp]]
    return [[sum(Ry[i][k] * Rx[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def hmd_pose(vrs):
    poses = vrs.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding, 0, 1)
    p = poses[0]
    m = p.mDeviceToAbsoluteTracking
    fwd = (-m[0][2], -m[1][2], -m[2][2])
    yaw = math.degrees(math.atan2(-fwd[0], -fwd[2]))
    pitch = math.degrees(math.asin(max(-1, min(1, fwd[1]))))
    # roll: angle of the head's right axis against the horizontal
    right = (m[0][0], m[1][0], m[2][0])
    roll = math.degrees(math.asin(max(-1, min(1, right[1]))))
    pos = (m[0][3], m[1][3], m[2][3])
    return p.bPoseIsValid, yaw, pitch, roll, pos, m

def wrap(a):
    return (a + 180) % 360 - 180


# ---------------- tuning.json (to toggle the driver's IMU recorder) ----------------
def set_tuning(key, value):
    try:
        with open(TUNING, encoding="utf-8") as f:
            d = json.load(f)
    except Exception:
        d = {}
    d[key] = value
    tmp = TUNING + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=2)
    os.replace(tmp, TUNING)


def wait_key(valid):
    while True:
        if msvcrt.kbhit():
            k = msvcrt.getwch()
            if k in valid:
                return k
        time.sleep(0.01)


def main():
    vrs = openvr.init(openvr.VRApplication_Overlay)
    ov = openvr.VROverlay()
    imgdir = os.path.join(OUT, "img")
    os.makedirs(imgdir, exist_ok=True)

    cross_png = os.path.join(imgdir, "crosshair.png"); make_crosshair(cross_png)
    cross = ov.createOverlay("deoculus.test.crosshair", "crosshair")
    ov.setOverlayFromFile(cross, cross_png)
    ov.setOverlayWidthInMeters(cross, 0.12)
    ov.setOverlayTransformTrackedDeviceRelative(cross, openvr.k_unTrackedDeviceIndex_Hmd,
                                                mat34([[1, 0, 0], [0, 1, 0], [0, 0, 1]], (0, 0, -RADIUS)))
    ov.setOverlaySortOrder(cross, 10)

    msg = ov.createOverlay("deoculus.test.msg", "message")
    ov.setOverlayWidthInMeters(msg, 0.9)
    ov.setOverlayTransformTrackedDeviceRelative(msg, openvr.k_unTrackedDeviceIndex_Hmd,
                                                mat34([[1, 0, 0], [0, 1, 0], [0, 0, 1]], (0, -0.45, -1.6)))
    def say(text):
        path = os.path.join(imgdir, "msg_%d.png" % (hash(text) & 0xffffff))
        if not os.path.exists(path):
            make_text(text, path)
        ov.setOverlayFromFile(msg, path)
        ov.showOverlay(msg)
        print(text.replace("\n", " "))

    # start pose
    time.sleep(0.5)
    ok, yaw0, pitch0, roll0, pos0, _ = hmd_pose(vrs)
    print(f"start: yaw {yaw0:.1f} pitch {pitch0:.1f} roll {roll0:.1f} pos {pos0}")
    centre = (pos0[0], pos0[1], pos0[2])

    target = ov.createOverlay("deoculus.test.target", "target")
    ov.setOverlayWidthInMeters(target, 0.35)
    ov.showOverlay(cross)

    # ---------- Part 1: alignment ----------
    rows = []
    i = 0
    say("Part 1: put the green cross on the\ncentre of each target, then SPACE.\nBACKSPACE = redo previous")
    while i < len(TARGETS):
        ty, tp = TARGETS[i]
        png = os.path.join(imgdir, f"target{i+1}.png"); make_target(i + 1, png)
        ov.setOverlayFromFile(target, png)
        yaw = math.radians(yaw0 + ty); pitch = math.radians(tp)
        pos = (centre[0] - math.sin(yaw) * math.cos(pitch) * RADIUS,
               centre[1] + math.sin(pitch) * RADIUS,
               centre[2] - math.cos(yaw) * math.cos(pitch) * RADIUS)
        ov.setOverlayTransformAbsolute(target, openvr.TrackingUniverseStanding, mat34(rot_yaw_pitch(yaw, pitch), pos))
        ov.showOverlay(target)
        k = wait_key((" ", "\b", "q"))
        if k == "q":
            break
        if k == "\b":
            if rows:
                rows.pop(); i -= 1
            continue
        ok, y, p, r, hp, _ = hmd_pose(vrs)
        rows.append({"target": i + 1, "target_yaw": ty, "target_pitch": tp,
                     "head_yaw": round(wrap(y - yaw0), 3), "head_pitch": round(p, 3), "head_roll": round(r, 3),
                     "yaw_error": round(wrap(y - yaw0 - ty), 3), "pitch_error": round(p - tp, 3),
                     "pos_x": round(hp[0], 4), "pos_y": round(hp[1], 4), "pos_z": round(hp[2], 4),
                     "t": round(time.perf_counter(), 4)})
        print(f"  target {i+1}: yaw err {rows[-1]['yaw_error']:+.2f}  pitch err {rows[-1]['pitch_error']:+.2f}  roll {r:+.2f}")
        winsound.Beep(1200, 80)
        i += 1
    ov.hideOverlay(target)
    with open(os.path.join(OUT, "alignment.csv"), "w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

    # ---------- Part 2: motion recordings ----------
    tests = [("a_wall_turn", "a) Head against a wall/chair back.\nTurn slowly left and right.\nSPACE to start (10 s)"),
             ("b_floor_turn", "b) Look at the floor grid.\nTurn left and right normally.\nSPACE to start (10 s)"),
             ("c_nod", "c) Nod up and down.\nSPACE to start (10 s)"),
             ("d_sway", "d) Look ahead, don't turn.\nLean/sway side to side.\nSPACE to start (10 s)")]
    set_tuning("record_imu", 1)
    time.sleep(0.5)
    marks = []
    poses_f = open(os.path.join(OUT, "poses.csv"), "w", newline="")
    pw = csv.writer(poses_f)
    pw.writerow(["test", "t", "valid", "yaw", "pitch", "roll", "x", "y", "z"])
    for name, text in tests:
        say(text)
        if wait_key((" ", "q")) == "q":
            break
        winsound.Beep(900, 120)
        t0 = time.perf_counter()
        marks.append({"test": name, "start": t0})
        while time.perf_counter() - t0 < 10.0:
            ok, y, p, r, hp, _ = hmd_pose(vrs)
            pw.writerow([name, f"{time.perf_counter():.5f}", int(ok), f"{wrap(y - yaw0):.4f}", f"{p:.4f}",
                         f"{r:.4f}", f"{hp[0]:.5f}", f"{hp[1]:.5f}", f"{hp[2]:.5f}"])
            time.sleep(0.004)
        marks[-1]["end"] = time.perf_counter()
        winsound.Beep(1500, 250)
    poses_f.close()
    set_tuning("record_imu", 0)
    time.sleep(1.0)
    with open(os.path.join(OUT, "marks.json"), "w") as f:
        json.dump({"marks": marks, "clock": "perf_counter seconds (same base as driver t_us / 1e6)"}, f, indent=2)
    if os.path.exists(IMU_LOG):
        shutil.copy(IMU_LOG, os.path.join(OUT, "imu_record.csv"))

    say("Done - thanks! You can take the\nheadset off.")
    time.sleep(3)
    openvr.shutdown()
    print("Saved to", OUT)


if __name__ == "__main__":
    main()
