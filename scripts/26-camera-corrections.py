"""
de-oculus: apply measured per-camera corrections to this headset's camera calibration.

The factory calibration of a camera's mounting angle can be off by a few degrees (on the
author's headset the top camera was ~10 degrees off). The fix is measured from the controllers:
in frames where two cameras see the same controller, the angle that makes their answers agree.
It is kept in driver\\deoculus\\slam\\camera_corrections.json (per headset, not in git), e.g.

    {"top": {"rotate_deg": [-6.18, -8.29, -1.65]}}

rotate_deg is a small rotation (degrees, rotation vector) in the headset IMU frame (x right,
y up, z back), applied on top of the factory mounting. Camera names: front_left, front_right,
side_left, side_right, top.

    py scripts/26-camera-corrections.py           apply the corrections file
    py scripts/26-camera-corrections.py revert    back to the factory calibration

The factory files are kept as rifts_calib_N.factory.json the first time this runs; corrections
are always applied to those, so running it twice does not stack. Both the LED tracker and
head tracking (Basalt) read these files: restart SteamVR afterwards.
"""
import json, math, os, shutil, sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SLAM = os.path.join(HERE, "driver", "deoculus", "slam")
CORR = os.path.join(SLAM, "camera_corrections.json")
# camera order inside each calibration file (Monado's order; see 16-make-slam-calib.py)
LAYOUT = {
    "rifts_calib_2.json": ["front_left", "front_right"],
    "rifts_calib_3.json": ["front_left", "front_right", "top"],
    "rifts_calib_5.json": ["front_left", "front_right", "side_left", "side_right", "top"],
}


def quat_mul(a, b):  # (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_from_rotvec(v):
    a = math.sqrt(sum(x * x for x in v))
    if a < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    s = math.sin(a / 2) / a
    return (v[0] * s, v[1] * s, v[2] * s, math.cos(a / 2))


def main():
    revert = len(sys.argv) > 1 and sys.argv[1].lower() == "revert"
    corr = {}
    if not revert:
        if not os.path.exists(CORR):
            sys.exit("No corrections file: " + CORR)
        corr = json.load(open(CORR, encoding="utf-8"))
    for name, cams in LAYOUT.items():
        path = os.path.join(SLAM, name)
        factory = path.replace(".json", ".factory.json")
        if not os.path.exists(path) and not os.path.exists(factory):
            continue
        if not os.path.exists(factory):
            shutil.copyfile(path, factory)  # first run: keep the factory calibration
        d = json.load(open(factory, encoding="utf-8"))
        c = d.get("value0", d)
        changed = []
        for i, cam in enumerate(cams):
            rd = corr.get(cam, {}).get("rotate_deg")
            if not rd:
                continue
            t = c["T_imu_cam"][i]
            q = (t["qx"], t["qy"], t["qz"], t["qw"])
            dq = quat_from_rotvec([math.radians(x) for x in rd])
            nq = quat_mul(dq, q)  # R_imu_cam' = dR * R_imu_cam (dR in the IMU frame)
            t["qx"], t["qy"], t["qz"], t["qw"] = nq
            changed.append("%s %s" % (cam, rd))
        tmp = path + ".tmp"
        json.dump(d, open(tmp, "w", encoding="utf-8"), indent=4)
        os.replace(tmp, path)
        print("%s: %s" % (name, ", ".join(changed) if changed else "factory calibration"))
    print("Restart SteamVR to use it.")


if __name__ == "__main__":
    main()
