"""
de-oculus: build Basalt's calibration + config for THIS Rift S from its firmware dump.

Input : firmware\\0e-imu-calibration.json, firmware\\0f-camera-calibration.json (08-dump-firmware.py)
        basalt\\data\\msd\\msdmo_config.json (Monado's tuned VIO settings for a similar headset)
Output: driver\\deoculus\\slam\\rifts_calib_2.json  - front stereo pair (KB4 fisheye) + IMU noise model
        driver\\deoculus\\slam\\rifts_calib_5.json  - all five cameras, Monado's order
        driver\\deoculus\\slam\\rifts_config.json   - VIO settings
  (the driver writes Basalt's small .toml "unified config" itself at startup, with its own paths)

Like Monado's rift_s driver:
  - camera order is Monado's CAM_IDX_TO_ID: FRONT_LEFT (firmware Id 3), FRONT_RIGHT (2),
    SIDE_LEFT (1), SIDE_RIGHT (4), TOP (0); the 2-camera file uses the first two
  - the Rift S "Fisheye62" lens model is converted to Basalt's KB4 by least squares
  - T_imu_cam = inverse(DeviceFromImu) * DeviceFromCamera
  - the driver feeds Basalt already-rectified IMU data, so IMU biases/transforms are identity
Needs only numpy.  Run:  py scripts/16-make-slam-calib.py
"""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW = os.path.join(HERE, "firmware")
OUT = os.path.join(HERE, "driver", "deoculus", "slam")
BASALT_CONFIG = os.path.join(HERE, "basalt", "data", "msd", "msdmo_config.json")
CAMS = [("FRONT_LEFT", "3"), ("FRONT_RIGHT", "2"), ("SIDE_LEFT", "1"), ("SIDE_RIGHT", "4"), ("TOP", "0")]


def mat4(v):
    return np.array(v, dtype=float).reshape(4, 4)


def fisheye62_project(fx, fy, cx, cy, k, p1, p2, x, y):
    r = np.sqrt(x * x + y * y)
    th = np.arctan(r)
    th2 = th * th
    scale = np.where(r > 1e-9, th / np.maximum(r, 1e-12), 1.0)
    xp, yp = x * scale, y * scale
    rt = 1 + th2 * (k[0] + th2 * (k[1] + th2 * (k[2] + th2 * (k[3] + th2 * (k[4] + th2 * k[5])))))
    dx = 2 * p1 * xp * yp + p2 * (th2 + 2 * xp * xp)
    dy = 2 * p2 * xp * yp + p1 * (th2 + 2 * yp * yp)
    return fx * (xp * rt + dx) + cx, fy * (yp * rt + dy) + cy


def fit_kb4(fx, fy, cx, cy, k, p1, p2, w, h):
    # sample viewing directions, keep the ones that land inside the image
    g = np.linspace(-4.0, 4.0, 241)
    X, Y = np.meshgrid(g, g)
    x, y = X.ravel(), Y.ravel()
    u, v = fisheye62_project(fx, fy, cx, cy, k, p1, p2, x, y)
    inside = (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1) & (np.hypot(x, y) > 1e-6)
    x, y, u, v = x[inside], y[inside], u[inside], v[inside]
    r = np.hypot(x, y)
    th = np.arctan(r)
    ux, uy = x / r, y / r
    # pixel - c = f * th * (1 + k1 th^2 + k2 th^4 + k3 th^6 + k4 th^8) * unit
    A = np.concatenate([np.stack([fx * th * ux * th ** (2 * i) for i in range(1, 5)], 1),
                        np.stack([fy * th * uy * th ** (2 * i) for i in range(1, 5)], 1)])
    b = np.concatenate([(u - cx) - fx * th * ux, (v - cy) - fy * th * uy])
    kb4, *_ = np.linalg.lstsq(A, b, rcond=None)
    err = A @ kb4 - b
    return kb4, float(np.sqrt(np.mean(err ** 2))), float(np.max(np.abs(err))), int(inside.sum())


def quat_from_rot(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s


def main():
    imu = json.load(open(os.path.join(FW, "0e-imu-calibration.json")))
    cam = json.load(open(os.path.join(FW, "0f-camera-calibration.json")))
    device_from_imu = mat4(imu["ImuCalibration"]["DeviceFromImu"])
    imu_from_device = np.linalg.inv(device_from_imu)
    by_id = {c["Id"]: c for c in cam["CameraCalibration"]}

    T_imu_cam, intrinsics, resolution = [], [], []
    for name, cid in CAMS:
        c = by_id[cid]
        f, cx, cy = c["Projection"]["Coefficients"]
        d = c["Distortion"]["Coefficients"]
        w, h = c["ImageSize"]
        kb4, rms, mx, n = fit_kb4(f, f, cx, cy, d[:6], d[6], d[7], w, h)
        print(f"{name} (Id {cid}): f={f:.2f} c=({cx:.1f},{cy:.1f})  KB4 fit over {n} rays: "
              f"rms {rms:.3f} px, max {mx:.3f} px  k={np.round(kb4, 6).tolist()}")
        T = imu_from_device @ mat4(c["DeviceFromCamera"])
        qx, qy, qz, qw = quat_from_rot(T[:3, :3])
        T_imu_cam.append({"px": T[0, 3], "py": T[1, 3], "pz": T[2, 3], "qx": qx, "qy": qy, "qz": qz, "qw": qw})
        intrinsics.append({"camera_type": "kb4", "intrinsics": {
            "fx": f, "fy": f, "cx": cx, "cy": cy,
            "k1": kb4[0], "k2": kb4[1], "k3": kb4[2], "k4": kb4[3]}})
        resolution.append([w, h])
        print(f"   T_imu_cam: p=({T[0,3]:+.4f},{T[1,3]:+.4f},{T[2,3]:+.4f}) m")

    def calib_for(n):
        return {"value0": {
            "comment": f"Generated by de-oculus 16-make-slam-calib.py from the headset's factory calibration ({n} cameras)",
            "T_imu_cam": T_imu_cam[:n],
            "intrinsics": intrinsics[:n],
            "resolution": resolution[:n],
            "calib_accel_bias": [0.0] * 9,
            "calib_gyro_bias": [0.0] * 12,
            "imu_update_rate": 1000.0,
            # IMU noise densities measured on a still headset (accel ~5e-4 m/s^2/sqrt(Hz), gyro ~3.4e-5
            # rad/s/sqrt(Hz)) x ~5 for margin. Monado's values (0.016 / 0.000282) are 30x / 8x higher,
            # which made Basalt barely trust the IMU: wander at rest and drift on fast turns.
            "accel_noise_std": [0.003] * 3,
            "gyro_noise_std": [0.00015] * 3,
            "accel_bias_std": [0.001] * 3,
            "gyro_bias_std": [0.0001] * 3,
            "cam_time_offset_ns": 0,
            "vignette": []}}

    os.makedirs(OUT, exist_ok=True)
    for n in (2, 5):
        with open(os.path.join(OUT, f"rifts_calib_{n}.json"), "w") as fh:
            json.dump(calib_for(n), fh, indent=4)

    if not os.path.exists(BASALT_CONFIG): # release package: rifts_config.json is already included
        print("wrote", OUT)
        return
    config = json.load(open(BASALT_CONFIG))
    # de-oculus changes to the stock config:
    #  - 4 pyramid levels (was 3): a fast head turn moves features 25-50 px between the 30 Hz
    #    head-tracking frames, more than 3 levels can follow; losing them likely makes the
    #    position drift with every turn
    #  - 40 px detection grid (was 60): ~2x the features per camera, for dim rooms
    config["value0"]["config.optical_flow_levels"] = 4
    config["value0"]["config.optical_flow_detection_grid_size"] = 40
    with open(os.path.join(OUT, "rifts_config.json"), "w") as fh:
        json.dump(config, fh, indent=4)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
