# de-oculus handoff (2026-12-16)

State of the project, how it fits together, and exactly where work stopped. Read this first,
then `docs/DISPLAY-INVESTIGATION.md` (display/lens history) and `docs/LENS-MAPS.md`.

## Goal and ground rules

Run an Oculus Rift S on Windows **without any Meta software**, as a SteamVR driver (C++), with
Python helper tools. The owner also uses Vive Tracker 3.0 full-body tracking (Base Station 2.0,
Space Calibrator). Windows-native only (no WSL).

The owner wants issues fixed **at the root**, not band-aided. Rules that still apply:

- Commit/push only when the owner asks.
- No cracking, DRM or anti-cheat bypass. Hooking Meta's processes is for observation only.
- Never put Meta code, the Meta SDK, or binaries built from it in the repo.
- Never commit per-unit data: Meta's `.dime` cache, firmware dumps, lens maps (`lens_lut*.txt`),
  `rifts_calib*.json`, captures/recordings/CSVs, `driver/deoculus/controllers/`, `gyro_scale.txt`,
  `tuning.json`. Lens maps must never contain serial numbers. (`.gitignore` covers these.)
- When copying Steam config, copy only `chaperone_info.vrchap` and `steamvr.vrsettings`.
- Don't write to the controller flash; controller calibration stays in software.
- End users must not need manual calibration routines. Manual tests are for development and
  verification only. Calibration should be learned automatically during use (see "Next steps").

## Layout and build

- Project on the owner's PC: `E:\custom apps\de-oculus` (repo root).
- Build + register the driver: `powershell -ExecutionPolicy Bypass -File .\06-build-and-register.ps1`.
  Restart SteamVR after building.
- Basalt (Monado's fork, VIT API) is built separately by `15-build-basalt.ps1` into `basalt.dll`.
  The tree is fetched locally, not in the repo.
- Head-tracking calibration for Basalt: `16-make-slam-calib.py` writes
  `driver/deoculus/slam/rifts_calib_{2,5}.json` from the headset's factory calibration
  (`firmware/0e-imu-calibration.json`, `0f-camera-calibration.json`), plus `rifts_config.json`.
- Logs: `C:\Program Files (x86)\Steam\logs\vrserver.txt` (lines start with `[deoculus ...]`);
  Basalt's own output goes to `driver/deoculus/slam/basalt-log.txt`.
- Live tuning: `09-lens-tuner.py` (tabs: Head rotation / Head position / Head cameras / Controllers /
  Display & lens). It writes `driver/deoculus/tuning.json`, which the driver re-reads live. Click a
  slider, then use the arrow keys for single steps.

### Main source files (`driver-src/src/`)

| File | What |
|---|---|
| `driver_main.cpp` | SteamVR provider, HMD and Touch devices, pose output, head-position pipeline, Basalt glue, watchdogs, tuning, recorders |
| `rift_s_device.{h,cpp}` | HID: IMU (1 kHz) + orientation fusion (Mahony + gravity), SlamCorrect, IMU history, proximity, camera exposure reports |
| `head_kf.h` | **New:** head-position Kalman filter (position, velocity, accel bias), IMU-driven, with delayed Basalt position updates |
| `slam_tracker.{h,cpp}` | Basalt VIT wrapper |
| `rift_s_camera.h`, `constellation.{h,cpp}`, `ctrl_ekf.h`, `rift_s_controllers.*` | Cameras, LED constellation tracking, controller EKF |
| `light_map.h` | Room-light landmarks (drift correction is now **off by default**, see below) |

## Head tracking pipeline (as of now)

1. IMU samples (1 kHz, factory-rectified, times `gyro_gain`) go to the orientation fusion **and** to Basalt.
2. Camera frames: two front cameras at 30 Hz go to Basalt. The frame time is the **raw camera
   timestamp** (`slam_mid_exposure` = 0) + `camera_time_offset_ms` (0).
3. Basalt outputs an IMU-point pose ~60-90 ms late. Its rotation gently corrects the fusion
   (`slam_orientation` = 1, gain 0.05; it now accounts for corrections already applied since the
   pose's time). Its position goes into **`head_kf.h`**, applied at its own moment, with the IMU
   samples after it replayed.
4. The pose sent to SteamVR: filter position + the headset-origin offset (`-DeviceFromImu`) +
   optional `eye_forward_m`, with `poseTimeOffset` = real pose age (~1 ms).

### Settings that are now right (defaults in the driver and the tuner)

| Setting | Value | Why |
|---|---|---|
| `gyro_gain` | **1.000** | The Vive tracker shows the gyro matches Lighthouse to 0.3% (yaw 0.9986). The old 1.016 was wrong and was also fed to Basalt |
| `slam_mid_exposure` | **0** | The camera timestamp already marks mid-exposure. "+ half exposure" shifted frames 3-7 ms, varying with auto-exposure |
| Basalt `optical_flow_levels` | **4** (was 3) | Fast turns move features 25-50 px per 30 Hz frame; 3 levels lost them, so drift built up with every turn. **Biggest single improvement.** 5 was tried; the owner prefers 4 |
| Basalt `optical_flow_detection_grid_size` | **40** (was 60) | ~2x the features, for dim rooms |
| Basalt IMU noise (`rifts_calib`) | accel **0.003**, gyro **0.00015** | Measured on a still headset (density ~5e-4 / 3.4e-5), x~5 margin. Monado's 0.016 / 0.000282 were 30x / 8x too high, so Basalt barely trusted the IMU |
| `light_correction` | **0** | It applied up to 12 cm "drift" estimates at 2 cm/s from noisy light fixes, which made the position bounce. Needs a rework before re-enabling |
| `head_filter` | 1 | The new Kalman filter. 0 = old bridge + 0.1 s glide (that glide caused the "momentum" after stops) |
| `slam_cam_count` | 2 | With 5 cameras Basalt fell 250-500 ms behind (24 of 30 frame sets/s) and froze |
| `slam_orientation` | 1 | When 0, the gyro heading drifted 24° from Basalt and positions moved in the wrong direction. The driver now follows our heading when it's 0, but keep it at 1 |
| `max_motion_blur_px` | 0 | The motion exposure cap didn't help |
| `neck_forward_m` / `neck_up_m` | 0.02 / 0 (owner's) | Only used with camera tracking off |
| `eye_forward_m` | ~0.01 (owner testing) | Now a slider; with camera tracking on, sets where the virtual eyes sit |

The owner reports the turning/lean artefact is now ~5 mm or less after some play.

## Measurements to compare against (Vive tracker fixed to the visor front)

Tools: `27-tracker-check.py` (30 s, 15 s countdown; also triggers the driver's pipeline
recording), analysis in `tools/analysis/` (see below).

| | Dec 15 (before fixes) | Dec 16 13:00 (current settings) |
|---|---|---|
| Rotation vs Lighthouse | gain 1.016 wrong | 0.38° rms, 0 ms lag at gain 1.000 |
| Position timing | ~25 ms late | 0 ms; predicted pose exactly +25 ms |
| Fast position error (drift removed) | 1.4-2.5 cm | **0.84 cm** |
| **Slow drift vs cumulative turning** | ~1.3 cm / 100° | **~1.1 cm / 100°** (45 cm over 4,100° of hard swinging in 30 s, ~27 cm of it downward) |
| Still on the table (20 s) | Basalt wander 7-10 mm | not re-measured since the noise change |

Ruled out with data: camera extrinsics and intrinsics (Meta's own online-refined calibration,
found in `%LOCALAPPDATA%\Oculus\insideout\*.map` as `vision::Fisheye62CameraModel` + `T_cam_body`,
matches factory within 0.04-0.19° / ≤1.8 mm); the IMU lever arm (accelerometer physics vs the
tracker puts the IMU ~1 cm behind the tracker, matching factory `DeviceFromImu`); the KB4 lens
approximation (≤0.3 px over most of the image, ≤0.9 px at the front-right camera's edges, since
the tangential terms are dropped). Also ruled out: double pose updates, pose age, angular
acceleration, prediction scale.

## Where work stopped / next steps (in order)

1. **Six-position accelerometer test (development only).** The owner was setting the headset down
   for it. Trigger a 90 s pipeline recording (write `90` to `driver/deoculus/record_pipeline` via a
   tmp file + rename). Place the headset still ~8 s each: upright, upside down, left side, right
   side, front down, front up. Then fit per-axis scale + bias so |a| = 9.81 m/s² at rest. The tracker
   run hinted the z (forward/back) axis reads ~3% low. Accelerometer scale errors are the leading
   suspect for the remaining drift-with-turning (and its downward component), now that Basalt
   trusts the IMU more.
2. **Automatic IMU calibration during use (what end users get).** Learn accel scale/bias online:
   (a) gather still moments at many orientations (head pauses, headset on the desk) and solve
   |a| = g; (b) compare accelerometer-integrated velocity changes with Basalt's over 1-2 s windows.
   Learn slowly from clean data only, apply before the IMU reaches Basalt and the fusion, and
   **persist** it (like the controllers' `filter_offsets_*.txt`). Validate against step 1.
3. **Restarts get worse at first:** Basalt re-learns its IMU biases from zero each session (no
   persisted state). Feed bias-corrected IMU data (our learned gyro bias is ~1°/s on this unit), and
   persist the learned values between sessions. Saving/loading a room map is a bigger option.
4. Rework the room-light correction (needs much better-conditioned light positions) or drop it.
5. Optional: exact Fisheye62 (with tangential terms) in Basalt instead of the KB4 fit; small gain.
6. Deferred by the owner: the root cause of occasional Basalt freezes (the watchdog restarts it).

## Debugging tools added this session

- **Pipeline recorder:** write N (seconds) to `driver/deoculus/record_pipeline` and the driver
  writes `driver/deoculus/slam/pipeline.csv` with every head-tracking stage: `imu` (rectified a/g),
  `frame` (camera time, time given to Basalt, exposure), `basalt` (IMU-point pos/vel/quat),
  `kf` (innovation, filter state), `sent` (final pose). `host_us` is the steady clock (= Python's
  `perf_counter` on Windows), so it lines up with `27-tracker-check.py`. Note that `dev_us` → host
  in the analysis uses `min(host - dev)` over the IMU samples (the logged mapping column lost
  precision).
- `27-tracker-check.py`: SteamVR head (current + 25 ms predicted) vs a Vive tracker.
- `28-camera-timing-sweep.py`: steps `camera_time_offset_ms` through a list while recording vs the
  tracker.
- `tools/analysis/pipeline_vs_tracker.py`: per-stage drift, fast error and timing vs the tracker,
  plus drift vs cumulative turning (`DEOCULUS_ROOT` = folder holding `tracker-check.csv` and
  `driver/deoculus/slam/pipeline.csv`).
- `tools/analysis/imu_lever_and_accel.py`: IMU lever arm from accelerometer physics, an
  accelerometer scale check, and Basalt error split into timing vs lever.
- Log lines worth watching: `[deoculus head] position filter ...` (camera vs IMU prediction, mm),
  `[deoculus slam] camera frames ... latency`, `turning: cameras vs IMU rotation ...`,
  `at rest, cameras' up vs accelerometer's up`, `start-up tilt difference`, `head pose age when sent`.

## Robustness fixes this session

- Runaway watchdog: Basalt over 2 m/s for 1 s, or more than 6 m from start, makes the driver ignore
  it and restart it. When the headset is put back on after 3+ s off, Basalt restarts only if it
  moved more than 0.5 m meanwhile (waits up to 2 s for stillness). Tracking is **not** paused on
  the proximity sensor: it reports "not worn" for seconds during hard leans.
- SlamCorrect counted the same error several times (Basalt is ~70 ms late): fixed by tracking the
  corrections already applied.
- Changing `camera_time_offset_ms` restarts Basalt cleanly.

## Environment notes for the next agent

- The owner's PC is reached through the desktop bridge (stage/commit files). The Linux VM on the PC
  often fails to start (low disk space on the PC), so analysis was done in the cloud workspace.
- Windows code can be syntax-checked in Linux with
  `x86_64-w64-mingw32-g++-posix -std=c++17 -fsyntax-only -Iinclude -Isrc src/<file>.cpp`
  (needs `hidapi.h` for `rift_s_device.cpp`).
- Unpushed work from before this session (motion-blur cap option, pose age) is included in this commit.
