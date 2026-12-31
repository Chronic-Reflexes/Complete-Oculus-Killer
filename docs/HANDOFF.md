# de-oculus handoff (2026-12-16)

State of the project, how it fits together, and exactly where work stopped. Read this first,
then `docs/DISPLAY-INVESTIGATION.md` (display/lens history) and `docs/LENS-MAPS.md`.

## Update 2026-12-23: image stretching ("spaghettification") fixed

**Symptom.** Moving the view stretched the game image: forward zoomed it out from the centre, sideways
skewed it. Strong with OVR Advanced Settings' space drag, faint when leaning, absent with the
thumbstick, absent under Meta's software. World-fixed overlays (`20-grid-test.py`) stayed perfect.

**Cause.** Just before showing a game frame, SteamVR's compositor (2.19.7, `LateLatchHmdPose`) shifts it
to the newest head position. Games that send no depth (VRChat: `NumFramesWithDepth: 0`) are treated as a
flat sheet **2 m away**; the 2.0 is hard-coded in `vrcompositor.exe`. An 11 cm move between render and
display (space drag at ~2 m/s) scales the picture by 5.8%. Meta's compositor does this step itself, so it
never happens there.

**Fix** (`driver_main.cpp`: `CreateFarImagePoint`, `UpdateFarImagePoint`, `RemoveFarImagePoint`).
SteamVR takes the sheet's distance from the gaze point instead when the setting
`steamvr/gazeDepReprojectEnable2` is on. The driver turns it on and sends a point 100 m ahead through
`IVRDriverInput::UpdateEyeTrackingComponent` (10 Hz), with active/valid/tracked all false, so it does not
claim eye tracking. Scaling drops to 0.1%. Confirmed by the owner in VRChat.

- Live setting: `far_image_m` in `tuning.json` (default 100; 0 = SteamVR's own 2 m sheet, for A/B tests).
- Log line: `[deoculus] game image is shifted as if 100 m away (setting error 0)`.
- `gazeDepReprojectEnable2` is **undocumented** (not in the SDK header or SteamVR's default settings).
  If the stretching returns after a SteamVR update, check this first.
- The switch is removed on a normal shutdown. After a crash it stays on until de-oculus next runs and
  closes normally. A different headset using SteamVR's own compositor should not run with it on.
- Trade-off: near objects no longer get a position correction between render and display.

Ruled out on the way: motion smoothing, frame rate, `sceneRotationOnlyReprojection` (ignored unless the
game sends depth), `forceSystemLayerUseAppPoses`, controller jitter, FOV, IPD, the lens map.

**Lens map, right eye (fixed).** `25-lut-from-meta-cache.py` had the rows and columns of Meta's grid
swapped, so the bottom of the right eye repeated one line of the image (a ~55 px strip). Rows run along the
eye image's **x** (right to left), columns along **y** (bottom to top); this corrects the axis note in
`DISPLAY-INVESTIGATION.md`. The 11 variants are IPDs: 0 = 63.5 mm, then 73.5 down to 53.5 in 2 mm steps
(63.5 skipped). Old map: `lens_lut.before-axis-fix.txt`.

**Hidden-area mask (off, broken).** `hidden_area.h` + `hidden_area` in `default.vrsettings`. SteamVR
accepts the mask (9.9% of the image) but both eyes were scrambled with it on. SteamVR also trims its own
lens mesh with it (coverage 100% -> 75%); that step is the suspect, not confirmed. Keep it `false` until
this is understood.

**Basalt start (built, one good start logged).** The first start now also waits for the headset to be
calm (`steady.h`; feeds the 0.3 s average accelerometer to Basalt, which takes "down" from one sample).
First start afterwards: 0.27 deg tilt (was 26.7). Restarts use the same check instead of `rest_t_ > 0.5`.

**Drift from taking the headset off and on (confirmed: only a minor jump left).** Off the head, the front
cameras usually see almost nothing, so Basalt's position wandered and the put-back restart continued from
there. `worn_spot.h` remembers where the headset was last worn (median of 3-1 s before "not worn"); if the
front cameras were blind for 0.5 s or more while it was off (3 s or longer), Basalt restarts from that spot.

**Room map (written, tested offline, not yet on the headset).** Basalt keeps only 7 keyframes, so it cannot
recognise the room. `room_map.h` (features, stereo distance, matching; no OpenCV) and `room_map_worker.h`
(own low-priority thread) do that.
- Saved: up to 150 views of ~400 room points (256-bit fingerprint + 3D position) and the headset pose, in
  `driver/deoculus/slam/room_map.bin`. No images, but it describes the owner's room: never commit it.
- Looks up the position at SteamVR start, after a Basalt restart and at put-on. Needs 25 agreeing points,
  "down" within 4 deg of the motion sensor, and two pictures in a row that agree. Gives up after 20 s worn.
- Never moves the player in the middle of play; there it only checks every 2 s and logs the drift.
- New views are saved only while the position is confirmed. An unknown place becomes a separate part and is
  joined to the rest once a known view turns up.
- `room_map` in `tuning.json`: 1 = on (default), 0 = off (live). To forget the room: close SteamVR and delete
  `room_map.bin`.
- Offline result (29 saved camera dumps, 4 days): different places at most 12 points, none accepted; accepted
  matches within 0.5 cm (median) and 7.5 cm (worst) of an independent OpenCV solution.
- Known limits: very different light (lit vs dark) does not match, so each needs its own views. Test images
  are packed by `room-map-test/pack.py`; that folder holds pictures of the room, never commit it.
- Log lines start with `[deoculus room]`.

**Base stations in the headset's cameras (branch `openhouse`; measures only, off by default).** 2.0 base
stations show up in the camera pictures as sharp dots that blink with their rotor speed (50.05-54.11 Hz, one
speed per channel), so the pictures tell which station it is. Checked on a 90 s recording: channel 2, no other.
Saved controller-exposure pictures show two stations at once (front pair; left side + top camera).
- `base_finder.h` recognises them, `space_align.h` works out heading + shift between head tracking and the base
  stations' room from the rays (needs 2 stations). Simulated: trackers within ~1.2 cm (median) with 2 stations,
  ~0.6 cm with 4, no matter how long head tracking slides. Not yet run on the headset.
- `base_align: 1` in `tuning.json` turns it on. Writes `slam/base-log.txt` (every 10 s) and
  `slam/base-stations.txt` (positions and labels SteamVR gives). Moves nothing.
- Station positions come from SteamVR's lighthouse driver, so openhouse (github.com/YusufOzmen01/openhouse,
  MIT, a drop-in replacement for that driver) isn't needed for this. It would work the same way.
- Unknown until it runs: whether stock SteamVR puts the channel number in the station's mode label, and
  whether Space Calibrator shifts the station positions too.
- Next: publish the headset and controllers in the base stations' room, steered slowly like the room map.

**Still open**
- Two head poses ~44 m off (~1 ms) seen once in a recording as tracking left its rest state; probably a race.
- While leaning, the per-frame view position is ~1 mm rms off a smooth path (spikes 5-6 mm); 0.08 mm on Meta.
- `gyro_gain`: the table below says 1.000, but `tuning.json` has 1.016, and with it the Dec 19 recording
  reads 0.996 of the Vive tracker. Re-measure before changing it.

Originals from before these changes: `backups/backup-2026-12-23/`. Test tools: `reprojection-test.py`,
`warp-capture.py`, `warp-compare.py` (de-oculus vs Meta).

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
- Build + register the driver: `powershell -ExecutionPolicy Bypass -File .\scripts\06-build-and-register.ps1`.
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
recording), analysis in `scripts/analysis/` (see below).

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

**Accelerometer scale and bias are ruled out** (Dec 16, six still poses, 8 s each, recorded
separately once the owner said each side was stable). Every axis is within 0.13% of correct;
the forward axis reads 0.1% high. The ~3% low-Z hint from the tracker run was an artifact of
that analysis (small timing and smoothing differences between the headset sensor and the
tracker), not a sensor error. The upward bias is 0.028 m/s², which camera tracking already
estimates and removes. Local reference captures: `driver/deoculus/slam/sixpos/` (do not commit).

## Where work stopped / next steps (in order)

The accelerometer is not what makes position drift as the head turns. Remaining suspects:

1. **Gyro offset at startup — in the driver, needs a restart test.** The raw gyro is off by about
   1°/s on this unit. The fusion already learned it while the headset sat still, but that value
   used to start at zero every launch, and Basalt never saw it. The driver now keeps it in
   `driver/deoculus/slam/gyro_bias.txt` (not committed), loads it before the first sample, and
   subtracts it from the gyro sent to the fusion and to Basalt. It rewrites the file after 5 s
   of stillness and again when the headset stops. Owner: let it sit still once so the file
   exists, restart SteamVR, and see whether the first minute no longer drifts. Saving/loading a
   room map is still a bigger option.
2. **Camera-side limits:** two cameras in a dim room. Raising `optical_flow_levels` to 4 was the
   biggest single improvement, because fast turns were dropping features. More light, or further
   tracking tuning, is the next lever there.
3. **Automatic calibration during use (what end users get), aimed at the gyro offset** rather than
   accelerometer scale. Learn slowly from clean data only, apply before the IMU reaches Basalt
   and the fusion, and persist it. The six-position accelerometer result is the reference that
   accel scale does not need this.
4. Rework the room-light correction (needs much better-conditioned light positions) or drop it.
5. Optional: exact Fisheye62 (with tangential terms) in Basalt instead of the KB4 fit; small gain.
6. Deferred by the owner: the root cause of occasional Basalt freezes (the watchdog restarts it).

## Parked (2026-12-17): GPU pyramids and tracking

Do not start this until the owner unparks it. The idea is to build the 4-level pyramids and run
pattern-24 tracking on the GPU, across the cameras of one frame. That is the image work in front
of the solver, and it is the candidate for a 30 fps vision baseline.

The VIO solve stays on the CPU. The dense system is about 3 states × 15 degrees of freedom plus up
to 7 keyframes × 6, factored with Eigen LDLT inside a sequential Levenberg-Marquardt loop (up to 7
iterations). A GPU solve of that matrix does not change the frame rate.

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
- `scripts/analysis/pipeline_vs_tracker.py`: per-stage drift, fast error and timing vs the tracker,
  plus drift vs cumulative turning (`DEOCULUS_ROOT` = folder holding `tracker-check.csv` and
  `driver/deoculus/slam/pipeline.csv`).
- `scripts/analysis/imu_lever_and_accel.py`: IMU lever arm from accelerometer physics, an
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
