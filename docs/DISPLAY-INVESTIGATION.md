# Known issue: faint "bulge / wave" in the centre of view (Rift S, de-oculus driver)

Status: **open**. Under Meta's software the same headset shows none of this, so the cause
is somewhere in how de-oculus + SteamVR present the image, or in something Meta does that we
have not been able to observe yet.

## Symptom

- A soft bulge or wave in the middle of the view, always where you are looking (lens centre).
- Visible when turning the head; also reported while holding still at an angle.
- Straight lines on a flat world-fixed grid (`20-grid-test.py`) bow very slightly near the
  centre; looking up bows them upward.
- Present in every app: SteamVR dashboard, SteamVR's own background, overlays and games.
- Present with one eye closed (not a stereo / IPD problem).
- Same `20-grid-test.py` grid under Meta's runtime looks perfectly straight.

## Ruled out (with evidence)

| Suspect | How it was tested | Result |
|---|---|---|
| Lens map content | `19-compare-measure.py`: driver map vs fresh Meta measurement | ~0.7 px rms, no bias, centre to edge |
| Lens map orientation | tuner flips (mirror X / Y, swap eyes) | original orientation is the only correct one |
| Lens map shape tweaks | overall size, k1, k2, centre size, centre shift X/Y | every change made it worse -> Meta's map is the best fit |
| What SteamVR receives | `18-display-check.py` (client-side projection, eye-to-head, ComputeDistortion vs map) | exact match (0.00000) |
| Distortion mesh density | `distortion_mesh_resolution` 49 -> 128 (confirmed in vrcompositor log) | no change |
| Meta eye pose / FOV dependence | measurement tool v2: HmdToEyePose orientation, symmetric-FOV passes | eyes not rotated, +-31.75 mm; map identical for Meta FOV and symmetric FOV (~1 px) |
| IPD handling | IPD only moves the virtual eyes; map stays on the physical lens centres | correct; also symptom is monocular |
| Head position / neck model / eye offset | camera tracking off, neck model 0, eyes-forward slider -6..+10 cm | no change |
| Camera tracking (Basalt) | `slam_enabled` false | no change |
| Prediction / latency | `22-prediction-check.py` | 30 ms ahead: median 0.16 deg, 90% 0.33 deg while turning |
| Frame pacing | SteamVR stats | 0 dropped, 0 reprojected |
| Panel scan-out sweep | scan-out compensation experiment | no visible effect (and effect too small in theory) |
| Gravity correction during turns | gating + strength slider | no change |
| Display tilt vs IMU | pitch/roll/yaw offset sliders | no change |
| Controllers / USB thread load | controllers disabled; later moved to their own thread | no change |
| Panel commands over USB | Wireshark + USBPcap capture of Meta's startup (`meta-startup.pcapng`) | Meta sends the same commands; extras are only a 1 Hz clock read (0x22), status reads (0x96, 0x03) and a read-then-write-0 of 0x8E. No display/persistence/overdrive command |

## Real bugs found and fixed along the way

- **IMU integration assumed 1000 Hz.** The Rift S IMU runs at ~988 Hz (1.012 ms per sample,
  confirmed in the USB capture). Integration now uses the headset timestamps.
- **Rotation ran ~1.6% slow vs Meta** (box test: Meta 88.8 deg, de-oculus 87.4 deg for the same
  physical turn). `gyro_gain` 1.016 matches Meta (89.2 deg). Root cause of the 1.6% not yet
  found; the gain is a stop-gap.
- Tuner reset itself to defaults on every start (double `json.load`).
- Controller config bytes were read at the wrong offset.

## The one link not yet verified

Our lens map came from Meta's **post-distortion mirror** (`ovrMirrorOption_PostDistortion`).
Everything downstream of that matches to ~1 px. If Meta's real panel output differs from its
mirror (an adjustment applied after the mirror copy), we would reproduce the mirror faithfully
and still be wrong on the panel.

Attempts to observe Meta's real output:
- Phone camera through the lens: not enough resolution.
- RenderDoc, launching `OVRServer_x64.exe` directly (service stopped) + an in-process helper
  calling RenderDoc's StartFrameCapture/EndFrameCapture (`capture-src/`, `23-capture-meta.ps1`):
  RenderDoc hooked a D3D11 device but it showed "Not Presenting" and the capture was empty.
  On AMD, Meta presents through LiquidVR Direct-to-Display, which AMD only exposes to headset
  vendors; RenderDoc does not see that work.

Next step: observe the frame OVRServer hands to the GPU for the headset (see
`docs/LIQUIDVR-CAPTURE.md` once written). A DisplayPort capture device would answer the
question directly.

## Tools

`09-lens-tuner.py`, `18-display-check.py`, `19-compare-measure.py`, `20-grid-test.py`,
`21-rotation-check.py`, `22-prediction-check.py`, `10-measure-lens.ps1` (+ `measure-src/`),
`23-capture-meta.ps1` (+ `capture-src/`), `24-export-capture.py`.

## Lead (2026-12-14): Meta's per-headset distortion cache

Meta's runtime keeps `%LOCALAPPDATA%\Oculus\Distortion\oculus_vr_oculus_rift_s_<serial>.dime`,
a zip with `meta.json` (`"api":"d3d11"`, `"headset_rotation":90`, `"discrete":11`) and per eye
`<eye>_pin.N` / `<eye>_ctl.N` for N = 0..10. `pin` is a 256x256 float4 grid of view-direction
tangents (x, y, sentinel, 0) in panel-native orientation, 16.02 px spacing, starting ~116 px
outside the eye image. The 11 variants differ only by a small r^2-shaped shift along the
panel-native x axis (eye vertical), up to ~0.005 tan. `ctl` is not understood yet.

Variant 0 is smooth (a degree-8 fit matches it to 0.2 px) but differs from our mirror-derived
map by 2.7 px rms (up to ~10 px) in a smooth wave across the lens - the likely error of the
measurement's brightness inversion (piecewise-linear between the 0.25/0.5/0.75 flats).
`25-lut-from-meta-cache.py` builds the driver map from variant 0 (keeping the measured colour
fringe offsets); the mirror-derived map is kept as `lens_lut_mirror.txt`.
The cache files are per-unit Meta data and are not committed to the repository.
