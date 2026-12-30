# Lens maps: measuring and contributing headset lens corrections

Complete Oculus Killer runs Oculus headsets in SteamVR **without Meta's software**.
To look right through the lenses, every frame has to be pre-warped to cancel the
lens distortion, with the colour fringing corrected separately for red, green and blue.
The exact correction isn't published anywhere. Hand-tuning gets close, but it never
feels quite right.

A **lens map** is that correction, measured from Meta's own software one time.
After that, the headset runs with the same correction Meta uses, and Meta's
software is no longer needed. This page explains how lens maps are made and how to
contribute one for a headset model that doesn't have one yet.

> **Status:** the capture process below has been used to measure an Oculus Rift S.
> The one-step contributor tool and the `lensmaps/` folder described here are being
> built. Until they land, this page is the plan the tool is being built against.

---

## How it works

The measurement only uses the **public Oculus PC SDK**. It doesn't use any of
Meta's code or internal files.

1. A small capture program connects to Meta's PC runtime like any VR app would.
2. It asks the runtime for the headset's per-eye field of view, pixel density at the
   lens centre, and where each eye's image goes on the panel.
3. It shows a series of test frames, locked to the headset so head movement doesn't matter:
   - three **flat grey** frames (25%, 50%, 75%), used to measure any brightness or
     colour adjustment the runtime applies to each pixel;
   - two **gradient** frames, where each pixel's brightness encodes its own
     horizontal or vertical position.
4. For each frame it reads back the runtime's **post-distortion mirror**, which is the
   exact image sent to the panel, after lens and colour-fringe correction.
   Averaging 16 frames per test reduces noise.
5. The gradients are decoded per pixel and per colour channel. That gives, for every
   panel pixel, the viewing direction Meta's runtime shows there.
6. A smooth fit (currently a degree-8 2D polynomial per eye and channel) removes the
   capture's quantisation noise and fills areas outside the lens view. The fit is
   then sampled on a regular grid. That grid is the lens map.

The driver uses the map directly: for each point on the panel, it looks up which part
of the rendered image belongs there.

### Results so far (Oculus Rift S)

| Check | Result |
|---|---|
| Optical centre found by the capture (left / right eye) | pixel 607,717 / 671,717 |
| Factory lens centres stored in the headset's firmware | 604,719 / 669,717 |
| Fit error versus Meta's actual output | about 2 px (99th percentile), the limit of the capture precision |
| Pixel density at the lens centre (runtime) | 823.3 px per unit tangent |

The measured optical centres match the firmware calibration, which is a good sign
the capture is decoding positions correctly.

---

## What you need to contribute a map

- A headset that **Meta's PC runtime can still drive** (see "Which headsets" below).
- Windows, with the **Meta Horizon Link** app installed and the headset detected.
- **Unknown Sources** turned on in the Link app (Settings > General). Without it, the
  runtime hides the capture program's frames and every capture comes back blank.
- The **Oculus PC SDK**, downloaded yourself from Meta's developer site. It isn't
  included in this repository (see "Licensing" below).
- Visual Studio 2022 build tools (C++) and CMake.

## Capturing (planned one-step flow)

1. Close SteamVR and any other VR app.
2. Start the Meta Horizon Link app and check that the headset shows as connected.
3. **Put the headset on and keep it on** for the whole capture (about 20 seconds).
   The runtime stops showing frames when it thinks nobody is wearing the headset.
4. Run the capture script. It builds the capture tool against your SDK, checks that
   the runtime is really drawing, captures, fits the map and writes one file:
   `<Model>_<date>.lensmap.json`.
5. Check the summary it prints (see the review checklist below) and submit the file.

If the summary says the runtime is **not visible** or the mirror is **blank**, check
Unknown Sources and make sure the headset was worn during the capture.

## The lens map file (planned format)

One JSON file per capture:

```jsonc
{
  "format": "complete-oculus-killer-lensmap",
  "version": 1,
  "headset": {
    "model": "Oculus Rift S",
    "firmware": "…",
    "unit_id": "a1b2c3d4"          // anonymous short hash, never the serial number
  },
  "captured_with": {
    "runtime_version": "…",        // Meta runtime version string
    "sdk_version": "1.64",
    "date": "2026-12-13"
  },
  "panel": {
    "resolution": [2560, 1440],    // as the runtime reports it
    "eye_viewports": { "left": [0, 0, 1280, 1440], "right": [1280, 0, 1280, 1440] }
  },
  "fov_tan": {                     // runtime DefaultEyeFov, per eye
    "left":  { "up": 1.0, "down": 1.150368, "left": 0.965689, "right": 1.035530 },
    "right": { "up": 1.0, "down": 1.150368, "left": 1.035530, "right": 0.965689 }
  },
  "pixels_per_tan_at_center": 823.28,
  "quality": {
    "optical_centre_px": { "left": [607, 717], "right": [671, 717] },
    "coverage": { "left": 0.733, "right": 0.733 },  // fraction of each eye the lens shows
    "fit_error_px_p99": 2.3
  },
  "colour_gain": { "r": 0.97, "g": 1.06, "b": 0.88 },  // runtime per-channel brightness, informational
  "grid": {
    "step_px": 16, "width": 81, "height": 91,
    // per eye: rows top->bottom, columns left->right, each cell = view tangents
    // [Rx, Ry, Gx, Gy, Bx, By]  (x right, y down), in eye-viewport pixel space
    "left":  [ /* width*height*6 numbers */ ],
    "right": [ /* … */ ]
  }
}
```

The current Rift S build reads the same grid from a plain-text `lens_lut.txt`.
The JSON format above replaces that once the contributor tool lands.

## Review checklist (for submitted maps)

- [ ] Optical centres are close to the headset's firmware lens centres, where the
      headset stores them (Rift S: within a few pixels).
- [ ] Fit error is around 2–3 px at the 99th percentile. Much higher usually means the
      headset moved or wasn't worn during the capture.
- [ ] Both eyes are covered, and coverage is similar for left and right.
- [ ] The field of view matches what the runtime reports for that model.
- [ ] No serial number or other personal information in the file.
- [ ] Ideally, someone with the same model has tried it in the headset and confirmed
      straight lines stay straight when turning your head.

## Which headsets

**The driver only supports the Rift S.** This table is only about which headsets the measuring method could work
for, if someone wants to add support for another one themselves.

| Headset | Can it be measured? | Notes |
|---|---|---|
| Oculus Rift S | Yes | Done. Needs Unknown Sources on. |
| Oculus Rift (CV1) | Should work | Same runtime path. Not tested yet. |
| Quest 1/2/3/Pro over Link | Needs a test | Link streams the image instead of sending it straight to a panel, so the mirror may not reflect the headset's own lens correction. One test capture is needed before accepting these. |

Only headsets that Meta's PC runtime still drives can be measured. If Meta drops
support for a model, existing maps for it still work.

## Things to know

- **Maps vary a little per unit.** Each headset has its own factory lens calibration,
  and a capture includes it. A contributed map is a good default for the same model,
  but measuring your own headset is always a bit better, so the tool stays easy to
  run on your own unit.
- **Privacy.** Captures read the headset serial number from the runtime. Submitted
  files must only contain the anonymous `unit_id`.
- **Licensing.** Lens maps are measurements (numbers describing the optics), and
  sharing them is fine. The capture tool is our own code, but it is built against
  Meta's Oculus PC SDK, which Meta licenses separately. Contributors download the SDK
  and build the tool themselves. Nothing from the SDK, and no program built from it,
  goes into this repository unless the SDK licence clearly allows it.

## Credits

The USB protocol used to wake and talk to the Rift S comes from the open-source
**OpenHMD** and **Monado** projects (Jan Schmidt's Rift S driver work), which made
this project possible.
