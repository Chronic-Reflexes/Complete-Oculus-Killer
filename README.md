# Complete Oculus Killer

Runs the **Oculus Rift S** in SteamVR on Windows without Meta's software: a SteamVR driver with camera-based
head tracking, Touch controller tracking, lens correction and an in-headset menu.

This is a hobby project, developed and tested on **one** headset and one PC (AMD RX 6600, Windows 11). Expect
rough edges.

**Only the Rift S is supported.** Support for the original Rift (CV1) or other headsets isn't planned here. If you
want to add it, you're welcome to, but you'd be the one maintaining it.

## Install the ready-made version

You need Windows 10/11 (64-bit), a processor with AVX2 (nearly all from 2013 on), SteamVR, [Python 3](https://www.python.org/downloads/) with the "py launcher"
option, and the [Visual C++ runtime](https://aka.ms/vs/17/release/vc_redist.x64.exe).

1. Download the zip from [Releases](../../releases) and unzip it somewhere it can stay. SteamVR loads the driver
   from that folder.
2. Plug in the headset. Close SteamVR and Meta's software.
3. Run `Install.bat`. It reads your own headset's factory calibration, sets up the lens correction and registers
   the driver with SteamVR.
4. Start SteamVR.

To remove it, close SteamVR and run `Uninstall.bat`, then delete the folder.

**The picture.** If Meta's software has been used with this headset on this PC, the installer makes an exact lens
map from the data Meta left behind. Otherwise it uses general Rift S lens settings, which are close but not matched
to your unit. `Open tuner.bat` changes settings while SteamVR runs.

**If something goes wrong**
- *Could not read the headset*: check the cables and close Meta's software. If that isn't enough, stop the
  "Oculus VR Runtime Service" in Windows' Services.
- *Anything else*: the log is `C:\Program Files (x86)\Steam\logs\vrserver.txt`, in the lines with `[deoculus`.
  Read it before posting it in public: it can contain folder names from your PC.

## Build it yourself

You need Git, CMake, and Visual Studio 2022 with "Desktop development with C++", plus everything above. Building
Basalt also needs Ninja and [LLVM](https://github.com/llvm/llvm-project/releases) (clang) in `C:\Program Files\LLVM`.

```
git clone https://github.com/Chronic-Reflexes/Complete-Oculus-Killer.git
cd Complete-Oculus-Killer
```

1. **Basalt** (the camera tracking, slow: 30-60 minutes and several GB, only needed once):
   `powershell -ExecutionPolicy Bypass -File .\scripts\15-build-basalt.ps1 -Vcpkg C:\vcpkg`
   It downloads Basalt, adds this project's changes (`basalt-win/basalt-deoculus.patch`) and builds it. The
   `-Vcpkg` folder is created if it isn't there. To skip this step, copy the DLLs from
   `driver\deoculus\bin\win64` in the release zip into the same folder here.
2. **The driver**: run `Build driver.bat`.
3. **Set up this headset**: run `Install.bat`.

After changing the code, only step 2 is needed, with SteamVR closed.

## Folders

| Folder | What |
|---|---|
| `driver-src/` | The SteamVR driver (C++) |
| `driver/deoculus/` | The folder SteamVR loads |
| `scripts/` | Build, setup, tuning and test scripts |
| `docs/` | `HANDOFF.md` (how it all works, current state) and the display investigation |
| `*-src/` | Small test and measuring programs |
| `logs/`, `recordings/` | Where the scripts write their results (not in Git) |

[LENS-MAPS.md](LENS-MAPS.md) explains how lens maps are measured.

## Credits

Made by **[Chronic-Reflexes](https://github.com/Chronic-Reflexes)**: the idea, the direction, and all the testing in the headset.
Most of the code was written with **Claude** (Anthropic).

The Rift S USB protocol comes from **OpenHMD** and **Monado** (Jan Schmidt's Rift S work). Camera tracking is
**Basalt**, in Monado's version. The release also contains OpenCV, oneTBB, {fmt} and zlib; their licences are in
the zip. Not affiliated with Meta.
