"""Sets up Complete Oculus Killer on this PC. Started by Install.bat (install) / Uninstall.bat (--uninstall).

1. checks that the driver files are there and SteamVR is closed
2. reads YOUR headset's factory calibration (needed for camera and controller tracking)
3. makes a lens map from Meta's cache for your headset, if Meta's software has run here before
4. registers the driver with SteamVR
"""
import glob, json, os, shutil, subprocess, sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DRV = os.path.join(HERE, "driver", "deoculus")
SCRIPTS = os.path.join(HERE, "scripts")
STEAMVR = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR"


def steamvr_dir():
    try:
        with open(os.path.join(os.environ["LOCALAPPDATA"], "openvr", "openvrpaths.vrpath"), encoding="utf-8-sig") as f:
            for p in json.load(f).get("runtime", []):
                if os.path.exists(os.path.join(p, "bin", "win64", "vrpathreg.exe")):
                    return p
    except (KeyError, OSError, ValueError):
        pass
    return STEAMVR if os.path.exists(os.path.join(STEAMVR, "bin", "win64", "vrpathreg.exe")) else None


def running(*names):
    out = subprocess.run(["tasklist"], capture_output=True, text=True, errors="replace").stdout.lower()
    return any(n in out for n in names)


def step(text):
    print("\n== " + text, flush=True)


def script(name):
    return subprocess.run([sys.executable, os.path.join(SCRIPTS, name)]).returncode == 0


def stop(text):
    sys.exit("\nSTOPPED: " + text)


def main():
    vr = steamvr_dir()
    if not vr:
        stop("SteamVR was not found. Install it from Steam, start it once, then run this again.")
    if running("vrserver.exe", "vrmonitor.exe"):
        stop("SteamVR is open. Close it, then run this again.")
    reg = os.path.join(vr, "bin", "win64", "vrpathreg.exe")
    if "--uninstall" in sys.argv:
        subprocess.run([reg, "removedriver", DRV])
        print("\nRemoved from SteamVR. You can delete this folder now.")
        return

    step("Checking files")
    win64 = os.path.join(DRV, "bin", "win64")
    missing = [d for d in ("driver_deoculus.dll", "basalt.dll") if not os.path.exists(os.path.join(win64, d))]
    if missing:
        stop("%s missing. Use the release zip, or build it first (see README.md)." % " and ".join(missing))
    sys32 = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32")
    if any(not os.path.exists(os.path.join(sys32, d)) for d in ("msvcp140.dll", "vcruntime140_1.dll", "concrt140.dll")):
        stop("the Visual C++ runtime is missing. Install https://aka.ms/vs/17/release/vc_redist.x64.exe, then run this again.")

    step("Reading your headset's factory calibration (headset plugged in)")
    fw = os.path.join(HERE, "firmware")
    want = [os.path.join(fw, n) for n in ("0e-imu-calibration.json", "0f-camera-calibration.json")]
    if not script("08-dump-firmware.py") or not all(os.path.exists(p) for p in want):
        stop("could not read the headset. Plug in the Rift S (USB and DisplayPort) and close Meta's software. If it "
             "still fails, stop the \"Oculus VR Runtime Service\" in Windows' Services, then run this again.")
    if not script("16-make-slam-calib.py"):
        stop("could not make the camera calibration (see the message above).")

    step("Settings and lens map")
    tuning = os.path.join(DRV, "tuning.json")
    if os.path.exists(tuning):
        print("keeping your existing settings")
    else:
        shutil.copy(os.path.join(DRV, "tuning.default.json"), tuning)
    if os.path.exists(os.path.join(DRV, "lens_lut.txt")):
        print("keeping your existing lens map")
    elif glob.glob(os.path.join(os.environ.get("LOCALAPPDATA", ""), "Oculus", "Distortion", "*.dime")):
        if not script("25-lut-from-meta-cache.py"):
            print("That didn't work - using the general Rift S lens settings instead.")
    else:
        print("No Meta lens data on this PC - using the general Rift S lens settings.")

    step("Registering with SteamVR")
    pyw = os.path.join(os.path.dirname(sys.executable), "pythonw.exe")
    menu = {"source": "builtin", "applications": [{
        "app_key": "deoculus.menu", "launch_type": "binary", "binary_path_windows": pyw,
        "arguments": "\"%s\"" % os.path.join(DRV, "deoculus_menu.py"), "is_dashboard_overlay": True,
        "strings": {"en_us": {"name": "de-oculus", "description": "de-oculus floor calibration"}}}]}
    with open(os.path.join(DRV, "deoculus_menu.vrmanifest"), "w", encoding="utf-8") as f:
        json.dump(menu, f, indent="\t")
    if subprocess.run([reg, "adddriver", DRV]).returncode:
        stop("SteamVR did not accept the driver.")
    print("\nDONE. Don't move or delete this folder: SteamVR loads the driver from here."
          "\nClose Meta's software, then start SteamVR.")


if __name__ == "__main__":
    main()
