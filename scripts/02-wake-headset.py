"""
de-oculus step 2: wake the Rift S over USB, with no Meta software.

Uses the same HID commands as the open-source OpenHMD/Monado Rift S driver.
Talks only to the headset's generic HID interface (already on Windows' own
HidUsb driver), so no driver changes are needed. Nothing is written to disk
except wake-log.txt to recordings\.

Setup:  py -m pip install hidapi
Run:    py scripts/02-wake-headset.py        (Ctrl+C to stop; the screen turns off again)
"""
import os, sys, time, subprocess, datetime

try:
    import hid
except ImportError:
    sys.exit("Missing package. Run:  py -m pip install hidapi")

VID, PID = 0x2833, 0x0051
INTF_HMD = 6
LOG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs", "wake-log.txt")
log_f = open(LOG, "w", encoding="utf-8")

def log(msg):
    line = f"[{datetime.datetime.now():%H:%M:%S}] {msg}"
    print(line)
    log_f.write(line + "\n"); log_f.flush()

def feature(dev, data, label):
    try:
        n = dev.send_feature_report(bytes(data))
        log(f"  {label}: sent {len(data)} bytes -> {n}")
        return n
    except Exception as e:
        log(f"  {label}: FAILED ({e})")
        return -1

CAMERA_REPORT = [
    0x05, 0x01, 0x00, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xf0, 0xf0, 0xf0,
    0xf0, 0xf0, 0x26, 0x00, 0x40, 0x7a, 0x04, 0x00, 0x00, 0xa7, 0x04, 0x00, 0x00, 0xa7, 0x04, 0x00,
    0x00, 0xa5, 0x04, 0x00, 0x00, 0xa8, 0x04, 0x00, 0x00]

def hmd_enable(dev, on):
    if on:
        feature(dev, [0x07, 0xa3, 0x01], "report 0x07 (unknown init)")
    feature(dev, [0x14, 1 if on else 0], "report 0x14")
    feature(dev, [0x0A, 2 if on else 0], "radio to controllers")
    if not on:
        feature(dev, [0x08, 0], "screen OFF")
    feature(dev, [0x02, 1 if on else 0], "prox sensor + IMU")
    cam = list(CAMERA_REPORT); cam[1] = 1 if on else 0
    feature(dev, cam, "camera streaming")

def ps(cmd):
    try:
        r = subprocess.run(["powershell", "-NoProfile", "-Command", cmd],
                           capture_output=True, text=True, timeout=30)
        return (r.stdout + r.stderr).strip()
    except Exception as e:
        return f"(powershell failed: {e})"

def snapshot(title):
    log(f"--- {title} ---")
    log("Present monitors:\n" + ps(
        "Get-PnpDevice -Class Monitor -PresentOnly | Format-Table -AutoSize Status,FriendlyName,InstanceId | Out-String -Width 200"))
    log("Present Rift S USB devices:\n" + ps(
        "Get-PnpDevice -PresentOnly | Where-Object InstanceId -match 'VID_2833' | Format-Table -AutoSize Status,Class,FriendlyName,InstanceId | Out-String -Width 220"))
    log("Desktop screens (what Windows is drawing on):\n" + ps(
        "Add-Type -AssemblyName System.Windows.Forms; [System.Windows.Forms.Screen]::AllScreens | ForEach-Object { '{0}  {1}x{2} at ({3},{4})' -f $_.DeviceName,$_.Bounds.Width,$_.Bounds.Height,$_.Bounds.X,$_.Bounds.Y }"))

def main():
    log(f"hidapi version: {getattr(hid, '__version__', '?')}")
    infos = hid.enumerate(VID, PID)
    for i in infos:
        log(f"found HID: intf={i['interface_number']} usage_page=0x{i['usage_page']:04x} usage=0x{i['usage']:04x} path={i['path']!r}")
    hmd = [i for i in infos if i["interface_number"] == INTF_HMD]
    if not hmd:
        sys.exit("Rift S HMD interface (6) not found. Is the headset plugged in (USB + DisplayPort)?")

    snapshot("BEFORE wake")

    dev = hid.device()
    dev.open_path(hmd[0]["path"])
    dev.set_nonblocking(1)
    log("Opened HMD interface. Enabling headset...")
    hmd_enable(dev, True)
    feature(dev, [0x08, 1], "screen ON (forced, ignoring prox sensor)")

    t0 = time.time(); last_ka = 0; snapped = False
    counts = {}
    try:
        while True:
            now = time.time()
            if now - last_ka >= 1.0:
                try:
                    dev.send_feature_report(bytes([0x93, 0x01, 0xb8, 0x0b, 0x00, 0x00]))
                except Exception as e:
                    log(f"keepalive failed: {e}")
                last_ka = now
            data = dev.read(64)
            while data:
                rid = data[0]
                counts[rid] = counts.get(rid, 0) + 1
                if rid == 0x66 and counts[rid] <= 3:
                    log(f"status report 0x66: prox={data[1]}")
                data = dev.read(64)
            if not snapped and now - t0 > 8:
                log(f"report counts so far: { {hex(k): v for k, v in counts.items()} } (0x65 = IMU data)")
                snapshot("AFTER wake (8s)")
                snapped = True
                log("Leave it running and look in the headset / at your monitors. Ctrl+C to stop.")
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        log(f"report counts: { {hex(k): v for k, v in counts.items()} }")
        log("Turning headset off...")
        hmd_enable(dev, False)
        dev.close()
        log("Done.")

if __name__ == "__main__":
    main()
