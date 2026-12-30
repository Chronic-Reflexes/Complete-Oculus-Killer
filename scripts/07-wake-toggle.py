"""
de-oculus step 7: same as step 3, plus keyboard control of the screen while SteamVR runs.
  t = toggle screen OFF then ON again (re-initialise the panel after SteamVR starts sending video)
  0 = screen off,  1 = screen on
Writes wake-log-v3.txt.

(Step 3 notes follow.)

Changes from step 2:
  - does the same handshake reads the driver does first (device info, firmware
    report, IMU config) before enabling anything
  - opens and reads all 3 HID interfaces (6 = HMD, 7 = status/prox, 8 = controllers)
  - turns the screen on when the proximity sensor says someone is wearing it
  - watches in the background for the headset's monitor (OVR0012), the USB3 hub
    (PID 2051) and the cameras (PID 4051) appearing, with timestamps

Run:  py scripts/03-wake-v2.py      then PUT THE HEADSET ON (or cover the sensor between
the lenses with a finger). Ctrl+C after ~20 s. Writes wake-log-v2.txt.
"""
import os, sys, time, struct, subprocess, datetime, threading

try:
    import hid
except ImportError:
    sys.exit("Missing package. Run:  py -m pip install hidapi")

VID, PID = 0x2833, 0x0051
LOG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs", "wake-log-v3.txt")
import msvcrt
log_f = open(LOG, "w", encoding="utf-8")
lock = threading.Lock()
T0 = time.time()

def log(msg):
    line = f"[{datetime.datetime.now():%H:%M:%S} +{time.time()-T0:5.1f}s] {msg}"
    with lock:
        print(line); log_f.write(line + "\n"); log_f.flush()

def hexs(b): return " ".join(f"{x:02x}" for x in b)

def send(dev, data, label):
    try:
        n = dev.send_feature_report(bytes(data)); log(f"  {label}: -> {n}")
    except Exception as e:
        log(f"  {label}: FAILED ({e})")

def get(dev, rid, length, label):
    try:
        b = bytes(dev.get_feature_report(rid, length))
        log(f"  {label} (0x{rid:02x}): {len(b)} bytes: {hexs(b[:48])}{' ...' if len(b) > 48 else ''}")
        return b
    except Exception as e:
        log(f"  {label} (0x{rid:02x}): FAILED ({e})"); return b""

CAMERA_REPORT = [
    0x05, 0x01, 0x00, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xf0, 0xf0, 0xf0,
    0xf0, 0xf0, 0x26, 0x00, 0x40, 0x7a, 0x04, 0x00, 0x00, 0xa7, 0x04, 0x00, 0x00, 0xa7, 0x04, 0x00,
    0x00, 0xa5, 0x04, 0x00, 0x00, 0xa8, 0x04, 0x00, 0x00]

def hmd_enable(dev, on):
    if on: send(dev, [0x07, 0xa3, 0x01], "report 0x07")
    send(dev, [0x14, 1 if on else 0], "report 0x14")
    send(dev, [0x0A, 2 if on else 0], "controller radio")
    if not on: send(dev, [0x08, 0], "screen OFF")
    send(dev, [0x02, 1 if on else 0], "prox sensor + IMU")
    cam = list(CAMERA_REPORT); cam[1] = 1 if on else 0
    send(dev, cam, "camera streaming")

# ---------- background watcher for Windows-side changes ----------
WATCH_PS = (
    "$m = @(Get-PnpDevice -Class Monitor -PresentOnly | Where-Object InstanceId -match 'OVR' | ForEach-Object { $_.InstanceId + ' [' + $_.Status + ']' });"
    "$u = @(Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_2833&PID_(2051|4051)' } | ForEach-Object { $_.InstanceId + ' [' + $_.Status + ']' });"
    "'MON=' + ($m -join ' | '); 'USB3=' + ($u -join ' | ')")
stop = threading.Event()

def watcher():
    last = None
    while not stop.is_set():
        try:
            r = subprocess.run(["powershell", "-NoProfile", "-Command", WATCH_PS],
                               capture_output=True, text=True, timeout=20)
            state = r.stdout.strip()
        except Exception as e:
            state = f"watch error: {e}"
        if state != last:
            log("WINDOWS: " + state.replace("\n", "  ||  ")); last = state
        stop.wait(1.5)

def main():
    log(f"hidapi {getattr(hid, '__version__', '?')}")
    infos = {i["interface_number"]: i for i in hid.enumerate(VID, PID)}
    if 6 not in infos:
        sys.exit("Rift S HMD interface not found. Is it plugged in?")
    devs = {}
    for n in (6, 7, 8):
        if n in infos:
            d = hid.device(); d.open_path(infos[n]["path"]); d.set_nonblocking(1); devs[n] = d
    log(f"opened interfaces: {sorted(devs)}")
    hmd = devs[6]

    threading.Thread(target=watcher, daemon=True).start()
    time.sleep(2.5)

    log("Handshake reads:")
    info = get(hmd, 0x06, 256, "device info")
    if len(info) >= 8:
        v, h, _u, hz = struct.unpack_from("<HHHB", info, 1)
        log(f"  -> panel {h}x{v} @ {hz} Hz")
    get(hmd, 0x01, 43, "firmware report")
    imu = get(hmd, 0x09, 256, "IMU config")
    if len(imu) >= 21:
        log(f"  -> IMU {struct.unpack_from('<I', imu, 1)[0]} Hz")

    log("Keys in this window: t = toggle screen off/on, 0 = off, 1 = on, Ctrl+C = quit")
    log("Enabling headset:")
    hmd_enable(hmd, True)
    send(hmd, [0x08, 1], "screen ON (forced)")
    screen_on = True

    counts = {}; last_ka = 0; prox = None; last_summary = time.time()
    try:
        while True:
            now = time.time()
            if now - last_ka >= 1.0:
                try: hmd.send_feature_report(bytes([0x93, 0x01, 0xb8, 0x0b, 0x00, 0x00]))
                except Exception as e: log(f"keepalive FAILED: {e}")
                last_ka = now
            for n, d in devs.items():
                data = d.read(256)
                while data:
                    rid = data[0]; key = f"if{n}:0x{rid:02x}"
                    counts[key] = counts.get(key, 0) + 1
                    if rid == 0x66:
                        p = data[1] != 0
                        if p != prox:
                            log(f"PROX SENSOR: {'worn' if p else 'not worn'}  (raw: {hexs(data[:16])})")
                            prox = p
                            pass
                    elif not rid in (0x65, 0x67) and counts[key] <= 3:
                        log(f"report {key}: {hexs(data[:24])}")
                    data = d.read(256)
            while msvcrt.kbhit():
                k = msvcrt.getwch().lower()
                if k == 't':
                    log("KEY t: toggling screen OFF -> ON")
                    send(hmd, [0x08, 0], "screen OFF")
                    time.sleep(0.5)
                    send(hmd, [0x08, 1], "screen ON")
                elif k == '0':
                    log("KEY 0"); send(hmd, [0x08, 0], "screen OFF")
                elif k == '1':
                    log("KEY 1"); send(hmd, [0x08, 1], "screen ON")
            if now - last_summary >= 5:
                log(f"report counts: {counts}"); last_summary = now
            time.sleep(0.004)
    except KeyboardInterrupt:
        pass
    finally:
        log(f"final report counts: {counts}")
        log("Turning headset off...")
        hmd_enable(hmd, False)
        stop.set()
        for d in devs.values(): d.close()
        log("Done.")

if __name__ == "__main__":
    main()
