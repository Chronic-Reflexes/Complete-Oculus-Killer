"""
de-oculus step 8: read the headset's factory calibration out of its firmware.
Read-only: these are the same reads Monado does at startup. Saves files into
the "firmware" folder to recordings\:
  0x0b serial number, 0x0d proximity threshold, 0x0e IMU calibration,
  0x0f camera calibration, 0x10 display colour calibration, 0x12 lens calibration
Run (SteamVR and the wake script closed):  py scripts/08-dump-firmware.py
"""
import os, sys, time, struct
import hid

VID, PID, INTF_HMD = 0x2833, 0x0051, 6
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "firmware")
BLOCKS = {0x0B: "serial", 0x0D: "proximity-threshold", 0x0E: "imu-calibration",
          0x0F: "camera-calibration", 0x10: "display-color-calibration", 0x12: "lens-calibration"}

def read_chunk(dev, block, pos, length):
    req = bytearray(64); req[0] = 0x4A; req[2] = block
    struct.pack_into("<I", req, 3, pos); req[7] = length
    send = True
    for _ in range(40):
        if send:
            dev.send_feature_report(bytes(req))
        buf = bytes(dev.get_feature_report(0x4A, 64))
        if buf[:7] == bytes(req[:7]):
            return buf
        send = buf[1] == 0x00
        time.sleep(0.002)
    raise IOError(f"timeout reading block 0x{block:02x} at 0x{pos:x}")

def read_block(dev, block):
    hdr = read_chunk(dev, block, 0, 0x0C)
    length = struct.unpack_from("<I", hdr, 16)[0]
    if length < 0x0C or length == 0xFFFFFFFF:
        return None
    data = bytearray()
    pos = 0
    while pos < length:
        n = min(56, length - pos)
        buf = read_chunk(dev, block, pos + 0x0C, n)
        data += buf[8:8 + n]
        pos += n
    return bytes(data)

def main():
    os.makedirs(OUT, exist_ok=True)
    infos = [i for i in hid.enumerate(VID, PID) if i["interface_number"] == INTF_HMD]
    if not infos:
        sys.exit("Rift S not found")
    dev = hid.device(); dev.open_path(infos[0]["path"])
    for block, name in BLOCKS.items():
        try:
            data = read_block(dev, block)
        except Exception as e:
            print(f"0x{block:02x} {name}: FAILED {e}"); continue
        if data is None:
            print(f"0x{block:02x} {name}: empty"); continue
        text = data.rstrip(b"\0")
        is_json = text[:1] == b"{"
        path = os.path.join(OUT, f"{block:02x}-{name}." + ("json" if is_json else "bin"))
        with open(path, "wb") as f:
            f.write(text if is_json else data)
        print(f"0x{block:02x} {name}: {len(data)} bytes -> {path}")
    dev.close()

if __name__ == "__main__":
    main()
