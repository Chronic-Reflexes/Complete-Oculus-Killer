"""Records the two front cameras for hand tracking work, while SteamVR runs, and calls out what to do.

Uses the driver's passthrough pictures, so it works with any build. Saves to recordings/hands-<time>/:
NNNNN.jpg (front-left above front-right) and times.csv (picture, seconds, driver's picture number, motion).
The pictures show the room: never share or commit them.
"""
import ctypes, mmap, os, queue, struct, subprocess, sys, threading, time
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMG = 640*480
STEPS = [("open", "Hold both hands open and still, palms facing away from you.", 7), ("turn", "Turn them over slowly. Palms up, then down.", 8),
         ("pinch", "Pinch thumb and index finger, slowly, five times.", 9), ("fist", "Make a fist and open it, five times.", 9),
         ("point", "Point with your index fingers.", 5), ("thumb", "Thumbs up.", 5), ("reach", "Reach out far, then bring them in close.", 8),
         ("sides", "Move your hands out to the sides, and back.", 8), ("fast", "Wave them around fast.", 6),
         ("cross", "Cross one hand over the other.", 7)]


def say(text):
    subprocess.Popen(["powershell", "-NoProfile", "-Command", "Add-Type -AssemblyName System.Speech; "
                      "(New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('%s')" % text], creationflags=0x08000000)


def main():
    tick = ctypes.windll.kernel32.GetTickCount64; tick.restype = ctypes.c_uint64
    m = mmap.mmap(-1, 64+2*IMG, tagname="deoculus_passthrough")
    def alive(): struct.pack_into("<QI", m, 24, tick(), 0)
    t0 = time.time(); first = struct.unpack_from("<I", m, 8)[0]
    while struct.unpack_from("<I", m, 8)[0] == first:
        alive(); time.sleep(.05)
        if time.time()-t0 > 8:
            say("No camera pictures. Is SteamVR running?"); print("No camera pictures: is SteamVR running?"); return 1
    d = os.path.join(ROOT, "recordings", time.strftime("hands-%Y-%m-%d-%H%M%S")); os.makedirs(d)
    q = queue.Queue(400); done = []
    def save():
        while True:
            it = q.get()
            if it is None: return
            Image.frombytes("L", (640, 960), it[1]).save(os.path.join(d, "%05d.jpg" % it[0]), quality=93); done.append(it[0])
    ws = [threading.Thread(target=save) for _ in range(2)]
    for w in ws: w.start()
    say("Recording hands. Get ready."); end = time.time()+4
    while time.time() < end: alive(); time.sleep(.05)
    n, last, start = 0, -1, time.perf_counter()
    with open(os.path.join(d, "times.csv"), "w") as f:
        for name, text, secs in STEPS:
            print(text, flush=True); say(text); end = time.perf_counter()+secs+2
            while time.perf_counter() < end:
                alive(); s = struct.unpack_from("<I", m, 8)[0]
                if s == last or s & 1: time.sleep(.002); continue
                b = m[64:64+2*IMG]
                if struct.unpack_from("<I", m, 8)[0] != s: continue
                last = s
                try: q.put_nowait((n, b))
                except queue.Full: continue
                f.write("%d,%.4f,%d,%s\n" % (n, time.perf_counter()-start, s, name)); n += 1
    say("Done. Thank you.")
    for _ in ws: q.put(None)
    for w in ws: w.join()
    print("Saved %d pictures to %s" % (len(done), d))
    open(os.path.join(ROOT, "logs", "record-hands.txt"), "w").write("ok %d %s\n" % (len(done), d))
    return 0


if __name__ == "__main__":
    try: r = main()
    except Exception as e:
        open(os.path.join(ROOT, "logs", "record-hands.txt"), "w").write("failed: %r\n" % e); raise
    time.sleep(4); sys.exit(r)
