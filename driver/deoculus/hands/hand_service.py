"""Hand tracking helper: started by the driver when "hand_tracking" is on in tuning.json.

Runs next to SteamVR in its own process, so a problem here can't take SteamVR down. The driver puts the
two front pictures into shared memory while both controllers lie still; this writes the hands' joints back.
Layout of "deoculus_hands": see driver-src/src/hand_link.h.

  hand_service.py --check     load the models, time them, and stop
Recording for development: a file record_hands (content = seconds) next to the driver makes it save the
pictures to recordings/hands-<time>/. They show the room: never share or commit them.
"""
import mmap, os, struct, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
DRV = os.path.dirname(HERE)
ROOT = os.path.dirname(os.path.dirname(DRV))
IMG, IMGS, SIZE = 640*480, 4096, 4096+2*640*480
WIN = os.name == "nt"
LOG = os.path.join(HERE, "hands-log.txt")


def log(*a):
    line = time.strftime("%H:%M:%S ")+" ".join(str(x) for x in a)
    if sys.stdout: print(line, flush=True)
    try:
        with open(LOG, "a", encoding="utf-8") as f: f.write(line+"\n")
    except OSError: pass


def tick():
    if WIN:
        import ctypes
        ctypes.windll.kernel32.GetTickCount64.restype = ctypes.c_uint64
        return ctypes.windll.kernel32.GetTickCount64()
    return int(time.monotonic()*1000)


def open_map():
    if WIN: return mmap.mmap(-1, SIZE, tagname="deoculus_hands")
    f = open("/dev/shm/deoculus_hands", "r+b"); return mmap.mmap(f.fileno(), SIZE)


class Speed:
    """Full model if this PC keeps up with the cameras, the light one if not."""
    def __init__(self, cams, ht):
        self.ht, self.cams, self.kind, self.ms = ht, cams, "full", []
        self.hands = ht.Hands(cams, "full")

    def add(self, ms, follower):
        self.ms.append(ms)
        if len(self.ms) < (15 if self.kind == "full" else 90): return  # too slow shows at once
        med = sorted(self.ms)[len(self.ms)//2]
        log("%.0f ms per picture (%s model), %d hand(s)" % (med, self.kind, len(follower.known)))
        self.ms = []
        if med > 28 and self.kind == "full":
            self.kind = "lite"; self.hands = self.ht.Hands(self.cams, "lite"); follower.h = self.hands


def check():
    import numpy as np, handtrack as ht
    cams = ht.load_cams(os.path.join(DRV, "slam", "rifts_calib_5.json"))
    img = np.random.default_rng(0).integers(0, 90, (480, 640), np.uint8)
    for kind in ("full", "lite"):
        h = ht.Hands(cams, kind); a = np.array([0, -.5, -.86]); up = np.array([0, .86, -.5])
        for _ in range(12): h.landmarks(0, img, a, up, .5); h.palms(0, img, views=[1])
        print("%s model: %.1f ms per hand and camera, search %.1f ms per view" % (kind, np.median(h.ms["landmark"]), np.median(h.ms["palm"])))
    print("Hand tracking is ready.")


def main():
    if WIN:
        import ctypes
        k = ctypes.windll.kernel32
        k.CreateMutexW(None, False, "deoculus_hands_running")
        if k.GetLastError() == 183: return                  # already running
        k.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)     # below normal: the game goes first
    try: os.remove(LOG)
    except OSError: pass
    import numpy as np, cv2, handtrack as ht
    cv2.setNumThreads(1)
    cams = ht.load_cams(os.path.join(DRV, "slam", "rifts_calib_5.json"))
    sp = Speed(cams, ht); fol = ht.Follower(sp.hands)
    m = open_map(); last = -1; rec = None; rseq = struct.unpack_from("<I", m, 256)[0] & ~1
    log("ready")
    trig = os.path.join(DRV, "record_hands"); looked = 0
    while True:
        now = time.monotonic()
        struct.pack_into("<Q", m, 24, tick())
        quit_, = struct.unpack_from("<I", m, 32); alive, = struct.unpack_from("<Q", m, 48)
        if quit_ or tick()-alive > 10000: log("SteamVR closed or hand tracking switched off"); break
        if now-looked > .5:
            looked = now
            if rec is None and os.path.exists(trig):
                try: secs = float(open(trig).read().strip() or 60)
                except (OSError, ValueError): secs = 60
                try: os.remove(trig)
                except OSError: pass
                d = os.path.join(ROOT, "recordings", time.strftime("hands-%Y-%m-%d-%H%M%S")); os.makedirs(d, exist_ok=True)
                rec = dict(dir=d, end=now+min(secs, 180), n=0, t=open(os.path.join(d, "times.csv"), "w"))
                struct.pack_into("<I", m, 40, 1); log("recording to", d)
            if rec and now > rec["end"]:
                rec["t"].close(); log("recorded", rec["n"], "pictures"); rec = None; struct.pack_into("<I", m, 40, 0)
        seq, want, t_us = struct.unpack_from("<IIq", m, 8)
        if seq == last or seq & 1:
            time.sleep(.002 if want or rec else .05); continue
        a = np.frombuffer(m, np.uint8, 2*IMG, IMGS).copy()
        if struct.unpack_from("<I", m, 8)[0] != seq: continue  # overwritten meanwhile
        last = seq; a = a.reshape(2, 480, 640)
        if rec:
            cv2.imwrite(os.path.join(rec["dir"], "%05d.jpg" % rec["n"]), a.reshape(960, 640), [cv2.IMWRITE_JPEG_QUALITY, 95])
            rec["t"].write("%d,%d\n" % (rec["n"], t_us)); rec["n"] += 1
        if not want: fol.known = []; continue
        t0 = time.perf_counter()
        try: res = fol.step([a[0], a[1]], t_us*1e-6)
        except Exception as e:                                 # one odd picture must not end it
            log("error:", repr(e)); fol.known = []; res = [None, None]
        sp.add((time.perf_counter()-t0)*1e3, fol)
        rseq += 2; struct.pack_into("<I", m, 256, rseq-1); struct.pack_into("<q", m, 264, t_us)
        for s, h in enumerate(res):
            o = 272+s*288
            if h is None: struct.pack_into("<I", m, o, 0); continue
            struct.pack_into("<I4f63f", m, o, 1, h["presence"], h["trigger"], h["grip"],
                             float(h["index_bent"])+2*float(h["thumb_down"]), *map(float, h["joints"].reshape(-1)))
        struct.pack_into("<I", m, 256, rseq)
    if rec: rec["t"].close()


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    try: check() if "--check" in sys.argv else main()
    except Exception as e:
        log("stopped:", repr(e)); raise SystemExit(1)
