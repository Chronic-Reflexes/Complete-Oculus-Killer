"""Rudimentary hand tracking for the Rift S front cameras. Used by hand_service.py.

Fisheye pair -> palm detection in an undistorted wide view of each camera -> 21 landmarks in a small
virtual camera aimed at each hand -> the two cameras' rays crossed -> 3D joints in headset space
(x right, y up, -z forward, metres; origin = the headset's motion sensor) -> pinch / fist.

Models: Google MediaPipe Hands (Apache-2.0), converted to ONNX. Nothing from Meta.
"""
import json, os, time
from concurrent.futures import ThreadPoolExecutor
import numpy as np, cv2, onnxruntime as ort

HERE = os.path.dirname(os.path.abspath(__file__))
TIPS, PIPS, MCPS = (4, 8, 12, 16, 20), (3, 6, 10, 14, 18), (2, 5, 9, 13, 17)


def quat_R(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class Cam:
    """Kannala-Brandt fisheye, pose in the headset frame."""
    def __init__(self, T, K):
        self.R = quat_R(T["qx"], T["qy"], T["qz"], T["qw"])
        self.p = np.array([T["px"], T["py"], T["pz"]])
        self.fx, self.fy, self.cx, self.cy = K["fx"], K["fy"], K["cx"], K["cy"]
        self.k = [K["k1"], K["k2"], K["k3"], K["k4"]]

    def project(self, d):  # d: directions in the headset frame (...,3)
        c = d @ self.R
        r = np.hypot(c[..., 0], c[..., 1])
        th = np.arctan2(r, c[..., 2])
        t2 = th * th
        rd = th * (1 + t2*(self.k[0] + t2*(self.k[1] + t2*(self.k[2] + t2*self.k[3]))))
        s = np.where(r > 1e-9, rd / np.maximum(r, 1e-9), 1.0)
        u, v = self.fx*c[..., 0]*s + self.cx, self.fy*c[..., 1]*s + self.cy
        bad = th > 1.45
        return np.where(bad, -1e4, u), np.where(bad, -1e4, v)


def load_cams(path, n=2):
    j = json.load(open(path))["value0"]
    ks = [i.get("intrinsics", i) for i in j["intrinsics"]]
    return [Cam(j["T_imu_cam"][i], ks[i]) for i in range(n)]


_B = {}
def _between(size, step):
    if size not in _B:
        i = np.arange(size); k = i//step; f = (i % step)/step; B = np.zeros((size, size//step+1), np.float32)
        B[i, k] = 1-f; B[i, k+1] = f; _B[size] = B
    return _B[size]


class View:
    """Pinhole camera at a real camera's position, any direction: columns = right, down, forward."""
    def __init__(self, fwd, down, fov, size):
        f = fwd / np.linalg.norm(fwd)
        r = np.cross(down, f); r /= np.linalg.norm(r)
        self.A = np.stack([r, np.cross(f, r), f], 1)
        self.size, self.f = size, size / 2 / np.tan(fov / 2)

    def rays(self, uv):
        uv = np.asarray(uv, float)
        d = np.stack([(uv[..., 0]-self.size/2)/self.f, (uv[..., 1]-self.size/2)/self.f, np.ones(uv.shape[:-1])], -1) @ self.A.T
        return d / np.linalg.norm(d, axis=-1, keepdims=True)

    STEP = 8
    def render(self, cam, img):
        # where each pixel comes from: worked out for every 8th, the rest in between (within 0.05 pixel)
        n = self.size//self.STEP; g = np.stack(np.meshgrid(np.arange(n+1)*self.STEP+.5, np.arange(n+1)*self.STEP+.5), -1)
        u, v = cam.project(self.rays(g))
        if u.min() > -9e3 and self.size == n*self.STEP:
            B = _between(self.size, self.STEP)
            return cv2.remap(img, B@u.astype(np.float32)@B.T, B@v.astype(np.float32)@B.T, cv2.INTER_LINEAR, borderValue=0)
        g = np.stack(np.meshgrid(np.arange(self.size)+.5, np.arange(self.size)+.5), -1)
        u, v = cam.project(self.rays(g))
        return cv2.remap(img, u.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR, borderValue=0)


def _anchors():
    a = []
    for stride, n in ((8, 2), (16, 6)):
        s = 192 // stride
        for y in range(s):
            for x in range(s):
                a += [((x+.5)/s, (y+.5)/s)] * n
    return np.array(a)


TONE = "log"
STEP_OK = .04
PITCH, FOV = [-5, -35, -65], 70
_clahe = cv2.createCLAHE(2.0, (4, 4))
def brighten(p):
    """Room pictures are dark with blown-out lamps: lift the dark parts without burning out the skin."""
    if TONE == "stretch":
        hi = max(40.0, np.percentile(p, 92))
        return np.clip(np.power(np.clip(p/hi, 0, 1), 0.7)*220, 0, 255).astype(np.uint8)
    if TONE == "raw": return p
    if TONE == "clahe": return _clahe.apply(p)
    c = np.cumsum(np.bincount(p.reshape(-1), minlength=256))/p.size
    lo = int(np.searchsorted(c, .05)); hi = max(50, int(np.searchsorted(c, .985))-lo)
    t = np.log1p(np.clip(np.arange(256)-lo, 0, None)/18)/np.log1p(hi/18)
    return np.clip(t*230, 0, 255).astype(np.uint8)[p]


class Hands:
    def __init__(self, cams, landmark="full", providers=("CPUExecutionProvider",)):
        o = ort.SessionOptions(); o.intra_op_num_threads = o.inter_op_num_threads = 1
        # One thread each, several looks side by side. Splitting one look over threads made them wait for each
        # other on a busy PC: 17 ms and more for what takes 3.
        self.pool = ThreadPoolExecutor(4)
        m = lambda n: ort.InferenceSession(os.path.join(HERE, "models", n + ".onnx"), o, providers=list(providers))
        self.cams, self.pd, self.lm = cams, m("palm_detection_full"), m("hand_landmark_" + landmark)
        self.anch, self.ms = _anchors(), {"palm": [], "landmark": []}
        # three views per camera, straight ahead to steeply down (hands live low)
        down = np.array([0, -1., 0])
        look = [(p, 0) for p in PITCH] + [(-30, 45), (-30, -45)]
        self.wide = [View(np.array([np.sin(y)*np.cos(a), np.sin(a), -np.cos(y)*np.cos(a)]), down, np.radians(FOV), 192) for a, y in np.radians(look)]
        self._maps = {}

    def _run(self, s, img, key):
        x = np.repeat(img[None, ..., None].astype(np.float32)/255, 3, -1)
        if s.get_inputs()[0].shape[1] == 3: x = x.transpose(0, 3, 1, 2)
        t = time.perf_counter(); r = s.run(None, {s.get_inputs()[0].name: x}); self.ms[key].append((time.perf_counter()-t)*1e3)
        return r

    def wide_picture(self, k, ci, img):
        if (k, ci) not in self._maps:
            v = self.wide[k]; g = np.stack(np.meshgrid(np.arange(v.size)+.5, np.arange(v.size)+.5), -1)
            self._maps[k, ci] = [a.astype(np.float32) for a in self.cams[ci].project(v.rays(g))]
        return cv2.remap(img, *self._maps[k, ci], cv2.INTER_LINEAR, borderValue=0)

    def palms(self, ci, img, thr=0.5, views=None):
        """[(score, centre ray, up ray direction, angular size)] of one camera."""
        out = []
        for k in (range(len(self.wide)) if views is None else views):
            v = self.wide[k]
            r = self._run(self.pd, brighten(self.wide_picture(k, ci, img)), "palm")
            box = next(a for a in r if a.shape[-1] == 18)[0]; sc = next(a for a in r if a.shape[-1] == 1)[0, :, 0]
            sc = 1/(1+np.exp(-np.clip(sc, -50, 50)))
            for i in np.argsort(-sc)[:40]:
                if sc[i] < thr: break
                b = box[i]/192; a = self.anch[i]
                w = b[2]; c = a + b[:2]; k = a + b[4:18].reshape(7, 2)
                up = k[2]-k[0]; up = up/(np.linalg.norm(up)+1e-9)       # wrist -> middle knuckle
                centre = c + up*w*0.5
                rc, ru, re = v.rays(np.array([centre, centre+up*.05, centre+np.array([-up[1], up[0]])*w*1.3])*192)
                out.append((sc[i], rc, ru-rc, 2*np.arccos(np.clip(rc@re, -1, 1))))
        keep = []
        for h in sorted(out, key=lambda h: -h[0]):
            if all(np.arccos(np.clip(h[1]@q[1], -1, 1)) > 0.35*(h[3]+q[3])/2*1.2 for q in keep): keep.append(h)
        return keep[:4]

    def landmarks(self, ci, img, rc, up, size):
        """21 landmark rays, presence, rightness, metric shape."""
        v = View(rc, -up, float(np.clip(size, .15, 1.6)), 224)
        r = self._run(self.lm, brighten(v.render(self.cams[ci], img)), "landmark")
        two = [a.reshape(-1) for a in r if a.size == 63]; one = [float(a.reshape(-1)[0]) for a in r if a.size == 1]
        p = two[0].reshape(21, 3)
        return dict(rays=v.rays(p[:, :2]), uv=p[:, :2], presence=one[0], right=one[1], shape=two[1].reshape(21, 3), view=v)

    @staticmethod
    def roi(rays, k=2.6):
        """Aim for the next look, from landmark rays."""
        c = rays[[0, 5, 9, 13, 17, 8, 12, 16]].mean(0); c /= np.linalg.norm(c)
        up = rays[9]-rays[0]
        ang = np.arccos(np.clip(rays@c, -1, 1)).max()
        return c, up, max(2*ang*1.35, .2)

    def process(self, imgs, thr=0.5, pthr=0.5, views=None):
        found = [[], []]
        seen = list(self.pool.map(lambda ci: self.palms(ci, imgs[ci], thr, views), (0, 1)))
        for ci in (0, 1):
            for s, rc, up, size in seen[ci]:
                l = self.landmarks(ci, imgs[ci], rc, up, size)
                if l["presence"] < pthr: continue
                l2 = self.landmarks(ci, imgs[ci], *self.roi(l["rays"]))
                if l2["presence"] > l["presence"]: l = l2
                l["palm"] = s; found[ci].append(l)
        self.found = found
        out, used = [], set()
        for a in found[0]:
            best = None
            for j, b in enumerate(found[1]):
                if j in used: continue
                h = self.stereo(a, b)
                if h and (best is None or h["gap"] < best[1]["gap"]): best = (j, h)
            if best: used.add(best[0]); out.append(best[1])
            else: out.append(self.other_eye(0, a, imgs, pthr))
        out += [self.other_eye(1, b, imgs, pthr) for j, b in enumerate(found[1]) if j not in used]
        out = [h for h in out if h]
        res = []
        for h in sorted(out, key=lambda h: h["gap"]):  # one hand once
            if all(np.linalg.norm(h["joints"].mean(0)-q["joints"].mean(0)) > .06 for q in res): res.append(h)
        return res

    def track(self, imgs, prev, pthr=0.4):
        """Next picture: look where each hand was, no search. Lost hands drop out."""
        out, jobs = [], []
        for h in prev:
            l = []; jobs.append(l)
            for ci in (0, 1):
                q = h["joints"]+h.get("step", 0)-self.cams[ci].p; q /= np.linalg.norm(q, axis=1, keepdims=True)
                c, up, size = self.roi(q)
                # a closing fist must not shrink the picture around itself until the wrist is cut off
                far = np.linalg.norm((h["joints"]-self.cams[ci].p).mean(0))
                size = max(size, 2.4*h["size"]/max(far, .1))
                l.append(self.pool.submit(self.landmarks, ci, imgs[ci], c, up, size*h.get("wider", 1)))
        for h, l in zip(prev, jobs):
            l = [x.result() for x in l]
            p = [x["presence"] for x in l]; n = None
            if min(p) >= pthr: n = self.stereo(*l)
            if n and not .72 < n["palm"]/h["size"] < 1.35: n = None  # hands don't change size
            if n is None and max(p) >= .6: n = self.one_eye(int(p[1] > p[0]), l[int(p[1] > p[0])], h)
            if n: n["was"] = h; out.append(n)
        return out

    def one_eye(self, ci, l, h):
        """Only one camera has a good look (the other is blocked, or sees it edge-on): keep the size this
        hand is known to have, and the distance close to where it was."""
        o, r = self.cams[ci].p, l["rays"]
        y = (l["shape"]-l["shape"].mean(0)) @ l["view"].A.T
        y = y*h["size"]/max(np.linalg.norm(y[9]-y[0]), 1e-3)
        P = np.eye(3)[None]-r[:, :, None]*r[:, None, :]
        was = (h["joints"]+h.get("step", 0)).mean(0); k, lam = .006**-2, .03**-2
        t = np.linalg.solve(k*P.sum(0)+lam*np.eye(3), k*np.einsum('nij,nj->i', P, o-y)+lam*was)
        X = y+t; e = np.linalg.norm(np.einsum('nij,nj->ni', P, X-o), axis=1)
        if np.median(e) > .015 or not .1 < np.linalg.norm(t-o) < 1.2: return None
        for i in range(21):  # each joint onto its ray
            X[i] = np.linalg.solve(np.eye(3)/.010**2+P[i]/.004**2, X[i]/.010**2+P[i]@o/.004**2)
        return dict(joints=X, raw=X, gap=0.0, residual=float(np.median(e)), palm=float(np.linalg.norm(X[9]-X[0])), scale=1.0,
                    right=l["right"], presence=l["presence"]*.8, a=l, b=l, mono=True, **gestures(X))

    def other_eye(self, ci, l, imgs, pthr):
        """Seen by one camera only: guess the distance from its size and look there with the other."""
        s, r = l["shape"], l["rays"]
        chord = np.linalg.norm(r[[5, 17, 9]]-r[0], axis=1).max(); real = np.linalg.norm(s[[5, 17, 9]]-s[0], axis=1).max()
        for scale in (1, .75, 1.35):
            P = self.cams[ci].p + r*float(np.clip(real/max(chord, 1e-3), .15, 1.0))*scale
            q = P-self.cams[1-ci].p; q /= np.linalg.norm(q, axis=1, keepdims=True)
            m = self.landmarks(1-ci, imgs[1-ci], *self.roi(q))
            if m["presence"] < pthr: continue
            h = self.stereo(*((l, m) if ci == 0 else (m, l)))
            if h: return h
        return None

    def stereo(self, a, b):
        """Cross the rays. None unless they meet at arm's reach like a hand of believable size."""
        da, db, w = a["rays"], b["rays"], self.cams[1].p-self.cams[0].p
        ab = (da*db).sum(1); den = 1-ab*ab
        if den.min() < 1e-6: return None
        s = ((da@w)-ab*(db@w))/den; t = (ab*(da@w)-(db@w))/den
        A, B = self.cams[0].p+da*s[:, None], self.cams[1].p+db*t[:, None]
        gap = np.linalg.norm(A-B, axis=1)
        if np.median(s) < .12 or np.median(s) > 1.1 or np.median(gap) > .02: return None
        J = (A+B)/2
        # Single-joint depth is noisy at arm's length: fit the model's own hand shape to the rays,
        # its size and place from stereo, so a mistaken joint can't fly off.
        fits = [f for f in (self.fit_shape(x, a, b, J) for x in (a, b)) if f]
        if not fits: return None
        X, scale, res = min(fits, key=lambda f: f[2])
        # then let every joint move from there to where both cameras see it
        for i in range(21):
            H, g = np.eye(3)/.010**2, X[i]/.010**2
            for d, o in ((da[i], self.cams[0].p), (db[i], self.cams[1].p)):
                P = np.eye(3)-np.outer(d, d); e = np.linalg.norm(P@(X[i]-o)); k = 1/(.004**2*(1+(e/.012)**2))
                H = H+k*P; g = g+k*(P@o)
            X[i] = np.linalg.solve(H, g)
        palm = np.linalg.norm(X[9]-X[0])
        if not .06 < palm < .13: return None
        g = gestures(X)
        return dict(joints=X, raw=J, gap=float(np.median(gap)), residual=res, palm=float(palm), scale=scale,
                    right=(a["right"]+b["right"])/2, presence=min(a["presence"], b["presence"]), a=a, b=b, **g)

    def fit_shape(self, src, a, b, J0):
        c0, c1 = self.cams[0].p, self.cams[1].p
        # model shape axes are the crop view's (right, down, forward)
        X = src["shape"] @ src["view"].A.T
        z = X-X.mean(0); m = np.median(J0, 0)
        # start: similarity with known rotation
        s = 1.0; t = m; R = np.eye(3)
        rays = np.concatenate([a["rays"], b["rays"]]); org = np.concatenate([np.repeat(c0[None], 21, 0), np.repeat(c1[None], 21, 0)])
        zz = np.concatenate([z, z]); I = np.eye(3)
        P = I[None]-rays[:, :, None]*rays[:, None, :]        # distance to the ray
        for it in range(8):
            y = zz @ R.T
            pts = s*y+t; e = np.einsum('nij,nj->ni', P, pts-org)
            w = 1/(1+(np.linalg.norm(e, axis=1)/.008)**2)
            Jm = np.zeros((42, 3, 7)); Jm[:, :, :3] = I
            Y = s*y; Jm[:, 0, 4], Jm[:, 0, 5] = Y[:, 2], -Y[:, 1]; Jm[:, 1, 3], Jm[:, 1, 5] = -Y[:, 2], Y[:, 0]; Jm[:, 2, 3], Jm[:, 2, 4] = Y[:, 1], -Y[:, 0]
            Jm[:, :, 6] = Y
            Jm = np.einsum('nij,njk->nik', P, Jm)
            H = np.einsum('n,nik,nil->kl', w, Jm, Jm)+np.diag([1e-6]*3+[1e-6]*3+[2e-3]); gr = np.einsum('n,nik,ni->k', w, Jm, e)
            try: d = -np.linalg.solve(H, gr)
            except np.linalg.LinAlgError: return None
            t = t+d[:3]; R = cv2.Rodrigues(d[3:6])[0] @ R; s = float(np.clip(s*(1+np.clip(d[6], -.3, .3)), .5, 1.6))
        pts = s*(z @ R.T)+t
        res = float(np.median(np.linalg.norm(np.einsum('nij,nj->ni', P, s*(zz @ R.T)+t-org), axis=1)))
        return (pts, s, res) if res < .012 else None


def gestures(X):
    """trigger 0..1 from thumb-index distance, grip 0..1 from the other three fingers' curl.
    Set on a recording: open 1.0-1.3 palm lengths, pinched 0.17-0.45; curl open 0.5, fist 1.7-2.5 rad."""
    size = np.linalg.norm(X[9]-X[0])
    pinch = np.linalg.norm(X[4]-X[8])/size
    curl = []
    for m, p, t in ((9, 10, 12), (13, 14, 16), (17, 18, 20)):
        a, b = X[p]-X[m], X[t]-X[p]
        curl.append(np.arccos(np.clip(a@b/(np.linalg.norm(a)*np.linalg.norm(b)+1e-9), -1, 1)))
    grip = float(np.clip((np.mean(curl)-.8)/.7, 0, 1))
    # in a fist the thumb lies on the index finger too: that isn't a pinch
    trigger = float(np.clip((.75-pinch)/.3, 0, 1)*np.clip((1-grip)/.5, 0, 1))
    a, b = X[6]-X[5], X[8]-X[6]
    index = np.arccos(np.clip(a@b/(np.linalg.norm(a)*np.linalg.norm(b)+1e-9), -1, 1))
    thumb = min(np.linalg.norm(X[4]-X[i]) for i in (5, 6, 9, 10))/size
    return dict(index_bent=bool(index > .8), thumb_down=bool(thumb < .42), trigger=trigger, grip=grip)


class Follower:
    """Hands over a sequence of pictures: follow the known ones, search one view per picture for more."""
    def __init__(self, hands):
        self.h, self.known, self.lost, self.view, self.n, self.empty = hands, [], [], 0, 0, 0
        self.place = [None, None]  # when and where each side was last seen

    def step(self, imgs, t):
        """imgs: front-left, front-right; t: seconds. -> [left or None, right or None]"""
        look = self.known+[h for h in self.lost if t-h["t"] < .5]
        now = self.h.track(imgs, look) if look else []
        kept = []
        for h in sorted(now, key=lambda h: -min(h["was"]["seen"], 30)*h["presence"]):
            w = h.pop("was"); dt = t-w["t"]
            self.steady(h, w, dt)
            c = h["joints"].mean(0)
            if any(self.same(h, q) for q in kept): continue  # both followed the same hand
            move = c-w["joints"].mean(0)
            if np.linalg.norm(move) > .25: continue
            # one camera alone can't keep a hand alive for long
            h["blind"] = w.get("blind", 0)+1 if h.get("mono") else 0
            if h["blind"] > 30: continue
            h["t"], h["votes"], h["seen"] = t, .9*w["votes"]+(h["right"]-.5), w["seen"]+1
            for k in ("side", "doubt"):
                if k in w: h[k] = w[k]
            h["size"] = w["size"] if h.get("mono") else w["size"]+.05*(h["palm"]-w["size"])
            h["step"] = np.clip(move, -.08, .08)*.7 if dt < .2 else 0
            kept.append(h)
        self.n += 1
        self.empty = 0 if kept else self.empty+1  # nothing for a while: search less, it costs the game time
        if (not kept and (self.empty < 60 or self.n % 3 == 0)) or (len(kept) == 1 and self.n % 3 == 0):
            for h in self.h.process(imgs, .55, .6, [self.view]):
                if len(kept) < 2 and all(not self.same(h, q, .08) for q in kept):
                    h["t"], h["votes"], h["seen"] = t, h["right"]-.5, 1
                    h["size"] = h["palm"]
                    kept.append(h)
            self.view = (self.view+1) % len(self.h.wide)
        # look for a lost hand where it was, in a wider picture, for half a second
        gone = [h for h in self.known if not any(np.linalg.norm(h["joints"].mean(0)-q["joints"].mean(0)) < .15 for q in kept)]
        self.lost = [dict(h, wider=1.35, step=0) for h in gone]+[h for h in self.lost if t-h["t"] < .5 and
                     not any(np.linalg.norm(h["joints"].mean(0)-q["joints"].mean(0)) < .15 for q in kept)]
        self.lost = self.lost[:2]
        self.known = kept
        out = self.sides([h for h in kept if h["seen"] >= 3], t)  # not on one lucky picture
        for i, h in enumerate(out):
            if h: h["side"] = i; self.place[i] = (t, h["joints"].mean(0))
        return out

    def steady(self, h, w, dt):
        """The cameras are close together, so a distance can be 15 cm off for a picture or two. A sudden step
        in distance alone is held back (the hand slides along the line of sight and stays right in the picture)
        until the next picture agrees on it."""
        o = (self.h.cams[0].p+self.h.cams[1].p)/2
        a, b = np.linalg.norm(w["joints"].mean(0)-o), np.linalg.norm(h["joints"].mean(0)-o)
        want = a+w.get("away", 0)*dt; off = b-want
        odd = w.get("odd", 0)
        if abs(off) < STEP_OK+.8*dt or dt > .25: h["odd"] = 0; k = 1
        else:
            h["odd"] = (abs(odd)+1)*np.sign(off) if odd*off >= 0 else np.sign(off)
            k = 1 if abs(h["odd"]) >= 2 else (want+np.sign(off)*.02)/b
            if k == 1: h["odd"] = 0
        if k != 1: h["joints"] = o+(h["joints"]-o)*k
        h["away"] = 0 if h["odd"] else float(np.clip(.6*w.get("away", 0)+.4*(b*k-a)/max(dt, .01), -1.5, 1.5))

    def same(self, a, b, near=.06):
        """One real hand found twice: at the same place, or one behind the other for both cameras."""
        A, B = a["joints"], b["joints"]
        if np.linalg.norm(A.mean(0)-B.mean(0)) < near: return True
        for c in self.h.cams:
            u, v = A-c.p, B-c.p; u = u/np.linalg.norm(u, axis=1, keepdims=True); v = v/np.linalg.norm(v, axis=1, keepdims=True)
            m = u.mean(0); m /= np.linalg.norm(m); n = v.mean(0); n /= np.linalg.norm(n)
            if np.arccos(np.clip(m@n, -1, 1)) > .5*np.arccos(np.clip(np.r_[u@m, v@n], -1, 1)).max(): return False
        return True

    def sides(self, hands, t):
        """Which is left, which is right. A flat palm looks just like the back of the other hand, so the model
        mixes them up with the palms towards the face, and a swap throws both hands across the room. So: where
        the hands are counts most, and once decided it stays (also when the arms cross), unless everything has
        clearly said otherwise for a while."""
        def score(h):  # > 0: right hand
            s = h["votes"]+float(np.clip(h["joints"].mean(0)[0]/.04, -6, 6))
            for i, q in enumerate(self.place):  # came back where that hand just was
                if q and t-q[0] < 1.5 and np.linalg.norm(h["joints"].mean(0)-q[1]) < .12: s += (3 if i else -3)
            return s
        out = [None, None]
        if len(hands) == 1:
            h = hands[0]; s = score(h); side = h.get("side")
            if side is None: side = int(s > 0)
            elif (s > 0) != bool(side) and abs(s) > 7: h["doubt"] = h.get("doubt", 0)+1
            else: h["doubt"] = 0
            if h.get("doubt", 0) > 25: side, h["doubt"] = 1-side, 0
            out[side] = h
        elif len(hands) == 2:
            a, b = hands; sa, sb = a.get("side"), b.get("side")
            d = b["votes"]-a["votes"]+float(np.clip((b["joints"].mean(0)[0]-a["joints"].mean(0)[0])/.04, -6, 6))  # > 0: b is right
            if sa is not None and sa != sb: now = sa == 0          # both known, or a known one and a new one
            elif sb is not None and sa is None: now = sb == 1
            else: now = d > 0
            # wrong all along, or a first hand that was guessed wrong
            sure = 3
            n = max(a.get("doubt", 0), b.get("doubt", 0))+1 if (d > 0) != now and abs(d) > sure else 0
            if n > (0 if sa is None or sb is None else 15): now, n = not now, 0
            a["doubt"] = b["doubt"] = n
            out = [a, b] if now else [b, a]
        return out
