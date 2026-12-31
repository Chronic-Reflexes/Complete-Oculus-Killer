// Real hands for SteamVR: 21 finger joints from the pictures (hand_link.h) -> a steady hand with fixed
// bone lengths -> SteamVR's 31-bone hand skeleton, pinches, and where the hand points.
//
// Everything is worked out for a left hand; a right hand is mirrored on the way in (x -> -x) and on the
// way out. Bone frames, as in Valve's open reference hand: a bone's x runs along the finger, z is the
// axis it bends about (+ = curling), the wrist's x points out of the back of the hand, its y to the
// index finger's side and its z to the fingers. On a right hand the finger bones' axes are all reversed.
// Bones: 0 root (= the device's own pose), 1 wrist, 2-5 thumb, 6-10 index, 11-15 middle, 16-20 ring,
// 21-25 little (each: hand bone, first, second, third joint, tip), 26-30 helpers: a copy of each
// finger's last joint, relative to the root.
#pragma once
#include "hand_link.h"

namespace hands {

struct Pose { V p; Q q; };
inline Q Conj(Q q) { return {q.w, -q.x, -q.y, -q.z}; }
inline double Dot(Q a, Q b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
inline Q Norm(Q q)
{
	const double n = std::sqrt(Dot(q, q));
	return n > 1e-9 ? Q{q.w / n, q.x / n, q.y / n, q.z / n} : Q{};
}
inline V Unit(V a, V other = V{1, 0, 0}) { const double n = Len(a); return n > 1e-9 ? a * (1 / n) : other; }
inline Q Slerp(Q a, Q b, double k) // small steps: straight line, then normalised
{
	if (Dot(a, b) < 0) b = {-b.w, -b.x, -b.y, -b.z};
	return Norm({a.w + k * (b.w - a.w), a.x + k * (b.x - a.x), a.y + k * (b.y - a.y), a.z + k * (b.z - a.z)});
}
inline Q FromTurn(V r) // rotation vector
{
	const double a = Len(r);
	if (a < 1e-9) return {};
	const double s = std::sin(a / 2) / a;
	return {std::cos(a / 2), r.x * s, r.y * s, r.z * s};
}
inline V ToTurn(Q q)
{
	if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
	const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
	const double k = s < 1e-9 ? 2 : 2 * std::atan2(s, q.w) / s;
	return {q.x * k, q.y * k, q.z * k};
}
inline Pose Mul(const Pose &a, const Pose &b) { return {a.p + Rot(a.q, b.p), Mul(a.q, b.q)}; }
inline Pose Inv(const Pose &a) { const Q c = Conj(a.q); return {Rot(c, a.p) * -1, c}; }
inline Q FrameXZ(V x, V z) // x kept, z as near as possible
{
	x = Unit(x);
	z = z - x * Dot(z, x);
	z = Unit(z, Unit(Cross(x, V{0, 1, 0.01})));
	return Norm(FromAxes(x, Cross(z, x), z));
}
inline V MirrorX(V a) { return {-a.x, a.y, a.z}; }
inline Pose MirrorX(const Pose &a) { return {MirrorX(a.p), Q{a.q.w, a.q.x, -a.q.y, -a.q.z}}; }

// Rotation and place that lay points a on points b (weights w).
inline Pose FitPoints(const V *a, const V *b, const double *w, int n)
{
	V ca, cb;
	double sw = 0;
	for (int i = 0; i < n; i++) { ca = ca + a[i] * w[i]; cb = cb + b[i] * w[i]; sw += w[i]; }
	ca = ca * (1 / sw);
	cb = cb * (1 / sw);
	double S[3][3] = {};
	for (int i = 0; i < n; i++) {
		const V x = a[i] - ca, y = b[i] - cb;
		const double xs[3] = {x.x, x.y, x.z}, ys[3] = {y.x, y.y, y.z};
		for (int r = 0; r < 3; r++)
			for (int c = 0; c < 3; c++) S[r][c] += w[i] * xs[r] * ys[c];
	}
	// Horn: the largest eigenvector of a symmetric 4x4, by Jacobi rotations
	double N[4][4] = {
		{S[0][0] + S[1][1] + S[2][2], S[1][2] - S[2][1], S[2][0] - S[0][2], S[0][1] - S[1][0]},
		{0, S[0][0] - S[1][1] - S[2][2], S[0][1] + S[1][0], S[2][0] + S[0][2]},
		{0, 0, -S[0][0] + S[1][1] - S[2][2], S[1][2] + S[2][1]},
		{0, 0, 0, -S[0][0] - S[1][1] + S[2][2]}};
	for (int r = 0; r < 4; r++)
		for (int c = 0; c < r; c++) N[r][c] = N[c][r];
	double E[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
	for (int sweep = 0; sweep < 12; sweep++) {
		double off = 0, all = 0;
		for (int r = 0; r < 4; r++)
			for (int c = 0; c < 4; c++) (r == c ? all : off) += N[r][c] * N[r][c];
		if (off <= 1e-22 * all) break;
		for (int p = 0; p < 3; p++)
			for (int q = p + 1; q < 4; q++) {
				if (N[p][q] == 0) continue;
				const double th = (N[q][q] - N[p][p]) / (2 * N[p][q]);
				const double t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), s = t * c;
				for (int k = 0; k < 4; k++) { const double x = N[k][p], y = N[k][q]; N[k][p] = c * x - s * y; N[k][q] = s * x + c * y; }
				for (int k = 0; k < 4; k++) { const double x = N[p][k], y = N[q][k]; N[p][k] = c * x - s * y; N[q][k] = s * x + c * y; }
				for (int k = 0; k < 4; k++) { const double x = E[k][p], y = E[k][q]; E[k][p] = c * x - s * y; E[k][q] = s * x + c * y; }
			}
	}
	int m = 0;
	for (int i = 1; i < 4; i++) if (N[i][i] > N[m][m]) m = i;
	Pose r;
	r.q = Norm({E[0][m], E[1][m], E[2][m], E[3][m]});
	r.p = cb - Rot(r.q, ca);
	return r;
}

// The open reference hand, seen from its own wrist (left hand, metres).
struct RefHand {
	// where the fingers' first joints sit, by MediaPipe's numbers 0, 1, 5, 9, 13, 17
	V palm[6] = {{0, 0, 0}, {-0.012, 0.028, 0.025}, {0.019, 0.0356, 0.0865}, {0.0145, 0.0079, 0.0862}, {0.0079, -0.0138, 0.0814}, {0.0013, -0.0354, 0.0758}};
	// where the hand bones of index .. little start
	V base[4] = {{0.0006, 0.0269, 0.0150}, {0.0022, 0.0071, 0.0163}, {0.0005, -0.0065, 0.0163}, {-0.0025, -0.0190, 0.0152}};
	// bending axes: hand bone and finger of index .. little
	V bend0[4] = {{-0.260, -0.948, 0.187}, {0.015, -1.000, 0.022}, {-0.039, -0.995, -0.097}, {-0.273, -0.934, -0.231}};
	V bend[4] = {{-0.254, -0.961, 0.109}, {-0.330, -0.939, -0.096}, {-0.168, -0.943, -0.286}, {-0.385, -0.796, -0.468}};
	V thumb_x{0.075, 0.887, 0.455}, thumb_z{0.960, -0.187, 0.208};
	// thumb, index .. little: first joint to second, to third, to tip
	double bone[5][3] = {{0.036, 0.030, 0.026}, {0.038, 0.025, 0.023}, {0.040, 0.028, 0.024}, {0.037, 0.025, 0.021}, {0.028, 0.018, 0.016}};
	// the wrist seen from the device's own pose (the grip of a held controller), left hand
	Pose wrist{{-0.034038, 0.036503, 0.164722}, {-0.055147, -0.078608, -0.920279, 0.379296}};
};
inline const RefHand &Ref() { static const RefHand r; return r; }

struct Bone { float p[3]; float q[4]; }; // place; w, x, y, z
struct Skeleton { Bone b[31]; };

// Skeleton of a left hand from its joints seen from the wrist frame (metres, MediaPipe's order; joint 0 is
// ignored: the wrist is the origin). scale: this hand's palm against the reference one.
inline void BonesFromJoints(const V j[21], double scale, Pose local[31])
{
	const RefHand &ref = Ref();
	Pose at[31]; // all seen from the wrist
	at[0] = Inv(ref.wrist);
	at[1] = Pose{};
	for (int f = 0; f < 5; f++) {
		const int b = f == 0 ? 2 : 6 + 5 * (f - 1); // the finger's first bone
		const int m = 1 + 4 * f; // its first joint in MediaPipe's order
		V z0, z;
		if (f == 0) {
			// the thumb's hand bone turns as a whole: take the axis along
			const V x = Unit(j[2] - j[1]), c = Cross(ref.thumb_x, x);
			const double d = Dot(ref.thumb_x, x) / Len(ref.thumb_x);
			const Q turn = Norm({1 + d, c.x, c.y, c.z});
			z0 = z = Rot(turn, ref.thumb_z);
		} else {
			z0 = ref.bend0[f - 1];
			z = ref.bend[f - 1];
		}
		// a bent finger shows its bending plane itself; a straight one doesn't
		const V s1 = Unit(j[m + 1] - j[m]), s2 = Unit(j[m + 2] - j[m + 1]), s3 = Unit(j[m + 3] - j[m + 2]);
		const V n = Cross(s1, s2) + Cross(s2, s3);
		const double l = Len(n);
		if (Dot(n, z) > 0 && l > 0.3) z = Unit(Unit(z) + n * (0.5 * std::min(1.0, (l - 0.3) / 0.7) / l));
		int k = b;
		if (f > 0) {
			at[k].p = ref.base[f - 1] * scale;
			at[k].q = FrameXZ(j[m] - at[k].p, z0);
			k++;
		}
		for (int i = 0; i < 3; i++, k++) {
			at[k].p = j[m + i];
			at[k].q = FrameXZ(j[m + i + 1] - j[m + i], f == 0 && i == 0 ? z0 : z);
		}
		at[k].p = j[m + 3];
		at[k].q = at[k - 1].q;
		at[26 + f] = at[k - 1];
	}
	local[0] = Pose{};
	local[1] = ref.wrist;
	for (int k = 2; k < 31; k++) {
		const bool first = k == 2 || (k >= 6 && k < 26 && k % 5 == 1);
		local[k] = Mul(Inv(at[k >= 26 ? 0 : first ? 1 : k - 1]), at[k]);
		local[k].q = Norm(local[k].q);
	}
}

// A left hand's bones -> what SteamVR wants for this side.
inline void ForSide(const Pose left[31], int side, Skeleton *out)
{
	for (int k = 0; k < 31; k++) {
		V p = left[k].p;
		Q q = left[k].q;
		if (side == 1 && k > 0) {
			const bool first = k == 2 || (k >= 6 && k < 26 && k % 5 == 1);
			if (k == 1) { // wrist against the root: x reversed
				p = MirrorX(p);
				q = {q.w, q.x, -q.y, -q.z};
			} else if (first || k >= 26) { // all three axes of the bone reversed, its parent's mirrored
				// -diag(-1,1,1) R = half a turn about x, times R
				p = MirrorX(p);
				q = Mul(Q{0, 1, 0, 0}, q);
			} else {
				p = p * -1;
			}
		} else if (k >= 26) {
			q = Mul(q, Q{0, 1, 0, 0}); // Valve's left hand has its helpers' y and z reversed
		}
		if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
		Bone &b = out->b[k];
		b.p[0] = (float)p.x; b.p[1] = (float)p.y; b.p[2] = (float)p.z;
		b.q[0] = (float)q.w; b.q[1] = (float)q.x; b.q[2] = (float)q.y; b.q[3] = (float)q.z;
	}
}

// An open hand, to start with.
inline void OpenHand(int side, Skeleton *out)
{
	V j[21];
	for (int f = 0; f < 5; f++) {
		const int m = 1 + 4 * f;
		j[m] = Ref().palm[1 + f];
		const V d = f == 0 ? Unit(V{0, 0.8, 0.6}) : Unit(j[m] - Ref().base[f - 1]);
		for (int i = 0; i < 3; i++) j[m + 1 + i] = j[m + i] + d * Ref().bone[f][i];
	}
	Pose b[31];
	BonesFromJoints(j, 1, b);
	ForSide(b, side, out);
}

// One hand over time. Add() takes every result of the helper, Show() gives the hand at any moment.
class Hand {
public:
	explicit Hand(int left0_right1 = 0) : side(left0_right1) {}
	bool ok = false;
	int64_t t = 0, since = 0; // host us: the last picture, and in sight without a gap since then
	int side = 0;

	struct Out {
		Pose raw; // the device
		V vel, spin; // m/s in the room; rad/s about the device's own axes
		Skeleton skel;
		Pose tip, grip; // seen from the device
		float pinch[4] = {}; // thumb to index, middle, ring, little: 1 = pressed, at most 0.5 = not
		float fist = 0;
		bool point = false, system = false;
	};

	// Out of use: forget where it was, keep the size and bone lengths of the hand.
	void Reset()
	{
		Hand n(side);
		for (int i = 0; i < 6; i++) n.palm_[i] = palm_[i];
		n.palm_n_ = palm_n_;
		n.palm_scale_ = palm_scale_;
		std::memcpy(n.len_, len_, sizeof(len_));
		n.len_n_ = len_n_;
		*this = n;
	}

	// joints in the room, metres; r: the same hand's pinch and fist as the helper measured them
	void Add(int64_t t_us, const V joints[21], const Raw &r)
	{
		V j[21], m[6];
		for (int i = 0; i < 21; i++) j[i] = side == 1 ? MirrorX(joints[i]) : joints[i];
		for (int i = 0; i < 6; i++) m[i] = j[kPalm[i]];
		const double dt = (t_us - t) * 1e-6, size = Len(m[3] - m[0]);
		if (!(size > 0.055 && size < 0.135)) return; // no hand is like that
		if (!palm_n_) // start from an ordinary hand: the first pictures of a hand can be wrong
			for (int i = 0; i < 6; i++) palm_[i] = Ref().palm[i];
		const Pose f = FitPalm(m);
		const V at = f.p + Rot(f.q, Centre());
		const Q back = Conj(f.q);
		V l[21];
		for (int i = 0; i < 21; i++) l[i] = Rot(back, j[i] - f.p);
		for (int k = 0; k < 5; k++)
			for (int i = 0; i < 3; i++) {
				const double d = Len(l[2 + 4 * k + i] - l[1 + 4 * k + i]);
				double &n = len_[k][i];
				if (!len_n_) n = Ref().bone[k][i];
				n += std::max(-0.004, std::min(0.004, d - n)) * std::max(1.0 / (len_n_ + 5), 0.004);
			}
		len_n_ = std::min(len_n_ + 1, 100000);

		if (!ok || dt > 0.4 || dt <= 0 || Len(at - at_) > 0.5) {
			at_ = at;
			q_ = f.q;
			v_ = w_ = V{};
			for (int i = 0; i < 21; i++) { l_[i] = l[i]; lv_[i] = V{}; }
			since = t_us;
			for (int i = 0; i < 4; i++) { pinch_[i] = 0; down_[i] = false; }
			fist_ = 0;
			fist_down_ = point_ = facing_ = false;
			palm_since_ = 0;
			shown_ = 0; // no gliding over from the old place
		} else {
			// smooth when still, quick when moving; a moving hand is met where it should be by now
			v_ = v_ + ((at - seen_at_) * (1 / dt) - v_) * Gain(3, dt);
			at_ = at_ + Going() * (0.7 * dt);
			at_ = at_ + (at - at_) * Gain(1.0 + 25 * Len(Going()), dt);
			const V turn = ToTurn(Mul(f.q, Conj(seen_q_))) * (1 / dt); // in the room
			w_ = w_ + (turn - w_) * Gain(2, dt);
			q_ = Norm(Mul(FromTurn(w_ * (0.7 * dt * Clamp(Len(w_) - 0.3))), q_));
			q_ = Slerp(q_, f.q, Gain(0.6 + 0.5 * std::max(Len(w_), 0.2 * Len(turn)), dt));
			for (int i = 0; i < 21; i++) {
				lv_[i] = lv_[i] + ((l[i] - l_[i]) * (1 / dt) - lv_[i]) * Gain(3, dt);
				l_[i] = l_[i] + (l[i] - l_[i]) * Gain(0.7 + 12 * Len(lv_[i]), dt);
			}
		}
		seen_at_ = at;
		seen_q_ = f.q;
		t = t_us;
		ok = true;
		Gestures(l, r);
		Solve();
	}

	// The first moments of a hand coming into view are guesswork: no clicks from those.
	V Middle() const { return side == 1 ? MirrorX(at_) : at_; } // of the palm, in the room
	bool Settled() const { return ok && t - since > 400000; }

	// The hand at now_us. head: the headset's place and orientation, for where the hand points.
	Out Show(int64_t now_us, const Pose &head)
	{
		Out o;
		const double age = std::min(kAhead, std::max(0.0, (now_us - t) * 1e-6));
		const bool moving = now_us - t < 300000; // out of sight it stays where it was
		const V v = moving ? Going() * kMove : V{};
		const V w = moving ? w_ * (kSpin * Clamp(Len(w_) - 0.3)) : V{}; // a still hand's turning is noise
		Pose p{at_ + v * age, Norm(Mul(FromTurn(w * age), q_))};
		Pose bones[31];
		BonesFromJoints(solved_, palm_scale_, bones);
		// A new picture moves the estimate at once; what is shown glides over to it.
		const double dt = (now_us - shown_) * 1e-6;
		if (!shown_ || dt > 0.3 || dt < 0) {
			off_p_ = V{};
			off_q_ = Q{};
			for (int k = 0; k < 31; k++) show_[k] = bones[k];
		} else {
			if (t != show_t_) { // the difference this picture made
				off_p_ = last_.p + last_v_ * dt - p.p;
				off_q_ = Norm(Mul(Norm(Mul(FromTurn(last_w_ * dt), last_.q)), Conj(p.q)));
			}
			const double k = std::exp(-dt / kGlide);
			off_p_ = off_p_ * k;
			off_q_ = Slerp(Q{}, off_q_, k);
			for (int i = 2; i < 26; i++) {
				show_[i].p = show_[i].p + (bones[i].p - show_[i].p) * (1 - k);
				show_[i].q = Slerp(show_[i].q, bones[i].q, 1 - k);
			}
			Helpers();
		}
		shown_ = now_us;
		show_t_ = t;
		p.p = p.p + off_p_;
		p.q = Norm(Mul(off_q_, p.q));
		last_ = p;
		last_v_ = v;
		last_w_ = w;

		const V c = Centre();
		const Pose wrist{p.p - Rot(p.q, c), p.q}, raw = Mul(wrist, Inv(Ref().wrist));
		const V vel = v + Cross(w, raw.p - p.p);
		o.raw = side == 1 ? MirrorX(raw) : raw;
		o.vel = side == 1 ? MirrorX(vel) : vel;
		o.spin = Rot(Conj(o.raw.q), side == 1 ? V{w.x, -w.y, -w.z} : w); // a turning axis mirrors the other way
		ForSide(show_, side, &o.skel);
		o.tip = Mul(Inv(o.raw), Pointer(p.p + Rot(p.q, (palm_[2] + palm_[3]) * 0.5 - c), head, dt));
		// How a thing is held (OpenXR's grip): in the palm, x out of the left palm (into the right one),
		// y to the wrist, z to the little finger.
		static const Q kGrip = FromAxes(V{-1, 0, 0}, V{0, 0, -1}, V{0, -1, 0});
		const Pose grip = Mul(Ref().wrist, Pose{V{-0.025, 0, 0.07} * palm_scale_, kGrip});
		o.grip = side == 1 ? MirrorX(grip) : grip;

		const bool sure = Settled() && now_us - t < 500000;
		for (int i = 0; i < 4; i++) o.pinch[i] = !sure ? 0 : down_[i] ? 1.f : std::min(0.5f, pinch_[i] * 0.6f);
		o.fist = !sure ? 0 : fist_down_ ? 1.f : std::min(0.5f, fist_ * 0.6f);
		o.point = sure && point_;
		// SteamVR's hands have a system button on the left only: palm to the face, pinch and hold for a
		// second. A short pinch stays a click, however the palm faces.
		if (side == 0) {
			facing_ = Dot(Rot(p.q, V{-1, 0, 0}), Unit(head.p - p.p)) > (facing_ ? 0.80 : 0.90);
			if (!(facing_ && sure && down_[0])) palm_since_ = 0;
			else if (!palm_since_) palm_since_ = now_us;
			o.system = palm_since_ && now_us - palm_since_ > 1000000;
			if (o.system) o.pinch[0] = 0;
		}
		return o;
	}

	const V *Joints() const { return solved_; } // seen from the wrist, as a left hand
	double Length(int finger, int bone) const { return len_[finger][bone]; }
	double PalmScale() const { return palm_scale_; }
	static constexpr double kAhead = 0.08, kMove = 0.8, kSpin = 0.5, kGlide = 0.03;

private:
	static constexpr int kPalm[6] = {0, 1, 5, 9, 13, 17}; // joints that don't move against each other
	static constexpr double kPalmW[6] = {1, 0.3, 1, 1, 1, 1};
	V palm_[6]; // those, seen from the wrist
	int palm_n_ = 0, len_n_ = 0;
	double palm_scale_ = 1, len_[5][3] = {};
	V seen_at_, at_, v_, w_, l_[21], lv_[21], solved_[21];
	Q seen_q_, q_;
	float pinch_[4] = {}, fist_ = 0;
	bool down_[4] = {}, fist_down_ = false, point_ = false, facing_ = false;
	int64_t palm_since_ = 0, shown_ = 0, show_t_ = 0;
	Pose show_[31], last_;
	V last_v_, last_w_, off_p_;
	Q off_q_;
	double body_ = 0;
	bool body_ok_ = false;

	static double Gain(double hz, double dt) { return 1 - std::exp(-6.2832 * hz * dt); }
	V Going() const { return v_ * Clamp((Len(v_) - 0.05) / 0.15); } // a still hand's speed is only noise
	static double Clamp(double v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
	static double Angle(V a, V b) { return std::acos(std::max(-1.0, std::min(1.0, Dot(Unit(a), Unit(b))))); }
	V Centre() const
	{
		V c;
		for (const V &p : palm_) c = c + p * (1.0 / 6);
		return c;
	}
	// Lays the known palm on the measured one, and learns from the difference.
	Pose FitPalm(const V m[6])
	{
		const Pose f = FitPoints(palm_, m, kPalmW, 6);
		const double a = std::max(1.0 / (palm_n_ + 5), 0.004);
		const Q back = Conj(f.q);
		for (int i = 0; i < 6; i++) {
			V d = Rot(back, m[i] - f.p) - palm_[i];
			const double l = Len(d);
			if (l > 0.006) d = d * (0.006 / l);
			palm_[i] = palm_[i] + d * a;
		}
		palm_n_ = std::min(palm_n_ + 1, 100000);
		// keep it lined up with the reference hand, or it would slowly turn away
		palm_scale_ = Len(palm_[3] - palm_[0]) / Len(Ref().palm[3]);
		V r[6];
		for (int i = 0; i < 6; i++) r[i] = Ref().palm[i] * palm_scale_;
		const Pose g = FitPoints(palm_, r, kPalmW, 6);
		const V o = palm_[0];
		for (V &p : palm_) p = Rot(g.q, p - o);
		return FitPoints(palm_, m, kPalmW, 6);
	}
	// Pinches by distance in palm lengths (on a recording: open 1.0-1.3, pinched 0.17-0.45).
	void Gestures(const V l[21], const Raw &r)
	{
		const double size = std::max(0.03, Len(l[9] - l[0]));
		double d[4], curl[4];
		int nearest = 0;
		for (int i = 0; i < 4; i++) {
			const int m = 5 + 4 * i;
			d[i] = Len(l[4] - l[m + 3]) / size;
			curl[i] = Angle(l[m + 1] - l[m], l[m + 3] - l[m + 1]);
			if (d[i] < d[nearest]) nearest = i;
		}
		for (int i = 0; i < 4; i++) // one that is pressed keeps the thumb until it lets go
			if (down_[i] && d[i] < d[nearest] + 0.15) { nearest = i; break; }
		for (int i = 0; i < 4; i++) {
			double s = 0;
			if (i == nearest && i == 0) s = r.trigger;
			else if (i == nearest) {
				double others = 0;
				for (int k = 1; k < 4; k++) if (k != i) others += curl[k] / 2;
				// in a fist the thumb lies on the fingers too: that isn't a pinch
				s = Clamp((0.75 - d[i]) / 0.3) * Clamp((1.5 - others) / 0.35);
			}
			pinch_[i] += 0.6f * ((float)s - pinch_[i]);
			down_[i] = pinch_[i] > (down_[i] ? 0.55f : 0.85f);
		}
		fist_ += 0.6f * ((curl[0] > (fist_down_ ? 0.6 : 0.8) ? r.grip : 0) - fist_);
		fist_down_ = fist_ > (fist_down_ ? 0.35f : 0.6f);
		point_ = !fist_down_ && r.grip > 0.6f && curl[0] < (point_ ? 0.8 : 0.6);
	}
	// Smoothed joints -> bones of exactly the learned lengths, fingertips together in a pinch.
	void Solve()
	{
		V goal[21];
		for (int i = 0; i < 21; i++) goal[i] = l_[i];
		for (int i = 0; i < 6; i++) goal[kPalm[i]] = palm_[i];
		int with = -1;
		for (int i = 0; i < 4; i++) if (pinch_[i] > 0.5f && (with < 0 || pinch_[i] > pinch_[with])) with = i;
		// the pictures leave 1.5 to 4 cm between touching fingertips: close that as the pinch closes
		const double k = with < 0 ? 0 : Clamp((pinch_[with] - 0.5) / 0.35);
		for (int round = 0; round < (with < 0 ? 1 : 4); round++) {
			if (with >= 0) { // later rounds: a tip that can't reach has the other one come to it
				const int b = 8 + 4 * with;
				const V mid = ((round ? solved_[4] : goal[4]) + (round ? solved_[b] : goal[b])) * 0.5;
				goal[4] = goal[4] + (mid - goal[4]) * k;
				goal[b] = goal[b] + (mid - goal[b]) * k;
			}
			for (int f = 0; f < 5; f++) Chain(goal + 1 + 4 * f, len_[f], f == 0 || f == with + 1 ? k : 0, solved_ + 1 + 4 * f);
		}
		solved_[0] = V{};
	}
	// Bones keep the directions seen (avatars copy directions, not places). reach 0..1: how far the tip
	// must get to its goal instead, as in a pinch.
	static void Chain(const V goal[4], const double len[3], double reach, V x[4])
	{
		x[0] = goal[0];
		for (int i = 0; i < 3; i++) x[i + 1] = x[i] + Unit(goal[i + 1] - goal[i], V{0, 0, 1}) * len[i];
		if (reach <= 0) return;
		const V to = x[3] + (goal[3] - x[3]) * reach;
		for (int it = 0; it < 12; it++) {
			x[3] = to;
			for (int i = 2; i >= 1; i--) x[i] = x[i + 1] + Unit(x[i] - x[i + 1], V{0, 0, -1}) * len[i];
			for (int i = 1; i <= 3; i++) x[i] = x[i - 1] + Unit(x[i] - x[i - 1], V{0, 0, 1}) * len[i - 1];
		}
	}
	void Helpers() // bones 26-30 follow the shown fingers
	{
		for (int f = 0; f < 5; f++) {
			Pose p = show_[1];
			const int b = f == 0 ? 2 : 6 + 5 * (f - 1), n = f == 0 ? 3 : 4;
			for (int i = 0; i < n; i++) p = Mul(p, show_[b + i]);
			show_[26 + f] = p;
		}
	}
	// Where it points, in the room: from the shoulder through the knuckles, so neither a pinch nor a
	// shaky wrist moves the pointer. The shoulders follow the head slowly; a low hand lowers the pivot.
	Pose Pointer(V knuckles, const Pose &head, double dt)
	{
		if (side == 1) knuckles = MirrorX(knuckles);
		const V ahead = Rot(head.q, V{0, 0, -1});
		if (std::fabs(ahead.y) < 0.9) {
			const double k = body_ok_ ? 1 - std::exp(-std::min(0.1, std::max(0.0, dt)) / 0.7) : 1;
			body_ += std::remainder(std::atan2(-ahead.x, -ahead.z) - body_, 6.28318530718) * k;
			body_ok_ = true;
		}
		V pivot = head.p + Rot(Q{std::cos(body_ / 2), 0, std::sin(body_ / 2), 0}, V{side == 1 ? 0.16 : -0.16, -0.18, 0});
		pivot.y += 0.5 * std::min(0.0, knuckles.y - pivot.y);
		const V dir = Unit(knuckles - pivot, V{0, 0, -1});
		const V right = Unit(Cross(dir, V{0, 1, 0}));
		return {knuckles + dir * 0.06, Norm(FromAxes(right, Cross(right, dir), dir * -1))};
	}
};

} // namespace hands
