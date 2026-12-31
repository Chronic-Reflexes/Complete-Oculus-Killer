// Error-state Kalman filter for one Touch controller.
//
// The controller's IMU (500 Hz) drives it; each camera (LED) fix is a measurement of the
// LED-model origin's position and orientation. Besides position, velocity and orientation it
// estimates the gyro and accelerometer offsets continuously (also while moving), and it keeps
// track of how sure it is of everything, which sets how much each camera fix counts.
//
// Camera fixes arrive late (the frame was exposed tens of ms earlier): the filter keeps a short
// history of IMU samples and filter states, applies the fix at its exposure time and replays
// the IMU samples since then.
//
// Frames: world = SteamVR's tracking world (y up, gravity -y). Body = controller IMU frame, which
// is (to within a degree) the LED-model frame. imu_pos = IMU position in the LED-model frame.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

#include "rest_detect.h"

namespace ekf {

struct V3 { double x = 0, y = 0, z = 0; };
struct M3 { double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; };

inline V3 add(const V3 &a, const V3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 sub(const V3 &a, const V3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 scl(const V3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double nrm(const V3 &a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
inline V3 mv(const M3 &A, const V3 &v)
{
	return {A.m[0] * v.x + A.m[1] * v.y + A.m[2] * v.z, A.m[3] * v.x + A.m[4] * v.y + A.m[5] * v.z,
	        A.m[6] * v.x + A.m[7] * v.y + A.m[8] * v.z};
}
inline M3 mm(const M3 &A, const M3 &B)
{
	M3 r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			r.m[i * 3 + j] = A.m[i * 3] * B.m[j] + A.m[i * 3 + 1] * B.m[3 + j] + A.m[i * 3 + 2] * B.m[6 + j];
	return r;
}
inline M3 tr(const M3 &A)
{
	M3 r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++) r.m[i * 3 + j] = A.m[j * 3 + i];
	return r;
}
inline M3 skew(const V3 &v)
{
	M3 r;
	r.m[0] = 0; r.m[1] = -v.z; r.m[2] = v.y;
	r.m[3] = v.z; r.m[4] = 0; r.m[5] = -v.x;
	r.m[6] = -v.y; r.m[7] = v.x; r.m[8] = 0;
	return r;
}
inline M3 expso3(const V3 &w)
{
	double a = nrm(w);
	M3 K = skew(w), R;
	if (a < 1e-12) {
		for (int i = 0; i < 9; i++) R.m[i] += K.m[i];
		return R;
	}
	M3 K2 = mm(K, K);
	double s = std::sin(a) / a, c = (1 - std::cos(a)) / (a * a);
	for (int i = 0; i < 9; i++) R.m[i] += s * K.m[i] + c * K2.m[i];
	return R;
}
inline V3 logso3(const M3 &R)
{
	double c = (R.m[0] + R.m[4] + R.m[8] - 1) * 0.5;
	c = c > 1 ? 1 : c < -1 ? -1 : c;
	double a = std::acos(c);
	if (a < 1e-9) return {0.5 * (R.m[7] - R.m[5]), 0.5 * (R.m[2] - R.m[6]), 0.5 * (R.m[3] - R.m[1])};
	double k = a / (2 * std::sin(a));
	return {k * (R.m[7] - R.m[5]), k * (R.m[2] - R.m[6]), k * (R.m[3] - R.m[1])};
}
inline void orthonormalize(M3 &R)
{
	// Gram-Schmidt on the columns
	V3 c0{R.m[0], R.m[3], R.m[6]}, c1{R.m[1], R.m[4], R.m[7]};
	c0 = scl(c0, 1 / nrm(c0));
	double d = c0.x * c1.x + c0.y * c1.y + c0.z * c1.z;
	c1 = sub(c1, scl(c0, d));
	c1 = scl(c1, 1 / nrm(c1));
	V3 c2{c0.y * c1.z - c0.z * c1.y, c0.z * c1.x - c0.x * c1.z, c0.x * c1.y - c0.y * c1.x};
	R.m[0] = c0.x; R.m[3] = c0.y; R.m[6] = c0.z;
	R.m[1] = c1.x; R.m[4] = c1.y; R.m[7] = c1.z;
	R.m[2] = c2.x; R.m[5] = c2.y; R.m[8] = c2.z;
}

struct Params {
	double acc_noise = 0.15;     // accelerometer white noise (m/s^2/sqrt(Hz)), includes hand vibration
	double gyr_noise = 0.003;    // gyro white noise (rad/s/sqrt(Hz))
	double bg_walk = 0.0005;     // gyro offset random walk
	double ba_walk = 0.01;       // accelerometer offset random walk
	double pos_sigma = 0.004;    // camera position noise for a good fit (m), scaled up for weak fits
	double rot_sigma = 0.06;     // camera orientation noise (rad)
	double gate = 60.0;          // reject fixes whose Mahalanobis distance exceeds this
	double relock_m = 0.25;      // a fix further than this from the estimate restarts the filter (if repeated)
	double dot_sigma = 0.004;    // single LED dot: direction noise (rad), times its distance
	double cam_sigma = 0.003;    // error all dots of one camera share (pointing, lens model; rad): more dots from
	                             // the same camera don't average it away, a second camera does
	double dot_gate = 16.0;      // a dot further than this (Mahalanobis, 2 dof) from its LED's prediction is skipped
	double label_tol = 0.005;    // telling LEDs apart: dots must agree with one shared shift this well (m)
	double label_reach = 0.05;   // largest such shift (m)
	double label_margin = 0.010; // a rival assignment must need this much more shift (m)
	double odd_m = 0.03;         // weak fits this far off, all in the same place, for
	int odd_frames = 12;          // this many frames in a row (half with two cameras): believe them
	double strong_rms = 0.9, sharp_rms = 0.6, strong_turn = 0.26; // which fits are believed at once (px, px, rad)
	double weak_turn = 0.17;     // a weak fit may differ this much from the gyro's rotation (rad)
	int64_t weak_wait_us = 300000; // coast this long before a weak fit's own pose is taken
	double mono_depth_k = 0.02;  // one-camera fix: distance noise = k * range^2 (m; 5 mm at 0.5 m, 2 cm at 1 m).
	                             // Measured: 2.7 mm (68%) at 0.5 m once the controller-frame crop was right;
	                             // the large one-camera distance errors before were that crop bug.
};

struct State {
	int64_t t = 0; // host us
	V3 p, v;       // IMU point, world
	M3 R;          // world <- body
	V3 bg, ba;
	double P[15 * 15];
};

class Filter {
public:
	Params prm;
	V3 imu_pos; // IMU position in the LED-model frame

	bool Ok() const { return ok_; }
	bool Resting() const { return resting_; }
	const State &Cur() const { return s_; }
	int rest_held = 0;          // camera/dot updates ignored because the IMU says the controller is still
	double rest_held_max = 0;   // largest ignored position disagreement (m)

	// IMU sample (factory-calibrated: accel m/s^2, gyro rad/s, body frame), host time in us.
	void Imu(int64_t t, const V3 &a, const V3 &w)
	{
		hist_.push_back({t, a, w, false});
		while (hist_.size() > 400) hist_.pop_front(); // ~0.8 s at 500 Hz
		double dt = 0.002;
		if (hist_.size() >= 2) dt = (t - hist_[hist_.size() - 2].t) * 1e-6;
		if (dt < 0) dt = 0;
		if (dt > 0.05) dt = 0.05;
		// lying on something (see rest_detect.h), not just a hand holding it steady
		{
			const V3 wc = sub(w, ok_ ? s_.bg : keep_bg_);
			const double aa[3] = {a.x, a.y, a.z}, ww[3] = {wc.x, wc.y, wc.z};
			resting_ = rest_.Add(dt, aa, ww);
		}
		hist_.back().rest = resting_;
		if (!ok_) return;
		Propagate(s_, t, a, w, resting_);
		if (!resting_) rest_off_ = {};
		if (resting_) {
			s_.v = {};
		} else if (t - last_fix_t_prev_ > 300000) {
			// no camera fixes: orientation stays good (gyro), but position/velocity from the
			// accelerometer alone drift quadratically; bleed the velocity off
			s_.v = scl(s_.v, 0.98);
		}
		snaps_.push_back(s_);
		while (snaps_.size() > 400) snaps_.pop_front();
	}

	// Camera fix of the LED-model origin (world position + orientation) exposed at host time t.
	// leds/cams describe the fit. Returns the position mismatch before the update (m), or -1.
	// los (optional): camera-to-controller vector (world, m) for a fix seen by one camera only -
	// its distance along that line is much less certain than its direction.
	double Fix(int64_t t, const V3 &p_origin, const M3 &R_meas, int leds, int cams, const V3 *los = nullptr)
	{
		los_ok_ = los != nullptr;
		if (los) los_ = *los;
		if (!ok_) { Init(t, p_origin, R_meas); return -1; }
		// rewind to the last state at or before t
		size_t k = snaps_.size();
		while (k > 0 && snaps_[k - 1].t > t) k--;
		if (k == 0) { // older than our history: just apply it to the current state
			double e = ApplyFix(s_, p_origin, R_meas, leds, cams);
			relocked_ = false;
			return e;
		}
		State st = snaps_[k - 1];
		// propagate up to exactly t with the next sample's readings
		const Sample *nx = NextSample(st.t);
		if (nx && t > st.t) Propagate(st, t, nx->a, nx->w, nx->rest);
		double e = ApplyFix(st, p_origin, R_meas, leds, cams);
		if (relocked_) {
			// restarted from this fix (Init reset s_ and the history): replay the newer samples
			relocked_ = false;
			for (const Sample &smp : hist_)
				if (smp.t > s_.t) {
					Propagate(s_, smp.t, smp.a, smp.w, smp.rest);
					snaps_.push_back(s_);
				}
			return e;
		}
		// replay IMU samples after t
		snaps_.resize(k - 1);
		snaps_.push_back(st);
		for (const Sample &smp : hist_)
			if (smp.t > t) {
				Propagate(st, smp.t, smp.a, smp.w, smp.rest);
				snaps_.push_back(st);
			}
		s_ = st;
		return e;
	}

	// One LED dot seen by one camera: the camera ray (world origin + unit direction) and which LED
	// it is (its position in the LED-model frame).
	// trust: 0..1, how much to believe the dot (falls toward the edge of its camera's image);
	// cam: which camera saw it.
	struct Dot { V3 o, d, led; double trust = 1; int cam = 0; };
	// A camera frame with too few LEDs for a pose of its own (2-4): each dot pulls the estimate so
	// that its LED lies on the ray. Exposed at host time t. Nothing happens unless at least two dots
	// agree with the prediction (one dot alone is too easily the wrong LED). Returns dots used.
	int FixDots(int64_t t, const Dot *dots, int n)
	{
		if (!ok_ || n < 2) return 0;
		size_t k = snaps_.size();
		while (k > 0 && snaps_[k - 1].t > t) k--;
		if (k == 0) return 0; // older than our history
		State st = snaps_[k - 1];
		const Sample *nx = NextSample(st.t);
		if (nx && t > st.t) Propagate(st, t, nx->a, nx->w, nx->rest);
		int used = ApplyDots(st, dots, n);
		if (used == 0) return 0;
		snaps_.resize(k - 1);
		snaps_.push_back(st);
		for (const Sample &smp : hist_)
			if (smp.t > t) {
				Propagate(st, smp.t, smp.a, smp.w, smp.rest);
				snaps_.push_back(st);
			}
		s_ = st;
		return used;
	}

	// A frame with a full fit, given to the filter dot by dot instead of as one finished pose: every
	// camera's dots are separate measurements, each with its own noise (from its trust), so a camera
	// fades in and out as the controller crosses its view and there is no handover to jump at. How
	// uncertain the distance is follows from the rays themselves. The fitted pose (p_origin, R_meas)
	// is the safety net: used instead (as in Fix) when starting, after a dropout, when the estimate
	// is far from it, or when most dots don't agree with the estimate.
	double FixRays(int64_t t, const Dot *dots, int n, const V3 &p_origin, const M3 &R_meas, int leds, int cams,
	               const V3 *los = nullptr)
	{
		size_t k = snaps_.size();
		while (k > 0 && snaps_[k - 1].t > t) k--;
		if (!ok_ || k == 0 || n < 4 || resting_) return Fix(t, p_origin, R_meas, leds, cams, los);
		State st = snaps_[k - 1];
		const Sample *nx = NextSample(st.t);
		if (nx && t > st.t) Propagate(st, t, nx->a, nx->w, nx->rest);
		const double e = nrm(sub(p_origin, sub(st.p, mv(st.R, imu_pos))));
		if (st.t - last_fix_t_prev_ > 300000 || e > 0.06 || nrm(logso3(mm(tr(st.R), R_meas))) > 0.26)
			return Fix(t, p_origin, R_meas, leds, cams, los);
		const int rej = rejected;
		const int64_t f0 = last_fix_t_, f1 = last_fix_t_prev_;
		const int used = ApplyDots(st, dots, n);
		if (used < 3 || used * 10 < (n < kMaxDots ? n : kMaxDots) * 6) {
			rejected = rej; last_fix_t_ = f0; last_fix_t_prev_ = f1;
			return Fix(t, p_origin, R_meas, leds, cams, los);
		}
		far_count_ = 0;
		ray_fixes++;
		snaps_.resize(k - 1);
		snaps_.push_back(st);
		for (const Sample &smp : hist_)
			if (smp.t > t) {
				Propagate(st, smp.t, smp.a, smp.w, smp.rest);
				snaps_.push_back(st);
			}
		s_ = st;
		return e;
	}
	// The controller's LEDs (LED-model frame), for telling them apart from the estimate.
	struct Led { V3 p, n; };
	std::vector<Led> led_model;
	int relabelled = 0, weak_skipped = 0, strong_relocks = 0;

	// Which LED is each dot, judged from the estimate instead of from the fit? With the arm out to
	// the side one camera sees 4-6 LEDs, and there a wrong assignment fits the image nearly as well
	// as the right one: recorded fits swung 15-40 cm in distance from frame to frame. The gyro knows
	// the rotation far better than such a fit, so only a shared shift is left to find: take the
	// assignment that most dots support with one common shift, and only if no other one competes.
	int Relabel(const State &s, const Dot *in, int n, Dot *out) const
	{
		const int m = (int)led_model.size();
		if (m == 0) return 0;
		struct Hyp { int cnt = 0; double shift = 1e9; int lab[kMaxDots]; };
		if (n > kMaxDots) n = kMaxDots;
		static thread_local std::vector<V3> off; // dot i, LED j: LED minus nearest point on the ray
		off.assign((size_t)n * m, V3{1e9, 0, 0});
		for (int j = 0; j < m; j++) {
			const V3 w = add(s.p, mv(s.R, sub(led_model[j].p, imu_pos))), nw = mv(s.R, led_model[j].n);
			for (int i = 0; i < n; i++) {
				const V3 c = sub(w, in[i].o);
				const double along = c.x * in[i].d.x + c.y * in[i].d.y + c.z * in[i].d.z;
				if (along < 0.1 || nw.x * c.x + nw.y * c.y + nw.z * c.z > 0) continue; // faces away
				off[(size_t)i * m + j] = sub(c, scl(in[i].d, along));
			}
		}
		const double tol = prm.label_tol, reach = prm.label_reach;
		Hyp best, second;
		for (int i0 = 0; i0 < n; i0++)
			for (int j0 = 0; j0 < m; j0++) {
				const V3 sh = off[(size_t)i0 * m + j0];
				if (nrm(sh) > reach) continue;
				Hyp h;
				uint64_t taken = 0;
				V3 mean{};
				for (int i = 0; i < n; i++) {
					h.lab[i] = -1;
					double bd = tol;
					for (int j = 0; j < m; j++) {
						const double d = nrm(sub(off[(size_t)i * m + j], sh));
						if (d < bd && !(in[i].cam == in[i0].cam && (taken >> j & 1))) { bd = d; h.lab[i] = j; }
					}
					if (h.lab[i] < 0) continue;
					if (in[i].cam == in[i0].cam) taken |= 1ull << h.lab[i];
					h.cnt++;
					mean = add(mean, off[(size_t)i * m + h.lab[i]]);
				}
				h.shift = h.cnt ? nrm(scl(mean, 1.0 / h.cnt)) : 1e9;
				auto better = [](const Hyp &a, const Hyp &b) { return a.cnt != b.cnt ? a.cnt > b.cnt : a.shift < b.shift; };
				bool same = best.cnt > 0;
				for (int i = 0; i < n && same; i++) same = h.lab[i] == best.lab[i] || h.lab[i] < 0 || best.lab[i] < 0;
				if (better(h, best)) { if (!same) second = best; best = h; }
				else if (!same && better(h, second)) second = h;
			}
		if (best.cnt < 3 || best.cnt * 4 < n * 3) return 0;
		// a rival with as many dots must need a clearly larger shift
		if (second.cnt >= best.cnt && second.shift < best.shift + prm.label_margin) return 0;
		int k = 0;
		for (int i = 0; i < n; i++)
			if (best.lab[i] >= 0) { out[k] = in[i]; out[k].led = led_model[best.lab[i]].p; k++; }
		return k;
	}
	// One camera frame of the controller, whatever its quality. A strong fit is believed (and puts a
	// lost filter right at once); a weak one only through its dots, with the labels checked against
	// the estimate, so it can't throw the controller somewhere else.
	double FixFrame(int64_t t, const Dot *dots, int n, const V3 &p_origin, const M3 &R_meas, int leds, int cams, double rms,
	                const V3 *los = nullptr)
	{
		const bool strong = (leds >= 8 && rms < prm.strong_rms) || (leds >= 7 && rms < 0.75) || (leds >= 6 && rms < prm.sharp_rms) || (cams >= 2 && leds >= 11 && rms < 2.2);
		if (!ok_ || resting_ || led_model.empty()) return FixRays(t, dots, n, p_origin, R_meas, leds, cams, los);
		size_t k = snaps_.size();
		while (k > 0 && snaps_[k - 1].t > t) k--;
		if (k == 0) return Fix(t, p_origin, R_meas, leds, cams, los);
		State st = snaps_[k - 1];
		const Sample *nx = NextSample(st.t);
		if (nx && t > st.t) Propagate(st, t, nx->a, nx->w, nx->rest);
		const double e = nrm(sub(p_origin, sub(st.p, mv(st.R, imu_pos))));
		const double turn = nrm(logso3(mm(tr(st.R), R_meas)));
		if (strong) {
			const int r0 = rejected, l0 = relocks;
			const double res = FixRays(t, dots, n, p_origin, R_meas, leds, cams, los);
			// (a wrong assignment can look strong too, but then it is turned: leave that to FixRays,
			// which wants it three times in a row)
			if (rejected > r0 && relocks == l0 && turn < prm.strong_turn) {
				// the estimate, not this fit, is what's wrong: start again here
				rejected = r0;
				strong_relocks++;
				Restart(t, st, p_origin, R_meas);
			}
			last_strong_t_ = t;
			odd_n_ = 0;
			return res;
		}
		// Wrong assignments scatter; if weak fits keep naming the same other place with the right
		// rotation, it is the estimate that settled on a wrong assignment.
		const V3 odd = sub(p_origin, sub(st.p, mv(st.R, imu_pos)));
		if (e > prm.odd_m && turn < prm.weak_turn && rms < 1.5) {
			odd_n_ = odd_n_ > 0 && t - odd_t_ < 150000 && nrm(sub(odd, odd_)) < 0.5 * prm.odd_m ? odd_n_ + 1 : 1;
			odd_ = odd;
			odd_t_ = t;
			if (odd_n_ >= (cams >= 2 ? prm.odd_frames / 2 : prm.odd_frames)) {
				odd_n_ = 0;
				odd_relocks++;
				Restart(t, st, p_origin, R_meas);
				return e;
			}
		} else {
			odd_n_ = 0;
		}
		if (t - last_fix_t_prev_ <= prm.weak_wait_us) {
			static thread_local Dot d2[kMaxDots];
			const int m = Relabel(st, dots, n, d2);
			if (m >= 3 && FixDots(t, d2, m) >= 2) { relabelled++; return e; }
			weak_skipped++; // coast on the motion sensors
			return e;
		}
		// Out of sight for a while: a weak fit has to do, if it at least agrees about the rotation
		if (turn > prm.weak_turn && t - last_fix_t_prev_ < 2 * prm.weak_wait_us) { weak_skipped++; return e; }
		return Fix(t, p_origin, R_meas, leds, cams, los);
	}
	// start again at this pose, keeping the learned sensor offsets
	void Restart(int64_t t, const State &from, const V3 &p_origin, const M3 &R_meas)
	{
		far_count_ = 0;
		keep_bg_ = from.bg; keep_ba_ = from.ba;
		Init(t, p_origin, R_meas);
		last_fix_t_ = last_fix_t_prev_ = t;
		for (const Sample &smp : hist_)
			if (smp.t > s_.t) {
				Propagate(s_, smp.t, smp.a, smp.w, smp.rest);
				snaps_.push_back(s_);
			}
	}
	int64_t last_strong_t_ = 0, odd_t_ = 0;
	V3 odd_;
	int odd_n_ = 0, odd_relocks = 0;
	uint64_t ray_fixes = 0;
	static constexpr int kMaxDots = 48;

	// Small copy of what's needed to output a pose; cheap to copy, so readers on other threads
	// never have to wait for a fix's replay.
	struct Snap {
		bool ok = false;
		bool still = false;
		int64_t last_fix = 0;
		State s; // (P unused)
		V3 w;    // latest bias-corrected turn rate (body)
		V3 imu_pos;
	};
	Snap MakeSnap() const
	{
		Snap n;
		n.ok = ok_;
		n.still = resting_;
		n.last_fix = last_fix_t_;
		n.s.t = s_.t; n.s.p = s_.p; n.s.v = s_.v; n.s.R = s_.R; n.s.bg = s_.bg; n.s.ba = s_.ba;
		n.w = last_w_valid_ ? sub(last_w_, s_.bg) : V3{};
		if (n.still) { n.s.v = {}; n.w = {}; }
		n.imu_pos = imu_pos;
		return n;
	}
	// LED-model origin and orientation at the snapshot's IMU time, extrapolated to host time t.
	static void PoseFrom(const Snap &n, int64_t t, V3 *origin, M3 *R, V3 *vel, V3 *angvel_body)
	{
		double dt = (t - n.s.t) * 1e-6;
		if (dt < 0) dt = 0;
		if (dt > 0.05) dt = 0.05;
		const V3 &w = n.w, &ip = n.imu_pos;
		M3 Rt = mm(n.s.R, expso3(scl(w, dt)));
		V3 p = add(n.s.p, scl(n.s.v, dt));
		*origin = sub(p, mv(Rt, ip));
		*R = Rt;
		if (vel) {
			// origin velocity = v - R (w x ip)
			V3 wxp{w.y * ip.z - w.z * ip.y, w.z * ip.x - w.x * ip.z, w.x * ip.y - w.y * ip.x};
			*vel = sub(n.s.v, mv(Rt, wxp));
		}
		if (angvel_body) *angvel_body = w;
	}
	void PoseAt(int64_t t, V3 *origin, M3 *R, V3 *vel, V3 *angvel_body) const { PoseFrom(MakeSnap(), t, origin, R, vel, angvel_body); }

	int64_t LastFixTime() const { return last_fix_t_; }
	// offsets learned in an earlier session: the filter starts from these instead of zero
	void SetOffsets(const V3 &bg, const V3 &ba)
	{
		keep_bg_ = bg;
		keep_ba_ = ba;
		if (ok_) { s_.bg = bg; s_.ba = ba; }
	}
	int rejected = 0, relocks = 0;

private:
	struct Sample { int64_t t; V3 a, w; bool rest = false; };
	bool ok_ = false;
	State s_;
	std::deque<Sample> hist_;
	std::deque<State> snaps_;
	V3 last_w_;
	bool last_w_valid_ = false;
	int64_t last_fix_t_ = 0;
	int far_count_ = 0;
	bool relocked_ = false;
	int64_t last_fix_t_prev_ = 0; // last accepted fix (state time)
	RestDetector rest_;
	bool resting_ = false;
	V3 rest_off_;       // average camera disagreement while held as resting (m)
	bool RestDisagrees(const V3 &d, double e)
	{
		const double lim = e > 0.025 ? 0.025 / e : 1.0;
		rest_off_ = add(scl(rest_off_, 0.85), scl(d, 0.15 * lim));
		if (nrm(rest_off_) < 0.012) return false;
		rest_off_ = {};
		rest_.Block(1.0);
		resting_ = false;
		return true;
	}

	const Sample *NextSample(int64_t t) const
	{
		for (const Sample &s : hist_)
			if (s.t > t) return &s;
		return nullptr;
	}

	void Init(int64_t t, const V3 &p_origin, const M3 &R)
	{
		s_ = State();
		s_.t = t;
		s_.R = R;
		s_.p = add(p_origin, mv(R, imu_pos));
		std::memset(s_.P, 0, sizeof(s_.P));
		const double sd[15] = {0.01, 0.01, 0.01, 0.5, 0.5, 0.5, 0.05, 0.05, 0.05, 0.01, 0.01, 0.01, 0.3, 0.3, 0.3};
		for (int i = 0; i < 15; i++) s_.P[i * 15 + i] = sd[i] * sd[i];
		// keep learned offsets across a re-lock
		s_.bg = keep_bg_;
		s_.ba = keep_ba_;
		snaps_.clear();
		snaps_.push_back(s_);
		ok_ = true;
		last_fix_t_ = t;
		last_fix_t_prev_ = t;
	}
	V3 keep_bg_, keep_ba_;

	// rest: held as resting when this sample arrived (not now: past samples are replayed after a fix)
	void Propagate(State &s, int64_t t, const V3 &a_m, const V3 &w_m, bool rest)
	{
		double dt = (t - s.t) * 1e-6;
		if (dt <= 0) return;
		if (dt > 0.05) dt = 0.05;
		V3 w = sub(w_m, s.bg), a = sub(a_m, s.ba);
		last_w_ = w_m;
		last_w_valid_ = true;
		V3 aw = mv(s.R, a);
		aw.y -= 9.80665;
		M3 Rold = s.R;
		M3 dR = expso3(scl(w, dt));
		if (rest) {
			// Sitting still: leftover accelerometer bias must not walk the position, and the
			// reported origin moves if the orientation keeps integrating a quiet gyro.
			s.v = {};
		} else {
			s.p = add(s.p, add(scl(s.v, dt), scl(aw, 0.5 * dt * dt)));
			s.v = add(s.v, scl(aw, dt));
			s.R = mm(s.R, dR);
			orthonormalize(s.R);
		}
		// covariance: P = F P F^T + Q, F sparse
		static thread_local double F[15 * 15], T1[15 * 15];
		std::memset(F, 0, sizeof(F));
		for (int i = 0; i < 15; i++) F[i * 15 + i] = 1;
		for (int i = 0; i < 3; i++) F[i * 15 + 3 + i] = dt; // dp/dv
		M3 Ra = mm(Rold, skew(a)), dRt = tr(dR);
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++) {
				F[(3 + i) * 15 + 6 + j] = -Ra.m[i * 3 + j] * dt;   // dv/dtheta
				F[(3 + i) * 15 + 12 + j] = -Rold.m[i * 3 + j] * dt; // dv/dba
				F[(6 + i) * 15 + 6 + j] = dRt.m[i * 3 + j];         // dtheta/dtheta
			}
		for (int i = 0; i < 3; i++) F[(6 + i) * 15 + 9 + i] = -dt; // dtheta/dbg
		Mul15(F, s.P, T1);
		MulT15(T1, F, s.P);
		const double qa = prm.acc_noise * prm.acc_noise * dt, qg = prm.gyr_noise * prm.gyr_noise * dt;
		const double qbg = prm.bg_walk * prm.bg_walk * dt, qba = prm.ba_walk * prm.ba_walk * dt;
		for (int i = 0; i < 3; i++) {
			s.P[(3 + i) * 16] += qa;
			s.P[(6 + i) * 16] += qg;
			s.P[(9 + i) * 16] += qbg;
			s.P[(12 + i) * 16] += qba;
		}
		s.t = t;
	}

	bool los_ok_ = false;
	V3 los_;
	double ApplyFix(State &s, const V3 &pm, const M3 &Rm, int leds, int cams)
	{
		V3 origin = sub(s.p, mv(s.R, imu_pos));
		V3 dpos = sub(pm, origin);
		double e = nrm(dpos);
		// no camera fix for a while (controller was out of view): the estimate has drifted, so a
		// far-off fix restarts the filter at once instead of being treated as a bad fix
		const bool stale = s.t - last_fix_t_prev_ > 300000;
		if (e > prm.relock_m) {
			// held as resting: one far-off fix is a bad solve, but not if they keep coming
			if (resting_) {
				s.v = {};
				last_fix_t_ = s.t;
				rest_held++;
				if (e > rest_held_max) rest_held_max = e;
				if (!RestDisagrees(dpos, e)) return e;
			}
			// far off: a bad fix, or the filter has lost the controller; restart only if repeated
			if (stale || ++far_count_ >= 3) {
				keep_bg_ = s.bg; keep_ba_ = s.ba;
				relocks++;
				int64_t t = s.t;
				Init(t, pm, Rm);
				s = s_;
				far_count_ = 0;
				relocked_ = true;
				last_fix_t_prev_ = t;
			} else {
				rejected++;
			}
			return e;
		}
		far_count_ = 0;
		last_fix_t_prev_ = s.t;
		// measurement: z = [origin position; orientation error (body frame)]
		double r[6];
		r[0] = dpos.x; r[1] = dpos.y; r[2] = dpos.z;
		V3 dth = logso3(mm(tr(s.R), Rm));
		r[3] = dth.x; r[4] = dth.y; r[5] = dth.z;
		// Lying still, camera fits wander by a few millimetres and a weak one can jump several
		// centimetres; taking those is the desk jitter. So the pose is held - but the cameras keep a
		// say: their average disagreement is followed (single jumps limited), and once it is clearly
		// more than that wander the controller is not lying still, so tracking simply carries on.
		if (resting_) {
			s.v = {};
			last_fix_t_ = s.t;
			rest_held++;
			if (e > rest_held_max) rest_held_max = e;
			if (!RestDisagrees(dpos, e)) return e;
		}
		// H (6x15): position rows: I on p, R[ip]x on theta ; rotation rows: I on theta
		static thread_local double H[6 * 15];
		std::memset(H, 0, sizeof(H));
		M3 Rs = mm(s.R, skew(imu_pos));
		for (int i = 0; i < 3; i++) {
			H[i * 15 + i] = 1;
			for (int j = 0; j < 3; j++) H[i * 15 + 6 + j] = Rs.m[i * 3 + j];
			H[(3 + i) * 15 + 6 + i] = 1;
		}
		// noise: weaker fits count less
		double sp = prm.pos_sigma * (1 + 0.4 * (8 - (leds < 8 ? leds : 8))) * (cams == 1 ? 1.5 : 1.0);
		double sr = prm.rot_sigma * (leds < 6 ? 1.5 : 1.0);
		// one camera: distance comes only from how spread out the visible LEDs look - a few cm off at
		// arm's length (grows with distance squared), while the direction stays sub-mm. Without
		// this the distance noise showed up as jumps when tracking passed between cameras.
		double sd2 = 0;
		if (cams == 1 && los_ok_) {
			const double range = nrm(los_);
			const double sdepth = prm.mono_depth_k * range * range;
			sd2 = sdepth > sp ? sdepth * sdepth - sp * sp : 0;
		}
		// S = H P H^T + Rn (6x6)
		static thread_local double PHt[15 * 6];
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 6; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += s.P[i * 15 + k] * H[j * 15 + k];
				PHt[i * 6 + j] = sum;
			}
		double S[36];
		for (int i = 0; i < 6; i++)
			for (int j = 0; j < 6; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += H[i * 15 + k] * PHt[k * 6 + j];
				S[i * 6 + j] = sum + (i == j ? (i < 3 ? sp * sp : sr * sr) : 0);
				if (i < 3 && j < 3 && sd2 > 0) {
					const double rn = nrm(los_);
					const double l[3] = {los_.x / rn, los_.y / rn, los_.z / rn};
					S[i * 6 + j] += sd2 * l[i] * l[j];
				}
			}
		double Si[36];
		if (!Inv6(S, Si)) return e;
		double maha = 0;
		for (int i = 0; i < 6; i++)
			for (int j = 0; j < 6; j++) maha += r[i] * Si[i * 6 + j] * r[j];
		if (maha > prm.gate) {
			rejected++;
			return e;
		}
		// K = P H^T S^-1 (15x6); dx = K r ; P = (I - K H) P
		static thread_local double K[15 * 6];
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 6; j++) {
				double sum = 0;
				for (int k = 0; k < 6; k++) sum += PHt[i * 6 + k] * Si[k * 6 + j];
				K[i * 6 + j] = sum;
			}
		double dx[15];
		for (int i = 0; i < 15; i++) {
			double sum = 0;
			for (int k = 0; k < 6; k++) sum += K[i * 6 + k] * r[k];
			dx[i] = sum;
		}
		s.p = add(s.p, {dx[0], dx[1], dx[2]});
		s.v = add(s.v, {dx[3], dx[4], dx[5]});
		s.R = mm(s.R, expso3({dx[6], dx[7], dx[8]}));
		orthonormalize(s.R);
		s.bg = add(s.bg, {dx[9], dx[10], dx[11]});
		s.ba = add(s.ba, {dx[12], dx[13], dx[14]});
		// P = P - K (H P) ; H P = PHt^T
		static thread_local double Pn[15 * 15];
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 15; j++) {
				double sum = 0;
				for (int k = 0; k < 6; k++) sum += K[i * 6 + k] * PHt[j * 6 + k];
				Pn[i * 15 + j] = s.P[i * 15 + j] - sum;
			}
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 15; j++) s.P[i * 15 + j] = 0.5 * (Pn[i * 15 + j] + Pn[j * 15 + i]);
		// keep the offsets sane
		auto clamp3 = [](V3 &v, double lim) {
			double n = nrm(v);
			if (n > lim) v = scl(v, lim / n);
		};
		clamp3(s.bg, 0.1);
		clamp3(s.ba, 2.0);
		last_fix_t_ = s.t;
		return e;
	}

	// residual (2 numbers: the LED's offset from the ray, across it) and its 2x15 Jacobian
	// n_cam: dots from the same camera in this update (they share cam_sigma)
	bool DotRows(const State &s, const Dot &dt, int n_cam, double r[2], double H[2 * 15], double &var) const
	{
		V3 q = sub(dt.led, imu_pos);
		V3 w = sub(add(s.p, mv(s.R, q)), dt.o);
		double range = w.x * dt.d.x + w.y * dt.d.y + w.z * dt.d.z;
		if (range < 0.1) return false;
		// two unit directions across the ray
		V3 a = std::fabs(dt.d.x) < 0.6 ? V3{1, 0, 0} : V3{0, 1, 0};
		double ad = a.x * dt.d.x + a.y * dt.d.y + a.z * dt.d.z;
		V3 b1 = sub(a, scl(dt.d, ad));
		b1 = scl(b1, 1 / nrm(b1));
		V3 b2{dt.d.y * b1.z - dt.d.z * b1.y, dt.d.z * b1.x - dt.d.x * b1.z, dt.d.x * b1.y - dt.d.y * b1.x};
		const V3 bs[2] = {b1, b2};
		// LED = p + R q ; d LED = dp - R [q]x dtheta
		M3 RQ = mm(s.R, skew(q));
		std::memset(H, 0, sizeof(double) * 2 * 15);
		for (int i = 0; i < 2; i++) {
			const V3 &b = bs[i];
			r[i] = -(b.x * w.x + b.y * w.y + b.z * w.z); // measured offset is 0
			H[i * 15 + 0] = b.x; H[i * 15 + 1] = b.y; H[i * 15 + 2] = b.z;
			for (int j = 0; j < 3; j++)
				H[i * 15 + 6 + j] = -(b.x * RQ.m[j] + b.y * RQ.m[3 + j] + b.z * RQ.m[6 + j]);
		}
		const double trust = dt.trust < 0.02 ? 0.02 : dt.trust > 1 ? 1 : dt.trust;
		var = (prm.dot_sigma * prm.dot_sigma / trust + n_cam * prm.cam_sigma * prm.cam_sigma) * range * range;
		return true;
	}
	// 2x2 innovation covariance S = H P H^T + var I, and P H^T (15x2)
	static bool Innov(const State &s, const double H[2 * 15], double var, double PHt[15 * 2], double Si[4])
	{
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 2; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += s.P[i * 15 + k] * H[j * 15 + k];
				PHt[i * 2 + j] = sum;
			}
		double S[4];
		for (int i = 0; i < 2; i++)
			for (int j = 0; j < 2; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += H[i * 15 + k] * PHt[k * 2 + j];
				S[i * 2 + j] = sum + (i == j ? var : 0);
			}
		double det = S[0] * S[3] - S[1] * S[2];
		if (det <= 1e-18) return false;
		Si[0] = S[3] / det; Si[1] = -S[1] / det; Si[2] = -S[2] / det; Si[3] = S[0] / det;
		return true;
	}
	int ApplyDots(State &s, const Dot *dots, int n)
	{
		// long without a fix, the estimate may be far off; a few dots can't put that right safely
		if (s.t - last_fix_t_prev_ > 300000) return 0;
		double r[2], H[2 * 15], var, PHt[15 * 2], Si[4];
		auto maha = [&](const double *rr) { return rr[0] * (Si[0] * rr[0] + Si[1] * rr[1]) + rr[1] * (Si[2] * rr[0] + Si[3] * rr[1]); };
		// first: do at least two dots agree with the prediction?
		bool ok[kMaxDots] = {false};
		int agree = 0, nc[kMaxDots] = {0};
		if (n > kMaxDots) n = kMaxDots;
		for (int i = 0; i < n; i++)
			for (int j = 0; j < n; j++) nc[i] += dots[j].cam == dots[i].cam;
		for (int i = 0; i < n; i++)
			if (DotRows(s, dots[i], nc[i], r, H, var) && Innov(s, H, var, PHt, Si) && maha(r) < prm.dot_gate) { ok[i] = true; agree++; }
		if (agree < 2) { rejected++; return 0; }
		if (resting_) {
			// Same as a full camera fix: while the IMU says still, a few dots must not walk the pose.
			s.v = {};
			last_fix_t_ = s.t;
			last_fix_t_prev_ = s.t;
			rest_held++;
			return agree;
		}
		int used = 0;
		for (int i = 0; i < n; i++) {
			if (!ok[i] || !DotRows(s, dots[i], nc[i], r, H, var) || !Innov(s, H, var, PHt, Si)) continue;
			if (maha(r) > prm.dot_gate) continue;
			double K[15 * 2], dx[15];
			for (int a = 0; a < 15; a++) {
				K[a * 2 + 0] = PHt[a * 2] * Si[0] + PHt[a * 2 + 1] * Si[2];
				K[a * 2 + 1] = PHt[a * 2] * Si[1] + PHt[a * 2 + 1] * Si[3];
				dx[a] = K[a * 2] * r[0] + K[a * 2 + 1] * r[1];
			}
			s.p = add(s.p, {dx[0], dx[1], dx[2]});
			s.v = add(s.v, {dx[3], dx[4], dx[5]});
			s.R = mm(s.R, expso3({dx[6], dx[7], dx[8]}));
			orthonormalize(s.R);
			s.bg = add(s.bg, {dx[9], dx[10], dx[11]});
			s.ba = add(s.ba, {dx[12], dx[13], dx[14]});
			static thread_local double Pn[15 * 15];
			for (int a = 0; a < 15; a++)
				for (int b = 0; b < 15; b++)
					Pn[a * 15 + b] = s.P[a * 15 + b] - (K[a * 2] * PHt[b * 2] + K[a * 2 + 1] * PHt[b * 2 + 1]);
			for (int a = 0; a < 15; a++)
				for (int b = 0; b < 15; b++) s.P[a * 15 + b] = 0.5 * (Pn[a * 15 + b] + Pn[b * 15 + a]);
			used++;
		}
		if (used >= 2) {
			last_fix_t_ = s.t;
			last_fix_t_prev_ = s.t;
		}
		return used;
	}

	static void Mul15(const double *A, const double *B, double *C)
	{
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 15; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += A[i * 15 + k] * B[k * 15 + j];
				C[i * 15 + j] = sum;
			}
	}
	static void MulT15(const double *A, const double *B, double *C) // C = A B^T
	{
		for (int i = 0; i < 15; i++)
			for (int j = 0; j < 15; j++) {
				double sum = 0;
				for (int k = 0; k < 15; k++) sum += A[i * 15 + k] * B[j * 15 + k];
				C[i * 15 + j] = sum;
			}
	}
	static bool Inv6(const double *S, double *Si)
	{
		double A[6][12];
		for (int i = 0; i < 6; i++)
			for (int j = 0; j < 12; j++) A[i][j] = j < 6 ? S[i * 6 + j] : (j - 6 == i ? 1 : 0);
		for (int c = 0; c < 6; c++) {
			int p = c;
			for (int r = c + 1; r < 6; r++)
				if (std::fabs(A[r][c]) > std::fabs(A[p][c])) p = r;
			if (std::fabs(A[p][c]) < 1e-18) return false;
			for (int j = 0; j < 12; j++) std::swap(A[c][j], A[p][j]);
			double d = A[c][c];
			for (int j = 0; j < 12; j++) A[c][j] /= d;
			for (int r = 0; r < 6; r++) {
				if (r == c) continue;
				double f = A[r][c];
				for (int j = 0; j < 12; j++) A[r][j] -= f * A[c][j];
			}
		}
		for (int i = 0; i < 6; i++)
			for (int j = 0; j < 6; j++) Si[i * 6 + j] = A[i][6 + j];
		return true;
	}
};

} // namespace ekf
