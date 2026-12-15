#pragma once
// Room lights as fixed reference points for head tracking.
//
// Every short-exposure controller frame shows the room's lights as sharp dots, unblurred whatever
// the room's brightness. The LED tracker hands over the dots no controller explains (rays in the
// headset frame); this class learns, per session, where those lights are and then measures how far
// the head position has drifted since:
//   1. Two cameras seeing the same dot (rays meeting within ~1 cm) give its 3D position.
//   2. A light is trusted ("confirmed") once it has been placed consistently many times from head
//      positions spread over a few cm - a moving dot, or one carried with the head, never is. Its
//      position is then frozen: it marks the room as the head tracking saw it at that moment.
//   3. From then on each sighting says where the head must be for the light to lie on its ray;
//      the gap is the drift. One light corrects across its line of sight only; lights in other
//      directions fill in the rest.
// The driver applies Drift() to the head position (gradually, see OnControllerFrame), feeding this
// class the head position without that correction, so it always measures the total drift.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "constellation.h"

class LightMap {
public:
	using LogFn = std::function<void(const std::string &)>;
	explicit LightMap(LogFn log) : log_(std::move(log)) {}

	// drift estimate (world, m): add to the head position to put the confirmed lights back on their rays
	Vec3 Drift() const { return drift_; }
	// how well the confirmed lights' recent sightings fit (mm, recent average) and when one was seen
	double RecentResidualMm() const { return res_avg_ * 1000; }
	int64_t LastSightingUs() const { return last_sighting_us_; }
	int Confirmed() const
	{
		int n = 0;
		for (auto &l : lights_) n += l.confirmed;
		return n;
	}

	// head_imu_w: headset IMU position (world) at the frame's exposure; R_wh: world <- headset IMU
	void Update(int64_t frame_us, const Vec3 &head_imu_w, const Mat3d &R_wh,
	            const std::vector<ConstellationTracker::LightObs> &obs)
	{
		// rays in world coordinates
		struct Ray { int cam; Vec3 o, d; int size; int light = -1; };
		std::vector<Ray> rays;
		rays.reserve(obs.size());
		for (auto &ob : obs) {
			Ray r;
			r.cam = ob.cam;
			// with the current drift correction applied, so sightings keep matching as drift grows
			r.o = Add_(Add_(head_imu_w, drift_), Mv_(R_wh, ob.o));
			r.d = Mv_(R_wh, ob.d);
			r.size = ob.size;
			rays.push_back(r);
		}
		frames_++;
		obs_total_ += rays.size();

		// 1. sightings of known lights: the nearest light to each ray (by angle), if clearly nearest
		for (auto &r : rays) {
			int best = -1;
			double b1 = 1e9, b2 = 1e9;
			for (size_t i = 0; i < lights_.size(); i++) {
				Vec3 w = Sub_(lights_[i].p, r.o);
				double t = Dot_(w, r.d);
				if (t < 0.2) continue;
				double ang = Norm_(Sub_(w, Scale_(r.d, t))) / t;
				if (ang < b1) { b2 = b1; b1 = ang; best = (int)i; }
				else if (ang < b2) b2 = ang;
			}
			const double gate = 0.03; // ~1.7 degrees
			if (best >= 0 && b1 < gate && b2 > 2.0 * b1 + 0.005) r.light = best;
		}

		// 2. place dots seen by two cameras (rays meeting closely), new or not yet confirmed
		for (size_t a = 0; a < rays.size(); a++)
			for (size_t b = a + 1; b < rays.size(); b++) {
				const Ray &ra = rays[a], &rb = rays[b];
				if (ra.cam == rb.cam) continue;
				if (ra.light >= 0 && rb.light >= 0 && ra.light != rb.light) continue;
				if (ra.light >= 0 && lights_[ra.light].confirmed) continue;
				if (rb.light >= 0 && lights_[rb.light].confirmed) continue;
				Vec3 P;
				double gap, ta, tb;
				if (!Closest(ra.o, ra.d, rb.o, rb.d, P, gap, ta, tb)) continue;
				if (gap > 0.01 || ta < 0.25 || tb < 0.25 || ta > 10 || tb > 10) continue;
				// two cameras ~11 cm apart pin the depth of far lights much less tightly than the
				// direction (error grows with distance squared): allowances scale with it
				const double dist = 0.5 * (ta + tb), dscale = std::fmax(1.0, dist * dist);
				int li = ra.light >= 0 ? ra.light : rb.light;
				if (li < 0)
					for (size_t i = 0; i < lights_.size(); i++)
						if (!lights_[i].confirmed && Norm_(Sub_(lights_[i].mean, P)) < 0.05 * dscale) { li = (int)i; break; }
				if (li < 0) {
					bool near_known = false; // the same light again, slightly off: not a new one
					for (auto &k : lights_)
						if (k.confirmed && Norm_(Sub_(k.p, P)) < 0.15 * dscale) near_known = true;
					if (near_known) continue;
					Light l;
					l.id = next_id_++;
					l.mean = l.p = P;
					l.head_min = l.head_max = head_imu_w;
					lights_.push_back(l);
					li = (int)lights_.size() - 1;
				}
				Light &l = lights_[li];
				// running mean and spread of the placements, and how far the head moved meanwhile
				l.places++;
				Vec3 dm = Sub_(P, l.mean);
				l.mean = Add_(l.mean, Scale_(dm, 1.0 / l.places));
				l.m2 += Dot_(dm, Sub_(P, l.mean));
				l.p = l.mean;
				Grow(l, head_imu_w);
				l.last_us = frame_us;
				const double spread = l.places > 1 ? std::sqrt(l.m2 / (l.places - 1)) : 1.0;
				const double moved = Norm_(Sub_(l.head_max, l.head_min));
				if (l.places >= 20 && spread < 0.015 * dscale && moved > 0.05) {
					l.confirmed = true;
					char buf[256];
					std::snprintf(buf, sizeof(buf),
					              "[deoculus lights] light %d confirmed at (%.3f, %.3f, %.3f) m, %.2f m away, "
					              "placed %d times, spread %.1f cm, head moved %.0f cm",
					              l.id, l.p.x, l.p.y, l.p.z, Norm_(Sub_(l.p, head_imu_w)), l.places, spread * 100,
					              moved * 100);
					log_(buf);
				}
				rays[a].light = rays[b].light = li;
			}

		// 3. drift from confirmed lights: least squares over this frame's sightings for the change in
		// the correction. Each ray only says something across its own direction (I - d d^T); a small
		// prior keeps the rest where it is.
		// Guards (a runaway in testing: once the estimate drifted, other dots - controller LEDs -
		// got matched to the light and pulled it further, to metres): a light counts only when two
		// cameras see it in the same frame and agree, each sighting may ask for at most 3 cm more
		// than the current estimate, and the estimate moves at most 1 mm per frame, 30 cm in all.
		int cams_seeing[64] = {0};
		for (auto &r : rays)
			if (r.light >= 0 && r.light < 64 && lights_[r.light].confirmed) cams_seeing[r.light] |= 1 << r.cam;
		auto two_cams = [&](int li) { int m = li < 64 ? cams_seeing[li] : 0; return m && (m & (m - 1)); };
		double A[9] = {0}, bv[3] = {0};
		int used = 0;
		for (auto &r : rays) {
			if (r.light < 0 || !lights_[r.light].confirmed || !two_cams(r.light)) continue;
			Light &l = lights_[r.light];
			Vec3 w = Sub_(l.p, r.o);
			Vec3 e = Sub_(w, Scale_(r.d, Dot_(w, r.d))); // light's offset from the ray, across it
			if (Norm_(e) > 0.03) { gated_++; continue; } // a wrong match, not drift
			l.last_us = frame_us;
			l.sightings++;
			const double dd[3] = {r.d.x, r.d.y, r.d.z}, ee[3] = {e.x, e.y, e.z};
			for (int i = 0; i < 3; i++) {
				for (int j = 0; j < 3; j++) A[i * 3 + j] += (i == j ? 1.0 : 0.0) - dd[i] * dd[j];
				bv[i] += ee[i];
			}
			used++;
			res_sum2_ += Dot_(e, e); // residual with the current correction, for the log
			res_avg_ += 0.05 * (Norm_(e) - res_avg_);
			last_sighting_us_ = frame_us;
			res_n_++;
		}
		if (used > 0) {
			const double lam = 0.05 * used;
			for (int i = 0; i < 3; i++) A[i * 4] += lam;
			double x[3];
			if (Solve3(A, bv, x)) {
				const double k = 0.2; // gentle: about 5 frames to follow a change
				Vec3 step = Scale_(Vec3{x[0], x[1], x[2]}, k);
				const double sn = Norm_(step);
				if (sn > 0.001) step = Scale_(step, 0.001 / sn);
				drift_ = Add_(drift_, step);
				const double dn = Norm_(drift_);
				if (dn > 0.30) drift_ = Scale_(drift_, 0.30 / dn);
				drift_frames_++;
			}
		}

		// forget unconfirmed lights not placed for a while
		for (size_t i = 0; i < lights_.size();)
			if (!lights_[i].confirmed && frame_us - lights_[i].last_us > 5000000) lights_.erase(lights_.begin() + i);
			else i++;

		// periodic summary
		if (frame_us - last_log_us_ > 2000000) {
			last_log_us_ = frame_us;
			int conf = 0, cand = 0;
			std::string seen;
			for (auto &l : lights_) {
				if (!l.confirmed) { cand++; continue; }
				conf++;
				char b[64];
				std::snprintf(b, sizeof(b), " #%d:%s", l.id, frame_us - l.last_us < 500000 ? "seen" : "-");
				seen += b;
			}
			char buf[400];
			std::snprintf(buf, sizeof(buf),
			              "[deoculus lights] %d dots/frame, %d confirmed%s, %d candidate(s); drift estimate "
			              "(%.1f, %.1f, %.1f) cm from %d frames, residual %.1f mm, ignored %d sightings",
			              frames_ ? (int)(obs_total_ / frames_) : 0, conf, seen.c_str(), cand, drift_.x * 100,
			              drift_.y * 100, drift_.z * 100, drift_frames_,
			              res_n_ ? std::sqrt(res_sum2_ / res_n_) * 1000 : 0.0, gated_);
			gated_ = 0;
			log_(buf);
			frames_ = obs_total_ = 0;
			drift_frames_ = 0;
			res_sum2_ = 0;
			res_n_ = 0;
		}
	}

private:
	struct Light {
		int id = 0;
		Vec3 p, mean;           // position (world); frozen once confirmed
		double m2 = 0;          // sum of squared placement deviations
		int places = 0, sightings = 0;
		Vec3 head_min, head_max; // range of head positions while placing it
		bool confirmed = false;
		int64_t last_us = 0;
	};

	static Vec3 Add_(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
	static Vec3 Sub_(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
	static Vec3 Scale_(const Vec3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
	static double Dot_(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
	static double Norm_(const Vec3 &a) { return std::sqrt(Dot_(a, a)); }
	static Vec3 Mv_(const Mat3d &m, const Vec3 &v)
	{
		return {m.m[0] * v.x + m.m[1] * v.y + m.m[2] * v.z, m.m[3] * v.x + m.m[4] * v.y + m.m[5] * v.z,
		        m.m[6] * v.x + m.m[7] * v.y + m.m[8] * v.z};
	}
	static void Grow(Light &l, const Vec3 &h)
	{
		l.head_min = {std::fmin(l.head_min.x, h.x), std::fmin(l.head_min.y, h.y), std::fmin(l.head_min.z, h.z)};
		l.head_max = {std::fmax(l.head_max.x, h.x), std::fmax(l.head_max.y, h.y), std::fmax(l.head_max.z, h.z)};
	}
	// closest points of two rays: midpoint P, gap between them, distances along each ray
	static bool Closest(const Vec3 &o1, const Vec3 &d1, const Vec3 &o2, const Vec3 &d2, Vec3 &P, double &gap,
	                    double &t1, double &t2)
	{
		Vec3 w = Sub_(o1, o2);
		double a = Dot_(d1, d1), b = Dot_(d1, d2), c = Dot_(d2, d2), d = Dot_(d1, w), e = Dot_(d2, w);
		double den = a * c - b * b;
		if (den < 1e-6) return false; // nearly parallel: no depth
		t1 = (b * e - c * d) / den;
		t2 = (a * e - b * d) / den;
		Vec3 p1 = Add_(o1, Scale_(d1, t1)), p2 = Add_(o2, Scale_(d2, t2));
		gap = Norm_(Sub_(p1, p2));
		P = Scale_(Add_(p1, p2), 0.5);
		return true;
	}
	static bool Solve3(const double A[9], const double b[3], double x[3])
	{
		double det = A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) +
		             A[2] * (A[3] * A[7] - A[4] * A[6]);
		if (std::fabs(det) < 1e-12) return false;
		double inv[9] = {A[4] * A[8] - A[5] * A[7], A[2] * A[7] - A[1] * A[8], A[1] * A[5] - A[2] * A[4],
		                 A[5] * A[6] - A[3] * A[8], A[0] * A[8] - A[2] * A[6], A[2] * A[3] - A[0] * A[5],
		                 A[3] * A[7] - A[4] * A[6], A[1] * A[6] - A[0] * A[7], A[0] * A[4] - A[1] * A[3]};
		for (int i = 0; i < 3; i++) x[i] = (inv[i * 3] * b[0] + inv[i * 3 + 1] * b[1] + inv[i * 3 + 2] * b[2]) / det;
		return true;
	}

	LogFn log_;
	std::vector<Light> lights_;
	int next_id_ = 1;
	Vec3 drift_;
	int64_t last_log_us_ = 0;
	uint64_t frames_ = 0, obs_total_ = 0;
	int drift_frames_ = 0;
	double res_sum2_ = 0;
	int res_n_ = 0;
	double res_avg_ = 0.02;
	int gated_ = 0;
	int64_t last_sighting_us_ = 0;
};
