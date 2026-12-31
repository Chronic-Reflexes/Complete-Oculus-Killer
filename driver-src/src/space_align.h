// Where the head tracking's room and the base stations' room lie relative to each other.
//
// Both know "down"; between them lie a heading and a shift (plus a small error in either "down",
// allowed for but held near 0). SteamVR knows where every base station stands in its room, and
// BaseFinder gives rays to them in the head tracking's room: each ray must pass through its base
// station. Two base stations settle everything, even with the head still. One alone never gives the
// heading, so nothing is reported then.
//
// Solved over the last minute of rays, so slow sliding of the head tracking shows as a moving answer.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

class SpaceAlign {
public:
	struct P { double x = 0, y = 0, z = 0; };
	struct Fit {
		bool ok = false;
		double yaw = 0;            // head-tracking room = Ry(yaw) * base-station room + shift
		P shift;
		double tilt_x = 0, tilt_z = 0;
		double sd_pos = 0, sd_yaw = 0; // expected error at the middle of the base stations (m), and rad
		double rms = 0;            // how far the rays miss (rad)
		int rays = 0, bases = 0;
	};
	double ray_sigma = 0.006;      // one ray: dot position + camera calibration (rad)
	double tilt_sigma = 0.005;     // how far the two "downs" may differ (rad)
	double window_s = 60;
	std::map<int, P> bases;        // channel -> position in the base stations' room

	void Add(int64_t t_us, int channel, P o, P d)
	{
		if (!rays_.empty() && t_us < rays_.back().t) rays_.clear();
		// a few a second per base station and direction of view are plenty
		int64_t &last = last_[channel];
		if (t_us - last < 90000 && t_us >= last) return;
		last = t_us;
		rays_.push_back({t_us, channel, o, d});
		while (!rays_.empty() && (t_us - rays_.front().t) * 1e-6 > window_s) rays_.pop_front();
	}
	void Clear() { rays_.clear(); have_ = false; }

	Fit Solve()
	{
		Fit f;
		std::vector<const Ray *> r;
		std::map<int, int> count;
		for (const Ray &q : rays_) if (bases.count(q.ch)) { r.push_back(&q); count[q.ch]++; }
		for (auto &c : count) if (c.second >= 10) f.bases++;
		f.rays = (int)r.size();
		if (f.bases < 2) return f;
		uint32_t used = 0;
		for (auto &c : count) used |= 1u << (c.first & 31);
		if (used != used_) { used_ = used; have_ = false; } // x_ is about the middle of these
		mid_ = {};
		for (auto &c : count) { const P &b = bases[c.first]; mid_ = {mid_.x + b.x / count.size(), mid_.y + b.y / count.size(), mid_.z + b.z / count.size()}; }
		double x[6], cost, C[6];
		bool ok = have_;
		if (ok) { std::copy(x_, x_ + 6, x); ok = Refine(r, x, &cost, C) && cost < 9; }
		if (!ok) {
			// from nothing: try every heading, solve the shift for each, refine the best few
			std::vector<std::pair<double, double>> tries;
			for (int i = 0; i < 120; i++) {
				double y[6] = {i * 0.0523598776, 0, 0, 0, 0, 0};
				tries.push_back({Shift(r, y), y[0]});
			}
			double best = 1e18, second = 1e18, by = 0;
			std::sort(tries.begin(), tries.end());
			for (int i = 0; i < 12; i++) {
				double y[6] = {tries[i].second, 0, 0, 0, 0, 0}, c, S[6];
				Shift(r, y);
				if (!Refine(r, y, &c, S)) continue;
				const bool same = std::fabs(std::remainder(y[0] - by, 6.283185307)) < 0.05;
				if (c < best) { if (!same) second = best; best = c; by = y[0]; std::copy(y, y + 6, x); std::copy(S, S + 6, C); }
				else if (!same && c < second) second = c;
			}
			// two answers that fit about as well: wait for the head to move
			if (best > 9 || second < best * 4 + 1) return f;
			cost = best;
		}
		f.sd_yaw = std::sqrt(C[0]);
		f.sd_pos = std::sqrt(C[1] + C[2] + C[3]);
		f.rms = std::sqrt(cost) * ray_sigma;
		if (f.sd_pos > 0.05 || f.sd_yaw > 0.02) return f;
		have_ = true;
		std::copy(x, x + 6, x_);
		f.yaw = std::remainder(x[0], 6.283185307179586);
		f.tilt_x = x[4]; f.tilt_z = x[5];
		// x holds where the middle of the base stations goes
		const P z = Turn(x, {-mid_.x, -mid_.y, -mid_.z});
		f.shift = z;
		f.ok = true;
		return f;
	}
	// a point of the base stations' room in the head tracking's room
	static P Apply(const Fit &f, P p)
	{
		const double x[6] = {f.yaw, f.shift.x, f.shift.y, f.shift.z, f.tilt_x, f.tilt_z};
		return Turn(x, p);
	}

	// and back
	static P Undo(const Fit &f, P q)
	{
		P p{};
		for (int i = 0; i < 6; i++) { // the tilt is tiny: a few rounds are exact
			const P r = Apply(f, p);
			const double c = std::cos(f.yaw), s = std::sin(f.yaw), x = q.x - r.x, y = q.y - r.y, z = q.z - r.z;
			p = {p.x + c * x - s * z, p.y + y, p.z + s * x + c * z};
		}
		return p;
	}

private:
	struct Ray { int64_t t; int ch; P o, d; };
	std::deque<Ray> rays_;
	std::map<int, int64_t> last_;
	bool have_ = false;
	uint32_t used_ = 0;
	double x_[6] = {};
	P mid_;

	// Ry(yaw) * (I + [tilt]x) * p + shift
	static P Turn(const double x[6], P p)
	{
		const P q{p.x - x[5] * p.y, p.y + x[5] * p.x - x[4] * p.z, p.z + x[4] * p.y};
		const double c = std::cos(x[0]), s = std::sin(x[0]);
		return {c * q.x + s * q.z + x[1], q.y + x[2], -s * q.x + c * q.z + x[3]};
	}
	P Rel(int ch) const { const P &b = bases.at(ch); return {b.x - mid_.x, b.y - mid_.y, b.z - mid_.z}; }
	// best shift for a heading (linear: distance of each base station to its rays)
	double Shift(const std::vector<const Ray *> &r, double x[6]) const
	{
		double A[3][4] = {};
		x[1] = x[2] = x[3] = 0;
		for (const Ray *q : r) {
			const P b = Turn(x, Rel(q->ch)), e{q->o.x - b.x, q->o.y - b.y, q->o.z - b.z};
			const double d[3] = {q->d.x, q->d.y, q->d.z}, v[3] = {e.x, e.y, e.z};
			for (int i = 0; i < 3; i++)
				for (int j = 0; j < 3; j++) {
					const double p = (i == j) - d[i] * d[j];
					A[i][j] += p;
					A[i][3] += p * v[j];
				}
		}
		double s[3];
		if (!Lin<3>(A, s, nullptr)) return 1e18;
		x[1] = s[0]; x[2] = s[1]; x[3] = s[2];
		double c = 0;
		for (const Ray *q : r) { double e[3]; c += Miss(*q, x, e) / (ray_sigma * ray_sigma); }
		return c / r.size();
	}
	// squared angle by which a ray misses its base station; e: the miss as a vector
	double Miss(const Ray &q, const double x[6], double e[3]) const
	{
		const P b = Turn(x, Rel(q.ch));
		const P w{b.x - q.o.x, b.y - q.o.y, b.z - q.o.z};
		const double n = std::max(0.2, std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z));
		e[0] = w.x / n - q.d.x; e[1] = w.y / n - q.d.y; e[2] = w.z / n - q.d.z;
		return e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
	}
	bool Refine(const std::vector<const Ray *> &r, double x[6], double *cost, double C[6]) const
	{
		const double w0 = 1 / (ray_sigma * ray_sigma);
		// neighbouring rays share the camera's calibration error: don't count them as independent
		const double share = std::min(1.0, 40.0 / r.size());
		for (int it = 0; it < 12; it++) {
			double A[6][7] = {}, sum = 0, sw = 0;
			for (const Ray *q : r) {
				double e[3], J[3][6];
				const double m = Miss(*q, x, e) * w0, w = 1 / (1 + m / 9);
				sum += w * m; sw += w;
				for (int k = 0; k < 6; k++) {
					double y[6], g[3];
					std::copy(x, x + 6, y);
					y[k] += 1e-6;
					Miss(*q, y, g);
					for (int i = 0; i < 3; i++) J[i][k] = (g[i] - e[i]) * 1e6;
				}
				for (int a = 0; a < 6; a++)
					for (int i = 0; i < 3; i++) {
						for (int b = 0; b < 6; b++) A[a][b] += w * w0 * share * J[i][a] * J[i][b];
						A[a][6] -= w * w0 * share * J[i][a] * e[i];
					}
			}
			for (int k = 4; k < 6; k++) { const double p = 1 / (tilt_sigma * tilt_sigma); A[k][k] += p; A[k][6] -= p * x[k]; }
			double dx[6];
			if (!Lin<6>(A, dx, C)) return false;
			double step = 0;
			for (int k = 0; k < 6; k++) { x[k] += std::max(-0.5, std::min(0.5, dx[k])); step += std::fabs(dx[k]); }
			*cost = sum / sw;
			if (step < 1e-7) break;
		}
		return std::isfinite(*cost);
	}
	// Gauss-Jordan; var: diagonal of the inverse
	template <int N> static bool Lin(double A[N][N + 1], double x[N], double *var)
	{
		double M[N][2 * N + 1] = {};
		for (int i = 0; i < N; i++) { for (int j = 0; j < N; j++) M[i][j] = A[i][j]; M[i][N + i] = 1; M[i][2 * N] = A[i][N]; }
		for (int i = 0; i < N; i++) {
			int p = i;
			for (int r = i + 1; r < N; r++) if (std::fabs(M[r][i]) > std::fabs(M[p][i])) p = r;
			if (std::fabs(M[p][i]) < 1e-9) return false;
			if (p != i) for (int c = 0; c <= 2 * N; c++) std::swap(M[p][c], M[i][c]);
			const double d = M[i][i];
			for (int c = 0; c <= 2 * N; c++) M[i][c] /= d;
			for (int r = 0; r < N; r++) {
				if (r == i) continue;
				const double f = M[r][i];
				for (int c = 0; c <= 2 * N; c++) M[r][c] -= f * M[i][c];
			}
		}
		for (int i = 0; i < N; i++) { x[i] = M[i][2 * N]; if (var) var[i] = M[i][N + i]; }
		return true;
	}
};
