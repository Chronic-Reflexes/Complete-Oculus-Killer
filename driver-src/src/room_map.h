// Room map: recognise where the headset is from what the two front cameras see.
//
// Basalt only remembers its last few keyframes, so after the headset was off (or SteamVR restarted)
// it cannot tell where it is in the room. This keeps "views": points of the room with a 256-bit
// fingerprint and a measured distance (the front cameras are a stereo pair), plus the headset pose
// they were seen from. A new picture is matched to the views; enough points that agree on ONE headset
// pose give that pose, or nothing at all.
//
// No images are stored. The file (slam\room_map.bin) describes the user's room: never commit it.
// Not thread safe: one worker thread owns it (see RoomMapWorker in driver_main.cpp).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace roommap {

struct V3 { double x = 0, y = 0, z = 0; };
struct M3 { double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(V3 a) { return std::sqrt(Dot(a, a)); }
inline V3 operator*(const M3 &a, V3 v)
{
	return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
	        a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}
inline M3 operator*(const M3 &a, const M3 &b)
{
	M3 r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
	return r;
}
inline M3 Tr(const M3 &a) { return {{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}}; }
inline M3 FromQuat(double w, double x, double y, double z)
{
	return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
	         2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
}
inline M3 RotY(double a) { const double c = std::cos(a), s = std::sin(a); return {{c, 0, s, 0, 1, 0, -s, 0, c}}; }
inline M3 Exp(V3 w)
{
	const double th = Len(w);
	if (th < 1e-12) return {};
	const V3 k = w * (1 / th);
	const double c = std::cos(th), s = std::sin(th), v = 1 - c;
	return {{c + k.x * k.x * v, k.x * k.y * v - k.z * s, k.x * k.z * v + k.y * s, k.y * k.x * v + k.z * s, c + k.y * k.y * v,
	         k.y * k.z * v - k.x * s, k.z * k.x * v - k.y * s, k.z * k.y * v + k.x * s, c + k.z * k.z * v}};
}
// heading (about y) that best turns b into a, and the tilt left over
inline double YawBetween(const M3 &a, const M3 &b, double *tilt = nullptr)
{
	const M3 d = a * Tr(b);
	if (tilt) *tilt = std::acos(std::max(-1.0, std::min(1.0, d.m[4])));
	return std::atan2(d.m[2] - d.m[6], d.m[0] + d.m[8]);
}

// Kannala-Brandt fisheye camera, pose in the headset IMU frame
struct Cam {
	double fx = 0, fy = 0, cx = 0, cy = 0, k[4] = {};
	M3 R; // IMU <- camera
	V3 p;
	V3 Ray(double u, double v) const
	{
		const double mx = (u - cx) / fx, my = (v - cy) / fy, r = std::sqrt(mx * mx + my * my) + 1e-12;
		double t = r;
		for (int i = 0; i < 10; i++) {
			const double t2 = t * t;
			const double f = t * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) - r;
			const double d = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])));
			t -= f / d;
		}
		const double s = std::sin(t) / r;
		return {mx * s, my * s, std::cos(t)};
	}
	void Project(V3 X, double *u, double *v) const
	{
		const double r = std::sqrt(X.x * X.x + X.y * X.y) + 1e-12, t = std::atan2(r, X.z), t2 = t * t;
		const double d = t * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) / r;
		*u = X.x * d * fx + cx;
		*v = X.y * d * fy + cy;
	}
};

struct Desc { uint64_t w[4]; };
inline int PopCount(uint64_t v)
{
#if defined(_MSC_VER) && defined(_M_X64)
	return (int)__popcnt64(v);
#else
	return __builtin_popcountll(v);
#endif
}
inline int Distance(const Desc &a, const Desc &b)
{
	return PopCount(a.w[0] ^ b.w[0]) + PopCount(a.w[1] ^ b.w[1]) + PopCount(a.w[2] ^ b.w[2]) + PopCount(a.w[3] ^ b.w[3]);
}

struct Feature { float u = 0, v = 0, score = 0; int level = 0; Desc d{}; };

// Corners (FAST-9) over a few image scales, each with a rotated 256-bit brightness-comparison
// fingerprint: survives the head being turned or tilted, and changes in brightness.
class Extractor {
public:
	Extractor()
	{
		// fixed pseudo-random comparison pairs (the map file depends on them: don't change)
		uint32_t s = 0x2545F491u;
		auto rnd = [&s] { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s & 0xffffff) / (double)0x1000000; };
		auto gauss = [&] { double t = -6; for (int i = 0; i < 12; i++) t += rnd(); return t * 6.2; };
		for (auto &q : pat_) {
			double d;
			do {
				for (int e = 0; e < 2; e++) {
					double x, y;
					do { x = gauss(); y = gauss(); } while (x * x + y * y > 14.0 * 14.0);
					q[e * 2] = (float)x;
					q[e * 2 + 1] = (float)y;
				}
				d = std::hypot(q[0] - q[2], q[1] - q[3]);
			} while (d < 3);
		}
	}
	void Run(const uint8_t *img, int w, int h, int stride, double cx, double cy, int want, std::vector<Feature> &out)
	{
		out.clear();
		lv_[0].w = w;
		lv_[0].h = h;
		lv_[0].px.resize((size_t)w * h);
		for (int y = 0; y < h; y++) std::memcpy(&lv_[0].px[(size_t)y * w], img + (size_t)y * stride, (size_t)w);
		double area = 0;
		for (int l = 0; l < kLevels; l++) area += std::pow(kScale, -2.0 * l);
		for (int l = 0; l < kLevels; l++) {
			if (l) Shrink(lv_[l - 1], lv_[l]);
			const double sc = std::pow(kScale, l);
			OneLevel(lv_[l], l, sc, cx / sc, cy / sc, 300.0 / sc, (int)(want * std::pow(kScale, -2.0 * l) / area + 0.5), out);
		}
	}

private:
	static constexpr int kLevels = 6, kEdge = 18, kFast = 7, kCell = 32;
	static constexpr double kScale = 1.2;
	struct Level { int w = 0, h = 0; std::vector<uint8_t> px, blur; };
	Level lv_[kLevels];
	float pat_[256][4];
	std::vector<int> tmp_;
	std::vector<uint16_t> score_;
	struct Cand { int x, y, s; };
	std::vector<Cand> cand_;

	static void Shrink(const Level &a, Level &b)
	{
		b.w = (int)(a.w / kScale + 0.5);
		b.h = (int)(a.h / kScale + 0.5);
		b.px.resize((size_t)b.w * b.h);
		for (int y = 0; y < b.h; y++) {
			const double sy = std::max(0.0, (y + 0.5) * kScale - 0.5);
			const int y0 = std::min((int)sy, a.h - 2), fy = (int)((sy - y0) * 256);
			for (int x = 0; x < b.w; x++) {
				const double sx = std::max(0.0, (x + 0.5) * kScale - 0.5);
				const int x0 = std::min((int)sx, a.w - 2), fx = (int)((sx - x0) * 256);
				const uint8_t *p = &a.px[(size_t)y0 * a.w + x0], *q = p + a.w;
				b.px[(size_t)y * b.w + x] =
				    (uint8_t)(((p[0] * (256 - fx) + p[1] * fx) * (256 - fy) + (q[0] * (256 - fx) + q[1] * fx) * fy + 32768) >> 16);
			}
		}
	}
	void Blur(Level &l)
	{
		static const int g[7] = {18, 33, 49, 56, 49, 33, 18}; // sigma 2, sum 256
		tmp_.assign((size_t)l.w * l.h, 0);
		l.blur = l.px;
		for (int y = 0; y < l.h; y++)
			for (int x = 3; x < l.w - 3; x++) {
				const uint8_t *p = &l.px[(size_t)y * l.w + x - 3];
				tmp_[(size_t)y * l.w + x] = p[0] * g[0] + p[1] * g[1] + p[2] * g[2] + p[3] * g[3] + p[4] * g[4] + p[5] * g[5] + p[6] * g[6];
			}
		for (int y = 3; y < l.h - 3; y++)
			for (int x = 3; x < l.w - 3; x++) {
				int t = 32768;
				const int *p = &tmp_[(size_t)(y - 3) * l.w + x];
				for (int i = 0; i < 7; i++, p += l.w) t += *p * g[i];
				l.blur[(size_t)y * l.w + x] = (uint8_t)(t >> 16);
			}
	}
	void OneLevel(Level &l, int level, double sc, double cx, double cy, double rad, int want, std::vector<Feature> &out)
	{
		const int w = l.w, h = l.h;
		const int ring[16] = {-3 * w, -3 * w + 1, -2 * w + 2, -w + 3, 3, w + 3, 2 * w + 2, 3 * w + 1,
		                      3 * w, 3 * w - 1, 2 * w - 2, w - 3, -3, -w - 3, -2 * w - 2, -3 * w - 1};
		score_.assign((size_t)w * h, 0);
		for (int y = kEdge; y < h - kEdge; y++) {
			const double dy = y - cy;
			if (dy * dy >= rad * rad) continue;
			const double half = std::sqrt(rad * rad - dy * dy);
			const int xa = std::max(kEdge, (int)(cx - half)), xb = std::min(w - kEdge, (int)(cx + half));
			for (int x = xa; x < xb; x++) {
				const uint8_t *p = &l.px[(size_t)y * w + x];
				const int c = *p, hi = c + kFast, lo = c - kFast;
				// nine in a row always cover two neighbouring compass points
				const int a = p[ring[0]], b = p[ring[4]], d = p[ring[8]], e = p[ring[12]];
				const int nb = (a > hi) + (b > hi) + (d > hi) + (e > hi), nd = (a < lo) + (b < lo) + (d < lo) + (e < lo);
				if (nb < 2 && nd < 2) continue;
				uint32_t mb = 0, md = 0;
				for (int i = 0; i < 16; i++) {
					const int v = p[ring[i]];
					mb |= (uint32_t)(v > hi) << i;
					md |= (uint32_t)(v < lo) << i;
				}
				const bool br = Nine(mb), dk = Nine(md);
				if (!br && !dk) continue;
				int s = 0;
				for (int i = 0; i < 16; i++) {
					const int v = p[ring[i]];
					if (br ? v > hi : v < lo) s += std::abs(v - c) - kFast;
				}
				score_[(size_t)y * w + x] = (uint16_t)(s + 1);
			}
		}
		cand_.clear();
		for (int y = kEdge; y < h - kEdge; y++)
			for (int x = kEdge; x < w - kEdge; x++) {
				const uint16_t *s = &score_[(size_t)y * w + x];
				if (!*s) continue;
				if (*s > s[-1] && *s >= s[1] && *s > s[-w] && *s > s[-w - 1] && *s > s[-w + 1] && *s >= s[w] && *s >= s[w - 1] && *s >= s[w + 1])
					cand_.push_back({x, y, *s});
			}
		std::sort(cand_.begin(), cand_.end(), [](const Cand &a, const Cand &b) { return a.s > b.s; });
		// spread over the picture: a bright screen or lamp must not take all the points
		const int gw = w / kCell + 1, gh = h / kCell + 1;
		const int cap = std::max(1, (int)std::ceil(want * 4.0 / (gw * gh)));
		std::vector<int> cell((size_t)gw * gh, 0);
		Blur(l);
		int n = 0;
		for (const Cand &c : cand_) {
			if (n >= want) break;
			int &k = cell[(size_t)(c.y / kCell) * gw + c.x / kCell];
			if (k >= cap) continue;
			k++;
			n++;
			Feature f;
			f.u = (float)((c.x + 0.5) * sc - 0.5);
			f.v = (float)((c.y + 0.5) * sc - 0.5);
			f.score = (float)c.s;
			f.level = level;
			// direction: from the corner to the brightness centre of its surroundings
			int64_t mx = 0, my = 0;
			for (int dy = -15; dy <= 15; dy++) {
				const int hx = (int)std::sqrt(225.0 - dy * dy);
				const uint8_t *p = &l.px[(size_t)(c.y + dy) * w + c.x];
				for (int dx = -hx; dx <= hx; dx++) {
					mx += dx * p[dx];
					my += dy * p[dx];
				}
			}
			const double a = std::atan2((double)my, (double)mx);
			const float ca = (float)std::cos(a), sa = (float)std::sin(a);
			const uint8_t *p = &l.blur[(size_t)c.y * w + c.x];
			for (int i = 0; i < 256; i++) {
				const float *q = pat_[i];
				const int x0 = Round(q[0] * ca - q[1] * sa), y0 = Round(q[0] * sa + q[1] * ca);
				const int x1 = Round(q[2] * ca - q[3] * sa), y1 = Round(q[2] * sa + q[3] * ca);
				if (p[y0 * w + x0] < p[y1 * w + x1]) f.d.w[i >> 6] |= 1ull << (i & 63);
			}
			out.push_back(f);
		}
	}
	static int Round(float v) { return (int)std::floor(v + 0.5f); }
	static bool Nine(uint32_t m)
	{
		m |= m << 16;
		uint32_t r = m & (m >> 1);
		r &= r >> 2;
		r &= r >> 4; // eight in a row
		return (r & (m >> 8) & 0xffff) != 0;
	}
};

// What one pair of front pictures contains.
struct Frame {
	struct P {
		V3 ray;           // front-left camera
		float u, v;       // its pixel
		float u1, v1;     // pixel in the front-right camera (stereo points only)
		V3 X;             // position, front-left camera frame (stereo points only)
		bool stereo = false;
		Desc d;
	};
	std::vector<P> pts;
	int stereo = 0;
};

struct Fix {
	bool ok = false;
	M3 R;              // room <- headset IMU
	V3 p;              // headset IMU position in the room (m)
	int inliers = 0, matches = 0, view = -1;
	double tilt = 0;   // difference between this and the headset's own "down" (rad)
	double rms = 0;    // px
};

class RoomMap {
public:
	static constexpr int kMinInliers = 25;   // different places never got past 12 in tests
	static constexpr double kMaxTilt = 0.07; // the headset knows "down": 4 deg
	static constexpr int kMinPoints = 80;    // stereo points a view needs to be worth keeping
	static constexpr size_t kMaxViews = 150, kMaxViewPoints = 700;
	struct View {
		M3 R;            // room <- IMU
		V3 p;
		int frame_id = 0; // views with the same id share one coordinate frame
		uint32_t hits = 0, stamp = 0;
		std::vector<V3> X; // front-left camera frame
		std::vector<Desc> d;
	};
	std::vector<View> views;

	bool LoadCameras(const std::string &json_path)
	{
		std::ifstream f(json_path);
		if (!f) return false;
		std::stringstream ss;
		ss << f.rdbuf();
		const std::string s = ss.str();
		size_t a = s.find("\"T_imu_cam\""), b = s.find("\"intrinsics\"");
		if (a == std::string::npos || b == std::string::npos) return false;
		for (int c = 0; c < 2; c++) {
			double v[7], q[8];
			static const char *n1[7] = {"px", "py", "pz", "qx", "qy", "qz", "qw"};
			static const char *n2[8] = {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"};
			for (int i = 0; i < 7; i++) if (!Num(s, n1[i], a, v[i])) return false;
			for (int i = 0; i < 8; i++) if (!Num(s, n2[i], b, q[i])) return false;
			cam_[c].p = {v[0], v[1], v[2]};
			cam_[c].R = FromQuat(v[6], v[3], v[4], v[5]);
			cam_[c].fx = q[0]; cam_[c].fy = q[1]; cam_[c].cx = q[2]; cam_[c].cy = q[3];
			for (int i = 0; i < 4; i++) cam_[c].k[i] = q[4 + i];
		}
		R01_ = Tr(cam_[0].R) * cam_[1].R;
		t01_ = Tr(cam_[0].R) * (cam_[1].p - cam_[0].p);
		return cam_[0].fx > 0 && cam_[1].fx > 0 && Len(t01_) > 0.01;
	}

	// 640x480 pictures of the front-left and front-right cameras
	void Extract(const uint8_t *left, const uint8_t *right, Frame &out)
	{
		ex_.Run(left, 640, 480, 640, cam_[0].cx, cam_[0].cy, 1200, f0_);
		ex_.Run(right, 640, 480, 640, cam_[1].cx, cam_[1].cy, 1200, f1_);
		out.pts.clear();
		out.stereo = 0;
		const size_t n0 = f0_.size(), n1 = f1_.size();
		std::vector<V3> b1(n1);
		for (size_t j = 0; j < n1; j++) b1[j] = R01_ * cam_[1].Ray(f1_[j].u, f1_[j].v);
		std::vector<int> best(n0, -1), back(n1, -1), bd(n0, 65), bkd(n1, 65);
		const V3 base = t01_ * (1 / Len(t01_));
		for (size_t i = 0; i < n0; i++) {
			Frame::P p{};
			p.u = f0_[i].u;
			p.v = f0_[i].v;
			p.ray = cam_[0].Ray(p.u, p.v);
			p.d = f0_[i].d;
			out.pts.push_back(p);
			V3 n = Cross(p.ray, base);
			const double nl = Len(n);
			if (nl < 0.05) continue;
			n = n * (1 / nl);
			for (size_t j = 0; j < n1; j++) {
				// the same point lies on one plane through both cameras
				if (std::fabs(Dot(n, b1[j])) > 0.012 || std::abs(f0_[i].level - f1_[j].level) > 1) continue;
				const int d = Distance(p.d, f1_[j].d);
				if (d < bd[i]) { bd[i] = d; best[i] = (int)j; }
				if (d < bkd[j]) { bkd[j] = d; back[j] = (int)i; }
			}
		}
		for (size_t i = 0; i < n0; i++) {
			const int j = best[i];
			if (j < 0 || back[(size_t)j] != (int)i) continue;
			Frame::P &p = out.pts[i];
			const V3 a = p.ray, b = b1[(size_t)j];
			const double ab = Dot(a, b), ta = Dot(a, t01_), tb = Dot(b, t01_), den = 1 - ab * ab;
			if (den < 1e-5) continue;
			const double s = (ta - ab * tb) / den, u = (ab * ta - tb) / den;
			if (s < 0.25 || s > 12 || u <= 0) continue;
			const V3 X = (a * s + b * u + t01_) * 0.5;
			double x0, y0, x1, y1;
			cam_[0].Project(X, &x0, &y0);
			cam_[1].Project(Tr(R01_) * (X - t01_), &x1, &y1);
			p.u1 = f1_[(size_t)j].u;
			p.v1 = f1_[(size_t)j].v;
			if (std::hypot(x0 - p.u, y0 - p.v) + std::hypot(x1 - p.u1, y1 - p.v1) > 2.5) continue;
			p.X = X;
			p.stereo = true;
			out.stereo++;
		}
	}

	// Rq: the headset's own orientation (its "down" is trusted, its heading is not).
	// around: only views within 1.5 m / 75 deg of (Rq, around), best 12 - for checks while playing.
	Fix Locate(const Frame &q, const M3 &Rq, const V3 *around = nullptr)
	{
		std::vector<std::pair<double, int>> order;
		for (size_t i = 0; i < views.size(); i++) {
			const View &v = views[i];
			double k = -(double)v.stamp;
			if (around) {
				const double dist = Len(v.p - *around), yaw = std::fabs(YawBetween(v.R, Rq));
				if (dist > 1.5 || yaw > 1.3) continue;
				k = dist + yaw;
			}
			order.push_back({k, (int)i});
		}
		std::sort(order.begin(), order.end());
		if (around && order.size() > 12) order.resize(12);
		Fix best;
		std::vector<Fix> good;
		for (const auto &o : order) {
			const Fix f = Against(q, Rq, o.second);
			if (Good(f)) good.push_back(f);
			if (f.inliers > best.inliers) best = f;
			if (!around && best.inliers >= 150) break; // no doubt left
		}
		best.ok = Good(best);
		if (best.ok) {
			View &v = views[(size_t)best.view];
			v.hits++;
			v.stamp = ++stamp_;
		}
		if (best.ok && around) {
			// Small camera calibration errors shift the answer the more, the further away the matched
			// view was taken. So use every view that agrees, the nearest ones most.
			const Fix top = best;
			double sw = 0, sy = 0;
			V3 sp;
			for (const Fix &f : good) {
				const View &v = views[(size_t)f.view];
				const double turn = YawBetween(f.R, top.R), d = Len(f.p - v.p), a = 0.6 * YawBetween(v.R, f.R);
				if (v.frame_id != views[(size_t)top.view].frame_id || std::fabs(turn) > 0.05 || Len(f.p - top.p) > 0.12) continue;
				const double w = std::min(f.inliers, 150) / (0.01 + d * d + a * a);
				sw += w;
				sy += w * turn;
				sp = sp + (f.p - top.p) * w;
			}
			if (sw > 0) {
				best.p = top.p + sp * (1 / sw);
				best.R = RotY(sy / sw) * top.R;
			}
		}
		return best;
	}

	// Is there a view of this place already (0.3 m, 20 deg)?
	bool Near(const M3 &R, V3 p, int frame_id) const
	{
		for (const View &v : views)
			if (v.frame_id == frame_id && Len(v.p - p) < 0.3 && std::fabs(YawBetween(v.R, R)) < 0.35) return true;
		return false;
	}
	static bool Good(const Fix &f) { return f.inliers >= kMinInliers && f.tilt < kMaxTilt && f.inliers * 10 >= f.matches * 3; }

	bool Add(const Frame &q, const M3 &R, V3 p, int frame_id)
	{
		if (q.stereo < kMinPoints) return false;
		if (views.size() >= kMaxViews) {
			// drop the least useful one (rarely matched, long ago), never the newest
			size_t w = 0;
			double ws = 1e300;
			for (size_t i = 0; i < views.size(); i++) {
				const double s = views[i].stamp + 20.0 * std::min(views[i].hits, 50u);
				if (s < ws) { ws = s; w = i; }
			}
			views.erase(views.begin() + (long)w);
		}
		View v;
		v.R = R;
		v.p = p;
		v.frame_id = frame_id;
		v.stamp = ++stamp_;
		for (const auto &k : q.pts)
			if (k.stereo && v.X.size() < kMaxViewPoints) {
				v.X.push_back(k.X);
				v.d.push_back(k.d);
			}
		views.push_back(std::move(v));
		return true;
	}
	// Move every view of one coordinate frame into another (heading + shift).
	void Merge(int from, int to, double yaw, V3 shift)
	{
		const M3 Y = RotY(yaw);
		for (View &v : views)
			if (v.frame_id == from) {
				v.R = Y * v.R;
				v.p = Y * v.p + shift;
				v.frame_id = to;
			}
	}

	bool Save(const std::string &path) const
	{
		const std::string tmp = path + ".tmp";
		FILE *f = std::fopen(tmp.c_str(), "wb");
		if (!f) return false;
		bool ok = true;
		auto put = [&](const void *p, size_t n) { ok = ok && (n == 0 || std::fwrite(p, 1, n, f) == n); };
		const uint32_t head[4] = {kMagic, kVersion, (uint32_t)views.size(), stamp_};
		put(head, sizeof(head));
		for (const View &v : views) {
			const uint32_t vh[4] = {(uint32_t)v.X.size(), (uint32_t)v.frame_id, v.hits, v.stamp};
			put(vh, sizeof(vh));
			put(v.R.m, sizeof(v.R.m));
			const double p[3] = {v.p.x, v.p.y, v.p.z};
			put(p, sizeof(p));
			for (const V3 &x : v.X) {
				const float q[3] = {(float)x.x, (float)x.y, (float)x.z};
				put(q, sizeof(q));
			}
			put(v.d.data(), v.d.size() * sizeof(Desc));
		}
		ok = std::fclose(f) == 0 && ok;
		if (!ok) { std::remove(tmp.c_str()); return false; }
		std::remove(path.c_str());
		return std::rename(tmp.c_str(), path.c_str()) == 0;
	}
	bool Load(const std::string &path)
	{
		views.clear();
		FILE *f = std::fopen(path.c_str(), "rb");
		if (!f) f = std::fopen((path + ".tmp").c_str(), "rb"); // stopped between the two steps of a save
		if (!f) return false;
		bool ok = true;
		auto get = [&](void *p, size_t n) { ok = ok && std::fread(p, 1, n, f) == n; return ok; };
		uint32_t head[4];
		std::vector<View> in;
		if (get(head, sizeof(head)) && head[0] == kMagic && head[1] == kVersion && head[2] <= kMaxViews) {
			for (uint32_t i = 0; i < head[2] && ok; i++) {
				View v;
				uint32_t vh[4];
				double p[3];
				if (!get(vh, sizeof(vh)) || vh[0] > kMaxViewPoints || !get(v.R.m, sizeof(v.R.m)) || !get(p, sizeof(p))) { ok = false; break; }
				v.frame_id = (int)vh[1];
				v.hits = vh[2];
				v.stamp = vh[3];
				v.p = {p[0], p[1], p[2]};
				for (double m : v.R.m) ok = ok && std::fabs(m) < 1.01;
				ok = ok && Len(v.p) < 1000;
				v.X.resize(vh[0]);
				v.d.resize(vh[0]);
				for (V3 &x : v.X) {
					float q[3];
					if (!get(q, sizeof(q))) break;
					x = {q[0], q[1], q[2]};
				}
				if (!v.d.empty()) get(v.d.data(), v.d.size() * sizeof(Desc));
				if (ok) in.push_back(std::move(v));
			}
		} else {
			ok = false;
		}
		std::fclose(f);
		if (!ok) return false; // damaged: start over rather than trust half of it
		views = std::move(in);
		stamp_ = head[3];
		return true;
	}

private:
	static constexpr uint32_t kMagic = 0x504d4f52, kVersion = 1; // "ROMP"
	Cam cam_[2];
	M3 R01_;
	V3 t01_;
	Extractor ex_;
	std::vector<Feature> f0_, f1_;
	uint32_t stamp_ = 0, rng_ = 88172645u;

	static bool Num(const std::string &s, const char *key, size_t &pos, double &out)
	{
		size_t p = s.find(std::string("\"") + key + "\"", pos);
		if (p == std::string::npos || (p = s.find(':', p)) == std::string::npos) return false;
		char *e;
		out = std::strtod(s.c_str() + p + 1, &e);
		pos = (size_t)(e - s.c_str());
		return true;
	}
	uint32_t Rand() { rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5; return rng_; }

	Fix Against(const Frame &q, const M3 &Rq, int vi)
	{
		const View &v = views[(size_t)vi];
		Fix out;
		out.view = vi;
		const size_t nq = q.pts.size(), nv = v.d.size();
		if (nq < 8 || nv < 8) return out;
		std::vector<int> back(nv, -1), backd(nv, 256), fwd(nq, -1), d1(nq, 256), d2(nq, 256);
		for (size_t i = 0; i < nq; i++)
			for (size_t j = 0; j < nv; j++) {
				const int d = Distance(q.pts[i].d, v.d[j]);
				if (d < d1[i]) { d2[i] = d1[i]; d1[i] = d; fwd[i] = (int)j; }
				else if (d < d2[i]) d2[i] = d;
				if (d < backd[j]) { backd[j] = d; back[j] = (int)i; }
			}
		// matches; room points relative to the view's position so the numbers stay small
		struct Mt { V3 X, w; int qi; };
		std::vector<Mt> mt;
		const M3 Rqc = Rq * cam_[0].R;
		for (size_t i = 0; i < nq; i++)
			if (fwd[i] >= 0 && d1[i] < 70 && d1[i] * 100 < d2[i] * 85 && back[(size_t)fwd[i]] == (int)i)
				mt.push_back({v.R * (cam_[0].R * v.X[(size_t)fwd[i]] + cam_[0].p), Rqc * q.pts[i].ray, (int)i});
		out.matches = (int)mt.size();
		if (mt.size() < 8) return out;
		// Two points fix heading and position, because "down" is known. Try many pairs.
		int bn = 0;
		double byaw = 0;
		V3 bt;
		const uint32_t n = (uint32_t)mt.size();
		for (int it = 0; it < 500; it++) {
			const Mt &a = mt[Rand() % n], &b = mt[Rand() % n];
			if (&a == &b) continue;
			double yaw[2];
			V3 t[2];
			const int ns = TwoPoint(a.w, b.w, a.X, b.X, yaw, t);
			for (int s = 0; s < ns; s++) {
				const double c = std::cos(yaw[s]), sn = std::sin(yaw[s]);
				int k = 0;
				for (const Mt &m : mt) {
					const V3 r{c * m.w.x + sn * m.w.z, m.w.y, -sn * m.w.x + c * m.w.z}, e = m.X - t[s];
					const double d = Dot(r, e);
					// within ~3 deg: allows for a small error in "down"
					k += d > 0 && d * d > 0.9973 * Dot(e, e);
				}
				if (k > bn) { bn = k; byaw = yaw[s]; bt = t[s]; }
			}
		}
		if (bn < 6) return out;
		// Exact fit of the full pose (camera <- room), narrowing down to points within 4 px.
		M3 Rc = Tr(RotY(byaw) * Rqc);
		V3 tc = Rc * (bt * -1);
		const double lim[6] = {14, 10, 7, 5, 4, 4};
		int k = 0;
		double rms = 0;
		for (int it = 0; it < 6; it++) {
			for (int g = 0; g < 3; g++) {
				double A[6][7] = {};
				k = 0;
				rms = 0;
				for (const Mt &m : mt) {
					const Frame::P &p = q.pts[(size_t)m.qi];
					const V3 Xc = Rc * m.X + tc;
					double u, w;
					cam_[0].Project(Xc, &u, &w);
					const double e = std::hypot(u - p.u, w - p.v);
					if (e > lim[it] || Dot(Xc, p.ray) < 0) continue;
					k++;
					rms += e * e;
					Accumulate(cam_[0], Xc, M3{}, V3{}, p.u, p.v, A);
					// the second camera pins down the distance
					if (p.stereo) Accumulate(cam_[1], Xc, Tr(R01_), Tr(R01_) * (t01_ * -1), p.u1, p.v1, A);
				}
				if (k < 6) return out;
				double dx[6];
				if (!Solve(A, dx)) return out;
				const M3 dR = Exp({dx[0], dx[1], dx[2]});
				Rc = dR * Rc;
				tc = dR * tc + V3{dx[3], dx[4], dx[5]};
			}
		}
		// back to the headset IMU, in room coordinates
		out.R = Tr(Rc) * Tr(cam_[0].R);
		const V3 cam_room = Tr(Rc) * (tc * -1);
		out.p = cam_room - out.R * cam_[0].p + v.p;
		out.inliers = k;
		out.rms = std::sqrt(rms / k);
		YawBetween(out.R, Rq, &out.tilt);
		return out;
	}
	// l1*Ry*b1 + t = X1, l2*Ry*b2 + t = X2 (y is up)
	static int TwoPoint(V3 b1, V3 b2, V3 X1, V3 X2, double yaw[2], V3 t[2])
	{
		const V3 D = X1 - X2;
		if (Dot(D, D) < 0.01) return 0;
		if (std::fabs(b2.y) < std::fabs(b1.y)) {
			const int n = TwoPointOrdered(b2, b1, X2, X1, yaw, t);
			return n;
		}
		return TwoPointOrdered(b1, b2, X1, X2, yaw, t);
	}
	static int TwoPointOrdered(V3 b1, V3 b2, V3 X1, V3 X2, double yaw[2], V3 t[2])
	{
		if (std::fabs(b2.y) < 1e-3) return 0;
		const V3 D = X1 - X2;
		// l2 = (l1*b1y - Dy) / b2y  ->  horizontal part l1*(b1 - b2*b1y/b2y) + b2*Dy/b2y
		const double r = b1.y / b2.y, s = D.y / b2.y;
		const double ax = b1.x - b2.x * r, az = b1.z - b2.z * r, cx = b2.x * s, cz = b2.z * s;
		const double A = ax * ax + az * az, B = 2 * (ax * cx + az * cz), C = cx * cx + cz * cz - D.x * D.x - D.z * D.z;
		const double q = B * B - 4 * A * C;
		if (A < 1e-9 || q < 0) return 0;
		int n = 0;
		for (int i = 0; i < 2; i++) {
			const double l1 = (-B + (i ? 1 : -1) * std::sqrt(q)) / (2 * A), l2 = l1 * r - s;
			if (l1 < 0.1 || l2 < 0.1 || l1 > 20 || l2 > 20) continue;
			const double hx = l1 * ax + cx, hz = l1 * az + cz;
			const double y = std::atan2(hz * D.x - hx * D.z, hx * D.x + hz * D.z);
			yaw[n] = y;
			t[n] = X1 - RotY(y) * (b1 * l1);
			n++;
		}
		return n;
	}
	static void Accumulate(const Cam &c, V3 Xc, const M3 &R, V3 t, double mu, double mv, double A[6][7])
	{
		const V3 Y = R * Xc + t;
		double u, v;
		c.Project(Y, &u, &v);
		const double ru = mu - u, rv = mv - v, e = std::hypot(ru, rv);
		if (e > 20) return;
		const double w = e > 1 ? 1 / e : 1, h = 1e-5;
		double J[2][6];
		const V3 ax[3] = {{R.m[0], R.m[3], R.m[6]}, {R.m[1], R.m[4], R.m[7]}, {R.m[2], R.m[5], R.m[8]}};
		double g[2][3];
		for (int i = 0; i < 3; i++) {
			double a, b;
			c.Project(Y + ax[i] * h, &a, &b);
			g[0][i] = (a - u) / h;
			g[1][i] = (b - v) / h;
		}
		for (int k = 0; k < 2; k++) {
			// Xc moves by w x Xc + dt
			J[k][0] = g[k][2] * Xc.y - g[k][1] * Xc.z;
			J[k][1] = g[k][0] * Xc.z - g[k][2] * Xc.x;
			J[k][2] = g[k][1] * Xc.x - g[k][0] * Xc.y;
			J[k][3] = g[k][0];
			J[k][4] = g[k][1];
			J[k][5] = g[k][2];
		}
		for (int i = 0; i < 6; i++) {
			for (int j = 0; j < 6; j++) A[i][j] += w * (J[0][i] * J[0][j] + J[1][i] * J[1][j]);
			A[i][6] += w * (J[0][i] * ru + J[1][i] * rv);
		}
	}
	static bool Solve(double A[6][7], double x[6])
	{
		for (int i = 0; i < 6; i++) A[i][i] += 1e-6;
		for (int i = 0; i < 6; i++) {
			int p = i;
			for (int r = i + 1; r < 6; r++) if (std::fabs(A[r][i]) > std::fabs(A[p][i])) p = r;
			if (std::fabs(A[p][i]) < 1e-9) return false;
			if (p != i) for (int c = 0; c < 7; c++) std::swap(A[p][c], A[i][c]);
			for (int r = 0; r < 6; r++) {
				if (r == i) continue;
				const double f = A[r][i] / A[i][i];
				for (int c = i; c < 7; c++) A[r][c] -= f * A[i][c];
			}
		}
		for (int i = 0; i < 6; i++) {
			x[i] = A[i][6] / A[i][i];
			if (!std::isfinite(x[i])) return false;
		}
		return true;
	}
};

} // namespace roommap
