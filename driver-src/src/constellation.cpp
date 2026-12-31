#include "constellation.h"
#include "vk_blob.h"
#include "cam_timing.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace {
constexpr double kPi = 3.14159265358979323846;

Mat3d Mul(const Mat3d &a, const Mat3d &b)
{
	Mat3d r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
	return r;
}
Mat3d T(const Mat3d &a)
{
	Mat3d r;
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++) r.m[i * 3 + j] = a.m[j * 3 + i];
	return r;
}
Vec3 Mv(const Mat3d &a, const Vec3 &v)
{
	return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
	        a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}
Vec3 Add(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 Sub(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 Scale(const Vec3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double Dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double Norm(const Vec3 &a) { return std::sqrt(Dot(a, a)); }
Mat3d QuatMat(double w, double x, double y, double z)
{
	Mat3d r;
	double *m = r.m;
	m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y - w * z); m[2] = 2 * (x * z + w * y);
	m[3] = 2 * (x * y + w * z); m[4] = 1 - 2 * (x * x + z * z); m[5] = 2 * (y * z - w * x);
	m[6] = 2 * (x * z - w * y); m[7] = 2 * (y * z + w * x); m[8] = 1 - 2 * (x * x + y * y);
	return r;
}
Mat3d RotY(double a)
{
	Mat3d r;
	double c = std::cos(a), s = std::sin(a);
	r.m[0] = c; r.m[2] = s; r.m[6] = -s; r.m[8] = c;
	return r;
}
// rotation vector -> matrix (Rodrigues)
Mat3d Exp(const Vec3 &w)
{
	double th = Norm(w);
	Mat3d r;
	if (th < 1e-12) return r;
	Vec3 k = Scale(w, 1 / th);
	double c = std::cos(th), s = std::sin(th), v = 1 - c;
	double *m = r.m;
	m[0] = c + k.x * k.x * v; m[1] = k.x * k.y * v - k.z * s; m[2] = k.x * k.z * v + k.y * s;
	m[3] = k.y * k.x * v + k.z * s; m[4] = c + k.y * k.y * v; m[5] = k.y * k.z * v - k.x * s;
	m[6] = k.z * k.x * v - k.y * s; m[7] = k.z * k.y * v + k.x * s; m[8] = c + k.z * k.z * v;
	return r;
}
// next number after `key` (searching from pos); advances pos
bool NumAfter(const std::string &s, const char *key, size_t &pos, double &out)
{
	size_t p = s.find(std::string("\"") + key + "\"", pos);
	if (p == std::string::npos) return false;
	p = s.find(':', p);
	if (p == std::string::npos) return false;
	char *e;
	out = std::strtod(s.c_str() + p + 1, &e);
	pos = (size_t)(e - s.c_str());
	return true;
}
bool Solve6(double A[36], double b[6], double x[6])
{
	double M[6][7];
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) M[i][j] = A[i * 6 + j];
		M[i][6] = b[i];
	}
	for (int c = 0; c < 6; c++) {
		int piv = c;
		for (int r = c + 1; r < 6; r++)
			if (std::fabs(M[r][c]) > std::fabs(M[piv][c])) piv = r;
		if (std::fabs(M[piv][c]) < 1e-15) return false;
		for (int j = 0; j < 7; j++) std::swap(M[c][j], M[piv][j]);
		for (int r = 0; r < 6; r++) {
			if (r == c) continue;
			double f = M[r][c] / M[c][c];
			for (int j = c; j < 7; j++) M[r][j] -= f * M[c][j];
		}
	}
	for (int i = 0; i < 6; i++) x[i] = M[i][6] / M[i][i];
	return true;
}
} // namespace

void ConstellationTracker::Log(const char *fmt, ...)
{
	char buf[1024];
	va_list a;
	va_start(a, fmt);
	vsnprintf(buf, sizeof(buf), fmt, a);
	va_end(a);
	if (log_) log_(std::string("[deoculus leds] ") + buf);
}

bool ConstellationTracker::LoadCameras(const std::string &path)
{
	std::ifstream f(path);
	if (!f) { Log("missing %s", path.c_str()); return false; }
	std::stringstream ss;
	ss << f.rdbuf();
	std::string s = ss.str();
	static const int kIds[5] = {3, 2, 1, 4, 0}; // calibration order -> firmware camera id
	cams_.clear();
	size_t pt = s.find("\"T_imu_cam\""), pi = s.find("\"intrinsics\"");
	for (int i = 0; i < 5; i++) {
		Cam c;
		c.fw_id = kIds[i];
		double px, py, pz, qx, qy, qz, qw;
		if (!NumAfter(s, "px", pt, px) || !NumAfter(s, "py", pt, py) || !NumAfter(s, "pz", pt, pz) ||
		    !NumAfter(s, "qx", pt, qx) || !NumAfter(s, "qy", pt, qy) || !NumAfter(s, "qz", pt, qz) ||
		    !NumAfter(s, "qw", pt, qw))
			break;
		if (!NumAfter(s, "fx", pi, c.fx) || !NumAfter(s, "fy", pi, c.fy) || !NumAfter(s, "cx", pi, c.cx) ||
		    !NumAfter(s, "cy", pi, c.cy) || !NumAfter(s, "k1", pi, c.k[0]) || !NumAfter(s, "k2", pi, c.k[1]) ||
		    !NumAfter(s, "k3", pi, c.k[2]) || !NumAfter(s, "k4", pi, c.k[3]))
			break;
		c.R_ic = QuatMat(qw, qx, qy, qz);
		c.t_ic = {px, py, pz};
		cams_.push_back(c);
	}
	Log("%zu cameras loaded from %s", cams_.size(), path.c_str());
	return cams_.size() == 5;
}

bool ConstellationTracker::SetLedModel(int side, const std::string &j)
{
	size_t base = j.find("\"ModelPoints\"");
	if (base == std::string::npos) return false;
	Model m;
	for (int i = 0; i < 16; i++) {
		std::string key = "\"Point" + std::to_string(i) + "\"";
		size_t p = j.find(key, base);
		if (p == std::string::npos) break;
		p = j.find('[', p);
		double v[6];
		const char *c = j.c_str() + p + 1;
		bool ok = true;
		for (int k = 0; k < 6 && ok; k++) {
			while (*c == ' ' || *c == ',' || *c == '\n' || *c == '\r' || *c == '\t') c++;
			char *e;
			v[k] = std::strtod(c, &e);
			ok = e != c;
			c = e;
		}
		if (!ok) break;
		m.p[i] = {v[0], v[1], v[2]};
		m.nrm[i] = {v[3], v[4], v[5]};
		m.n = i + 1;
	}
	if (m.n < 4) return false;
	std::lock_guard<std::mutex> l(mutex_);
	models_[side] = m;
	Log("%s controller LED model: %d LEDs", side == 0 ? "left" : "right", m.n);
	return true;
}

ConstellationPose ConstellationTracker::Get(int side)
{
	std::lock_guard<std::mutex> l(mutex_);
	return last_[side];
}

bool ConstellationTracker::LoadCorrections(const std::string &path)
{
	FILE *f = std::fopen(path.c_str(), "r");
	if (!f) return false;
	double v[5][2];
	bool ok = true;
	for (int c = 0; c < 5 && ok; c++)
		ok = std::fscanf(f, "%lf %lf", &v[c][0], &v[c][1]) == 2 && std::fabs(v[c][0]) <= 0.01 && std::fabs(v[c][1]) <= 0.01;
	std::fclose(f);
	if (ok)
		for (int c = 0; c < 5; c++) { cam_corr_[c][0] = v[c][0]; cam_corr_[c][1] = v[c][1]; }
	return ok;
}

void ConstellationTracker::SaveCorrections(const std::string &path) const
{
	const std::string tmp = path + ".tmp"; // whole file or nothing
	FILE *f = std::fopen(tmp.c_str(), "w");
	if (!f) return;
	for (int c = 0; c < 5; c++) std::fprintf(f, "%.7f %.7f\n", cam_corr_[c][0], cam_corr_[c][1]);
	if (std::fclose(f)) return;
	std::remove(path.c_str());
	std::rename(tmp.c_str(), path.c_str());
}

double ConstellationTracker::DotTrust(const Blob &b, int leds_in_cam)
{
	// distance to the nearest image edge, as a share of the image's size: 1 across the middle 70%
	const double ex = std::min(b.u, 639.0 - b.u) / 640.0, ey = std::min(b.v, 479.0 - b.v) / 480.0;
	double e = std::max(0.0, std::min(1.0, std::min(ex, ey) / 0.15));
	e = e * e * (3 - 2 * e); // smooth
	return (0.15 + 0.85 * e) * std::min(1.0, 0.2 + 0.2 * leds_in_cam);
}

ConstellationTracker::Blob ConstellationTracker::MakeBlob(double u, double v, int ci, int size) const
{
	const Cam &c = cams_[ci];
	Blob b;
	b.u = u;
	b.v = v;
	b.cam = ci;
	b.size = size;
	// Kannala-Brandt (KB4) undistortion -> unit ray
	double mx = (b.u - c.cx) / c.fx, my = (b.v - c.cy) / c.fy, rd = std::sqrt(mx * mx + my * my);
	double th = rd;
	for (int it = 0; it < 12; it++) {
		double t2 = th * th;
		double f = th * (1 + t2 * (c.k[0] + t2 * (c.k[1] + t2 * (c.k[2] + t2 * c.k[3])))) - rd;
		double df = 1 + t2 * (3 * c.k[0] + t2 * (5 * c.k[1] + t2 * (7 * c.k[2] + t2 * 9 * c.k[3])));
		th -= f / df;
	}
	double s = rd > 1e-9 ? std::sin(th) / rd : 1.0;
	b.ray = {mx * s, my * s, std::cos(th)};
	b.ray = Mv(Exp({-cam_corr_[ci][1], cam_corr_[ci][0], 0}), b.ray); // learned pointing correction
	return b;
}

void ConstellationTracker::FindBlobs(const uint8_t *img, int width, int height, int stride, const uint16_t exposure[5])
{
	CamSpan blob_total(kBlobTotal);
	blobs_.clear();
	big_.clear();
	if (cams_.size() == 5 && width >= 5 * 640 && height >= 520) {
		std::vector<uint32_t> packed(5 * 640 * 480);
		bool crops_ok = true;
		const int64_t t_crop = CamNowUs();
		for (int ci = 0; ci < 5; ci++) {
			int x0 = cams_[ci].fw_id * 640;
			if (x0 + 640 > width) { crops_ok = false; break; }
			for (int y = 0; y < 480; y++) {
				const uint8_t *row = img + (size_t)(40 + y) * stride + x0;
				uint32_t *dst = packed.data() + ((size_t)ci * 480 + y) * 640;
				for (int x = 0; x < 640; x++) dst[x] = row[x];
			}
		}
		CamTimes().Add(kBlobCrop, CamNowUs() - t_crop);
		std::vector<VkBlobHit> hits;
		std::vector<VkCoreHit> cores;
		if (crops_ok && VkFindBlobs(packed.data(), 5, cent_grow, 100, (int)cent_sub, hits, cores)) {
			static bool logged = false;
			if (!logged) { Log("blob scan and core split on Vulkan compute queue 0"); logged = true; }
			const int64_t t_split = CamNowUs();
			for (const VkBlobHit &hit : hits) {
				if (hit.cam < 0 || hit.cam >= 5 || hit.sw <= 0) continue;
				if (hit.n > 60 && hit.peak >= 200) {
					int led_cores = 0;
					for (const VkCoreHit &cr : cores)
						if (cr.blob_label == hit.label && cr.n >= 2 && cr.n <= 400) led_cores++;
					if (led_cores >= 2 || (hit.n > 150 && led_cores >= 1)) {
						for (const VkCoreHit &cr : cores) {
							if (cr.blob_label != hit.label || cr.n < 2 || cr.sw <= 0) continue;
							Blob b = MakeBlob((double)cr.sx / cr.sw, (double)cr.sy / cr.sw, hit.cam, cr.n);
							if (cr.n > 400) big_.push_back(b);
							else blobs_.push_back(b);
						}
						continue;
					}
				}
				Blob b = MakeBlob((double)hit.sx / hit.sw, (double)hit.sy / hit.sw, hit.cam, hit.n);
				if (hit.n > 150) big_.push_back(b);
				else blobs_.push_back(b);
			}
			CamTimes().Add(kBlobSplit, CamNowUs() - t_split);
			return;
		}
	}
	CamSpan cpu_scan(kBlobCpu);
	std::vector<uint8_t> seen(640 * 480);
	std::vector<int> stack, pix;
	core_id.assign(640 * 480, -2);
	for (size_t ci = 0; ci < cams_.size(); ci++) {
		const Cam &c = cams_[ci];
		// controller-exposure frames: the image is always in rows 40-519 (RiftSCamera::kCtrlViewY);
		// the exposure-based formula used for head-tracking frames gave row 8 here (32 px off)
		(void)exposure;
		const int y0 = 40;
		int x0 = c.fw_id * 640;
		if (x0 + 640 > width || y0 + 480 > height) continue;
		std::fill(seen.begin(), seen.end(), 0);
		for (int y = 0; y < 480; y++) {
			const uint8_t *row = img + (size_t)(y0 + y) * stride + x0;
			for (int x = 0; x < 640; x++) {
				if (row[x] < 100 || seen[y * 640 + x]) continue;
				// flood fill this bright spot (keeping its pixels, to look inside big ones below)
				double sw = 0, sx = 0, sy = 0;
				int n = 0, peak = 0;
				stack.clear();
				pix.clear();
				stack.push_back(y * 640 + x);
				seen[y * 640 + x] = 1;
				while (!stack.empty()) {
					int idx = stack.back();
					stack.pop_back();
					pix.push_back(idx);
					int py = idx / 640, px = idx % 640;
					int vi = img[(size_t)(y0 + py) * stride + x0 + px];
					double v = vi;
					if (vi > peak) peak = vi;
					double w = v - cent_sub; // weight above the background, so pixels near the cut-off barely count
					if (w < 0) w = 0;
					sw += w; sx += w * px; sy += w * py;
					if (v >= 100) n++;
					const int nx[4] = {px - 1, px + 1, px, px}, ny[4] = {py, py, py - 1, py + 1};
					for (int k = 0; k < 4; k++) {
						if (nx[k] < 0 || nx[k] >= 640 || ny[k] < 0 || ny[k] >= 480) continue;
						int id2 = ny[k] * 640 + nx[k];
						if (seen[id2] || img[(size_t)(y0 + ny[k]) * stride + x0 + nx[k]] < cent_grow) continue;
						seen[id2] = 1;
						stack.push_back(id2);
					}
				}
				if (n < 3 || n > 6000 || sw <= 0) continue; // noise / whole windows
				// A controller close to a camera: the whole ring glows (light carried through the
				// plastic) and joins neighbouring LEDs into one big arc. Each LED is still a bright
				// core inside it: split big spots into their cores. (A lamp is one big core.)
				if (n > 60 && peak >= 200) {
					const int T = peak >= 250 ? 230 : peak * 9 / 10;
					struct Core { double sw = 0, sx = 0, sy = 0; int n = 0; };
					std::vector<Core> cores;
					for (int idx : pix) core_id[idx] = -1;
					for (int idx : pix) {
						if (core_id[idx] != -1 || img[(size_t)(y0 + idx / 640) * stride + x0 + idx % 640] < T) continue;
						Core cr;
						const int id = (int)cores.size();
						stack.clear();
						stack.push_back(idx);
						core_id[idx] = id;
						while (!stack.empty()) {
							int q = stack.back();
							stack.pop_back();
							int py = q / 640, px = q % 640;
							double w = img[(size_t)(y0 + py) * stride + x0 + px] - T + 1;
							cr.sw += w; cr.sx += w * px; cr.sy += w * py; cr.n++;
							const int nx[4] = {px - 1, px + 1, px, px}, ny[4] = {py, py, py - 1, py + 1};
							for (int k = 0; k < 4; k++) {
								if (nx[k] < 0 || nx[k] >= 640 || ny[k] < 0 || ny[k] >= 480) continue;
								int q2 = ny[k] * 640 + nx[k];
								if (!seen[q2] || core_id[q2] != -1) continue; // inside this spot only (seen), not yet assigned
								if (img[(size_t)(y0 + ny[k]) * stride + x0 + nx[k]] < T) continue;
								core_id[q2] = id;
								stack.push_back(q2);
							}
						}
						cores.push_back(cr);
					}
					for (int idx : pix) core_id[idx] = -2; // (done with this spot)
					int led_cores = 0;
					for (auto &cr : cores) led_cores += cr.n >= 2 && cr.n <= 400;
					if (led_cores >= 2 || (n > 150 && led_cores >= 1)) {
						for (auto &cr : cores) {
							if (cr.n < 2) continue;
							Blob b = MakeBlob(cr.sx / cr.sw, cr.sy / cr.sw, (int)ci, cr.n);
							if (cr.n > 400) big_.push_back(b); // a lamp
							else blobs_.push_back(b);
						}
						continue;
					}
				}
				Blob b = MakeBlob(sx / sw, sy / sw, (int)ci, n);
				if (n > 150) big_.push_back(b); // a lamp, not an LED: kept only for the light map
				else blobs_.push_back(b);
			}
		}
	}
}

// Project the model with pose (R_h, t_h) (controller -> IMU) into camera c; normalized coords.
static bool ProjectLed(const Mat3d &R_ic_T, const Vec3 &t_ic, const Mat3d &R_h, const Vec3 &t_h, const Vec3 &p,
                       const Vec3 &nrm, double &x, double &y, bool &facing)
{
	Vec3 Xi = Add(Mv(R_h, p), t_h);
	Vec3 Xc = Mv(R_ic_T, Sub(Xi, t_ic));
	if (Xc.z < 0.03) return false;
	x = Xc.x / Xc.z;
	y = Xc.y / Xc.z;
	Vec3 Nc = Mv(R_ic_T, Mv(R_h, nrm));
	facing = -Dot(Nc, Xc) / Norm(Xc) > 0.0; // LEDs stay visible at steep angles
	return true;
}

bool ConstellationTracker::Refine(int side, const ConstellationPose &guess, ConstellationPose &out,
                                  std::vector<char> &used, double tol0_px)
{
	const Model &m = models_[side];
	Mat3d R = guess.R_head;
	Vec3 t = guess.t_head;
	struct Match { int led, blob; };
	std::vector<Match> matches;
	// associate: each facing LED projected into each camera -> nearest unused blob in that camera
	auto associate = [&](double tol_px) {
		matches.clear();
		std::vector<int> taken(blobs_.size(), -1);
		std::vector<double> best(blobs_.size(), 1e9);
		for (size_t ci = 0; ci < cams_.size(); ci++) {
			Mat3d Rt = T(cams_[ci].R_ic);
			for (int l = 0; l < m.n; l++) {
				double x, y;
				bool facing;
				if (!ProjectLed(Rt, cams_[ci].t_ic, R, t, m.p[l], m.nrm[l], x, y, facing) || !facing) continue;
				double tol = tol_px / cams_[ci].fx;
				for (size_t b = 0; b < blobs_.size(); b++) {
					if (blobs_[b].cam != (int)ci || used[b]) continue;
					double bx = blobs_[b].ray.x / blobs_[b].ray.z, by = blobs_[b].ray.y / blobs_[b].ray.z;
					double d = std::hypot(bx - x, by - y);
					if (d < tol && d < best[b]) { best[b] = d; taken[b] = l; }
				}
			}
		}
		// one blob per LED per camera: keep only the closest blob for each (camera, LED)
		for (size_t b = 0; b < blobs_.size(); b++) {
			if (taken[b] < 0) continue;
			bool better_exists = false;
			for (size_t b2 = 0; b2 < blobs_.size(); b2++)
				if (b2 != b && taken[b2] == taken[b] && blobs_[b2].cam == blobs_[b].cam && best[b2] < best[b]) better_exists = true;
			if (!better_exists) matches.push_back({taken[b], (int)b});
		}
	};
	// Soft handover: each matched dot counts by where it sits in its camera's image (full weight in
	// the middle 70%, fading to 0.15 at the edge, where the lens model is least accurate
	// and LEDs get cut off) and by how many of this controller's LEDs that camera sees (a camera
	// with 1-3 counts less: it is usually about to lose the controller). So a camera's say fades in
	// and out as the controller crosses into or out of its view, instead of switching on and off.
	// Normalized to an average of 1: only the balance between dots changes.
	std::vector<double> wts;
	auto weigh = [&]() {
		wts.assign(matches.size(), 1.0);
		if (!soft_handover || matches.empty()) return;
		int per_cam[8] = {0};
		for (auto &mt : matches) per_cam[blobs_[mt.blob].cam]++;
		double sum = 0;
		for (size_t i = 0; i < matches.size(); i++) {
			const Blob &b = blobs_[matches[i].blob];
			wts[i] = DotTrust(b, per_cam[b.cam]);
			sum += wts[i];
		}
		const double k = matches.size() / sum;
		for (auto &w : wts) w *= k;
	};
	auto residuals = [&](const Mat3d &Rr, const Vec3 &tt, std::vector<double> &r, bool weighted = true) {
		r.clear();
		// tilt prior: the controller IMU knows which way is up (to a couple of degrees); keep the
		// solution from tipping into a wrong pose that happens to fit the visible LEDs
		// (appended after the LED residuals)
		struct AppendPrior {
			std::vector<double> &r; const Mat3d &Rr; const ConstellationTracker *t; int side;
			~AppendPrior() {
				if (!t->have_up_[side]) return;
				Mat3d W = Mul(t->world_from_imu_cur_, Rr);
				const double w = 60.0; // ~1 px per degree
				r.push_back((W.m[3] - t->up_ctrl_[side].x) * w);
				r.push_back((W.m[4] - t->up_ctrl_[side].y) * w);
				r.push_back((W.m[5] - t->up_ctrl_[side].z) * w);
			}
		} prior{r, Rr, this, side};
		for (size_t i = 0; i < matches.size(); i++) {
			const Match &mt = matches[i];
			const Blob &b = blobs_[mt.blob];
			const Cam &c = cams_[b.cam];
			Vec3 Xi = Add(Mv(Rr, m.p[mt.led]), tt);
			Vec3 Xc = Mv(T(c.R_ic), Sub(Xi, c.t_ic));
			double z = std::max(Xc.z, 1e-3);
			const double sw = weighted && i < wts.size() ? std::sqrt(wts[i]) : 1.0;
			r.push_back((Xc.x / z - b.ray.x / b.ray.z) * c.fx * sw);
			r.push_back((Xc.y / z - b.ray.y / b.ray.z) * c.fy * sw);
		}
	};
	for (int pass = 0; pass < 2; pass++) {
		associate(pass == 0 ? tol0_px : 4.0);
		if (matches.size() < 4) return false;
		weigh();
		std::vector<double> r0, r1;
		for (int it = 0; it < 8; it++) {
			residuals(R, t, r0);
			double J[36] = {0}, g[6] = {0};
			std::vector<std::vector<double>> cols(6);
			for (int k = 0; k < 6; k++) {
				const double eps = k < 3 ? 1e-5 : 1e-5;
				Vec3 dw{k == 0 ? eps : 0, k == 1 ? eps : 0, k == 2 ? eps : 0};
				Vec3 dt{k == 3 ? eps : 0, k == 4 ? eps : 0, k == 5 ? eps : 0};
				residuals(Mul(Exp(dw), R), Add(t, dt), r1);
				cols[k].resize(r0.size());
				for (size_t i = 0; i < r0.size(); i++) cols[k][i] = (r1[i] - r0[i]) / eps;
			}
			for (int a = 0; a < 6; a++) {
				for (int b = 0; b < 6; b++) {
					double s = 0;
					for (size_t i = 0; i < r0.size(); i++) s += cols[a][i] * cols[b][i];
					J[a * 6 + b] = s + (a == b ? 1e-6 : 0);
				}
				double s = 0;
				for (size_t i = 0; i < r0.size(); i++) s += cols[a][i] * r0[i];
				g[a] = -s;
			}
			double dx[6];
			if (!Solve6(J, g, dx)) return false;
			R = Mul(Exp({dx[0], dx[1], dx[2]}), R);
			t = Add(t, {dx[3], dx[4], dx[5]});
			if (std::fabs(dx[3]) + std::fabs(dx[4]) + std::fabs(dx[5]) < 1e-6) break;
		}
	}
	// drop the worst match while it is clearly off (a stray dot or the other controller), re-solve
	std::vector<double> r;
	for (int drop = 0; drop < 4; drop++) {
		residuals(R, t, r, false);
		size_t worst = 0;
		double wv = 0;
		for (size_t i = 0; i < matches.size(); i++) {
			double e = std::hypot(r[2 * i], r[2 * i + 1]);
			if (e > wv) { wv = e; worst = i; }
		}
		if (wv < 2.0 || matches.size() <= 4) break;
		matches.erase(matches.begin() + (long)worst);
		weigh();
		std::vector<double> r0, r1;
		for (int it = 0; it < 6; it++) {
			residuals(R, t, r0);
			double J[36] = {0}, g[6] = {0};
			std::vector<std::vector<double>> cols(6);
			for (int k = 0; k < 6; k++) {
				const double eps = 1e-5;
				Vec3 dw{k == 0 ? eps : 0, k == 1 ? eps : 0, k == 2 ? eps : 0};
				Vec3 dt{k == 3 ? eps : 0, k == 4 ? eps : 0, k == 5 ? eps : 0};
				residuals(Mul(Exp(dw), R), Add(t, dt), r1);
				cols[k].resize(r0.size());
				for (size_t i = 0; i < r0.size(); i++) cols[k][i] = (r1[i] - r0[i]) / eps;
			}
			for (int a = 0; a < 6; a++) {
				for (int b = 0; b < 6; b++) {
					double sum = 0;
					for (size_t i = 0; i < r0.size(); i++) sum += cols[a][i] * cols[b][i];
					J[a * 6 + b] = sum + (a == b ? 1e-6 : 0);
				}
				double sum = 0;
				for (size_t i = 0; i < r0.size(); i++) sum += cols[a][i] * r0[i];
				g[a] = -sum;
			}
			double dx[6];
			if (!Solve6(J, g, dx)) break;
			R = Mul(Exp({dx[0], dx[1], dx[2]}), R);
			t = Add(t, {dx[3], dx[4], dx[5]});
		}
	}
	residuals(R, t, r, false); // error and self-calibration: plain pixels
	double ss = 0;
	for (size_t i = 0; i < 2 * matches.size() && i < r.size(); i++) ss += r[i] * r[i]; // LEDs only
	double rms = std::sqrt(ss / std::max<size_t>(1, matches.size()));
	std::vector<int> cams_used;
	for (auto &mt : matches) cams_used.push_back(blobs_[mt.blob].cam);
	std::sort(cams_used.begin(), cams_used.end());
	int ncams = (int)(std::unique(cams_used.begin(), cams_used.end()) - cams_used.begin());
	if (rms > 2.5 || Norm(t) > 2.0) return false;
	// Stereo self-calibration: in a strong fit seen by two or more cameras, each camera's mean
	// residual is its own small pointing error (the cameras disagree by a fraction of a pixel,
	// enough to make the fit hop between compromises as the visible LEDs change). Nudge each
	// camera's correction so its mean residual goes to zero.
	if (learn_cams && matches.size() >= 8 && rms < 1.5) {
		double sx[8] = {0}, sy[8] = {0};
		int n[8] = {0}, ncam = 0;
		for (size_t i = 0; i < matches.size(); i++) {
			int c = blobs_[matches[i].blob].cam;
			sx[c] += r[2 * i]; sy[c] += r[2 * i + 1]; n[c]++;
		}
		for (int c = 0; c < (int)cams_.size(); c++) ncam += n[c] >= 3;
		if (ncam >= 2) corr_fits++;
		if (ncam >= 2)
			for (int c = 0; c < (int)cams_.size(); c++) {
				if (n[c] < 3) continue;
				const double g = 0.02, lim = 0.01; // ~50 fits to converge; at most ~0.6 deg
				cam_corr_[c][0] += g * (sx[c] / n[c]) / cams_[c].fx;
				cam_corr_[c][1] += g * (sy[c] / n[c]) / cams_[c].fy;
				for (int k = 0; k < 2; k++) cam_corr_[c][k] = std::max(-lim, std::min(lim, cam_corr_[c][k]));
			}
		// only the cameras' *disagreement* is measurable; moving them all together just shifts the
		// solution, so remove the common part (it would otherwise drift freely)
		if (ncam >= 2) {
			double mx = 0, my = 0;
			int nc = 0;
			for (int c = 0; c < (int)cams_.size(); c++)
				if (n[c] >= 3) { mx += cam_corr_[c][0]; my += cam_corr_[c][1]; nc++; }
			mx /= nc; my /= nc;
			for (int c = 0; c < (int)cams_.size(); c++)
				if (n[c] >= 3) { cam_corr_[c][0] -= mx; cam_corr_[c][1] -= my; }
		}
	}
	for (size_t i = 0; i < matches.size(); i++) {
		int c = blobs_[matches[i].blob].cam;
		cam_err_sum[c] += std::hypot(r[2 * i], r[2 * i + 1]);
		cam_err_n[c]++;
		cam_err_x[c] += r[2 * i]; cam_err_y[c] += r[2 * i + 1];
		if (ncams == 1) cam_solo[c]++;
	}
	for (auto &mt : matches) used[mt.blob] = 1;
	out = guess;
	out.valid = true;
	out.R_head = R;
	out.t_head = t;
	out.leds = (int)matches.size();
	out.rms_px = rms;
	out.cams = ncams;
	out.rays.clear();
	{
		int per_cam[8] = {0};
		for (auto &mt : matches) per_cam[blobs_[mt.blob].cam]++;
		for (auto &mt : matches) {
			const Blob &b = blobs_[mt.blob];
			const Cam &c = cams_[b.cam];
			out.rays.push_back({c.t_ic, Mv(c.R_ic, b.ray), mt.led, b.cam, soft_handover ? DotTrust(b, per_cam[b.cam]) : 1.0});
		}
	}
	out.cam_mask = 0;
	for (int q = 0; q < ncams; q++) out.cam_mask |= 1 << cams_used[q];
	return true;
}

bool ConstellationTracker::Acquire(int side, const std::vector<int> &cl, const Mat3d &imu_from_world,
                                   const Mat3d &ctrl_world, ConstellationPose &out)
{
	const Model &m = models_[side];
	const Cam &c = cams_[blobs_[cl[0]].cam];
	Mat3d Rci = T(c.R_ic);
	const int nb = (int)cl.size();
	double bx[32], by[32];
	for (int i = 0; i < nb; i++) { bx[i] = blobs_[cl[i]].ray.x / blobs_[cl[i]].ray.z; by[i] = blobs_[cl[i]].ray.y / blobs_[cl[i]].ray.z; }
	const double tol = 3.0 / c.fx;
	int best_score = -1000;
	Mat3d bestR;
	Vec3 bestT;
	for (int k = 0; k < 72; k++) { // heading search, 5 degree steps (tilt comes from the controller IMU)
		Mat3d R = Mul(Mul(Mul(Rci, imu_from_world), RotY(2 * kPi * k / 72)), ctrl_world); // camera <- controller
		Vec3 Pc[16], Nc[16];
		int cand[16], nc = 0;
		for (int l = 0; l < m.n; l++) {
			Pc[l] = Mv(R, m.p[l]);
			Nc[l] = Mv(R, m.nrm[l]);
			if (Nc[l].z < -0.1) cand[nc++] = l;
		}
		for (int i = 0; i < nb; i++)
			for (int j = i + 1; j < nb; j++) {
				const Vec3 &ri = blobs_[cl[i]].ray, &rj = blobs_[cl[j]].ray;
				// [ri -rj] * lam = Pc[a]-Pc[b]  (normal equations, 2 unknowns)
				double a11 = Dot(ri, ri), a12 = -Dot(ri, rj), a22 = Dot(rj, rj), det = a11 * a22 - a12 * a12;
				if (std::fabs(det) < 1e-9) continue;
				for (int ia = 0; ia < nc; ia++)
					for (int ib = 0; ib < nc; ib++) {
						if (ia == ib) continue;
						Vec3 d = Sub(Pc[cand[ia]], Pc[cand[ib]]);
						double b1 = Dot(ri, d), b2 = -Dot(rj, d);
						double l0 = (a22 * b1 - a12 * b2) / det, l1 = (a11 * b2 - a12 * b1) / det;
						if (l0 < 0.06 || l0 > 1.5) continue; // (6 cm: a controller held right next to a camera)
						Vec3 res = Sub(Sub(Scale(ri, l0), Scale(rj, l1)), d);
						if (Norm(res) > 0.003) continue;
						Vec3 t = Sub(Scale(ri, l0), Pc[cand[ia]]);
						int matched = 0, missing = 0;
						bool hit[32] = {false};
						for (int l = 0; l < m.n; l++) {
							Vec3 X = Add(Pc[l], t);
							if (X.z < 0.05) continue;
							if (-Dot(Nc[l], X) / Norm(X) < 0.15) continue;
							double x = X.x / X.z, y = X.y / X.z;
							bool found = false;
							for (int q = 0; q < nb; q++)
								if (std::fabs(bx[q] - x) < tol && std::fabs(by[q] - y) < tol) { found = true; hit[q] = true; }
							if (!found) missing++;
						}
						for (int q = 0; q < nb; q++) matched += hit[q];
						int score = matched * 2 - missing;
						if (score > best_score) { best_score = score; bestR = R; bestT = t; }
					}
			}
	}
	if (best_score < 6) return false; // need at least ~4 LEDs explained
	out = ConstellationPose();
	out.R_head = Mul(c.R_ic, bestR);
	out.t_head = Add(Mv(c.R_ic, bestT), c.t_ic);
	return true;
}

void ConstellationTracker::ProcessFrame(const uint8_t *img, int width, int height, int stride,
                                        const uint16_t exposure[5], int64_t frame_us,
                                        const Mat3d &imu_from_world, const Mat3d *ctrl_world[2], const Vec3 *hint[2],
                                        const Mat3d *hint_R[2])
{
	if (cams_.size() != 5) return;
	frames++;
	FindBlobs(img, width, height, stride, exposure);
	const int64_t t_track = CamNowUs();
	blobs_seen += blobs_.size();
	for (auto &b : blobs_) blob_per_cam[b.cam]++;
	std::vector<char> used(blobs_.size(), 0);
	ConstellationPose prev[2];
	{
		std::lock_guard<std::mutex> l(mutex_);
		prev[0] = last_[0];
		prev[1] = last_[1];
	}
	ConstellationPose result[2];
	const Mat3d world_from_imu = T(imu_from_world);
	world_from_imu_cur_ = world_from_imu;
	for (int s = 0; s < 2; s++) {
		have_up_[s] = ctrl_world[s] != nullptr;
		if (have_up_[s]) up_ctrl_[s] = {ctrl_world[s]->m[3], ctrl_world[s]->m[4], ctrl_world[s]->m[5]};
	}
	// angle between two rotations (rad)
	auto angle = [](const Mat3d &a, const Mat3d &b) {
		Mat3d d = Mul(a, T(b));
		double c = (d.m[0] + d.m[4] + d.m[8] - 1) * 0.5;
		return std::acos(std::max(-1.0, std::min(1.0, c)));
	};
	// IMU-predicted controller orientation in the head frame (if we know the heading offset)
	Mat3d pred_R[2];
	bool have_pred_R[2] = {false, false};
	auto yawm = [](double a) { Mat3d r; double c = std::cos(a), sn = std::sin(a); r.m[0] = c; r.m[1] = 0; r.m[2] = sn; r.m[3] = 0; r.m[4] = 1; r.m[5] = 0; r.m[6] = -sn; r.m[7] = 0; r.m[8] = c; return r; };
	for (int s = 0; s < 2; s++)
		if (off_ok_[s] && ctrl_world[s]) {
			pred_R[s] = Mul(imu_from_world, Mul(yawm(yaw_off_[s]), *ctrl_world[s]));
			have_pred_R[s] = true;
		}
	// tilt check: the controller IMU's "up" vs the LED solution's "up" (both in the model frame)
	auto tilt_err = [&](int s, const Mat3d &R_head) {
		if (!ctrl_world[s]) return 0.0;
		Mat3d W = Mul(world_from_imu, R_head);
		Vec3 ul{W.m[3], W.m[4], W.m[5]}, uc{ctrl_world[s]->m[3], ctrl_world[s]->m[4], ctrl_world[s]->m[5]};
		return std::acos(std::max(-1.0, std::min(1.0, Dot(ul, uc))));
	};
	auto strong = [](const ConstellationPose &p) { return p.leds >= 7 && p.cams >= 2 && p.rms_px < 1.2; };
	// accept/reject a solution against the IMU: tilt must agree; heading must agree unless the
	// fit is strong (then the learned heading was wrong and gets replaced)
	auto imu_ok = [&](int s, const ConstellationPose &p) {
		if (!ctrl_world[s]) return true;
		if (tilt_err(s, p.R_head) > 0.26) return false;                       // 15 deg
		if (have_pred_R[s] && !strong(p) && angle(p.R_head, pred_R[s]) > 0.35) return false; // 20 deg
		// the filter's rotation (gyro-driven, continuous): a fit far from it is a mirror-image solution
		// of a few LEDs (160-degree flips overhead), unless it is a strong fit
		if (hint_R && hint_R[s] && !strong(p) && angle(p.R_head, *hint_R[s]) > 0.5) return false; // 30 deg
		return true;
	};
	// A fit that matches the filter's prediction (position within 6 cm, rotation within 15 deg): at the
	// edge of a camera's view, or handing over between cameras, often only 4 LEDs are visible; such
	// a fit is trusted when it says the same as the filter (it can't be a mirror-image solution
	// then), which closes the short dropouts at camera handovers.
	auto agrees = [&](int s, const ConstellationPose &p) {
		return hint && hint[s] && hint_R && hint_R[s] && Norm(Sub(p.t_head, *hint[s])) < 0.06 &&
		       angle(p.R_head, *hint_R[s]) < 0.26;
	};
	// 1) keep tracking controllers we already have: rotation from the controller IMU,
	//    position from the last position + velocity, both moved into the current head frame
	for (int s = 0; s < 2; s++) {
		if (!models_[s].n || !prev[s].valid || frame_us - last_ok_us_[s] > 300000) continue;
		double dt = (frame_us - last_ok_us_[s]) * 1e-6;
		Mat3d d = Mul(imu_from_world, world_from_imu_prev_[s]); // previous head frame -> current head frame
		// Starting guesses, best first. Position: the filter's prediction, then our own last fix +
		// velocity (in fast motion - circles overhead - one is sometimes off by centimetres when the
		// other is right). Rotation: the filter's, the controller IMU + learned heading, or the last
		// LED rotation carried along.
		Vec3 pos_seed[2];
		int np = 0;
		if (hint && hint[s]) pos_seed[np++] = *hint[s];
		pos_seed[np++] = Mv(imu_from_world, Add(tw_prev_[s], Scale(vw_[s], dt)));
		Mat3d rot_seed[3];
		int nr = 0;
		if (hint_R && hint_R[s]) rot_seed[nr++] = *hint_R[s];
		if (have_pred_R[s]) rot_seed[nr++] = pred_R[s];
		if (!(hint_R && hint_R[s])) rot_seed[nr++] = Mul(d, prev[s].R_head); // (could carry a flip along)
		ConstellationPose r;
		bool ok = false;
		for (int pi = 0; pi < np && !ok; pi++)
			for (int ri = 0; ri < nr && !ok; ri++) {
				ConstellationPose g = prev[s];
				g.t_head = pos_seed[pi];
				g.R_head = rot_seed[ri];
				std::vector<char> trial = used;
				bool k = Refine(s, g, r, trial, 10.0);
				// fast motion: a wider search window, if it then finds plenty of LEDs
				if (!k) { trial = used; k = Refine(s, g, r, trial, 25.0) && (r.leds >= 5 || agrees(s, r)); }
				if (k && !imu_ok(s, r)) { rejected_tilt++; k = false; }
				if (k && r.leds < 5 && r.rms_px > (agrees(s, r) ? 2.0 : 1.5)) k = false; // 4 loose LEDs: not trustworthy
				if (k) { used = trial; ok = true; }
			}
		if (verbose) Log("  trk s%d ok%d leds %d rms %.2f ang %.1f dt %.0fms -> %.3f %.3f %.3f", s, ok, r.leds, r.rms_px,
		                 have_pred_R[s] && ok ? angle(r.R_head, pred_R[s]) * 57.3 : -1.0, dt * 1e3, r.t_head.x, r.t_head.y, r.t_head.z);
		if (ok) { result[s] = r; tracked++; }
	}
	CamTimes().Add(kTrack, CamNowUs() - t_track);
	const int64_t t_acquire = CamNowUs();
	// 2) find lost controllers: try each group of dots against each missing controller
	for (int s = 0; s < 2; s++) {
		if (result[s].valid || !models_[s].n || !ctrl_world[s]) continue;
		// acquisition is the expensive part: every frame right after losing a controller, every
		// other frame once it has been gone a while
		if (frames % 2 && frame_us - last_ok_us_[s] > 1000000) continue;
		// groups of nearby unused dots per camera
		std::vector<std::vector<int>> groups;
		for (size_t ci = 0; ci < cams_.size(); ci++) {
			std::vector<int> idx;
			for (size_t b = 0; b < blobs_.size(); b++)
				if (blobs_[b].cam == (int)ci && !used[b]) idx.push_back((int)b);
			std::vector<int> lab(idx.size());
			for (size_t i = 0; i < idx.size(); i++) lab[i] = (int)i;
			std::function<int(int)> find = [&](int i) { return lab[i] == i ? i : (lab[i] = find(lab[i])); };
			for (size_t i = 0; i < idx.size(); i++)
				for (size_t j = i + 1; j < idx.size(); j++)
					// 45 px: a controller close to a camera (overhead, in the top camera) spreads its LEDs out;
					// at 30 px its ring split into fragments too small to recognize
					if (std::hypot(blobs_[idx[i]].u - blobs_[idx[j]].u, blobs_[idx[i]].v - blobs_[idx[j]].v) < 45)
						lab[find((int)i)] = find((int)j);
			for (size_t i = 0; i < idx.size(); i++) {
				if (find((int)i) != (int)i) continue;
				std::vector<int> g;
				for (size_t j = 0; j < idx.size(); j++)
					if (find((int)j) == (int)i) g.push_back(idx[j]);
				if (g.size() >= 3 && g.size() <= 32) groups.push_back(g);
			}
		}
		std::sort(groups.begin(), groups.end(), [](const std::vector<int> &a, const std::vector<int> &b) { return a.size() > b.size(); });
		for (auto &g : groups) {
			ConstellationPose guess;
			if (!Acquire(s, g, imu_from_world, *ctrl_world[s], guess)) { if (verbose) Log("DBGACQ s%d group of %d dots in cam %d: no heading fit", s, (int)g.size(), blobs_[g[0]].cam); continue; }
			if (verbose) { ConstellationPose f2; std::vector<char> tr = used; bool ok = Refine(s, guess, f2, tr);
				Log("DBGACQ s%d group of %d dots in cam %d: refine %d leds %d cams %d rms %.2f tilt %.1f", s, (int)g.size(), blobs_[g[0]].cam, ok, f2.leds, f2.cams, f2.rms_px, ok ? tilt_err(s, f2.R_head) * 57.3 : -1.0); }
			std::vector<char> trial = used;
			ConstellationPose found;
			// a fresh detection must be convincing: enough LEDs and a tight fit
			bool fit = Refine(s, guess, found, trial);
			// A fresh detection must be convincing. 6+ LEDs (or 5 across two cameras) always is.
			// Seen from the side, a controller often shows only 4-5 LEDs to one side camera: with the
			// controller IMU pinning the tilt that is still reliable if the fit is tight and the tilt
			// agrees closely; with 4 the heading must also agree with where we last had it.
			bool convincing = false;
			if (fit && found.rms_px < 1.5 && (found.leds >= 6 || (found.leds >= 5 && found.cams >= 2))) convincing = true;
			else if (fit && found.rms_px < 1.0 && ctrl_world[s] && tilt_err(s, found.R_head) < 0.035) {
				if (found.leds >= 5) convincing = true;
				else if (found.leds >= 4 && have_pred_R[s] && angle(found.R_head, pred_R[s]) < 0.17) convincing = true;
			}
			if (!convincing && fit && found.leds >= 4 && found.rms_px < 1.2 && agrees(s, found)) convincing = true;
			if (convincing) {
				// must agree with the controller IMU tilt/heading if we know it
				if (verbose) Log("  acq s%d leds %d rms %.2f ang %.1f", s, found.leds, found.rms_px, have_pred_R[s] ? angle(found.R_head, pred_R[s]) * 57.3 : -1.0);
				if (!imu_ok(s, found)) { rejected_tilt++; continue; }
				// lost only briefly: must be near where it was heading, unless the fit is very strong
				if (last_ok_us_[s] && frame_us - last_ok_us_[s] < 500000 && found.leds < 9) {
					double dtl = (frame_us - last_ok_us_[s]) * 1e-6;
					// Near either the filter's prediction (it follows the accelerometer, so it handles a
					// waving hand reversing) or our own last position + velocity (fine for steady
					// motion); the allowance grows with the time lost. Last-velocity alone threw away
					// most re-found fixes while waving fast.
					const double tol = 0.25 + 1.5 * dtl;
					Vec3 exp = Add(tw_prev_[s], Scale(vw_[s], dtl));
					bool near = Norm(Sub(Mv(world_from_imu, found.t_head), exp)) < tol;
					if (!near && hint && hint[s]) near = Norm(Sub(found.t_head, *hint[s])) < tol;
					if (!near) { rejected_jump++; continue; }
				}
				used = trial;
				result[s] = found;
				acquisitions++;
				Log("%s controller found: %d LEDs in %d camera(s), %.2f px, %.2f m away", s == 0 ? "left" : "right",
				    result[s].leds, result[s].cams, result[s].rms_px, Norm(result[s].t_head));
				break;
			}
		}
	}
	CamTimes().Add(kAcquire, CamNowUs() - t_acquire);
	const int64_t t_rest = CamNowUs();
	if (debug_side) {
		for (int s = 0; s < 2; s++) {
			if (!result[s].valid) continue;
			for (size_t ci = 0; ci < cams_.size(); ci++) {
				Mat3d Rt = T(cams_[ci].R_ic);
				for (int l = 0; l < models_[s].n; l++) {
					double x, y; bool facing;
					if (!ProjectLed(Rt, cams_[ci].t_ic, result[s].R_head, result[s].t_head, models_[s].p[l], models_[s].nrm[l], x, y, facing) || !facing) continue;
					// to pixels via the forward model: find the nearest blob in normalized coords
					double best = 1e9, bdx = 0, bdy = 0; double bu = 0, bv = 0;
					for (auto &b : blobs_) {
						if (b.cam != (int)ci) continue;
						double bx = b.ray.x / b.ray.z, by = b.ray.y / b.ray.z;
						double d = std::hypot(bx - x, by - y);
						if (d < best) { best = d; bdx = (bx - x) * cams_[ci].fx; bdy = (by - y) * cams_[ci].fy; bu = b.u; bv = b.v; }
					}
					if (best < 1e8) Log("DBG s%d cam%d led%d nearest blob off %.1f %.1f px (blob at %.0f %.0f) leds%d cams%d", s, (int)ci, l, bdx, bdy, bu, bv, result[s].leds, result[s].cams);
				}
			}
		}
	}
	// Camera-overlap counts (see vis in the header)
	for (int s = 0; s < 2; s++) {
		for (int ci = 0; ci < 5; ci++) vis[s][ci] = 0;
		ConstellationPose ph;
		const ConstellationPose *pp = result[s].valid ? &result[s] : nullptr;
		if (!pp && hint && hint[s] && hint_R && hint_R[s]) { ph.R_head = *hint_R[s]; ph.t_head = *hint[s]; pp = &ph; }
		if (!pp || models_[s].n == 0) continue;
		for (size_t ci = 0; ci < cams_.size() && ci < 5; ci++) {
			const Cam &c = cams_[ci];
			Mat3d Rt = T(c.R_ic);
			for (int l = 0; l < models_[s].n; l++) {
				double x, y;
				bool facing;
				if (!ProjectLed(Rt, c.t_ic, pp->R_head, pp->t_head, models_[s].p[l], models_[s].nrm[l], x, y, facing) || !facing) continue;
				for (auto &b : blobs_) {
					if (b.cam != (int)ci || b.ray.z <= 0) continue;
					if (std::hypot((b.ray.x / b.ray.z - x) * c.fx, (b.ray.y / b.ray.z - y) * c.fy) < 30) { vis[s][ci]++; break; }
				}
			}
		}
	}

	// Few LEDs: a controller without a pose this frame, whose pose the filter predicts. Each facing
	// LED's predicted spot takes the nearest unused dot if it is clearly the nearest; with 2 or more
	// such dots the filter gets them one by one (it rejects any that disagree with its prediction).
	for (int s = 0; s < 2; s++) {
		dots[s].clear();
		if (result[s].valid || !hint || !hint[s] || !hint_R || !hint_R[s] || models_[s].n == 0) continue;
		struct Cand { double d; int led, blob; };
		std::vector<Cand> cand;
		for (size_t ci = 0; ci < cams_.size(); ci++) {
			const Cam &c = cams_[ci];
			Mat3d Rt = T(c.R_ic);
			for (int l = 0; l < models_[s].n; l++) {
				double x, y;
				bool facing;
				if (!ProjectLed(Rt, c.t_ic, *hint_R[s], *hint[s], models_[s].p[l], models_[s].nrm[l], x, y, facing) || !facing)
					continue;
				double b1 = 1e9, b2 = 1e9;
				int bi = -1;
				for (size_t b = 0; b < blobs_.size(); b++) {
					if (blobs_[b].cam != (int)ci || used[b] || blobs_[b].ray.z <= 0) continue;
					double d = std::hypot((blobs_[b].ray.x / blobs_[b].ray.z - x) * c.fx, (blobs_[b].ray.y / blobs_[b].ray.z - y) * c.fy);
					if (d < b1) { b2 = b1; b1 = d; bi = (int)b; }
					else if (d < b2) b2 = d;
				}
				if (bi >= 0 && b1 < dot_tol_px && b2 > 2 * b1 + 2) cand.push_back({b1, l, bi});
			}
		}
		std::sort(cand.begin(), cand.end(), [](const Cand &a, const Cand &b) { return a.d < b.d; });
		std::vector<char> taken(blobs_.size(), 0);
		std::vector<int> pick;
		for (auto &cd : cand)
			if (!taken[cd.blob]) { taken[cd.blob] = 1; pick.push_back((int)(&cd - cand.data())); }
		if (pick.size() < 2) continue;
		int per_cam[8] = {0};
		for (int k : pick) per_cam[blobs_[cand[k].blob].cam]++;
		for (int k : pick) {
			const Blob &b = blobs_[cand[k].blob];
			const Cam &c = cams_[b.cam];
			dots[s].push_back({c.t_ic, Mv(c.R_ic, b.ray), cand[k].led, b.cam, soft_handover ? DotTrust(b, per_cam[b.cam]) : 1.0});
			used[cand[k].blob] = 1;
		}
		dot_frames[s]++;
		dot_count[s] += dots[s].size();
	}

	// Bright dots no controller explains (room lights, for the light map): unused LED-sized dots
	// and the big ones, minus anything whose ray passes close to where a controller is or should be
	// (its unmatched LEDs).
	lights.clear();
	{
		Vec3 ctl[4];
		int nctl = 0;
		for (int s = 0; s < 2; s++) {
			if (result[s].valid) ctl[nctl++] = result[s].t_head;
			if (hint && hint[s]) ctl[nctl++] = *hint[s];
		}
		auto add = [&](const Blob &b) {
			const Cam &c = cams_[b.cam];
			Vec3 d = Mv(c.R_ic, b.ray);
			for (int k = 0; k < nctl; k++) {
				Vec3 w = Sub(ctl[k], c.t_ic);
				double t = Dot(w, d);
				if (t > 0 && Norm(Sub(w, Scale(d, t))) < light_exclude_m) return;
			}
			lights.push_back({b.cam, c.t_ic, d, b.size});
		};
		for (size_t i = 0; i < blobs_.size(); i++)
			if (!used[i]) add(blobs_[i]);
		for (auto &b : big_) add(b);
	}
	std::lock_guard<std::mutex> l(mutex_);
	for (int s = 0; s < 2; s++) {
		if (!result[s].valid) {
			if (last_[s].valid && frame_us - last_ok_us_[s] > 300000) last_[s].valid = false;
			// out of sight for a while: forget the IMU offset too, in case it was learned wrong
			if (frame_us - last_ok_us_[s] > 3000000) off_ok_[s] = false;
			continue;
		}
		result[s].frame_us = frame_us;
		// motion model update
		Vec3 tw = Mv(world_from_imu, result[s].t_head);
		double dt = (frame_us - last_ok_us_[s]) * 1e-6;
		if (last_[s].valid && dt > 0 && dt < 0.1) {
			Vec3 v = Scale(Sub(tw, tw_prev_[s]), 1.0 / dt);
			if (Norm(v) > 6.0) v = Scale(v, 6.0 / Norm(v));
			vw_[s] = Add(Scale(vw_[s], 0.5), Scale(v, 0.5));
		} else {
			vw_[s] = {0, 0, 0};
		}
		tw_prev_[s] = tw;
		if (ctrl_world[s] && strong(result[s])) {
			// heading offset between the LED solution and the controller IMU, learned only from
			// strong fits (weak ones can have the wrong rotation)
			Mat3d D = Mul(Mul(world_from_imu, result[s].R_head), T(*ctrl_world[s]));
			Vec3 f = Mv(D, {0, 0, -1});
			double yaw = std::atan2(-f.x, -f.z);
			if (!off_ok_[s]) yaw_off_[s] = yaw;
			else {
				double e = std::remainder(yaw - yaw_off_[s], 2 * kPi);
				yaw_off_[s] += std::fabs(e) > 0.35 ? e : 0.3 * e;
			}
			off_ok_[s] = true;
		}
		last_[s] = result[s];
		last_ok_us_[s] = frame_us;
		world_from_imu_prev_[s] = T(imu_from_world);
	}
	CamTimes().Add(kSolveRest, CamNowUs() - t_rest);
}
