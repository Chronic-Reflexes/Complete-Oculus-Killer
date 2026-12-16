// Lens model for one Rift S eye, in panel pixels of the upright eye image (1280 x 1440).
// A display pixel p (relative to the lens centre) shows the scene direction with
// tangent  t = p * K(r) / f,   K(r) = 1 + k1 r^2 + k2 r^4 + k3 r^6,   r = |p| / norm_radius.
// The values are live-tunable through tuning.json (see 09-lens-tuner.py).
#pragma once
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

struct LensParams {
	double focal_px = 823.3;    // panel px per tan at the lens centre (Meta runtime: 823.28)
	double k1 = 0.30, k2 = 0.0, k3 = 0.0;
	double norm_radius_px = 700;
	double left_cx = 604, left_cy = 719;   // lens optical centre, left eye image pixels (firmware)
	double right_cx = 669, right_cy = 717; // right eye (firmware 1949,717 minus 1280)
	double ab_red = 0.9952, ab_blue = 1.0008; // chromatic aberration scale
	double eye_w = 1280, eye_h = 1440;
	// render frustum for the LEFT eye as positive tangents (right eye mirrored).
	// Defaults = Meta runtime DefaultEyeFov for the Rift S.
	double fov_outer = 0.965689, fov_inner = 1.035530, fov_up = 1.0, fov_down = 1.150368;
	// adjustments applied on top of the measured lens map (eye position / eye relief)
	double map_scale = 1.0;  // overall magnification
	double map_k1 = 0.0;     // extra edge magnification: t *= 1 + map_k1 * |t|^2 + map_k2 * |t|^4
	double map_k2 = 0.0;
	// diagnostics: apply the measured map mirrored / from the other eye (scene stays upright)
	double map_flip_x = 0, map_flip_y = 0, map_swap_eyes = 0;
	// experimental: panel scan-out time across the whole panel (ms); 0 = no compensation
	double scanout_ms = 0;
	// fine adjustments around the lens centre, tuned against a flat grid:
	double map_shift_y = 0;      // move the distortion centre up(+)/down(-), panel px (both eyes)
	double map_shift_nasal = 0;  // move it toward the nose(+)/temples(-), px (mirrored per eye)
	double map_center = 0;       // + shrinks the middle of the view relative to the rest
	// hand calibration (21-calibrate.py): bend correction, tangent units, left eye (right mirrored)
	//   dy = tx^2 * (corr_b0 + corr_b1*ty + corr_b2*ty^2)   (horizontal lines)
	//   dx = ty^2 * (corr_c0 + corr_c1*tx + corr_c2*tx^2)   (vertical lines)
	double corr_b0 = 0, corr_b1 = 0, corr_b2 = 0, corr_c0 = 0, corr_c1 = 0, corr_c2 = 0;
	// test mode: compensate for this constant turning speed (deg/s, + = turning right) instead of
	// the live one, so the lens correction is built once (live rebuilding stutters)
	double scanout_test_dps = 60;
};

struct Tan2 { double x, y; };

// Measured lens map (lens_lut.txt from 11-build-lens-lut.py): view tangents per
// colour channel on a regular grid of upright-eye panel pixels.
struct LensLut {
	int gw = 0, gh = 0, step = 0;
	std::vector<float> data[2]; // per eye: gh * gw * 6 (Rx Ry Gx Gy Bx By)
	bool Loaded() const { return gw > 1 && gh > 1 && data[0].size() == (size_t)gw * gh * 6 && data[1].size() == data[0].size(); }
	bool Load(const std::string &text)
	{
		const char *s = text.c_str();
		if (std::strncmp(s, "deoculus_lens_lut", 17) != 0) return false;
		char *end;
		s += 17;
		std::strtol(s, &end, 10); s = end; // version
		gw = (int)std::strtol(s, &end, 10); s = end;
		gh = (int)std::strtol(s, &end, 10); s = end;
		step = (int)std::strtol(s, &end, 10); s = end;
		if (gw < 2 || gh < 2 || step < 1) return false;
		for (int e = 0; e < 2; e++) {
			data[e].resize((size_t)gw * gh * 6);
			for (size_t i = 0; i < data[e].size(); i++) {
				data[e][i] = std::strtof(s, &end);
				if (end == s) { gw = 0; return false; }
				s = end;
			}
		}
		return true;
	}
	// channel c: 0 red, 1 green, 2 blue
	Tan2 Sample(int eye, double px, double py, int c) const
	{
		double fx = px / step, fy = py / step;
		if (fx < 0) fx = 0;
		if (fy < 0) fy = 0;
		if (fx > gw - 1.001) fx = gw - 1.001;
		if (fy > gh - 1.001) fy = gh - 1.001;
		int i = (int)fx, j = (int)fy;
		double ax = fx - i, ay = fy - j;
		const float *g = data[eye].data();
		auto at = [&](int jj, int ii, int k) { return (double)g[((size_t)jj * gw + ii) * 6 + c * 2 + k]; };
		Tan2 t;
		t.x = at(j, i, 0) * (1 - ax) * (1 - ay) + at(j, i + 1, 0) * ax * (1 - ay) + at(j + 1, i, 0) * (1 - ax) * ay +
		      at(j + 1, i + 1, 0) * ax * ay;
		t.y = at(j, i, 1) * (1 - ax) * (1 - ay) + at(j, i + 1, 1) * ax * (1 - ay) + at(j + 1, i, 1) * (1 - ax) * ay +
		      at(j + 1, i + 1, 1) * ax * ay;
		return t;
	}
};

inline Tan2 LensToTangent(const LensParams &L, int eye, double px, double py, double ab = 1.0)
{
	double cx = eye == 0 ? L.left_cx : L.right_cx, cy = eye == 0 ? L.left_cy : L.right_cy;
	double dx = px - cx, dy = py - cy;
	double r = std::sqrt(dx * dx + dy * dy) / L.norm_radius_px;
	double r2 = r * r;
	double K = 1 + L.k1 * r2 + L.k2 * r2 * r2 + L.k3 * r2 * r2 * r2;
	return {dx * K * ab / L.focal_px, dy * K * ab / L.focal_px};
}

// Render frustum as OpenVR tangents {left, right, top, bottom}.
// symmetric = true makes up == down and left == right (the larger of each). OpenVR's
// top/bottom naming is easy to get backwards with an asymmetric frustum; a symmetric one
// renders the same thing either way, and the lens map uses the same numbers.
inline void LensFrustum(const LensParams &L, int eye, double margin, float out[4], bool symmetric = true)
{
	double outer = L.fov_outer * margin, inner = L.fov_inner * margin;
	double up = L.fov_up * margin, down = L.fov_down * margin;
	if (symmetric) {
		double h = outer > inner ? outer : inner, v = up > down ? up : down;
		outer = inner = h;
		up = down = v;
	}
	out[0] = (float)-(eye == 0 ? outer : inner);
	out[1] = (float)(eye == 0 ? inner : outer);
	out[2] = (float)-up;
	out[3] = (float)down;
}

// Minimal "key": number reader for the flat tuning.json
inline bool JsonNumber(const std::string &j, const char *key, double &out)
{
	std::string k = std::string("\"") + key + "\"";
	size_t p = j.find(k);
	if (p == std::string::npos) return false;
	p = j.find(':', p);
	if (p == std::string::npos) return false;
	char *end;
	double v = std::strtod(j.c_str() + p + 1, &end);
	if (end == j.c_str() + p + 1) return false;
	out = v;
	return true;
}

inline void ApplyTuning(LensParams &L, const std::string &j)
{
	JsonNumber(j, "focal_px", L.focal_px);
	JsonNumber(j, "map_flip_x", L.map_flip_x);
	JsonNumber(j, "map_flip_y", L.map_flip_y);
	JsonNumber(j, "map_swap_eyes", L.map_swap_eyes);
	JsonNumber(j, "scanout_ms", L.scanout_ms);
	JsonNumber(j, "map_shift_y", L.map_shift_y);
	JsonNumber(j, "map_shift_nasal", L.map_shift_nasal);
	JsonNumber(j, "map_center", L.map_center);
	JsonNumber(j, "corr_b0", L.corr_b0); JsonNumber(j, "corr_b1", L.corr_b1); JsonNumber(j, "corr_b2", L.corr_b2);
	JsonNumber(j, "corr_c0", L.corr_c0); JsonNumber(j, "corr_c1", L.corr_c1); JsonNumber(j, "corr_c2", L.corr_c2);
	JsonNumber(j, "scanout_test_dps", L.scanout_test_dps);
	JsonNumber(j, "k1", L.k1);
	JsonNumber(j, "k2", L.k2);
	JsonNumber(j, "k3", L.k3);
	JsonNumber(j, "norm_radius_px", L.norm_radius_px);
	JsonNumber(j, "left_cx", L.left_cx);
	JsonNumber(j, "left_cy", L.left_cy);
	JsonNumber(j, "right_cx", L.right_cx);
	JsonNumber(j, "right_cy", L.right_cy);
	JsonNumber(j, "ab_red", L.ab_red);
	JsonNumber(j, "ab_blue", L.ab_blue);
	JsonNumber(j, "fov_outer", L.fov_outer);
	JsonNumber(j, "fov_inner", L.fov_inner);
	JsonNumber(j, "fov_up", L.fov_up);
	JsonNumber(j, "fov_down", L.fov_down);
	JsonNumber(j, "map_scale", L.map_scale);
	JsonNumber(j, "map_k1", L.map_k1);
	JsonNumber(j, "map_k2", L.map_k2);
	if (L.focal_px < 100) L.focal_px = 100;
	if (L.norm_radius_px < 100) L.norm_radius_px = 100;
}
