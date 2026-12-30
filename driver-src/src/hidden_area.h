// Hidden-area mesh: tells games which parts of the eye image the lens never shows, so the
// graphics card can skip them. Coordinates are render-target UVs (0..1).
//
// Visible shape: a rounded rectangle (superellipse) around the lens axis whose sides sit at the
// field of view the lens actually shows. The top/bottom use the larger of the two vertical
// limits, so the mask is the same either way up (the frustum is symmetric too).
#pragma once
#include <openvr_driver.h>
#include <algorithm>
#include <cmath>
#include <vector>

struct HiddenArea {
	std::vector<vr::HmdVector2_t> standard; // triangles over the hidden part
	std::vector<vr::HmdVector2_t> inverse;  // triangles over the visible part
	std::vector<vr::HmdVector2_t> loop;     // outline of the visible part
	double hidden_fraction = 0;
};

// frustum: OpenVR tangents {left, right, top, bottom}; tl/tr/tv: visible limits as positive
// tangents to the left, right and up/down; margin: extra kept around them; power: 2 = ellipse,
// larger = closer to a rectangle.
inline HiddenArea BuildHiddenArea(const float f[4], double tl, double tr, double tv, double margin = 1.02, double power = 3.5, int n = 64)
{
	const double pi = 3.14159265358979323846;
	const double w = f[1] - f[0], h = f[3] - f[2];
	const double cx = -f[0] / w, cy = -f[2] / h; // the lens axis in UV
	auto clamp01 = [](double v) { return std::max(0.0, std::min(1.0, v)); };
	// distance from the axis to the image border along direction (c, s)
	auto border = [&](double c, double s) {
		double r = 1e9;
		if (c > 1e-12) r = std::min(r, (1 - cx) / c);
		if (c < -1e-12) r = std::min(r, -cx / c);
		if (s > 1e-12) r = std::min(r, (1 - cy) / s);
		if (s < -1e-12) r = std::min(r, -cy / s);
		return r;
	};
	std::vector<double> ang;
	for (int i = 0; i < n; i++) ang.push_back(-pi + 2 * pi * i / n);
	// the image corners must be sample directions, or the border would be cut there
	for (int i = 0; i < 4; i++) ang.push_back(std::atan2((i & 2 ? 1 - cy : -cy), (i & 1 ? 1 - cx : -cx)));
	std::sort(ang.begin(), ang.end());
	ang.erase(std::unique(ang.begin(), ang.end(), [](double a, double b) { return b - a < 1e-6; }), ang.end());
	std::vector<vr::HmdVector2_t> in, out;
	for (double a : ang) {
		const double c = std::cos(a), s = std::sin(a);
		const double ax = (c < 0 ? tl : tr) * margin / w, ay = tv * margin / h; // half-axes in UV
		const double rb = border(c, s);
		const double rv = std::pow(std::pow(std::fabs(c) / ax, power) + std::pow(std::fabs(s) / ay, power), -1.0 / power);
		const double r = std::min(rb, rv);
		in.push_back({{(float)clamp01(cx + r * c), (float)clamp01(cy + r * s)}});
		out.push_back({{(float)clamp01(cx + rb * c), (float)clamp01(cy + rb * s)}});
	}
	HiddenArea m;
	const vr::HmdVector2_t mid{{(float)cx, (float)cy}};
	auto area2 = [](const vr::HmdVector2_t &a, const vr::HmdVector2_t &b, const vr::HmdVector2_t &c) {
		return (double)(b.v[0] - a.v[0]) * (c.v[1] - a.v[1]) - (double)(b.v[1] - a.v[1]) * (c.v[0] - a.v[0]);
	};
	auto add = [&](const vr::HmdVector2_t &a, const vr::HmdVector2_t &b, const vr::HmdVector2_t &c) {
		const double ar = area2(a, b, c);
		if (ar < 1e-9) return; // nothing hidden here
		m.standard.push_back(a); m.standard.push_back(b); m.standard.push_back(c);
		m.hidden_fraction += 0.5 * ar;
	};
	for (size_t i = 0; i < in.size(); i++) {
		const size_t j = (i + 1) % in.size();
		add(in[i], out[i], out[j]);
		add(in[i], out[j], in[j]);
		m.inverse.push_back(mid); m.inverse.push_back(in[i]); m.inverse.push_back(in[j]);
		m.loop.push_back(in[i]);
	}
	return m;
}
