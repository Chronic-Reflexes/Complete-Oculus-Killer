// Thumbstick drift: a worn stick doesn't spring back to 0, and comes to rest somewhere slightly
// different each time, so games see a push nobody made.
//
// The stick knows when a thumb is on it. Whenever it is let go and has stopped moving, where it
// rests is learned: the middle of those places becomes the centre, and their spread (plus a little)
// the dead zone. Nobody has to calibrate anything. Beyond the dead zone the output starts at 0 and
// still reaches 1 at the edge, so slow movements stay possible.
#pragma once
#include <algorithm>
#include <cmath>

class StickCenter {
public:
	static constexpr double kMaxRest = 0.30;   // resting further out than this isn't drift
	static constexpr double kStill = 0.02;     // moved less than this = at rest
	static constexpr double kSettle = 0.4;     // for this long (s)
	static constexpr double kNoThumb = 0.15;   // no thumb for this long before output is held at 0 (s)
	static constexpr double kNoThumbZone = 0.35; // ... unless it is pushed further than this (touch missed)
	static constexpr double kMaxZone = 0.25;   // widest learned dead zone
	static constexpr double kMargin = 0.03;    // dead zone beyond the worst resting place seen
	static constexpr double kEdge = 0.97;      // full push from here on

	double cx = 0, cy = 0, spread = 0; // learned: centre, and how far from it the stick comes to rest
	int rests = 0;                     // resting places learned from

	bool Set(double x, double y, double s, int n)
	{
		if (!(std::hypot(x, y) <= kMaxRest) || !(s >= 0 && s <= kMaxZone) || n < 0) return false;
		cx = x; cy = y; spread = s; rests = n;
		return true;
	}
	double Zone(double min_zone) const { return std::min(kMaxZone, std::max(min_zone, spread + kMargin)); }

	// raw stick (-1..1) in, corrected out. t in seconds; min_zone 0 = correction off.
	// True when something new was learned.
	bool Update(double t, double x, double y, bool thumb, double min_zone, double *ox, double *oy)
	{
		bool learned = false;
		if (thumb || free_since_ < 0) {
			free_since_ = thumb ? -1 : t;
			since_ = t; ax_ = x; ay_ = y;
			done_ = false;
		} else {
			if (std::hypot(x - ax_, y - ay_) > kStill) {
				// moved by a good bit without a thumb: a new resting place, not the same one again
				if (std::hypot(x - ax_, y - ay_) > 0.05) done_ = false;
				since_ = t; ax_ = x; ay_ = y;
			}
			if (!done_ && t - since_ >= kSettle && std::hypot(ax_, ay_) <= kMaxRest) {
				done_ = learned = true;
				rests++;
				const double k = std::max(0.05, 1.0 / rests);
				cx += k * (ax_ - cx);
				cy += k * (ay_ - cy);
				const double d = std::hypot(ax_ - cx, ay_ - cy);
				// up at once, down slowly, so one unusual rest doesn't cost sensitivity for good
				spread = std::min(kMaxZone, d > spread ? d : spread + 0.03 * (d - spread));
			}
		}
		if (min_zone <= 0) { *ox = x; *oy = y; return learned; }
		// each side keeps its full range although the centre has moved
		const auto side = [](double v, double c) { return v >= c ? (v - c) / (1 - c) : (v - c) / (1 + c); };
		double sx = side(x, cx), sy = side(y, cy);
		const double r = std::hypot(sx, sy), z = Zone(min_zone);
		const bool nobody = !thumb && free_since_ >= 0 && t - free_since_ > kNoThumb && r < kNoThumbZone;
		if (r <= z || nobody) { *ox = *oy = 0; return learned; }
		const double out = std::min(1.0, (r - z) / (kEdge - z));
		// scale so the direction stays and the corners of a square stick keep both axes
		const double g = r > 1 ? 1 : out / r;
		sx *= g; sy *= g;
		*ox = std::max(-1.0, std::min(1.0, sx));
		*oy = std::max(-1.0, std::min(1.0, sy));
		return learned;
	}

private:
	double free_since_ = -1, since_ = 0, ax_ = 0, ay_ = 0;
	bool done_ = false;
};
