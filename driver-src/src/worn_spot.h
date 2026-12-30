// Where was the headset while it was being worn, and can tracking be trusted across a take-off?
//
// Taken off, the front cameras usually see hands, a lap or a desk: Basalt coasts blind and its
// position wanders (seen: ~0.9 m in 15 s). There is no room map to recognise the place by, so when
// the cameras were blind the best answer is the spot where the headset was last worn. When they
// kept seeing the room, tracking is right and is left alone.
#pragma once
#include <algorithm>
#include <cstddef>

class WornSpot {
public:
	static constexpr int kMinFront = 8;       // tracked points in the two front cameras together
	static constexpr double kBlind = 0.5;     // this long below that in one go = blind (s)
	static constexpr double kMinOff = 3.0;    // shorter "not worn" spells are the sensor flickering (s)
	static constexpr double kFrom = 3.0, kTo = 1.0; // the spot: median over 3..1 s before "not worn"

	// every camera-tracking position (t in seconds, front = points tracked by the front pair)
	void Pose(double t, const double p[3], int front, bool worn)
	{
		if (worn) {
			H &h = h_[n_++ % kN];
			h.t = t;
			for (int i = 0; i < 3; i++) h.p[i] = p[i];
			return;
		}
		if (front >= kMinFront) blind_since_ = -1;
		else if (blind_since_ < 0) blind_since_ = t;
		else if (t - blind_since_ >= kBlind) blind_ = true;
	}
	void TakenOff(double t)
	{
		off_t_ = t;
		blind_ = false;
		blind_since_ = -1;
		double v[3][kN];
		size_t m = 0;
		for (size_t i = 0; i < std::min(n_, kN); i++)
			if (h_[i].t >= t - kFrom && h_[i].t <= t - kTo) {
				for (int k = 0; k < 3; k++) v[k][m] = h_[i].p[k];
				m++;
			}
		// too little to go on (just put on): keep the previous spot, if any
		if (m < 10) return;
		for (int k = 0; k < 3; k++) {
			std::nth_element(v[k], v[k] + m / 2, v[k] + m);
			spot_[k] = v[k][m / 2];
		}
		ok_ = true;
	}
	// tracking gave up while off (runaway): what it says after that is no better than blind
	void Lost() { blind_ = true; }
	// put back on: true = go back to the spot
	bool PutOn(double t, double out[3])
	{
		n_ = 0; // positions from before belong to the old stretch
		if (!ok_ || !blind_ || t - off_t_ < kMinOff) return false;
		for (int k = 0; k < 3; k++) out[k] = spot_[k];
		return true;
	}

	// the room was turned (cosine, sine of the heading) and shifted: keep the remembered places right
	void Moved(double c, double s, const double shift[3])
	{
		auto turn = [&](double p[3]) {
			const double x = c * p[0] + s * p[2] + shift[0], z = -s * p[0] + c * p[2] + shift[2];
			p[0] = x;
			p[1] += shift[1];
			p[2] = z;
		};
		for (H &h : h_) turn(h.p);
		turn(spot_);
	}

private:
	static constexpr size_t kN = 256; // ~8 s at 30 Hz
	struct H { double t, p[3]; };
	H h_[kN] = {};
	size_t n_ = 0;
	double spot_[3] = {}, off_t_ = 0, blind_since_ = -1;
	bool ok_ = false, blind_ = false;
};
