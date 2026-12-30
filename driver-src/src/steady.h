// Is the headset calm enough to start camera tracking (Basalt), and which way is down?
//
// Basalt takes "down" from ONE accelerometer sample at its first camera frame and assumes the
// headset isn't moving. Started mid-swing it gets a tilted world and runs away. So: look at the
// last 0.3 s of motion-sensor samples, and hand Basalt their average as its first samples.
//
// Limits picked from recordings of a worn headset (Dec 2026): typical wait 0.5 s instead of 5 s
// with the old "0.5 s completely still", starting tilt at most ~3.5 deg.
#pragma once
#include <cmath>
#include <cstddef>

class SteadyCheck {
public:
	static constexpr size_t kWindow = 300;     // samples (~1 kHz)
	static constexpr double kMaxTurn = 0.25;   // mean turning speed, rad/s (14 deg/s)
	static constexpr double kMaxPull = 0.30;   // average pull vs gravity, m/s^2
	static constexpr double kMaxSpread = 0.60; // variation of the pull over the window, m/s^2

	void Add(const float a[3], const float g[3])
	{
		S &s = buf_[n_ % kWindow];
		if (n_ >= kWindow) Sum(s, -1);
		for (int i = 0; i < 3; i++) s.a[i] = a[i];
		s.g = std::sqrt((double)g[0] * g[0] + (double)g[1] * g[1] + (double)g[2] * g[2]);
		Sum(s, 1);
		n_++;
		if (n_ % (kWindow * 64) == 0) { // rebuild now and then, so rounding can't pile up
			sa_[0] = sa_[1] = sa_[2] = saa_ = sg_ = 0;
			for (const S &q : buf_) Sum(q, 1);
		}
	}
	bool Full() const { return n_ >= kWindow; }
	bool Steady() const
	{
		if (!Full()) return false;
		double m[3], mm = 0;
		for (int i = 0; i < 3; i++) { m[i] = sa_[i] / kWindow; mm += m[i] * m[i]; }
		const double spread2 = saa_ / kWindow - mm;
		return sg_ / kWindow < kMaxTurn && std::fabs(std::sqrt(mm) - 9.81) < kMaxPull && spread2 < kMaxSpread * kMaxSpread;
	}
	// average accelerometer reading over the window
	void MeanAccel(float out[3]) const
	{
		for (int i = 0; i < 3; i++) out[i] = (float)(sa_[i] / kWindow);
	}

private:
	struct S { double a[3], g; };
	void Sum(const S &s, double k)
	{
		for (int i = 0; i < 3; i++) { sa_[i] += k * s.a[i]; saa_ += k * s.a[i] * s.a[i]; }
		sg_ += k * s.g;
	}
	S buf_[kWindow] = {};
	size_t n_ = 0;
	double sa_[3] = {}, saa_ = 0, sg_ = 0;
};
