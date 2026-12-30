// Is a controller lying on something, or in a hand that is holding it steady?
//
// "Not turning, and only gravity" can't tell them apart: a hand moving slowly in front of the face
// passes it too, and the pose was then frozen until it was 6 cm off and snapped back. What differs is
// the shake. Measured on this headset's controllers lying on a desk: the gyro varies by 0.003 rad/s
// and the accelerometer by 0.05-0.06 m/s^2, which is only the sensors' own noise. A hand always
// trembles by more. Only the variation counts, so leftover sensor offsets don't matter.
#pragma once
#include <cmath>

class RestDetector {
public:
	bool Resting() const { return still_t_ > 0.5 && blocked_ <= 0; }
	// the cameras see it moving: not resting, whatever the sensors say, for a while
	void Block(double s) { blocked_ = s; still_t_ = 0; }
	bool Add(double dt, const double a[3], const double w[3])
	{
		if (dt <= 0) return Resting();
		if (dt > 0.03) { have_ = false; still_t_ = 0; } // samples missing: it may have been picked up
		if (blocked_ > 0) blocked_ -= dt;
		if (!have_) {
			for (int i = 0; i < 3; i++) { ma_[i] = a[i]; mw_[i] = w[i]; }
			va_ = 1; vw_ = 1; // unknown yet: counts as moving until the average has settled
			have_ = true;
			return false;
		}
		const double k = dt / (0.15 + dt);
		double da = 0, dw = 0, wn = 0;
		for (int i = 0; i < 3; i++) {
			const double ea = a[i] - ma_[i], ew = w[i] - mw_[i];
			da += ea * ea; dw += ew * ew;
			ma_[i] += k * ea; mw_[i] += k * ew;
			wn += mw_[i] * mw_[i];
		}
		va_ += k * (da - va_); vw_ += k * (dw - vw_);
		const bool quiet = vw_ < kGyro * kGyro && va_ < kAcc * kAcc && wn < 0.06 * 0.06;
		if (quiet) still_t_ += dt; else still_t_ = 0;
		return Resting();
	}

private:
	static constexpr double kGyro = 0.006, kAcc = 0.09; // about twice the desk noise
	double ma_[3] = {}, mw_[3] = {}, va_ = 1, vw_ = 1, still_t_ = 0, blocked_ = 0;
	bool have_ = false;
};
