// SteamVR 2.0 base stations as seen by the headset's own cameras.
//
// A 2.0 base station sweeps its infrared beam around the room, and every camera it crosses sees it
// as a sharp dot for a moment. Its rotor turns at one of 16 fixed speeds, 50.05 to 54.11 times a
// second, one per channel. At 30 pictures a second the dot therefore blinks in a pattern only that
// channel has: measured on this headset, a 50 s recording picked channel 2 out of all 16 (0.72 against
// at most 0.04 for the others). So the pictures say not just "a base station is there" but which one.
//
// Fed with the dots of the short-exposure controller pictures that no controller explains
// (ConstellationTracker::lights). Keeps the lights by direction in the room, notes for each picture
// whether they were lit, and compares that with the 16 speeds. Lamps are always on and match none.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

#include "constellation.h"

class BaseFinder {
public:
	static constexpr int kChannels = 16;
	// rotor period of each channel, 48 MHz ticks
	static double Hz(int channel)
	{
		static const double t[kChannels] = {959000, 957000, 953000, 949000, 947000, 943000, 941000, 939000,
		                                    937000, 929000, 919000, 911000, 907000, 901000, 893000, 887000};
		return 48e6 / t[channel - 1];
	}
	struct Sighting { int channel; Vec3 o, d; }; // ray in the room (the head tracking's coordinates)

	std::vector<Vec3> cam_axis; // viewing direction of every camera, headset IMU frame
	double match = 0.05;        // a dot belongs to the light within this angle (rad)
	double fov = 1.13;          // a light this close to a camera's axis should be visible to it (rad)
	double memory_s = 10;       // the pattern is judged over about this long
	double min_score = 25;      // chance alone gives this once in e^25

	// One controller picture. t_us: device clock; head, R: headset IMU in the room at that moment.
	// Appends the rays to base stations whose channel is known.
	void Add(int64_t t_us, const Vec3 &head, const Mat3d &R, const std::vector<ConstellationTracker::LightObs> &obs,
	         std::vector<Sighting> *out)
	{
		if (t0_ == 0 || t_us < last_) { lights_.clear(); t0_ = t_us; }
		const double dt = last_ ? (t_us - last_) * 1e-6 : 0, t = (t_us - t0_) * 1e-6;
		last_ = t_us;
		if (dt > 2) lights_.clear();
		std::vector<Vec3> dir(obs.size());
		std::vector<int> of(obs.size(), -1);
		for (size_t i = 0; i < obs.size(); i++) {
			dir[i] = Rot(R, obs[i].d);
			double best = std::cos(match);
			for (size_t k = 0; k < lights_.size(); k++) {
				const double c = Dot(dir[i], lights_[k].d);
				if (c > best) { best = c; of[i] = (int)k; }
			}
			if (of[i] < 0 && lights_.size() < 64) {
				Light l;
				l.d = dir[i];
				of[i] = (int)lights_.size();
				lights_.push_back(l);
			}
		}
		const double keep = std::exp(-dt / memory_s);
		for (size_t k = 0; k < lights_.size(); k++) {
			Light &l = lights_[k];
			Vec3 sum{0, 0, 0};
			int n = 0;
			for (size_t i = 0; i < obs.size(); i++)
				if (of[i] == (int)k) { sum = {sum.x + dir[i].x, sum.y + dir[i].y, sum.z + dir[i].z}; n++; }
			if (n) {
				const double s = std::sqrt(Dot(sum, sum));
				l.d = {sum.x / s, sum.y / s, sum.z / s};
				l.seen = t;
			}
			if (!n && !InView(R, l.d)) continue; // looked away: says nothing about blinking
			l.n = l.n * keep + 1;
			l.on = l.on * keep + (n ? 1 : 0);
			for (int c = 0; c < kChannels; c++) {
				const double a = -6.283185307179586 * std::fmod(Hz(c + 1) * t, 1.0);
				const std::complex<double> e(std::cos(a), std::sin(a));
				l.all[c] = l.all[c] * keep + e;
				l.lit[c] = l.lit[c] * keep + (n ? e : 0.0);
			}
			Judge(l);
			if (n && l.channel && out)
				for (size_t i = 0; i < obs.size(); i++)
					if (of[i] == (int)k) {
						const Vec3 o = Rot(R, obs[i].o);
						out->push_back({l.channel, {head.x + o.x, head.y + o.y, head.z + o.z}, dir[i]});
					}
		}
		lights_.erase(std::remove_if(lights_.begin(), lights_.end(), [&](const Light &l) { return t - l.seen > 5; }), lights_.end());
	}
	// channels recognised at the moment, as bits (bit 0 = channel 1)
	uint32_t Channels() const
	{
		uint32_t m = 0;
		for (const Light &l : lights_) if (l.channel) m |= 1u << (l.channel - 1);
		return m;
	}
	int Lights() const { return (int)lights_.size(); }

private:
	struct Light {
		Vec3 d{0, 0, 0};
		double seen = 0, n = 0, on = 0;
		int channel = 0;
		std::complex<double> all[kChannels], lit[kChannels];
	};
	std::vector<Light> lights_;
	int64_t t0_ = 0, last_ = 0;

	void Judge(Light &l) const
	{
		l.channel = 0;
		const double m = l.on / l.n;
		if (l.n < 90 || m < 0.08 || m > 0.95) return;
		double first = 0, second = 0;
		int ch = 0;
		for (int c = 0; c < kChannels; c++) {
			const double s = std::norm(l.lit[c] - m * l.all[c]) / (l.n * m * (1 - m));
			if (s > first) { second = first; first = s; ch = c + 1; }
			else if (s > second) second = s;
		}
		if (first > min_score && first > 2.5 * second) l.channel = ch;
	}
	bool InView(const Mat3d &R, const Vec3 &d) const
	{
		for (const Vec3 &a : cam_axis)
			if (Dot(Rot(R, a), d) > std::cos(fov)) return true;
		return false;
	}
	static double Dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
	static Vec3 Rot(const Mat3d &m, const Vec3 &v)
	{
		return {m.m[0] * v.x + m.m[1] * v.y + m.m[2] * v.z, m.m[3] * v.x + m.m[4] * v.y + m.m[5] * v.z,
		        m.m[6] * v.x + m.m[7] * v.y + m.m[8] * v.z};
	}
};
