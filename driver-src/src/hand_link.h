// Hand tracking, driver side: pictures out to the helper process (driver/deoculus/hands/hand_service.py),
// finger joints back, and what a hand is as a controller.
//
// Bare hands take the place of the Touch controllers while both lie still: same devices, so every game's
// bindings go on working. Pinch = trigger, fist = grip. Picking a controller up ends it at once.
//
// Shared memory "deoculus_hands" (little-endian): 0 u32 magic, 4 u32 version, 8 u32 picture number (odd
// while writing), 12 u32 hands wanted, 16 i64 picture time (device clock, us), 24 u64 helper alive (ms),
// 32 u32 quit, 40 u32 helper records, 48 u64 driver alive (ms); 256 u32 result number (odd while
// writing), 264 i64 its picture's time, 272 + 288 * side: u32 found, f32 presence, trigger, grip, flags
// (1 index bent, 2 thumb down), 21 x 3 f32 joints (headset IMU frame, m); 4096: the two pictures.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#if defined(_WIN32)
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#endif

namespace hands {

struct Raw {
	bool found = false;
	float presence = 0, trigger = 0, grip = 0;
	bool index_bent = false, thumb_down = false;
	float j[21][3] = {};
};

class Link {
public:
	static constexpr size_t kImg = 640 * 480, kPics = 4096, kSize = kPics + 2 * kImg;
	~Link() { Close(); }
	bool Open()
	{
		if (m_) return true;
#if defined(_WIN32)
		h_ = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, (DWORD)kSize, "deoculus_hands");
		if (!h_) return false;
		m_ = (uint8_t *)MapViewOfFile(h_, FILE_MAP_ALL_ACCESS, 0, 0, kSize);
		if (!m_) { CloseHandle(h_); h_ = nullptr; return false; }
#else
		const int f = ::open("/dev/shm/deoculus_hands", O_CREAT | O_RDWR, 0600);
		if (f < 0 || ftruncate(f, kSize)) return false;
		m_ = (uint8_t *)mmap(nullptr, kSize, PROT_READ | PROT_WRITE, MAP_SHARED, f, 0);
		::close(f);
		if (m_ == MAP_FAILED) { m_ = nullptr; return false; }
#endif
		Put<uint32_t>(0, 0x44484F44u);
		Put<uint32_t>(4, 1);
		Put<uint32_t>(32, 0);
		Put<uint32_t>(8, Get<uint32_t>(8) & ~1u);
		seen_ = Get<uint32_t>(256);
		Alive();
		return true;
	}
	void Close()
	{
		if (!m_) return;
		Put<uint32_t>(32, 1);
#if defined(_WIN32)
		UnmapViewOfFile(m_);
		CloseHandle(h_);
		h_ = nullptr;
#else
		munmap(m_, kSize);
#endif
		m_ = nullptr;
	}
	bool Ok() const { return m_ != nullptr; }
	void Alive() { Put<uint64_t>(48, Tick()); }
	bool HelperAlive() const { const uint64_t b = Get<uint64_t>(24), t = Tick(); return b != 0 && (t < b || t - b < 3000); }
	void Want(bool on) { Put<uint32_t>(12, on ? 1 : 0); }
	bool PictureWanted() const { return HelperAlive() && (Get<uint32_t>(12) || Get<uint32_t>(40)); }
	void Picture(int64_t t_us, const uint8_t *left, const uint8_t *right)
	{
		const uint32_t n = Get<uint32_t>(8);
		Put<uint32_t>(8, n + 1);
		Fence();
		std::memcpy(m_ + kPics, left, kImg);
		std::memcpy(m_ + kPics + kImg, right, kImg);
		Put<int64_t>(16, t_us);
		Fence();
		Put<uint32_t>(8, n + 2);
	}
	// A new result: its picture's time and both hands (0 left, 1 right).
	bool Take(int64_t *t_us, Raw out[2])
	{
		const uint32_t n = Get<uint32_t>(256);
		if (n == seen_ || (n & 1)) return false;
		Fence();
		*t_us = Get<int64_t>(264);
		for (int s = 0; s < 2; s++) {
			const size_t o = 272 + 288 * (size_t)s;
			Raw &r = out[s];
			r = Raw();
			r.found = Get<uint32_t>(o) == 1;
			if (!r.found) continue;
			r.presence = Get<float>(o + 4);
			r.trigger = Get<float>(o + 8);
			r.grip = Get<float>(o + 12);
			const int f = (int)Get<float>(o + 16);
			r.index_bent = f & 1;
			r.thumb_down = (f & 2) != 0;
			std::memcpy(r.j, m_ + o + 20, sizeof(r.j));
			for (auto &p : r.j)
				for (float v : p) r.found = r.found && std::isfinite(v) && std::fabs(v) < 2;
		}
		Fence();
		if (Get<uint32_t>(256) != n) return false; // being rewritten: next time
		seen_ = n;
		return true;
	}

private:
	uint8_t *m_ = nullptr;
	uint32_t seen_ = 0;
#if defined(_WIN32)
	HANDLE h_ = nullptr;
	static uint64_t Tick() { return GetTickCount64(); }
	static void Fence() { MemoryBarrier(); }
#else
	static uint64_t Tick() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000; }
	static void Fence() { __sync_synchronize(); }
#endif
	template <class T> T Get(size_t o) const { T v; std::memcpy(&v, m_ + o, sizeof(T)); return v; }
	template <class T> void Put(size_t o, T v) { std::memcpy(m_ + o, &v, sizeof(T)); }
};

struct V { double x = 0, y = 0, z = 0; };
struct Q { double w = 1, x = 0, y = 0, z = 0; };
inline V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V operator*(V a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V Cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(V a) { return std::sqrt(Dot(a, a)); }
inline Q Mul(Q a, Q b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
	        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline V Rot(Q q, V v)
{
	const Q r = Mul(Mul(q, Q{0, v.x, v.y, v.z}), Q{q.w, -q.x, -q.y, -q.z});
	return {r.x, r.y, r.z};
}
inline Q FromAxes(V x, V y, V z)
{
	const double m[9] = {x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z}, t = m[0] + m[4] + m[8];
	Q q;
	if (t > 0) { const double s = std::sqrt(t + 1) * 2; q = {s / 4, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s}; }
	else if (m[0] > m[4] && m[0] > m[8]) { const double s = std::sqrt(1 + m[0] - m[4] - m[8]) * 2; q = {(m[7] - m[5]) / s, s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s}; }
	else if (m[4] > m[8]) { const double s = std::sqrt(1 + m[4] - m[0] - m[8]) * 2; q = {(m[2] - m[6]) / s, (m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s}; }
	else { const double s = std::sqrt(1 + m[8] - m[0] - m[4]) * 2; q = {(m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4}; }
	return q;
}

// Where a Touch controller would be if this hand held it (SteamVR's controller frame: -z ahead, y up).
// Uses the wrist and the four knuckles only, so bending the fingers doesn't turn it. In a hand that
// points straight ahead the controller's own -z looks pitch_deg up, and it sits 10 cm before the palm.
inline bool AsController(const Raw &r, int side, double pitch_deg, V *p, Q *q)
{
	const auto J = [&](int i) { return V{r.j[i][0], r.j[i][1], r.j[i][2]}; };
	const V wrist = J(0), knuckles = (J(5) + J(9) + J(13) + J(17)) * 0.25;
	V f = knuckles - wrist, up = J(5) - J(17); // ahead; from the little finger to the index finger
	if (Len(f) < 0.03 || Len(up) < 0.02) return false;
	f = f * (1 / Len(f));
	up = up - f * Dot(up, f);
	if (Len(up) < 0.015) return false;
	up = up * (1 / Len(up));
	const V back = f * -1, right = Cross(up, back);
	const double a = pitch_deg * 3.14159265358979 / 360;
	*q = Mul(FromAxes(right, up, back), Q{std::cos(a), std::sin(a), 0, 0});
	const V palm = wrist * 0.35 + knuckles * 0.65 + right * (side == 0 ? 0.02 : -0.02); // inside the closed hand
	*p = palm - Rot(*q, V{0, -0.003, 0.097});
	return true;
}

// A hand over time, in the room: smooth when still, quick when moving.
class Smooth {
public:
	bool ok = false;
	int64_t t = 0; // host us of the picture
	int64_t since = 0; // in sight without a gap since then
	V p, v;
	Q q;
	float trigger = 0, grip = 0;
	bool index_bent = false, thumb_down = false;
	void Add(int64_t t_us, V np, Q nq, const Raw &r)
	{
		const double dt = (t_us - t) * 1e-6;
		if (!ok || dt > 0.4 || dt <= 0 || Len(np - p) > 0.5) {
			p = np; q = nq; v = V{};
			trigger = r.trigger; grip = r.grip;
			since = t_us;
		} else {
			const V nv = (np - p) * (1 / dt);
			v = v + (nv - v) * Gain(3.0, dt);
			p = p + (np - p) * Gain(1.0 + 8 * Len(v), dt);
			double d = q.w * nq.w + q.x * nq.x + q.y * nq.y + q.z * nq.z;
			if (d < 0) { nq = {-nq.w, -nq.x, -nq.y, -nq.z}; d = -d; }
			const double turn = 2 * std::acos(std::min(1.0, d)) / dt, k = Gain(1.0 + 0.7 * turn, dt);
			q = {q.w + k * (nq.w - q.w), q.x + k * (nq.x - q.x), q.y + k * (nq.y - q.y), q.z + k * (nq.z - q.z)};
			const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
			q = {q.w / n, q.x / n, q.y / n, q.z / n};
			trigger += 0.6f * (r.trigger - trigger);
			grip += 0.6f * (r.grip - grip);
		}
		index_bent = r.index_bent;
		thumb_down = r.thumb_down;
		t = t_us;
		ok = true;
	}
	// The first moments of a hand coming into view are guesswork: no clicks from those.
	bool Settled() const { return ok && t - since > 400000; }
	// a little ahead, for the time the picture took to get here
	V At(int64_t now_us) const { return p + v * std::min(0.05, std::max(0.0, (now_us - t) * 1e-6)); }

private:
	static double Gain(double hz, double dt) { return 1 - std::exp(-6.2832 * hz * dt); }
};

} // namespace hands
