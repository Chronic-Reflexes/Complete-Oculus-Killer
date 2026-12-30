#include "rift_s_device.h"

#include <hidapi.h>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace {
constexpr unsigned short kVid = 0x2833, kPid = 0x0051;
constexpr int kIntfHmd = 6, kIntfStatus = 7, kIntfCtrl = 8;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;

Quat Mul(const Quat &a, const Quat &b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
	        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat Conj(const Quat &q) { return {q.w, -q.x, -q.y, -q.z}; }
Quat Normalize(Quat q)
{
	double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
	if (n < 1e-12) return Quat{};
	q.w /= n; q.x /= n; q.y /= n; q.z /= n;
	return q;
}
Vec3 Rotate(const Quat &q, const Vec3 &v)
{
	Quat p{0, v.x, v.y, v.z};
	Quat r = Mul(Mul(q, p), Conj(q));
	return {r.x, r.y, r.z};
}
Vec3 Cross(const Vec3 &a, const Vec3 &b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double Len(const Vec3 &v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
Vec3 Mat3(const double m[9], const Vec3 &v)
{
	return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z,
	        m[6] * v.x + m[7] * v.y + m[8] * v.z};
}
Quat FromTwoVectors(Vec3 a, Vec3 b)
{
	double la = Len(a), lb = Len(b);
	a = {a.x / la, a.y / la, a.z / la};
	b = {b.x / lb, b.y / lb, b.z / lb};
	Vec3 c = Cross(a, b);
	double d = a.x * b.x + a.y * b.y + a.z * b.z;
	if (d < -0.999999) return Quat{0, 1, 0, 0}; // 180 deg about X
	return Normalize(Quat{1 + d, c.x, c.y, c.z});
}

// Tiny JSON helpers: find `key` after position `from` and parse the number / number array after it.
size_t FindKey(const std::string &j, const char *key, size_t from = 0)
{
	std::string k = std::string("\"") + key + "\"";
	return j.find(k, from);
}
bool ReadArray(const std::string &j, size_t at, double *out, int n)
{
	if (at == std::string::npos) return false;
	size_t p = j.find('[', at);
	if (p == std::string::npos) return false;
	const char *s = j.c_str() + p + 1;
	for (int i = 0; i < n; i++) {
		char *end;
		out[i] = std::strtod(s, &end);
		if (end == s) return false;
		s = end;
		while (*s == ',' || *s == ' ') s++;
	}
	return true;
}
bool ReadNumber(const std::string &j, size_t at, double &out)
{
	if (at == std::string::npos) return false;
	size_t p = j.find(':', at);
	if (p == std::string::npos) return false;
	out = std::strtod(j.c_str() + p + 1, nullptr);
	return true;
}
} // namespace

RiftSDevice::RiftSDevice(LogFn log, PoseFn on_pose) : log_(std::move(log)), on_pose_(std::move(on_pose)) {}
RiftSDevice::~RiftSDevice() { Stop(); }

void RiftSDevice::Log(const char *fmt, ...)
{
	char buf[1024];
	va_list a;
	va_start(a, fmt);
	vsnprintf(buf, sizeof(buf), fmt, a);
	va_end(a);
	if (log_) log_(std::string("[deoculus] ") + buf);
}

int RiftSDevice::SetFeature(const uint8_t *data, size_t len)
{
	// Feature reports block for several milliseconds. They go out on their own handle so the
	// IMU read thread is not stuck behind HidD_SetFeature.
	hid_device_ *h = hmd_write_ ? hmd_write_ : hmd_;
	if (!h) return -1;
	return hid_send_feature_report(h, data, len);
}

void RiftSDevice::NoteWrite()
{
	write_cv_.notify_one();
}

bool RiftSDevice::Start()
{
	if (hid_init() != 0) { Log("hid_init failed"); return false; }
	hid_device_info *list = hid_enumerate(kVid, kPid);
	std::string hmd_path;
	for (hid_device_info *d = list; d; d = d->next) {
		hid_device *h = nullptr;
		if (d->interface_number == kIntfHmd && !hmd_) {
			h = hmd_ = hid_open_path(d->path);
			if (h) hmd_path = d->path;
		} else if (d->interface_number == kIntfStatus && !status_) h = status_ = hid_open_path(d->path);
		// controllers (interface 8) are read by RiftSControllers on its own thread
		if (h) hid_set_nonblocking(h, 1);
	}
	hid_free_enumeration(list);
	if (hmd_ && !hmd_path.empty()) {
		hmd_write_ = hid_open_path(hmd_path.c_str());
		if (hmd_write_) hid_set_nonblocking(hmd_write_, 1);
		else Log("headset write handle failed; feature reports will share the IMU handle");
	}
	if (!hmd_ || !status_) {
		Log("Rift S not found or busy (hmd=%p status=%p). Close any wake script and check the USB cable.", (void *)hmd_,
		    (void *)status_);
		Stop();
		return false;
	}

	// Panel info (report 0x06) and IMU config (report 0x09)
	uint8_t buf[256] = {0x06};
	int n = hid_get_feature_report(hmd_, buf, sizeof(buf));
	if (n >= 8) {
		uint16_t v = buf[1] | (buf[2] << 8), h = buf[3] | (buf[4] << 8);
		Log("panel info: %ux%u @ %u Hz", h, v, buf[7]);
	}
	std::memset(buf, 0, sizeof(buf));
	buf[0] = 0x09;
	n = hid_get_feature_report(hmd_, buf, sizeof(buf));
	if (n >= 21) {
		std::memcpy(&imu_hz_, buf + 1, 4);
		std::memcpy(&gyro_scale_, buf + 5, 4);
		std::memcpy(&accel_scale_, buf + 9, 4);
		Log("IMU config: %u Hz gyro_scale=%f accel_scale=%f", imu_hz_, gyro_scale_, accel_scale_);
	} else {
		Log("IMU config read failed (%d)", n);
		Stop();
		return false;
	}
	if (!LoadCalibration()) Log("WARNING: firmware calibration not loaded, tracking will be less accurate");

	if (prox_threshold_ > 0) {
		uint8_t t[3] = {0x07, (uint8_t)(prox_threshold_ & 0xff), (uint8_t)(prox_threshold_ >> 8)};
		SetFeature(t, 3);
	}
	EnableHmd(true);
	SetScreen(true);
	last_move_us_ = std::chrono::duration_cast<std::chrono::microseconds>(
	                    std::chrono::steady_clock::now().time_since_epoch()).count();
	Log("headset enabled");

	running_ = true;
	write_running_ = true;
	thread_ = std::thread(&RiftSDevice::Run, this);
	write_thread_ = std::thread(&RiftSDevice::WriteLoop, this);
	return true;
}

void RiftSDevice::SetGyroBiasFile(const std::string &path)
{
	gyro_bias_path_ = path;
	LoadGyroBias();
}

void RiftSDevice::LoadGyroBias()
{
	if (gyro_bias_path_.empty()) return;
	FILE *f = std::fopen(gyro_bias_path_.c_str(), "r");
	if (!f) {
		Log("gyro bias: no saved offset yet; it will be learned while the headset sits still");
		return;
	}
	double x = 0, y = 0, z = 0;
	int n = std::fscanf(f, "%lf %lf %lf", &x, &y, &z);
	std::fclose(f);
	if (n != 3 || std::fabs(x) > 0.15 || std::fabs(y) > 0.15 || std::fabs(z) > 0.15) {
		Log("gyro bias: saved offset ignored");
		return;
	}
	gyro_bias_ = {x, y, z};
	gyro_bias_disk_ = gyro_bias_;
	gyro_bias_disk_ok_ = true;
	gyro_bias_loaded_ = true;
	Log("gyro bias: starting from saved %.4f %.4f %.4f rad/s (%.2f %.2f %.2f deg/s)", x, y, z,
	    x * 180 / kPi, y * 180 / kPi, z * 180 / kPi);
}

void RiftSDevice::SaveGyroBias()
{
	if (gyro_bias_path_.empty()) return;
	std::string tmp = gyro_bias_path_ + ".tmp";
	FILE *f = std::fopen(tmp.c_str(), "w");
	if (!f) {
		Log("gyro bias: could not write %s", tmp.c_str());
		return;
	}
	std::fprintf(f, "%.6f %.6f %.6f\n", gyro_bias_.x, gyro_bias_.y, gyro_bias_.z);
	std::fclose(f);
	std::remove(gyro_bias_path_.c_str());
	if (std::rename(tmp.c_str(), gyro_bias_path_.c_str()) != 0) {
		std::remove(tmp.c_str());
		Log("gyro bias: could not replace %s", gyro_bias_path_.c_str());
		return;
	}
	double dx = gyro_bias_.x - gyro_bias_disk_.x, dy = gyro_bias_.y - gyro_bias_disk_.y, dz = gyro_bias_.z - gyro_bias_disk_.z;
	if (!gyro_bias_disk_ok_ || std::fabs(dx) > 0.0005 || std::fabs(dy) > 0.0005 || std::fabs(dz) > 0.0005)
		Log("gyro bias saved: %.4f %.4f %.4f rad/s", gyro_bias_.x, gyro_bias_.y, gyro_bias_.z);
	gyro_bias_disk_ = gyro_bias_;
	gyro_bias_disk_ok_ = true;
	bias_dirty_ = false;
}

void RiftSDevice::Stop()
{
	SetRecording(false, "");
	if (running_.exchange(false)) {
		write_cv_.notify_all();
		if (thread_.joinable()) thread_.join();
		if (write_thread_.joinable()) write_thread_.join();
	}
	write_running_ = false;
	if (bias_dirty_ || gyro_bias_loaded_) SaveGyroBias();
	if (hmd_) {
		EnableHmd(false);
		Log("headset disabled");
	}
	if (hmd_write_ && hmd_write_ != hmd_) hid_close(hmd_write_);
	if (hmd_) hid_close(hmd_);
	if (status_) hid_close(status_);
	if (ctrl_) hid_close(ctrl_);
	hmd_ = hmd_write_ = status_ = ctrl_ = nullptr;
}

void RiftSDevice::EnableHmd(bool on)
{
	uint8_t b[2];
	b[0] = 0x14; b[1] = on ? 1 : 0; SetFeature(b, 2);       // enable device
	b[0] = 0x0A; b[1] = on ? 2 : 0; SetFeature(b, 2);       // controller radio
	if (!on) { b[0] = 0x08; b[1] = 0; SetFeature(b, 2); }   // LCD off
	b[0] = 0x02; b[1] = on ? 1 : 0; SetFeature(b, 2);       // prox sensor + IMU
	SendCameraReport(on);
}

// Camera stream on/off + exposure/gain (report 0x05). Monado and Meta both re-send this
// about once a second while running, so we do too (see Run()).
void RiftSDevice::SendCameraReport(bool on)
{
	uint8_t cam[41] = {0x05, 0x00, 0x00, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xb3, 0x36, 0xf0,
	                   0xf0, 0xf0, 0xf0, 0xf0, 0x26, 0x00, 0x40, 0xbc, 0x04, 0x00, 0x00, 0xbc, 0x04, 0x00,
	                   0x00, 0xbc, 0x04, 0x00, 0x00, 0xbc, 0x04, 0x00, 0x00, 0xbc, 0x04, 0x00, 0x00};
	cam[1] = on ? 1 : 0;
	// SLAM frame exposure (u16 at 3 + 2i) and gain (u8 at 13 + i) per camera, as in Monado's
	// rift_s_camera_report
	for (int i = 0; i < 5; i++) {
		uint16_t e = slam_exp_[i].load();
		cam[3 + 2 * i] = (uint8_t)(e & 0xff);
		cam[4 + 2 * i] = (uint8_t)(e >> 8);
		cam[13 + i] = slam_gain_[i].load();
	}
	SetFeature(cam, sizeof(cam));
}

void RiftSDevice::ApplyScreen(bool on)
{
	uint8_t b[2] = {0x08, (uint8_t)(on ? 1 : 0)};
	if (hmd_ || hmd_write_) SetFeature(b, 2);
	screen_lit_ = on;
	Log("screen %s", on ? "ON" : "OFF");
}

void RiftSDevice::SetScreen(bool on)
{
	if (write_running_) {
		screen_want_ = on ? 1 : 2;
		NoteWrite();
		return;
	}
	ApplyScreen(on);
}

bool RiftSDevice::ReadFirmwareBlock(uint8_t block, std::string &out)
{
	auto chunk = [&](uint32_t pos, uint8_t len, uint8_t *resp) -> bool {
		uint8_t req[64] = {0x4a, 0x00, block};
		std::memcpy(req + 3, &pos, 4);
		req[7] = len;
		bool send = true;
		for (int i = 0; i < 40; i++) {
			if (send && hid_send_feature_report(hmd_, req, 64) < 0) return false;
			std::memset(resp, 0, 64);
			resp[0] = 0x4a;
			if (hid_get_feature_report(hmd_, resp, 64) < 0) return false;
			if (std::memcmp(req, resp, 7) == 0) return true;
			send = resp[1] == 0x00;
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
		return false;
	};
	uint8_t resp[64];
	if (!chunk(0, 0x0C, resp)) return false;
	uint32_t len;
	std::memcpy(&len, resp + 16, 4);
	if (len < 0x0C || len == 0xFFFFFFFF || len > 1 << 20) return false;
	out.clear();
	for (uint32_t pos = 0; pos < len; pos += 56) {
		uint8_t n = (uint8_t)((len - pos) < 56 ? (len - pos) : 56);
		if (!chunk(pos + 0x0C, n, resp)) return false;
		out.append((const char *)resp + 8, n);
	}
	while (!out.empty() && out.back() == '\0') out.pop_back();
	return true;
}

bool RiftSDevice::LoadCalibration()
{
	std::string j;
	double v;
	if (ReadFirmwareBlock(0x0D, j) && ReadNumber(j, FindKey(j, "threshold"), v)) {
		prox_threshold_ = (int)v;
		Log("proximity threshold %d", prox_threshold_);
	}
	if (!ReadFirmwareBlock(0x0E, j)) { Log("IMU calibration block read failed"); return false; }
	size_t g = FindKey(j, "Gyroscope"), a = FindKey(j, "Accelerometer");
	double go[3], ao[3];
	bool ok = ReadArray(j, FindKey(j, "RectificationMatrix", g), gyro_rect_, 9) &&
	          ReadArray(j, FindKey(j, "ConstantOffset", g), go, 3) &&
	          ReadArray(j, FindKey(j, "RectificationMatrix", a), accel_rect_, 9) &&
	          ReadArray(j, FindKey(j, "OffsetAtZeroDegC", a), ao, 3);
	if (!ok) { Log("IMU calibration parse failed"); return false; }
	double dfi[16];
	if (ReadArray(j, FindKey(j, "DeviceFromImu"), dfi, 16)) {
		device_from_imu_t[0] = dfi[3]; // row-major 4x4
		device_from_imu_t[1] = dfi[7];
		device_from_imu_t[2] = dfi[11];
	}
	gyro_offset_ = {go[0], go[1], go[2]};
	accel_offset_ = {ao[0], ao[1], ao[2]};
	Log("IMU calibration loaded (gyro offset %.4f %.4f %.4f rad/s)", go[0], go[1], go[2]);
	return true;
}

void RiftSDevice::Run()
{
	uint8_t buf[256];
	while (running_) {
		bool any = false;
		int n;
		while ((n = hid_read(hmd_, buf, sizeof(buf))) > 0) { any = true; if (buf[0] == 0x65) HandleImuReport(buf, n); }
		while ((n = hid_read(status_, buf, sizeof(buf))) > 0) { any = true; if (buf[0] == 0x66) HandleStatusReport(buf, n); }

		if (!any) std::this_thread::sleep_for(std::chrono::microseconds(500));
	}
}

void RiftSDevice::WriteLoop()
{
	auto last_ka = std::chrono::steady_clock::now() - std::chrono::seconds(2);
	while (running_) {
		auto now = std::chrono::steady_clock::now();
		if (now - last_ka >= std::chrono::seconds(1)) {
			uint8_t ka[6] = {0x93, 0x01, 0xb8, 0x0b, 0x00, 0x00}; // 3000 ms timeout
			SetFeature(ka, 6);
			SendCameraReport(true);
			last_ka = now;
			last_cam_report_ = now;
		}
		// exposure changed: send it now (at most ~10 per second)
		if (cam_report_dirty_ && now - last_cam_report_ >= std::chrono::milliseconds(100)) {
			cam_report_dirty_ = false;
			SendCameraReport(true);
			last_cam_report_ = now;
		}
		PollProx();
		int screen = screen_req_.exchange(0);
		if (!screen) screen = screen_want_.exchange(0);
		if (screen) ApplyScreen(screen == 1);
		// The proximity sensor drops out for a moment, and sometimes for seconds, while the
		// headset is still on and moving. Blanking then hitches the image. Turn the panels
		// off only after the sensor says off and the headset has been still for a second.
		if (screen_follows_prox && prox_seen_.load() && !prox_worn_.load() && screen_lit_.load()) {
			int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
			if (now_us - last_move_us_.load() > 1000000) ApplyScreen(false);
		}
		int req = recover_req_.exchange(0);
		if (req == 1) {
			Log("camera watchdog: restarting the camera stream");
			SendCameraReport(false);
			std::this_thread::sleep_for(std::chrono::milliseconds(300));
			SendCameraReport(true);
		} else if (req == 2) {
			Log("camera watchdog: re-initialising the headset");
			EnableHmd(false);
			std::this_thread::sleep_for(std::chrono::milliseconds(1000));
			EnableHmd(true);
			int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
			                     std::chrono::steady_clock::now().time_since_epoch()).count();
			bool moving = now_us - last_move_us_.load() < 1000000;
			if (!screen_follows_prox || prox_worn_.load() || moving) ApplyScreen(true);
		}
		std::unique_lock<std::mutex> lk(write_mutex_);
		write_cv_.wait_for(lk, std::chrono::milliseconds(20), [&] {
			return !running_ || screen_req_.load() || screen_want_.load() || recover_req_.load();
		});
	}
}

void RiftSDevice::HandleStatusReport(const uint8_t *buf, int len)
{
	if (len < 2) return;
	bool p = buf[1] != 0;
	if (prox_raw_known_.load() && p == prox_raw_.load()) return;
	prox_raw_since_us_ = std::chrono::duration_cast<std::chrono::microseconds>(
	                         std::chrono::steady_clock::now().time_since_epoch()).count();
	prox_raw_ = p;
	prox_raw_known_ = true;
	// Accepted state is updated on the write thread, after the raw reading holds.
	NoteWrite();
}

void RiftSDevice::PollProx()
{
	if (!prox_raw_known_.load()) return;
	const bool raw = prox_raw_.load();
	if (prox_known_ && raw == prox_) return;
	// The first reading is the headset's state at startup.
	if (!prox_known_) {
		AcceptProx(raw);
		return;
	}
	const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
	                           std::chrono::steady_clock::now().time_since_epoch()).count();
	// Put-back chatter held "worn" for about 100-500 ms between "not worn" gaps.
	// 400 ms rejects those pulses. A real take-off stays off; 800 ms ignores the
	// short dropouts and still blanks soon after the headset is set down.
	const int64_t need_us = raw ? 400000 : 800000;
	if (now_us - prox_raw_since_us_.load() < need_us) return;
	AcceptProx(raw);
}

void RiftSDevice::AcceptProx(bool p)
{
	if (prox_known_ && p == prox_) return;
	prox_ = p;
	prox_known_ = true;
	prox_worn_ = p;
	prox_seen_ = true;
	Log("proximity: %s", p ? "worn" : "not worn");
	{
		std::lock_guard<std::mutex> l(mutex_);
		state_.worn = p;
	}
	// Turn the panels back on once worn has held. A "not worn" reading does not
	// blank them here; WriteLoop does that only once the headset is still.
	if (screen_follows_prox && p) {
		screen_want_ = 1;
		NoteWrite();
	}
}

void RiftSDevice::HandleImuReport(const uint8_t *buf, int len)
{
	if (len < 64) return;
	const double nominal_dt = 1.0 / (imu_hz_ ? imu_hz_ : 1000);
	// headset timestamp of the first sample (32-bit microseconds), extended to 64 bits
	uint32_t ts32;
	std::memcpy(&ts32, buf + 3, 4);
	if (have_ts_ && ts32 < last_ts32_ && (last_ts32_ - ts32) > 0x80000000u) dev_hi_ += (int64_t)1 << 32;
	last_ts32_ = ts32;
	have_ts_ = true;
	const int64_t first_us = dev_hi_ + ts32;
	const int64_t tick_us = 1000000 / (imu_hz_ ? imu_hz_ : 1000);
	{
		// host = device + offset; the smallest offset seen is the one with the least USB delay
		int64_t host_us = std::chrono::duration_cast<std::chrono::microseconds>(
		                      std::chrono::steady_clock::now().time_since_epoch()).count();
		int n_valid = 0;
		for (int i = 0; i < 3; i++)
			if (!(buf[7 + i * 15] & 0x80)) n_valid++;
		int64_t last_sample_us = first_us + (n_valid > 0 ? (n_valid - 1) * tick_us : 0);
		int64_t off = host_us - last_sample_us;
		int64_t cur = host_offset_us_.load();
		// follow lower offsets at once; creep upward slowly (~5 us/s) so clock drift can't strand it
		static thread_local uint32_t creep = 0;
		if (!have_offset_ || off < cur) cur = off;
		else if ((++creep & 63) == 0) cur += 1;
		host_offset_us_ = cur;
		have_offset_ = true;
	}
	for (int i = 0; i < 3; i++) {
		const uint8_t *s = buf + 7 + i * 15;
		if (s[0] & 0x80) break; // invalid sample (and the rest)
		int16_t ra[3], rg[3];
		std::memcpy(ra, s + 1, 6);
		std::memcpy(rg, s + 7, 6);
		Vec3 raw_g{rg[0] / gyro_scale_ * kPi / 180.0, rg[1] / gyro_scale_ * kPi / 180.0, rg[2] / gyro_scale_ * kPi / 180.0};
		Vec3 raw_a{ra[0] * kGravity / accel_scale_, ra[1] * kGravity / accel_scale_, ra[2] * kGravity / accel_scale_};
		Vec3 gm = Mat3(gyro_rect_, {raw_g.x - gyro_offset_.x, raw_g.y - gyro_offset_.y, raw_g.z - gyro_offset_.z});
		{ const double gg = gyro_gain_.load(); gm = {gm.x * gg, gm.y * gg, gm.z * gg}; } // live-tunable scale check
		Vec3 a = Mat3(accel_rect_, {raw_a.x - accel_offset_.x, raw_a.y - accel_offset_.y, raw_a.z - accel_offset_.z});
		samples_++;
		// Integrate over the real time since the previous sample (headset clock), not a fixed
		// 1 ms: samples that never reach us (dropped USB reports) would otherwise silently
		// lose that bit of rotation, so every turn would come out a little short.
		double dt = nominal_dt;
		{
			const int64_t t_now = first_us + i * tick_us;
			if (last_fused_us_ != 0) {
				int64_t d = t_now - last_fused_us_;
				if (d <= 0) continue;              // repeated / out-of-order sample
				dt = d * 1e-6;
				if (dt > 0.05) dt = nominal_dt;    // long gap (start-up, stall): don't integrate it
				if (d > tick_us + tick_us / 2) gap_samples_ += (uint64_t)(d / tick_us) - 1;
			}
			last_fused_us_ = t_now;
		}
		{
			int64_t t_us = first_us + i * tick_us;
			last_dev_us_ = t_us;
			if (imu_fn_) {
				float af[3] = {(float)a.x, (float)a.y, (float)a.z};
				float gf[3] = {(float)(gm.x - gyro_bias_.x), (float)(gm.y - gyro_bias_.y), (float)(gm.z - gyro_bias_.z)};
				imu_fn_(t_us * 1000, af, gf);
			}
		}
		double alen = Len(a);

		if (!have_initial_) {
			if (alen > 5) {
				q_ = FromTwoVectors(a, {0, 1, 0});
				have_initial_ = true;
				Log("first sample: accel (head frame) %.2f %.2f %.2f m/s^2 -- upright should be about 0 +9.8 0", a.x,
				    a.y, a.z);
			}
			continue;
		}

		Vec3 g{gm.x - gyro_bias_.x, gm.y - gyro_bias_.y, gm.z - gyro_bias_.z};
		double glen = Len(g);
		if (glen > 0.08) {
			last_move_us_ = std::chrono::duration_cast<std::chrono::microseconds>(
			                    std::chrono::steady_clock::now().time_since_epoch()).count();
		}
		bool accel_ok = std::fabs(alen - kGravity) < 1.0;
		stat_alen_ += alen; stat_n_++; if (accel_ok) stat_ok_++;
		{
			// headset clock vs PC clock (does the IMU's timestamp run at real time?)
			int64_t host = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
			if (clk_host0_ == 0) { clk_host0_ = host; clk_dev0_ = last_dev_us_; clk_samples_ = 0; }
			clk_samples_++;
		}
		if (stat_n_ >= 10 * imu_hz_) {
			int64_t host = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
			double hs = (host - clk_host0_) * 1e-6, ds = (last_dev_us_ - clk_dev0_) * 1e-6;
			Log("IMU stats (10 s): mean |accel| %.2f m/s^2, gravity correction active %.0f%%, learned gyro bias %.4f %.4f %.4f, missing samples %llu",
			    stat_alen_ / stat_n_, 100.0 * stat_ok_ / stat_n_, gyro_bias_.x, gyro_bias_.y, gyro_bias_.z,
			    (unsigned long long)gap_samples_);
			if (hs > 5)
				Log("IMU clock check: %.1f s on the PC = %.3f s on the headset clock (ratio %.5f), %.1f samples per PC second",
				    hs, ds, ds / hs, clk_samples_ / hs);
			gap_samples_ = 0;
			stat_alen_ = 0; stat_n_ = stat_ok_ = 0;
		}

		// learn residual gyro bias while the headset is resting
		if (accel_ok && glen < 0.03) {
			still_time_ += dt;
			if (still_time_ > 1.0) {
				const double k = 0.0005;
				gyro_bias_.x += k * g.x; gyro_bias_.y += k * g.y; gyro_bias_.z += k * g.z;
				bias_dirty_ = true;
				bias_still_since_save_ += dt;
				if (bias_still_since_save_ > 5.0) {
					SaveGyroBias();
					bias_still_since_save_ = 0;
				}
			}
		} else {
			still_time_ = 0;
		}

		// gyro-only heading (raw scale, gyro_gain removed) for the camera scale check
		{
			const double gg = gyro_gain_.load();
			Vec3 gw = Rotate(q_, {g.x / gg, g.y / gg, g.z / gg});
			gyro_yaw_ += gw.y * dt;
		}

		// gravity correction (Mahony-style), stronger for the first 2 seconds
		// While the head turns, the accelerometer also feels the turn itself (the IMU sits ~7 cm in
		// front of the headset origin and further from the neck), which would tilt "down" slightly.
		// So after start-up the correction is only applied while the head is fairly steady.
		const bool settling = samples_ < 2 * imu_hz_;
		// A lean that stops sharply is a sideways acceleration: it barely changes |a| (1 m/s^2
		// sideways adds 0.05), so the |a| test alone lets it through and the correction tilts the
		// view toward the false "down" (~1 deg), then back. So also: skip while the world-frame
		// accelerometer reading is changing (head speeding up / slowing down), and give large
		// apparent tilt errors little weight (real drift is small and slow).
		Vec3 aw_now = Rotate(q_, a);
		if (!aw_lp_ok_) { aw_lp_ = aw_now; aw_lp_ok_ = true; }
		{
			double k = dt / (0.3 + dt);
			aw_lp_ = {aw_lp_.x + k * (aw_now.x - aw_lp_.x), aw_lp_.y + k * (aw_now.y - aw_lp_.y), aw_lp_.z + k * (aw_now.z - aw_lp_.z)};
		}
		Vec3 dev{aw_now.x - aw_lp_.x, aw_now.y - aw_lp_.y, aw_now.z - aw_lp_.z};
		if (Len(dev) > 0.15) accel_quiet_t_ = 0; else accel_quiet_t_ += dt;
		const bool steady = std::fabs(alen - kGravity) < 0.3 && glen < 0.5 && accel_quiet_t_ > 0.1;
		if (accel_ok && (settling || steady)) {
			Vec3 up_body = Rotate(Conj(q_), {0, 1, 0});
			Vec3 an{a.x / alen, a.y / alen, a.z / alen};
			Vec3 e = Cross(an, up_body);
			double kp = settling ? 5.0 : 0.3 * gravity_gain_.load();
			if (!settling) {
				double ea = Len(e); // ~ tilt error (rad)
				kp /= 1 + (ea / 0.02) * (ea / 0.02);
			}
			g.x += kp * e.x; g.y += kp * e.y; g.z += kp * e.z;
		}

		// integrate body-frame angular velocity
		double ang = Len(g) * dt;
		if (ang > 1e-12) {
			double s2 = std::sin(ang / 2) / Len(g);
			Quat dq{std::cos(ang / 2), g.x * s2, g.y * s2, g.z * s2};
			q_ = Normalize(Mul(q_, dq));
		}
		{
			std::lock_guard<std::mutex> rl(rec_mutex_);
			if (rec_ && rec_lines_ < 120000) { // at most ~2 minutes at 1 kHz
				long long t_us = std::chrono::duration_cast<std::chrono::microseconds>(
				                     std::chrono::steady_clock::now().time_since_epoch()).count();
				std::fprintf(rec_, "%lld,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.7f,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f,%d\n", t_us, gm.x,
				             gm.y, gm.z, a.x, a.y, a.z, q_.w, q_.x, q_.y, q_.z, gyro_bias_.x, gyro_bias_.y,
				             gyro_bias_.z, accel_ok ? 1 : 0);
				rec_lines_++;
			}
		}
		std::lock_guard<std::mutex> l(mutex_);
		if (pending_) {
			double ang = Len(pending_rot_);
			if (ang > 1e-12) {
				double s2 = std::sin(ang / 2) / ang;
				Quat dq{std::cos(ang / 2), pending_rot_.x * s2, pending_rot_.y * s2, pending_rot_.z * s2};
				q_ = Normalize(Mul(dq, q_));
				corr_total_ = Normalize(Mul(dq, corr_total_));
			}
			if (pending_bias_.x != 0 || pending_bias_.y != 0 || pending_bias_.z != 0) bias_dirty_ = true;
			gyro_bias_.x += pending_bias_.x; gyro_bias_.y += pending_bias_.y; gyro_bias_.z += pending_bias_.z;
			pending_rot_ = {}; pending_bias_ = {};
			pending_ = false;
		}
		{
			Vec3 aw = Rotate(q_, a);
			Hist &h = hist_[hist_n_ % kHist];
			h.t_us = first_us + i * tick_us;
			h.q = q_;
			h.acc_w = {aw.x, aw.y - kGravity, aw.z};
			h.gyro_yaw = gyro_yaw_;
			h.corr = corr_total_;
			h.w_w = Rotate(q_, {gm.x - gyro_bias_.x, gm.y - gyro_bias_.y, gm.z - gyro_bias_.z});
			hist_n_++;
		}
		state_.orientation = q_;
		state_.angular_vel = {gm.x - gyro_bias_.x, gm.y - gyro_bias_.y, gm.z - gyro_bias_.z}; // head frame
		state_.valid = true;
	}
	if (on_pose_ && have_initial_) on_pose_(GetState());
}

void RiftSDevice::SetRecording(bool on, const std::string &path)
{
	std::lock_guard<std::mutex> l(rec_mutex_);
	if (on && !rec_) {
		rec_ = std::fopen(path.c_str(), "w");
		rec_lines_ = 0;
		if (rec_) {
			std::fprintf(rec_, "t_us,gx,gy,gz,ax,ay,az,qw,qx,qy,qz,bias_x,bias_y,bias_z,accel_ok\n");
			Log("IMU recording started: %s", path.c_str());
		} else {
			Log("IMU recording: could not open %s", path.c_str());
		}
	} else if (!on && rec_) {
		std::fclose(rec_);
		rec_ = nullptr;
		Log("IMU recording stopped (%llu samples)", (unsigned long long)rec_lines_);
	}
}

bool RiftSDevice::OrientationAt(int64_t t_us, Quat *q)
{
	std::lock_guard<std::mutex> l(mutex_);
	if (hist_n_ == 0) return false;
	size_t newest = hist_n_ - 1, count = hist_n_ < kHist ? hist_n_ : kHist;
	for (size_t k = 0; k < count; k++) {
		const Hist &h = hist_[(newest - k) % kHist];
		if (h.t_us <= t_us) {
			if (k == 0 && t_us - h.t_us > 5000) return false; // newer than our history
			*q = h.q;
			return true;
		}
	}
	return false;
}

bool RiftSDevice::GyroYawAt(int64_t t_us, double *yaw)
{
	std::lock_guard<std::mutex> l(mutex_);
	if (hist_n_ == 0) return false;
	size_t newest = hist_n_ - 1, count = hist_n_ < kHist ? hist_n_ : kHist;
	for (size_t k = 0; k < count; k++) {
		const Hist &h = hist_[(newest - k) % kHist];
		if (h.t_us <= t_us) {
			if (k == 0 && t_us - h.t_us > 5000) return false;
			*yaw = h.gyro_yaw;
			return true;
		}
	}
	return false;
}

void RiftSDevice::SlamCorrect(int64_t t_us, const Quat &target, double gain, double bias_gain)
{
	// our orientation at time t, plus the corrections applied since then: Basalt's poses arrive
	// ~70 ms late, so 2-3 earlier corrections are already in q_ but not in the history entry for t.
	// Comparing against the bare history entry counted the same error again with every pose
	// (the effective gain was several times the intended one -> over-correction, then back).
	Quat past;
	Vec3 w_w;
	{
		std::lock_guard<std::mutex> l(mutex_);
		if (hist_n_ == 0) return;
		size_t newest = hist_n_ - 1, count = hist_n_ < kHist ? hist_n_ : kHist;
		bool found = false;
		for (size_t k = 0; k < count; k++) {
			const Hist &h = hist_[(newest - k) % kHist];
			if (h.t_us <= t_us) {
				if (k == 0 && t_us - h.t_us > 5000) return;
				past = Normalize(Mul(Mul(corr_total_, Conj(h.corr)), h.q));
				w_w = h.w_w;
				found = true;
				break;
			}
		}
		if (!found) return;
	}
	Quat err = Normalize(Mul(target, Conj(past))); // world-frame error at time t
	if (err.w < 0) err = {-err.w, -err.x, -err.y, -err.z};
	double vlen = std::sqrt(err.x * err.x + err.y * err.y + err.z * err.z);
	double ang = 2 * std::atan2(vlen, err.w);
	if (vlen < 1e-12) return;
	Vec3 rv{err.x / vlen * ang, err.y / vlen * ang, err.z / vlen * ang};
	std::lock_guard<std::mutex> l(mutex_);
	// timing check: if the camera pose really belongs to t + d, then while turning err ~ w * d
	{
		double wl = Len(w_w);
		if (wl > 0.7 && ang < 0.2) { // turning faster than ~40 deg/s
			tim_num_ += rv.x * w_w.x + rv.y * w_w.y + rv.z * w_w.z;
			tim_den_ += wl * wl;
			tim_err_ += ang;
			tim_n_++;
		}
	}
	if (!slam_orient_.load()) return;
	// big error (first fix, or SLAM re-initialised): snap instead of easing in
	double g = ang > 0.35 ? 1.0 : gain;
	pending_rot_ = {pending_rot_.x + rv.x * g, pending_rot_.y + rv.y * g, pending_rot_.z + rv.z * g};
	if (ang <= 0.35) {
		// error in head frame -> the gyro under-reported that rotation -> lower its bias
		Vec3 rb = Rotate(Conj(q_), rv);
		pending_bias_ = {pending_bias_.x - bias_gain * rb.x, pending_bias_.y - bias_gain * rb.y,
		                 pending_bias_.z - bias_gain * rb.z};
	}
	pending_ = true;
}

size_t RiftSDevice::HistAfter(int64_t after_us, ImuStep *out, size_t max)
{
	std::lock_guard<std::mutex> l(mutex_);
	if (hist_n_ == 0 || max == 0) return 0;
	const size_t newest = hist_n_ - 1, count = hist_n_ < kHist ? hist_n_ : kHist;
	// how many of the newest samples are after after_us
	size_t k = 0;
	while (k < count && hist_[(newest - k) % kHist].t_us > after_us) k++;
	// k samples qualify: indices newest-k+1 .. newest; take the oldest `max` of them
	size_t n = k < max ? k : max, o = 0;
	for (size_t i = 0; i < n; i++) {
		const Hist &h = hist_[(newest - (k - 1) + i) % kHist];
		out[o++] = {h.t_us, h.q, h.acc_w, h.w_w};
	}
	return o;
}

bool RiftSDevice::TakeTimingCheck(double *ms, double *turn_err_deg, int *n)
{
	std::lock_guard<std::mutex> l(mutex_);
	*n = tim_n_;
	bool ok = tim_n_ > 0 && tim_den_ > 0;
	if (ok) {
		*ms = 1000.0 * tim_num_ / tim_den_;
		*turn_err_deg = tim_err_ / tim_n_ * 57.29578;
	}
	tim_num_ = tim_den_ = tim_err_ = 0;
	tim_n_ = 0;
	return ok;
}

int64_t RiftSDevice::PredictFrom(int64_t t0_us, Vec3 p0, Vec3 v0, Vec3 *p, Vec3 *v)
{
	std::lock_guard<std::mutex> l(mutex_);
	*p = p0;
	*v = v0;
	if (hist_n_ == 0) return t0_us;
	size_t newest = hist_n_ - 1, count = hist_n_ < kHist ? hist_n_ : kHist;
	// find the oldest sample after t0
	size_t k = 0;
	while (k + 1 < count && hist_[(newest - (k + 1)) % kHist].t_us > t0_us) k++;
	int64_t t = t0_us;
	for (;; k--) {
		const Hist &h = hist_[(newest - k) % kHist];
		if (h.t_us > t) {
			double dt = (h.t_us - t) * 1e-6;
			if (dt > 0.01) dt = 0.01;
			p->x += v->x * dt + 0.5 * h.acc_w.x * dt * dt;
			p->y += v->y * dt + 0.5 * h.acc_w.y * dt * dt;
			p->z += v->z * dt + 0.5 * h.acc_w.z * dt * dt;
			v->x += h.acc_w.x * dt;
			v->y += h.acc_w.y * dt;
			v->z += h.acc_w.z * dt;
			t = h.t_us;
		}
		if (k == 0) break;
	}
	return t;
}

HeadState RiftSDevice::GetState()
{
	std::lock_guard<std::mutex> l(mutex_);
	return state_;
}

void RiftSDevice::Recenter()
{
	std::lock_guard<std::mutex> l(mutex_);
	Vec3 fwd = Rotate(q_, {0, 0, -1});
	double yaw = std::atan2(-fwd.x, -fwd.z);
	Quat undo{std::cos(-yaw / 2), 0, std::sin(-yaw / 2), 0};
	q_ = Normalize(Mul(undo, q_));
}
