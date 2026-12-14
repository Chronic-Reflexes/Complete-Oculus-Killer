#include "rift_s_controllers.h"

#include <hidapi.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.80665;

int64_t NowUs()
{
	return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch())
	    .count();
}
Quat QMul(const Quat &a, const Quat &b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
	        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
Quat QNorm(Quat q)
{
	double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
	if (n < 1e-12) return Quat{};
	return {q.w / n, q.x / n, q.y / n, q.z / n};
}
Vec3 QRot(const Quat &q, const Vec3 &v)
{
	Quat r = QMul(QMul(q, Quat{0, v.x, v.y, v.z}), Quat{q.w, -q.x, -q.y, -q.z});
	return {r.x, r.y, r.z};
}
double Len(const Vec3 &v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
Vec3 Cross(const Vec3 &a, const Vec3 &b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
Vec3 M3(const double m[9], const Vec3 &v)
{
	return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z};
}
Quat FromTo(Vec3 a, Vec3 b)
{
	double la = Len(a), lb = Len(b);
	a = {a.x / la, a.y / la, a.z / la};
	b = {b.x / lb, b.y / lb, b.z / lb};
	Vec3 c = Cross(a, b);
	double d = a.x * b.x + a.y * b.y + a.z * b.z;
	if (d < -0.999999) return Quat{0, 1, 0, 0};
	return QNorm(Quat{1 + d, c.x, c.y, c.z});
}
// numbers in the [...] after "key" at the top level of the JSON text
bool JsonArray(const std::string &j, const char *key, double *out, int n)
{
	size_t p = j.find(std::string("\"") + key + "\"");
	if (p == std::string::npos) return false;
	p = j.find('[', p);
	if (p == std::string::npos) return false;
	const char *s = j.c_str() + p + 1;
	for (int i = 0; i < n; i++) {
		while (*s == ' ' || *s == ',' || *s == '[' || *s == '\n' || *s == '\r' || *s == '\t') s++;
		char *e;
		out[i] = std::strtod(s, &e);
		if (e == s) return false;
		s = e;
	}
	return true;
}
} // namespace

bool RiftSControllers::Start()
{
	if (running_) return true;
	hid_device_info *list = hid_enumerate(0x2833, 0x0051);
	for (hid_device_info *d = list; d; d = d->next) {
		if (d->interface_number == 6 && !radio_) radio_ = hid_open_path(d->path);
		else if (d->interface_number == 8 && !reports_) reports_ = hid_open_path(d->path);
	}
	hid_free_enumeration(list);
	if (!radio_ || !reports_) {
		Log("could not open the controller interfaces (radio=%p reports=%p) - controllers off", (void *)radio_,
		    (void *)reports_);
		Stop();
		return false;
	}
	running_ = true;
	thread_ = std::thread(&RiftSControllers::Run, this);
	return true;
}

void RiftSControllers::Stop()
{
	running_ = false;
	if (thread_.joinable()) thread_.join();
	if (radio_) hid_close(radio_);
	if (reports_) hid_close(reports_);
	radio_ = reports_ = nullptr;
}

void RiftSControllers::Run()
{
	uint8_t buf[256];
	while (running_) {
		int n = hid_read_timeout(reports_, buf, sizeof(buf), 2); // wait up to 2 ms for a report
		if (n < 0) {
			Log("controller interface read error - controllers stopped");
			break;
		}
		while (n > 0) {
			if (buf[0] == 0x67) HandleReport(radio_, buf, n);
			n = hid_read_timeout(reports_, buf, sizeof(buf), 0);
		}
		Poll(radio_);
	}
}

void RiftSControllers::Log(const char *fmt, ...)
{
	char buf[1024];
	va_list a;
	va_start(a, fmt);
	vsnprintf(buf, sizeof(buf), fmt, a);
	va_end(a);
	if (log_) log_(std::string("[deoculus ctrl] ") + buf);
}

ControllerState RiftSControllers::Get(int side)
{
	std::lock_guard<std::mutex> l(mutex_);
	ControllerState s = ctrl_[side].st;
	s.online = s.last_report_us && NowUs() - s.last_report_us < 2000000;
	return s;
}

void RiftSControllers::UpdateDeviceList(hid_device_ *hmd)
{
	int64_t now = NowUs();
	if (now - last_list_us_ < 500000) return;
	last_list_us_ = now;
	uint8_t buf[200] = {0x0c};
	int res = hid_get_feature_report(hmd, buf, sizeof(buf));
	if (res < 3) return;
	int n = (res - 3) / 28;
	if (n > buf[2]) n = buf[2];
	for (int i = 0; i < n && i < 7; i++) {
		uint64_t id;
		uint32_t type;
		std::memcpy(&id, buf + 3 + i * 28, 8);
		std::memcpy(&type, buf + 3 + i * 28 + 8, 4);
		bool found = false;
		for (auto &k : known_)
			if (k.id == id) { found = true; if (k.type != type) k.type = type; }
		if (!found) {
			known_.push_back({id, type});
			Log("radio device type 0x%08x (%s)", type,
			    type == kTypeLeft ? "left controller" : type == kTypeRight ? "right controller" : "unknown");
		}
	}
}

RiftSControllers::Ctrl *RiftSControllers::Find(uint64_t id)
{
	for (auto &k : known_) {
		if (k.id != id) continue;
		if (k.type == kTypeLeft) return &ctrl_[kLeft];
		if (k.type == kTypeRight) return &ctrl_[kRight];
		return nullptr;
	}
	return nullptr;
}

void RiftSControllers::HandleReport(hid_device_ *hmd, const uint8_t *buf, int len)
{
	if (len < 62 || buf[0] != 0x67) return;
	uint64_t id;
	std::memcpy(&id, buf + 1, 8);
	if (id == 0) return;
	int data_len = buf[9];
	if (data_len < 4) return;
	Ctrl *c = Find(id);
	if (!c) {
		UpdateDeviceList(hmd);
		c = Find(id);
		if (!c) return;
	}
	std::lock_guard<std::mutex> l(mutex_);
	if (c->st.device_id != id) {
		c->st.device_id = id;
		c->have_config = c->have_calib = c->reading_config = c->reading_calib = false;
		Log("%s controller connected", c == &ctrl_[kLeft] ? "left" : "right");
	}
	if (!c->have_config && !c->reading_config) RequestConfig(*c);
	if (!c->have_calib && !c->reading_calib) {
		c->reading_calib = true;
		c->json.clear();
		c->json_offset = 0;
		c->json_len = 0;
		ReadJsonChunk(*c, id);
	}

	const uint8_t *p = buf + 10;
	int avail = data_len;
	if (avail > len - 10) avail = len - 10;
	p += 4; // flags + 3 log chars
	avail -= 4;
	bool controls = false;
	while (avail > 1) {
		uint8_t bid = p[0];
		int sz = 0;
		switch (bid) {
		case 0x08: case 0x0c: case 0x0d: case 0x0e: sz = 2; break;
		case 0x1b: sz = 4; break;
		case 0x22: sz = 5; break;
		case 0x27: sz = 5; break;
		case 0x91: sz = 19; break;
		default: break;
		}
		if (!sz || avail < sz) break;
		switch (bid) {
		case 0x0c: c->st.buttons = p[1]; controls = true; break;
		case 0x0d: c->st.fingers = p[1]; controls = true; break;
		case 0x1b: {
			uint16_t trig = (uint16_t)((p[2] & 0x0f) << 8 | p[1]);
			uint16_t grip = (uint16_t)((p[2] & 0xf0) >> 4 | (p[3] << 4));
			c->st.trigger = 1.0f - trig / 4096.0f;
			c->st.grip = 1.0f - grip / 4096.0f;
			controls = true;
			break;
		}
		case 0x22: {
			int16_t x, y;
			std::memcpy(&x, p + 1, 2);
			std::memcpy(&y, p + 3, 2);
			c->st.stick_x = x / 32768.0f;
			c->st.stick_y = y / 32768.0f;
			controls = true;
			break;
		}
		case 0x91: {
			uint32_t ts;
			int16_t a[3], g[3];
			std::memcpy(&ts, p + 1, 4);
			std::memcpy(a, p + 7, 6);
			std::memcpy(g, p + 13, 6);
			HandleImu(*c, ts, a, g);
			break;
		}
		default: break;
		}
		p += sz;
		avail -= sz;
	}
	(void)controls;
	c->st.last_report_us = NowUs();
}

void RiftSControllers::HandleImu(Ctrl &c, uint32_t ts, const int16_t ra[3], const int16_t rg[3])
{
	double dt = 0.002;
	if (c.ts_valid) {
		uint32_t d = ts - c.ts32;
		if (d == 0 || d > 2147483648u) return; // repeated sample
		dt = d * 1e-6;
		if (dt > 0.05) dt = 0.05;
	}
	c.ts_valid = true;
	c.ts32 = ts;
	if (!c.have_config || !c.have_calib) return;
	c.st.calibrated = true;

	Vec3 g{rg[0] * c.gyro_scale * kPi / 180.0, rg[1] * c.gyro_scale * kPi / 180.0, rg[2] * c.gyro_scale * kPi / 180.0};
	Vec3 a{ra[0] * c.accel_scale * kG, ra[1] * c.accel_scale * kG, ra[2] * c.accel_scale * kG};
	a = M3(c.acc_m, {a.x - c.acc_b.x, a.y - c.acc_b.y, a.z - c.acc_b.z});
	g = M3(c.gyro_m, {g.x - c.gyro_b.x, g.y - c.gyro_b.y, g.z - c.gyro_b.z});
	c.samples++;
	c.st.imu_samples = c.samples;
	double alen = Len(a);
	if (!c.have_initial) {
		if (alen > 5) {
			c.st.orientation = FromTo(a, {0, 1, 0});
			c.have_initial = true;
		}
		return;
	}
	Vec3 w = g;
	if (std::fabs(alen - kG) < 1.0) { // gravity correction
		Quat q = c.st.orientation;
		Vec3 up = QRot(Quat{q.w, -q.x, -q.y, -q.z}, {0, 1, 0});
		Vec3 e = Cross({a.x / alen, a.y / alen, a.z / alen}, up);
		double kp = c.samples < 1000 ? 5.0 : 0.6;
		w = {w.x + kp * e.x, w.y + kp * e.y, w.z + kp * e.z};
	}
	double ang = Len(w) * dt;
	if (ang > 1e-12) {
		double s2 = std::sin(ang / 2) / Len(w);
		c.st.orientation = QNorm(QMul(c.st.orientation, Quat{std::cos(ang / 2), w.x * s2, w.y * s2, w.z * s2}));
	}
	c.st.angular_vel = g;
}

// ---------------- radio commands ----------------

void RiftSControllers::RequestConfig(Ctrl &c)
{
	c.reading_config = true;
	Ctrl *cp = &c;
	cmds_.push_back({c.st.device_id, {0x32, 0x20, 0xe8, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
	                 [this, cp](bool ok, const uint8_t *d, int len) {
		                 cp->reading_config = false;
		                 // reply: 4 bytes, payload length, then the payload (Monado rift_s_controller.c)
		                 if (!ok || len < 5 || d[4] < 16 || len < 5 + 16) {
			                 Log("could not read controller config (len %d)", len);
			                 return;
		                 }
		                 std::memcpy(&cp->accel_scale, d + 5 + 8, 4);
		                 std::memcpy(&cp->gyro_scale, d + 5 + 12, 4);
		                 cp->have_config = true;
		                 Log("%s controller config: accel_scale %g gyro_scale %g", cp == &ctrl_[kLeft] ? "left" : "right",
		                     cp->accel_scale, cp->gyro_scale);
	                 }});
}

void RiftSControllers::ReadJsonChunk(Ctrl &c, uint64_t id)
{
	uint8_t len = 0x20;
	if (c.json_offset != 0) {
		uint32_t remain = c.json_len - (uint32_t)c.json.size();
		if (remain < len) len = (uint8_t)remain;
	}
	uint32_t off = c.json_offset;
	std::vector<uint8_t> b = {0x2b, 0x20, 0xe8, 0x03, (uint8_t)off, (uint8_t)(off >> 8), (uint8_t)(off >> 16),
	                          (uint8_t)(off >> 24), len, 0x00};
	Ctrl *cp = &c;
	cmds_.push_back({id, b, [this, cp, id](bool ok, const uint8_t *d, int n) { OnJsonReply(*cp, id, ok, d, n); }});
	c.json_offset += (c.json_offset == 0) ? 0 : len; // first read is the header, offset advances to 4 below
}

void RiftSControllers::OnJsonReply(Ctrl &c, uint64_t id, bool ok, const uint8_t *d, int n)
{
	if (!ok || n < 5) {
		c.reading_calib = false;
		Log("controller calibration read failed");
		return;
	}
	int reply_len = d[4];
	d += 5;
	if (c.json_len == 0) {
		if (reply_len < 4) { c.reading_calib = false; return; }
		uint16_t type = (uint16_t)(d[1] << 8 | d[0]);
		uint16_t blen = (uint16_t)(d[3] << 8 | d[2]);
		if (type != 1 || blen == 0 || blen > 16384) {
			c.reading_calib = false;
			Log("unexpected controller calibration header (type %u len %u)", type, blen);
			return;
		}
		c.json_len = blen;
		c.json_offset = 4;
	} else {
		int remain = c.json_len - (int)c.json.size();
		if (reply_len > remain) reply_len = remain;
		if (reply_len > n - 5) reply_len = n - 5;
		c.json.append((const char *)d, (size_t)reply_len);
	}
	if (c.json.size() >= c.json_len) {
		c.reading_calib = false;
		if (ParseCalibration(c)) {
			c.have_calib = true;
			bool left = &c == &ctrl_[kLeft];
			// keep the controller's calibration (LED model) for constellation tracking later
			std::ofstream(save_dir_ + (left ? "\\controller_left_calibration.json" : "\\controller_right_calibration.json"))
			    << c.json;
			Log("%s controller calibration read (%zu bytes)", left ? "left" : "right", c.json.size());
		} else {
			Log("could not parse controller calibration");
		}
		return;
	}
	ReadJsonChunk(c, id);
}

bool RiftSControllers::ParseCalibration(Ctrl &c)
{
	double gb[3], ab[3];
	if (!JsonArray(c.json, "gyro_m", c.gyro_m, 9) || !JsonArray(c.json, "gyro_b", gb, 3) ||
	    !JsonArray(c.json, "acc_m", c.acc_m, 9) || !JsonArray(c.json, "acc_b", ab, 3))
		return false;
	c.gyro_b = {gb[0], gb[1], gb[2]};
	c.acc_b = {ab[0], ab[1], ab[2]};
	return true;
}

void RiftSControllers::Poll(hid_device_ *hmd)
{
	std::lock_guard<std::mutex> l(mutex_);
	if (cmds_.empty()) return;
	int64_t now = NowUs();
	if (!pending_) {
		Cmd &c = cmds_.front();
		uint8_t pkt[61] = {0x12};
		std::memcpy(pkt + 1, &c.device_id, 8);
		std::memcpy(pkt + 9, c.bytes.data(), c.bytes.size() < 52 ? c.bytes.size() : 52);
		hid_send_feature_report(hmd, pkt, sizeof(pkt));
		pending_ = true;
		sent_us_ = now;
		last_poll_us_ = 0;
		return;
	}
	if (now - last_poll_us_ < 2000) return; // poll the radio at most every 2 ms
	last_poll_us_ = now;
	uint8_t r[200] = {0x0b};
	int ret = hid_get_feature_report(hmd, r, sizeof(r));
	if (ret < 4) return;
	uint8_t seq = r[1], busy = r[2];
	if (busy != 0 || seq == last_seq_) {
		if (busy) last_seq_ = seq;
		if (now - sent_us_ > 2000000) { // give up on this command
			Cmd c = std::move(cmds_.front());
			cmds_.pop_front();
			pending_ = false;
			if (c.cb) c.cb(false, nullptr, 0);
		}
		return;
	}
	last_seq_ = seq;
	pending_ = false;
	Cmd c = std::move(cmds_.front());
	cmds_.pop_front();
	if (c.cb) c.cb(true, r + 3, ret - 3); // may queue the next command
}
