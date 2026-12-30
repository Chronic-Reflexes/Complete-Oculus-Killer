// Rift S Touch controllers, reached through the headset's radio (HID interface 8 reports
// 0x67 for state, feature reports 0x12/0x0b for commands, 0x0c for the device list).
// Protocol follows Monado's rift_s driver (rift_s_radio.c / rift_s_controller.c).
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <atomic>
#include <vector>

#include "rest_detect.h"
#include "rift_s_device.h"

struct hid_device_;

struct ControllerState {
	bool online = false;      // reports seen recently
	bool calibrated = false;  // config + IMU calibration read from the controller
	uint64_t device_id = 0;
	Quat orientation;         // world from controller (controller IMU frame), gravity aligned
	Vec3 angular_vel;         // controller frame, rad/s
	uint8_t buttons = 0, fingers = 0;
	float trigger = 0, grip = 0, stick_x = 0, stick_y = 0;
	int64_t last_report_us = 0; // host steady_clock
	uint64_t imu_samples = 0;
	bool still = false;        // resting (no rotation, only gravity) for a few samples
};

class RiftSControllers {
public:
	enum { kLeft = 0, kRight = 1 };
	static constexpr uint32_t kTypeLeft = 0x13001101, kTypeRight = 0x13011101;
	using LogFn = std::function<void(const std::string &)>;

	RiftSControllers(LogFn log, std::string save_dir) : log_(std::move(log)), save_dir_(std::move(save_dir)) {}
	~RiftSControllers() { Stop(); }

	// Runs on its own thread with its own USB handles (radio commands on interface 6, controller
	// reports on interface 8), so controller traffic never delays the headset's motion sensor.
	// Start after the headset has been enabled (that switches the radio on).
	bool Start();
	void Stop();

	// accelerometer offset (controller frame, m/s^2) learned by the controller's Kalman filter;
	// used for this class's own orientation (tilt) too
	void SetAccelOffset(int side, const Vec3 &b);
	ControllerState Get(int side);
	// Raw recording for offline filter work: every IMU sample (factory-calibrated accel m/s^2,
	// gyro rad/s, host time) of both controllers into <path>; empty path stops.
	void SetRecording(const std::string &path);
	// every IMU sample (factory-calibrated accel m/s^2 and gyro rad/s, body frame), host time;
	// set before Start. Called on the controller thread.
	std::function<void(int side, int64_t host_us, const double a[3], const double g[3])> imu_cb;
	// Inertial (accelerometer-integrated) position/velocity in the controller's own world frame
	// (gravity aligned, arbitrary heading, free-running and leaky: only differences over short
	// times are meaningful). host_us: steady_clock microseconds. Returns false if no history.
	bool InertialAt(int side, int64_t host_us, Vec3 *p, Vec3 *v);
	// controller orientation at a past host time (for matching camera frames)
	bool OrientationAt(int side, int64_t host_us, Quat *q);
	// the controller's calibration JSON (LED model etc.); empty until it has been read
	std::string CalibrationJson(int side);

private:
	struct Cmd {
		uint64_t device_id;
		std::vector<uint8_t> bytes;
		std::function<void(bool ok, const uint8_t *data, int len)> cb;
	};
	struct Ctrl {
		ControllerState st;
		uint32_t type = 0;
		bool have_config = false, have_calib = false, reading_config = false, reading_calib = false;
		float accel_scale = 0, gyro_scale = 0;
		double gyro_m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, acc_m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
		Vec3 gyro_b, acc_b;
		bool ts_valid = false, have_initial = false;
		uint32_t ts32 = 0;
		uint64_t samples = 0;
		// inertial integration (controller world frame) + history for InertialAt
		int64_t dev_us = 0;          // accumulated device time
		int64_t host_off = 0;        // host_us = dev_us + host_off
		bool host_off_ok = false;
		Vec3 ip, iv;
		RestDetector rest;
		Vec3 gyro_bias, acc_bias;
		Vec3 acc_scale{1, 1, 1};
		bool acc_cal_ok = false;
		Vec3 rest_sum;
		int rest_n = 0;
		double hold_t = 0, rest_dur = 0;
		double bias_t = 0;
		uint64_t diag_n = 0, diag_still = 0;
		double diag_lin = 0, diag_g = 0;
		struct Hist { int64_t host_us; Vec3 p, v; Quat q; };
		Hist hist[1024];
		uint32_t hist_n = 0;
		// calibration JSON being read over the radio
		std::string json;
		uint32_t json_offset = 0;
		uint16_t json_len = 0;
	};

	void Run();
	void HandleReport(hid_device_ *hmd, const uint8_t *buf, int len);
	void HandleReportInner(hid_device_ *hmd, const uint8_t *buf, int len);
	struct PendingImu { int side; int64_t t; double a[3], g[3]; };
	std::vector<PendingImu> pend_imu_;
	void Poll(hid_device_ *hmd);
	void Log(const char *fmt, ...);
	hid_device_ *radio_ = nullptr, *reports_ = nullptr;
	std::thread thread_;
	std::atomic<bool> running_{false};
	void UpdateDeviceList(hid_device_ *hmd);
	Ctrl *Find(uint64_t device_id);
	void RequestConfig(Ctrl &c);
	void ReadJsonChunk(Ctrl &c, uint64_t device_id);
	void OnJsonReply(Ctrl &c, uint64_t device_id, bool ok, const uint8_t *d, int len);
	bool ParseCalibration(Ctrl &c);
	void SaveOffsets(Ctrl &c);
	void HandleImu(Ctrl &c, uint32_t ts, const int16_t a[3], const int16_t g[3]);

	LogFn log_;
	std::string save_dir_;
	std::mutex mutex_;
	FILE *rec_ = nullptr;
	Ctrl ctrl_[2];
	// device id -> type (from the radio's device list)
	struct Known { uint64_t id; uint32_t type; };
	std::vector<Known> known_;
	int64_t last_list_us_ = 0;

	std::deque<Cmd> cmds_;
	bool pending_ = false;
	int last_seq_ = -1;
	int64_t sent_us_ = 0, last_poll_us_ = 0;
};
