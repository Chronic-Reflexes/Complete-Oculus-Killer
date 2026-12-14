// Rift S USB side: wake/keepalive, proximity/screen, IMU -> 3DoF orientation.
// Protocol details follow the open-source Monado/OpenHMD Rift S driver.
#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <cstdio>

struct hid_device_;

struct Quat { double w = 1, x = 0, y = 0, z = 0; };
struct Vec3 { double x = 0, y = 0, z = 0; };

struct HeadState {
	Quat orientation;     // world from head
	Vec3 angular_vel;     // HEAD (device) frame, rad/s -- what SteamVR expects
	bool valid = false;
	bool worn = false;
};

class RiftSDevice {
public:
	using LogFn = std::function<void(const std::string &)>;
	using PoseFn = std::function<void(const HeadState &)>;
	// every rectified IMU sample: headset-clock time (ns), accel (m/s^2), gyro (rad/s), IMU frame
	using ImuFn = std::function<void(int64_t dev_ns, const float accel[3], const float gyro[3])>;
	void SetImuCallback(ImuFn fn) { imu_fn_ = std::move(fn); }
	// headset clock (us, 64-bit extended) -> host steady_clock (us), from the IMU stream
	int64_t DeviceToHostUs(int64_t dev_us) const { return dev_us + host_offset_us_.load(); }
	int64_t LastImuDeviceUs() const { return last_dev_us_.load(); }

	RiftSDevice(LogFn log, PoseFn on_pose);
	~RiftSDevice();

	bool Start();  // open HID, read config, enable headset, start thread
	void Stop();   // disable headset, stop thread, close HID
	HeadState GetState();
	void Recenter();         // zero yaw at current heading
	void SetScreen(bool on);
	void SetRecording(bool on, const std::string &path); // raw IMU + fused pose CSV

	// ---- camera tracking (SLAM) support; times are headset-clock microseconds ----
	// Orientation of our fusion at time t (from a ~2 s history). false if t is outside it.
	bool OrientationAt(int64_t t_us, Quat *q);
	// Pull the fusion toward a SLAM orientation measured at time t (world from head):
	// a fraction `gain` of the error is applied, and gyro bias is nudged by `bias_gain`.
	void SlamCorrect(int64_t t_us, const Quat &target, double gain, double bias_gain);
	// Dead-reckon the IMU point from a SLAM position/velocity at time t0 to the newest IMU
	// sample using our (SLAM-corrected) orientation and the accelerometer. Returns that time.
	int64_t PredictFrom(int64_t t0_us, Vec3 p0, Vec3 v0, Vec3 *p, Vec3 *v);

	// Strength of the accelerometer "which way is down" correction (1 = normal). Live-tunable.
	void SetGravityGain(double g) { gravity_gain_ = g; }
	// Scale applied to every gyro reading (1 = factory calibration). Live-tunable.
	void SetGyroGain(double g) { gyro_gain_ = g; }

	int panel_w = 1440, panel_h = 2560;
	// factory DeviceFromImu translation (m): where the IMU sits in the headset frame
	double device_from_imu_t[3] = {0, 0, 0};
	bool screen_follows_prox = true;

private:
	void Run();
	void HandleImuReport(const uint8_t *buf, int len);
	void HandleStatusReport(const uint8_t *buf, int len);
	bool ReadFirmwareBlock(uint8_t block, std::string &out);
	bool LoadCalibration();
	int SetFeature(const uint8_t *data, size_t len);
	void EnableHmd(bool on);
	void Log(const char *fmt, ...);

	LogFn log_;
	PoseFn on_pose_;
	hid_device_ *hmd_ = nullptr, *status_ = nullptr, *ctrl_ = nullptr;
	std::thread thread_;
	std::atomic<bool> running_{false};
	std::mutex mutex_;
	HeadState state_;

	// IMU config / calibration
	uint32_t imu_hz_ = 1000;
	float gyro_scale_ = 1, accel_scale_ = 1;
	double gyro_rect_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	double accel_rect_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	Vec3 gyro_offset_, accel_offset_;
	int prox_threshold_ = 0;

	// fusion
	Quat q_;
	Vec3 gyro_bias_;          // residual bias learned at rest
	bool have_initial_ = false;
	double still_time_ = 0;
	uint64_t samples_ = 0;
	bool prox_ = false, prox_known_ = false;
	ImuFn imu_fn_;
	std::atomic<double> gravity_gain_{1.0};
	std::atomic<double> gyro_gain_{1.0};
	bool have_ts_ = false;
	uint32_t last_ts32_ = 0;
	int64_t dev_hi_ = 0;
	std::atomic<int64_t> last_dev_us_{0};
	std::atomic<int64_t> host_offset_us_{0};
	bool have_offset_ = false;
	std::mutex rec_mutex_;
	FILE *rec_ = nullptr;
	uint64_t rec_lines_ = 0;
	// history for SLAM: orientation + gravity-free world acceleration per sample
	struct Hist { int64_t t_us; Quat q; Vec3 acc_w; };
	static constexpr size_t kHist = 2048;
	Hist hist_[kHist];
	size_t hist_n_ = 0; // total written (index = n % kHist)
	Vec3 pending_rot_;     // world-frame rotation vector to apply to q_ (from SlamCorrect)
	Vec3 pending_bias_;    // head-frame gyro bias change
	bool pending_ = false;
	int64_t last_fused_us_ = 0;
	uint64_t gap_samples_ = 0;
	double stat_alen_ = 0;
	uint64_t stat_n_ = 0, stat_ok_ = 0;
};
