// Rift S USB side: wake/keepalive, proximity/screen, IMU -> 3DoF orientation.
// Protocol details follow the open-source Monado/OpenHMD Rift S driver.
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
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
	// every rectified IMU sample: headset-clock time (ns), accel (m/s^2), gyro (rad/s, learned bias
	// removed), IMU frame
	using ImuFn = std::function<void(int64_t dev_ns, const float accel[3], const float gyro[3])>;
	void SetImuCallback(ImuFn fn) { imu_fn_ = std::move(fn); }
	// Residual gyro bias (rad/s, head frame), learned while the headset is still and kept between
	// sessions. Loaded before the USB thread starts; subtracted from every sample the fusion and
	// camera tracking see. Empty path disables persistence.
	void SetGyroBiasFile(const std::string &path);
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
	void RequestScreen(bool on) { screen_req_ = on ? 1 : 2; NoteWrite(); }
	// camera recovery, done on the write thread: 1 = restart the camera stream, 2 = re-initialise the headset
	void RequestRecovery(int level) { recover_req_ = level; NoteWrite(); }
	void SetRecording(bool on, const std::string &path); // raw IMU + fused pose CSV

	// ---- camera tracking (SLAM) support; times are headset-clock microseconds ----
	// Orientation of our fusion at time t (from a ~2 s history). false if t is outside it.
	bool OrientationAt(int64_t t_us, Quat *q);
	// Heading turned according to the gyro alone (no gravity/SLAM correction, no gyro_gain),
	// accumulated since start (rad, unwrapped). For checking the gyro scale against the cameras.
	bool GyroYawAt(int64_t t_us, double *yaw);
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
	// Let camera tracking correct the head rotation (true = normal). Live-tunable for A/B tests.
	void SetSlamOrientation(bool on) { slam_orient_ = on; }
	// Camera-vs-IMU timing measured from SlamCorrect while turning: how far (ms) the camera
	// orientations sit ahead of (+) or behind (-) their timestamps; resets the sums.
	bool TakeTimingCheck(double *ms, double *turn_err_deg, int *n);
	// IMU history for the head position filter: samples newer than after_us, oldest first
	// (at most max). acc_w = gravity-free world acceleration of the chip, q = orientation,
	// w = angular velocity in the world frame (rad/s).
	struct ImuStep { int64_t t_us; Quat q; Vec3 acc_w; Vec3 w; };
	size_t HistAfter(int64_t after_us, ImuStep *out, size_t max);
	// head-tracking (SLAM) frame exposure / gain per camera (firmware camera id 0..4); sent to the
	// headset with the next camera report (at most ~10 per second)
	void SetSlamExposure(int cam, uint16_t exposure, uint8_t gain)
	{
		if (cam < 0 || cam > 4) return;
		slam_exp_[cam] = exposure;
		slam_gain_[cam] = gain;
		cam_report_dirty_ = true;
		NoteWrite();
	}
	uint16_t SlamExposure(int cam) const { return slam_exp_[cam].load(); }
	uint8_t SlamGain(int cam) const { return slam_gain_[cam].load(); }

	int panel_w = 1440, panel_h = 2560;
	// factory DeviceFromImu translation (m): where the IMU sits in the headset frame
	double device_from_imu_t[3] = {0, 0, 0};
	bool screen_follows_prox = true;

private:
	void Run();
	void WriteLoop();
	void HandleImuReport(const uint8_t *buf, int len);
	void HandleStatusReport(const uint8_t *buf, int len);
	void PollProx();
	void AcceptProx(bool worn);
	bool ReadFirmwareBlock(uint8_t block, std::string &out);
	bool LoadCalibration();
	int SetFeature(const uint8_t *data, size_t len);
	void EnableHmd(bool on);
	void SendCameraReport(bool on);
	void ApplyScreen(bool on);
	void NoteWrite();
	void Log(const char *fmt, ...);
	void LoadGyroBias();
	void SaveGyroBias();

	LogFn log_;
	PoseFn on_pose_;
	hid_device_ *hmd_ = nullptr, *hmd_write_ = nullptr, *status_ = nullptr, *ctrl_ = nullptr;
	std::thread thread_;
	std::thread write_thread_;
	std::atomic<bool> running_{false};
	std::atomic<bool> write_running_{false};
	std::mutex write_mutex_;
	std::condition_variable write_cv_;
	std::atomic<int> screen_want_{0}; // 1 = on, 2 = off; applied on the write thread
	std::atomic<bool> screen_lit_{true};
	std::atomic<bool> prox_worn_{false};
	std::atomic<bool> prox_seen_{false};
	// Raw sensor edges chatter for a few hundred ms while the headset is put on or
	// taken off. The accepted state changes only after the raw reading holds.
	std::atomic<bool> prox_raw_{false};
	std::atomic<bool> prox_raw_known_{false};
	std::atomic<int64_t> prox_raw_since_us_{0};
	std::atomic<int64_t> last_move_us_{0};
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
	std::string gyro_bias_path_;
	bool gyro_bias_loaded_ = false;
	Vec3 gyro_bias_disk_{};
	bool gyro_bias_disk_ok_ = false;
	bool bias_dirty_ = false;
	double bias_still_since_save_ = 0;
	bool have_initial_ = false;
	double still_time_ = 0;
	uint64_t samples_ = 0;
	bool prox_ = false, prox_known_ = false;
	ImuFn imu_fn_;
	std::atomic<double> gravity_gain_{1.0};
	std::atomic<double> gyro_gain_{1.0};
	std::atomic<int> recover_req_{0};
	std::atomic<int> screen_req_{0}; // 1 = on, 2 = off; applied on the USB thread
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
	// corr = all camera corrections applied up to then (so a later look-up can add the ones since);
	// w_w = world-frame angular velocity (for the camera timing check)
	struct Hist { int64_t t_us; Quat q; Vec3 acc_w; double gyro_yaw; Quat corr; Vec3 w_w; };
	Quat corr_total_{1, 0, 0, 0};
	double tim_num_ = 0, tim_den_ = 0, tim_err_ = 0;
	int tim_n_ = 0;
	std::atomic<bool> slam_orient_{true};
	static constexpr size_t kHist = 2048;
	Hist hist_[kHist];
	size_t hist_n_ = 0; // total written (index = n % kHist)
	double gyro_yaw_ = 0;
	std::atomic<uint16_t> slam_exp_[5] = {14003, 14003, 14003, 14003, 14003};
	std::atomic<uint8_t> slam_gain_[5] = {240, 240, 240, 240, 240};
	std::atomic<bool> cam_report_dirty_{false};
	std::chrono::steady_clock::time_point last_cam_report_{};
	Vec3 aw_lp_;
	bool aw_lp_ok_ = false;
	double accel_quiet_t_ = 0;
	Vec3 pending_rot_;     // world-frame rotation vector to apply to q_ (from SlamCorrect)
	Vec3 pending_bias_;    // head-frame gyro bias change
	bool pending_ = false;
	int64_t last_fused_us_ = 0;
	uint64_t gap_samples_ = 0;
	double stat_alen_ = 0;
	int64_t clk_host0_ = 0, clk_dev0_ = 0;
	uint64_t clk_samples_ = 0;
	uint64_t stat_n_ = 0, stat_ok_ = 0;
};
