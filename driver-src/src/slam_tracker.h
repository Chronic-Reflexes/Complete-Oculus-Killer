// Loads basalt.dll (Monado's Basalt fork, built by 15-build-basalt.ps1) at runtime and
// talks to it through the VIT C interface: push IMU samples and camera images, pop poses.
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <thread>
#include <vector>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

#include "vit_interface.h"

struct SlamPose {
	int64_t t_ns = 0;          // headset clock
	float p[3] = {0, 0, 0};    // Basalt world (z up), IMU position
	float q[4] = {0, 0, 0, 1}; // x, y, z, w
	float v[3] = {0, 0, 0};
	uint32_t nfeat[5] = {0, 0, 0, 0, 0}; // landmarks Basalt used on this pose, per camera
	bool valid = false;
};

class SlamTracker {
public:
	using LogFn = std::function<void(const std::string &)>;
	explicit SlamTracker(LogFn log) : log_(std::move(log)) {}
	~SlamTracker() { Stop(); }

	// driver_root: folder with driver.vrdrivermanifest; basalt.dll is in bin\win64, configs in slam\.
	bool Start(const std::string &driver_root, uint32_t cam_count);
	// Basalt prints errors to stdout/stderr; inside SteamVR those go nowhere, so send them to a file.
	void SetConsoleLog(const std::string &path) { console_log_ = path; }
	void Stop();
	bool Running() const { return tracker_ != nullptr; }
	uint32_t CamCount() const { return cam_count_; }

	void PushImu(int64_t t_ns, const float accel[3], const float gyro[3]);
	// images[i] is cam i in calibration order; all share one timestamp
	void PushFrames(int64_t t_ns, const uint8_t *const *images, int width, int height, int stride);
	// Drain finished poses; returns the newest one (valid = false if none yet)
	SlamPose Poll();

	std::atomic<uint64_t> imu_pushed{0}, frames_pushed{0}, poses_out{0}, frames_dropped{0}, imu_dropped{0};
	// How long the last complete frame set spent inside Basalt's push, and the worst in the recent window.
	std::atomic<uint64_t> feed_us{0}, feed_us_max{0};
	std::atomic<uint64_t> frames_out_of_order{0}; // frames refused: not newer than the last one

private:
	void Log(const char *fmt, ...);
	LogFn log_;
	std::string console_log_;
	void *dll_ = nullptr;
	vit_tracker_t *tracker_ = nullptr;
	uint32_t cam_count_ = 0;
	std::mutex push_mutex_; // VIT expects IMU and image pushes to be ordered; serialize them
	SlamPose latest_;
	int64_t last_frame_ns_ = 0;

	// Basalt's input queues block when full (IMU holds 300 samples and only drains as frames
	// are processed). The headset's USB thread must never wait on Basalt, so pushes from the
	// driver only go into these queues; a feeder thread hands them to Basalt in time order.
	// Cameras of one timestamp are pushed together and may arrive in any order.
	struct FrameSet {
		int64_t t_ns = 0;
		int w = 0, h = 0;
		std::vector<uint8_t> img[5];
	};
	void FeederLoop();
	std::thread feeder_;
	std::mutex q_mutex_;
	std::condition_variable q_cv_;
	std::deque<vit_imu_sample_t> imu_q_;
	std::deque<FrameSet> frame_q_;
	bool quit_ = false, got_frame_ = false;
	std::atomic<bool> feeder_done_{true};

	// function pointers
	PFN_vit_api_get_version api_get_version_ = nullptr;
	PFN_vit_tracker_create tracker_create_ = nullptr;
	PFN_vit_tracker_destroy tracker_destroy_ = nullptr;
	PFN_vit_tracker_start tracker_start_ = nullptr;
	PFN_vit_tracker_stop tracker_stop_ = nullptr;
	PFN_vit_tracker_push_imu_sample push_imu_ = nullptr;
	PFN_vit_tracker_push_img_sample push_img_ = nullptr;
	PFN_vit_tracker_pop_pose pop_pose_ = nullptr;
	PFN_vit_pose_get_data pose_get_data_ = nullptr;
	PFN_vit_pose_destroy pose_destroy_ = nullptr;
	PFN_vit_tracker_enable_extension enable_extension_ = nullptr;
	PFN_vit_pose_get_features pose_get_features_ = nullptr;
	PFN_vit_tracker_get_timing_titles timing_titles_ = nullptr;
	PFN_vit_pose_get_timing pose_get_timing_ = nullptr;
	bool timing_on_ = false;
	bool timing_bad_logged_ = false;
	// Stage sums over the current log window. Times are milliseconds.
	double stage_sum_[12] = {};
	double stage_max_[12] = {};
	int stage_n_ = 0;
	std::chrono::steady_clock::time_point stage_log_{};
	void NoteTiming(const int64_t *ts, uint32_t count);

	// Desktop view (09-lens-tuner.py, "Open tracking visualizer"): the head-tracking frames and the
	// points Basalt used for each pose. The pose arrives after the frame, so a short history of the
	// pushed images is kept and published in "deoculus_trackvis" while the viewer's heartbeat is fresh.
	struct VisDot {
		float u, v, d;
	};
	struct VisFrame {
		int64_t t_ns = 0;
		std::vector<uint8_t> img[2];
	};
	void StashVis(FrameSet &frame);
	void WatchVis();
	void PublishVis(int64_t t_ns, const VisDot dots[2][256], const uint32_t nf[2]);
	void OpenVis();
	void CloseVis();
	std::mutex vis_mutex_;
	std::deque<VisFrame> vis_ring_;
	std::atomic<bool> vis_hold_{false};
	bool vis_features_ = false;
	bool vis_miss_logged_ = false;
	void *vis_map_ = nullptr;
	uint8_t *vis_mem_ = nullptr;
};
