// Touch controller position tracking from the headset cameras ("constellation" tracking).
// Each controller-exposure frame (short exposure, room nearly black) shows the controllers'
// infrared LEDs as bright dots. We find the dots in every camera, match them to the LED
// model stored in each controller's calibration, and solve the controller pose.
// First detection uses the controller's own IMU for tilt and searches over heading; after
// that each frame refines the predicted pose.
#pragma once
#include <atomic>
#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "rift_s_device.h"

struct Mat3d { double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; };

// one LED dot: camera position, unit ray (headset IMU frame), LED index, camera (calibration index)
// and how far to trust it (0..1, see DotTrust)
struct DotObs { Vec3 o, d; int led; int cam = 0; double trust = 1; };

struct ConstellationPose {
	bool valid = false;
	int64_t frame_us = 0;      // headset clock
	Mat3d R_head;              // controller (LED model frame) -> headset IMU frame
	Vec3 t_head;               // controller origin in the headset IMU frame (m)
	int leds = 0;              // LEDs matched
	double rms_px = 0;
	int cams = 0;
	std::vector<DotObs> rays;  // the dots this fit used, for the controller filter
	int cam_mask = 0;          // which cameras (bit = calibration index: 0 front-left, 1 front-right, 2 side-left, 3 side-right, 4 top)
};

class ConstellationTracker {
public:
	using LogFn = std::function<void(const std::string &)>;
	explicit ConstellationTracker(LogFn log) : log_(std::move(log)) {}

	// camera calibration (Basalt json written by 16-make-slam-calib.py, 5-camera version)
	bool LoadCameras(const std::string &calib5_json_path);
	// LED model from a controller's calibration JSON; side 0 = left, 1 = right
	bool SetLedModel(int side, const std::string &controller_json);
	bool HasModel(int side) const { return models_[side].n > 0; }

	// One controller-exposure frame. imu_from_world_head: rotation headset IMU <- world at the
	// frame time; ctrl_world[s]: controller IMU orientation (world_c <- controller, gravity
	// aligned, heading arbitrary) or nullptr if unknown.
	// hint[s]: predicted controller position in the headset IMU frame at the frame time (from the
	// driver's accelerometer-bridged estimate), or nullptr. Much better than "last position plus
	// velocity" for fast curved motion.
	void ProcessFrame(const uint8_t *img, int width, int height, int stride, const uint16_t exposure[5],
	                  int64_t frame_us, const Mat3d &imu_from_world_head, const Mat3d *ctrl_world[2],
	                  const Vec3 *hint[2] = nullptr, const Mat3d *hint_R[2] = nullptr);

	ConstellationPose Get(int side);
	bool verbose = false, debug_side = false;
	bool learn_cams = true;
	int cent_grow = 100;    // a dot includes neighbouring pixels down to this brightness
	double cent_sub = 0;    // subtracted from each pixel's brightness before averaging the centre
	double cam_corr_[8][2] = {{0}}; // per-camera pointing correction (normalized x, y), learned
	std::atomic<int> corr_fits{0};  // fits the correction has learned from this session
	// The correction is kept between sessions. Starting from zero every time, the cameras disagreed
	// again until enough strong multi-camera fits had come in, and controllers jumped between them.
	bool LoadCorrections(const std::string &path);
	void SaveCorrections(const std::string &path) const;
	double cam_err_sum[5] = {0}, cam_err_x[5] = {0}, cam_err_y[5] = {0};
	int cam_err_n[5] = {0}, cam_solo[5] = {0};
	uint64_t blob_per_cam[5] = {0};
	uint64_t frames = 0, blobs_seen = 0, acquisitions = 0, tracked = 0;
	// After ProcessFrame: bright dots no controller explains (room lights). Ray origin (camera
	// position) and unit direction in the headset IMU frame; cam = calibration index.
	struct LightObs { int cam; Vec3 o, d; int size; };
	std::vector<LightObs> lights;
	double light_exclude_m = 0.25; // dots whose ray passes this close to a controller are its LEDs
	// After ProcessFrame: a controller with no pose this frame but a predicted one (hint + hint_R,
	// headset IMU frame) gets the dots found at its predicted LED positions, for the filter to use
	// directly - only when 2 or more match (one dot alone is too easily the wrong LED).
	std::vector<DotObs> dots[2];
	double dot_tol_px = 12.0;
	bool soft_handover = true; // weight dots by image position and LEDs per camera (see Refine)
	uint64_t dot_frames[2] = {0, 0}, dot_count[2] = {0, 0};
	Vec3 LedPos(int side, int led) const { return models_[side].p[led]; }
	int LedCount(int side) const { return models_[side].n; }
	int CamCount() const { return (int)cams_.size(); }
	// viewing direction of a camera, headset IMU frame
	Vec3 CamAxis(int c) const { const Mat3d &m = cams_[c].R_ic; return {m.m[2], m.m[5], m.m[8]}; }
	Vec3 LedNormal(int side, int led) const { return models_[side].nrm[led]; }
	// After ProcessFrame, for the camera-overlap panel: per controller and camera, how many of its
	// facing LEDs have a dot within 30 px of where its pose (or the filter's prediction) puts them -
	// including cameras the fit didn't use (a calibration mismatch keeps their dots out of the fit).
	int vis[2][5] = {{0}};

private:
	struct Cam {
		int fw_id = 0;
		double fx = 0, fy = 0, cx = 0, cy = 0, k[4] = {0, 0, 0, 0};
		Mat3d R_ic; // IMU <- camera
		Vec3 t_ic;  // camera position in IMU frame
	};
	struct Model {
		int n = 0;
		Vec3 p[16], nrm[16];
	};
	struct Blob {
		double u, v;  // pixel
		Vec3 ray;     // unit ray in camera frame
		int cam;      // index into cams_
		int size;
	};
	void Log(const char *fmt, ...);
	void FindBlobs(const uint8_t *img, int width, int height, int stride, const uint16_t exposure[5]);
	// 0..1: full in the middle of the image, fading to 0.15 over the outer 15% (the lens model is
	// least accurate there and LEDs get cut off); less for a camera that sees few of the LEDs
	static double DotTrust(const Blob &b, int leds_in_cam);
	Blob MakeBlob(double u, double v, int ci, int size) const; // pixel -> blob with its unit ray
	std::vector<int> core_id; // FindBlobs scratch
	bool Acquire(int side, const std::vector<int> &cluster, const Mat3d &imu_from_world, const Mat3d &ctrl_world,
	             ConstellationPose &out);
	bool Refine(int side, const ConstellationPose &guess, ConstellationPose &out, std::vector<char> &used,
	            double tol0_px = 10.0);

	LogFn log_;
	std::vector<Cam> cams_;
	Model models_[2];
	std::vector<Blob> blobs_;
	std::vector<Blob> big_; // dots too big to be LEDs (lamps)
	std::mutex mutex_;
	ConstellationPose last_[2];
	int64_t last_ok_us_[2] = {0, 0};
	Mat3d world_from_imu_prev_[2];
	// motion model per controller (world-rotation frame, relative to the headset IMU)
	double yaw_off_[2] = {0, 0};  // heading: world_led = Yaw(yaw_off) * controller IMU orientation
	bool off_ok_[2] = {false, false};
	Vec3 tw_prev_[2], vw_[2];      // position (world axes, headset-relative) and velocity
	uint64_t rejected_tilt = 0, rejected_jump = 0;
	// tilt prior for Refine (set per frame)
	Mat3d world_from_imu_cur_;
	Vec3 up_ctrl_[2];
	bool have_up_[2] = {false, false};
public:
	uint64_t RejectedTilt() const { return rejected_tilt; }
	uint64_t RejectedJump() const { return rejected_jump; }
};
