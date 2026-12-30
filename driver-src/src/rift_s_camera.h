// Rift S tracking cameras: read the hidden "sensor camera" (VID_2833 PID_4051) through
// Media Foundation, decode the metadata row the headset embeds in each frame (layout from
// Monado's rift_s_camera.c) and hand SLAM-exposure frames to a callback.
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#pragma pack(push, 1)
struct RiftSFrameData {
	uint8_t frame_type;      // 0x06 (controller exposure) or 0x86 (SLAM exposure)
	uint16_t magic_abcd;
	uint16_t frame_ctr;
	uint32_t const1;
	uint8_t pad1[7];
	uint64_t frame_ts;       // microseconds, headset clock (same clock as the IMU)
	uint32_t frame_ctr2;
	uint16_t slam_exposure[5];
	uint8_t pad2[2];
	uint8_t slam_gain[5];
	uint8_t pad3;
	uint16_t unknown1;
	uint16_t magic_face;
};
#pragma pack(pop)

class RiftSCamera {
public:
	using LogFn = std::function<void(const std::string &)>;
	// full 3200 x H greyscale frame (all five 640x480 views side by side, at exposure-dependent rows)
	using FrameFn = std::function<void(const RiftSFrameData &meta, const uint8_t *img, int width, int height, int stride)>;

	RiftSCamera(LogFn log, FrameFn on_slam_frame) : log_(std::move(log)), on_frame_(std::move(on_slam_frame)) {}
	~RiftSCamera() { Stop(); }
	bool Start();
	void Stop();
	// controller-exposure frames (frame_type 0x06): short exposure, LEDs visible. Set before Start().
	void SetControllerFrameFn(FrameFn fn) { on_ctrl_frame_ = std::move(fn); }

	// Where camera `cam_id` (firmware id 0..4) sits in the full frame for this exposure.
	static int ViewX(int cam_id) { return cam_id * 640; }
	// Controller-exposure frames: the image is always in rows 40-519 (measured on every camera over
	// a day of captures). The exposure formula below gives row 8 for them, which shifted every LED
	// 32 px (~10 degrees) and made the cameras disagree with each other by centimetres.
	static constexpr int kCtrlViewY = 40;
	static int ViewY(const RiftSFrameData &m, int cam_id)
	{
		if (m.frame_type == 0x06) return kCtrlViewY;
		int y = (m.slam_exposure[cam_id] + 275) / 38; // Monado: found by trial and error (head-tracking frames: checked)
		return y < 8 ? 8 : (y > 375 ? 375 : y);
	}

	bool Opened() const { return opened_; }
	std::atomic<uint64_t> frames{0}, slam_frames{0}, ctrl_frames{0}, bad_frames{0};

private:
	void Run();
	void RunCtrl();
	void HandOffCtrl(const RiftSFrameData &meta, std::vector<uint8_t> &img, int width, int height);
	void Log(const char *fmt, ...);
	LogFn log_;
	FrameFn on_frame_;
	FrameFn on_ctrl_frame_;
	std::thread thread_;
	std::thread ctrl_thread_;
	std::mutex ctrl_mu_;
	std::condition_variable ctrl_cv_;
	std::vector<uint8_t> ctrl_img_;
	RiftSFrameData ctrl_meta_{};
	int ctrl_w_ = 0, ctrl_h_ = 0;
	bool ctrl_pending_ = false;
	bool ctrl_busy_ = false;
	bool ctrl_stop_ = false;
	uint64_t ctrl_dropped_ = 0;
	std::atomic<bool> running_{false};
	std::atomic<bool> opened_{false};
};
