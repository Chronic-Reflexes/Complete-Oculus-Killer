#include "slam_tracker.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>
#include <chrono>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

void SlamTracker::Log(const char *fmt, ...)
{
	char buf[1024];
	va_list a;
	va_start(a, fmt);
	vsnprintf(buf, sizeof(buf), fmt, a);
	va_end(a);
	if (log_) log_(std::string("[deoculus slam] ") + buf);
}

static std::string Slashes(std::string s)
{
	for (char &c : s)
		if (c == '\\') c = '/';
	return s;
}

bool SlamTracker::Start(const std::string &root, uint32_t cam_count)
{
#if defined(_WIN32)
	if (tracker_) return true;
	cam_count_ = cam_count;
	std::string dll_path = root + "\\bin\\win64\\basalt.dll";
	HMODULE h = LoadLibraryExA(dll_path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
	if (!h) {
		Log("could not load %s (error %lu) - position tracking off", dll_path.c_str(), GetLastError());
		return false;
	}
	dll_ = h;
#define LOAD(var, name)                                                                                     \
	var = reinterpret_cast<decltype(var)>(GetProcAddress(h, name));                                          \
	if (!var) {                                                                                              \
		Log("basalt.dll is missing %s - was it built with the VIT export list?", name);                   \
		return false;                                                                                        \
	}
	LOAD(api_get_version_, "vit_api_get_version");
	LOAD(tracker_create_, "vit_tracker_create");
	LOAD(tracker_destroy_, "vit_tracker_destroy");
	LOAD(tracker_start_, "vit_tracker_start");
	LOAD(tracker_stop_, "vit_tracker_stop");
	LOAD(push_imu_, "vit_tracker_push_imu_sample");
	LOAD(push_img_, "vit_tracker_push_img_sample");
	LOAD(pop_pose_, "vit_tracker_pop_pose");
	LOAD(pose_get_data_, "vit_pose_get_data");
	LOAD(pose_destroy_, "vit_pose_destroy");
#undef LOAD

	uint32_t maj = 0, min = 0, pat = 0;
	api_get_version_(&maj, &min, &pat);
	Log("basalt.dll VIT API %u.%u.%u (driver built against %d.%d.%d)", maj, min, pat, VIT_HEADER_VERSION_MAJOR,
	    VIT_HEADER_VERSION_MINOR, VIT_HEADER_VERSION_PATCH);
	if (maj != VIT_HEADER_VERSION_MAJOR) {
		Log("VIT major version mismatch - position tracking off");
		return false;
	}

	// Basalt "unified config": written here so the paths always match this install.
	std::string slam = root + "\\slam";
	std::string calib = slam + "\\rifts_calib_" + std::to_string(cam_count) + ".json";
	std::string config = slam + "\\rifts_config.json";
	// Basalt hands "--config=<path>" to CLI11 as one command-line string, which CLI11 splits on
	// spaces - so the runtime config itself must live at a path without spaces (the paths
	// *inside* it are quoted and may contain spaces).
	std::string toml = slam + "\\rifts_runtime.toml";
	if (toml.find(' ') != std::string::npos) {
		char pd[MAX_PATH] = {};
		DWORD n = GetEnvironmentVariableA("ProgramData", pd, MAX_PATH);
		std::string dir = (n > 0 && n < MAX_PATH) ? std::string(pd) : std::string("C:\\ProgramData");
		dir += "\\deoculus";
		CreateDirectoryA(dir.c_str(), nullptr);
		toml = dir + "\\rifts_runtime.toml";
		if (toml.find(' ') != std::string::npos) {
			Log("no space-free folder for Basalt's config (%s) - position tracking off", toml.c_str());
			return false;
		}
	}
	if (!std::ifstream(calib) || !std::ifstream(config)) {
		Log("missing %s or %s - run 16-make-slam-calib.py; position tracking off", calib.c_str(), config.c_str());
		return false;
	}
	{
		std::ofstream t(toml);
		t << "# written by the de-oculus driver at startup\n"
		  << "show-gui=0\n"
		  << "cam-calib=\"" << Slashes(calib) << "\"\n"
		  << "config-path=\"" << Slashes(config) << "\"\n"
		  << "marg-data=\"\"\n"
		  << "print-queue=0\n"
		  << "use-double=0\n"
		  << "deterministic=0\n"
		  << "num-threads=0\n";
	}

	if (!console_log_.empty()) {
		if (freopen(console_log_.c_str(), "w", stdout)) setvbuf(stdout, nullptr, _IONBF, 0);
		if (freopen(console_log_.c_str(), "a", stderr)) setvbuf(stderr, nullptr, _IONBF, 0);
		Log("Basalt console output -> %s", console_log_.c_str());
	}
	std::string toml_s = Slashes(toml);
	vit_config_t cfg = {};
	cfg.file = toml_s.c_str();
	cfg.cam_count = cam_count;
	cfg.imu_count = 1;
	cfg.show_ui = false;
	vit_tracker_t *t = nullptr;
	if (tracker_create_(&cfg, &t) != VIT_SUCCESS || !t) {
		Log("vit_tracker_create failed - position tracking off");
		return false;
	}
	if (tracker_start_(t) != VIT_SUCCESS) {
		Log("vit_tracker_start failed - position tracking off");
		tracker_destroy_(t);
		return false;
	}
	tracker_ = t;
	quit_ = false;
	got_frame_ = false;
	feeder_done_ = false;
	feeder_ = std::thread(&SlamTracker::FeederLoop, this);
	Log("Basalt started with %u cameras (%s)", cam_count, calib.c_str());
	return true;
#else
	(void)root;
	(void)cam_count;
	return false;
#endif
}

void SlamTracker::Stop()
{
	if (feeder_.joinable()) {
		{
			std::lock_guard<std::mutex> l(q_mutex_);
			quit_ = true;
		}
		q_cv_.notify_all();
		// the feeder could be stuck inside a Basalt push; don't hang SteamVR's shutdown on it
		for (int i = 0; i < 100 && !feeder_done_; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
		if (feeder_done_)
			feeder_.join();
		else {
			Log("feeder thread stuck in Basalt - detaching");
			feeder_.detach();
			tracker_ = nullptr; // leak rather than destroy under a running push
			return;
		}
	}
	std::lock_guard<std::mutex> l(push_mutex_);
	if (tracker_) {
		tracker_stop_(tracker_);
		tracker_destroy_(tracker_);
		tracker_ = nullptr;
		Log("Basalt stopped (imu %llu, frame sets %llu, poses %llu, dropped frames %llu)",
		    (unsigned long long)imu_pushed.load(), (unsigned long long)frames_pushed.load(),
		    (unsigned long long)poses_out.load(), (unsigned long long)frames_dropped.load());
	}
	// basalt.dll stays loaded: unloading a DLL with live TBB worker threads is not safe
}

// Called from the headset's USB thread: never blocks on Basalt.
void SlamTracker::PushImu(int64_t t_ns, const float a[3], const float g[3])
{
	vit_imu_sample_t s = {};
	s.timestamp = t_ns;
	s.ax = a[0]; s.ay = a[1]; s.az = a[2];
	s.wx = g[0]; s.wy = g[1]; s.wz = g[2];
	{
		std::lock_guard<std::mutex> l(q_mutex_);
		if (quit_ || feeder_done_) return;
		imu_q_.push_back(s);
		// before the cameras run keep only a short history; afterwards cap the backlog at ~3 s
		size_t cap = got_frame_ ? 3000 : 200;
		while (imu_q_.size() > cap) {
			imu_q_.pop_front();
			if (got_frame_) imu_dropped++;
		}
	}
	q_cv_.notify_one();
}

// Called from the camera thread: copies the images and returns.
void SlamTracker::PushFrames(int64_t t_ns, const uint8_t *const *images, int width, int height, int stride)
{
	FrameSet f;
	f.t_ns = t_ns;
	f.w = width;
	f.h = height;
	for (uint32_t i = 0; i < cam_count_; i++) {
		f.img[i].resize((size_t)width * height);
		for (int y = 0; y < height; y++)
			std::memcpy(&f.img[i][(size_t)y * width], images[i] + (size_t)y * stride, (size_t)width);
	}
	{
		std::lock_guard<std::mutex> l(q_mutex_);
		if (quit_ || feeder_done_) return;
		if (t_ns <= last_frame_ns_) { frames_out_of_order++; return; } // Basalt asserts on non-increasing frame times
		last_frame_ns_ = t_ns;
		frame_q_.push_back(std::move(f));
		got_frame_ = true;
		while (frame_q_.size() > 3) { // Basalt fell behind: drop the oldest
			frame_q_.pop_front();
			frames_dropped++;
		}
	}
	q_cv_.notify_one();
}

// Hands data to Basalt in timestamp order. IMU is only sent up to 100 ms past the newest
// frame, so Basalt's 300-sample IMU queue can't fill while it waits for images.
void SlamTracker::FeederLoop()
{
	const int64_t kAheadNs = 100000000;
	int64_t last_sent_frame_ns = 0;
	std::vector<vit_imu_sample_t> imu_batch;
	for (;;) {
		FrameSet frame;
		bool have_frame = false;
		imu_batch.clear();
		{
			std::unique_lock<std::mutex> l(q_mutex_);
			q_cv_.wait_for(l, std::chrono::milliseconds(50), [&] {
				return quit_ || !frame_q_.empty() ||
				       (last_sent_frame_ns && !imu_q_.empty() && imu_q_.front().timestamp <= last_sent_frame_ns + kAheadNs);
			});
			if (quit_) break;
			if (!frame_q_.empty()) {
				frame = std::move(frame_q_.front());
				frame_q_.pop_front();
				have_frame = true;
				while (!imu_q_.empty() && imu_q_.front().timestamp <= frame.t_ns) {
					imu_batch.push_back(imu_q_.front());
					imu_q_.pop_front();
				}
			} else if (last_sent_frame_ns) {
				while (!imu_q_.empty() && imu_q_.front().timestamp <= last_sent_frame_ns + kAheadNs) {
					imu_batch.push_back(imu_q_.front());
					imu_q_.pop_front();
				}
			}
		}
		std::lock_guard<std::mutex> l(push_mutex_);
		if (!tracker_) break;
		for (auto &s : imu_batch) {
			push_imu_(tracker_, &s);
			imu_pushed++;
		}
		if (have_frame) {
			for (uint32_t i = 0; i < cam_count_; i++) {
				vit_img_sample_t s = {};
				s.cam_index = i;
				s.timestamp = frame.t_ns;
				s.data = frame.img[i].data();
				s.width = (uint32_t)frame.w;
				s.height = (uint32_t)frame.h;
				s.stride = (uint32_t)frame.w;
				s.size = (uint32_t)frame.w * (uint32_t)frame.h;
				s.format = VIT_IMAGE_FORMAT_L8;
				push_img_(tracker_, &s);
			}
			frames_pushed++;
			last_sent_frame_ns = frame.t_ns;
		}
	}
	feeder_done_ = true;
}

SlamPose SlamTracker::Poll()
{
	if (!tracker_) return latest_;
	vit_pose_t *pose = nullptr;
	while (pop_pose_(tracker_, &pose) == VIT_SUCCESS && pose) {
		vit_pose_data_t d;
		if (pose_get_data_(pose, &d) == VIT_SUCCESS) {
			latest_.t_ns = d.timestamp;
			latest_.p[0] = d.px; latest_.p[1] = d.py; latest_.p[2] = d.pz;
			latest_.q[0] = d.ox; latest_.q[1] = d.oy; latest_.q[2] = d.oz; latest_.q[3] = d.ow;
			latest_.v[0] = d.vx; latest_.v[1] = d.vy; latest_.v[2] = d.vz;
			latest_.valid = true;
			poses_out++;
		}
		pose_destroy_(pose);
		pose = nullptr;
	}
	return latest_;
}
