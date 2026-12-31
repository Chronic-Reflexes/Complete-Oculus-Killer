// de-oculus: SteamVR driver for the Oculus Rift S without Meta's software.
// SteamVR drives the panel in direct mode (AMD LiquidVR / NVIDIA direct mode);
// this driver wakes the headset over USB, keeps it alive, switches the screen with
// the proximity sensor, provides 3DoF head rotation from the IMU (with a neck model)
// and a live-tunable lens distortion model (tuning.json in the driver folder).
#include <openvr_driver.h>
#include "optics.h"
#include "hidden_area.h"
#include "rift_s_device.h"
#include "rift_s_camera.h"
#include "slam_tracker.h"
#include "rift_s_controllers.h"
#include "constellation.h"
#include "cam_timing.h"
#include "light_map.h"
#include "head_kf.h"
#include "steady.h"
#include "worn_spot.h"
#include "stick_center.h"
#include "hand_link.h"
#include "hand_skeleton.h"
#include "room_map_worker.h"
#include <array>
#include <condition_variable>
#include <deque>
#include <thread>
#include <vector>
#include <algorithm>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include "ctrl_ekf.h"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define HMD_DLL_EXPORT extern "C" __declspec(dllexport)
#else
#define HMD_DLL_EXPORT extern "C" __attribute__((visibility("default")))
#endif

using namespace vr;

static const char *kSection = "driver_deoculus";

static void Log(const char *fmt, ...)
{
	char buf[1024];
	va_list args;
	va_start(args, fmt);
	vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	if (VRDriverLog()) VRDriverLog()->Log(buf);
}

// <driver root>/  (the folder holding driver.vrdrivermanifest)
static std::string DriverRoot()
{
#if defined(_WIN32)
	HMODULE mod = nullptr;
	GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
	                   (LPCSTR)&DriverRoot, &mod);
	char path[MAX_PATH] = {};
	GetModuleFileNameA(mod, path, MAX_PATH);
	std::string p(path);
	for (int i = 0; i < 3; i++) { // strip \driver_deoculus.dll, \win64, \bin
		size_t s = p.find_last_of("\\/");
		if (s == std::string::npos) break;
		p = p.substr(0, s);
	}
	return p;
#else
	return ".";
#endif
}

static bool ReadFile(const std::string &path, std::string &out)
{
	std::ifstream f(path, std::ios::binary);
	if (!f) return false;
	std::stringstream ss;
	ss << f.rdbuf();
	out = ss.str();
	return true;
}

#if defined(_WIN32)
static bool FileExistsA(const std::string &path)
{
	DWORD a = GetFileAttributesA(path.c_str());
	return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
}

// The hand tracking helper (hands\\hand_service.py). Safe to call more than once: it runs only once.
static void LaunchHandService()
{
	const std::string script = DriverRoot() + "\\hands\\hand_service.py";
	const char *pyw = "C:\\Windows\\pyw.exe";
	if (!FileExistsA(script) || !FileExistsA(pyw)) {
		Log("[deoculus hands] can't start: hand_service.py or pyw.exe is missing");
		return;
	}
	const std::string cmd = std::string("cmd.exe /c start \"\" /b \"") + pyw + "\" -3 \"" + script + "\"";
	std::vector<char> buf(cmd.begin(), cmd.end());
	buf.push_back('\0');
	STARTUPINFOA si{};
	si.cb = sizeof(si);
	PROCESS_INFORMATION pi{};
	if (!CreateProcessA(nullptr, buf.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, DriverRoot().c_str(), &si, &pi)) {
		Log("[deoculus hands] could not start the helper (%lu)", GetLastError());
		return;
	}
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
	Log("[deoculus hands] helper started");
}

// SteamVR dashboard tab + in-headset floor setup. Safe to call more than once:
// the menu process keeps a named mutex and exits if it is already running.
static void LaunchDeoculusMenu()
{
	std::string script = DriverRoot() + "\\deoculus_menu.py";
	if (!FileExistsA(script)) {
		Log("[deoculus] menu script missing: %s", script.c_str());
		return;
	}
	const char *pyw = "C:\\Windows\\pyw.exe";
	if (!FileExistsA(pyw)) {
		Log("[deoculus] pyw.exe not found; start driver\\deoculus\\deoculus_menu.py yourself");
		return;
	}
	// start /b so the menu is not a child of vrserver. SteamVR treats vrserver
	// children specially and was shutting the overlay down during startup.
	std::string cmd = std::string("cmd.exe /c start \"\" /b \"") + pyw + "\" -3 \"" + script + "\"";
	std::vector<char> buf(cmd.begin(), cmd.end());
	buf.push_back('\0');
	STARTUPINFOA si{};
	si.cb = sizeof(si);
	PROCESS_INFORMATION pi{};
	std::string cwd = DriverRoot();
	BOOL ok = CreateProcessA(nullptr, buf.data(), nullptr, nullptr, FALSE,
	                         CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr, cwd.c_str(), &si, &pi);
	if (!ok) {
		Log("[deoculus] could not start the SteamVR menu (%lu)", GetLastError());
		return;
	}
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
	Log("[deoculus] SteamVR menu started");
}
#endif

// defined after RiftSTouch: controller position prediction (world) at a host time
bool TouchPredictAt(void *touch, int64_t host_us, Vec3 *out);
int64_t TouchTimeOffsetUs(void *touch);
void TouchImu(void *touch, int64_t host_us, const double a[3], const double g[3]);
// rays: the same frame's LED dots (world), which the filter uses one by one (see ekf::Filter::FixRays)
void TouchFix(void *touch, int64_t host_us, const Vec3 &p, const double R[9], int leds, int cams, const Vec3 *los = nullptr,
              const std::vector<ekf::Filter::Dot> *rays = nullptr, double rms_px = 0,
              const std::vector<ekf::Filter::Led> *led_model = nullptr);
// filter-predicted pose (LED-model origin + world <- model rotation); false without a recent fix
bool TouchPredictPoseAt(void *touch, int64_t host_us, Vec3 *p, double R[9]);
// a few LED dots (world rays + LED positions in the model) for the filter; returns dots used
int TouchDots(void *touch, int64_t host_us, const std::vector<ekf::Filter::Dot> &dots);
std::atomic<bool> g_controller_dots{true};
std::atomic<bool> g_camera_blend{true}; // tuning.json "camera_blend" (live): 1 = every camera's dots go to the filter, 0 = one fitted pose
std::atomic<bool> g_light_correction{false}; // tuning.json "light_correction" (live): room lights correct head drift // tuning.json "controller_dots" (live): use frames with 2-4 LEDs
bool g_controller_filter = true; // tuning.json "controller_filter" (live)
std::atomic<bool> g_hand_tracking{false}; // tuning.json "hand_tracking" (live): bare hands work whenever the cameras see them and no controller is in use (hand_link.h)
std::atomic<bool> g_hand_devices{true}; // tuning.json "hand_devices" (live): 1 = bare hands are SteamVR hand devices with real fingers, 0 = they stand in for the Touch controllers
std::atomic<double> g_hand_pitch{39}; // tuning.json "hand_pitch_deg" (live, only with hand_devices 0): how far up the controller looks in a hand that points ahead
std::atomic<double> g_stick_deadzone{0.08}; // tuning.json "stick_deadzone" (live): smallest thumbstick dead zone; 0 = raw stick, no drift correction
std::atomic<double> g_controller_smoothing{1.0}; // tuning.json "controller_smoothing" (live): scales how little a camera fix counts
// Extra rotation of the drawn controller, degrees, in the render-model frame. [side][x, y, z].
std::atomic<double> g_ctrl_rot_deg[2][3]{};

class RiftSHmd : public ITrackedDeviceServerDriver, public IVRDisplayComponent
{
public:
	virtual ~RiftSHmd() = default;
	RiftSHmd()
	{
		edid_vid_ = VRSettings()->GetInt32(kSection, "edid_vid");
		edid_pid_ = VRSettings()->GetInt32(kSection, "edid_pid");
		width_ = VRSettings()->GetInt32(kSection, "panel_width");
		height_ = VRSettings()->GetInt32(kSection, "panel_height");
		refresh_ = VRSettings()->GetFloat(kSection, "refresh_hz");
		if (width_ <= 0) width_ = 1440;
		if (height_ <= 0) height_ = 2560;
		if (refresh_ <= 0) refresh_ = 80.f;
		rotation_ = VRSettings()->GetInt32(kSection, "rotation");
		swap_eyes_ = VRSettings()->GetBool(kSection, "swap_eyes");
		// 0 = native behaviour: report the head at the tracking origin and let SteamVR's
		// play-space settings (Room Setup / chaperone standing origin) place the floor.
		eye_height_ = VRSettings()->GetFloat(kSection, "eye_height");
		margin_ = VRSettings()->GetFloat(kSection, "frustum_margin");
		if (margin_ < 1.0f) margin_ = 1.0f;

		tuning_path_ = DriverRoot() + "\\tuning.json";
		LoadTuning(true);
		{
			std::string t;
			std::string lut_path = DriverRoot() + "\\lens_lut.txt";
			if (VRSettings()->GetBool(kSection, "use_measured_lens") && ReadFile(lut_path, t) && lut_.Load(t))
				Log("[deoculus] using measured lens map %s (%dx%d grid, %d px)", lut_path.c_str(), lut_.gw, lut_.gh, lut_.step);
			else
				Log("[deoculus] measured lens map not used; using the tunable lens model");
		}
		bool sym = !VRSettings()->GetBool(kSection, "asymmetric_frustum");
		for (int e = 0; e < 2; e++) LensFrustum(lens_, e, margin_, frustum_[e], sym);
		Log("[deoculus] config: EDID vid=0x%04X pid=0x%04X panel=%dx%d @ %.1f Hz rotation=%d swap_eyes=%d",
		    edid_vid_, edid_pid_, width_, height_, refresh_, rotation_, (int)swap_eyes_);
		for (int e = 0; e < 2; e++)
			Log("[deoculus] frustum eye %d: L %.3f R %.3f T %.3f B %.3f (fixed until SteamVR restarts)", e,
			    frustum_[e][0], frustum_[e][1], frustum_[e][2], frustum_[e][3]);

		SetEnvironmentVariableA("DEOCULUS_REST_HOLD", "0");
		dev_ = std::make_unique<RiftSDevice>([](const std::string &m) { Log("%s", m.c_str()); },
		                                     [this](const HeadState &st) { PushPose(st); });
		dev_->screen_follows_prox = VRSettings()->GetBool(kSection, "screen_follows_prox");
		CreateDirectoryA((DriverRoot() + "\\slam").c_str(), nullptr);
		dev_->SetGyroBiasFile(DriverRoot() + "\\slam\\gyro_bias.txt");
	}

	bool StartUsb()
	{
		if (!dev_) return false;
		// Camera-based position tracking (Basalt). Everything here is optional: if any part
		// is missing the headset still runs with rotation + neck model.
		slam_enabled_ = VRSettings()->GetBool(kSection, "slam_enabled");
		int cams = VRSettings()->GetInt32(kSection, "slam_cam_count");
		if (cams != 2 && cams != 3 && cams != 5) cams = 2; // 3 = front pair + top
		if (slam_enabled_) {
			slam_ = std::make_unique<SlamTracker>([](const std::string &m) { Log("%s", m.c_str()); });
			slam_->SetConsoleLog(DriverRoot() + "\\slam\\basalt-log.txt");
			slam_cams_ = (uint32_t)cams;
			if (slam_->Start(DriverRoot(), (uint32_t)cams)) {
				slam_wait_first_ = true; // fed once the headset is calm (see WaitForFirstStart)
				dev_->SetImuCallback([this](int64_t t_ns, const float a[3], const float g[3]) {
					float mean[3] = {a[0], a[1], a[2]};
					{
						std::lock_guard<std::mutex> lk(rest_mutex_);
						steady_.Add(a, g);
						if (steady_.Full()) steady_.MeanAccel(mean);
					}
					// Until Basalt has its first camera frame, give it the 0.3 s average instead of single
					// samples: it takes "down" from just one of these.
					if (SlamTracker *s = slam_cur_.load()) s->PushImu(t_ns, s->frames_pushed.load() == 0 ? mean : a, g);
					TrackRestAccel(a, g);
					Pipe("imu", t_ns / 1000, {a[0], a[1], a[2], g[0], g[1], g[2]});
				});
			} else {
				slam_.reset();
			}
		}
		if (VRSettings()->GetBool(kSection, "controllers_enabled")) {
			std::string dir = DriverRoot() + "\\controllers";
#if defined(_WIN32)
			CreateDirectoryA(dir.c_str(), nullptr);
#endif
			ctrls_ = std::make_unique<RiftSControllers>([](const std::string &m) { Log("%s", m.c_str()); }, dir);
			ctrls_->imu_cb = [this](int side, int64_t t, const double a[3], const double g[3]) {
				if (void *tp = touch_ptr_[side].load()) TouchImu(tp, t, a, g);
			};
		}
		if (!dev_->Start()) return false;
		if (ctrls_ && !ctrls_->Start()) ctrls_.reset();
		if (slam_) {
			for (int i = 0; i < 5; i++) cam_buf_[i].resize(640 * 480);
			cam_ = std::make_unique<RiftSCamera>([](const std::string &m) { Log("%s", m.c_str()); },
			                                     [this](const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride) {
				                                     OnSlamFrame(m, img, w, h, stride);
			                                     });
			// diagnostics: create the file "dump_frames" in the driver folder to save the next
			// few camera frames (both exposure types) as .pgm for offline analysis
			cam_->SetControllerFrameFn([this](const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride) {
				CamSpan total(kCtrlTotal);
				{
					CamSpan dump(kCtrlDump);
					DumpFrame(m, img, w, h, stride, true);
				}
				{
					CamSpan pass(kCtrlPass);
					PublishPassthrough(m, img, w, h, stride, true);
				}
				OnControllerFrame(m, img, w, h, stride);
			});
			if (ctrls_) {
				leds_ = std::make_unique<ConstellationTracker>([](const std::string &msg) { Log("%s", msg.c_str()); });
				if (!leds_->LoadCameras(DriverRoot() + "\\slam\\rifts_calib_5.json")) leds_.reset();
				if (leds_ && leds_->LoadCorrections(DriverRoot() + "\\slam\\camera_pointing.txt"))
					Log("[deoculus leds] camera pointing corrections loaded from last time");
				if (leds_) lights_ = std::make_unique<LightMap>([](const std::string &msg) { Log("%s", msg.c_str()); });
			}
			// Room map: recognises the room after the headset was off or SteamVR restarted.
			std::remove((DriverRoot() + "\\slam\\room-log.txt").c_str());
			room_ = std::make_unique<RoomMapWorker>([](const std::string &m) {
				Log("%s", m.c_str());
				// also next to the map, a few lines a minute, new for every start
				if (FILE *f = std::fopen((DriverRoot() + "\\slam\\room-log.txt").c_str(), "a")) {
					std::fprintf(f, "%.0f %s\n", std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(), m.c_str());
					std::fclose(f);
				}
			}, DriverRoot() + "\\slam\\room_map.bin");
			if (room_->Start(DriverRoot() + "\\slam\\rifts_calib_5.json",
			                 [] { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL); })) {
				room_->Request(false);
			} else {
				Log("[deoculus room] no 5-camera calibration - room map off");
				room_.reset();
			}
			cam_->Start();
		}
		return true;
	}

	// Monado's camera order for SLAM: FRONT_LEFT, FRONT_RIGHT, SIDE_LEFT, SIDE_RIGHT, TOP (firmware ids)
	// Raw controller recording for offline filter work: while <driver>\\record_ctrl exists (its
	// content = seconds, default 60), controller IMU samples and camera fixes are written to
	// controllers\\rec_imu.csv and controllers\\rec_fixes.csv.
	std::atomic<FILE *> rec_fix_{nullptr};
	std::atomic<FILE *> rec_dots_{nullptr}; // controllers\\rec_dots.csv: the LED dots of those fixes
	int corr_saved_ = 0;                    // corr_fits when the camera corrections were last saved
	std::mutex rec_mutex_;
	std::atomic<bool> rec_head_on_{false};
	// Pipeline recording: every stage of head tracking, one line per value, for following a single
	// movement from the sensors to SteamVR. Trigger: <driver>\record_pipeline (content = seconds)
	// -> slam\pipeline.csv. Columns: stage, host_us (steady clock = Python's perf_counter on
	// Windows), dev_us (headset clock, if any), then the stage's values:
	//   imu    : accel xyz, gyro xyz (rectified, learned bias removed, as fed to Basalt and the fusion)
	//   frame  : camera frame time (headset clock), time given to Basalt, exposure L R
	//   basalt : position xyz, velocity xyz (IMU point, world), orientation wxyz   [dev_us = its time]
	//   feat   : landmarks Basalt used on that pose, one count per camera
	//   kf     : innovation xyz (camera - filter prediction), filter position xyz, velocity xyz
	//   sent   : position xyz, orientation wxyz, velocity xyz, angular velocity xyz, poseTimeOffset
	// Disk writes run on rec_thread_. The IMU and pose threads only queue a finished line.
	std::atomic<bool> pipe_on_{false};
	std::chrono::steady_clock::time_point pipe_until_{};
	static constexpr int kRecPipe = 0, kRecHead = 1;
	struct RecLine {
		char text[512];
		uint16_t n = 0;
		uint8_t dest = 0;
	};
	std::mutex rec_q_mutex_;
	std::condition_variable rec_q_cv_;
	std::deque<RecLine> rec_q_;
	std::thread rec_thread_;
	FILE *pipe_file_ = nullptr;
	FILE *head_file_ = nullptr;
	bool rec_quit_ = false;
	bool pipe_close_ = false;
	bool head_close_ = false;
	int rec_dropped_ = 0;
	std::atomic<int> rec_producers_{0};
	static int64_t HostUs()
	{
		return (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
		           std::chrono::steady_clock::now().time_since_epoch()).count();
	}
	void EnsureRecWriter()
	{
		if (!rec_thread_.joinable()) rec_thread_ = std::thread([this] { RecWriter(); });
	}
	void EnqueueRec(const RecLine &line)
	{
		{
			std::lock_guard<std::mutex> l(rec_q_mutex_);
			if (rec_q_.size() >= 20000) {
				if (rec_dropped_++ % 500 == 0)
					Log("[deoculus] recording queue full, dropped %d lines", rec_dropped_);
				return;
			}
			rec_q_.push_back(line);
		}
		rec_q_cv_.notify_one();
	}
	void RecWriter()
	{
		for (;;) {
			RecLine line;
			bool have = false;
			FILE *out = nullptr;
			FILE *close_pipe = nullptr, *close_head = nullptr;
			{
				std::unique_lock<std::mutex> l(rec_q_mutex_);
				rec_q_cv_.wait(l, [this] {
					return rec_quit_ || !rec_q_.empty() || pipe_close_ || head_close_;
				});
				if (!rec_q_.empty()) {
					line = rec_q_.front();
					rec_q_.pop_front();
					have = true;
					out = line.dest == kRecHead ? head_file_ : pipe_file_;
				} else if (rec_producers_.load() == 0) {
					if (pipe_close_) {
						close_pipe = pipe_file_;
						pipe_file_ = nullptr;
					}
					if (head_close_) {
						close_head = head_file_;
						head_file_ = nullptr;
					}
					if (rec_quit_ && !close_pipe && !close_head && !pipe_close_ && !head_close_) return;
				} else {
					rec_q_cv_.wait_for(l, std::chrono::milliseconds(1));
					continue;
				}
			}
			if (have) {
				if (out) {
					std::fwrite(line.text, 1, line.n, out);
					std::fputc('\n', out);
				}
				continue;
			}
			if (close_pipe) std::fclose(close_pipe);
			if (close_head) std::fclose(close_head);
			if (close_pipe || close_head) {
				std::lock_guard<std::mutex> l(rec_q_mutex_);
				if (close_pipe) pipe_close_ = false;
				if (close_head) head_close_ = false;
			}
		}
	}
	void StopRecWriter()
	{
		pipe_on_ = false;
		rec_head_on_ = false;
		{
			std::lock_guard<std::mutex> l(rec_q_mutex_);
			rec_quit_ = true;
			pipe_close_ = true;
			head_close_ = true;
		}
		rec_q_cv_.notify_all();
		if (rec_thread_.joinable()) rec_thread_.join();
	}
	void Pipe(const char *stage, int64_t dev_us, std::initializer_list<double> vals)
	{
		if (!pipe_on_.load(std::memory_order_acquire)) return;
		rec_producers_.fetch_add(1);
		if (!pipe_on_.load(std::memory_order_acquire)) {
			rec_producers_.fetch_sub(1);
			return;
		}
		RecLine line;
		line.dest = kRecPipe;
		int n = std::snprintf(line.text, sizeof(line.text), "%s,%lld,%lld", stage, (long long)HostUs(), (long long)dev_us);
		for (double v : vals) {
			if (n < 0 || n >= (int)sizeof(line.text) - 1) break;
			n += std::snprintf(line.text + n, sizeof(line.text) - n, ",%.6g", v);
		}
		if (n > 0) {
			if (n >= (int)sizeof(line.text)) n = (int)sizeof(line.text) - 1;
			line.n = (uint16_t)n;
			EnqueueRec(line);
		}
		rec_producers_.fetch_sub(1);
	}
	std::chrono::steady_clock::time_point rec_head_until_{};
	std::chrono::steady_clock::time_point rec_check_{}, rec_until_{};
	void RecordingCheck()
	{
		auto now = std::chrono::steady_clock::now();
		if (rec_fix_ && now > rec_until_) {
			if (ctrls_) ctrls_->SetRecording("");
			std::lock_guard<std::mutex> rl(rec_mutex_);
			std::fclose(rec_fix_.load());
			rec_fix_ = nullptr;
			if (rec_dots_) std::fclose(rec_dots_.load());
			rec_dots_ = nullptr;
			Log("[deoculus] controller recording done");
		}
		if (rec_head_on_ && now > rec_head_until_) {
			rec_head_on_ = false;
			{
				std::lock_guard<std::mutex> l(rec_q_mutex_);
				head_close_ = true;
			}
			rec_q_cv_.notify_one();
			Log("[deoculus] head recording done");
		}
		if (pipe_on_.load() && now > pipe_until_) {
			pipe_on_ = false;
			{
				std::lock_guard<std::mutex> l(rec_q_mutex_);
				pipe_close_ = true;
			}
			rec_q_cv_.notify_one();
			Log("[deoculus] pipeline recording done");
		}
		if (now - rec_check_ < std::chrono::seconds(1)) return;
		rec_check_ = now;
		{
			std::string pt = DriverRoot() + "\\record_pipeline";
			bool pipe_busy = pipe_on_.load();
			{
				std::lock_guard<std::mutex> l(rec_q_mutex_);
				pipe_busy = pipe_busy || pipe_close_;
			}
			if (!pipe_busy && GetFileAttributesA(pt.c_str()) != INVALID_FILE_ATTRIBUTES) {
				int secs = 30;
				if (FILE *tf = std::fopen(pt.c_str(), "rb")) { if (std::fscanf(tf, "%d", &secs) != 1) secs = 30; std::fclose(tf); }
				DeleteFileA(pt.c_str());
				if (FILE *pf = std::fopen((DriverRoot() + "\\slam\\pipeline.csv").c_str(), "w")) {
					static char vbuf[1 << 20];
					std::setvbuf(pf, vbuf, _IOFBF, sizeof(vbuf));
					std::fprintf(pf, "stage,host_us,dev_us,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,v12,v13,v14\n");
					EnsureRecWriter();
					{
						std::lock_guard<std::mutex> l(rec_q_mutex_);
						pipe_file_ = pf;
					}
					pipe_until_ = now + std::chrono::seconds(std::max(3, std::min(secs, 120)));
					pipe_on_ = true;
					Log("[deoculus] pipeline recording started (%d s)", secs);
				}
			}
		}
		{
			// head pose recording: while <driver>\\record_head exists (content = seconds), every pose
			// sent to SteamVR goes to slam\\rec_head.csv
			std::string ht = DriverRoot() + "\\record_head";
			bool head_busy = rec_head_on_.load();
			{
				std::lock_guard<std::mutex> l(rec_q_mutex_);
				head_busy = head_busy || head_close_;
			}
			if (!head_busy && GetFileAttributesA(ht.c_str()) != INVALID_FILE_ATTRIBUTES) {
				int secs = 20;
				if (FILE *tf = std::fopen(ht.c_str(), "rb")) { if (std::fscanf(tf, "%d", &secs) != 1) secs = 20; std::fclose(tf); }
				DeleteFileA(ht.c_str());
				if (FILE *hf = std::fopen((DriverRoot() + "\\slam\\rec_head.csv").c_str(), "w")) {
					static char hbuf[1 << 16];
					std::setvbuf(hf, hbuf, _IOFBF, sizeof(hbuf));
					std::fprintf(hf, "t_us,px,py,pz,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,slam_t_us,sx,sy,sz,resx,resy,resz\n");
					EnsureRecWriter();
					{
						std::lock_guard<std::mutex> l(rec_q_mutex_);
						head_file_ = hf;
					}
					rec_head_until_ = now + std::chrono::seconds(std::max(3, std::min(secs, 120)));
					rec_head_on_ = true;
					Log("[deoculus] head recording started (%d s)", secs);
				}
			}
		}
		std::string trig = DriverRoot() + "\\record_ctrl";
		if (GetFileAttributesA(trig.c_str()) == INVALID_FILE_ATTRIBUTES || rec_fix_ || !ctrls_) return;
		int secs = 60;
		if (FILE *tf = std::fopen(trig.c_str(), "rb")) { if (std::fscanf(tf, "%d", &secs) != 1) secs = 60; std::fclose(tf); }
		DeleteFileA(trig.c_str());
		std::string dir = DriverRoot() + "\\controllers";
		FILE *rf = std::fopen((dir + "\\rec_fixes.csv").c_str(), "w");
		if (!rf) return;
		std::fprintf(rf, "side,host_us,leds,cams,rms_px,px,py,pz,r00,r01,r02,r10,r11,r12,r20,r21,r22,cam_mask,hx,hy,hz,h00,h01,h02,h10,h11,h12,h20,h21,h22\n");
		ctrls_->SetRecording(dir + "\\rec_imu.csv");
		{
			std::lock_guard<std::mutex> rl(rec_mutex_);
			rec_fix_ = rf;
			if (FILE *df = std::fopen((dir + "\\rec_dots.csv").c_str(), "w")) {
				std::fprintf(df, "side,host_us,cam,trust,ox,oy,oz,dx,dy,dz,lx,ly,lz\n");
				rec_dots_ = df;
			}
		}
		rec_until_ = now + std::chrono::seconds(std::max(5, std::min(secs, 300)));
		Log("[deoculus] controller recording started (%d s)", secs);
	}

	// Controller-exposure frame: find the controllers' LEDs and solve their poses (constellation).
	void OnControllerFrame(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride)
	{
		const int64_t t_prep = CamNowUs();
		if (!leds_ || !ctrls_ || !dev_) return;
		for (int sd = 0; sd < 2; sd++)
			if (!leds_->HasModel(sd)) {
				std::string j = ctrls_->CalibrationJson(sd);
				if (!j.empty()) leds_->SetLedModel(sd, j);
			}
		const int64_t frame_us = (int64_t)m.frame_ts + cam_epoch_offset_us_;
		Quat qh;
		if (!dev_->OrientationAt(frame_us, &qh)) {
			CamTimes().Add(kCtrlPrep, CamNowUs() - t_prep);
			return;
		}
		Mat3d R_wh = QuatToMat(qh), R_hw;
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++) R_hw.m[i * 3 + j] = R_wh.m[j * 3 + i];
		// frame time on the host clock: the headset IMU's newest sample is ~now
		const int64_t now_host_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
		                                std::chrono::steady_clock::now().time_since_epoch()).count();
		const int64_t frame_host_us = now_host_us - (dev_->LastImuDeviceUs() - frame_us);
		Mat3d Rc[2];
		const Mat3d *cw[2] = {nullptr, nullptr};
		for (int sd = 0; sd < 2; sd++) {
			ControllerState cs = ctrls_->Get(sd);
			if (!cs.online || !cs.calibrated) continue;
			// controller orientation at the moment the frame was exposed, not now
			Quat qc = cs.orientation;
			void *tp = touch_ptr_[sd].load();
			ctrls_->OrientationAt(sd, frame_host_us + (tp ? TouchTimeOffsetUs(tp) : 0), &qc);
			Rc[sd] = QuatToMat(qc);
			cw[sd] = &Rc[sd];
		}
		// headset position at the frame's exposure time (not "now": the head moves in the ~20 ms
		// since, and that would shift every controller fix with the head)
		Vec3 p_head;
		if (!HeadPosAt(frame_host_us, &p_head)) {
			DriverPose_t head = MakePose(dev_->GetState());
			p_head = {head.vecPosition[0], head.vecPosition[1], head.vecPosition[2]};
		}
		Vec3 dfi{dev_->device_from_imu_t[0], dev_->device_from_imu_t[1], dev_->device_from_imu_t[2]};
		Vec3 p_imu = Add3(p_head, MatVec(R_wh, dfi));
		// where each controller should be now, from its accelerometer-bridged estimate -> head frame
		Vec3 hint_h[2];
		const Vec3 *hint[2] = {nullptr, nullptr};
		Mat3d hintR_h[2];
		const Mat3d *hint_R[2] = {nullptr, nullptr}; // with rotation (filter): for frames with few LEDs
		for (int sd = 0; sd < 2; sd++) {
				Vec3 pw;
				void *tp = touch_ptr_[sd].load();
				Mat3d Rw;
				if (tp && g_controller_dots.load() && TouchPredictPoseAt(tp, frame_host_us, &pw, Rw.m)) {
					hint_h[sd] = MatVec(R_hw, {pw.x - p_imu.x, pw.y - p_imu.y, pw.z - p_imu.z});
					hint[sd] = &hint_h[sd];
					hintR_h[sd] = MatMul3(R_hw, Rw);
					hint_R[sd] = &hintR_h[sd];
				} else if (tp && TouchPredictAt(tp, frame_host_us, &pw)) {
					hint_h[sd] = MatVec(R_hw, {pw.x - p_imu.x, pw.y - p_imu.y, pw.z - p_imu.z});
					hint[sd] = &hint_h[sd];
				}
				// A still controller stays where the last two-camera fix put it. Turning the head
				// moves it in the headset frame, but not in the room. Seeding from that held place
				// keeps a one-camera depth slip from becoming the next stereo solve's starting pose.
				ControllerState cst = ctrls_->Get(sd);
				if (cst.still && hold_ok_[sd]) {
					hint_h[sd] = MatVec(R_hw, {hold_pw_[sd].x - p_imu.x, hold_pw_[sd].y - p_imu.y, hold_pw_[sd].z - p_imu.z});
					hint[sd] = &hint_h[sd];
				} else if (!cst.still) {
					hold_ok_[sd] = false;
				}
			}
		CamTimes().Add(kCtrlPrep, CamNowUs() - t_prep);
		{
			CamSpan process(kCtrlProcess);
			leds_->ProcessFrame(img, w, h, stride, m.slam_exposure, frame_us, R_hw, cw, hint, hint_R);
		}
		const int64_t t_after = CamNowUs();
		PublishStatus();
		// frames with only 2-4 LEDs of a controller: its dots go to the filter one by one
		for (int sd = 0; sd < 2; sd++) {
			if (leds_->dots[sd].size() < 2) continue;
			void *tp = touch_ptr_[sd].load();
			if (!tp) continue;
			TouchDots(tp, frame_host_us, WorldDots(sd, leds_->dots[sd], p_imu, R_wh));
		}
		if (lights_) {
			// The light map gets the head position without its own correction (so it measures the
			// total drift, and can't chase itself); the correction then moves toward its estimate at
			// most 2 cm/s - Basalt drifts 1-2 cm per minute, so this never shows as a jump.
			Vec3 lc;
			{
				std::lock_guard<std::mutex> lk(lc_mutex_);
				lc = lc_applied_;
			}
			lights_->Update(frame_us, {p_imu.x - lc.x, p_imu.y - lc.y, p_imu.z - lc.z}, R_wh, leds_->lights);
			Vec3 target{0, 0, 0};
			const Vec3 d = lights_->Drift();
			const double dn = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
			const bool trusted = lights_->Confirmed() > 0 && lights_->RecentResidualMm() < 15 && dn < 0.20;
			if (g_light_correction.load()) target = trusted ? d : lc; // not trusted right now: hold
			const double dt = lc_last_us_ ? std::min(0.1, std::max(0.0, (frame_us - lc_last_us_) * 1e-6)) : 0;
			lc_last_us_ = frame_us;
			Vec3 step{target.x - lc.x, target.y - lc.y, target.z - lc.z};
			const double sl = std::sqrt(step.x * step.x + step.y * step.y + step.z * step.z), lim = 0.02 * dt;
			if (sl > lim && sl > 0) step = {step.x * lim / sl, step.y * lim / sl, step.z * lim / sl};
			std::lock_guard<std::mutex> lk(lc_mutex_);
			lc_applied_ = {lc.x + step.x, lc.y + step.y, lc.z + step.z};
		}
		auto host_now = std::chrono::steady_clock::now();
		std::lock_guard<std::mutex> lk(opt_mutex_);
		for (int sd = 0; sd < 2; sd++) {
			ConstellationPose cp = leds_->Get(sd);
			if (!cp.valid || cp.frame_us != frame_us) continue;
			OptPose &o = opt_[sd];
			Vec3 pw = Add3(p_imu, MatVec(R_wh, cp.t_head));
			ControllerState cst = ctrls_->Get(sd);
			const bool stereo = cp.cams >= 2 && cp.leds >= 7 && cp.rms_px < 1.2;
			if (cst.still && stereo && !hold_ok_[sd]) {
				hold_pw_[sd] = pw;
				hold_ok_[sd] = true;
			}
			bool held = false;
			if (cst.still && hold_ok_[sd]) {
				const double dx = pw.x - hold_pw_[sd].x, dy = pw.y - hold_pw_[sd].y, dz = pw.z - hold_pw_[sd].z;
				const double err = std::sqrt(dx * dx + dy * dy + dz * dz);
				// One camera cannot measure distance well enough to move a controller that is not
				// moving. A two-camera fit that landed somewhere else is the slipped solve, not motion.
				// But if fits keep landing somewhere else, it did move: let go.
				hold_miss_[sd] = err > 0.02 ? hold_miss_[sd] + 1 : 0;
				if (hold_miss_[sd] >= 8) {
					hold_ok_[sd] = false;
					hold_miss_[sd] = 0;
				} else if (cp.cams < 2 || err > 0.04) {
					pw = hold_pw_[sd];
					held = true;
				}
			} else if (!cst.still) {
				hold_ok_[sd] = false;
			}
			if (void *tp = touch_ptr_[sd].load()) {
				Mat3d Rw = MatMul3(R_wh, cp.R_head);
				// one camera: tell the filter the line of sight (from the headset, close enough to the
				// camera), along which this fix's distance is loose
				Vec3 los{pw.x - p_imu.x, pw.y - p_imu.y, pw.z - p_imu.z};
				std::vector<ekf::Filter::Dot> rays;
				std::vector<ekf::Filter::Led> led_model;
				for (int l = 0; l < leds_->LedCount(sd); l++) {
					const Vec3 lp = leds_->LedPos(sd, l), ln = leds_->LedNormal(sd, l);
					led_model.push_back({{lp.x, lp.y, lp.z}, {ln.x, ln.y, ln.z}});
				}
				if (g_camera_blend.load() && !held) rays = WorldDots(sd, cp.rays, p_imu, R_wh);
				TouchFix(tp, frame_host_us, pw, Rw.m, cp.leds, held ? 2 : cp.cams, held ? nullptr : (cp.cams == 1 ? &los : nullptr),
				         rays.empty() ? nullptr : &rays, cp.rms_px, &led_model);
				if (rec_dots_) {
					// every dot the fit used, for replaying the filter offline
					std::lock_guard<std::mutex> rl(rec_mutex_);
					if (rec_dots_)
						for (const auto &d : WorldDots(sd, cp.rays, p_imu, R_wh))
							std::fprintf(rec_dots_.load(), "%d,%lld,%d,%.4f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n", sd, (long long)frame_host_us, d.cam,
							             d.trust, d.o.x, d.o.y, d.o.z, d.d.x, d.d.y, d.d.z, d.led.x, d.led.y, d.led.z);
				}
			}
			if (rec_fix_) {
				std::lock_guard<std::mutex> rl(rec_mutex_);
				Mat3d Rw = MatMul3(R_wh, cp.R_head);
				// + which cameras, and the headset IMU pose at the frame (to put errors in camera frames)
				if (rec_fix_) std::fprintf(rec_fix_.load(), "%d,%lld,%d,%d,%.3f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", sd,
				             (long long)frame_host_us, cp.leds, cp.cams, cp.rms_px, pw.x, pw.y, pw.z, Rw.m[0], Rw.m[1], Rw.m[2],
				             Rw.m[3], Rw.m[4], Rw.m[5], Rw.m[6], Rw.m[7], Rw.m[8], cp.cam_mask, p_imu.x, p_imu.y, p_imu.z,
				             R_wh.m[0], R_wh.m[1], R_wh.m[2], R_wh.m[3], R_wh.m[4], R_wh.m[5], R_wh.m[6], R_wh.m[7], R_wh.m[8]);
			}
			double dt = o.valid ? (frame_us - o.frame_us) * 1e-6 : 0;
			double jump = o.valid ? std::sqrt((pw.x - o.p.x) * (pw.x - o.p.x) + (pw.y - o.p.y) * (pw.y - o.p.y) + (pw.z - o.p.z) * (pw.z - o.p.z)) : 0;
			if (o.valid && dt > 0 && dt < 0.2 && jump < 0.15) {
				Vec3 v{(pw.x - o.p.x) / dt, (pw.y - o.p.y) / dt, (pw.z - o.p.z) / dt};
				o.v = {0.6 * o.v.x + 0.4 * v.x, 0.6 * o.v.y + 0.4 * v.y, 0.6 * o.v.z + 0.4 * v.z};
			} else {
				o.v = {0, 0, 0};
			}
			o.valid = true;
			o.frame_us = frame_us;
			o.host = host_now;
			o.frame_host_us = frame_host_us;
			o.p = pw;
			o.R = MatMul3(R_wh, cp.R_head);
			o.leds = cp.leds;
		}
		CamTimes().Add(kCtrlAfter, CamNowUs() - t_after);
	}
	// LED dots from the headset IMU frame to the world
	std::vector<ekf::Filter::Dot> WorldDots(int sd, const std::vector<DotObs> &in, const Vec3 &p_imu, const Mat3d &R_wh)
	{
		std::vector<ekf::Filter::Dot> out;
		for (auto &d : in) {
			const Vec3 o = Add3(p_imu, MatVec(R_wh, d.o)), r = MatVec(R_wh, d.d), l = leds_->LedPos(sd, d.led);
			out.push_back({{o.x, o.y, o.z}, {r.x, r.y, r.z}, {l.x, l.y, l.z}, d.trust, d.cam});
		}
		return out;
	}
	static Mat3d QuatToMat(const Quat &q)
	{
		Mat3d r;
		double w = q.w, x = q.x, y = q.y, z = q.z;
		double *m = r.m;
		m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y - w * z); m[2] = 2 * (x * z + w * y);
		m[3] = 2 * (x * y + w * z); m[4] = 1 - 2 * (x * x + z * z); m[5] = 2 * (y * z - w * x);
		m[6] = 2 * (x * z - w * y); m[7] = 2 * (y * z + w * x); m[8] = 1 - 2 * (x * x + y * y);
		return r;
	}
	static Vec3 MatVec(const Mat3d &a, const Vec3 &v)
	{
		return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
		        a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
	}
	static Mat3d MatMul3(const Mat3d &a, const Mat3d &b)
	{
		Mat3d r;
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
		return r;
	}
	static Vec3 Add3(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }

public:
	struct OptPose {
		bool valid = false;
		int64_t frame_us = 0;
		std::chrono::steady_clock::time_point host{};
		int64_t frame_host_us = 0; // exposure time on the host clock
		Vec3 p, v;   // world position (controller LED-model origin), velocity
		Mat3d R;     // world <- controller
		int leds = 0;
	};
	// latest camera-tracked pose of a controller (valid = seen recently)
	// controller objects (set by the provider once created): position prediction for LED tracking
	std::atomic<void *> touch_ptr_[2] = {nullptr, nullptr};

	OptPose GetOptical(int side)
	{
		std::lock_guard<std::mutex> lk(opt_mutex_);
		OptPose o = opt_[side];
		if (o.valid && std::chrono::steady_clock::now() - o.host > std::chrono::milliseconds(250)) o.valid = false;
		return o;
	}

	// Background writer for frame dumps
	struct DumpJob { std::string path, meta_path, meta; int w = 0, h = 0; std::vector<uint8_t> img; };
	std::mutex dump_mutex_;
	std::condition_variable dump_cv_;
	std::deque<DumpJob> dump_q_;
	std::thread dump_thread_;
	bool dump_quit_ = false;
	int dump_dropped_ = 0;
	void QueueDump(DumpJob &&job)
	{
		std::lock_guard<std::mutex> l(dump_mutex_);
		if (!dump_thread_.joinable()) dump_thread_ = std::thread([this] { DumpWriter(); });
		if (dump_q_.size() >= 120) { // ~330 MB waiting: the disk can't keep up, skip this one
			if (dump_dropped_++ % 30 == 0) Log("[deoculus cam] frame dump: disk too slow, skipping frames (%d so far)", dump_dropped_);
			return;
		}
		dump_q_.push_back(std::move(job));
		dump_cv_.notify_one();
	}
	void DumpWriter()
	{
		for (;;) {
			DumpJob j;
			{
				std::unique_lock<std::mutex> l(dump_mutex_);
				dump_cv_.wait(l, [this] { return dump_quit_ || !dump_q_.empty(); });
				if (dump_q_.empty()) return; // quitting
				j = std::move(dump_q_.front());
				dump_q_.pop_front();
			}
			if (FILE *f = std::fopen(j.path.c_str(), "wb")) {
				std::fprintf(f, "P5\n%d %d\n255\n", j.w, j.h);
				std::fwrite(j.img.data(), 1, j.img.size(), f);
				std::fclose(f);
			}
			if (!j.meta.empty())
				if (FILE *mf = std::fopen(j.meta_path.c_str(), "a")) {
					std::fputs(j.meta.c_str(), mf);
					std::fclose(mf);
				}
		}
	}
	static void Appendf(std::string &out, const char *fmt, ...)
	{
		char buf[512];
		va_list ap;
		va_start(ap, fmt);
		int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
		va_end(ap);
		if (n > 0) out.append(buf, (size_t)std::min(n, (int)sizeof(buf) - 1));
	}

	// Saves the next frames as binary PGM + a metadata line, when <driver>\dump_frames exists.
	void DumpFrame(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride, bool ctrl)
	{
		std::lock_guard<std::mutex> dump_frame_lock(dump_frame_mu_);
		auto now = std::chrono::steady_clock::now();
		if (dump_left_ <= 0) {
			if (now - last_dump_check_ < std::chrono::milliseconds(500)) return;
			last_dump_check_ = now;
			std::string trig = DriverRoot() + "\\dump_frames";
			if (GetFileAttributesA(trig.c_str()) == INVALID_FILE_ATTRIBUTES) return;
			// file content = number of controller frames to save (controller frames only);
			// empty = 24 frames of both types
			int want = 0;
			if (FILE *tf = std::fopen(trig.c_str(), "rb")) { if (std::fscanf(tf, "%d", &want) != 1) want = 0; std::fclose(tf); }
			DeleteFileA(trig.c_str());
			dump_ctrl_only_ = want > 0;
			dump_dir_ = DriverRoot() + (dump_ctrl_only_ ? "\\frames_motion" : "\\frames");
			CreateDirectoryA(dump_dir_.c_str(), nullptr);
			DeleteFileA((dump_dir_ + "\\frames.txt").c_str());
			dump_left_ = dump_ctrl_only_ ? std::min(want, 300) : 24;
			Log("[deoculus cam] dumping %d frames to %s", dump_left_, dump_dir_.c_str());
		}
		if (dump_ctrl_only_ && !ctrl) return;
		char name[64];
		std::snprintf(name, sizeof(name), "\\%s_%05u.pgm", ctrl ? "ctrl" : "slam", (unsigned)m.frame_ctr);
		// The camera thread only copies the frame; a writer thread puts it on disk. Writing ~2.7 MB
		// per frame here stalled the camera stream (the camera watchdog then restarted it, and head
		// tracking stopped).
		DumpJob job;
		job.path = dump_dir_ + name;
		job.meta_path = dump_dir_ + "\\frames.txt";
		job.w = w;
		job.h = h;
		job.img.resize((size_t)w * h);
		for (int y = 0; y < h; y++) std::memcpy(&job.img[(size_t)y * w], img + (size_t)y * stride, (size_t)w);
		std::string &mf = job.meta;
		{
			HeadState st = dev_ ? dev_->GetState() : HeadState{};
			Quat qf;
			if (dev_ && dev_->OrientationAt((int64_t)m.frame_ts + cam_epoch_offset_us_, &qf)) st.orientation = qf; // at the frame time
			Appendf(mf, "%s ctr %u ts_us %llu type 0x%02x exp %u %u %u %u %u gain %u %u %u %u %u head_q %.6f %.6f %.6f %.6f",
			             name + 1, (unsigned)m.frame_ctr, (unsigned long long)m.frame_ts, m.frame_type, m.slam_exposure[0],
			             m.slam_exposure[1], m.slam_exposure[2], m.slam_exposure[3], m.slam_exposure[4], m.slam_gain[0],
			             m.slam_gain[1], m.slam_gain[2], m.slam_gain[3], m.slam_gain[4], st.orientation.w,
			             st.orientation.x, st.orientation.y, st.orientation.z);
			if (ctrls_)
				for (int s = 0; s < 2; s++) {
					ControllerState cs = ctrls_->Get(s);
					// controller orientation at the frame time (host clock via the headset IMU clock)
					if (dev_) {
						int64_t now_h = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
						                    std::chrono::steady_clock::now().time_since_epoch()).count();
						int64_t fh = now_h - (dev_->LastImuDeviceUs() - ((int64_t)m.frame_ts + cam_epoch_offset_us_));
						ctrls_->OrientationAt(s, fh, &cs.orientation);
					}
					Appendf(mf, " ctrl%d %d q %.6f %.6f %.6f %.6f", s, cs.online ? 1 : 0, cs.orientation.w,
					             cs.orientation.x, cs.orientation.y, cs.orientation.z);
				}
			Appendf(mf, "\n");
		}
		QueueDump(std::move(job));
		if (--dump_left_ == 0) Log("[deoculus cam] frame dump done (written in the background)");
	}

	// Auto-exposure for the head-tracking frames: aim each camera's median brightness at ~110
	// (a bright room otherwise washes the texture out to white, and Basalt loses it). Exposure is
	// changed first (shorter also means less motion blur), gain only at the ends of its range.
	int ae_count_ = 0;
	std::chrono::steady_clock::time_point ae_log_{};
	void AutoExposure(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride)
	{
		if (!ae_enabled_ || (++ae_count_ % 3)) return; // every 3rd head-tracking frame (~10 per second)
		static const char *nm[5] = {"top", "side-left", "front-right", "front-left", "side-right"};
		char msg[512];
		int ml = 0;
		bool changed = false;
		int want_e[5], want_g[5];
		if (!ae_base_ok_) {
			for (int cam = 0; cam < 5; cam++) { ae_base_e_[cam] = dev_->SlamExposure(cam); ae_base_g_[cam] = dev_->SlamGain(cam); }
			ae_base_ok_ = true;
		}
		for (int cam = 0; cam < 5; cam++) { want_e[cam] = ae_base_e_[cam]; want_g[cam] = ae_base_g_[cam]; }
		for (int cam = 0; cam < 5; cam++) {
			int x0 = RiftSCamera::ViewX(cam), y0 = RiftSCamera::ViewY(m, cam);
			if (x0 + 640 > w || y0 + 480 > h) continue;
			int hist[256] = {0}, n = 0;
			for (int y = 8; y < 480; y += 8)
				for (int x = 8; x < 640; x += 8) { hist[img[(size_t)(y0 + y) * stride + x0 + x]]++; n++; }
			int acc = 0, med = 0, sat = 0;
			for (int v = 0; v < 256; v++) { acc += hist[v]; if (acc >= n / 2) { med = v; break; } }
			for (int v = 250; v < 256; v++) sat += hist[v];
			double satf = (double)sat / n;
			// how much brighter / darker we want it; too many white pixels counts as "too bright"
			double ratio = 110.0 / std::max(med, 1);
			if (satf > 0.05) ratio = std::min(ratio, 0.85);
			if (ratio > 0.87 && ratio < 1.15 && satf <= 0.05) { // close enough
				if (ml < 400) ml += std::snprintf(msg + ml, sizeof(msg) - ml, " %s %d", nm[cam], med);
				continue;
			}
			ratio = std::max(0.75, std::min(1.3, ratio));
			// the motion cap is shortening this camera's exposure right now: its image is darker on
			// purpose; leave the brightness setting alone until the head is still again
			if (dev_->SlamExposure(cam) < ae_base_e_[cam] * 95 / 100) {
				if (ml < 400) ml += std::snprintf(msg + ml, sizeof(msg) - ml, " %s %d (motion)", nm[cam], med);
				continue;
			}
			int e = ae_base_e_[cam], g = ae_base_g_[cam];
			int ne = (int)(e * ratio), ng = g;
			const int kMinExp = 300, kMaxExp = 14003;
			if (ne > kMaxExp) { ng = std::min(240, (int)(g * (double)ne / kMaxExp)); ne = kMaxExp; }
			if (ne < kMinExp) { ng = std::max(16, (int)(g * (double)ne / kMinExp)); ne = kMinExp; }
			if (ne > kMinExp && ng < 240 && ratio > 1) { ng = std::min(240, (int)(g * ratio)); ne = e; } // raise gain back first
			want_e[cam] = ne;
			want_g[cam] = ng;
			if (ml < 400) ml += std::snprintf(msg + ml, sizeof(msg) - ml, " %s %d", nm[cam], med);
		}
		// The cameras Basalt uses must expose for the same time: it gets one timestamp per frame set,
		// and with different exposure lengths their images are effectively taken at different moments
		// (that showed as up/down bobbing when moving sideways with the top camera in). They all take
		// the front pair's exposure; the others adjust on their own.
		bool in_slam[5] = {false, false, true, true, false};
		if (slam_cams_ >= 3) in_slam[0] = true;
		if (slam_cams_ >= 5) in_slam[1] = in_slam[4] = true;
		const int fe = (want_e[2] + want_e[3]) / 2, fg = (want_g[2] + want_g[3]) / 2;
		for (int cam = 0; cam < 5; cam++) {
			int ne = in_slam[cam] ? fe : want_e[cam], ng = in_slam[cam] ? fg : want_g[cam];
			if (ne != ae_base_e_[cam] || ng != ae_base_g_[cam]) changed = true;
			ae_base_e_[cam] = ne;
			ae_base_g_[cam] = ng;
		}
		ApplyExposure();
		if (ml < 400) ml += std::snprintf(msg + ml, sizeof(msg) - ml, " | head-tracking cameras exp %d gain %d", fe, fg);
		auto now = std::chrono::steady_clock::now();
		if (changed && now - ae_log_ > std::chrono::seconds(5)) {
			ae_log_ = now;
			Log("[deoculus cam] auto-exposure: median brightness%s", msg);
		}
	}
	bool ae_enabled_ = true;
	bool slam_mid_exposure_ = false; // the camera timestamp already marks mid-exposure (tested against a Vive tracker)
	std::atomic<double> cam_time_offset_ms_{0.0};
	std::atomic<bool> cam_time_restart_{false};
	// Exposure the brightness loop wants (above) and what is applied: that, shortened while the head
	// turns fast. A long exposure smears the image as the head turns (14 ms in a dim room: ~8 px at
	// 3 rad/s), and Basalt's tracked details slide with the smear - measured: 22 cm of position
	// drift in 8 s of head shaking in a dim room, 5 cm with the room light on. The cap keeps the
	// smear under ~2.5 px (tuning "max_motion_blur_px"); gain makes up what it can.
	int ae_base_e_[5] = {0}, ae_base_g_[5] = {0};
	std::atomic<bool> ae_base_ok_{false};
	double omega_hold_ = 0;
	std::chrono::steady_clock::time_point omega_t_{};
	std::atomic<double> max_blur_px_{0};
	void ApplyExposure()
	{
		if (!ae_enabled_ || !ae_base_ok_ || !dev_) return;
		// fastest head turn of the last ~0.5 s (a shake reverses direction; hold through the turnarounds)
		const Vec3 w = dev_->GetState().angular_vel;
		const double om = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
		auto now = std::chrono::steady_clock::now();
		const double dt = omega_t_.time_since_epoch().count() ? std::chrono::duration<double>(now - omega_t_).count() : 0;
		omega_t_ = now;
		omega_hold_ = std::max(om, omega_hold_ * std::exp(-dt / 0.3));
		const double blur = max_blur_px_.load();
		const int kMinExp = 300;
		int cap = 1 << 30;
		if (blur > 0 && omega_hold_ > 0.05) cap = std::max(kMinExp, (int)(blur / (omega_hold_ * 190.0) * 1e6)); // us; ~190 px per radian
		for (int cam = 0; cam < 5; cam++) {
			int ne = std::min(ae_base_e_[cam], cap), ng = ae_base_g_[cam];
			if (ne < ae_base_e_[cam]) ng = std::min(240, (int)(ng * (double)ae_base_e_[cam] / std::max(ne, 1))); // gain makes up what it can
			if (ne != dev_->SlamExposure(cam) || ng != dev_->SlamGain(cam)) dev_->SetSlamExposure(cam, (uint16_t)ne, (uint8_t)ng);
		}
	}

	// Passthrough view (the tuner's "Passthrough" button, 09-lens-tuner.py): the front-left and
	// front-right views go into the shared memory "deoculus_passthrough" while a viewer keeps its
	// heartbeat fresh; nothing is copied otherwise. Layout (little-endian): u32 magic 'DOPT',
	// u32 version, u32 seq (odd while writing), u32 width, u32 height, u32 count, u64 heartbeat
	// (viewer, GetTickCount64 ms), u32 mode (viewer: 0 head-tracking frames, 1 controller frames),
	// u32 frame type, u32 exposure, u32 gain; images from byte 64, front-left then front-right.
	// Camera-overlap status for the tuner's panel: shared memory "deoculus_status". Layout: u32 magic
	// 'DOST', u32 seq (odd while writing), then per controller (left, right) 8 x i32: tracked,
	// cameras used (bit = calibration index), LEDs used, LEDs seen per camera (front-left,
	// front-right, side-left, side-right, top).
	HANDLE st_map_ = nullptr;
	uint8_t *st_mem_ = nullptr;
	bool st_tried_ = false;
	void PublishStatus()
	{
		if (!st_mem_) {
			if (st_tried_ || !leds_) return;
			st_tried_ = true;
			st_map_ = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 256, "deoculus_status");
			if (!st_map_) return;
			st_mem_ = (uint8_t *)MapViewOfFile(st_map_, FILE_MAP_ALL_ACCESS, 0, 0, 256);
			if (!st_mem_) { CloseHandle(st_map_); st_map_ = nullptr; return; }
			const uint32_t magic = 0x54534F44u;
			std::memcpy(st_mem_, &magic, 4);
		}
		volatile LONG *seq = (volatile LONG *)(st_mem_ + 4);
		InterlockedIncrement(seq);
		for (int sd = 0; sd < 2; sd++) {
			ConstellationPose cp = leds_->Get(sd);
			int32_t v[8] = {cp.valid ? 1 : 0, cp.valid ? cp.cam_mask : 0, cp.valid ? cp.leds : 0,
			                leds_->vis[sd][0], leds_->vis[sd][1], leds_->vis[sd][2], leds_->vis[sd][3], leds_->vis[sd][4]};
			std::memcpy(st_mem_ + 8 + sd * 32, v, sizeof(v));
		}
		InterlockedIncrement(seq);
	}

	static constexpr size_t kPtHdr = 64, kPtImg = 640 * 480, kPtSize = kPtHdr + 2 * kPtImg;
	HANDLE pt_map_ = nullptr;
	uint8_t *pt_mem_ = nullptr;
	bool pt_tried_ = false;
	std::mutex pt_mu_;
	void PublishPassthrough(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride, bool ctrl)
	{
		std::lock_guard<std::mutex> pt_lock(pt_mu_);
		if (!pt_mem_) {
			if (pt_tried_) return;
			pt_tried_ = true;
			pt_map_ = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, (DWORD)kPtSize,
			                             "deoculus_passthrough");
			if (!pt_map_) {
				Log("[deoculus cam] passthrough: no shared memory (error %lu)", GetLastError());
				return;
			}
			pt_mem_ = (uint8_t *)MapViewOfFile(pt_map_, FILE_MAP_ALL_ACCESS, 0, 0, kPtSize);
			if (!pt_mem_) {
				CloseHandle(pt_map_);
				pt_map_ = nullptr;
				return;
			}
			const uint32_t magic = 0x54504F44u, ver = 1, pw = 640, ph = 480, cnt = 2;
			std::memcpy(pt_mem_ + 0, &magic, 4);
			std::memcpy(pt_mem_ + 4, &ver, 4);
			std::memcpy(pt_mem_ + 12, &pw, 4);
			std::memcpy(pt_mem_ + 16, &ph, 4);
			std::memcpy(pt_mem_ + 20, &cnt, 4);
		}
		uint64_t hb;
		uint32_t mode;
		std::memcpy(&hb, pt_mem_ + 24, 8);
		std::memcpy(&mode, pt_mem_ + 32, 4);
		if (hb == 0 || GetTickCount64() - hb > 1500) return; // no viewer
		if ((mode == 1) != ctrl) return;
		static const int kIds[2] = {3, 2}; // front-left, front-right
		for (int i = 0; i < 2; i++)
			if (RiftSCamera::ViewX(kIds[i]) + 640 > w || RiftSCamera::ViewY(m, kIds[i]) + 480 > h) return;
		volatile LONG *seq = (volatile LONG *)(pt_mem_ + 8);
		InterlockedIncrement(seq); // odd: being written
		for (int i = 0; i < 2; i++) {
			const int x0 = RiftSCamera::ViewX(kIds[i]), y0 = RiftSCamera::ViewY(m, kIds[i]);
			uint8_t *dst = pt_mem_ + kPtHdr + i * kPtImg;
			for (int y = 0; y < 480; y++) std::memcpy(dst + (size_t)y * 640, img + (size_t)(y0 + y) * stride + x0, 640);
		}
		const uint32_t ft = m.frame_type, ex = m.slam_exposure[3], gn = m.slam_gain[3];
		std::memcpy(pt_mem_ + 36, &ft, 4);
		std::memcpy(pt_mem_ + 40, &ex, 4);
		std::memcpy(pt_mem_ + 44, &gn, 4);
		InterlockedIncrement(seq); // even: complete
	}

	void OnSlamFrame(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride)
	{
		CamSpan total(kSlamTotal);
		{
			CamSpan dump(kSlamDump);
			DumpFrame(m, img, w, h, stride, false);
		}
		{
			CamSpan ae(kSlamAe);
			AutoExposure(m, img, w, h, stride);
			ApplyExposure(); // motion cap: every frame, so it reacts within a frame or two
		}
		{
			CamSpan pass(kSlamPass);
			PublishPassthrough(m, img, w, h, stride, false);
		}
		// firmware camera ids in the calibration's order: front-left, front-right, then (5) side-left,
		// side-right, top, or (3) top
		static const int kCamIds5[5] = {3, 2, 1, 4, 0}, kCamIds3[3] = {3, 2, 0};
		SlamTracker *slam = slam_cur_.load();
		if (!slam) { slam_skip_[0]++; return; }
		int64_t imu_us = dev_->LastImuDeviceUs();
		if (imu_us == 0) { slam_skip_[1]++; return; } // no IMU yet
		// The camera and IMU timestamps are extended to 64 bits separately; keep them in one epoch.
		int64_t frame_us = (int64_t)m.frame_ts + cam_epoch_offset_us_;
		int64_t d = frame_us - imu_us;
		if (d < -((int64_t)1 << 31) || d > ((int64_t)1 << 31)) {
			const int64_t hi = (int64_t)0xffffffff00000000LL;
			cam_epoch_offset_us_ = (imu_us & hi) - ((int64_t)m.frame_ts & hi);
			frame_us = (int64_t)m.frame_ts + cam_epoch_offset_us_;
			Log("[deoculus slam] camera epoch offset %lld us", (long long)cam_epoch_offset_us_);
		}
		const uint32_t n = slam->CamCount();
		const uint8_t *ptrs[5] = {};
		const int64_t t_crop = CamNowUs();
		for (uint32_t i = 0; i < n; i++) {
			int id = n == 3 ? kCamIds3[i] : kCamIds5[i];
			int x0 = RiftSCamera::ViewX(id), y0 = RiftSCamera::ViewY(m, id);
			if (x0 + 640 > w || y0 + 480 > h) {
				CamTimes().Add(kSlamCrop, CamNowUs() - t_crop);
				slam_skip_[2]++;
				return;
			}
			for (int y = 0; y < 480; y++)
				std::memcpy(&cam_buf_[i][(size_t)y * 640], img + (size_t)(y0 + y) * stride + x0, 640);
			ptrs[i] = cam_buf_[i].data();
		}
		CamTimes().Add(kSlamCrop, CamNowUs() - t_crop);
		// Basalt wants the moment the image was taken: the middle of the exposure. The frame timestamp
		// marks the start (assumed; exposure in us), and with auto-exposure the exposure length keeps
		// changing, so the offset matters. Average of the two front cameras (one time per frame set).
		int64_t t_push = frame_us;
		if (slam_mid_exposure_) t_push += ((int64_t)m.slam_exposure[3] + (int64_t)m.slam_exposure[2]) / 4;
		// measured correction of the camera timestamp vs the IMU clock (tuning "camera_time_offset_ms",
		// found with 28-camera-timing-sweep.py against a Vive tracker)
		t_push += (int64_t)std::llround(cam_time_offset_ms_.load() * 1000.0);
		const int64_t t_push_us = CamNowUs();
		slam->PushFrames(t_push * 1000, ptrs, 640, 480, 640);
		if (n >= 2) {
			std::lock_guard<std::mutex> lk(hands_mutex_);
			if (hands_.Ok() && hands_.PictureWanted()) hands_.Picture(t_push, ptrs[0], ptrs[1]);
		}
		if (room_ && room_on_.load() && n >= 2 && room_->WantFrame(t_push, dev_->GetState().worn)) room_->Offer(t_push, ptrs[0], ptrs[1]);
		CamTimes().Add(kSlamPush, CamNowUs() - t_push_us);
		Pipe("frame", frame_us, {(double)t_push, (double)m.slam_exposure[3], (double)m.slam_exposure[2]});
	}

	// Rendering IPD: where SteamVR places the two virtual eyes (Index-style live update).
	void ApplyIpd()
	{
		if (id_ == k_unTrackedDeviceIndexInvalid) return;
		double half = ipd_mm_ / 2000.0;
		HmdMatrix34_t l = {}, r = {};
		for (int i = 0; i < 3; i++) l.m[i][i] = r.m[i][i] = 1.f;
		l.m[0][3] = (float)-half;
		r.m[0][3] = (float)half;
		VRServerDriverHost()->SetDisplayEyeToHead(id_, l, r);
		PropertyContainerHandle_t c = VRProperties()->TrackedDeviceToPropertyContainer(id_);
		VRProperties()->SetFloatProperty(c, Prop_UserIpdMeters_Float, (float)(ipd_mm_ / 1000.0));
		Log("[deoculus] IPD %.1f mm", ipd_mm_);
	}
	void StopUsb()
	{
		if (cam_) cam_->Stop();
		if (room_) room_->Stop(); // saves the map
		if (ctrls_) ctrls_->Stop();
		if (dev_) dev_->Stop();
		slam_cur_ = nullptr;
		if (slam_) slam_->Stop();
		for (auto &old : slam_old_) old->Stop();
		{
			std::lock_guard<std::mutex> l(dump_mutex_);
			dump_quit_ = true; // the writer finishes what's queued, then stops
		}
		dump_cv_.notify_all();
		if (dump_thread_.joinable()) dump_thread_.join();
		StopRecWriter();
		if (st_mem_) UnmapViewOfFile(st_mem_);
		if (st_map_) CloseHandle(st_map_);
		st_mem_ = nullptr;
		st_map_ = nullptr;
		if (pt_mem_) UnmapViewOfFile(pt_mem_);
		if (pt_map_) CloseHandle(pt_map_);
		pt_mem_ = nullptr;
		pt_map_ = nullptr;
	}

	// Tell games which parts of each eye image the lens never shows (hidden_area.h).
	void SetHiddenAreaMesh()
	{
		if (!VRSettings()->GetBool(kSection, "hidden_area")) {
			Log("[deoculus] hidden area mask: off");
			return;
		}
		LensParams L;
		{
			std::lock_guard<std::mutex> lk(lens_mutex_);
			L = lens_;
		}
		const double tv = std::max(L.fov_up, L.fov_down);
		CVRHiddenAreaHelpers helper(VRPropertiesRaw());
		for (int e = 0; e < 2; e++) {
			const EVREye eye = e == 0 ? Eye_Left : Eye_Right;
			HiddenArea m = BuildHiddenArea(frustum_[e], e == 0 ? L.fov_outer : L.fov_inner, e == 0 ? L.fov_inner : L.fov_outer, tv);
			const ETrackedPropertyError e1 = helper.SetHiddenArea(eye, k_eHiddenAreaMesh_Standard, m.standard.data(), (uint32_t)m.standard.size());
			const ETrackedPropertyError e2 = helper.SetHiddenArea(eye, k_eHiddenAreaMesh_Inverse, m.inverse.data(), (uint32_t)m.inverse.size());
			const ETrackedPropertyError e3 = helper.SetHiddenArea(eye, k_eHiddenAreaMesh_LineLoop, m.loop.data(), (uint32_t)m.loop.size());
			Log("[deoculus] hidden area mask, %s eye: %.1f%% of the image skipped (%d triangles, errors %d %d %d)",
			    e == 0 ? "left" : "right", 100 * m.hidden_fraction, (int)m.standard.size() / 3, (int)e1, (int)e2, (int)e3);
		}
	}

	// Just before a game frame is shown, SteamVR shifts it to the newest head position. Without a
	// depth image it treats the whole picture as a flat sheet 2 m away, so moving the view (space
	// drag most of all) zooms and skews everything. It takes the sheet's distance from the gaze
	// point instead when "gazeDepReprojectEnable2" is on, so give it a point far ahead: head
	// turns are still corrected, and the picture is no longer stretched by movement.
	// The Rift S has no eye tracking and this doesn't claim any: active/valid/tracked stay false.
	void CreateFarImagePoint(PropertyContainerHandle_t c)
	{
		const EVRInputError err = VRDriverInput()->CreateEyeTrackingComponent(c, "/eyetracking", &far_point_);
		if (err != VRInputError_None) {
			far_point_ = k_ulInvalidInputComponentHandle;
			Log("[deoculus] far image point: SteamVR refused the component (error %d)", (int)err);
		}
	}
	void UpdateFarImagePoint()
	{
		if (far_point_ == k_ulInvalidInputComponentHandle || id_ == k_unTrackedDeviceIndexInvalid) return;
		const auto now = std::chrono::steady_clock::now();
		const double dist = far_image_m_.load();
		if (dist == far_applied_m_ && now - far_sent_ < std::chrono::milliseconds(100)) return;
		far_sent_ = now;
		if (dist > 0) {
			VREyeTrackingData_t d = {};
			d.vGazeTarget.v[2] = (float)-dist; // head space: straight ahead
			const EVRInputError err = VRDriverInput()->UpdateEyeTrackingComponent(far_point_, &d, 0);
			if (err != far_err_) {
				far_err_ = err;
				if (err != VRInputError_None) Log("[deoculus] far image point: update failed (error %d)", (int)err);
			}
			if (err != VRInputError_None) return;
		}
		if (dist != far_applied_m_) {
			EVRSettingsError se = VRSettingsError_None;
			if (dist > 0) VRSettings()->SetBool("steamvr", "gazeDepReprojectEnable2", true, &se);
			else VRSettings()->RemoveKeyInSection("steamvr", "gazeDepReprojectEnable2", &se);
			if (dist > 0) Log("[deoculus] game image is shifted as if %.0f m away (setting error %d)", dist, (int)se);
			else Log("[deoculus] game image distance: SteamVR's own (setting error %d)", (int)se);
			far_applied_m_ = dist;
		}
	}
	// Other headsets don't feed the point, so the switch must not outlive this driver.
	void RemoveFarImagePoint()
	{
		EVRSettingsError se = VRSettingsError_None;
		if (far_applied_m_ > 0) VRSettings()->RemoveKeyInSection("steamvr", "gazeDepReprojectEnable2", &se);
		far_applied_m_ = -1;
	}

	// ---------------- ITrackedDeviceServerDriver ----------------
	EVRInitError Activate(uint32_t id) override
	{
		id_ = id;
		PropertyContainerHandle_t c = VRProperties()->TrackedDeviceToPropertyContainer(id);
		VRProperties()->SetStringProperty(c, Prop_ModelNumber_String, "Rift S (de-oculus)");
		VRProperties()->SetStringProperty(c, Prop_ManufacturerName_String, "de-oculus");
		VRProperties()->SetStringProperty(c, Prop_TrackingSystemName_String, "deoculus");
		VRProperties()->SetFloatProperty(c, Prop_DisplayFrequency_Float, refresh_);
		VRProperties()->SetFloatProperty(c, Prop_UserIpdMeters_Float, (float)(ipd_mm_ / 1000.0));
		VRProperties()->SetFloatProperty(c, Prop_UserHeadToEyeDepthMeters_Float, 0.f);
		VRProperties()->SetFloatProperty(c, Prop_SecondsFromVsyncToPhotons_Float, 0.011f);
		VRProperties()->SetInt32Property(c, Prop_EdidVendorID_Int32, edid_vid_);
		VRProperties()->SetInt32Property(c, Prop_EdidProductID_Int32, edid_pid_);
		VRProperties()->SetBoolProperty(c, Prop_IsOnDesktop_Bool, false);
		// SteamVR samples ComputeDistortion on a grid and interpolates between the points; the
		// default grid is coarse for these lenses, so ask for a denser one (setting, default 128)
		{
			int32_t mesh = VRSettings()->GetInt32(kSection, "distortion_mesh_resolution");
			if (mesh < 16 || mesh > 512) mesh = 128;
			VRProperties()->SetInt32Property(c, Prop_DistortionMeshResolution_Int32, mesh);
			Log("[deoculus] distortion mesh resolution %d", mesh);
		}
		VRProperties()->SetBoolProperty(c, Prop_DisplayDebugMode_Bool, false);
		VRProperties()->SetUint64Property(c, Prop_CurrentUniverseId_Uint64, 0xDE0C);
		ApplyIpd();
		SetHiddenAreaMesh();
		CreateFarImagePoint(c);
		Log("[deoculus] HMD activated as device %u", id);
		return VRInitError_None;
	}
	void Deactivate() override { id_ = k_unTrackedDeviceIndexInvalid; }
	void EnterStandby() override {}
	void *GetComponent(const char *name) override
	{
		if (std::strcmp(name, IVRDisplayComponent_Version) == 0) return static_cast<IVRDisplayComponent *>(this);
		return nullptr;
	}
	void DebugRequest(const char *, char *resp, uint32_t size) override { if (size) resp[0] = 0; }
	DriverPose_t GetPose() override { return MakePose(dev_ ? dev_->GetState() : HeadState{}); }

	DriverPose_t MakePose(const HeadState &st)
	{
		DriverPose_t p = {};
		p.poseIsValid = st.valid;
		p.result = st.valid ? TrackingResult_Running_OK : TrackingResult_Uninitialized;
		p.deviceIsConnected = true;
		p.qWorldFromDriverRotation.w = 1;
		// optional fixed rotation between the motion sensor's axes and the displays (live-tunable)
		{
			double dp, dy, dr;
			{
				std::lock_guard<std::mutex> lk(lens_mutex_);
				dp = disp_pitch_deg_; dy = disp_yaw_deg_; dr = disp_roll_deg_;
			}
			const double k = 3.14159265358979 / 360.0; // half-angle in radians per degree
			Quat qp{std::cos(dp * k), std::sin(dp * k), 0, 0}, qy{std::cos(dy * k), 0, std::sin(dy * k), 0},
			    qr{std::cos(dr * k), 0, 0, std::sin(dr * k)};
			Quat o = QMul(QMul(qy, qp), qr);
			p.qDriverFromHeadRotation.w = o.w; p.qDriverFromHeadRotation.x = o.x;
			p.qDriverFromHeadRotation.y = o.y; p.qDriverFromHeadRotation.z = o.z;
		}
		const Quat &q = st.orientation;
		p.qRotation.w = q.w; p.qRotation.x = q.x; p.qRotation.y = q.y; p.qRotation.z = q.z;
		// neck model: eyes neck_up above and neck_forward in front of the neck pivot (live-tunable)
		double ex = 0, ey, ez, vel_scale, eye_fwd;
		bool use_slam;
		{
			std::lock_guard<std::mutex> lk(lens_mutex_);
			eye_fwd = eye_forward_;
			use_slam = slam_position_;
			ey = neck_up_;
			ez = -neck_forward_;
			vel_scale = prediction_scale_;
		}
		// rotate (ex,ey,ez) by q
		double tx = 2 * (q.y * ez - q.z * ey), ty = 2 * (q.z * ex - q.x * ez), tz = 2 * (q.x * ey - q.y * ex);
		double rx = ex + q.w * tx + (q.y * tz - q.z * ty);
		double ry = ey + q.w * ty + (q.z * tx - q.x * tz);
		double rz = ez + q.w * tz + (q.x * ty - q.y * tx);
		p.vecPosition[0] = rx;
		p.vecPosition[1] = eye_height_ - ey + ry;
		p.vecPosition[2] = rz;
		bool slam_pos = false;
		bool have = false;
		int64_t t0 = 0;
		Vec3 p0, v0;
		{
			std::lock_guard<std::mutex> lk(slam_mutex_);
			if (slam_have_pos_) {
				have = true;
				t0 = slam_t_us_;
				p0 = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
				v0 = {slam_vel_[0], slam_vel_[1], slam_vel_[2]};
			}
		}
		if (have && dev_ && use_slam) {
			// IMU point: last Basalt pose, dead-reckoned with the accelerometer up to the newest
			// IMU sample, then a short straight-line step to "now". SteamVR predicts from there.
			int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
			                     std::chrono::steady_clock::now().time_since_epoch()).count();
			Vec3 pn = p0, vn{0, 0, 0};
			bool fresh = now_us - dev_->DeviceToHostUs(t0) < 500000;
			if (!fresh && have_last_head_pos_) {
				// camera position is stale (tracking lost or restarting): keep the headset where it
				// was; turning the head must not swing it around the frozen IMU point
				p.vecPosition[0] = last_head_pos_.x;
				p.vecPosition[1] = last_head_pos_.y;
				p.vecPosition[2] = last_head_pos_.z;
				slam_pos = true;
				goto pos_done;
			}
			// dead-reckon from a Basalt pose (t, p, v) to "now"
			auto predict = [&](int64_t ta, const Vec3 &pa, const Vec3 &va, Vec3 &po, Vec3 &vo) {
				int64_t t_last = dev_->PredictFrom(ta, pa, va, &po, &vo);
				double dt = (now_us - dev_->DeviceToHostUs(t_last)) * 1e-6;
				if (dt < 0) dt = 0;
				if (dt > 0.03) dt = 0.03;
				po = {po.x + vo.x * dt, po.y + vo.y * dt, po.z + vo.z * dt};
			};
			// head position filter (IMU + late camera positions, see head_kf.h); the older
			// bridge-and-glide below stays as the fallback and for A/B tests ("head_filter" 0)
			const bool use_kf = fresh && head_filter_.load() && HeadKFNow(now_us, pn, vn);
			if (fresh && !use_kf) predict(t0, p0, v0, pn, vn);
			// Smooth only the corrections, never the motion: each new Basalt pose (~70 ms late) makes
			// the accelerometer-bridged point jump by a few mm. Keep following the previous path and
			// blend that jump in over ~0.1 s; real head movement passes through untouched (no lag,
			// no slide after stopping).
			{
				std::lock_guard<std::mutex> lk(hfilt_mutex_);
				if (use_kf) hres_ = {0, 0, 0};
				if (Pushing() && fresh && !use_kf) {
					auto tnow = std::chrono::steady_clock::now();
					if (hfilt_ok_ && t0 != hfilt_t0_) {
						Vec3 po, vo;
						predict(hfilt_t0_, hfilt_p0_, hfilt_v0_, po, vo); // where the previous pose's path is now
						Vec3 jump{pn.x - po.x, pn.y - po.y, pn.z - po.z};
						double jl = std::sqrt(jump.x * jump.x + jump.y * jump.y + jump.z * jump.z);
						if (jl < 0.05) hres_ = {hres_.x + jump.x, hres_.y + jump.y, hres_.z + jump.z};
						else hres_ = {0, 0, 0}; // big jump (re-lock): take it as is
					}
					double dtf = hfilt_ok_ ? std::chrono::duration<double>(tnow - hfilt_t_).count() : 0;
					if (dtf > 0 && dtf < 0.2) {
						double k = std::exp(-dtf / 0.1);
						hres_ = {hres_.x * k, hres_.y * k, hres_.z * k};
					}
					hfilt_t_ = tnow;
					hfilt_t0_ = t0; hfilt_p0_ = p0; hfilt_v0_ = v0;
					hfilt_ok_ = true;
				}
				// the not-yet-blended part of the latest corrections is held back
				pn = {pn.x - hres_.x, pn.y - hres_.y, pn.z - hres_.z};
				// no velocity for SteamVR to extrapolate when practically still
				double spd = std::sqrt(vn.x * vn.x + vn.y * vn.y + vn.z * vn.z);
				double vs = std::max(0.0, std::min(1.0, (spd - 0.01) / 0.05));
				vn = {vn.x * vs, vn.y * vs, vn.z * vs};
			}
			// headset origin = IMU point + (head from IMU offset) rotated into the world
			// (+ optional extra distance from the headset origin forward to the eyes, tunable)
			Vec3 off = QRot(q, {-dev_->device_from_imu_t[0], -dev_->device_from_imu_t[1],
			                    -dev_->device_from_imu_t[2] - eye_fwd});
			Vec3 lcp;
			{
				std::lock_guard<std::mutex> lk(lc_mutex_);
				lcp = lc_applied_; // room-light drift correction (see OnControllerFrame)
			}
			p.vecPosition[0] = pn.x + off.x + lcp.x;
			p.vecPosition[1] = pn.y + off.y + lcp.y;
			p.vecPosition[2] = pn.z + off.z + lcp.z;
			// velocity of the origin = IMU velocity + w x offset (world frame)
			Vec3 ww = QRot(q, {st.angular_vel.x, st.angular_vel.y, st.angular_vel.z});
			p.vecVelocity[0] = (vn.x + ww.y * off.z - ww.z * off.y) * vel_scale;
			p.vecVelocity[1] = (vn.y + ww.z * off.x - ww.x * off.z) * vel_scale;
			p.vecVelocity[2] = (vn.z + ww.x * off.y - ww.y * off.x) * vel_scale;
			slam_pos = true;
			if (fresh) { last_head_pos_ = {p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]}; have_last_head_pos_ = true; }
		}
	pos_done:
		// SteamVR wants angular velocity in the device's own frame (see Monado's
		// steamvr_drv apply_pose); it predicts the pose forward with it.
		p.vecAngularVelocity[0] = st.angular_vel.x * vel_scale;
		p.vecAngularVelocity[1] = st.angular_vel.y * vel_scale;
		p.vecAngularVelocity[2] = st.angular_vel.z * vel_scale;
		// Linear velocity of the eyes from the neck model: v = w_world x (eye offset in world)
		if (!slam_pos) {
			const Vec3 wb{st.angular_vel.x * vel_scale, st.angular_vel.y * vel_scale, st.angular_vel.z * vel_scale};
			double ttx = 2 * (q.y * wb.z - q.z * wb.y), tty = 2 * (q.z * wb.x - q.x * wb.z), ttz = 2 * (q.x * wb.y - q.y * wb.x);
			double wx = wb.x + q.w * ttx + (q.y * ttz - q.z * tty);
			double wy = wb.y + q.w * tty + (q.z * ttx - q.x * ttz);
			double wz = wb.z + q.w * ttz + (q.x * tty - q.y * ttx);
			double ox = rx, oy = ry, oz = rz; // eye offset from the neck pivot, world frame
			p.vecVelocity[0] = wy * oz - wz * oy;
			p.vecVelocity[1] = wz * ox - wx * oz;
			p.vecVelocity[2] = wx * oy - wy * ox;
		}
		p.willDriftInYaw = true;
		return p;
	}
	// true only on the thread inside PushPose (other threads calling MakePose must not advance the filter)
	static bool &Pushing() { thread_local bool f = false; return f; }
	struct HP { int64_t t; Vec3 p; };
	static constexpr int kHP = 1024; // ~1-2 s of head poses
	HP hp_hist_[kHP];
	uint64_t hp_n_ = 0;
	std::mutex hp_mutex_;
	bool HeadPosAt(int64_t t, Vec3 *out)
	{
		std::lock_guard<std::mutex> hl(hp_mutex_);
		if (hp_n_ < 2) return false;
		uint64_t n = hp_n_ < (uint64_t)kHP ? hp_n_ : kHP;
		for (uint64_t i = 0; i + 1 < n; i++) {
			const HP &b = hp_hist_[(hp_n_ - 1 - i) % kHP], &a = hp_hist_[(hp_n_ - 2 - i) % kHP];
			if (a.t <= t && t <= b.t) {
				double f = b.t > a.t ? double(t - a.t) / double(b.t - a.t) : 0;
				*out = {a.p.x + (b.p.x - a.p.x) * f, a.p.y + (b.p.y - a.p.y) * f, a.p.z + (b.p.z - a.p.z) * f};
				return true;
			}
			if (b.t < t) return false; // newer than our history
		}
		return false;
	}

	// Angular acceleration (device frame) so SteamVR's prediction knows when a turn is slowing down:
	// without it a turn that stops sharply is predicted past where the head stopped (~1 deg at
	// 150 deg/s), which shows as a brief twist that then settles. Measured over ~10 ms.
	struct WSample { int64_t t; double w[3]; };
	WSample wh_[64];
	int wh_n_ = 0;
	std::atomic<bool> angular_accel_{true};
	bool slam_orient_logged_ = true; // tuning.json "angular_accel" (live)
	void AddAngularAcceleration(DriverPose_t &p)
	{
		if (!angular_accel_.load()) return; // (A/B switch: SteamVR then predicts with angular velocity only)
		int64_t now = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
		                  std::chrono::steady_clock::now().time_since_epoch()).count();
		WSample &cur = wh_[wh_n_++ % 64];
		cur.t = now;
		for (int k = 0; k < 3; k++) cur.w[k] = p.vecAngularVelocity[k];
		// the sample closest to 10 ms ago
		const WSample *old = nullptr;
		for (int i = 1; i < 64 && i < wh_n_; i++) {
			const WSample &s2 = wh_[(wh_n_ - 1 - i) % 64];
			old = &s2;
			if (now - s2.t >= 10000) break;
		}
		if (!old || now - old->t < 4000 || now - old->t > 50000) return;
		double dt = (now - old->t) * 1e-6, a[3], aw = 0, ww = 0;
		for (int k = 0; k < 3; k++) {
			a[k] = (cur.w[k] - old->w[k]) / dt;
			aw += a[k] * cur.w[k];
			ww += cur.w[k] * cur.w[k];
		}
		// slowing down: don't let the term predict past a stop (cap so w*L + a*L^2/2 can't reverse, L ~ 40 ms)
		if (aw < 0 && ww > 1e-9) {
			double ap = aw / std::sqrt(ww), lim = 2 * std::sqrt(ww) / 0.04;
			if (-ap > lim) {
				double sc = lim / -ap;
				for (int k = 0; k < 3; k++) a[k] *= sc;
			}
		}
		for (int k = 0; k < 3; k++) {
			if (a[k] > 200) a[k] = 200;
			if (a[k] < -200) a[k] = -200;
			p.vecAngularAcceleration[k] = a[k];
		}
	}

	void PushPose(const HeadState &st)
	{
		if (id_ == k_unTrackedDeviceIndexInvalid) return;
		DriverPose_t p;
		{
			// only this call advances the head jitter filter; other MakePose callers reuse its offset
			std::lock_guard<std::mutex> lk(push_mutex_);
			Pushing() = true;
			p = MakePose(st);
			Pushing() = false;
			AddAngularAcceleration(p);
			{
				// head position history (host time) for placing controller fixes
				std::lock_guard<std::mutex> hl(hp_mutex_);
				HP &h = hp_hist_[hp_n_++ % kHP];
				h.t = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
				          std::chrono::steady_clock::now().time_since_epoch()).count();
				h.p = {p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]};
			}
			if (rec_head_on_.load()) {
				rec_producers_.fetch_add(1);
				if (rec_head_on_.load()) {
					int64_t now_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
					                     std::chrono::steady_clock::now().time_since_epoch()).count();
					int64_t st0;
					Vec3 sp0;
					{
						std::lock_guard<std::mutex> lk(slam_mutex_);
						st0 = slam_have_pos_ ? dev_->DeviceToHostUs(slam_t_us_) : 0;
						sp0 = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
					}
					RecLine line;
					line.dest = kRecHead;
					int n = std::snprintf(line.text, sizeof(line.text),
					                      "%lld,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%lld,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f",
					                      (long long)now_us, p.vecPosition[0], p.vecPosition[1], p.vecPosition[2], p.qRotation.w,
					                      p.qRotation.x, p.qRotation.y, p.qRotation.z, p.vecVelocity[0], p.vecVelocity[1], p.vecVelocity[2],
					                      p.vecAngularVelocity[0], p.vecAngularVelocity[1], p.vecAngularVelocity[2], (long long)st0, sp0.x,
					                      sp0.y, sp0.z, hres_.x, hres_.y, hres_.z);
					if (n > 0) {
						if (n >= (int)sizeof(line.text)) n = (int)sizeof(line.text) - 1;
						line.n = (uint16_t)n;
						EnqueueRec(line);
					}
				}
				rec_producers_.fetch_sub(1);
			}
		}
		// How old this pose already is: the newest motion-sensor sample it's built from was taken
		// before it reached us (USB packets, several samples each). Without this SteamVR treats the
		// pose as "now", predicts ahead from the wrong moment, and the view trails a turning head
		// and catches up when it stops. (The clock mapping uses the fastest packet seen, so a fixed
		// part of the USB delay isn't included - "pose_extra_ms" in tuning.json adds it.)
		if (dev_) {
			const int64_t now_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
			                           std::chrono::steady_clock::now().time_since_epoch()).count();
			double age = (now_us - dev_->DeviceToHostUs(dev_->LastImuDeviceUs())) * 1e-6 + pose_extra_ms_.load() * 1e-3;
			if (age < 0) age = 0;
			if (age > 0.05) age = 0.05;
			p.poseTimeOffset = -age;
			age_sum_ += age; age_n_++; if (age > age_max_) age_max_ = age;
			auto nowc = std::chrono::steady_clock::now();
			if (nowc - age_log_ > std::chrono::seconds(10) && age_n_) {
				Log("[deoculus] head pose age when sent: avg %.1f ms, max %.1f ms (incl. extra %.1f ms) over %d poses",
				    1000 * age_sum_ / age_n_, 1000 * age_max_, pose_extra_ms_.load(), age_n_);
				age_log_ = nowc; age_sum_ = age_max_ = 0; age_n_ = 0;
			}
		}
		Pipe("sent", 0, {p.vecPosition[0], p.vecPosition[1], p.vecPosition[2], p.qRotation.w, p.qRotation.x, p.qRotation.y,
		                 p.qRotation.z, p.vecVelocity[0], p.vecVelocity[1], p.vecVelocity[2], p.vecAngularVelocity[0],
		                 p.vecAngularVelocity[1], p.vecAngularVelocity[2], p.poseTimeOffset});
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(DriverPose_t));
	}
	std::atomic<double> pose_extra_ms_{0.0};
	double age_sum_ = 0, age_max_ = 0;
	int age_n_ = 0;
	std::chrono::steady_clock::time_point age_log_{};

	// ---------------- IVRDisplayComponent ----------------
	// One portrait panel (1440 wide, 2560 tall) mounted sideways. Each eye gets half the
	// panel height (a 1440x1280 strip); its upright 1280x1440 image is rotated into it.
	void GetWindowBounds(int32_t *x, int32_t *y, uint32_t *w, uint32_t *h) override
	{
		*x = 0; *y = 0; *w = width_; *h = height_;
	}
	bool IsDisplayOnDesktop() override { return false; }
	bool IsDisplayRealDisplay() override { return true; }
	void GetRecommendedRenderTargetSize(uint32_t *w, uint32_t *h) override
	{
		// match the panel's pixel density at the lens centre
		float *f = frustum_[0];
		*w = (uint32_t)((f[1] - f[0]) * lens_.focal_px);
		*h = (uint32_t)((f[3] - f[2]) * lens_.focal_px);
	}
	void GetEyeOutputViewport(EVREye eye, uint32_t *x, uint32_t *y, uint32_t *w, uint32_t *h) override
	{
		bool first = (eye == Eye_Left) != swap_eyes_;
		*x = 0; *w = width_; *h = height_ / 2;
		*y = first ? 0 : height_ / 2;
	}
	void GetProjectionRaw(EVREye eye, float *l, float *r, float *t, float *b) override
	{
		float *f = frustum_[eye == Eye_Left ? 0 : 1];
		*l = f[0]; *r = f[1]; *t = f[2]; *b = f[3];
	}
	DistortionCoordinates_t ComputeDistortion(EVREye eye, float u, float v) override
	{
		// strip position -> upright eye image position
		float su = u, sv = v;
		if (rotation_ == 90) { su = v; sv = 1.f - u; }
		else if (rotation_ == 270) { su = 1.f - v; sv = u; }
		else if (rotation_ == 180) { su = 1.f - u; sv = 1.f - v; }
		int e = eye == Eye_Left ? 0 : 1;
		LensParams L;
		Vec3 sw;
		{
			std::lock_guard<std::mutex> lk(lens_mutex_);
			L = lens_;
			sw = scan_w_;
		}
		if (!scan_live_) sw = {0, -L.scanout_test_dps * 3.14159265358979 / 180.0, 0}; // fixed test turn
		const float *f = frustum_[e];
		// Experimental scan-out compensation: the panel lights its rows one after another and the
		// rows run across the eye image, so while the head turns each column is seen a little
		// later than the one before. Re-aim each pixel by the rotation that happens in that time.
		Vec3 theta{0, 0, 0};
		if (L.scanout_ms != 0) {
			const int strip = ((eye == Eye_Left) != swap_eyes_) ? 0 : 1;
			const double sp = 0.5 * strip + 0.5 * v;            // 0..1 position in panel scan order
			const double tau = (sp - 0.5) * L.scanout_ms * 1e-3; // seconds after mid-scan
			theta = {sw.x * tau, sw.y * tau, sw.z * tau};
		}
		double px = su * L.eye_w, py = sv * L.eye_h;
		const double ab[3] = {L.ab_red, 1.0, L.ab_blue};
		DistortionCoordinates_t d;
		float *out[3] = {d.rfRed, d.rfGreen, d.rfBlue};
		for (int c = 0; c < 3; c++) {
			Tan2 t;
			if (lut_.Loaded()) {
				const bool fx = L.map_flip_x > 0.5, fy = L.map_flip_y > 0.5;
				const int le = L.map_swap_eyes > 0.5 ? 1 - e : e;
				// optional shift of the distortion centre (keeps the direction at the lens centre fixed)
				const double nasal = (e == 0 ? 1.0 : -1.0) * L.map_shift_nasal; // left eye: nose is +x
				const double sx = -nasal, sy = L.map_shift_y;                    // up(+) = towards row 0
				double qx = px + sx, qy = py + sy;
				t = lut_.Sample(le, fx ? L.eye_w - qx : qx, fy ? L.eye_h - qy : qy, c);
				if (fx) t.x = -t.x;
				if (fy) t.y = -t.y;
				if (sx != 0 || sy != 0) {
					const double cx = e == 0 ? L.left_cx : L.right_cx, cy = e == 0 ? L.left_cy : L.right_cy;
					Tan2 a = lut_.Sample(le, cx + sx, cy + sy, c), b0 = lut_.Sample(le, cx, cy, c);
					t.x -= a.x - b0.x;
					t.y -= a.y - b0.y;
				}
				{ // hand-calibrated bend correction (left eye model, mirrored for the right eye)
					const double m = e == 0 ? 1.0 : -1.0;
					const double x = t.x * m, y = t.y;
					const double dy = x * x * (L.corr_b0 + L.corr_b1 * y + L.corr_b2 * y * y);
					const double dx = y * y * (L.corr_c0 + L.corr_c1 * x + L.corr_c2 * x * x);
					t.x += dx * m;
					t.y += dy;
				}
				if (L.map_center != 0) {
					double r2c = t.x * t.x + t.y * t.y;
					double sc = 1.0 + L.map_center * std::exp(-r2c / (0.35 * 0.35));
					t.x *= sc;
					t.y *= sc;
				}
				double r2 = t.x * t.x + t.y * t.y;
				double s = L.map_scale * (1.0 + L.map_k1 * r2 + L.map_k2 * r2 * r2);
				t.x *= s;
				t.y *= s;
			} else {
				t = LensToTangent(L, e, px, py, ab[c]);
			}
			if (theta.x != 0 || theta.y != 0 || theta.z != 0) {
				// head-frame direction (y up), rotated by theta (small angle): d' = d + theta x d
				const double dx = t.x, dy = -t.y, dz = -1;
				const double nx = dx + (theta.y * dz - theta.z * dy);
				const double ny = dy + (theta.z * dx - theta.x * dz);
				const double nz = dz + (theta.x * dy - theta.y * dx);
				t.x = nx / -nz;
				t.y = -ny / -nz;
			}
			out[c][0] = (float)((t.x - f[0]) / (f[1] - f[0]));
			out[c][1] = (float)((t.y - f[2]) / (f[3] - f[2]));
		}
		return d;
	}
	bool ComputeInverseDistortion(HmdVector2_t *, EVREye, uint32_t, float, float) override { return false; }

	// Basalt pose -> our world. Basalt's world is z-up; Monado rotates it -90 deg about X to y-up.
	// Its pose is the IMU's; the headset origin sits at -DeviceFromImu from the IMU. Our IMU fusion
	// has its own yaw, so Basalt positions are rotated by a slowly-tracked yaw offset to match it.
	// Basalt sometimes gets stuck (poses stop while frames keep coming). Start a fresh one; the
	// stuck one is parked (its threads may still be inside Basalt) and stopped at shutdown.
	void SlamWatchdog()
	{
		// A runaway or put-back-on restart is already waiting for the head to stop. Restarting
		// here would start Basalt while the head is still moving.
		if (restart_when_still_ || restart_runaway_) return;
		auto now = std::chrono::steady_clock::now();
		uint64_t frames = slam_->frames_pushed.load() + slam_->frames_dropped.load(), poses = slam_->poses_out.load();
		// Case 1: frames reach Basalt but no poses come out for 2 s (Basalt stuck). A check with no
		// new frame must not clear this timer. The clock also starts at the first frame, not at
		// process start: the cameras take several seconds to appear, and an unset clock looks like
		// Basalt has already been stuck the whole time.
		if (poses != wd_poses_) {
			wd_poses_ = poses; wd_frames_ = frames; wd_since_ = now;
		} else if (frames != wd_frames_) {
			wd_frames_ = frames;
			if (wd_since_ == std::chrono::steady_clock::time_point{})
				wd_since_ = now;
			else if (now - wd_since_ > std::chrono::seconds(2)) {
				RestartBasalt("camera tracking stuck (no poses for 2 s)");
				return;
			}
		}
		// Case 2: head-tracking frames keep coming from the cameras, but none reach Basalt (pushed or
		// dropped) for 2 s - they're skipped on the way. After a camera stream restart Basalt stopped
		// getting anything and case 1 never saw it.
		const uint64_t cam_slam = cam_ ? cam_->slam_frames.load() : 0;
		// (the timer restarts only when frames reach Basalt; the camera count is compared with the one
		// at that moment - this runs ~3 times per camera frame, so "no new camera frame since the
		// last check" is normal and must not restart the timer)
		if (frames != wd_frames2_) {
			wd_frames2_ = frames; wd_cam_slam_ = cam_slam; wd_since2_ = now;
		} else if (now - wd_since2_ > std::chrono::seconds(2) && cam_slam > wd_cam_slam_ + 20) {
			char why[200];
			std::snprintf(why, sizeof(why), "camera frames arrive but none reach Basalt for 2 s (skipped: no tracker %llu, no IMU %llu, bad crop %llu, out of order %llu)",
			              (unsigned long long)slam_skip_[0].load(), (unsigned long long)slam_skip_[1].load(),
			              (unsigned long long)slam_skip_[2].load(), (unsigned long long)slam_->frames_out_of_order.load());
			RestartBasalt(why);
		}
	}
	void RestartBasalt(const char *why)
	{
		auto now = std::chrono::steady_clock::now();
		if (now - wd_last_restart_ < std::chrono::seconds(10)) return;
		wd_last_restart_ = now;
		Log("[deoculus slam] %s - restarting Basalt", why);
		slam_cur_ = nullptr;
		std::this_thread::sleep_for(std::chrono::milliseconds(20)); // let in-flight pushes finish
		auto fresh = std::make_unique<SlamTracker>([](const std::string &m) { Log("%s", m.c_str()); });
		fresh->SetConsoleLog(DriverRoot() + "\\slam\\basalt-log.txt");
		slam_->Stop();
		slam_old_.push_back(std::move(slam_));
		slam_ = std::move(fresh);
		if (!slam_->Start(DriverRoot(), slam_cams_)) {
			Log("[deoculus slam] Basalt restart failed - continuing without camera position");
			slam_old_.push_back(std::move(slam_));
			return;
		}
		if (room_) room_->Request(true);
		yaw_init_ = false;   // re-lock heading to the new Basalt
		realign_pos_ = true; // and continue from the current position
		wd_poses_ = 0; wd_frames_ = 0; wd_since_ = now;
		wd_frames2_ = 0; wd_since2_ = now;
		slam_cur_ = slam_.get();
	}

	// Accelerometer direction while the headset is at rest (head frame) - the plain truth for "up",
	// to check Basalt's gravity against.
	std::mutex rest_mutex_;
	SteadyCheck steady_;
	bool HeadSteady()
	{
		std::lock_guard<std::mutex> lk(rest_mutex_);
		return steady_.Steady();
	}
	Vec3 rest_acc_;
	double rest_t_ = 0, motion_t_ = 0;
	void TrackRestAccel(const float a[3], const float g[3])
	{
		const double al = std::sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
		const double gl = std::sqrt((double)g[0] * g[0] + (double)g[1] * g[1] + (double)g[2] * g[2]);
		{
			std::lock_guard<std::mutex> lk(rest_mutex_);
			if (std::fabs(al - 9.81) < 0.15 && gl < 0.05) {
				const double k = 0.01; // ~0.1 s at 1 kHz
				if (rest_t_ == 0) rest_acc_ = {a[0], a[1], a[2]};
				rest_acc_ = {rest_acc_.x + k * (a[0] - rest_acc_.x), rest_acc_.y + k * (a[1] - rest_acc_.y), rest_acc_.z + k * (a[2] - rest_acc_.z)};
				rest_t_ += 0.001;
				motion_t_ = 0;
			} else {
				// A single noisy gyro sample is not the headset moving. Require ~50 ms of motion
				// before the tilt check drops a rest that took time to earn.
				motion_t_ += 0.001;
				if (motion_t_ > 0.05) {
					rest_t_ = 0;
					motion_t_ = 0;
				}
			}
		}
		UpdateDeskRest();
	}
	// Taking the headset off blanks the displays. Pause starts when it is off and
	// still for 1 s. With the headset on, rest starts after 30 s of stillness.
	// The position is saved and held. If it stays on and still for 15 minutes,
	// the displays turn off until it moves.
	void UpdateDeskRest()
	{
		const bool worn = dev_ && dev_->GetState().worn;
		double still_s = 0;
		{
			std::lock_guard<std::mutex> lk(rest_mutex_);
			still_s = rest_t_;
		}
		if (worn && still_s >= 15.0 * 60.0) {
			if (!rest_screen_off_) {
				rest_screen_off_ = true;
				if (dev_) dev_->RequestScreen(false);
				Log("[deoculus] rest: worn and still for 15 minutes, displays off");
			}
		} else if (rest_screen_off_ && worn && still_s <= 0) {
			rest_screen_off_ = false;
			if (dev_) dev_->RequestScreen(true);
			Log("[deoculus] rest: movement, displays on");
		}
		const bool pause = !worn && still_s >= 1.0;
		const bool rest = worn && still_s >= 30.0;
		if (!pause && !rest) {
			if (resting_.exchange(false)) {
				SetEnvironmentVariableA("DEOCULUS_REST_HOLD", "0");
				Log("[deoculus] rest ended");
			}
			return;
		}
		if (!resting_.load()) {
			Vec3 saved{};
			bool have = false;
			{
				std::lock_guard<std::mutex> lk(hkf_mutex_);
				if (hkf_.ok) {
					saved = {hkf_.x[0], hkf_.x[1], hkf_.x[2]};
					hkf_.x[3] = hkf_.x[4] = hkf_.x[5] = 0;
					have = true;
				}
			}
			if (!have) {
				std::lock_guard<std::mutex> lk(slam_mutex_);
				if (slam_have_pos_) {
					saved = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
					have = true;
				}
			}
			if (!have) return;
			rest_pos_ = saved;
			resting_ = true;
			SetEnvironmentVariableA("DEOCULUS_REST_HOLD", "1");
			Log("[deoculus] %s: position saved %.3f %.3f %.3f", pause ? "pause, headset off and still" : "rest, headset on and still",
			    saved.x, saved.y, saved.z);
		}
	}
	double tilt_sum_ = 0, tilt_pitch_sum_ = 0, tilt_roll_sum_ = 0;
	int tilt_n_ = 0;
	std::chrono::steady_clock::time_point tilt_log_{}, timing_log_{};

	// First start: SteamVR usually comes up while the headset is being picked up or put on, and
	// Basalt started then gets a wrong "down" and runs away. Give it nothing until the head cameras
	// deliver and the headset has been calm for 0.3 s. Rotation (and the neck model) work meanwhile.
	std::unique_ptr<RoomMapWorker> room_;
	std::atomic<bool> room_on_{true}; // tuning.json "room_map" (live)
	// The room map recognised the place (asked for at start, after a Basalt restart and at put-on):
	// take its heading and position. pc = Basalt's position now. True if the view has to move.
	bool ApplyRoomFix(const Vec3 &pc)
	{
		RoomMapWorker::Result r;
		if (!room_ || !room_on_.load() || realign_pos_ || !room_->Take(&r)) return false;
		const roommap::V3 p{pc.x, pc.y, pc.z}, old{slam_pos_off_.x, slam_pos_off_.y, slam_pos_off_.z};
		const roommap::V3 was = roommap::RotY(slam_yaw_) * p + old, is = roommap::RotY(r.link.yaw) * p + r.link.off;
		const double turn = std::remainder(r.link.yaw - slam_yaw_, 2 * 3.14159265358979), moved = roommap::Len(is - was);
		if (!std::isfinite(turn) || !std::isfinite(moved)) return false;
		const bool move = moved > 0.01 || std::fabs(turn) > 0.005;
		Log("[deoculus room] room recognised (%d points): position was off by %.1f cm, heading by %.1f deg%s", r.inliers, moved * 100,
		    turn * 57.29578, move ? " - corrected" : "");
		if (!move) return false;
		// remembered positions move along
		const roommap::V3 shift = r.link.off - roommap::RotY(turn) * old;
		const double c = std::cos(turn), s = std::sin(turn), sh[3] = {shift.x, shift.y, shift.z};
		worn_spot_.Moved(c, s, sh);
		off_pos_ = {c * off_pos_.x + s * off_pos_.z + shift.x, off_pos_.y + shift.y, -s * off_pos_.x + c * off_pos_.z + shift.z};
		slam_yaw_ = r.link.yaw;
		slam_pos_off_ = {r.link.off.x, r.link.off.y, r.link.off.z};
		std::lock_guard<std::mutex> lk(hkf_mutex_);
		hkf_meas_t_ = 0; // the position filter starts again at the new place instead of gliding there
		return true;
	}
	// While playing: follow the room map's averaged answer, so slowly that it can't be seen (a little
	// faster while the head moves). Holds the player still against trackers on base stations.
	int64_t steer_t_ = 0;
	double steer_p_[3] = {};
	void SteerToRoom(int64_t t_us, const Vec3 &pc)
	{
		const double dt = (t_us - steer_t_) * 1e-6;
		const double mx = pc.x - steer_p_[0], my = pc.y - steer_p_[1], mz = pc.z - steer_p_[2];
		steer_t_ = t_us;
		steer_p_[0] = pc.x; steer_p_[1] = pc.y; steer_p_[2] = pc.z;
		RoomMapWorker::Link l;
		if (!room_ || !room_on_.load() || !worn_prev_ || realign_pos_ || dt <= 0 || dt > 0.2 || !room_->Steer(&l)) return;
		const double speed = std::min(1.0, std::sqrt(mx * mx + my * my + mz * mz) / dt);
		const roommap::V3 p{pc.x, pc.y, pc.z}, old{slam_pos_off_.x, slam_pos_off_.y, slam_pos_off_.z};
		const roommap::V3 was = roommap::RotY(slam_yaw_) * p + old, d = roommap::RotY(l.yaw) * p + l.off - was;
		const double n = roommap::Len(d), turn = std::remainder(l.yaw - slam_yaw_, 2 * 3.14159265358979);
		if (!std::isfinite(n) || !std::isfinite(turn)) return;
		const double go = std::min(n / 5, 0.002 + 0.02 * speed) * dt;                          // m
		const double ty = std::min(std::fabs(turn) / 5, 0.0005 + 0.002 * speed) * dt; // rad
		const roommap::V3 to = n > 1e-6 ? was + d * (go / n) : was;
		slam_yaw_ = std::remainder(slam_yaw_ + (turn > 0 ? ty : -ty), 2 * 3.14159265358979);
		const roommap::V3 off = to - roommap::RotY(slam_yaw_) * p;
		slam_pos_off_ = {off.x, off.y, off.z};
	}
	// ---- hand tracking (hand_link.h) ---- called every RunFrame, before the controllers' Update
	void UpdateHands()
	{
		const auto now = std::chrono::steady_clock::now();
		std::lock_guard<std::mutex> lk(hands_mutex_);
		if (!g_hand_tracking.load() || !ctrls_) {
			if (hands_.Ok()) {
				hands_.Close();
				hands_on_ = hands_look_ = false;
				Log("[deoculus hands] off");
			}
			return;
		}
		if (!hands_.Ok()) {
			if (now - hands_try_ < std::chrono::seconds(10)) return;
			hands_try_ = now;
			if (!hands_.Open()) { Log("[deoculus hands] no shared memory"); return; }
#if defined(_WIN32)
			LaunchHandService();
#endif
		}
		hands_.Alive();
		// Bare hands count when the cameras see them and no controller is in use. A hand around a controller
		// looks like a bare hand too, so the controller decides: pressing anything on it, turning it, or its
		// lights near a hand means it is held. Lying down it is still (0.00-0.02 rad/s); held "still" it
		// keeps wavering, so it has to rest for a few seconds before hands may take over.
		const double dt = std::min(0.1, std::chrono::duration<double>(now - hands_last_).count());
		hands_last_ = now;
		const int64_t now_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
		const char *why = nullptr;
		for (int s = 0; s < 2; s++) {
			const ControllerState c = ctrls_->Get(s);
			const auto block = [&](int ms, const char *w) {
				if (now + std::chrono::milliseconds(ms) > hands_block_) { hands_block_ = now + std::chrono::milliseconds(ms); why = w; }
			};
			const bool press = c.online && ((c.buttons & 0x0f) != 0 || c.trigger > 0.5f || c.grip > 0.5f);
			if (press && !hand_press_[s]) block(4000, "pressed");
			hand_press_[s] = press;
			const double w = std::sqrt(c.angular_vel.x * c.angular_vel.x + c.angular_vel.y * c.angular_vel.y + c.angular_vel.z * c.angular_vel.z);
			hand_turn_[s] += (std::min(w, 5.0) - hand_turn_[s]) * dt / (0.3 + dt);
			if (!c.online || c.still) continue;
			OptPose o;
			{
				std::lock_guard<std::mutex> ol(opt_mutex_);
				o = opt_[s];
			}
			const bool lights = o.valid && o.leds >= 4 && now - o.host < std::chrono::milliseconds(500);
			bool held = false;
			for (const auto &h : real_) {
				const hands::V m = h.Middle();
				held = held || (lights && h.ok && now_us - h.t < 500000 && hands::Len(m - hands::V{o.p.x, o.p.y, o.p.z}) < 0.13);
			}
			if (hand_turn_[s] > (hands_on_ ? 0.5 : 0.15)) block(hands_on_ ? 4000 : 2500, "moved");
			else if (lights && hand_turn_[s] > (hands_on_ ? 0.2 : 0.06)) block(4000, "moving in view");
			else if (held && hand_turn_[s] > 0.03) block(4000, "in a hand");
		}
		const bool look = now >= hands_block_ && dev_ && dev_->GetState().worn && hands_.HelperAlive();
		if (look != hands_look_) {
			hands_look_ = look;
			hands_.Want(look);
			hand_[0] = hand_[1] = hands::Smooth();
			real_[0].Reset();
			real_[1].Reset();
			hand_in_[0] = hand_in_[1] = false;
		}
		bool on = false;
		for (int s = 0; s < 2; s++) {
			if (hand_[s].Settled() && now_us - hand_[s].t < 200000) hand_in_[s] = true;
			on = on || (look && hand_in_[s] && now_us - hand_[s].t < 3000000);
		}
		if (on != hands_on_) {
			hands_on_ = on;
			if (!on) hand_in_[0] = hand_in_[1] = false;
			HandLog(on ? "bare hands take over" : !look ? (why ? std::string("back to the controllers: ") + why : std::string("back to the controllers")) : std::string("no hands in sight - back to the controllers"));
		}
		if (now - hands_note_ > std::chrono::seconds(10)) {
			hands_note_ = now;
			char b[160];
			std::snprintf(b, sizeof(b), "looking %d (worn %d, helper %d), left hand %d, right hand %d, controllers turn %.2f %.2f", (int)look,
			              (int)(dev_ && dev_->GetState().worn), (int)hands_.HelperAlive(), (int)hand_in_[0], (int)hand_in_[1], hand_turn_[0], hand_turn_[1]);
			HandLog(b);
		}
		int64_t t_us;
		hands::Raw raw[2];
		if (!hands_.Take(&t_us, raw) || !look) return;
		Quat qh;
		if (!dev_->OrientationAt(t_us, &qh)) return;
		const int64_t host = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count() - (dev_->LastImuDeviceUs() - t_us);
		Vec3 head;
		if (!HeadPosAt(host, &head)) return;
		const Vec3 o = Add3(head, MatVec(QuatToMat(qh), {dev_->device_from_imu_t[0], dev_->device_from_imu_t[1], dev_->device_from_imu_t[2]}));
		const hands::Q q{qh.w, qh.x, qh.y, qh.z};
		for (int s = 0; s < 2; s++) {
			hands::V p;
			hands::Q r;
			if (raw[s].found) {
				hands::V j[21];
				for (int i = 0; i < 21; i++) j[i] = hands::V{o.x, o.y, o.z} + hands::Rot(q, hands::V{raw[s].j[i][0], raw[s].j[i][1], raw[s].j[i][2]});
				real_[s].Add(host, j, raw[s]);
			}
			if (!raw[s].found || !hands::AsController(raw[s], s, g_hand_pitch.load(), &p, &r)) continue;
			hand_[s].Add(host, hands::V{o.x, o.y, o.z} + hands::Rot(q, p), hands::Mul(q, r), raw[s]);
		}
	}
	// The hand standing in for this controller. False: the controller itself counts. *seen: false once
	// the hand has been out of sight for half a second.
	bool HandFor(int side, hands::Smooth *h, bool *seen)
	{
		std::lock_guard<std::mutex> lk(hands_mutex_);
		if (g_hand_devices.load() || !hands_on_ || !hand_in_[side] || !hand_[side].ok) return false;
		*h = hand_[side];
		const int64_t now = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
		*seen = now - h->t < 500000;
		return true;
	}

	// Bare hands are in use as devices of their own (class RiftSHand); the controllers step back.
	bool RealHands()
	{
		std::lock_guard<std::mutex> lk(hands_mutex_);
		return hands_on_ && g_hand_devices.load();
	}
	// This hand for its own device. False: not in sight.
	bool RealHand(int side, hands::Hand::Out *out)
	{
		const DriverPose_t h = HeadPose();
		std::lock_guard<std::mutex> lk(hands_mutex_);
		const int64_t now = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
		hands::Hand &r = real_[side];
		if (!hands_on_ || !g_hand_devices.load() || !hand_in_[side] || !r.ok || now - r.t > 500000) return false;
		*out = r.Show(now, hands::Pose{{h.vecPosition[0], h.vecPosition[1], h.vecPosition[2]}, {h.qRotation.w, h.qRotation.x, h.qRotation.y, h.qRotation.z}});
		return true;
	}

	std::mutex hands_mutex_;
	hands::Link hands_;
	hands::Hand real_[2] = {hands::Hand(0), hands::Hand(1)};
	hands::Smooth hand_[2];
	bool hands_on_ = false, hands_look_ = false, hand_in_[2] = {}, hand_press_[2] = {};
	double hand_turn_[2] = {};
	std::chrono::steady_clock::time_point hands_try_{}, hands_last_{}, hands_block_{}, hands_note_{};
	void HandLog(const std::string &m) // also hands\\driver-log.txt, new for every start
	{
		Log("[deoculus hands] %s", m.c_str());
		if (FILE *f = std::fopen((DriverRoot() + "\\hands\\driver-log.txt").c_str(), hands_log_new_ ? "w" : "a")) {
			std::fprintf(f, "%s\n", m.c_str());
			std::fclose(f);
		}
		hands_log_new_ = false;
	}
	bool hands_log_new_ = true;
	WornSpot worn_spot_;
	static double SteadySeconds(std::chrono::steady_clock::time_point t)
	{
		return std::chrono::duration<double>(t.time_since_epoch()).count();
	}
	bool slam_wait_first_ = false, slam_wait_logged_ = false;
	std::chrono::steady_clock::time_point slam_wait_since_{};
	bool WaitForFirstStart()
	{
		if (!slam_wait_first_) return false;
		cam_time_restart_ = false; // nothing running to restart yet
		if (!cam_ || cam_->slam_frames.load() < 5) return true;
		const auto now = std::chrono::steady_clock::now();
		if (slam_wait_since_ == std::chrono::steady_clock::time_point{}) slam_wait_since_ = now;
		const double waited = std::chrono::duration<double>(now - slam_wait_since_).count();
		if (!HeadSteady()) {
			if (!slam_wait_logged_ && waited > 1.0) {
				slam_wait_logged_ = true;
				Log("[deoculus slam] waiting for the headset to be calm before starting camera tracking");
			}
			return true;
		}
		slam_wait_first_ = false;
		wd_poses_ = 0; wd_frames_ = 0; wd_since_ = now;
		wd_frames2_ = 0; wd_since2_ = now;
		wd_cam_slam_ = cam_->slam_frames.load();
		slam_cur_ = slam_.get();
		Log("[deoculus slam] headset calm after %.1f s - camera tracking starts", waited);
		return false;
	}

	void UpdateSlam()
	{
		if (!slam_) return;
		if (WaitForFirstStart()) return;
		SlamWatchdog();
		if (cam_time_restart_.exchange(false)) {
			wd_last_restart_ = {};
			RestartBasalt("camera time offset changed");
			return;
		}
		// Headset taken off and put down: the cameras see the desk (or nothing) and Basalt can drift
		// off, often km by the time it's picked up. Tracking is NOT paused on the proximity sensor:
		// it reports "not worn" for seconds at a time while the headset is on (hard leans, the fit
		// shifting), and pausing froze the head position mid-movement. Instead: remember where
		// tracking was when the sensor said "off", and when it says "on" again after 3+ s:
		// - the front cameras were blind meanwhile: restart Basalt at the spot where the headset was
		//   last worn (worn_spot.h). Continuing from where it wandered moved the player ~0.9 m.
		// - they kept seeing the room: trust it, and restart only if it moved more than 0.5 m
		//   (plus the runaway check below).
		{
			const bool worn = dev_->GetState().worn;
			auto nowc = std::chrono::steady_clock::now();
			if (!worn) {
				if (worn_prev_) {
					off_since_ = nowc;
					worn_spot_.TakenOff(SteadySeconds(nowc));
					std::lock_guard<std::mutex> lk(slam_mutex_);
					off_pos_ = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
					off_pos_ok_ = slam_have_pos_;
				}
				worn_prev_ = false;
			} else if (!worn_prev_) {
				worn_prev_ = true;
				if (room_ && nowc - off_since_ > std::chrono::seconds(3)) room_->Request(false); // check where we are
				double spot[3];
				if (worn_spot_.PutOn(SteadySeconds(nowc), spot)) {
					double moved;
					{
						std::lock_guard<std::mutex> lk(slam_mutex_);
						const double dx = slam_pos_[0] - spot[0], dy = slam_pos_[1] - spot[1], dz = slam_pos_[2] - spot[2];
						moved = std::sqrt(dx * dx + dy * dy + dz * dz);
						for (int k = 0; k < 3; k++) { slam_pos_[k] = spot[k]; slam_vel_[k] = 0; }
						slam_home_ = {spot[0], spot[1], spot[2]};
						slam_home_set_ = true;
					}
					Log("[deoculus slam] cameras were blind while the headset was off (tracking wandered %.2f m) - back to where it was worn, %.3f %.3f %.3f",
					    moved, spot[0], spot[1], spot[2]);
					BeginSlamHold(); // stay there until the headset is on and calm, then start fresh
					restart_when_still_ = true;
					restart_wait_since_ = nowc;
					restart_runaway_ = false;
					runaway_ = false;
					check_after_on_ = false;
				} else if (nowc - off_since_ > std::chrono::seconds(3) && off_pos_ok_) {
					check_after_on_ = true;
				}
			}
			// Off the head: keep the player where they took it off. Following it meant that wiping the
			// cameras dragged the body around the room.
			{
				double at[3];
				const bool hold = !worn && worn_spot_.Hold(SteadySeconds(nowc), at);
				std::lock_guard<std::mutex> lk(hkf_mutex_);
				if (hold) off_hold_pos_ = {at[0], at[1], at[2]};
				if (hold != off_hold_) {
					off_hold_ = hold;
					Log(hold ? "[deoculus slam] headset off - player kept where it was last worn, %.3f %.3f %.3f"
					         : "[deoculus slam] headset on - player follows it again", off_hold_pos_.x, off_hold_pos_.y, off_hold_pos_.z);
				}
			}
			if (restart_when_still_ || restart_runaway_) {
				// Basalt takes "down" from its first moments: starting it while the headset is being
				// pulled on, or while the head is still swinging, gave it a wrong tilt. Wait until
				// the head is calm (steady.h). A put-back also waits until the headset is
				// worn again. The old 2 s put-back timeout started Basalt mid-donning (tilt 5.8 deg)
				// and tracking ran away. A runaway restart keeps waiting for the same reason.
				const bool rest = HeadSteady();
				const bool put_back_waiting = restart_when_still_ && !restart_runaway_;
				if (!rest || (put_back_waiting && !worn)) {
					slam_->Poll();
					// Keep the camera clock fresh. The published position stays at the last good
					// point: letting the filter integrate with no camera fix walked thousands of
					// metres while this wait lasted.
					if (dev_) {
						std::lock_guard<std::mutex> lk(slam_mutex_);
						slam_t_us_ = dev_->LastImuDeviceUs();
					}
					return;
				}
				const bool runaway_restart = restart_runaway_;
				restart_when_still_ = false;
				restart_runaway_ = false;
				check_after_on_ = false;
				wd_last_restart_ = {}; // always allowed here
				if (runaway_restart) {
					// Continue from the position held during the wait, not from the filter.
					// The filter used to keep the runaway, and copying it here is what left
					// the headset thousands of metres away after the restart.
					std::lock_guard<std::mutex> lk(slam_mutex_);
					slam_home_ = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
					slam_home_set_ = true;
				}
				{
					std::lock_guard<std::mutex> lk(hkf_mutex_);
					if (hkf_.ok && slam_hold_) {
						hkf_.x[0] = slam_hold_pos_.x;
						hkf_.x[1] = slam_hold_pos_.y;
						hkf_.x[2] = slam_hold_pos_.z;
						hkf_.x[3] = hkf_.x[4] = hkf_.x[5] = 0;
					}
					slam_hold_ = false;
				}
				RestartBasalt(runaway_restart ? runaway_why_ : "headset put back on");
				return;
			}
		}
		SlamPose sp = slam_->Poll();
		if (!sp.valid || sp.t_ns == last_slam_t_ns_) return;
		last_slam_t_ns_ = sp.t_ns;
		const int64_t t_us = sp.t_ns / 1000;
		Pipe("feat", t_us, {(double)sp.nfeat[0], (double)sp.nfeat[1], (double)sp.nfeat[2], (double)sp.nfeat[3], (double)sp.nfeat[4]});
		{
			auto nowf = std::chrono::steady_clock::now();
			if (nowf - feat_log_ > std::chrono::seconds(2)) {
				feat_log_ = nowf;
				Log("[deoculus slam] tracked features %u %u %u %u %u",
				    sp.nfeat[0], sp.nfeat[1], sp.nfeat[2], sp.nfeat[3], sp.nfeat[4]);
			}
		}
		// Basalt world is z-up: rotate -90 deg about X to SteamVR's y-up (as Monado does).
		const Quat C{0.70710678, -0.70710678, 0, 0};
		Quat qc = QMul(C, Quat{sp.q[3], sp.q[0], sp.q[1], sp.q[2]});
		Vec3 pc = QRot(C, {sp.p[0], sp.p[1], sp.p[2]});
		Vec3 vc = QRot(C, {sp.v[0], sp.v[1], sp.v[2]});

		// Our world and Basalt's share "up" but not heading. Fix the heading difference once,
		// at the first pose; afterwards Basalt is the reference and our IMU fusion is pulled
		// toward it, which stops yaw drift instead of following it.
		if (!yaw_init_) {
			Quat ours;
			if (!dev_->OrientationAt(t_us, &ours)) return;
			Quat d = QMul(ours, Quat{qc.w, -qc.x, -qc.y, -qc.z});
			Vec3 f = QRot(d, {0, 0, -1});
			slam_yaw_ = std::atan2(-f.x, -f.z);
			yaw_init_ = true;
			Log("[deoculus slam] heading locked to camera tracking (offset %.1f deg)", slam_yaw_ * 57.29578);
			tilt_log_pending_ = true;
		}
		if (!slam_orient_logged_) {
			// Camera tracking may not correct the head rotation (A/B switch off): then the gyro's heading
			// drifts away from Basalt's (seen: 24 deg in 2 minutes), and Basalt's positions - turned into
			// our world with the heading offset fixed at start - move in the wrong direction. So follow
			// our heading instead: ease the offset toward it, keeping the position where it is.
			Quat ours;
			if (dev_->OrientationAt(t_us, &ours)) {
				const Quat Y0{std::cos(slam_yaw_ / 2), 0, std::sin(slam_yaw_ / 2), 0};
				const Quat tq = QMul(Y0, qc);
				const Quat dq = QMul(ours, Quat{tq.w, -tq.x, -tq.y, -tq.z});
				Vec3 f = QRot(dq, {0, 0, -1});
				const double yerr = std::atan2(-f.x, -f.z);
				const double ny = slam_yaw_ + 0.05 * yerr;
				const Quat Y1{std::cos(ny / 2), 0, std::sin(ny / 2), 0};
				Vec3 a0 = QRot(Y0, pc), a1 = QRot(Y1, pc);
				slam_pos_off_ = {slam_pos_off_.x + a0.x - a1.x, slam_pos_off_.y + a0.y - a1.y, slam_pos_off_.z + a0.z - a1.z};
				slam_yaw_ = ny;
			}
		}
		const bool room_moved = ApplyRoomFix(pc);
		if (!room_moved) SteerToRoom(t_us, pc);
		const Quat Y{std::cos(slam_yaw_ / 2), 0, std::sin(slam_yaw_ / 2), 0};
		Quat target = QMul(Y, qc);
		if (tilt_log_pending_) {
			// how far "up" differs between our IMU-only orientation and Basalt's: this much tilt
			// gets pulled in over the next second or so (seen as the view settling after start-up)
			Quat ours;
			if (dev_->OrientationAt(t_us, &ours)) {
				tilt_log_pending_ = false;
				Vec3 uo = QRot(ours, {0, 1, 0}), ub = QRot(target, {0, 1, 0});
				Vec3 fo = QRot(ours, {0, 0, -1});
				double c = std::max(-1.0, std::min(1.0, uo.x * ub.x + uo.y * ub.y + uo.z * ub.z));
				// split into pitch (along the view direction) and roll
				double dp = std::asin(std::max(-1.0, std::min(1.0, QRot(target, {0, 0, -1}).y))) - std::asin(std::max(-1.0, std::min(1.0, fo.y)));
				Log("[deoculus slam] start-up tilt difference IMU vs cameras: %.2f deg (pitch %.2f deg), corrected gradually",
				    std::acos(c) * 57.29578, dp * 57.29578);
			}
		}
		{
			Quat ours;
			if (dev_->OrientationAt(t_us, &ours)) {
				Quat e = QMul(target, Quat{ours.w, -ours.x, -ours.y, -ours.z});
				double ang = 2 * std::acos(std::min(1.0, std::fabs(e.w)));
				corr_sum_ += ang;
				corr_max_ = std::max(corr_max_, ang);
				corr_n_++;
			}
		}
		// gyro scale check: while turning, compare the heading change seen by the cameras with
		// the one from the gyro alone
		{
			Vec3 f = QRot(qc, {0, 0, -1});
			double cam_yaw = std::atan2(-f.x, -f.z), gyro_yaw;
			bool level = std::fabs(f.y) < 0.6; // heading is ill-defined looking straight up/down
			if (dev_->GyroYawAt(t_us, &gyro_yaw) && level) {
				if (scale_have_prev_) {
					double dc = std::remainder(cam_yaw - scale_prev_cam_, 2 * 3.14159265358979);
					double dg = gyro_yaw - scale_prev_gyro_;
					double dt = (t_us - scale_prev_t_) * 1e-6;
					// only clear turning (> 20 deg/s) over a short step
					if (dt > 0 && dt < 0.2 && std::fabs(dc) / dt > 0.35) {
						scale_cam_ += std::fabs(dc);
						scale_gyro_ += dg * (dc > 0 ? 1 : -1);
					}
				}
				scale_prev_cam_ = cam_yaw; scale_prev_gyro_ = gyro_yaw; scale_prev_t_ = t_us; scale_have_prev_ = true;
			} else {
				scale_have_prev_ = false;
			}
			auto now = std::chrono::steady_clock::now();
			if (now - scale_log_ > std::chrono::seconds(10) && scale_cam_ > 0.5) {
				scale_log_ = now;
				double est = scale_cam_ / scale_gyro_;
				Log("[deoculus slam] gyro scale check: cameras saw %.0f deg of turning, gyro alone %.0f deg -> gyro should be scaled by %.4f",
				    scale_cam_ * 57.29578, scale_gyro_ * 57.29578, est);
				(void)est; // diagnostic only (biased toward the gyro_gain Basalt is fed)
			}
		}
		{
			// is Basalt's "up" the same as the accelerometer's at rest? (a steady difference here is
			// what the view tilts by once camera tracking takes over)
			Vec3 ra;
			bool rest;
			{
				std::lock_guard<std::mutex> lk(rest_mutex_);
				rest = rest_t_ > 0.5;
				ra = rest_acc_;
			}
			if (rest) {
				const double rl = std::sqrt(ra.x * ra.x + ra.y * ra.y + ra.z * ra.z);
				Vec3 ub = QRot(Quat{target.w, -target.x, -target.y, -target.z}, {0, 1, 0}); // Basalt's up, head frame
				Vec3 ua{ra.x / rl, ra.y / rl, ra.z / rl};
				double c = std::max(-1.0, std::min(1.0, ub.x * ua.x + ub.y * ua.y + ub.z * ua.z));
				tilt_sum_ += std::acos(c);
				// head frame: x right, y up, z back -> pitch = about x, roll = about z
				tilt_pitch_sum_ += std::atan2(ub.z, ub.y) - std::atan2(ua.z, ua.y);
				tilt_roll_sum_ += std::atan2(ub.x, ub.y) - std::atan2(ua.x, ua.y);
				tilt_n_++;
			}
			auto nowc = std::chrono::steady_clock::now();
			if (nowc - tilt_log_ > std::chrono::seconds(10)) {
				tilt_log_ = nowc;
				if (tilt_n_ > 0)
					Log("[deoculus slam] at rest, cameras' up vs accelerometer's up: %.2f deg (pitch %.2f, roll %.2f) over %d poses",
					    tilt_sum_ / tilt_n_ * 57.29578, tilt_pitch_sum_ / tilt_n_ * 57.29578, tilt_roll_sum_ / tilt_n_ * 57.29578, tilt_n_);
				tilt_sum_ = tilt_pitch_sum_ = tilt_roll_sum_ = 0;
				tilt_n_ = 0;
			}
		}
		// normally eased in; a room map correction turns the view and moves it in the same instant
		dev_->SlamCorrect(t_us, target, room_moved ? 1.0 : 0.05, room_moved ? 0.0 : 0.002);
		{
			auto nowc = std::chrono::steady_clock::now();
			if (nowc - timing_log_ > std::chrono::seconds(10)) {
				timing_log_ = nowc;
				double ms, ed;
				int n;
				if (dev_->TakeTimingCheck(&ms, &ed, &n))
					Log("[deoculus slam] turning: cameras vs IMU rotation differ %.2f deg on average; camera poses look %+.1f ms %s their timestamps (%d poses)",
					    ed, ms, ms >= 0 ? "ahead of" : "behind", n);
			}
		}
		Vec3 pw = QRot(Y, pc), vw = QRot(Y, vc);
		// after a Basalt restart its origin is new: continue from where we were
		if (realign_pos_) {
			std::lock_guard<std::mutex> lk(slam_mutex_);
			if (slam_have_pos_) slam_pos_off_ = {slam_pos_[0] - pw.x, slam_pos_[1] - pw.y, slam_pos_[2] - pw.z};
			realign_pos_ = false;
		}
		pw = {pw.x + slam_pos_off_.x, pw.y + slam_pos_off_.y, pw.z + slam_pos_off_.z};
		if (room_moved) slam_home_ = pw;
		if (room_ && room_on_.load()) {
			Quat own;
			if (dev_->OrientationAt(t_us, &own))
				room_->Pose(t_us, roommap::FromQuat(qc.w, qc.x, qc.y, qc.z), {pc.x, pc.y, pc.z}, roommap::FromQuat(own.w, own.x, own.y, own.z),
				            {slam_yaw_, {slam_pos_off_.x, slam_pos_off_.y, slam_pos_off_.z}}, (int)(sp.nfeat[0] + sp.nfeat[1]), worn_prev_, HeadSteady());
		}
		if (check_after_on_) {
			check_after_on_ = false;
			const Vec3 last = off_pos_;
			const double dx = pw.x - last.x, dy = pw.y - last.y, dz = pw.z - last.z;
			const double moved = std::sqrt(dx * dx + dy * dy + dz * dz);
			// with a room map, the map says where the headset is; picking it up is a real movement
			if (moved > 0.5 && !(room_ && room_on_.load() && room_->Views() > 0)) {
				Log("[deoculus slam] camera tracking moved %.2f m while the headset was off - restarting it", moved);
				restart_when_still_ = true;
				restart_wait_since_ = std::chrono::steady_clock::now();
				BeginSlamHold();
				return;
			}
		}
		// Case 3 of the watchdog: Basalt running away. Its position can diverge (slowly at first, then
		// km within minutes) while poses keep coming, so cases 1-2 never fire. A head can't do that: the
		// Rift S cable is 5 m, and nobody moves their head faster than 2 m/s for a whole second.
		{
			if (!slam_home_set_) { slam_home_ = pw; slam_home_set_ = true; }
			const double spd = std::sqrt(vw.x * vw.x + vw.y * vw.y + vw.z * vw.z);
			const double dx = pw.x - slam_home_.x, dy = pw.y - slam_home_.y, dz = pw.z - slam_home_.z;
			const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
			if (spd > 2.0) {
				if (!runaway_) {
					runaway_ = true;
					runaway_since_us_ = t_us;
					std::lock_guard<std::mutex> lk(slam_mutex_); // stop SteamVR/dead-reckoning carrying it on
					slam_vel_[0] = slam_vel_[1] = slam_vel_[2] = 0;
				}
			} else {
				runaway_ = false;
			}
			const bool too_fast = runaway_ && t_us - runaway_since_us_ > 1000000;
			const bool too_far = dist > 6.0;
			if (runaway_ || too_far) {
				// Don't follow it: keep the last good position. Rotation still updates above.
				{
					std::lock_guard<std::mutex> lk(slam_mutex_);
					slam_vel_[0] = slam_vel_[1] = slam_vel_[2] = 0;
					slam_t_us_ = t_us;
				}
				if (too_fast || too_far) {
					std::snprintf(runaway_why_, sizeof(runaway_why_), "camera tracking running away (%.1f m/s, %.1f m from start)", spd, dist);
					Log("[deoculus slam] %s - holding the last good position until the head is calm", runaway_why_);
					runaway_ = false;
					restart_runaway_ = true;
					if (!worn_prev_) worn_spot_.Lost();
					restart_wait_since_ = std::chrono::steady_clock::now();
					check_after_on_ = false;
					// Hold the last good camera position. Zeroing velocity once was not enough:
					// with no camera fix the filter kept integrating and walked thousands of metres.
					BeginSlamHold();
				}
				return;
			}
		}
		{
			std::lock_guard<std::mutex> lk(slam_mutex_);
			slam_pos_[0] = pw.x; slam_pos_[1] = pw.y; slam_pos_[2] = pw.z;
			slam_vel_[0] = vw.x; slam_vel_[1] = vw.y; slam_vel_[2] = vw.z;
			slam_t_us_ = t_us;
			if (!slam_have_pos_) Log("[deoculus slam] first position from Basalt");
			slam_have_pos_ = true;
		}
		{
			const double pp[3] = {pw.x, pw.y, pw.z};
			worn_spot_.Pose(SteadySeconds(std::chrono::steady_clock::now()), pp, (int)sp.nfeat[0], (int)sp.nfeat[1], worn_prev_);
		}
		Pipe("basalt", t_us, {pw.x, pw.y, pw.z, vw.x, vw.y, vw.z, target.w, target.x, target.y, target.z, (double)dev_->DeviceToHostUs(t_us)});
		HeadKFMeasure(t_us, pw, vw);
	}

	// ---- head position filter (head_kf.h) ----
	// History of filter inputs and states, one per IMU sample (~1 kHz), so a camera position
	// that arrives late is applied at its own moment and the newer samples are replayed.
	// acc and aw are the chip's gravity-free world acceleration. The filter tracks that chip,
	// which is the point the cameras measure.
	struct HSnap { int64_t t; double R[9]; double acc[3]; double aw[3]; double w[3]; double dt; double x[9]; double P[81]; double sp[3]; bool valid; bool ready; };
	static constexpr size_t kHS = 1024;
	std::vector<HSnap> hs_ = std::vector<HSnap>(kHS);
	uint64_t hs_n_ = 0, hs_ready_ = 0;
	int64_t hkf_last_t_ = 0, hkf_meas_t_ = 0, hkf_prop_t_ = 0;
	HeadKF hkf_;
	std::mutex hkf_mutex_;
	std::atomic<bool> head_filter_{true}; // tuning.json "head_filter"
	std::atomic<double> hkf_accel_noise_{0.1}, hkf_cam_noise_{3.0}, hkf_look_noise_{25.0};
	double hkf_err_sum_ = 0, hkf_err_max_ = 0, hkf_along_sum_ = 0, hkf_across_sum_ = 0;
	bool hkf_noise_logged_ = false;
	int hkf_err_n_ = 0, hkf_still_n_ = 0, hkf_resets_ = 0, hkf_zupt_n_ = 0;
	std::chrono::steady_clock::time_point hkf_log_{};
	// Accelerometer-only position, never pulled by the cameras. Compared with the camera
	// position over the last 0.7 s: the desk recording walked ~5 mm/s in the cameras while
	// this integral stayed put (a tracker beside the headset moved 0.3 mm).
	bool sh_ok_ = false;
	double sh_p_[3] = {}, sh_v_[3] = {};
	struct CamZ { int64_t t; double z[3]; double sp[3]; };
	static constexpr int kCZ = 48;
	CamZ cz_[kCZ]{};
	int cz_i_ = 0, cz_n_ = 0;
	// Recent along-look innovations. A depth error that repeats is a real correction;
	// one frame that jumps away from these is the camera's range noise.
	double look_hist_[5] = {};
	int look_hist_n_ = 0, look_hist_i_ = 0;

	static void QToR(const Quat &q, double R[9])
	{
		const double w = q.w, x = q.x, y = q.y, z = q.z;
		R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z); R[2] = 2 * (x * z + w * y);
		R[3] = 2 * (x * y + w * z); R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
		R[6] = 2 * (x * z - w * y); R[7] = 2 * (y * z + w * x); R[8] = 1 - 2 * (x * x + y * y);
	}
	// feed the IMU samples that came in since the last call (hkf_mutex_ held).
	// aw is the chip's own acceleration. A neck radius used to be subtracted here; the cameras
	// never measure that point, and a wrong radius turns a look into a sideways shove that
	// grows with how fast the head is turning.
	void AdvanceHeadKF()
	{
		if (!dev_) return;
		RiftSDevice::ImuStep buf[256];
		for (;;) {
			size_t n = dev_->HistAfter(hkf_last_t_, buf, 256);
			for (size_t i = 0; i < n; i++) {
				const auto &st = buf[i];
				HSnap &h = hs_[hs_n_ % kHS];
				h.t = st.t_us;
				QToR(st.q, h.R);
				h.acc[0] = st.acc_w.x; h.acc[1] = st.acc_w.y; h.acc[2] = st.acc_w.z;
				h.aw[0] = h.acc[0]; h.aw[1] = h.acc[1]; h.aw[2] = h.acc[2];
				h.w[0] = st.w.x; h.w[1] = st.w.y; h.w[2] = st.w.z;
				double dt_real = hkf_last_t_ ? (st.t_us - hkf_last_t_) * 1e-6 : 0.001;
				if (dt_real < 0) dt_real = 0;
				if (dt_real > 0.01) dt_real = 0.01; // a gap (USB stall, restart): don't integrate it
				h.dt = dt_real;
				h.valid = hkf_.ok;
				if (hkf_.ok) {
					hkf_.Propagate(h.R, h.aw, h.dt);
					std::memcpy(h.x, hkf_.x, sizeof(h.x));
					std::memcpy(h.P, hkf_.P, sizeof(h.P));
				}
				if (sh_ok_) {
					double rb[3];
					for (int a = 0; a < 3; a++)
						rb[a] = h.R[a * 3] * hkf_.x[6] + h.R[a * 3 + 1] * hkf_.x[7] + h.R[a * 3 + 2] * hkf_.x[8];
					for (int a = 0; a < 3; a++) {
						const double aa = h.aw[a] - rb[a];
						sh_p_[a] += sh_v_[a] * h.dt + 0.5 * aa * h.dt * h.dt;
						sh_v_[a] += aa * h.dt;
					}
				}
				h.sp[0] = sh_p_[0]; h.sp[1] = sh_p_[1]; h.sp[2] = sh_p_[2];
				h.ready = true;
				hkf_prop_t_ = h.t;
				hs_n_++;
				hs_ready_ = hs_n_;
				hkf_last_t_ = st.t_us;
			}
			if (n < 256) break;
		}
	}
	// a camera-tracking position (IMU point, world) for headset time t_us
	void HeadKFMeasure(int64_t t_us, const Vec3 &pw, const Vec3 &vw)
	{
		std::lock_guard<std::mutex> lk(hkf_mutex_);
		AdvanceHeadKF();
		if (resting_.load()) return;
		if (hs_n_ == 0) return;
		const size_t count = hs_n_ < kHS ? (size_t)hs_n_ : kHS;
		size_t back = 0;
		while (back < count && hs_[(hs_n_ - 1 - back) % kHS].t > t_us) back++;
		if (back >= count) return; // older than the history (shouldn't happen: ~1 s kept)
		const uint64_t k = hs_n_ - 1 - back;
		HSnap &h = hs_[k % kHS];
		if (!h.ready) return;
		// Camera pose is the chip, and so is the filter.
		const double z[3] = {pw.x, pw.y, pw.z};
		const double v[3] = {vw.x, vw.y, vw.z};
		const double spd = std::sqrt(vw.x * vw.x + vw.y * vw.y + vw.z * vw.z);
		// Across the view the fix is a few millimetres. Along the look it is a couple of centimetres.
		const double sig = hkf_cam_noise_.load() * 1e-3 + 0.01 * spd;
		bool quiet = false;
		{
			std::lock_guard<std::mutex> rk(rest_mutex_);
			quiet = rest_t_ > 2.0;
		}
		// Mean optical axis of the two front cameras, in the IMU frame (x right, y up, z back):
		// forward and about 20 deg down. rifts_calib_2.json, T_imu_cam +Z.
		const double look_i[3] = {0.00229963, -0.34845958, -0.93732099};
		const double *R = h.R;
		double axis[3] = {
		    R[0] * look_i[0] + R[1] * look_i[1] + R[2] * look_i[2],
		    R[3] * look_i[0] + R[4] * look_i[1] + R[5] * look_i[2],
		    R[6] * look_i[0] + R[7] * look_i[1] + R[8] * look_i[2]};
		const double an = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
		if (an > 1e-9) { axis[0] /= an; axis[1] /= an; axis[2] /= an; }
		hkf_.sig_a = hkf_accel_noise_.load();
		// Camera motion over ~0.7 s against the accelerometer-only integral over the same span.
		// A desk sit walked the cameras ~5 mm/s with the accelerometer at rest. A lean shows up
		// in both, so the two displacements agree and the camera fix is used.
		bool camera_ok = true;
		double cam_win = 0;
		double imu_m = 1; // no window yet: do not treat the head as still
		bool have_win = false;
		double sp_now[3] = {h.sp[0], h.sp[1], h.sp[2]};
		if (sh_ok_ && cz_n_ > 0) {
			const int64_t want = t_us - 700000;
			int64_t told = 0;
			double z_old[3] = {}, sp_old[3] = {};
			bool have = false;
			for (int i = 0; i < cz_n_; i++) {
				if (cz_[i].t <= want && (!have || cz_[i].t > told)) {
					have = true;
					told = cz_[i].t;
					std::memcpy(z_old, cz_[i].z, sizeof(z_old));
					std::memcpy(sp_old, cz_[i].sp, sizeof(sp_old));
				}
			}
			if (have && t_us - told < 1200000) {
				double dc[3], di[3];
				for (int a = 0; a < 3; a++) {
					dc[a] = z[a] - z_old[a];
					di[a] = sp_now[a] - sp_old[a];
				}
				const double cam_m = std::sqrt(dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2]);
				imu_m = std::sqrt(di[0] * di[0] + di[1] * di[1] + di[2] * di[2]);
				have_win = true;
				cam_win = cam_m;
				const double ex = dc[0] - di[0], ey = dc[1] - di[1], ez = dc[2] - di[2];
				const double mis = std::sqrt(ex * ex + ey * ey + ez * ez);
				const double still = 0.0025; // 2.5 mm: above the tracker's still floor, below the camera walk
				if (imu_m < still) camera_ok = cam_m <= still;
				else camera_ok = mis <= std::max(still, 0.5 * imu_m);
			}
		}
		bool reset = !hkf_.ok || !h.valid;
		if (!reset) {
			std::memcpy(hkf_.x, h.x, sizeof(h.x));
			std::memcpy(hkf_.P, h.P, sizeof(h.P));
			const double dx = z[0] - hkf_.x[0], dy = z[1] - hkf_.x[1], dz = z[2] - hkf_.x[2];
			const double e = std::sqrt(dx * dx + dy * dy + dz * dz);
			const double along = dx * axis[0] + dy * axis[1] + dz * axis[2];
			double across2 = e * e - along * along;
			if (across2 < 0) across2 = 0;
			const double across = std::sqrt(across2);
			// A sideways miss the accelerometer also saw, a first fix, or a long gap restarts.
			// A camera walk with the accelerometer at rest is not a restart: teleporting onto it
			// was the jump. Look error alone does not restart either.
			const bool gap = hkf_meas_t_ == 0 || t_us - hkf_meas_t_ > 500000;
			if (gap || (across > 0.25 && camera_ok)) {
				reset = true;
				if (hkf_meas_t_ != 0) hkf_resets_++;
			} else {
				hkf_err_sum_ += e * e; hkf_err_max_ = std::max(hkf_err_max_, e); hkf_err_n_++;
				hkf_along_sum_ += along * along;
				hkf_across_sum_ += across2;
				if (quiet) hkf_still_n_++;
				Pipe("kf", t_us, {dx, dy, dz, hkf_.x[0], hkf_.x[1], hkf_.x[2], hkf_.x[3], hkf_.x[4], hkf_.x[5]});
				// Hold only after the headset has been taken off and left still.
				// A worn lean keeps taking camera fixes.
				if (resting_.load()) {
					const double keep_b[3] = {hkf_.x[6], hkf_.x[7], hkf_.x[8]};
					const double zv[3] = {0, 0, 0};
					hkf_.UpdateVel(zv, 0.02);
					// The seconds after a hard move: the IMU says stopped, the cameras are still
					// millimetres off, and this update was writing that tail into the accelerometer
					// bias. It then stayed, and the IMU pulled against the cameras. A genuine rest,
					// cameras already within 2 mm, still learns the real bias.
					if (e > 0.002) {
						hkf_.x[6] = keep_b[0];
						hkf_.x[7] = keep_b[1];
						hkf_.x[8] = keep_b[2];
					}
					hkf_zupt_n_++;
				} else {
					const double keep_b[3] = {hkf_.x[6], hkf_.x[7], hkf_.x[8]};
					// Five cameras measure every axis. A confirmed fix uses the same tolerance
					// sideways and along the look. The old 9 mm look tolerance was for the front
					// pair alone, and it threw away real forward motion once the sides were in.
					// An unconfirmed fix still keeps the wider look sigma and the speed term.
					double sig_use = sig;
					double sig_look = hkf_look_noise_.load() * 1e-3;
					if (camera_ok) {
						sig_use = hkf_cam_noise_.load() * 1e-3;
						sig_look = sig_use;
					}
					// A small real movement (under about 1 cm/s). The cameras' few-millimetre
					// wander still agrees with the accelerometer often enough to pass the gate;
					// the same wider tolerance on both axes keeps that wander from stepping the view.
					if (have_win && imu_m < 0.010) {
						if (sig_use < 0.008) sig_use = 0.008;
						if (sig_look < 0.008) sig_look = 0.008;
					}
					// A hard yaw smears the side cameras, and that is the axis that jumped
					// (34 mm at ~440 deg/s). Above ~280 deg/s, trust sideways less.
					if (std::fabs(h.w[1]) > 5.0 && sig_use < 0.020) sig_use = 0.020;
					hkf_.UpdatePos(z, sig_use, axis, sig_look);
					hkf_.x[6] = keep_b[0]; hkf_.x[7] = keep_b[1]; hkf_.x[8] = keep_b[2];
				}
			}
		}
		if (reset) {
			hkf_.Init(z, v, sig, 0.1);
			sh_p_[0] = z[0]; sh_p_[1] = z[1]; sh_p_[2] = z[2];
			sh_v_[0] = sh_v_[1] = sh_v_[2] = 0;
			sh_ok_ = true;
			cz_n_ = 0;
			cz_i_ = 0;
			look_hist_n_ = look_hist_i_ = 0;
			sp_now[0] = z[0]; sp_now[1] = z[1]; sp_now[2] = z[2];
		}
		hkf_meas_t_ = t_us;
		std::memcpy(h.x, hkf_.x, sizeof(h.x));
		std::memcpy(h.P, hkf_.P, sizeof(h.P));
		h.valid = true;
		{
			CamZ &c = cz_[cz_i_];
			c.t = t_us;
			c.z[0] = z[0]; c.z[1] = z[1]; c.z[2] = z[2];
			c.sp[0] = sp_now[0]; c.sp[1] = sp_now[1]; c.sp[2] = sp_now[2];
			cz_i_ = (cz_i_ + 1) % kCZ;
			if (cz_n_ < kCZ) cz_n_++;
		}
		// replay the samples after this one so the state at the newest sample includes the fix.
		for (uint64_t j = k + 1; j < hs_ready_; j++) {
			HSnap &s2 = hs_[j % kHS];
			hkf_.Propagate(s2.R, s2.aw, s2.dt);
			std::memcpy(s2.x, hkf_.x, sizeof(s2.x));
			std::memcpy(s2.P, hkf_.P, sizeof(s2.P));
			s2.valid = true;
		}
		auto nowc = std::chrono::steady_clock::now();
		if (nowc - hkf_log_ > std::chrono::seconds(10)) {
			hkf_log_ = nowc;
			if (hkf_err_n_)
				Log("[deoculus head] position filter: camera vs sensor avg %.1f mm (along look %.1f, across %.1f), max %.1f mm over %d updates (%d while still), %d camera fix(es) skipped, %d restart(s) | accel bias %.3f %.3f %.3f m/s^2 | %s",
				    1000 * std::sqrt(hkf_err_sum_ / hkf_err_n_), 1000 * std::sqrt(hkf_along_sum_ / hkf_err_n_),
				    1000 * std::sqrt(hkf_across_sum_ / hkf_err_n_), 1000 * hkf_err_max_, hkf_err_n_, hkf_still_n_, hkf_zupt_n_, hkf_resets_,
				    hkf_.x[6], hkf_.x[7], hkf_.x[8], head_filter_.load() ? "in use" : "off (old bridge in use)");
			hkf_err_sum_ = hkf_err_max_ = hkf_along_sum_ = hkf_across_sum_ = 0; hkf_err_n_ = hkf_still_n_ = 0; hkf_resets_ = hkf_zupt_n_ = 0;
		}
	}
	// filter position/velocity of the motion sensor at host time now_us; false if not tracking.
	// MakePose subtracts DeviceFromImu so the reported point is the headset origin.
	bool HeadKFNow(int64_t now_us, Vec3 &p, Vec3 &v)
	{
		std::lock_guard<std::mutex> lk(hkf_mutex_);
		if (off_hold_) {
			p = off_hold_pos_;
			v = {0, 0, 0};
			return true;
		}
		if (slam_hold_) {
			p = slam_hold_pos_;
			v = {0, 0, 0};
			return true;
		}
		if (resting_.load()) {
			p = rest_pos_;
			v = {0, 0, 0};
			return true;
		}
		if (!hkf_.ok || hkf_meas_t_ == 0) return false;
		AdvanceHeadKF();
		const int64_t base_t = hkf_prop_t_ ? hkf_prop_t_ : hkf_last_t_;
		double dt = (now_us - dev_->DeviceToHostUs(base_t)) * 1e-6;
		if (dt < 0) dt = 0;
		if (dt > 0.03) dt = 0.03;
		v = {hkf_.x[3], hkf_.x[4], hkf_.x[5]};
		p = {hkf_.x[0] + v.x * dt, hkf_.x[1] + v.y * dt, hkf_.x[2] + v.z * dt};
		return true;
	}
	static Quat QMul(const Quat &a, const Quat &b)
	{
		return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
	}
	static Vec3 QRot(const Quat &q, const Vec3 &v)
	{
		Quat r = QMul(QMul(q, Quat{0, v.x, v.y, v.z}), Quat{q.w, -q.x, -q.y, -q.z});
		return {r.x, r.y, r.z};
	}

	// If the cameras never show up, or stop delivering frames, try to bring them back:
	// first restart the camera stream, then re-initialise the headset.
	void CameraWatchdog()
	{
		if (!cam_ || !dev_) return;
		auto now = std::chrono::steady_clock::now();
		if (cam_start_ == std::chrono::steady_clock::time_point{}) cam_start_ = now;
		uint64_t f = cam_->frames.load();
		if (f != cam_last_frames_) {
			cam_last_frames_ = f;
			cam_last_frame_time_ = now;
			cam_recover_level_ = 0;
			return;
		}
		auto since_action = now - cam_last_action_;
		bool missing = !cam_->Opened() && now - cam_start_ > std::chrono::seconds(15);
		bool stalled = cam_->Opened() && f > 0 && now - cam_last_frame_time_ > std::chrono::seconds(3);
		if ((missing || stalled) && since_action > std::chrono::seconds(20)) {
			cam_recover_level_ = cam_recover_level_ < 2 ? cam_recover_level_ + 1 : 2;
			Log("[deoculus cam] camera %s - recovery step %d", missing ? "not found" : "stalled", cam_recover_level_);
			dev_->RequestRecovery(cam_recover_level_);
			cam_last_action_ = now;
		}
	}

	void RunFrame()
	{
		UpdateFarImagePoint();
		UpdateSlam();
		CameraWatchdog();
		RecordingCheck();
		if (leds_) {
			auto now = std::chrono::steady_clock::now();
			if (now - last_led_stats_ > std::chrono::seconds(10)) {
				last_led_stats_ = now;
				OptPose a = GetOptical(0), b = GetOptical(1);
				Log("[deoculus leds] frames %llu, dots %llu, found %llu, tracked %llu, rejected tilt %llu jump %llu | left %s (%d LEDs) right %s (%d LEDs)",
				    (unsigned long long)leds_->frames, (unsigned long long)leds_->blobs_seen,
				    (unsigned long long)leds_->acquisitions, (unsigned long long)leds_->tracked,
				    (unsigned long long)leds_->RejectedTilt(), (unsigned long long)leds_->RejectedJump(),
				    a.valid ? "tracking" : "lost", a.leds, b.valid ? "tracking" : "lost", b.leds);
				if (lights_) {
					Vec3 lc;
					{
						std::lock_guard<std::mutex> lk(lc_mutex_);
						lc = lc_applied_;
					}
					Log("[deoculus lights] head drift correction applied: %.1f %.1f %.1f cm (%s, %d light(s) confirmed, fit %.1f mm)",
					    lc.x * 100, lc.y * 100, lc.z * 100, g_light_correction.load() ? "on" : "off", lights_->Confirmed(),
					    lights_->RecentResidualMm());
				}
				Log("[deoculus leds] learned camera pointing corrections (px): front-left %.2f %.2f, front-right %.2f %.2f, side-left %.2f %.2f, side-right %.2f %.2f, top %.2f %.2f",
				    leds_->cam_corr_[0][0] * 190, leds_->cam_corr_[0][1] * 190, leds_->cam_corr_[1][0] * 190, leds_->cam_corr_[1][1] * 190,
				    leds_->cam_corr_[2][0] * 190, leds_->cam_corr_[2][1] * 190, leds_->cam_corr_[3][0] * 190, leds_->cam_corr_[3][1] * 190,
				    leds_->cam_corr_[4][0] * 190, leds_->cam_corr_[4][1] * 190);
				// ~50 fits to settle: keep it once it has learned from clearly more than that
				if (const int fits = leds_->corr_fits.load(); fits >= 200 && fits - corr_saved_ >= 100) {
					corr_saved_ = fits;
					leds_->SaveCorrections(DriverRoot() + "\\slam\\camera_pointing.txt");
				}
			}
		}
		if (cam_) {
			auto now = std::chrono::steady_clock::now();
			if (now - last_cam_timing_ > std::chrono::seconds(2)) {
				last_cam_timing_ = now;
				std::string report = CamTimes().TakeReport();
				size_t start = 0;
				while (start < report.size()) {
					size_t end = report.find('\n', start);
					if (end == std::string::npos) end = report.size();
					if (end > start) Log("%s", report.substr(start, end - start).c_str());
					start = end + 1;
				}
			}
		}
		if (slam_ || cam_) {
			auto now = std::chrono::steady_clock::now();
			if (now - last_slam_stats_ > std::chrono::seconds(10)) {
				last_slam_stats_ = now;
				std::lock_guard<std::mutex> lk(slam_mutex_);
				uint64_t push_us = slam_ ? slam_->feed_us.load() : 0;
				uint64_t push_max = slam_ ? slam_->feed_us_max.exchange(push_us) : 0;
				Log("[deoculus slam] camera frames %llu (slam %llu, bad %llu) | basalt imu %llu, frame sets %llu, poses %llu, dropped %llu | "
				    "push %.1f ms (worst %.1f) | pos %.3f %.3f %.3f | IMU vs camera orientation: mean %.2f max %.2f deg | latency %.0f ms",
				    cam_ ? (unsigned long long)cam_->frames.load() : 0ULL,
				    cam_ ? (unsigned long long)cam_->slam_frames.load() : 0ULL,
				    cam_ ? (unsigned long long)cam_->bad_frames.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->imu_pushed.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->frames_pushed.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->poses_out.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->frames_dropped.load() : 0ULL,
				    push_us / 1000.0, push_max / 1000.0, slam_pos_[0], slam_pos_[1],
				    slam_pos_[2], corr_n_ ? corr_sum_ / corr_n_ * 57.29578 : 0.0, corr_max_ * 57.29578,
				    slam_t_us_ ? (std::chrono::duration_cast<std::chrono::microseconds>(
				                      std::chrono::steady_clock::now().time_since_epoch()).count() -
				                  dev_->DeviceToHostUs(slam_t_us_)) / 1000.0 : 0.0);
				corr_sum_ = corr_max_ = 0;
				corr_n_ = 0;
			}
		}
		// once gravity has settled, make "forward" the direction the headset faced at startup
		auto now = std::chrono::steady_clock::now();
		if (!recentered_ && dev_ && dev_->GetState().valid) {
			if (first_valid_ == std::chrono::steady_clock::time_point{}) first_valid_ = now;
			else if (now - first_valid_ > std::chrono::seconds(2)) {
				dev_->Recenter();
				recentered_ = true;
				Log("[deoculus] recentred yaw");
			}
		}
		// experimental scan-out compensation: rebuild the lens correction as head rotation changes
		{
			double scan_ms;
			{
				std::lock_guard<std::mutex> lk(lens_mutex_);
				scan_ms = lens_.scanout_ms;
			}
			// live rebuilding makes SteamVR stutter; it stays off unless scan_live_ is set
			if (scan_live_ && scan_ms != 0 && dev_ && id_ != k_unTrackedDeviceIndexInvalid &&
			    now - last_scan_update_ > std::chrono::milliseconds(12)) {
				Vec3 w = dev_->GetState().angular_vel;
				double dw = std::sqrt((w.x - scan_w_.x) * (w.x - scan_w_.x) + (w.y - scan_w_.y) * (w.y - scan_w_.y) +
				                      (w.z - scan_w_.z) * (w.z - scan_w_.z));
				if (dw > 0.05) {
					{
						std::lock_guard<std::mutex> lk(lens_mutex_);
						scan_w_ = w;
					}
					last_scan_update_ = now;
					scan_updates_++;
					VREvent_Data_t data = {};
					VRServerDriverHost()->VendorSpecificEvent(id_, VREvent_LensDistortionChanged, data, 0);
				}
			} else if (!scan_live_) {
				std::lock_guard<std::mutex> lk(lens_mutex_);
				// fixed test speed: turning right = negative rotation about +y (y up)
				scan_w_ = {0, -lens_.scanout_test_dps * 3.14159265358979 / 180.0, 0};
			}
		}
		// live lens tuning
		if (now - last_tuning_check_ > std::chrono::milliseconds(300)) {
			last_tuning_check_ = now;
			if (LoadTuning(false) && id_ != k_unTrackedDeviceIndexInvalid) {
				VREvent_Data_t data = {};
				VRServerDriverHost()->VendorSpecificEvent(id_, VREvent_LensDistortionChanged, data, 0);
			}
		}
	}

private:
	// returns true if new values were applied
	bool LoadTuning(bool force)
	{
		// compare contents (file times on Windows are only 1 s precise)
		std::string j;
		if (!ReadFile(tuning_path_, j)) {
			if (force) Log("[deoculus] no tuning.json at %s, using built-in lens values", tuning_path_.c_str());
			return false;
		}
		if (!force && j == tuning_last_) return false;
		tuning_last_ = j;
		LensParams L;
		{
			std::lock_guard<std::mutex> lk(lens_mutex_);
			L = lens_;
		}
		ApplyTuning(L, j);
		double nf = neck_forward_, nu = neck_up_, ps = prediction_scale_, ipd = ipd_mm_, rec = 0;
		JsonNumber(j, "record_imu", rec);
		if (dev_) dev_->SetRecording(rec > 0.5, DriverRoot() + "\\imu_record.csv");
		JsonNumber(j, "ipd_mm", ipd);
		if (ipd < 50 || ipd > 80) ipd = 63.5;
		JsonNumber(j, "neck_forward_m", nf);
		JsonNumber(j, "neck_up_m", nu);
		JsonNumber(j, "prediction_scale", ps);
		{
			double pe = 0;
			JsonNumber(j, "pose_extra_ms", pe);
			pose_extra_ms_ = std::max(0.0, std::min(30.0, pe));
			double aa = 1;
			JsonNumber(j, "angular_accel", aa);
			if ((aa > 0.5) != angular_accel_.load()) Log("[deoculus] head angular acceleration for SteamVR's prediction: %s", aa > 0.5 ? "on" : "off");
			angular_accel_ = aa > 0.5;
			double so = 1;
			JsonNumber(j, "slam_orientation", so);
			if (dev_) dev_->SetSlamOrientation(so > 0.5);
			if ((so > 0.5) != slam_orient_logged_) Log("[deoculus] camera tracking corrects head rotation: %s", so > 0.5 ? "on" : "off");
			slam_orient_logged_ = so > 0.5;
			double hf = 1;
			JsonNumber(j, "head_filter", hf);
			if ((hf > 0.5) != head_filter_.load()) Log("[deoculus] head position filter: %s", hf > 0.5 ? "on" : "off (old bridge)");
			head_filter_ = hf > 0.5;
			double an = 0.1, cn = 3.0, ln = 25.0;
			JsonNumber(j, "head_filter_accel_noise", an);
			JsonNumber(j, "head_filter_camera_noise_mm", cn);
			JsonNumber(j, "head_filter_look_noise_mm", ln);
			const double cn_use = std::max(0.5, std::min(30.0, cn));
			const double ln_use = std::max(5.0, std::min(80.0, ln));
			if (!hkf_noise_logged_ || std::fabs(cn_use - hkf_cam_noise_.load()) > 0.05 ||
			    std::fabs(ln_use - hkf_look_noise_.load()) > 0.05)
				Log("[deoculus head] while moving, camera position is %.1f mm across and %.1f mm along the look. While still, the look distance is not used and velocity is measured as stopped",
				    cn_use, ln_use);
			hkf_noise_logged_ = true;
			hkf_accel_noise_ = std::max(0.01, std::min(2.0, an));
			hkf_cam_noise_ = cn_use;
			hkf_look_noise_ = ln_use;
		}
		{
			double fi = 100; // metres; 0 = SteamVR's own 2 m sheet (see UpdateFarImagePoint)
			JsonNumber(j, "far_image_m", fi);
			far_image_m_ = fi <= 0 ? 0 : std::max(1.0, std::min(1000.0, fi));
		}
		{
			double rm = 1;
			JsonNumber(j, "room_map", rm);
			room_on_ = rm > 0.5;
		}
		double ef = eye_forward_, sp = slam_position_ ? 1 : 0;
		JsonNumber(j, "eye_forward_m", ef);
		JsonNumber(j, "slam_position", sp);
		double gg = 1.0, dpt = disp_pitch_deg_, dyw = disp_yaw_deg_, drl = disp_roll_deg_;
		JsonNumber(j, "gravity_gain", gg);
		JsonNumber(j, "display_pitch_deg", dpt);
		JsonNumber(j, "display_yaw_deg", dyw);
		JsonNumber(j, "display_roll_deg", drl);
		if (dev_) dev_->SetGravityGain(gg);
		// Gyro scale: rotation measured 1.6% short against Meta's runtime (box test, no camera
		// tracking involved). Fixed, not learned from Basalt: Basalt is fed these same gyro
		// readings, so learning the scale from it feeds back on itself (it ran away to 1.036).
		double gyg = 1.0; // 1.000 measured against a Vive tracker (27-tracker-check.py); 1.016 was wrong
		JsonNumber(j, "gyro_gain", gyg);
		{
			double cf = 1;
			JsonNumber(j, "controller_filter", cf);
			if ((cf > 0.5) != g_controller_filter) Log("[deoculus] controller tracking: %s", cf > 0.5 ? "Kalman filter" : "previous method");
			g_controller_filter = cf > 0.5;
			double aeo = 1;
			JsonNumber(j, "auto_exposure", aeo);
			if ((aeo > 0.5) != ae_enabled_ && dev_) {
				if (aeo <= 0.5) for (int c = 0; c < 5; c++) dev_->SetSlamExposure(c, 14003, 240); // back to the fixed default
				ae_base_ok_ = false; // re-read the starting point when it's switched back on
				Log("[deoculus cam] auto-exposure %s", aeo > 0.5 ? "on" : "off (fixed exposure)");
			}
			ae_enabled_ = aeo > 0.5;
			double mid = 0;
			JsonNumber(j, "slam_mid_exposure", mid);
			if ((mid > 0.5) != slam_mid_exposure_) Log("[deoculus slam] frame time: %s", mid > 0.5 ? "middle of the exposure" : "start of the exposure");
			slam_mid_exposure_ = mid > 0.5;
			double cto = 0;
			JsonNumber(j, "camera_time_offset_ms", cto);
			cto = std::max(-60.0, std::min(60.0, cto));
			if (std::fabs(cto - cam_time_offset_ms_.load()) > 0.01) {
				Log("[deoculus slam] camera time offset %+.1f ms (restarting camera tracking)", cto);
				cam_time_offset_ms_ = cto;
				cam_time_restart_ = true; // Basalt must not see its frame times jump: start it fresh
			}
			double sm = 1.0;
			JsonNumber(j, "controller_smoothing", sm);
			if (sm < 0.3) sm = 0.3;
			if (sm > 4.0) sm = 4.0;
			g_controller_smoothing = sm;
			// off by default: in a dim room it made the images sharper but too dark (gain already at
			// maximum) and Basalt drifted just as much (18 cm vs 22 cm in the same head-shake test,
			// 5 cm with the room light on). Kept as an option.
			double mb = 0;
			JsonNumber(j, "max_motion_blur_px", mb);
			if (mb < 0) mb = 0;
			if (mb > 20) mb = 20;
			max_blur_px_ = mb; // 0 = no motion cap
			double cd = 1;
			JsonNumber(j, "controller_dots", cd);
			if ((cd > 0.5) != g_controller_dots.load()) Log("[deoculus] controller frames with 2-4 LEDs: %s", cd > 0.5 ? "used" : "ignored");
			g_controller_dots = cd > 0.5;
			const char *rot_key[2][3] = {
				{"ctrl_left_rot_x_deg", "ctrl_left_rot_y_deg", "ctrl_left_rot_z_deg"},
				{"ctrl_right_rot_x_deg", "ctrl_right_rot_y_deg", "ctrl_right_rot_z_deg"},
			};
			for (int s = 0; s < 2; s++)
				for (int a = 0; a < 3; a++) {
					double deg = 0;
					JsonNumber(j, rot_key[s][a], deg);
					if (deg < -180) deg = -180;
					if (deg > 180) deg = 180;
					g_ctrl_rot_deg[s][a] = deg;
				}
			double cbl = 1;
			JsonNumber(j, "camera_blend", cbl);
			if ((cbl > 0.5) != g_camera_blend.load()) Log("[deoculus] controller cameras: %s", cbl > 0.5 ? "blended in the filter" : "one fitted pose (previous method)");
			g_camera_blend = cbl > 0.5;
			double sdz = 0.08;
			JsonNumber(j, "stick_deadzone", sdz);
			g_stick_deadzone = std::max(0.0, std::min(0.25, sdz));
			double ht = 0, hp = 39, hd = 1;
			JsonNumber(j, "hand_tracking", ht);
			JsonNumber(j, "hand_pitch_deg", hp);
			JsonNumber(j, "hand_devices", hd);
			g_hand_tracking = ht > 0.5;
			g_hand_devices = hd > 0.5;
			g_hand_pitch = std::max(-90.0, std::min(90.0, hp));
			double lc = 0; // off by default: its corrections made the head position bounce
			JsonNumber(j, "light_correction", lc);
			if ((lc > 0.5) != g_light_correction.load()) Log("[deoculus lights] head drift correction from room lights: %s", lc > 0.5 ? "on" : "off");
			g_light_correction = lc > 0.5;
		}
		if (gyg < 0.95 || gyg > 1.05) gyg = 1.016;
		if (dev_) dev_->SetGyroGain(gyg);
		{
			std::lock_guard<std::mutex> lk(lens_mutex_);
			lens_ = L;
			neck_forward_ = nf;
			neck_up_ = nu;
			prediction_scale_ = ps;
			eye_forward_ = ef;
			disp_pitch_deg_ = dpt; disp_yaw_deg_ = dyw; disp_roll_deg_ = drl;
			slam_position_ = sp > 0.5;
		}
		if (std::fabs(ipd - ipd_mm_) > 0.01) {
			ipd_mm_ = ipd;
			ApplyIpd();
		}
		Log("[deoculus] neck: forward %.3f m, up %.3f m, prediction x%.2f | camera position %s, eyes %.3f m in front of headset origin | gravity correction x%.2f gyro gain %.4f | display tilt pitch %.2f yaw %.2f roll %.2f deg",
		    nf, nu, ps, sp > 0.5 ? "on" : "off", ef, gg, gyg, dpt, dyw, drl);
		Log("[deoculus] lens tuning: map scale %.3f map k1 %.3f k2 %.3f flip x %d flip y %d swap eyes %d | scan-out %.1f ms for %.0f deg/s | centre shift up %.1f nasal %.1f px, centre size %.3f",
		    L.map_scale, L.map_k1, L.map_k2, L.map_flip_x > 0.5, L.map_flip_y > 0.5, L.map_swap_eyes > 0.5, L.scanout_ms, L.scanout_test_dps, L.map_shift_y, L.map_shift_nasal, L.map_center);
		return true;
	}

	uint32_t id_ = k_unTrackedDeviceIndexInvalid;
	int32_t edid_vid_ = 0, edid_pid_ = 0, width_ = 0, height_ = 0;
	float refresh_ = 0, eye_height_ = 0.0f, margin_ = 1.0f;
	int32_t rotation_ = 90;
	bool swap_eyes_ = false;
public:
	RiftSControllers *Controllers() { return ctrls_.get(); }
	// current head pose as SteamVR sees it (position + orientation)
	DriverPose_t HeadPose() { return MakePose(dev_ ? dev_->GetState() : HeadState{}); }

private:
	std::unique_ptr<RiftSControllers> ctrls_;
	std::unique_ptr<ConstellationTracker> leds_;
	std::unique_ptr<LightMap> lights_; // room lights as reference points
	std::mutex lc_mutex_;
	Vec3 lc_applied_;      // head-drift correction from the room lights currently applied (world, m)
	int64_t lc_last_us_ = 0;
	double scale_cam_ = 0, scale_gyro_ = 0, scale_prev_cam_ = 0, scale_prev_gyro_ = 0;
	int64_t scale_prev_t_ = 0;
	bool scale_have_prev_ = false;
	std::chrono::steady_clock::time_point scale_log_{};
	std::mutex opt_mutex_;
	OptPose opt_[2];
	// Room position held while a controller's IMU says it is still. See OnControllerFrame.
	bool hold_ok_[2] = {false, false};
	int hold_miss_[2] = {0, 0};
	Vec3 hold_pw_[2]{};
	std::chrono::steady_clock::time_point last_led_stats_{};
	std::unique_ptr<RiftSDevice> dev_;
	// camera-based position tracking
	bool slam_enabled_ = false;
	std::unique_ptr<SlamTracker> slam_;
	std::vector<std::unique_ptr<SlamTracker>> slam_old_; // stuck trackers, parked until shutdown
	std::atomic<SlamTracker *> slam_cur_{nullptr};
	uint32_t slam_cams_ = 2;
	uint64_t wd_poses_ = 0, wd_frames_ = 0;
	uint64_t wd_frames2_ = 0, wd_cam_slam_ = 0;
	std::chrono::steady_clock::time_point wd_since2_{};
	std::atomic<uint64_t> slam_skip_[3] = {{0}, {0}, {0}}; // frames not given to Basalt: no tracker, no IMU yet, bad crop
	std::chrono::steady_clock::time_point wd_since_{}, wd_last_restart_{};
	bool realign_pos_ = false;
	Vec3 last_head_pos_;
	bool have_last_head_pos_ = false;
	Vec3 slam_pos_off_;
	Vec3 slam_home_;               // first camera-tracked head position (runaway check)
	bool slam_home_set_ = false, runaway_ = false, tilt_log_pending_ = false;
	int64_t runaway_since_us_ = 0;
	std::atomic<bool> resting_{false};
	bool rest_screen_off_ = false;
	Vec3 rest_pos_{};
	bool worn_prev_ = true;
	bool restart_when_still_ = false, restart_runaway_ = false, check_after_on_ = false, off_pos_ok_ = false;
	bool slam_hold_ = false;
	Vec3 slam_hold_pos_{};
	bool off_hold_ = false; // headset off: the player stays at off_hold_pos_ (worn_spot.h; hkf_mutex_)
	Vec3 off_hold_pos_{};
	void BeginSlamHold()
	{
		Vec3 held{};
		bool have = false;
		{
			std::lock_guard<std::mutex> lk(slam_mutex_);
			if (slam_have_pos_) {
				held = {slam_pos_[0], slam_pos_[1], slam_pos_[2]};
				have = true;
			}
		}
		if (!have) return;
		std::lock_guard<std::mutex> lk(hkf_mutex_);
		slam_hold_pos_ = held;
		slam_hold_ = true;
		if (hkf_.ok) {
			hkf_.x[0] = held.x;
			hkf_.x[1] = held.y;
			hkf_.x[2] = held.z;
			hkf_.x[3] = hkf_.x[4] = hkf_.x[5] = 0;
		}
	}
	char runaway_why_[160] = {};
	std::chrono::steady_clock::time_point feat_log_{};
	Vec3 off_pos_;
	std::chrono::steady_clock::time_point restart_wait_since_{};
	std::chrono::steady_clock::time_point off_since_{};
	std::unique_ptr<RiftSCamera> cam_;
	std::vector<uint8_t> cam_buf_[5];
	std::atomic<int64_t> cam_epoch_offset_us_{0};
	std::mutex dump_frame_mu_;
	int dump_left_ = 0;
	bool dump_ctrl_only_ = false;
	std::chrono::steady_clock::time_point cam_start_{}, cam_last_frame_time_{}, cam_last_action_{};
	uint64_t cam_last_frames_ = 0;
	int cam_recover_level_ = 0;
	std::string dump_dir_;
	std::chrono::steady_clock::time_point last_dump_check_{};
	int64_t last_slam_t_ns_ = 0;
	std::mutex slam_mutex_;
	std::mutex hfilt_mutex_, push_mutex_;
	Vec3 hres_, hfilt_p0_, hfilt_v0_;
	int64_t hfilt_t0_ = 0;
	bool hfilt_ok_ = false;
	std::chrono::steady_clock::time_point hfilt_t_{};
	bool slam_have_pos_ = false, yaw_init_ = false;
	double slam_pos_[3] = {0, 0, 0}, slam_vel_[3] = {0, 0, 0}, slam_yaw_ = 0;
	int64_t slam_t_us_ = 0;
	double corr_sum_ = 0, corr_max_ = 0;
	uint64_t corr_n_ = 0;
	std::chrono::steady_clock::time_point last_slam_stats_{};
	std::chrono::steady_clock::time_point last_cam_timing_{};
	bool recentered_ = false;
	std::chrono::steady_clock::time_point first_valid_{}, last_tuning_check_{};
	std::mutex lens_mutex_;
	LensParams lens_;
	LensLut lut_;
	double neck_forward_ = 0.08, neck_up_ = 0.10, prediction_scale_ = 1.0, ipd_mm_ = 63.5, eye_forward_ = 0.0;
	bool slam_position_ = true;
	double disp_pitch_deg_ = 0, disp_yaw_deg_ = 0, disp_roll_deg_ = 0;
	Vec3 scan_w_;  // head angular velocity used by the scan-out compensation (lens_mutex_)
	std::chrono::steady_clock::time_point last_scan_update_{};
	uint64_t scan_updates_ = 0;
	bool scan_live_ = false;
	VRInputComponentHandle_t far_point_ = k_ulInvalidInputComponentHandle;
	std::atomic<double> far_image_m_{100.0};
	double far_applied_m_ = -1;
	EVRInputError far_err_ = VRInputError_None;
	std::chrono::steady_clock::time_point far_sent_{};
	float frustum_[2][4] = {};
	std::string tuning_path_;
	std::string tuning_last_;
};

// ---------------------------------------------------------------------------------------
// Touch controller as a SteamVR device. Phase 1: buttons/axes + IMU rotation; position from
// a simple arm model hung off the head until constellation (LED) tracking exists.
class RiftSTouch : public ITrackedDeviceServerDriver
{
public:
	RiftSTouch(int side, RiftSHmd *hmd) : side_(side), hmd_(hmd) {}

	EVRInitError Activate(uint32_t id) override
	{
		id_ = id;
		bool left = side_ == RiftSControllers::kLeft;
		auto c = VRProperties()->TrackedDeviceToPropertyContainer(id);
		VRProperties()->SetStringProperty(c, Prop_TrackingSystemName_String, "deoculus");
		VRProperties()->SetStringProperty(c, Prop_ModelNumber_String, left ? "Rift S Touch (Left)" : "Rift S Touch (Right)");
		VRProperties()->SetStringProperty(c, Prop_ManufacturerName_String, "de-oculus");
		VRProperties()->SetStringProperty(c, Prop_ControllerType_String, "oculus_touch");
		VRProperties()->SetStringProperty(c, Prop_InputProfilePath_String, "{deoculus}/input/rift_s_touch_profile.json");
		VRProperties()->SetInt32Property(c, Prop_ControllerRoleHint_Int32,
		                                 left ? TrackedControllerRole_LeftHand : TrackedControllerRole_RightHand);
		VRProperties()->SetStringProperty(c, Prop_RenderModelName_String,
		                                  left ? "oculus_rifts_controller_left" : "oculus_rifts_controller_right");
		VRProperties()->SetUint64Property(c, Prop_CurrentUniverseId_Uint64, 0xDE0C);
		auto in = VRDriverInput();
		if (left) {
			in->CreateBooleanComponent(c, "/input/x/click", &h_[kA]);
			in->CreateBooleanComponent(c, "/input/x/touch", &h_[kAT]);
			in->CreateBooleanComponent(c, "/input/y/click", &h_[kB]);
			in->CreateBooleanComponent(c, "/input/y/touch", &h_[kBT]);
			in->CreateBooleanComponent(c, "/input/application_menu/click", &h_[kMenu]);
			// SteamVR's Oculus Touch dashboard binding listens to the left system path.
			// The physical Oculus button is on the right controller, so that press is
			// reported here as well.
			in->CreateBooleanComponent(c, "/input/system/click", &h_[kSystem]);
		} else {
			in->CreateBooleanComponent(c, "/input/a/click", &h_[kA]);
			in->CreateBooleanComponent(c, "/input/a/touch", &h_[kAT]);
			in->CreateBooleanComponent(c, "/input/b/click", &h_[kB]);
			in->CreateBooleanComponent(c, "/input/b/touch", &h_[kBT]);
			in->CreateBooleanComponent(c, "/input/system/click", &h_[kMenu]);
		}
		in->CreateScalarComponent(c, "/input/trigger/value", &h_[kTrig], VRScalarType_Absolute, VRScalarUnits_NormalizedOneSided);
		in->CreateBooleanComponent(c, "/input/trigger/click", &h_[kTrigC]);
		in->CreateBooleanComponent(c, "/input/trigger/touch", &h_[kTrigT]);
		in->CreateScalarComponent(c, "/input/grip/value", &h_[kGrip], VRScalarType_Absolute, VRScalarUnits_NormalizedOneSided);
		in->CreateBooleanComponent(c, "/input/grip/click", &h_[kGripC]);
		in->CreateScalarComponent(c, "/input/joystick/x", &h_[kJX], VRScalarType_Absolute, VRScalarUnits_NormalizedTwoSided);
		in->CreateScalarComponent(c, "/input/joystick/y", &h_[kJY], VRScalarType_Absolute, VRScalarUnits_NormalizedTwoSided);
		in->CreateBooleanComponent(c, "/input/joystick/click", &h_[kJC]);
		in->CreateBooleanComponent(c, "/input/joystick/touch", &h_[kJT]);
		in->CreateHapticComponent(c, "/output/haptic", &h_[kHaptic]);
		Log("[deoculus] %s Touch controller activated as device %u", left ? "left" : "right", id);
		return VRInitError_None;
	}
	void Deactivate() override { id_ = k_unTrackedDeviceIndexInvalid; }
	void EnterStandby() override {}
	void *GetComponent(const char *) override { return nullptr; }
	void DebugRequest(const char *, char *resp, uint32_t size) override { if (size) resp[0] = 0; }
	DriverPose_t GetPose() override { return last_pose_; }

	// Where the controller's LED-model origin is (world) at a host time: last camera anchor moved
	// by the accelerometer since then. Called from the camera thread to seed LED tracking.
	// Timing between the camera and the controller IMU: during fast motion, try the prediction with
	// the IMU history shifted by -40..+40 ms and see which shift matches the camera best. Applied
	// every 10 s (only when clearly better than the current timing), and logged.
	static constexpr int kShifts = 17; // -40 .. +40 ms in 5 ms steps
	double shift_err_[kShifts] = {0};
	int shift_n_ = 0;
	std::atomic<int64_t> time_off_us_{0};
	int64_t TimeOffsetUs() const { return time_off_us_.load(); }
	std::chrono::steady_clock::time_point shift_log_{};
	void MeasureTimeOffset(RiftSControllers *cs, const Vec3 &meas, double fdt, const Vec3 &iv)
	{
		double spd = std::sqrt(iv.x * iv.x + iv.y * iv.y + iv.z * iv.z);
		if (spd < 0.5 || fdt > 0.1) return; // only fast motion tells timing apart
		Quat Yq{std::cos(yaw_off_ / 2), 0, std::sin(yaw_off_ / 2), 0};
		double errs[kShifts];
		for (int i = 0; i < kShifts; i++) {
			int64_t sh = (i - kShifts / 2) * 5000;
			Vec3 ipa, iva, ipb, ivb;
			Quat qa, qb;
			if (!cs->InertialAt(side_, anchor_us_ + sh, &ipa, &iva) || !cs->InertialAt(side_, anchor_us_ + (int64_t)(fdt * 1e6) + sh, &ipb, &ivb) ||
			    !cs->OrientationAt(side_, anchor_us_ + sh, &qa) || !cs->OrientationAt(side_, anchor_us_ + (int64_t)(fdt * 1e6) + sh, &qb))
				return;
			Vec3 d = Rot(Yq, {ipb.x - ipa.x, ipb.y - ipa.y, ipb.z - ipa.z});
			if (imu_pos_ok_) {
				Vec3 la = Rot(Mul(Yq, qa), imu_pos_), lb = Rot(Mul(Yq, qb), imu_pos_);
				d = {d.x - (lb.x - la.x), d.y - (lb.y - la.y), d.z - (lb.z - la.z)};
			}
			Vec3 pr{anchor_.x + d.x - drift_.x * fdt, anchor_.y + d.y - drift_.y * fdt, anchor_.z + d.z - drift_.z * fdt};
			errs[i] = (meas.x - pr.x) * (meas.x - pr.x) + (meas.y - pr.y) * (meas.y - pr.y) + (meas.z - pr.z) * (meas.z - pr.z);
		}
		for (int i = 0; i < kShifts; i++) shift_err_[i] += errs[i];
		shift_n_++;
		auto now = std::chrono::steady_clock::now();
		if (shift_n_ >= 60 && now - shift_log_ > std::chrono::seconds(10)) {
			shift_log_ = now;
			int best = kShifts / 2;
			for (int i = 0; i < kShifts; i++) if (shift_err_[i] < shift_err_[best]) best = i;
			double cur = std::sqrt(shift_err_[kShifts / 2] / shift_n_) * 1000, bst = std::sqrt(shift_err_[best] / shift_n_) * 1000;
			int sh_ms = (best - kShifts / 2) * 5;
			bool apply = false; // diagnostic only: it ran to the edge of the range and made tracking worse
			if (apply) time_off_us_ = std::max<int64_t>(-80000, std::min<int64_t>(80000, time_off_us_.load() + sh_ms * 1000));
			Log("[deoculus] %s controller timing: fast-motion error %.1f mm now, %.1f mm with %+d ms -> %s (offset now %+lld ms)",
			    side_ == 0 ? "left" : "right", cur, bst, sh_ms, apply ? "applied" : "kept", (long long)(time_off_us_.load() / 1000));
			for (int i = 0; i < kShifts; i++) shift_err_[i] = 0;
			shift_n_ = 0;
		}
	}

	// Diagnostic: while <driver>\\log_fixes exists, every camera fix is written next to the
	// accelerometer prediction (controllers\\fixes_left.csv / fixes_right.csv).
	FILE *fixlog_ = nullptr;
	std::chrono::steady_clock::time_point fixlog_check_{};
	void LogFix(int64_t t, const Vec3 &meas, const Vec3 &pred, const Vec3 &ip, const Vec3 &iv, const Quat &q,
	            const ControllerState &st, int leds, double fdt)
	{
		auto now = std::chrono::steady_clock::now();
		if (now - fixlog_check_ > std::chrono::seconds(1)) {
			fixlog_check_ = now;
			bool on = GetFileAttributesA((DriverRoot() + "\\log_fixes").c_str()) != INVALID_FILE_ATTRIBUTES;
			if (on && !fixlog_) {
				fixlog_ = std::fopen((DriverRoot() + (side_ == 0 ? "\\controllers\\fixes_left.csv" : "\\controllers\\fixes_right.csv")).c_str(), "w");
				if (fixlog_) std::fprintf(fixlog_, "t_us,fdt,leds,meas_x,meas_y,meas_z,pred_x,pred_y,pred_z,ip_x,ip_y,ip_z,iv_x,iv_y,iv_z,qw,qx,qy,qz,wx,wy,wz,yaw_off,drift_x,drift_y,drift_z\n");
			} else if (!on && fixlog_) {
				std::fclose(fixlog_);
				fixlog_ = nullptr;
			}
		}
		if (!fixlog_) return;
		std::fprintf(fixlog_, "%lld,%.4f,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f\n",
		             (long long)t, fdt, leds, meas.x, meas.y, meas.z, pred.x, pred.y, pred.z, ip.x, ip.y, ip.z, iv.x, iv.y, iv.z,
		             q.w, q.x, q.y, q.z, st.angular_vel.x, st.angular_vel.y, st.angular_vel.z, yaw_off_, drift_.x, drift_.y, drift_.z);
	}

	// How much of a camera fix's mismatch to take. Motion comes from the accelerometer; the camera
	// only corrects its drift. A mismatch of a few mm is camera noise (fit flips): take a little,
	// so it averages out. Bigger ones are real drift: take most of it.
	static double CorrGain(double err_m, int leds)
	{
		double kmax = leds >= 7 ? 0.7 : 0.5;
		double k = 0.08 + (kmax - 0.08) * std::min(1.0, std::max(0.0, (err_m - 0.005) / 0.02));
		return k;
	}

	// ---- Kalman filter (controller_filter = 1) ----
	ekf::Filter filt_;
	std::mutex filt_mutex_;
	bool filt_imu_set_ = false;
	void FiltImu(int64_t t, const double a[3], const double g[3])
	{
		std::lock_guard<std::mutex> lk(filt_mutex_);
		filt_.Imu(t, {a[0], a[1], a[2]}, {g[0], g[1], g[2]});
		Publish();
	}
	// readers (SteamVR's driver loop, the LED tracker) only ever take this short lock
	std::mutex pub_mutex_;
	ekf::Filter::Snap pub_;
	int rest_held_pub_ = 0;
	double rest_held_max_pub_ = 0;
	void Publish()
	{
		ekf::Filter::Snap n = filt_.MakeSnap();
		std::lock_guard<std::mutex> lk(pub_mutex_);
		pub_ = n;
		rest_held_pub_ = filt_.rest_held;
		rest_held_max_pub_ = filt_.rest_held_max;
	}
	ekf::Filter::Snap GetPub()
	{
		std::lock_guard<std::mutex> lk(pub_mutex_);
		return pub_;
	}
	void FiltFix(int64_t t, const Vec3 &p, const double R[9], int leds, int cams, const Vec3 *los = nullptr,
	             const std::vector<ekf::Filter::Dot> *rays = nullptr, double rms_px = 0,
	             const std::vector<ekf::Filter::Led> *led_model = nullptr)
	{
		std::lock_guard<std::mutex> lk(filt_mutex_);
		if (!filt_imu_set_ && imu_pos_ok_) { filt_.imu_pos = {imu_pos_.x, imu_pos_.y, imu_pos_.z}; filt_imu_set_ = true; LoadOffsets(); }
		if (!filt_imu_set_) return; // need the IMU position in the LED model first
		ekf::M3 Rm;
		for (int i = 0; i < 9; i++) Rm.m[i] = R[i];
		// jitter smoothing: a camera fix counts less (its noise is assumed larger) the higher it is
		{
			const double sm = g_controller_smoothing.load();
			ekf::Params def;
			filt_.prm.pos_sigma = def.pos_sigma * sm;
			filt_.prm.rot_sigma = def.rot_sigma * sm;
			filt_.prm.dot_sigma = def.dot_sigma * sm;
			filt_.prm.cam_sigma = def.cam_sigma * sm;
		}
		if (led_model && filt_.led_model.empty()) filt_.led_model = *led_model;
		double e = -1;
		ekf::V3 l3;
		if (los) l3 = {los->x, los->y, los->z};
		Blended([&] {
			if (rays) e = filt_.FixFrame(t, rays->data(), (int)rays->size(), {p.x, p.y, p.z}, Rm, leds, cams, rms_px, los ? &l3 : nullptr);
			else e = filt_.Fix(t, {p.x, p.y, p.z}, Rm, leds, cams, los ? &l3 : nullptr);
		});
		if (e >= 0) {
			std::lock_guard<std::mutex> lk(pub_mutex_);
			fe_sum_ += e; fe_n_++; if (e > fe_max_) fe_max_ = e;
			fe_rej_ = filt_.rejected; fe_rel_ = filt_.relocks;
		}
	}
	// A frame with only 2-4 of this controller's LEDs: the dots one by one (caller: camera thread)
	int FiltDots(int64_t t, const std::vector<ekf::Filter::Dot> &d)
	{
		std::lock_guard<std::mutex> lk(filt_mutex_);
		if (!filt_imu_set_ || !filt_.Ok()) return 0;
		{
			ekf::Params def;
			filt_.prm.dot_sigma = def.dot_sigma * g_controller_smoothing.load();
			filt_.prm.cam_sigma = def.cam_sigma * g_controller_smoothing.load();
		}
		int used = 0;
		Blended([&] { used = filt_.FixDots(t, d.data(), (int)d.size()); });
		std::lock_guard<std::mutex> lk2(pub_mutex_);
		dot_frames_++;
		if (used) { dot_used_frames_++; dot_used_ += used; }
		return used;
	}
	int dot_frames_ = 0, dot_used_frames_ = 0, dot_used_ = 0;
	// Run a filter update and blend the step it causes in the output (same host time before and
	// after) in over kBlendTau. Caller holds filt_mutex_.
	template <class F> void Blended(F apply)
	{
		int64_t th = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
		                 std::chrono::steady_clock::now().time_since_epoch()).count();
		ekf::Filter::Snap sb = filt_.MakeSnap();
		apply();
		Publish();
		if (sb.ok) {
			ekf::Filter::Snap sa = filt_.MakeSnap();
			ekf::V3 o0, o1;
			ekf::M3 R0, R1;
			ekf::Filter::PoseFrom(sb, th, &o0, &R0, nullptr, nullptr);
			ekf::Filter::PoseFrom(sa, th, &o1, &R1, nullptr, nullptr);
			ekf::V3 jp = ekf::sub(o1, o0), jr = ekf::logso3(ekf::mm(R1, ekf::tr(R0)));
			std::lock_guard<std::mutex> lk(pub_mutex_);
			double d = std::exp(-(th - res_t_) * 1e-6 / kBlendTau);
			if (ekf::nrm(jp) < 0.05 && ekf::nrm(jr) < 0.2) {
				res_p_ = ekf::add(ekf::scl(res_p_, d), jp);
				res_r_ = ekf::add(ekf::scl(res_r_, d), jr);
			} else {
				res_p_ = {}; res_r_ = {}; // big jump (re-lock): take it as is
			}
			res_t_ = th;
		}
	}
	int fe_rej_ = 0, fe_rel_ = 0, rel_prev_ = 0;
	// Offsets the filter learned (gyro, accelerometer), kept between sessions per controller in
	// controllers\filter_offsets_<id>.txt; saved only after a healthy stretch of tracking.
	uint64_t dev_id_ = 0;
	std::string OffsetsPath() const
	{
		char fn[80];
		std::snprintf(fn, sizeof(fn), "\\controllers\\filter_offsets_%016llx.txt", (unsigned long long)dev_id_);
		return DriverRoot() + fn;
	}
	void LoadOffsets() // caller holds filt_mutex_
	{
		RiftSControllers *cs = hmd_->Controllers();
		if (!cs) return;
		dev_id_ = cs->Get(side_).device_id;
		if (!dev_id_) return;
		double v[6];
		FILE *f = std::fopen(OffsetsPath().c_str(), "r");
		if (!f) return;
		int n = std::fscanf(f, "%lf %lf %lf %lf %lf %lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
		std::fclose(f);
		ekf::V3 bg{v[0], v[1], v[2]}, ba{v[3], v[4], v[5]};
		if (n != 6 || ekf::nrm(bg) > 0.05 || ekf::nrm(ba) > 1.5) return;
		filt_.SetOffsets(bg, ba);
		cs->SetAccelOffset(side_, {ba.x, ba.y, ba.z});
		Log("[deoculus] %s controller: starting from learned offsets gyro %.4f %.4f %.4f, accel %.3f %.3f %.3f",
		    side_ == 0 ? "left" : "right", bg.x, bg.y, bg.z, ba.x, ba.y, ba.z);
	}
	void SaveOffsets(const ekf::V3 &bg, const ekf::V3 &ba)
	{
		if (!dev_id_) return;
		if (FILE *f = std::fopen(OffsetsPath().c_str(), "w")) {
			std::fprintf(f, "%.6f %.6f %.6f %.5f %.5f %.5f\n", bg.x, bg.y, bg.z, ba.x, ba.y, ba.z);
			std::fclose(f);
		}
		if (RiftSControllers *cs = hmd_->Controllers()) cs->SetAccelOffset(side_, {ba.x, ba.y, ba.z});
	}
	static constexpr double kBlendTau = 0.05; // s
	ekf::V3 res_p_, res_r_; // correction not yet shown (world)
	int64_t res_t_ = 0;
	double fe_sum_ = 0, fe_max_ = 0;
	int fe_n_ = 0;
	std::chrono::steady_clock::time_point fe_log_{};
	// filter pose for SteamVR; false if the filter has no recent camera fix
	bool FiltPose(int64_t now_us, DriverPose_t &p)
	{
		ekf::Filter::Snap sn;
		ekf::V3 rp, rr;
		{
			std::lock_guard<std::mutex> lk(pub_mutex_);
			sn = pub_;
			double d = std::exp(-(now_us - res_t_) * 1e-6 / kBlendTau);
			rp = ekf::scl(res_p_, d);
			rr = ekf::scl(res_r_, d);
		}
		if (!g_controller_filter || !sn.ok || now_us - sn.last_fix > 500000) return false;
		ekf::V3 o, v, w;
		ekf::M3 R;
		ekf::Filter::PoseFrom(sn, now_us, &o, &R, &v, &w);
		// camera corrections are blended in over ~50 ms instead of appearing as 30 Hz steps
		o = ekf::sub(o, rp);
		R = ekf::mm(ekf::expso3(ekf::scl(rr, -1)), R);
		p.vecPosition[0] = o.x; p.vecPosition[1] = o.y; p.vecPosition[2] = o.z;
		if (sn.still) {
			// SteamVR extrapolates from this velocity. A resting controller must report none.
			p.vecVelocity[0] = p.vecVelocity[1] = p.vecVelocity[2] = 0;
			p.vecAngularVelocity[0] = p.vecAngularVelocity[1] = p.vecAngularVelocity[2] = 0;
		} else {
			p.vecVelocity[0] = v.x; p.vecVelocity[1] = v.y; p.vecVelocity[2] = v.z;
			p.vecAngularVelocity[0] = w.x; p.vecAngularVelocity[1] = w.y; p.vecAngularVelocity[2] = w.z;
		}
		// rotation matrix -> quaternion
		const double *m = R.m;
		double tr = m[0] + m[4] + m[8], qw, qx, qy, qz;
		if (tr > 0) { double s4 = std::sqrt(tr + 1) * 2; qw = 0.25 * s4; qx = (m[7] - m[5]) / s4; qy = (m[2] - m[6]) / s4; qz = (m[3] - m[1]) / s4; }
		else if (m[0] > m[4] && m[0] > m[8]) { double s4 = std::sqrt(1 + m[0] - m[4] - m[8]) * 2; qw = (m[7] - m[5]) / s4; qx = 0.25 * s4; qy = (m[1] + m[3]) / s4; qz = (m[2] + m[6]) / s4; }
		else if (m[4] > m[8]) { double s4 = std::sqrt(1 + m[4] - m[0] - m[8]) * 2; qw = (m[2] - m[6]) / s4; qx = (m[1] + m[3]) / s4; qy = 0.25 * s4; qz = (m[5] + m[7]) / s4; }
		else { double s4 = std::sqrt(1 + m[8] - m[0] - m[4]) * 2; qw = (m[3] - m[1]) / s4; qx = (m[2] + m[6]) / s4; qy = (m[5] + m[7]) / s4; qz = 0.25 * s4; }
		p.qRotation.w = qw; p.qRotation.x = qx; p.qRotation.y = qy; p.qRotation.z = qz;
		auto now = std::chrono::steady_clock::now();
		if (now - fe_log_ > std::chrono::seconds(10)) {
			fe_log_ = now;
			std::lock_guard<std::mutex> lk(pub_mutex_);
			if (fe_n_) {
				auto &st = sn.s;
				Log("[deoculus] %s controller filter: camera vs prediction avg %.1f mm, max %.1f mm | learned gyro offset %.4f %.4f %.4f, accel offset %.3f %.3f %.3f | rejected %d, relocks %d | rest held %d (max %.1f mm)",
				    side_ == 0 ? "left" : "right", 1000 * fe_sum_ / fe_n_, 1000 * fe_max_, st.bg.x, st.bg.y, st.bg.z, st.ba.x, st.ba.y,
				    st.ba.z, fe_rej_, fe_rel_, rest_held_pub_, 1000 * rest_held_max_pub_);
				// a healthy stretch (plenty of fixes, small prediction errors, no re-lock): its learned
				// offsets are trustworthy - keep them for next session, and give the accelerometer
				// offset to the controller's own tilt estimate too
				const bool healthy = fe_n_ >= 60 && fe_sum_ / fe_n_ < 0.010 && fe_max_ < 0.10 && fe_rel_ == rel_prev_ &&
				                     ekf::nrm(st.ba) < 1.5 && ekf::nrm(st.bg) < 0.05 && !sn.still;
				rel_prev_ = fe_rel_;
				if (healthy) SaveOffsets(st.bg, st.ba);
				fe_sum_ = fe_max_ = 0; fe_n_ = 0;
				if (dot_frames_)
					Log("[deoculus] %s controller: %d frame(s) with 2-4 LEDs, %d used (%.1f dots each)", side_ == 0 ? "left" : "right",
					    dot_frames_, dot_used_frames_, dot_used_frames_ ? (double)dot_used_ / dot_used_frames_ : 0.0);
				dot_frames_ = dot_used_frames_ = dot_used_ = 0;
			}
		}
		return true;
	}

	bool PredictPoseAt(int64_t host_us, Vec3 *out, double Rout[9])
	{
		if (!g_controller_filter) return false;
		ekf::Filter::Snap sn = GetPub();
		if (!sn.ok || host_us - sn.last_fix > 300000) return false;
		ekf::V3 o;
		ekf::M3 R;
		ekf::Filter::PoseFrom(sn, host_us, &o, &R, nullptr, nullptr);
		*out = {o.x, o.y, o.z};
		for (int i = 0; i < 9; i++) Rout[i] = R.m[i];
		return true;
	}
	bool PredictAt(int64_t host_us, Vec3 *out)
	{
		if (g_controller_filter) {
			ekf::Filter::Snap sn = GetPub();
			if (sn.ok && host_us - sn.last_fix < 300000) {
				ekf::V3 o;
				ekf::M3 R;
				ekf::Filter::PoseFrom(sn, host_us, &o, &R, nullptr, nullptr);
				*out = {o.x, o.y, o.z};
				return true;
			}
		}
		Snap sn;
		{
			std::lock_guard<std::mutex> lk(snap_mutex_);
			sn = snap_;
		}
		if (!sn.ok) return false;
		host_us += time_off_us_;
		double age = (host_us - sn.anchor_us) * 1e-6;
		if (age < -0.05 || age > 0.3) return false;
		RiftSControllers *cs = hmd_->Controllers();
		Vec3 ip, iv;
		Quat q;
		if (!cs || !cs->InertialAt(side_, host_us, &ip, &iv) || !cs->OrientationAt(side_, host_us, &q)) return false;
		Quat Yq{std::cos(sn.yaw / 2), 0, std::sin(sn.yaw / 2), 0};
		Vec3 d = Rot(Yq, {ip.x - sn.ip.x, ip.y - sn.ip.y, ip.z - sn.ip.z});
		if (sn.imu_ok) {
			Vec3 la = Rot(Mul(Yq, sn.q), sn.imu_pos), lb = Rot(Mul(Yq, q), sn.imu_pos);
			d = {d.x - (lb.x - la.x), d.y - (lb.y - la.y), d.z - (lb.z - la.z)};
		}
		*out = {sn.anchor.x + d.x - sn.drift.x * age, sn.anchor.y + d.y - sn.drift.y * age, sn.anchor.z + d.z - sn.drift.z * age};
		return true;
	}

	void Update()
	{
		if (id_ == k_unTrackedDeviceIndexInvalid) return;
		if (hmd_->RealHands()) {
			// let go of the buttons first, disconnect a few frames later (see RiftSHand::Update)
			if (away_ == 0) LetGo();
			if (away_ < 12 && ++away_ == 12) StepBack();
			return;
		}
		away_ = 0;
		{
			hands::Smooth h;
			bool seen;
			if (hmd_->HandFor(side_, &h, &seen)) {
				UpdateFromHand(h, seen);
				return;
			}
		}
		ControllerState st = hmd_->Controllers()->Get(side_);
		DriverPose_t head = hmd_->HeadPose();
		Quat hq{head.qRotation.w, head.qRotation.x, head.qRotation.y, head.qRotation.z};
		Vec3 hf = Rot(hq, {0, 0, -1});
		double head_yaw = std::atan2(-hf.x, -hf.z);

		// controller yaw is arbitrary: line it up with the head when first seen, or when the
		// thumbstick is held down for 1.5 s (point the controller straight ahead)
		auto now = std::chrono::steady_clock::now();
		bool stick = (st.buttons & 0x04) != 0;
		if (stick) {
			if (!stick_down_) stick_since_ = now;
		}
		bool realign = !yaw_set_ || (stick && stick_down_ && now - stick_since_ > std::chrono::milliseconds(1500) && !realigned_);
		stick_down_ = stick;
		if (!stick) realigned_ = false;
		if (st.calibrated && st.imu_samples > 200 && realign) {
			Vec3 f = Rot(st.orientation, {0, 0, -1});
			yaw_off_ = head_yaw - std::atan2(-f.x, -f.z);
			yaw_set_ = true;
			realigned_ = stick;
			Log("[deoculus] %s controller yaw aligned to head", side_ == 0 ? "left" : "right");
		}
		// camera (LED) tracking: heading from the LEDs, position from the LEDs
		RiftSHmd::OptPose opt = hmd_->GetOptical(side_);
		if (opt.valid && st.calibrated && opt.frame_us != last_opt_frame_) {
			last_opt_frame_ = opt.frame_us;
			// heading difference between the LED solution and the controller IMU, both at the
			// moment the frame was taken (comparing with the orientation *now* would read a fast
			// twist as a heading error and snap the heading)
			Quat q_at = st.orientation;
			if (RiftSControllers *cs0 = hmd_->Controllers()) cs0->OrientationAt(side_, opt.frame_host_us, &q_at);
			Mat3d Ri = RiftSHmd::QuatToMat(q_at);
			// D = R_led * R_imu^T is (nearly) a pure heading rotation; read its heading
			Mat3d RiT;
			for (int i = 0; i < 3; i++)
				for (int j = 0; j < 3; j++) RiT.m[i * 3 + j] = Ri.m[j * 3 + i];
			Vec3 f = RiftSHmd::MatVec(RiftSHmd::MatMul3(opt.R, RiT), {0, 0, -1});
			double target = std::atan2(-f.x, -f.z);
			double e = std::remainder(target - yaw_off_, 2 * 3.14159265358979);
			// heading only from strong fits (weak ones can be rotated wrong)
			double wr = std::sqrt(st.angular_vel.x * st.angular_vel.x + st.angular_vel.y * st.angular_vel.y +
			                      st.angular_vel.z * st.angular_vel.z);
			if (!opt_seen_) yaw_off_ += e;
			else if (opt.leds >= 7 && wr < 3.0 && !st.still) { // (resting: nothing to correct, don't let fit flips wobble it)
				// small differences ease in; a big one must persist (3 fixes in a row) before it snaps
				if (std::fabs(e) > 0.35) { if (++yaw_big_ >= 3) { yaw_off_ += e; yaw_big_ = 0; } }
				else { yaw_off_ += 0.1 * e; yaw_big_ = 0; }
			}
			yaw_set_ = true;
			if (!opt_seen_) Log("[deoculus] %s controller: camera tracking locked on", side_ == 0 ? "left" : "right");
			opt_seen_ = true;
		}
		Quat Y{std::cos(yaw_off_ / 2), 0, std::sin(yaw_off_ / 2), 0};
		Quat q = Mul(Y, st.orientation);

		DriverPose_t p = {};
		p.deviceIsConnected = st.online;
		p.poseIsValid = st.online && st.calibrated && yaw_set_;
		p.result = p.poseIsValid ? TrackingResult_Running_OK : TrackingResult_Uninitialized;
		p.qWorldFromDriverRotation.w = 1;
		p.qDriverFromHeadRotation.w = 1;
		p.qRotation.w = q.w; p.qRotation.x = q.x; p.qRotation.y = q.y; p.qRotation.z = q.z;
		// arm model: elbow hangs below/in front of the head, forearm follows the controller
		const double side_x = side_ == 0 ? -0.18 : 0.18;
		Quat hy{std::cos(head_yaw / 2), 0, std::sin(head_yaw / 2), 0};
		Vec3 elbow = Rot(hy, {side_x, -0.45, -0.10});
		Vec3 fore = Rot(q, {0, 0, -0.30});
		p.vecPosition[0] = head.vecPosition[0] + elbow.x + fore.x;
		p.vecPosition[1] = head.vecPosition[1] + elbow.y + fore.y;
		p.vecPosition[2] = head.vecPosition[2] + elbow.z + fore.z;
		{
			// Position: each camera (LED) fix anchors it; between fixes it moves by what the
			// controller's accelerometer says it moved since that fix. Fixes are blended in, not
			// snapped to, so camera noise doesn't show as jitter.
			auto now = std::chrono::steady_clock::now();
			auto host_us = [](std::chrono::steady_clock::time_point t) {
				return (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(t.time_since_epoch()).count();
			};
			auto yawv = [&](const Vec3 &v) { return Rot(Y, v); };
			Vec3 arm{p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]};
			RiftSControllers *cs = hmd_->Controllers();
			Vec3 ip_now, iv_now;
			bool have_i = cs && cs->InertialAt(side_, host_us(now), &ip_now, &iv_now);
			if (!imu_pos_ok_ && cs) {
				// where the controller's IMU sits in its LED model (calibration "ImuPosition")
				std::string j = cs->CalibrationJson(side_);
				size_t k = j.find("\"ImuPosition\"");
				if (k != std::string::npos && (k = j.find('[', k)) != std::string::npos &&
				    std::sscanf(j.c_str() + k, "[%lf ,%lf ,%lf", &imu_pos_.x, &imu_pos_.y, &imu_pos_.z) == 3)
					imu_pos_ok_ = true;
			}
			// world offset from the LED-model origin to the IMU, for a controller orientation
			auto lever = [&](const Quat &qc) { return imu_pos_ok_ ? Rot(Mul(Y, qc), imu_pos_) : Vec3{0, 0, 0}; };
			// inertial displacement of the LED-model origin between a past time and now
			auto origin_delta = [&](const Vec3 &ip_a, const Quat &q_a, const Vec3 &ip_b, const Quat &q_b) {
				Vec3 d = yawv({ip_b.x - ip_a.x, ip_b.y - ip_a.y, ip_b.z - ip_a.z});
				Vec3 la = lever(q_a), lb = lever(q_b);
				return Vec3{d.x - (lb.x - la.x), d.y - (lb.y - la.y), d.z - (lb.z - la.z)};
			};
			if (opt.valid && opt.frame_us != last_fix_frame_ && have_i) {
				last_fix_frame_ = opt.frame_us;
				// camera exposure time on the controller IMU's clock: the two arrive over different
				// links (USB vs radio), the remaining offset is measured below and applied here
				int64_t fix_us = opt.frame_host_us + time_off_us_;
				Vec3 ip_f, iv_f;
				if (!cs->InertialAt(side_, fix_us, &ip_f, &iv_f)) { ip_f = ip_now; iv_f = iv_now; }
				Quat q_f = st.orientation;
				cs->OrientationAt(side_, fix_us, &q_f);
				double age = std::chrono::duration<double>(now - anchor_t_).count();
				Vec3 meas = opt.p;
				double fdt = (fix_us - anchor_us_) * 1e-6;
				if (anchor_ok_ && age < 0.5 && fdt > 0.005) {
					Vec3 d = origin_delta(anchor_ip_, anchor_q_, ip_f, q_f);
					Vec3 pred{anchor_.x + d.x - drift_.x * fdt, anchor_.y + d.y - drift_.y * fdt, anchor_.z + d.z - drift_.z * fdt};
					Vec3 e{meas.x - pred.x, meas.y - pred.y, meas.z - pred.z};
					MeasureTimeOffset(cs, meas, fdt, iv_f);
					LogFix(fix_us, meas, pred, ip_f, iv_f, q_f, st, opt.leds, fdt);
					double en = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
					// one far-off fix on its own is a bad camera solve: ignore it unless the next fix
					// agrees with it (then the controller really is there)
					if (en > 0.08) {
						// the earlier far-off fix, carried forward by how far the controller moved since
						bool confirmed = false;
						if (pend_ok_) {
							Vec3 dm = origin_delta(pend_ip_, pend_q_, ip_f, q_f);
							Vec3 ex{pend_.x + dm.x, pend_.y + dm.y, pend_.z + dm.z};
							confirmed = std::sqrt((meas.x - ex.x) * (meas.x - ex.x) + (meas.y - ex.y) * (meas.y - ex.y) +
							                      (meas.z - ex.z) * (meas.z - ex.z)) < 0.05;
						}
						if (opt.leds >= 8) confirmed = true; // a strong fit is trusted on its own
						pend_ = meas;
						pend_ip_ = ip_f;
						pend_q_ = q_f;
						pend_ok_ = true;
						if (!confirmed) {
							outliers_++;
							anchor_ = pred; // keep following the inertial prediction
							anchor_q_ = q_f;
							anchor_ip_ = ip_f;
							anchor_us_ = fix_us;
							anchor_t_ = now;
							goto fix_done;
						}
						drift_ = {0, 0, 0}; // re-locked somewhere else: start drift learning over
					}
					pend_ok_ = false;
					// velocity correction: the accelerometer's velocity is off by drift_ (it never gets
					// an absolute reference). Each camera fix shows how far the prediction missed over
					// the last frame; fix the velocity by a good share of that right away, so a wrong
					// velocity (e.g. after a hard shake) dies out in a frame or two instead of making the
					// controller ring back and forth against the camera.
					if (st.still) {
						drift_ = {drift_.x * 0.5, drift_.y * 0.5, drift_.z * 0.5}; // resting: nothing to drift
					} else if (en < 0.08 && fdt < 0.2) {
						// alpha-beta filter, critically damped for the position gain used below (no
						// overshoot, so no ringing of its own)
						const double kp = CorrGain(en, opt.leds);
						const double kv = kp * kp / (2 - kp);
						drift_ = {drift_.x - kv * e.x / fdt, drift_.y - kv * e.y / fdt, drift_.z - kv * e.z / fdt};
						// the accelerometer velocity's own error leaks away (1.5/s); let the correction
						// fade the same way so it doesn't outlive the error and overshoot
						const double fade = std::max(0.0, 1 - 1.5 * fdt);
						drift_ = {drift_.x * fade, drift_.y * fade, drift_.z * fade};
						double dl = std::sqrt(drift_.x * drift_.x + drift_.y * drift_.y + drift_.z * drift_.z);
						if (dl > 1.5) drift_ = {drift_.x * 1.5 / dl, drift_.y * 1.5 / dl, drift_.z * 1.5 / dl};
					}
					err_sum_ += en; err_n_++; if (en > err_max_) err_max_ = en;
					// resting: average the camera noise out hard; moving: follow the camera more
					double k = en > 0.08 ? 1.0 : st.still ? 0.08 : CorrGain(en, opt.leds);
					anchor_ = {pred.x + k * e.x, pred.y + k * e.y, pred.z + k * e.z};
				} else {
					anchor_ = meas;
				}
				anchor_ip_ = ip_f;
				anchor_q_ = q_f;
				anchor_us_ = fix_us;
				anchor_t_ = now;
				anchor_ok_ = true;
			fix_done:;
			}
			double age = std::chrono::duration<double>(now - anchor_t_).count();
			if (anchor_ok_ && have_i && age < 0.4) {
				Vec3 d = origin_delta(anchor_ip_, anchor_q_, ip_now, st.orientation);
				double since = std::max(0.0, (host_us(now) - anchor_us_) * 1e-6);
				Vec3 pos{anchor_.x + d.x - drift_.x * since, anchor_.y + d.y - drift_.y * since, anchor_.z + d.z - drift_.z * since};
				arm_off_ = {pos.x - arm.x, pos.y - arm.y, pos.z - arm.z};
				p.vecPosition[0] = pos.x;
				p.vecPosition[1] = pos.y;
				p.vecPosition[2] = pos.z;
				Vec3 v = yawv(iv_now);
				double kv = (age < 0.1 && !st.still) ? 1.0 : 0.0; // no extrapolation of a stale fix or at rest
				p.vecVelocity[0] = (v.x - drift_.x) * kv;
				p.vecVelocity[1] = (v.y - drift_.y) * kv;
				p.vecVelocity[2] = (v.z - drift_.z) * kv;
				if (now - last_fix_log_ > std::chrono::seconds(10) && err_n_) {
					last_fix_log_ = now;
					Log("[deoculus] %s controller fixes: camera vs prediction avg %.1f mm, max %.1f mm, drift %.0f mm/s, ignored outliers %d",
					    side_ == 0 ? "left" : "right", 1000 * err_sum_ / err_n_, 1000 * err_max_,
					    1000 * std::sqrt(drift_.x * drift_.x + drift_.y * drift_.y + drift_.z * drift_.z), outliers_);
					outliers_ = 0;
					err_sum_ = 0; err_n_ = 0; err_max_ = 0;
				}
				last_opt_ok_ = now;
			} else if (opt_seen_) {
				if (st.still) {
					// out of view but resting (on a desk): it hasn't moved, so it stays exactly
					// where it was last seen, however long, wherever the head goes
					p.vecPosition[0] = held_.x;
					p.vecPosition[1] = held_.y;
					p.vecPosition[2] = held_.z;
					arm_off_ = {held_.x - arm.x, held_.y - arm.y, held_.z - arm.z};
					last_opt_ok_ = now; // the fade to the arm model starts once it moves
				} else {
					// out of view and moving: follow the arm model, keeping the last offset and
					// fading it out
					double lost = std::chrono::duration<double>(now - last_opt_ok_).count();
					double k = lost < 0.3 ? 1.0 : std::exp(-(lost - 0.3) / 1.5);
					p.vecPosition[0] = arm.x + arm_off_.x * k;
					p.vecPosition[1] = arm.y + arm_off_.y * k;
					p.vecPosition[2] = arm.z + arm_off_.z * k;
				}
			}
			bool filt_used = FiltPose(host_us(now), p);
			if (filt_used) {
				// keep the fallbacks continuous with the filter (resting hold / arm model fade)
				arm_off_ = {p.vecPosition[0] - arm.x, p.vecPosition[1] - arm.y, p.vecPosition[2] - arm.z};
				last_opt_ok_ = now;
			}
			held_ = {p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]};
			filt_used_ = filt_used;
		}
		if (!filt_used_) {
			p.vecAngularVelocity[0] = st.angular_vel.x;
			p.vecAngularVelocity[1] = st.angular_vel.y;
			p.vecAngularVelocity[2] = st.angular_vel.z;
		}
		p.willDriftInYaw = true;
		// Tracking stays in the LED-model frame. SteamVR draws the Rift S mesh in the
		// render-model frame, so only the pose sent out is converted.
		ApplyRenderModel(p);
		last_pose_ = p;
		{
			// snapshot of the position estimate for PredictAt (camera thread)
			std::lock_guard<std::mutex> lk(snap_mutex_);
			snap_ = {anchor_ok_, anchor_, anchor_ip_, anchor_q_, anchor_us_, drift_, yaw_off_, imu_pos_, imu_pos_ok_};
		}
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));

		// inputs
		auto in = VRDriverInput();
		const uint8_t f = st.fingers;
		bool ax_t = (f & 0x01) || ((f & 0x10) && !(f & (0x02 | 0x04)));
		bool by_t = (f & 0x02) || ((f & 0x20) && !(f & (0x01 | 0x04)));
		bool js_t = (f & 0x04) || ((f & 0x40) && !(f & (0x01 | 0x02)));
		in->UpdateBooleanComponent(h_[kA], (st.buttons & 0x01) != 0, 0);
		in->UpdateBooleanComponent(h_[kB], (st.buttons & 0x02) != 0, 0);
		bool menu = (st.buttons & 0x08) != 0;
		in->UpdateBooleanComponent(h_[kMenu], menu, 0);
		if (side_ == RiftSControllers::kLeft) {
			// One click of the right Oculus button opens or closes the SteamVR dashboard.
			ControllerState rst = hmd_->Controllers()->Get(RiftSControllers::kRight);
			in->UpdateBooleanComponent(h_[kSystem], (rst.buttons & 0x08) != 0, 0);
		}
		in->UpdateBooleanComponent(h_[kAT], ax_t, 0);
		in->UpdateBooleanComponent(h_[kBT], by_t, 0);
		in->UpdateScalarComponent(h_[kTrig], Clamp01(st.trigger), 0);
		in->UpdateBooleanComponent(h_[kTrigC], st.trigger > 0.9f, 0);
		in->UpdateBooleanComponent(h_[kTrigT], (f & (0x08 | 0x80)) != 0 || st.trigger > 0.05f, 0);
		in->UpdateScalarComponent(h_[kGrip], Clamp01(st.grip), 0);
		in->UpdateBooleanComponent(h_[kGripC], st.grip > 0.7f, 0);
		double jx = st.stick_x, jy = st.stick_y;
		if (st.online && st.device_id) FixStick(st, (f & (0x04 | 0x40)) != 0 || stick, &jx, &jy);
		in->UpdateScalarComponent(h_[kJX], (float)jx, 0);
		in->UpdateScalarComponent(h_[kJY], (float)jy, 0);
		in->UpdateBooleanComponent(h_[kJC], stick, 0);
		in->UpdateBooleanComponent(h_[kJT], js_t || stick, 0);
	}

private:
	// Bare hands have devices of their own now: this controller is not there, and nothing on it is pressed.
	int away_ = 0; // frames since bare hands took over
	void StepBack()
	{
		DriverPose_t p = {};
		p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = p.qRotation.w = 1;
		p.result = TrackingResult_Running_OutOfRange;
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));
	}
	void LetGo()
	{
		auto in = VRDriverInput();
		for (int i : {(int)kA, (int)kAT, (int)kB, (int)kBT, (int)kMenu, (int)kTrigC, (int)kTrigT, (int)kGripC, (int)kJC, (int)kJT})
			in->UpdateBooleanComponent(h_[i], false, 0);
		if (side_ == RiftSControllers::kLeft) in->UpdateBooleanComponent(h_[kSystem], false, 0);
		for (int i : {(int)kTrig, (int)kGrip, (int)kJX, (int)kJY}) in->UpdateScalarComponent(h_[i], 0, 0);
		hand_trig_ = hand_grip_ = false;
	}
	// A bare hand in place of this controller (hand_link.h): pinch = trigger, fist = grip.
	void UpdateFromHand(const hands::Smooth &h, bool seen)
	{
		const int64_t now = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
		DriverPose_t p = last_pose_;
		p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1;
		p.deviceIsConnected = true;
		p.poseIsValid = seen;
		p.result = seen ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
		p.poseTimeOffset = 0;
		const hands::V at = h.At(now);
		p.vecPosition[0] = at.x; p.vecPosition[1] = at.y; p.vecPosition[2] = at.z;
		p.qRotation.w = h.q.w; p.qRotation.x = h.q.x; p.qRotation.y = h.q.y; p.qRotation.z = h.q.z;
		p.vecVelocity[0] = seen ? h.v.x : 0; p.vecVelocity[1] = seen ? h.v.y : 0; p.vecVelocity[2] = seen ? h.v.z : 0;
		for (int i = 0; i < 3; i++) p.vecAngularVelocity[i] = p.vecAcceleration[i] = p.vecAngularAcceleration[i] = 0;
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));

		auto in = VRDriverInput();
		const bool sure = seen && h.Settled();
		const float grip = sure ? Clamp01(h.grip) : 0, trig = sure ? Clamp01(h.trigger) : 0;
		// pressed and let go at different points, or a wavering finger would click over and over
		hand_trig_ = trig > (hand_trig_ ? 0.55f : 0.85f);
		hand_grip_ = grip > (hand_grip_ ? 0.35f : 0.6f);
		for (int i : {(int)kA, (int)kAT, (int)kB, (int)kBT, (int)kMenu, (int)kJC}) in->UpdateBooleanComponent(h_[i], false, 0);
		if (side_ == RiftSControllers::kLeft) in->UpdateBooleanComponent(h_[kSystem], false, 0);
		in->UpdateScalarComponent(h_[kTrig], hand_trig_ ? 1.0f : trig, 0);
		in->UpdateBooleanComponent(h_[kTrigC], hand_trig_, 0);
		in->UpdateBooleanComponent(h_[kTrigT], seen && (h.index_bent || trig > 0.2f), 0);
		in->UpdateScalarComponent(h_[kGrip], hand_grip_ ? 1.0f : grip, 0);
		in->UpdateBooleanComponent(h_[kGripC], hand_grip_, 0);
		in->UpdateScalarComponent(h_[kJX], 0, 0);
		in->UpdateScalarComponent(h_[kJY], 0, 0);
		in->UpdateBooleanComponent(h_[kJT], seen && h.thumb_down, 0);
	}
	bool hand_trig_ = false, hand_grip_ = false;

	// Thumbstick drift (stick_center.h), learned per controller and kept in controllers\stick_<id>.txt
	StickCenter stick_fix_;
	uint64_t stick_id_ = 0;
	std::chrono::steady_clock::time_point stick_saved_{};
	void FixStick(const ControllerState &st, bool thumb, double *x, double *y)
	{
		char fn[80];
		std::snprintf(fn, sizeof(fn), "\\controllers\\stick_%016llx.txt", (unsigned long long)st.device_id);
		if (stick_id_ != st.device_id) {
			stick_id_ = st.device_id;
			stick_fix_ = StickCenter();
			if (FILE *f = std::fopen((DriverRoot() + fn).c_str(), "r")) {
				double cx, cy, sp;
				int n;
				if (std::fscanf(f, "%lf %lf %lf %d", &cx, &cy, &sp, &n) == 4 && stick_fix_.Set(cx, cy, sp, n))
					Log("[deoculus] %s thumbstick: rests at %.3f %.3f, dead zone %.3f", side_ == 0 ? "left" : "right", cx, cy,
					    stick_fix_.Zone(g_stick_deadzone.load()));
				std::fclose(f);
			}
		}
		const auto now = std::chrono::steady_clock::now();
		const double t = std::chrono::duration<double>(now.time_since_epoch()).count();
		if (!stick_fix_.Update(t, st.stick_x, st.stick_y, thumb, g_stick_deadzone.load(), x, y)) return;
		if (stick_fix_.rests > 5 && now - stick_saved_ < std::chrono::seconds(20)) return;
		stick_saved_ = now;
		if (FILE *f = std::fopen((DriverRoot() + fn).c_str(), "w")) {
			std::fprintf(f, "%.5f %.5f %.5f %d\n", stick_fix_.cx, stick_fix_.cy, stick_fix_.spread, std::min(stick_fix_.rests, 1000));
			std::fclose(f);
		}
	}
	static float Clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
	static Quat Mul(const Quat &a, const Quat &b)
	{
		return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
	}
	static Vec3 Rot(const Quat &q, const Vec3 &v)
	{
		Quat r = Mul(Mul(q, Quat{0, v.x, v.y, v.z}), Quat{q.w, -q.x, -q.y, -q.z});
		return {r.x, r.y, r.z};
	}
	// LED-model frame -> SteamVR render-model frame. R maps an LED vector into the
	// render frame. origin is the render-model origin in the LED frame, metres.
	// Fit from the factory LED ring and the SteamVR mesh, then the owner's rotation
	// check: left -4, +1.5, +6.5 deg and right -4, -0.5, -12.5 deg, X then Y then Z.
	void ApplyRenderModel(DriverPose_t &p) const
	{
		static const double kR[2][9] = {
			{0.995921, -0.068441, -0.058791, 0.088512, 0.867476, 0.489542, 0.017495, -0.492749, 0.869996},
			{0.999896, -0.014071, -0.003143, 0.013830, 0.874477, 0.484868, -0.004074, -0.484862, 0.874581},
		};
		static const Vec3 kOrigin[2] = {{-0.00003, 0.03716, -0.03506}, {0.00001, 0.03701, -0.03487}};
		const int s = side_ == RiftSControllers::kLeft ? 0 : 1;
		const double *m = kR[s];
		// q_world_render = q_world_led * q(R^T)
		const double rt[9] = {m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]};
		const double tr = rt[0] + rt[4] + rt[8];
		Quat qc{};
		if (tr > 0) {
			double s4 = std::sqrt(tr + 1) * 2;
			qc = {0.25 * s4, (rt[7] - rt[5]) / s4, (rt[2] - rt[6]) / s4, (rt[3] - rt[1]) / s4};
		} else if (rt[0] > rt[4] && rt[0] > rt[8]) {
			double s4 = std::sqrt(1 + rt[0] - rt[4] - rt[8]) * 2;
			qc = {(rt[7] - rt[5]) / s4, 0.25 * s4, (rt[1] + rt[3]) / s4, (rt[2] + rt[6]) / s4};
		} else if (rt[4] > rt[8]) {
			double s4 = std::sqrt(1 + rt[4] - rt[0] - rt[8]) * 2;
			qc = {(rt[2] - rt[6]) / s4, (rt[1] + rt[3]) / s4, 0.25 * s4, (rt[5] + rt[7]) / s4};
		} else {
			double s4 = std::sqrt(1 + rt[8] - rt[0] - rt[4]) * 2;
			qc = {(rt[3] - rt[1]) / s4, (rt[2] + rt[6]) / s4, (rt[5] + rt[7]) / s4, 0.25 * s4};
		}
		Quat q{p.qRotation.w, p.qRotation.x, p.qRotation.y, p.qRotation.z};
		Vec3 w_led{p.vecAngularVelocity[0], p.vecAngularVelocity[1], p.vecAngularVelocity[2]};
		Vec3 off = Rot(q, kOrigin[s]);
		Vec3 ww = Rot(q, w_led);
		p.vecPosition[0] += off.x;
		p.vecPosition[1] += off.y;
		p.vecPosition[2] += off.z;
		p.vecVelocity[0] += ww.y * off.z - ww.z * off.y;
		p.vecVelocity[1] += ww.z * off.x - ww.x * off.z;
		p.vecVelocity[2] += ww.x * off.y - ww.y * off.x;
		Quat qo = Mul(q, qc);
		p.qRotation.w = qo.w; p.qRotation.x = qo.x; p.qRotation.y = qo.y; p.qRotation.z = qo.z;
		p.vecAngularVelocity[0] = m[0] * w_led.x + m[1] * w_led.y + m[2] * w_led.z;
		p.vecAngularVelocity[1] = m[3] * w_led.x + m[4] * w_led.y + m[5] * w_led.z;
		p.vecAngularVelocity[2] = m[6] * w_led.x + m[7] * w_led.y + m[8] * w_led.z;
		// Tuner offset, applied in the render-model frame after the fixed conversion.
		const double dx = g_ctrl_rot_deg[s][0].load() * 3.14159265358979 / 180.0;
		const double dy = g_ctrl_rot_deg[s][1].load() * 3.14159265358979 / 180.0;
		const double dz = g_ctrl_rot_deg[s][2].load() * 3.14159265358979 / 180.0;
		if (dx != 0 || dy != 0 || dz != 0) {
			const double cx = std::cos(dx / 2), sx = std::sin(dx / 2);
			const double cy = std::cos(dy / 2), sy = std::sin(dy / 2);
			const double cz = std::cos(dz / 2), sz = std::sin(dz / 2);
			// local X, then Y, then Z
			Quat qx{cx, sx, 0, 0}, qy{cy, 0, sy, 0}, qz{cz, 0, 0, sz};
			Quat extra = Mul(Mul(qx, qy), qz);
			Quat q1{p.qRotation.w, p.qRotation.x, p.qRotation.y, p.qRotation.z};
			Quat q2 = Mul(q1, extra);
			p.qRotation.w = q2.w; p.qRotation.x = q2.x; p.qRotation.y = q2.y; p.qRotation.z = q2.z;
			Vec3 wr{p.vecAngularVelocity[0], p.vecAngularVelocity[1], p.vecAngularVelocity[2]};
			Quat inv{extra.w, -extra.x, -extra.y, -extra.z};
			Vec3 wb = Rot(inv, wr);
			p.vecAngularVelocity[0] = wb.x;
			p.vecAngularVelocity[1] = wb.y;
			p.vecAngularVelocity[2] = wb.z;
		}
	}
	enum { kA, kAT, kB, kBT, kMenu, kSystem, kTrig, kTrigC, kTrigT, kGrip, kGripC, kJX, kJY, kJC, kJT, kHaptic, kCount };
	int side_;
	RiftSHmd *hmd_;
	uint32_t id_ = k_unTrackedDeviceIndexInvalid;
	VRInputComponentHandle_t h_[kCount] = {};
	DriverPose_t last_pose_ = {};
	bool yaw_set_ = false, stick_down_ = false, realigned_ = false;
	double yaw_off_ = 0;
	std::chrono::steady_clock::time_point stick_since_{};
	int64_t last_opt_frame_ = 0;
	int yaw_big_ = 0;
	bool filt_used_ = false;
	struct Snap {
		bool ok = false;
		Vec3 anchor, ip;
		Quat q;
		int64_t anchor_us = 0;
		Vec3 drift;
		double yaw = 0;
		Vec3 imu_pos;
		bool imu_ok = false;
	};
	std::mutex snap_mutex_;
	Snap snap_;
	bool opt_seen_ = false;
	Vec3 arm_off_, anchor_, anchor_ip_, drift_;
	int64_t anchor_us_ = 0;
	Vec3 pend_, held_, pend_ip_, imu_pos_;
	Quat pend_q_, anchor_q_;
	bool imu_pos_ok_ = false;
	bool pend_ok_ = false;
	int outliers_ = 0;
	double err_sum_ = 0, err_max_ = 0;
	int err_n_ = 0;
	std::chrono::steady_clock::time_point last_fix_log_{};
	bool anchor_ok_ = false;
	int64_t last_fix_frame_ = 0;
	std::chrono::steady_clock::time_point anchor_t_{};
	std::chrono::steady_clock::time_point last_opt_ok_{};
};

bool TouchPredictAt(void *touch, int64_t host_us, Vec3 *out) { return static_cast<RiftSTouch *>(touch)->PredictAt(host_us, out); }
bool TouchPredictPoseAt(void *touch, int64_t host_us, Vec3 *p, double R[9]) { return static_cast<RiftSTouch *>(touch)->PredictPoseAt(host_us, p, R); }
int TouchDots(void *touch, int64_t host_us, const std::vector<ekf::Filter::Dot> &dots) { return static_cast<RiftSTouch *>(touch)->FiltDots(host_us, dots); }
int64_t TouchTimeOffsetUs(void *touch) { return static_cast<RiftSTouch *>(touch)->TimeOffsetUs(); }
void TouchImu(void *touch, int64_t t, const double a[3], const double g[3]) { static_cast<RiftSTouch *>(touch)->FiltImu(t, a, g); }
void TouchFix(void *touch, int64_t t, const Vec3 &p, const double R[9], int leds, int cams, const Vec3 *los,
              const std::vector<ekf::Filter::Dot> *rays, double rms_px, const std::vector<ekf::Filter::Led> *led_model)
{
	static_cast<RiftSTouch *>(touch)->FiltFix(t, p, R, leds, cams, los, rays, rms_px, led_model);
}

// ---------------------------------------------------------------------------------------
// A bare hand as a SteamVR device of its own, with every finger: the same kind of device as Steam Link's
// tracked hands (their input profile comes with SteamVR), so games that know real hands get them. Only
// connected while bare hands are in use; the Touch controllers are away then (RiftSTouch::StepBack).
class RiftSHand : public ITrackedDeviceServerDriver
{
public:
	RiftSHand(int side, RiftSHmd *hmd) : side_(side), hmd_(hmd) {}

	EVRInitError Activate(uint32_t id) override
	{
		id_ = id;
		const bool left = side_ == 0;
		auto c = VRProperties()->TrackedDeviceToPropertyContainer(id);
		const auto str = [&](ETrackedDeviceProperty p, const std::string &v) { VRProperties()->SetStringProperty(c, p, v.c_str()); };
		str(Prop_TrackingSystemName_String, "deoculus");
		str(Prop_ManufacturerName_String, "de-oculus");
		str(Prop_ModelNumber_String, left ? "Rift S Hand (Left)" : "Rift S Hand (Right)");
		str(Prop_ControllerType_String, "svl_hand_interaction_augmented");
		str(Prop_InputProfilePath_String, "{vrlink}/input/svl_hand_interaction_augmented_input_profile.json");
		str(Prop_RegisteredDeviceType_String, left ? "deoculus/hand_left" : "deoculus/hand_right");
		str(Prop_RenderModelName_String, "{vrlink}/rendermodels/shuttlecock");
		const std::string icon = left ? "{vrlink}/icons/left_handtracking" : "{vrlink}/icons/right_handtracking";
		str(Prop_NamedIconPathDeviceOff_String, icon + "_off.png");
		str(Prop_NamedIconPathDeviceSearching_String, icon + "_searching.gif");
		str(Prop_NamedIconPathDeviceSearchingAlert_String, icon + "_searching_alert.gif");
		str(Prop_NamedIconPathDeviceReady_String, icon + "_ready.png");
		str(Prop_NamedIconPathDeviceReadyAlert_String, icon + "_ready_alert.png");
		str(Prop_NamedIconPathDeviceNotReady_String, icon + "_error.png");
		str(Prop_NamedIconPathDeviceStandby_String, icon + "_standby.png");
		VRProperties()->SetInt32Property(c, Prop_ControllerRoleHint_Int32, left ? TrackedControllerRole_LeftHand : TrackedControllerRole_RightHand);
		VRProperties()->SetInt32Property(c, Prop_ControllerHandSelectionPriority_Int32, -1); // a controller in use goes first
		VRProperties()->SetUint64Property(c, Prop_CurrentUniverseId_Uint64, 0xDE0C);
		VRProperties()->SetBoolProperty(c, Prop_DeviceProvidesBatteryStatus_Bool, false);

		auto in = VRDriverInput();
		int bad = 0;
		const auto check = [&](EVRInputError e) { bad = e != VRInputError_None ? (int)e : bad; };
		check(in->CreateSkeletonComponent(c, left ? "/input/skeleton/left" : "/input/skeleton/right", left ? "/skeleton/hand/left" : "/skeleton/hand/right",
		                                  "/pose/raw", VRSkeletalTracking_Full, nullptr, 0, &skeleton_));
		static const char *const kPinch[4] = {"/input/index_pinch/value", "/input/middle_pinch/value", "/input/ring_pinch/value", "/input/pinky_pinch/value"};
		for (int i = 0; i < 4; i++) check(in->CreateScalarComponent(c, kPinch[i], &pinch_[i], VRScalarType_Absolute, VRScalarUnits_NormalizedOneSided));
		check(in->CreateScalarComponent(c, "/input/grip/value", &grip_, VRScalarType_Absolute, VRScalarUnits_NormalizedOneSided));
		check(in->CreateBooleanComponent(c, "/input/index_point/touch", &point_));
		if (left) check(in->CreateBooleanComponent(c, "/input/system/click", &system_)); // the profile has it on the left only
		check(in->CreatePoseComponent(c, "/pose/tip", &tip_pose_));
		check(in->CreatePoseComponent(c, "/pose/grip", &grip_pose_));
		check(in->CreateHapticComponent(c, "/output/haptic", &haptic_));
		// SteamVR wants a hand right away, or it stays frozen
		hands::Skeleton s;
		hands::OpenHand(side_, &s);
		check(Fingers(s));
		Log("[deoculus hands] %s hand added as device %u%s%d", left ? "left" : "right", id, bad ? ", input error " : ", inputs ok ", bad);
		return VRInitError_None;
	}
	void Deactivate() override { id_ = k_unTrackedDeviceIndexInvalid; }
	void EnterStandby() override {}
	void *GetComponent(const char *) override { return nullptr; }
	void DebugRequest(const char *, char *resp, uint32_t size) override { if (size) resp[0] = 0; }
	DriverPose_t GetPose() override { return pose_; }

	void Update()
	{
		if (id_ == k_unTrackedDeviceIndexInvalid) return;
		const bool here = hmd_->RealHands();
		hands::Hand::Out o;
		const bool seen = here && hmd_->RealHand(side_, &o);
		if (!here && !here_) return;
		// Leaving, or out of sight: let go of everything first and keep the hand where it was for a few
		// frames. SteamVR misses a release from a device that is gone already, and a pinch on the desktop
		// view then held the Windows mouse button down for good.
		if (seen) lost_ = 0;
		else if (lost_ < kLetGo) {
			lost_++;
			LetGo();
			DriverPose_t p = pose_;
			for (int i = 0; i < 3; i++) p.vecVelocity[i] = p.vecAngularVelocity[i] = 0;
			if (p.deviceIsConnected) VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));
			return;
		}
		DriverPose_t p = seen ? DriverPose_t{} : pose_; // out of sight: stays where it was, not valid
		p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1;
		if (!seen) {
			if (p.qRotation.w == 0 && p.qRotation.x == 0 && p.qRotation.y == 0 && p.qRotation.z == 0) p.qRotation.w = 1;
			for (int i = 0; i < 3; i++) p.vecVelocity[i] = p.vecAngularVelocity[i] = 0;
		} else {
			p.vecPosition[0] = o.raw.p.x; p.vecPosition[1] = o.raw.p.y; p.vecPosition[2] = o.raw.p.z;
			p.qRotation.w = o.raw.q.w; p.qRotation.x = o.raw.q.x; p.qRotation.y = o.raw.q.y; p.qRotation.z = o.raw.q.z;
			p.vecVelocity[0] = o.vel.x; p.vecVelocity[1] = o.vel.y; p.vecVelocity[2] = o.vel.z;
			p.vecAngularVelocity[0] = o.spin.x; p.vecAngularVelocity[1] = o.spin.y; p.vecAngularVelocity[2] = o.spin.z;
		}
		p.deviceIsConnected = here;
		p.poseIsValid = seen;
		p.result = seen ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
		here_ = here;
		pose_ = p;
		auto in = VRDriverInput();
		if (seen) { // before the pose, so a new place never shows with old fingers
			Fingers(o.skel);
			const HmdMatrix34_t tip = Matrix(o.tip), grip = Matrix(o.grip);
			in->UpdatePoseComponent(tip_pose_, &tip, 0);
			in->UpdatePoseComponent(grip_pose_, &grip, 0);
		}
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));
		if (!seen) o = hands::Hand::Out();
		for (int i = 0; i < 4; i++) in->UpdateScalarComponent(pinch_[i], o.pinch[i], 0);
		in->UpdateScalarComponent(grip_, o.fist, 0);
		in->UpdateBooleanComponent(point_, o.point, 0);
		if (side_ == 0) in->UpdateBooleanComponent(system_, o.system, 0);
	}

private:
	static constexpr int kLetGo = 12;
	int lost_ = kLetGo;
	void LetGo()
	{
		auto in = VRDriverInput();
		for (int i = 0; i < 4; i++) in->UpdateScalarComponent(pinch_[i], 0, 0);
		in->UpdateScalarComponent(grip_, 0, 0);
		in->UpdateBooleanComponent(point_, false, 0);
		if (side_ == 0) in->UpdateBooleanComponent(system_, false, 0);
	}
	EVRInputError Fingers(const hands::Skeleton &s)
	{
		VRBoneTransform_t b[31];
		for (int i = 0; i < 31; i++) {
			for (int k = 0; k < 3; k++) b[i].position.v[k] = s.b[i].p[k];
			b[i].position.v[3] = 1;
			b[i].orientation.w = s.b[i].q[0];
			b[i].orientation.x = s.b[i].q[1];
			b[i].orientation.y = s.b[i].q[2];
			b[i].orientation.z = s.b[i].q[3];
		}
		const EVRInputError e = VRDriverInput()->UpdateSkeletonComponent(skeleton_, VRSkeletalMotionRange_WithController, b, 31);
		const EVRInputError f = VRDriverInput()->UpdateSkeletonComponent(skeleton_, VRSkeletalMotionRange_WithoutController, b, 31);
		return e != VRInputError_None ? e : f;
	}
	static HmdMatrix34_t Matrix(const hands::Pose &p)
	{
		const hands::V x = hands::Rot(p.q, {1, 0, 0}), y = hands::Rot(p.q, {0, 1, 0}), z = hands::Rot(p.q, {0, 0, 1});
		return {{{(float)x.x, (float)y.x, (float)z.x, (float)p.p.x},
		         {(float)x.y, (float)y.y, (float)z.y, (float)p.p.y},
		         {(float)x.z, (float)y.z, (float)z.z, (float)p.p.z}}};
	}
	int side_;
	RiftSHmd *hmd_;
	uint32_t id_ = k_unTrackedDeviceIndexInvalid;
	bool here_ = false;
	DriverPose_t pose_ = {};
	VRInputComponentHandle_t skeleton_ = k_ulInvalidInputComponentHandle, pinch_[4] = {}, grip_ = 0, point_ = 0, system_ = 0, tip_pose_ = 0, grip_pose_ = 0, haptic_ = 0;
};

class Provider : public IServerTrackedDeviceProvider
{
public:
	EVRInitError Init(IVRDriverContext *ctx) override
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(ctx);
		Log("[deoculus] driver loaded (3DoF + tunable lens build)");
		hmd_ = new RiftSHmd();
		if (!hmd_->StartUsb()) {
			Log("[deoculus] could not start the Rift S over USB; not adding the headset");
			delete hmd_;
			hmd_ = nullptr;
			return VRInitError_Init_HmdNotFound;
		}
		if (!VRServerDriverHost()->TrackedDeviceAdded("DEOCULUS-RIFTS-1", TrackedDeviceClass_HMD, hmd_)) {
			Log("[deoculus] TrackedDeviceAdded failed");
			return VRInitError_Driver_Failed;
		}
#if defined(_WIN32)
		LaunchDeoculusMenu();
#endif
		return VRInitError_None;
	}
	void Cleanup() override
	{
		if (hmd_) {
			hmd_->RemoveFarImagePoint();
			hmd_->StopUsb();
		}
		delete hmd_;
		hmd_ = nullptr;
		VR_CLEANUP_SERVER_DRIVER_CONTEXT();
	}
	const char *const *GetInterfaceVersions() override { return k_InterfaceVersions; }
	void RunFrame() override
	{
		if (hmd_) {
			hmd_->RunFrame();
			hmd_->UpdateHands();
			if (auto *cs = hmd_->Controllers()) {
				for (int side = 0; side < 2; side++) {
					hands::Smooth hs;
					bool hseen;
					// a hand can be there before its controller was ever switched on
					if (!touch_[side] && (cs->Get(side).online || hmd_->HandFor(side, &hs, &hseen))) {
						touch_[side] = std::make_unique<RiftSTouch>(side, hmd_);
						hmd_->touch_ptr_[side] = touch_[side].get();
						VRServerDriverHost()->TrackedDeviceAdded(side == 0 ? "DEOCULUS-TOUCH-L" : "DEOCULUS-TOUCH-R",
						                                         TrackedDeviceClass_Controller, touch_[side].get());
					}
					if (touch_[side]) touch_[side]->Update();
				}
			}
			// both hands at once, the first time a bare hand takes over; they stay, switched off when not in use
			const bool bare = hmd_->RealHands();
			for (int side = 0; side < 2; side++) {
				if (bare && !hand_[side]) {
					hand_[side] = std::make_unique<RiftSHand>(side, hmd_);
					if (!VRServerDriverHost()->TrackedDeviceAdded(side == 0 ? "DEOCULUS-HAND-L" : "DEOCULUS-HAND-R", TrackedDeviceClass_Controller, hand_[side].get()))
						Log("[deoculus hands] SteamVR did not take the %s hand", side == 0 ? "left" : "right");
				}
				if (hand_[side]) hand_[side]->Update();
			}
		}
		VREvent_t e;
		while (VRServerDriverHost()->PollNextEvent(&e, sizeof(e))) {}
	}
	bool ShouldBlockStandbyMode() override { return false; }
	void EnterStandby() override {}
	void LeaveStandby() override {}

private:
	RiftSHmd *hmd_ = nullptr;
	std::unique_ptr<RiftSTouch> touch_[2];
	std::unique_ptr<RiftSHand> hand_[2];
};

static Provider g_provider;

HMD_DLL_EXPORT void *HmdDriverFactory(const char *name, int *ret)
{
	if (std::strcmp(IServerTrackedDeviceProvider_Version, name) == 0) return &g_provider;
	if (ret) *ret = VRInitError_Init_InterfaceNotFound;
	return nullptr;
}
