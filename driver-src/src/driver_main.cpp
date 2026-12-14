// de-oculus: SteamVR driver for the Oculus Rift S without Meta's software.
// SteamVR drives the panel in direct mode (AMD LiquidVR / NVIDIA direct mode);
// this driver wakes the headset over USB, keeps it alive, switches the screen with
// the proximity sensor, provides 3DoF head rotation from the IMU (with a neck model)
// and a live-tunable lens distortion model (tuning.json in the driver folder).
#include <openvr_driver.h>
#include "optics.h"
#include "rift_s_device.h"
#include "rift_s_camera.h"
#include "slam_tracker.h"
#include "rift_s_controllers.h"
#include <vector>
#include <algorithm>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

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

		dev_ = std::make_unique<RiftSDevice>([](const std::string &m) { Log("%s", m.c_str()); },
		                                     [this](const HeadState &st) { PushPose(st); });
		dev_->screen_follows_prox = VRSettings()->GetBool(kSection, "screen_follows_prox");
	}

	bool StartUsb()
	{
		if (!dev_) return false;
		// Camera-based position tracking (Basalt). Everything here is optional: if any part
		// is missing the headset still runs with rotation + neck model.
		slam_enabled_ = VRSettings()->GetBool(kSection, "slam_enabled");
		int cams = VRSettings()->GetInt32(kSection, "slam_cam_count");
		if (cams != 2 && cams != 5) cams = 2;
		if (slam_enabled_) {
			slam_ = std::make_unique<SlamTracker>([](const std::string &m) { Log("%s", m.c_str()); });
			slam_->SetConsoleLog(DriverRoot() + "\\slam\\basalt-log.txt");
			if (slam_->Start(DriverRoot(), (uint32_t)cams)) {
				SlamTracker *slam = slam_.get();
				dev_->SetImuCallback([slam](int64_t t_ns, const float a[3], const float g[3]) { slam->PushImu(t_ns, a, g); });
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
		}
		if (!dev_->Start()) return false;
		if (ctrls_ && !ctrls_->Start()) ctrls_.reset();
		if (slam_) {
			for (int i = 0; i < 5; i++) cam_buf_[i].resize(640 * 480);
			cam_ = std::make_unique<RiftSCamera>([](const std::string &m) { Log("%s", m.c_str()); },
			                                     [this](const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride) {
				                                     OnSlamFrame(m, img, w, h, stride);
			                                     });
			cam_->Start();
		}
		return true;
	}

	// Monado's camera order for SLAM: FRONT_LEFT, FRONT_RIGHT, SIDE_LEFT, SIDE_RIGHT, TOP (firmware ids)
	void OnSlamFrame(const RiftSFrameData &m, const uint8_t *img, int w, int h, int stride)
	{
		static const int kCamIds[5] = {3, 2, 1, 4, 0};
		if (!slam_) return;
		int64_t imu_us = dev_->LastImuDeviceUs();
		if (imu_us == 0) return; // no IMU yet
		// The camera and IMU timestamps are extended to 64 bits separately; keep them in one epoch.
		int64_t frame_us = (int64_t)m.frame_ts + cam_epoch_offset_us_;
		int64_t d = frame_us - imu_us;
		if (d < -((int64_t)1 << 31) || d > ((int64_t)1 << 31)) {
			const int64_t hi = (int64_t)0xffffffff00000000LL;
			cam_epoch_offset_us_ = (imu_us & hi) - ((int64_t)m.frame_ts & hi);
			frame_us = (int64_t)m.frame_ts + cam_epoch_offset_us_;
			Log("[deoculus slam] camera epoch offset %lld us", (long long)cam_epoch_offset_us_);
		}
		const uint32_t n = slam_->CamCount();
		const uint8_t *ptrs[5] = {};
		for (uint32_t i = 0; i < n; i++) {
			int id = kCamIds[i];
			int x0 = RiftSCamera::ViewX(id), y0 = RiftSCamera::ViewY(m, id);
			if (x0 + 640 > w || y0 + 480 > h) return;
			for (int y = 0; y < 480; y++)
				std::memcpy(&cam_buf_[i][(size_t)y * 640], img + (size_t)(y0 + y) * stride + x0, 640);
			ptrs[i] = cam_buf_[i].data();
		}
		slam_->PushFrames(frame_us * 1000, ptrs, 640, 480, 640);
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
		if (ctrls_) ctrls_->Stop();
		if (dev_) dev_->Stop();
		if (slam_) slam_->Stop();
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
			if (fresh) {
				int64_t t_last = dev_->PredictFrom(t0, p0, v0, &pn, &vn);
				double dt = (now_us - dev_->DeviceToHostUs(t_last)) * 1e-6;
				if (dt < 0) dt = 0;
				if (dt > 0.03) dt = 0.03;
				pn = {pn.x + vn.x * dt, pn.y + vn.y * dt, pn.z + vn.z * dt};
			}
			// headset origin = IMU point + (head from IMU offset) rotated into the world
			// (+ optional extra distance from the headset origin forward to the eyes, tunable)
			Vec3 off = QRot(q, {-dev_->device_from_imu_t[0], -dev_->device_from_imu_t[1],
			                    -dev_->device_from_imu_t[2] - eye_fwd});
			p.vecPosition[0] = pn.x + off.x;
			p.vecPosition[1] = pn.y + off.y;
			p.vecPosition[2] = pn.z + off.z;
			// velocity of the origin = IMU velocity + w x offset (world frame)
			Vec3 ww = QRot(q, {st.angular_vel.x, st.angular_vel.y, st.angular_vel.z});
			p.vecVelocity[0] = (vn.x + ww.y * off.z - ww.z * off.y) * vel_scale;
			p.vecVelocity[1] = (vn.y + ww.z * off.x - ww.x * off.z) * vel_scale;
			p.vecVelocity[2] = (vn.z + ww.x * off.y - ww.y * off.x) * vel_scale;
			slam_pos = true;
		}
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
	void PushPose(const HeadState &st)
	{
		if (id_ != k_unTrackedDeviceIndexInvalid)
			VRServerDriverHost()->TrackedDevicePoseUpdated(id_, MakePose(st), sizeof(DriverPose_t));
	}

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
	void UpdateSlam()
	{
		if (!slam_) return;
		SlamPose sp = slam_->Poll();
		if (!sp.valid || sp.t_ns == last_slam_t_ns_) return;
		last_slam_t_ns_ = sp.t_ns;
		const int64_t t_us = sp.t_ns / 1000;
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
		}
		const Quat Y{std::cos(slam_yaw_ / 2), 0, std::sin(slam_yaw_ / 2), 0};
		Quat target = QMul(Y, qc);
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
		dev_->SlamCorrect(t_us, target, 0.05, 0.002);
		Vec3 pw = QRot(Y, pc), vw = QRot(Y, vc);
		{
			std::lock_guard<std::mutex> lk(slam_mutex_);
			slam_pos_[0] = pw.x; slam_pos_[1] = pw.y; slam_pos_[2] = pw.z;
			slam_vel_[0] = vw.x; slam_vel_[1] = vw.y; slam_vel_[2] = vw.z;
			slam_t_us_ = t_us;
			if (!slam_have_pos_) Log("[deoculus slam] first position from Basalt");
			slam_have_pos_ = true;
		}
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

	void RunFrame()
	{
		UpdateSlam();
		if (slam_ || cam_) {
			auto now = std::chrono::steady_clock::now();
			if (now - last_slam_stats_ > std::chrono::seconds(10)) {
				last_slam_stats_ = now;
				std::lock_guard<std::mutex> lk(slam_mutex_);
				Log("[deoculus slam] camera frames %llu (slam %llu, bad %llu) | basalt imu %llu, frame sets %llu, poses %llu | "
				    "pos %.3f %.3f %.3f | IMU vs camera orientation: mean %.2f max %.2f deg | latency %.0f ms",
				    cam_ ? (unsigned long long)cam_->frames.load() : 0ULL,
				    cam_ ? (unsigned long long)cam_->slam_frames.load() : 0ULL,
				    cam_ ? (unsigned long long)cam_->bad_frames.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->imu_pushed.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->frames_pushed.load() : 0ULL,
				    slam_ ? (unsigned long long)slam_->poses_out.load() : 0ULL, slam_pos_[0], slam_pos_[1],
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
		double ef = eye_forward_, sp = slam_position_ ? 1 : 0;
		JsonNumber(j, "eye_forward_m", ef);
		JsonNumber(j, "slam_position", sp);
		double gg = 1.0, dpt = disp_pitch_deg_, dyw = disp_yaw_deg_, drl = disp_roll_deg_;
		JsonNumber(j, "gravity_gain", gg);
		JsonNumber(j, "display_pitch_deg", dpt);
		JsonNumber(j, "display_yaw_deg", dyw);
		JsonNumber(j, "display_roll_deg", drl);
		if (dev_) dev_->SetGravityGain(gg);
		double gyg = 1.016; // measured: rotation ran 1.6% slow vs Meta (box test); cause not found yet
		JsonNumber(j, "gyro_gain", gyg);
		if (gyg < 0.9 || gyg > 1.1) gyg = 1.0;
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
	std::unique_ptr<RiftSDevice> dev_;
	// camera-based position tracking
	bool slam_enabled_ = false;
	std::unique_ptr<SlamTracker> slam_;
	std::unique_ptr<RiftSCamera> cam_;
	std::vector<uint8_t> cam_buf_[5];
	int64_t cam_epoch_offset_us_ = 0;
	int64_t last_slam_t_ns_ = 0;
	std::mutex slam_mutex_;
	bool slam_have_pos_ = false, yaw_init_ = false;
	double slam_pos_[3] = {0, 0, 0}, slam_vel_[3] = {0, 0, 0}, slam_yaw_ = 0;
	int64_t slam_t_us_ = 0;
	double corr_sum_ = 0, corr_max_ = 0;
	uint64_t corr_n_ = 0;
	std::chrono::steady_clock::time_point last_slam_stats_{};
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

	void Update()
	{
		if (id_ == k_unTrackedDeviceIndexInvalid) return;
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
		p.vecAngularVelocity[0] = st.angular_vel.x;
		p.vecAngularVelocity[1] = st.angular_vel.y;
		p.vecAngularVelocity[2] = st.angular_vel.z;
		p.willDriftInYaw = true;
		last_pose_ = p;
		VRServerDriverHost()->TrackedDevicePoseUpdated(id_, p, sizeof(p));

		// inputs
		auto in = VRDriverInput();
		const uint8_t f = st.fingers;
		bool ax_t = (f & 0x01) || ((f & 0x10) && !(f & (0x02 | 0x04)));
		bool by_t = (f & 0x02) || ((f & 0x20) && !(f & (0x01 | 0x04)));
		bool js_t = (f & 0x04) || ((f & 0x40) && !(f & (0x01 | 0x02)));
		in->UpdateBooleanComponent(h_[kA], (st.buttons & 0x01) != 0, 0);
		in->UpdateBooleanComponent(h_[kB], (st.buttons & 0x02) != 0, 0);
		in->UpdateBooleanComponent(h_[kMenu], (st.buttons & 0x08) != 0, 0);
		in->UpdateBooleanComponent(h_[kAT], ax_t, 0);
		in->UpdateBooleanComponent(h_[kBT], by_t, 0);
		in->UpdateScalarComponent(h_[kTrig], Clamp01(st.trigger), 0);
		in->UpdateBooleanComponent(h_[kTrigC], st.trigger > 0.9f, 0);
		in->UpdateBooleanComponent(h_[kTrigT], (f & (0x08 | 0x80)) != 0 || st.trigger > 0.05f, 0);
		in->UpdateScalarComponent(h_[kGrip], Clamp01(st.grip), 0);
		in->UpdateBooleanComponent(h_[kGripC], st.grip > 0.7f, 0);
		in->UpdateScalarComponent(h_[kJX], st.stick_x, 0);
		in->UpdateScalarComponent(h_[kJY], st.stick_y, 0);
		in->UpdateBooleanComponent(h_[kJC], stick, 0);
		in->UpdateBooleanComponent(h_[kJT], js_t || stick, 0);
	}

private:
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
	enum { kA, kAT, kB, kBT, kMenu, kTrig, kTrigC, kTrigT, kGrip, kGripC, kJX, kJY, kJC, kJT, kHaptic, kCount };
	int side_;
	RiftSHmd *hmd_;
	uint32_t id_ = k_unTrackedDeviceIndexInvalid;
	VRInputComponentHandle_t h_[kCount] = {};
	DriverPose_t last_pose_ = {};
	bool yaw_set_ = false, stick_down_ = false, realigned_ = false;
	double yaw_off_ = 0;
	std::chrono::steady_clock::time_point stick_since_{};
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
		return VRInitError_None;
	}
	void Cleanup() override
	{
		if (hmd_) hmd_->StopUsb();
		delete hmd_;
		hmd_ = nullptr;
		VR_CLEANUP_SERVER_DRIVER_CONTEXT();
	}
	const char *const *GetInterfaceVersions() override { return k_InterfaceVersions; }
	void RunFrame() override
	{
		if (hmd_) {
			hmd_->RunFrame();
			if (auto *cs = hmd_->Controllers()) {
				for (int side = 0; side < 2; side++) {
					if (!touch_[side] && cs->Get(side).online) {
						touch_[side] = std::make_unique<RiftSTouch>(side, hmd_);
						VRServerDriverHost()->TrackedDeviceAdded(side == 0 ? "DEOCULUS-TOUCH-L" : "DEOCULUS-TOUCH-R",
						                                         TrackedDeviceClass_Controller, touch_[side].get());
					}
					if (touch_[side]) touch_[side]->Update();
				}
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
};

static Provider g_provider;

HMD_DLL_EXPORT void *HmdDriverFactory(const char *name, int *ret)
{
	if (std::strcmp(IServerTrackedDeviceProvider_Version, name) == 0) return &g_provider;
	if (ret) *ret = VRInitError_Init_InterfaceNotFound;
	return nullptr;
}
