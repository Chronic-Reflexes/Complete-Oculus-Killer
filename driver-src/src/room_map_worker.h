// Runs the room map (room_map.h) on its own low-priority thread, next to Basalt.
//
// The camera thread offers a picture pair when one is due (WantFrame/Offer), the tracking loop hands
// over Basalt's pose for that same moment (Pose), and the worker compares the picture with the map.
// Everything is expressed as a "link": the heading and shift that turn Basalt's own coordinates into
// room coordinates. The driver only asks for it (Request) when its position is in doubt: at start,
// after a Basalt restart and when the headset is put back on. It never jumps in the middle of play.
//
// While playing, Basalt's position slides by millimetres a minute (it only remembers its last few
// pictures), and full-body trackers, which hang on fixed base stations, come apart from the player.
// Steer() gives the link averaged over many recognised pictures; the driver follows it so slowly
// that it can't be seen.
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdarg>
#include <functional>
#include <mutex>
#include <thread>

#include "room_map.h"

class RoomMapWorker {
public:
	using LogFn = std::function<void(const std::string &)>;
	struct Link { double yaw = 0; roommap::V3 off; };
	struct Result { Link link; int inliers = 0; int gen = 0; };

	RoomMapWorker(LogFn log, std::string path) : log_(std::move(log)), path_(std::move(path)) {}
	~RoomMapWorker() { Stop(); }

	bool Start(const std::string &calib_json, std::function<void()> thread_init = {})
	{
		if (!map_.LoadCameras(calib_json)) return false;
		const bool had = map_.Load(path_);
		Log("[deoculus room] %s, %zu views", had ? "room map loaded" : "no room map yet, starting one", map_.views.size());
		quit_ = false;
		thread_ = std::thread([this, thread_init] {
			if (thread_init) thread_init();
			Loop();
		});
		return true;
	}
	void Stop()
	{
		if (!thread_.joinable()) return;
		{
			std::lock_guard<std::mutex> l(m_);
			quit_ = true;
		}
		cv_.notify_one();
		thread_.join();
	}

	// The position is in doubt: look for the headset in the map. new_basalt = its coordinates are new too.
	void Request(bool new_basalt)
	{
		std::lock_guard<std::mutex> l(m_);
		if (new_basalt) gen_++;
		request_++;
		wanted_ = true;
		linked_ = false;
		worn_wait_ = 0;
		have_result_ = false;
		stage_ = 0;
	}

	// ---- camera thread ----
	bool WantFrame(int64_t t_us, bool worn)
	{
		std::lock_guard<std::mutex> l(m_);
		const int64_t gap = wanted_ || !linked_ ? (worn ? 200000 : 1000000) : 2000000;
		if (!worn && !wanted_) return false;
		if (stage_ == 1 && t_us - shot_t_ > 1000000) stage_ = 0; // its pose never came
		return stage_ == 0 && (t_us - shot_t_ >= gap || t_us < shot_t_);
	}
	void Offer(int64_t t_us, const uint8_t *left, const uint8_t *right)
	{
		std::lock_guard<std::mutex> l(m_);
		if (stage_ != 0) return;
		shot_.img.resize(2 * kPix);
		std::memcpy(&shot_.img[0], left, kPix);
		std::memcpy(&shot_.img[kPix], right, kPix);
		shot_t_ = t_us;
		stage_ = 1;
	}

	// ---- tracking loop: every Basalt pose ----
	// q, p: Basalt's own pose turned y-up; own: the headset's orientation from its motion sensor;
	// now: what the driver uses at the moment; front: points tracked by the front cameras
	void Pose(int64_t t_us, const roommap::M3 &q, roommap::V3 p, const roommap::M3 &own, const Link &now, int front, bool worn, bool calm)
	{
		{
			std::lock_guard<std::mutex> l(m_);
			if (stage_ != 1) return;
			const int64_t d = t_us - shot_t_;
			if (d < -500) return;
			if (d > 500) { stage_ = 0; return; } // Basalt skipped this picture
			shot_.q = q; shot_.p = p; shot_.own = own; shot_.now = now;
			shot_.front = front; shot_.worn = worn; shot_.calm = calm;
			shot_.t = t_us; shot_.gen = gen_; shot_.request = request_; shot_.wanted = wanted_;
			stage_ = 2;
		}
		cv_.notify_one();
	}
	// The answer to the last Request, once.
	bool Take(Result *r)
	{
		std::lock_guard<std::mutex> l(m_);
		if (!have_result_) return false;
		have_result_ = false;
		*r = result_;
		return true;
	}
	// The average link of the last half minute, once enough pictures went into it.
	bool Steer(Link *l)
	{
		std::lock_guard<std::mutex> lk(m_);
		if (!steer_ok_ || steer_gen_ != gen_ || steer_request_ != request_ || wanted_) return false;
		*l = steer_;
		return true;
	}
	size_t Views() const { return n_views_.load(); }
	bool Idle() { std::lock_guard<std::mutex> l(m_); return stage_ == 0 && !busy_; }

private:
	static constexpr size_t kPix = 640 * 480;
	struct Shot {
		std::vector<uint8_t> img;
		int64_t t = 0;
		roommap::M3 q, own;
		roommap::V3 p;
		Link now;
		int front = 0, gen = 0, request = 0;
		bool worn = false, calm = false, wanted = false;
	};
	LogFn log_;
	std::string path_;
	std::thread thread_;
	std::mutex m_;
	std::condition_variable cv_;
	// shared (m_)
	Shot shot_;
	int64_t shot_t_ = 0;
	int stage_ = 0; // 0 free, 1 picture waits for its pose, 2 with the worker
	int gen_ = 1, request_ = 0;
	bool quit_ = false, busy_ = false, wanted_ = false, linked_ = false, have_result_ = false;
	double worn_wait_ = 0;
	Result result_;
	Link steer_;
	bool steer_ok_ = false;
	int steer_gen_ = 0, steer_request_ = 0;
	std::atomic<size_t> n_views_{0};
	// worker only
	roommap::RoomMap map_;
	Link link_, cand_, avg_; // avg_: link_ smoothed over many pictures
	int avg_n_ = 0, avg_odd_ = 0;
	int link_gen_ = 0, link_request_ = -1, link_frame_ = 0, cand_gen_ = 0, cand_frame_ = -1;
	bool link_ok_ = false, cand_ok_ = false, dirty_ = false;
	int64_t last_fix_t_ = 0, last_add_t_ = 0, last_t_ = 0, cand_t_ = 0;
	double alone_ = 0, drift_max_ = 0, gap_ = 0, moved_ = 0, turned_ = 0;
	Link first_;
	int first_gen_ = 0, first_request_ = -1;
	int checks_ = 0, hits_ = 0;
	std::chrono::steady_clock::time_point saved_ = std::chrono::steady_clock::now(), stat_ = saved_;

	void Log(const char *fmt, ...)
	{
		char b[400];
		va_list a;
		va_start(a, fmt);
		std::vsnprintf(b, sizeof(b), fmt, a);
		va_end(a);
		if (log_) log_(b);
	}
	static double Wrap(double a) { return std::remainder(a, 2 * 3.14159265358979323846); }
	// how far apart two links put the headset (it is at Basalt position p)
	static double Apart(const Link &a, const Link &b, roommap::V3 p, double *yaw)
	{
		using namespace roommap;
		*yaw = std::fabs(Wrap(a.yaw - b.yaw));
		return Len((RotY(a.yaw) * p + a.off) - (RotY(b.yaw) * p + b.off));
	}
	void Loop()
	{
		n_views_ = map_.views.size();
		Shot s;
		for (;;) {
			{
				std::unique_lock<std::mutex> l(m_);
				cv_.wait(l, [this] { return quit_ || stage_ == 2; });
				if (quit_) break;
				std::swap(s, shot_);
				stage_ = 0;
				busy_ = true;
			}
			Work(s);
			{
				std::lock_guard<std::mutex> l(m_);
				busy_ = false;
			}
			const auto now = std::chrono::steady_clock::now();
			if (dirty_ && now - saved_ > std::chrono::seconds(30)) SaveMap();
			if (now - stat_ > std::chrono::seconds(60) && checks_ > 0) {
				Log("[deoculus room] %zu views, recognised %d of %d checks, at most %.1f cm between one picture and the player's position; averaged %.1f cm now, slide corrected %.1f cm / %.2f deg since start", map_.views.size(), hits_, checks_, drift_max_ * 100, gap_ * 100, moved_ * 100, turned_ * 57.29578);
				stat_ = now;
				checks_ = hits_ = 0;
				drift_max_ = 0;
			}
		}
		if (dirty_) SaveMap();
	}
	void SaveMap()
	{
		saved_ = std::chrono::steady_clock::now();
		if (map_.Save(path_)) dirty_ = false;
		else Log("[deoculus room] could not save the room map");
	}
	void Average(const Link &c, roommap::V3 p, int inliers)
	{
		using namespace roommap;
		if (avg_n_ > 0) {
			double y;
			if (Apart(c, avg_, p, &y) > 0.15 || y > 0.05) {
				if (++avg_odd_ < 5) return;
				avg_n_ = 0; // the average is what's wrong
			}
		}
		avg_odd_ = 0;
		if (avg_n_ == 0) { avg_ = c; avg_n_ = 1; return; }
		avg_n_ = std::min(avg_n_ + 1, kAverage);
		const double k = std::min(1.0, inliers / 80.0) / avg_n_ * (avg_n_ < kAverage ? 1 : 1.5);
		const V3 was = RotY(avg_.yaw) * p + avg_.off, is = RotY(c.yaw) * p + c.off, to = was + (is - was) * k;
		avg_.yaw = Wrap(avg_.yaw + k * Wrap(c.yaw - avg_.yaw));
		avg_.off = to - RotY(avg_.yaw) * p;
	}
	static constexpr int kAverage = 15, kSteerFrom = 6; // pictures (one every 2 s)
	void Work(const Shot &s)
	{
		using namespace roommap;
		if (s.gen != link_gen_ || s.request != link_request_) {
			// position in doubt: forget the old link, and save nothing until the map confirms a new one
			// (a view saved from a guessed position would then "confirm" that guess)
			link_ok_ = cand_ok_ = false;
			link_gen_ = s.gen;
			link_request_ = s.request;
			alone_ = 0;
			avg_n_ = avg_odd_ = 0;
		}
		const double dt = std::max(0.0, std::min(1.0, (s.t - last_t_) * 1e-6));
		last_t_ = s.t;
		Frame f;
		map_.Extract(&s.img[0], &s.img[kPix], f);
		Fix fix;
		if (f.pts.size() >= 60) {
			if (link_ok_) {
				const V3 around = RotY(link_.yaw) * s.p + link_.off;
				fix = map_.Locate(f, RotY(link_.yaw) * s.q, &around);
			}
			// not sure where we are, or nothing nearby fits: compare with the whole map
			if (!fix.ok) fix = map_.Locate(f, s.own);
		}
		checks_++;
		bool sure = false;
		if (fix.ok) {
			hits_++;
			Link c;
			c.yaw = YawBetween(fix.R, s.q);
			c.off = fix.p - RotY(c.yaw) * s.p;
			const int frame = map_.views[(size_t)fix.view].frame_id;
			// believed only when two pictures in a row say the same
			double dy;
			sure = cand_ok_ && cand_gen_ == s.gen && cand_frame_ == frame && s.t - cand_t_ < 5000000 && Apart(c, cand_, s.p, &dy) < 0.05 && dy < 0.03;
			cand_ = c;
			cand_ok_ = true;
			cand_gen_ = s.gen;
			cand_frame_ = frame;
			cand_t_ = s.t;
			if (sure) {
				if (link_ok_ && frame != link_frame_) {
					// a part of the room mapped on its own turns out to be known: join the two
					const int from = std::max(frame, link_frame_), to = std::min(frame, link_frame_);
					const Link &a = from == link_frame_ ? link_ : c, &b = from == link_frame_ ? c : link_;
					const double yaw = Wrap(b.yaw - a.yaw);
					map_.Merge(from, to, yaw, b.off - RotY(yaw) * a.off);
					Log("[deoculus room] joined two parts of the room map");
					if (from == link_frame_) link_ = c;
					avg_n_ = 0;
					link_frame_ = to;
					cand_ok_ = false;
					dirty_ = true;
				} else {
					if (link_ok_) {
						double y;
						drift_max_ = std::max(drift_max_, Apart(c, s.now, s.p, &y));
					}
					link_ = c;
					link_frame_ = frame;
					Average(c, s.p, fix.inliers);
				}
				link_ok_ = true;
				last_fix_t_ = s.t;
				alone_ = 0;
			}
		} else {
			cand_ok_ = false;
		}
		bool fresh = false;
		if (!link_ok_ && s.worn && s.calm && f.stereo >= RoomMap::kMinPoints && s.front >= 20) {
			// nothing here looks familiar (first use, another room, very different light): start a new part
			alone_ += dt;
			if (map_.views.empty() || alone_ > 15) {
				int id = 0;
				for (const auto &v : map_.views) id = std::max(id, v.frame_id + 1);
				if (id > 0) Log("[deoculus room] nothing familiar in sight - mapping this as a new part of the room");
				fresh = true; // the current position becomes this part's own: nothing to correct
				link_ = s.now;
				avg_n_ = 0;
				link_frame_ = id;
				link_ok_ = true;
				last_fix_t_ = s.t;
				alone_ = 0;
			}
		}
		// Remember this view if the map doesn't know it well yet and the position is trustworthy.
		if (link_ok_ && s.worn && s.calm && s.front >= 20 && f.stereo >= RoomMap::kMinPoints &&
		    (fix.inliers < 60 || (avg_n_ >= kSteerFrom && !map_.Near(RotY(avg_.yaw) * s.q, RotY(avg_.yaw) * s.p + avg_.off, link_frame_))) &&
		    (s.t - last_add_t_ > 1000000 || s.t < last_add_t_) && s.t - last_fix_t_ < 60000000 && (!fix.ok || sure)) {
			// the average knows the place better than one picture does
			const bool settled = avg_n_ >= kSteerFrom;
			const bool measured = !settled && sure && fix.inliers >= 40;
			const Link &at = settled ? avg_ : link_;
			const M3 R = measured ? fix.R : RotY(at.yaw) * s.q;
			const V3 p = measured ? fix.p : RotY(at.yaw) * s.p + at.off;
			if (map_.Add(f, R, p, link_frame_)) {
				last_add_t_ = s.t;
				dirty_ = true;
				n_views_ = map_.views.size();
			}
		}
		if (avg_n_ > 0) {
			double y;
			gap_ = Apart(avg_, s.now, s.p, &y);
			if (first_gen_ != s.gen || first_request_ != s.request) { first_ = s.now; first_gen_ = s.gen; first_request_ = s.request; }
			moved_ = Apart(first_, s.now, s.p, &turned_);
		}
		std::lock_guard<std::mutex> l(m_);
		if (s.gen != gen_ || s.request != request_) return;
		linked_ = link_ok_;
		steer_ = avg_;
		steer_ok_ = link_ok_ && avg_n_ >= kSteerFrom && s.t - last_fix_t_ < 60000000;
		steer_gen_ = s.gen;
		steer_request_ = s.request;
		if (!wanted_) return;
		if (fresh) {
			wanted_ = false;
		} else if (sure) {
			result_.link = link_;
			result_.inliers = fix.inliers;
			result_.gen = s.gen;
			have_result_ = true;
			wanted_ = false;
		} else if (s.worn && (worn_wait_ += dt) > 20) {
			wanted_ = false; // too late to move the player
			Log("[deoculus room] did not recognise the room within 20 s - keeping the current position");
		}
	}
};
