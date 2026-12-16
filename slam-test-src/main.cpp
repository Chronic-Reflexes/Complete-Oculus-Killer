// Loads basalt.dll exactly like the driver does, outside SteamVR, so Basalt's own error
// messages are visible in the console instead of silently killing vrserver.
// Then feeds it a few seconds of fake data (headset at rest, noise images) to check the
// push path doesn't assert.
#include "slam_tracker.h"
#include <chrono>
#include <cstdio>
#include <random>
#include <thread>
#include <vector>

int main(int argc, char **argv)
{
	std::string root = argc > 1 ? argv[1] : "..\\..\\driver\\deoculus";
	int cams = argc > 2 ? atoi(argv[2]) : 2;
	setvbuf(stdout, nullptr, _IONBF, 0);
	printf("driver root: %s, cameras: %d\n", root.c_str(), cams);
	SlamTracker t([](const std::string &m) { printf("%s\n", m.c_str()); });
	if (!t.Start(root, (uint32_t)cams)) {
		printf("START FAILED\n");
		return 1;
	}
	printf("started OK - pushing 3 s of fake data\n");
	std::mt19937 rng(1);
	std::vector<std::vector<uint8_t>> img(cams, std::vector<uint8_t>(640 * 480));
	const uint8_t *ptrs[5] = {};
	int64_t t0 = 1000000000LL;
	for (int ms = 0; ms < 3000; ms++) {
		int64_t ts = t0 + (int64_t)ms * 1000000;
		float a[3] = {0, 9.81f, 0}, g[3] = {0, 0, 0};
		t.PushImu(ts, a, g);
		if (ms % 33 == 0 && ms > 50) {
			for (int c = 0; c < cams; c++) {
				for (auto &p : img[c]) p = (uint8_t)(rng() & 0xff);
				ptrs[c] = img[c].data();
			}
			t.PushFrames(ts, ptrs, 640, 480, 640);
		}
		if (ms % 100 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(100));
		SlamPose p = t.Poll();
		if (p.valid && ms % 500 == 0) printf("pose t=%lld p=%.3f %.3f %.3f\n", (long long)p.t_ns, p.p[0], p.p[1], p.p[2]);
	}
	printf("imu %llu frames %llu poses %llu\n", (unsigned long long)t.imu_pushed.load(),
	       (unsigned long long)t.frames_pushed.load(), (unsigned long long)t.poses_out.load());
	t.Stop();
	printf("DONE - basalt loads and runs\n");
	return 0;
}
