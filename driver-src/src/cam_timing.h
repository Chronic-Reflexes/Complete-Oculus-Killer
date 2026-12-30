#pragma once
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>

enum CamStage {
	kCamRead,
	kCamCopy,
	kCamParse,
	kCtrlDump,
	kCtrlPass,
	kCtrlPrep,
	kCtrlProcess,
	kCtrlAfter,
	kCtrlTotal,
	kBlobCrop,
	kBlobUpload,
	kBlobGpu,
	kBlobDownload,
	kBlobSplit,
	kBlobCpu,
	kBlobTotal,
	kTrack,
	kAcquire,
	kSolveRest,
	kSlamDump,
	kSlamAe,
	kSlamPass,
	kSlamCrop,
	kSlamPush,
	kSlamTotal,
	kCamStageCount
};

class CamTiming {
public:
	void Add(CamStage stage, int64_t us)
	{
		if (stage < 0 || stage >= kCamStageCount || us < 0) return;
		std::lock_guard<std::mutex> lock(mu_);
		sum_[stage] += (uint64_t)us;
		if ((uint64_t)us > max_[stage]) max_[stage] = (uint64_t)us;
		count_[stage]++;
		if (stage == kCtrlTotal && us > 16700) ctrl_late_++;
		if (stage == kSlamTotal && us > 16700) slam_late_++;
	}

	std::string TakeReport()
	{
		uint64_t sum[kCamStageCount], max[kCamStageCount], count[kCamStageCount];
		uint64_t ctrl_late, slam_late;
		{
			std::lock_guard<std::mutex> lock(mu_);
			for (int i = 0; i < kCamStageCount; i++) {
				sum[i] = sum_[i];
				max[i] = max_[i];
				count[i] = count_[i];
				sum_[i] = max_[i] = count_[i] = 0;
			}
			ctrl_late = ctrl_late_;
			slam_late = slam_late_;
			ctrl_late_ = slam_late_ = 0;
		}
		auto avg = [&](CamStage s) { return count[s] ? (sum[s] / 1000.0) / (double)count[s] : 0.0; };
		auto mx = [&](CamStage s) { return max[s] / 1000.0; };
		char line[512];
		std::string out;
		std::snprintf(line, sizeof(line),
		              "[deoculus cam] timing: ctrl %llu frames, %llu over 16.7 ms | slam %llu frames, %llu over 16.7 ms | "
		              "read %.1f/%.1f copy %.1f/%.1f parse %.1f/%.1f ctrl %.1f/%.1f slam %.1f/%.1f ms avg/max",
		              (unsigned long long)count[kCtrlTotal], (unsigned long long)ctrl_late,
		              (unsigned long long)count[kSlamTotal], (unsigned long long)slam_late, avg(kCamRead), mx(kCamRead),
		              avg(kCamCopy), mx(kCamCopy), avg(kCamParse), mx(kCamParse), avg(kCtrlTotal), mx(kCtrlTotal),
		              avg(kSlamTotal), mx(kSlamTotal));
		out += line;
		out += '\n';
		std::snprintf(line, sizeof(line),
		              "[deoculus cam] ctrl ms avg/max: dump %.1f/%.1f pass %.1f/%.1f prep %.1f/%.1f process %.1f/%.1f after %.1f/%.1f | "
		              "track %.1f/%.1f acquire %.1f/%.1f solve-rest %.1f/%.1f",
		              avg(kCtrlDump), mx(kCtrlDump), avg(kCtrlPass), mx(kCtrlPass), avg(kCtrlPrep), mx(kCtrlPrep),
		              avg(kCtrlProcess), mx(kCtrlProcess), avg(kCtrlAfter), mx(kCtrlAfter), avg(kTrack), mx(kTrack),
		              avg(kAcquire), mx(kAcquire), avg(kSolveRest), mx(kSolveRest));
		out += line;
		out += '\n';
		std::snprintf(line, sizeof(line),
		              "[deoculus cam] blob ms avg/max: crop %.1f/%.1f upload %.1f/%.1f gpu %.1f/%.1f download %.1f/%.1f split %.1f/%.1f cpu %.1f/%.1f total %.1f/%.1f",
		              avg(kBlobCrop), mx(kBlobCrop), avg(kBlobUpload), mx(kBlobUpload), avg(kBlobGpu), mx(kBlobGpu),
		              avg(kBlobDownload), mx(kBlobDownload), avg(kBlobSplit), mx(kBlobSplit), avg(kBlobCpu), mx(kBlobCpu),
		              avg(kBlobTotal), mx(kBlobTotal));
		out += line;
		out += '\n';
		std::snprintf(line, sizeof(line),
		              "[deoculus cam] slam ms avg/max: dump %.1f/%.1f exposure %.1f/%.1f pass %.1f/%.1f crop %.1f/%.1f push %.1f/%.1f",
		              avg(kSlamDump), mx(kSlamDump), avg(kSlamAe), mx(kSlamAe), avg(kSlamPass), mx(kSlamPass),
		              avg(kSlamCrop), mx(kSlamCrop), avg(kSlamPush), mx(kSlamPush));
		out += line;
		return out;
	}

private:
	std::mutex mu_;
	uint64_t sum_[kCamStageCount] = {};
	uint64_t max_[kCamStageCount] = {};
	uint64_t count_[kCamStageCount] = {};
	uint64_t ctrl_late_ = 0, slam_late_ = 0;
};

inline CamTiming &CamTimes()
{
	static CamTiming times;
	return times;
}

inline int64_t CamNowUs()
{
	return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch())
	    .count();
}

struct CamSpan {
	CamStage stage;
	int64_t t0;
	explicit CamSpan(CamStage s) : stage(s), t0(CamNowUs()) {}
	~CamSpan() { CamTimes().Add(stage, CamNowUs() - t0); }
};
