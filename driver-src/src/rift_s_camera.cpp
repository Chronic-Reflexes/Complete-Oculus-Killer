#include "rift_s_camera.h"
#include "cam_timing.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <initguid.h>
#include <algorithm>
#include <cwctype>
// KSCATEGORY_SENSOR_CAMERA: Meta's riftssensor.inf hides the Rift S cameras here
DEFINE_GUID(DEO_KSCAT_SENSOR_CAMERA, 0x24e552d7, 0x6523, 0x47f7, 0xa6, 0x47, 0xd3, 0x46, 0x5b, 0xf1, 0xf5, 0xca);
#endif

void RiftSCamera::Log(const char *fmt, ...)
{
	char buf[1024];
	va_list a;
	va_start(a, fmt);
	vsnprintf(buf, sizeof(buf), fmt, a);
	va_end(a);
	if (log_) log_(std::string("[deoculus cam] ") + buf);
}

static bool ParseFrameData(const uint8_t *img, int width, int height, int stride, RiftSFrameData &out)
{
	if (width != 50 * 8 * 8 || height < 8) return false;
	uint8_t raw[50] = {};
	const uint8_t *pix = img + (size_t)stride * 4;
	int bit = 7, out_x = 0;
	for (int x = 4; x < width && out_x < 50; x += 8) {
		if (pix[x] > 128) raw[out_x] |= (uint8_t)(1 << bit);
		if (bit > 0) bit--;
		else { bit = 7; out_x++; }
	}
	std::memcpy(&out, raw, sizeof(out));
	return out.magic_abcd == 0xabcd && out.magic_face == 0xface;
}

bool RiftSCamera::Start()
{
	if (running_) return true;
	running_ = true;
	ctrl_stop_ = false;
	ctrl_pending_ = false;
	ctrl_busy_ = false;
	ctrl_thread_ = std::thread(&RiftSCamera::RunCtrl, this);
	thread_ = std::thread(&RiftSCamera::Run, this);
	return true;
}

void RiftSCamera::Stop()
{
	if (running_.exchange(false) && thread_.joinable()) thread_.join();
	{
		std::lock_guard<std::mutex> lock(ctrl_mu_);
		ctrl_stop_ = true;
	}
	ctrl_cv_.notify_all();
	if (ctrl_thread_.joinable()) ctrl_thread_.join();
}

void RiftSCamera::HandOffCtrl(const RiftSFrameData &meta, std::vector<uint8_t> &img, int width, int height)
{
	std::lock_guard<std::mutex> lock(ctrl_mu_);
	if (ctrl_busy_ || ctrl_pending_) {
		ctrl_dropped_++;
		if (ctrl_dropped_ == 1 || ctrl_dropped_ % 30 == 0)
			Log("controller frame dropped, previous frame still processing (%llu)", (unsigned long long)ctrl_dropped_);
		return;
	}
	ctrl_meta_ = meta;
	ctrl_img_.swap(img);
	ctrl_w_ = width;
	ctrl_h_ = height;
	ctrl_pending_ = true;
	ctrl_cv_.notify_one();
}

void RiftSCamera::RunCtrl()
{
	Log("controller frames run off the camera thread");
	for (;;) {
		RiftSFrameData meta;
		int w = 0, h = 0;
		{
			std::unique_lock<std::mutex> lock(ctrl_mu_);
			ctrl_cv_.wait(lock, [this] { return ctrl_pending_ || ctrl_stop_; });
			if (!ctrl_pending_) break;
			meta = ctrl_meta_;
			w = ctrl_w_;
			h = ctrl_h_;
			ctrl_pending_ = false;
			ctrl_busy_ = true;
		}
		if (on_ctrl_frame_ && !ctrl_img_.empty())
			on_ctrl_frame_(meta, ctrl_img_.data(), w, h, w);
		{
			std::lock_guard<std::mutex> lock(ctrl_mu_);
			ctrl_busy_ = false;
		}
	}
}

#if defined(_WIN32)
void RiftSCamera::Run()
{
	CoInitializeEx(nullptr, COINIT_MULTITHREADED);
	MFStartup(MF_VERSION);
	IMFSourceReader *reader = nullptr;
	IMFMediaSource *src = nullptr;
	int lw = 0, H = 0;

	std::vector<uint8_t> img;
	while (running_) {
	// The camera only appears a few seconds after the headset is enabled; keep looking.
	for (int attempt = 0; running_ && !reader; attempt++) {
		IMFActivate *rift = nullptr;
		for (int pass = 0; pass < 2 && !rift; pass++) {
			IMFAttributes *attr = nullptr;
			MFCreateAttributes(&attr, 2);
			attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
			if (pass == 1) attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_CATEGORY, DEO_KSCAT_SENSOR_CAMERA);
			IMFActivate **devs = nullptr;
			UINT32 count = 0;
			MFEnumDeviceSources(attr, &devs, &count);
			for (UINT32 i = 0; i < count; i++) {
				WCHAR *link = nullptr;
				UINT32 len;
				devs[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &link, &len);
				std::wstring l = link ? link : L"";
				std::transform(l.begin(), l.end(), l.begin(), ::towlower);
				if (!rift && l.find(L"vid_2833&pid_4051") != std::wstring::npos) { rift = devs[i]; rift->AddRef(); }
				CoTaskMemFree(link);
				devs[i]->Release();
			}
			CoTaskMemFree(devs);
			attr->Release();
		}
		if (rift && SUCCEEDED(rift->ActivateObject(IID_PPV_ARGS(&src))) &&
		    SUCCEEDED(MFCreateSourceReaderFromMediaSource(src, nullptr, &reader))) {
			IMFMediaType *best = nullptr;
			UINT64 best_px = 0;
			for (DWORD i = 0;; i++) {
				IMFMediaType *mt = nullptr;
				if (FAILED(reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, i, &mt))) break;
				UINT32 w = 0, h = 0;
				MFGetAttributeSize(mt, MF_MT_FRAME_SIZE, &w, &h);
				if ((UINT64)w * h > best_px) { best_px = (UINT64)w * h; if (best) best->Release(); best = mt; }
				else mt->Release();
			}
			if (best) {
				reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, best);
				UINT32 w = 0, h = 0;
				GUID sub;
				MFGetAttributeSize(best, MF_MT_FRAME_SIZE, &w, &h);
				best->GetGUID(MF_MT_SUBTYPE, &sub);
				lw = (sub == MFVideoFormat_YUY2) ? (int)w * 2 : (int)w; // the stream is 8-bit grey either way
				H = (int)h;
				best->Release();
				Log("camera opened: %dx%d greyscale", lw, H);
			}
		} else {
			if (reader) { reader->Release(); reader = nullptr; }
			if (src) { src->Shutdown(); src->Release(); src = nullptr; }
			if (attempt % 10 == 0) Log("waiting for the Rift S camera to appear...");
			for (int i = 0; i < 10 && running_; i++) Sleep(100);
		}
		if (rift) rift->Release();
	}

	opened_ = reader != nullptr;
	while (running_ && reader) {
		DWORD stream, flags;
		LONGLONG ts;
		IMFSample *s = nullptr;
		const int64_t t_read = CamNowUs();
		if (FAILED(reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &stream, &flags, &ts, &s))) {
			Log("camera read failed - closing it and looking for it again");
			break;
		}
		CamTimes().Add(kCamRead, CamNowUs() - t_read);
		if (!s) continue;
		const int64_t t_copy = CamNowUs();
		IMFMediaBuffer *buf = nullptr;
		s->ConvertToContiguousBuffer(&buf);
		BYTE *p;
		DWORD maxlen, len;
		buf->Lock(&p, &maxlen, &len);
		bool big_enough = len >= (DWORD)(lw * H);
		if (big_enough) img.assign(p, p + (size_t)lw * H);
		buf->Unlock();
		buf->Release();
		s->Release();
		CamTimes().Add(kCamCopy, CamNowUs() - t_copy);
		frames++;
		RiftSFrameData meta;
		const int64_t t_parse = CamNowUs();
		if (!big_enough || !ParseFrameData(img.data(), lw, H, lw, meta)) {
			CamTimes().Add(kCamParse, CamNowUs() - t_parse);
			bad_frames++;
			continue;
		}
		CamTimes().Add(kCamParse, CamNowUs() - t_parse);
		if (!(meta.frame_type & 0x80)) {
			ctrl_frames++;
			if (on_ctrl_frame_) HandOffCtrl(meta, img, lw, H);
		}
		if ((meta.frame_type & 0x80) && on_frame_) {
			slam_frames++;
			on_frame_(meta, img.data(), lw, H, lw);
		}
	}
	opened_ = false;
	if (reader) { reader->Release(); reader = nullptr; }
	if (src) { src->Shutdown(); src->Release(); src = nullptr; }
	if (running_) Sleep(500);
	} // while (running_)
	MFShutdown();
	CoUninitialize();
}
#else
void RiftSCamera::Run() { Log("camera capture is only implemented on Windows"); }
#endif
