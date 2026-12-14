// rifts_camera: phase-1 test - read the Rift S camera stream through Windows' own
// webcam stack (Media Foundation), decode the metadata row the headset embeds in every
// frame (same layout as Monado's rift_s_camera.c) and save sample images.
// The cameras only stream while the headset is enabled: run with SteamVR + de-oculus active.
// Output: ..\camera\out\  (frames.csv, full_*.pgm, cam*_*.pgm)
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <direct.h>
#include <initguid.h>

// KSCATEGORY_SENSOR_CAMERA {24E552D7-6523-47F7-A647-D3465BF1F5CA}: where Meta's
// riftssensor.inf (SensorCameraMode=1, SkipCameraEnumeration=1) puts the Rift S cameras.
DEFINE_GUID(KSCAT_SENSOR_CAMERA, 0x24e552d7, 0x6523, 0x47f7, 0xa6, 0x47, 0xd3, 0x46, 0x5b, 0xf1, 0xf5, 0xca);

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwctype>
#include <string>
#include <vector>

#pragma pack(push, 1)
struct FrameData {
	uint8_t frame_type;      // 0x06 (controller exposure) or 0x86 (SLAM exposure)
	uint16_t magic_abcd;
	uint16_t frame_ctr;
	uint32_t const1;
	uint8_t pad1[7];
	uint64_t frame_ts;       // microseconds, headset clock
	uint32_t frame_ctr2;
	uint16_t slam_exposure[5];
	uint8_t pad2[2];
	uint8_t slam_gain[5];
	uint8_t pad3;
	uint16_t unknown1;
	uint16_t magic_face;
};
#pragma pack(pop)

static bool ParseFrameData(const uint8_t *img, int width, int height, FrameData &out)
{
	if (width != 50 * 8 * 8 || height < 8) return false;
	uint8_t raw[50] = {};
	const uint8_t *pix = img + (size_t)width * 4;
	int bit = 7, out_x = 0;
	for (int x = 4; x < width && out_x < 50; x += 8) {
		if (pix[x] > 128) raw[out_x] |= (uint8_t)(1 << bit);
		if (bit > 0) bit--;
		else { bit = 7; out_x++; }
	}
	std::memcpy(&out, raw, sizeof(out));
	return out.magic_abcd == 0xabcd && out.magic_face == 0xface;
}

static void SavePGM(const std::string &path, const uint8_t *img, int stride, int x0, int y0, int w, int h)
{
	FILE *f = std::fopen(path.c_str(), "wb");
	if (!f) return;
	std::fprintf(f, "P5\n%d %d\n255\n", w, h);
	for (int y = 0; y < h; y++) std::fwrite(img + (size_t)(y0 + y) * stride + x0, 1, w, f);
	std::fclose(f);
}

static std::string GuidName(const GUID &g)
{
	if (g == MFVideoFormat_YUY2) return "YUY2";
	if (g == MFVideoFormat_MJPG) return "MJPG";
	if (g == MFVideoFormat_NV12) return "NV12";
	if (g == MFVideoFormat_L8) return "L8";
	char b[64];
	std::snprintf(b, sizeof(b), "{%08lX-...}", g.Data1);
	return b;
}

int main(int argc, char **argv)
{
	int seconds = argc > 1 ? std::atoi(argv[1]) : 5;
	_mkdir("..\\camera");
	_mkdir("..\\camera\\out");
	const std::string out = "..\\camera\\out\\";

	CoInitializeEx(nullptr, COINIT_MULTITHREADED);
	MFStartup(MF_VERSION);

	IMFActivate *rift = nullptr;
	// pass 0: normal cameras, pass 1: "sensor" cameras (hidden from normal apps)
	for (int pass = 0; pass < 2 && !rift; pass++) {
		IMFAttributes *attr = nullptr;
		MFCreateAttributes(&attr, 2);
		attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
		if (pass == 1) attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_CATEGORY, KSCAT_SENSOR_CAMERA);
		IMFActivate **devs = nullptr;
		UINT32 count = 0;
		HRESULT hr = MFEnumDeviceSources(attr, &devs, &count);
		std::printf("%s cameras: %u (hr 0x%08lx)\n", pass ? "sensor" : "normal", count, (unsigned long)hr);
		for (UINT32 i = 0; i < count; i++) {
			WCHAR *name = nullptr, *link = nullptr;
			UINT32 len;
			devs[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &name, &len);
			devs[i]->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &link, &len);
			std::wstring l = link ? link : L"";
			std::transform(l.begin(), l.end(), l.begin(), ::towlower);
			bool is_rift = l.find(L"vid_2833&pid_4051") != std::wstring::npos;
			std::wprintf(L"  camera %u: %s %s\n", i, name ? name : L"?", is_rift ? L"<-- Rift S" : L"");
			if (is_rift && !rift) { rift = devs[i]; rift->AddRef(); }
			CoTaskMemFree(name);
			CoTaskMemFree(link);
			devs[i]->Release();
		}
		CoTaskMemFree(devs);
		attr->Release();
	}
	if (!rift) {
		std::printf("Rift S camera (VID_2833 PID_4051) not found. Is SteamVR running with the de-oculus driver?\n");
		return 1;
	}

	IMFMediaSource *src = nullptr;
	if (FAILED(rift->ActivateObject(IID_PPV_ARGS(&src)))) { std::printf("could not open the camera (in use?)\n"); return 1; }
	IMFSourceReader *reader = nullptr;
	MFCreateSourceReaderFromMediaSource(src, nullptr, &reader);

	// list native modes, pick the biggest one
	IMFMediaType *best = nullptr;
	UINT64 best_px = 0;
	for (DWORD i = 0;; i++) {
		IMFMediaType *mt = nullptr;
		if (FAILED(reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, i, &mt))) break;
		GUID sub;
		UINT32 w = 0, h = 0, num = 0, den = 1;
		mt->GetGUID(MF_MT_SUBTYPE, &sub);
		MFGetAttributeSize(mt, MF_MT_FRAME_SIZE, &w, &h);
		MFGetAttributeRatio(mt, MF_MT_FRAME_RATE, &num, &den);
		std::printf("  mode %lu: %s %ux%u @ %.2f fps\n", i, GuidName(sub).c_str(), w, h, den ? (double)num / den : 0.0);
		if ((UINT64)w * h > best_px) { best_px = (UINT64)w * h; if (best) best->Release(); best = mt; }
		else mt->Release();
	}
	if (!best) { std::printf("no modes\n"); return 1; }
	reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, best);
	UINT32 W = 0, H = 0;
	MFGetAttributeSize(best, MF_MT_FRAME_SIZE, &W, &H);
	GUID sub;
	best->GetGUID(MF_MT_SUBTYPE, &sub);
	int lw = (sub == MFVideoFormat_YUY2) ? (int)W * 2 : (int)W; // YUY2 is really 8-bit grey at double width
	std::printf("using %s %ux%u -> treating as %dx%u greyscale\n", GuidName(sub).c_str(), W, H, lw, H);

	FILE *csv = std::fopen((out + "frames.csv").c_str(), "w");
	std::fprintf(csv, "n,host_us,valid,frame_type,frame_ctr,frame_ts_us,frame_ctr2,exp0,exp1,exp2,exp3,exp4,gain0\n");
	LARGE_INTEGER freq, t0, now;
	QueryPerformanceFrequency(&freq);
	QueryPerformanceCounter(&t0);
	int n = 0, valid = 0, saved_slam = 0, saved_full = 0;
	std::vector<uint8_t> img;
	for (;;) {
		QueryPerformanceCounter(&now);
		if ((now.QuadPart - t0.QuadPart) > (LONGLONG)seconds * freq.QuadPart) break;
		DWORD stream, flags;
		LONGLONG ts;
		IMFSample *s = nullptr;
		if (FAILED(reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &stream, &flags, &ts, &s))) break;
		if (!s) continue;
		IMFMediaBuffer *buf = nullptr;
		s->ConvertToContiguousBuffer(&buf);
		BYTE *p;
		DWORD maxlen, len;
		buf->Lock(&p, &maxlen, &len);
		img.assign(p, p + len);
		buf->Unlock();
		buf->Release();
		s->Release();
		QueryPerformanceCounter(&now);
		long long host_us = (long long)(now.QuadPart * 1000000.0 / freq.QuadPart);
		FrameData fd = {};
		bool ok = img.size() >= (size_t)lw * H && ParseFrameData(img.data(), lw, H, fd);
		valid += ok;
		std::fprintf(csv, "%d,%lld,%d,%u,%u,%llu,%u,%u,%u,%u,%u,%u,%u\n", n, host_us, ok, fd.frame_type, fd.frame_ctr,
		             (unsigned long long)fd.frame_ts, fd.frame_ctr2, fd.slam_exposure[0], fd.slam_exposure[1],
		             fd.slam_exposure[2], fd.slam_exposure[3], fd.slam_exposure[4], fd.slam_gain[0]);
		if (saved_full < 2 && img.size() >= (size_t)lw * H) {
			SavePGM(out + "full_" + std::to_string(n) + ".pgm", img.data(), lw, 0, 0, lw, H);
			saved_full++;
		}
		if (ok && (fd.frame_type & 0x80) && saved_slam < 2) {
			// each camera: 640 wide at x = id * 640, 480 tall at a y offset that depends on exposure
			for (int id = 0; id < 5; id++) {
				int y = (fd.slam_exposure[id] + 275) / 38;
				y = std::max(8, std::min(375, y));
				if (y + 480 <= (int)H)
					SavePGM(out + "cam" + std::to_string(id) + "_" + std::to_string(n) + ".pgm", img.data(), lw, id * 640, y, 640, 480);
			}
			saved_slam++;
		}
		n++;
	}
	std::fclose(csv);
	std::printf("captured %d frames in %d s (%.1f fps), %d with valid metadata\n", n, seconds, n / (double)seconds, valid);
	reader->Release();
	src->Shutdown();
	MFShutdown();
	return 0;
}
