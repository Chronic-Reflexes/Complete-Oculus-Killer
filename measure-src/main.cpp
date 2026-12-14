// ovr_measure: measure the Meta runtime's lens correction for this Rift S.
// Uses only the public Oculus PC SDK. It shows flat and gradient test frames
// (head-locked, so head motion doesn't matter) and reads back the runtime's
// post-distortion mirror, i.e. exactly what goes to the panel. Output goes to
// ..\measure\out\ : info.json plus one raw half-float RGBA image per pass.
#include <OVR_CAPI.h>
#include <OVR_CAPI_D3D.h>
#include <d3d11.h>
#include <dxgi.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>
#include <direct.h>

static uint16_t FloatToHalf(float f)
{
	uint32_t x;
	std::memcpy(&x, &f, 4);
	uint32_t sign = (x >> 16) & 0x8000, mant = x & 0x7fffff;
	int exp = (int)((x >> 23) & 0xff) - 127 + 15;
	if (exp <= 0) return (uint16_t)sign;
	if (exp >= 31) return (uint16_t)(sign | 0x7c00);
	return (uint16_t)(sign | (exp << 10) | ((mant + 0x1000) >> 13));
}
static float HalfToFloat(uint16_t h)
{
	uint32_t sign = (h & 0x8000) << 16, exp = (h >> 10) & 0x1f, mant = h & 0x3ff, x;
	if (exp == 0) {
		if (mant == 0) x = sign;
		else { float f = std::ldexp((float)mant, -24); return (h & 0x8000) ? -f : f; }
	} else if (exp == 31) x = sign | 0x7f800000 | (mant << 13);
	else x = sign | ((exp + 112) << 23) | (mant << 13);
	float f;
	std::memcpy(&f, &x, 4);
	return f;
}

static void Fail(const char *what)
{
	ovrErrorInfo e;
	ovr_GetLastErrorInfo(&e);
	std::fprintf(stderr, "ERROR: %s: %s\n", what, e.ErrorString);
	std::exit(1);
}

struct Pass { const char *name; int mode; float level; bool sym; };

static void PrintStatus(ovrSession session, const char *when)
{
	ovrSessionStatus st = {};
	ovr_GetSessionStatus(session, &st);
	std::printf("  [%s] HmdPresent=%d HmdMounted=%d IsVisible=%d DisplayLost=%d ShouldQuit=%d HasInputFocus=%d\n", when,
	            st.HmdPresent, st.HmdMounted, st.IsVisible, st.DisplayLost, st.ShouldQuit, st.HasInputFocus);
}

static double MirrorMax(ID3D11DeviceContext *ctx, ID3D11Texture2D *staging, ID3D11Texture2D *src, UINT w, UINT h, bool half)
{
	ctx->CopyResource(staging, src);
	D3D11_MAPPED_SUBRESOURCE m;
	if (FAILED(ctx->Map(staging, 0, D3D11_MAP_READ, 0, &m))) return -1;
	double mx = 0;
	for (UINT y = 0; y < h; y += 4) {
		const uint8_t *row = (const uint8_t *)m.pData + (size_t)y * m.RowPitch;
		for (UINT x = 0; x < w; x += 4) {
			double v = half ? HalfToFloat(((const uint16_t *)row)[x * 4 + 1]) : row[x * 4 + 1] / 255.0;
			if (v > mx) mx = v;
		}
	}
	ctx->Unmap(staging, 0);
	return mx;
} // mode 0 flat, 1 = u gradient, 2 = v gradient

int main()
{
	_mkdir("..\\measure");
	_mkdir("..\\measure\\out");
	const std::string out = "..\\measure\\out\\";

	ovrInitParams ip = {};
	ip.Flags = ovrInit_RequestVersion;
	ip.RequestedMinorVersion = OVR_MINOR_VERSION;
	if (OVR_FAILURE(ovr_Initialize(&ip))) Fail("ovr_Initialize (is the Meta Horizon Link app running?)");
	ovrSession session;
	ovrGraphicsLuid luid;
	if (OVR_FAILURE(ovr_Create(&session, &luid))) Fail("ovr_Create (is the headset connected?)");

	ovrHmdDesc hd = ovr_GetHmdDesc(session);
	std::printf("HMD: %s by %s, %dx%d @ %.2f Hz, serial %s\n", hd.ProductName, hd.Manufacturer, hd.Resolution.w,
	            hd.Resolution.h, hd.DisplayRefreshRate, hd.SerialNumber);

	// D3D11 device on the adapter the runtime wants
	IDXGIFactory1 *factory = nullptr;
	CreateDXGIFactory1(__uuidof(IDXGIFactory1), (void **)&factory);
	IDXGIAdapter *adapter = nullptr;
	for (UINT i = 0; factory->EnumAdapters(i, &adapter) != DXGI_ERROR_NOT_FOUND; i++) {
		DXGI_ADAPTER_DESC d;
		adapter->GetDesc(&d);
		if (std::memcmp(&d.AdapterLuid, &luid, sizeof(LUID)) == 0) break;
		adapter->Release();
		adapter = nullptr;
	}
	ID3D11Device *dev = nullptr;
	ID3D11DeviceContext *ctx = nullptr;
	if (FAILED(D3D11CreateDevice(adapter, adapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
	                             nullptr, 0, D3D11_SDK_VERSION, &dev, nullptr, &ctx))) {
		std::fprintf(stderr, "ERROR: D3D11CreateDevice\n");
		return 1;
	}

	ovrFovPort fov[2] = {hd.DefaultEyeFov[0], hd.DefaultEyeFov[1]};
	// second set of gradient passes uses a symmetric FOV (like the SteamVR driver) to check that
	// Meta's map is the same whatever FOV a layer is rendered with
	ovrFovPort fov_sym[2];
	for (int e = 0; e < 2; e++) {
		float h = fov[e].LeftTan > fov[e].RightTan ? fov[e].LeftTan : fov[e].RightTan;
		float v = fov[e].UpTan > fov[e].DownTan ? fov[e].UpTan : fov[e].DownTan;
		fov_sym[e].LeftTan = fov_sym[e].RightTan = h;
		fov_sym[e].UpTan = fov_sym[e].DownTan = v;
	}
	ovrEyeRenderDesc rd[2];
	ovrSizei size[2];
	ovrTextureSwapChain chain[2];
	for (int e = 0; e < 2; e++) {
		rd[e] = ovr_GetRenderDesc(session, (ovrEyeType)e, fov[e]);
		size[e] = ovr_GetFovTextureSize(session, (ovrEyeType)e, fov[e], 1.0f);
		ovrTextureSwapChainDesc cd = {};
		cd.Type = ovrTexture_2D;
		cd.Format = OVR_FORMAT_R16G16B16A16_FLOAT;
		cd.ArraySize = 1;
		cd.Width = size[e].w;
		cd.Height = size[e].h;
		cd.MipLevels = 1;
		cd.SampleCount = 1;
		cd.StaticImage = ovrTrue;
		if (OVR_FAILURE(ovr_CreateTextureSwapChainDX(session, dev, &cd, &chain[e]))) Fail("create eye swapchain");
	}

	for (int e = 0; e < 2; e++)
		std::printf("%s eye DistortedViewport on panel: x %d y %d w %d h %d\n", e ? "right" : "left",
		            rd[e].DistortedViewport.Pos.x, rd[e].DistortedViewport.Pos.y, rd[e].DistortedViewport.Size.w,
		            rd[e].DistortedViewport.Size.h);

	auto fill_flat = [&](float level) {
		for (int e = 0; e < 2; e++) {
			std::vector<uint16_t> buf((size_t)size[e].w * size[e].h * 4, FloatToHalf(level));
			ID3D11Texture2D *tex = nullptr;
			ovr_GetTextureSwapChainBufferDX(session, chain[e], -1, IID_PPV_ARGS(&tex));
			ctx->UpdateSubresource(tex, 0, nullptr, buf.data(), size[e].w * 8, 0);
			tex->Release();
			ovr_CommitTextureSwapChain(session, chain[e]);
		}
	};
	long long frame0 = 0;
	auto submit = [&](long long &fr) -> ovrResult {
		ovrLayerEyeFov layer = {};
		layer.Header.Type = ovrLayerType_EyeFov;
		layer.Header.Flags = ovrLayerFlag_HeadLocked;
		for (int e = 0; e < 2; e++) {
			layer.ColorTexture[e] = chain[e];
			layer.Viewport[e] = {{0, 0}, size[e]};
			layer.Fov[e] = fov[e];
			layer.RenderPose[e] = rd[e].HmdToEyePose;
		}
		ovrLayerHeader *layers = &layer.Header;
		return ovr_SubmitFrame(session, fr++, nullptr, &layers, 1);
	};

	// --- diagnostics: is the runtime compositing at all? (normal, undistorted mirror) ---
	fill_flat(0.6f);
	PrintStatus(session, "start");
	{
		ovrMirrorTextureDesc dm = {};
		dm.Format = OVR_FORMAT_R8G8B8A8_UNORM;
		dm.Width = 1280;
		dm.Height = 720;
		dm.MirrorOptions = ovrMirrorOption_Default;
		ovrMirrorTexture m0;
		if (OVR_FAILURE(ovr_CreateMirrorTextureWithOptionsDX(session, dev, &dm, &m0))) Fail("create normal mirror");
		ID3D11Texture2D *m0tex = nullptr;
		ovr_GetMirrorTextureBufferDX(session, m0, IID_PPV_ARGS(&m0tex));
		D3D11_TEXTURE2D_DESC d0;
		m0tex->GetDesc(&d0);
		D3D11_TEXTURE2D_DESC s0 = d0;
		s0.Usage = D3D11_USAGE_STAGING; s0.BindFlags = 0; s0.CPUAccessFlags = D3D11_CPU_ACCESS_READ; s0.MiscFlags = 0;
		ID3D11Texture2D *st0 = nullptr;
		dev->CreateTexture2D(&s0, nullptr, &st0);
		for (int i = 0; i < 8 * 80; i++) {
			ovrResult r = submit(frame0);
			if (i % 80 == 79) {
				char when[32];
				std::snprintf(when, sizeof(when), "t=%ds", (i + 1) / 80);
				PrintStatus(session, when);
				std::printf("         submit result %d, normal mirror max green %.3f (expect ~0.6 if compositing)\n", r,
				            MirrorMax(ctx, st0, m0tex, d0.Width, d0.Height, false));
			}
		}
		st0->Release();
		m0tex->Release();
		ovr_DestroyMirrorTexture(session, m0);
	}

	ovrMirrorTextureDesc md = {};
	md.Format = OVR_FORMAT_R16G16B16A16_FLOAT;
	md.Width = hd.Resolution.w;
	md.Height = hd.Resolution.h;
	md.MirrorOptions = ovrMirrorOption_PostDistortion;
	ovrMirrorTexture mirror;
	if (OVR_FAILURE(ovr_CreateMirrorTextureWithOptionsDX(session, dev, &md, &mirror))) Fail("create post-distortion mirror");
	ID3D11Texture2D *mirror_tex = nullptr;
	ovr_GetMirrorTextureBufferDX(session, mirror, IID_PPV_ARGS(&mirror_tex));
	D3D11_TEXTURE2D_DESC td;
	mirror_tex->GetDesc(&td);
	std::printf("mirror texture: %ux%u format %d\n", td.Width, td.Height, (int)td.Format);
	D3D11_TEXTURE2D_DESC sd = td;
	sd.Usage = D3D11_USAGE_STAGING;
	sd.BindFlags = 0;
	sd.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
	sd.MiscFlags = 0;
	ID3D11Texture2D *staging = nullptr;
	dev->CreateTexture2D(&sd, nullptr, &staging);

	// info.json
	{
		FILE *f = std::fopen((out + "info.json").c_str(), "w");
		std::fprintf(f, "{\n  \"product\": \"%s\",\n  \"serial\": \"%s\",\n  \"resolution\": [%d, %d],\n", hd.ProductName,
		             hd.SerialNumber, hd.Resolution.w, hd.Resolution.h);
		std::fprintf(f, "  \"refresh_hz\": %f,\n  \"mirror_size\": [%u, %u],\n  \"mirror_format\": %d,\n", hd.DisplayRefreshRate,
		             td.Width, td.Height, (int)td.Format);
		for (int e = 0; e < 2; e++) {
			const char *n = e == 0 ? "left" : "right";
			std::fprintf(f,
			             "  \"%s\": {\"fov_tan\": {\"up\": %f, \"down\": %f, \"left\": %f, \"right\": %f},\n"
			             "    \"max_fov_tan\": {\"up\": %f, \"down\": %f, \"left\": %f, \"right\": %f},\n"
			             "    \"eye_texture\": [%d, %d],\n    \"pixels_per_tan_at_center\": [%f, %f],\n"
			             "    \"hmd_to_eye_pos\": [%f, %f, %f],\n    \"hmd_to_eye_quat_xyzw\": [%f, %f, %f, %f],\n"
			             "    \"fov_tan_sym\": {\"up\": %f, \"down\": %f, \"left\": %f, \"right\": %f}}%s\n",
			             n, fov[e].UpTan, fov[e].DownTan, fov[e].LeftTan, fov[e].RightTan, hd.MaxEyeFov[e].UpTan,
			             hd.MaxEyeFov[e].DownTan, hd.MaxEyeFov[e].LeftTan, hd.MaxEyeFov[e].RightTan, size[e].w, size[e].h,
			             rd[e].PixelsPerTanAngleAtCenter.x, rd[e].PixelsPerTanAngleAtCenter.y, rd[e].HmdToEyePose.Position.x,
			             rd[e].HmdToEyePose.Position.y, rd[e].HmdToEyePose.Position.z, rd[e].HmdToEyePose.Orientation.x,
			             rd[e].HmdToEyePose.Orientation.y, rd[e].HmdToEyePose.Orientation.z, rd[e].HmdToEyePose.Orientation.w,
			             fov_sym[e].UpTan, fov_sym[e].DownTan, fov_sym[e].LeftTan, fov_sym[e].RightTan, e == 0 ? "," : "");
			std::printf("%s eye pose relative to head: pos %.5f %.5f %.5f  orientation (xyzw) %.6f %.6f %.6f %.6f\n", n,
			            rd[e].HmdToEyePose.Position.x, rd[e].HmdToEyePose.Position.y, rd[e].HmdToEyePose.Position.z,
			            rd[e].HmdToEyePose.Orientation.x, rd[e].HmdToEyePose.Orientation.y,
			            rd[e].HmdToEyePose.Orientation.z, rd[e].HmdToEyePose.Orientation.w);
			std::printf("%s eye: fov tan up %.3f down %.3f left %.3f right %.3f, texture %dx%d, px/tan %.1f %.1f\n", n,
			            fov[e].UpTan, fov[e].DownTan, fov[e].LeftTan, fov[e].RightTan, size[e].w, size[e].h,
			            rd[e].PixelsPerTanAngleAtCenter.x, rd[e].PixelsPerTanAngleAtCenter.y);
		}
		std::fprintf(f, "}\n");
		std::fclose(f);
	}

	const Pass passes[] = {{"flat025", 0, 0.25f, false}, {"flat050", 0, 0.5f, false}, {"flat075", 0, 0.75f, false},
	                       {"grad_u", 1, 0.f, false},    {"grad_v", 2, 0.f, false},
	                       {"grad_u_sym", 1, 0.f, true}, {"grad_v_sym", 2, 0.f, true}};
	long long frame = frame0;
	std::vector<uint16_t> pix;
	std::vector<float> accum;
	for (const Pass &ps : passes) {
		// fill both eye images: value = level (flat) or 0.25 + 0.5 * coordinate (gradient)
		for (int e = 0; e < 2; e++) {
			int w = size[e].w, h = size[e].h;
			pix.assign((size_t)w * h * 4, 0);
			for (int y = 0; y < h; y++)
				for (int x = 0; x < w; x++) {
					float v = ps.level;
					if (ps.mode == 1) v = 0.25f + 0.5f * ((x + 0.5f) / w);
					if (ps.mode == 2) v = 0.25f + 0.5f * ((y + 0.5f) / h);
					uint16_t hv = FloatToHalf(v);
					uint16_t *p = &pix[((size_t)y * w + x) * 4];
					p[0] = p[1] = p[2] = hv;
					p[3] = FloatToHalf(1.f);
				}
			ID3D11Texture2D *tex = nullptr;
			ovr_GetTextureSwapChainBufferDX(session, chain[e], -1, IID_PPV_ARGS(&tex));
			ctx->UpdateSubresource(tex, 0, nullptr, pix.data(), w * 8, 0);
			tex->Release();
			ovr_CommitTextureSwapChain(session, chain[e]);
		}
		const int settle = 120, average = 16; // frames
		accum.assign((size_t)td.Width * td.Height * 4, 0.f);
		int got = 0;
		for (int i = 0; i < settle + average; i++) {
			ovrLayerEyeFov layer = {};
			layer.Header.Type = ovrLayerType_EyeFov;
			layer.Header.Flags = ovrLayerFlag_HeadLocked;
			for (int e = 0; e < 2; e++) {
				layer.ColorTexture[e] = chain[e];
				layer.Viewport[e] = {{0, 0}, size[e]};
				layer.Fov[e] = ps.sym ? fov_sym[e] : fov[e];
				layer.RenderPose[e] = rd[e].HmdToEyePose;
			}
			ovrLayerHeader *layers = &layer.Header;
			ovrResult r = ovr_SubmitFrame(session, frame++, nullptr, &layers, 1);
			if (r == ovrSuccess_NotVisible && i % 80 == 0)
				std::printf("  (runtime says not visible: put the headset on / cover the sensor between the lenses)\n");
			if (OVR_FAILURE(r)) Fail("ovr_SubmitFrame");
			if (i >= settle) {
				ctx->CopyResource(staging, mirror_tex);
				D3D11_MAPPED_SUBRESOURCE m;
				if (SUCCEEDED(ctx->Map(staging, 0, D3D11_MAP_READ, 0, &m))) {
					for (UINT y = 0; y < td.Height; y++) {
						const uint16_t *row = (const uint16_t *)((const uint8_t *)m.pData + (size_t)y * m.RowPitch);
						float *acc = &accum[(size_t)y * td.Width * 4];
						for (UINT x = 0; x < td.Width * 4; x++) acc[x] += HalfToFloat(row[x]);
					}
					ctx->Unmap(staging, 0);
					got++;
				}
			}
		}
		// save as float32 RGBA
		for (float &v : accum) v /= (got ? got : 1);
		std::string fn = out + ps.name + ".f32";
		FILE *f = std::fopen(fn.c_str(), "wb");
		std::fwrite(accum.data(), sizeof(float), accum.size(), f);
		std::fclose(f);
		double sum = 0;
		for (size_t i = 0; i < accum.size(); i += 4) sum += accum[i + 1];
		std::printf("pass %-8s saved (%d frames averaged, mean green %.4f) -> %s\n", ps.name, got,
		            sum / (accum.size() / 4), fn.c_str());
		PrintStatus(session, ps.name);
	}

	ovr_DestroyMirrorTexture(session, mirror);
	for (int e = 0; e < 2; e++) ovr_DestroyTextureSwapChain(session, chain[e]);
	ovr_Destroy(session);
	ovr_Shutdown();
	std::printf("Done.\n");
	return 0;
}
