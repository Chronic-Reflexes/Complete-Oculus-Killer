// capture_helper.dll - runs inside a process that RenderDoc already hooked. Waits for a
// trigger file next to this DLL, then asks RenderDoc to capture ~50 ms of GPU work
// (OVRServer never "presents" a window, so RenderDoc's own capture button stays disabled).
// Writes a status file next to the DLL. Observation only.
#include <windows.h>
#include <cstdio>
#include <string>

typedef int (*pGetAPI)(int version, void **out);
// minimal slice of renderdoc_app.h (RENDERDOC_API_1_1_2 layout)
struct RdocApi {
	void *GetAPIVersion, *SetCaptureOptionU32, *SetCaptureOptionF32, *GetCaptureOptionU32, *GetCaptureOptionF32,
	    *SetFocusToggleKeys, *SetCaptureKeys, *GetOverlayBits, *MaskOverlayBits, *RemoveHooks, *UnloadCrashHandler;
	void (*SetCaptureFilePathTemplate)(const char *);
	const char *(*GetCaptureFilePathTemplate)();
	unsigned (*GetNumCaptures)();
	unsigned (*GetCapture)(unsigned, char *, unsigned *, unsigned long long *);
	void (*TriggerCapture)();
	unsigned (*IsTargetControlConnected)();
	unsigned (*LaunchReplayUI)(unsigned, const char *);
	void (*SetActiveWindow)(void *, void *);
	void (*StartFrameCapture)(void *, void *);
	unsigned (*IsFrameCapturing)();
	unsigned (*EndFrameCapture)(void *, void *);
	void (*TriggerMultiFrameCapture)(unsigned);
};

static std::string g_dir;

static void Status(const char *msg)
{
	FILE *f = std::fopen((g_dir + "capture-status.txt").c_str(), "a");
	if (f) {
		std::fprintf(f, "%s\n", msg);
		std::fclose(f);
	}
}

static DWORD WINAPI Worker(void *)
{
	HMODULE rd = GetModuleHandleA("renderdoc.dll");
	if (!rd) {
		Status("renderdoc.dll is not loaded in this process - launch it from RenderDoc first");
		return 0;
	}
	auto get = (pGetAPI)GetProcAddress(rd, "RENDERDOC_GetAPI");
	RdocApi *api = nullptr;
	if (!get || !get(10102, (void **)&api) || !api) {
		Status("RENDERDOC_GetAPI failed");
		return 0;
	}
	std::string tmpl = g_dir + "ovrserver";
	api->SetCaptureFilePathTemplate(tmpl.c_str());
	Status("helper ready - create the file 'capture.now' next to this DLL to capture");
	std::string trig = g_dir + "capture.now";
	for (;;) {
		if (GetFileAttributesA(trig.c_str()) != INVALID_FILE_ATTRIBUTES) {
			DeleteFileA(trig.c_str());
			api->StartFrameCapture(nullptr, nullptr);
			Sleep(50); // ~4 headset frames at 80 Hz
			unsigned ok = api->EndFrameCapture(nullptr, nullptr);
			char buf[1024];
			unsigned n = api->GetNumCaptures(), len = sizeof(buf);
			unsigned long long ts = 0;
			if (n && api->GetCapture(n - 1, buf, &len, &ts))
				Status((std::string(ok ? "captured: " : "capture may have failed, last file: ") + buf).c_str());
			else
				Status(ok ? "captured (no file name reported)" : "capture failed");
		}
		Sleep(100);
	}
}

BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID)
{
	if (reason == DLL_PROCESS_ATTACH) {
		char path[MAX_PATH];
		GetModuleFileNameA(h, path, MAX_PATH);
		g_dir = path;
		g_dir = g_dir.substr(0, g_dir.find_last_of("\\/") + 1);
		DisableThreadLibraryCalls(h);
		CreateThread(nullptr, 0, Worker, nullptr, 0, nullptr);
	}
	return TRUE;
}
