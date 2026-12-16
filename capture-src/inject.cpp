// Loads capture_helper.dll into a running process (by PID) so it can ask RenderDoc -
// already loaded in that process because RenderDoc launched it - to capture a stretch
// of GPU work. Used to observe what OVRServer sends to the headset. Observation only.
//   inject_capture.exe <pid> <full path to capture_helper.dll>
#include <windows.h>
#include <cstdio>
#include <string>

int wmain(int argc, wchar_t **argv)
{
	if (argc < 3) {
		std::printf("usage: inject_capture <pid> <helper dll path>\n");
		return 1;
	}
	DWORD pid = (DWORD)_wtoi(argv[1]);
	std::wstring dll = argv[2];
	HANDLE p = OpenProcess(PROCESS_CREATE_THREAD | PROCESS_QUERY_INFORMATION | PROCESS_VM_OPERATION |
	                           PROCESS_VM_WRITE | PROCESS_VM_READ,
	                       FALSE, pid);
	if (!p) {
		std::printf("OpenProcess(%lu) failed: %lu (run as administrator?)\n", pid, GetLastError());
		return 1;
	}
	size_t bytes = (dll.size() + 1) * sizeof(wchar_t);
	void *mem = VirtualAllocEx(p, nullptr, bytes, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
	if (!mem || !WriteProcessMemory(p, mem, dll.c_str(), bytes, nullptr)) {
		std::printf("could not write into the process: %lu\n", GetLastError());
		return 1;
	}
	auto load = (LPTHREAD_START_ROUTINE)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "LoadLibraryW");
	HANDLE t = CreateRemoteThread(p, nullptr, 0, load, mem, 0, nullptr);
	if (!t) {
		std::printf("CreateRemoteThread failed: %lu\n", GetLastError());
		return 1;
	}
	WaitForSingleObject(t, 10000);
	DWORD code = 0;
	GetExitCodeThread(t, &code);
	std::printf(code ? "helper loaded\n" : "helper did NOT load (LoadLibrary returned 0)\n");
	CloseHandle(t);
	VirtualFreeEx(p, mem, 0, MEM_RELEASE);
	CloseHandle(p);
	return code ? 0 : 1;
}
