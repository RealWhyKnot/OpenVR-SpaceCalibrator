#include "BuildId.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

extern "C" __declspec(dllexport) const char SpaceCalibratorBuildMarker[] = "SPACECAL_BUILD_ID=" SPACECAL_BUILD_ID;

BOOL APIENTRY DllMain(HMODULE hModule, DWORD ul_reason_for_call, LPVOID lpReserved)
{
	(void)lpReserved;
	if (ul_reason_for_call == DLL_PROCESS_ATTACH) {
		DisableThreadLibraryCalls(hModule);
	}
	return TRUE;
}
