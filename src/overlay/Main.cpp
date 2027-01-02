#include "stdafx.h"
#include "AppWindow.h"
#include "BuildId.h"
#include "Calibration.h"
#include "CommandLine.h"
#include "Configuration.h"
#include "Constants.h"
#include "DriverConflictState.h"
#include "LegacyInstall.h"
#include "OverlayApp.h"
#include "Updater.h"
#include "VRSession.h"
#include "Version.h"
#include "basestations/BaseStationsController.h"

#include <GLFW/glfw3.h>
#include <openvr.h>
#include "CalibrationMetrics.h"
#include <direct.h>

#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

#pragma comment(linker, "\"/manifestdependency:type='win32' \
name='Microsoft.Windows.Common-Controls' version='6.0.0.0' \
processorArchitecture='*' publicKeyToken='6595b64144ccf1df' language='*'\"")

extern "C" __declspec(dllexport) DWORD NvOptimusEnablement = 0x00000001;
extern "C" __declspec(dllexport) DWORD AmdPowerXpressRequestHighPerformance = 0x00000001;

static char cwd[MAX_PATH];

const char* AppCwd()
{
	return cwd;
}

static HANDLE hSteamMutex = INVALID_HANDLE_VALUE;
static HANDLE hAppMutex = INVALID_HANDLE_VALUE;

int APIENTRY wWinMain(_In_ HINSTANCE hInstance, _In_opt_ HINSTANCE hPrevInstance, _In_ LPWSTR lpCmdLine, _In_ int nCmdShow)
{
	if (_getcwd(cwd, MAX_PATH) == nullptr) {
		const DWORD len = GetModuleFileNameA(nullptr, cwd, MAX_PATH);
		if (len > 0 && len < MAX_PATH) {
			if (char* slash = strrchr(cwd, '\\')) *slash = '\0';
		}
		else {
			cwd[0] = '\0';
		}
	}
	HandleCommandLine(lpCmdLine);
	const auto lifecycle = [](std::string_view message) {
		Metrics::WriteDiagnosticEvent(Metrics::DiagnosticKind::Lifecycle,
		                              std::string(message) + ", pid " + std::to_string(GetCurrentProcessId()));
	};
	lifecycle("Overlay started, build " SPACECAL_BUILD_ID ", version " SPACECAL_VERSION_STRING " (" SPACECAL_CHANNEL ")");

#ifdef DEBUG_LOGS
	CreateConsole();
#endif

	if (!InitGlfw()) {
		lifecycle("Overlay startup failed during GLFW initialization");
		MessageBox(nullptr, L"Failed to initialize GLFW", L"", 0);
		return 0;
	}

	struct TeardownGuard
	{
		~TeardownGuard()
		{
			UpdaterCtx.Shutdown();
			spacecal::basestations::BaseStationsController::Get().Shutdown();
			DisconnectDriver();
			if (vr::VRSystem()) vr::VR_Shutdown();
			DestroyGLFWResources();
			if (AppWindow.window) {
				glfwDestroyWindow(AppWindow.window);
				AppWindow.window = nullptr;
			}
			glfwTerminate();
			if (hSteamMutex != INVALID_HANDLE_VALUE && hSteamMutex != nullptr) {
				CloseHandle(hSteamMutex);
				hSteamMutex = INVALID_HANDLE_VALUE;
			}
			if (hAppMutex != INVALID_HANDLE_VALUE && hAppMutex != nullptr) {
				CloseHandle(hAppMutex);
				hAppMutex = INVALID_HANDLE_VALUE;
			}
		}
	} teardown;

	hAppMutex = CreateMutexA(NULL, FALSE, APP_MUTEX_KEY);
	const DWORD appMutexError = GetLastError();
	if ((hAppMutex != nullptr && appMutexError == ERROR_ALREADY_EXISTS) || (hAppMutex == nullptr && appMutexError == ERROR_ACCESS_DENIED)) {
		if (hAppMutex != nullptr) {
			CloseHandle(hAppMutex);
			hAppMutex = INVALID_HANDLE_VALUE;
		}
		lifecycle("Overlay startup skipped because another instance is running");
		MessageBox(nullptr, L"Space Calibrator is already running.", L"Space Calibrator", 0);
		return 0;
	}
	if (hAppMutex == nullptr) {
		hAppMutex = INVALID_HANDLE_VALUE;
	}

	char steamAppId[256] = {};
	DWORD result = GetEnvironmentVariableA("SteamAppId", steamAppId, sizeof(steamAppId));
	if (result > 0 && steamAppId != nullptr) {
		if (strcmp(SPACE_CALIBRATOR_STEAM_APP_ID, steamAppId) == 0 || strcmp(STEAMVR_STEAM_APP_ID, steamAppId) == 0) {
			hSteamMutex = CreateMutexA(NULL, FALSE, STEAM_MUTEX_KEY);
			const DWORD steamMutexError = GetLastError();
			if ((hSteamMutex != nullptr && steamMutexError == ERROR_ALREADY_EXISTS) ||
			    (hSteamMutex == nullptr && steamMutexError == ERROR_ACCESS_DENIED)) {
				if (hSteamMutex != nullptr) {
					CloseHandle(hSteamMutex);
					hSteamMutex = INVALID_HANDLE_VALUE;
				}
				lifecycle("Overlay startup skipped because the Steam instance is running");
				return 0;
			}
			if (hSteamMutex == nullptr) {
				hSteamMutex = INVALID_HANDLE_VALUE;
			}
		}
	}

	try {
		CheckLegacyCleanup();
		DriverConflictCtx.Refresh(spacecal::HandshakeOutcome::Unavailable, {});
		CreateGLFWWindow(IsVRServerRunning());
		LoadProfile(CalCtx);
		LoadUpdateSettings(UpdaterCtx.settings);
		UpdaterCtx.LoadLastRunNote();
		if (UpdaterCtx.settings.checkOnStartup) {
			UpdaterCtx.StartCheck(false);
		}
		{
			auto& baseStations = spacecal::basestations::BaseStationsController::Get();
			if (baseStations.Settings().automation.powerManagement) {
				baseStations.EnsureStarted();
			}
		}
		RunLoop();
		lifecycle("Overlay exiting normally");
	}
	catch (const std::runtime_error& e) {
		lifecycle("Overlay exiting after a runtime error");
		std::cerr << "Runtime error: " << e.what() << '\n';
		wchar_t message[1024];
		swprintf(message, 1024, L"%hs", e.what());
		MessageBox(nullptr, message, L"Runtime Error", 0);
	}

	return 0;
}
