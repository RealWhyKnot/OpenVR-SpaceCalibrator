#pragma once

#include <openvr.h>
#include <string>

enum class VRConnectionState
{
	Disconnected,
	Connecting,
	Connected,
};

struct VRSessionState
{
	VRConnectionState state = VRConnectionState::Disconnected;
	vr::VROverlayHandle_t overlayMainHandle = 0;
	vr::VROverlayHandle_t overlayThumbnailHandle = 0;
	vr::EVRInitError lastInitError = vr::VRInitError_None;
	std::string statusText;
	double nextAttemptTime = 0.0;
	double nextServerCheckTime = 0.0;
	bool quitRequested = false;
	bool driverNotLoaded = false;
};

extern VRSessionState VRSess;

inline std::string OpenVRRuntimePath()
{
	char path[32768] = {};
	uint32_t required = 0;
	if (!vr::VR_GetRuntimePath(path, sizeof path, &required) || required < 2 || required > sizeof path || path[required - 1] != '\0')
		return {};
	return path;
}

bool IsVRServerRunning();
void VRSessionTick(double time);
void VRSessionHandleLost(double time);
void VRSessionDriverLost(double time, const std::string& why);
void ActivateMultipleDrivers();
void VerifySetupCorrect();
void TryCreateVROverlay();
