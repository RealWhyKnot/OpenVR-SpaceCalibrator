#include "stdafx.h"
#include "VRSession.h"
#include "Calibration.h"
#include "DriverConflictState.h"
#include "Constants.h"
#include "ProcessWatch.h"

#include <cstdio>
#include <format>
#include <iostream>
#include <stdexcept>
#include <string>

VRSessionState VRSess;

static spacecal::ProcessWatch vrServerWatch(L"vrserver.exe");

bool IsVRServerRunning()
{
	return spacecal::FindProcessId(L"vrserver.exe") != 0;
}

static void CheckInterfaceVersions()
{
	if (!vr::VR_IsInterfaceVersionValid(vr::IVRSystem_Version)) {
		throw std::runtime_error("OpenVR error: Outdated IVRSystem_Version");
	}
	else if (!vr::VR_IsInterfaceVersionValid(vr::IVRSettings_Version)) {
		throw std::runtime_error("OpenVR error: Outdated IVRSettings_Version");
	}
	else if (!vr::VR_IsInterfaceVersionValid(vr::IVROverlay_Version)) {
		throw std::runtime_error("OpenVR error: Outdated IVROverlay_Version");
	}
}

void VRSessionTick(double time)
{
	if (VRSess.state != VRConnectionState::Disconnected && time >= VRSess.nextServerCheckTime) {
		VRSess.nextServerCheckTime = time + 2.0;
		if (!vrServerWatch.Running()) {
			VRSessionHandleLost(time);
			return;
		}
	}

	switch (VRSess.state) {
		case VRConnectionState::Disconnected: {
			if (time < VRSess.nextAttemptTime) return;
			if (!IsVRServerRunning()) {
				VRSess.lastInitError = vr::VRInitError_Init_NoServerForBackgroundApp;
				VRSess.statusText.clear();
				VRSess.nextAttemptTime = time + 5.0;
				return;
			}
			auto initError = vr::VRInitError_None;
			vr::VR_Init(&initError, vr::VRApplication_Overlay);
			if (initError != vr::VRInitError_None) {
				VRSess.lastInitError = initError;
				VRSess.statusText = vr::VR_GetVRInitErrorAsEnglishDescription(initError);
				VRSess.nextAttemptTime = time + 5.0;
				return;
			}
			VRSess.lastInitError = vr::VRInitError_None;
			VRSess.state = VRConnectionState::Connecting;
			VRSess.nextAttemptTime = 0.0;
			[[fallthrough]];
		}
		case VRConnectionState::Connecting: {
			if (time < VRSess.nextAttemptTime) return;
			try {
				CheckInterfaceVersions();
				ActivateMultipleDrivers();
				VerifySetupCorrect();
				TryCreateVROverlay();
			}
			catch (const std::runtime_error& e) {
				VRSess.statusText = e.what();
				VRSess.nextAttemptTime = time + 5.0;
				return;
			}
			std::string driverError;
			if (!TryConnectDriver(driverError)) {
				DriverConflictCtx.Refresh(LastDriverHandshake(), LoadedDriverBuildId());
				const bool notLoaded = LastDriverHandshake() == spacecal::HandshakeOutcome::Unavailable;
				if (notLoaded && !VRSess.driverNotLoaded) {
					std::cerr << "driver not answering: " << driverError << "\n";
				}
				VRSess.driverNotLoaded = notLoaded;
				VRSess.statusText = driverError;
				VRSess.nextAttemptTime = time + 2.0;
				return;
			}
			VRSess.driverNotLoaded = false;
			DriverConflictCtx.Refresh(LastDriverHandshake(), LoadedDriverBuildId());
			DriverConflictCtx.QueueRegisterOwn();
			VRSess.statusText.clear();
			VRSess.state = VRConnectionState::Connected;
			return;
		}
		case VRConnectionState::Connected: return;
	}
}

void VRSessionHandleLost(double time)
{
	std::cerr << "steamvr closed, exiting\n";
	DisconnectDriver();
	if (vr::VRSystem()) vr::VR_Shutdown();
	VRSess.overlayMainHandle = 0;
	VRSess.overlayThumbnailHandle = 0;
	VRSess.state = VRConnectionState::Disconnected;
	VRSess.driverNotLoaded = false;
	VRSess.quitRequested = true;
	vrServerWatch.Release();
}

void VRSessionDriverLost(double time, const std::string& why)
{
	DisconnectDriver();
	VRSess.state = VRConnectionState::Connecting;
	VRSess.nextAttemptTime = time + 2.0;
	VRSess.statusText = why;
}

void ActivateMultipleDrivers()
{
	vr::EVRSettingsError vrSettingsError;
	bool enabled = vr::VRSettings()->GetBool(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool, &vrSettingsError);

	if (vrSettingsError != vr::VRSettingsError_None) {
		std::string err = "Could not read \"" + std::string(vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool) +
		                  "\" setting: " + vr::VRSettings()->GetSettingsErrorNameFromEnum(vrSettingsError);

		throw std::runtime_error(err);
	}

	if (!enabled) {
		vr::VRSettings()->SetBool(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool, true, &vrSettingsError);
		if (vrSettingsError != vr::VRSettingsError_None) {
			std::string err = "Could not set \"" + std::string(vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool) +
			                  "\" setting: " + vr::VRSettings()->GetSettingsErrorNameFromEnum(vrSettingsError);

			throw std::runtime_error(err);
		}

		std::cerr << "Enabled \"" << vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool << "\" setting" << '\n';
	}
	else {
		std::cerr << "\"" << vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool << "\" setting previously enabled" << '\n';
	}
}

void TryCreateVROverlay()
{
	if (VRSess.overlayMainHandle || !vr::VROverlay()) return;

	vr::VROverlayError error = vr::VROverlay()->CreateDashboardOverlay(OPENVR_APPLICATION_KEY, "Space Calibrator",
	                                                                   &VRSess.overlayMainHandle, &VRSess.overlayThumbnailHandle);

	if (error == vr::VROverlayError_KeyInUse) {
		throw std::runtime_error("Another instance of Space Calibrator is already running");
	}
	else if (error != vr::VROverlayError_None) {
		throw std::runtime_error("Error creating VR overlay: " + std::string(vr::VROverlay()->GetOverlayErrorNameFromEnum(error)));
	}

	vr::VROverlay()->SetOverlayWidthInMeters(VRSess.overlayMainHandle, 3.0f);
	vr::VROverlay()->SetOverlayInputMethod(VRSess.overlayMainHandle, vr::VROverlayInputMethod_Mouse);
	vr::VROverlay()->SetOverlayFlag(VRSess.overlayMainHandle, vr::VROverlayFlags_SendVRDiscreteScrollEvents, true);

	std::string iconPath = AppCwd();
	iconPath += "\\icon.png";
	vr::VROverlay()->SetOverlayFromFile(VRSess.overlayThumbnailHandle, iconPath.c_str());
}

void VerifySetupCorrect()
{
	if (vr::VRApplications()->IsApplicationInstalled(STEAM_OPENVR_APPLICATION_KEY) &&
	    vr::VRApplications()->GetApplicationAutoLaunch(STEAM_OPENVR_APPLICATION_KEY)) {
		std::cout << "Disabling autolaunch of the Steam copy of Space Calibrator\n";
		vr::VRApplications()->SetApplicationAutoLaunch(STEAM_OPENVR_APPLICATION_KEY, false);
	}

	if (!vr::VRApplications()->IsApplicationInstalled(OPENVR_APPLICATION_KEY)) {
		std::string manifestPath = std::format("{}\\{}", AppCwd(), "manifest.vrmanifest");
		std::cout << "Adding manifest path: " << manifestPath << '\n';
		auto vrAppErr = vr::VRApplications()->AddApplicationManifest(manifestPath.c_str());
		if (vrAppErr != vr::VRApplicationError_None) {
			fprintf(stderr, "Failed to add manifest: %s\n", vr::VRApplications()->GetApplicationsErrorNameFromEnum(vrAppErr));
		}
		else {
			vr::VRApplications()->SetApplicationAutoLaunch(OPENVR_APPLICATION_KEY, true);
		}
	}
	else {
		std::cout << "Space Calibrator already registered with SteamVR. Skipping..." << '\n';
	}

	if (vr::VRApplications()->IsApplicationInstalled(LEGACY_OPENVR_APPLICATION_KEY)) {
		std::cout << "Found a legacy version of Space Calibrator..." << '\n';
		vr::EVRApplicationError appErr = vr::EVRApplicationError::VRApplicationError_None;
		const uint32_t needed = vr::VRApplications()->GetApplicationPropertyString(
		    LEGACY_OPENVR_APPLICATION_KEY, vr::VRApplicationProperty_BinaryPath_String, nullptr, 0, &appErr);
		constexpr uint32_t kMaxLegacyPathBytes = 32768;
		if ((appErr != vr::VRApplicationError_None && appErr != vr::VRApplicationError_BufferTooSmall) || needed == 0 ||
		    needed > kMaxLegacyPathBytes) {
			std::cout << "Failed to get binary path of " << LEGACY_OPENVR_APPLICATION_KEY << '\n';
			return;
		}
		std::string binaryPath(needed, '\0');
		appErr = vr::EVRApplicationError::VRApplicationError_None;
		const uint32_t written = vr::VRApplications()->GetApplicationPropertyString(
		    LEGACY_OPENVR_APPLICATION_KEY, vr::VRApplicationProperty_BinaryPath_String, binaryPath.data(), needed, &appErr);
		if (appErr != vr::VRApplicationError_None || written == 0) {
			std::cout << "Failed to get binary path of " << LEGACY_OPENVR_APPLICATION_KEY << '\n';
			return;
		}
		const size_t nul = binaryPath.find('\0');
		if (nul != std::string::npos) {
			binaryPath.resize(nul);
		}
		const std::string manifestPath = spacecal::BuildLegacyManifestPath(binaryPath);
		if (manifestPath.empty()) {
			return;
		}

		appErr = vr::VRApplications()->RemoveApplicationManifest(manifestPath.c_str());
		if (appErr != vr::VRApplicationError_None) {
			std::cout << "Failed to remove legacy application manifest. You may have duplicate entries in the overlays list." << '\n';
		}
	}
}
