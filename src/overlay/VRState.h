#pragma once

#include <string>
#include <vector>
#include <openvr.h>

#include "TrackingSystemFixups.h"

struct KnownDevice
{
	std::string trackingSystem;
	std::string model;
	std::string serial;
	vr::TrackedDeviceClass deviceClass = vr::TrackedDeviceClass_Invalid;
};

struct VRDevice
{
	int id = -1;
	vr::TrackedDeviceClass deviceClass = vr::TrackedDeviceClass::TrackedDeviceClass_Invalid;
	std::string model = "";
	std::string serial = "";
	std::string trackingSystem = "";
	bool connected = true;
	bool operator==(const VRDevice&) const = default;
	vr::ETrackedControllerRole controllerRole = vr::ETrackedControllerRole::TrackedControllerRole_Invalid;
};

struct VRState
{
	std::vector<std::string> trackingSystems;
	std::vector<VRDevice> devices;

	[[nodiscard]] int FindDevice(const std::string& trackingSystem, const std::string& model, const std::string& serial) const
	{
		if (trackingSystem.empty() || (model.empty() && serial.empty())) return -1;
		for (const auto& device : devices) {
			if (device.connected && device.trackingSystem == trackingSystem &&
			    (!serial.empty() ? device.serial == serial : device.model == model))
				return device.id;
		}
		return -1;
	}

	void DropIgnoredTrackingSystems()
	{
		std::erase_if(trackingSystems, [](const std::string& system) { return IsIgnoredTrackingSystem(system); });
		std::erase_if(devices, [](const VRDevice& device) { return IsIgnoredTrackingSystem(device.trackingSystem); });
	}

	static VRState Load();
	static const VRState& LoadCached(double maxAgeMs = 150.0, bool forceRefresh = false);
	static void InvalidateCache();
};