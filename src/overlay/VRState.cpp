#include "stdafx.h"
#include "VRState.h"
#include "TrackingSystemFixups.h"

#include <chrono>

namespace {
	VRState gCachedState;
	bool gCacheValid = false;
	std::chrono::steady_clock::time_point gCachedAt{};
	vr::IVRSystem* gCachedSystem = nullptr;
}

VRState VRState::Load()
{
	VRState state;
	if (!vr::VRSystem()) return state;
	auto& trackingSystems = state.trackingSystems;

	char buffer[vr::k_unMaxPropertyStringSize] = {};

	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id) {
		vr::ETrackedPropertyError err = vr::TrackedProp_Success;
		auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
		if (deviceClass == vr::TrackedDeviceClass_Invalid) continue;

		if (deviceClass != vr::TrackedDeviceClass_TrackingReference) {
			vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, vr::k_unMaxPropertyStringSize,
			                                               &err);

			if (err == vr::TrackedProp_Success) {
				std::string system(buffer);

				ApplyTrackingSystemFixups(id, deviceClass, system);

				auto existing = std::find(trackingSystems.begin(), trackingSystems.end(), system);
				if (existing != trackingSystems.end()) {
					if (deviceClass == vr::TrackedDeviceClass_HMD) {
						trackingSystems.erase(existing);
						trackingSystems.insert(trackingSystems.begin(), system);
					}
				}
				else {
					trackingSystems.push_back(system);
				}

				VRDevice device;
				device.id = id;
				device.connected = vr::VRSystem()->IsTrackedDeviceConnected(id);
				device.deviceClass = deviceClass;
				device.trackingSystem = system;

				vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_ModelNumber_String, buffer, vr::k_unMaxPropertyStringSize,
				                                               &err);
				if (err == vr::TrackedProp_Success) device.model = buffer;

				vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, buffer, vr::k_unMaxPropertyStringSize,
				                                               &err);
				if (err == vr::TrackedProp_Success) device.serial = buffer;

				device.controllerRole =
				    (vr::ETrackedControllerRole)vr::VRSystem()->GetInt32TrackedDeviceProperty(id, vr::Prop_ControllerRoleHint_Int32, &err);

				state.devices.push_back(device);
			}
			else {
				printf("failed to get tracking system name for id %d\n", id);
			}
		}
	}

	return state;
}

const VRState& VRState::LoadCached(double maxAgeMs, bool forceRefresh)
{
	vr::IVRSystem* system = vr::VRSystem();
	const auto now = std::chrono::steady_clock::now();
	const double ageMs = gCacheValid ? std::chrono::duration<double, std::milli>(now - gCachedAt).count() : maxAgeMs + 1.0;
	if (forceRefresh || !gCacheValid || system != gCachedSystem || ageMs < 0.0 || ageMs >= maxAgeMs) {
		gCachedState = Load();
		gCacheValid = true;
		gCachedAt = now;
		gCachedSystem = system;
	}
	return gCachedState;
}

void VRState::InvalidateCache()
{
	gCacheValid = false;
	gCachedSystem = nullptr;
}
