#pragma once

#include "DriverInputVTable.h"
#include "Hooking.h"

#include <cstdint>

class ServerTrackedDeviceProvider;

namespace spacecal::skeletal_hook {

	void Init(ServerTrackedDeviceProvider* driver);
	void Shutdown();
	void MarkFingersNeedReseed(uint16_t fingerBits);
	void SetFixedStepSecondsForTest(double dtSeconds);
	std::array<method_hooks::Patch, 2> PublicHookPatches(DriverInputInterface input);
	bool TryInstallPublicHooks(void* iface, DriverInputInterface input = kDriverInput003);

}
