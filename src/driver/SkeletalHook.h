#pragma once

#include "DriverInputVTable.h"

#include <cstdint>

class ServerTrackedDeviceProvider;

namespace spacecal::skeletal_hook {

	void Init(ServerTrackedDeviceProvider* driver);
	void Shutdown();
	void MarkFingersNeedReseed(uint16_t fingerBits);
	bool TryInstallPublicHooks(void* iface, DriverInputInterface input = kDriverInput003);

}
