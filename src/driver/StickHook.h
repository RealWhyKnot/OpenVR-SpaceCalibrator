#pragma once

#include "Protocol.h"
#include "DriverInputVTable.h"

namespace spacecal::stick_hook {

	void Init();
	void Shutdown();
	void SetConfig(const protocol::StickSmoothingConfig& config);
	bool TryInstallPublicHooks(void* iface, size_t requiredSlots = kDriverInput003.requiredSlots);
	void Pump();

}
