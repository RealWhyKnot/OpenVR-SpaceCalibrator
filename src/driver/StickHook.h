#pragma once

#include "Protocol.h"
#include "DriverInputVTable.h"
#include "Hooking.h"

namespace spacecal::stick_hook {

	void Init();
	void Shutdown();
	void SetConfig(const protocol::StickSmoothingConfig& config);
	std::array<method_hooks::Patch, 2> PublicHookPatches();
	bool TryInstallPublicHooks(void* iface, size_t requiredSlots = kDriverInput003.requiredSlots);
	void Pump();

}
