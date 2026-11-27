#pragma once

#include <cstddef>
#include <cstring>

namespace spacecal {

	struct DriverInputInterface
	{
		size_t requiredSlots;
		bool legacySkeleton = false;
	};

	inline constexpr DriverInputInterface kDriverInput003{7};

	inline DriverInputInterface DriverInputInterfaceFor(const char* version)
	{
		if (std::strcmp(version, "IVRDriverInput_002") == 0) return {7, true};
		if (std::strcmp(version, "IVRDriverInput_003") == 0) return kDriverInput003;
		if (std::strcmp(version, "IVRDriverInput_004") == 0) return {9};
		return {};
	}

}
