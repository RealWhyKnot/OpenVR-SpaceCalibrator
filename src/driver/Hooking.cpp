#include "Hooking.h"
#include "Logging.h"

#include <MinHook.h>

#include <algorithm>
#include <mutex>
#include <vector>

namespace spacecal::method_hooks {

	namespace {

		struct Target
		{
			void* address;
			decltype(Patch::create) create;
			bool enabled = false;
		};

		std::mutex installMutex;
		std::vector<Target> targets;

		bool SafeRead(const void* address, void* out, size_t size)
		{
			return ReadProcessMemory(GetCurrentProcess(), address, out, size, nullptr) != FALSE;
		}

		bool Executable(void* address)
		{
			MEMORY_BASIC_INFORMATION info{};
			constexpr DWORD execute = PAGE_EXECUTE | PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE | PAGE_EXECUTE_WRITECOPY;
			return VirtualQuery(address, &info, sizeof(info)) && info.State == MEM_COMMIT && (info.Protect & execute) &&
			       !(info.Protect & PAGE_GUARD);
		}

		bool PinModule(void* address)
		{
			HMODULE module = nullptr;
			return GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_PIN | GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
			                          reinterpret_cast<LPCWSTR>(address), &module) != FALSE;
		}

		bool CheckStatus(const char* operation, MH_STATUS status)
		{
			if (status == MH_OK) return true;
			static MH_STATUS lastFailure = MH_OK;
			if (lastFailure != status) {
				LOG("Could not %s for OpenVR method hooks (%s)", operation, MH_StatusToString(status));
				lastFailure = status;
			}
			return false;
		}

		bool Initialize()
		{
			static bool initialized = false;
			if (initialized) return true;
			if (!PinModule(reinterpret_cast<void*>(&Initialize))) {
				LOG("Could not pin the driver module for method hooks (error %lu)", GetLastError());
				return false;
			}
			const auto status = MH_Initialize();
			initialized = status == MH_ERROR_ALREADY_INITIALIZED || CheckStatus("initialize MinHook", status);
			return initialized;
		}

		auto FindTarget(void* address)
		{
			return std::find_if(targets.begin(), targets.end(), [address](const Target& target) { return target.address == address; });
		}

		bool Enable(void* address, const Patch& patch)
		{
			auto target = FindTarget(address);
			if (target == targets.end()) {
				targets.reserve(targets.size() + 1);
				if (!patch.create(address)) return false;
				targets.push_back({address, patch.create});
				target = targets.end() - 1;
			}
			if (target->enabled) return true;
			const auto status = MH_EnableHook(address);
			target->enabled = status == MH_ERROR_ENABLED || CheckStatus("enable a hook", status);
			return target->enabled;
		}

	}

	bool CreateTrampoline(void* target, void* detour, void** trampoline)
	{
		if (!PinModule(target)) return false;
		return CheckStatus("create a trampoline", MH_CreateHook(target, detour, trampoline));
	}

	bool Install(void* object, size_t requiredSlots, std::initializer_list<Patch> patches)
	{
		std::array<void*, 12> entries{};
		void** table = nullptr;
		if (!object || requiredSlots > entries.size() || !SafeRead(object, &table, sizeof(table)) ||
		    !SafeRead(table, entries.data(), requiredSlots * sizeof(void*)))
			return false;

		std::lock_guard lock(installMutex);
		bool installed = true;
		for (const auto& patch : patches) {
			if (patch.slot >= requiredSlots) return false;
			void* const address = entries[patch.slot];
			if (std::count(entries.begin(), entries.begin() + requiredSlots, address) != 1) return false;
			const auto target = FindTarget(address);
			if (target != targets.end() && target->create != patch.create) return false;
			installed &= target != targets.end() && target->enabled;
		}
		if (installed) return true;

		if (!std::all_of(entries.begin(), entries.begin() + requiredSlots, &Executable) || !Initialize()) return false;
		return std::all_of(patches.begin(), patches.end(), [&](const Patch& patch) { return Enable(entries[patch.slot], patch); });
	}

}
