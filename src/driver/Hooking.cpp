#include "Hooking.h"
#include "Logging.h"

#include <algorithm>
#include <mutex>
#include <vector>

namespace spacecal::method_hooks {

	using ProtectMemory = decltype(&VirtualProtect);

	namespace {

		struct Binding
		{
			void* original;
			void* detour;
			decltype(Patch::bind) bind;
			decltype(Patch::release) release;
		};

		std::mutex installMutex;
		std::vector<Binding> bindings;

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

		bool PinDriver()
		{
			static const bool pinned = PinModule(reinterpret_cast<void*>(&PinDriver));
			return pinned;
		}

		void* Bind(void* original, const Patch& patch)
		{
			for (const auto& binding : bindings) {
				if (binding.original == original && binding.bind == patch.bind) return binding.detour;
			}
			if (!PinDriver() || !PinModule(original)) return nullptr;
			auto* detour = patch.bind(original);
			if (detour) bindings.push_back({original, detour, patch.bind, patch.release});
			return detour;
		}

		struct SlotWrite
		{
			void* previousValue;
			DWORD pendingProtection;
		};

		bool RestoreProtection(ProtectMemory protect, void** slot, DWORD protection)
		{
			DWORD previous = 0;
			if (protect(slot, sizeof(*slot), protection, &previous)) return true;
			LOG("Could not restore OpenVR vtable page protection (error %lu)", GetLastError());
			return false;
		}

		SlotWrite ReplaceSlot(ProtectMemory protect, void** slot, void* expected, void* replacement, DWORD restoreProtection = 0)
		{
			DWORD previous = 0;
			if (!protect(slot, sizeof(*slot), PAGE_READWRITE, &previous)) return {nullptr, restoreProtection};

			const auto previousValue = InterlockedCompareExchangePointer(slot, replacement, expected);
			const DWORD targetProtection = restoreProtection ? restoreProtection : previous;
			return {previousValue, RestoreProtection(protect, slot, targetProtection) ? 0 : targetProtection};
		}

		bool RollbackSlot(ProtectMemory protect, void** slot, void* original, void* detour, SlotWrite write)
		{
			bool removed = true;
			DWORD pendingProtection = write.pendingProtection;
			if (write.previousValue == original) {
				const auto rollback = ReplaceSlot(protect, slot, detour, original, pendingProtection);
				pendingProtection = rollback.pendingProtection;
				void* current = nullptr;
				removed = rollback.previousValue == detour || (SafeRead(slot, &current, sizeof(current)) && current != detour);
				if (!removed) LOG("%s", "Could not roll back OpenVR vtable slot");
			}
			if (pendingProtection) RestoreProtection(protect, slot, pendingProtection);
			return removed;
		}

	}

	bool Install(void* object, size_t requiredSlots, std::span<const Patch> patches, ProtectMemory protect)
	{
		std::array<void*, 12> entries{};
		std::array<void*, 12> replacements{};
		void** table = nullptr;
		std::lock_guard lock(installMutex);
		if (!object || !requiredSlots || requiredSlots > entries.size() || !SafeRead(object, &table, sizeof(table)) ||
		    reinterpret_cast<uintptr_t>(table) % alignof(void*) != 0 || !SafeRead(table, entries.data(), requiredSlots * sizeof(void*)))
			return false;

		const auto previousBindingCount = bindings.size();
		bindings.reserve(previousBindingCount + requiredSlots);
		std::array<void*, entries.size()> survivingDetours{};
		const auto abortInstall = [&] {
			const auto firstNew = bindings.begin() + previousBindingCount;
			const auto released = std::remove_if(firstNew, bindings.end(), [&](const Binding& binding) {
				if (std::find(survivingDetours.begin(), survivingDetours.end(), binding.detour) != survivingDetours.end()) return false;
				binding.release(binding.detour);
				return true;
			});
			bindings.erase(released, bindings.end());
			return false;
		};

		bool checkedTable = false;
		for (const auto& patch : patches) {
			if (patch.slot >= requiredSlots || replacements[patch.slot]) return abortInstall();
			void* const original = entries[patch.slot];
			const auto bound =
			    std::find_if(bindings.begin(), bindings.end(), [original](const Binding& binding) { return binding.detour == original; });
			if (bound != bindings.end()) {
				if (bound->bind != patch.bind) return abortInstall();
				replacements[patch.slot] = original;
				continue;
			}
			if (!checkedTable && !std::all_of(entries.begin(), entries.begin() + requiredSlots, &Executable)) return abortInstall();
			checkedTable = true;
			replacements[patch.slot] = Bind(original, patch);
			if (!replacements[patch.slot]) return abortInstall();
		}
		std::array<size_t, 12> changedSlots{};
		size_t changedCount = 0;
		for (const auto& patch : patches) {
			const auto slot = patch.slot;
			if (replacements[slot] == entries[slot]) continue;
			const auto write = ReplaceSlot(protect, table + slot, entries[slot], replacements[slot]);
			if (write.previousValue != entries[slot] || write.pendingProtection) {
				if (!RollbackSlot(protect, table + slot, entries[slot], replacements[slot], write))
					survivingDetours[slot] = replacements[slot];
				while (changedCount > 0) {
					const auto changed = changedSlots[--changedCount];
					if (!RollbackSlot(protect, table + changed, entries[changed], replacements[changed], {entries[changed], 0}))
						survivingDetours[changed] = replacements[changed];
				}
				return abortInstall();
			}
			changedSlots[changedCount++] = slot;
		}
		return true;
	}

}
