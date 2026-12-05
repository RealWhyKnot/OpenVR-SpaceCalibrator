#include "Hooking.h"
#include "Logging.h"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <vector>

namespace spacecal::method_hooks {

	using ProtectMemory = decltype(&VirtualProtect);

	namespace {

#if defined(_M_X64)
		struct ObjectLocator
		{
			uint32_t signature, offset, constructorOffset, type, hierarchy, self;
		};

		struct ClassHierarchy
		{
			uint32_t signature, attributes, baseCount, bases;
		};

		struct BaseClass
		{
			uint32_t type, descendants;
			int32_t offset, virtualBase, virtualDisplacement;
		};

		struct Image
		{
			const uint8_t* base;
			const IMAGE_SECTION_HEADER* sections;
			size_t sectionCount;
			size_t size;

			template <class T> const T* Read(uintptr_t rva, size_t count = 1) const
			{
				if (rva >= size || count > (size - rva) / sizeof(T)) return nullptr;
				const size_t bytes = count * sizeof(T);
				for (size_t i = 0; i < sectionCount; ++i) {
					const auto& section = sections[i];
					const uintptr_t first = section.VirtualAddress;
					const size_t length = section.Misc.VirtualSize;
					if ((section.Characteristics & IMAGE_SCN_MEM_READ) && !(section.Characteristics & IMAGE_SCN_MEM_DISCARDABLE) &&
					    rva >= first && rva - first < length && bytes <= length - (rva - first))
						return reinterpret_cast<const T*>(base + rva);
				}
				return nullptr;
			}
		};

		bool HasInterface(const Image& image, uintptr_t locatorAddress, TableMatch match)
		{
			const auto rva = locatorAddress - reinterpret_cast<uintptr_t>(image.base);
			const auto* locator = image.Read<ObjectLocator>(rva);
			if (!locator || locator->signature != 1 || locator->self != rva || locator->constructorOffset) return false;
			const auto* hierarchy = image.Read<ClassHierarchy>(locator->hierarchy);
			if (!hierarchy || hierarchy->baseCount > 256) return false;
			const auto* bases = image.Read<uint32_t>(hierarchy->bases, hierarchy->baseCount);
			if (!bases) return false;
			for (uint32_t i = 0; i < hierarchy->baseCount; ++i) {
				const auto* entry = image.Read<BaseClass>(bases[i]);
				if (!entry || entry->virtualBase != -1 || entry->offset < 0 || static_cast<uint32_t>(entry->offset) != locator->offset)
					continue;
				const auto* name = image.Read<char>(static_cast<uintptr_t>(entry->type) + 2 * sizeof(void*), 64);
				if (name && std::memchr(name, 0, 64) && match(name)) return true;
			}
			return false;
		}
#endif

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

		bool PinTarget(void* original)
		{
			MEMORY_BASIC_INFORMATION info{};
			if (!VirtualQuery(original, &info, sizeof(info)) || info.State != MEM_COMMIT) return false;
			if (info.Type == MEM_IMAGE) return PinModule(original);
			LOG("Warning: hook target %p resides in non-image executable memory (type 0x%lx); binding without module pin", original,
			    (unsigned long)info.Type);
			return true;
		}

		void* Bind(void* original, const Patch& patch)
		{
			for (const auto& binding : bindings) {
				if (binding.original == original && binding.bind == patch.bind) return binding.detour;
			}
			if (!PinDriver() || !PinTarget(original)) return nullptr;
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

	void InstallRelatedTables(void* object, size_t requiredSlots, const Patch& patch, TableMatch match)
	{
#if defined(_M_X64)
		void** table = nullptr;
		MEMORY_BASIC_INFORMATION info{};
		if (!SafeRead(object, &table, sizeof(table)) || !VirtualQuery(table, &info, sizeof(info)) || info.Type != MEM_IMAGE) return;
		const auto* base = static_cast<const uint8_t*>(info.AllocationBase);
		const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
		if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew < 0) return;
		const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
		if (nt->Signature != IMAGE_NT_SIGNATURE || nt->OptionalHeader.Magic != IMAGE_NT_OPTIONAL_HDR64_MAGIC) return;
		const Image image{base, IMAGE_FIRST_SECTION(nt), nt->FileHeader.NumberOfSections, nt->OptionalHeader.SizeOfImage};
		const auto tableRva = reinterpret_cast<uintptr_t>(table) - reinterpret_cast<uintptr_t>(base);
		const auto* locator = image.Read<uintptr_t>(tableRva - sizeof(void*));
		if (!locator || !HasInterface(image, *locator, match)) return;

		for (size_t i = 0; i < image.sectionCount; ++i) {
			const auto& section = image.sections[i];
			const DWORD flags = section.Characteristics;
			if (!(flags & IMAGE_SCN_MEM_READ) || (flags & (IMAGE_SCN_MEM_WRITE | IMAGE_SCN_MEM_EXECUTE | IMAGE_SCN_MEM_DISCARDABLE)))
				continue;
			const size_t count = section.Misc.VirtualSize / sizeof(void*);
			const auto* words = image.Read<uintptr_t>(section.VirtualAddress, count);
			if (!words || count <= requiredSlots) continue;
			for (size_t n = 0; n < count - requiredSlots; ++n) {
				if (!HasInterface(image, words[n], match)) continue;
				auto* related = reinterpret_cast<void*>(const_cast<uintptr_t*>(words + n + 1));
				if (related != table) Install(&related, requiredSlots, {patch});
			}
		}
#else
		(void)object;
		(void)requiredSlots;
		(void)patch;
		(void)match;
#endif
	}

}
