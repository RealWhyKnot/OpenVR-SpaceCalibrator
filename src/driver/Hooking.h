#pragma once

#include "HookGate.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <initializer_list>
#include <span>
#include <utility>

namespace spacecal::method_hooks {

	using TableMatch = bool (*)(const char*);

	struct Patch
	{
		size_t slot;
		void* (*bind)(void*);
		void (*release)(void*);
	};

	bool Install(void* object, size_t requiredSlots, std::span<const Patch> patches, decltype(&VirtualProtect) protect = &VirtualProtect);
	void InstallRelatedTables(void* object, size_t requiredSlots, const Patch& patch, TableMatch match);

	inline bool Install(void* object, size_t requiredSlots, std::initializer_list<Patch> patches)
	{
		return Install(object, requiredSlots, std::span<const Patch>(patches.begin(), patches.size()));
	}

	template <auto Handler> struct MethodBinding;

	template <class Result, class Interface, class... Args,
	          Result (*Handler)(hook_gate::Epoch, Result (*)(Interface*, Args...), Interface*, Args...)>
	struct MethodBinding<Handler>
	{
		using Method = Result (*)(Interface*, Args...);
		static constexpr size_t kTargetLimit = 128;
		static inline std::array<std::atomic<Method>, kTargetLimit> originals{};
		static inline std::array<bool, kTargetLimit> occupied{};

		template <size_t Index> static Result Invoke(Interface* object, Args... args)
		{
			const hook_gate::Invocation invocation;
			return Handler(invocation.Session(), originals[Index].load(std::memory_order_acquire), object, args...);
		}

		template <size_t... Index> static constexpr auto Entries(std::index_sequence<Index...>)
		{
			return std::array<Method, sizeof...(Index)>{&Invoke<Index>...};
		}

		static constexpr auto entries = Entries(std::make_index_sequence<kTargetLimit>{});

		static void* Bind(void* original)
		{
			for (size_t index = 0; index < occupied.size(); ++index) {
				if (occupied[index]) continue;
				originals[index].store(reinterpret_cast<Method>(original), std::memory_order_release);
				occupied[index] = true;
				return reinterpret_cast<void*>(entries[index]);
			}
			return nullptr;
		}

		static void Release(void* detour)
		{
			for (size_t index = 0; index < entries.size(); ++index) {
				if (reinterpret_cast<void*>(entries[index]) != detour) continue;
				occupied[index] = false;
				return;
			}
		}
	};

	template <size_t Slot, auto Handler>
	inline constexpr Patch Method{Slot, &MethodBinding<Handler>::Bind, &MethodBinding<Handler>::Release};

}
