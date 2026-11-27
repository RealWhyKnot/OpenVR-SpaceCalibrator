#pragma once

#include "HookGate.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <initializer_list>
#include <utility>

namespace spacecal::method_hooks {

	struct Patch
	{
		size_t slot;
		bool (*create)(void*);
	};

	bool Install(void* object, size_t requiredSlots, std::initializer_list<Patch> patches);
	bool CreateTrampoline(void* target, void* detour, void** trampoline);

	template <auto Handler> struct MethodBinding;

	template <class Result, class Interface, class... Args,
	          Result (*Handler)(hook_gate::Epoch, Result (*)(Interface*, Args...), Interface*, Args...)>
	struct MethodBinding<Handler>
	{
		using Method = Result (*)(Interface*, Args...);
		static constexpr size_t kTargetLimit = 128;
		static inline std::array<std::atomic<Method>, kTargetLimit> originals{};
		static inline size_t targetCount = 0;

		template <size_t Index> static Result Invoke(Interface* object, Args... args)
		{
			const hook_gate::Invocation invocation;
			return Handler(invocation.Session(), originals[Index].load(std::memory_order_acquire), object, args...);
		}

		template <size_t... Index> static constexpr auto Entries(std::index_sequence<Index...>)
		{
			return std::array<Method, sizeof...(Index)>{&Invoke<Index>...};
		}

		static bool Create(void* target)
		{
			static constexpr auto entries = Entries(std::make_index_sequence<kTargetLimit>{});
			if (targetCount == originals.size()) return false;
			void* trampoline = nullptr;
			if (!CreateTrampoline(target, reinterpret_cast<void*>(entries[targetCount]), &trampoline)) return false;
			originals[targetCount++].store(reinterpret_cast<Method>(trampoline), std::memory_order_release);
			return true;
		}
	};

	template <size_t Slot, auto Handler> inline constexpr Patch Method{Slot, &MethodBinding<Handler>::Create};

}
