#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace spacecal {

	template <class T> class Seqlock
	{
		static_assert(std::is_trivially_copyable_v<T>, "Seqlock payloads must be trivially copyable");
		static_assert(std::atomic<uint64_t>::is_always_lock_free, "Seqlock requires lock-free 64-bit atomics");

		static constexpr size_t kWordCount = (sizeof(T) + sizeof(uint64_t) - 1) / sizeof(uint64_t);

	public:
		Seqlock()
		{
			std::array<uint64_t, kWordCount> initial{};
			if constexpr (std::is_default_constructible_v<T>) {
				const T def{};
				std::memcpy(initial.data(), &def, sizeof(T));
			}
			for (size_t i = 0; i < kWordCount; ++i) {
				words[i].store(initial[i], std::memory_order_relaxed);
			}
		}

		void Write(const T& value)
		{
			std::array<uint64_t, kWordCount> staging{};
			std::memcpy(staging.data(), &value, sizeof(T));
			const uint32_t s = seq.load(std::memory_order_relaxed);
			seq.store(s + 1, std::memory_order_relaxed);
			std::atomic_thread_fence(std::memory_order_release);
			for (size_t i = 0; i < kWordCount; ++i) {
				words[i].store(staging[i], std::memory_order_relaxed);
			}
			seq.store(s + 2, std::memory_order_release);
		}

		bool ReadIfChanged(T& out, uint32_t& lastSeen) const
		{
			const uint32_t s1 = seq.load(std::memory_order_acquire);
			if (s1 == lastSeen || (s1 & 1u) != 0) return false;
			std::array<uint64_t, kWordCount> copy{};
			for (size_t i = 0; i < kWordCount; ++i) {
				copy[i] = words[i].load(std::memory_order_relaxed);
			}
			std::atomic_thread_fence(std::memory_order_acquire);
			if (seq.load(std::memory_order_relaxed) != s1) return false;
			std::memcpy(&out, copy.data(), sizeof(T));
			lastSeen = s1;
			return true;
		}

	private:
		std::atomic<uint32_t> seq{0};
		std::array<std::atomic<uint64_t>, kWordCount> words;
	};

}
