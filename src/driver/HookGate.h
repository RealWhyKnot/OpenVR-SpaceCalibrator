#pragma once

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <atomic>
#include <cstdint>

namespace spacecal::hook_gate {

	using Epoch = uint64_t;

	namespace detail {
		constexpr unsigned kShardCount = 16;

		struct alignas(64) SessionEpoch
		{
			std::atomic<Epoch> value{0};
		};

		struct alignas(64) Shard
		{
			std::atomic<int64_t> count{0};
		};

		inline SessionEpoch epoch;
		inline Shard shards[kShardCount];

		inline unsigned ShardIndex()
		{
			const uint32_t hashed = (static_cast<uint32_t>(GetCurrentThreadId()) >> 2) * 2654435761u;
			return hashed >> 28;
		}

		inline int64_t Total()
		{
			int64_t total = 0;
			for (const Shard& shard : shards) {
				total += shard.count.load(std::memory_order_seq_cst);
			}
			return total;
		}
	}

	inline Epoch Current()
	{
		return detail::epoch.value.load(std::memory_order_seq_cst);
	}

	inline bool IsOpen(Epoch epoch)
	{
		return (epoch & 1) != 0;
	}

	class Invocation
	{
	public:
		Invocation() : previous(current), epoch(previous ? previous->epoch : Current()) { current = this; }
		~Invocation() { current = previous; }
		Invocation(const Invocation&) = delete;
		Invocation& operator=(const Invocation&) = delete;

		Epoch Session() const { return epoch; }

	private:
		static inline thread_local const Invocation* current = nullptr;
		const Invocation* const previous;
		const Epoch epoch;
	};

	class Scope
	{
	public:
		explicit Scope(Epoch epoch = Current())
		{
			if (!IsOpen(epoch) || epoch != Current()) return;
			auto& candidate = detail::shards[detail::ShardIndex()].count;
			candidate.fetch_add(1, std::memory_order_seq_cst);
			if (epoch == Current())
				count = &candidate;
			else
				candidate.fetch_sub(1, std::memory_order_seq_cst);
		}

		~Scope()
		{
			if (count) count->fetch_sub(1, std::memory_order_seq_cst);
		}

		Scope(const Scope&) = delete;
		Scope& operator=(const Scope&) = delete;

		bool Open() const { return count != nullptr; }

	private:
		std::atomic<int64_t>* count = nullptr;
	};

	inline void Close()
	{
		const Epoch epoch = Current();
		if (IsOpen(epoch)) detail::epoch.value.store(epoch + 1, std::memory_order_seq_cst);
	}

	inline void Reopen()
	{
		const Epoch epoch = Current();
		if (!IsOpen(epoch)) detail::epoch.value.store(epoch + 1, std::memory_order_seq_cst);
	}

	inline int64_t InFlight()
	{
		return detail::Total();
	}

	inline bool Drain(unsigned timeoutMs)
	{
		const ULONGLONG deadline = GetTickCount64() + timeoutMs;
		while (detail::Total() != 0) {
			if (GetTickCount64() >= deadline) return false;
			Sleep(1);
		}
		return true;
	}

}
