#pragma once

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <atomic>
#include <cstdint>
#include <mutex>

namespace spacecal::hook_gate {

	namespace detail {
		constexpr unsigned kShardCount = 16;

		struct alignas(64) OpenFlag
		{
			std::atomic<bool> value{true};
		};

		struct alignas(64) Shard
		{
			std::atomic<int64_t> count{0};
		};

		inline OpenFlag open;
		inline Shard shards[kShardCount];
		inline std::mutex installMutex;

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

	struct Scope
	{
		Scope() : shard(detail::ShardIndex()), open(false), counted(false)
		{
			if (!detail::open.value.load(std::memory_order_seq_cst)) return;
			detail::shards[shard].count.fetch_add(1, std::memory_order_seq_cst);
			if (detail::open.value.load(std::memory_order_seq_cst)) {
				open = true;
				counted = true;
			}
			else {
				detail::shards[shard].count.fetch_sub(1, std::memory_order_seq_cst);
			}
		}

		~Scope()
		{
			if (counted) detail::shards[shard].count.fetch_sub(1, std::memory_order_seq_cst);
		}

		Scope(const Scope&) = delete;
		Scope& operator=(const Scope&) = delete;

		bool Open() const { return open; }

	private:
		unsigned shard;
		bool open;
		bool counted;
	};

	inline std::mutex& InstallMutex()
	{
		return detail::installMutex;
	}

	inline bool IsOpen()
	{
		return detail::open.value.load(std::memory_order_seq_cst);
	}

	inline void Close()
	{
		detail::open.value.store(false, std::memory_order_seq_cst);
	}

	inline void Reopen()
	{
		detail::open.value.store(true, std::memory_order_seq_cst);
	}

	inline int64_t InFlight()
	{
		return detail::Total();
	}

	inline bool Drain(unsigned timeoutMs)
	{
		const ULONGLONG deadline = GetTickCount64() + timeoutMs;
		int quietPolls = 0;
		for (;;) {
			if (detail::Total() == 0) {
				if (++quietPolls >= 2) return true;
			}
			else {
				quietPolls = 0;
			}
			if (GetTickCount64() >= deadline) return false;
			Sleep(1);
		}
	}

}
