#pragma once

#include "HeadLockTrace.h"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

namespace spacecal::headlock {

	enum class Incident
	{
		None,
		OutputLimit,
		OriginUnverified,
		MountUnverified,
		LargeRebase
	};

	class FlightRecorder
	{
	public:
		static constexpr size_t kCapacity = 2048;
		static constexpr size_t kMaxIncidentFiles = 8;
		static constexpr uint64_t kDumpCooldownMs = 30000;
		static constexpr uint64_t kMaxStreamBytes = 16ull * 1024 * 1024;

		~FlightRecorder() { CloseStream(); }
		void Configure(std::wstring folder, std::wstring streamPath = {});
		void Record(const TraceEvent& event, Incident trigger = Incident::None);
		std::vector<TraceEvent> Snapshot() const;
		void CloseStream();

	private:
		using Clock = std::chrono::steady_clock;
		static constexpr size_t kTail = 256;
		struct History
		{
			std::vector<TraceEvent> ring = std::vector<TraceEvent>(kCapacity);
			size_t head = 0;
			size_t count = 0;
			TraceEvent previousConfig{};
			void Push(const TraceEvent& event);
			std::vector<TraceEvent> Snapshot() const;
		};

		void Run();
		mutable std::mutex mutex_;
		std::condition_variable wake_;
		std::thread worker_;
		bool closing_ = false;
		bool writing_ = false;
		History history_;
		TraceEvent currentConfig_{};
		std::wstring folder_;
		History incidentHistory_;
		Incident incident_ = Incident::None;
		double triggerQpc_ = 0;
		Clock::time_point triggerTime_{};
		std::chrono::system_clock::time_point triggerUtc_{};
		std::vector<TraceEvent> tail_;
		std::wstring streamPath_;
		std::vector<TraceEvent> queue_;
		uint64_t dropped_ = 0;
	};

}
