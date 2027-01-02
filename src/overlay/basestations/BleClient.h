#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace spacecal::basestations {

	inline constexpr size_t kMaxQueuedBleWrites = 64;

	struct DiscoveredAdvert
	{
		uint64_t address = 0;
		std::string name;
		std::vector<uint8_t> manufacturerData;
	};

	struct BleWriteRequest
	{
		uint64_t address = 0;
		std::string label;
		std::string serviceUuid;
		std::string characteristicUuid;
		std::vector<std::vector<uint8_t>> writes;
	};

	struct BleWriteResult
	{
		uint64_t address = 0;
		std::string label;
		bool ok = false;
	};

	inline void EnqueueBoundedWrite(std::deque<BleWriteRequest>& queue, std::deque<BleWriteResult>& results, BleWriteRequest request,
	                                size_t maxQueued = kMaxQueuedBleWrites)
	{
		for (auto& existing : queue) {
			if (existing.address == request.address && existing.serviceUuid == request.serviceUuid &&
			    existing.characteristicUuid == request.characteristicUuid) {
				results.push_back(BleWriteResult{existing.address, existing.label, true});
				existing = std::move(request);
				return;
			}
		}
		while (maxQueued > 0 && queue.size() >= maxQueued) {
			const BleWriteRequest dropped = std::move(queue.front());
			queue.pop_front();
			results.push_back(BleWriteResult{dropped.address, dropped.label, false});
		}
		queue.push_back(std::move(request));
	}

	class IBleClient
	{
	public:
		virtual ~IBleClient() = default;
		virtual bool StartScan() = 0;
		virtual void StopScan() = 0;
		virtual bool ScanFailed() const = 0;
		virtual void EnqueueWrite(BleWriteRequest request) = 0;
		virtual std::vector<DiscoveredAdvert> DrainAdverts() = 0;
		virtual std::vector<BleWriteResult> DrainWriteResults() = 0;
	};

	std::unique_ptr<IBleClient> CreateWinRtBleClient();

}
