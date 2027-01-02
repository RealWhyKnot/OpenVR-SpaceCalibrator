#include "BleClient.h"
#include "BaseStationsLogic.h"

#include <cstdio>

#ifdef __clang_analyzer__

namespace spacecal::basestations {

	namespace {

		class NullBleClient final : public IBleClient
		{
		public:
			bool StartScan() override { return false; }
			void StopScan() override {}
			bool ScanFailed() const override { return true; }
			void EnqueueWrite(BleWriteRequest) override {}
			std::vector<DiscoveredAdvert> DrainAdverts() override { return {}; }
			std::vector<BleWriteResult> DrainWriteResults() override { return {}; }
		};

	}

	std::unique_ptr<IBleClient> CreateWinRtBleClient()
	{
		return std::make_unique<NullBleClient>();
	}

}

#else

#include <winrt/Windows.Devices.Bluetooth.Advertisement.h>
#include <winrt/Windows.Devices.Bluetooth.GenericAttributeProfile.h>
#include <winrt/Windows.Devices.Bluetooth.h>
#include <winrt/Windows.Foundation.Collections.h>
#include <winrt/Windows.Storage.Streams.h>
#include <winrt/base.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <iterator>
#include <mutex>
#include <thread>
#include <utility>

namespace spacecal::basestations {

	namespace {

		namespace winrt_ble = winrt::Windows::Devices::Bluetooth;
		namespace winrt_adv = winrt::Windows::Devices::Bluetooth::Advertisement;
		namespace winrt_gatt = winrt::Windows::Devices::Bluetooth::GenericAttributeProfile;
		namespace winrt_streams = winrt::Windows::Storage::Streams;

		constexpr auto kWorkerExitWait = std::chrono::milliseconds(500);
		constexpr size_t kMaxQueuedAdverts = 256;

		template <typename T> struct CloseGuard
		{
			T& handle;
			~CloseGuard()
			{
				try {
					if (handle) handle.Close();
				}
				catch (...) {
				}
			}
		};

		struct BleShared
		{
			std::mutex mutex;
			std::condition_variable cv;
			std::atomic<bool> shuttingDown{false};
			bool shutdown = false;
			bool workerDone = false;
			std::deque<BleWriteRequest> writeQueue;
			std::deque<DiscoveredAdvert> adverts;
			std::deque<BleWriteResult> writeResults;
		};

		bool ParseGuid(std::string_view canonical, winrt::guid& out)
		{
			unsigned int d1 = 0;
			unsigned int d2 = 0;
			unsigned int d3 = 0;
			unsigned int d4[8] = {};
			if (sscanf_s(std::string(canonical).c_str(), "%8x-%4x-%4x-%2x%2x-%2x%2x%2x%2x%2x%2x", &d1, &d2, &d3, &d4[0], &d4[1], &d4[2],
			             &d4[3], &d4[4], &d4[5], &d4[6], &d4[7]) != 11) {
				return false;
			}
			out = winrt::guid(d1, static_cast<uint16_t>(d2), static_cast<uint16_t>(d3),
			                  {static_cast<uint8_t>(d4[0]), static_cast<uint8_t>(d4[1]), static_cast<uint8_t>(d4[2]),
			                   static_cast<uint8_t>(d4[3]), static_cast<uint8_t>(d4[4]), static_cast<uint8_t>(d4[5]),
			                   static_cast<uint8_t>(d4[6]), static_cast<uint8_t>(d4[7])});
			return true;
		}

		bool PerformWrite(const BleWriteRequest& request, const BleShared& shared)
		{
			if (shared.shuttingDown.load(std::memory_order_acquire)) return false;
			winrt::guid serviceGuid{};
			winrt::guid charGuid{};
			if (!ParseGuid(request.serviceUuid, serviceGuid) || !ParseGuid(request.characteristicUuid, charGuid)) {
				return false;
			}
			try {
				auto device = winrt_ble::BluetoothLEDevice::FromBluetoothAddressAsync(request.address).get();
				if (!device) return false;
				CloseGuard<winrt_ble::BluetoothLEDevice> deviceGuard{device};
				if (shared.shuttingDown.load(std::memory_order_acquire)) return false;

				auto servicesResult = device.GetGattServicesForUuidAsync(serviceGuid, winrt_ble::BluetoothCacheMode::Uncached).get();
				if (shared.shuttingDown.load(std::memory_order_acquire)) return false;
				if (servicesResult.Status() != winrt_gatt::GattCommunicationStatus::Success || servicesResult.Services().Size() == 0) {
					return false;
				}
				auto service = servicesResult.Services().GetAt(0);
				CloseGuard<winrt_gatt::GattDeviceService> serviceGuard{service};

				auto charsResult = service.GetCharacteristicsForUuidAsync(charGuid).get();
				if (shared.shuttingDown.load(std::memory_order_acquire)) return false;
				if (charsResult.Status() != winrt_gatt::GattCommunicationStatus::Success || charsResult.Characteristics().Size() == 0) {
					return false;
				}
				auto characteristic = charsResult.Characteristics().GetAt(0);

				bool allOk = true;
				for (const std::vector<uint8_t>& payload : request.writes) {
					if (shared.shuttingDown.load(std::memory_order_acquire)) return false;
					winrt_streams::DataWriter writer;
					writer.WriteBytes(payload);
					const auto status =
					    characteristic.WriteValueAsync(writer.DetachBuffer(), winrt_gatt::GattWriteOption::WriteWithResponse).get();
					if (status != winrt_gatt::GattCommunicationStatus::Success) {
						allOk = false;
						break;
					}
				}
				return allOk;
			}
			catch (const winrt::hresult_error& ex) {
				fprintf(stderr, "basestations: BLE write '%s' failed: 0x%08X %s\n", request.label.c_str(), static_cast<unsigned>(ex.code()),
				        winrt::to_string(ex.message()).c_str());
				return false;
			}
		}

		void WorkerMain(const std::shared_ptr<BleShared>& shared)
		{
			winrt::init_apartment(winrt::apartment_type::multi_threaded);
			for (;;) {
				BleWriteRequest request;
				{
					std::unique_lock<std::mutex> lock(shared->mutex);
					shared->cv.wait(lock, [&] { return shared->shutdown || !shared->writeQueue.empty(); });
					if (shared->shutdown) break;
					request = std::move(shared->writeQueue.front());
					shared->writeQueue.pop_front();
				}

				BleWriteResult result;
				result.address = request.address;
				result.label = request.label;
				const RetryOutcome outcome =
				    WriteWithRetries([&] { return PerformWrite(request, *shared); },
					                 [&](std::chrono::milliseconds delay) {
					                     std::unique_lock<std::mutex> lock(shared->mutex);
					                     return !shared->cv.wait_for(lock, delay, [&] { return shared->shutdown; });
				                     });
				result.ok = outcome.ok;
				if (!outcome.ok) {
					fprintf(stderr, "basestations: BLE write '%s' gave up after %d attempt(s)\n", request.label.c_str(), outcome.attempts);
				}
				else if (outcome.attempts > 1) {
					fprintf(stderr, "basestations: BLE write '%s' went through on attempt %d\n", request.label.c_str(), outcome.attempts);
				}
				{
					std::lock_guard<std::mutex> lock(shared->mutex);
					shared->writeResults.push_back(std::move(result));
				}
			}
			winrt::uninit_apartment();
			{
				std::lock_guard<std::mutex> lock(shared->mutex);
				shared->workerDone = true;
			}
			shared->cv.notify_all();
		}

		class WinRtBleClient final : public IBleClient
		{
		public:
			WinRtBleClient() : m_shared(std::make_shared<BleShared>())
			{
				m_worker = std::thread([shared = m_shared] { WorkerMain(shared); });
			}

			~WinRtBleClient() override
			{
				StopScan();
				bool workerDone = false;
				{
					std::unique_lock<std::mutex> lock(m_shared->mutex);
					m_shared->shuttingDown.store(true, std::memory_order_release);
					m_shared->shutdown = true;
					m_shared->cv.notify_all();
					workerDone = m_shared->cv.wait_for(lock, kWorkerExitWait, [this] { return m_shared->workerDone; });
				}
				if (!m_worker.joinable()) return;
				if (workerDone) {
					m_worker.join();
				}
				else {
					fprintf(stderr, "basestations: BLE worker still busy at exit, detaching\n");
					m_worker.detach();
				}
			}

			bool StartScan() override
			{
				try {
					if (m_watcher) return true;
					m_watcher = winrt_adv::BluetoothLEAdvertisementWatcher();
					m_watcher.ScanningMode(winrt_adv::BluetoothLEScanningMode::Active);
					m_receivedToken =
					    m_watcher.Received([shared = m_shared](const winrt_adv::BluetoothLEAdvertisementWatcher&,
						                                       const winrt_adv::BluetoothLEAdvertisementReceivedEventArgs& args) {
						    std::string name = winrt::to_string(args.Advertisement().LocalName());
						    if (ClassifyAdvertName(name) == StationKind::Unknown) return;
						    DiscoveredAdvert advert;
						    advert.address = args.BluetoothAddress();
						    advert.name = std::move(name);
						    const auto sections = args.Advertisement().ManufacturerData();
						    for (uint32_t i = 0; i < sections.Size(); ++i) {
							    const auto section = sections.GetAt(i);
							    if (section.CompanyId() != kValveCompanyId) continue;
							    const auto data = section.Data();
							    advert.manufacturerData.resize(data.Length());
							    const auto reader = winrt_streams::DataReader::FromBuffer(data);
							    reader.ReadBytes(advert.manufacturerData);
							    break;
						    }
						    std::lock_guard<std::mutex> lock(shared->mutex);
						    if (shared->shutdown) return;
						    while (shared->adverts.size() >= kMaxQueuedAdverts)
							    shared->adverts.pop_front();
						    shared->adverts.push_back(std::move(advert));
					    });
					m_watcher.Start();
					m_scanFailed = false;
					return true;
				}
				catch (const winrt::hresult_error& ex) {
					fprintf(stderr, "basestations: BLE scan start failed: 0x%08X %s\n", static_cast<unsigned>(ex.code()),
					        winrt::to_string(ex.message()).c_str());
					m_watcher = nullptr;
					m_scanFailed = true;
					return false;
				}
			}

			void StopScan() override
			{
				try {
					if (m_watcher) {
						m_watcher.Received(m_receivedToken);
						m_watcher.Stop();
					}
				}
				catch (const winrt::hresult_error&) {
				}
				m_watcher = nullptr;
			}

			bool ScanFailed() const override { return m_scanFailed; }

			void EnqueueWrite(BleWriteRequest request) override
			{
				{
					std::lock_guard<std::mutex> lock(m_shared->mutex);
					EnqueueBoundedWrite(m_shared->writeQueue, m_shared->writeResults, std::move(request), kMaxQueuedBleWrites);
				}
				m_shared->cv.notify_all();
			}

			std::vector<DiscoveredAdvert> DrainAdverts() override
			{
				std::deque<DiscoveredAdvert> drained;
				{
					std::lock_guard<std::mutex> lock(m_shared->mutex);
					std::swap(drained, m_shared->adverts);
				}
				return std::vector<DiscoveredAdvert>(std::make_move_iterator(drained.begin()), std::make_move_iterator(drained.end()));
			}

			std::vector<BleWriteResult> DrainWriteResults() override
			{
				std::lock_guard<std::mutex> lock(m_shared->mutex);
				std::vector<BleWriteResult> out(m_shared->writeResults.begin(), m_shared->writeResults.end());
				m_shared->writeResults.clear();
				return out;
			}

		private:
			std::shared_ptr<BleShared> m_shared;
			std::thread m_worker;
			bool m_scanFailed = false;
			winrt_adv::BluetoothLEAdvertisementWatcher m_watcher{nullptr};
			winrt::event_token m_receivedToken{};
		};

	}

	std::unique_ptr<IBleClient> CreateWinRtBleClient()
	{
		return std::make_unique<WinRtBleClient>();
	}

}

#endif
