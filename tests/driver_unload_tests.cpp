#include "driver_test_fixtures.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <thread>

using namespace driver_test;

namespace {

	bool OpensExclusively(const std::filesystem::path& path)
	{
		HANDLE file = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
		if (file == INVALID_HANDLE_VALUE) return false;
		CloseHandle(file);
		return true;
	}

	void TestSteamWatchdogLoadReleasesDriver(const std::filesystem::path& driverPath)
	{
		const std::filesystem::path logPath = std::filesystem::current_path() / "space_calibrator_driver.log";

		HMODULE module = LoadLibraryW(driverPath.c_str());
		CHECK(module != nullptr);
		if (!module) {
			std::printf("  could not load %ls (error %lu)\n", driverPath.c_str(), GetLastError());
			return;
		}

		auto factory = reinterpret_cast<DriverFactory>(GetProcAddress(module, "HmdDriverFactory"));
		CHECK(factory != nullptr);
		if (factory) {
			int returnCode = vr::VRInitError_None;
			void* watchdog = factory(vr::IVRWatchdogProvider_Version, &returnCode);
			CHECK(watchdog == nullptr);
			CHECK(returnCode == vr::VRInitError_Init_InterfaceNotFound);
		}

		CHECK(!OpensExclusively(driverPath));
		CHECK(FreeLibrary(module));
		CHECK(GetModuleHandleW(driverPath.c_str()) == nullptr);
		CHECK(OpensExclusively(driverPath));
		CHECK(std::filesystem::exists(logPath));
		CHECK(OpensExclusively(logPath));
	}

	void TestServerProviderStillOffered(const std::filesystem::path& driverPath)
	{
		HMODULE module = LoadLibraryW(driverPath.c_str());
		CHECK(module != nullptr);
		if (!module) return;

		auto factory = reinterpret_cast<DriverFactory>(GetProcAddress(module, "HmdDriverFactory"));
		CHECK(factory != nullptr);
		if (factory) {
			int returnCode = vr::VRInitError_Unknown;
			CHECK(factory(vr::IServerTrackedDeviceProvider_Version, &returnCode) != nullptr);
			CHECK(factory("IVRNotARealInterface_001", &returnCode) == nullptr);
			CHECK(returnCode == vr::VRInitError_Init_InterfaceNotFound);
		}

		CHECK(FreeLibrary(module));
		CHECK(OpensExclusively(driverPath));
	}

	class BlockingContext : public vr::IVRDriverContext
	{
	public:
		PoseHost host;
		vr::IVRServerDriverHost* delayedHost = nullptr;
		HANDLE entered = CreateEventW(nullptr, TRUE, FALSE, nullptr);
		HANDLE release = CreateEventW(nullptr, TRUE, FALSE, nullptr);

		~BlockingContext()
		{
			if (entered) CloseHandle(entered);
			if (release) CloseHandle(release);
		}

		void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (error) *error = vr::VRInitError_None;
			if (std::strcmp(version, vr::IVRServerDriverHost_Version) == 0) {
				if (!delayedHost) return &host;
				SetEvent(entered);
				if (WaitForSingleObject(release, 10000) != WAIT_OBJECT_0) return nullptr;
				return delayedHost;
			}
			return this;
		}

		vr::DriverHandle_t GetDriverHandle() override { return 1; }
	};

	DWORD PageProtection(void** table)
	{
		MEMORY_BASIC_INFORMATION info{};
		return VirtualQuery(table, &info, sizeof(info)) ? info.Protect : 0;
	}

	class SharedPoseHost : public PoseHost
	{
		bool IsExiting() override { return true; }
	};

	class AlternatePoseHost : public PoseHost
	{
		void TrackedDevicePoseUpdated(uint32_t id, const vr::DriverPose_t& pose, uint32_t size) override
		{
			++alternateCalls;
			PoseHost::TrackedDevicePoseUpdated(id, pose, size);
		}

	public:
		unsigned alternateCalls = 0;
	};

	class DelayedPoseHost : public PoseHost
	{
	public:
		uint32_t lastDevice = UINT32_MAX;

		void TrackedDevicePoseUpdated(uint32_t device, const vr::DriverPose_t& pose, uint32_t size) override
		{
			lastDevice = device;
			PoseHost::TrackedDevicePoseUpdated(device, pose, size);
		}
	};

	unsigned ReadPoseCount(protocol::DriverPoseShmem& ring)
	{
		unsigned count = 0;
		ring.ReadNewPoses([&](const auto&) { ++count; });
		return count;
	}

	class ChainedPoseHost : public PoseHost
	{
	public:
		PoseUpdate next = nullptr;
		unsigned previousCalls = 0, newerCalls = 0;

		static void Previous(vr::IVRServerDriverHost* host, uint32_t id, const vr::DriverPose_t& pose, uint32_t size)
		{
			auto& self = *static_cast<ChainedPoseHost*>(host);
			++self.previousCalls;
			self.PoseHost::TrackedDevicePoseUpdated(id, pose, size);
		}

		static void Newer(vr::IVRServerDriverHost* host, uint32_t id, const vr::DriverPose_t& pose, uint32_t size)
		{
			auto& self = *static_cast<ChainedPoseHost*>(host);
			++self.newerCalls;
			self.next(host, id, pose, size);
		}
	};

	template <unsigned FirstHandle> class DriverInput : public vr::IVRDriverInput
	{
	public:
		unsigned scalarUpdates = 0, skeletonUpdates = 0;

		vr::EVRInputError CreateBooleanComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*) override
		{
			return vr::VRInputError_None;
		}
		vr::EVRInputError UpdateBooleanComponent(vr::VRInputComponentHandle_t, bool, double) override { return vr::VRInputError_None; }
		vr::EVRInputError CreateScalarComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t* handle,
		                                        vr::EVRScalarType, vr::EVRScalarUnits) override
		{
			*handle = FirstHandle;
			return vr::VRInputError_None;
		}
		vr::EVRInputError UpdateScalarComponent(vr::VRInputComponentHandle_t handle, float, double) override
		{
			if (handle != FirstHandle) return vr::VRInputError_InvalidHandle;
			++scalarUpdates;
			return vr::VRInputError_None;
		}
		vr::EVRInputError CreateHapticComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*) override
		{
			return vr::VRInputError_None;
		}
		vr::EVRInputError CreateSkeletonComponent(vr::PropertyContainerHandle_t, const char*, const char*, const char*,
		                                          vr::EVRSkeletalTrackingLevel, const vr::VRBoneTransform_t*, uint32_t,
		                                          vr::VRInputComponentHandle_t* handle) override
		{
			*handle = FirstHandle + 1;
			return vr::VRInputError_None;
		}
		vr::EVRInputError UpdateSkeletonComponent(vr::VRInputComponentHandle_t handle, vr::EVRSkeletalMotionRange,
		                                          const vr::VRBoneTransform_t*, uint32_t) override
		{
			if (handle != FirstHandle + 1) return vr::VRInputError_InvalidHandle;
			++skeletonUpdates;
			return vr::VRInputError_None;
		}
	};

	void TestCleanReloadResetsHeadLock(const std::filesystem::path& driverPath)
	{
		PoseHost firstHost;
		SessionContext firstContext(&firstHost);
		HMODULE module = LoadLibraryW(driverPath.c_str());
		auto* first = Provider(module);
		const bool started = first && first->Init(&firstContext) == vr::VRInitError_None;
		CHECK(started);
		if (!started) {
			if (module) FreeLibrary(module);
			return;
		}
		protocol::DriverPoseShmem reader;
		reader.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);

		protocol::Request transform(protocol::RequestSetDeviceTransform);
		transform.setDeviceTransform = protocol::SetDeviceTransform(1, true, {{0, 0, 0}}, {1, 0, 0, 0}, 1.0);
		CHECK(Send(transform).type == protocol::ResponseSuccess);

		protocol::Request lock(protocol::RequestSetHeadLock);
		lock.setHeadLock = protocol::DefaultHeadLockConfig();
		lock.setHeadLock.enable = 1;
		lock.setHeadLock.trackerId = 1;
		auto owner = ConnectPipe();
		CHECK(Send(owner.get(), lock).type == protocol::ResponseSuccess);
		auto* host = &firstHost;
		for (int i = 0; i < 24; ++i) {
			FeedPose(host, i < 5 ? 0.0 : 0.20, true);
			Sleep(25);
		}
		lock.setHeadLock = protocol::DefaultHeadLockConfig();
		CHECK(Send(owner.get(), lock).type == protocol::ResponseSuccess);
		owner.reset();
		for (int i = 0; i < 6; ++i) {
			FeedPose(host, 0.20, true);
			Sleep(25);
		}
		const protocol::Request status(protocol::RequestGetHeadLockStatus);
		const auto before = Send(status);
		CHECK(before.type == protocol::ResponseHeadLockStatus && before.headLockStatus.state == protocol::HeadLockOff);
		CHECK(before.headLockStatus.rebaseGeneration == 1 && std::fabs(firstHost.lastX) < 1e-5);
		const auto cachedPose = reinterpret_cast<PoseUpdate>(InterfaceTable(host)[1]);
		first->Cleanup();
		ReadPoseCount(reader);
		const auto pose = TrackingPose();
		const unsigned oldCalls = firstHost.poses;
		cachedPose(host, 0, pose, sizeof(pose));
		CHECK(firstHost.poses == oldCalls + 1 && ReadPoseCount(reader) == 0);
		CHECK(FreeLibrary(module));
		CHECK(GetModuleHandleW(driverPath.c_str()) == module);

		AlternatePoseHost secondHost;
		SessionContext secondContext(&secondHost);
		module = LoadLibraryW(driverPath.c_str());
		auto* second = Provider(module);
		const bool initialized = second && second->Init(&secondContext) == vr::VRInitError_None;
		CHECK(initialized && first == second);
		if (initialized) {
			const auto initial = Send(status);
			CHECK(initial.type == protocol::ResponseHeadLockStatus && initial.headLockStatus.configGeneration == 0);
			CHECK(initial.headLockStatus.state == protocol::HeadLockOff && initial.headLockStatus.rebaseGeneration == 0);
			FeedPose(&secondHost, 0.0, false);
			CHECK(secondHost.alternateCalls == 1 && std::fabs(secondHost.lastX) < 1e-5);
			cachedPose(host, 0, pose, sizeof(pose));
			CHECK(firstHost.poses == oldCalls + 2);
			unsigned samples = 0;
			reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& sample) {
				++samples;
				CHECK(sample.deviceId == 0 && sample.referenceBasisGeneration == 0);
				CHECK(std::fabs(sample.pose.vecWorldFromDriverTranslation[0]) < 1e-5);
			});
			CHECK(samples == 2);
			second->Cleanup();
		}
		if (module) CHECK(FreeLibrary(module));
	}

	void TestEveryReadOnlyVTableIsHooked(const std::filesystem::path& driverPath)
	{
		PoseHost first;
		SharedPoseHost shared;
		AlternatePoseHost alternate;
		const std::array<vr::IVRServerDriverHost*, 3> hosts{&first, &shared, &alternate};
		const std::array<void**, 3> hostTables{InterfaceTable(&first), InterfaceTable(&shared), InterfaceTable(&alternate)};
		CHECK(hostTables[0] != hostTables[1] && hostTables[0][1] == hostTables[1][1] && hostTables[0][1] != hostTables[2][1]);
		DriverInput<10> firstInput;
		DriverInput<20> secondInput;
		const std::array<vr::IVRDriverInput*, 2> inputs{&firstInput, &secondInput};
		const std::array<void**, 2> inputTables{InterfaceTable(&firstInput), InterfaceTable(&secondInput)};
		SessionContext context(&first);
		context.input = &firstInput;
		void** const contextTable = InterfaceTable(&context);
		HMODULE module = LoadLibraryW(driverPath.c_str());
		auto* provider = Provider(module);
		const bool initialized = provider && provider->Init(&context) == vr::VRInitError_None;
		CHECK(initialized);
		if (!initialized) {
			if (module) FreeLibrary(module);
			return;
		}

		const auto query = ContextQuery(&context);
		CHECK(InterfaceTable(&context) == contextTable && PageProtection(contextTable) == PAGE_READONLY);
		CHECK(InterfaceTable(&first)[1] == InterfaceTable(&shared)[1]);
		protocol::DriverPoseShmem reader;
		reader.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		for (size_t i = 0; i < hosts.size(); ++i) {
			context.host = hosts[i];
			CHECK(query(&context, vr::IVRServerDriverHost_Version, nullptr) == hosts[i]);
			CHECK(InterfaceTable(hosts[i]) == hostTables[i] && PageProtection(hostTables[i]) == PAGE_READONLY);
			FeedPose(hosts[i], 0.0, false);
		}
		CHECK(first.poses == 1 && shared.poses == 1 && alternate.poses == 1 && alternate.alternateCalls == 1);
		CHECK(ReadPoseCount(reader) == 3);

		for (size_t i = 0; i < inputs.size(); ++i) {
			context.input = inputs[i];
			CHECK(query(&context, vr::IVRDriverInput_Version, nullptr) == inputs[i]);
			CHECK(InterfaceTable(inputs[i]) == inputTables[i] && PageProtection(inputTables[i]) == PAGE_READONLY);
			auto* volatile input = inputs[i];
			vr::VRInputComponentHandle_t handle = 0;
			CHECK(input->CreateScalarComponent(1, "/input/test", &handle, vr::VRScalarType_Absolute,
			                                   vr::VRScalarUnits_NormalizedOneSided) == vr::VRInputError_None);
			CHECK(handle == 10 * (i + 1) && input->UpdateScalarComponent(handle, 0.5f, 0.0) == vr::VRInputError_None);
			CHECK(input->CreateSkeletonComponent(1, "/input/skeleton", "/skeleton/hand/left", "", vr::VRSkeletalTracking_Full, nullptr, 0,
			                                     &handle) == vr::VRInputError_None);
			CHECK(handle == 10 * (i + 1) + 1 &&
			      input->UpdateSkeletonComponent(handle, vr::VRSkeletalMotionRange_WithController, nullptr, 0) == vr::VRInputError_None);
		}
		CHECK(firstInput.scalarUpdates == 1 && secondInput.scalarUpdates == 1);
		CHECK(firstInput.skeletonUpdates == 1 && secondInput.skeletonUpdates == 1);

		provider->Cleanup();
		CHECK(InterfaceTable(&context) == contextTable && PageProtection(contextTable) == PAGE_READONLY);
		for (size_t i = 0; i < hosts.size(); ++i)
			CHECK(InterfaceTable(hosts[i]) == hostTables[i] && PageProtection(hostTables[i]) == PAGE_READONLY);
		for (size_t i = 0; i < inputs.size(); ++i)
			CHECK(InterfaceTable(inputs[i]) == inputTables[i] && PageProtection(inputTables[i]) == PAGE_READONLY);
		CHECK(FreeLibrary(module));
	}

	void ReplaceTable(vr::IVRServerDriverHost* host, void** table)
	{
		InterlockedExchangePointer(reinterpret_cast<void**>(host), table);
	}

	void TestForeignChainSurvivesCleanup(const std::filesystem::path& driverPath)
	{
		ChainedPoseHost host;
		SessionContext context(&host);
		void** const original = InterfaceTable(&host);
		std::array<void*, 13> predecessor{}, newer{};
		std::copy_n(original - 1, predecessor.size(), predecessor.begin());
		predecessor[2] = reinterpret_cast<void*>(&ChainedPoseHost::Previous);
		ReplaceTable(&host, predecessor.data() + 1);

		const HMODULE module = LoadLibraryW(driverPath.c_str());
		auto* provider = Provider(module);
		const bool initialized = provider && provider->Init(&context) == vr::VRInitError_None;
		CHECK(initialized);
		if (!initialized) {
			ReplaceTable(&host, original);
			if (module) FreeLibrary(module);
			return;
		}
		CHECK(ContextQuery(&context)(&context, vr::IVRServerDriverHost_Version, nullptr) == &host);
		CHECK(InterfaceTable(&host) == predecessor.data() + 1 && PageProtection(original) == PAGE_READONLY);
		protocol::DriverPoseShmem reader;
		reader.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		FeedPose(&host, 0.0, false);
		CHECK(host.previousCalls == 1 && host.poses == 1 && ReadPoseCount(reader) == 1);

		newer = predecessor;
		host.next = reinterpret_cast<PoseUpdate>(predecessor[2]);
		newer[2] = reinterpret_cast<void*>(&ChainedPoseHost::Newer);
		ReplaceTable(&host, newer.data() + 1);
		CHECK(ContextQuery(&context)(&context, vr::IVRServerDriverHost_Version, nullptr) == &host);
		FeedPose(&host, 0.0, false);
		CHECK(host.newerCalls == 1 && host.previousCalls == 2 && host.poses == 2 && ReadPoseCount(reader) == 1);

		provider->Cleanup();
		CHECK(InterfaceTable(&host) == newer.data() + 1);
		FeedPose(&host, 0.0, false);
		CHECK(host.newerCalls == 2 && host.previousCalls == 3 && host.poses == 3 && ReadPoseCount(reader) == 0);

		const auto restarted = provider->Init(&context);
		CHECK(restarted == vr::VRInitError_None);
		if (restarted == vr::VRInitError_None) {
			FeedPose(&host, 0.0, false);
			CHECK(host.newerCalls == 3 && host.previousCalls == 4 && host.poses == 4 && ReadPoseCount(reader) == 1);
			provider->Cleanup();
		}
		CHECK(InterfaceTable(&host) == newer.data() + 1 && PageProtection(original) == PAGE_READONLY);
		ReplaceTable(&host, original);
		CHECK(FreeLibrary(module));
	}

	void TestBlockedCallbackSurvivesUnload(const std::filesystem::path& driverPath)
	{
		BlockingContext context;
		DelayedPoseHost delayed;
		std::array<void*, 12> delayedTable{};
		std::copy_n(InterfaceTable(&delayed), delayedTable.size(), delayedTable.data());
		delayedTable[1] =
		    reinterpret_cast<void*>(+[](vr::IVRServerDriverHost* host, uint32_t device, const vr::DriverPose_t& pose, uint32_t size) {
			    static_cast<DelayedPoseHost*>(host)->DelayedPoseHost::TrackedDevicePoseUpdated(device, pose, size);
		    });
		ReplaceTable(&delayed, delayedTable.data());
		CHECK(context.entered && context.release);
		if (!context.entered || !context.release) return;

		HMODULE module = LoadLibraryW(driverPath.c_str());
		CHECK(module != nullptr);
		if (!module) return;
		auto factory = reinterpret_cast<DriverFactory>(GetProcAddress(module, "HmdDriverFactory"));
		auto* provider =
		    factory ? static_cast<vr::IServerTrackedDeviceProvider*>(factory(vr::IServerTrackedDeviceProvider_Version, nullptr)) : nullptr;
		const InterfaceQuery originalQuery = ContextQuery(&context);
		if (!originalQuery || !provider || provider->Init(&context) != vr::VRInitError_None) {
			CHECK(false);
			FreeLibrary(module);
			return;
		}
		const InterfaceQuery cachedQuery = ContextQuery(&context);
		CHECK(cachedQuery != nullptr);

		context.delayedHost = &delayed;
		void* result = nullptr;
		std::atomic<bool> returned{false};
		std::thread callback([&] {
			result = cachedQuery(&context, vr::IVRServerDriverHost_Version, nullptr);
			returned.store(true);
		});
		const bool blocked = WaitForSingleObject(context.entered, 5000) == WAIT_OBJECT_0;
		CHECK(blocked);
		provider->Cleanup();
		CHECK(!returned.load() && ContextQuery(&context) == cachedQuery);
		CHECK(FreeLibrary(module));
		const bool retained = GetModuleHandleW(driverPath.c_str()) == module;
		CHECK(retained);
		SessionContext nextContext(&context.host);
		const bool restarted = retained && provider->Init(&nextContext) == vr::VRInitError_None;
		CHECK(restarted && !returned.load());
		SetEvent(context.release);
		callback.join();
		CHECK(result == &delayed);
		if (restarted) {
			protocol::DriverPoseShmem reader;
			reader.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
			FeedPose(&delayed, 0.0, false);
			CHECK(delayed.lastDevice == 0 && delayed.poses == 1 && ReadPoseCount(reader) == 0);
			CHECK(cachedQuery(&context, vr::IVRServerDriverHost_Version, nullptr) == &delayed);
			FeedPose(&delayed, 0.0, false);
			CHECK(delayed.poses == 2 && ReadPoseCount(reader) == 1);
			provider->Cleanup();
		}
	}

	class BlockingFrameHost : public PoseHost
	{
	public:
		HANDLE entered = CreateEventW(nullptr, TRUE, FALSE, nullptr);
		HANDLE release = CreateEventW(nullptr, TRUE, FALSE, nullptr);

		~BlockingFrameHost()
		{
			if (entered) CloseHandle(entered);
			if (release) CloseHandle(release);
		}

		bool PollNextEvent(vr::VREvent_t*, uint32_t) override
		{
			SetEvent(entered);
			WaitForSingleObject(release, 10000);
			return false;
		}
	};

	void TestBlockedSessionWorkRetainsState(const std::filesystem::path& driverPath)
	{
		BlockingFrameHost host;
		CHECK(host.entered && host.release);
		if (!host.entered || !host.release) return;
		SessionContext context(&host);
		const HMODULE module = LoadLibraryW(driverPath.c_str());
		auto* provider = Provider(module);
		const bool initialized = provider && provider->Init(&context) == vr::VRInitError_None;
		CHECK(initialized);
		if (initialized) {
			std::thread frame([&] { provider->RunFrame(); });
			CHECK(WaitForSingleObject(host.entered, 5000) == WAIT_OBJECT_0);
			provider->Cleanup();
			CHECK(provider->Init(&context) == vr::VRInitError_Driver_Failed);
			protocol::DriverPoseShmem competing;
			CHECK(!competing.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME));
			CHECK(!WaitNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, 1) && GetLastError() == ERROR_FILE_NOT_FOUND);

			SetEvent(host.release);
			frame.join();
			provider->Cleanup();
			CHECK(competing.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME));
			competing.Close();
			const auto restarted = provider->Init(&context);
			CHECK(restarted == vr::VRInitError_None);
			if (restarted == vr::VRInitError_None) provider->Cleanup();
		}
		if (module) CHECK(FreeLibrary(module));
	}

}

int wmain(int argc, wchar_t** argv)
{
	SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
	if (argc < 2) {
		std::printf("usage: driver_unload_tests <path to driver_01spacecalibrator.dll>\n");
		return 1;
	}
	const std::filesystem::path driverPath = std::filesystem::absolute(argv[1]);

	TestSteamWatchdogLoadReleasesDriver(driverPath);
	TestServerProviderStillOffered(driverPath);
	TestEveryReadOnlyVTableIsHooked(driverPath);
	TestBlockedCallbackSurvivesUnload(driverPath);
	TestBlockedSessionWorkRetainsState(driverPath);
	TestCleanReloadResetsHeadLock(driverPath);
	TestForeignChainSurvivesCleanup(driverPath);

	if (failures == 0) {
		std::printf("driver_unload_tests: all tests passed\n");
		return 0;
	}
	std::printf("driver_unload_tests: %d failure(s)\n", failures);
	return 1;
}
