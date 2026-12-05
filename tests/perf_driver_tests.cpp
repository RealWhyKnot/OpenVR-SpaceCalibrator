#include "perf_harness.h"
#include "driver_test_support.h"

#include "Hooking.h"
#include "HookGate.h"
#include "Logging.h"
#include "Protocol.h"
#include "ServerTrackedDeviceProvider.h"
#include "SkeletalHook.h"
#include "SkeletalSmoothingMath.h"
#include "StickHook.h"

#include <array>
#include <atomic>
#include <barrier>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <io.h>
#include <semaphore>
#include <string>
#include <thread>
#include <vector>

namespace driver_access {

	struct ProviderServer
	{
		using type = IPCServer ServerTrackedDeviceProvider::*;
		friend type Get(ProviderServer);
	};
	template struct Grant<ProviderServer, &ServerTrackedDeviceProvider::server>;

	struct ServerHandleRequest
	{
		using type = void (IPCServer::*)(const protocol::Request&, protocol::Response&);
		friend type Get(ServerHandleRequest);
	};
	template struct Grant<ServerHandleRequest, &IPCServer::HandleRequest>;

	struct ProviderHeadLockClock
	{
		using type = int64_t (*ServerTrackedDeviceProvider::*)();
		friend type Get(ProviderHeadLockClock);
	};
	template struct Grant<ProviderHeadLockClock, &ServerTrackedDeviceProvider::headLockClock>;

	void ClearDebugOffset(ServerTrackedDeviceProvider& provider);

	template <auto SettingsMember, auto LockMember> struct DebugOffsetGrant
	{
		friend void ClearDebugOffset(ServerTrackedDeviceProvider& provider)
		{
			auto& settings = provider.*SettingsMember;
			for (double& v : settings.debugTranslation)
				v = 0.0;
			settings.debugRotation[0] = 1.0;
			settings.debugRotation[1] = 0.0;
			settings.debugRotation[2] = 0.0;
			settings.debugRotation[3] = 0.0;
			(provider.*LockMember).Write(settings);
		}
	};
	template struct DebugOffsetGrant<&ServerTrackedDeviceProvider::ipcSettings, &ServerTrackedDeviceProvider::settingsLock>;

}

namespace {

	constexpr vr::PropertyContainerHandle_t kLeftController = 11;
	constexpr vr::PropertyContainerHandle_t kRightController = 12;
	constexpr uint32_t kDevices = 8;
	constexpr auto kWithController = vr::VRSkeletalMotionRange_WithController;
	constexpr auto kWithoutController = vr::VRSkeletalMotionRange_WithoutController;
	using HandFrame = std::array<vr::VRBoneTransform_t, spacecal::skeletal::kFingerBoneCount>;
	thread_local HandFrame* g_capturedSkeleton = nullptr;
	thread_local const vr::VRBoneTransform_t* g_receivedSkeleton = nullptr;

	struct SkeletonBlock
	{
		std::binary_semaphore entered{0};
		std::binary_semaphore release{0};
		bool timedOut = false;
	};
	thread_local SkeletonBlock* g_skeletonBlock = nullptr;

	class FakeDriverInput : public vr::IVRDriverInput
	{
	public:
		std::atomic<vr::VRInputComponentHandle_t> nextHandle{100};
		volatile float lastScalar = 0.0f;
		std::atomic<uint32_t> skeletonUpdates{0};
		volatile uint32_t booleanUpdates = 0;

		__declspec(noinline) vr::EVRInputError CreateBooleanComponent(vr::PropertyContainerHandle_t, const char*,
		                                                              vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle++;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateBooleanComponent(vr::VRInputComponentHandle_t, bool, double) override
		{
			booleanUpdates = booleanUpdates + 1;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateScalarComponent(vr::PropertyContainerHandle_t, const char*,
		                                                             vr::VRInputComponentHandle_t* pHandle, vr::EVRScalarType type,
		                                                             vr::EVRScalarUnits) override
		{
			if (type != vr::VRScalarType_Absolute) return vr::VRInputError_InvalidParam;
			*pHandle = nextHandle.fetch_add(1, std::memory_order_relaxed);
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateScalarComponent(vr::VRInputComponentHandle_t, float value, double) override
		{
			lastScalar = value;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateHapticComponent(vr::PropertyContainerHandle_t, const char*,
		                                                             vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle + 1000;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateSkeletonComponent(vr::PropertyContainerHandle_t, const char*, const char*, const char*,
		                                                               vr::EVRSkeletalTrackingLevel, const vr::VRBoneTransform_t*, uint32_t,
		                                                               vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle.fetch_add(1, std::memory_order_relaxed) + 2000;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateSkeletonComponent(vr::VRInputComponentHandle_t, vr::EVRSkeletalMotionRange,
		                                                               const vr::VRBoneTransform_t* bones, uint32_t count) override
		{
			skeletonUpdates.fetch_add(bones ? 1u : 2u, std::memory_order_relaxed);
			if (g_capturedSkeleton && bones && count == g_capturedSkeleton->size()) {
				g_receivedSkeleton = bones;
				std::memcpy(g_capturedSkeleton->data(), bones, sizeof(HandFrame));
			}
			if (g_skeletonBlock) {
				g_skeletonBlock->entered.release();
				g_skeletonBlock->timedOut = !g_skeletonBlock->release.try_acquire_for(std::chrono::seconds(5));
			}
			return vr::VRInputError_None;
		}
	};

	class FakeProperties : public vr::IVRProperties
	{
	public:
		vr::ETrackedPropertyError ReadPropertyBatch(vr::PropertyContainerHandle_t container, vr::PropertyRead_t* batch,
		                                            uint32_t count) override
		{
			for (uint32_t i = 0; i < count; ++i) {
				vr::PropertyRead_t& read = batch[i];
				int32_t role = container == kLeftController    ? vr::TrackedControllerRole_LeftHand
				               : container == kRightController ? vr::TrackedControllerRole_RightHand
				                                               : -1;
				if (read.prop != vr::Prop_ControllerRoleHint_Int32 || role < 0 || read.unBufferSize < sizeof(int32_t)) {
					read.eError = vr::TrackedProp_UnknownProperty;
					read.unTag = vr::k_unInvalidPropertyTag;
					read.unRequiredBufferSize = 0;
					continue;
				}
				std::memcpy(read.pvBuffer, &role, sizeof(int32_t));
				read.eError = vr::TrackedProp_Success;
				read.unTag = vr::k_unInt32PropertyTag;
				read.unRequiredBufferSize = sizeof(int32_t);
			}
			return vr::TrackedProp_Success;
		}
		vr::ETrackedPropertyError WritePropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyWrite_t*, uint32_t) override
		{
			return vr::TrackedProp_Success;
		}
		const char* GetPropErrorNameFromEnum(vr::ETrackedPropertyError) override { return "error"; }
		vr::PropertyContainerHandle_t TrackedDeviceToPropertyContainer(vr::TrackedDeviceIndex_t) override
		{
			return vr::k_ulInvalidPropertyContainer;
		}
	};

	class FakeContext : public vr::IVRDriverContext
	{
	public:
		FakeProperties properties;

		void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (error) *error = vr::VRInitError_None;
			if (std::strcmp(version, vr::IVRProperties_Version) == 0) return &properties;
			return this;
		}
		vr::DriverHandle_t GetDriverHandle() override { return 1; }
	};

	FakeContext g_context;
	FakeDriverInput g_fakeInput;
	vr::IVRDriverInput* g_input = &g_fakeInput;
	ServerTrackedDeviceProvider g_provider;
	FILE* g_log = nullptr;

	vr::EVRInitError InitContext()
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(&g_context);
		return vr::VRInitError_None;
	}

	long LogBytes()
	{
		std::fflush(g_log);
		return std::ftell(g_log);
	}

	vr::HmdQuaternion_t YawQuat(double radians)
	{
		return {std::cos(radians / 2), 0.0, std::sin(radians / 2), 0.0};
	}

	std::vector<vr::DriverPose_t> MakePoses(size_t count)
	{
		std::vector<vr::DriverPose_t> poses(count);
		for (size_t i = 0; i < count; ++i) {
			vr::DriverPose_t& p = poses[i];
			std::memset(&p, 0, sizeof p);
			const double t = (double)i / 1000.0;
			p.poseIsValid = true;
			p.deviceIsConnected = true;
			p.result = vr::TrackingResult_Running_OK;
			p.qWorldFromDriverRotation = {1, 0, 0, 0};
			p.qDriverFromHeadRotation = {1, 0, 0, 0};
			p.qRotation = YawQuat(0.3 * std::sin(t));
			p.vecPosition[0] = 0.2 * std::sin(t);
			p.vecPosition[1] = 1.1 + 0.01 * std::cos(3 * t);
			p.vecPosition[2] = 0.1 * std::cos(t);
			p.vecVelocity[0] = 0.2 * std::cos(t);
			p.poseTimeOffset = -0.016;
		}
		return poses;
	}

	protocol::AlignmentSpeedParams OverlayDefaultAlignment()
	{
		const double deg = 3.14159265358979323846 / 180.0;
		protocol::AlignmentSpeedParams p{};
		p.thr_rot_tiny = 0.49 * deg;
		p.thr_rot_small = 0.5 * deg;
		p.thr_rot_large = 5.0 * deg;
		p.thr_trans_tiny = 0.98 / 1000.0;
		p.thr_trans_small = 1.0 / 1000.0;
		p.thr_trans_large = 20.0 / 1000.0;
		p.align_speed_tiny = 1.0;
		p.align_speed_small = 1.0;
		p.align_speed_large = 2.0;
		return p;
	}

	protocol::SetDeviceTransform CalibratedTransform(uint32_t id, bool smooth)
	{
		protocol::SetDeviceTransform t(id, true, vr::HmdVector3d_t{0.12, -0.03, 0.4}, YawQuat(0.7), 1.0);
		t.smooth = smooth;
		return t;
	}

	protocol::FingerSmoothingConfig FingerConfig(uint8_t strength)
	{
		protocol::FingerSmoothingConfig c{};
		c.strength = strength;
		c.fingerMask = protocol::kAllFingersMask;
		return c;
	}

	double PosePathNs(const std::vector<vr::DriverPose_t>& source, int ops)
	{
		return 1e9 * perf::BestSecondsPerOp(7, ops, [&](int i) {
			       vr::DriverPose_t pose = source[i % source.size()];
			       g_provider.HandleDevicePoseUpdated(1 + (uint32_t)i % kDevices, pose);
		       });
	}

	void TestPosePath()
	{
		const auto poses = MakePoses(4096);
		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());

		for (uint32_t id = 1; id <= kDevices; ++id)
			g_provider.SetDeviceTransform(protocol::SetDeviceTransform(id, false));
		protocol::SmoothingParams off{0};
		g_provider.HandleSetSmoothingParams(off);
		PosePathNs(poses, 2000);
		perf::Budget("driver pose: passthrough (ns/pose)", PosePathNs(poses, 20000), 300.0, "ns");

		for (uint32_t id = 1; id <= kDevices; ++id)
			g_provider.SetDeviceTransform(CalibratedTransform(id, false));
		PosePathNs(poses, 2000);
		perf::Budget("driver pose: calibrated (ns/pose)", PosePathNs(poses, 20000), 1500.0, "ns");

		for (uint32_t id = 1; id <= kDevices; ++id)
			g_provider.SetDeviceTransform(CalibratedTransform(id, true));
		protocol::SmoothingParams half{50};
		g_provider.HandleSetSmoothingParams(half);
		PosePathNs(poses, 2000);
		const double smoothedNs = PosePathNs(poses, 20000);
		perf::Budget("driver pose: calibrated + smoothed (ns/pose)", smoothedNs, 2000.0, "ns");
		perf::Report("driver pose: core share at 8 devices x 1000 Hz (%)", smoothedNs * 8000.0 / 1e9 * 100.0, "%");

		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 100000; ++i) {
				vr::DriverPose_t pose = poses[i % poses.size()];
				g_provider.HandleDevicePoseUpdated(1 + (uint32_t)i % kDevices, pose);
			}
		});
		perf::Budget("driver pose: heap allocations per 100k poses", (double)heap.allocations, 0.0, "allocs");
	}

	int64_t g_headLockTicks = 1000000;

	int64_t HeadLockClock()
	{
		return g_headLockTicks;
	}

	double HeadLockFramePairNs(const std::vector<vr::DriverPose_t>& poses, int64_t stride, int ops)
	{
		return 1e9 * perf::BestSecondsPerOp(7, ops, [&](int i) {
			       g_headLockTicks += stride;
			       const vr::DriverPose_t& source = poses[i % poses.size()];
			       vr::DriverPose_t tracker = source;
			       g_provider.HandleDevicePoseUpdated(3, tracker);
			       vr::DriverPose_t hmd = source;
			       g_provider.HandleDevicePoseUpdated(0, hmd);
		       });
	}

	void TestHeadLockPath()
	{
		LARGE_INTEGER frequency{};
		QueryPerformanceFrequency(&frequency);
		const int64_t stride = frequency.QuadPart / 90;
		g_provider.*Get(driver_access::ProviderHeadLockClock{}) = &HeadLockClock;

		const auto poses = MakePoses(4096);
		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
		protocol::SmoothingParams off{0};
		g_provider.HandleSetSmoothingParams(off);
		g_provider.SetDeviceTransform(protocol::SetDeviceTransform(0, false));
		g_provider.SetDeviceTransform(protocol::SetDeviceTransform(3, true, {{0.01, -0.005, 0.02}}, YawQuat(0.025), 1.0));

		protocol::HeadLockConfig disable = protocol::DefaultHeadLockConfig();
		PERF_CHECK(g_provider.HandleSetHeadLock(disable));
		HeadLockFramePairNs(poses, stride, 2000);
		const double baselineNs = HeadLockFramePairNs(poses, stride, 20000);

		protocol::HeadLockConfig enable = protocol::DefaultHeadLockConfig();
		enable.enable = 1;
		enable.trackerId = 3;
		PERF_CHECK(g_provider.HandleSetHeadLock(enable));
		HeadLockFramePairNs(poses, stride, 4000);
		const double lockedNs = HeadLockFramePairNs(poses, stride, 20000);
		const double stepNs = lockedNs - baselineNs;
		perf::Budget("head-lock: snapshot + filter step per frame pair (ns)", stepNs, 5000.0, "ns");
		perf::Report("head-lock: frame pair without / with lock (ns)", lockedNs, "ns");

		protocol::HeadLockStatus status{};
		g_provider.HandleGetHeadLockStatus(status);
		PERF_CHECK(status.state == protocol::HeadLockLocked && status.deltaMm > 1.0f);

		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 100000; ++i) {
				g_headLockTicks += stride;
				const vr::DriverPose_t& source = poses[i % poses.size()];
				vr::DriverPose_t tracker = source;
				g_provider.HandleDevicePoseUpdated(3, tracker);
				vr::DriverPose_t hmd = source;
				g_provider.HandleDevicePoseUpdated(0, hmd);
			}
		});
		perf::Budget("head-lock: heap allocations per 100k frame pairs", (double)heap.allocations, 0.0, "allocs");

		PERF_CHECK(g_provider.HandleSetHeadLock(disable));
		for (int i = 0; i < 90 * 60; ++i) {
			g_headLockTicks += stride;
			vr::DriverPose_t hmd = poses[i % poses.size()];
			g_provider.HandleDevicePoseUpdated(0, hmd);
		}
		g_provider.*Get(driver_access::ProviderHeadLockClock{}) = nullptr;
		g_provider.SetDeviceTransform(protocol::SetDeviceTransform(3, false));
	}

	void TestPoseShmem()
	{
		const std::string name = "SpaceCalibratorPerfTest" + std::to_string(GetCurrentProcessId());
		protocol::DriverPoseShmem writer;
		protocol::DriverPoseShmem reader;
		PERF_CHECK(writer.Create(name.c_str()));
		reader.Open(name.c_str());

		const auto poses = MakePoses(1024);
		const double writeNs = 1e9 * perf::BestSecondsPerOp(7, 20000, [&](int i) { writer.SetPose(1 + i % kDevices, poses[i % 1024]); });
		perf::Budget("pose shmem: write (ns/pose)", writeNs, 1000.0, "ns");

		uint64_t seen = 0;
		reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose&) { ++seen; });
		const double readNs =
		    1e9 * perf::BestSecondsPerOp(7, 50, [&](int i) {
			    for (int k = 0; k < 500; ++k)
				    writer.SetPose(1 + k % kDevices, poses[k]);
			    reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& p) { seen += (uint64_t)p.deviceId; });
		    });
		perf::Report("pose shmem: write 500 + read 500 (us per overlay tick)", readNs / 1000.0, "us");

		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 10000; ++i)
				writer.SetPose(1 + i % kDevices, poses[i % 1024]);
			for (int i = 0; i < 20; ++i)
				reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& p) { seen += (uint64_t)p.deviceId; });
		});
		perf::Budget("pose shmem: heap allocations per 10k writes + 20 reads", (double)heap.allocations, 0.0, "allocs");

		const HANDLE mapping = OpenFileMappingA(FILE_MAP_READ, FALSE, name.c_str());
		PERF_CHECK(mapping != nullptr);
		if (mapping) {
			const void* view = MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, 0);
			MEMORY_BASIC_INFORMATION memory{};
			const bool queried = view && VirtualQuery(view, &memory, sizeof(memory));
			PERF_CHECK(queried);
			if (queried) perf::Budget("pose shmem: mapped ring size (MiB)", (double)memory.RegionSize / (1024.0 * 1024.0), 21.0, "MiB");
			if (view) UnmapViewOfFile(view);
			CloseHandle(mapping);
		}
		PERF_CHECK(seen > 0);
	}

	std::vector<vr::VRBoneTransform_t> MakeHandFrame(int frame)
	{
		std::vector<vr::VRBoneTransform_t> bones(spacecal::skeletal::kFingerBoneCount);
		for (uint32_t b = 0; b < bones.size(); ++b) {
			const double a = 0.01 * b + 0.002 * frame;
			bones[b].position = {{(float)(0.01 * b), (float)(0.02 * std::sin(a)), (float)(0.01 * std::cos(a)), 1.0f}};
			bones[b].orientation = {(float)std::cos(a / 2), (float)std::sin(a / 2), 0.0f, 0.0f};
		}
		return bones;
	}

	std::string ReadLogSince(long start)
	{
		const long end = LogBytes();
		if (start < 0 || end < start || std::fseek(g_log, start, SEEK_SET) != 0) return {};
		std::string lines((size_t)(end - start), '\0');
		lines.resize(std::fread(lines.data(), 1, lines.size(), g_log));
		std::fseek(g_log, end, SEEK_SET);
		return lines;
	}

	vr::VRInputComponentHandle_t CreateHand(bool right, vr::PropertyContainerHandle_t container)
	{
		vr::VRInputComponentHandle_t handle = vr::k_ulInvalidInputComponentHandle;
		g_input->CreateSkeletonComponent(container, right ? "/input/skeleton/right" : "/input/skeleton/left",
		                                 right ? "/skeleton/hand/right" : "/skeleton/hand/left", "/pose/raw", vr::VRSkeletalTracking_Full,
		                                 nullptr, 0, &handle);
		return handle;
	}

	HandFrame MakeTestHand(float position)
	{
		HandFrame frame{};
		for (auto& bone : frame) {
			bone.position = {{position, 0.0f, 0.0f, 1.0f}};
			bone.orientation = {std::cos(position / 2.0f), std::sin(position / 2.0f), 0.0f, 0.0f};
		}
		return frame;
	}

	struct CapturedHand
	{
		HandFrame frame{};
		bool passedThrough = false;
	};

	CapturedHand CaptureHand(vr::VRInputComponentHandle_t handle, vr::EVRSkeletalMotionRange range, const HandFrame& pose)
	{
		CapturedHand result;
		g_receivedSkeleton = nullptr;
		g_capturedSkeleton = &result.frame;
		g_input->UpdateSkeletonComponent(handle, range, pose.data(), (uint32_t)pose.size());
		g_capturedSkeleton = nullptr;
		result.passedThrough = g_receivedSkeleton == pose.data();
		return result;
	}

	void CheckFinger(const HandFrame& frame, int bone, float expected)
	{
		PERF_CHECK(std::abs(frame[bone].position.v[0] - expected) < 0.00001f);
		PERF_CHECK(std::abs(frame[bone].orientation.w - std::cos(expected / 2.0f)) < 0.00001f);
		PERF_CHECK(std::abs(frame[bone].orientation.x - std::sin(expected / 2.0f)) < 0.00001f);
	}

	void TestSkeletalHandleHistory()
	{
		const long start = LogBytes();
		spacecal::skeletal_hook::SetFixedStepSecondsForTest(1.0 / spacecal::skeletal::kReferenceRateHz);
		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		const float alpha = spacecal::skeletal::SmoothnessToAlpha(60);
		const std::array ranges{kWithController, kWithoutController};
		std::array handles{CreateHand(false, kLeftController), CreateHand(true, kRightController), vr::VRInputComponentHandle_t{},
		                   vr::VRInputComponentHandle_t{}};
		auto position = [](size_t handle, size_t range) {
			return -0.9f + 0.35f * (float)handle + 0.15f * (float)range;
		};

		for (size_t h = 0; h < 2; ++h) {
			for (size_t r = 0; r < ranges.size(); ++r) {
				const float value = position(h, r);
				CheckFinger(CaptureHand(handles[h], ranges[r], MakeTestHand(value)).frame, 2, value);
			}
		}

		g_provider.SetFingerSmoothingConfig(FingerConfig(0));
		PERF_CHECK(CaptureHand(handles[1], kWithController, MakeTestHand(0.2f)).passedThrough);
		handles[2] = CreateHand(false, 21);
		handles[3] = CreateHand(true, 22);
		g_provider.SetFingerSmoothingConfig(FingerConfig(60));

		size_t misses = 0;
		for (size_t step = 0; step < 3; ++step) {
			if (step == 2) spacecal::skeletal_hook::MarkFingersNeedReseed(1u << 0 | 1u << 5);
			for (size_t r = 0; r < ranges.size(); ++r) {
				for (size_t h = 0; h < handles.size(); ++h) {
					const float seed = position(h, r) + 0.3f;
					const float value = seed + 0.3f * (float)step;
					const auto result = CaptureHand(handles[h], ranges[r], MakeTestHand(value));
					misses += result.passedThrough;
					const float filtered = step == 0 ? seed : seed + 0.3f * alpha;
					CheckFinger(result.frame, 0, value);
					CheckFinger(result.frame, 2, step == 2 ? value : filtered);
					CheckFinger(result.frame, 6, step == 2 ? filtered + (value - filtered) * alpha : filtered);
				}
			}
		}

		const long steadyStart = LogBytes();
		const HandFrame pose = MakeTestHand(0.4f);
		for (int i = 0; i < 64000; ++i)
			g_input->UpdateSkeletonComponent(handles[i % 4], ranges[(i / 4) % 2], pose.data(), (uint32_t)pose.size());

		const auto logs = ReadLogSince(start);
		const auto steadyLogs = ReadLogSince(steadyStart);
		std::printf(
		    "Skeletal replacement replay: %zu misses across 24 checked updates, %zu log lines total, %zu during 64000 steady updates\n",
		    misses, (size_t)std::count(logs.begin(), logs.end(), '\n'), (size_t)std::count(steadyLogs.begin(), steadyLogs.end(), '\n'));
		PERF_CHECK(misses == 0);
		PERF_CHECK(logs.find("unknown-handle") == std::string::npos);
		PERF_CHECK(logs.find("handle_map(") == std::string::npos);
		PERF_CHECK(logs.find("verbose ") == std::string::npos);
		PERF_CHECK(steadyLogs.empty());
		spacecal::skeletal_hook::SetFixedStepSecondsForTest(0.0);
	}

	void TestSkeletalDisabledFastPathAndConfigRefresh()
	{
		spacecal::skeletal_hook::SetFixedStepSecondsForTest(1.0 / spacecal::skeletal::kReferenceRateHz);
		const auto left = CreateHand(false, kLeftController);

		g_provider.SetFingerSmoothingConfig(FingerConfig(0));
		PERF_CHECK(!g_provider.IsFingerSmoothingEnabled());
		PERF_CHECK(g_provider.GetFingerSmoothingConfig().strength == 0);
		PERF_CHECK(g_provider.GetFingerSmoothingConfig().strength == 0);
		PERF_CHECK(CaptureHand(left, kWithController, MakeTestHand(0.25f)).passedThrough);

		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		PERF_CHECK(g_provider.IsFingerSmoothingEnabled());
		PERF_CHECK(g_provider.GetFingerSmoothingConfig().strength == 60);
		const float alpha = spacecal::skeletal::SmoothnessToAlpha(60);
		const auto seeded = CaptureHand(left, kWithController, MakeTestHand(0.1f));
		PERF_CHECK(!seeded.passedThrough);
		CheckFinger(seeded.frame, 2, 0.1f);
		const auto smoothed = CaptureHand(left, kWithController, MakeTestHand(0.5f));
		PERF_CHECK(!smoothed.passedThrough);
		CheckFinger(smoothed.frame, 2, 0.1f + 0.4f * alpha);

		g_provider.SetFingerSmoothingConfig(FingerConfig(0));
		PERF_CHECK(!g_provider.IsFingerSmoothingEnabled());
		PERF_CHECK(g_provider.GetFingerSmoothingConfig().strength == 0);
		PERF_CHECK(CaptureHand(left, kWithController, MakeTestHand(0.9f)).passedThrough);

		protocol::FingerSmoothingConfig thumbOnly{};
		thumbOnly.strength = 0;
		thumbOnly.fingerMask = static_cast<uint16_t>(1u << protocol::FingerBit(0, 0));
		thumbOnly.perFinger[protocol::FingerBit(0, 0)] = 60;
		g_provider.SetFingerSmoothingConfig(thumbOnly);
		PERF_CHECK(g_provider.IsFingerSmoothingEnabled());
		PERF_CHECK(g_provider.GetFingerSmoothingConfig().perFinger[0] == 60);
		const auto thumbSeed = CaptureHand(left, kWithController, MakeTestHand(0.2f));
		PERF_CHECK(!thumbSeed.passedThrough);
		CheckFinger(thumbSeed.frame, 2, 0.2f);
		const auto thumbSmooth = CaptureHand(left, kWithController, MakeTestHand(0.6f));
		PERF_CHECK(!thumbSmooth.passedThrough);
		CheckFinger(thumbSmooth.frame, 2, 0.2f + 0.4f * alpha);
		CheckFinger(thumbSmooth.frame, 6, 0.6f);

		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		spacecal::skeletal_hook::SetFixedStepSecondsForTest(0.0);
	}

	vr::VRInputComponentHandle_t TestSkeletalConcurrentTeardown()
	{
		namespace gate = spacecal::hook_gate;
		namespace hook = spacecal::skeletal_hook;
		using namespace std::chrono_literals;
		const long start = LogBytes();
		const auto common = CreateHand(false, 30);
		const HandFrame pose = MakeTestHand(0.7f);
		constexpr int workers = 4;
		constexpr int handlesPerWorker = 64;
		constexpr int updatePairs = 16;
		std::atomic<size_t> misses{0};
		std::atomic<bool> inputsDone{false};
		size_t reseedRequests = 0;
		std::barrier startWorkers(workers + 1);
		std::array<std::thread, workers> inputs;
		for (int i = 0; i < workers; ++i) {
			inputs[i] = std::thread([&, i] {
				startWorkers.arrive_and_wait();
				for (int j = 0; j < handlesPerWorker; ++j) {
					const auto handle = CreateHand((i + j) % 2 == 1, 100 + i * handlesPerWorker + j);
					for (int k = 0; k < updatePairs; ++k) {
						const auto range = k % 2 == 0 ? kWithController : kWithoutController;
						if (CaptureHand(handle, range, pose).passedThrough) misses.fetch_add(1);
						if (CaptureHand(common, range, pose).passedThrough) misses.fetch_add(1);
					}
				}
			});
		}
		std::thread reseed([&] {
			startWorkers.arrive_and_wait();
			do {
				hook::MarkFingersNeedReseed((uint16_t)(1u << (reseedRequests % 10)));
				if (++reseedRequests % 32 == 0) std::this_thread::yield();
			} while (reseedRequests < 10000 || !inputsDone.load());
		});
		for (auto& input : inputs)
			input.join();
		inputsDone.store(true);
		reseed.join();
		PERF_CHECK(misses.load() == 0);
		PERF_CHECK(ReadLogSince(start).find("unknown-handle") == std::string::npos);

		SkeletonBlock block;
		std::thread held([&] {
			g_skeletonBlock = &block;
			CaptureHand(common, kWithController, pose);
		});
		PERF_CHECK(block.entered.try_acquire_for(2s));
		std::binary_semaphore returned{0};
		std::thread second([&] {
			CaptureHand(common, kWithController, pose);
			returned.release();
		});
		PERF_CHECK(returned.try_acquire_for(1s));
		gate::Close();
		const bool drained = gate::Drain(20);
		PERF_CHECK(drained && gate::InFlight() == 0);
		if (drained) hook::Shutdown();

		std::atomic<bool> stop{false};
		std::atomic<size_t> lateUpdates{0};
		std::binary_semaphore lateStarted{0};
		std::thread late([&] {
			const auto lateHandle = CreateHand(true, 400);
			lateStarted.release();
			do {
				hook::MarkFingersNeedReseed(1u);
				if (CaptureHand(common, kWithoutController, pose).passedThrough) lateUpdates.fetch_add(1);
				if (CaptureHand(lateHandle, kWithController, pose).passedThrough) lateUpdates.fetch_add(1);
			} while (!stop.load());
		});
		PERF_CHECK(lateStarted.try_acquire_for(2s));
		block.release.release();
		held.join();
		second.join();
		PERF_CHECK(!block.timedOut);
		stop.store(true);
		late.join();
		PERF_CHECK(lateUpdates.load() > 0);
		PERF_CHECK(gate::InFlight() == 0);
		std::printf("Skeletal concurrency: %d registrations, %d checked updates, %zu reseed requests, %zu misses\n",
		            workers * handlesPerWorker, 2 * workers * handlesPerWorker * updatePairs, reseedRequests, misses.load());

		if (drained) hook::Init(&g_provider);
		gate::Reopen();
		return common;
	}

	void TestSkeletalUnknownRate(vr::VRInputComponentHandle_t oldHandle)
	{
		const long start = LogBytes();
		const auto handle = CreateHand(true, 31);
		const HandFrame pose = MakeTestHand(-0.3f);
		size_t passedThrough = 0;
		for (int i = 0; i < 10000; ++i) {
			passedThrough += CaptureHand(oldHandle, kWithController, pose).passedThrough;
			g_input->UpdateSkeletonComponent(handle, kWithController, nullptr, 0);
		}
		const auto logs = ReadLogSince(start);
		PERF_CHECK(passedThrough == 10000);
		PERF_CHECK(std::count(logs.begin(), logs.end(), '\n') == 3);
		PERF_CHECK(logs.find("unknown-handle") != std::string::npos);
		PERF_CHECK(logs.find("Invalid transforms") != std::string::npos);
	}

	void TestSkeletalVerboseLogging()
	{
		namespace gate = spacecal::hook_gate;
		namespace hook = spacecal::skeletal_hook;
		gate::Close();
		const bool drained = gate::Drain(2000);
		PERF_CHECK(drained);
		if (drained) {
			hook::Shutdown();
			SetEnvironmentVariableA("SPACECAL_DRIVER_VERBOSE", "1");
			hook::Init(&g_provider);
			SetEnvironmentVariableA("SPACECAL_DRIVER_VERBOSE", nullptr);
		}
		gate::Reopen();
		if (!drained) return;

		const auto handle = CreateHand(true, 32);
		const HandFrame pose = MakeTestHand(0.8f);
		const long start = LogBytes();
		for (int i = 0; i < 2000; ++i)
			g_input->UpdateSkeletonComponent(handle, kWithController, pose.data(), (uint32_t)pose.size());
		const auto logs = ReadLogSince(start);
		PERF_CHECK(std::count(logs.begin(), logs.end(), '\n') == 3);
		PERF_CHECK(logs.find("[skeletal] motion handle=") != std::string::npos);
		PERF_CHECK(logs.find("handle_map(1 entries)") != std::string::npos);
		PERF_CHECK(logs.find("hand=right container=32") != std::string::npos);
	}

	void TestSkeletalHook()
	{
		spacecal::skeletal_hook::Init(&g_provider);
		PERF_CHECK(spacecal::skeletal_hook::TryInstallPublicHooks(g_input));
		vr::VRInputComponentHandle_t left = 0;
		g_input->CreateSkeletonComponent(kLeftController, "/input/skeleton/left", "/skeleton/hand/left", "/pose/raw",
		                                 vr::VRSkeletalTracking_Full, nullptr, 0, &left);

		std::vector<std::vector<vr::VRBoneTransform_t>> frames;
		frames.reserve(64);
		for (int f = 0; f < 64; ++f)
			frames.push_back(MakeHandFrame(f));

		auto update = [&](int i) {
			g_input->UpdateSkeletonComponent(left, vr::VRSkeletalMotionRange_WithController, frames[i % frames.size()].data(),
			                                 spacecal::skeletal::kFingerBoneCount);
		};

		g_provider.SetFingerSmoothingConfig(FingerConfig(0));
		for (int i = 0; i < 100; ++i)
			update(i);
		perf::Budget("finger hook: off (ns/hand frame)", 1e9 * perf::BestSecondsPerOp(7, 20000, update), 1000.0, "ns");

		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		for (int i = 0; i < 100; ++i)
			update(i);
		perf::Budget("finger hook: smoothing (ns/hand frame)", 1e9 * perf::BestSecondsPerOp(7, 20000, update), 5000.0, "ns");

		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 20000; ++i)
				update(i);
		});
		perf::Budget("finger hook: heap allocations per 20k frames", (double)heap.allocations, 0.0, "allocs");
		PERF_CHECK(g_fakeInput.skeletonUpdates > 0);
	}

	void TestStickHook()
	{
		spacecal::stick_hook::Init();
		PERF_CHECK(spacecal::stick_hook::TryInstallPublicHooks(g_input));
		vr::VRInputComponentHandle_t axes[4] = {};
		g_input->CreateScalarComponent(kLeftController, "/input/joystick/x", &axes[0], vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		g_input->CreateScalarComponent(kLeftController, "/input/joystick/y", &axes[1], vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		g_input->CreateScalarComponent(kRightController, "/input/thumbstick/x", &axes[2], vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		g_input->CreateScalarComponent(kRightController, "/input/thumbstick/y", &axes[3], vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);

		auto update = [&](int i) {
			g_input->UpdateScalarComponent(axes[i & 3], (float)((i >> 2) % 200 - 100) / 100.0f, 0.0);
		};

		protocol::StickSmoothingConfig off{};
		spacecal::stick_hook::SetConfig(off);
		for (int i = 0; i < 100; ++i)
			update(i);
		perf::Budget("stick hook: off (ns/axis update)", 1e9 * perf::BestSecondsPerOp(7, 50000, update), 1000.0, "ns");

		protocol::StickSmoothingConfig on{{{2400, 900, 100, 0}, {2400, 900, 100, 0}}};
		spacecal::stick_hook::SetConfig(on);
		for (int i = 0; i < 100; ++i)
			update(i);
		perf::Budget("stick hook: easing (ns/axis update)", 1e9 * perf::BestSecondsPerOp(7, 50000, update), 1000.0, "ns");
		perf::Budget("stick hook: RunFrame pump, 4 axes (ns/frame)",
		             1e9 * perf::BestSecondsPerOp(7, 50000, [](int) { spacecal::stick_hook::Pump(); }), 1000.0, "ns");

		const auto heap = perf::MeasureHeap([&] {
			for (int i = 0; i < 50000; ++i) {
				update(i);
				if ((i & 7) == 0) spacecal::stick_hook::Pump();
			}
		});
		perf::Budget("stick hook: heap allocations per 50k updates", (double)heap.allocations, 0.0, "allocs");
	}

	void ApplyOverlayProfileOnce()
	{
		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
		protocol::SmoothingParams smoothing{40};
		g_provider.HandleSetSmoothingParams(smoothing);
		g_provider.SetFingerSmoothingConfig(FingerConfig(30));
		protocol::StickSmoothingConfig sticks{{{800, 300, 100, 0}, {}}};
		spacecal::stick_hook::SetConfig(sticks);
		for (uint32_t id = 1; id <= kDevices; ++id)
			g_provider.SetDeviceTransform(CalibratedTransform(id, true));
	}

	void TestSteadyStateProfileReapply()
	{
		ApplyOverlayProfileOnce();
		const long before = LogBytes();
		const auto heap = perf::MeasureHeap([&] {
			for (int second = 0; second < 600; ++second)
				ApplyOverlayProfileOnce();
		});
		const long grown = LogBytes() - before;
		perf::Budget("profile re-apply x600: driver log growth (bytes)", (double)grown, 0.0, "bytes");
		perf::Budget("profile re-apply x600: heap allocations", (double)heap.allocations, 0.0, "allocs");
	}

	void Ipc(const protocol::Request& request, protocol::Response& response)
	{
		IPCServer& server = g_provider.*Get(driver_access::ProviderServer{});
		(server.*Get(driver_access::ServerHandleRequest{}))(request, response);
	}

	enum class HammerMode
	{
		Identical,
		Changing
	};

	class IpcHammer
	{
	public:
		explicit IpcHammer(HammerMode mode) : mode(mode), started(perf::QpcSeconds())
		{
			worker = std::thread([this] { Run(); });
		}

		~IpcHammer() { Stop(); }

		void Stop()
		{
			if (!worker.joinable()) return;
			stop.store(true, std::memory_order_relaxed);
			worker.join();
			elapsed = perf::QpcSeconds() - started;
		}

		double RequestsPerSecond() const { return elapsed > 0 ? (double)count.load() / elapsed : 0.0; }

	private:
		void Run()
		{
			protocol::Response response;
			uint64_t n = 0;
			while (!stop.load(std::memory_order_relaxed)) {
				const bool flip = mode == HammerMode::Changing && ((n >> 12) & 1) != 0;
				switch (n % 6) {
					case 0:
					case 1: {
						protocol::Request r(protocol::RequestSetDeviceTransform);
						r.setDeviceTransform = CalibratedTransform(1 + (uint32_t)((n / 6) % kDevices), true);
						if (mode == HammerMode::Changing) {
							r.setDeviceTransform.translation.v[0] += (n & 2) ? 0.001 : 0.0;
							r.setDeviceTransform.lerp = true;
						}
						Ipc(r, response);
						break;
					}
					case 2: {
						protocol::Request r(protocol::RequestGetSmoothingStats);
						r.getSmoothingStats.openVRID = 1 + (uint32_t)(n % kDevices);
						Ipc(r, response);
						break;
					}
					case 3: {
						protocol::Request r(protocol::RequestSetSmoothingParams);
						r.setSmoothingParams.strength = flip ? 51 : 50;
						Ipc(r, response);
						break;
					}
					case 4: {
						protocol::Request r(protocol::RequestSetFingerSmoothing);
						r.setFingerSmoothing = FingerConfig(flip ? 61 : 60);
						Ipc(r, response);
						break;
					}
					default: {
						protocol::Request r(protocol::RequestSetStickSmoothing);
						r.setStickSmoothing = {{{2400, 900, 100, 0}, {2400, (uint16_t)(flip ? 901 : 900), 100, 0}}};
						Ipc(r, response);
						break;
					}
				}
				++n;
				count.store(n, std::memory_order_relaxed);
			}
		}

		HammerMode mode;
		double started;
		double elapsed = 0;
		std::atomic<bool> stop{false};
		std::atomic<uint64_t> count{0};
		std::thread worker;
	};

	void ApplyTailBaseline()
	{
		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
		protocol::SmoothingParams half{50};
		g_provider.HandleSetSmoothingParams(half);
		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		protocol::StickSmoothingConfig sticks{{{2400, 900, 100, 0}, {2400, 900, 100, 0}}};
		spacecal::stick_hook::SetConfig(sticks);
		for (uint32_t id = 1; id <= kDevices; ++id)
			g_provider.SetDeviceTransform(CalibratedTransform(id, true));
	}

	uint32_t Rng(uint32_t& s)
	{
		s ^= s << 13;
		s ^= s >> 17;
		s ^= s << 5;
		return s;
	}

	void TestIpcFuzz()
	{
		ApplyTailBaseline();
		protocol::Response response;

		protocol::Request oob(protocol::RequestSetDeviceTransform);
		oob.setDeviceTransform = CalibratedTransform(0xFFFFFFFFu, true);
		Ipc(oob, response);
		oob.setDeviceTransform.openVRID = vr::k_unMaxTrackedDeviceCount;
		Ipc(oob, response);

		protocol::Request nan(protocol::RequestSetDeviceTransform);
		nan.setDeviceTransform = CalibratedTransform(3, true);
		const double inf = std::numeric_limits<double>::infinity();
		const double qnan = std::numeric_limits<double>::quiet_NaN();
		nan.setDeviceTransform.translation = {qnan, inf, -inf};
		nan.setDeviceTransform.rotation = {qnan, qnan, qnan, qnan};
		nan.setDeviceTransform.scale = qnan;
		Ipc(nan, response);
		{
			vr::DriverPose_t pose = MakePoses(1)[0];
			g_provider.HandleDevicePoseUpdated(3, pose);
			PERF_CHECK(std::isfinite(pose.vecWorldFromDriverTranslation[0]) && std::isfinite(pose.vecWorldFromDriverTranslation[1]) &&
			           std::isfinite(pose.vecWorldFromDriverTranslation[2]) && std::isfinite(pose.qWorldFromDriverRotation.w));
		}
		g_provider.SetDeviceTransform(CalibratedTransform(3, true));

		protocol::Request stats(protocol::RequestGetSmoothingStats);
		stats.getSmoothingStats.openVRID = 0xFFFFFFFFu;
		response = protocol::Response(protocol::ResponseInvalid);
		Ipc(stats, response);
		PERF_CHECK(response.type == protocol::ResponseSmoothingStats);
		PERF_CHECK(response.smoothingStats.active == false);

		protocol::Request badFinger(protocol::RequestSetFingerSmoothing);
		badFinger.setFingerSmoothing.strength = 255;
		for (auto& v : badFinger.setFingerSmoothing.perFinger)
			v = 255;
		badFinger.setFingerSmoothing.fingerMask = 0xFFFF;
		Ipc(badFinger, response);

		protocol::Request badStick(protocol::RequestSetStickSmoothing);
		badStick.setStickSmoothing = {{{0xFFFF, 0xFFFF, 255, 0, 0xFFFF}, {0, 0, 0, 0, 0}}};
		Ipc(badStick, response);

		uint32_t seed = 0x9E3779B9u;
		const int iterations = 300000;
		for (int i = 0; i < iterations; ++i) {
			protocol::Request r;
			uint8_t* bytes = reinterpret_cast<uint8_t*>(&r);
			for (size_t b = 0; b < sizeof r; ++b)
				bytes[b] = (uint8_t)Rng(seed);
			r.type = (protocol::RequestType)(Rng(seed) % 12);
			Ipc(r, response);
		}
		g_provider.SetFingerSmoothingConfig(FingerConfig(60));
		ApplyTailBaseline();
		driver_access::ClearDebugOffset(g_provider);
		perf::Report("IPC fuzz: random/oob/NaN requests survived", (double)(iterations + 7), "requests");

		const uint32_t probeId = kDevices + 1;
		const protocol::SetDeviceTransform probe = CalibratedTransform(probeId, false);
		g_provider.SetDeviceTransform(probe);
		const vr::DriverPose_t input = MakePoses(1)[0];
		vr::DriverPose_t pose = input;
		g_provider.HandleDevicePoseUpdated(probeId, pose);
		bool unshifted = true;
		bool calibrated = true;
		for (int i = 0; i < 3; ++i) {
			unshifted = unshifted && pose.vecPosition[i] == input.vecPosition[i];
			calibrated = calibrated && std::fabs(pose.vecWorldFromDriverTranslation[i] - probe.translation.v[i]) < 1e-9;
		}
		calibrated = calibrated && std::fabs(pose.qWorldFromDriverRotation.w - probe.rotation.w) < 1e-9 &&
		             std::fabs(pose.qWorldFromDriverRotation.y - probe.rotation.y) < 1e-9;
		PERF_CHECK(unshifted);
		PERF_CHECK(calibrated);
	}

	void TestPoseTail()
	{
		ApplyTailBaseline();
		const auto poses = MakePoses(4096);
		std::vector<uint64_t> samples(200000);
		auto op = [&](int i) {
			vr::DriverPose_t pose = poses[i % poses.size()];
			g_provider.HandleDevicePoseUpdated(1 + (uint32_t)i % kDevices, pose);
		};
		driverlat::Measure(samples, op);
		driverlat::Print("pose path: timer overhead only", driverlat::Measure(samples, [](int) {}));
		const auto alone = driverlat::Measure(samples, op);
		driverlat::Print("pose path: calibrated+smoothed, alone", alone);
		perf::Budget("pose path tail: p50 alone (ns)", alone.p50Ns, 10000.0, "ns");

		for (HammerMode mode : {HammerMode::Identical, HammerMode::Changing}) {
			IpcHammer hammer(mode);
			const auto contended = driverlat::Measure(samples, op);
			const auto heap = perf::MeasureHeap([&] {
				for (int i = 0; i < 20000; ++i)
					op(i);
			});
			hammer.Stop();
			const bool same = mode == HammerMode::Identical;
			driverlat::Print(same ? "pose path: + IPC hammer (identical requests)" : "pose path: + IPC hammer (changing requests)",
			                 contended);
			perf::Report(same ? "pose path: IPC hammer rate, identical (req/s)" : "pose path: IPC hammer rate, changing (req/s)",
			             hammer.RequestsPerSecond(), "req/s");
			perf::Budget(same ? "pose path tail: p50 + identical hammer (ns)" : "pose path tail: p50 + changing hammer (ns)",
			             contended.p50Ns, 10000.0, "ns");
			perf::Budget("pose path: heap allocations per 20k poses under IPC load", (double)heap.allocations, 0.0, "allocs");
		}
		ApplyTailBaseline();
	}

	void TestSkeletalTail()
	{
		ApplyTailBaseline();
		vr::VRInputComponentHandle_t left = 0;
		vr::VRInputComponentHandle_t right = 0;
		g_input->CreateSkeletonComponent(kLeftController, "/input/skeleton/left", "/skeleton/hand/left", "/pose/raw",
		                                 vr::VRSkeletalTracking_Full, nullptr, 0, &left);
		g_input->CreateSkeletonComponent(kRightController, "/input/skeleton/right", "/skeleton/hand/right", "/pose/raw",
		                                 vr::VRSkeletalTracking_Full, nullptr, 0, &right);
		std::vector<std::vector<vr::VRBoneTransform_t>> frames;
		frames.reserve(64);
		for (int f = 0; f < 64; ++f)
			frames.push_back(MakeHandFrame(f));
		auto update = [&](vr::VRInputComponentHandle_t handle, int i) {
			g_input->UpdateSkeletonComponent(handle, vr::VRSkeletalMotionRange_WithController, frames[i % frames.size()].data(),
			                                 spacecal::skeletal::kFingerBoneCount);
		};

		std::vector<uint64_t> samples(100000);
		driverlat::Measure(samples, [&](int i) { update(left, i); });
		driverlat::Print("finger hook: smoothing, one hand alone", driverlat::Measure(samples, [&](int i) { update(left, i); }));

		{
			std::atomic<bool> stop{false};
			std::thread other([&] {
				int i = 0;
				while (!stop.load(std::memory_order_relaxed))
					update(right, i++);
			});
			const auto both = driverlat::Measure(samples, [&](int i) { update(left, i); });
			stop.store(true);
			other.join();
			driverlat::Print("finger hook: left while right hand runs on 2nd thread", both);
			perf::Budget("finger hook tail: p50 with both hands (ns)", both.p50Ns, 20000.0, "ns");
		}

		for (HammerMode mode : {HammerMode::Identical, HammerMode::Changing}) {
			IpcHammer hammer(mode);
			const auto contended = driverlat::Measure(samples, [&](int i) { update(left, i); });
			hammer.Stop();
			driverlat::Print(mode == HammerMode::Identical ? "finger hook: + IPC hammer (identical requests)"
			                                               : "finger hook: + IPC hammer (changing requests)",
			                 contended);
		}
		ApplyTailBaseline();
	}

	void TestStickTail()
	{
		ApplyTailBaseline();
		vr::VRInputComponentHandle_t axis = 0;
		g_input->CreateScalarComponent(kLeftController, "/input/joystick/x", &axis, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		auto update = [&](int i) {
			g_input->UpdateScalarComponent(axis, (float)((i >> 2) % 200 - 100) / 100.0f, 0.0);
		};

		std::vector<uint64_t> samples(200000);
		driverlat::Measure(samples, update);
		driverlat::Print("stick hook: easing, alone", driverlat::Measure(samples, update));

		std::atomic<bool> stop{false};
		std::thread frameLoop([&] {
			double next = perf::QpcSeconds();
			while (!stop.load(std::memory_order_relaxed)) {
				spacecal::stick_hook::Pump();
				next += 0.001;
				while (perf::QpcSeconds() < next && !stop.load(std::memory_order_relaxed))
					std::this_thread::yield();
			}
		});
		driverlat::Print("stick hook: + RunFrame pump at 1 kHz", driverlat::Measure(samples, update));
		for (HammerMode mode : {HammerMode::Identical, HammerMode::Changing}) {
			IpcHammer hammer(mode);
			const auto contended = driverlat::Measure(samples, update);
			hammer.Stop();
			driverlat::Print(mode == HammerMode::Identical ? "stick hook: + pump + IPC hammer (identical)"
			                                               : "stick hook: + pump + IPC hammer (changing)",
			                 contended);
			perf::Budget("stick hook tail: p50 under pump + IPC load (ns)", contended.p50Ns, 10000.0, "ns");
		}
		stop.store(true);
		frameLoop.join();
		ApplyTailBaseline();
	}

	void TestStickNonStickFastPathAndReregister()
	{
		namespace gate = spacecal::hook_gate;
		auto resetStickHook = [] {
			gate::Close();
			const bool drained = gate::Drain(2000);
			PERF_CHECK(drained);
			if (drained) {
				spacecal::stick_hook::Shutdown();
				spacecal::stick_hook::Init();
			}
			gate::Reopen();
		};

		resetStickHook();
		vr::VRInputComponentHandle_t trigger = 0, grip = 0, trackpad = 0, stickX = 0;
		g_input->CreateScalarComponent(kLeftController, "/input/trigger/value", &trigger, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedOneSided);
		g_input->CreateScalarComponent(kLeftController, "/input/grip/value", &grip, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedOneSided);
		g_input->CreateScalarComponent(kRightController, "/input/trackpad/x", &trackpad, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		g_input->CreateScalarComponent(kLeftController, "/input/joystick/x", &stickX, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);

		protocol::StickSmoothingConfig active{{{2400, 900, 100, 0}, {2400, 900, 100, 0}}};
		spacecal::stick_hook::SetConfig(active);

		g_input->UpdateScalarComponent(trigger, 0.73f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar == 0.73f);
		g_input->UpdateScalarComponent(grip, 0.41f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar == 0.41f);
		g_input->UpdateScalarComponent(trackpad, -0.85f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar == -0.85f);

		perf::Budget(
		    "stick hook: non-stick scalar passthrough (ns/update)",
		    1e9 * perf::BestSecondsPerOp(7, 50000, [&](int i) { g_input->UpdateScalarComponent(trigger, (float)(i & 63) / 63.0f, 0.0); }),
		    1000.0, "ns");
		spacecal::stick_hook::Pump();
		perf::Budget("stick hook: idle pump (ns/frame)", 1e9 * perf::BestSecondsPerOp(7, 50000, [](int) { spacecal::stick_hook::Pump(); }),
		             1000.0, "ns");

		g_input->UpdateScalarComponent(stickX, 1.0f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar < 0.1f);

		resetStickHook();
		vr::VRInputComponentHandle_t newStickY = 0, newTrigger = 0;
		g_input->CreateScalarComponent(kRightController, "/input/thumbstick/y", &newStickY, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedTwoSided);
		g_input->CreateScalarComponent(kRightController, "/input/trigger/value", &newTrigger, vr::VRScalarType_Absolute,
		                               vr::VRScalarUnits_NormalizedOneSided);
		spacecal::stick_hook::SetConfig(active);

		g_input->UpdateScalarComponent(stickX, 0.91f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar == 0.91f);
		g_input->UpdateScalarComponent(newTrigger, 0.62f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar == 0.62f);
		g_input->UpdateScalarComponent(newStickY, -1.0f, 0.0);
		PERF_CHECK(g_fakeInput.lastScalar > -0.1f);
	}

	void TestLogCost()
	{
		std::vector<uint64_t> samples(2000);
		const auto single = driverlat::Measure(samples, [](int i) { LOG("[perf] log cost probe %d value=%.4f", i, i * 0.5); });
		driverlat::Print("LOG(): one lifecycle line, immediate flush", single);

		std::vector<uint64_t> bursts(300);
		const auto burst = driverlat::Measure(bursts, [](int i) {
			for (int k = 0; k < 8; ++k)
				LogDiagnosticLine("[perf] stats burst %d line %d value=%.4f", i, k, k * 0.25);
		});
		driverlat::Print("LogDiagnosticLine(): 8-line skeletal stats burst", burst);

		const std::string path = std::string(std::getenv("TEMP") ? std::getenv("TEMP") : ".") + "\\spacecal_perf_driver_buffered_" +
		                         std::to_string(GetCurrentProcessId()) + ".log";
		FILE* buffered = std::fopen(path.c_str(), "w");
		if (buffered) {
			std::setvbuf(buffered, nullptr, _IOFBF, 64 * 1024);
			const auto unflushed = driverlat::Measure(bursts, [&](int i) {
				for (int k = 0; k < 8; ++k) {
					tm logNow = TimeForLog();
					std::fprintf(buffered, "[%02d:%02d:%02d] %04d-%02d-%02d [perf] stats burst %d line %d value=%.4f\n", logNow.tm_hour,
					             logNow.tm_min, logNow.tm_sec, logNow.tm_year + 1900, logNow.tm_mon + 1, logNow.tm_mday, i, k, k * 0.25);
				}
			});
			std::fclose(buffered);
			DeleteFileA(path.c_str());
			driverlat::Print("prototype: 8-line burst, buffered, no fflush", unflushed);
		}
	}

	std::string ReadLogFile(const char* path)
	{
		std::ifstream input(path, std::ios::binary);
		return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	}

	bool CreateLogFixture(const char* path, const char* marker, int64_t size)
	{
		FILE* const file = std::fopen(path, "wb");
		if (!file) return false;
		const bool written = std::fputs(marker, file) >= 0 && std::fflush(file) == 0 && _chsize_s(_fileno(file), size) == 0;
		return std::fclose(file) == 0 && written;
	}

	size_t CountLogMatches(const std::string& log, const char* marker)
	{
		size_t matches = 0;
		for (size_t found = log.find(marker); found != std::string::npos; found = log.find(marker, found + 1))
			++matches;
		return matches;
	}

	void TestLogRotationRetry()
	{
		char tempDir[MAX_PATH];
		char originalDir[MAX_PATH];
		const DWORD tempLength = GetTempPathA(MAX_PATH, tempDir);
		const DWORD originalLength = GetCurrentDirectoryA(MAX_PATH, originalDir);
		PERF_CHECK(tempLength > 0 && tempLength < MAX_PATH);
		PERF_CHECK(originalLength > 0 && originalLength < MAX_PATH);
		if (!tempLength || tempLength >= MAX_PATH || !originalLength || originalLength >= MAX_PATH) return;
		const std::string dir =
		    std::string(tempDir) + "spacecal_log_retry_" + std::to_string(GetCurrentProcessId()) + "_" + std::to_string(GetTickCount64());
		const bool created = CreateDirectoryA(dir.c_str(), nullptr) != 0;
		PERF_CHECK(created);
		if (!created) return;
		const bool changedDir = SetCurrentDirectoryA(dir.c_str()) != 0;
		PERF_CHECK(changedDir);
		if (!changedDir) {
			RemoveDirectoryA(dir.c_str());
			return;
		}

		constexpr const char* active = "space_calibrator_driver.log";
		constexpr const char* archive = "space_calibrator_driver.old.log";
		constexpr const char* fallback = "fallback.log";
		constexpr int64_t cap = 8ll * 1024 * 1024;
		FILE* const savedLog = LogFile;
		PERF_CHECK(CreateLogFixture(active, "initial rotation fixture", cap - 16));
		OpenLogFile();
		LOG("%s", "crosses the rotation threshold");
		LOG("%s", "after threshold");
		PERF_CHECK(ReadLogFile(active).find("after threshold") != std::string::npos);
		CloseLogFile();
		const auto rotated = ReadLogFile(archive);
		const auto fresh = ReadLogFile(active);
		PERF_CHECK(rotated.size() > cap && rotated.size() <= cap + 1023);
		PERF_CHECK(rotated.find("crosses the rotation threshold") != std::string::npos);
		PERF_CHECK(fresh.find("after threshold") == 22);
		const tm now = TimeForLog();
		char date[32];
		std::strftime(date, sizeof date, "%Y-%m-%d", &now);
		PERF_CHECK(fresh.find(date) == 11);

		const int savedStderr = _dup(_fileno(stderr));
		FILE* const fallbackFile = std::fopen(fallback, "w+b");
		PERF_CHECK(savedStderr >= 0 && fallbackFile != nullptr);
		const bool redirected = savedStderr >= 0 && fallbackFile && _dup2(_fileno(fallbackFile), _fileno(stderr)) == 0;
		PERF_CHECK(redirected);
		if (redirected) {
			PERF_CHECK(CreateLogFixture(active, "locked archive fixture", cap - 16));
			const HANDLE archiveLock = CreateFileA(archive, GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0, nullptr);
			PERF_CHECK(archiveLock != INVALID_HANDLE_VALUE);
			const ULONGLONG rotationStart = GetTickCount64();
			OpenLogFile();
			LOG("%s", "crosses threshold with archive locked");
			for (int i = 0; i < 256; ++i)
				LOG("redirected line %d", i);
			Sleep(1100);
			LOG("%s", "scheduled retry while archive is locked");
			const ULONGLONG rotationElapsed = GetTickCount64() - rotationStart;
			const auto duringLock = ReadLogFile(active);
			PERF_CHECK(duringLock.size() > cap && duringLock.size() <= cap + 1023);
			PERF_CHECK(ReadLogFile(archive) == rotated);
			PERF_CHECK(duringLock.find("redirected line") == std::string::npos);
			if (archiveLock != INVALID_HANDLE_VALUE) CloseHandle(archiveLock);
			Sleep(1100);
			LOG("%s", "after archive unlocked");
			CloseLogFile();
			PERF_CHECK(ReadLogFile(archive) == duringLock);
			PERF_CHECK(ReadLogFile(active).find("after archive unlocked") != std::string::npos);

			const HANDLE activeLock = CreateFileA(active, GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, 0, nullptr);
			PERF_CHECK(activeLock != INVALID_HANDLE_VALUE);
			const ULONGLONG openStart = GetTickCount64();
			OpenLogFile();
			LOG("%s", "redirected while active log is locked");
			const ULONGLONG openElapsed = GetTickCount64() - openStart;
			if (activeLock != INVALID_HANDLE_VALUE) CloseHandle(activeLock);
			Sleep(1100);
			LOG("%s", "after active log unlocked");
			CloseLogFile();
			PERF_CHECK(ReadLogFile(active).find("after active log unlocked") != std::string::npos);

			std::fflush(stderr);
			PERF_CHECK(_dup2(savedStderr, _fileno(stderr)) == 0);
			std::fflush(fallbackFile);
			const auto captured = ReadLogFile(fallback);
			const auto rotationFailures = CountLogMatches(captured, "Could not rotate");
			const auto reopenFailures = CountLogMatches(captured, "Could not open");
			const auto redirectedLines = CountLogMatches(captured, "redirected line ");
			PERF_CHECK(rotationFailures >= 2 && rotationFailures <= 1 + rotationElapsed / 1000);
			PERF_CHECK(reopenFailures >= 1 && reopenFailures <= 1 + openElapsed / 1000);
			PERF_CHECK(redirectedLines == 256);
			PERF_CHECK(captured.find("257 line(s) went to stderr") != std::string::npos);
			std::printf("Driver logging: rotated at %zu bytes, capped at %zu bytes with archive locked, %zu rotation failures, %zu open "
			            "failures, %zu redirected burst lines\n",
			            rotated.size(), duringLock.size(), rotationFailures, reopenFailures, redirectedLines);
		}
		if (fallbackFile) std::fclose(fallbackFile);
		if (savedStderr >= 0) _close(savedStderr);
		LogFile = savedLog;
		DeleteFileA(active);
		DeleteFileA(archive);
		DeleteFileA(fallback);
		SetCurrentDirectoryA(originalDir);
		RemoveDirectoryA(dir.c_str());
	}

	void TestFootprint()
	{
		perf::Report("sizeof(ServerTrackedDeviceProvider) (KiB)", sizeof(ServerTrackedDeviceProvider) / 1024.0, "KiB");
		perf::Report("sizeof(DriverPoseShmem) (KiB)", sizeof(protocol::DriverPoseShmem) / 1024.0, "KiB");
		perf::Report("pose shmem ring mapping (MiB)",
		             (8.0 + 64.0 * 1024 * sizeof(protocol::DriverPoseShmem::AugmentedPose)) / (1024.0 * 1024.0), "MiB");
		perf::Report("sizeof(protocol::Request) (bytes)", (double)sizeof(protocol::Request), "bytes");
	}

}

int main()
{
	const std::string logPath = std::string(std::getenv("TEMP") ? std::getenv("TEMP") : ".") + "\\spacecal_perf_driver_tests.log";
	g_log = std::fopen(logPath.c_str(), "w+");
	LogFile = g_log ? g_log : stdout;
	if (!g_log) g_log = stdout;
	SetEnvironmentVariableA("SPACECAL_DRIVER_VERBOSE", nullptr);

	PERF_CHECK(InitContext() == vr::VRInitError_None);
	PERF_CHECK(perf::InstallHeapMeter());
	spacecal::hook_gate::Reopen();

	TestPosePath();
	TestHeadLockPath();
	TestPoseShmem();
	TestSkeletalHook();
	TestSkeletalHandleHistory();
	TestSkeletalDisabledFastPathAndConfigRefresh();
	TestStickHook();
	TestSteadyStateProfileReapply();
	TestIpcFuzz();
	TestPoseTail();
	TestSkeletalTail();
	TestStickTail();
	TestStickNonStickFastPathAndReregister();
	TestSkeletalUnknownRate(TestSkeletalConcurrentTeardown());
	TestSkeletalVerboseLogging();
	TestLogCost();
	TestLogRotationRetry();
	TestFootprint();

	spacecal::hook_gate::Close();
	spacecal::stick_hook::Shutdown();
	spacecal::skeletal_hook::Shutdown();
	perf::RemoveHeapMeter();
	if (g_log != stdout) std::fclose(g_log);

	return perf::Finish("perf_driver_tests");
}
