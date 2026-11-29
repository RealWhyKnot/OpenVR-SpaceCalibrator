#include "driver_test_fixtures.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <barrier>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <thread>

using namespace driver_test;

namespace driver_test {
	void TestFoldedInterfaceSlots(vr::IServerTrackedDeviceProvider& provider);
}

namespace {

	constexpr char kLegacyHostVersion[] = "IVRServerDriverHost_005";
	constexpr char kLegacyInputVersion[] = "IVRDriverInput_002";
	constexpr char kExtendedInputVersion[] = "IVRDriverInput_004";

	void UpdatePose(vr::IVRServerDriverHost* host, uint32_t device, uint32_t size = sizeof(vr::DriverPose_t))
	{
		const auto update = reinterpret_cast<PoseUpdate>(InterfaceTable(host)[1]);
		update(host, device, TrackingPose(), size);
	}

	unsigned ReadPoseCount(protocol::DriverPoseShmem& ring)
	{
		unsigned count = 0;
		ring.ReadNewPoses([&](const auto&) { ++count; });
		return count;
	}

	class SharedTargetHost : public PoseHost
	{
		bool IsExiting() override { return true; }
	};

	class DistinctTargetHost : public PoseHost
	{
	public:
		unsigned calls = 0;
		void TrackedDevicePoseUpdated(uint32_t device, const vr::DriverPose_t& pose, uint32_t size) override
		{
			++calls;
			PoseHost::TrackedDevicePoseUpdated(device, pose, size);
		}
	};

	class SharedDriverContext : public SessionContext
	{
	public:
		using SessionContext::SessionContext;

		void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (std::strcmp(version, vr::IVRServerDriverHost_Version) == 0 && host) return host;
			return SessionContext::GetGenericInterface(version, error);
		}
	};

	class ExternalDriverContext final : public SharedDriverContext
	{
	public:
		using SharedDriverContext::SharedDriverContext;

		__declspec(noinline) void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			++queries;
			return SharedDriverContext::GetGenericInterface(version, error);
		}

		unsigned queries = 0;
	};

	void TestSharedDriverContextHostCoverage(vr::IServerTrackedDeviceProvider& provider)
	{
		PoseHost primary, cached;
		SharedTargetHost external;
		DistinctTargetHost cachedExternal, late;
		std::array<void*, 12> lateTable{};
		std::copy_n(InterfaceTable(&late), lateTable.size(), lateTable.data());
		InterlockedExchangePointer(reinterpret_cast<void**>(&late), lateTable.data());
		SharedDriverContext ownContext(&primary, 2), cachedContext(&cached, 4);
		ExternalDriverContext externalContext(&external, 3), lateContext(&late, 5);
		CHECK(InterfaceTable(&externalContext) != InterfaceTable(&ownContext));
		CHECK(ContextQuery(&externalContext) != ContextQuery(&ownContext));
		CHECK(InterfaceTable(&cachedContext) == InterfaceTable(&ownContext));
		auto* cachedHost =
		    static_cast<vr::IVRServerDriverHost*>(ContextQuery(&cachedContext)(&cachedContext, vr::IVRServerDriverHost_Version, nullptr));
		CHECK(cachedHost == &cached);
		CHECK(cachedHost != &primary && InterfaceTable(cachedHost) == InterfaceTable(&primary));
		CHECK(InterfaceTable(&external) != InterfaceTable(&primary) && InterfaceTable(&external)[1] == InterfaceTable(&primary)[1]);
		CHECK(InterfaceTable(&late) != InterfaceTable(&external) && InterfaceTable(&late)[1] != InterfaceTable(&primary)[1]);
		ExternalDriverContext cachedExternalContext(&cachedExternal, 6);
		CHECK(ContextQuery(&cachedExternalContext)(&cachedExternalContext, vr::IVRServerDriverHost_Version, nullptr) == &cachedExternal);
		const auto rawLateUpdate = lateTable[1];

		const auto result = provider.Init(&ownContext);
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		const auto query = ContextQuery(&externalContext);
		protocol::DriverPoseShmem ring;
		ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		protocol::Request transform(protocol::RequestSetDeviceTransform);
		transform.setDeviceTransform = protocol::SetDeviceTransform(0, true, vr::HmdVector3d_t{{2, 0, 0}});
		CHECK(Send(transform).type == protocol::ResponseSuccess);

		auto pose = TrackingPose();
		pose.vecWorldFromDriverTranslation[0] = 3.0;
		pose.vecPosition[0] = 0.25;
		auto checkTransformed = [&](PoseHost& host) {
			CHECK(host.poses == 1 && std::fabs(host.lastOriginX - 5.0) < 1e-9 && std::fabs(host.lastX - 5.25) < 1e-9);
			unsigned samples = 0;
			ring.ReadNewPoses([&](const auto& sample) {
				++samples;
				CHECK(sample.deviceId == 0 && sample.referenceBasisGeneration == 0);
				CHECK(sample.pose.vecWorldFromDriverTranslation[0] == 3.0 && sample.pose.vecPosition[0] == 0.25);
			});
			CHECK(samples == 1);
		};
		UpdatePose(&primary, 0);
		CHECK(primary.poses == 1 && primary.lastOriginX == 2.0 && ReadPoseCount(ring) == 1);
		const auto cachedUpdate = reinterpret_cast<PoseUpdate>(InterfaceTable(cachedHost)[1]);
		cachedUpdate(cachedHost, 0, pose, sizeof(pose));
		checkTransformed(cached);
		reinterpret_cast<PoseUpdate>(InterfaceTable(&cachedExternal)[1])(&cachedExternal, 0, pose, sizeof(pose));
		checkTransformed(cachedExternal);
		CHECK(cachedExternalContext.queries == 1 && lateTable[1] == rawLateUpdate);

		vr::EVRInitError unchangedError = vr::VRInitError_Unknown;
		auto* externalHost =
		    static_cast<vr::IVRServerDriverHost*>(query(&externalContext, vr::IVRServerDriverHost_Version, &unchangedError));
		CHECK(externalHost == &external);
		CHECK(unchangedError == vr::VRInitError_Unknown);
		reinterpret_cast<PoseUpdate>(InterfaceTable(externalHost)[1])(externalHost, 0, pose, sizeof(pose));
		checkTransformed(external);

		const auto externalCallback = InterfaceTable(externalHost)[1];
		auto* lateHost = static_cast<vr::IVRServerDriverHost*>(query(&lateContext, vr::IVRServerDriverHost_Version, nullptr));
		CHECK(lateHost == &late);
		CHECK(InterfaceTable(externalHost)[1] == externalCallback);
		const auto lateCallback = InterfaceTable(lateHost)[1];
		CHECK(lateCallback != rawLateUpdate && lateCallback != externalCallback);
		reinterpret_cast<PoseUpdate>(InterfaceTable(lateHost)[1])(lateHost, 0, pose, sizeof(pose));
		checkTransformed(late);
		CHECK(query(&externalContext, vr::IVRServerDriverHost_Version, &unchangedError) == externalHost);
		CHECK(InterfaceTable(externalHost)[1] == externalCallback && InterfaceTable(lateHost)[1] == lateCallback);
		CHECK(late.calls == 1 && primary.poses == 1 && pose.vecWorldFromDriverTranslation[0] == 3.0);
		CHECK(externalContext.queries == 2 && lateContext.queries == 1);
		provider.Cleanup();
		cachedUpdate(cachedHost, 0, pose, sizeof(pose));
		CHECK(cached.poses == 2 && cached.lastOriginX == 3.0 && ReadPoseCount(ring) == 0);
	}

	class CountingHost : public PoseHost
	{
	public:
		std::atomic<unsigned> deliveries{0};
		void TrackedDevicePoseUpdated(uint32_t, const vr::DriverPose_t&, uint32_t) override { ++deliveries; }
	};

	struct ConcurrentPoseAudit
	{
		static constexpr std::array<vr::HmdVector3d_t, 2> translations{{{{2, -6, 9}}, {{-5, 12, -16}}}};
		std::atomic<unsigned> calls{0}, invalid{0};
		std::atomic<double> worstErrorMetres{0};

		void Observe(const vr::DriverPose_t& pose)
		{
			double error = INFINITY;
			for (const auto& translation : translations) {
				double distance = 0;
				for (int axis = 0; axis < 3; ++axis) {
					const double component = pose.vecWorldFromDriverTranslation[axis];
					if (!std::isfinite(component)) {
						distance = INFINITY;
						break;
					}
					distance = std::max(distance, std::fabs(component - translation.v[axis]));
				}
				error = std::min(error, distance);
			}
			if (error > 1e-6) ++invalid;
			double seen = worstErrorMetres.load();
			while (seen < error && !worstErrorMetres.compare_exchange_weak(seen, error)) {}
			++calls;
		}
	};

	class ConcurrentPoseHost : public PoseHost
	{
	public:
		ConcurrentPoseAudit audit;
		void TrackedDevicePoseUpdated(uint32_t, const vr::DriverPose_t& pose, uint32_t) override { audit.Observe(pose); }
	};

	class ExternalConcurrentPoseHost : public ConcurrentPoseHost
	{
	public:
		std::atomic<unsigned> deliveries{0};
		void TrackedDevicePoseUpdated(uint32_t, const vr::DriverPose_t& pose, uint32_t) override
		{
			++deliveries;
			audit.Observe(pose);
		}
	};

	void TestConcurrentHostsKeepDeviceTransformsWhole(vr::IServerTrackedDeviceProvider& provider)
	{
		ConcurrentPoseHost primary;
		ExternalConcurrentPoseHost external;
		SessionContext ownContext(&primary, 2), externalContext(&external, 3);
		CHECK(InterfaceTable(&primary)[1] != InterfaceTable(&external)[1]);
		const auto result = provider.Init(&ownContext);
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		CHECK(ContextQuery(&externalContext)(&externalContext, vr::IVRServerDriverHost_Version, nullptr) == &external);
		auto setTranslation = [&](unsigned index) {
			protocol::Request request(protocol::RequestSetDeviceTransform);
			request.setDeviceTransform = protocol::SetDeviceTransform(1, true, ConcurrentPoseAudit::translations[index]);
			CHECK(Send(request).type == protocol::ResponseSuccess);
		};
		setTranslation(0);
		UpdatePose(&primary, 1);
		UpdatePose(&external, 1);
		std::atomic<bool> done{false};
		std::barrier start(3);
		auto update = [&](vr::IVRServerDriverHost* host) {
			const auto original = reinterpret_cast<PoseUpdate>(InterfaceTable(host)[1]);
			const auto pose = TrackingPose();
			start.arrive_and_wait();
			do {
				original(host, 1, pose, sizeof(pose));
			} while (!done.load());
		};
		std::thread first(update, &primary), second(update, &external);
		start.arrive_and_wait();
		for (unsigned change = 0; change < 400; ++change)
			setTranslation((change + 1) % 2);
		done.store(true);
		first.join();
		second.join();
		for (const auto* audit : {&primary.audit, &external.audit}) {
			CHECK(audit->calls > 1 && audit->invalid == 0);
			std::printf("Same-device host: %u poses, %u invalid, %.9g m maximum error\n", audit->calls.load(), audit->invalid.load(),
			            audit->worstErrorMetres.load());
		}
		provider.Cleanup();
	}

	class ForwardingHost : public PoseHost
	{
	public:
		explicit ForwardingHost(PoseHost& host) : destination(host) {}
		PoseHost& destination;
		std::barrier<>* arrivals = nullptr;
		bool fail = false;
		void TrackedDevicePoseUpdated(uint32_t device, const vr::DriverPose_t& pose, uint32_t size) override
		{
			if (fail) throw std::runtime_error("legacy host rejected pose");
			if (arrivals) arrivals->arrive_and_wait();
			const auto update = reinterpret_cast<PoseUpdate>(InterfaceTable(&destination)[1]);
			const auto copy = pose;
			update(&destination, device, copy, size);
		}
	};

	class RoleProperties : public vr::IVRProperties
	{
	public:
		unsigned roleReads = 0;

		vr::ETrackedPropertyError ReadPropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyRead_t* batch, uint32_t count) override
		{
			for (uint32_t i = 0; i < count; ++i) {
				auto& read = batch[i];
				read.eError = vr::TrackedProp_UnknownProperty;
				if (read.prop != vr::Prop_ControllerRoleHint_Int32 || read.unBufferSize < sizeof(int32_t)) continue;
				++roleReads;
				const int32_t role = vr::TrackedControllerRole_LeftHand;
				std::memcpy(read.pvBuffer, &role, sizeof(role));
				read.unTag = vr::k_unInt32PropertyTag;
				read.unRequiredBufferSize = sizeof(role);
				read.eError = vr::TrackedProp_Success;
			}
			return vr::TrackedProp_Success;
		}
		vr::ETrackedPropertyError WritePropertyBatch(vr::PropertyContainerHandle_t, vr::PropertyWrite_t*, uint32_t) override
		{
			return vr::TrackedProp_InvalidOperation;
		}
		const char* GetPropErrorNameFromEnum(vr::ETrackedPropertyError) override { return "fixture property error"; }
		vr::PropertyContainerHandle_t TrackedDeviceToPropertyContainer(vr::TrackedDeviceIndex_t) override
		{
			return vr::k_ulInvalidPropertyContainer;
		}
	};

	class CompatContext : public SessionContext
	{
	public:
		using SessionContext::SessionContext;
		void* legacyHost = nullptr;
		void* legacyInput = nullptr;
		void* extendedInput = nullptr;
		RoleProperties* properties = nullptr;
		void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (error) *error = vr::VRInitError_None;
			if (std::strcmp(version, kLegacyHostVersion) == 0) return legacyHost;
			if (std::strcmp(version, kLegacyInputVersion) == 0) return legacyInput;
			if (std::strcmp(version, kExtendedInputVersion) == 0) return extendedInput;
			if (properties && std::strcmp(version, vr::IVRProperties_Version) == 0) return properties;
			return SessionContext::GetGenericInterface(version, error);
		}
	};

	void TestLegacyHostForwarding(vr::IServerTrackedDeviceProvider& provider)
	{
		CountingHost primary;
		ForwardingHost legacy(primary);
		CompatContext context(&primary);
		context.legacyHost = &legacy;
		const auto result = provider.Init(&context);
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		protocol::DriverPoseShmem ring;
		ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);

		UpdatePose(&legacy, 0);
		CHECK(ReadPoseCount(ring) == 1);
		CHECK(primary.deliveries == 1);

		legacy.fail = true;
		try {
			UpdatePose(&legacy, 0);
			CHECK(false);
		}
		catch (const std::runtime_error&) {
			CHECK(primary.deliveries == 1);
		}
		CHECK(ReadPoseCount(ring) == 1);
		legacy.fail = false;
		UpdatePose(&legacy, 0, sizeof(vr::DriverPose_t) - 1);
		CHECK(ReadPoseCount(ring) == 0);
		CHECK(primary.deliveries == 2);
		UpdatePose(&legacy, 0);
		CHECK(ReadPoseCount(ring) == 1);

		std::barrier arrivals(2);
		legacy.arrivals = &arrivals;
		std::thread first([&] { UpdatePose(&legacy, 1); });
		std::thread second([&] { UpdatePose(&legacy, 1); });
		first.join();
		second.join();
		CHECK(ReadPoseCount(ring) == 2);
		CHECK(primary.deliveries == 5);
		provider.Cleanup();
	}

	struct SkeletonCreate
	{
		vr::PropertyContainerHandle_t container;
		const char* name;
		const char* skeleton;
		const char* basePose;
		const vr::VRBoneTransform_t* grip;
		uint32_t count;
		vr::VRInputComponentHandle_t* output;
		bool operator==(const SkeletonCreate&) const = default;
	};

	class ExtendedInput : public vr::IVRDriverInput
	{
	public:
		SkeletonCreate create{};
		vr::EVRSkeletalTrackingLevel trackingLevel{};
		uintptr_t updateBones = 0;
		vr::VRInputComponentHandle_t updateHandle = 0;
		vr::EVRSkeletalMotionRange updateRange{};
		uint32_t updateCount = 0;
		unsigned creates = 0;
		unsigned updates = 0;
		unsigned scalarCreates = 0;
		unsigned scalarUpdates = 0;
		float lastScalar = 0.0f;
		bool failCreate = false;

		vr::EVRInputError CreateBooleanComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*) override
		{
			return {};
		}
		vr::EVRInputError UpdateBooleanComponent(vr::VRInputComponentHandle_t, bool, double) override { return {}; }
		vr::EVRInputError CreateScalarComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t* output,
		                                        vr::EVRScalarType, vr::EVRScalarUnits) override
		{
			++scalarCreates;
			*output = 103;
			return vr::VRInputError_None;
		}
		vr::EVRInputError UpdateScalarComponent(vr::VRInputComponentHandle_t, float value, double) override
		{
			++scalarUpdates;
			lastScalar = value;
			return vr::VRInputError_None;
		}
		vr::EVRInputError CreateHapticComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*) override
		{
			return {};
		}
		vr::EVRInputError CreateSkeletonComponent(vr::PropertyContainerHandle_t container, const char* name, const char* skeleton,
		                                          const char* basePose, vr::EVRSkeletalTrackingLevel level,
		                                          const vr::VRBoneTransform_t* grip, uint32_t count,
		                                          vr::VRInputComponentHandle_t* output) override
		{
			++creates;
			create = {container, name, skeleton, basePose, grip, count, output};
			trackingLevel = level;
			if (failCreate) return vr::VRInputError_InvalidHandle;
			*output = 102;
			return vr::VRInputError_None;
		}
		vr::EVRInputError UpdateSkeletonComponent(vr::VRInputComponentHandle_t handle, vr::EVRSkeletalMotionRange range,
		                                          const vr::VRBoneTransform_t* bones, uint32_t count) override
		{
			++updates;
			updateBones = reinterpret_cast<uintptr_t>(bones);
			updateHandle = handle;
			updateRange = range;
			updateCount = count;
			return vr::VRInputError_None;
		}
		virtual vr::EVRInputError CreatePoseComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*)
		{
			return {};
		}
		virtual vr::EVRInputError UpdatePoseComponent(vr::VRInputComponentHandle_t, const vr::HmdMatrix34_t*, double) { return {}; }
	};

	class LegacyInput
	{
	public:
		explicit LegacyInput(ExtendedInput& input) : destination(&input) {}
		vr::IVRDriverInput* destination;
		SkeletonCreate expected{}, create{};
		uintptr_t forwardedBones = 0;

		virtual vr::EVRInputError CreateBooleanComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*)
		{
			return {};
		}
		virtual vr::EVRInputError UpdateBooleanComponent(vr::VRInputComponentHandle_t, bool, double) { return {}; }
		virtual vr::EVRInputError CreateScalarComponent(vr::PropertyContainerHandle_t container, const char* name,
		                                                vr::VRInputComponentHandle_t* output, vr::EVRScalarType type,
		                                                vr::EVRScalarUnits units)
		{
			vr::IVRDriverInput* volatile target = destination;
			return target->CreateScalarComponent(container, name, output, type, units);
		}
		virtual vr::EVRInputError UpdateScalarComponent(vr::VRInputComponentHandle_t handle, float value, double offset)
		{
			vr::IVRDriverInput* volatile target = destination;
			return target->UpdateScalarComponent(handle, value, offset);
		}
		virtual vr::EVRInputError CreateHapticComponent(vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*)
		{
			return {};
		}
		virtual vr::EVRInputError CreateSkeletonComponent(vr::PropertyContainerHandle_t container, const char* name, const char* skeleton,
		                                                  const char* basePose, const vr::VRBoneTransform_t* grip, uint32_t count,
		                                                  vr::VRInputComponentHandle_t* output)
		{
			create = {container, name, skeleton, basePose, grip, count, output};
			if (create != expected) return vr::VRInputError_InvalidParam;
			vr::IVRDriverInput* volatile target = destination;
			return target->CreateSkeletonComponent(container, name, skeleton, basePose, vr::VRSkeletalTracking_Full, grip, count, output);
		}
		virtual vr::EVRInputError UpdateSkeletonComponent(vr::VRInputComponentHandle_t handle, vr::EVRSkeletalMotionRange range,
		                                                  const vr::VRBoneTransform_t* bones, uint32_t count)
		{
			forwardedBones = reinterpret_cast<uintptr_t>(bones);
			vr::IVRDriverInput* volatile target = destination;
			return target->UpdateSkeletonComponent(handle, range, bones, count);
		}
	};

	void TestExternalInputForwarding(vr::IServerTrackedDeviceProvider& provider)
	{
		PoseHost host;
		RoleProperties properties;
		ExtendedInput owned, cached, extended;
		LegacyInput legacy(extended);
		CompatContext context(&host, 2), external(&host, 3);
		context.input = &owned;
		context.properties = &properties;
		external.legacyInput = &legacy;
		external.extendedInput = &cached;
		CHECK(InterfaceTable(&external) == InterfaceTable(&context) && external.GetDriverHandle() != context.GetDriverHandle());
		void* cachedInput = ContextQuery(&external)(&external, kExtendedInputVersion, nullptr);
		CHECK(cachedInput == &cached);
		using CreateScalar = vr::EVRInputError (*)(void*, vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*,
		                                           vr::EVRScalarType, vr::EVRScalarUnits);
		using UpdateScalar = vr::EVRInputError (*)(void*, vr::VRInputComponentHandle_t, float, double);
		const auto result = provider.Init(&context);
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		const auto query = ContextQuery(&external);
		const auto cachedCreate = reinterpret_cast<CreateScalar>(InterfaceTable(cachedInput)[2]);
		const auto cachedUpdate = reinterpret_cast<UpdateScalar>(InterfaceTable(cachedInput)[3]);

		protocol::Request stick(protocol::RequestSetStickSmoothing);
		stick.setStickSmoothing = {};
		stick.setStickSmoothing.sticks[0].lockedPct = 50;
		CHECK(Send(stick).type == protocol::ResponseSuccess);

		auto checkScalar = [&](void* target, CreateScalar create, UpdateScalar update, const ExtendedInput& destination) {
			const unsigned reads = properties.roleReads;
			vr::VRInputComponentHandle_t handle = 0;
			CHECK(create(target, 42, "/input/joystick/x", &handle, vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided) ==
			          vr::VRInputError_None &&
			      handle == 103);
			CHECK(update(target, handle, 1.0f, 0.0) == vr::VRInputError_None);
			CHECK(destination.scalarCreates == 1 && destination.scalarUpdates == 1 && destination.lastScalar == 0.5f);
			CHECK(properties.roleReads == reads + 1);
		};
		checkScalar(cachedInput, cachedCreate, cachedUpdate, cached);

		external.extendedInput = &extended;
		CHECK(query(&external, kExtendedInputVersion, nullptr) == &extended);
		void* legacyInput = query(&external, kLegacyInputVersion, nullptr);
		CHECK(legacyInput == &legacy);
		checkScalar(legacyInput, reinterpret_cast<CreateScalar>(InterfaceTable(legacyInput)[2]),
		            reinterpret_cast<UpdateScalar>(InterfaceTable(legacyInput)[3]), extended);

		const auto create =
		    reinterpret_cast<vr::EVRInputError (*)(LegacyInput*, vr::PropertyContainerHandle_t, const char*, const char*, const char*,
			                                       const vr::VRBoneTransform_t*, uint32_t, vr::VRInputComponentHandle_t*)>(
		        InterfaceTable(&legacy)[5]);
		const auto update = reinterpret_cast<vr::EVRInputError (*)(LegacyInput*, vr::VRInputComponentHandle_t, vr::EVRSkeletalMotionRange,
		                                                           const vr::VRBoneTransform_t*, uint32_t)>(InterfaceTable(&legacy)[6]);
		std::array<vr::VRBoneTransform_t, 31> bones{};
		for (auto& bone : bones)
			bone.orientation.w = 1.0f;
		vr::VRInputComponentHandle_t output = 0;
		const SkeletonCreate request{42, "/input/skeleton", "/skeleton/hand/left", "bind", bones.data(), (uint32_t)bones.size(), &output};
		legacy.expected = request;
		auto createSkeleton = [&] {
			return create(&legacy, request.container, request.name, request.skeleton, request.basePose, request.grip, request.count,
			              request.output);
		};
		extended.failCreate = true;
		CHECK(createSkeleton() == vr::VRInputError_InvalidHandle && output == 0);
		extended.failCreate = false;
		CHECK(createSkeleton() == vr::VRInputError_None && output == 102);
		CHECK(legacy.create == request && extended.create == request && extended.creates == 2);
		CHECK(extended.trackingLevel == vr::VRSkeletalTracking_Full);

		protocol::Request config(protocol::RequestSetFingerSmoothing);
		config.setFingerSmoothing = {60, {}, 0, protocol::kAllFingersMask};
		CHECK(Send(config).type == protocol::ResponseSuccess);
		const auto range = vr::VRSkeletalMotionRange_WithoutController;
		CHECK(update(&legacy, output, range, bones.data(), (uint32_t)bones.size()) == vr::VRInputError_None);
		CHECK(extended.updates == 1 && extended.updateHandle == output && extended.updateRange == range &&
		      extended.updateCount == bones.size());
		CHECK(legacy.forwardedBones != reinterpret_cast<uintptr_t>(bones.data()));
		CHECK(extended.updateBones == legacy.forwardedBones);
		provider.Cleanup();
	}

	void TestStartupRejectsResourceConflicts(vr::IServerTrackedDeviceProvider& provider)
	{
		PoseHost host;
		SessionContext context(&host);
		const auto contextTable = InterfaceTable(&context);
		const auto hostTable = InterfaceTable(&host);
		protocol::DriverPoseShmem owner;
		const bool claimed = owner.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		CHECK(claimed);
		if (!claimed) return;
		auto expectStartupFailure = [&] {
			const auto result = provider.Init(&context);
			CHECK(result == vr::VRInitError_Driver_Failed);
			CHECK(InterfaceTable(&context) == contextTable && InterfaceTable(&host) == hostTable);
			if (result == vr::VRInitError_None) provider.Cleanup();
		};
		expectStartupFailure();
		CHECK(!WaitNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, 1) && GetLastError() == ERROR_FILE_NOT_FOUND);
		owner.Close();
		const HANDLE pipe = CreateNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE,
		                                     PIPE_TYPE_BYTE, 1, 0, 0, 0, nullptr);
		CHECK(pipe != INVALID_HANDLE_VALUE);
		if (pipe != INVALID_HANDLE_VALUE) {
			expectStartupFailure();
			CloseHandle(pipe);
		}
		std::array<void*, 2> shortTable{hostTable[0], nullptr};
		void** shortHost = shortTable.data();
		context.host = reinterpret_cast<vr::IVRServerDriverHost*>(&shortHost);
		expectStartupFailure();
		context.host = &host;
		CHECK(!WaitNamedPipeA(OPENVR_SPACECALIBRATOR_PIPE_NAME, 1) && GetLastError() == ERROR_FILE_NOT_FOUND);
		const auto result = provider.Init(&context);
		CHECK(result == vr::VRInitError_None);
		if (result != vr::VRInitError_None) return;
		CHECK(Send(protocol::Request(protocol::RequestHandshake)).protocol.version == protocol::Version);
		protocol::DriverPoseShmem ring;
		ring.Open(OPENVR_SPACECALIBRATOR_SHMEM_NAME);
		UpdatePose(&host, 0);
		CHECK(ReadPoseCount(ring) == 1);
		provider.Cleanup();
	}

}

int wmain(int argc, wchar_t** argv)
{
	SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
	if (argc != 2) return 2;
	const std::filesystem::path path = std::filesystem::absolute(argv[1]);
	const HMODULE module = LoadLibraryW(path.c_str());
	auto* provider = Provider(module);
	CHECK(provider);
	if (!provider) return 1;
	TestSharedDriverContextHostCoverage(*provider);
	TestConcurrentHostsKeepDeviceTransformsWhole(*provider);
	TestLegacyHostForwarding(*provider);
	TestExternalInputForwarding(*provider);
	TestStartupRejectsResourceConflicts(*provider);
	TestFoldedInterfaceSlots(*provider);
	CHECK(FreeLibrary(module));
	return failures == 0 ? 0 : 1;
}
