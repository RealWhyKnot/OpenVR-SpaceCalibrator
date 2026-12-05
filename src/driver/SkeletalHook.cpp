#include "SkeletalHook.h"
#include "ForwardingScope.h"
#include "DriverInputVTable.h"
#include "Hooking.h"
#include "HookGate.h"
#include "Logging.h"
#include "ServerTrackedDeviceProvider.h"
#include "SkeletalSmoothingMath.h"

#include <atomic>
#include <bit>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

namespace spacecal::skeletal_hook {

	namespace {

		namespace math = spacecal::skeletal;

		struct MotionRangeState
		{
			math::FingerFrameState frame;
			uint64_t reseedGeneration[math::kFingersPerHand]{};
			uint16_t activeFingers = 0;
			LARGE_INTEGER lastQpc{};
		};

		double QpcFrequency()
		{
			static const double frequency = [] {
				LARGE_INTEGER value{};
				QueryPerformanceFrequency(&value);
				return value.QuadPart > 0 ? static_cast<double>(value.QuadPart) : 1.0;
			}();
			return frequency;
		}

		struct Entry
		{
			Entry(vr::VRInputComponentHandle_t handle, int handedness, vr::PropertyContainerHandle_t container)
			    : handle(handle), handedness(handedness), container(container)
			{
			}

			const vr::VRInputComponentHandle_t handle;
			const int handedness;
			const vr::PropertyContainerHandle_t container;
			std::mutex mutex;
			MotionRangeState range[math::kMotionRangeCount];
		};

		struct FaultCounter
		{
			std::atomic<uint64_t> count{0};
			std::atomic<ULONGLONG> lastLogMs{0};
		};

		ServerTrackedDeviceProvider* g_driver = nullptr;
		std::unordered_map<vr::VRInputComponentHandle_t, std::shared_ptr<Entry>> g_entries;
		std::shared_mutex g_entriesMutex;
		std::atomic<uint64_t> g_reseedGeneration[2 * math::kFingersPerHand]{};
		std::atomic<bool> g_skeletalFaulted{false};
		std::atomic<double> g_fixedStepSeconds{0.0};
		FaultCounter g_unknownHandles;
		FaultCounter g_invalidTransforms;
		bool g_verbose = false;
		std::atomic<ULONGLONG> g_lastVerboseLogMs{0};
		using UpdateSkeletonFn = vr::EVRInputError (*)(vr::IVRDriverInput*, vr::VRInputComponentHandle_t, vr::EVRSkeletalMotionRange,
		                                               const vr::VRBoneTransform_t*, uint32_t);
		using CreateSkeletonFn = vr::EVRInputError (*)(vr::IVRDriverInput*, vr::PropertyContainerHandle_t, const char*, const char*,
		                                               const char*, vr::EVRSkeletalTrackingLevel, const vr::VRBoneTransform_t*, uint32_t,
		                                               vr::VRInputComponentHandle_t*);
		using LegacyCreateSkeletonFn = vr::EVRInputError (*)(void*, vr::PropertyContainerHandle_t, const char*, const char*, const char*,
		                                                     const vr::VRBoneTransform_t*, uint32_t, vr::VRInputComponentHandle_t*);
		using SkeletonPath = std::pair<vr::PropertyContainerHandle_t, std::string_view>;
		thread_local ForwardingScope<SkeletonPath>* skeletonCreate = nullptr;

		void SkeletalContainmentFault(const char* what)
		{
			if (g_skeletalFaulted.exchange(true, std::memory_order_relaxed)) return;
			LOG("[skeletal] Passing fingers through after a smoothing exception (%s)", what ? what : "unknown exception");
		}

		bool LogIntervalElapsed(std::atomic<ULONGLONG>& lastLogMs, ULONGLONG intervalMs)
		{
			const ULONGLONG now = GetTickCount64();
			ULONGLONG last = lastLogMs.load(std::memory_order_relaxed);
			return (last == 0 || now - last >= intervalMs) && lastLogMs.compare_exchange_strong(last, now, std::memory_order_relaxed);
		}

		void RecordUpdateFault(FaultCounter& fault, const char* reason, vr::VRInputComponentHandle_t handle, uint32_t count,
		                       vr::EVRSkeletalMotionRange range)
		{
			fault.count.fetch_add(1, std::memory_order_relaxed);
			if (!LogIntervalElapsed(fault.lastLogMs, 30000)) return;
			LOG("[skeletal] %s UpdateSkeleton handle=%llu transforms=%u range=%d session_total=%llu", reason, (unsigned long long)handle,
			    count, (int)range, (unsigned long long)fault.count.load(std::memory_order_relaxed));
		}

		const char* HandName(int handedness)
		{
			if (handedness == 0) return "left";
			if (handedness == 1) return "right";
			return "unclassified";
		}

		int SkeletonHand(const char* path)
		{
			if (path && std::strstr(path, "/left")) return 0;
			if (path && std::strstr(path, "/right")) return 1;
			return -1;
		}

		void LogVerboseState(const Entry& entry, vr::EVRSkeletalMotionRange motionRange, const math::FingerFrameResult& result)
		{
			std::vector<std::shared_ptr<Entry>> entries;
			{
				std::shared_lock lock(g_entriesMutex);
				entries.reserve(g_entries.size());
				for (const auto& item : g_entries) {
					entries.push_back(item.second);
				}
			}
			LogDiagnosticLine("[skeletal] motion handle=%llu range=%d max_pos_delta=%.4fm bone=%d min_quat_dot=%.4f bone=%d",
			                  (unsigned long long)entry.handle, (int)motionRange, result.maxPosDelta, result.maxPosDeltaBone,
			                  result.minQuatDot, result.minQuatDotBone);
			LogDiagnosticLine("[skeletal] handle_map(%zu entries)", entries.size());
			for (const auto& item : entries) {
				LogDiagnosticLine("[skeletal] handle=%llu hand=%s container=%llu", (unsigned long long)item->handle,
				                  HandName(item->handedness), (unsigned long long)item->container);
			}
		}

		void RegisterSkeleton(vr::VRInputComponentHandle_t handle, int handedness, vr::PropertyContainerHandle_t container,
		                      const char* path)
		{
			size_t entryCount;
			bool inserted;
			{
				std::unique_lock lock(g_entriesMutex);
				inserted = g_entries.find(handle) == g_entries.end();
				if (inserted) g_entries.emplace(handle, std::make_shared<Entry>(handle, handedness, container));
				entryCount = g_entries.size();
			}
			LOG("[skeletal] %s skeleton handle=%llu hand=%s container=%llu path=%s handles=%zu", inserted ? "Registered" : "Reused",
			    (unsigned long long)handle, HandName(handedness), (unsigned long long)container, path ? path : "(null)", entryCount);
		}

		template <class Create>
		vr::EVRInputError CreateAndRegisterSkeleton(hook_gate::Epoch epoch, vr::PropertyContainerHandle_t container, const char* name,
		                                            const char* skeletonPath, vr::VRInputComponentHandle_t* handle, Create create)
		{
			if (!hook_gate::IsOpen(epoch)) return create();
			const ForwardingScope scope(skeletonCreate, SkeletonPath{container, name ? name : ""});
			const auto result = create();
			if (scope.IsNested() || result != vr::VRInputError_None || !handle || *handle == vr::k_ulInvalidInputComponentHandle) {
				return result;
			}
			const hook_gate::Scope access(epoch);
			if (!access.Open()) return result;
			try {
				RegisterSkeleton(*handle, SkeletonHand(skeletonPath), container, skeletonPath);
			}
			catch (const std::exception& ex) {
				SkeletalContainmentFault(ex.what());
			}
			catch (...) {
				SkeletalContainmentFault(nullptr);
			}
			return result;
		}

		vr::EVRInputError DetourPublicCreateSkeletonComponent(hook_gate::Epoch epoch, CreateSkeletonFn original, vr::IVRDriverInput* input,
		                                                      vr::PropertyContainerHandle_t container, const char* name,
		                                                      const char* skeletonPath, const char* basePosePath,
		                                                      vr::EVRSkeletalTrackingLevel trackingLevel, const vr::VRBoneTransform_t* grip,
		                                                      uint32_t count, vr::VRInputComponentHandle_t* handle)
		{
			return CreateAndRegisterSkeleton(epoch, container, name, skeletonPath, handle, [&] {
				return original(input, container, name, skeletonPath, basePosePath, trackingLevel, grip, count, handle);
			});
		}

		vr::EVRInputError DetourLegacyCreateSkeletonComponent(hook_gate::Epoch epoch, LegacyCreateSkeletonFn original, void* input,
		                                                      vr::PropertyContainerHandle_t container, const char* name,
		                                                      const char* skeletonPath, const char* basePosePath,
		                                                      const vr::VRBoneTransform_t* grip, uint32_t count,
		                                                      vr::VRInputComponentHandle_t* handle)
		{
			return CreateAndRegisterSkeleton(epoch, container, name, skeletonPath, handle, [&] {
				return original(input, container, name, skeletonPath, basePosePath, grip, count, handle);
			});
		}

		bool SmoothUpdate(vr::VRInputComponentHandle_t handle, vr::EVRSkeletalMotionRange motionRange, const vr::VRBoneTransform_t* input,
		                  uint32_t count, vr::VRBoneTransform_t* output)
		{
			if (!g_driver || !g_driver->IsFingerSmoothingEnabled()) return false;
			if (!input || count != math::kFingerBoneCount) {
				RecordUpdateFault(g_invalidTransforms, "Invalid transforms in", handle, count, motionRange);
				return false;
			}

			std::shared_ptr<Entry> entry;
			{
				std::shared_lock lock(g_entriesMutex);
				const auto it = g_entries.find(handle);
				if (it != g_entries.end()) entry = it->second;
			}
			if (!entry) {
				RecordUpdateFault(g_unknownHandles, "unknown-handle", handle, count, motionRange);
				return false;
			}
			if (entry->handedness < 0) return false;

			math::FingerFrameResult result;
			{
				std::lock_guard lock(entry->mutex);
				auto& state = entry->range[math::MotionRangeIndex((int)motionRange)];
				const auto cfg = g_driver->GetFingerSmoothingConfig();
				const int handBase = entry->handedness * math::kFingersPerHand;
				uint16_t activeFingers = 0;
				uint8_t strengthPerFinger[math::kFingersPerHand];
				for (int finger = 0; finger < math::kFingersPerHand; ++finger) {
					const int index = handBase + finger;
					const uint8_t strength = cfg.perFinger[index] ? cfg.perFinger[index] : cfg.strength;
					strengthPerFinger[finger] = strength;
					if (strength != 0) activeFingers |= cfg.fingerMask & (1u << index);
				}

				if (activeFingers == 0) {
					state.frame.initialized = false;
					state.activeFingers = 0;
					state.lastQpc.QuadPart = 0;
					return false;
				}

				const double fixedDt = g_fixedStepSeconds.load(std::memory_order_relaxed);
				float dt = 1.0f / math::kReferenceRateHz;
				if (fixedDt > 0.0) {
					if (fixedDt > math::kResetGapSeconds) {
						state.frame.initialized = false;
					}
					else {
						dt = static_cast<float>(fixedDt);
					}
				}
				else {
					LARGE_INTEGER now{};
					QueryPerformanceCounter(&now);
					if (state.lastQpc.QuadPart != 0) {
						const double elapsed = static_cast<double>(now.QuadPart - state.lastQpc.QuadPart) / QpcFrequency();
						if (!std::isfinite(elapsed) || elapsed < 0.0 || elapsed > math::kResetGapSeconds) {
							state.frame.initialized = false;
						}
						else {
							dt = static_cast<float>(elapsed);
						}
					}
					state.lastQpc = now;
				}

				float alphaPerFinger[math::kFingersPerHand];
				bool hasCachedAlpha = false;
				uint8_t cachedStrength = 0;
				float cachedAlpha = 1.0f;
				for (int finger = 0; finger < math::kFingersPerHand; ++finger) {
					const uint8_t strength = strengthPerFinger[finger];
					if (hasCachedAlpha && strength == cachedStrength) {
						alphaPerFinger[finger] = cachedAlpha;
					}
					else {
						const float alpha = math::SmoothnessToAlpha(strength, dt);
						alphaPerFinger[finger] = alpha;
						if (!hasCachedAlpha) {
							hasCachedAlpha = true;
							cachedStrength = strength;
							cachedAlpha = alpha;
						}
					}
				}
				for (int finger = 0; finger < math::kFingersPerHand; ++finger) {
					const int index = handBase + finger;
					const auto generation = g_reseedGeneration[index].load(std::memory_order_acquire);
					const bool becameActive = ((activeFingers & ~state.activeFingers) & (1u << index)) != 0;
					state.frame.reseed_pending[finger] =
					    state.frame.initialized && (becameActive || generation != state.reseedGeneration[finger]);
					state.reseedGeneration[finger] = generation;
				}
				state.activeFingers = activeFingers;
				result = math::SmoothFingerFrame(state.frame, input, count, handBase, activeFingers, alphaPerFinger, output);
			}
			if (g_verbose && LogIntervalElapsed(g_lastVerboseLogMs, 60000)) {
				LogVerboseState(*entry, motionRange, result);
			}
			return true;
		}

		vr::EVRInputError DetourPublicUpdateSkeletonComponent(hook_gate::Epoch epoch, UpdateSkeletonFn original, vr::IVRDriverInput* _this,
		                                                      vr::VRInputComponentHandle_t ulComponent,
		                                                      vr::EVRSkeletalMotionRange eMotionRange,
		                                                      const vr::VRBoneTransform_t* pTransforms, uint32_t unTransformCount)
		{
			using SkeletonUpdate = std::pair<vr::VRInputComponentHandle_t, vr::EVRSkeletalMotionRange>;
			static thread_local ForwardingScope<SkeletonUpdate>* skeletonUpdate = nullptr;
			const ForwardingScope scope(skeletonUpdate, SkeletonUpdate{ulComponent, eMotionRange});
			vr::VRBoneTransform_t smoothed[math::kFingerBoneCount];
			if (!scope.IsNested()) {
				const hook_gate::Scope access(epoch);
				if (access.Open() && !g_skeletalFaulted.load(std::memory_order_relaxed)) {
					try {
						if (SmoothUpdate(ulComponent, eMotionRange, pTransforms, unTransformCount, smoothed)) pTransforms = smoothed;
					}
					catch (const std::exception& ex) {
						SkeletalContainmentFault(ex.what());
					}
					catch (...) {
						SkeletalContainmentFault(nullptr);
					}
				}
			}
			return original(_this, ulComponent, eMotionRange, pTransforms, unTransformCount);
		}

	}

	void Init(ServerTrackedDeviceProvider* driver)
	{
		g_driver = driver;
		g_skeletalFaulted.store(false, std::memory_order_relaxed);
		g_fixedStepSeconds.store(0.0, std::memory_order_relaxed);
		g_unknownHandles.count.store(0, std::memory_order_relaxed);
		g_unknownHandles.lastLogMs.store(0, std::memory_order_relaxed);
		g_invalidTransforms.count.store(0, std::memory_order_relaxed);
		g_invalidTransforms.lastLogMs.store(0, std::memory_order_relaxed);
		g_verbose = DriverVerboseLoggingEnabled();
		g_lastVerboseLogMs.store(0, std::memory_order_relaxed);
		LOG("[skeletal] Init: subsystem armed, awaiting IVRDriverInput interface queries");
	}

	void Shutdown()
	{
		g_driver = nullptr;
		g_fixedStepSeconds.store(0.0, std::memory_order_relaxed);
		{
			std::unique_lock lock(g_entriesMutex);
			g_entries.clear();
		}
		const auto unknown = g_unknownHandles.count.load(std::memory_order_relaxed);
		const auto invalid = g_invalidTransforms.count.load(std::memory_order_relaxed);
		if (unknown || invalid) {
			LOG("[skeletal] Session totals unknown_handle=%llu invalid_transforms=%llu", (unsigned long long)unknown,
			    (unsigned long long)invalid);
		}
		LOG("[skeletal] Shutdown: subsystem disarmed");
	}

	void MarkFingersNeedReseed(uint16_t fingerBits)
	{
		while (fingerBits != 0) {
			const auto finger = std::countr_zero(fingerBits);
			if (finger >= 2 * math::kFingersPerHand) break;
			g_reseedGeneration[finger].fetch_add(1, std::memory_order_release);
			fingerBits &= fingerBits - 1;
		}
	}

	void SetFixedStepSecondsForTest(double dtSeconds)
	{
		g_fixedStepSeconds.store(dtSeconds > 0.0 ? dtSeconds : 0.0, std::memory_order_relaxed);
	}

	std::array<method_hooks::Patch, 2> PublicHookPatches(DriverInputInterface input)
	{
		const auto create = input.legacySkeleton ? method_hooks::Method<5, &DetourLegacyCreateSkeletonComponent>
		                                         : method_hooks::Method<5, &DetourPublicCreateSkeletonComponent>;
		return {create, method_hooks::Method<6, &DetourPublicUpdateSkeletonComponent>};
	}

	bool TryInstallPublicHooks(void* iface, DriverInputInterface input)
	{
		return method_hooks::Install(iface, input.requiredSlots, PublicHookPatches(input));
	}

}
