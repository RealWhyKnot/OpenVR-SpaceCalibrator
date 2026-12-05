#include "StickHook.h"
#include "DriverInputVTable.h"
#include "ForwardingScope.h"
#include "Hooking.h"
#include "HookGate.h"
#include "Logging.h"
#include "StickSmoothingMath.h"

#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

namespace spacecal::stick_hook {

	namespace {

		namespace math = spacecal::stick;

		using CreateScalarFn = vr::EVRInputError (*)(vr::IVRDriverInput*, vr::PropertyContainerHandle_t, const char*,
		                                             vr::VRInputComponentHandle_t*, vr::EVRScalarType, vr::EVRScalarUnits);
		using UpdateScalarFn = vr::EVRInputError (*)(vr::IVRDriverInput*, vr::VRInputComponentHandle_t, float, double);
		thread_local ForwardingScope<vr::VRInputComponentHandle_t>* scalarUpdate = nullptr;

		struct AxisState
		{
			vr::PropertyContainerHandle_t container = vr::k_ulInvalidPropertyContainer;
			int hand = -1;
			int64_t nextRoleQueryQpc = 0;
			int roleAttempts = 0;
			vr::IVRDriverInput* iface = nullptr;
			UpdateScalarFn update = nullptr;
			math::AxisFilter filter;
			float lastInput = 0.0f;
			int64_t lastStepQpc = 0;
			int64_t lastDriverUpdateQpc = 0;
			bool loggedFirstUpdate = false;
			bool loggedFirstPump = false;
			bool configChanged = false;
		};

		struct PendingUpdate
		{
			vr::IVRDriverInput* iface;
			UpdateScalarFn update;
			vr::VRInputComponentHandle_t handle;
			float value;
		};

		struct PendingRoleQuery
		{
			vr::VRInputComponentHandle_t handle;
			vr::PropertyContainerHandle_t container;
		};

		struct QuietLog
		{
			vr::VRInputComponentHandle_t handle;
			int hand;
		};

		constexpr int kRoleFastAttempts = 16;
		constexpr int kRoleSlowAttempts = 32;
		constexpr int kRoleMaxAttempts = 64;
		constexpr size_t kFastHandleCapacity = 32;

		std::atomic<bool> g_armed{false};
		protocol::StickSmoothingConfig g_config{};
		math::Ramp g_ramps[math::kHandCount]{math::Ramp{}, math::Ramp{}};
		std::atomic<bool> g_faulted{false};
		std::array<std::atomic<vr::VRInputComponentHandle_t>, kFastHandleCapacity> g_fastHandles{};
		std::atomic<size_t> g_fastHandleCount{0};
		std::atomic<bool> g_fastHandleOverflow{false};
		std::atomic<bool> g_pumpActive{false};
		std::unordered_map<vr::VRInputComponentHandle_t, AxisState> g_axes;
		std::mutex g_axesMutex;
		LARGE_INTEGER g_qpcFreq{};
		std::vector<PendingUpdate> g_pumpUpdates;
		std::vector<PendingRoleQuery> g_pumpRoleQueries;
		std::vector<QuietLog> g_pumpQuietLogs;

		bool IsTrackedHandleFast(vr::VRInputComponentHandle_t handle)
		{
			const size_t count = g_fastHandleCount.load(std::memory_order_acquire);
			for (size_t i = 0; i < count; ++i) {
				if (g_fastHandles[i].load(std::memory_order_relaxed) == handle) return true;
			}
			return g_fastHandleOverflow.load(std::memory_order_acquire);
		}

		void TrackFastHandleLocked(vr::VRInputComponentHandle_t handle)
		{
			const size_t count = g_fastHandleCount.load(std::memory_order_relaxed);
			for (size_t i = 0; i < count; ++i) {
				if (g_fastHandles[i].load(std::memory_order_relaxed) == handle) return;
			}
			if (count < kFastHandleCapacity) {
				g_fastHandles[count].store(handle, std::memory_order_relaxed);
				g_fastHandleCount.store(count + 1, std::memory_order_release);
			}
			else {
				g_fastHandleOverflow.store(true, std::memory_order_release);
			}
		}

		void ClearFastHandlesLocked()
		{
			g_fastHandleOverflow.store(false, std::memory_order_relaxed);
			g_fastHandleCount.store(0, std::memory_order_release);
			for (auto& slot : g_fastHandles) {
				slot.store(vr::k_ulInvalidInputComponentHandle, std::memory_order_relaxed);
			}
		}

		const char* HandName(int hand)
		{
			return hand == 0 ? "left" : (hand == 1 ? "right" : "unknown");
		}

		math::Ramp RampFor(int hand)
		{
			return hand < 0 ? math::Ramp{} : g_ramps[hand];
		}

		int64_t NowQpc()
		{
			LARGE_INTEGER now;
			QueryPerformanceCounter(&now);
			return now.QuadPart;
		}

		double SecondsBetween(int64_t from, int64_t to)
		{
			if (from == 0 || g_qpcFreq.QuadPart == 0) return 0.0;
			return (double)(to - from) / (double)g_qpcFreq.QuadPart;
		}

		int64_t NextRoleQueryQpc(int64_t now, int attempts)
		{
			if (attempts >= kRoleMaxAttempts) return INT64_MAX;
			const int64_t seconds = attempts < kRoleFastAttempts ? 1 : (attempts < kRoleSlowAttempts ? 5 : 30);
			return now + seconds * g_qpcFreq.QuadPart;
		}

		int ResolveHand(vr::PropertyContainerHandle_t container)
		{
			auto* props = vr::VRProperties();
			if (!props || container == vr::k_ulInvalidPropertyContainer) return -1;
			vr::ETrackedPropertyError err = vr::TrackedProp_Success;
			const int32_t role = props->GetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, &err);
			if (err != vr::TrackedProp_Success) return -1;
			if (role == vr::TrackedControllerRole_LeftHand) return 0;
			if (role == vr::TrackedControllerRole_RightHand) return 1;
			return -1;
		}

		void ContainmentFault(const char* where, const char* what)
		{
			if (g_faulted.exchange(true, std::memory_order_relaxed)) return;
			LOG("[stick] %s threw: %s. Joystick acceleration is off and sticks pass through unchanged.", where,
			    (what && what[0]) ? what : "(unknown exception)");
		}

		void RegisterAxis(vr::PropertyContainerHandle_t container, const char* path, vr::VRInputComponentHandle_t handle)
		{
			const int hand = ResolveHand(container);
			{
				std::lock_guard<std::mutex> lk(g_axesMutex);
				AxisState& state = g_axes[handle];
				state = AxisState{};
				state.container = container;
				state.hand = hand;
				TrackFastHandleLocked(handle);
				if (hand < 0) g_pumpActive.store(true, std::memory_order_release);
			}
			LOG("[stick] tracking %s handle=%llu container=%llu hand=%s", path, (unsigned long long)handle, (unsigned long long)container,
			    HandName(hand));
		}

		vr::EVRInputError DetourCreateScalarComponent(hook_gate::Epoch epoch, CreateScalarFn original, vr::IVRDriverInput* _this,
		                                              vr::PropertyContainerHandle_t ulContainer, const char* pchName,
		                                              vr::VRInputComponentHandle_t* pHandle, vr::EVRScalarType eType,
		                                              vr::EVRScalarUnits eUnits)
		{
			if (!hook_gate::IsOpen(epoch) || !math::IsStickAxisPath(pchName))
				return original(_this, ulContainer, pchName, pHandle, eType, eUnits);
			using ScalarPath = std::pair<vr::PropertyContainerHandle_t, std::string_view>;
			static thread_local ForwardingScope<ScalarPath>* scalarCreate = nullptr;
			const ForwardingScope scope(scalarCreate, ScalarPath{ulContainer, pchName});
			auto result = original(_this, ulContainer, pchName, pHandle, eType, eUnits);
			if (scope.IsNested() || result != vr::VRInputError_None || !pHandle || *pHandle == vr::k_ulInvalidInputComponentHandle) {
				return result;
			}
			const hook_gate::Scope access(epoch);
			if (!access.Open() || g_faulted.load(std::memory_order_relaxed)) return result;
			try {
				RegisterAxis(ulContainer, pchName, *pHandle);
			}
			catch (const std::exception& ex) {
				ContainmentFault("CreateScalarComponent", ex.what());
			}
			catch (...) {
				ContainmentFault("CreateScalarComponent", nullptr);
			}
			return result;
		}

		float EasedValue(vr::IVRDriverInput* iface, UpdateScalarFn original, vr::VRInputComponentHandle_t handle, float value)
		{
			if (!g_armed.load(std::memory_order_acquire) || !IsTrackedHandleFast(handle)) return value;
			const int64_t now = NowQpc();

			bool logFirst = false;
			int hand = -1;
			math::Ramp ramp;
			float eased = value;
			{
				std::lock_guard<std::mutex> lk(g_axesMutex);
				auto it = g_axes.find(handle);
				if (it == g_axes.end()) return value;
				AxisState& state = it->second;
				state.iface = iface;
				state.update = original;
				state.lastDriverUpdateQpc = now;
				state.lastInput = value;
				state.configChanged = false;
				hand = state.hand;
				ramp = RampFor(hand);
				const double dt = SecondsBetween(state.lastStepQpc, now);
				state.lastStepQpc = now;
				logFirst = !state.loggedFirstUpdate;
				state.loggedFirstUpdate = true;
				eased = (float)math::OnDriverSample(state.filter, value, dt, ramp);
				if (hand >= 0 && !math::IsSettled(state.filter)) {
					g_pumpActive.store(true, std::memory_order_release);
				}
			}
			if (logFirst) {
				LogDiagnosticLine(
				    "[stick] first update handle=%llu hand=%s value=%.3f push=%.2fs held_back=%.2f delay=%.2fs release=%.2fs scale=%.2f "
				    "limit=%.2f",
				    (unsigned long long)handle, HandName(hand), value, ramp.pushSeconds, ramp.heldBack, ramp.delaySeconds,
				    ramp.releaseSeconds, ramp.scale, ramp.limit);
			}
			return eased;
		}

		vr::EVRInputError DetourUpdateScalarComponent(hook_gate::Epoch epoch, UpdateScalarFn original, vr::IVRDriverInput* _this,
		                                              vr::VRInputComponentHandle_t ulComponent, float fNewValue, double fTimeOffset)
		{
			const ForwardingScope scope(scalarUpdate, ulComponent);
			float value = fNewValue;
			if (!scope.IsNested() && std::isfinite(fNewValue)) {
				const hook_gate::Scope access(epoch);
				if (access.Open() && !g_faulted.load(std::memory_order_relaxed)) {
					try {
						value = EasedValue(_this, original, ulComponent, fNewValue);
					}
					catch (const std::exception& ex) {
						ContainmentFault("UpdateScalarComponent", ex.what());
					}
					catch (...) {
						ContainmentFault("UpdateScalarComponent", nullptr);
					}
				}
			}
			return original(_this, ulComponent, value, fTimeOffset);
		}

		void PumpImpl()
		{
			const int64_t now = NowQpc();
			g_pumpUpdates.clear();
			g_pumpRoleQueries.clear();
			g_pumpQuietLogs.clear();
			{
				std::lock_guard<std::mutex> lk(g_axesMutex);
				bool anyPending = false;
				for (auto& [handle, state] : g_axes) {
					if (state.hand < 0) {
						if (now >= state.nextRoleQueryQpc) {
							state.nextRoleQueryQpc = NextRoleQueryQpc(now, ++state.roleAttempts);
							g_pumpRoleQueries.push_back({handle, state.container});
						}
						if (state.roleAttempts < kRoleMaxAttempts) anyPending = true;
						continue;
					}
					const bool quiet = math::NeedsPump(state.filter, SecondsBetween(state.lastDriverUpdateQpc, now));
					const bool resend = state.configChanged;
					state.configChanged = false;
					if (state.iface && (quiet || resend)) {
						const math::Ramp ramp = RampFor(state.hand);
						const double dt = SecondsBetween(state.lastStepQpc, now);
						state.lastStepQpc = now;
						if (quiet && !state.loggedFirstPump) {
							state.loggedFirstPump = true;
							g_pumpQuietLogs.push_back({handle, state.hand});
						}
						const double eased =
						    resend ? math::OnDriverSample(state.filter, state.lastInput, dt, ramp) : math::Advance(state.filter, dt, ramp);
						g_pumpUpdates.push_back({state.iface, state.update, handle, (float)eased});
					}
					if (state.iface && !math::IsSettled(state.filter)) anyPending = true;
				}
				g_pumpActive.store(anyPending, std::memory_order_release);
			}

			for (const auto& quietLog : g_pumpQuietLogs) {
				LogDiagnosticLine("[stick] driver went quiet mid-ramp on handle=%llu hand=%s; easing from the frame loop",
				                  (unsigned long long)quietLog.handle, HandName(quietLog.hand));
			}

			for (const auto& query : g_pumpRoleQueries) {
				const int hand = ResolveHand(query.container);
				if (hand < 0) continue;
				{
					std::lock_guard<std::mutex> lk(g_axesMutex);
					auto it = g_axes.find(query.handle);
					if (it == g_axes.end()) continue;
					it->second.hand = hand;
					if (it->second.iface && (it->second.configChanged || !math::IsSettled(it->second.filter))) {
						g_pumpActive.store(true, std::memory_order_release);
					}
				}
				LOG("[stick] handle=%llu resolved to the %s hand", (unsigned long long)query.handle, HandName(hand));
			}

			for (const auto& update : g_pumpUpdates) {
				const ForwardingScope scope(scalarUpdate, update.handle);
				update.update(update.iface, update.handle, update.value, 0.0);
			}
		}

	}

	void Init()
	{
		QueryPerformanceFrequency(&g_qpcFreq);
		g_faulted.store(false, std::memory_order_relaxed);
		{
			std::lock_guard<std::mutex> lk(g_axesMutex);
			g_pumpActive.store(!g_axes.empty(), std::memory_order_release);
		}
		g_armed.store(true, std::memory_order_release);
		LOG("%s", "[stick] Init: joystick acceleration armed, awaiting IVRDriverInput interface queries");
	}

	void Shutdown()
	{
		g_armed.store(false, std::memory_order_release);
		g_pumpActive.store(false, std::memory_order_release);
		{
			std::lock_guard<std::mutex> lk(g_axesMutex);
			g_axes.clear();
			ClearFastHandlesLocked();
			g_config = {};
			for (auto& ramp : g_ramps)
				ramp = {};
			g_pumpActive.store(false, std::memory_order_release);
		}
		g_pumpUpdates.clear();
		g_pumpRoleQueries.clear();
		g_pumpQuietLogs.clear();
		LOG("%s", "[stick] Shutdown: joystick acceleration disarmed");
	}

	void SetConfig(const protocol::StickSmoothingConfig& config)
	{
		math::Ramp ramps[math::kHandCount];
		bool changed = false;
		{
			std::lock_guard<std::mutex> lk(g_axesMutex);
			for (int hand = 0; hand < math::kHandCount; ++hand) {
				const protocol::StickRampConfig& stick = config.sticks[hand];
				const protocol::StickRampConfig& previous = g_config.sticks[hand];
				changed |= stick.pushMs != previous.pushMs || stick.releaseMs != previous.releaseMs || stick.delayMs != previous.delayMs ||
				           stick.strength != previous.strength || stick.lockedPct != previous.lockedPct;
				g_ramps[hand] = math::RampFromSettings(stick.pushMs, stick.releaseMs, stick.strength, stick.delayMs, stick.lockedPct,
				                                       hand == math::kTurnHand);
				ramps[hand] = g_ramps[hand];
			}
			g_config = config;
			if (changed) {
				for (auto& [handle, state] : g_axes)
					state.configChanged = true;
				if (!g_axes.empty()) g_pumpActive.store(true, std::memory_order_release);
			}
		}
		if (changed) {
			LOG("[stick] joystick acceleration left: build-up=%.2fs start=%.0f%% delay=%.2fs stop=%.2fs locked=%u%% (scaled), right: "
			    "build-up=%.2fs start=%.0f%% delay=%.2fs stop=%.2fs locked=%u%% (capped)",
			    ramps[0].pushSeconds, (1.0 - ramps[0].heldBack) * 100.0, ramps[0].delaySeconds, ramps[0].releaseSeconds,
			    (unsigned)config.sticks[0].lockedPct, ramps[1].pushSeconds, (1.0 - ramps[1].heldBack) * 100.0, ramps[1].delaySeconds,
			    ramps[1].releaseSeconds, (unsigned)config.sticks[1].lockedPct);
		}
	}

	void Pump()
	{
		if (!g_pumpActive.load(std::memory_order_acquire)) {
			return;
		}
		hook_gate::Scope gate;
		if (!gate.Open() || !g_armed.load(std::memory_order_acquire) || g_faulted.load(std::memory_order_relaxed)) {
			return;
		}
		try {
			PumpImpl();
		}
		catch (const std::exception& ex) {
			ContainmentFault("RunFrame pump", ex.what());
		}
		catch (...) {
			ContainmentFault("RunFrame pump", nullptr);
		}
	}

	std::array<method_hooks::Patch, 2> PublicHookPatches()
	{
		return {method_hooks::Method<2, &DetourCreateScalarComponent>, method_hooks::Method<3, &DetourUpdateScalarComponent>};
	}

	bool TryInstallPublicHooks(void* iface, size_t requiredSlots)
	{
		return method_hooks::Install(iface, requiredSlots, PublicHookPatches());
	}

}
