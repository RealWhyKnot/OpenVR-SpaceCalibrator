#include "InterfaceHookInjector.h"
#include "DriverInputVTable.h"
#include "ForwardingScope.h"
#include "Hooking.h"
#include "HookGate.h"
#include "Logging.h"
#include "PoseHookGuard.h"
#include "ServerTrackedDeviceProvider.h"
#include "SkeletalHook.h"
#include "StickHook.h"

#include <atomic>
#include <cstring>

namespace {

	namespace hook_gate = spacecal::hook_gate;
	namespace method_hooks = spacecal::method_hooks;

	using GetGenericInterfaceFn = void* (*)(vr::IVRDriverContext*, const char*, vr::EVRInitError*);
	using TrackedDevicePoseUpdatedFn = void (*)(vr::IVRServerDriverHost*, uint32_t, const vr::DriverPose_t*, uint32_t);

	ServerTrackedDeviceProvider* driver = nullptr;

	void DetourTrackedDevicePoseUpdated(hook_gate::Epoch epoch, TrackedDevicePoseUpdatedFn original, vr::IVRServerDriverHost* host,
	                                    uint32_t device, const vr::DriverPose_t* newPose, uint32_t poseSize)
	{
		const auto action = spacecal::ClassifyPoseUpdate(newPose, poseSize);
		if (action == spacecal::PoseHookAction::Drop) return;
		if (action == spacecal::PoseHookAction::Forward) {
			original(host, device, newPose, poseSize);
			return;
		}
		static thread_local spacecal::ForwardingScope<uint32_t>* poseUpdate = nullptr;
		const spacecal::ForwardingScope forwarding(poseUpdate, device);
		const vr::DriverPose_t* output = newPose;
		vr::DriverPose_t transformed;
		if (!forwarding.IsNested()) {
			const hook_gate::Scope access(epoch);
			if (access.Open()) {
				transformed = *newPose;
				if (!driver->HandleDevicePoseUpdated(device, transformed)) return;
				output = &transformed;
			}
		}
		original(host, device, output, poseSize);
	}

	bool InstallPoseHook(void* iface, size_t slots)
	{
		return method_hooks::Install(iface, slots, {method_hooks::Method<1, &DetourTrackedDevicePoseUpdated>});
	}

	struct InterfaceHooks
	{
		size_t hostSlots = 0;
		spacecal::DriverInputInterface input{};
	};

	InterfaceHooks HooksFor(const char* version)
	{
		if (std::strcmp(version, "IVRServerDriverHost_005") == 0) return {8};
		if (std::strcmp(version, "IVRServerDriverHost_006") == 0) return {12};
		return {0, spacecal::DriverInputInterfaceFor(version)};
	}

	bool InstallReturnedInterface(void* iface, InterfaceHooks hooks)
	{
		if (hooks.hostSlots) return InstallPoseHook(iface, hooks.hostSlots);
		const auto [createScalar, updateScalar] = spacecal::stick_hook::PublicHookPatches();
		const auto [createSkeleton, updateSkeleton] = spacecal::skeletal_hook::PublicHookPatches(hooks.input);
		return method_hooks::Install(iface, hooks.input.requiredSlots, {createScalar, updateScalar, createSkeleton, updateSkeleton});
	}

	void* DetourGetGenericInterface(hook_gate::Epoch epoch, GetGenericInterfaceFn original, vr::IVRDriverContext* context,
	                                const char* version, vr::EVRInitError* error)
	{
		void* iface = original(context, version, error);
		if (!version || !iface || iface == context || !hook_gate::IsOpen(epoch) || epoch != hook_gate::Current()) return iface;
		const auto hooks = HooksFor(version);
		if (!hooks.hostSlots && !hooks.input.requiredSlots) return iface;
		const hook_gate::Scope access(epoch);
		if (!access.Open()) return iface;

		try {
			if (InstallReturnedInterface(iface, hooks)) return iface;
		}
		catch (...) {
			if (epoch != hook_gate::Current()) return iface;
		}
		static std::atomic<bool> logged{false};
		if (epoch == hook_gate::Current() && !logged.exchange(true)) {
			LOG("Could not hook %s returned by GetGenericInterface", version);
		}
		return iface;
	}

}

bool InstallHooks(vr::IVRDriverContext* context)
{
	try {
		auto* host = vr::VRServerDriverHost();
		if (!host || static_cast<void*>(host) == context || !InstallPoseHook(host, 12)) {
			LOG("%s", "Could not hook the primary IVRServerDriverHost_006");
			return false;
		}
		for (const char* version : {"IVRServerDriverHost_005", "IVRDriverInput_004", vr::IVRDriverInput_Version, "IVRDriverInput_002"}) {
			vr::EVRInitError error = vr::VRInitError_None;
			void* iface = context->GetGenericInterface(version, &error);
			if (iface && iface != context && !InstallReturnedInterface(iface, HooksFor(version))) {
				LOG("Warning: could not hook optional interface %s during driver startup; continuing", version);
			}
		}
		constexpr auto query = method_hooks::Method<0, &DetourGetGenericInterface>;
		if (!method_hooks::Install(context, 2, {query})) {
			LOG("%s", "Could not hook IVRDriverContext::GetGenericInterface");
			return false;
		}
		method_hooks::InstallRelatedTables(host, 2, method_hooks::Method<1, &DetourTrackedDevicePoseUpdated>,
		                                   [](const char* name) { return std::strcmp(name, ".?AVIVRServerDriverHost@vr@@") == 0; });
		method_hooks::InstallRelatedTables(context, 2, query,
		                                   [](const char* name) { return std::strcmp(name, ".?AVIVRDriverContext@vr@@") == 0; });
		return true;
	}
	catch (...) {
		LOG("%s", "Interface hook installation failed during driver startup");
		return false;
	}
}

void OpenHooks(ServerTrackedDeviceProvider* provider)
{
	driver = provider;
	hook_gate::Reopen();
}

bool CloseAndDrainHooks()
{
	hook_gate::Close();
	if (!hook_gate::Drain(1000)) {
		static std::atomic<bool> logged{false};
		if (!logged.exchange(true)) {
			LOG("%s", "Hook teardown timed out waiting for session work. Retaining driver state.");
		}
		return false;
	}
	driver = nullptr;
	return true;
}
