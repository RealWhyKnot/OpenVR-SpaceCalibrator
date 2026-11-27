#include "Hooking.h"
#include "Logging.h"
#include "StickHook.h"
#include "StickSmoothingMath.h"

#include <MinHook.h>

#include <cstdio>
#include <cstring>
#include <map>
#include <windows.h>

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr vr::PropertyContainerHandle_t kLeftController = 11;
	constexpr vr::PropertyContainerHandle_t kRightController = 12;
	constexpr vr::PropertyContainerHandle_t kTracker = 13;

	class FakeDriverInput : public vr::IVRDriverInput
	{
	public:
		std::map<vr::VRInputComponentHandle_t, float> lastValue;
		std::map<vr::VRInputComponentHandle_t, int> updates;
		std::map<vr::VRInputComponentHandle_t, double> lastTimeOffset;
		vr::VRInputComponentHandle_t nextHandle = 100;

		__declspec(noinline) vr::EVRInputError CreateBooleanComponent(vr::PropertyContainerHandle_t, const char*,
		                                                              vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle++;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateBooleanComponent(vr::VRInputComponentHandle_t, bool, double) override
		{
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateScalarComponent(vr::PropertyContainerHandle_t, const char*,
		                                                             vr::VRInputComponentHandle_t* pHandle, vr::EVRScalarType type,
		                                                             vr::EVRScalarUnits) override
		{
			if (type != vr::VRScalarType_Absolute) return vr::VRInputError_InvalidParam;
			*pHandle = nextHandle++;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateScalarComponent(vr::VRInputComponentHandle_t handle, float value,
		                                                             double timeOffset) override
		{
			lastValue[handle] = value;
			updates[handle]++;
			lastTimeOffset[handle] = timeOffset;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateHapticComponent(vr::PropertyContainerHandle_t, const char*,
		                                                             vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle++;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError CreateSkeletonComponent(vr::PropertyContainerHandle_t, const char*, const char*, const char*,
		                                                               vr::EVRSkeletalTrackingLevel, const vr::VRBoneTransform_t*, uint32_t,
		                                                               vr::VRInputComponentHandle_t* pHandle) override
		{
			*pHandle = nextHandle++;
			return vr::VRInputError_None;
		}
		__declspec(noinline) vr::EVRInputError UpdateSkeletonComponent(vr::VRInputComponentHandle_t, vr::EVRSkeletalMotionRange,
		                                                               const vr::VRBoneTransform_t*, uint32_t) override
		{
			return vr::VRInputError_None;
		}
	};

	class FakeProperties : public vr::IVRProperties
	{
	public:
		std::map<vr::PropertyContainerHandle_t, int32_t> roles;
		std::map<vr::PropertyContainerHandle_t, int> roleReads;

		vr::ETrackedPropertyError ReadPropertyBatch(vr::PropertyContainerHandle_t container, vr::PropertyRead_t* batch,
		                                            uint32_t count) override
		{
			for (uint32_t i = 0; i < count; ++i) {
				vr::PropertyRead_t& read = batch[i];
				if (read.prop == vr::Prop_ControllerRoleHint_Int32) ++roleReads[container];
				auto it = roles.find(container);
				if (read.prop != vr::Prop_ControllerRoleHint_Int32 || it == roles.end() || read.unBufferSize < sizeof(int32_t)) {
					read.eError = vr::TrackedProp_UnknownProperty;
					read.unTag = vr::k_unInvalidPropertyTag;
					read.unRequiredBufferSize = 0;
					continue;
				}
				std::memcpy(read.pvBuffer, &it->second, sizeof(int32_t));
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

	vr::EVRInitError InitContext()
	{
		VR_INIT_SERVER_DRIVER_CONTEXT(&g_context);
		return vr::VRInitError_None;
	}

	vr::VRInputComponentHandle_t Create(vr::PropertyContainerHandle_t container, const char* path)
	{
		vr::VRInputComponentHandle_t handle = vr::k_ulInvalidInputComponentHandle;
		g_input->CreateScalarComponent(container, path, &handle, vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
		return handle;
	}

	void SetStrengths(uint8_t left, uint8_t right)
	{
		protocol::StickSmoothingConfig config{};
		config.sticks[0] = {spacecal::stick::LegacyPushMs(left), spacecal::stick::LegacyReleaseMs(left), 100, 0};
		config.sticks[1] = {spacecal::stick::LegacyPushMs(right), spacecal::stick::LegacyReleaseMs(right), 100, 0};
		spacecal::stick_hook::SetConfig(config);
	}

	int64_t g_fakeTicks = 0;
	int64_t g_ticksPerSecond = 0;

	BOOL WINAPI FakeQueryPerformanceCounter(LARGE_INTEGER* out)
	{
		out->QuadPart = g_fakeTicks;
		return TRUE;
	}

	bool InstallFakeClock()
	{
		LARGE_INTEGER freq{};
		LARGE_INTEGER start{};
		QueryPerformanceFrequency(&freq);
		QueryPerformanceCounter(&start);
		g_ticksPerSecond = freq.QuadPart;
		g_fakeTicks = start.QuadPart + g_ticksPerSecond;
		void* target = nullptr;
		if (MH_CreateHookApiEx(L"kernel32", "QueryPerformanceCounter", reinterpret_cast<void*>(&FakeQueryPerformanceCounter), nullptr,
		                       &target) != MH_OK) {
			return false;
		}
		if (MH_EnableHook(target) != MH_OK) return false;
		LARGE_INTEGER probe{};
		QueryPerformanceCounter(&probe);
		return probe.QuadPart == g_fakeTicks;
	}

	void AdvanceMs(int ms)
	{
		g_fakeTicks += g_ticksPerSecond * ms / 1000;
	}

	void TestOffForwardsRawValues(vr::VRInputComponentHandle_t leftX)
	{
		SetStrengths(0, 0);
		g_input->UpdateScalarComponent(leftX, 0.42f, -0.003);
		CHECK(g_fakeInput.lastValue[leftX] == 0.42f);
		CHECK(g_fakeInput.lastTimeOffset[leftX] == -0.003);
		g_input->UpdateScalarComponent(leftX, 0.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftX] == 0.0f);
	}

	void TestEachHandUsesItsOwnSlider(vr::VRInputComponentHandle_t leftX, vr::VRInputComponentHandle_t rightX)
	{
		SetStrengths(0, 100);
		g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		g_input->UpdateScalarComponent(rightX, 1.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftX] == 1.0f);
		CHECK(g_fakeInput.lastValue[rightX] < 0.01f);

		AdvanceMs(60);
		g_input->UpdateScalarComponent(rightX, 1.0f, 0.0);
		const float eased = g_fakeInput.lastValue[rightX];
		CHECK(eased > 0.0f);
		CHECK(eased < 0.5f);
	}

	void TestStrengthSendsTheStartSpeedOnTheFirstSample(vr::VRInputComponentHandle_t leftY)
	{
		protocol::StickSmoothingConfig config{};
		config.sticks[0] = {3000, 0, 60, 0};
		spacecal::stick_hook::SetConfig(config);
		g_input->UpdateScalarComponent(leftY, -1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftY] + 0.4f) < 1e-6f);
		AdvanceMs(60);
		g_input->UpdateScalarComponent(leftY, -1.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftY] < -0.4f);
		CHECK(g_fakeInput.lastValue[leftY] > -0.5f);
		g_input->UpdateScalarComponent(leftY, 0.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftY] == 0.0f);
	}

	void TestDelayHoldsTheStartSpeedThroughTheHook(vr::VRInputComponentHandle_t leftThumbX)
	{
		protocol::StickSmoothingConfig config{};
		config.sticks[0] = {3000, 0, 60, 0, 400};
		spacecal::stick_hook::SetConfig(config);
		g_input->UpdateScalarComponent(leftThumbX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftThumbX] - 0.4f) < 1e-6f);
		AdvanceMs(100);
		g_input->UpdateScalarComponent(leftThumbX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftThumbX] - 0.4f) < 1e-6f);
		AdvanceMs(450);
		g_input->UpdateScalarComponent(leftThumbX, 1.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftThumbX] > 0.4f);
		CHECK(g_fakeInput.lastValue[leftThumbX] < 1.0f);
	}

	void TestLockedSpeedHoldsThroughTheHook(vr::VRInputComponentHandle_t leftX)
	{
		SetStrengths(0, 0);
		g_input->UpdateScalarComponent(leftX, 0.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftX] == 0.0f);
		protocol::StickSmoothingConfig config{};
		config.sticks[0] = {3000, 500, 60, 50, 400};
		spacecal::stick_hook::SetConfig(config);
		g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.4f) < 1e-6f);
		AdvanceMs(300);
		g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.4f) < 1e-6f);
		AdvanceMs(1600);
		g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		CHECK(g_fakeInput.lastValue[leftX] > 0.4f);
		CHECK(g_fakeInput.lastValue[leftX] < 0.5f);
		for (int i = 0; i < 200; ++i) {
			AdvanceMs(50);
			g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		}
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.5f) < 1e-6f);
		const int driverUpdates = g_fakeInput.updates[leftX];
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[leftX] == driverUpdates);

		g_input->UpdateScalarComponent(leftX, 0.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.5f) < 1e-6f);
		AdvanceMs(100);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[leftX] > 0.0f);
		CHECK(g_fakeInput.lastValue[leftX] < 0.5f);

		SetStrengths(0, 0);
		g_input->UpdateScalarComponent(leftX, 0.8f, 0.0);
		CHECK(g_fakeInput.lastValue[leftX] == 0.8f);
		g_input->UpdateScalarComponent(leftX, 0.0f, 0.0);
	}

	void TestPumpKeepsRampingWhenDriverGoesQuiet(vr::VRInputComponentHandle_t rightY)
	{
		SetStrengths(0, 50);
		g_input->UpdateScalarComponent(rightY, -1.0f, 0.0);
		const int driverUpdates = g_fakeInput.updates[rightY];

		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[rightY] == driverUpdates);

		float previous = g_fakeInput.lastValue[rightY];
		int pumped = 0;
		for (int i = 0; i < 140; ++i) {
			AdvanceMs(25);
			spacecal::stick_hook::Pump();
			const float now = g_fakeInput.lastValue[rightY];
			CHECK(now <= previous);
			if (g_fakeInput.updates[rightY] > driverUpdates + pumped) ++pumped;
			previous = now;
		}
		CHECK(pumped > 5);
		CHECK(g_fakeInput.lastValue[rightY] == -1.0f);
		CHECK(g_fakeInput.lastTimeOffset[rightY] == 0.0);

		const int settledUpdates = g_fakeInput.updates[rightY];
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[rightY] == settledUpdates);
	}

	void TestTurningOffMidRampSnapsToTheStick(vr::VRInputComponentHandle_t rightY)
	{
		SetStrengths(0, 100);
		g_input->UpdateScalarComponent(rightY, 0.0f, 0.0);
		CHECK(g_fakeInput.lastValue[rightY] == -1.0f);
		AdvanceMs(30);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[rightY] < -0.5f);
		CHECK(g_fakeInput.lastValue[rightY] > -1.0f);

		SetStrengths(0, 0);
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[rightY] == 0.0f);
	}

	void TestNewSettingsReachAHeldStick(vr::VRInputComponentHandle_t leftX)
	{
		protocol::StickSmoothingConfig config{};
		config.sticks[0] = {0, 500, 75, 50, 0};
		spacecal::stick_hook::SetConfig(config);
		g_input->UpdateScalarComponent(leftX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.5f) < 1e-6f);
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		const int driverUpdates = g_fakeInput.updates[leftX];

		spacecal::stick_hook::SetConfig(config);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[leftX] == driverUpdates);

		config.sticks[0].lockedPct = 80;
		spacecal::stick_hook::SetConfig(config);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[leftX] == driverUpdates + 1);
		CHECK(std::fabs(g_fakeInput.lastValue[leftX] - 0.8f) < 1e-6f);
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.updates[leftX] == driverUpdates + 1);

		SetStrengths(0, 0);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[leftX] == 1.0f);
		g_input->UpdateScalarComponent(leftX, 0.0f, 0.0);
	}

	void TestTurnStickCapsAtTheLockedSpeed(vr::VRInputComponentHandle_t rightX)
	{
		SetStrengths(0, 0);
		g_input->UpdateScalarComponent(rightX, 0.0f, 0.0);
		protocol::StickSmoothingConfig config{};
		config.sticks[1] = {3000, 500, 60, 50, 400};
		spacecal::stick_hook::SetConfig(config);
		g_input->UpdateScalarComponent(rightX, 0.3f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] - 0.12f) < 1e-6f);
		AdvanceMs(20);
		g_input->UpdateScalarComponent(rightX, -0.45f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] + 0.18f) < 1e-6f);
		AdvanceMs(20);
		g_input->UpdateScalarComponent(rightX, 1.0f, 0.0);
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] - 0.4f) < 1e-6f);
		for (int i = 0; i < 200; ++i) {
			AdvanceMs(50);
			g_input->UpdateScalarComponent(rightX, 1.0f, 0.0);
		}
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] - 0.5f) < 1e-6f);

		config.sticks[1].lockedPct = 80;
		spacecal::stick_hook::SetConfig(config);
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] - 0.5f) < 1e-6f);
		for (int i = 0; i < 200; ++i) {
			AdvanceMs(25);
			spacecal::stick_hook::Pump();
		}
		CHECK(std::fabs(g_fakeInput.lastValue[rightX] - 0.8f) < 1e-6f);

		SetStrengths(0, 0);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[rightX] == 1.0f);
		g_input->UpdateScalarComponent(rightX, 0.0f, 0.0);
	}

	void TestOtherAxesAndUnknownDevicesPassThrough(vr::VRInputComponentHandle_t trigger, vr::VRInputComponentHandle_t trackerX)
	{
		SetStrengths(100, 100);
		g_input->UpdateScalarComponent(trigger, 0.8f, 0.0);
		CHECK(g_fakeInput.lastValue[trigger] == 0.8f);
		g_input->UpdateScalarComponent(trackerX, 0.6f, 0.0);
		CHECK(g_fakeInput.lastValue[trackerX] == 0.6f);
	}

	void TestLateRoleIsPickedUpByThePump(vr::VRInputComponentHandle_t trackerX)
	{
		SetStrengths(100, 100);
		g_context.properties.roles[kTracker] = vr::TrackedControllerRole_LeftHand;
		AdvanceMs(1100);
		spacecal::stick_hook::Pump();
		g_input->UpdateScalarComponent(trackerX, -0.6f, 0.0);
		CHECK(g_fakeInput.lastValue[trackerX] == 0.0f);
		AdvanceMs(25);
		spacecal::stick_hook::Pump();
		CHECK(g_fakeInput.lastValue[trackerX] < 0.0f);
		CHECK(g_fakeInput.lastValue[trackerX] > -0.6f);
	}

	void TestUnresolvedRoleBacksOffAndStops()
	{
		constexpr vr::PropertyContainerHandle_t kSilent = 14;
		SetStrengths(100, 100);
		const auto silentX = Create(kSilent, "/input/joystick/x");
		CHECK(silentX != vr::k_ulInvalidInputComponentHandle);
		const int afterCreate = g_context.properties.roleReads[kSilent];
		CHECK(afterCreate >= 1);

		for (int second = 0; second < 2400; ++second) {
			AdvanceMs(1000);
			spacecal::stick_hook::Pump();
			if (second == 20) {
				const int early = g_context.properties.roleReads[kSilent] - afterCreate;
				CHECK(early >= 16);
				CHECK(early <= 20);
			}
		}
		const int total = g_context.properties.roleReads[kSilent] - afterCreate;
		CHECK(total == 64);

		for (int second = 0; second < 300; ++second) {
			AdvanceMs(1000);
			spacecal::stick_hook::Pump();
		}
		CHECK(g_context.properties.roleReads[kSilent] - afterCreate == total);

		g_input->UpdateScalarComponent(silentX, 0.5f, 0.0);
		CHECK(g_fakeInput.lastValue[silentX] == 0.5f);
	}

}

int main()
{
	LogFile = stdout;
	CHECK(InitContext() == vr::VRInitError_None);
	CHECK(MH_Initialize() == MH_OK);
	CHECK(InstallFakeClock());

	g_context.properties.roles[kLeftController] = vr::TrackedControllerRole_LeftHand;
	g_context.properties.roles[kRightController] = vr::TrackedControllerRole_RightHand;

	spacecal::stick_hook::Init();
	CHECK(spacecal::stick_hook::TryInstallPublicHooks(g_input));
	spacecal::hook_gate::Reopen();

	const auto leftX = Create(kLeftController, "/input/joystick/x");
	const auto leftY = Create(kLeftController, "/input/joystick/y");
	const auto leftThumbX = Create(kLeftController, "/input/thumbstick/x");
	const auto rightX = Create(kRightController, "/input/thumbstick/x");
	const auto rightY = Create(kRightController, "/input/thumbstick/y");
	const auto trigger = Create(kRightController, "/input/trigger/value");
	const auto trackerX = Create(kTracker, "/input/joystick/x");

	TestOffForwardsRawValues(leftX);
	TestEachHandUsesItsOwnSlider(leftX, rightX);
	TestStrengthSendsTheStartSpeedOnTheFirstSample(leftY);
	TestDelayHoldsTheStartSpeedThroughTheHook(leftThumbX);
	TestLockedSpeedHoldsThroughTheHook(leftX);
	TestPumpKeepsRampingWhenDriverGoesQuiet(rightY);
	TestTurningOffMidRampSnapsToTheStick(rightY);
	TestNewSettingsReachAHeldStick(leftX);
	TestTurnStickCapsAtTheLockedSpeed(rightX);
	TestOtherAxesAndUnknownDevicesPassThrough(trigger, trackerX);
	TestLateRoleIsPickedUpByThePump(trackerX);
	TestUnresolvedRoleBacksOffAndStops();

	spacecal::hook_gate::Close();
	spacecal::stick_hook::Shutdown();

	if (failures == 0) {
		std::printf("stick_hook_tests: all tests passed\n");
		return 0;
	}
	std::printf("stick_hook_tests: %d failure(s)\n", failures);
	return 1;
}
