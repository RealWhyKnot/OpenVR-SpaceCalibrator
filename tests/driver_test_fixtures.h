#pragma once

#include <Windows.h>

#include <openvr_driver.h>

#include "Protocol.h"

#include <cstdio>
#include <cstring>
#include <memory>

namespace driver_test {

	inline int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	using DriverFactory = void* (*)(const char*, int*);
	using PoseUpdate = void (*)(vr::IVRServerDriverHost*, uint32_t, const vr::DriverPose_t&, uint32_t);

	inline vr::IServerTrackedDeviceProvider* Provider(HMODULE module)
	{
		if (!module) return nullptr;
		const auto factory = reinterpret_cast<DriverFactory>(GetProcAddress(module, "HmdDriverFactory"));
		return factory ? static_cast<vr::IServerTrackedDeviceProvider*>(factory(vr::IServerTrackedDeviceProvider_Version, nullptr))
		               : nullptr;
	}

	using InterfaceQuery = void* (*)(vr::IVRDriverContext*, const char*, vr::EVRInitError*);

	inline void** InterfaceTable(void* object)
	{
		void** table = nullptr;
		ReadProcessMemory(GetCurrentProcess(), object, &table, sizeof(table), nullptr);
		return table;
	}

	inline InterfaceQuery ContextQuery(vr::IVRDriverContext* context)
	{
		void** table = InterfaceTable(context);
		return table ? reinterpret_cast<InterfaceQuery>(table[0]) : nullptr;
	}

	class PoseHost : public vr::IVRServerDriverHost
	{
	public:
		double lastX = 0.0;
		double lastOriginX = 0.0;
		unsigned poses = 0;

		bool TrackedDeviceAdded(const char*, vr::ETrackedDeviceClass, vr::ITrackedDeviceServerDriver*) override { return false; }
		void TrackedDevicePoseUpdated(uint32_t id, const vr::DriverPose_t& pose, uint32_t) override
		{
			++poses;
			if (id == 0) {
				lastOriginX = pose.vecWorldFromDriverTranslation[0];
				lastX = lastOriginX + pose.vecPosition[0];
			}
		}
		void VsyncEvent(double) override {}
		void VendorSpecificEvent(uint32_t, vr::EVREventType, const vr::VREvent_Data_t&, double) override {}
		bool IsExiting() override { return false; }
		bool PollNextEvent(vr::VREvent_t*, uint32_t) override { return false; }
		void GetRawTrackedDevicePoses(float, vr::TrackedDevicePose_t*, uint32_t) override {}
		void RequestRestart(const char*, const char*, const char*, const char*) override {}
		uint32_t GetFrameTimings(vr::Compositor_FrameTiming*, uint32_t count) override { return count + 1; }
		void SetDisplayEyeToHead(uint32_t, const vr::HmdMatrix34_t&, const vr::HmdMatrix34_t&) override {}
		void SetDisplayProjectionRaw(uint32_t, const vr::HmdRect2_t&, const vr::HmdRect2_t&) override {}
		void SetRecommendedRenderTargetSize(uint32_t, uint32_t, uint32_t) override {}
	};

	class SessionContext : public vr::IVRDriverContext
	{
	public:
		vr::IVRServerDriverHost* host;
		vr::IVRDriverInput* input = nullptr;
		vr::DriverHandle_t handle;

		explicit SessionContext(vr::IVRServerDriverHost* host, vr::DriverHandle_t handle = 2) : host(host), handle(handle) {}

		void* GetGenericInterface(const char* version, vr::EVRInitError* error) override
		{
			if (error) *error = vr::VRInitError_None;
			if (std::strcmp(version, vr::IVRServerDriverHost_Version) == 0) return host;
			if (std::strcmp(version, vr::IVRDriverInput_Version) == 0) return input;
			return this;
		}
		vr::DriverHandle_t GetDriverHandle() override { return handle; }
	};

	using TestPipe = std::unique_ptr<void, decltype(&CloseHandle)>;

	inline TestPipe ConnectPipe()
	{
		const ULONGLONG deadline = GetTickCount64() + 3000;
		do {
			const HANDLE pipe =
			    CreateFileA(OPENVR_SPACECALIBRATOR_PIPE_NAME, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
			if (pipe != INVALID_HANDLE_VALUE) {
				TestPipe client(pipe, CloseHandle);
				ULONG process = 0;
				DWORD mode = PIPE_READMODE_MESSAGE;
				if (GetNamedPipeServerProcessId(pipe, &process) && process == GetCurrentProcessId() &&
				    SetNamedPipeHandleState(pipe, &mode, nullptr, nullptr))
					return client;
				break;
			}
			Sleep(10);
		} while (GetTickCount64() < deadline);
		return TestPipe(nullptr, CloseHandle);
	}

	inline bool Exchange(HANDLE pipe, protocol::Request request, protocol::Response& response)
	{
		DWORD bytes = 0;
		return TransactNamedPipe(pipe, &request, sizeof(request), &response, sizeof(response), &bytes, nullptr) &&
		       bytes == sizeof(response);
	}

	inline protocol::Response Send(HANDLE pipe, const protocol::Request& request)
	{
		protocol::Response response{};
		if (pipe && Exchange(pipe, request, response)) return response;
		CHECK(false);
		return {};
	}

	inline protocol::Response Send(const protocol::Request& request)
	{
		return Send(ConnectPipe().get(), request);
	}

	inline vr::DriverPose_t TrackingPose()
	{
		vr::DriverPose_t pose{};
		pose.poseIsValid = pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation.w = pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = 1.0;
		pose.vecPosition[1] = 1.5;
		return pose;
	}

	inline void FeedPose(vr::IVRServerDriverHost* host, double rawX, bool tracker)
	{
		const auto update = reinterpret_cast<PoseUpdate>(InterfaceTable(host)[1]);
		auto pose = TrackingPose();
		if (tracker) update(host, 1, pose, sizeof(pose));
		pose.vecWorldFromDriverTranslation[0] = rawX;
		update(host, 0, pose, sizeof(pose));
	}

}
