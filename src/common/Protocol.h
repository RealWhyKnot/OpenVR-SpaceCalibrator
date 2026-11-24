#pragma once

#include <windows.h>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <cmath>
#include <stdexcept>
#include <functional>

#ifndef _OPENVR_API
#include <openvr_driver.h>
#endif

#define OPENVR_SPACECALIBRATOR_PIPE_NAME "\\\\.\\pipe\\OpenVRSpaceCalibratorDriver"
#define OPENVR_SPACECALIBRATOR_SHMEM_NAME "OpenVRSpaceCalibratorPoseMemoryV1"

#ifdef _OPENVR_API

namespace vr {
	// We can't include openvr_driver.h as it will result in multiple definition of some structures.
	// However, we need to share driver-specific structures with the client application, so duplicate them
	// here.

	struct DriverPose_t
	{
		/* Time offset of this pose, in seconds from the actual time of the pose,
		 * relative to the time of the PoseUpdated() call made by the driver.
		 */
		double poseTimeOffset;

		/* Generally, the pose maintained by a driver
		 * is in an inertial coordinate system different
		 * from the world system of x+ right, y+ up, z+ back.
		 * Also, the driver is not usually tracking the "head" position,
		 * but instead an internal IMU or another reference point in the HMD.
		 * The following two transforms transform positions and orientations
		 * to app world space from driver world space,
		 * and to HMD head space from driver local body space.
		 *
		 * We maintain the driver pose state in its internal coordinate system,
		 * so we can do the pose prediction math without having to
		 * use angular acceleration.  A driver's angular acceleration is generally not measured,
		 * and is instead calculated from successive samples of angular velocity.
		 * This leads to a noisy angular acceleration values, which are also
		 * lagged due to the filtering required to reduce noise to an acceptable level.
		 */
		vr::HmdQuaternion_t qWorldFromDriverRotation;
		double vecWorldFromDriverTranslation[3];

		vr::HmdQuaternion_t qDriverFromHeadRotation;
		double vecDriverFromHeadTranslation[3];

		/* State of driver pose, in meters and radians. */
		/* Position of the driver tracking reference in driver world space
		 * +[0] (x) is right
		 * +[1] (y) is up
		 * -[2] (z) is forward
		 */
		double vecPosition[3];

		/* Velocity of the pose in meters/second */
		double vecVelocity[3];

		/* Acceleration of the pose in meters/second */
		double vecAcceleration[3];

		/* Orientation of the tracker, represented as a quaternion */
		vr::HmdQuaternion_t qRotation;

		/* Angular velocity of the pose in axis-angle
		 * representation. The direction is the angle of
		 * rotation and the magnitude is the angle around
		 * that axis in radians/second. */
		double vecAngularVelocity[3];

		/* Angular acceleration of the pose in axis-angle
		 * representation. The direction is the angle of
		 * rotation and the magnitude is the angle around
		 * that axis in radians/second^2. */
		double vecAngularAcceleration[3];

		ETrackingResult result;

		bool poseIsValid;
		bool willDriftInYaw;
		bool shouldApplyHeadModel;
		bool deviceIsConnected;
	};

}

#endif

namespace protocol {
	const uint32_t Version = 11;

	enum RequestType
	{
		RequestInvalid,
		RequestHandshake,
		RequestSetDeviceTransform,
		RequestSetAlignmentSpeedParams,
		RequestDebugOffset,
		RequestSetSmoothingParams,
		RequestGetSmoothingStats,
		RequestSetFingerSmoothing,
		RequestSetStickSmoothing,
		RequestSetHeadLock,
		RequestGetHeadLockStatus
	};

	enum ResponseType
	{
		ResponseInvalid,
		ResponseHandshake,
		ResponseSuccess,
		ResponseSmoothingStats,
		ResponseHeadLockStatus
	};

	struct SmoothingParams
	{
		uint8_t strength;
	};

	const uint16_t kAllFingersMask = 0x03FF;

	constexpr int FingerBit(int hand, int finger)
	{
		return hand * 5 + finger;
	}

	struct FingerSmoothingConfig
	{
		uint8_t strength;
		uint8_t perFinger[10];
		uint8_t _pad;
		uint16_t fingerMask;
	};

	struct StickRampConfig
	{
		uint16_t pushMs;
		uint16_t releaseMs;
		uint8_t strength;
		uint8_t lockedPct;
		uint16_t delayMs;
	};

	struct StickSmoothingConfig
	{
		StickRampConfig sticks[2];
	};

	struct SmoothingStatsRequest
	{
		uint32_t openVRID;
	};

	struct SmoothingStats
	{
		uint32_t openVRID;
		bool active;
		uint8_t lastResult;
		uint32_t reseeds;
		double rawJitterMm;
		double smoothJitterMm;
	};

	enum HeadLockState : uint8_t
	{
		HeadLockOff = 0,
		HeadLockLocking = 1,
		HeadLockLocked = 2,
		HeadLockHolding = 3,
		HeadLockExiting = 4
	};

	enum HeadLockReason : uint8_t
	{
		HeadLockReasonNone = 0,
		HeadLockReasonTrackerLost = 1,
		HeadLockReasonTrackerStale = 2,
		HeadLockReasonSettling = 3,
		HeadLockReasonHmdInvalid = 4
	};

	struct HeadLockConfig
	{
		uint32_t trackerId;
		uint8_t enable;
		uint8_t absorbJumps;
		uint16_t _pad;
		vr::HmdVector3d_t mountTranslation;
		vr::HmdQuaternionf_t mountRotation;
		float slewRotDegPerSec;
		float slewPosMmPerSec;
		float tauRotSec;
		float tauPosSec;
		vr::HmdVector3_t targetOffset;
		uint32_t _pad2;
	};

	struct HeadLockStatus
	{
		uint8_t state;
		uint8_t reason;
		uint16_t _pad;
		uint32_t holds;
		uint32_t flyawayRejects;
		uint32_t absorbedJumps;
		float deltaMm;
		float deltaDeg;
		float trackerAgeMs;
		uint32_t configGeneration;
	};

	inline constexpr float kHeadLockSlewRotMin = 0.1f, kHeadLockSlewRotMax = 10.0f, kHeadLockSlewRotDefault = 1.5f;
	inline constexpr float kHeadLockSlewPosMin = 1.0f, kHeadLockSlewPosMax = 60.0f, kHeadLockSlewPosDefault = 15.0f;
	inline constexpr float kHeadLockTauMin = 0.5f, kHeadLockTauMax = 30.0f, kHeadLockTauDefault = 3.0f;
	inline constexpr double kHeadLockMountMaxMeters = 1.0;
	inline constexpr double kHeadLockQuatTolerance = 1.0e-3;
	inline constexpr float kHeadLockOffsetMaxMeters = 100.0f;

	inline HeadLockConfig DefaultHeadLockConfig()
	{
		HeadLockConfig c{};
		c.mountRotation = {1.0f, 0.0f, 0.0f, 0.0f};
		c.absorbJumps = 1;
		c.slewRotDegPerSec = kHeadLockSlewRotDefault;
		c.slewPosMmPerSec = kHeadLockSlewPosDefault;
		c.tauRotSec = kHeadLockTauDefault;
		c.tauPosSec = kHeadLockTauDefault;
		return c;
	}

	inline bool HeadLockConfigValid(const HeadLockConfig& c)
	{
		if (c.enable > 1 || c.absorbJumps > 1) return false;
		if (!(c.slewRotDegPerSec >= kHeadLockSlewRotMin && c.slewRotDegPerSec <= kHeadLockSlewRotMax)) return false;
		if (!(c.slewPosMmPerSec >= kHeadLockSlewPosMin && c.slewPosMmPerSec <= kHeadLockSlewPosMax)) return false;
		if (!(c.tauRotSec >= kHeadLockTauMin && c.tauRotSec <= kHeadLockTauMax)) return false;
		if (!(c.tauPosSec >= kHeadLockTauMin && c.tauPosSec <= kHeadLockTauMax)) return false;
		if (!c.enable) return true;
		if (c.trackerId == 0 || c.trackerId >= vr::k_unMaxTrackedDeviceCount) return false;
		const double* t = c.mountTranslation.v;
		for (int i = 0; i < 3; ++i) {
			if (!std::isfinite(t[i]) || std::fabs(t[i]) > kHeadLockMountMaxMeters) return false;
		}
		for (int i = 0; i < 3; ++i) {
			if (!(std::fabs(c.targetOffset.v[i]) <= kHeadLockOffsetMaxMeters)) return false;
		}
		const double w = c.mountRotation.w, x = c.mountRotation.x, y = c.mountRotation.y, z = c.mountRotation.z;
		if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
		const double norm = std::sqrt(w * w + x * x + y * y + z * z);
		return std::fabs(norm - 1.0) <= kHeadLockQuatTolerance;
	}

	const uint32_t BuildIdMagic = 0x44494253;

	struct Protocol
	{
		uint32_t version = Version;
		uint32_t buildMagic = 0;
		char buildId[24] = {};
	};

	struct AlignmentSpeedParams
	{
		/**
		 * The threshold at which we adjust the alignment speed based on the position offset
		 * between current and target calibrations. Generally, we increase the speed if we go
		 * above small/large, and decrease it only once it's under tiny.
		 *
		 * These values are expressed as distance squared
		 */
		double thr_trans_tiny, thr_trans_small, thr_trans_large;

		/**
		 * Similar thresholds for rotation offsets, in radians
		 */
		double thr_rot_tiny, thr_rot_small, thr_rot_large;

		/**
		 * The speed of alignment, expressed as a lerp/slerp factor. 1 will blend most of the way in <1 second.
		 * (We actually do a lerp(s * delta_t) where s is the speed factor here)
		 */
		double align_speed_tiny, align_speed_small, align_speed_large;
	};

	struct SetDeviceTransform
	{
		uint32_t openVRID;
		bool enabled;
		bool updateTranslation;
		bool updateRotation;
		bool updateScale;
		vr::HmdVector3d_t translation;
		vr::HmdQuaternion_t rotation;
		double scale;
		bool lerp;
		bool quash;
		bool smooth;

		SetDeviceTransform(uint32_t id, bool enabled)
		    : openVRID(id), enabled(enabled), updateTranslation(false), updateRotation(false), updateScale(false), translation({}),
		      rotation({1, 0, 0, 0}), scale(1), lerp(false), quash(false), smooth(false)
		{
		}

		SetDeviceTransform(uint32_t id, bool enabled, vr::HmdVector3d_t translation)
		    : openVRID(id), enabled(enabled), updateTranslation(true), updateRotation(false), updateScale(false), translation(translation),
		      rotation({1, 0, 0, 0}), scale(1), lerp(false), quash(false), smooth(false)
		{
		}

		SetDeviceTransform(uint32_t id, bool enabled, vr::HmdQuaternion_t rotation)
		    : openVRID(id), enabled(enabled), updateTranslation(false), updateRotation(true), updateScale(false), translation({}),
		      rotation(rotation), scale(1), lerp(false), quash(false), smooth(false)
		{
		}

		SetDeviceTransform(uint32_t id, bool enabled, double scale)
		    : openVRID(id), enabled(enabled), updateTranslation(false), updateRotation(false), updateScale(true), translation({}),
		      rotation({1, 0, 0, 0}), scale(scale), lerp(false), quash(false), smooth(false)
		{
		}

		SetDeviceTransform(uint32_t id, bool enabled, vr::HmdVector3d_t translation, vr::HmdQuaternion_t rotation)
		    : openVRID(id), enabled(enabled), updateTranslation(true), updateRotation(true), updateScale(false), translation(translation),
		      rotation(rotation), scale(1), lerp(false), quash(false), smooth(false)
		{
		}

		SetDeviceTransform(uint32_t id, bool enabled, vr::HmdVector3d_t translation, vr::HmdQuaternion_t rotation, double scale)
		    : openVRID(id), enabled(enabled), updateTranslation(true), updateRotation(true), updateScale(true), translation(translation),
		      rotation(rotation), scale(scale), lerp(false), quash(false), smooth(false)
		{
		}
	};

	struct Request
	{
		RequestType type;

		union
		{
			SetDeviceTransform setDeviceTransform;
			AlignmentSpeedParams setAlignmentSpeedParams;
			SmoothingParams setSmoothingParams;
			SmoothingStatsRequest getSmoothingStats;
			FingerSmoothingConfig setFingerSmoothing;
			StickSmoothingConfig setStickSmoothing;
			HeadLockConfig setHeadLock;
		};

		Request() : type(RequestInvalid), setAlignmentSpeedParams({}) {}
		Request(RequestType type) : type(type), setAlignmentSpeedParams({}) {}
		Request(AlignmentSpeedParams params) : type(RequestType::RequestSetAlignmentSpeedParams), setAlignmentSpeedParams(params) {}
	};

	struct Response
	{
		ResponseType type;

		union
		{
			Protocol protocol;
			SmoothingStats smoothingStats;
			HeadLockStatus headLockStatus;
		};

		Response() : type(ResponseInvalid), protocol({}) {}
		Response(ResponseType type) : type(type), protocol({}) {}
	};

	static_assert(sizeof(Response) == 40, "wire size of Response");
	static_assert(offsetof(Response, protocol.version) == 8, "wire offset of protocol version");
	static_assert(sizeof(Protocol) <= sizeof(SmoothingStats), "build id must fit the existing Response payload");
	static_assert(sizeof(HeadLockStatus) <= sizeof(SmoothingStats), "head-lock status must fit the existing Response payload");
	static_assert(sizeof(HeadLockConfig) <= sizeof(SetDeviceTransform), "head-lock config must fit the existing Request payload");

	class DriverPoseShmem
	{
	public:
		struct AugmentedPose
		{
			LARGE_INTEGER sample_time;
			int deviceId;
			vr::DriverPose_t pose;
		};

	private:
		static const uint32_t SYNC_ACTIVE_POSE_B = 0x80000000;
		static const uint32_t BUFFERED_SAMPLES = 64 * 1024;

		struct ShmemData
		{
			std::atomic<uint64_t> index;
			AugmentedPose poses[BUFFERED_SAMPLES];
		};

	private:
		HANDLE hMapFile;
		ShmemData* pData;
		uint64_t cursor;
		SRWLOCK writeLock = SRWLOCK_INIT;

		AugmentedPose lastPose[vr::k_unMaxTrackedDeviceCount] = {0};

		std::string LastErrorString(DWORD lastError)
		{
			LPSTR buffer = nullptr;
			size_t size = FormatMessageA(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, NULL,
			                             lastError, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT), (LPSTR)&buffer, 0, NULL);

			std::string message(buffer, size);
			LocalFree(buffer);
			return message;
		}

	public:
		operator bool() const { return pData != nullptr; }

		bool operator!() const { return pData == nullptr; }

		DriverPoseShmem()
		{
			hMapFile = INVALID_HANDLE_VALUE;
			pData = nullptr;
			cursor = 0;
		}

		~DriverPoseShmem() { Close(); }

		void Close()
		{
			if (pData) UnmapViewOfFile(pData);
			if (hMapFile && hMapFile != INVALID_HANDLE_VALUE) CloseHandle(hMapFile);
			pData = nullptr;
			hMapFile = INVALID_HANDLE_VALUE;
		}

		bool Create(LPCSTR segment_name)
		{
			Close();

			hMapFile = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, sizeof(ShmemData), segment_name);

			if (!hMapFile) return false;

			pData = reinterpret_cast<ShmemData*>(MapViewOfFile(hMapFile, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ShmemData)));

			return !!pData;
		}


		void Open(LPCSTR segment_name)
		{
			Close();

			hMapFile = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, segment_name);

			if (!hMapFile) {
				throw std::runtime_error("Failed to open pose data shared memory segment: " + LastErrorString(GetLastError()));
			}

			pData = reinterpret_cast<ShmemData*>(MapViewOfFile(hMapFile, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ShmemData)));

			if (!pData) {
				throw std::runtime_error("Failed to map pose data shared memory segment: " + LastErrorString(GetLastError()));
			}

			char tmp[256];
			snprintf(tmp, sizeof tmp, "Opened shmem segment: %p\n", pData);
			OutputDebugStringA(tmp);
		}

		void ReadNewPoses(std::function<void(AugmentedPose const&)> cb)
		{
			if (!pData) throw std::runtime_error("Not open");

			uint64_t cur_index = pData->index.load(std::memory_order_acquire);
			if (cur_index < cursor || cur_index - cursor > BUFFERED_SAMPLES / 2) {
				if (cur_index < BUFFERED_SAMPLES / 2)
					cursor = cur_index;
				else
					cursor = cur_index - BUFFERED_SAMPLES / 2;
			}

			while (cursor < cur_index) {
				cb(pData->poses[cursor % BUFFERED_SAMPLES]);
				cursor++;
			}

			std::atomic_thread_fence(std::memory_order_release);
		}

		bool GetPose(int index, vr::DriverPose_t& pose, LARGE_INTEGER* pSampleTime = NULL)
		{
			ReadNewPoses([this](AugmentedPose const& pose) {
				if (pose.deviceId >= 0 && pose.deviceId < (int)vr::k_unMaxTrackedDeviceCount && pose.pose.poseIsValid &&
				    pose.pose.result == vr::ETrackingResult::TrackingResult_Running_OK) {
					this->lastPose[pose.deviceId] = pose;
				}
			});

			if (index < 0 || index >= (int)vr::k_unMaxTrackedDeviceCount) return false;
			pose = lastPose[index].pose;
			if (pSampleTime) *pSampleTime = lastPose[index].sample_time;
			return true;
		}

		void SetPose(int index, const vr::DriverPose_t& pose)
		{
			if (index < 0 || index >= (int)vr::k_unMaxTrackedDeviceCount) return;
			if (pData == nullptr) return;

			AugmentedPose augPose = {0};
			augPose.deviceId = index;
			augPose.pose = pose;
			QueryPerformanceCounter(&augPose.sample_time);

			AcquireSRWLockExclusive(&writeLock);
			const uint64_t slot = pData->index.load(std::memory_order_relaxed);
			pData->poses[slot % BUFFERED_SAMPLES] = augPose;
			pData->index.store(slot + 1, std::memory_order_release);
			ReleaseSRWLockExclusive(&writeLock);
		}
	};
}