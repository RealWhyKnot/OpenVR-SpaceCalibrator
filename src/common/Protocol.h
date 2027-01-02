#pragma once

#include <windows.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <cmath>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <functional>
#include <type_traits>

#ifndef _OPENVR_API
#include <openvr_driver.h>
#endif

#define OPENVR_SPACECALIBRATOR_PIPE_NAME "\\\\.\\pipe\\OpenVRSpaceCalibratorDriver"
#define OPENVR_SPACECALIBRATOR_SHMEM_NAME "OpenVRSpaceCalibratorPoseMemoryV5"

#ifdef _OPENVR_API

namespace vr {

	struct DriverPose_t
	{
		double poseTimeOffset;

		vr::HmdQuaternion_t qWorldFromDriverRotation;
		double vecWorldFromDriverTranslation[3];

		vr::HmdQuaternion_t qDriverFromHeadRotation;
		double vecDriverFromHeadTranslation[3];

		double vecPosition[3];

		double vecVelocity[3];

		double vecAcceleration[3];

		vr::HmdQuaternion_t qRotation;

		double vecAngularVelocity[3];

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
	const uint32_t Version = 16;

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
		HeadLockReasonHmdInvalid = 4,
		HeadLockReasonOriginPending = 5,
		HeadLockReasonTrackerQuarantine = 6,
		HeadLockReasonOriginRecovery = 7,
		HeadLockReasonPairSkew = 8,
		HeadLockReasonOutputLimit = 9,
		HeadLockReasonVerifyingReturn = 10,
		HeadLockReasonMountUnverified = 11,
		HeadLockReasonOriginUnverified = 12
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
		uint32_t restoreNative;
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
		float innovationMm;
		float innovationDeg;
		float rebaseMm;
		float rebaseDeg;
		uint32_t rebaseGeneration;
		uint32_t exitSample;
		vr::HmdQuaternion_t rebaseRotation;
		vr::HmdVector3d_t rebaseTranslation;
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
		if (c.enable > 1 || c.absorbJumps > 1 || c.restoreNative > 1 || (c.enable && c.restoreNative)) return false;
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
		double thr_trans_tiny, thr_trans_small, thr_trans_large;

		double thr_rot_tiny, thr_rot_small, thr_rot_large;

		double align_speed_tiny, align_speed_small, align_speed_large;
	};

	inline bool AlignmentSpeedParamsValid(const AlignmentSpeedParams& p)
	{
		const double values[9] = {p.thr_trans_tiny, p.thr_trans_small,  p.thr_trans_large,   p.thr_rot_tiny,     p.thr_rot_small,
		                          p.thr_rot_large,  p.align_speed_tiny, p.align_speed_small, p.align_speed_large};
		for (double v : values) {
			if (!std::isfinite(v) || v < 0.0) return false;
		}
		return true;
	}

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

		Request() : type(RequestInvalid), setDeviceTransform(0, false) { std::memset(&setDeviceTransform, 0, sizeof(setDeviceTransform)); }
		Request(RequestType type) : type(type), setDeviceTransform(0, false)
		{
			std::memset(&setDeviceTransform, 0, sizeof(setDeviceTransform));
		}
		Request(AlignmentSpeedParams params) : type(RequestType::RequestSetAlignmentSpeedParams), setDeviceTransform(0, false)
		{
			std::memset(&setDeviceTransform, 0, sizeof(setDeviceTransform));
			setAlignmentSpeedParams = params;
		}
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

		Response() : type(ResponseInvalid), protocol({})
		{
			std::memset(&headLockStatus, 0, sizeof(headLockStatus));
			protocol = Protocol{};
		}
		Response(ResponseType type) : type(type), protocol({})
		{
			std::memset(&headLockStatus, 0, sizeof(headLockStatus));
			protocol = Protocol{};
		}
	};

	static_assert(sizeof(SetDeviceTransform) == sizeof(Request) - offsetof(Request, setDeviceTransform),
	              "Request union zeroing covers all payload bytes");
	static_assert(sizeof(HeadLockStatus) == sizeof(Response) - offsetof(Response, headLockStatus),
	              "Response union zeroing covers all payload bytes");

	static_assert(sizeof(Response) == 120, "wire size of Response");
	static_assert(offsetof(Response, protocol.version) == 8, "wire offset of protocol version");
	static_assert(sizeof(Protocol) <= sizeof(SmoothingStats), "build id must fit the existing Response payload");
	static_assert(sizeof(HeadLockConfig) <= sizeof(SetDeviceTransform), "head-lock config must fit the existing Request payload");

	enum class PoseAdmission : uint32_t
	{
		Ready,
		RecoveringOrigin,
		Unavailable
	};

	class DriverPoseShmem
	{
	public:
		struct AugmentedPose
		{
			LARGE_INTEGER sample_time;
			int deviceId;
			uint32_t referenceBasisGeneration;
			uint32_t continuityEpoch;
			PoseAdmission admission;
			vr::DriverPose_t pose;
		};

	private:
		static const uint32_t BUFFERED_SAMPLES = 64 * 1024;
		using SharedWord = std::atomic_ref<uint64_t>;
		static_assert(SharedWord::is_always_lock_free && SharedWord::required_alignment <= alignof(uint64_t));
		static_assert(std::is_trivially_copyable_v<AugmentedPose> && sizeof(AugmentedPose) % sizeof(uint64_t) == 0);
		using PoseWords = std::array<uint64_t, sizeof(AugmentedPose) / sizeof(uint64_t)>;

		struct PoseSlot
		{
			uint64_t sequence;
			PoseWords words;

			void Publish(uint64_t publishedSequence, const PoseWords& pose)
			{
				SharedWord(sequence).store(0, std::memory_order_relaxed);
				std::atomic_thread_fence(std::memory_order_release);
				for (size_t i = 0; i < words.size(); ++i)
					SharedWord(words[i]).store(pose[i], std::memory_order_relaxed);
				SharedWord(sequence).store(publishedSequence, std::memory_order_release);
			}

			bool Snapshot(uint64_t expectedSequence, AugmentedPose& pose)
			{
				if (SharedWord(sequence).load(std::memory_order_acquire) != expectedSequence) return false;
				PoseWords copy;
				for (size_t i = 0; i < words.size(); ++i)
					copy[i] = SharedWord(words[i]).load(std::memory_order_relaxed);
				std::atomic_thread_fence(std::memory_order_acquire);
				if (SharedWord(sequence).load(std::memory_order_relaxed) != expectedSequence) return false;
				std::memcpy(&pose, copy.data(), sizeof(pose));
				return true;
			}
		};

		struct ShmemData
		{
			uint64_t index;
			uint64_t sessionStart;
			PoseSlot poses[BUFFERED_SAMPLES];
		};
		static_assert(std::is_trivial_v<ShmemData>);

		HANDLE hMapFile;
		HANDLE writerClaim = nullptr;
		ShmemData* pData;
		uint64_t cursor;
		uint64_t lastSessionStart = 0;
		SRWLOCK writeLock = SRWLOCK_INIT;

		AugmentedPose lastPose[vr::k_unMaxTrackedDeviceCount] = {0};

		ShmemData* MapPoses(DWORD access) const
		{
			void* view = MapViewOfFile(hMapFile, access, 0, 0, sizeof(ShmemData));
			return view ? ::new (view) ShmemData : nullptr;
		}

		std::string LastErrorString(DWORD lastError)
		{
			LPSTR buffer = nullptr;
			const DWORD size = FormatMessageA(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
			                                  NULL, lastError, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT), (LPSTR)&buffer, 0, NULL);
			if (size == 0 || !buffer) {
				if (buffer) LocalFree(buffer);
				return {};
			}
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

		DriverPoseShmem(const DriverPoseShmem&) = delete;
		DriverPoseShmem& operator=(const DriverPoseShmem&) = delete;

		void Close()
		{
			if (pData) UnmapViewOfFile(pData);
			if (hMapFile && hMapFile != INVALID_HANDLE_VALUE) CloseHandle(hMapFile);
			if (writerClaim) CloseHandle(writerClaim);
			pData = nullptr;
			hMapFile = INVALID_HANDLE_VALUE;
			writerClaim = nullptr;
			cursor = 0;
			lastSessionStart = 0;
			std::memset(lastPose, 0, sizeof(lastPose));
		}

		bool Create(LPCSTR segment_name)
		{
			Close();

			const std::string writerName = std::string(segment_name) + ".writer";
			writerClaim = CreateFileMappingA(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, 1, writerName.c_str());
			if (!writerClaim) return false;
			if (GetLastError() == ERROR_ALREADY_EXISTS) {
				Close();
				return false;
			}

			hMapFile = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, sizeof(ShmemData), segment_name);
			if (hMapFile) pData = MapPoses(FILE_MAP_WRITE);
			if (!pData) {
				Close();
				return false;
			}

			const uint64_t start = SharedWord(pData->index).load(std::memory_order_acquire);
			SharedWord(pData->sessionStart).store(start, std::memory_order_release);
			return true;
		}


		void Open(LPCSTR segment_name)
		{
			Close();

			hMapFile = OpenFileMappingA(FILE_MAP_READ, FALSE, segment_name);

			if (!hMapFile) {
				throw std::runtime_error("Failed to open pose data shared memory segment: " + LastErrorString(GetLastError()));
			}

			pData = MapPoses(FILE_MAP_READ);

			if (!pData) {
				throw std::runtime_error("Failed to map pose data shared memory segment: " + LastErrorString(GetLastError()));
			}

			char tmp[256];
			snprintf(tmp, sizeof tmp, "Opened shmem segment: %p\n", pData);
			OutputDebugStringA(tmp);
		}

		template <typename Callback> uint64_t ReadNewPoses(Callback&& cb)
		{
			if (!pData) throw std::runtime_error("Not open");

			const uint64_t end = SharedWord(pData->index).load(std::memory_order_acquire);
			const uint64_t start = SharedWord(pData->sessionStart).load(std::memory_order_acquire);
			if (lastSessionStart != start) {
				std::memset(lastPose, 0, sizeof(lastPose));
				lastSessionStart = start;
			}
			if (cursor < start) cursor = start;
			uint64_t missed = 0;
			if (end > cursor && end - cursor > BUFFERED_SAMPLES / 2) {
				missed = end - cursor - BUFFERED_SAMPLES / 2;
				cursor += missed;
			}

			for (; cursor < end; ++cursor) {
				AugmentedPose snapshot;
				if (pData->poses[cursor % BUFFERED_SAMPLES].Snapshot(cursor + 1, snapshot) &&
				    cursor >= SharedWord(pData->sessionStart).load(std::memory_order_acquire)) {
					cb(snapshot);
				}
				else if (cursor >= SharedWord(pData->sessionStart).load(std::memory_order_acquire))
					++missed;
			}
			return missed;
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

		void SetPose(int index, const vr::DriverPose_t& pose, uint32_t referenceBasisGeneration = 0, int64_t callbackTime = 0,
		             PoseAdmission admission = PoseAdmission::Ready, uint32_t continuityEpoch = 0)
		{
			if (index < 0 || index >= (int)vr::k_unMaxTrackedDeviceCount) return;
			if (!writerClaim || !pData) return;

			AugmentedPose augPose = {0};
			augPose.deviceId = index;
			augPose.pose = pose;
			augPose.referenceBasisGeneration = referenceBasisGeneration;
			augPose.admission = admission;
			augPose.continuityEpoch = continuityEpoch;
			augPose.sample_time.QuadPart = callbackTime;
			if (callbackTime == 0) QueryPerformanceCounter(&augPose.sample_time);

			PoseWords words;
			std::memcpy(words.data(), &augPose, sizeof(augPose));
			AcquireSRWLockExclusive(&writeLock);
			const uint64_t slot = SharedWord(pData->index).load(std::memory_order_relaxed);
			pData->poses[slot % BUFFERED_SAMPLES].Publish(slot + 1, words);
			SharedWord(pData->index).store(slot + 1, std::memory_order_release);
			ReleaseSRWLockExclusive(&writeLock);
		}
	};
}
