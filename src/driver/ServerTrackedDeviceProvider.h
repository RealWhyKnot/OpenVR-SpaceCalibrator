#pragma once

#define EIGEN_MPL2_ONLY

#include "IPCServer.h"
#include "Protocol.h"
#include "PoseFilter.h"
#include "FingerConfigPacking.h"
#include "IsometryTransform.h"
#include "Seqlock.h"
#include "HeadLockFilter.h"
#include "HeadLockRecorder.h"

#include <Eigen/Dense>

#include <openvr_driver.h>

#include <atomic>
#include <cstdint>
#include <mutex>

namespace spacecal {

	template <class T> bool ReadSeqlockConsistent(const Seqlock<T>& lock, T& out)
	{
		uint32_t seen = UINT32_MAX;
		for (int attempt = 0; attempt < 1024; ++attempt) {
			if (lock.ReadIfChanged(out, seen)) return true;
			YieldProcessor();
		}
		return false;
	}

}


class ServerTrackedDeviceProvider : public vr::IServerTrackedDeviceProvider
{
public:
	using Clock = double (*)();

	virtual vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override;

	virtual void Cleanup() override;

	virtual const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }

	virtual void RunFrame() override;

	virtual bool ShouldBlockStandbyMode() override { return false; }

	virtual void EnterStandby() override {}

	virtual void LeaveStandby() override {}


	ServerTrackedDeviceProvider() : server(this) {}
	explicit ServerTrackedDeviceProvider(Clock clock) : blendClock(clock), server(this) {}
	bool SetDeviceTransform(const protocol::SetDeviceTransform& newTransform);
	bool HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t& pose);
	void HandleApplyRandomOffset();
	void HandleSetAlignmentSpeedParams(const protocol::AlignmentSpeedParams params);
	void HandleSetSmoothingParams(const protocol::SmoothingParams& params);
	void HandleGetSmoothingStats(const protocol::SmoothingStatsRequest& request, protocol::SmoothingStats& stats);
	void SetFingerSmoothingConfig(const protocol::FingerSmoothingConfig& config);
	bool HandleSetHeadLock(const protocol::HeadLockConfig& config);
	void SetHeadLockTraceFolder(const std::wstring& folder) { headLockTrace.Configure(folder); }
	std::vector<spacecal::headlock::TraceEvent> HeadLockTraceSnapshot() const { return headLockTrace.Snapshot(); }
	bool HandleGetHeadLockStatus(protocol::HeadLockStatus& status);

	struct TrackerSnapshot
	{
		double pos[3] = {0.0, 0.0, 0.0};
		double rot[4] = {1.0, 0.0, 0.0, 0.0};
		int64_t qpc = 0;
		double poseSeconds = 0.0;
		uint8_t healthy = 0;
		uint8_t calibrated = 0;
		uint8_t _pad[6] = {};
	};

	static constexpr size_t kTrackerSnapshotRingSize = 32;

	struct TrackerSnapshotRing
	{
		std::atomic<uint32_t> writeIndex{0};
		spacecal::Seqlock<TrackerSnapshot> slots[kTrackerSnapshotRingSize];

		void Write(const TrackerSnapshot& snap)
		{
			const uint32_t next = writeIndex.load(std::memory_order_relaxed);
			slots[next % kTrackerSnapshotRingSize].Write(snap);
			writeIndex.store(next + 1, std::memory_order_release);
		}

		template <typename Fn> void Drain(uint32_t& seen, Fn&& onSample) const
		{
			const uint32_t writeCount = writeIndex.load(std::memory_order_acquire);
			constexpr uint32_t kRingSize = static_cast<uint32_t>(kTrackerSnapshotRingSize);
			if (writeCount == 0 || writeCount == seen) return;
			uint32_t start = seen;
			if (start == UINT32_MAX || writeCount - start >= kRingSize) {
				start = writeCount >= kRingSize ? writeCount - (kRingSize - 1) : 0;
			}
			uint32_t lastRead = seen;
			for (uint32_t idx = start; idx < writeCount; ++idx) {
				TrackerSnapshot sample;
				uint32_t slotSeen = UINT32_MAX;
				if (!slots[idx % kRingSize].ReadIfChanged(sample, slotSeen)) continue;
				const uint32_t currentWrite = writeIndex.load(std::memory_order_acquire);
				if (currentWrite - idx >= kRingSize) continue;
				lastRead = idx + 1;
				onSample(sample);
			}
			if (lastRead != UINT32_MAX) seen = lastRead;
		}
	};

	bool IsFingerSmoothingEnabled() const { return fingerSmoothingEnabled_.load(std::memory_order_acquire); }

	protocol::FingerSmoothingConfig GetFingerSmoothingConfig() const
	{
		struct Cache
		{
			uint64_t ownerId = 0;
			uint32_t seen = UINT32_MAX;
			protocol::FingerSmoothingConfig config{};
		};
		thread_local Cache cache;
		if (cache.ownerId != instanceId_) {
			cache.ownerId = instanceId_;
			cache.seen = UINT32_MAX;
			cache.config = {};
		}
		if (fingerCfgLock.ReadIfChanged(cache.config, cache.seen)) {
			return cache.config;
		}
		if (cache.seen == UINT32_MAX) {
			for (int attempt = 0; attempt < 1024; ++attempt) {
				if (fingerCfgLock.ReadIfChanged(cache.config, cache.seen)) break;
				YieldProcessor();
			}
		}
		return cache.config;
	}

private:
	static uint64_t NextInstanceId()
	{
		static std::atomic<uint64_t> next{1};
		return next.fetch_add(1, std::memory_order_relaxed);
	}

	const uint64_t instanceId_ = NextInstanceId();
	Clock blendClock = nullptr;

	vr::EVRInitError InitSession(vr::IVRDriverContext* context);
	void CleanupSession();

	std::mutex lifecycleMutex;
	IPCServer server;
	protocol::DriverPoseShmem shmem;
	bool sessionActive = false;
	bool retainedHookState = false;

	enum DeltaSize
	{
		TINY,
		SMALL,
		LARGE
	};

	struct DesiredTransform
	{
		bool enabled = false;
		bool quash = false;
		bool smooth = false;
		double translation[3] = {0.0, 0.0, 0.0};
		double rotation[4] = {1.0, 0.0, 0.0, 0.0};
		double scale = 1.0;
		uint32_t snapTranslationGen = 0;
		uint32_t snapRotationGen = 0;
	};

	struct SmoothingStatsSnapshot
	{
		bool filterInitialized = false;
		uint8_t lastResult = 0;
		uint32_t reseeds = 0;
		double rawPosJitter2 = 0.0;
		double smoothPosJitter2 = 0.0;
	};

	struct DriverSettings
	{
		protocol::AlignmentSpeedParams alignment{};
		uint8_t smoothingStrength = 0;
		spacecal::OneEuroParams filter;
		double predictionScale = 1.0;
		double debugTranslation[3] = {0.0, 0.0, 0.0};
		double debugRotation[4] = {1.0, 0.0, 0.0, 0.0};
		uint32_t filterResetGen = 0;
	};

	struct DeviceTransform
	{
		bool enabled = false;
		bool quash = false;
		IsoTransform transform, targetTransform;
		double scale = 1.0;
		double lastPoll = 0.0;
		bool hasLastPoll = false;
		DeltaSize currentRate = DeltaSize::TINY;
		bool smooth = false;
		spacecal::PoseFilter filter;
		spacecal::RotationFilter rotationFilter;
		int64_t lastPoseQpc = 0;
		uint32_t reseeds = 0;
		uint8_t lastResult = 0;
		double rawPosJitter2 = 0.0;
		double smoothPosJitter2 = 0.0;
		uint32_t desiredSeen = 0;
		uint32_t settingsSeen = 0;
		uint32_t snapTranslationGen = 0;
		uint32_t snapRotationGen = 0;
		int64_t lastReady = 0;
		int64_t lastContinuityLog = 0;
		double readyInterval = 0.0;
		uint32_t continuityEpoch = 0;
		bool continuityInterrupted = false;
		spacecal::headlock::Pose lastOrigin, lastRaw;
		SmoothingStatsSnapshot publishedStats;
		DesiredTransform desired;
		DriverSettings settings;
	};

	DeviceTransform transforms[vr::k_unMaxTrackedDeviceCount];
	std::mutex poseMutexes[vr::k_unMaxTrackedDeviceCount];

	DesiredTransform ipcDesired[vr::k_unMaxTrackedDeviceCount];
	bool ipcRejectLogged[vr::k_unMaxTrackedDeviceCount] = {};
	spacecal::Seqlock<DesiredTransform> desiredLocks[vr::k_unMaxTrackedDeviceCount];
	DriverSettings ipcSettings;
	spacecal::Seqlock<DriverSettings> settingsLock;

	spacecal::Seqlock<SmoothingStatsSnapshot> statsLocks[vr::k_unMaxTrackedDeviceCount];
	SmoothingStatsSnapshot lastStatsSnapshots[vr::k_unMaxTrackedDeviceCount];
	protocol::FingerSmoothingConfig ipcFingerCfg{};
	spacecal::Seqlock<protocol::FingerSmoothingConfig> fingerCfgLock;
	std::atomic<bool> fingerSmoothingEnabled_{false};

	struct HeadLockDesired
	{
		protocol::HeadLockConfig config{};
		uint32_t generation = 0;
		double requestedAt = 0.0;
	};

	enum class HeadLockPhase : uint8_t
	{
		Off,
		On,
		Exiting
	};

	struct HeadLockRuntime
	{
		spacecal::headlock::Filter filter;
		HeadLockPhase phase = HeadLockPhase::Off;
		HeadLockDesired desired;
		uint32_t desiredSeen = 0;
		uint32_t appliedGeneration = 0;
		protocol::HeadLockConfig config{};
		spacecal::headlock::Pose mount;
		spacecal::headlock::Vec3 offset;
		uint32_t trackerId = UINT32_MAX;
		TrackerSnapshot snapshot;
		uint32_t snapshotSeen = UINT32_MAX;
		bool locked = false;
		double lockEvidenceSince = INFINITY;
		uint8_t exitReason = protocol::HeadLockReasonNone;
		int64_t lastHmdCallback = 0;
		spacecal::headlock::Pose safeCorrection;
		bool outputLimited = false;
		spacecal::headlock::Incident incident = spacecal::headlock::Incident::None;
		double carryOutwardPos = 0.0;
		double carryOutwardRot = 0.0;
		int64_t lastStatusQpc = 0;
		protocol::HeadLockStatus published{};
		uint8_t lastState = 0;
		uint8_t lastReason = 0;
	};

	HeadLockRuntime headLock;
	HeadLockDesired ipcHeadLock;
	spacecal::Seqlock<HeadLockDesired> headLockCfgLock;
	spacecal::Seqlock<protocol::HeadLockStatus> headLockStatusLock;
	TrackerSnapshotRing trackerSnapshots[vr::k_unMaxTrackedDeviceCount];
	std::atomic<int64_t> headLockOriginEvent{0};
	std::atomic<uint32_t> headLockTracker{UINT32_MAX};
	int64_t (*headLockClock)() = nullptr;
	spacecal::headlock::FlightRecorder headLockTrace;

	int64_t HeadLockNow() const;
	void ApplyHeadLockConfig(const HeadLockDesired& desired);
	protocol::PoseAdmission StepHeadLock(vr::DriverPose_t& pose, const vr::DriverPose_t& native, int64_t now);
	void PublishHeadLockStatus(const protocol::HeadLockStatus& status, int64_t now, bool force);
	void PublishTrackerSnapshot(const DeviceTransform& device, uint32_t openVRID, const vr::DriverPose_t& pose, int64_t now);

	void NotePoseContinuity(uint32_t openVRID, DeviceTransform& device, const vr::DriverPose_t& pose, bool hmd, int64_t now,
	                        protocol::PoseAdmission admission);
	void SyncDeviceState(uint32_t openVRID, DeviceTransform& device);
	void ApplySmoothing(DeviceTransform& device, vr::DriverPose_t& devicePose, int64_t now);
	void PublishSmoothingStats(uint32_t openVRID, DeviceTransform& device);

	DeltaSize GetTransformDeltaSize(const protocol::AlignmentSpeedParams& params, DeltaSize prior_delta,
	                                const IsoTransform& deviceWorldPose, const IsoTransform& src, const IsoTransform& target) const;

	double GetTransformRate(const protocol::AlignmentSpeedParams& params, DeltaSize delta) const;

	void BlendTransform(DeviceTransform& device, const IsoTransform& deviceWorldPose, int64_t now) const;
	void ApplyTransform(DeviceTransform& device, vr::DriverPose_t& devicePose) const;
};
