#pragma once

#define EIGEN_MPL2_ONLY

#include "IPCServer.h"
#include "Protocol.h"
#include "PoseFilter.h"
#include "FingerConfigPacking.h"
#include "IsometryTransform.h"
#include "Seqlock.h"
#include "HeadLockFilter.h"

#include <Eigen/Dense>

#include <openvr_driver.h>

#include <atomic>
#include <cstdint>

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
	////// Start vr::IServerTrackedDeviceProvider functions

	/** initializes the driver. This will be called before any other methods are called. */
	virtual vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override;

	/** cleans up the driver right before it is unloaded */
	virtual void Cleanup() override;

	/** Returns the version of the ITrackedDeviceServerDriver interface used by this driver */
	virtual const char* const* GetInterfaceVersions() { return vr::k_InterfaceVersions; }

	/** Allows the driver do to some work in the main loop of the server. */
	virtual void RunFrame() override;

	/** Returns true if the driver wants to block Standby mode. */
	virtual bool ShouldBlockStandbyMode() { return false; }

	/** Called when the system is entering Standby mode. The driver should switch itself into whatever sort of low-power
	 * state it has. */
	virtual void EnterStandby() {}

	/** Called when the system is leaving Standby mode. The driver should switch itself back to
	full operation. */
	virtual void LeaveStandby() {}

	////// End vr::IServerTrackedDeviceProvider functions

	ServerTrackedDeviceProvider() : server(this) {}
	void SetDeviceTransform(const protocol::SetDeviceTransform& newTransform);
	bool HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t& pose);
	void HandleApplyRandomOffset();
	void HandleSetAlignmentSpeedParams(const protocol::AlignmentSpeedParams params);
	void HandleSetSmoothingParams(const protocol::SmoothingParams& params);
	void HandleGetSmoothingStats(const protocol::SmoothingStatsRequest& request, protocol::SmoothingStats& stats);
	void SetFingerSmoothingConfig(const protocol::FingerSmoothingConfig& config);
	bool HandleSetHeadLock(const protocol::HeadLockConfig& config);
	void HandleGetHeadLockStatus(protocol::HeadLockStatus& status);

	protocol::FingerSmoothingConfig GetFingerSmoothingConfig() const
	{
		protocol::FingerSmoothingConfig config{};
		spacecal::ReadSeqlockConsistent(fingerCfgLock, config);
		return config;
	}

private:
	IPCServer server;
	protocol::DriverPoseShmem shmem;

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
		LARGE_INTEGER lastPoll;
		DeltaSize currentRate = DeltaSize::TINY;
		bool smooth = false;
		spacecal::PoseFilter filter;
		spacecal::RotationFilter rotationFilter;
		LARGE_INTEGER lastPoseQpc;
		uint32_t reseeds = 0;
		uint8_t lastResult = 0;
		double rawPosJitter2 = 0.0;
		double smoothPosJitter2 = 0.0;
		uint32_t desiredSeen = 0;
		uint32_t settingsSeen = 0;
		uint32_t snapTranslationGen = 0;
		uint32_t snapRotationGen = 0;
		SmoothingStatsSnapshot publishedStats;
		DesiredTransform desired;
		DriverSettings settings;
	};

	DeviceTransform transforms[vr::k_unMaxTrackedDeviceCount];

	DeltaSize currentDeltaSpeed[vr::k_unMaxTrackedDeviceCount];

	DesiredTransform ipcDesired[vr::k_unMaxTrackedDeviceCount];
	bool ipcRejectLogged[vr::k_unMaxTrackedDeviceCount] = {};
	spacecal::Seqlock<DesiredTransform> desiredLocks[vr::k_unMaxTrackedDeviceCount];
	DriverSettings ipcSettings;
	spacecal::Seqlock<DriverSettings> settingsLock;

	spacecal::Seqlock<SmoothingStatsSnapshot> statsLocks[vr::k_unMaxTrackedDeviceCount];
	spacecal::Seqlock<protocol::FingerSmoothingConfig> fingerCfgLock;

	struct TrackerSnapshot
	{
		double pos[3] = {0.0, 0.0, 0.0};
		double rot[4] = {1.0, 0.0, 0.0, 0.0};
		int64_t qpc = 0;
		uint8_t healthy = 0;
		uint8_t calibrated = 0;
		uint8_t _pad[6] = {};
	};

	struct HeadLockDesired
	{
		protocol::HeadLockConfig config{};
		uint32_t generation = 0;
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
		int64_t lastStatusQpc = 0;
		protocol::HeadLockStatus published{};
		uint8_t lastState = 0;
		uint8_t lastReason = 0;
	};

	HeadLockRuntime headLock;
	HeadLockDesired ipcHeadLock;
	spacecal::Seqlock<HeadLockDesired> headLockCfgLock;
	spacecal::Seqlock<protocol::HeadLockStatus> headLockStatusLock;
	spacecal::Seqlock<TrackerSnapshot> trackerSnapshots[vr::k_unMaxTrackedDeviceCount];
	std::atomic<uint32_t> headLockTracker{UINT32_MAX};
	int64_t (*headLockClock)() = nullptr;

	int64_t HeadLockNow() const;
	void ApplyHeadLockConfig(const HeadLockDesired& desired);
	void StepHeadLock(vr::DriverPose_t& pose);
	void PublishHeadLockStatus(const protocol::HeadLockStatus& status, int64_t now, bool force);
	void PublishTrackerSnapshot(const DeviceTransform& device, uint32_t openVRID, const vr::DriverPose_t& pose);

	void SyncDeviceState(uint32_t openVRID, DeviceTransform& device);
	void ApplySmoothing(DeviceTransform& device, vr::DriverPose_t& devicePose);
	void PublishSmoothingStats(uint32_t openVRID, DeviceTransform& device);

	DeltaSize GetTransformDeltaSize(const protocol::AlignmentSpeedParams& params, DeltaSize prior_delta,
	                                const IsoTransform& deviceWorldPose, const IsoTransform& src, const IsoTransform& target) const;

	double GetTransformRate(const protocol::AlignmentSpeedParams& params, DeltaSize delta) const;

	void BlendTransform(DeviceTransform& device, const IsoTransform& deviceWorldPose) const;
	void ApplyTransform(DeviceTransform& device, vr::DriverPose_t& devicePose) const;
};