#pragma once

#include "HeadLockController.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace spacecal {

	enum class HeadLockStatusTone
	{
		Ok,
		Pending
	};

	struct HeadLockStatusLine
	{
		std::string text;
		HeadLockStatusTone tone = HeadLockStatusTone::Pending;
	};

	inline constexpr double kHeadLockSlowLearnSeconds = 60.0;

	inline int HeadLockRelockCountdown(double seconds)
	{
		if (!(seconds > 0.0)) return 0;
		return static_cast<int>(std::ceil(std::min(seconds, HeadLockController::kRelockMaxSeconds)));
	}

	inline const char* HeadLockHoldText(uint8_t reason)
	{
		switch (reason) {
			case protocol::HeadLockReasonTrackerLost:
			case protocol::HeadLockReasonTrackerStale: return "Coasting on headset tracking.";
			case protocol::HeadLockReasonHmdInvalid: return "Waiting for headset tracking.";
			case protocol::HeadLockReasonOriginPending:
			case protocol::HeadLockReasonOriginRecovery: return "Checking the headset origin.";
			case protocol::HeadLockReasonTrackerQuarantine:
			case protocol::HeadLockReasonVerifyingReturn: return "Checking the tracker mount.";
			case protocol::HeadLockReasonPairSkew: return "Waiting for matching poses.";
			case protocol::HeadLockReasonOutputLimit: return "Safety limit reached. Returning to headset tracking.";
			case protocol::HeadLockReasonMountUnverified: return "Mount could not be verified.";
			case protocol::HeadLockReasonOriginUnverified: return "Headset origin could not be verified.";
			default: return "Locking...";
		}
	}

	inline HeadLockStatusLine HeadLockStatusFor(const HeadLockReport& report, bool running)
	{
		if (!running) return {};
		const int wait = HeadLockRelockCountdown(report.relockWaitSeconds);
		if (wait > 0 && (report.stage == HeadLockStage::Settling || report.stage == HeadLockStage::RelockHold))
			return {"Using headset tracking. Re-lock in " + std::to_string(wait) + " s."};
		switch (report.stage) {
			case HeadLockStage::LearningMount:
				return {report.stageSeconds > kHeadLockSlowLearnSeconds ? "Check the mount and tracker visibility."
				                                                        : "Learning mount. Turn and tilt."};
			case HeadLockStage::Settling: return {"Checking alignment."};
			case HeadLockStage::Locked:
				if (!report.driverStatusValid) return {"Waiting for the driver."};
				if (report.driverState == protocol::HeadLockLocked) return {"Head-Lock active.", HeadLockStatusTone::Ok};
				if (report.driverState == protocol::HeadLockHolding) return {HeadLockHoldText(report.holdReason)};
				return {report.driverState == protocol::HeadLockLocking ? "Locking..." : "Using headset tracking."};
			case HeadLockStage::RelockHold: return {"Using headset tracking."};
			case HeadLockStage::Handback:
				return {report.lastFallback == HeadLockFallback::MountSlipped || report.lastFallback == HeadLockFallback::MountReplaced
				            ? "Mount shifted. Returning to headset tracking."
							: "Returning to headset tracking."};
			default: return {};
		}
	}

}
