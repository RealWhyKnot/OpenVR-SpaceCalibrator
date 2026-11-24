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

	inline bool HeadLockTrackerUnusable(const HeadLockReport& report)
	{
		return report.driverState == protocol::HeadLockHolding &&
		       (report.holdReason == protocol::HeadLockReasonTrackerLost || report.holdReason == protocol::HeadLockReasonTrackerStale);
	}

	inline HeadLockStatusLine HeadLockStatusFor(const HeadLockReport& report, bool running)
	{
		HeadLockStatusLine line;
		if (!running) return line;
		const bool relockPending = report.stage == HeadLockStage::Settling && HeadLockRelockCountdown(report.relockWaitSeconds) > 0;
		switch (relockPending ? HeadLockStage::RelockHold : report.stage) {
			case HeadLockStage::LearningMount:
				line.text = report.stageSeconds > kHeadLockSlowLearnSeconds
				                ? "Still learning. Check the tracker is tight and a base station can see it."
				                : "Learning how the tracker sits on your headset. Look around.";
				break;
			case HeadLockStage::Settling: line.text = "Locking..."; break;
			case HeadLockStage::Locked:
				if (!report.driverStatusValid) {
					line.text = "Waiting for the driver.";
				}
				else if (HeadLockTrackerUnusable(report)) {
					line.text = "Holding. The head tracker isn't visible.";
				}
				else {
					line.text = "Locked";
					line.tone = HeadLockStatusTone::Ok;
				}
				break;
			case HeadLockStage::RelockHold: {
				const int seconds = HeadLockRelockCountdown(report.relockWaitSeconds);
				line.text = seconds > 0 ? "The mount moved. Using Continuous, locking again in " + std::to_string(seconds) + " s."
				                        : "The mount moved. Using Continuous, locking again soon.";
				break;
			}
			case HeadLockStage::Handback: line.text = "Switching back to Continuous."; break;
			default: break;
		}
		return line;
	}

}
