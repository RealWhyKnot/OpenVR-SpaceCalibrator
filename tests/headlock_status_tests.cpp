#include "HeadLockStatus.h"

#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	using spacecal::CalibrationMode;
	using spacecal::HeadLockReport;
	using spacecal::HeadLockStage;
	using spacecal::HeadLockStatusFor;
	using spacecal::HeadLockStatusTone;

	const char* kLearning = "Learning how the tracker sits on your headset. Look around.";
	const char* kLearningSlow = "Still learning. Check the tracker is tight and a base station can see it.";
	const char* kLocking = "Locking...";
	const char* kLocked = "Locked";
	const char* kHolding = "Holding. The head tracker isn't visible.";
	const char* kSoon = "The mount moved. Using Continuous, locking again soon.";
	const char* kHandback = "Switching back to Continuous.";
	const char* kDriver = "Waiting for the driver.";

	HeadLockReport Report(HeadLockStage stage)
	{
		HeadLockReport r;
		r.mode = CalibrationMode::HeadLock;
		r.stage = stage;
		r.driverStatusValid = true;
		r.driverState = protocol::HeadLockLocked;
		return r;
	}

	std::string Text(const HeadLockReport& r)
	{
		return HeadLockStatusFor(r, true).text;
	}

	std::string Countdown(int seconds)
	{
		return "The mount moved. Using Continuous, locking again in " + std::to_string(seconds) + " s.";
	}

	std::string RelockText(double wait)
	{
		HeadLockReport r = Report(HeadLockStage::RelockHold);
		r.relockWaitSeconds = wait;
		return Text(r);
	}

	void HiddenUnlessRunningAndActive()
	{
		const HeadLockReport locked = Report(HeadLockStage::Locked);
		CHECK(HeadLockStatusFor(locked, false).text.empty());
		CHECK(HeadLockStatusFor(locked, true).text == kLocked);
		CHECK(Text(Report(HeadLockStage::Off)).empty());
		HeadLockReport off = Report(HeadLockStage::Off);
		off.mode = CalibrationMode::Continuous;
		off.relockWaitSeconds = 30.0;
		CHECK(Text(off).empty());
		for (HeadLockStage stage : {HeadLockStage::LearningMount, HeadLockStage::Settling, HeadLockStage::RelockHold, HeadLockStage::Locked,
		                            HeadLockStage::Handback}) {
			CHECK(HeadLockStatusFor(Report(stage), false).text.empty());
		}
	}

	void HandbackStaysVisibleAfterSwitchingToContinuous()
	{
		HeadLockReport r = Report(HeadLockStage::Handback);
		r.mode = CalibrationMode::Continuous;
		r.phase = spacecal::HeadLockPhase::Handback;
		CHECK(Text(r) == kHandback);
		CHECK(HeadLockStatusFor(r, true).tone == HeadLockStatusTone::Pending);
		CHECK(HeadLockStatusFor(r, false).text.empty());
		r.stage = HeadLockStage::Off;
		r.phase = spacecal::HeadLockPhase::Off;
		CHECK(Text(r).empty());
	}

	void SettlingDuringRelockWaitKeepsTheCountdown()
	{
		HeadLockReport r = Report(HeadLockStage::Settling);
		r.relockWaitSeconds = 41.5;
		CHECK(Text(r) == Countdown(42));
		r.stage = HeadLockStage::RelockHold;
		CHECK(Text(r) == Countdown(42));
		r.stage = HeadLockStage::Settling;
		r.relockWaitSeconds = 0.0;
		CHECK(Text(r) == kLocking);
		r.relockWaitSeconds = std::numeric_limits<double>::quiet_NaN();
		CHECK(Text(r) == kLocking);
		r.relockWaitSeconds = -10.0;
		CHECK(Text(r) == kLocking);
		r.relockWaitSeconds = 1.0e9;
		CHECK(Text(r) == Countdown(240));
		for (HeadLockStage stage : {HeadLockStage::LearningMount, HeadLockStage::Locked, HeadLockStage::Handback}) {
			HeadLockReport other = Report(stage);
			other.relockWaitSeconds = 41.5;
			CHECK(Text(other) == Text(Report(stage)));
		}
	}

	void EveryStageHasItsLine()
	{
		CHECK(Text(Report(HeadLockStage::LearningMount)) == kLearning);
		CHECK(Text(Report(HeadLockStage::Settling)) == kLocking);
		CHECK(Text(Report(HeadLockStage::Locked)) == kLocked);
		CHECK(Text(Report(HeadLockStage::Handback)) == kHandback);
		CHECK(RelockText(29.0) == Countdown(29));
	}

	void OnlyLockedIsOkTone()
	{
		CHECK(HeadLockStatusFor(Report(HeadLockStage::Locked), true).tone == HeadLockStatusTone::Ok);
		for (HeadLockStage stage :
		     {HeadLockStage::LearningMount, HeadLockStage::Settling, HeadLockStage::RelockHold, HeadLockStage::Handback}) {
			CHECK(HeadLockStatusFor(Report(stage), true).tone == HeadLockStatusTone::Pending);
		}
		HeadLockReport holding = Report(HeadLockStage::Locked);
		holding.driverState = protocol::HeadLockHolding;
		holding.holdReason = protocol::HeadLockReasonTrackerLost;
		CHECK(HeadLockStatusFor(holding, true).tone == HeadLockStatusTone::Pending);
		HeadLockReport waiting = Report(HeadLockStage::Locked);
		waiting.driverStatusValid = false;
		CHECK(HeadLockStatusFor(waiting, true).tone == HeadLockStatusTone::Pending);
	}

	void SlowLearningSwitchesAfterSixtySeconds()
	{
		HeadLockReport r = Report(HeadLockStage::LearningMount);
		r.stageSeconds = 0.0;
		CHECK(Text(r) == kLearning);
		r.stageSeconds = 59.9;
		CHECK(Text(r) == kLearning);
		r.stageSeconds = 60.0;
		CHECK(Text(r) == kLearning);
		r.stageSeconds = 60.001;
		CHECK(Text(r) == kLearningSlow);
		r.stageSeconds = 1.0e9;
		CHECK(Text(r) == kLearningSlow);
		r.stageSeconds = std::numeric_limits<double>::infinity();
		CHECK(Text(r) == kLearningSlow);
		r.stageSeconds = std::numeric_limits<double>::quiet_NaN();
		CHECK(Text(r) == kLearning);
		r.stageSeconds = -5.0;
		CHECK(Text(r) == kLearning);
	}

	void LockedFollowsTheDriver()
	{
		HeadLockReport r = Report(HeadLockStage::Locked);
		r.driverStatusValid = false;
		r.driverState = protocol::HeadLockHolding;
		r.holdReason = protocol::HeadLockReasonTrackerLost;
		CHECK(Text(r) == kDriver);

		r.driverStatusValid = true;
		CHECK(Text(r) == kHolding);
		r.holdReason = protocol::HeadLockReasonTrackerStale;
		CHECK(Text(r) == kHolding);
		r.holdReason = protocol::HeadLockReasonHmdInvalid;
		CHECK(Text(r) == "Waiting for headset tracking.");
		r.holdReason = protocol::HeadLockReasonOriginPending;
		CHECK(Text(r) == "Checking the headset origin.");
		r.holdReason = protocol::HeadLockReasonOriginRecovery;
		CHECK(Text(r) == "Returning to headset tracking.");
		CHECK(HeadLockStatusFor(r, true).tone == HeadLockStatusTone::Pending);
		r.holdReason = protocol::HeadLockReasonTrackerQuarantine;
		CHECK(Text(r) == "Waiting for the head tracker to settle.");
		r.holdReason = protocol::HeadLockReasonSettling;
		CHECK(Text(r) == kLocking);
		r.holdReason = protocol::HeadLockReasonNone;
		CHECK(Text(r) == "Holding.");

		r.holdReason = protocol::HeadLockReasonTrackerLost;
		r.driverState = protocol::HeadLockOff;
		CHECK(Text(r) == "Head-Lock is off.");
		r.driverState = protocol::HeadLockLocking;
		CHECK(Text(r) == kLocking);
		r.driverState = protocol::HeadLockLocked;
		CHECK(Text(r) == kLocked);
		r.driverState = protocol::HeadLockExiting;
		CHECK(Text(r) == kHandback);
		r.driverState = 200;
		r.holdReason = 200;
		CHECK(Text(r) == kLocking);
	}

	void DriverWaitOnlyAppliesWhileLocked()
	{
		for (HeadLockStage stage : {HeadLockStage::LearningMount, HeadLockStage::Settling, HeadLockStage::Handback}) {
			HeadLockReport r = Report(stage);
			r.driverStatusValid = false;
			CHECK(Text(r) != kDriver);
			CHECK(Text(r) == Text(Report(stage)));
		}
		HeadLockReport relock = Report(HeadLockStage::RelockHold);
		relock.driverStatusValid = false;
		relock.relockWaitSeconds = 12.0;
		CHECK(Text(relock) == Countdown(12));
	}

	void CountdownRoundsUp()
	{
		CHECK(RelockText(30.0) == Countdown(30));
		CHECK(RelockText(29.001) == Countdown(30));
		CHECK(RelockText(29.999) == Countdown(30));
		CHECK(RelockText(1.0) == Countdown(1));
		CHECK(RelockText(0.4) == Countdown(1));
		CHECK(RelockText(1.0e-9) == Countdown(1));
		CHECK(RelockText(239.2) == Countdown(240));
		CHECK(RelockText(240.0) == Countdown(240));
	}

	void CountdownZeroSaysSoon()
	{
		CHECK(RelockText(0.0) == kSoon);
		CHECK(RelockText(-0.0) == kSoon);
		CHECK(RelockText(-3.0) == kSoon);
		CHECK(RelockText(-1.0e300) == kSoon);
		CHECK(RelockText(std::numeric_limits<double>::quiet_NaN()) == kSoon);
		CHECK(RelockText(-std::numeric_limits<double>::infinity()) == kSoon);
	}

	void HugeWaitsStayBounded()
	{
		CHECK(RelockText(240.5) == Countdown(240));
		CHECK(RelockText(1.0e9) == Countdown(240));
		CHECK(RelockText(1.0e300) == Countdown(240));
		CHECK(RelockText(std::numeric_limits<double>::max()) == Countdown(240));
		CHECK(RelockText(std::numeric_limits<double>::infinity()) == Countdown(240));
		CHECK(spacecal::HeadLockRelockCountdown(1.0e9) == 240);
		CHECK(spacecal::HeadLockRelockCountdown(std::numeric_limits<double>::quiet_NaN()) == 0);
		CHECK(spacecal::HeadLockRelockCountdown(-1.0) == 0);
		CHECK(RelockText(1.0e9) == "The mount moved. Using Continuous, locking again in 240 s.");
	}

	void UnknownStageIsHidden()
	{
		CHECK(Text(Report(static_cast<HeadLockStage>(99))).empty());
	}

}

int main()
{
	HiddenUnlessRunningAndActive();
	HandbackStaysVisibleAfterSwitchingToContinuous();
	SettlingDuringRelockWaitKeepsTheCountdown();
	EveryStageHasItsLine();
	OnlyLockedIsOkTone();
	SlowLearningSwitchesAfterSixtySeconds();
	LockedFollowsTheDriver();
	DriverWaitOnlyAppliesWhileLocked();
	CountdownRoundsUp();
	CountdownZeroSaysSoon();
	HugeWaitsStayBounded();
	UnknownStageIsHidden();
	if (failures != 0) {
		std::printf("%d failure(s)\n", failures);
		return EXIT_FAILURE;
	}
	std::printf("headlock status tests passed\n");
	return EXIT_SUCCESS;
}
