#include "PoseHealth.h"

#include <cstdio>
#include <limits>

namespace {

	using namespace spacecal;

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	vr::DriverPose_t MakePose(bool valid, bool connected, vr::ETrackingResult result)
	{
		vr::DriverPose_t pose = {};
		pose.poseIsValid = valid;
		pose.deviceIsConnected = connected;
		pose.result = result;
		return pose;
	}

	void TestClassify()
	{
		CHECK(ClassifySamplePose(MakePose(true, true, vr::TrackingResult_Running_OK)) == SampleVerdict::Use);
		CHECK(ClassifySamplePose(MakePose(true, true, vr::TrackingResult_Running_OutOfRange)) == SampleVerdict::Skip);
		CHECK(ClassifySamplePose(MakePose(true, true, vr::TrackingResult_Calibrating_OutOfRange)) == SampleVerdict::Skip);
		CHECK(ClassifySamplePose(MakePose(false, true, vr::TrackingResult_Running_OK)) == SampleVerdict::Skip);
		CHECK(ClassifySamplePose(MakePose(false, false, vr::TrackingResult_Running_OutOfRange)) == SampleVerdict::Lost);
		CHECK(ClassifySamplePose(MakePose(false, true, vr::TrackingResult_Uninitialized)) == SampleVerdict::Lost);
	}

	void TestRuntimeState()
	{
		vr::DriverPose_t healthy = MakePose(true, true, vr::TrackingResult_Running_OK);
		ApplyRuntimePoseState(healthy, true, true, vr::TrackingResult_Running_OK);
		CHECK(ClassifySamplePose(healthy) == SampleVerdict::Use);

		vr::DriverPose_t disconnected = MakePose(true, true, vr::TrackingResult_Running_OK);
		ApplyRuntimePoseState(disconnected, false, false, vr::TrackingResult_Running_OutOfRange);
		CHECK(!disconnected.deviceIsConnected);
		CHECK(ClassifySamplePose(disconnected) == SampleVerdict::Lost);

		vr::DriverPose_t invalidButRunning = MakePose(true, true, vr::TrackingResult_Running_OK);
		ApplyRuntimePoseState(invalidButRunning, true, false, vr::TrackingResult_Running_OK);
		CHECK(ClassifySamplePose(invalidButRunning) == SampleVerdict::Skip);
	}

	void TestStale()
	{
		vr::DriverPose_t fresh = MakePose(true, true, vr::TrackingResult_Running_OK);
		MarkPoseIfStale(fresh, 10.0, 10.0 + kStalePoseSec);
		CHECK(ClassifySamplePose(fresh) == SampleVerdict::Use);

		vr::DriverPose_t frozen = MakePose(true, true, vr::TrackingResult_Running_OK);
		MarkPoseIfStale(frozen, 10.0, 10.0 + kStalePoseSec + 0.05);
		CHECK(!frozen.poseIsValid);
		CHECK(frozen.result == vr::TrackingResult_Running_OutOfRange);
		CHECK(ClassifySamplePose(frozen) == SampleVerdict::Lost);

		vr::DriverPose_t calibrating = MakePose(true, true, vr::TrackingResult_Calibrating_InProgress);
		MarkPoseIfStale(calibrating, 0.0, 5.0);
		CHECK(calibrating.result == vr::TrackingResult_Calibrating_InProgress);
		CHECK(ClassifySamplePose(calibrating) == SampleVerdict::Lost);
	}

	void TestNonFinitePoseIsSkipped()
	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		vr::DriverPose_t healthy = MakePose(true, true, vr::TrackingResult_Running_OK);
		healthy.qRotation = {1, 0, 0, 0};
		healthy.qWorldFromDriverRotation = {1, 0, 0, 0};
		healthy.vecPosition[0] = 1.5;
		healthy.vecWorldFromDriverTranslation[2] = -0.25;
		CHECK(PoseIsFinite(healthy));
		CHECK(ClassifySamplePose(healthy) == SampleVerdict::Use);

		void (*const setters[])(vr::DriverPose_t&, double) = {
		    [](vr::DriverPose_t& p, double v) { p.vecPosition[0] = v; },
		    [](vr::DriverPose_t& p, double v) { p.vecPosition[2] = v; },
		    [](vr::DriverPose_t& p, double v) { p.vecWorldFromDriverTranslation[1] = v; },
		    [](vr::DriverPose_t& p, double v) { p.qRotation.w = v; },
		    [](vr::DriverPose_t& p, double v) { p.qRotation.z = v; },
		    [](vr::DriverPose_t& p, double v) { p.qWorldFromDriverRotation.x = v; },
		    [](vr::DriverPose_t& p, double v) { p.qWorldFromDriverRotation.w = v; },
		};
		for (auto set : setters) {
			for (double bad : {nan, inf, -inf}) {
				vr::DriverPose_t pose = healthy;
				set(pose, bad);
				CHECK(!PoseIsFinite(pose));
				CHECK(ClassifySamplePose(pose) == SampleVerdict::Skip);
			}
		}

		vr::DriverPose_t lost = MakePose(false, false, vr::TrackingResult_Running_OutOfRange);
		lost.vecPosition[1] = nan;
		CHECK(ClassifySamplePose(lost) == SampleVerdict::Lost);

		vr::DriverPose_t outOfRange = MakePose(true, true, vr::TrackingResult_Running_OutOfRange);
		outOfRange.qRotation.x = inf;
		CHECK(ClassifySamplePose(outOfRange) == SampleVerdict::Skip);
	}

	void TestRuntimeOnlyTargetLoss()
	{
		PoseCallbacks reference, target;
		MatchedPoses pair;
		protocol::DriverPoseShmem::AugmentedPose sample{};
		sample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
		reference.Push(1.0, sample);
		target.Push(1.0, sample);
		CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Fresh);
		CHECK(pair.targetEpoch == 0 && pair.targetRuntimeEpoch == 0);

		target.Push(1.01, sample);
		target.NoteRuntimeTracking(false);
		reference.Push(1.01, sample);
		CHECK(reference.Match(target, 1.01, pair) == PairAvailability::Gap);
		target.NoteRuntimeTracking(true);
		CHECK(reference.Match(target, 1.01, pair) == PairAvailability::Gap);
		reference.Push(1.02, sample);
		target.Push(1.02, sample);
		CHECK(reference.Match(target, 1.02, pair) == PairAvailability::Fresh);
		CHECK(pair.targetEpoch == 0 && pair.targetRuntimeEpoch == 1 && pair.targetTime == 1.02);
	}

	void TestRecoveryAdmission()
	{
		PoseCallbacks reference, target;
		MatchedPoses pair;
		protocol::DriverPoseShmem::AugmentedPose sample{};
		sample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
		reference.Push(1.0, sample);
		target.Push(1.0, sample);
		CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Fresh);
		reference.Push(1.02, sample);
		sample.admission = protocol::PoseAdmission::RecoveringOrigin;
		sample.referenceBasisGeneration = 1;
		reference.Push(1.03, sample);
		CHECK(ClassifySamplePose(sample.pose) == SampleVerdict::Use);
		CHECK(reference.RecoveringOrigin());
		sample.admission = protocol::PoseAdmission::Ready;
		sample.referenceBasisGeneration = 0;
		target.Push(1.03, sample);
		CHECK(reference.Match(target, 1.03, pair) == PairAvailability::Gap);
		CHECK(reference.Match(target, 1.04, pair) != PairAvailability::Fresh);

		target.Push(1.06, sample);
		sample.referenceBasisGeneration = 1;
		sample.continuityEpoch = 1;
		reference.Push(1.06, sample);
		CHECK(reference.Match(target, 1.06, pair) == PairAvailability::Gap);
		CHECK(reference.Match(target, 1.07, pair) == PairAvailability::Fresh);
		CHECK(pair.referenceBasisGeneration == 1 && pair.referenceEpoch == 1);
		CHECK(!reference.RecoveringOrigin());
		CHECK(reference.Match(target, 1.08, pair) == PairAvailability::Waiting);

		sample.pose.poseTimeOffset = 60.0;
		reference.Push(1.10, sample);
		CHECK(reference.Match(target, 1.10, pair) == PairAvailability::Gap);
		sample.pose.poseTimeOffset = 0.0;
		reference.Push(1.12, sample);
		target.Push(1.12, sample);
		CHECK(reference.Match(target, 1.12, pair) == PairAvailability::Gap);
		CHECK(reference.Match(target, 1.12, pair) == PairAvailability::Fresh);
		sample.referenceBasisGeneration = 0;
		sample.continuityEpoch = 3;
		target.Push(1.14, sample);
		CHECK(reference.Match(target, 1.14, pair) == PairAvailability::Gap);
		CHECK(reference.Match(target, 1.14, pair) == PairAvailability::Skewed);
		sample.referenceBasisGeneration = sample.continuityEpoch = 1;
		reference.Push(1.14, sample);
		CHECK(reference.Match(target, 1.14, pair) == PairAvailability::Fresh);
		CHECK(pair.referenceEpoch == 1 && pair.targetEpoch == 3);
	}

}

int main()
{
	TestClassify();
	TestRuntimeState();
	TestStale();
	TestNonFinitePoseIsSkipped();
	TestRecoveryAdmission();
	TestRuntimeOnlyTargetLoss();

	if (failures == 0) {
		std::printf("posehealth_tests: all tests passed\n");
		return 0;
	}
	std::printf("posehealth_tests: %d failure(s)\n", failures);
	return 1;
}
