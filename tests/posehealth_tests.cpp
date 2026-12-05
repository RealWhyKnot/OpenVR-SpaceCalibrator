#include "PairingDiagnostics.h"
#include "PoseHealth.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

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
		pose.qRotation = {1, 0, 0, 0};
		pose.qWorldFromDriverRotation = {1, 0, 0, 0};
		pose.qDriverFromHeadRotation = {1, 0, 0, 0};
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

	void TestZeroQuaternionIsRejected()
	{
		const vr::DriverPose_t healthy = MakePose(true, true, vr::TrackingResult_Running_OK);
		CHECK(PoseIsFinite(healthy));
		CHECK(ClassifySamplePose(healthy) == SampleVerdict::Use);

		void (*const zeroSetters[])(vr::DriverPose_t&, const vr::HmdQuaternion_t&) = {
		    [](vr::DriverPose_t& p, const vr::HmdQuaternion_t& q) { p.qRotation = q; },
		    [](vr::DriverPose_t& p, const vr::HmdQuaternion_t& q) { p.qWorldFromDriverRotation = q; },
		};
		for (auto set : zeroSetters) {
			vr::DriverPose_t zero = healthy;
			set(zero, {0.0, 0.0, 0.0, 0.0});
			CHECK(!PoseIsFinite(zero));
			CHECK(ClassifySamplePose(zero) == SampleVerdict::Skip);

			vr::DriverPose_t tiny = healthy;
			set(tiny, {1e-7, 0.0, 0.0, 0.0});
			CHECK(!PoseIsFinite(tiny));
			CHECK(ClassifySamplePose(tiny) == SampleVerdict::Skip);
		}

		vr::DriverPose_t zeroHead = healthy;
		zeroHead.qDriverFromHeadRotation = {0.0, 0.0, 0.0, 0.0};
		CHECK(PoseIsFinite(zeroHead));
		CHECK(ClassifySamplePose(zeroHead) == SampleVerdict::Use);

		PoseCallbacks reference, target;
		MatchedPoses pair;
		protocol::DriverPoseShmem::AugmentedPose sample{};
		sample.pose = healthy;
		target.Push(1.0, sample);
		sample.pose.qRotation = {0.0, 0.0, 0.0, 0.0};
		reference.Push(1.0, sample);
		CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Gap);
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
		CHECK(reference.Match(target, 1.14, pair) == PairAvailability::Waiting);
		sample.referenceBasisGeneration = sample.continuityEpoch = 1;
		reference.Push(1.14, sample);
		CHECK(reference.Match(target, 1.14, pair) == PairAvailability::Fresh);
		CHECK(pair.referenceEpoch == 1 && pair.targetEpoch == 3);
	}

	void TestPairTimingClassification()
	{
		CHECK(ClassifyPairTiming(1.0, false, 1.0, 1.0) == PairRejection::NoReference);
		CHECK(ClassifyPairTiming(1.0, true, 0.88, 0.9) == PairRejection::ReferenceStale);
		CHECK(ClassifyPairTiming(1.0, true, NAN, 1.0) == PairRejection::ReferenceStale);
		CHECK(ClassifyPairTiming(1.0, true, 0.95, 0.89) == PairRejection::TargetStale);
		CHECK(ClassifyPairTiming(1.0, true, 1.0, NAN) == PairRejection::TargetStale);
		CHECK(ClassifyPairTiming(1.0, true, 0.96, 1.0) == PairRejection::PairDelta);
		CHECK(ClassifyPairTiming(1.0, true, 1.0, 0.96) == PairRejection::PairDelta);
		CHECK(ClassifyPairTiming(1.0, true, 0.98, 1.0) == PairRejection::None);
		CHECK(ClassifyPairTiming(1.0, true, 0.88, 0.85) == PairRejection::ReferenceStale);

		for (int referenceStep = 0; referenceStep <= 40; ++referenceStep) {
			for (int targetStep = 0; targetStep <= 40; ++targetStep) {
				const double referenceTime = 0.8 + referenceStep * 0.00625;
				const double targetTime = 0.8 + targetStep * 0.00625;
				const bool fresh = FreshPosePair(1.0, referenceTime, targetTime);
				CHECK(fresh == (ClassifyPairTiming(1.0, true, referenceTime, targetTime) == PairRejection::None));
			}
		}
	}

	void TestMatchReportsRejection()
	{
		protocol::DriverPoseShmem::AugmentedPose sample{};
		sample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
		MatchedPoses pair;

		{
			PoseCallbacks reference, target;
			reference.Push(1.0, sample);
			target.Push(1.0, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Fresh);
			CHECK(reference.LastTiming().rejection == PairRejection::None);
			CHECK(reference.LastTiming().referenceTime == 1.0 && reference.LastTiming().targetTime == 1.0);
			target.Push(1.01, sample);
			CHECK(reference.Match(target, 1.01, pair) == PairAvailability::Waiting);
		}

		{
			PoseCallbacks reference, target;
			reference.Push(1.0, sample);
			target.Push(0.99, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Fresh);
			target.Push(1.0, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Skewed);
			CHECK(reference.LastTiming().rejection == PairRejection::NoReference);
			CHECK(!reference.LastTiming().referenceCandidate);
			CHECK(reference.LastTiming().referenceTime == 1.0 && reference.LastTiming().targetTime == 1.0);
		}

		{
			PoseCallbacks reference, target;
			reference.Push(0.99, sample);
			target.Push(1.0, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Fresh);
			reference.Push(0.995, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Skewed);
			CHECK(reference.LastTiming().rejection == PairRejection::TargetStale);
			CHECK(reference.LastTiming().referenceCandidate);
			CHECK(reference.LastTiming().referenceTime == 0.995 && std::isnan(reference.LastTiming().targetTime));
		}

		{
			PoseCallbacks reference, target;
			auto offset = sample;
			offset.pose.poseTimeOffset = -0.04;
			reference.Push(1.0, offset);
			target.Push(1.0, sample);
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Skewed);
			const PairTiming& timing = reference.LastTiming();
			CHECK(timing.rejection == PairRejection::PairDelta);
			CHECK(timing.referenceCandidate);
			CHECK(std::fabs(timing.referenceTime - 0.96) < 1e-9 && timing.targetTime == 1.0);
			CHECK(timing.referenceOffset == -0.04 && timing.targetOffset == 0.0);
			CHECK(std::fabs(PoseCallbackTime(timing.referenceTime, timing.referenceOffset) - 1.0) < 1e-9);
		}

		{
			PoseCallbacks reference, target;
			reference.Push(1.09, sample);
			reference.Push(1.15, sample);
			target.Push(1.10, sample);
			CHECK(reference.Match(target, 1.195, pair) == PairAvailability::Skewed);
			CHECK(reference.LastTiming().rejection == PairRejection::ReferenceStale);
			CHECK(reference.LastTiming().referenceTime == 1.09);
		}

		{
			PoseCallbacks reference, target;
			CHECK(reference.Match(target, 1.0, pair) == PairAvailability::Gap);
			CHECK(reference.LastTiming().rejection == PairRejection::None);
			CHECK(std::isnan(reference.LastTiming().targetTime));
		}
	}

	void TestSymmetricAnchoringWirelessReferenceTrailingTarget()
	{
		protocol::DriverPoseShmem::AugmentedPose refSample{};
		refSample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
		refSample.pose.poseTimeOffset = -0.059;
		protocol::DriverPoseShmem::AugmentedPose targetSample{};
		targetSample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
		targetSample.pose.poseTimeOffset = -0.010;

		PoseCallbacks reference, target;
		MatchedPoses pair;
		for (int step = 0; step < 10; ++step) {
			const double t = 1.0 + step * 0.010;
			targetSample.pose.vecPosition[0] = t;
			target.Push(t, targetSample);
		}
		int freshCount = 0;
		double lastRefTime = -INFINITY;
		for (int tick = 0; tick < 20; ++tick) {
			const double now = 1.100 + tick * 0.050;
			for (int sub = 1; sub <= 5; ++sub) {
				const double tt = now - 0.050 + sub * 0.010;
				targetSample.pose.vecPosition[0] = tt;
				target.Push(tt, targetSample);
			}
			refSample.pose.vecPosition[0] = now;
			reference.Push(now, refSample);

			const PairAvailability avail = reference.Match(target, now, pair);
			CHECK(avail == PairAvailability::Fresh);
			if (avail == PairAvailability::Fresh) {
				++freshCount;
				CHECK(std::fabs(pair.referenceTime - pair.targetTime) <= 0.010);
				CHECK(pair.referenceTime > lastRefTime);
				lastRefTime = pair.referenceTime;
			}
			MatchedPoses latestPair;
			CHECK(reference.MatchLatest(target, now, latestPair));
			CHECK(std::fabs(latestPair.referenceTime - latestPair.targetTime) <= 0.010);
		}
		CHECK(freshCount == 20);

		{
			PoseCallbacks refLag, tgtLead;
			refLag.Push(2.0, refSample);
			tgtLead.Push(2.0, targetSample);
			CHECK(refLag.Match(tgtLead, 2.0, pair) == PairAvailability::Skewed);
			const PairTiming& timing = refLag.LastTiming();
			CHECK(timing.rejection == PairRejection::PairDelta);
			CHECK(timing.referenceCandidate);
			CHECK(std::fabs(timing.referenceTime - 1.941) < 1e-9);
			CHECK(std::fabs(timing.targetTime - 1.990) < 1e-9);
			CHECK(timing.referenceOffset == -0.059 && timing.targetOffset == -0.010);
		}

		{
			PoseCallbacks refLead, tgtLag;
			for (int step = 0; step < 12; ++step) {
				const double t = 3.0 + step * 0.010;
				refLead.Push(t, targetSample);
			}
			tgtLag.Push(3.110, refSample);
			CHECK(refLead.Match(tgtLag, 3.110, pair) == PairAvailability::Fresh);
			CHECK(std::fabs(pair.referenceTime - pair.targetTime) <= 0.010);
			CHECK(refLead.MatchLatest(tgtLag, 3.110, pair));
			CHECK(std::fabs(pair.referenceTime - pair.targetTime) <= 0.010);
		}
	}

	PairTiming MakeTiming(PairRejection rejection, double now, double referenceTime, double targetTime)
	{
		PairTiming timing;
		timing.rejection = rejection;
		timing.referenceCandidate = rejection != PairRejection::NoReference;
		timing.now = now;
		timing.referenceTime = referenceTime;
		timing.targetTime = targetTime;
		timing.referenceOffset = -0.04;
		timing.targetOffset = 0.0;
		return timing;
	}

	void TestPairingDiagnosticsLogsTransitionsOnly()
	{
		PairingDiagnostics diagnostics;
		std::vector<std::string> lines;
		bool accept = true;
		const auto write = [&](std::string_view line) {
			if (accept) lines.emplace_back(line);
			return accept;
		};
		const PairTiming skewed = MakeTiming(PairRejection::PairDelta, 1.0, 0.96, 1.0);
		const PairTiming fresh = MakeTiming(PairRejection::None, 1.1, 1.09, 1.1);

		diagnostics.Note(1.0, PairAvailability::Fresh, fresh, "QUEST", "LHR-10268F5C", write);
		CHECK(lines.empty());
		diagnostics.Note(1.0, PairAvailability::Skewed, skewed, "QUEST", "LHR-10268F5C", write);
		diagnostics.Note(1.05, PairAvailability::Skewed, skewed, "QUEST", "LHR-10268F5C", write);
		diagnostics.Note(1.06, PairAvailability::Waiting, {}, "QUEST", "LHR-10268F5C", write);
		CHECK(lines.size() == 1);
		CHECK(lines.size() == 1 && lines[0].find("pair delta over limit") != std::string::npos);
		CHECK(lines.size() == 1 && lines[0].find("LHR-10268F5C") != std::string::npos);
		CHECK(lines.size() == 1 && lines[0].find("delta -40.0 ms") != std::string::npos);
		CHECK(lines.size() == 1 && lines[0].find("offset -40.0 ms") != std::string::npos);
		CHECK(lines.size() == 1 && lines[0].find("age 40.0 ms") != std::string::npos);

		accept = false;
		diagnostics.Note(1.1, PairAvailability::Fresh, fresh, "QUEST", "LHR-10268F5C", write);
		accept = true;
		diagnostics.Note(1.15, PairAvailability::Fresh, fresh, "QUEST", "LHR-10268F5C", write);
		diagnostics.Note(1.2, PairAvailability::Fresh, fresh, "QUEST", "LHR-10268F5C", write);
		CHECK(lines.size() == 2 && lines[1].find("Pair gate: paired") == 0);

		PairTiming missing = MakeTiming(PairRejection::NoReference, 1.3, NAN, 1.3);
		diagnostics.Note(1.3, PairAvailability::Skewed, missing, "QUEST", "LHR-10268F5C", write);
		CHECK(lines.size() == 3 && lines[2].find("no reference candidate") != std::string::npos);
		CHECK(lines.size() == 3 && lines[2].find("reference QUEST no pose") != std::string::npos);
	}

	void TestPairingDiagnosticsSummary()
	{
		PairingDiagnostics diagnostics;
		std::vector<std::string> summaries;
		const auto ignore = [](std::string_view) {
			return true;
		};
		const auto write = [&](std::string_view line) {
			summaries.emplace_back(line);
			return true;
		};

		diagnostics.Note(10.0, PairAvailability::Skewed, MakeTiming(PairRejection::PairDelta, 10.0, 9.96, 10.0), "A", "B", ignore);
		diagnostics.Summarize(10.0, write);
		diagnostics.Note(10.2, PairAvailability::Skewed, MakeTiming(PairRejection::PairDelta, 10.2, 10.15, 10.2), "A", "B", ignore);
		diagnostics.Note(10.4, PairAvailability::Fresh, MakeTiming(PairRejection::None, 10.4, 10.39, 10.4), "A", "B", ignore);
		diagnostics.Note(10.5, PairAvailability::Gap, {}, "A", "B", ignore);
		diagnostics.Summarize(10.5, write);
		CHECK(summaries.empty());
		diagnostics.Summarize(11.0, write);
		CHECK(summaries.size() == 1);
		const std::string expected =
		    "Pair summary over 1.0 s: accepted 1, no reference candidate 0, reference stale 0, target stale 0, pair "
		    "delta over limit 2, gap 1, waiting 0; delta ms min -50.0 median -40.0 max -10.0 (n 3); offset ms "
		    "reference -40.0 target 0.0";
		CHECK(summaries.size() == 1 && summaries[0] == expected);
		if (summaries.size() == 1 && summaries[0] != expected) std::printf("  got: %s\n", summaries[0].c_str());

		diagnostics.Summarize(12.5, write);
		CHECK(summaries.size() == 1);
		CHECK(diagnostics.DominantRejection() == PairRejection::PairDelta);
		CHECK(diagnostics.AttemptLine().find("pair delta over limit 2") != std::string::npos);

		diagnostics.Note(13.0, PairAvailability::Fresh, MakeTiming(PairRejection::None, 13.0, 13.0, 13.0), "A", "B", ignore);
		CHECK(diagnostics.DominantRejection() == PairRejection::None);
		diagnostics.Begin();
		CHECK(diagnostics.Attempt().Empty());
		CHECK(diagnostics.DominantRejection() == PairRejection::None);
	}

	vr::HmdQuaternion_t YawQuat(double radians)
	{
		return {std::cos(0.5 * radians), 0.0, std::sin(0.5 * radians), 0.0};
	}

	double QuatAngleDiff(const vr::HmdQuaternion_t& a, const vr::HmdQuaternion_t& b)
	{
		const headlock::Quat qa = headlock::detail::Normalize({a.w, a.x, a.y, a.z});
		const headlock::Quat qb = headlock::detail::Normalize({b.w, b.x, b.y, b.z});
		return headlock::detail::Angle(headlock::detail::Mul(qa, headlock::detail::Conj(qb)));
	}

	void TestBidirectionalCausalInterpolationAndVelocities()
	{
		const double omega = 2.0;
		const double vx = 1.5, vy = -0.5, vz = 0.25;
		const double expectedSpeed = std::sqrt(vx * vx + vy * vy + vz * vz);
		auto makeMoving = [&](double t, bool flipQuat = false) {
			protocol::DriverPoseShmem::AugmentedPose sample{};
			sample.pose = MakePose(true, true, vr::TrackingResult_Running_OK);
			sample.pose.qRotation = YawQuat(omega * t);
			if (flipQuat) {
				sample.pose.qRotation.w = -sample.pose.qRotation.w;
				sample.pose.qRotation.x = -sample.pose.qRotation.x;
				sample.pose.qRotation.y = -sample.pose.qRotation.y;
				sample.pose.qRotation.z = -sample.pose.qRotation.z;
			}
			sample.pose.vecPosition[0] = vx * t;
			sample.pose.vecPosition[1] = 1.5 + vy * t;
			sample.pose.vecPosition[2] = -0.3 + vz * t;
			return sample;
		};

		{
			PoseCallbacks reference, target;
			for (int i = 0; i < 5; ++i) {
				const double tt = 1.00 + i * 0.01;
				target.Push(tt, makeMoving(tt, i == 4));
			}
			reference.Push(1.015, makeMoving(1.015));
			reference.Push(1.025, makeMoving(1.025));
			reference.Push(1.035, makeMoving(1.035));

			MatchedPoses pair;
			CHECK(reference.Match(target, 1.04, pair) == PairAvailability::Fresh);
			CHECK(std::fabs(pair.referenceTime - 1.035) < 1e-12);
			CHECK(std::fabs(pair.targetTime - 1.035) < 1e-12);
			CHECK(std::fabs(pair.target.vecPosition[0] - vx * 1.035) < 1e-12);
			CHECK(std::fabs(pair.target.vecPosition[1] - (1.5 + vy * 1.035)) < 1e-12);
			CHECK(std::fabs(pair.target.vecPosition[2] - (-0.3 + vz * 1.035)) < 1e-12);
			CHECK(QuatAngleDiff(pair.target.qRotation, YawQuat(omega * 1.035)) < 1e-12);
			CHECK(std::fabs(pair.refAngVelRad - omega) < 1e-6);
			CHECK(std::fabs(pair.targetAngVelRad - omega) < 1e-6);
			CHECK(std::fabs(pair.refLinVelMps - expectedSpeed) < 1e-6);
			CHECK(std::fabs(pair.targetLinVelMps - expectedSpeed) < 1e-6);

			MatchedPoses latest;
			CHECK(reference.MatchLatest(target, 1.04, latest));
			CHECK(std::fabs(latest.referenceTime - 1.035) < 1e-12 && std::fabs(latest.targetTime - 1.035) < 1e-12);
			CHECK(QuatAngleDiff(latest.target.qRotation, YawQuat(omega * 1.035)) < 1e-12);
			CHECK(std::fabs(latest.targetAngVelRad - omega) < 1e-6);
			CHECK(std::fabs(latest.targetLinVelMps - expectedSpeed) < 1e-6);
		}

		{
			PoseCallbacks reference, target;
			for (int i = 0; i < 5; ++i) {
				const double tr = 2.00 + i * 0.01;
				auto s = makeMoving(tr, i == 4);
				s.pose.vecWorldFromDriverTranslation[0] = 0.1 * tr;
				reference.Push(tr, s);
			}
			target.Push(2.015, makeMoving(2.015));
			target.Push(2.025, makeMoving(2.025));
			target.Push(2.035, makeMoving(2.035));

			MatchedPoses pair;
			CHECK(reference.Match(target, 2.04, pair) == PairAvailability::Fresh);
			CHECK(std::fabs(pair.referenceTime - 2.035) < 1e-12);
			CHECK(std::fabs(pair.targetTime - 2.035) < 1e-12);
			CHECK(std::fabs(pair.reference.vecPosition[0] - vx * 2.035) < 1e-12);
			CHECK(std::fabs(pair.reference.vecWorldFromDriverTranslation[0] - 0.1 * 2.035) < 1e-12);
			CHECK(QuatAngleDiff(pair.reference.qRotation, YawQuat(omega * 2.035)) < 1e-12);
			CHECK(std::fabs(pair.refAngVelRad - omega) < 1e-6);
			CHECK(std::fabs(pair.targetAngVelRad - omega) < 1e-6);
			const double expectedRefSpeed = std::sqrt((vx + 0.1) * (vx + 0.1) + vy * vy + vz * vz);
			CHECK(std::fabs(pair.refLinVelMps - expectedRefSpeed) < 1e-6);
			CHECK(std::fabs(pair.targetLinVelMps - expectedSpeed) < 1e-6);

			MatchedPoses latest;
			CHECK(reference.MatchLatest(target, 2.04, latest));
			CHECK(std::fabs(latest.referenceTime - 2.035) < 1e-12 && std::fabs(latest.targetTime - 2.035) < 1e-12);
			CHECK(QuatAngleDiff(latest.reference.qRotation, YawQuat(omega * 2.035)) < 1e-12);
		}

		{
			PoseCallbacks reference, target;
			auto t0 = makeMoving(3.00);
			auto t1 = makeMoving(3.06);
			target.Push(3.00, t0);
			target.Push(3.06, t1);
			reference.Push(3.05, makeMoving(3.05));

			MatchedPoses pair;
			CHECK(reference.Match(target, 3.06, pair) == PairAvailability::Fresh);
			CHECK(std::fabs(pair.referenceTime - 3.05) < 1e-12);
			CHECK(std::fabs(pair.targetTime - 3.06) < 1e-12);
			CHECK(std::fabs(pair.target.vecPosition[0] - vx * 3.06) < 1e-12);
			CHECK(pair.targetAngVelRad == 0.0 && pair.targetLinVelMps == 0.0);
			CHECK(pair.refAngVelRad == 0.0 && pair.refLinVelMps == 0.0);
		}
	}

}

int main()
{
	TestClassify();
	TestRuntimeState();
	TestStale();
	TestNonFinitePoseIsSkipped();
	TestZeroQuaternionIsRejected();
	TestRecoveryAdmission();
	TestRuntimeOnlyTargetLoss();
	TestPairTimingClassification();
	TestMatchReportsRejection();
	TestSymmetricAnchoringWirelessReferenceTrailingTarget();
	TestPairingDiagnosticsLogsTransitionsOnly();
	TestPairingDiagnosticsSummary();
	TestBidirectionalCausalInterpolationAndVelocities();

	if (failures == 0) {
		std::printf("posehealth_tests: all tests passed\n");
		return 0;
	}
	std::printf("posehealth_tests: %d failure(s)\n", failures);
	return 1;
}
