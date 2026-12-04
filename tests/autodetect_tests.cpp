#include "Calibration.h"
#include "CalibrationRecording.h"
#include "DeviceAutoDetect.h"
#include "HeadLockObserve.h"
#include "calibration_scenario.h"

#include <cstdio>
#include <sstream>

CalibrationContext CalCtx;

int main()
{
	int failures = 0;
	const auto check = [&](bool passed, const char* test) {
		if (!passed) {
			std::printf("FAIL %s\n", test);
			++failures;
		}
	};

	const Scenario rig = MakeScenario(90, 827, 0.0008);
	std::deque<Sample> rotationOnly;
	std::deque<Sample> decoy;
	std::deque<Sample> still;
	for (int i = 0; i < 24; ++i) {
		auto ref = ToAffine(rig.samples[i].ref);
		ref.translation() = Eigen::Vector3d(0.0, 1.6, 0.0);
		const Eigen::AffineCompact3d target = rig.calibration.inverse() * ref * rig.mount;
		const Eigen::AffineCompact3d wrong = rig.calibration.inverse() * ToAffine(rig.samples[(i + 1) % 24].ref) * rig.mount;
		const Eigen::AffineCompact3d stillHead(Eigen::Translation3d(0.0, 1.6, 0.0));
		rotationOnly.emplace_back(Pose(ref), Pose(target), i * 0.25);
		decoy.emplace_back(Pose(ref), Pose(wrong), i * 0.25);
		still.emplace_back(Pose(stillHead), Pose(stillHead), i * 0.25);
	}
	const auto fit = FitRigidCalibration(rotationOnly);
	const auto wrong = FitRigidCalibration(decoy);
	check(fit.score < 0.01, "rotation-only pair at idle cadence");
	check(wrong.score > 1.0, "moving decoy rejected");
	check(!std::isfinite(FitRigidCalibration(still).score), "stationary candidates rejected");
	spacecal::autodetect::Confidence confidence;
	confidence.Add(5, fit.score);
	confidence.Add(6, wrong.score);
	check(confidence.Winner() == 5, "rigid tracker wins with margin");
	confidence.Add(7, fit.score + 0.1);
	check(confidence.Winner() == -1, "near tie remains unselected");

	CalibrationCalc calc;
	bool converged = false;
	for (std::size_t i = 0; i < rig.samples.size(); ++i) {
		Sample sample = rig.samples[i];
		if (i % 21 == 6) sample.target.trans.x() += 0.15;
		calc.PushSample(sample);
		if (calc.ComputeAutomaticOneshot()) {
			converged = true;
			check(i >= 51, "two separated fits required");
			break;
		}
	}
	check(converged, "automatic one-shot converges despite sparse outliers");
	check((calc.Transformation().translation() - rig.calibration.translation()).norm() < 0.008, "one-shot translation matches truth");

	CalibrationCalc rejected;
	rejected.SetSolveState(calc.GetSolveState());
	for (int i = 0; i < 120; ++i) {
		rejected.PushSample(still[i % still.size()]);
		check(!rejected.ComputeAutomaticOneshot(), "stationary one-shot is withheld");
	}
	check((rejected.Transformation().matrix() - calc.Transformation().matrix()).norm() == 0.0, "rejection preserves prior fit");

	const Scenario exact = MakeScenario(120, 861);
	CalibrationCalc continuous;
	continuous.engine = ContinuousEngine::Filter;
	continuous.setRelativeTransformation(exact.mount, true, true);
	int applied = 0;
	for (auto sample : exact.samples) {
		sample.timestamp *= 5.0;
		continuous.PushSample(sample);
		if (continuous.ApplyAutomaticFilter()) {
			check(continuous.SampleCount() >= 30, "automatic continuous warmup");
			++applied;
		}
	}
	check(continuous.SampleCount() == exact.samples.size() && continuous.FilterBatches() > 5, "fresh pairs feed beyond the solve cadence");
	check(applied > 0 && applied <= 3, "quiet continuous fit avoids redundant publication");
	check((continuous.Transformation().matrix() - exact.calibration.matrix()).norm() < 0.001, "continuous estimate matches truth");

	const Scenario untrusted = MakeScenario(100, 862);
	CalibrationCalc untrustedContinuous;
	untrustedContinuous.engine = ContinuousEngine::Filter;
	int untrustedAppliedAt = -1;
	for (std::size_t i = 0; i < untrusted.samples.size(); ++i) {
		Sample sample = untrusted.samples[i];
		sample.timestamp *= 5.0;
		untrustedContinuous.PushSample(sample);
		if (untrustedContinuous.ApplyAutomaticFilter()) {
			untrustedAppliedAt = static_cast<int>(i + 1);
			break;
		}
	}
	check(untrustedAppliedAt >= 30 && untrustedAppliedAt <= 100, "untrusted continuous applies within 100 samples");
	check((untrustedContinuous.Transformation().matrix() - untrusted.calibration.matrix()).norm() < 0.001,
	      "untrusted continuous estimate matches truth");

	const Scenario mismatched = MakeScenario(150, 863);
	CalibrationCalc mismatchedContinuous;
	mismatchedContinuous.engine = ContinuousEngine::Filter;
	std::ostringstream mismatchedLog;
	calrec::Recorder mismatchedRecorder(mismatchedLog);
	mismatchedRecorder.Begin(mismatchedContinuous);
	mismatchedContinuous.observer = &mismatchedRecorder;
	const Eigen::AffineCompact3d badMount =
	    Eigen::Translation3d(0.20, 0.0, 0.0) * Eigen::AngleAxisd(45.0 * EIGEN_PI / 180.0, Eigen::Vector3d::UnitZ()) * mismatched.mount;
	mismatchedContinuous.setRelativeTransformation(badMount, true, true);
	spacecal::HeadLockController mismatchedHeadLock;
	mismatchedHeadLock.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
	mismatchedHeadLock.Start();
	int mismatchedFirstAppliedAt = -1;
	bool fallbackObservedUnverified = false;
	bool headLockEngagedBeforeFilterApply = false;
	for (std::size_t i = 0; i < mismatched.samples.size(); ++i) {
		Sample sample = mismatched.samples[i];
		sample.timestamp *= 5.0;
		mismatchedContinuous.PushSample(sample);
		while (mismatchedContinuous.SampleCount() > 100)
			mismatchedContinuous.ShiftSample();
		const bool appliedNow = mismatchedContinuous.ApplyAutomaticFilter();
		const auto obs = spacecal::MakeHeadLockObservation(mismatchedContinuous, sample.timestamp, true, &sample);
		mismatchedHeadLock.Observe(obs);
		if (appliedNow && mismatchedFirstAppliedAt < 0) {
			mismatchedFirstAppliedAt = static_cast<int>(i + 1);
			fallbackObservedUnverified = !mismatchedContinuous.LastApplyFromFilter() && !obs.filterActive && !obs.mountVerified;
		}
		if (!mismatchedContinuous.LastApplyFromFilter() &&
		    (mismatchedHeadLock.Frozen() || mismatchedHeadLock.Phase() != spacecal::HeadLockPhase::Engaging ||
		     mismatchedHeadLock.Report(sample.timestamp).stage != spacecal::HeadLockStage::LearningMount)) {
			headLockEngagedBeforeFilterApply = true;
		}
	}
	mismatchedContinuous.observer = nullptr;
	check(mismatchedFirstAppliedAt >= 30 && mismatchedFirstAppliedAt <= 100, "mismatched trusted mount applies within 100 samples");
	check(fallbackObservedUnverified, "legacy fallback after mismatched mount keeps Head-Lock unverified and inactive");
	check(!headLockEngagedBeforeFilterApply, "Head-Lock stays unengaged in LearningMount without a filter apply");
	check(mismatchedContinuous.LastApplyFromFilter() || !mismatchedHeadLock.Frozen(),
	      "Head-Lock remains unfrozen unless a validated filter apply occurred");
	check(mismatchedContinuous.SampleCount() == 100, "mismatched continuous caps retained samples at 100");
	check((mismatchedContinuous.Transformation().matrix() - mismatched.calibration.matrix()).norm() < 0.005,
	      "mismatched continuous estimate matches truth");
	{
		CalibrationCalc replayCalc;
		std::istringstream replayInput(mismatchedLog.str());
		const calrec::ReplayReport replay = calrec::Replay(replayInput, replayCalc);
		bool allSolvesMatch = replay.ok && !replay.solves.empty();
		for (const auto& solve : replay.solves)
			allSolvesMatch = allSolvesMatch && calrec::SameOutcome(solve.recorded, solve.replayed);
		check(allSolvesMatch, "ApplyAutomaticFilter fallback recording replays in lockstep");
	}

	{
		const Scenario delayed = MakeScenario(100, 866, 0.0008);
		const Eigen::AffineCompact3d stillRef(Eigen::Translation3d(0.0, 1.6, 0.0));
		const Eigen::AffineCompact3d stillTarget = delayed.calibration.inverse() * stillRef * delayed.mount;
		CalibrationCalc delayedCalc;
		int convergedAt = -1;
		for (int i = 0; i < 100; ++i) {
			delayedCalc.PushSample(Sample(Pose(stillRef), Pose(stillTarget), i * 0.05));
			check(!delayedCalc.ComputeAutomaticOneshot(), "stationary first 100 samples do not trigger premature fallback");
		}
		check(delayedCalc.LastRejection() == SolveRejection::LowRotation, "stationary phase reports LowRotation");
		check(delayedCalc.OneShotProgressPct() < 75, "stationary phase keeps progress below completion");
		for (std::size_t i = 0; i < delayed.samples.size(); ++i) {
			Sample s = delayed.samples[i];
			s.timestamp = 25.0 + static_cast<double>(i) * 0.05;
			delayedCalc.PushSample(s);
			if (delayedCalc.ComputeAutomaticOneshot()) {
				convergedAt = 100 + static_cast<int>(i + 1);
				break;
			}
		}
		check(convergedAt > 100, "delayed rotation converges after sample 100 via adaptive FitRigidCalibration");
		check(delayedCalc.OneShotProgressPct() == 100, "converged one-shot reaches 100% progress");
		check((delayedCalc.Transformation().translation() - delayed.calibration.translation()).norm() < 0.008,
		      "delayed adaptive one-shot translation matches truth");
	}

	const Scenario jittered = MakeScenario(380, 864, 0.006);
	CalibrationCalc jitterCalc;
	int jitterConvergedAt = -1;
	for (std::size_t i = 0; i < jittered.samples.size(); ++i) {
		jitterCalc.PushSample(jittered.samples[i]);
		if (jitterCalc.ComputeAutomaticOneshot()) {
			jitterConvergedAt = static_cast<int>(i + 1);
			break;
		}
	}
	check(jitterConvergedAt >= 320 || jitterConvergedAt >= 52, "hand-held jittered one-shot converges cleanly");
	check((jitterCalc.Transformation().translation() - jittered.calibration.translation()).norm() < 0.015,
	      "hand-held jittered one-shot translation matches truth");
	check(Eigen::AngleAxisd(jitterCalc.Transformation().linear() * jittered.calibration.linear().transpose()).angle() <
	          2.0 * EIGEN_PI / 180.0,
	      "hand-held jittered one-shot rotation matches truth");

	{
		CalibrationCalc occ;
		occ.SetReferenceFrame({0, 3, 0, 0, 0, 0});
		for (int i = 0; i < 30; ++i)
			occ.PushSample(rig.samples[i]);
		check(occ.SampleCount() == 30, "one-shot collects 30 samples before brief occlusion");
		occ.SetReferenceFrame({0, 3, 0, 1, 0, 1});
		check(occ.SampleCount() == 30, "brief tracker epoch change mid-one-shot preserves samples");
	}

	{
		CalibrationCalc resetCalc;
		for (int i = 0; i < 285; ++i) {
			Sample s = still[i % still.size()];
			s.timestamp = i * 0.05;
			resetCalc.PushSample(s);
			if (i >= 40 && i % 12 == 0) check(!resetCalc.ComputeAutomaticOneshot(), "stationary warmup before discard does not converge");
		}
		check(resetCalc.OneShotProgressPct() > 0, "warmup advances one-shot progress before discard");
		resetCalc.SetReferenceBasis({}, false, true);
		check(resetCalc.SampleCount() == 0, "discardSamples clears retained samples");
		check(resetCalc.OneShotProgressPct() == 0, "discardSamples resets one-shot progress");
		for (int i = 0; i < 40; ++i) {
			Sample s = rig.samples[i];
			s.timestamp = 20.0 + i * 0.05;
			resetCalc.PushSample(s);
		}
		check(!resetCalc.ComputeAutomaticOneshot(), "first fit at 40 samples after discard does not trigger premature near-cap fallback");
		check(!resetCalc.isValid(), "premature near-cap fallback stays withheld after discard");
	}

	CalibrationCalc coldStatic;
	coldStatic.engine = ContinuousEngine::Filter;
	coldStatic.enableStaticRecalibration = true;
	const Eigen::AffineCompact3d coldShift =
	    Eigen::Translation3d(4.0, 0.0, -3.0) * Eigen::AngleAxisd(40.0 * EIGEN_PI / 180.0, Eigen::Vector3d::UnitY());
	const Eigen::AffineCompact3d coldMount =
	    Eigen::Translation3d(0.45, -0.35, 0.50) * Eigen::AngleAxisd(0.8, Eigen::Vector3d(1.0, 0.5, 0.0).normalized());
	std::mt19937 coldRng(865);
	std::uniform_real_distribution<double> coldJitter(-0.45, 0.45);
	for (int i = 0; i < 60; ++i) {
		const Eigen::AffineCompact3d ref =
		    Eigen::Translation3d(0.2 * std::sin(i * 0.2), 1.5, 0.2 * std::cos(i * 0.2)) * Eigen::AffineCompact3d(RandomRotation(coldRng));
		Eigen::AffineCompact3d target = coldShift.inverse() * ref * coldMount;
		target.translation() += Eigen::Vector3d(coldJitter(coldRng), coldJitter(coldRng), coldJitter(coldRng));
		coldStatic.PushSample(Sample(Pose(ref), Pose(target), i * 0.1));
		check(!coldStatic.ApplyAutomaticFilter(), "cold-start automatic filter rejects unvalidated static rapid-correct");
	}
	check(!coldStatic.isValid(), "cold-start automatic filter remains invalid when static and full solves fail validation");
	return failures ? 1 : 0;
}
