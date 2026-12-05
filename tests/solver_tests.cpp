#include <iostream>

#include "Calibration.h"
#include "CalibrationCalc.h"
#include "CalibrationMetrics.h"
#include "calibration_scenario.h"

#include <cmath>
#include <cstdio>
#include <vector>

CalibrationContext CalCtx;

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr double kDeg = EIGEN_PI / 180.0;

	std::vector<Sample> StillSamples(const Scenario& s, int count)
	{
		const Eigen::AffineCompact3d ref(Eigen::Translation3d(0.1, 1.6, -0.2));
		const Eigen::AffineCompact3d target = s.calibration.inverse() * ref * s.mount;
		std::vector<Sample> samples;
		samples.reserve(count);
		for (int i = 0; i < count; ++i)
			samples.emplace_back(Pose(ref), Pose(target), 1.0 + i * 0.01);
		return samples;
	}

	void ReplaceSamples(CalibrationCalc& calc, const std::vector<Sample>& samples)
	{
		for (const Sample& sample : samples) {
			calc.ShiftSample();
			calc.PushSample(sample);
		}
	}

	void TestStaticMissStillRunsTheFullSolve()
	{
		const Scenario s = MakeScenario(100, 33);
		Eigen::AffineCompact3d wrongMount = s.mount;
		wrongMount.translation() += Eigen::Vector3d(0.03, 0.0, 0.0);

		CalibrationCalc seed;
		seed.enableStaticRecalibration = false;
		seed.lockRelativePosition = true;
		seed.setRelativeTransformation(wrongMount, true);
		PushAll(seed, s.samples);
		bool lerp = false;
		CHECK(seed.ComputeIncremental(lerp, 1.5, 0.005, false));
		const CalibrationCalc::SolveState drifted = seed.GetSolveState();
		const double driftedError = MaxAbs(drifted.transformation.matrix() - s.calibration.matrix());
		CHECK(driftedError > 1e-4);

		struct Case
		{
			const char* name;
			double threshold;
			double relPoseMaxError;
		};
		const Case cases[] = {{"static result not better", 1.5, 0.005}, {"static result over the limit", 0.5, 0.00001}};
		for (const Case& c : cases) {
			CalibrationCalc calc;
			calc.enableStaticRecalibration = true;
			PushAll(calc, s.samples);
			calc.SetSolveState(drifted);
			calc.setRelativeTransformation(wrongMount, true);
			const bool accepted = calc.ComputeIncremental(lerp, c.threshold, c.relPoseMaxError, false);
			const double error = MaxAbs(calc.Transformation().matrix() - s.calibration.matrix());
			CHECK(accepted);
			CHECK(error < 1e-6);
			std::printf("  %s: drifted calibration off by %.3g, after the solve off by %.3g (accepted=%d)\n", c.name, driftedError, error,
			            (int)accepted);
		}
	}

	void TestLockAcceptIsLogged()
	{
		const Scenario s = MakeScenario(100, 33);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		calc.lockRelativePosition = true;
		calc.setRelativeTransformation(s.mount, true);
		PushAll(calc, s.samples);
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.5, 0.005, false));
		CHECK(Metrics::calibrationApplied.lastTs() == Metrics::CurrentTime);
		CHECK(Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Lock);
	}

	void TestStaticAcceptKeepsTheAxisVariance()
	{
		const Scenario s = MakeScenario(100, 41, 0.0005);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = true;
		PushAll(calc, s.samples);
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.5, 0.005, false));
		const double fullVariance = calc.GetSolveState().axisVariance;
		CHECK(fullVariance >= CalibrationCalc::AxisVarianceThreshold);

		CHECK(calc.ComputeIncremental(lerp, 0.5, 0.005, false));
		CHECK(Metrics::calibrationApplied.lastTs() == Metrics::CurrentTime);
		CHECK(Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Static);
		CHECK(calc.GetSolveState().axisVariance == fullVariance);
		std::printf("  axis variance after a full accept %.5g, after a static accept %.5g\n", fullVariance,
		            calc.GetSolveState().axisVariance);
	}

	void TestFirstSolveNeedsRotation()
	{
		const Scenario s = MakeScenario(100, 41);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		PushAll(calc, StillSamples(s, 100));
		bool lerp = false;
		const bool accepted = calc.ComputeIncremental(lerp, 1.5, 0.005, false);
		CHECK(!accepted);
		CHECK(!calc.isValid());
		CHECK(calc.LastRejection() == SolveRejection::LowRotation);
		if (accepted) std::printf("  a still first solve was accepted\n");
	}

	void TestLowRotationLogsNoCandidateError()
	{
		const Scenario s = MakeScenario(100, 41);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		PushAll(calc, s.samples);
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.5, 0.005, false));
		ReplaceSamples(calc, StillSamples(s, 100));
		CHECK(!calc.ComputeIncremental(lerp, 1.5, 0.005, false));
		CHECK(calc.LastRejection() == SolveRejection::LowRotation);
		CHECK(Metrics::error_rawComputed.lastTs() != Metrics::CurrentTime);
		CHECK(std::isfinite(Metrics::error_rawComputed.last()));
		std::printf("  candidate error after a low-rotation rejection: %g\n", Metrics::error_rawComputed.last());
	}

	std::vector<Sample> WobbleSamples(const Eigen::Matrix3d& base)
	{
		std::vector<Sample> samples;
		samples.reserve(100);
		for (int i = 0; i < 100; ++i) {
			const Eigen::Matrix3d wobble = (Eigen::AngleAxisd(0.02 * std::sin(i * 0.3), Eigen::Vector3d::UnitX()) *
			                                Eigen::AngleAxisd(0.02 * std::cos(i * 0.7), Eigen::Vector3d::UnitZ()))
			                                   .toRotationMatrix();
			Pose pose(0.1 * std::sin(i * 0.2), 1.5, 0.1 * std::cos(i * 0.2));
			pose.rot = base * wobble;
			samples.emplace_back(pose, pose, i * 0.01);
		}
		return samples;
	}

	double AxisVarianceOf(const std::vector<Sample>& samples)
	{
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		PushAll(calc, samples);
		bool lerp = false;
		calc.ComputeIncremental(lerp, 1.5, 0.005, false);
		CHECK(Metrics::axisIndependence.lastTs() == Metrics::CurrentTime);
		return Metrics::axisIndependence.last();
	}

	void TestAxisVarianceIgnoresQuaternionSign()
	{
		const Eigen::Matrix3d onBranchEdge = Eigen::AngleAxisd(120.0 * kDeg, -Eigen::Vector3d::Ones().normalized()).toRotationMatrix();
		const double plain = AxisVarianceOf(WobbleSamples(Eigen::Matrix3d::Identity()));
		const double edge = AxisVarianceOf(WobbleSamples(onBranchEdge));
		CHECK(std::isfinite(plain) && std::isfinite(edge));
		CHECK(std::abs(plain - edge) < 1e-10);
		CHECK(edge < CalibrationCalc::AxisVarianceThreshold);
		std::printf("  axis variance of the same wobble: %.6g near identity, %.6g on the quaternion sign edge\n", plain, edge);
	}

	void TestOutlierRejectionHandlesQuaternionSign()
	{
		Scenario s = MakeScenario(100, 51);
		const Eigen::Vector3d axis = -Eigen::Vector3d::Ones().normalized();
		for (size_t i = 0; i < s.samples.size(); ++i) {
			const double angle = (i % 2 == 0 ? 115.0 : 125.0) * kDeg;
			const Eigen::AffineCompact3d mount = Eigen::Translation3d(s.mount.translation()) * Eigen::AngleAxisd(angle, axis);
			s.samples[i].target = Pose(Eigen::AffineCompact3d(s.calibration.inverse() * ToAffine(s.samples[i].ref) * mount));
		}

		CalibrationCalc all;
		PushAll(all, s.samples);
		CHECK(all.ComputeOneshot(false));
		CalibrationCalc filtered;
		PushAll(filtered, s.samples);
		const bool accepted = filtered.ComputeOneshot(true);
		CHECK(accepted);
		const double gap = MaxAbs(filtered.Transformation().matrix() - all.Transformation().matrix());
		const double rotationError = MaxAbs(all.Transformation().linear() - s.calibration.linear());
		CHECK(gap < 1e-9);
		CHECK(rotationError < 0.05);
		std::printf("  mount alternating 115/125 deg: outlier-filtered solve differs from the plain one by %.3g (accepted=%d), plain "
		            "rotation off by %.3g\n",
		            gap, (int)accepted, rotationError);
	}

	void TestYawOnlySolveIsARotation()
	{
		const Scenario s = MakeScenario(60, 61);
		int wrong = 0;
		for (int step = 0; step < 12; ++step) {
			const double heading = step * 15.0 * kDeg;
			const Eigen::Vector3d axis(std::cos(heading), 0.0, std::sin(heading));
			std::vector<Sample> samples;
			samples.reserve(60);
			for (int i = 0; i < 60; ++i) {
				const Eigen::AffineCompact3d ref = Eigen::Translation3d(s.samples[i].ref.trans) * Eigen::AngleAxisd(i * 0.1 - 3.0, axis);
				samples.emplace_back(Pose(ref), Pose(Eigen::AffineCompact3d(s.calibration.inverse() * ref * s.mount)), i * 0.01);
			}
			CalibrationCalc calc;
			calc.solveTilt = false;
			PushAll(calc, samples);
			const bool accepted = calc.ComputeOneshot(false);
			const double error = MaxAbs(calc.Transformation().linear() - s.calibration.linear());
			if (!accepted || error > 1e-6) {
				++wrong;
				std::printf("  rotation about a horizontal axis at %d deg: accepted=%d, rotation off by %.3g\n", step * 15, (int)accepted,
				            error);
			}
		}
		CHECK(wrong == 0);
	}

	void TestAutomaticOneshotClearsLowRotationOnceRotationSufficient()
	{
		const Scenario s = MakeScenario(100, 71, 0.0005);
		CalibrationCalc calc;
		calc.Clear();

		const std::vector<Sample> still = StillSamples(s, 50);
		for (size_t i = 0; i < still.size(); ++i) {
			Sample sample = still[i];
			sample.timestamp = i * 0.05;
			calc.PushSample(sample);
		}
		CHECK(!calc.ComputeAutomaticOneshot());
		CHECK(calc.LastRejection() == SolveRejection::LowRotation);
		CHECK(!calc.RejectionDetail().empty());

		for (size_t i = 0; i < 12; ++i) {
			Sample sample = s.samples[i];
			sample.timestamp = 3.0 + i * 0.05;
			calc.PushSample(sample);
		}
		CHECK(!calc.ComputeAutomaticOneshot());
		CHECK(calc.LastRejection() == SolveRejection::None);
		CHECK(calc.RejectionDetail().empty());

		bool converged = false;
		for (size_t i = 12; i < s.samples.size() && !converged; ++i) {
			Sample sample = s.samples[i];
			sample.timestamp = 3.0 + i * 0.05;
			calc.PushSample(sample);
			if (calc.ComputeAutomaticOneshot()) converged = true;
		}
		CHECK(converged);
		CHECK(calc.LastRejection() == SolveRejection::None);
		CHECK(calc.RejectionDetail().empty());
	}

	void TestCalibrateTranslationCenteredEquivalence()
	{
		const Scenario clean = MakeScenario(120, 81, 0.0);
		CalibrationCalc cleanCalc;
		cleanCalc.solveTilt = false;
		PushAll(cleanCalc, clean.samples);
		CHECK(cleanCalc.ComputeOneshot(false));
		CHECK((cleanCalc.Transformation().translation() - clean.calibration.translation()).norm() < 1e-9);
		CHECK(MaxAbs(cleanCalc.Transformation().linear() - clean.calibration.linear()) < 1e-9);

		const Scenario noisy = MakeScenario(80, 82, 0.001);
		CalibrationCalc noisyCalc;
		noisyCalc.solveTilt = false;
		PushAll(noisyCalc, noisy.samples);
		CHECK(noisyCalc.ComputeOneshot(false));
		const Eigen::Matrix3d rot = noisyCalc.Transformation().linear();

		const size_t n = noisy.samples.size();
		const size_t pairs = n * (n - 1) / 2;
		Eigen::MatrixXd A(static_cast<Eigen::Index>(pairs * 6), 3);
		Eigen::VectorXd b(static_cast<Eigen::Index>(pairs * 6));
		Eigen::Index row = 0;
		for (size_t i = 0; i < n; ++i) {
			const Eigen::Matrix3d refInvI = noisy.samples[i].ref.rot.transpose();
			const Eigen::Matrix3d tgtInvI = (rot * noisy.samples[i].target.rot).transpose();
			const Eigen::Vector3d offI = noisy.samples[i].ref.trans - rot * noisy.samples[i].target.trans;
			for (size_t j = 0; j < i; ++j) {
				const Eigen::Matrix3d refInvJ = noisy.samples[j].ref.rot.transpose();
				const Eigen::Matrix3d tgtInvJ = (rot * noisy.samples[j].target.rot).transpose();
				const Eigen::Vector3d offJ = noisy.samples[j].ref.trans - rot * noisy.samples[j].target.trans;
				A.block<3, 3>(row, 0) = refInvJ - refInvI;
				b.segment<3>(row) = refInvJ * offJ - refInvI * offI;
				row += 3;
				A.block<3, 3>(row, 0) = tgtInvJ - tgtInvI;
				b.segment<3>(row) = tgtInvJ * offJ - tgtInvI * offI;
				row += 3;
			}
		}
		const Eigen::Vector3d pairwiseTrans = A.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b);
		CHECK((noisyCalc.Transformation().translation() - pairwiseTrans).norm() < 1e-10);
	}

	void TestEstimateRefToTargetPoseExcludesOutliers()
	{
		Scenario s = MakeScenario(100, 83, 0.0005);
		for (size_t i = 0; i < 15; ++i) {
			s.samples[i].target.rot = s.samples[i].target.rot * Eigen::AngleAxisd(50.0 * kDeg, Eigen::Vector3d::UnitX()).toRotationMatrix();
			s.samples[i].target.trans += Eigen::Vector3d(1.5, -1.0, 0.8);
		}
		CalibrationCalc calc;
		calc.solveTilt = false;
		calc.enableStaticRecalibration = false;
		PushAll(calc, s.samples);
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.5, 0.005, true));
		CHECK(calc.isValid());
		const double mountTransErrMm = (calc.RelativeTransformation().translation() - s.mount.translation()).norm() * 1000.0;
		const double mountRotErrDeg =
		    Eigen::AngleAxisd(calc.RelativeTransformation().linear() * s.mount.linear().transpose()).angle() * 180.0 / EIGEN_PI;
		CHECK(mountTransErrMm < 5.0);
		CHECK(mountRotErrDeg < 1.0);
	}

}

int main()
{
	Metrics::enableLogs = false;

	TestStaticMissStillRunsTheFullSolve();
	TestLockAcceptIsLogged();
	TestStaticAcceptKeepsTheAxisVariance();
	TestFirstSolveNeedsRotation();
	TestLowRotationLogsNoCandidateError();
	TestAxisVarianceIgnoresQuaternionSign();
	TestOutlierRejectionHandlesQuaternionSign();
	TestYawOnlySolveIsARotation();
	TestAutomaticOneshotClearsLowRotationOnceRotationSufficient();
	TestCalibrateTranslationCenteredEquivalence();
	TestEstimateRefToTargetPoseExcludesOutliers();

	if (failures == 0) {
		std::printf("solver_tests: all tests passed\n");
		return 0;
	}
	std::printf("solver_tests: %d failure(s)\n", failures);
	return 1;
}
