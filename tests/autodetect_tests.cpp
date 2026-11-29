#include "Calibration.h"
#include "DeviceAutoDetect.h"
#include "calibration_scenario.h"

#include <cstdio>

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
	return failures ? 1 : 0;
}
