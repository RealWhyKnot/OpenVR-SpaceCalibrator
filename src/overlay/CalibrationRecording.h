#pragma once

#include "CalibrationCalc.h"

#include <iosfwd>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace calrec {

	inline constexpr std::string_view kFormatHeader = "spacecal-replay 1";

	struct SolveOutcome
	{
		static SolveOutcome Capture(const CalibrationCalc& calc, bool returned, bool lerp);

		bool returned = false;
		bool lerp = false;
		bool valid = false;
		bool relativeCalibrated = false;
		Eigen::AffineCompact3d transformation = Eigen::AffineCompact3d::Identity();
		Eigen::AffineCompact3d relative = Eigen::AffineCompact3d::Identity();
	};

	class Recorder final : public CalibrationObserver
	{
	public:
		explicit Recorder(std::ostream& out) : out_(out) {}

		void Begin(const CalibrationCalc& calc);
		bool NeedsSegment(uint64_t bytes);
		void Flush(bool immediate = false);

		void OnClear() override;
		void OnSolveState(const CalibrationCalc& calc) override;
		void OnGap() override;
		void OnReferenceBasis(const spacecal::headlock::Pose& basis, bool confirmedRebase, bool discardSamples) override;
		void OnSample(const Sample& sample) override;
		void OnTimedSample(const Sample& sample, double referenceTime, double trackerTime) override;
		void OnPairPolicy(bool motionGuard, bool originGuard, bool driverBasis) override;
		void OnMountCheckMode(bool async) override;
		void OnMountConsumption(jointcal::MountConsumption consumption) override;
		void OnShift() override;
		void OnRelative(const Eigen::AffineCompact3d& transform, bool calibrated, bool mountTrusted) override;
		void OnSolve(const CalibrationCalc& calc, const SolveCall& call, bool returned, bool lerp) override;

	private:
		void WriteSample(const Sample& sample);

		std::ostream& out_;
		double lastFlush_ = 0.0;
		std::optional<bool> asyncMountCheck_;
	};

	struct ReplayedSolve
	{
		size_t line = 0;
		size_t samplesBefore = 0;
		SolveCall call;
		SolveOutcome recorded;
		SolveOutcome replayed;
		double rmsMm = NAN;
	};

	struct ReplayOptions
	{
		std::optional<bool> enableStatic;
		std::optional<bool> lockRelative;
		std::optional<ContinuousEngine> solver;
		bool keepSamples = false;
		bool guardPairs = false;
	};

	struct ReplayReport
	{
		bool ok = false;
		std::string error;
		size_t samples = 0;
		size_t acceptedSamples = 0;
		size_t filterRestarts = 0;
		size_t mountReplacements = 0;
		size_t headLockReleases = 0;
		size_t originRebases = 0;
		size_t trackerQuarantines = 0;
		std::vector<ReplayedSolve> solves;
		std::vector<Sample> kept;
	};

	ReplayReport Replay(std::istream& in, CalibrationCalc& calc, const ReplayOptions& options = {});

	bool SameOutcome(const SolveOutcome& a, const SolveOutcome& b);
	double TranslationGapMm(const Eigen::AffineCompact3d& a, const Eigen::AffineCompact3d& b);
	double RotationGapDeg(const Eigen::AffineCompact3d& a, const Eigen::AffineCompact3d& b);

	void SyncWithLogging(CalibrationCalc& calc);

}
