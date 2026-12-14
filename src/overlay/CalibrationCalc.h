#pragma once

#include "CalibrationFilter.h"
#include "HeadLockFilter.h"
#include "CalibrationSample.h"

#include <Eigen/Dense>
#include <openvr.h>
#include <vector>
#include <deque>
#include <iostream>
#include <optional>

class CalibrationCalc;

enum class ContinuousEngine
{
	Legacy,
	Filter,
};

struct SolveCall
{
	bool incremental = false;
	double threshold = 0.0;
	double relPoseMaxError = 0.0;
	bool ignoreOutliers = false;
	bool automatic = false;
};

enum class SolveRejection
{
	None,
	LowRotation,
	FailedValidation,
	NoisierThanCurrent,
};

class CalibrationObserver
{
public:
	virtual ~CalibrationObserver() = default;
	virtual void OnClear() = 0;
	virtual void OnSolveState(const CalibrationCalc&) {}
	virtual void OnGap() {}
	virtual void OnReferenceFrame(int, int, uint32_t, uint32_t, uint32_t, uint32_t, bool, bool) {}
	virtual void OnReferenceBasis(const spacecal::headlock::Pose&, bool, bool) {}
	virtual void OnHeadLockStatus(double, uint8_t, uint8_t, uint8_t, uint32_t, float, float, float, float, float, float) {}
	virtual void OnSample(const Sample& sample) = 0;
	virtual void OnTimedSample(const Sample& sample, double, double) { OnSample(sample); }
	virtual void OnPairPolicy(bool, bool, bool) {}
	virtual void OnMountCheckMode(bool) {}
	virtual void OnMountConsumption(jointcal::MountConsumption) {}
	virtual void OnShift() = 0;
	virtual void OnRelative(const Eigen::AffineCompact3d& transform, bool calibrated, bool mountTrusted) = 0;
	virtual void OnSolve(const CalibrationCalc& calc, const SolveCall& call, bool returned, bool lerp) = 0;
};

class CalibrationCalc
{
public:
	static const double AxisVarianceThreshold;

	struct SolveState
	{
		bool valid = false;
		Eigen::AffineCompact3d transformation = Eigen::AffineCompact3d::Identity();
		double axisVariance = 0.0;
	};

	struct AutomaticProgress
	{
		RigidCalibrationFit previousFit;
		size_t lastFitSamples = 0, pushedSamples = 0, lastFallbackSample = 0;
		int oneShotProgressPct = 0;
		double lastApply = -INFINITY, lastFallbackAttempt = -INFINITY;
		bool lastApplyFromFilter = false;
	};

	const AutomaticProgress& Progress() const { return m_progress; }
	bool RestoreProgress(const AutomaticProgress& progress);

	struct RebaseProgress
	{
		std::optional<Eigen::AffineCompact3d> anchor, candidate;
		bool jumpRestarted = false, mountReplaced = false;
		int cleanApplies = 0, stableBatches = 0;
	};

	struct QuarantineProgress
	{
		size_t samples;
		Sample anchor, previous;
	};

	struct FilterContinuity
	{
		spacecal::headlock::PairGuardState guard;
		spacecal::headlock::Pose guardMount, driverBasis;
		spacecal::headlock::PairState pairStatus = spacecal::headlock::PairState::Accept;
		double lastPairTime = -INFINITY;
		long long batches = 0;
		int age = 0, held = 0;
		bool guardMountSet = false, waitForDriverBasis = false, fresh = false, recoveringRebase = false;
		double driverBasisDeadline = 0.0, rebaseDeadline = 0.0;
		RebaseProgress rebase;
		std::optional<QuarantineProgress> quarantine;
	};

	bool enableStaticRecalibration;
	bool lockRelativePosition = false;
	bool solveTilt = true;
	ContinuousEngine engine = ContinuousEngine::Legacy;
	bool asyncMountCheck = false;
	bool useDriverBasis = false;
	bool guardOrigin = false;
	bool guardPairMotion = false;
	CalibrationObserver* observer = nullptr;

	SolveState GetSolveState() const { return {m_isValid, m_estimatedTransformation, m_axisVariance}; }

	void SetSolveState(const SolveState& state)
	{
		m_isValid = state.valid;
		m_estimatedTransformation = state.transformation;
		m_axisVariance = state.axisVariance;
		m_progress.lastApplyFromFilter = state.valid && FilterActive();
		if (m_rebase.anchor) {
			if (state.valid)
				m_rebase.anchor = state.transformation;
			else
				m_rebase.anchor.reset();
		}
		if (observer) observer->OnSolveState(*this);
	}

	const std::deque<Sample>& Samples() const { return m_samples; }

	const Eigen::AffineCompact3d Transformation() const { return m_estimatedTransformation; }

	const Eigen::Vector3d EulerRotation() const
	{
		const Eigen::Matrix3d rot = m_estimatedTransformation.linear();
		Eigen::Vector3d euler = rot.eulerAngles(2, 1, 0);
		if (euler(0) > EIGEN_PI / 2) {
			euler = Eigen::Vector3d(euler(0) - EIGEN_PI, EIGEN_PI - euler(1), euler(2) - EIGEN_PI);
			for (int axis = 1; axis < 3; ++axis) {
				if (euler(axis) > EIGEN_PI) euler(axis) -= 2 * EIGEN_PI;
				if (euler(axis) <= -EIGEN_PI) euler(axis) += 2 * EIGEN_PI;
			}
		}
		return euler * 180.0 / EIGEN_PI;
	}

	bool isValid() const { return m_isValid; }
	bool LastApplyFromFilter() const { return m_progress.lastApplyFromFilter; }

	SolveRejection LastRejection() const { return m_lastRejection; }
	bool RecoveringRebase() const { return m_recoveringRebase; }
	const std::string& RejectionDetail() const { return m_rejectionDetail; }

	const Eigen::AffineCompact3d RelativeTransformation() const { return m_refToTargetPose; }

	bool isRelativeTransformationCalibrated() const { return m_relativePosCalibrated; }

	bool isMountTrusted() const { return m_mountTrusted; }

	void setRelativeTransformation(const Eigen::AffineCompact3d transform, bool calibrated)
	{
		setRelativeTransformation(transform, calibrated, calibrated);
	}

	void setRelativeTransformation(const Eigen::AffineCompact3d transform, bool calibrated, bool mountTrusted)
	{
		m_refToTargetPose = transform;
		m_relativePosCalibrated = calibrated;
		m_mountTrusted = calibrated && mountTrusted;
		SeedFilter();
		if (observer) observer->OnRelative(transform, calibrated, m_mountTrusted);
	}

	const jointcal::JointFilter& Filter() const { return m_filter; }

	long long FilterBatches() const { return m_filterBatches; }

	bool RestoreFilter(const jointcal::FilterCheckpoint& snapshot);
	void ReplayMountTiming(bool enabled, bool async = false)
	{
		asyncMountCheck = async;
		m_filter.ReplayMountTiming(enabled);
	}
	void ScheduleMountConsumption(jointcal::MountConsumption consumption) { m_filter.ScheduleMountConsumption(consumption); }
	FilterContinuity GetFilterContinuity() const;
	void RestoreFilterContinuity(const FilterContinuity& continuity);
	void RestoreRetainedSample(const Sample& sample)
	{
		m_samples.push_back(sample);
		++m_progress.pushedSamples;
	}

	bool FilterActive() const { return engine == ContinuousEngine::Filter && m_filter.Trusted() && m_filter.HasCalibration(); }

	bool FilterMountVerified() const { return FilterActive() && (m_mountTrusted || m_filter.SessionConfirmed()); }

	bool TrustedFilterMount(Eigen::AffineCompact3d& mount) const
	{
		if (!FilterMountVerified()) return false;
		const jointcal::State& state = m_filter.Get();
		mount = Eigen::AffineCompact3d::Identity();
		mount.linear() = state.Rx;
		mount.translation() = state.x;
		return mount.matrix().allFinite();
	}

	bool PushSample(const Sample& sample, double referenceTime = NAN, double trackerTime = NAN);
	void InterruptSamples(bool boundary = false);
	void SetPairPolicy(bool guardMotion, bool guardOrigin, bool driverBasis);
	struct ReferenceFrame
	{
		int referenceID = -1, targetID = -1;
		uint32_t referenceEpoch = 0, targetEpoch = 0, basisGeneration = 0, targetRuntimeEpoch = 0;
		bool operator==(const ReferenceFrame&) const = default;
	};
	void SetReferenceFrame(const ReferenceFrame& frame);
	void ResetReferenceFrame();
	void SetReferenceBasis(const spacecal::headlock::Pose& basis, bool confirmedRebase = false, bool discardSamples = false);
	void AdvancePairTime(double time);
	const spacecal::headlock::Pose& ReferenceBasis() const { return m_pairGuard.Basis(); }
	spacecal::headlock::PairState PairStatus() const { return m_pairStatus; }
	const Sample& LastSample() const { return m_samples.back(); }
	void Clear();

	double ReferenceJitter() const;
	double TargetJitter() const;

	bool ComputeOneshot(const bool ignoreOutliers);
	bool ComputeAutomaticOneshot();
	int OneShotProgressPct() const { return m_progress.oneShotProgressPct; }
	bool ApplyAutomaticFilter(bool* lerpOut = nullptr);
	bool ComputeIncremental(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers);

	size_t SampleCount() const { return m_samples.size(); }

	void ShiftSample()
	{
		if (!m_samples.empty()) m_samples.pop_front();
		if (observer) observer->OnShift();
	}

	CalibrationCalc() : m_isValid(false), m_calcCycle(0), enableStaticRecalibration(false) {}

	Eigen::Vector3d m_posOffset;
	double m_axisVariance = 0.0;
	long m_calcCycle;

private:
	bool m_isValid;
	AutomaticProgress m_progress;
	Eigen::AffineCompact3d m_estimatedTransformation = Eigen::AffineCompact3d::Identity();
	bool m_relativePosCalibrated = false;
	bool m_mountTrusted = false;

	Eigen::AffineCompact3d m_refToTargetPose = Eigen::AffineCompact3d::Identity();

	std::deque<Sample> m_samples;
	SolveRejection m_lastRejection = SolveRejection::None;
	std::string m_rejectionDetail;

	jointcal::JointFilter m_filter;
	spacecal::headlock::PairGuard m_pairGuard;
	spacecal::headlock::Pose m_guardMount;
	spacecal::headlock::Pose m_driverBasis;
	ReferenceFrame m_referenceFrame;
	spacecal::headlock::PairState m_pairStatus = spacecal::headlock::PairState::Accept;
	bool m_guardMountSet = false;
	bool m_waitForDriverBasis = false;
	double m_driverBasisDeadline = 0.0;
	double m_lastPairTime = -INFINITY;
	bool m_filterFresh = false;
	bool m_recoveringRebase = false;
	double m_rebaseDeadline = 0.0;
	RebaseProgress m_rebase;
	static constexpr double kRebaseRecoverySeconds = 5.0;
	int m_filterAge = 0;
	int m_filterHeld = 0;
	long long m_filterBatches = 0;
	double m_lastFilterDiagLogTime = -INFINITY;
	double m_lastMountDiagLogTime = -INFINITY;
	double m_lastLoggedJumpScale = 1.0;
	bool m_lastLoggedSoftLock = false;
	bool m_haveLoggedFilterDiag = false;
	bool m_usingFallback = false;
	static constexpr int kFilterConfirmBatches = 8;
	static constexpr int kFilterHoldLimitBatches = 60;
	static constexpr double kFilterHoldMetres = 0.020;
	static constexpr double kFilterHoldRadians = 1.0 * EIGEN_PI / 180.0;
	static constexpr double kQuarantineRecoverySeconds = 2.5;
	static constexpr size_t kQuarantineMinSamples = 15;
	std::optional<QuarantineProgress> m_quarantine;

	enum class FilterOutcome
	{
		Applied,
		Held,
		Unavailable,
	};

	void SeedFilter();
	bool ObserveQuarantineRecovery(const Sample& sample);
	void BeginRebaseRecovery();
	void ClearRebaseRecovery();
	bool RebaseCorrectionIsSafe(const Eigen::AffineCompact3d& calibration, double* movedOut = nullptr, double* turnedOut = nullptr) const;
	bool AdmitSample(Sample sample, double referenceTime, double trackerTime);
	void FeedFilter(const Sample& sample);
	void AnnotateFilterEvent(const jointcal::FilterEvent& event) const;
	void NoteFilterHold(const char* reason, double movedMm, double turnedDeg, double rmsMm);
	void NoteLegacyFallback();
	FilterOutcome ApplyFilter(bool& lerp);

	bool TryJointOneshot();
	bool ComputeOneshotImpl(const bool ignoreOutliers);
	bool ComputeIncrementalImpl(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers);
	bool ComputeLegacyIncremental(bool& lerp, double relPoseMaxError, double threshold, bool ignoreOutliers, bool shouldRapidCorrect);
	void NoteRejection(SolveRejection reason, double value, double other);

	std::vector<bool> DetectOutliers() const;
	Eigen::Vector3d CalibrateRotation(const bool ignoreOutliers, const std::vector<bool>* valids = nullptr) const;
	Eigen::Matrix3d CalibrateFullRotation(const bool ignoreOutliers, const std::vector<bool>* valids = nullptr) const;
	Eigen::Vector3d CalibrateTranslation(const Eigen::Matrix3d& rotation, const std::vector<bool>* valids = nullptr) const;

	Eigen::AffineCompact3d ComputeCalibration(const bool ignoreOutliers, std::vector<bool>* validsOut = nullptr,
	                                          const std::vector<bool>* precomputedValids = nullptr) const;

	double RetargetingErrorRMS(const Eigen::Vector3d& hmdToTargetPos, const Eigen::AffineCompact3d& calibration,
	                           const std::vector<bool>* valids = nullptr) const;
	Eigen::Vector3d ComputeRefToTargetOffset(const Eigen::AffineCompact3d& calibration, const std::vector<bool>* valids = nullptr) const;

	Eigen::Vector4d ComputeAxisVariance() const;

	[[nodiscard]] bool ValidateCalibration(const Eigen::AffineCompact3d& calibration, double* errorOut = nullptr,
	                                       Eigen::Vector3d* posOffsetV = nullptr, const std::vector<bool>* valids = nullptr,
	                                       bool robust = false);
	[[nodiscard]] bool ValidateCalibrationTight(const Eigen::AffineCompact3d& calibration, double* errorOut = nullptr,
	                                            Eigen::Vector3d* posOffsetV = nullptr, const std::vector<bool>* valids = nullptr) const;
	void ComputeInstantOffset();

	Eigen::AffineCompact3d EstimateRefToTargetPose(const Eigen::AffineCompact3d& calibration,
	                                               const std::vector<bool>* valids = nullptr) const;
	bool CalibrateByRelPose(Eigen::AffineCompact3d& out) const;
};
