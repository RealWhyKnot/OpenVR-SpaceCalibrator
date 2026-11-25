#pragma once

#include "CalibrationFilter.h"

#include <Eigen/Dense>
#include <openvr.h>
#include <vector>
#include <deque>
#include <iostream>

struct Pose
{
	Eigen::Matrix3d rot;
	Eigen::Vector3d trans;

	Pose() {}
	Pose(const Eigen::AffineCompact3d& transform)
	{
		rot = transform.rotation();
		trans = transform.translation();
	}

	Pose(vr::HmdMatrix34_t hmdMatrix)
	{
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				rot(i, j) = hmdMatrix.m[i][j];
			}
		}
		trans = Eigen::Vector3d(hmdMatrix.m[0][3], hmdMatrix.m[1][3], hmdMatrix.m[2][3]);
	}
	Pose(vr::HmdQuaternion_t rot, const double* trans)
	{
		this->rot = Eigen::Matrix3d(Eigen::Quaterniond(rot.w, rot.x, rot.y, rot.z));
		this->trans = Eigen::Vector3d(trans[0], trans[1], trans[2]);
	}
	Pose(double x, double y, double z) : trans(Eigen::Vector3d(x, y, z)) {}

	Eigen::Matrix4d ToAffine() const
	{
		Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();

		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				matrix(i, j) = rot(i, j);
			}
			matrix(i, 3) = trans(i);
		}

		return matrix;
	}
};

struct Sample
{
	Pose ref, target;
	bool valid;
	double timestamp;
	Sample() : valid(false), timestamp(0) {}
	Sample(Pose ref, Pose target, double timestamp) : valid(true), ref(ref), target(target), timestamp(timestamp) {}
};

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
	virtual void OnSample(const Sample& sample) = 0;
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

	bool enableStaticRecalibration;
	bool lockRelativePosition = false;
	bool solveTilt = true;
	ContinuousEngine engine = ContinuousEngine::Legacy;
	bool asyncMountCheck = false;
	CalibrationObserver* observer = nullptr;

	SolveState GetSolveState() const { return {m_isValid, m_estimatedTransformation, m_axisVariance}; }

	void SetSolveState(const SolveState& state)
	{
		m_isValid = state.valid;
		m_estimatedTransformation = state.transformation;
		m_axisVariance = state.axisVariance;
	}

	const std::deque<Sample>& Samples() const { return m_samples; }

	const Eigen::AffineCompact3d Transformation() const { return m_estimatedTransformation; }

	const Eigen::Vector3d EulerRotation() const
	{
		auto rot = m_estimatedTransformation.rotation();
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

	SolveRejection LastRejection() const { return m_lastRejection; }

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

	bool FilterActive() const { return engine == ContinuousEngine::Filter && m_filter.Trusted() && m_filter.HasCalibration(); }

	bool TrustedFilterMount(Eigen::AffineCompact3d& mount) const
	{
		if (!FilterActive()) return false;
		const jointcal::State& state = m_filter.Get();
		mount = Eigen::AffineCompact3d::Identity();
		mount.linear() = state.Rx;
		mount.translation() = state.x;
		return mount.matrix().allFinite();
	}

	void PushSample(const Sample& sample);
	void Clear();

	double ReferenceJitter() const;
	double TargetJitter() const;

	bool ComputeOneshot(const bool ignoreOutliers);
	bool ComputeIncremental(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers);

	size_t SampleCount() const { return m_samples.size(); }

	void ShiftSample()
	{
		if (!m_samples.empty()) m_samples.pop_front();
		if (observer) observer->OnShift();
	}

	CalibrationCalc() : m_isValid(false), m_calcCycle(0), enableStaticRecalibration(true) {}

	// Debug fields
	Eigen::Vector3d m_posOffset;
	double m_axisVariance = 0.0;
	long m_calcCycle;

private:
	bool m_isValid;
	Eigen::AffineCompact3d m_estimatedTransformation = Eigen::AffineCompact3d::Identity();
	bool m_relativePosCalibrated = false;
	bool m_mountTrusted = false;

	/*
	 * This affine transform estimates the pose of the target within the reference device's local pose space.
	 * That is to say, it's given by transforming the target world pose by the inverse reference pose.
	 */
	Eigen::AffineCompact3d m_refToTargetPose = Eigen::AffineCompact3d::Identity();

	std::deque<Sample> m_samples;
	SolveRejection m_lastRejection = SolveRejection::None;

	jointcal::JointFilter m_filter;
	bool m_filterFresh = false;
	int m_filterAge = 0;
	int m_filterHeld = 0;
	long long m_filterBatches = 0;
	static constexpr int kFilterConfirmBatches = 8;
	static constexpr int kFilterHoldLimitBatches = 60;
	static constexpr double kFilterHoldMetres = 0.020;
	static constexpr double kFilterHoldRadians = 1.0 * EIGEN_PI / 180.0;

	enum class FilterOutcome
	{
		Applied,
		Held,
		Unavailable,
	};

	void SeedFilter();
	void FeedFilter(const Sample& sample);
	void AnnotateFilterEvent(const jointcal::FilterEvent& event) const;
	FilterOutcome ApplyFilter(bool& lerp);

	bool TryJointOneshot();
	bool ComputeOneshotImpl(const bool ignoreOutliers);
	bool ComputeIncrementalImpl(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers);
	void NoteRejection(SolveRejection reason, double value, double other);

	std::vector<bool> DetectOutliers() const;
	Eigen::Vector3d CalibrateRotation(const bool ignoreOutliers) const;
	Eigen::Matrix3d CalibrateFullRotation(const bool ignoreOutliers) const;
	Eigen::Vector3d CalibrateTranslation(const Eigen::Matrix3d& rotation) const;

	Eigen::AffineCompact3d ComputeCalibration(const bool ignoreOutliers) const;

	double RetargetingErrorRMS(const Eigen::Vector3d& hmdToTargetPos, const Eigen::AffineCompact3d& calibration) const;
	Eigen::Vector3d ComputeRefToTargetOffset(const Eigen::AffineCompact3d& calibration) const;

	Eigen::Vector4d ComputeAxisVariance() const;

	[[nodiscard]] bool ValidateCalibration(const Eigen::AffineCompact3d& calibration, double* errorOut = nullptr,
	                                       Eigen::Vector3d* posOffsetV = nullptr);
	void ComputeInstantOffset();

	Eigen::AffineCompact3d EstimateRefToTargetPose(const Eigen::AffineCompact3d& calibration) const;
	bool CalibrateByRelPose(Eigen::AffineCompact3d& out) const;
};