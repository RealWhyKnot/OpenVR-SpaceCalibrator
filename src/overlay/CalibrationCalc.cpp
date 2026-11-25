#include "CalibrationCalc.h"
#include "Calibration.h"
#include "CalibrationJoint.h"
#include "CalibrationMath.h"
#include "CalibrationMetrics.h"
#include "Protocol.h"

const double CalibrationCalc::AxisVarianceThreshold = 0.001;

void CalibrationCalc::PushSample(const Sample& sample)
{
	m_samples.push_back(sample);
	if (engine == ContinuousEngine::Filter && sample.valid) FeedFilter(sample);
	if (observer) observer->OnSample(sample);
}

void CalibrationCalc::Clear()
{
	m_estimatedTransformation.setIdentity();
	m_isValid = false;
	m_samples.clear();
	m_axisVariance = 0.0;
	m_refToTargetPose = Eigen::AffineCompact3d::Identity();
	m_relativePosCalibrated = false;
	m_mountTrusted = false;
	m_lastRejection = SolveRejection::None;
	SeedFilter();
	if (observer) observer->OnClear();
}

void CalibrationCalc::SeedFilter()
{
	m_filter.Reset();
	m_filterFresh = false;
	m_filterAge = 0;
	m_filterHeld = 0;
	m_filter.cfg.lockRelative = lockRelativePosition;
	if (m_relativePosCalibrated) {
		m_filter.SetMountPrior(m_refToTargetPose.linear(), m_refToTargetPose.translation(), m_mountTrusted);
	}
	else {
		m_filter.SetMountPrior(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), false);
	}
}

void CalibrationCalc::FeedFilter(const Sample& sample)
{
	jointcal::Sample js;
	js.R = sample.ref.rot;
	js.p = sample.ref.trans;
	js.Q = sample.target.rot;
	js.q = sample.target.trans;
	js.t = sample.timestamp;
	m_filter.cfg.lockRelative = lockRelativePosition;
	m_filter.cfg.asyncCheck = asyncMountCheck;
	if (!m_filter.Push(js)) return;
	m_filterFresh = true;
	++m_filterBatches;
	const jointcal::FilterEvent event = m_filter.LastEvent();
	if (event.kind == jointcal::FilterEvent::Start || event.kind == jointcal::FilterEvent::Jump) {
		m_filterAge = 0;
	}
	else if (m_filterAge < kFilterConfirmBatches) {
		++m_filterAge;
	}
	AnnotateFilterEvent(event);
}

void CalibrationCalc::AnnotateFilterEvent(const jointcal::FilterEvent& event) const
{
	char line[160];
	switch (event.kind) {
		case jointcal::FilterEvent::Start:
			snprintf(line, sizeof line, "Filter started (mount %s)", m_filter.Trusted() ? "from profile" : "unverified");
			break;
		case jointcal::FilterEvent::Jump:
			snprintf(line, sizeof line, "Filter detected a calibration jump over %d batches (score %.1f) and restarted", event.window,
			         event.stat);
			break;
		case jointcal::FilterEvent::MountReplace:
			snprintf(line, sizeof line, "Filter replaced the mount estimate (Wald %.0f over %d samples)", event.stat, event.window);
			break;
		case jointcal::FilterEvent::MountConfirm:
			snprintf(line, sizeof line, "Filter confirmed the mount estimate (Wald %.1f over %d samples)", event.stat, event.window);
			break;
		default: return;
	}
	Metrics::WriteLogAnnotation(line);
}

CalibrationCalc::FilterOutcome CalibrationCalc::ApplyFilter(bool& lerp)
{
	if (!FilterActive()) return FilterOutcome::Unavailable;
	if (!m_filterFresh) return FilterOutcome::Held;
	m_filterFresh = false;
	if (!m_filter.LastBatchOk()) return FilterOutcome::Unavailable;

	const jointcal::State& state = m_filter.Get();
	Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
	calibration.linear() = state.Rc;
	calibration.translation() = state.tc;
	Eigen::AffineCompact3d relative = Eigen::AffineCompact3d::Identity();
	relative.linear() = state.Rx;
	relative.translation() = state.x;
	if (!calibration.matrix().allFinite() || !relative.matrix().allFinite()) return FilterOutcome::Unavailable;

	if (m_isValid && m_filterAge < kFilterConfirmBatches) {
		const double moved = (calibration.translation() - m_estimatedTransformation.translation()).norm();
		const double turned = Eigen::AngleAxisd(calibration.linear() * m_estimatedTransformation.linear().transpose()).angle();
		if (moved > kFilterHoldMetres || turned > kFilterHoldRadians) {
			if (++m_filterHeld <= kFilterHoldLimitBatches) return FilterOutcome::Held;
			return FilterOutcome::Unavailable;
		}
	}

	double error = INFINITY;
	Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
	if (!ValidateCalibration(calibration, &error, &posOffset)) return FilterOutcome::Unavailable;
	Metrics::posOffset_rawComputed.Push(posOffset * 1000);
	Metrics::error_rawComputed.Push(error * 1000);

	m_filterHeld = 0;
	lerp = m_isValid;
	m_isValid = true;
	m_estimatedTransformation = calibration;
	m_refToTargetPose = relative;
	m_relativePosCalibrated = true;
	Metrics::calibrationApplied.Push(Metrics::AppliedSolve::Filter);
	return FilterOutcome::Applied;
}

bool CalibrationCalc::ComputeOneshot(const bool ignoreOutliers)
{
	const bool returned = ComputeOneshotImpl(ignoreOutliers);
	if (observer) observer->OnSolve(*this, SolveCall{false, 0.0, 0.0, ignoreOutliers}, returned, false);
	return returned;
}

bool CalibrationCalc::ComputeIncremental(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers)
{
	const bool returned = ComputeIncrementalImpl(lerp, threshold, relPoseMaxError, ignoreOutliers);
	if (returned) m_lastRejection = SolveRejection::None;
	if (observer) observer->OnSolve(*this, SolveCall{true, threshold, relPoseMaxError, ignoreOutliers}, returned, lerp);
	return returned;
}

void CalibrationCalc::NoteRejection(SolveRejection reason, double value, double other)
{
	if (reason == m_lastRejection) return;
	m_lastRejection = reason;

	char line[200];
	switch (reason) {
		case SolveRejection::LowRotation:
			snprintf(line, sizeof line, "Rejected solve: not enough rotation in the samples (axis variance %.5f)", value);
			break;
		case SolveRejection::FailedValidation:
			snprintf(line, sizeof line, "Rejected solve: error too high (%.2f mm)", value * 1000.0);
			break;
		case SolveRejection::NoisierThanCurrent:
			snprintf(line, sizeof line,
			         "Rejected solve: new result doesn't beat the current one by the recalibration threshold (%.2f mm vs %.2f mm)",
			         value * 1000.0, other * 1000.0);
			break;
		default: return;
	}
	Metrics::WriteLogAnnotation(line);
}

namespace {
	class StreamingLeastSquares3
	{
	public:
		StreamingLeastSquares3() : block_(kHeaderRows + kBlockRows, 4), qr_(kHeaderRows + kBlockRows, 4) { block_.setZero(); }

		void AddRows(const Eigen::Matrix3d& coefficients, const Eigen::Vector3d& constants)
		{
			block_.block<3, 3>(kHeaderRows + used_, 0) = coefficients;
			block_.block<3, 1>(kHeaderRows + used_, 3) = constants;
			used_ += 3;
			if (used_ == kBlockRows) Fold();
		}

		Eigen::Vector3d Solve()
		{
			Fold();
			const Eigen::Matrix3d r = block_.topLeftCorner<3, 3>().triangularView<Eigen::Upper>();
			const Eigen::Vector3d c = block_.block<3, 1>(0, 3);
			return Eigen::JacobiSVD<Eigen::Matrix3d>(r, Eigen::ComputeFullU | Eigen::ComputeFullV).solve(c);
		}

	private:
		static constexpr int kHeaderRows = 4;
		static constexpr int kBlockRows = 384;

		void Fold()
		{
			if (used_ == 0) return;
			qr_.compute(block_);
			block_.topRows<kHeaderRows>() = qr_.matrixQR().topRows<kHeaderRows>().triangularView<Eigen::Upper>();
			block_.bottomRows(kBlockRows).setZero();
			used_ = 0;
		}

		Eigen::Matrix<double, Eigen::Dynamic, 4> block_;
		Eigen::HouseholderQR<Eigen::Matrix<double, Eigen::Dynamic, 4>> qr_;
		int used_ = 0;
	};

	struct TranslationTerms
	{
		Eigen::Matrix3d refInverse, targetInverse;
		Eigen::Vector3d refOffset, targetOffset;
	};
}

Eigen::Vector3d CalibrationCalc::CalibrateRotation(const bool ignoreOutliers) const
{
	std::vector<bool> valids;
	if (ignoreOutliers) valids = DetectOutliers();

	// Kabsch algorithm
	Eigen::Vector2d refCentroid(0, 0), targetCentroid(0, 0);
	Eigen::Matrix2d crossCV = Eigen::Matrix2d::Zero();
	double count = 0.0;

	for (size_t i = 0; i < m_samples.size(); i++) {
		for (size_t j = 0; j < i; j++) {
			if (ignoreOutliers && (!valids[i] || !valids[j])) {
				continue;
			}
			const auto delta = DeltaRotationSamples(m_samples[i], m_samples[j]);
			if (!delta.valid) continue;

			const Eigen::Vector2d ref(delta.ref[0], delta.ref[2]);
			const Eigen::Vector2d target(delta.target[0], delta.target[2]);
			count += 1.0;
			const Eigen::Vector2d refStep = ref - refCentroid;
			refCentroid += refStep / count;
			targetCentroid += (target - targetCentroid) / count;
			crossCV += refStep * (target - targetCentroid).transpose();
		}
	}

	// Singular Value Decomposition (SVD)
	Eigen::JacobiSVD<Eigen::Matrix2d> svd(crossCV, Eigen::ComputeFullU | Eigen::ComputeFullV);

	// Calculate 2D rotation matrix
	Eigen::Matrix2d flip = Eigen::Matrix2d::Identity();
	if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) flip(1, 1) = -1;
	Eigen::Matrix2d rot = svd.matrixV() * flip * svd.matrixU().transpose();

	// Calculate yaw angle in radians
	double yaw = std::atan2(rot(1, 0), rot(0, 0));

	// Convert to degrees
	Eigen::Vector3d euler(0.0, yaw * 180.0 / EIGEN_PI, 0.0);

	return euler;
}

Eigen::Matrix3d CalibrationCalc::CalibrateFullRotation(const bool ignoreOutliers) const
{
	std::vector<bool> valids;
	if (ignoreOutliers) valids = DetectOutliers();

	Eigen::Matrix3d crossCV = Eigen::Matrix3d::Zero();
	for (size_t i = 0; i < m_samples.size(); i++) {
		for (size_t j = 0; j < i; j++) {
			if (ignoreOutliers && (!valids[i] || !valids[j])) {
				continue;
			}
			const auto delta = DeltaRotationSamples(m_samples[i], m_samples[j]);
			if (!delta.valid) continue;
			crossCV += delta.target * delta.ref.transpose();
		}
	}

	const Eigen::JacobiSVD<Eigen::Matrix3d> svd(crossCV, Eigen::ComputeFullU | Eigen::ComputeFullV);
	Eigen::Matrix3d flip = Eigen::Matrix3d::Identity();
	if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) flip(2, 2) = -1;
	return svd.matrixV() * flip * svd.matrixU().transpose();
}

Eigen::Vector3d CalibrationCalc::CalibrateTranslation(const Eigen::Matrix3d& rotation) const
{
	std::vector<TranslationTerms> terms;
	terms.reserve(m_samples.size());
	for (const Sample& sample : m_samples) {
		const Eigen::Vector3d targetTrans = rotation * sample.target.trans;
		const Eigen::Matrix3d refInverse = sample.ref.rot.transpose();
		const Eigen::Matrix3d targetInverse = (rotation * sample.target.rot).transpose();
		const Eigen::Vector3d offset = sample.ref.trans - targetTrans;
		terms.push_back({refInverse, targetInverse, refInverse * offset, targetInverse * offset});
	}

	StreamingLeastSquares3 solver;
	for (size_t i = 0; i < terms.size(); i++) {
		for (size_t j = 0; j < i; j++) {
			solver.AddRows(terms[j].refInverse - terms[i].refInverse, terms[j].refOffset - terms[i].refOffset);
			solver.AddRows(terms[j].targetInverse - terms[i].targetInverse, terms[j].targetOffset - terms[i].targetOffset);
		}
	}

	return solver.Solve();
}

Eigen::AffineCompact3d CalibrationCalc::ComputeCalibration(const bool ignoreOutliers) const
{
	Eigen::Matrix3d rotationMat =
	    solveTilt ? CalibrateFullRotation(ignoreOutliers) : quaternionRotateMatrix(VRRotationQuat(CalibrateRotation(ignoreOutliers)));
	Eigen::Vector3d translation = CalibrateTranslation(rotationMat);

	Eigen::AffineCompact3d rot(rotationMat);
	Eigen::Translation3d trans(translation);

	return trans * rot;
}

// Given:
//   R - the reference pose (in reference world space)
//   T - the target pose (in target world space)
//   C - the true calibration (target world -> reference world)
// We assume that there is some "static target pose" S s.t.:
// R * S = C * T (we'll call this the static target pose)
// To compute S:
// S = R^-1 * C * T
// To compute C:
// R * S * T^-1 = C

namespace {
	class PoseAverager
	{
	private:
		Eigen::Matrix<double, 4, Eigen::Dynamic> quatAvg;
		Eigen::Vector3d accum = Eigen::Vector3d::Zero();
		int i = 0;

	public:
		PoseAverager(size_t n_samples) { quatAvg.resize(4, n_samples); }

		template <typename P> void Push(const P& pose)
		{
			const Eigen::Quaterniond rot(pose.rotation());
			quatAvg.col(i++) = Eigen::Vector4d(rot.w(), rot.x(), rot.y(), rot.z());
			accum += pose.translation();
		}

		Eigen::AffineCompact3d Average()
		{
			// https://stackoverflow.com/a/27410865/36723
			auto quatT = quatAvg.transpose();
			Eigen::Matrix4d quatMul = quatAvg * quatT;
			Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver;
			solver.compute(quatMul);

			Eigen::Vector4d quatAvgV = solver.eigenvectors().col(3).real().normalized();
			Eigen::Quaterniond avgQ(quatAvgV(0), quatAvgV(1), quatAvgV(2), quatAvgV(3));
			avgQ.normalize();

			Eigen::AffineCompact3d pose(avgQ);
			pose.pretranslate(accum * (1.0 / i));

			return pose;
		}

		template <typename XS, typename F> static Eigen::AffineCompact3d AverageFor(const XS& samples, const F& poseProvider)
		{
			int sampleCount = 0;

			for (auto& sample : samples) {
				if (!sample.valid) continue;

				sampleCount++;
			}

			PoseAverager accum(sampleCount);

			for (auto& sample : samples) {
				if (!sample.valid) continue;
				auto pose = poseProvider(sample);
				accum.Push(pose);
			}

			return accum.Average();
		}
	};
}

// S = R^-1 * C * T
Eigen::AffineCompact3d CalibrationCalc::EstimateRefToTargetPose(const Eigen::AffineCompact3d& calibration) const
{
	return PoseAverager::AverageFor(m_samples, [&](const auto& sample) {
		return Eigen::Affine3d(sample.ref.ToAffine().inverse() * calibration * sample.target.ToAffine());
	});
}

/*
 * This calibration routine attempts to use the estimated refToTargetPose to derive the
 * playspace calibration based on the relative position of reference and target device.
 * This computation can be performed even when the devices are not moving.
 */
bool CalibrationCalc::CalibrateByRelPose(Eigen::AffineCompact3d& out) const
{
	// R * S * T^-1 = C
	out = PoseAverager::AverageFor(m_samples, [&](const auto& sample) {
		return Eigen::AffineCompact3d(sample.ref.ToAffine() * m_refToTargetPose * sample.target.ToAffine().inverse());
	});

	return true;
}

bool CalibrationCalc::TryJointOneshot()
{
	if (!solveTilt || m_samples.size() < 8) return false;

	std::vector<jointcal::Sample> jsamples;
	jsamples.reserve(m_samples.size());
	for (const Sample& sample : m_samples) {
		if (!sample.valid) continue;
		jointcal::Sample js;
		js.R = sample.ref.rot;
		js.p = sample.ref.trans;
		js.Q = sample.target.rot;
		js.q = sample.target.trans;
		js.t = sample.timestamp;
		jsamples.push_back(js);
	}
	if (jsamples.size() < 8) return false;

	const double axisVariance = ComputeAxisVariance()(1);
	if (!std::isfinite(axisVariance)) return false;

	const jointcal::SolveResult res = jointcal::JointSolve(jsamples);
	if (!res.ok || !jointcal::WellDetermined(jsamples.cbegin(), jsamples.cend(), 1, res)) return false;

	Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
	calibration.linear() = res.state.Rc;
	calibration.translation() = res.state.tc;
	if (!calibration.matrix().allFinite()) return false;
	if (!ValidateCalibration(calibration)) return false;

	Eigen::AffineCompact3d relative = Eigen::AffineCompact3d::Identity();
	relative.linear() = res.state.Rx;
	relative.translation() = res.state.x;

	m_estimatedTransformation = calibration;
	m_refToTargetPose = relative;
	m_relativePosCalibrated = true;
	m_axisVariance = axisVariance;
	m_isValid = true;
	return true;
}

bool CalibrationCalc::ComputeOneshotImpl(const bool ignoreOutliers)
{
	if (TryJointOneshot()) return true;

	auto calibration = ComputeCalibration(ignoreOutliers);

	bool valid = ValidateCalibration(calibration);

	if (valid) {
		m_estimatedTransformation = calibration;
		m_isValid = true;
		return true;
	}
	else {
		CalCtx.Log("Not updating: Low-quality calibration result\n");
		return false;
	}
}

void CalibrationCalc::ComputeInstantOffset()
{
	const auto& latestSample = m_samples.back();

	const auto updatedPose = ApplyTransform(latestSample.target, m_estimatedTransformation);

	// Now move the transform from world to HMD space
	const auto hmdOriginPos = updatedPose.trans - latestSample.ref.trans;
	const auto hmdSpace = latestSample.ref.rot.inverse() * hmdOriginPos;

	Metrics::posOffset_lastSample.Push(hmdSpace * 1000);
}

bool CalibrationCalc::ComputeIncrementalImpl(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers)
{
	Metrics::RecordTimestamp();

	if (engine == ContinuousEngine::Filter) {
		const FilterOutcome outcome = ApplyFilter(lerp);
		if (outcome == FilterOutcome::Applied) return true;
		if (outcome == FilterOutcome::Held) return false;
	}

	double priorCalibrationError = INFINITY;
	Eigen::Vector3d priorPosOffset;
	if (m_isValid && ValidateCalibration(m_estimatedTransformation, &priorCalibrationError, &priorPosOffset)) {
		Metrics::posOffset_currentCal.Push(priorPosOffset * 1000);
		Metrics::error_currentCal.Push(priorCalibrationError * 1000);
	}

	if (lockRelativePosition) {
		Eigen::AffineCompact3d byRelPose;
		double relPoseError = INFINITY;
		Eigen::Vector3d relPosOffset;
		if (CalibrateByRelPose(byRelPose) && ValidateCalibration(byRelPose, &relPoseError, &relPosOffset)) {
			Metrics::posOffset_byRelPose.Push(relPosOffset * 1000);
			Metrics::error_byRelPose.Push(relPoseError * 1000);

			if (relPoseError * threshold < priorCalibrationError) {
				lerp = m_isValid;
				m_isValid = true;
				m_estimatedTransformation = byRelPose;
				Metrics::calibrationApplied.Push(Metrics::AppliedSolve::Lock);
				return true;
			}
		}
	}

	double newError = INFINITY;
	bool newCalibrationValid = false;
	Eigen::AffineCompact3d byRelPose;
	Eigen::AffineCompact3d calibration;
	bool usingRelPose = false;
	double relPoseError = INFINITY;
	bool shouldRapidCorrect = true;

	if (enableStaticRecalibration && CalibrateByRelPose(byRelPose)) {
		Eigen::Vector3d relPosOffset;
		if (ValidateCalibration(byRelPose, &relPoseError, &relPosOffset)) {
			Metrics::posOffset_byRelPose.Push(relPosOffset * 1000);
			Metrics::error_byRelPose.Push(relPoseError * 1000);

			if (relPoseError < 0.010 || m_relativePosCalibrated && relPoseError < 0.025) {
				if (relPoseError * threshold < priorCalibrationError && relPoseError <= relPoseMaxError) {
					newCalibrationValid = true;
					usingRelPose = true;
					newError = relPoseError;
					calibration = byRelPose;
				}
				else {
					shouldRapidCorrect = false;
				}
			}
		}
	}

	double newVariance = 0;
	SolveRejection rejection = SolveRejection::None;
	double rejectedValue = 0.0;
	if (!newCalibrationValid) {
		calibration = ComputeCalibration(ignoreOutliers);

		newVariance = ComputeAxisVariance()(1);
		Metrics::axisIndependence.Push(newVariance);

		if (newVariance < AxisVarianceThreshold && (m_axisVariance <= 0.0 || newVariance < m_axisVariance)) {
			newCalibrationValid = false;
			shouldRapidCorrect = false;
			rejection = SolveRejection::LowRotation;
			rejectedValue = newVariance;
		}
		else {
			newCalibrationValid = ValidateCalibration(calibration, &newError, &m_posOffset);
			Metrics::posOffset_rawComputed.Push(m_posOffset * 1000);
			Metrics::error_rawComputed.Push(newError * 1000);
			if (!newCalibrationValid) {
				rejection = SolveRejection::FailedValidation;
				rejectedValue = newError;
			}
		}

		if (m_isValid) {
			if (priorCalibrationError < newError * threshold) {
				// If we have a more noisy calibration than before, avoid updating.
				newCalibrationValid = false;
				shouldRapidCorrect = false;
				if (rejection == SolveRejection::None) {
					rejection = SolveRejection::NoisierThanCurrent;
					rejectedValue = newError;
				}
			}
		}

		ComputeInstantOffset();
	}

	// Now, can we use the relative pose to perform a rapid correction?
	if (!newCalibrationValid && shouldRapidCorrect) {
		double existingPoseErrorUsingRelPosition = RetargetingErrorRMS(m_refToTargetPose.translation(), m_estimatedTransformation);
		Metrics::error_currentCalRelPose.Push(existingPoseErrorUsingRelPosition * 1000);
		if (relPoseError * threshold < existingPoseErrorUsingRelPosition || newCalibrationValid && relPoseError < newError) {
			newCalibrationValid = true;
			usingRelPose = true;
			newError = relPoseError;
			calibration = byRelPose;
		}
	}

	if (newCalibrationValid) {
		lerp = m_isValid;
		m_relativePosCalibrated = m_relativePosCalibrated || newError < 0.005;
		if (!m_isValid) {
			CalCtx.Log("Applying initial transformation...");
		}
		else if (m_relativePosCalibrated) {
			CalCtx.Log("Applying updated transformation...");
		}
		else {
			CalCtx.Log("Applying temporary transformation...");
		}

		m_isValid = true;
		m_estimatedTransformation = calibration;

		if (!usingRelPose) {
			m_axisVariance = newVariance;
			m_refToTargetPose = EstimateRefToTargetPose(m_estimatedTransformation);
		}

		Metrics::calibrationApplied.Push(usingRelPose ? Metrics::AppliedSolve::Static : Metrics::AppliedSolve::Full);

		return true;
	}
	else {
		NoteRejection(rejection, rejectedValue, priorCalibrationError);
		return false;
	}
}
