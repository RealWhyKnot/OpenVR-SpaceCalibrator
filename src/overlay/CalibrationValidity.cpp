#include "CalibrationCalc.h"
#include "CalibrationMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {
	double MedianValue(std::vector<double>& values)
	{
		if (values.empty()) return 0.0;
		const auto mid = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
		std::nth_element(values.begin(), mid, values.end());
		const double hi = *mid;
		if (values.size() % 2 == 1) return hi;
		return 0.5 * (hi + *std::max_element(values.begin(), mid));
	}

	bool SampleIncluded(size_t index, const Sample& sample, const std::vector<bool>* valids)
	{
		if (!sample.valid) return false;
		if (valids && index < valids->size() && !(*valids)[index]) return false;
		return true;
	}
}

std::vector<bool> CalibrationCalc::DetectOutliers() const
{
	std::vector<bool> valids(m_samples.size(), false);
	Eigen::Matrix3d crossCV = Eigen::Matrix3d::Zero();
	size_t deltaCount = 0;
	const size_t step = m_samples.size() <= 120 ? 1 : 2;
	for (size_t i = 0; i < m_samples.size(); i += step) {
		if (!m_samples[i].valid) continue;
		for (size_t j = 0; j < i; j += step) {
			if (!m_samples[j].valid) continue;
			const auto delta = DeltaRotationSamples(m_samples[i], m_samples[j]);
			if (delta.valid) {
				crossCV.noalias() += delta.ref * delta.target.transpose();
				++deltaCount;
			}
		}
	}

	if (deltaCount == 0) {
		for (size_t i = 0; i < m_samples.size(); ++i)
			valids[i] = m_samples[i].valid;
		return valids;
	}

	Eigen::JacobiSVD<Eigen::Matrix3d> svd(crossCV, Eigen::ComputeFullU | Eigen::ComputeFullV);

	Eigen::Matrix3d flip = Eigen::Matrix3d::Identity();
	if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0) {
		flip(2, 2) = -1.0;
	}

	const Eigen::Matrix3d rot = svd.matrixU() * flip * svd.matrixV().transpose();

	Eigen::Vector4d result = Eigen::Vector4d::Zero();
	for (size_t i = 0; i < m_samples.size(); i++) {
		if (!m_samples[i].valid) continue;
		const Eigen::Matrix3d rotExtTmp = m_samples[i].ref.rot.transpose() * rot * m_samples[i].target.rot;
		result += QuaternionNear(Eigen::Quaterniond(rotExtTmp).normalized(), result);
	}
	if (!(result.norm() > 1e-12)) {
		for (size_t i = 0; i < m_samples.size(); ++i)
			valids[i] = m_samples[i].valid;
		return valids;
	}

	Eigen::Quaterniond quatExt(result(0), result(1), result(2), result(3));
	quatExt.normalize();
	const double threshold = 0.99;

	size_t validTotal = 0;
	size_t keptTotal = 0;
	for (size_t i = 0; i < m_samples.size(); i++) {
		if (!m_samples[i].valid) {
			valids[i] = false;
			continue;
		}
		++validTotal;
		const Eigen::Matrix3d rotExtTmp = m_samples[i].ref.rot.transpose() * rot * m_samples[i].target.rot;
		const Eigen::Quaterniond quatExtTmp = Eigen::Quaterniond(rotExtTmp).normalized();
		const double cosHalfAngle = quatExtTmp.w() * quatExt.w() + quatExtTmp.vec().dot(quatExt.vec());
		valids[i] = std::fabs(cosHalfAngle) >= threshold;
		if (valids[i]) ++keptTotal;
	}
	if (validTotal > 0 && keptTotal * 10 < validTotal * 6) {
		for (size_t i = 0; i < m_samples.size(); ++i)
			valids[i] = m_samples[i].valid;
	}
	return valids;
}

double CalibrationCalc::RetargetingErrorRMS(const Eigen::Vector3d& hmdToTargetPos, const Eigen::AffineCompact3d& calibration,
                                            const std::vector<bool>* valids) const
{
	double errorAccum = 0.0;
	int sampleCount = 0;

	for (size_t i = 0; i < m_samples.size(); ++i) {
		const auto& sample = m_samples[i];
		if (!SampleIncluded(i, sample, valids)) continue;

		const Eigen::Vector3d updatedTrans = calibration * sample.target.trans;
		const Eigen::Vector3d hmdPoseSpace = sample.ref.rot * hmdToTargetPos + sample.ref.trans;

		const double error = (updatedTrans - hmdPoseSpace).squaredNorm();
		errorAccum += error;
		sampleCount++;
	}

	if (sampleCount == 0) return INFINITY;
	return std::sqrt(errorAccum / sampleCount);
}

namespace {
	template <typename F> double PositionJitter(const std::deque<Sample>& samples, const F& position)
	{
		Eigen::Vector3d mean = Eigen::Vector3d::Zero();
		Eigen::Vector3d sumSquares = Eigen::Vector3d::Zero();
		int sampleCount = 0;

		for (auto& sample : samples) {
			if (!sample.valid) continue;

			const Eigen::Vector3d& x = position(sample);
			sampleCount++;
			const Eigen::Vector3d delta = x - mean;
			mean += delta / sampleCount;
			sumSquares += delta.cwiseProduct(x - mean);
		}

		if (sampleCount < 2) return 0.0;

		const Eigen::Vector3d variance = sumSquares / (sampleCount - 1);
		return std::sqrt(variance.cwiseAbs().sum());
	}
}

double CalibrationCalc::ReferenceJitter() const
{
	return PositionJitter(m_samples, [](const Sample& sample) -> const Eigen::Vector3d& { return sample.ref.trans; });
}

double CalibrationCalc::TargetJitter() const
{
	return PositionJitter(m_samples, [](const Sample& sample) -> const Eigen::Vector3d& { return sample.target.trans; });
}

Eigen::Vector3d CalibrationCalc::ComputeRefToTargetOffset(const Eigen::AffineCompact3d& calibration, const std::vector<bool>* valids) const
{
	Eigen::Vector3d accum = Eigen::Vector3d::Zero();
	int sampleCount = 0;

	for (size_t i = 0; i < m_samples.size(); ++i) {
		const auto& sample = m_samples[i];
		if (!SampleIncluded(i, sample, valids)) continue;

		const Eigen::Vector3d updatedTrans = calibration * sample.target.trans;
		const Eigen::Vector3d hmdOriginPos = updatedTrans - sample.ref.trans;
		const Eigen::Vector3d hmdSpace = sample.ref.rot.transpose() * hmdOriginPos;

		accum += hmdSpace;
		sampleCount++;
	}

	if (sampleCount == 0) return Eigen::Vector3d::Zero();
	accum /= sampleCount;
	return accum;
}

Eigen::Vector4d CalibrationCalc::ComputeAxisVariance() const
{
	std::vector<Eigen::Vector4d> points;
	points.reserve(m_samples.size());
	Eigen::Vector4d mean = Eigen::Vector4d::Zero();

	for (auto& sample : m_samples) {
		if (!sample.valid) continue;

		const Eigen::Vector4d point = QuaternionNear(Eigen::Quaterniond(sample.target.rot), mean);
		mean += point;

		points.push_back(point);
	}
	if (points.empty()) return Eigen::Vector4d::Zero();
	mean /= static_cast<double>(points.size());

	Eigen::Matrix4d covMatrix = Eigen::Matrix4d::Zero();

	for (const auto& point : points) {
		const Eigen::Vector4d diff = point - mean;
		covMatrix.noalias() += diff * diff.transpose();
	}
	covMatrix /= static_cast<double>(points.size());

	Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver;
	solver.compute(covMatrix, Eigen::EigenvaluesOnly);

	return solver.eigenvalues();
}

[[nodiscard]] bool CalibrationCalc::ValidateCalibration(const Eigen::AffineCompact3d& calibration, double* error,
                                                        Eigen::Vector3d* posOffsetV, const std::vector<bool>* valids, bool robust)
{
	if (!calibration.matrix().allFinite()) {
		if (error) *error = INFINITY;
		return false;
	}

	if (!valids && !robust) {
		const auto posOffset = ComputeRefToTargetOffset(calibration);
		if (posOffsetV) *posOffsetV = posOffset;
		const double rmsError = RetargetingErrorRMS(posOffset, calibration);
		if (error) *error = rmsError;
		return std::isfinite(rmsError) && rmsError <= 0.1;
	}

	std::array<std::vector<double>, 3> offsets;
	for (auto& axis : offsets)
		axis.reserve(m_samples.size());
	std::vector<Eigen::Vector3d> perSample;
	perSample.reserve(m_samples.size());
	auto collect = [&](const std::vector<bool>* mask) {
		for (auto& axis : offsets)
			axis.clear();
		perSample.clear();
		for (size_t i = 0; i < m_samples.size(); ++i) {
			const auto& sample = m_samples[i];
			if (!SampleIncluded(i, sample, mask)) continue;
			const Eigen::Vector3d updatedTrans = calibration * sample.target.trans;
			const Eigen::Vector3d hmdSpace = sample.ref.rot.transpose() * (updatedTrans - sample.ref.trans);
			if (!hmdSpace.allFinite()) continue;
			perSample.push_back(hmdSpace);
			for (int a = 0; a < 3; ++a)
				offsets[static_cast<size_t>(a)].push_back(hmdSpace(a));
		}
	};
	const std::vector<bool>* activeMask = (valids && valids->size() == m_samples.size()) ? valids : nullptr;
	collect(activeMask);
	if (perSample.empty() && activeMask) collect(nullptr);
	if (perSample.empty()) {
		if (error) *error = INFINITY;
		return false;
	}

	Eigen::Vector3d posOffset;
	for (int a = 0; a < 3; ++a)
		posOffset(a) = MedianValue(offsets[static_cast<size_t>(a)]);
	if (posOffsetV) *posOffsetV = posOffset;

	std::vector<double> norms;
	norms.reserve(perSample.size());
	for (const auto& hmdSpace : perSample)
		norms.push_back((hmdSpace - posOffset).norm());

	const size_t trim = norms.size() >= 5 ? std::max<size_t>(1, norms.size() / 10) : 0;
	const size_t keep = norms.size() - trim;
	if (trim > 0) {
		std::nth_element(norms.begin(), norms.begin() + static_cast<std::ptrdiff_t>(keep), norms.end());
	}
	double sumSq = 0.0;
	for (size_t i = 0; i < keep; ++i)
		sumSq += norms[i] * norms[i];
	const double rmsError = std::sqrt(sumSq / static_cast<double>(keep));
	if (error) *error = rmsError;
	return std::isfinite(rmsError) && rmsError <= 0.1;
}

[[nodiscard]] bool CalibrationCalc::ValidateCalibrationTight(const Eigen::AffineCompact3d& calibration, double* error,
                                                             Eigen::Vector3d* posOffsetV, const std::vector<bool>* valids) const
{
	if (!calibration.matrix().allFinite()) {
		if (error) *error = INFINITY;
		return false;
	}

	std::array<std::vector<double>, 3> offsets;
	for (auto& axis : offsets)
		axis.reserve(m_samples.size());
	std::vector<Eigen::Vector3d> perSampleOffset;
	perSampleOffset.reserve(m_samples.size());
	std::vector<Eigen::Matrix3d> perSampleRot;
	perSampleRot.reserve(m_samples.size());
	Eigen::Vector4d meanExtQuat = Eigen::Vector4d::Zero();
	for (size_t i = 0; i < m_samples.size(); ++i) {
		const auto& sample = m_samples[i];
		if (!SampleIncluded(i, sample, valids)) continue;
		const Eigen::Vector3d updatedTrans = calibration * sample.target.trans;
		const Eigen::Vector3d hmdSpace = sample.ref.rot.transpose() * (updatedTrans - sample.ref.trans);
		const Eigen::Matrix3d extRot = sample.ref.rot.transpose() * calibration.linear() * sample.target.rot;
		if (!hmdSpace.allFinite() || !extRot.allFinite()) continue;
		perSampleOffset.push_back(hmdSpace);
		perSampleRot.push_back(extRot);
		meanExtQuat += QuaternionNear(Eigen::Quaterniond(extRot).normalized(), meanExtQuat);
		for (int a = 0; a < 3; ++a)
			offsets[static_cast<size_t>(a)].push_back(hmdSpace(a));
	}
	if (perSampleOffset.size() < 8 || !(meanExtQuat.norm() > 1e-12)) {
		if (error) *error = INFINITY;
		return false;
	}

	Eigen::Vector3d posOffset;
	for (int a = 0; a < 3; ++a)
		posOffset(a) = MedianValue(offsets[static_cast<size_t>(a)]);
	if (posOffsetV) *posOffsetV = posOffset;

	const Eigen::Quaterniond avgQ = Eigen::Quaterniond(meanExtQuat(0), meanExtQuat(1), meanExtQuat(2), meanExtQuat(3)).normalized();
	const Eigen::Matrix3d avgExtRot = avgQ.toRotationMatrix();

	std::vector<double> posErrors;
	std::vector<double> rotErrors;
	posErrors.reserve(perSampleOffset.size());
	rotErrors.reserve(perSampleRot.size());
	for (size_t i = 0; i < perSampleOffset.size(); ++i) {
		posErrors.push_back((perSampleOffset[i] - posOffset).norm());
		rotErrors.push_back(AngleFromRotationMatrix3(avgExtRot.transpose() * perSampleRot[i]));
	}

	auto trimmedRms = [](std::vector<double>& values) {
		const size_t keep = std::max<size_t>(1, values.size() - values.size() / 10);
		if (keep < values.size()) {
			std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(keep), values.end());
		}
		double sumSq = 0.0;
		for (size_t i = 0; i < keep; ++i)
			sumSq += values[i] * values[i];
		return std::sqrt(sumSq / static_cast<double>(keep));
	};

	const double trimmedPosRms = trimmedRms(posErrors);
	const double trimmedRotRms = trimmedRms(rotErrors);
	if (error) *error = trimmedPosRms;

	constexpr double kMaxTightPosRms = 0.015;
	constexpr double kMaxTightRotRms = 2.5 * EIGEN_PI / 180.0;
	return std::isfinite(trimmedPosRms) && std::isfinite(trimmedRotRms) && trimmedPosRms <= kMaxTightPosRms &&
	       trimmedRotRms <= kMaxTightRotRms;
}
