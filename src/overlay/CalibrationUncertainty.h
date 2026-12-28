#pragma once

#include "CalibrationFilter.h"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace spacecal {

	struct CalibrationUncertainty
	{
		bool valid = false;
		Eigen::Vector3d sigmaRotDeg = Eigen::Vector3d::Zero();
		Eigen::Vector3d sigmaPosMm = Eigen::Vector3d::Zero();
		bool mountVerified = false;
		bool mountChecking = false;
	};

	inline CalibrationUncertainty ComputeCalibrationUncertainty(const jointcal::State& state, const jointcal::Mat12& covariance,
	                                                            const Eigen::Vector3d& headPoint, bool mountVerified, bool mountChecking)
	{
		CalibrationUncertainty out;
		if (!jointcal::Finite(state) || !covariance.allFinite() || !headPoint.allFinite()) return out;

		Eigen::Matrix<double, 3, 6> jac;
		jac.leftCols<3>() = -jointcal::Hat(headPoint);
		jac.rightCols<3>() = Eigen::Matrix3d::Identity();
		const Eigen::Matrix3d posCov = jac * covariance.topLeftCorner<6, 6>() * jac.transpose();

		for (int axis = 0; axis < 3; ++axis) {
			const double rotVar = covariance(axis, axis);
			const double posVar = posCov(axis, axis);
			if (!(rotVar >= 0.0) || !std::isfinite(rotVar) || !(posVar >= 0.0) || !std::isfinite(posVar)) return {};
			out.sigmaRotDeg(axis) = std::sqrt(rotVar) / jointcal::kDeg;
			out.sigmaPosMm(axis) = std::sqrt(posVar) * 1000.0;
		}
		out.valid = true;
		out.mountVerified = mountVerified;
		out.mountChecking = mountChecking;
		return out;
	}

	inline std::string FormatCalibrationUncertainty(const CalibrationUncertainty& uncertainty)
	{
		if (!uncertainty.valid || !uncertainty.sigmaRotDeg.allFinite() || !uncertainty.sigmaPosMm.allFinite()) return {};
		const char* mount = uncertainty.mountVerified   ? "Mount verified"
		                    : uncertainty.mountChecking ? "Mount checking"
		                                                : "Mount unverified";
		char buf[160] = {};
		std::snprintf(buf, sizeof buf, "Uncertainty: %.2f/%.2f/%.2f deg | %.1f/%.1f/%.1f mm | %s",
		              std::clamp(uncertainty.sigmaRotDeg.x(), 0.0, 99.99), std::clamp(uncertainty.sigmaRotDeg.y(), 0.0, 99.99),
		              std::clamp(uncertainty.sigmaRotDeg.z(), 0.0, 99.99), std::clamp(uncertainty.sigmaPosMm.x(), 0.0, 999.9),
		              std::clamp(uncertainty.sigmaPosMm.y(), 0.0, 999.9), std::clamp(uncertainty.sigmaPosMm.z(), 0.0, 999.9), mount);
		return std::string(buf);
	}

}
