#pragma once

#include <Eigen/Geometry>
#include <deque>
#include <openvr.h>

struct Pose
{
	Eigen::Matrix3d rot;
	Eigen::Vector3d trans;

	Pose() {}
	Pose(const Eigen::AffineCompact3d& transform)
	{
		rot = transform.linear();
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
	double angVelRad = 0.0;
	double linVelMps = 0.0;
	Sample() : valid(false), timestamp(0) {}
	Sample(Pose ref, Pose target, double timestamp) : ref(ref), target(target), valid(true), timestamp(timestamp) {}
};

struct RigidCalibrationFit
{
	Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
	Eigen::AffineCompact3d mount = Eigen::AffineCompact3d::Identity();
	double score = INFINITY;
};

RigidCalibrationFit FitRigidCalibration(const std::deque<Sample>& samples);
