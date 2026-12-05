#include <iostream>

#include "Calibration.h"
#include "CalibrationCalc.h"
#include "CalibrationJoint.h"
#include "CalibrationMetrics.h"
#include "calibration_scenario.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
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

	constexpr double kRadToDeg = 180.0 / EIGEN_PI;

	struct Dataset
	{
		Eigen::AffineCompact3d calibration;
		Eigen::AffineCompact3d mount;
		std::vector<::Sample> samples;
	};

	Dataset MakeDataset(int count, unsigned seed, double noiseRotDeg, double noiseTrans, double outlierFraction)
	{
		Dataset d;
		d.calibration = Eigen::Translation3d(0.5, 0.2, -1.0) * Eigen::AngleAxisd(0.55, Eigen::Vector3d(0.3, 1.0, -0.2).normalized());
		d.mount = Eigen::Translation3d(0.03, -0.05, 0.08) * Eigen::AngleAxisd(0.4, Eigen::Vector3d(1, 1, 0).normalized());
		std::mt19937 rng(seed);
		std::mt19937 noiseRng(seed + 1);
		std::uniform_real_distribution<double> unit(-1.0, 1.0);
		std::normal_distribution<double> gauss(0.0, 1.0);
		d.samples.reserve(static_cast<std::size_t>(count));
		for (int i = 0; i < count; ++i) {
			const Eigen::AffineCompact3d ref =
			    Eigen::Translation3d(unit(rng), 1.5 + 0.3 * unit(rng), unit(rng)) * Eigen::AffineCompact3d(RandomRotation(rng));
			Eigen::AffineCompact3d target = d.calibration.inverse() * ref * d.mount;
			Eigen::Matrix3d targetRot = target.linear();
			Eigen::Vector3d targetTrans = target.translation();
			if (noiseRotDeg > 0.0) {
				const Eigen::Vector3d w(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng));
				targetRot = jointcal::Exp(w * (noiseRotDeg * jointcal::kDeg)) * targetRot;
			}
			if (noiseTrans > 0.0) targetTrans += noiseTrans * Eigen::Vector3d(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng));
			if (outlierFraction > 0.0 && (unit(rng) * 0.5 + 0.5) < outlierFraction) {
				const Eigen::Vector3d spin = Eigen::Vector3d(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng)).normalized();
				const Eigen::Vector3d shove = Eigen::Vector3d(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng)).normalized();
				targetRot = jointcal::Exp(spin * ((10.0 + 30.0 * (unit(rng) * 0.5 + 0.5)) * jointcal::kDeg)) * targetRot;
				targetTrans += shove * (0.1 + 0.3 * (unit(rng) * 0.5 + 0.5));
			}
			Pose targetPose;
			targetPose.rot = targetRot;
			targetPose.trans = targetTrans;
			d.samples.emplace_back(Pose(ref), targetPose, i * 0.01);
		}
		return d;
	}

	std::vector<jointcal::Sample> ToJoint(const std::vector<::Sample>& samples)
	{
		std::vector<jointcal::Sample> out;
		out.reserve(samples.size());
		for (const ::Sample& s : samples) {
			jointcal::Sample js;
			js.R = s.ref.rot;
			js.p = s.ref.trans;
			js.Q = s.target.rot;
			js.q = s.target.trans;
			js.t = s.timestamp;
			out.push_back(js);
		}
		return out;
	}

	double RotErrorDeg(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
	{
		return jointcal::Log(a * b.transpose()).norm() * kRadToDeg;
	}

	double RelErr(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b)
	{
		return (a - b).norm() / std::max(b.norm(), 1e-12);
	}

	jointcal::Vec6 StackedResidual(const jointcal::Sample& s, const jointcal::State& st)
	{
		jointcal::Vec3 er = jointcal::Vec3::Zero(), et = jointcal::Vec3::Zero();
		jointcal::Residual(s, st, er, et);
		jointcal::Vec6 r = jointcal::Vec6::Zero();
		r.head<3>() = er;
		r.tail<3>() = et;
		return r;
	}

	void TestJacobianAndGradient()
	{
		const Dataset d = MakeDataset(40, 5, 0.0, 0.0, 0.0);
		const std::vector<jointcal::Sample> js = ToJoint(d.samples);
		jointcal::State truth;
		truth.Rc = d.calibration.linear();
		truth.tc = d.calibration.translation();
		truth.Rx = d.mount.linear();
		truth.x = d.mount.translation();

		const double h = 1e-6;
		double worstJac = 0.0;
		for (const jointcal::Sample& s : js) {
			jointcal::Mat6x12 Jfd = jointcal::Mat6x12::Zero();
			for (int k = 0; k < 12; ++k) {
				jointcal::Vec12 e = jointcal::Vec12::Zero();
				e(k) = h;
				jointcal::State plus = truth, minus = truth;
				jointcal::Retract(plus, e);
				jointcal::Retract(minus, -e);
				Jfd.col(k) = (StackedResidual(s, plus) - StackedResidual(s, minus)) / (2.0 * h);
			}
			jointcal::Mat12 H = jointcal::Mat12::Zero();
			jointcal::Vec12 g = jointcal::Vec12::Zero();
			jointcal::Weights w;
			jointcal::AddSample(s, truth, w, 1.0, H, g);
			const jointcal::Mat12 Hfd = Jfd.transpose() * Jfd;
			worstJac = std::max(worstJac, RelErr(H, Hfd));
			CHECK(g.norm() < 1e-9);
		}
		std::printf("  worst relative Hessian error vs finite differences %.3g\n", worstJac);
		CHECK(worstJac < 1e-9);

		jointcal::State off = truth;
		off.tc += jointcal::Vec3(0.013, -0.02, 0.007);
		off.x += jointcal::Vec3(-0.004, 0.011, 0.009);
		jointcal::Weights w;
		jointcal::Mat12 H = jointcal::Mat12::Zero();
		jointcal::Vec12 g = jointcal::Vec12::Zero();
		jointcal::Accumulate(js.begin(), js.end(), 1, off, w, H, g);
		jointcal::Vec12 gfd = jointcal::Vec12::Zero();
		for (int k = 0; k < 12; ++k) {
			jointcal::Vec12 e = jointcal::Vec12::Zero();
			e(k) = h;
			jointcal::State plus = off, minus = off;
			jointcal::Retract(plus, e);
			jointcal::Retract(minus, -e);
			gfd(k) = (jointcal::Cost(js.begin(), js.end(), 1, plus, w) - jointcal::Cost(js.begin(), js.end(), 1, minus, w)) / (2.0 * h);
		}
		const double gradErr = RelErr(g, gfd);
		std::printf("  relative gradient error vs finite differences %.3g\n", gradErr);
		CHECK(gradErr < 1e-9);
		CHECK(g.segment<3>(0).norm() > 0.0);
		CHECK(g.segment<3>(3).norm() > 0.0);
		CHECK(g.segment<3>(6).norm() > 0.0);
		CHECK(g.segment<3>(9).norm() > 0.0);
	}

	void CheckRecovery(const jointcal::SolveResult& r, const Dataset& d, double rotTolDeg, double transTol, const char* name)
	{
		CHECK(r.ok);
		const double cRot = RotErrorDeg(r.state.Rc, d.calibration.linear());
		const double cTrans = (r.state.tc - d.calibration.translation()).norm();
		const double xRot = RotErrorDeg(r.state.Rx, d.mount.linear());
		const double xTrans = (r.state.x - d.mount.translation()).norm();
		std::printf("  %s: C %.5g deg %.5g mm, X %.5g deg %.5g mm\n", name, cRot, cTrans * 1000.0, xRot, xTrans * 1000.0);
		CHECK(cRot < rotTolDeg);
		CHECK(xRot < rotTolDeg);
		CHECK(cTrans < transTol);
		CHECK(xTrans < transTol);
	}

	void TestCleanRecovery()
	{
		const Dataset d = MakeDataset(200, 11, 0.0, 0.0, 0.0);
		CheckRecovery(jointcal::JointSolve(ToJoint(d.samples)), d, 0.01, 0.0002, "clean");
		const Dataset n = MakeDataset(300, 12, 0.1, 0.0005, 0.0);
		CheckRecovery(jointcal::JointSolve(ToJoint(n.samples)), n, 0.01, 0.0002, "noisy");
	}

	void TestOutlierRecovery()
	{
		const Dataset d = MakeDataset(400, 21, 0.1, 0.0005, 0.10);
		CheckRecovery(jointcal::JointSolve(ToJoint(d.samples)), d, 0.05, 0.0005, "10% outliers");
	}

	void TestGuards()
	{
		const Dataset d = MakeDataset(60, 31, 0.0, 0.0, 0.0);
		std::vector<jointcal::Sample> js = ToJoint(d.samples);

		std::vector<jointcal::Sample> few(js.begin(), js.begin() + 7);
		CHECK(!jointcal::JointSolve(few).ok);
		std::vector<jointcal::Sample> eight(js.begin(), js.begin() + 8);
		CHECK(jointcal::JointSolve(eight).ok);
		CHECK(!jointcal::JointSolve(std::vector<jointcal::Sample>()).ok);

		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		{
			std::vector<jointcal::Sample> bad = js;
			bad[10].p.y() = nan;
			CHECK(!jointcal::JointSolve(bad).ok);
		}
		{
			std::vector<jointcal::Sample> bad = js;
			bad[20].q.x() = inf;
			CHECK(!jointcal::JointSolve(bad).ok);
		}
		{
			std::vector<jointcal::Sample> bad = js;
			bad[30].R(1, 1) = nan;
			CHECK(!jointcal::JointSolve(bad).ok);
		}
		{
			std::vector<jointcal::Sample> bad = js;
			bad[40].Q(0, 2) = -inf;
			CHECK(!jointcal::JointSolve(bad).ok);
		}
		{
			std::vector<jointcal::Sample> bad = js;
			bad[5].t = nan;
			CHECK(!jointcal::JointSolve(bad).ok);
		}
		{
			std::vector<jointcal::Sample> still(20);
			for (std::size_t i = 0; i < still.size(); ++i) {
				still[i].p = jointcal::Vec3(0.1, 1.6, -0.2);
				still[i].q = jointcal::Vec3(0.3, 0.4, 0.5);
			}
			CHECK(!jointcal::JointSolve(still).ok);
		}
		{
			std::vector<jointcal::Sample> zero(20);
			for (jointcal::Sample& s : zero) {
				s.R = jointcal::Mat3::Zero();
				s.Q = jointcal::Mat3::Zero();
			}
			const jointcal::SolveResult r = jointcal::JointSolve(zero);
			CHECK(!r.ok);
		}
		{
			std::vector<jointcal::Sample> single(40);
			const Eigen::Matrix3d rot = Eigen::Matrix3d(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()));
			for (std::size_t i = 0; i < single.size(); ++i) {
				single[i].R = Eigen::Matrix3d(Eigen::AngleAxisd(0.02 * static_cast<double>(i), Eigen::Vector3d::UnitY()));
				single[i].Q = rot * single[i].R;
			}
			CHECK(!jointcal::JointSolve(single).ok);
		}
	}

	void CheckFiniteState(const CalibrationCalc& calc)
	{
		CHECK(calc.Transformation().matrix().allFinite());
		CHECK(calc.RelativeTransformation().matrix().allFinite());
		CHECK(std::isfinite(calc.m_axisVariance));
	}

	void TestOneshotClean()
	{
		const Dataset d = MakeDataset(150, 41, 0.0, 0.0, 0.0);
		CalibrationCalc calc;
		PushAll(calc, d.samples);
		CHECK(calc.ComputeOneshot(false));
		CHECK(calc.isValid());
		CHECK(calc.isRelativeTransformationCalibrated());
		CHECK(calc.m_axisVariance > 0.0);
		const double cRot = RotErrorDeg(calc.Transformation().linear(), d.calibration.linear());
		const double cTrans = (calc.Transformation().translation() - d.calibration.translation()).norm();
		const double xRot = RotErrorDeg(calc.RelativeTransformation().linear(), d.mount.linear());
		const double xTrans = (calc.RelativeTransformation().translation() - d.mount.translation()).norm();
		std::printf("  oneshot clean: C %.5g deg %.5g mm, X %.5g deg %.5g mm\n", cRot, cTrans * 1000.0, xRot, xTrans * 1000.0);
		CHECK(cRot < 0.01);
		CHECK(cTrans < 0.0002);
		CHECK(xRot < 0.01);
		CHECK(xTrans < 0.0002);
		CheckFiniteState(calc);
	}

	void TestOneshotOutliers()
	{
		const Dataset d = MakeDataset(400, 51, 0.1, 0.0005, 0.10);
		for (const bool ignoreOutliers : {false, true}) {
			CalibrationCalc calc;
			PushAll(calc, d.samples);
			CHECK(calc.ComputeOneshot(ignoreOutliers));
			const double cRot = RotErrorDeg(calc.Transformation().linear(), d.calibration.linear());
			const double cTrans = (calc.Transformation().translation() - d.calibration.translation()).norm();
			const double xRot = RotErrorDeg(calc.RelativeTransformation().linear(), d.mount.linear());
			const double xTrans = (calc.RelativeTransformation().translation() - d.mount.translation()).norm();
			std::printf("  oneshot outliers (ignore=%d): C %.5g deg %.5g mm, X %.5g deg %.5g mm\n", (int)ignoreOutliers, cRot,
			            cTrans * 1000.0, xRot, xTrans * 1000.0);
			CHECK(cRot < 0.05);
			CHECK(cTrans < 0.0005);
			CHECK(xRot < 0.05);
			CHECK(xTrans < 0.0005);
			CHECK(calc.isRelativeTransformationCalibrated());
		}
	}

	void TestOneshotWithoutTiltStaysYawOnly()
	{
		const Scenario s = MakeScenario(120, 61);
		CalibrationCalc calc;
		calc.solveTilt = false;
		PushAll(calc, s.samples);
		CHECK(calc.ComputeOneshot(false));
		const Eigen::Matrix3d rot = calc.Transformation().linear();
		CHECK(std::abs(rot(0, 1)) < 1e-12);
		CHECK(std::abs(rot(1, 0)) < 1e-12);
		CHECK(std::abs(rot(1, 2)) < 1e-12);
		CHECK(std::abs(rot(2, 1)) < 1e-12);
		CHECK(std::abs(rot(1, 1) - 1.0) < 1e-12);
		const Eigen::Vector3d euler = calc.EulerRotation();
		CHECK(std::abs(euler(0)) < 1e-9);
		CHECK(std::abs(euler(2)) < 1e-9);
		CHECK(!calc.isRelativeTransformationCalibrated());
		CHECK(calc.RelativeTransformation().matrix().isApprox(Eigen::AffineCompact3d::Identity().matrix()));
		CheckFiniteState(calc);
	}

	void TestOneshotFallsBackCleanly()
	{
		{
			CalibrationCalc calc;
			for (int i = 0; i < 20; ++i)
				calc.PushSample(::Sample(Pose(Eigen::AffineCompact3d(Eigen::Translation3d(0.1, 1.6, -0.2))),
				                         Pose(Eigen::AffineCompact3d(Eigen::Translation3d(0.3, 0.4, 0.5))), i * 0.01));
			const bool accepted = calc.ComputeOneshot(false);
			std::printf("  stationary samples: accepted=%d\n", (int)accepted);
			CHECK(!calc.isRelativeTransformationCalibrated());
			CheckFiniteState(calc);
		}
		{
			const Dataset d = MakeDataset(5, 71, 0.0, 0.0, 0.0);
			CalibrationCalc calc;
			PushAll(calc, d.samples);
			calc.ComputeOneshot(false);
			CHECK(!calc.isRelativeTransformationCalibrated());
			CheckFiniteState(calc);
		}
		{
			const Dataset d = MakeDataset(60, 81, 0.0, 0.0, 0.0);
			std::vector<::Sample> bad = d.samples;
			bad[10].target.trans.x() = std::numeric_limits<double>::quiet_NaN();
			CalibrationCalc calc;
			PushAll(calc, bad);
			const bool accepted = calc.ComputeOneshot(false);
			CHECK(!accepted);
			CHECK(!calc.isValid());
			CHECK(!calc.isRelativeTransformationCalibrated());
			CheckFiniteState(calc);
		}
	}

	enum class Motion
	{
		Head,
		YawOnly,
		PitchOnly,
		SingleAxis,
		TranslationOnly,
	};

	const char* MotionName(Motion m)
	{
		switch (m) {
			case Motion::Head: return "head";
			case Motion::YawOnly: return "yaw only";
			case Motion::PitchOnly: return "pitch only";
			case Motion::SingleAxis: return "single tilted axis";
			case Motion::TranslationOnly: return "translation only";
		}
		return "?";
	}

	Dataset MakeMotionDataset(Motion motion, int count, unsigned seed, const Eigen::AffineCompact3d& mount, double wobbleDeg = 0.0)
	{
		Dataset d;
		d.calibration = Eigen::Translation3d(0.5, 0.2, -1.0) * Eigen::AngleAxisd(31.0 * jointcal::kDeg, Eigen::Vector3d::UnitY());
		d.mount = mount;
		std::mt19937 rng(seed);
		std::mt19937 noiseRng(seed + 1);
		std::uniform_real_distribution<double> unit(-1.0, 1.0);
		std::normal_distribution<double> gauss(0.0, 1.0);
		const Eigen::Vector3d tilted = Eigen::Vector3d(0.3, 1.0, 0.4).normalized();
		const Eigen::Matrix3d facing = Eigen::Matrix3d(Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitY()));
		for (int i = 0; i < count; ++i) {
			const double phase = 0.05 * i;
			const double yaw = 46.0 * jointcal::kDeg * std::sin(0.37 * phase + 0.4 * unit(rng));
			const double pitch = 14.0 * jointcal::kDeg * std::sin(0.53 * phase + 1.1 + 0.4 * unit(rng));
			Eigen::Matrix3d rot = facing;
			switch (motion) {
				case Motion::Head:
					rot = facing * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX());
					break;
				case Motion::YawOnly: rot = facing * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()); break;
				case Motion::PitchOnly: rot = facing * Eigen::AngleAxisd(3.0 * pitch, Eigen::Vector3d::UnitX()); break;
				case Motion::SingleAxis: rot = facing * Eigen::AngleAxisd(yaw, tilted); break;
				case Motion::TranslationOnly: break;
			}
			if (wobbleDeg > 0.0) rot = rot * jointcal::Exp(Eigen::Vector3d(unit(rng), unit(rng), unit(rng)) * (wobbleDeg * jointcal::kDeg));
			const Eigen::Vector3d pos(0.3 * std::sin(0.21 * phase) + 0.05 * unit(rng), 1.6 + 0.05 * std::sin(0.43 * phase),
			                          0.3 * std::cos(0.17 * phase) + 0.05 * unit(rng));
			Eigen::AffineCompact3d ref = Eigen::AffineCompact3d::Identity();
			ref.linear() = rot;
			ref.translation() = pos;
			const Eigen::AffineCompact3d target = d.calibration.inverse() * ref * d.mount;
			Pose targetPose;
			targetPose.rot = jointcal::Exp(Eigen::Vector3d(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng)) * (0.15 * jointcal::kDeg)) *
			                 target.linear();
			targetPose.trans = target.translation() + 1.5e-3 * Eigen::Vector3d(gauss(noiseRng), gauss(noiseRng), gauss(noiseRng));
			d.samples.emplace_back(Pose(ref), targetPose, i * 0.05);
		}
		return d;
	}

	Eigen::AffineCompact3d OffsetMount(double metres)
	{
		return Eigen::AffineCompact3d(Eigen::Translation3d(Eigen::Vector3d(0.3, 0.5, -0.8).normalized() * metres));
	}

	double MappedErrorMm(const Eigen::AffineCompact3d& est, const Dataset& d)
	{
		double worst = 0.0;
		for (const ::Sample& s : d.samples) {
			const Eigen::Vector3d truth = d.calibration * s.target.trans;
			worst = std::max(worst, (est * s.target.trans - truth).norm());
		}
		return worst * 1000.0;
	}

	void TestDegenerateMotionRejected()
	{
		int solvedAnyway = 0;
		for (const Motion motion : {Motion::YawOnly, Motion::PitchOnly, Motion::SingleAxis, Motion::TranslationOnly}) {
			for (const double wobble : {0.0, 0.5, 1.0}) {
				for (const double offset : {0.0, 0.06}) {
					const Dataset d = MakeMotionDataset(motion, 250, 301 + static_cast<unsigned>(motion), OffsetMount(offset), wobble);
					const std::vector<jointcal::Sample> js = ToJoint(d.samples);
					const jointcal::SolveResult r = jointcal::JointSolve(js);
					const double spread = jointcal::MountSpread(js.begin(), js.end(), 1, r);
					const bool observable = jointcal::WellDetermined(js.begin(), js.end(), 1, r);
					const double jointErr = r.ok ? (r.state.x - d.mount.translation()).norm() * 1000.0 : 0.0;
					if (r.ok) ++solvedAnyway;
					CalibrationCalc calc;
					PushAll(calc, d.samples);
					const bool accepted = calc.ComputeOneshot(false);
					std::printf("  %s, %.1f deg wobble, %.0f cm mount: joint ok=%d (mount %.1f mm off) spread %.3g, oneshot accepted=%d "
					            "relative=%d\n",
					            MotionName(motion), wobble, offset * 100.0, (int)r.ok, jointErr, spread, (int)accepted,
					            (int)calc.isRelativeTransformationCalibrated());
					CHECK(!observable);
					CHECK(!calc.isRelativeTransformationCalibrated());
					CheckFiniteState(calc);
				}
			}
		}
		CHECK(solvedAnyway > 0);
	}

	void TestRealisticHeadMotionAccepted()
	{
		for (const double offset : {0.0, 0.015, 0.03, 0.06, 0.10}) {
			for (const int count : {100, 250, 500}) {
				const Dataset d = MakeMotionDataset(Motion::Head, count, 401 + static_cast<unsigned>(count), OffsetMount(offset));
				const std::vector<jointcal::Sample> js = ToJoint(d.samples);
				const jointcal::SolveResult r = jointcal::JointSolve(js);
				CHECK(r.ok);
				const double spread = jointcal::MountSpread(js.begin(), js.end(), 1, r);
				CHECK(spread <= 1.0);
				CalibrationCalc calc;
				PushAll(calc, d.samples);
				CHECK(calc.ComputeOneshot(false));
				CHECK(calc.isRelativeTransformationCalibrated());
				const double mapped = MappedErrorMm(calc.Transformation(), d);
				const double mountErr = (calc.RelativeTransformation().translation() - d.mount.translation()).norm() * 1000.0;
				const double mountRot = RotErrorDeg(calc.RelativeTransformation().linear(), d.mount.linear());
				std::printf(
				    "  head motion, %.1f cm mount, %d samples: spread %.3g, worst mapped error %.2f mm, mount off %.2f mm / %.3f deg\n",
				    offset * 100.0, count, spread, mapped, mountErr, mountRot);
				CHECK(mapped < 6.0);
				CHECK(mountErr < 6.0);
				CHECK(mountRot < 1.0);
			}
		}
	}

	void TestWellDeterminedGuards()
	{
		const Dataset d = MakeMotionDataset(Motion::Head, 120, 501, OffsetMount(0.03));
		const std::vector<jointcal::Sample> js = ToJoint(d.samples);
		jointcal::SolveResult r = jointcal::JointSolve(js);
		CHECK(r.ok);
		CHECK(jointcal::WellDetermined(js.begin(), js.end(), 1, r));
		CHECK(!jointcal::WellDetermined(js.begin(), js.begin() + 7, 1, r));
		CHECK(!jointcal::WellDetermined(js.begin(), js.end(), 0, r));
		jointcal::SolveResult failed = r;
		failed.ok = false;
		CHECK(!jointcal::WellDetermined(js.begin(), js.end(), 1, failed));
		jointcal::SolveResult nan = r;
		nan.state.x.x() = std::numeric_limits<double>::quiet_NaN();
		CHECK(!jointcal::WellDetermined(js.begin(), js.end(), 1, nan));
		jointcal::SolveResult noisy = r;
		noisy.sigT = 0.05;
		noisy.sigR = 5.0 * jointcal::kDeg;
		CHECK(!jointcal::WellDetermined(js.begin(), js.end(), 1, noisy));
	}

	void TestGlobalInit360DegreeTurnWithOutliers()
	{
		const jointcal::Mat3 trueRc =
		    (Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitX())).toRotationMatrix();
		const jointcal::Vec3 trueTc(0.6, -0.25, 0.9);
		const jointcal::Mat3 trueRx = Eigen::AngleAxisd(2.2, Eigen::Vector3d(0.4, -0.7, 0.5).normalized()).toRotationMatrix();
		const jointcal::Vec3 trueX(0.04, -0.09, 0.12);

		for (double outlierFrac : {0.0, 0.15}) {
			std::mt19937 rng(outlierFrac > 0.0 ? 702 : 701);
			std::normal_distribution<double> gauss(0.0, 1.0);
			std::uniform_real_distribution<double> uni(0.0, 1.0);
			std::vector<jointcal::Sample> samples;
			constexpr int N = 180;
			samples.reserve(N);
			for (int i = 0; i < N; ++i) {
				const double yaw = 2.0 * EIGEN_PI * static_cast<double>(i) / static_cast<double>(N);
				const double pitch = 0.45 * std::sin(2.0 * yaw);
				const double roll = 0.25 * std::cos(3.0 * yaw);
				jointcal::Sample s;
				s.R = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
				       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ()))
				          .toRotationMatrix();
				s.p = jointcal::Vec3(0.4 * std::cos(yaw), 1.6 + 0.1 * std::sin(2.0 * yaw), 0.4 * std::sin(yaw));
				s.Q = trueRc.transpose() * s.R * trueRx;
				s.q = trueRc.transpose() * (s.R * trueX + s.p - trueTc);
				s.t = i * 0.05;
				if (outlierFrac > 0.0 && uni(rng) < outlierFrac) {
					const Eigen::Vector3d axis(gauss(rng), gauss(rng), gauss(rng));
					s.Q = jointcal::Exp(axis.normalized() * 0.8) * s.Q;
					s.q += jointcal::Vec3(2.0, -1.5, 1.8);
				}
				samples.push_back(s);
			}
			jointcal::State initState;
			CHECK(jointcal::GlobalInit(samples.begin(), samples.end(), 1, initState));
			const double initErrDeg = RotErrorDeg(initState.Rc, trueRc);
			CHECK(initErrDeg < 2.0);
			const jointcal::SolveResult r = jointcal::JointSolve(samples);
			CHECK(r.ok);
			CHECK(RotErrorDeg(r.state.Rc, trueRc) < 0.1);
			CHECK((r.state.tc - trueTc).norm() < 0.002);
			CHECK(RotErrorDeg(r.state.Rx, trueRx) < 0.1);
			CHECK((r.state.x - trueX).norm() < 0.002);
		}
	}

	void TestAddSampleBlockUpdateExactness()
	{
		const Dataset d = MakeDataset(30, 777, 0.15, 0.002, 0.0);
		const std::vector<jointcal::Sample> js = ToJoint(d.samples);
		jointcal::State st;
		st.Rc = jointcal::Exp(jointcal::Vec3(0.03, -0.04, 0.02)) * d.calibration.linear();
		st.tc = d.calibration.translation() + jointcal::Vec3(0.015, -0.02, 0.01);
		st.Rx = d.mount.linear() * jointcal::Exp(jointcal::Vec3(-0.02, 0.03, -0.01));
		st.x = d.mount.translation() + jointcal::Vec3(-0.008, 0.012, -0.005);

		jointcal::Weights w;
		w.sigR = 0.003;
		w.sigT = 0.002;
		w.scaleR = 0.7;
		w.scaleT = 0.4;
		w.huberK = jointcal::kDefaultHuberK;

		const double nan = std::numeric_limits<double>::quiet_NaN();
		const std::pair<double, double> vels[] = {{0.0, 0.0}, {3.5, 1.2}, {-2.0, nan}, {50.0, 25.0}};
		for (const auto& [angVel, linVel] : vels) {
			jointcal::Mat12 Hblock = jointcal::Mat12::Zero();
			jointcal::Vec12 gblock = jointcal::Vec12::Zero();
			jointcal::Mat12 Hdense = jointcal::Mat12::Zero();
			jointcal::Vec12 gdense = jointcal::Vec12::Zero();
			double costBlock = 0.0, costDense = 0.0;
			for (std::size_t i = 0; i < js.size(); ++i) {
				jointcal::Sample s = js[i];
				s.angVelRad = angVel;
				s.linVelMps = linVel;
				const double mult = 1.0 + static_cast<double>(i % 3);
				costBlock += jointcal::AddSample(s, st, w, mult, Hblock, gblock);

				const jointcal::Mat3 Rt = s.R.transpose();
				const jointcal::Mat3 RcQ = st.Rc * s.Q;
				const jointcal::Mat3 E = st.Rx.transpose() * Rt * RcQ;
				const jointcal::Vec3 er = jointcal::Log(E);
				const jointcal::Vec3 u = st.Rc * s.q;
				const jointcal::Vec3 et = Rt * (u + st.tc - s.p) - st.x;
				double sigR = w.sigR, sigT = w.sigT;
				jointcal::EffectiveSigmas(s, w, sigR, sigT);
				const double nr = er.norm() / sigR, nt = et.norm() / sigT;
				const double wr = mult * w.scaleR * jointcal::HuberWeight(nr, w.huberK) / (sigR * sigR);
				const double wt = mult * w.scaleT * jointcal::HuberWeight(nt, w.huberK) / (sigT * sigT);
				jointcal::Mat3x12 Jr = jointcal::Mat3x12::Zero(), Jt = jointcal::Mat3x12::Zero();
				Jr.block<3, 3>(0, 0) = RcQ.transpose();
				Jr.block<3, 3>(0, 6) = -E.transpose();
				Jt.block<3, 3>(0, 0) = -Rt * jointcal::Hat(u);
				Jt.block<3, 3>(0, 3) = Rt;
				Jt.block<3, 3>(0, 9) = -jointcal::Mat3::Identity();
				Hdense.noalias() += wr * Jr.transpose() * Jr + wt * Jt.transpose() * Jt;
				gdense.noalias() += wr * Jr.transpose() * er + wt * Jt.transpose() * et;
				costDense += mult * (w.scaleR * jointcal::HuberRho(nr, w.huberK) + w.scaleT * jointcal::HuberRho(nt, w.huberK));
			}
			CHECK(Hblock.allFinite() && gblock.allFinite() && std::isfinite(costBlock));
			CHECK((Hblock - Hdense).cwiseAbs().maxCoeff() < 1e-9);
			CHECK((gblock - gdense).cwiseAbs().maxCoeff() < 1e-9);
			CHECK(std::fabs(costBlock - costDense) < 1e-9);
			CHECK((Hblock - Hblock.transpose()).cwiseAbs().maxCoeff() < 1e-9);
		}

		std::vector<jointcal::Sample> velJs = js;
		for (jointcal::Sample& s : velJs) {
			s.angVelRad = 2.5;
			s.linVelMps = 0.8;
		}
		jointcal::Weights wQuad = w;
		wQuad.huberK = 0.0;
		jointcal::Mat12 H = jointcal::Mat12::Zero();
		jointcal::Vec12 g = jointcal::Vec12::Zero();
		jointcal::Accumulate(velJs.begin(), velJs.end(), 1, st, wQuad, H, g);
		jointcal::Vec12 gfd = jointcal::Vec12::Zero();
		const double h = 1e-6;
		for (int k = 0; k < 12; ++k) {
			jointcal::Vec12 e = jointcal::Vec12::Zero();
			e(k) = h;
			jointcal::State plus = st, minus = st;
			jointcal::Retract(plus, e);
			jointcal::Retract(minus, -e);
			gfd(k) =
			    (jointcal::Cost(velJs.begin(), velJs.end(), 1, plus, wQuad) - jointcal::Cost(velJs.begin(), velJs.end(), 1, minus, wQuad)) /
			    (2.0 * h);
		}
		CHECK(RelErr(g, gfd) < 1e-8);
	}

}

int main()
{
	Metrics::enableLogs = false;

	TestJacobianAndGradient();
	TestCleanRecovery();
	TestOutlierRecovery();
	TestGuards();
	TestOneshotClean();
	TestOneshotOutliers();
	TestOneshotWithoutTiltStaysYawOnly();
	TestOneshotFallsBackCleanly();
	TestDegenerateMotionRejected();
	TestRealisticHeadMotionAccepted();
	TestWellDeterminedGuards();
	TestGlobalInit360DegreeTurnWithOutliers();
	TestAddSampleBlockUpdateExactness();

	if (failures == 0) {
		std::printf("joint_solver_tests: all tests passed\n");
		return 0;
	}
	std::printf("joint_solver_tests: %d failure(s)\n", failures);
	return 1;
}
