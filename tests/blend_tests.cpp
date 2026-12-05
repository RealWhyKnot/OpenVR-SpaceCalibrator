#include "Logging.h"
#include "Protocol.h"
#include "ServerTrackedDeviceProvider.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr double kPoseInterval = 0.004;
	double blendTime = 0.0;

	double BlendTestClock()
	{
		return blendTime;
	}

	ServerTrackedDeviceProvider g_provider(BlendTestClock);

	constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

	vr::DriverPose_t TrackerPose()
	{
		vr::DriverPose_t p;
		std::memset(&p, 0, sizeof p);
		p.poseIsValid = true;
		p.deviceIsConnected = true;
		p.result = vr::TrackingResult_Running_OK;
		p.qWorldFromDriverRotation = {1, 0, 0, 0};
		p.qDriverFromHeadRotation = {1, 0, 0, 0};
		p.qRotation = {std::cos(0.15), 0.0, std::sin(0.15), 0.0};
		p.vecPosition[0] = 0.2;
		p.vecPosition[1] = 1.1;
		p.vecPosition[2] = -0.3;
		return p;
	}

	protocol::SetDeviceTransform Calibration(uint32_t id, double x, bool lerp)
	{
		protocol::SetDeviceTransform t(id, true, vr::HmdVector3d_t{x, -0.03, 0.4},
		                               vr::HmdQuaternion_t{std::cos(0.35), 0.0, std::sin(0.35), 0.0}, 1.0);
		t.lerp = lerp;
		return t;
	}

	protocol::AlignmentSpeedParams OverlayDefaultAlignment()
	{
		const double deg = 3.14159265358979323846 / 180.0;
		protocol::AlignmentSpeedParams p{};
		p.thr_rot_tiny = 0.25 * deg;
		p.thr_rot_small = 0.5 * deg;
		p.thr_rot_large = 5.0 * deg;
		p.thr_trans_tiny = 0.5 / 1000.0;
		p.thr_trans_small = 1.0 / 1000.0;
		p.thr_trans_large = 20.0 / 1000.0;
		p.align_speed_tiny = 0.85;
		p.align_speed_small = 1.0;
		p.align_speed_large = 2.0;
		return p;
	}

	bool Finite(const vr::DriverPose_t& p)
	{
		bool ok = std::isfinite(p.qWorldFromDriverRotation.w) && std::isfinite(p.qWorldFromDriverRotation.x) &&
		          std::isfinite(p.qWorldFromDriverRotation.y) && std::isfinite(p.qWorldFromDriverRotation.z);
		for (int i = 0; i < 3; ++i) {
			ok = ok && std::isfinite(p.vecWorldFromDriverTranslation[i]) && std::isfinite(p.vecPosition[i]);
		}
		return ok;
	}

	vr::DriverPose_t Update(uint32_t id)
	{
		vr::DriverPose_t pose = TrackerPose();
		blendTime += kPoseInterval;
		g_provider.HandleDevicePoseUpdated(id, pose);
		return pose;
	}

	void TestFiniteCalibrationGivesFinitePoses()
	{
		g_provider.SetDeviceTransform(Calibration(5, 0.12, false));
		CHECK(Finite(Update(5)));
		g_provider.SetDeviceTransform(Calibration(5, 0.25, true));
		for (int i = 0; i < 20; ++i) {
			CHECK(Finite(Update(5)));
		}
	}

	void TestNonFiniteCalibrationIsIgnored()
	{
		g_provider.SetDeviceTransform(Calibration(6, 0.12, false));
		Update(6);
		protocol::SetDeviceTransform bad = Calibration(6, kNaN, true);
		bad.rotation = {kNaN, kNaN, kNaN, kNaN};
		g_provider.SetDeviceTransform(bad);
		const bool finite = Finite(Update(6));
		CHECK(finite);
		if (!finite) std::printf("  a NaN calibration from the overlay reaches the device pose\n");
	}

	void TestBlendRecoversOnceAFiniteCalibrationArrives()
	{
		g_provider.SetDeviceTransform(Calibration(7, 0.12, false));
		Update(7);
		g_provider.SetDeviceTransform(Calibration(7, kNaN, true));
		Update(7);
		Update(7);
		g_provider.SetDeviceTransform(Calibration(7, 0.12, true));
		int nanPoses = 0;
		for (int i = 0; i < 200; ++i) {
			if (!Finite(Update(7))) ++nanPoses;
		}
		CHECK(nanPoses == 0);
		if (nanPoses) std::printf("  %d of 200 poses after a good lerped calibration were still NaN\n", nanPoses);
		g_provider.SetDeviceTransform(Calibration(7, 0.12, false));
		CHECK(Finite(Update(7)));
	}

	bool SameWorldTransform(const vr::DriverPose_t& a, const vr::DriverPose_t& b, double tol)
	{
		const double qa[4] = {a.qWorldFromDriverRotation.w, a.qWorldFromDriverRotation.x, a.qWorldFromDriverRotation.y,
		                      a.qWorldFromDriverRotation.z};
		const double qb[4] = {b.qWorldFromDriverRotation.w, b.qWorldFromDriverRotation.x, b.qWorldFromDriverRotation.y,
		                      b.qWorldFromDriverRotation.z};
		for (int i = 0; i < 4; ++i) {
			if (!(std::fabs(qa[i] - qb[i]) <= tol)) return false;
		}
		for (int i = 0; i < 3; ++i) {
			if (!(std::fabs(a.vecWorldFromDriverTranslation[i] - b.vecWorldFromDriverTranslation[i]) <= tol)) return false;
		}
		return true;
	}

	void TestNonFiniteTrackerPoseDoesNotPoisonTheBlend()
	{
		g_provider.SetDeviceTransform(Calibration(8, 0.12, false));
		Update(8);
		const vr::DriverPose_t clean = Update(8);
		CHECK(Finite(clean));
		g_provider.SetDeviceTransform(Calibration(8, 0.12, true));
		vr::DriverPose_t broken = TrackerPose();
		broken.vecPosition[0] = kNaN;
		g_provider.HandleDevicePoseUpdated(8, broken);
		int nanPoses = 0;
		int drifted = 0;
		for (int i = 0; i < 50; ++i) {
			const vr::DriverPose_t next = Update(8);
			if (!Finite(next))
				++nanPoses;
			else if (!SameWorldTransform(next, clean, 1e-9))
				++drifted;
		}
		CHECK(nanPoses == 0);
		CHECK(drifted == 0);
		if (nanPoses || drifted) {
			std::printf("  after one NaN tracker pose: %d of 50 later poses NaN, %d moved off the calibration\n", nanPoses, drifted);
		}
	}

	Eigen::Vector3d WorldPosition(const vr::DriverPose_t& p)
	{
		const Eigen::Quaterniond world(p.qWorldFromDriverRotation.w, p.qWorldFromDriverRotation.x, p.qWorldFromDriverRotation.y,
		                               p.qWorldFromDriverRotation.z);
		const Eigen::Vector3d offset(p.vecWorldFromDriverTranslation[0], p.vecWorldFromDriverTranslation[1],
		                             p.vecWorldFromDriverTranslation[2]);
		return offset + world._transformVector(Eigen::Vector3d(p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]));
	}

	void TestHandbackEasesIntoANearbyCalibration()
	{
		constexpr double kDeg = 3.14159265358979323846 / 180.0;
		constexpr double kMaxRate = 2.0;
		g_provider.SetDeviceTransform(Calibration(9, 0.12, false));
		Update(9);
		const Eigen::Vector3d start = WorldPosition(Update(9));

		const double half = 0.35 + 0.5 * kDeg;
		protocol::SetDeviceTransform handback = Calibration(9, 0.14, true);
		handback.rotation = vr::HmdQuaternion_t{std::cos(half), 0.0, std::sin(half), 0.0};
		const Eigen::Quaterniond targetRotation(std::cos(half), 0.0, std::sin(half), 0.0);
		const Eigen::Vector3d target = Eigen::Vector3d(0.14, -0.03, 0.4) + targetRotation._transformVector(Eigen::Vector3d(0.2, 1.1, -0.3));
		const double gap = (target - start).norm();
		g_provider.SetDeviceTransform(handback);

		Eigen::Vector3d previous = start;
		vr::DriverPose_t last{};
		double lastTime = blendTime;
		const double begin = lastTime;
		double firstStep = -1.0;
		double worstRatio = 0.0;
		int overspeed = 0;
		while (lastTime - begin < 6.0) {
			last = Update(9);
			const double now = blendTime;
			const Eigen::Vector3d position = WorldPosition(last);
			const double step = (position - previous).norm();
			const double remaining = (target - previous).norm();
			const double allowed = std::min(1.0, kMaxRate * (now - lastTime)) * remaining * 1.05 + 1e-9;
			if (firstStep < 0.0) firstStep = step;
			if (step > allowed) ++overspeed;
			if (allowed > 1e-9) worstRatio = std::max(worstRatio, step / allowed);
			previous = position;
			lastTime = now;
		}
		const double left = (target - previous).norm();
		const Eigen::Quaterniond finalRotation(last.qWorldFromDriverRotation.w, last.qWorldFromDriverRotation.x,
		                                       last.qWorldFromDriverRotation.y, last.qWorldFromDriverRotation.z);
		const double leftDeg = finalRotation.normalized().angularDistance(targetRotation) / kDeg;
		CHECK(gap > 0.01 && gap < 0.05);
		CHECK(firstStep >= 0.0 && firstStep < 0.25 * gap);
		CHECK(overspeed == 0);
		CHECK(left < 0.01 * gap);
		CHECK(leftDeg < 0.02);
		std::printf(
		    "handback of 20 mm / 1 deg, %.1f mm at the tracker: first step %.3f mm, worst step ratio %.3f, left %.4f mm / %.5f deg\n",
		    gap * 1000.0, firstStep * 1000.0, worstRatio, left * 1000.0, leftDeg);
	}

	void TestLinearMeterThresholdsAndHysteresis()
	{
		protocol::AlignmentSpeedParams p = OverlayDefaultAlignment();
		p.thr_trans_tiny = 0.0005;
		p.thr_trans_small = 0.001;
		p.thr_trans_large = 0.020;
		p.align_speed_tiny = 0.2;
		p.align_speed_small = 1.0;
		p.align_speed_large = 4.0;
		g_provider.HandleSetAlignmentSpeedParams(p);

		g_provider.SetDeviceTransform(Calibration(10, 0.0, false));
		Update(10);
		const Eigen::Vector3d startLarge = WorldPosition(Update(10));
		g_provider.SetDeviceTransform(Calibration(10, 0.025, true));
		const Eigen::Vector3d stepLarge = WorldPosition(Update(10));
		const double fracLarge = (stepLarge - startLarge).norm() / 0.025;
		const double expectedLarge = 1.0 - std::exp(-4.0 * kPoseInterval);
		CHECK(std::fabs(fracLarge - expectedLarge) < 1e-3);

		g_provider.SetDeviceTransform(Calibration(11, 0.0, false));
		Update(11);
		const Eigen::Vector3d startSmall = WorldPosition(Update(11));
		g_provider.SetDeviceTransform(Calibration(11, 0.002, true));
		const Eigen::Vector3d stepSmall = WorldPosition(Update(11));
		const double fracSmall = (stepSmall - startSmall).norm() / 0.002;
		const double expectedSmall = 1.0 - std::exp(-1.0 * kPoseInterval);
		CHECK(std::fabs(fracSmall - expectedSmall) < 1e-3);

		g_provider.SetDeviceTransform(Calibration(11, 0.0007 + (stepSmall - startSmall).norm(), true));
		const Eigen::Vector3d& beforeHyst = stepSmall;
		const Eigen::Vector3d afterHyst = WorldPosition(Update(11));
		const double fracHyst = (afterHyst - beforeHyst).norm() / 0.0007;
		CHECK(std::fabs(fracHyst - expectedSmall) < 1e-2);

		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
	}

	void TestFrameRateInvariantBlendAndZeroQuatRejected()
	{
		const auto runAtRate = [](uint32_t id, int hz) {
			protocol::AlignmentSpeedParams p = OverlayDefaultAlignment();
			p.align_speed_tiny = 1.0;
			p.align_speed_small = 1.0;
			p.align_speed_large = 1.0;
			g_provider.HandleSetAlignmentSpeedParams(p);
			g_provider.SetDeviceTransform(Calibration(id, 0.0, false));
			vr::DriverPose_t pose = TrackerPose();
			blendTime += 1.0 / hz;
			g_provider.HandleDevicePoseUpdated(id, pose);
			g_provider.SetDeviceTransform(Calibration(id, 0.10, true));
			const int steps = 2 * hz;
			for (int i = 0; i < steps; ++i) {
				pose = TrackerPose();
				blendTime += 1.0 / hz;
				g_provider.HandleDevicePoseUpdated(id, pose);
			}
			return WorldPosition(pose);
		};
		const Eigen::Vector3d p30 = runAtRate(12, 30);
		const Eigen::Vector3d p90 = runAtRate(13, 90);
		const Eigen::Vector3d p240 = runAtRate(14, 240);
		CHECK((p30 - p90).norm() < 1e-4);
		CHECK((p240 - p90).norm() < 1e-4);

		protocol::SetDeviceTransform zeroQ = Calibration(15, 0.2, false);
		zeroQ.rotation = {0.0, 0.0, 0.0, 0.0};
		CHECK(!g_provider.SetDeviceTransform(zeroQ));

		IsoTransform cur(Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
		const IsoTransform tgt(Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized())),
		                       Eigen::Vector3d(0.5, -0.2, 0.3));
		for (int i = 0; i < 100000; ++i) {
			cur = cur.interpolateAround(0.01, tgt, Eigen::Vector3d(0.1, 1.0, -0.2));
		}
		CHECK(std::fabs(cur.rotation.norm() - 1.0) < 1e-12);

		g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
	}

	void TestScaleAppliesToVelocityAndAcceleration()
	{
		protocol::SetDeviceTransform scaled(16, true, vr::HmdVector3d_t{0.0, 0.0, 0.0}, vr::HmdQuaternion_t{1.0, 0.0, 0.0, 0.0}, 1.15);
		scaled.lerp = false;
		CHECK(g_provider.SetDeviceTransform(scaled));
		vr::DriverPose_t pose = TrackerPose();
		pose.vecVelocity[0] = 1.0;
		pose.vecVelocity[1] = -2.0;
		pose.vecVelocity[2] = 0.5;
		pose.vecAcceleration[0] = 0.4;
		pose.vecAcceleration[1] = 0.8;
		pose.vecAcceleration[2] = -1.2;
		blendTime += kPoseInterval;
		g_provider.HandleDevicePoseUpdated(16, pose);
		CHECK(std::fabs(pose.vecPosition[0] - 0.2 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecVelocity[0] - 1.0 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecVelocity[1] + 2.0 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecVelocity[2] - 0.5 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecAcceleration[0] - 0.4 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecAcceleration[1] - 0.8 * 1.15) < 1e-12);
		CHECK(std::fabs(pose.vecAcceleration[2] + 1.2 * 1.15) < 1e-12);
	}

	void TestSnapOnEnableAndUnquash()
	{
		constexpr uint32_t kEnableDev = 17;
		const double halfAngle = 0.55;
		protocol::SetDeviceTransform target(kEnableDev, true, vr::HmdVector3d_t{1.5, -0.4, 2.0},
		                                    vr::HmdQuaternion_t{std::cos(halfAngle), 0.0, std::sin(halfAngle), 0.0}, 1.0);
		target.lerp = true;
		CHECK(g_provider.SetDeviceTransform(target));
		const vr::DriverPose_t firstEnabled = Update(kEnableDev);
		const Eigen::Quaterniond expectedRot(std::cos(halfAngle), 0.0, std::sin(halfAngle), 0.0);
		const Eigen::Vector3d expectedPos = Eigen::Vector3d(1.5, -0.4, 2.0) + expectedRot._transformVector(Eigen::Vector3d(0.2, 1.1, -0.3));
		CHECK((WorldPosition(firstEnabled) - expectedPos).norm() < 1e-9);

		protocol::SetDeviceTransform nudged = target;
		nudged.translation.v[0] = 1.60;
		nudged.lerp = true;
		CHECK(g_provider.SetDeviceTransform(nudged));
		const vr::DriverPose_t blended = Update(kEnableDev);
		const double moved = (WorldPosition(blended) - expectedPos).norm();
		CHECK(moved > 1e-5 && moved < 0.025);

		constexpr uint32_t kQuashDev = 18;
		protocol::SetDeviceTransform initial(kQuashDev, true, vr::HmdVector3d_t{0.2, 0.1, -0.2}, vr::HmdQuaternion_t{1.0, 0.0, 0.0, 0.0},
		                                     1.0);
		initial.lerp = false;
		CHECK(g_provider.SetDeviceTransform(initial));
		Update(kQuashDev);

		protocol::SetDeviceTransform quashed = initial;
		quashed.quash = true;
		quashed.translation = {1.2, -0.3, 0.8};
		quashed.rotation = {std::cos(0.4), 0.0, std::sin(0.4), 0.0};
		quashed.lerp = true;
		CHECK(g_provider.SetDeviceTransform(quashed));
		const vr::DriverPose_t hidden = Update(kQuashDev);
		CHECK(hidden.vecPosition[1] > 9000.0);

		protocol::SetDeviceTransform unquashed = quashed;
		unquashed.quash = false;
		unquashed.lerp = true;
		CHECK(g_provider.SetDeviceTransform(unquashed));
		const vr::DriverPose_t restored = Update(kQuashDev);
		const Eigen::Quaterniond unquashRot(std::cos(0.4), 0.0, std::sin(0.4), 0.0);
		const Eigen::Vector3d unquashPos = Eigen::Vector3d(1.2, -0.3, 0.8) + unquashRot._transformVector(Eigen::Vector3d(0.2, 1.1, -0.3));
		CHECK((WorldPosition(restored) - unquashPos).norm() < 1e-9);
	}

}

int main()
{
	LogFile = stdout;
	g_provider.HandleSetAlignmentSpeedParams(OverlayDefaultAlignment());
	TestFiniteCalibrationGivesFinitePoses();
	TestNonFiniteCalibrationIsIgnored();
	TestBlendRecoversOnceAFiniteCalibrationArrives();
	TestNonFiniteTrackerPoseDoesNotPoisonTheBlend();
	TestHandbackEasesIntoANearbyCalibration();
	TestLinearMeterThresholdsAndHysteresis();
	TestFrameRateInvariantBlendAndZeroQuatRejected();
	TestScaleAppliesToVelocityAndAcceleration();
	TestSnapOnEnableAndUnquash();

	if (failures == 0) {
		std::printf("blend_tests: all tests passed\n");
		return 0;
	}
	std::printf("blend_tests: %d failure(s)\n", failures);
	return 1;
}
