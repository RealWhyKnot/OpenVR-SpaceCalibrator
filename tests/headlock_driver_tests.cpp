#include "driver_test_fixtures.h"
#include "driver_test_support.h"

#undef CHECK

#include "../src/overlay/HeadLockController.h"
#include "../src/overlay/PoseHealth.h"
#include "HeadLockFilter.h"
#include "HookGate.h"
#include "Logging.h"
#include "Protocol.h"
#include "ServerTrackedDeviceProvider.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <latch>
#include <limits>
#include <memory>
#include <thread>

namespace driver_access {

	struct ProviderServer
	{
		using type = IPCServer ServerTrackedDeviceProvider::*;
		friend type Get(ProviderServer);
	};
	template struct Grant<ProviderServer, &ServerTrackedDeviceProvider::server>;

	struct ServerHandleRequest
	{
		using type = void (IPCServer::*)(const protocol::Request&, protocol::Response&);
		friend type Get(ServerHandleRequest);
	};
	template struct Grant<ServerHandleRequest, &IPCServer::HandleRequest>;

	struct ProviderClock
	{
		using type = int64_t (*ServerTrackedDeviceProvider::*)();
		friend type Get(ProviderClock);
	};
	template struct Grant<ProviderClock, &ServerTrackedDeviceProvider::headLockClock>;

	struct ProviderPoseMemory
	{
		using type = protocol::DriverPoseShmem ServerTrackedDeviceProvider::*;
		friend type Get(ProviderPoseMemory);
	};
	template struct Grant<ProviderPoseMemory, &ServerTrackedDeviceProvider::shmem>;

	struct ProviderOriginEvent
	{
		using type = std::atomic<int64_t> ServerTrackedDeviceProvider::*;
		friend type Get(ProviderOriginEvent);
	};
	template struct Grant<ProviderOriginEvent, &ServerTrackedDeviceProvider::headLockOriginEvent>;

}

namespace {

	namespace hl = spacecal::headlock;
	using Iso = IsoTransform;

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr double kDeg = hl::kDeg;
	constexpr uint32_t kTracker = 3;
	constexpr double kFrame = 1.0 / 90.0;
	constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
	constexpr double kInf = std::numeric_limits<double>::infinity();

	std::atomic<int64_t> g_ticks{0};
	int64_t g_base = 1000000;

	int64_t FakeClock()
	{
		return g_ticks.load(std::memory_order_relaxed);
	}

	double Frequency()
	{
		static const double f = [] {
			LARGE_INTEGER v{};
			QueryPerformanceFrequency(&v);
			return (double)v.QuadPart;
		}();
		return f;
	}

	void SetTime(double seconds)
	{
		g_ticks.store(g_base + (int64_t)std::llround(seconds * Frequency()), std::memory_order_relaxed);
	}

	double TimeSeconds()
	{
		return (double)g_ticks.load(std::memory_order_relaxed) / Frequency();
	}

	Iso Inverse(const Iso& t)
	{
		const Eigen::Quaterniond r = t.rotation.conjugate();
		return Iso(r, -r._transformVector(t.translation));
	}

	Eigen::Quaterniond Axis(double radians, const Eigen::Vector3d& axis)
	{
		return Eigen::Quaterniond(Eigen::AngleAxisd(radians, axis));
	}

	Iso WorldPose(const vr::DriverPose_t& pose)
	{
		const Iso world(Eigen::Quaterniond(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x,
		                                   pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z),
		                Eigen::Vector3d(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1],
		                                pose.vecWorldFromDriverTranslation[2]));
		const Iso local(Eigen::Quaterniond(pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z),
		                Eigen::Vector3d(pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]));
		return world * local;
	}

	double PosErrMm(const Iso& a, const Iso& b)
	{
		return (a.translation - b.translation).norm() * 1000.0;
	}

	double RotErrDeg(const Iso& a, const Iso& b)
	{
		return a.rotation.normalized().angularDistance(b.rotation.normalized()) / kDeg;
	}

	bool SameWorldBits(const vr::DriverPose_t& a, const vr::DriverPose_t& b)
	{
		return std::memcmp(a.vecWorldFromDriverTranslation, b.vecWorldFromDriverTranslation, sizeof a.vecWorldFromDriverTranslation) == 0 &&
		       std::memcmp(&a.qWorldFromDriverRotation, &b.qWorldFromDriverRotation, sizeof a.qWorldFromDriverRotation) == 0;
	}

	bool PoseClose(const vr::DriverPose_t& a, const vr::DriverPose_t& b)
	{
		auto close = [](double x, double y) {
			return std::fabs(x - y) < 1e-9;
		};
		for (int i = 0; i < 3; ++i) {
			if (!close(a.vecPosition[i], b.vecPosition[i]) ||
			    !close(a.vecWorldFromDriverTranslation[i], b.vecWorldFromDriverTranslation[i]))
				return false;
		}
		return close(a.qRotation.w, b.qRotation.w) && close(a.qRotation.x, b.qRotation.x) && close(a.qRotation.y, b.qRotation.y) &&
		       close(a.qRotation.z, b.qRotation.z) && close(a.qWorldFromDriverRotation.w, b.qWorldFromDriverRotation.w) &&
		       close(a.qWorldFromDriverRotation.x, b.qWorldFromDriverRotation.x) &&
		       close(a.qWorldFromDriverRotation.y, b.qWorldFromDriverRotation.y) &&
		       close(a.qWorldFromDriverRotation.z, b.qWorldFromDriverRotation.z);
	}

	bool OnlyWorldChanged(const vr::DriverPose_t& before, const vr::DriverPose_t& after)
	{
		vr::DriverPose_t copy = after;
		std::memcpy(copy.vecWorldFromDriverTranslation, before.vecWorldFromDriverTranslation, sizeof copy.vecWorldFromDriverTranslation);
		copy.qWorldFromDriverRotation = before.qWorldFromDriverRotation;
		return std::memcmp(&copy, &before, sizeof copy) == 0;
	}

	vr::DriverPose_t BasePose()
	{
		vr::DriverPose_t p;
		std::memset(&p, 0, sizeof p);
		p.poseIsValid = true;
		p.deviceIsConnected = true;
		p.result = vr::TrackingResult_Running_OK;
		p.qWorldFromDriverRotation = {1, 0, 0, 0};
		p.qDriverFromHeadRotation = {1, 0, 0, 0};
		p.qRotation = {1, 0, 0, 0};
		p.vecVelocity[0] = 0.01;
		p.vecAngularVelocity[1] = 0.02;
		return p;
	}

	void SetLocal(vr::DriverPose_t& pose, const Iso& local)
	{
		pose.qRotation = {local.rotation.w(), local.rotation.x(), local.rotation.y(), local.rotation.z()};
		pose.vecPosition[0] = local.translation.x();
		pose.vecPosition[1] = local.translation.y();
		pose.vecPosition[2] = local.translation.z();
	}

	Iso Truth(double t, bool moving)
	{
		if (!moving) return Iso(Axis(0.2, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.1, 1.6, -0.2));
		const Eigen::Quaterniond q =
		    Axis(0.4 * std::sin(0.5 * t), Eigen::Vector3d::UnitY()) * Axis(0.15 * std::sin(0.9 * t), Eigen::Vector3d::UnitX());
		return Iso(q, Eigen::Vector3d(0.15 * std::sin(0.7 * t), 1.65 + 0.04 * std::sin(1.3 * t), -0.1 + 0.1 * std::cos(0.5 * t)));
	}

	protocol::HeadLockConfig MakeConfig(const Iso& mount, uint32_t tracker = kTracker, bool enable = true)
	{
		protocol::HeadLockConfig c = protocol::DefaultHeadLockConfig();
		c.trackerId = tracker;
		c.enable = enable ? 1 : 0;
		c.mountTranslation = {mount.translation.x(), mount.translation.y(), mount.translation.z()};
		c.mountRotation = {static_cast<float>(mount.rotation.w()), static_cast<float>(mount.rotation.x()),
		                   static_cast<float>(mount.rotation.y()), static_cast<float>(mount.rotation.z())};
		return c;
	}

	hl::Params ParamsFor(const protocol::HeadLockConfig& c)
	{
		hl::Params p;
		p.slewRot = (double)c.slewRotDegPerSec * kDeg;
		p.slewPos = (double)c.slewPosMmPerSec * 0.001;
		p.tauRot = c.tauRotSec;
		p.tauPos = c.tauPosSec;
		p.absorb = c.absorbJumps != 0;
		return p;
	}

	struct Harness
	{
		std::unique_ptr<ServerTrackedDeviceProvider> driver{new ServerTrackedDeviceProvider()};
		std::unique_ptr<ServerTrackedDeviceProvider> reference{new ServerTrackedDeviceProvider()};

		Harness()
		{
			driver.get()->*Get(driver_access::ProviderClock{}) = &FakeClock;
			reference.get()->*Get(driver_access::ProviderClock{}) = &FakeClock;
		}

		protocol::Response Ipc(const protocol::Request& request)
		{
			protocol::Response response;
			IPCServer& server = (*driver).*Get(driver_access::ProviderServer{});
			(server.*Get(driver_access::ServerHandleRequest{}))(request, response);
			return response;
		}

		bool Send(const protocol::HeadLockConfig& config)
		{
			protocol::Request request(protocol::RequestSetHeadLock);
			request.setHeadLock = config;
			return Ipc(request).type == protocol::ResponseSuccess;
		}

		protocol::HeadLockStatus Status()
		{
			protocol::Request request(protocol::RequestGetHeadLockStatus);
			const protocol::Response response = Ipc(request);
			CHECK(response.type == protocol::ResponseHeadLockStatus);
			return response.headLockStatus;
		}
	};

	struct Rig
	{
		Harness& h;
		Iso calibration;
		Iso mount;
		Iso questError;
		bool moving = true;
		double t = 0.0;
		bool trackerAlive = true;
		int trackerEvery = 1;
		int frames = 0;
		double trackerPhase = 0.0;
		bool trackerSecondary = false;
		Iso secondaryCalibration;
		vr::DriverPose_t trackerFault;
		bool useTrackerFault = false;
		vr::DriverPose_t hmdIn;
		vr::DriverPose_t hmdOut;
		vr::DriverPose_t trackerOut;
		bool hmdValid = true;
		int trackerMismatch = 0;
		int untouchedViolations = 0;
		hl::Filter gold;
		bool goldActive = false;
		double goldPosMm = 0.0;
		double goldRotDeg = 0.0;
		double worstGoldPosMm = 0.0;
		double worstGoldRotDeg = 0.0;
		bool rotateHmdDriver = false;
		Eigen::Quaterniond hmdWorldFromDriver = Eigen::Quaterniond::Identity();

		explicit Rig(Harness& harness) : h(harness)
		{
			calibration = Iso(Axis(0.35, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.31, -0.04, 0.52));
			secondaryCalibration = Iso(Axis(-0.2, Eigen::Vector3d::UnitX()), Eigen::Vector3d(-0.2, 0.1, 0.3));
			mount = Iso(Axis(0.3, Eigen::Vector3d(1, 0.2, -0.1).normalized()), Eigen::Vector3d(0.03, -0.07, 0.09));
			questError = Iso(Axis(2.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.02, 0.0, -0.01));
			trackerFault = BasePose();
		}

		void Calibrate()
		{
			protocol::SetDeviceTransform tracker(
			    kTracker, true, vr::HmdVector3d_t{calibration.translation.x(), calibration.translation.y(), calibration.translation.z()},
			    vr::HmdQuaternion_t{calibration.rotation.w(), calibration.rotation.x(), calibration.rotation.y(), calibration.rotation.z()},
			    1.0);
			tracker.lerp = false;
			h.driver->SetDeviceTransform(tracker);
			h.reference->SetDeviceTransform(tracker);
			protocol::SetDeviceTransform other(5, true,
			                                   vr::HmdVector3d_t{secondaryCalibration.translation.x(), secondaryCalibration.translation.y(),
			                                                     secondaryCalibration.translation.z()},
			                                   vr::HmdQuaternion_t{secondaryCalibration.rotation.w(), secondaryCalibration.rotation.x(),
			                                                       secondaryCalibration.rotation.y(), secondaryCalibration.rotation.z()},
			                                   1.0);
			other.lerp = false;
			h.driver->SetDeviceTransform(other);
			h.reference->SetDeviceTransform(other);
		}

		void ArmGold(const protocol::HeadLockConfig& config)
		{
			gold.Configure(ParamsFor(config));
			gold.Reset();
			goldActive = true;
		}

		void FeedTracker(uint32_t id, const Iso& calib, double at)
		{
			SetTime(at);
			const Iso truth = Truth(at, moving);
			const Iso local = Inverse(calib) * truth * mount;
			vr::DriverPose_t pose = BasePose();
			SetLocal(pose, local);
			if (useTrackerFault && id == kTracker) pose = trackerFault;
			vr::DriverPose_t copy = pose;
			h.driver->HandleDevicePoseUpdated(id, pose);
			if (id == kTracker) {
				h.reference->HandleDevicePoseUpdated(id, copy);
				trackerOut = pose;
				if (!useTrackerFault && !PoseClose(pose, copy)) ++trackerMismatch;
			}
		}

		void Tick()
		{
			const double frameStart = t;
			if (trackerAlive && frames % trackerEvery == 0) FeedTracker(kTracker, calibration, frameStart - trackerPhase);
			if (trackerSecondary) FeedTracker(5, secondaryCalibration, frameStart);

			const double hmdTime = frameStart + 0.0005;
			SetTime(hmdTime);
			const Iso truth = Truth(hmdTime, moving);
			const Iso raw = questError * truth;
			hmdIn = BasePose();
			if (rotateHmdDriver) {
				hmdIn.qWorldFromDriverRotation = {hmdWorldFromDriver.w(), hmdWorldFromDriver.x(), hmdWorldFromDriver.y(),
				                                  hmdWorldFromDriver.z()};
				SetLocal(hmdIn, Iso(hmdWorldFromDriver.inverse(), Eigen::Vector3d::Zero()) * raw);
			}
			else {
				SetLocal(hmdIn, raw);
			}
			hmdIn.poseIsValid = hmdValid;
			hmdOut = hmdIn;
			h.driver->HandleDevicePoseUpdated(0, hmdOut);
			if (!OnlyWorldChanged(hmdIn, hmdOut)) ++untouchedViolations;

			if (goldActive) {
				hl::Input in;
				in.ta = TimeSeconds();
				in.hmd.q = {raw.rotation.w(), raw.rotation.x(), raw.rotation.y(), raw.rotation.z()};
				in.hmd.p = {raw.translation.x(), raw.translation.y(), raw.translation.z()};
				const Iso trackerWorld = Truth(frameStart, moving) * mount;
				hl::Pose tp;
				tp.q = {trackerWorld.rotation.w(), trackerWorld.rotation.x(), trackerWorld.rotation.y(), trackerWorld.rotation.z()};
				tp.p = {trackerWorld.translation.x(), trackerWorld.translation.y(), trackerWorld.translation.z()};
				hl::Pose mp;
				mp.q = {mount.rotation.w(), mount.rotation.x(), mount.rotation.y(), mount.rotation.z()};
				mp.p = {mount.translation.x(), mount.translation.y(), mount.translation.z()};
				in.tracker = hl::ImpliedHmd(tp, mp);
				in.tb = (double)(g_base + (int64_t)std::llround(frameStart * Frequency())) / Frequency();
				in.trackerOk = trackerAlive;
				const hl::StepResult r = gold.Step(in);
				const Iso expected(Eigen::Quaterniond(r.out.q.w, r.out.q.x, r.out.q.y, r.out.q.z),
				                   Eigen::Vector3d(r.out.p.x, r.out.p.y, r.out.p.z));
				const Iso actual = WorldPose(hmdOut);
				goldPosMm = PosErrMm(expected, actual);
				goldRotDeg = RotErrDeg(expected, actual);
				worstGoldPosMm = std::fmax(worstGoldPosMm, goldPosMm);
				worstGoldRotDeg = std::fmax(worstGoldRotDeg, goldRotDeg);
			}
			t += kFrame;
			++frames;
		}

		void Run(double seconds)
		{
			const int frames = (int)std::lround(seconds / kFrame);
			for (int i = 0; i < frames; ++i)
				Tick();
		}

		double ErrorPosMm() const { return PosErrMm(WorldPose(hmdOut), Truth(t - kFrame + 0.0005, moving)); }
		double ErrorRotDeg() const { return RotErrDeg(WorldPose(hmdOut), Truth(t - kFrame + 0.0005, moving)); }
	};

	void StartLocked(Harness& h, Rig& rig, protocol::HeadLockConfig config, double seconds)
	{
		rig.Calibrate();
		rig.Run(0.5);
		CHECK(h.Send(config));
		rig.ArmGold(config);
		rig.Run(seconds);
	}

	void TestOffIsInert()
	{
		Harness h;
		Rig rig(h);
		rig.Calibrate();
		const protocol::HeadLockStatus before = h.Status();
		CHECK(before.state == protocol::HeadLockOff);
		CHECK(before.configGeneration == 0);
		rig.Run(2.0);
		CHECK(rig.untouchedViolations == 0);
		CHECK(rig.trackerMismatch == 0);
		CHECK(SameWorldBits(rig.hmdIn, rig.hmdOut));
		const protocol::HeadLockStatus after = h.Status();
		CHECK(after.state == protocol::HeadLockOff);
		CHECK(after.holds == 0);
	}

	void TestLocksAndMatchesFilter()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 40.0);
		CHECK(rig.untouchedViolations == 0);
		CHECK(rig.trackerMismatch == 0);
		CHECK(rig.worstGoldPosMm < 1e-4);
		CHECK(rig.worstGoldRotDeg < 1e-4);
		CHECK(rig.ErrorPosMm() < 1.0);
		CHECK(rig.ErrorRotDeg() < 0.1);
		const protocol::HeadLockStatus s = h.Status();
		CHECK(s.state == protocol::HeadLockLocked);
		CHECK(s.reason == protocol::HeadLockReasonNone);
		CHECK(s.configGeneration == 1);
		CHECK(s.deltaMm > 10.0 && s.deltaMm < 40.0);
		CHECK(s.deltaDeg > 1.5 && s.deltaDeg < 2.5);
		CHECK(s.trackerAgeMs < 5.0f);
		std::printf("lock: gold diff %.2e mm %.2e deg, final error %.3f mm %.4f deg, delta %.2f mm %.3f deg\n", rig.worstGoldPosMm,
		            rig.worstGoldRotDeg, rig.ErrorPosMm(), rig.ErrorRotDeg(), (double)s.deltaMm, (double)s.deltaDeg);
	}

	void TestTargetOffsetShiftsHmdInDriverSpace()
	{
		Harness h;
		Rig rig(h);
		rig.rotateHmdDriver = true;
		rig.hmdWorldFromDriver = Axis(30.0 * kDeg, Eigen::Vector3d::UnitY());
		protocol::HeadLockConfig config = MakeConfig(rig.mount);
		const Eigen::Vector3d offset(0.04, -0.03, 0.06);
		config.targetOffset = {static_cast<float>(offset.x()), static_cast<float>(offset.y()), static_cast<float>(offset.z())};
		StartLocked(h, rig, config, 60.0);
		const Eigen::Vector3d worldOffset = rig.hmdWorldFromDriver._transformVector(offset);
		const Iso truth = Truth(rig.t - kFrame + 0.0005, rig.moving);
		const Iso expected(truth.rotation, truth.translation - worldOffset);
		const Iso unrotated(truth.rotation, truth.translation - offset);
		const Iso out = WorldPose(rig.hmdOut);
		CHECK(rig.untouchedViolations == 0);
		CHECK(PosErrMm(out, expected) < 1.0);
		CHECK(RotErrDeg(out, expected) < 0.1);
		CHECK(PosErrMm(out, unrotated) > 20.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);

		config.targetOffset = {0.0f, 0.0f, 0.0f};
		CHECK(h.Send(config));
		Iso lastCorrection = WorldPose(rig.hmdOut) * Inverse(WorldPose(rig.hmdIn));
		double worstStepMm = 0.0;
		for (int i = 0; i < (int)std::lround(30.0 / kFrame); ++i) {
			rig.Tick();
			const Iso in = WorldPose(rig.hmdIn);
			const Iso correction = WorldPose(rig.hmdOut) * Inverse(in);
			worstStepMm = std::fmax(worstStepMm, 1000.0 * ((correction * in).translation - (lastCorrection * in).translation).norm());
			lastCorrection = correction;
		}
		const double capMm = 1000.0 * config.slewPosMmPerSec * 0.001 * 5.0 * 2.0 * kFrame;
		CHECK(worstStepMm <= capMm * 1.001);
		CHECK(worstStepMm > 0.0);
		const Iso back = WorldPose(rig.hmdOut);
		const Iso now = Truth(rig.t - kFrame + 0.0005, rig.moving);
		CHECK(PosErrMm(back, now) < 1.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);
	}

	void TestOverlayOffsetResetDoesNotFightLock()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		rig.Calibrate();
		rig.Run(0.5);
		CHECK(h.Send(config));
		rig.ArmGold(config);
		for (int i = 0; i < 90 * 8; ++i) {
			if (i % 7 == 0) {
				protocol::SetDeviceTransform reset(0, false);
				reset.updateTranslation = true;
				reset.updateRotation = true;
				reset.lerp = false;
				h.driver->SetDeviceTransform(reset);
			}
			rig.Tick();
		}
		CHECK(rig.worstGoldPosMm < 1e-4);
		CHECK(rig.worstGoldRotDeg < 1e-4);
		CHECK(rig.untouchedViolations == 0);
		CHECK(h.Status().deltaMm > 5.0f);
	}

	void TestStationaryRateCap()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		protocol::HeadLockConfig config = MakeConfig(rig.mount);
		config.tauRotSec = 0.5f;
		config.tauPosSec = 0.5f;
		rig.Calibrate();
		rig.Run(0.5);
		CHECK(h.Send(config));
		Iso prev = WorldPose(rig.hmdOut);
		double worstPos = 0.0, worstRot = 0.0;
		for (int i = 0; i < 90 * 6; ++i) {
			rig.Tick();
			const Iso cur = WorldPose(rig.hmdOut);
			worstPos = std::fmax(worstPos, (cur.translation - prev.translation).norm());
			worstRot = std::fmax(worstRot, cur.rotation.angularDistance(prev.rotation));
			prev = cur;
		}
		const double capPos = (double)config.slewPosMmPerSec * 0.001 * kFrame;
		const double capRot = (double)config.slewRotDegPerSec * kDeg * kFrame;
		std::printf("stationary: worst step %.4f mm (cap %.4f), %.5f deg (cap %.5f)\n", worstPos * 1000.0, capPos * 1000.0, worstRot / kDeg,
		            capRot / kDeg);
		CHECK(worstPos <= capPos * 1.1 + 1e-6);
		CHECK(worstRot <= capRot * 1.1 + 1e-6);
		CHECK(worstPos > capPos * 0.9);
		CHECK(worstRot > capRot * 0.9);
	}

	struct Fault
	{
		const char* name;
		void (*apply)(vr::DriverPose_t&);
		uint8_t reason;
	};

	void CheckFaultHolds(const Fault& fault)
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 12.0);
		const protocol::HeadLockStatus locked = h.Status();
		CHECK(locked.state == protocol::HeadLockLocked);

		rig.questError = Iso(Axis(2.8 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.028, 0.0, -0.016));
		rig.Run(0.2);
		rig.useTrackerFault = true;
		rig.trackerFault = BasePose();
		fault.apply(rig.trackerFault);
		rig.Tick();
		const vr::DriverPose_t frozen = rig.hmdOut;
		int moved = 0;
		for (int i = 0; i < 90; ++i) {
			rig.Tick();
			if (!SameWorldBits(frozen, rig.hmdOut)) ++moved;
		}
		const protocol::HeadLockStatus held = h.Status();
		if (moved != 0 || held.state != protocol::HeadLockHolding || held.reason != fault.reason) {
			std::printf("fault %s: moved=%d state=%d reason=%d\n", fault.name, moved, (int)held.state, (int)held.reason);
		}
		CHECK(moved == 0);
		CHECK(held.state == protocol::HeadLockHolding);
		CHECK(held.reason == fault.reason);
		CHECK(held.holds == locked.holds + 1);
		CHECK(rig.untouchedViolations == 0);

		rig.useTrackerFault = false;
		int framesBeforeMove = 0;
		while (framesBeforeMove < 200) {
			rig.Tick();
			if (!SameWorldBits(frozen, rig.hmdOut)) break;
			++framesBeforeMove;
		}
		const double settledMs = framesBeforeMove * kFrame * 1000.0;
		CHECK(settledMs >= 90.0);
		CHECK(settledMs < 400.0);
		rig.Run(20.0);
		CHECK(rig.ErrorPosMm() < 2.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);
	}

	void TestHealthGating()
	{
		const Fault faults[] = {
		    {"invalid", [](vr::DriverPose_t& p) { p.poseIsValid = false; }, protocol::HeadLockReasonTrackerLost},
		    {"not running", [](vr::DriverPose_t& p) { p.result = vr::TrackingResult_Running_OutOfRange; },
			 protocol::HeadLockReasonTrackerLost},
		    {"rotation only", [](vr::DriverPose_t& p) { p.result = vr::TrackingResult_Fallback_RotationOnly; },
			 protocol::HeadLockReasonTrackerLost},
		    {"disconnected", [](vr::DriverPose_t& p) { p.deviceIsConnected = false; }, protocol::HeadLockReasonTrackerLost},
		    {"nan velocity", [](vr::DriverPose_t& p) { p.vecVelocity[1] = kNaN; }, protocol::HeadLockReasonTrackerLost},
		    {"inf angular velocity", [](vr::DriverPose_t& p) { p.vecAngularVelocity[2] = kInf; }, protocol::HeadLockReasonTrackerLost},
		    {"nan position", [](vr::DriverPose_t& p) { p.vecPosition[0] = kNaN; }, protocol::HeadLockReasonTrackerLost},
		    {"nan rotation", [](vr::DriverPose_t& p) { p.qRotation.x = kNaN; }, protocol::HeadLockReasonTrackerLost},
		};
		for (const Fault& fault : faults)
			CheckFaultHolds(fault);
	}

	void TestStaleTracker()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 12.0);
		const protocol::HeadLockStatus locked = h.Status();
		rig.questError = Iso(Axis(2.8 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.028, 0.0, -0.016));
		rig.Run(0.2);
		rig.Tick();
		rig.trackerAlive = false;
		rig.Run(0.4);
		int moved = 0;
		const vr::DriverPose_t afterStale = rig.hmdOut;
		for (int i = 0; i < 90 * 2; ++i) {
			rig.Tick();
			if (!SameWorldBits(afterStale, rig.hmdOut)) ++moved;
		}
		CHECK(moved == 0);
		const protocol::HeadLockStatus held = h.Status();
		CHECK(held.state == protocol::HeadLockHolding);
		CHECK(held.reason == protocol::HeadLockReasonTrackerStale || held.reason == protocol::HeadLockReasonTrackerLost);
		CHECK(held.trackerAgeMs > 100.0f);
		CHECK(held.holds == locked.holds + 1);
		rig.trackerAlive = true;
		rig.Run(25.0);
		CHECK(rig.ErrorPosMm() < 2.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);
	}

	void TestStalePastOneHundredMs()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 12.0);
		rig.Tick();
		rig.trackerAlive = false;
		bool sawStale = false;
		for (int i = 0; i < 20; ++i) {
			rig.Tick();
			const protocol::HeadLockStatus s = h.Status();
			const double ageMs = (double)s.trackerAgeMs;
			if (s.state == protocol::HeadLockHolding) {
				if (s.reason == protocol::HeadLockReasonTrackerStale) {
					sawStale = true;
					CHECK(ageMs > 100.0);
				}
				else {
					CHECK(s.reason == protocol::HeadLockReasonPairSkew);
					CHECK(ageMs > 25.0);
				}
			}
			else {
				CHECK(ageMs <= 100.0 + kFrame * 1000.0);
			}
		}
		CHECK(sawStale);
	}

	void TestAsynchronousTracker(double phase)
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		rig.trackerEvery = 3;
		rig.trackerPhase = phase;
		rig.Calibrate();
		CHECK(h.Send(MakeConfig(rig.mount)));
		int corrections = 0, skew = 0;
		vr::DriverPose_t before{};
		for (int i = 0; i < 900; ++i) {
			rig.Tick();
			corrections += i != 0 && !SameWorldBits(before, rig.hmdOut);
			before = rig.hmdOut;
			skew += h.Status().reason == protocol::HeadLockReasonPairSkew;
		}
		CHECK(corrections >= 290);
		CHECK(skew == 0);
		CHECK(rig.ErrorPosMm() < 4.0);
	}

	void TestRebaseStatusAndHandback()
	{
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		rig.moving = false;
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorHeadLockTest." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		reader.ReadNewPoses([](const protocol::DriverPoseShmem::AugmentedPose&) {});
		const Iso stable = WorldPose(rig.hmdOut);
		rig.questError = Iso(Axis(12.0 * kDeg, Eigen::Vector3d::UnitY()), {0.15, -0.05, 0.0});
		for (int i = 0; i < 15; ++i) {
			rig.Tick();
			const protocol::HeadLockStatus status = h.Status();
			CHECK(status.state == protocol::HeadLockHolding);
			CHECK(status.reason == protocol::HeadLockReasonOriginPending);
			CHECK(status.rebaseGeneration == 0);
			CHECK(PosErrMm(WorldPose(rig.hmdOut), stable) < 0.01);
		}
		unsigned pendingSamples = 0;
		reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& sample) {
			if (sample.deviceId != 0) return;
			CHECK(sample.pose.poseIsValid && sample.pose.deviceIsConnected && sample.pose.result == vr::TrackingResult_Running_OK);
			CHECK(sample.admission == protocol::PoseAdmission::RecoveringOrigin);
			CHECK(sample.referenceBasisGeneration == 0);
			++pendingSamples;
		});
		CHECK(pendingSamples == 15);
		rig.Run(0.6);
		const protocol::HeadLockStatus rebased = h.Status();
		CHECK(rebased.rebaseGeneration == 1);
		CHECK(rebased.rebaseDeg > 11.9);
		CHECK(rebased.rebaseMm > 50.0);
		CHECK(rebased.innovationMm < 1.0);
		CHECK(rebased.deltaMm < 1.0);
		CHECK(PosErrMm(WorldPose(rig.hmdOut), stable) < 0.01);
		CHECK(RotErrDeg(WorldPose(rig.hmdOut), stable) < 0.01);
		CHECK(h.Send(protocol::DefaultHeadLockConfig()));
		for (int i = 0; i < 50; ++i) {
			rig.Tick();
			CHECK(PosErrMm(WorldPose(rig.hmdOut), stable) < 0.01);
			CHECK(RotErrDeg(WorldPose(rig.hmdOut), stable) < 0.01);
		}
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(h.Status().rebaseGeneration == 1);
		const auto& rotation = rebased.rebaseRotation;
		const auto& position = rebased.rebaseTranslation;
		const Iso basis = Iso({rotation.w, rotation.x, rotation.y, rotation.z}, {position.v[0], position.v[1], position.v[2]});
		const Iso activeFrame = basis * WorldPose(rig.hmdIn);
		vr::DriverPose_t latest{};
		unsigned confirmedSamples = 0;
		reader.ReadNewPoses([&](const protocol::DriverPoseShmem::AugmentedPose& sample) {
			if (sample.deviceId != 0 || sample.admission != protocol::PoseAdmission::Ready) return;
			CHECK(sample.referenceBasisGeneration == 1);
			CHECK(sample.continuityEpoch == 1);
			CHECK(PosErrMm(WorldPose(sample.pose), activeFrame) < 1e-8);
			CHECK(RotErrDeg(WorldPose(sample.pose), activeFrame) < 1e-8);
			latest = sample.pose;
			++confirmedSamples;
		});
		CHECK(confirmedSamples >= 50);
		CHECK(SameWorldBits(latest, rig.hmdOut));
	}

	void TestHmdInvalidPassesThrough()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 12.0);
		rig.hmdValid = false;
		for (int i = 0; i < 10; ++i) {
			rig.Tick();
			CHECK(std::memcmp(&rig.hmdIn, &rig.hmdOut, sizeof rig.hmdIn) == 0);
		}
		const protocol::HeadLockStatus s = h.Status();
		CHECK(s.state == protocol::HeadLockHolding);
		CHECK(s.reason == protocol::HeadLockReasonHmdInvalid);
		rig.hmdValid = true;

		Harness h2;
		Rig rig2(h2);
		StartLocked(h2, rig2, config, 12.0);
		vr::DriverPose_t bad = rig2.hmdIn;
		bad.vecPosition[1] = kNaN;
		vr::DriverPose_t copy = bad;
		h2.driver->HandleDevicePoseUpdated(0, copy);
		CHECK(std::memcmp(&bad, &copy, sizeof bad) == 0);
		bad = rig2.hmdIn;
		bad.qRotation.w = kInf;
		copy = bad;
		h2.driver->HandleDevicePoseUpdated(0, copy);
		CHECK(std::memcmp(&bad, &copy, sizeof bad) == 0);
		rig2.Run(0.5);
		CHECK(h2.Status().state != protocol::HeadLockOff);
	}

	void TestRecoveryHandbackWithoutHmdCallbacks()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		rig.questError = Iso{};
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorHeadLockHandback." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		reader.ReadNewPoses([](const auto&) {});
		const Iso stable = WorldPose(rig.hmdOut);
		rig.hmdValid = false;
		rig.trackerAlive = false;
		rig.Run(0.04);
		CHECK(h.Status().reason == protocol::HeadLockReasonHmdInvalid);
		reader.ReadNewPoses([&](const auto& sample) {
			if (sample.deviceId == 0) CHECK(!sample.pose.poseIsValid && sample.admission == protocol::PoseAdmission::Unavailable);
		});

		rig.hmdValid = true;
		rig.questError.translation.x() = 0.22;
		rig.Tick();
		const auto reason = h.Status().reason;
		CHECK(reason == protocol::HeadLockReasonOriginRecovery || reason == protocol::HeadLockReasonOriginPending);
		CHECK(rig.hmdIn.poseIsValid && rig.hmdOut.poseIsValid);
		CHECK(PosErrMm(WorldPose(rig.hmdOut), stable) < 1e-8);
		reader.ReadNewPoses([&](const auto& sample) {
			if (sample.deviceId != 0) return;
			CHECK(sample.pose.poseIsValid && sample.pose.result == vr::TrackingResult_Running_OK);
			CHECK(sample.admission == protocol::PoseAdmission::RecoveringOrigin);
			CHECK(PosErrMm(WorldPose(sample.pose), WorldPose(rig.hmdIn)) < 1e-8);
		});

		rig.hmdValid = false;
		rig.Tick();
		CHECK(h.Status().reason == protocol::HeadLockReasonHmdInvalid);
		CHECK(h.Send(protocol::DefaultHeadLockConfig()));
		spacecal::hook_gate::Reopen();
		SetTime(rig.t + 0.2);
		h.driver->RunFrame();
		CHECK(h.Status().state == protocol::HeadLockExiting);
		SetTime(rig.t + 11.0);
		h.driver->RunFrame();
		spacecal::hook_gate::Close();
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(h.Status().rebaseGeneration == 0);
		rig.t += 12.0;
		rig.hmdValid = true;
		rig.trackerAlive = true;
		rig.Tick();
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(SameWorldBits(rig.hmdIn, rig.hmdOut));
		int ready = 0;
		reader.ReadNewPoses([&](const auto& sample) {
			if (sample.deviceId == 0 && sample.admission == protocol::PoseAdmission::Ready) {
				CHECK(sample.pose.poseIsValid && sample.continuityEpoch == 1 && sample.referenceBasisGeneration == 0);
				++ready;
			}
		});
		CHECK(ready == 1);
	}

	void TestReferenceEpochTracksContinuity(bool headLockEnabled)
	{
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorHeadLockEpoch." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		if (headLockEnabled)
			StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		else
			rig.Run(0.5);
		auto latest = [&] {
			protocol::DriverPoseShmem::AugmentedPose result{};
			reader.ReadNewPoses([&](const auto& sample) {
				if (sample.deviceId == 0) result = sample;
			});
			return result;
		};
		const uint32_t epoch = latest().continuityEpoch;
		const auto expectReady = [&](uint32_t expectedEpoch) {
			rig.Tick();
			const auto sample = latest();
			CHECK(sample.admission == protocol::PoseAdmission::Ready);
			CHECK(sample.continuityEpoch == expectedEpoch);
		};
		for (int i = 0; i < 5; ++i) {
			vr::DriverPose_t fault = rig.hmdIn;
			if (i == 0) fault.poseIsValid = false;
			if (i == 1) fault.result = vr::TrackingResult_Running_OutOfRange;
			if (i == 2) fault.poseTimeOffset = -0.2;
			if (i == 3) fault.poseTimeOffset = -0.04;
			protocol::SetDeviceTransform transform(0, false);
			transform.quash = i == 4;
			h.driver->SetDeviceTransform(transform);
			SetTime(rig.t);
			h.driver->HandleDevicePoseUpdated(0, fault);
			const auto sample = latest();
			const bool clockChecked = i != 3 || headLockEnabled;
			CHECK(sample.admission == (clockChecked ? protocol::PoseAdmission::Unavailable : protocol::PoseAdmission::Ready));
			transform.quash = false;
			h.driver->SetDeviceTransform(transform);
			expectReady(epoch);
		}

		spacecal::hook_gate::Reopen();
		rig.t += 0.15;
		SetTime(rig.t);
		h.driver->RunFrame();
		expectReady(epoch);
		rig.t += hl::kGapSeconds + 0.05;
		SetTime(rig.t);
		h.driver->RunFrame();
		expectReady(epoch + 1);
		spacecal::hook_gate::Close();

		rig.rotateHmdDriver = true;
		rig.hmdWorldFromDriver = Axis(10.0 * kDeg, Eigen::Vector3d::UnitY());
		expectReady(epoch + 2);
		expectReady(epoch + 2);
		CHECK(h.Status().rebaseGeneration == 0);
	}

	void TestStandbyResumesInConfirmedBasis(bool callbacks, bool trackerHealthy, double trackerDelay = 0.0, bool shifted = false,
	                                        bool trackerFault = false, bool exitBeforeConfirmation = false)
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		rig.questError = Iso{};
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		rig.questError.translation.x() = 0.09;
		rig.Run(0.8);
		const auto before = h.Status();
		CHECK(before.rebaseGeneration == 1);
		const Iso original = WorldPose(rig.hmdOut);
		rig.trackerAlive = false;
		rig.hmdValid = false;
		if (callbacks) {
			rig.Run(60.0);
		}
		else {
			spacecal::hook_gate::Reopen();
			rig.t += 60.0;
			SetTime(rig.t);
			h.driver->RunFrame();
			spacecal::hook_gate::Close();
		}
		CHECK(h.Status().reason == protocol::HeadLockReasonHmdInvalid);

		double lagMm = 0.0, lagDeg = 0.0, stepMm = 0.0, stepDeg = 0.0;
		int bridgeFrames = 0;
		Iso previous, truth;
		const Iso shift(Axis(6.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.10, 0, 0));
		const Iso driverOrigin = shifted ? rig.questError * shift * Inverse(rig.questError)
		                                 : Iso(Eigen::Quaterniond::Identity(), {0, callbacks ? 0.15 : 0.0, 0});
		const bool expectRebase =
		    shifted && trackerHealthy && !trackerFault && !exitBeforeConfirmation && trackerDelay + 0.25 < hl::kOriginPendingSeconds;
		double oneSecondError = 0.0;
		protocol::DriverPoseShmem reader;
		if (trackerFault) {
			auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
			const std::string mapping = "Local\\SpaceCalibratorWakeQuarantine." + std::to_string(GetCurrentProcessId());
			CHECK(writer.Create(mapping.c_str()));
			reader.Open(mapping.c_str());
		}
		for (int i = 0; i < (shifted ? 361 : 320); ++i) {
			const double elapsed = i * kFrame;
			SetTime(rig.t + elapsed);
			if (exitBeforeConfirmation && i == 8) CHECK(h.Send(protocol::DefaultHeadLockConfig()));
			truth = Iso(Axis((30 + 6 * elapsed) * kDeg, Eigen::Vector3d::UnitY()) * original.rotation,
			            original.translation + Eigen::Vector3d(0.3 + 0.02 * elapsed, 0, 0));
			if (trackerHealthy || callbacks) {
				vr::DriverPose_t tracker = BasePose();
				SetLocal(tracker, Inverse(rig.calibration) * truth * rig.mount);
				tracker.poseIsValid = trackerHealthy && elapsed >= trackerDelay;
				if (trackerFault) tracker.vecPosition[2] += 3.0;
				h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			}
			vr::DriverPose_t head = BasePose();
			const auto& q = driverOrigin.rotation;
			head.qWorldFromDriverRotation = {q.w(), q.x(), q.y(), q.z()};
			for (int axis = 0; axis < 3; ++axis)
				head.vecWorldFromDriverTranslation[axis] = driverOrigin.translation[axis];
			SetLocal(head, shifted ? rig.questError * truth : Inverse(driverOrigin) * rig.questError * truth);
			h.driver->HandleDevicePoseUpdated(0, head);
			if (trackerFault && i == 60) {
				int samples = 0;
				reader.ReadNewPoses([&](const auto& sample) {
					if (sample.deviceId != 0) return;
					CHECK(sample.pose.poseIsValid);
					if (sample.admission == protocol::PoseAdmission::RecoveringOrigin) ++samples;
				});
				CHECK(samples == i + 1);
			}
			const Iso output = WorldPose(head);
			if (shifted && elapsed < trackerDelay + 0.25) CHECK(h.Status().rebaseGeneration == before.rebaseGeneration);
			if (i == 90) oneSecondError = PosErrMm(output, truth);
			if (i > 0 && elapsed < trackerDelay && shifted) {
				CHECK(PosErrMm(output, shift * truth) < 0.05);
				CHECK(RotErrDeg(output, shift * truth) < 0.01);
			}
			lagMm = std::max(lagMm, PosErrMm(output, truth));
			lagDeg = std::max(lagDeg, RotErrDeg(output, truth));
			if (i != 0) {
				stepMm = std::max(stepMm, PosErrMm(output, previous));
				stepDeg = std::max(stepDeg, RotErrDeg(output, previous));
			}
			previous = output;
			bridgeFrames += h.Status().reason == protocol::HeadLockReasonOriginRecovery;
		}
		std::printf("standby callbacks %d, healthy tracker %d: %d bridge frames, %.3f mm / %.3f deg lag, %.3f mm / %.3f deg largest step\n",
		            callbacks, trackerHealthy, bridgeFrames, lagMm, lagDeg, stepMm, stepDeg);
		if (shifted) {
			const auto status = h.Status();
			std::printf("standby origin, delay %.2f s, fault %d: generation %u -> %u, %.3f mm at 1 s, %.3f mm / %.3f deg at 4 s\n",
			            trackerDelay, trackerFault, before.rebaseGeneration, status.rebaseGeneration, oneSecondError,
			            PosErrMm(previous, truth), RotErrDeg(previous, truth));
			CHECK(status.rebaseGeneration == before.rebaseGeneration + (expectRebase ? 1 : 0));
			const Iso expectedBasis = (expectRebase ? Inverse(shift) : Iso{}) * Inverse(rig.questError);
			const auto& b = status.rebaseRotation;
			const auto& t = status.rebaseTranslation;
			const Iso actualBasis({b.w, b.x, b.y, b.z}, {t.v[0], t.v[1], t.v[2]});
			CHECK(PosErrMm(expectedBasis, actualBasis) < 0.05 && RotErrDeg(expectedBasis, actualBasis) < 0.01);
			if (expectRebase) CHECK(oneSecondError < 0.1 && PosErrMm(previous, truth) < 0.1 && RotErrDeg(previous, truth) < 0.025);
			if (trackerFault) CHECK(status.state == protocol::HeadLockOff && status.reason == protocol::HeadLockReasonMountUnverified);
			if (exitBeforeConfirmation) CHECK(status.state == protocol::HeadLockOff);
			return;
		}
		CHECK(bridgeFrames == 0);
		CHECK(lagMm < 0.1 && lagDeg < 0.02);
		CHECK(stepMm < 0.23 && stepDeg < 0.07);
		CHECK(h.Status().rebaseGeneration == before.rebaseGeneration);
		CHECK(h.Send(protocol::DefaultHeadLockConfig()));
		vr::DriverPose_t last{};
		for (int i = 320; i < 400; ++i) {
			SetTime(rig.t + i * kFrame);
			last = BasePose();
			SetLocal(last, rig.questError * truth);
			h.driver->HandleDevicePoseUpdated(0, last);
			CHECK(PosErrMm(WorldPose(last), truth) < 0.1);
		}
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(h.Status().rebaseGeneration == before.rebaseGeneration);
		CHECK(PosErrMm(WorldPose(last), truth) < 0.01);
	}

	void TestRecenterDuringRelease(bool second, double hitch, int trackerFrame, bool exit, bool opposing = false, bool reconnect = false)
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		rig.questError = Iso{};
		const auto config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 2.0);
		const Iso start = WorldPose(rig.hmdOut);
		Iso previous = start, truth, desired;
		double peakMm = 0.0, peakDeg = 0.0;
		for (int i = 0; i < 850; ++i) {
			const double elapsed = i * kFrame + (i >= 276 ? hitch : 0.0);
			SetTime(rig.t + elapsed);
			if (exit && i == 269) CHECK(h.Send(protocol::DefaultHeadLockConfig()));
			if (reconnect && i == 271) CHECK(h.Send(config));
			const double motion = std::max(0.0, elapsed - 3.0);
			truth = Iso(Axis(motion * 6.0 * kDeg, Eigen::Vector3d::UnitY()) * start.rotation,
			            start.translation + Eigen::Vector3d(0.02 * motion, 0, 0));
			vr::DriverPose_t tracker = BasePose();
			SetLocal(tracker, Inverse(rig.calibration) * truth * rig.mount);
			tracker.poseIsValid = trackerFrame >= 0 && i >= trackerFrame;
			h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			double x = 0.12, degrees = 6.0;
			if (second && i >= (exit ? 268 : 276)) {
				x = 0.17;
				degrees = 9.0;
			}
			if (opposing && i >= (exit ? 271 : 279)) {
				x = -0.08;
				degrees = -8.0;
			}
			const Iso origin(Axis(degrees * kDeg, Eigen::Vector3d::UnitY()), {x, 0.0, 0.0});
			desired = origin * truth;
			vr::DriverPose_t head = BasePose();
			head.vecWorldFromDriverTranslation[0] = x;
			head.qWorldFromDriverRotation = {origin.rotation.w(), 0.0, origin.rotation.y(), 0.0};
			SetLocal(head, truth);
			h.driver->HandleDevicePoseUpdated(0, head);
			const Iso output = WorldPose(head);
			if (i == 276 && hitch + kFrame > hl::kGapSeconds) {
				CHECK(PosErrMm(output, desired) < 0.01 && RotErrDeg(output, desired) < 0.01);
			}
			else {
				peakMm = std::max(peakMm, PosErrMm(previous, output));
				peakDeg = std::max(peakDeg, RotErrDeg(previous, output));
			}
			previous = output;
		}
		const auto status = h.Status();
		std::printf("release second %d opposing %d hitch %.3f tracker frame %d exit %d reconnect %d: %.3f mm / %.3f deg, generation %u\n",
		            second, opposing, hitch, trackerFrame, exit, reconnect, peakMm, peakDeg, status.rebaseGeneration);
		CHECK(peakMm < 55.1 && peakDeg < 5.8);
		CHECK(status.rebaseGeneration == (trackerFrame >= 0 ? 1U : 0U));
		if (trackerFrame >= 0) {
			const Iso expectedBasis = truth * Inverse(desired);
			const auto& b = status.rebaseRotation;
			const auto& t = status.rebaseTranslation;
			const Iso basis({b.w, b.x, b.y, b.z}, {t.v[0], t.v[1], t.v[2]});
			CHECK(PosErrMm(expectedBasis, basis) < 0.05 && RotErrDeg(expectedBasis, basis) < 0.01);
		}
		if (exit && !reconnect) CHECK(status.state == protocol::HeadLockOff);
		CHECK(status.reason != protocol::HeadLockReasonOriginRecovery && status.reason != protocol::HeadLockReasonOriginPending);
		const Iso expected = trackerFrame >= 0 ? truth : desired;
		std::printf("release final error %.4f mm / %.4f deg\n", PosErrMm(previous, expected), RotErrDeg(previous, expected));
		CHECK(PosErrMm(previous, expected) < 0.1 && RotErrDeg(previous, expected) < 0.025);
	}

	std::array<Iso, 84> TestLocalStepDuringRelease(double translation, double rotation, int notificationDelay, bool physical = false)
	{
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		rig.moving = false;
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		const Iso start = WorldPose(rig.hmdOut);
		const Iso first(Axis(6.0 * kDeg, Eigen::Vector3d::UnitY()), {0.12, 0, 0});
		Iso previous = start, desired;
		std::array<Iso, 84> trajectory;
		constexpr int secondStep = 269;
		double peakMm = 0, peakDeg = 0;
		for (int i = 0; i < secondStep + static_cast<int>(trajectory.size()); ++i) {
			SetTime(rig.t + i * kFrame);
			if (notificationDelay >= 0 && i == secondStep + notificationDelay)
				((*h.driver).*Get(driver_access::ProviderOriginEvent{})).store(FakeClock());
			vr::DriverPose_t tracker = BasePose();
			tracker.poseIsValid = false;
			h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			desired = first * start;
			if (i >= secondStep) {
				if (physical || translation == 0.0) {
					desired.translation.z() += translation;
					desired.rotation = Axis(rotation * kDeg, Eigen::Vector3d::UnitY()) * desired.rotation;
				}
				else {
					desired = Iso(Axis((6.0 + rotation) * kDeg, Eigen::Vector3d::UnitY()), {0.12 + translation, 0, 0}) * start;
				}
			}
			vr::DriverPose_t head = BasePose();
			head.vecWorldFromDriverTranslation[0] = first.translation.x();
			head.qWorldFromDriverRotation = {first.rotation.w(), 0, first.rotation.y(), 0};
			SetLocal(head, Inverse(first) * desired);
			h.driver->HandleDevicePoseUpdated(0, head);
			const Iso output = WorldPose(head);
			if (i + 1 == secondStep) CHECK(h.Status().reason == protocol::HeadLockReasonOriginRecovery);
			if (i >= secondStep) {
				trajectory[i - secondStep] = output;
				peakMm = std::max(peakMm, PosErrMm(previous, output));
				peakDeg = std::max(peakDeg, RotErrDeg(previous, output));
			}
			previous = output;
		}
		const auto status = h.Status();
		std::printf("local step %.3f m / %.1f deg, notification %+d, physical %d: peak %.3f mm / %.3f deg\n", translation, rotation,
		            notificationDelay, physical, peakMm, peakDeg);
		CHECK(peakMm <= (physical ? 54.0 : 50.01) && peakDeg <= (physical ? 7.01 : 5.01));
		CHECK(status.rebaseGeneration == 0 && status.absorbedJumps == 0);
		CHECK(PosErrMm(previous, desired) < 0.01 && RotErrDeg(previous, desired) < 0.01);
		return trajectory;
	}

	void TestLocalRecenterNotificationTiming(double translation, double rotation)
	{
		const auto onTime = TestLocalStepDuringRelease(translation, rotation, 0);
		for (int delay : {1, 6, -1}) {
			const auto delayed = TestLocalStepDuringRelease(translation, rotation, delay);
			for (size_t i = 0; i < onTime.size(); ++i)
				CHECK(PosErrMm(delayed[i], onTime[i]) < 1e-6 && RotErrDeg(delayed[i], onTime[i]) < 1e-5);
		}
	}

	struct ReleaseNotificationResult
	{
		std::array<Iso, 325> trajectory;
		int firstReady = -1;
		int recoveringAfterReady = 0;
		int confirmationFrame = -1;
		uint32_t finalEpoch = 0;
	};

	enum class SeparateRecenter
	{
		None,
		Local,
		DriverOrigin
	};

	ReleaseNotificationResult RunReleaseNotification(int discontinuity, std::initializer_list<int> notifications,
	                                                 SeparateRecenter separate = SeparateRecenter::None)
	{
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		rig.moving = false;
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorReleaseNotification." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		const Iso start = WorldPose(rig.hmdOut);
		const Iso origin(Axis(6.0 * kDeg, Eigen::Vector3d::UnitY()), {0.12, 0, 0});
		const Iso newOrigin(Axis(-8.0 * kDeg, Eigen::Vector3d::UnitY()), {0.09, 0, 0});
		constexpr int newJump = 8, trackerReturn = 24;
		ReleaseNotificationResult result;
		Iso expected;
		for (int i = 0; i < discontinuity + static_cast<int>(result.trajectory.size()); ++i) {
			const int frame = i - discontinuity;
			SetTime(rig.t + i * kFrame);
			if (std::find(notifications.begin(), notifications.end(), frame) != notifications.end())
				((*h.driver).*Get(driver_access::ProviderOriginEvent{})).store(FakeClock());
			Iso raw = origin * start;
			if (frame >= 0) {
				raw.translation.x() -= 0.056;
				raw.translation.z() += 0.008 * std::min(frame, 47);
			}
			const Iso truth = Inverse(origin) * raw;
			vr::DriverPose_t tracker = BasePose();
			tracker.poseIsValid = separate == SeparateRecenter::DriverOrigin && frame >= trackerReturn;
			if (tracker.poseIsValid) SetLocal(tracker, Inverse(rig.calibration) * truth * rig.mount);
			h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			const bool changeDriverOrigin = separate == SeparateRecenter::DriverOrigin && frame >= newJump;
			const Iso rawOrigin = changeDriverOrigin ? newOrigin * origin : origin;
			if (changeDriverOrigin) raw = newOrigin * raw;
			if (separate == SeparateRecenter::Local && frame >= newJump) raw.translation.x() += 0.20;
			expected = changeDriverOrigin ? truth : raw;
			vr::DriverPose_t head = BasePose();
			for (int axis = 0; axis < 3; ++axis)
				head.vecWorldFromDriverTranslation[axis] = rawOrigin.translation[axis];
			head.qWorldFromDriverRotation = {rawOrigin.rotation.w(), 0, rawOrigin.rotation.y(), 0};
			SetLocal(head, Inverse(rawOrigin) * raw);
			h.driver->HandleDevicePoseUpdated(0, head);
			protocol::DriverPoseShmem::AugmentedPose latest{};
			reader.ReadNewPoses([&](const auto& sample) {
				if (sample.deviceId == 0) latest = sample;
			});
			CHECK(latest.pose.poseIsValid);
			if (frame == -1) CHECK(latest.admission == protocol::PoseAdmission::RecoveringOrigin);
			if (frame < 0) continue;
			result.trajectory[frame] = WorldPose(head);
			if (result.firstReady < 0 && latest.admission == protocol::PoseAdmission::Ready) result.firstReady = frame;
			if (result.firstReady >= 0 && latest.admission == protocol::PoseAdmission::RecoveringOrigin) ++result.recoveringAfterReady;
			result.finalEpoch = latest.continuityEpoch;
			if (separate != SeparateRecenter::None && frame == newJump) {
				CHECK(latest.admission == protocol::PoseAdmission::RecoveringOrigin);
				CHECK(PosErrMm(result.trajectory[frame], result.trajectory[frame - 1]) < 51.0);
			}
			if (result.confirmationFrame < 0 && latest.referenceBasisGeneration > 0) result.confirmationFrame = frame;
		}
		const auto status = h.Status();
		const bool confirmed = separate == SeparateRecenter::DriverOrigin;
		CHECK(status.rebaseGeneration == uint32_t(confirmed) && status.absorbedJumps == uint32_t(confirmed));
		CHECK(PosErrMm(result.trajectory.back(), expected) < 0.1 && RotErrDeg(result.trajectory.back(), expected) < 0.025);
		return result;
	}

	void TestNewRecenterAfterRelease()
	{
		for (auto recenter : {SeparateRecenter::Local, SeparateRecenter::DriverOrigin}) {
			const auto result = RunReleaseNotification(270, {4, 6, 12}, recenter);
			std::printf("separate recenter %d: Ready +%d, %d new recovery, epoch %u, confirmed at %+d\n", int(recenter), result.firstReady,
			            result.recoveringAfterReady, result.finalEpoch, result.confirmationFrame);
			CHECK(result.firstReady >= 0 && result.firstReady < 65 && result.finalEpoch >= 1);
			if (recenter == SeparateRecenter::Local)
				CHECK(result.confirmationFrame == -1);
			else
				CHECK(result.confirmationFrame >= 24 + 23 && result.confirmationFrame <= 24 + 25);
		}
	}

	void TestNotificationDoesNotReopenReleasedOrigin(int discontinuity)
	{
		const auto control = RunReleaseNotification(discontinuity, {});
		CHECK(control.firstReady >= 0 && control.firstReady < 30 && control.recoveringAfterReady == 0 && control.finalEpoch == 1);
		for (const auto notifications : {std::initializer_list<int>{-1}, {0}, {1}, {2}, {6}, {20}, {30}, {0, 6, 20}, {6, 20, 24}}) {
			const auto result = RunReleaseNotification(discontinuity, notifications);
			double peakMm = 0.0, peakDeg = 0.0;
			for (size_t i = 0; i < control.trajectory.size(); ++i) {
				peakMm = std::max(peakMm, PosErrMm(result.trajectory[i], control.trajectory[i]));
				peakDeg = std::max(peakDeg, RotErrDeg(result.trajectory[i], control.trajectory[i]));
			}
			std::printf("56 mm release at %d, notification %+d (%zu total): %.3f mm / %.3f deg divergence, Ready +%d, %d extra recovery, "
			            "epoch %u\n",
			            discontinuity, *notifications.begin(), notifications.size(), peakMm, peakDeg, result.firstReady,
			            result.recoveringAfterReady, result.finalEpoch);
			CHECK(peakMm < 1e-6 && peakDeg < 1e-5);
			CHECK(result.firstReady == control.firstReady && result.recoveringAfterReady == 0 && result.finalEpoch == control.finalEpoch);
		}
	}

	void TestBridgeCaptureOrder()
	{
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		rig.moving = false;
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorBridgeClock." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		const Iso start = WorldPose(rig.hmdOut);
		Iso previous = start;
		double previousCapture = 0.0;
		for (int i = 0; i < 350; ++i) {
			SetTime(rig.t + i * kFrame);
			vr::DriverPose_t tracker = BasePose();
			tracker.poseIsValid = false;
			h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			vr::DriverPose_t head = BasePose();
			head.vecWorldFromDriverTranslation[0] = 0.18;
			const bool duplicate = i == 22 || i == 276;
			const bool reversed = i == 23 || i == 277;
			if (reversed) head.vecWorldFromDriverTranslation[0] += 0.025;
			if (duplicate || reversed)
				head.poseTimeOffset = previousCapture - TimeSeconds() - (reversed ? 1e-9 : 0.0);
			else
				previousCapture = TimeSeconds();
			SetLocal(head, start);
			h.driver->HandleDevicePoseUpdated(0, head);
			const Iso output = WorldPose(head);
			protocol::DriverPoseShmem::AugmentedPose latest{};
			reader.ReadNewPoses([&](const auto& sample) {
				if (sample.deviceId == 0) latest = sample;
			});
			if (duplicate || reversed) {
				std::printf("bridge capture %d: %.3f mm, admission %u\n", i, PosErrMm(output, previous), unsigned(latest.admission));
				CHECK(latest.admission == protocol::PoseAdmission::Unavailable);
				CHECK(PosErrMm(output, previous) < (reversed ? 25.01 : 0.0001));
			}
			if (i == 24 || i == 278) {
				CHECK(latest.admission != protocol::PoseAdmission::Unavailable);
				CHECK(PosErrMm(output, previous) > 0 && PosErrMm(output, previous) < 50.01);
			}
			previous = output;
		}
		CHECK(h.Status().rebaseGeneration == 0);
		CHECK(std::abs(previous.translation.x() - start.translation.x() - 0.18) < 1e-7);
	}

	enum class HandbackPoll
	{
		Live,
		Cached,
		Stalled,
		Resumed,
		Missing
	};

	void TestDriverControllerHandback(double metres, HandbackPoll poll, bool reselect)
	{
		using namespace spacecal;
		Harness h;
		Rig rig(h);
		rig.questError = Iso{};
		rig.moving = false;
		auto& writer = (*h.driver).*Get(driver_access::ProviderPoseMemory{});
		const std::string mapping = "Local\\SpaceCalibratorControllerExit." + std::to_string(GetCurrentProcessId());
		CHECK(writer.Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		HeadLockController controller;
		controller.SetMode(CalibrationMode::HeadLock, 0.0);
		controller.Start();
		HeadLockObservation observation;
		observation.running = observation.filterActive = true;
		observation.sigmaRotDeg = observation.sigmaPosMm = 0.0;
		observation.calibration.translation().x() = 0.125;
		for (int i = 1; i <= 6; ++i) {
			observation.time = rig.t - (7 - i) * kFrame;
			observation.batchCount = i;
			controller.Observe(observation);
		}
		CHECK(controller.Frozen());
		const Iso start = WorldPose(rig.hmdOut);
		Iso previous = start;
		double overlayOff = -1, driverOff = -1, peakMm = 0, firstPair = -1;
		int transforms = 0, unlocks = 0;
		PoseCallbacks reference, target;
		protocol::HeadLockStatus cached{};
		constexpr int disable = 280;
		for (int i = 0; i < 2550; ++i) {
			const int frame = i - disable;
			const double elapsed = frame * kFrame;
			observation.time = rig.t + i * kFrame;
			SetTime(observation.time);
			if (frame == 0) controller.SetMode(CalibrationMode::Continuous, observation.time);
			if ((reselect && (frame == 100 || frame == 950)) || (poll == HandbackPoll::Stalled && frame == 1100)) {
				controller.DriverDisconnected(observation.time);
				controller.DriverDisconnected(observation.time);
			}
			if (reselect && frame == 920) controller.SetMode(CalibrationMode::HeadLock, observation.time);
			if (poll == HandbackPoll::Resumed && frame == 943) {
				controller.SetMode(CalibrationMode::HeadLock, observation.time);
				controller.Start();
			}
			if (controller.TakeUnlock()) {
				++unlocks;
				CHECK(!controller.TakeUnlock());
				Eigen::AffineCompact3d handed;
				if (controller.TakeHandback(handed)) {
					++transforms;
					CHECK(handed.matrix() == observation.calibration.matrix());
				}
				CHECK(!controller.Config(kTracker).enable && h.Send(controller.Config(kTracker)));
			}
			const Iso raw(Axis(6.0 * kDeg, Eigen::Vector3d::UnitY()) * start.rotation,
			              start.translation + Eigen::Vector3d(metres + 0.0002 * std::max(0, frame), 0, 0));
			vr::DriverPose_t tracker = BasePose();
			tracker.poseIsValid = frame >= 0;
			SetLocal(tracker, Inverse(rig.calibration) * raw * rig.mount);
			h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			vr::DriverPose_t head = BasePose();
			SetLocal(head, raw);
			h.driver->HandleDevicePoseUpdated(0, head);
			const Iso output = WorldPose(head);
			peakMm = std::max(peakMm, PosErrMm(previous, output));
			previous = output;
			const auto status = h.Status();
			if (frame >= 0 && status.state == protocol::HeadLockOff && driverOff < 0) driverOff = elapsed;
			if (frame == 0 || (poll == HandbackPoll::Stalled && frame <= 1035)) cached = status;
			if (frame >= 0 && frame % 23 == 0 && controller.StatusWanted() && poll != HandbackPoll::Missing) {
				const bool live = poll == HandbackPoll::Live || (poll == HandbackPoll::Resumed && frame >= 943);
				controller.NoteDriverStatus(live ? status : cached, observation.time);
				if (poll == HandbackPoll::Resumed && frame >= 943 && status.state == protocol::HeadLockExiting)
					CHECK(controller.HandbackActive());
			}
			++observation.batchCount;
			const auto action = controller.Observe(observation);
			if (action == HeadLockController::Action::Lock) {
				CHECK(status.state == protocol::HeadLockOff);
				CHECK(h.Send(controller.Config(kTracker)));
			}
			if (frame >= 0 && !controller.HandbackActive() && overlayOff < 0) overlayOff = elapsed;
			reader.ReadNewPoses([&](const auto& sample) {
				if (sample.deviceId == kTracker) target.Push(TimeSeconds(), sample);
				if (sample.deviceId == 0) reference.Push(static_cast<double>(sample.sample_time.QuadPart) / Frequency(), sample);
			});
			MatchedPoses pair;
			if (frame >= 0 && reference.Match(target, TimeSeconds(), pair) == PairAvailability::Fresh) {
				if (firstPair < 0) firstPair = elapsed;
				CHECK(PosErrMm(WorldPose(pair.reference), raw) < 1e-6 && RotErrDeg(WorldPose(pair.reference), raw) < 1e-5);
			}
			const bool relockWanted = reselect || poll == HandbackPoll::Resumed;
			if (driverOff >= 0 && overlayOff >= 0 && (!relockWanted || (controller.Frozen() && status.state != protocol::HeadLockOff)))
				break;
		}
		std::printf("%.2f m handback poll %d reselect %d: driver %.3f s, controller %.3f s, raw pair %.3f s, peak %.3f mm\n", metres,
		            static_cast<int>(poll), reselect, driverOff, overlayOff, firstPair, peakMm);
		CHECK(unlocks >= 1 && unlocks <= 3 && transforms == 1);
		CHECK(!(reselect || poll == HandbackPoll::Resumed) || controller.Frozen());
		CHECK(firstPair >= 0 && firstPair < 3.1 && peakMm < 50.21);
		CHECK(driverOff >= 0.0 && driverOff < 3.0);
		CHECK(overlayOff >= driverOff && overlayOff <= 10.02);
	}

	protocol::Response CallTestPipe(HANDLE pipe, const protocol::Request& request)
	{
		protocol::Response response{};
		CHECK(driver_test::Exchange(pipe, request, response));
		return response;
	}

	void TestOwnerDisconnectPreservesConfirmedBasis(bool releasing)
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		rig.questError = Iso{};
		rig.Calibrate();
		rig.Run(0.5);
		auto& server = *h.driver.*Get(driver_access::ProviderServer{});
		const bool started = server.Run();
		CHECK(started);
		if (!started) return;
		auto owner = driver_test::ConnectPipe();
		CHECK(owner);
		if (!owner) {
			server.Stop();
			return;
		}
		protocol::Request enable(protocol::RequestSetHeadLock);
		enable.setHeadLock = MakeConfig(rig.mount);
		CHECK(CallTestPipe(owner.get(), enable).type == protocol::ResponseSuccess);
		rig.Run(2.0);
		rig.questError.translation.x() = 0.09;
		rig.Run(0.6);
		const auto confirmed = h.Status();
		CHECK(confirmed.rebaseGeneration == 1);
		const auto& rotation = confirmed.rebaseRotation;
		const auto& translation = confirmed.rebaseTranslation;
		const Iso basis = Iso({rotation.w, rotation.x, rotation.y, rotation.z}, {translation.v[0], translation.v[1], translation.v[2]});
		rig.questError.translation.y() = 0.09;
		if (releasing) {
			rig.useTrackerFault = true;
			rig.trackerFault.poseIsValid = false;
			rig.Run(hl::kOriginBridgeSeconds - 0.05);
			CHECK(h.Status().reason == protocol::HeadLockReasonOriginRecovery);
		}
		else {
			rig.Tick();
			CHECK(h.Status().reason == protocol::HeadLockReasonOriginPending);
		}
		owner.reset();

		auto reconnect = driver_test::ConnectPipe();
		CHECK(reconnect);
		if (reconnect) {
			CHECK(CallTestPipe(reconnect.get(), protocol::Request(protocol::RequestHandshake)).protocol.version == protocol::Version);
			rig.hmdValid = false;
			const ULONGLONG deadline = GetTickCount64() + 2000;
			do {
				rig.Tick();
				if (h.Status().state == protocol::HeadLockExiting) break;
				SwitchToThread();
			} while (GetTickCount64() < deadline);
			CHECK(h.Status().state == protocol::HeadLockExiting);
			SetTime(rig.t + 9.0);
			spacecal::hook_gate::Reopen();
			h.driver->RunFrame();
			spacecal::hook_gate::Close();
			const auto response = CallTestPipe(reconnect.get(), protocol::Request(protocol::RequestGetHeadLockStatus));
			CHECK(response.type == protocol::ResponseHeadLockStatus);
			CHECK(response.headLockStatus.state == protocol::HeadLockOff);
			CHECK(response.headLockStatus.rebaseGeneration == 1);
			rig.t += 10.0;
			rig.hmdValid = true;
			rig.Tick();
			const Iso recovered = WorldPose(rig.hmdOut);
			const Iso expected = basis * WorldPose(rig.hmdIn);
			CHECK(PosErrMm(expected, recovered) < 1e-7);
			CHECK(RotErrDeg(expected, recovered) < 1e-7);
		}
		reconnect.reset();
		server.Stop();
	}

	void TestDisableRampsOut()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 25.0);
		const protocol::HeadLockStatus locked = h.Status();
		CHECK(locked.state == protocol::HeadLockLocked);
		const double startMm = locked.deltaMm;
		const double startDeg = locked.deltaDeg;
		CHECK(startMm > 10.0);

		CHECK(h.Send(MakeConfig(rig.mount, kTracker, false)));
		Iso prev = WorldPose(rig.hmdOut);
		double worstPos = 0.0, worstRot = 0.0;
		bool sawExiting = false;
		int frames = 0;
		while (frames < 90 * 10) {
			rig.Tick();
			++frames;
			const protocol::HeadLockStatus s = h.Status();
			if (s.state == protocol::HeadLockExiting) sawExiting = true;
			const Iso cur = WorldPose(rig.hmdOut);
			worstPos = std::fmax(worstPos, (cur.translation - prev.translation).norm());
			worstRot = std::fmax(worstRot, cur.rotation.angularDistance(prev.rotation));
			prev = cur;
			if (s.state == protocol::HeadLockOff) break;
		}
		const double capPos = (double)config.slewPosMmPerSec * 0.001 * kFrame;
		const double capRot = (double)config.slewRotDegPerSec * kDeg * kFrame;
		std::printf("exit: %d frames from %.2f mm %.3f deg, worst step %.4f mm (cap %.4f) %.5f deg (cap %.5f)\n", frames, startMm, startDeg,
		            worstPos * 1000.0, capPos * 1000.0, worstRot / kDeg, capRot / kDeg);
		CHECK(sawExiting);
		CHECK(worstPos <= capPos * 1.1 + 1e-6);
		CHECK(worstRot <= capRot * 1.1 + 1e-6);
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(h.Status().deltaMm == 0.0f);
		CHECK(frames < 90 * 10);
		rig.Run(0.5);
		CHECK(SameWorldBits(rig.hmdIn, rig.hmdOut));
		CHECK(std::memcmp(&rig.hmdIn, &rig.hmdOut, sizeof rig.hmdIn) == 0);
		CHECK(rig.untouchedViolations == 0);
		CHECK(rig.trackerMismatch == 0);
	}

	void TestReenableDuringExitIsContinuous()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 25.0);
		CHECK(h.Send(MakeConfig(rig.mount, kTracker, false)));
		rig.Run(0.5);
		CHECK(h.Status().state == protocol::HeadLockExiting);
		const Iso before = WorldPose(rig.hmdOut);
		CHECK(h.Send(config));
		rig.Tick();
		const Iso after = WorldPose(rig.hmdOut);
		CHECK(h.Status().state == protocol::HeadLockExiting);
		CHECK(PosErrMm(before, after) < 1.0);
		CHECK(RotErrDeg(before, after) < 0.1);
		rig.Run(25.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);
		CHECK(rig.ErrorPosMm() < 1.0);
	}

	void TestOldValidHmdKeepsCorrection()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		StartLocked(h, rig, MakeConfig(rig.mount), 12.0);
		const Iso correction = WorldPose(rig.hmdOut) * Inverse(WorldPose(rig.hmdIn));
		CHECK(correction.translation.norm() > 0.005);
		for (double offset : {-0.101, 0.15}) {
			auto pose = rig.hmdIn;
			pose.poseTimeOffset = offset;
			pose.vecPosition[1] += 0.004;
			const Iso raw = WorldPose(pose);
			rig.t += kFrame;
			SetTime(rig.t);
			CHECK(h.driver->HandleDevicePoseUpdated(0, pose));
			CHECK(pose.poseIsValid && PosErrMm(WorldPose(pose), correction * raw) < 1e-7);
			CHECK(RotErrDeg(WorldPose(pose), correction * raw) < 1e-7);
			CHECK(h.Status().reason == protocol::HeadLockReasonHmdInvalid);
		}
	}

	void TestTrackerContinuityEpoch()
	{
		Harness h;
		const std::string mapping = "Local\\SpaceCalibratorTrackerEpoch." + std::to_string(GetCurrentProcessId());
		CHECK(((*h.driver).*Get(driver_access::ProviderPoseMemory{})).Create(mapping.c_str()));
		protocol::DriverPoseShmem reader;
		reader.Open(mapping.c_str());
		auto pose = BasePose();
		int frame = 0;
		const auto submit = [&](uint32_t epoch, bool ready) {
			SetTime(1.0 + frame++ * kFrame);
			vr::DriverPose_t output = pose;
			h.driver->HandleDevicePoseUpdated(kTracker, output);
			unsigned count = 0;
			reader.ReadNewPoses([&](const auto& sample) {
				++count;
				CHECK(sample.deviceId == kTracker && sample.referenceBasisGeneration == 0);
				CHECK(sample.continuityEpoch == epoch);
				CHECK(sample.admission == (ready ? protocol::PoseAdmission::Ready : protocol::PoseAdmission::Unavailable));
			});
			CHECK(count == 1);
		};
		submit(0, true);
		pose.poseIsValid = false;
		submit(0, false);
		pose.poseIsValid = true;
		submit(0, true);
		pose.deviceIsConnected = false;
		submit(0, false);
		pose.deviceIsConnected = true;
		submit(1, true);
		pose.vecPosition[0] += 0.083;
		submit(2, true);
		pose.vecPosition[0] += 0.013;
		submit(2, true);
		frame += 12;
		submit(2, true);
		frame += 50;
		submit(3, true);
	}

	void TestLargeOriginJumpAbsorbsWithoutOutputLimit()
	{
		Harness h;
		Rig rig(h);
		rig.moving = true;
		rig.questError = Iso{};
		StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);

		rig.questError = Iso(Axis(45.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.55, -0.08, 0.15));
		bool sawRecovery = false;
		for (int i = 0; i < 90; ++i) {
			rig.Tick();
			const auto s = h.Status();
			CHECK(s.reason != protocol::HeadLockReasonOutputLimit);
			CHECK(s.state != protocol::HeadLockExiting && s.state != protocol::HeadLockOff);
			if (s.reason == protocol::HeadLockReasonOriginPending || s.reason == protocol::HeadLockReasonOriginRecovery) sawRecovery = true;
			CHECK(rig.ErrorPosMm() < 3.0);
			CHECK(rig.ErrorRotDeg() < 0.3);
		}
		const auto first = h.Status();
		CHECK(sawRecovery);
		CHECK(first.rebaseGeneration == 1);
		CHECK(first.absorbedJumps == 1);
		CHECK(first.rebaseMm > 350.0);
		CHECK(first.rebaseDeg > 44.0);
		CHECK(first.state == protocol::HeadLockLocked);
		CHECK(first.deltaMm < 3.0f && first.deltaDeg < 0.3f);

		rig.questError = Iso(Axis(70.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.90, -0.08, 0.15));
		for (int i = 0; i < 90; ++i) {
			rig.Tick();
			const auto s = h.Status();
			CHECK(s.reason != protocol::HeadLockReasonOutputLimit);
			CHECK(s.state != protocol::HeadLockExiting && s.state != protocol::HeadLockOff);
			CHECK(rig.ErrorPosMm() < 3.0);
			CHECK(rig.ErrorRotDeg() < 0.3);
		}
		const auto second = h.Status();
		CHECK(second.rebaseGeneration == 2);
		CHECK(second.absorbedJumps == 2);
		CHECK(second.state == protocol::HeadLockLocked);

		CHECK(h.Send(protocol::DefaultHeadLockConfig()));
		for (int i = 0; i < 90; ++i) {
			rig.Tick();
			const auto s = h.Status();
			CHECK(s.reason != protocol::HeadLockReasonOutputLimit);
			CHECK(rig.ErrorPosMm() < 3.0);
			CHECK(rig.ErrorRotDeg() < 0.3);
		}
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(h.Status().rebaseGeneration == 2);
		std::printf("large origin jump: rebases=%u rebase=%.1fmm/%.1fdeg err=%.2fmm/%.3fdeg\n", second.rebaseGeneration,
		            (double)second.rebaseMm, (double)second.rebaseDeg, rig.ErrorPosMm(), rig.ErrorRotDeg());
	}

	void TestRunawayDriftOutputLimit()
	{
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = {};
			auto config = MakeConfig(rig.mount);
			config.absorbJumps = 0;
			config.slewPosMmPerSec = 60.0f;
			config.tauPosSec = 0.5f;
			StartLocked(h, rig, config, 2.0);
			rig.questError.translation.x() = 0.35;
			bool tripped = false;
			for (int i = 0; i < 600; ++i) {
				rig.Tick();
				if (h.Status().reason == protocol::HeadLockReasonOutputLimit) {
					tripped = true;
					break;
				}
			}
			CHECK(tripped);
			CHECK(h.Status().state == protocol::HeadLockExiting);
			double previous = PosErrMm(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
			CHECK(std::abs(previous - hl::kMaxOutputMetres * 1000.0) < 1e-6);
			for (int i = 0; i < 500; ++i) {
				rig.Tick();
				const double correction = PosErrMm(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
				CHECK(correction <= hl::kMaxOutputMetres * 1000.0 + 1e-6);
				CHECK(previous - correction <= 0.68);
				previous = correction;
			}
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);
			CHECK(previous < 1e-6);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = {};
			auto config = MakeConfig(rig.mount);
			config.absorbJumps = 0;
			config.slewRotDegPerSec = 10.0f;
			config.tauRotSec = 0.5f;
			StartLocked(h, rig, config, 2.0);
			rig.questError = Iso(Axis(40.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d::Zero());
			bool tripped = false;
			for (int i = 0; i < 600; ++i) {
				rig.Tick();
				if (h.Status().reason == protocol::HeadLockReasonOutputLimit) {
					tripped = true;
					break;
				}
			}
			CHECK(tripped);
			CHECK(h.Status().state == protocol::HeadLockExiting);
			double previous = RotErrDeg(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
			CHECK(std::abs(previous - hl::kMaxOutputRadians / kDeg) < 1e-5);
			for (int i = 0; i < 500; ++i) {
				rig.Tick();
				const double correction = RotErrDeg(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
				CHECK(correction <= hl::kMaxOutputRadians / kDeg + 1e-5);
				CHECK(previous - correction <= 0.12);
				previous = correction;
			}
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);
			CHECK(previous < 1e-5);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = {};
			StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
			rig.questError.translation.x() = 0.50;
			rig.Run(0.8);
			const auto rebased = h.Status();
			CHECK(rebased.rebaseGeneration == 1);
			const auto& b = rebased.rebaseRotation;
			const auto& t = rebased.rebaseTranslation;
			const Iso basis({b.w, b.x, b.y, b.z}, {t.v[0], t.v[1], t.v[2]});

			auto driftCfg = MakeConfig(rig.mount);
			driftCfg.absorbJumps = 0;
			driftCfg.slewPosMmPerSec = 60.0f;
			driftCfg.tauPosSec = 0.5f;
			CHECK(h.Send(driftCfg));
			rig.questError.translation.x() = 0.85;
			bool tripped = false;
			for (int i = 0; i < 600; ++i) {
				rig.Tick();
				if (h.Status().reason == protocol::HeadLockReasonOutputLimit) {
					tripped = true;
					break;
				}
			}
			CHECK(tripped);
			CHECK(h.Status().state == protocol::HeadLockExiting);
			CHECK(h.Status().rebaseGeneration == 1);
			double previous = PosErrMm(basis * WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
			CHECK(std::abs(previous - hl::kMaxOutputMetres * 1000.0) < 1e-6);
			for (int i = 0; i < 500; ++i) {
				rig.Tick();
				const double correction = PosErrMm(basis * WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
				CHECK(correction <= hl::kMaxOutputMetres * 1000.0 + 1e-6);
				CHECK(previous - correction <= 0.68);
				previous = correction;
			}
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);
			CHECK(h.Status().rebaseGeneration == 1);
			CHECK(previous < 1e-6);
			rig.Tick();
			CHECK(PosErrMm(basis * WorldPose(rig.hmdIn), WorldPose(rig.hmdOut)) < 1e-6);
		}
	}

	void TestSlowExitPastDeadline()
	{
		Harness h;
		Rig rig(h);
		rig.moving = false;
		auto config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 12.0);
		config.slewPosMmPerSec = 1;
		config.slewRotDegPerSec = 0.1f;
		CHECK(h.Send(config));
		rig.Tick();
		CHECK(h.Send(protocol::DefaultHeadLockConfig()));
		double previous = PosErrMm(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
		for (int i = 0; i < 900; ++i) {
			rig.Tick();
			const double correction = PosErrMm(WorldPose(rig.hmdIn), WorldPose(rig.hmdOut));
			CHECK(std::abs(previous - correction) < 0.68);
			if (i == 719) CHECK(correction > 2.0 && h.Status().state == protocol::HeadLockExiting);
			previous = correction;
		}
		CHECK(h.Status().state == protocol::HeadLockOff && previous < 1e-6);
	}

	void TestBadRequestsRejected()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig good = MakeConfig(rig.mount);
		StartLocked(h, rig, good, 12.0);
		const protocol::HeadLockStatus before = h.Status();
		CHECK(before.configGeneration == 1);

		auto reject = [&](protocol::HeadLockConfig c) {
			CHECK(!h.Send(c));
			CHECK(!h.driver->HandleSetHeadLock(c));
		};
		protocol::HeadLockConfig c = good;
		c.trackerId = 0;
		reject(c);
		c = good;
		c.trackerId = vr::k_unMaxTrackedDeviceCount;
		reject(c);
		c = good;
		c.trackerId = UINT32_MAX;
		reject(c);
		c = good;
		c.mountTranslation.v[1] = kNaN;
		reject(c);
		c = good;
		c.mountTranslation.v[0] = 5.0;
		reject(c);
		c = good;
		c.mountRotation = {2.0f, 0.0f, 0.0f, 0.0f};
		reject(c);
		c = good;
		c.mountRotation = {0.0f, 0.0f, 0.0f, 0.0f};
		reject(c);
		c = good;
		c.mountRotation.x = static_cast<float>(kNaN);
		reject(c);
		c = good;
		c.slewRotDegPerSec = 0.0f;
		reject(c);
		c = good;
		c.slewRotDegPerSec = 500.0f;
		reject(c);
		c = good;
		c.slewPosMmPerSec = -1.0f;
		reject(c);
		c = good;
		c.slewPosMmPerSec = std::numeric_limits<float>::quiet_NaN();
		reject(c);
		c = good;
		c.tauRotSec = 0.0f;
		reject(c);
		c = good;
		c.tauPosSec = 1e9f;
		reject(c);
		c = good;
		c.enable = 2;
		reject(c);
		c = good;
		c.absorbJumps = 2;
		reject(c);

		const protocol::HeadLockStatus after = h.Status();
		CHECK(after.configGeneration == before.configGeneration);
		CHECK(after.state == protocol::HeadLockLocked);
		rig.Run(2.0);
		CHECK(rig.worstGoldPosMm < 1e-4);
		CHECK(rig.worstGoldRotDeg < 1e-4);

		protocol::Request unknown(static_cast<protocol::RequestType>(77));
		CHECK(h.Ipc(unknown).type == protocol::ResponseInvalid);

		Harness off;
		Rig offRig(off);
		offRig.Calibrate();
		protocol::HeadLockConfig bad = good;
		bad.trackerId = 999;
		CHECK(!off.Send(bad));
		offRig.Run(1.0);
		CHECK(off.Status().state == protocol::HeadLockOff);
		CHECK(off.Status().configGeneration == 0);
		CHECK(offRig.untouchedViolations == 0);
		CHECK(SameWorldBits(offRig.hmdIn, offRig.hmdOut));
	}

	void TestIdempotentResend()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		rig.Calibrate();
		rig.Run(0.5);
		CHECK(h.Send(config));
		rig.ArmGold(config);
		for (int i = 0; i < 90 * 10; ++i) {
			if (i % 5 == 0) CHECK(h.Send(config));
			rig.Tick();
		}
		CHECK(h.Status().configGeneration == 1);
		CHECK(rig.worstGoldPosMm < 1e-4);
		CHECK(rig.worstGoldRotDeg < 1e-4);
	}

	void TestDisabledRequestIsValidWhileOff()
	{
		Harness h;
		Rig rig(h);
		rig.Calibrate();
		protocol::HeadLockConfig c = protocol::DefaultHeadLockConfig();
		c.enable = 0;
		CHECK(h.Send(c));
		rig.Run(1.0);
		CHECK(h.Status().state == protocol::HeadLockOff);
		CHECK(rig.untouchedViolations == 0);
		CHECK(SameWorldBits(rig.hmdIn, rig.hmdOut));
	}

	void TestTrackerSwitchKeepsView()
	{
		Harness h;
		Rig rig(h);
		rig.trackerSecondary = true;
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 25.0);
		Iso prev = WorldPose(rig.hmdOut);
		protocol::HeadLockConfig other = config;
		other.trackerId = 5;
		CHECK(h.Send(other));
		double worst = 0.0;
		for (int i = 0; i < 90 * 3; ++i) {
			rig.Tick();
			const Iso cur = WorldPose(rig.hmdOut);
			worst = std::fmax(worst, std::fabs(cur.translation.y() - prev.translation.y()) - 0.01);
			prev = cur;
		}
		CHECK(worst < 0.1);
		CHECK(h.Status().configGeneration == 2);
		CHECK(h.Status().state != protocol::HeadLockOff);
		CHECK(rig.trackerMismatch == 0);
	}

	void TestStatusOverIpcStaysConsistentUnderReads()
	{
		Harness h;
		Rig rig(h);
		const protocol::HeadLockConfig config = MakeConfig(rig.mount);
		StartLocked(h, rig, config, 3.0);
		for (int i = 0; i < 1000; ++i) {
			const protocol::HeadLockStatus s = h.Status();
			CHECK(s.state <= protocol::HeadLockExiting);
			CHECK(s.reason <= protocol::HeadLockReasonHmdInvalid);
		}
	}

	void TestRace()
	{
		ServerTrackedDeviceProvider* provider = new ServerTrackedDeviceProvider();
		const Iso calibration(Axis(0.35, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.31, -0.04, 0.52));
		const Iso mount(Axis(0.3, Eigen::Vector3d(1, 0.2, -0.1).normalized()), Eigen::Vector3d(0.03, -0.07, 0.09));
		{
			protocol::SetDeviceTransform tracker(
			    kTracker, true, vr::HmdVector3d_t{0.31, -0.04, 0.52},
			    vr::HmdQuaternion_t{calibration.rotation.w(), calibration.rotation.x(), calibration.rotation.y(), calibration.rotation.z()},
			    1.0);
			tracker.lerp = false;
			provider->SetDeviceTransform(tracker);
			protocol::SetDeviceTransform other(7, true);
			other.lerp = false;
			provider->SetDeviceTransform(other);
		}

		std::atomic<bool> stop{false};
		std::atomic<int> bad{0};
		std::atomic<uint64_t> trackerCalls{0}, hmdCalls{0}, configCalls{0};
		constexpr uint64_t kTrackerTarget = 1001, kHmdTarget = 1001, kConfigTarget = 51;
		std::latch countsReached(3);

		vr::DriverPose_t reference = BasePose();
		SetLocal(reference, Inverse(calibration) * Iso(Axis(0.2, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.1, 1.6, -0.2)) * mount);
		vr::DriverPose_t referenceOut = reference;
		{
			ServerTrackedDeviceProvider probe;
			protocol::SetDeviceTransform tracker(
			    kTracker, true, vr::HmdVector3d_t{0.31, -0.04, 0.52},
			    vr::HmdQuaternion_t{calibration.rotation.w(), calibration.rotation.x(), calibration.rotation.y(), calibration.rotation.z()},
			    1.0);
			tracker.lerp = false;
			probe.SetDeviceTransform(tracker);
			probe.HandleDevicePoseUpdated(kTracker, referenceOut);
		}

		std::thread trackerThread([&] {
			while (!stop.load()) {
				vr::DriverPose_t pose = reference;
				provider->HandleDevicePoseUpdated(kTracker, pose);
				if (!PoseClose(pose, referenceOut)) bad.fetch_add(1);
				vr::DriverPose_t second = reference;
				provider->HandleDevicePoseUpdated(7, second);
				if (trackerCalls.fetch_add(1) + 1 == kTrackerTarget) countsReached.count_down();
				Sleep(0);
			}
		});

		std::thread hmdThread([&] {
			double t = 0.0;
			while (!stop.load()) {
				vr::DriverPose_t pose = BasePose();
				const Iso truth(Axis(0.2 + 0.1 * std::sin(t), Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.1, 1.6, -0.2));
				SetLocal(pose, Iso(truth.rotation, truth.translation + Eigen::Vector3d(0.02, 0.0, 0.0)));
				const vr::DriverPose_t input = pose;
				provider->HandleDevicePoseUpdated(0, pose);
				if (!OnlyWorldChanged(input, pose)) bad.fetch_add(1);
				const Iso out = WorldPose(pose);
				if (!(std::isfinite(out.translation.x()) && std::isfinite(out.translation.y()) && std::isfinite(out.translation.z()) &&
				      std::isfinite(out.rotation.w()) && std::fabs(out.rotation.norm() - 1.0) < 1e-6)) {
					bad.fetch_add(1);
				}
				if (hmdCalls.fetch_add(1) + 1 == kHmdTarget) countsReached.count_down();
				t += 0.011;
				Sleep(0);
			}
		});

		std::thread configThread([&] {
			uint32_t n = 0;
			protocol::Request request;
			while (!stop.load()) {
				const uint32_t pick = n++ % 6;
				protocol::HeadLockConfig c = MakeConfig(mount, pick == 3 ? 7 : kTracker, pick != 2 && pick != 5);
				if (pick == 4) c.trackerId = 9999;
				request = protocol::Request(protocol::RequestSetHeadLock);
				request.setHeadLock = c;
				protocol::Response response;
				IPCServer& server = (*provider).*Get(driver_access::ProviderServer{});
				(server.*Get(driver_access::ServerHandleRequest{}))(request, response);
				if (pick == 4 && response.type != protocol::ResponseInvalid) bad.fetch_add(1);
				if (pick != 4 && response.type != protocol::ResponseSuccess) bad.fetch_add(1);
				if (configCalls.fetch_add(1) + 1 == kConfigTarget) countsReached.count_down();
				Sleep(1);
			}
		});

		std::thread statusThread([&] {
			while (!stop.load()) {
				protocol::HeadLockStatus s;
				provider->HandleGetHeadLockStatus(s);
				if (s.state > protocol::HeadLockExiting || s.reason > protocol::HeadLockReasonOutputLimit) bad.fetch_add(1);
				if (!std::isfinite(s.deltaMm) || !std::isfinite(s.deltaDeg) || !std::isfinite(s.trackerAgeMs)) bad.fetch_add(1);
			}
		});

		Sleep(2500);
		const auto countsDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
		while (!countsReached.try_wait() && std::chrono::steady_clock::now() < countsDeadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
		const bool didReachCounts = countsReached.try_wait();
		stop.store(true);
		trackerThread.join();
		hmdThread.join();
		configThread.join();
		statusThread.join();
		if (!didReachCounts) {
			std::printf("FAIL %s:%d driver race counts were not reached within 30 seconds\n", __FILE__, __LINE__);
			++failures;
		}

		std::printf("race: tracker %llu hmd %llu config %llu bad %d\n", (unsigned long long)trackerCalls.load(),
		            (unsigned long long)hmdCalls.load(), (unsigned long long)configCalls.load(), bad.load());
		CHECK(bad.load() == 0);
		CHECK(trackerCalls.load() >= kTrackerTarget);
		CHECK(hmdCalls.load() >= kHmdTarget);
		CHECK(configCalls.load() >= kConfigTarget);

		protocol::HeadLockConfig off = MakeConfig(mount, kTracker, false);
		CHECK(provider->HandleSetHeadLock(off));
		for (int i = 0; i < 90 * 30; ++i) {
			vr::DriverPose_t pose = BasePose();
			provider->HandleDevicePoseUpdated(0, pose);
			Sleep(0);
		}
		protocol::HeadLockStatus s;
		provider->HandleGetHeadLockStatus(s);
		CHECK(s.state == protocol::HeadLockOff || s.state == protocol::HeadLockExiting);
		delete provider;
	}

	void TestWirelessHmdTrailingTrackerLocksInDriver()
	{
		Harness h;
		Rig rig(h);
		rig.moving = true;
		rig.questError = Iso(Axis(2.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.02, 0.0, -0.01));
		rig.Calibrate();
		CHECK(h.Send(MakeConfig(rig.mount)));

		constexpr double kHmdOffset = -0.059;
		constexpr double kTrackerOffset = -0.010;
		int pairSkewAfterWarmup = 0;
		double finalPosErr = 999.0, finalRotErr = 999.0;
		const int totalFrames = 90 * 25;
		for (int i = 0; i < totalFrames; ++i) {
			const double frameNow = i * kFrame;
			for (int sub = 0; sub < 2; ++sub) {
				const double trkNow = frameNow + sub * (kFrame * 0.5);
				SetTime(trkNow);
				const double trkPoseTime = trkNow + kTrackerOffset;
				const Iso truth = Truth(trkPoseTime, true);
				vr::DriverPose_t tracker = BasePose();
				tracker.poseTimeOffset = kTrackerOffset;
				SetLocal(tracker, Inverse(rig.calibration) * truth * rig.mount);
				h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			}
			const double hmdNow = frameNow + kFrame * 0.75;
			SetTime(hmdNow);
			const double hmdPoseTime = hmdNow + kHmdOffset;
			const Iso truth = Truth(hmdPoseTime, true);
			vr::DriverPose_t hmd = BasePose();
			hmd.poseTimeOffset = kHmdOffset;
			SetLocal(hmd, rig.questError * truth);
			h.driver->HandleDevicePoseUpdated(0, hmd);
			if (i >= 25 && h.Status().reason == protocol::HeadLockReasonPairSkew) ++pairSkewAfterWarmup;
			finalPosErr = PosErrMm(WorldPose(hmd), truth);
			finalRotErr = RotErrDeg(WorldPose(hmd), truth);
		}
		const auto status = h.Status();
		CHECK(pairSkewAfterWarmup == 0);
		CHECK(status.state == protocol::HeadLockLocked);
		CHECK(finalPosErr < 2.0);
		CHECK(finalRotErr < 0.2);
	}

	void TestOriginPendingHeadTurnAcrossGapDoesNotTripOutputLimit()
	{
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = Iso(Axis(4.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.025, 0.0, -0.010));
			StartLocked(h, rig, MakeConfig(rig.mount), 12.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.questError.translation.x() += 0.12;
			rig.Tick();
			CHECK(h.Status().reason == protocol::HeadLockReasonOriginPending);

			rig.t += kFrame;
			SetTime(rig.t);
			const Iso rotated = Iso(Axis(70.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.08, 0.0, 0.0)) * Truth(rig.t, false);
			vr::DriverPose_t hmd = BasePose();
			hmd.result = vr::TrackingResult_Running_OutOfRange;
			SetLocal(hmd, rotated);
			h.driver->HandleDevicePoseUpdated(0, hmd);

			const auto status = h.Status();
			CHECK(status.reason != protocol::HeadLockReasonOutputLimit);
			CHECK(status.state != protocol::HeadLockExiting && status.state != protocol::HeadLockOff);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = Iso{};
			StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.useTrackerFault = true;
			rig.trackerFault.poseIsValid = false;
			rig.questError = Iso(Axis(45.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.55, 0.0, 0.0));
			rig.Tick();
			CHECK(h.Status().reason == protocol::HeadLockReasonOriginRecovery);

			rig.t += kFrame;
			SetTime(rig.t);
			const Iso turned =
			    Iso(Axis(50.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.0, 0.0, 0.0)) * rig.questError * Truth(rig.t, false);
			vr::DriverPose_t hmd = BasePose();
			hmd.result = vr::TrackingResult_Running_OutOfRange;
			SetLocal(hmd, turned);
			h.driver->HandleDevicePoseUpdated(0, hmd);

			const auto status = h.Status();
			CHECK(status.reason != protocol::HeadLockReasonOutputLimit);
			CHECK(status.state != protocol::HeadLockExiting && status.state != protocol::HeadLockOff);
		}
	}

	void TestLargeReleaseAndCleanExitStatusReset()
	{
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = Iso{};
			StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.trackerAlive = false;
			rig.questError.translation.x() = 15.0;
			Iso prev = WorldPose(rig.hmdOut);
			double maxStepMm = 0.0;
			for (int i = 0; i < 90 * 7; ++i) {
				rig.Tick();
				const Iso cur = WorldPose(rig.hmdOut);
				maxStepMm = std::max(maxStepMm, PosErrMm(prev, cur));
				prev = cur;
				const auto s = h.Status();
				CHECK(s.reason != protocol::HeadLockReasonOutputLimit);
				CHECK(s.state != protocol::HeadLockExiting && s.state != protocol::HeadLockOff);
			}
			CHECK(maxStepMm < 55.0);

			CHECK(h.Send(protocol::DefaultHeadLockConfig()));
			for (int i = 0; i < 90 * 10; ++i) {
				rig.Tick();
				const Iso cur = WorldPose(rig.hmdOut);
				maxStepMm = std::max(maxStepMm, PosErrMm(prev, cur));
				prev = cur;
				if (h.Status().state == protocol::HeadLockOff) break;
			}
			CHECK(maxStepMm < 55.0);
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonNone);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = Iso{};
			auto config = MakeConfig(rig.mount);
			config.absorbJumps = 0;
			config.slewPosMmPerSec = 60.0f;
			config.tauPosSec = 0.5f;
			StartLocked(h, rig, config, 2.0);

			rig.questError.translation.x() = 0.35;
			for (int i = 0; i < 600 && h.Status().reason != protocol::HeadLockReasonOutputLimit; ++i)
				rig.Tick();
			CHECK(h.Status().state == protocol::HeadLockExiting);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);

			CHECK(h.Send(protocol::DefaultHeadLockConfig()));
			for (int i = 0; i < 600 && h.Status().state != protocol::HeadLockOff; ++i)
				rig.Tick();
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonNone);

			rig.questError = Iso{};
			CHECK(h.Send(config));
			rig.Run(2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);
			rig.questError.translation.x() = 0.35;
			for (int i = 0; i < 600 && h.Status().reason != protocol::HeadLockReasonOutputLimit; ++i)
				rig.Tick();
			for (int i = 0; i < 600 && h.Status().state != protocol::HeadLockOff; ++i)
				rig.Tick();
			CHECK(h.Status().state == protocol::HeadLockOff);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);

			auto nextConfig = config;
			nextConfig.slewPosMmPerSec = 55.0f;
			rig.questError = Iso{};
			CHECK(h.Send(nextConfig));
			rig.Tick();
			const auto relock = h.Status();
			CHECK(relock.state != protocol::HeadLockOff);
			CHECK(relock.reason != protocol::HeadLockReasonOutputLimit);
		}
	}

	void TestReleaseCarrySafetyEnvelope()
	{
		{
			Harness h;
			Rig rig(h);
			rig.moving = false;
			rig.questError = Iso{};
			StartLocked(h, rig, MakeConfig(rig.mount), 2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.trackerAlive = false;
			rig.questError.translation.x() = 15.0;
			Iso prev = WorldPose(rig.hmdOut);
			double maxStepMm = 0.0;
			for (int i = 0; i < 90 * 6 + 10; ++i) {
				rig.Tick();
				const Iso cur = WorldPose(rig.hmdOut);
				maxStepMm = std::max(maxStepMm, PosErrMm(prev, cur));
				prev = cur;
				CHECK(h.Status().reason != protocol::HeadLockReasonOutputLimit);
			}
			CHECK(PosErrMm(WorldPose(rig.hmdOut), WorldPose(rig.hmdIn)) > 1000.0);

			for (int i = 0; i < 90 * 5; ++i) {
				rig.Tick();
				const Iso cur = WorldPose(rig.hmdOut);
				maxStepMm = std::max(maxStepMm, PosErrMm(prev, cur));
				prev = cur;
				const auto s = h.Status();
				CHECK(s.reason != protocol::HeadLockReasonOutputLimit);
				CHECK(s.state != protocol::HeadLockExiting && s.state != protocol::HeadLockOff);
			}
			CHECK(maxStepMm < 55.0);
			CHECK(PosErrMm(WorldPose(rig.hmdOut), WorldPose(rig.hmdIn)) <= hl::kMaxOutputMetres * 1000.0 + 1.0);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = true;
			rig.questError = Iso{};
			auto config = MakeConfig(rig.mount);
			config.slewPosMmPerSec = 60.0f;
			config.tauPosSec = 0.5f;
			StartLocked(h, rig, config, 2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.trackerAlive = false;
			rig.questError.translation.x() = 15.0;
			for (int i = 0; i < 90 * 6 + 5; ++i) {
				rig.Tick();
				CHECK(h.Status().reason != protocol::HeadLockReasonOutputLimit);
			}
			CHECK(PosErrMm(WorldPose(rig.hmdOut), WorldPose(rig.hmdIn)) > 1000.0);

			rig.trackerAlive = true;
			rig.useTrackerFault = true;
			bool verified = false;
			const Iso carryDelta = WorldPose(rig.hmdOut) * Inverse(WorldPose(rig.hmdIn));
			for (int i = 0; i < 600 && h.Status().reason != protocol::HeadLockReasonOutputLimit; ++i) {
				const auto status = h.Status();
				if (i > 0 && (status.state == protocol::HeadLockLocked || status.state == protocol::HeadLockLocking) &&
				    status.reason == protocol::HeadLockReasonNone) {
					verified = true;
				}
				const Iso nextHmd = rig.questError * Truth(rig.t + 0.0005, rig.moving);
				const Iso baseTarget = verified ? WorldPose(rig.hmdOut) * Inverse(WorldPose(rig.hmdIn)) * nextHmd : carryDelta * nextHmd;
				const Iso target(baseTarget.rotation, baseTarget.translation - Eigen::Vector3d(verified ? 0.040 : 0.0, 0.0, 0.0));
				rig.trackerFault = BasePose();
				SetLocal(rig.trackerFault, Inverse(rig.calibration) * target * rig.mount);
				rig.Tick();
			}
			CHECK(verified);
			CHECK(h.Status().state == protocol::HeadLockExiting);
			CHECK(h.Status().reason == protocol::HeadLockReasonOutputLimit);
		}
		{
			Harness h;
			Rig rig(h);
			rig.moving = true;
			rig.questError = Iso{};
			auto config = MakeConfig(rig.mount);
			config.slewPosMmPerSec = 60.0f;
			config.slewRotDegPerSec = 10.0f;
			config.tauPosSec = 0.5f;
			config.tauRotSec = 0.5f;
			StartLocked(h, rig, config, 2.0);
			CHECK(h.Status().state == protocol::HeadLockLocked);

			rig.trackerAlive = false;
			rig.questError.translation.x() = 15.0;
			for (int i = 0; i < 90 * 6 + 5; ++i) {
				rig.Tick();
				CHECK(h.Status().reason != protocol::HeadLockReasonOutputLimit);
			}
			CHECK(PosErrMm(WorldPose(rig.hmdOut), WorldPose(rig.hmdIn)) > 1000.0);

			rig.trackerAlive = true;
			rig.useTrackerFault = true;
			const Iso carryDelta = WorldPose(rig.hmdOut) * Inverse(WorldPose(rig.hmdIn));
			const Iso yawOffset(Axis(2.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d::Zero());
			bool verified = false;
			for (int i = 0; i < 90 * 4; ++i) {
				const auto status = h.Status();
				if (i > 0 && (status.state == protocol::HeadLockLocked || status.state == protocol::HeadLockLocking) &&
				    status.reason == protocol::HeadLockReasonNone) {
					verified = true;
				}
				const Iso nextHmd = rig.questError * Truth(rig.t + 0.0005, rig.moving);
				const Iso target = verified ? (yawOffset * nextHmd) : (carryDelta * nextHmd);
				rig.trackerFault = BasePose();
				SetLocal(rig.trackerFault, Inverse(rig.calibration) * target * rig.mount);
				rig.Tick();
				const auto after = h.Status();
				CHECK(after.reason != protocol::HeadLockReasonOutputLimit);
				CHECK(after.state != protocol::HeadLockExiting && after.state != protocol::HeadLockOff);
			}
			CHECK(verified);
			CHECK(RotErrDeg(WorldPose(rig.hmdOut), WorldPose(rig.hmdIn)) > 0.5);
		}
	}

	void TestQuestNegativeSkewLocksInDriver()
	{
		Harness h;
		Rig rig(h);
		rig.moving = true;
		rig.questError = Iso(Axis(2.0 * kDeg, Eigen::Vector3d::UnitY()), Eigen::Vector3d(0.02, 0.0, -0.01));
		rig.Calibrate();
		CHECK(h.Send(MakeConfig(rig.mount)));

		constexpr double kHmdOffset = -0.020;
		constexpr double kTrackerOffset = -0.005;
		int pairSkewAfterWarmup = 0;
		double finalPosErr = 999.0, finalRotErr = 999.0;
		const int totalFrames = 90 * 25;
		for (int i = 0; i < totalFrames; ++i) {
			const double frameNow = i * kFrame;
			for (int sub = 0; sub < 2; ++sub) {
				const double trkNow = frameNow + sub * (kFrame * 0.5);
				SetTime(trkNow);
				const double trkPoseTime = trkNow + kTrackerOffset;
				const Iso truth = Truth(trkPoseTime, true);
				vr::DriverPose_t tracker = BasePose();
				tracker.poseTimeOffset = kTrackerOffset;
				SetLocal(tracker, Inverse(rig.calibration) * truth * rig.mount);
				h.driver->HandleDevicePoseUpdated(kTracker, tracker);
			}
			const double hmdNow = frameNow + kFrame * 0.75;
			SetTime(hmdNow);
			const double hmdPoseTime = hmdNow + kHmdOffset;
			const Iso truth = Truth(hmdPoseTime, true);
			vr::DriverPose_t hmd = BasePose();
			hmd.poseTimeOffset = kHmdOffset;
			SetLocal(hmd, rig.questError * truth);
			h.driver->HandleDevicePoseUpdated(0, hmd);
			if (i >= 25 && h.Status().reason == protocol::HeadLockReasonPairSkew) ++pairSkewAfterWarmup;
			finalPosErr = PosErrMm(WorldPose(hmd), truth);
			finalRotErr = RotErrDeg(WorldPose(hmd), truth);
		}
		const auto status = h.Status();
		CHECK(pairSkewAfterWarmup == 0);
		CHECK(status.state == protocol::HeadLockLocked);
		CHECK(finalPosErr < 2.0);
		CHECK(finalRotErr < 0.2);
	}

	void TestShortIpcReadDisconnectsWithoutExecutingStaleRequest()
	{
		Harness h;
		Rig rig(h);
		auto& server = *h.driver.*Get(driver_access::ProviderServer{});
		const bool started = server.Run();
		CHECK(started);
		if (!started) return;

		{
			auto pipe = driver_test::ConnectPipe();
			CHECK(pipe);
			if (pipe) {
				protocol::Request enable(protocol::RequestSetHeadLock);
				enable.setHeadLock = MakeConfig(rig.mount);
				CHECK(CallTestPipe(pipe.get(), enable).type == protocol::ResponseSuccess);
				CHECK(h.Send(protocol::DefaultHeadLockConfig()));
				const protocol::RequestType truncated = protocol::RequestSetHeadLock;
				DWORD written = 0;
				const BOOL wrote = WriteFile(pipe.get(), &truncated, sizeof(truncated), &written, nullptr);
				CHECK(wrote && written == sizeof(truncated));
				protocol::Response response{};
				DWORD bytesRead = 0;
				const BOOL readOk = ReadFile(pipe.get(), &response, sizeof(response), &bytesRead, nullptr);
				CHECK(!readOk && bytesRead == 0);
			}
		}

		rig.Tick();
		{
			auto followup = driver_test::ConnectPipe();
			CHECK(followup);
			if (followup) {
				CHECK(CallTestPipe(followup.get(), protocol::Request(protocol::RequestHandshake)).protocol.version == protocol::Version);
				const auto status = CallTestPipe(followup.get(), protocol::Request(protocol::RequestGetHeadLockStatus));
				CHECK(status.type == protocol::ResponseHeadLockStatus);
				CHECK(status.headLockStatus.state == protocol::HeadLockOff);
				CHECK(status.headLockStatus.configGeneration == 2);
			}
		}

		server.Stop();
	}

}

int main()
{
	LogFile = stdout;

	TestOffIsInert();
	TestLocksAndMatchesFilter();
	TestTargetOffsetShiftsHmdInDriverSpace();
	TestOverlayOffsetResetDoesNotFightLock();
	TestStationaryRateCap();
	TestHealthGating();
	TestStaleTracker();
	TestStalePastOneHundredMs();
	TestAsynchronousTracker(0.001);
	TestAsynchronousTracker(0.005);
	TestHmdInvalidPassesThrough();
	TestRecoveryHandbackWithoutHmdCallbacks();
	TestReferenceEpochTracksContinuity(false);
	TestReferenceEpochTracksContinuity(true);
	TestStandbyResumesInConfirmedBasis(true, false);
	TestStandbyResumesInConfirmedBasis(false, false);
	TestStandbyResumesInConfirmedBasis(true, true);
	TestStandbyResumesInConfirmedBasis(true, true, 0.55);
	TestStandbyResumesInConfirmedBasis(true, true, 0.0, true);
	TestStandbyResumesInConfirmedBasis(false, true, 0.18, true);
	TestStandbyResumesInConfirmedBasis(true, true, 0.55, true);
	TestStandbyResumesInConfirmedBasis(false, true, 2.8, true);
	TestStandbyResumesInConfirmedBasis(true, true, 0.18, true, true);
	TestStandbyResumesInConfirmedBasis(false, true, 0.18, true, false, true);
	TestRecenterDuringRelease(false, 0.0, -1, false);
	TestLocalRecenterNotificationTiming(0.09, 9.0);
	TestLocalRecenterNotificationTiming(0.09, 0.0);
	TestLocalRecenterNotificationTiming(0.0, 9.0);
	for (int frame : {269, 270, 271})
		TestNotificationDoesNotReopenReleasedOrigin(frame);
	TestNewRecenterAfterRelease();
	const Iso stationary = TestLocalStepDuringRelease(0, 0, -1).front();
	const Iso moving = TestLocalStepDuringRelease(0.02, 2.0, -1, true).front();
	CHECK(PosErrMm(stationary, moving) > 19.9 && RotErrDeg(stationary, moving) > 1.9);
	TestBridgeCaptureOrder();
	TestDriverControllerHandback(0.12, HandbackPoll::Live, false);
	TestDriverControllerHandback(0.18, HandbackPoll::Live, false);
	TestDriverControllerHandback(0.18, HandbackPoll::Live, true);
	TestDriverControllerHandback(0.18, HandbackPoll::Cached, false);
	TestDriverControllerHandback(0.18, HandbackPoll::Stalled, false);
	TestDriverControllerHandback(0.18, HandbackPoll::Resumed, false);
	TestDriverControllerHandback(0.18, HandbackPoll::Missing, false);
	TestRecenterDuringRelease(true, 0.0, -1, false);
	TestRecenterDuringRelease(false, 0.19, -1, false);
	TestRecenterDuringRelease(true, 0.238, -1, false, true);
	TestRecenterDuringRelease(true, 0.24, -1, false);
	TestRecenterDuringRelease(true, 0.0, 285, false, true);
	TestRecenterDuringRelease(true, 0.0, 276, false, true);
	TestRecenterDuringRelease(true, 0.0, 274, false, true);
	TestRecenterDuringRelease(true, 0.0, -1, true, true);
	TestRecenterDuringRelease(true, 0.0, -1, true, true, true);
	TestOwnerDisconnectPreservesConfirmedBasis(false);
	TestOwnerDisconnectPreservesConfirmedBasis(true);
	TestRebaseStatusAndHandback();
	TestDisableRampsOut();
	TestReenableDuringExitIsContinuous();
	TestOldValidHmdKeepsCorrection();
	TestTrackerContinuityEpoch();
	TestLargeOriginJumpAbsorbsWithoutOutputLimit();
	TestRunawayDriftOutputLimit();
	TestSlowExitPastDeadline();
	TestBadRequestsRejected();
	TestIdempotentResend();
	TestDisabledRequestIsValidWhileOff();
	TestTrackerSwitchKeepsView();
	TestStatusOverIpcStaysConsistentUnderReads();
	TestRace();
	TestWirelessHmdTrailingTrackerLocksInDriver();
	TestOriginPendingHeadTurnAcrossGapDoesNotTripOutputLimit();
	TestLargeReleaseAndCleanExitStatusReset();
	TestReleaseCarrySafetyEnvelope();
	TestQuestNegativeSkewLocksInDriver();
	TestShortIpcReadDisconnectsWithoutExecutingStaleRequest();

	if (failures != 0) {
		std::printf("%d failures\n", failures);
		return 1;
	}
	std::printf("ok\n");
	return 0;
}
