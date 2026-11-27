#include "driver_test_support.h"

#include "HeadLockFilter.h"
#include "Logging.h"
#include "Protocol.h"
#include "ServerTrackedDeviceProvider.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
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
		rig.questError = Iso(Axis(179.8 * kDeg, Eigen::Vector3d::UnitY()), {1.9, -1.4, 0.2});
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
			CHECK(!sample.pose.poseIsValid);
			CHECK(sample.referenceBasisGeneration == 0);
			++pendingSamples;
		});
		CHECK(pendingSamples == 15);
		rig.Run(0.6);
		const protocol::HeadLockStatus rebased = h.Status();
		CHECK(rebased.rebaseGeneration == 1);
		CHECK(rebased.rebaseDeg > 179.0);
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
			if (sample.deviceId != 0 || !sample.pose.poseIsValid) return;
			CHECK(sample.referenceBasisGeneration == 1);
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
		CHECK(PosErrMm(before, after) < 1.0);
		CHECK(RotErrDeg(before, after) < 0.1);
		rig.Run(25.0);
		CHECK(h.Status().state == protocol::HeadLockLocked);
		CHECK(rig.ErrorPosMm() < 1.0);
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
				trackerCalls.fetch_add(1);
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
				hmdCalls.fetch_add(1);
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
				configCalls.fetch_add(1);
				Sleep(1);
			}
		});

		std::thread statusThread([&] {
			while (!stop.load()) {
				protocol::HeadLockStatus s;
				provider->HandleGetHeadLockStatus(s);
				if (s.state > protocol::HeadLockExiting || s.reason > protocol::HeadLockReasonPairSkew) bad.fetch_add(1);
				if (!std::isfinite(s.deltaMm) || !std::isfinite(s.deltaDeg) || !std::isfinite(s.trackerAgeMs)) bad.fetch_add(1);
			}
		});

		Sleep(2500);
		stop.store(true);
		trackerThread.join();
		hmdThread.join();
		configThread.join();
		statusThread.join();

		std::printf("race: tracker %llu hmd %llu config %llu bad %d\n", (unsigned long long)trackerCalls.load(),
		            (unsigned long long)hmdCalls.load(), (unsigned long long)configCalls.load(), bad.load());
		CHECK(bad.load() == 0);
		CHECK(trackerCalls.load() > 1000);
		CHECK(hmdCalls.load() > 1000);
		CHECK(configCalls.load() > 50);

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
	TestRebaseStatusAndHandback();
	TestDisableRampsOut();
	TestReenableDuringExitIsContinuous();
	TestBadRequestsRejected();
	TestIdempotentResend();
	TestDisabledRequestIsValidWhileOff();
	TestTrackerSwitchKeepsView();
	TestStatusOverIpcStaysConsistentUnderReads();
	TestRace();

	if (failures != 0) {
		std::printf("%d failures\n", failures);
		return 1;
	}
	std::printf("ok\n");
	return 0;
}
