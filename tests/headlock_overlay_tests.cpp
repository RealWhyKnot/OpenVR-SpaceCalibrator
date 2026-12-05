#include <iostream>

#include "Calibration.h"
#include "CalibrationCalc.h"
#include "CalibrationMetrics.h"
#include "HeadLockController.h"
#include "HeadLockObserve.h"
#include "DriverRequestCache.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>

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

	using spacecal::HeadLockController;
	using spacecal::HeadLockPhase;
	using Affine = Eigen::AffineCompact3d;

	constexpr double kDeg = EIGEN_PI / 180.0;

	Affine MakeAffine(const Eigen::Matrix3d& r, const Eigen::Vector3d& t)
	{
		Affine a = Affine::Identity();
		a.linear() = r;
		a.translation() = t;
		return a;
	}

	double RotDeg(const Affine& a, const Affine& b)
	{
		return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle() / kDeg;
	}

	double PosMm(const Affine& a, const Affine& b)
	{
		return (a.translation() - b.translation()).norm() * 1000.0;
	}

	struct Truth
	{
		Affine C;
		Affine X;
	};

	Truth DefaultTruth()
	{
		Truth t;
		t.C = MakeAffine(Eigen::AngleAxisd(31.0 * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix(), Eigen::Vector3d(0.5, 0.2, -1.0));
		t.X = MakeAffine((Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
		                  Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()))
		                     .toRotationMatrix(),
		                 Eigen::Vector3d(0.03, -0.05, 0.08));
		return t;
	}

	struct Rig
	{
		std::mt19937 rng;
		std::normal_distribution<double> gauss{0.0, 1.0};
		double t = 0.0;
		double noiseRotDeg = 0.4;
		double noiseMm = 5.0;
		Truth truth = DefaultTruth();

		explicit Rig(unsigned seed) : rng(seed) {}

		Sample Next()
		{
			t += 0.05;
			const Eigen::Matrix3d R = (Eigen::AngleAxisd(1.3 * std::sin(0.31 * t), Eigen::Vector3d::UnitY()) *
			                           Eigen::AngleAxisd(0.35 * std::sin(0.53 * t + 1.0), Eigen::Vector3d::UnitX()) *
			                           Eigen::AngleAxisd(0.25 * std::sin(0.41 * t + 2.0), Eigen::Vector3d::UnitZ()))
			                              .toRotationMatrix();
			const Eigen::Vector3d p(0.4 * std::sin(0.27 * t), 1.6 + 0.12 * std::sin(0.37 * t + 0.5), 0.4 * std::sin(0.23 * t + 1.1));
			const Affine hmd = MakeAffine(R, p);
			Affine tracker = truth.C.inverse() * hmd * truth.X;
			const Eigen::Vector3d w(gauss(rng), gauss(rng), gauss(rng));
			Eigen::Matrix3d Q =
			    Eigen::AngleAxisd(w.norm() * noiseRotDeg * kDeg, w.norm() > 0 ? Eigen::Vector3d(w / w.norm()) : Eigen::Vector3d::UnitX())
			        .toRotationMatrix() *
			    tracker.rotation();
			Eigen::Vector3d q = tracker.translation() + noiseMm * 1e-3 * Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng));
			Pose ref, target;
			ref.rot = hmd.rotation();
			ref.trans = hmd.translation();
			target.rot = Q;
			target.trans = q;
			return Sample(ref, target, t);
		}
	};

	struct Session
	{
		CalibrationCalc calc;
		HeadLockController ctl;
		Affine published = Affine::Identity();
		bool havePublished = false;
		double now = 0.0;
		int locks = 0;
		int unlocks = 0;
		Affine lockedC = Affine::Identity();

		void Begin(const Affine& mountSeed, bool trusted, bool headLock)
		{
			calc.engine = ContinuousEngine::Filter;
			calc.asyncMountCheck = false;
			calc.Clear();
			calc.setRelativeTransformation(mountSeed, trusted);
			mode = headLock ? spacecal::CalibrationMode::HeadLock : spacecal::CalibrationMode::Continuous;
			continuous = true;
			ctl.SetMode(mode, now);
			ctl.Start();
		}

		spacecal::CalibrationMode mode = spacecal::CalibrationMode::Continuous;
		bool continuous = true;
		int polls = 0;

		void Release(const spacecal::HeadLockRelease& release)
		{
			if (!release.released) return;
			++unlocks;
			if (release.handedBack) {
				published = calc.Transformation();
				havePublished = true;
			}
		}

		void Tick(const Sample& s)
		{
			now += 0.05;
			calc.PushSample(s);
			const bool running = spacecal::HeadLockRunning(continuous, calc.engine);
			const spacecal::HeadLockTick tick = spacecal::TickHeadLock(calc, ctl, mode, now, running, &s, [this](double) { ++polls; });
			Release(tick.release);
			if (tick.action == HeadLockController::Action::Lock) {
				++locks;
				lockedC = published;
			}
			const size_t gate = spacecal::HeadLockSampleGate(100, continuous, mode);
			if (calc.SampleCount() < gate) return;
			while (calc.SampleCount() > 100)
				calc.ShiftSample();
			bool lerp = false;
			calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			if (calc.isValid() && !ctl.Frozen()) {
				published = calc.Transformation();
				havePublished = true;
			}
			for (int i = 0; i < 10; ++i)
				calc.ShiftSample();
		}
	};

	Affine SlipMount(const Affine& mount, double degrees)
	{
		Affine slipped = mount;
		const Eigen::Matrix3d turn = Eigen::AngleAxisd(degrees * kDeg, Eigen::Vector3d(1.0, 1.0, 0.0).normalized()).toRotationMatrix();
		slipped.linear() = turn * mount.rotation();
		return slipped;
	}

	void NoteDriver(HeadLockController& ctl, double now, uint8_t state)
	{
		protocol::HeadLockStatus status{};
		status.state = state;
		ctl.NoteDriverStatus(status, now);
	}

	double RunUntilLocked(Session& s, Rig& rig, double limitSeconds)
	{
		const double start = s.now;
		while (s.now - start < limitSeconds && s.ctl.Phase() != HeadLockPhase::Locked)
			s.Tick(rig.Next());
		return s.now - start;
	}

	void TestSettingsAcknowledgments()
	{
		spacecal::DriverRequestCache cache;
		protocol::Request request(protocol::RequestSetSmoothingParams);
		request.setSmoothingParams.strength = 37;
		unsigned sent = 0;
		auto send = [&](protocol::ResponseType response) {
			return cache.SendState(request, [&](const auto& wire) {
				++sent;
				CHECK(wire.type == request.type && wire.setSmoothingParams.strength == request.setSmoothingParams.strength);
				return protocol::Response(response);
			});
		};
		CHECK(!send(protocol::ResponseInvalid));
		CHECK(!send(protocol::ResponseHandshake));
		CHECK(send(protocol::ResponseSuccess));
		CHECK(send(protocol::ResponseInvalid) && sent == 3);
		request.setSmoothingParams.strength = 99;
		CHECK(!send(protocol::ResponseInvalid));
		request.setSmoothingParams.strength = 37;
		CHECK(send(protocol::ResponseSuccess) && sent == 4);
		cache.Clear();
		CHECK(send(protocol::ResponseSuccess) && sent == 5);

		cache.Clear();
		std::vector<protocol::RequestType> delivered;
		const auto startup = [&](bool rejectFingers) {
			return spacecal::SendDriverSettings({}, {37}, {}, {}, protocol::DefaultHeadLockConfig(), [&](const auto& req) {
				return cache.SendState(req, [&](const auto& wire) {
					delivered.push_back(wire.type);
					const bool reject = rejectFingers && wire.type == protocol::RequestSetFingerSmoothing;
					return protocol::Response(reject ? protocol::ResponseInvalid : protocol::ResponseSuccess);
				});
			});
		};
		CHECK(!startup(true));
		const std::vector<protocol::RequestType> expected = {
		    protocol::RequestSetAlignmentSpeedParams, protocol::RequestSetSmoothingParams, protocol::RequestSetFingerSmoothing,
		    protocol::RequestSetStickSmoothing,       protocol::RequestSetHeadLock,
		};
		CHECK(delivered == expected);
		delivered.clear();
		CHECK(startup(false));
		CHECK(delivered == std::vector{protocol::RequestSetFingerSmoothing});
		delivered.clear();
		CHECK(startup(true) && delivered.empty());
	}

	void TestAlwaysOnDiagnosticFile()
	{
		wchar_t temp[MAX_PATH];
		const DWORD length = GetTempPathW(MAX_PATH, temp);
		CHECK(length > 0 && length < MAX_PATH);
		if (length == 0 || length >= MAX_PATH) return;
		const auto folder = std::wstring(temp) + L"spacecal-diagnostics-" + std::to_wstring(GetCurrentProcessId()) + L"-" +
		                    std::to_wstring(GetTickCount64());
		const bool created = CreateDirectoryW(folder.c_str(), nullptr) != FALSE;
		CHECK(created);
		if (!created) return;
		const auto active = folder + L"\\spacecal_events.log";
		const auto archived = folder + L"\\spacecal_events.old.log";
		CHECK(!Metrics::enableLogs);
		CHECK(Metrics::AppendDiagnosticEvent(folder, "2026-11-29T00:00:00.000Z", "No pose callbacks from the target tracker."));
		{
			std::ifstream input(active, std::ios::binary);
			std::string line;
			CHECK(std::getline(input, line) && line.ends_with("No pose callbacks from the target tracker."));
		}
		for (int i = 0; i < 140; ++i)
			CHECK(Metrics::AppendDiagnosticEvent(folder, "2026-11-29T00:00:01.000Z", std::string(560, 'x')));
		for (const auto& path : {active, archived}) {
			WIN32_FILE_ATTRIBUTE_DATA attr{};
			CHECK(GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &attr));
			CHECK(attr.nFileSizeHigh == 0 && attr.nFileSizeLow > 0 && attr.nFileSizeLow <= 64 * 1024);
			CHECK(DeleteFileW(path.c_str()));
		}
		CHECK(RemoveDirectoryW(folder.c_str()));
	}

	void TestEngageNeedsTrustedMountAndSettling()
	{
		Rig rig(11);
		Session s;
		s.Begin(rig.truth.X, true, true);
		CHECK(s.ctl.Phase() == HeadLockPhase::Engaging);
		const double seconds = RunUntilLocked(s, rig, 120.0);
		const spacecal::HeadLockReport report = s.ctl.Report(s.now);
		std::printf("  trusted saved mount locked after %.1f s (sigma %.3f deg / %.2f mm), C error %.2f mm / %.3f deg\n", seconds,
		            report.sigmaRotDeg, report.sigmaPosMm, PosMm(s.published, rig.truth.C), RotDeg(s.published, rig.truth.C));
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.locks == 1);
		CHECK(s.ctl.Frozen());
		const auto verified = spacecal::MakeHeadLockObservation(s.calc, s.now, true, nullptr);
		CHECK(verified.mountVerified && !verified.mountReplaced);
		CHECK(report.settled);
		CHECK(report.sigmaRotDeg <= HeadLockController::kSettleSigmaRotDeg);
		CHECK(report.sigmaPosMm <= HeadLockController::kSettleSigmaPosMm);
		CHECK(seconds >= HeadLockController::kSettleBatches * 0.5);
		CHECK(PosMm(s.published, rig.truth.C) < 8.0);
		CHECK(RotDeg(s.published, rig.truth.C) < 0.5);

		Rig quiet(14);
		quiet.noiseRotDeg = 0.15;
		quiet.noiseMm = 1.5;
		Session quick;
		quick.Begin(quiet.truth.X, true, true);
		const double quickSeconds = RunUntilLocked(quick, quiet, 120.0);
		std::printf("  quiet rig (0.15 deg / 1.5 mm) locked after %.1f s\n", quickSeconds);
		CHECK(quick.ctl.Phase() == HeadLockPhase::Locked);

		Rig other(12);
		Session untrusted;
		untrusted.Begin(Affine::Identity(), false, true);
		for (int i = 0; i < 400; ++i)
			untrusted.Tick(other.Next());
		CHECK(!untrusted.calc.FilterActive());
		CHECK(untrusted.ctl.Phase() == HeadLockPhase::Engaging);
		CHECK(untrusted.locks == 0);
		const spacecal::HeadLockReport learning = untrusted.ctl.Report(untrusted.now);
		CHECK(learning.stage == spacecal::HeadLockStage::LearningMount);
		CHECK(learning.stageSeconds > 19.0 && learning.stageSeconds <= untrusted.now);
		CHECK(s.ctl.Report(s.now).stage == spacecal::HeadLockStage::Locked);

		Rig plain(13);
		Session continuous;
		continuous.Begin(plain.truth.X, true, false);
		for (int i = 0; i < 2400; ++i)
			continuous.Tick(plain.Next());
		CHECK(continuous.ctl.Phase() == HeadLockPhase::Off);
		CHECK(continuous.locks == 0);
		CHECK(!continuous.ctl.Frozen());
		CHECK(continuous.havePublished);
	}

	void TestLockedPublishesNothingAndShadowKeepsRunning()
	{
		Rig rig(21);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		const Affine frozen = s.published;
		const long long batches = s.calc.FilterBatches();
		const Affine shadowBefore = s.calc.Transformation();
		for (int i = 0; i < 4800; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.published.matrix() == frozen.matrix());
		CHECK(s.calc.FilterBatches() >= batches + 400);
		const double moved = PosMm(s.calc.Transformation(), shadowBefore) + RotDeg(s.calc.Transformation(), shadowBefore);
		std::printf("  frozen C bit-identical over 240 s; shadow filter ran %lld batches and moved %.3f (mm + deg)\n",
		            s.calc.FilterBatches() - batches, moved);
		CHECK(s.unlocks == 0);
	}

	void TestConfigCarriesTheLockedMount()
	{
		Rig rig(31);
		Session s;
		s.Begin(rig.truth.X, true, true);
		const protocol::HeadLockConfig before = s.ctl.Config(7);
		CHECK(before.enable == 0);
		CHECK(protocol::HeadLockConfigValid(before));
		RunUntilLocked(s, rig, 120.0);
		const protocol::HeadLockConfig config = s.ctl.Config(7);
		CHECK(config.enable == 1);
		CHECK(config.trackerId == 7);
		CHECK(protocol::HeadLockConfigValid(config));
		const Affine& mount = s.ctl.LockedMount();
		const Eigen::Quaterniond q(mount.rotation());
		CHECK(std::fabs(config.mountRotation.w - q.w()) < 1e-6 && std::fabs(config.mountRotation.x - q.x()) < 1e-6);
		CHECK(std::fabs(config.mountRotation.y - q.y()) < 1e-6 && std::fabs(config.mountRotation.z - q.z()) < 1e-6);
		CHECK(std::fabs(config.mountTranslation.v[0] - mount.translation().x()) < 1e-12);
		CHECK(std::fabs(config.mountTranslation.v[2] - mount.translation().z()) < 1e-12);
		CHECK(config.targetOffset.v[0] == 0.0f && config.targetOffset.v[1] == 0.0f && config.targetOffset.v[2] == 0.0f);
		const protocol::HeadLockConfig shifted = s.ctl.Config(7, Eigen::Vector3d(0.05, -0.1, 0.25));
		CHECK(protocol::HeadLockConfigValid(shifted));
		CHECK(shifted.targetOffset.v[0] == 0.05f && shifted.targetOffset.v[1] == -0.1f && shifted.targetOffset.v[2] == 0.25f);
		CHECK(!protocol::HeadLockConfigValid(s.ctl.Config(7, Eigen::Vector3d(0.0, std::nan(""), 0.0))));
		CHECK(before.targetOffset.v[0] == 0.0f && s.ctl.Config(7, Eigen::Vector3d(1.0, 1.0, 1.0)).enable == 1);
		CHECK(PosMm(mount, rig.truth.X) < 8.0);
		CHECK(RotDeg(mount, rig.truth.X) < 0.5);
		CHECK(!protocol::HeadLockConfigValid(s.ctl.Config(0)));
		CHECK(!protocol::HeadLockConfigValid(s.ctl.Config(vr::k_unMaxTrackedDeviceCount)));
	}

	void TestSlipFallsBackAndRelocksWithHysteresis()
	{
		Rig rig(41);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		const Affine frozen = s.published;
		const Affine lockedMount = s.ctl.LockedMount();
		for (int i = 0; i < 1200; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.unlocks == 0);

		rig.truth.X = SlipMount(rig.truth.X, 4.0);
		const double slipAt = s.now;
		while (s.now - slipAt < 300.0 && s.ctl.Phase() == HeadLockPhase::Locked)
			s.Tick(rig.Next());
		const double detectSeconds = s.now - slipAt;
		CHECK(s.ctl.Phase() == HeadLockPhase::Handback);
		CHECK(s.unlocks == 1);
		const spacecal::HeadLockFallback why = s.ctl.LastFallback();
		std::printf("  4 deg mount slip detected after %.1f s as '%s'\n", detectSeconds, spacecal::HeadLockFallbackName(why));
		CHECK(why == spacecal::HeadLockFallback::MountReplaced || why == spacecal::HeadLockFallback::MountSlipped);
		CHECK(detectSeconds < 240.0);
		CHECK(!s.ctl.Frozen());
		CHECK(!protocol::HeadLockConfigValid(s.ctl.Config(7)) || s.ctl.Config(7).enable == 0);

		std::printf("  handback C vs frozen C: %.2f mm / %.3f deg; vs truth: %.2f mm / %.3f deg\n", PosMm(s.published, frozen),
		            RotDeg(s.published, frozen), PosMm(s.published, rig.truth.C), RotDeg(s.published, rig.truth.C));
		CHECK(PosMm(s.published, frozen) < 25.0);
		CHECK(RotDeg(s.published, frozen) < 3.0);

		const double exitAt = s.now;
		NoteDriver(s.ctl, s.now, protocol::HeadLockExiting);
		for (int i = 0; i < 10; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Handback);
		NoteDriver(s.ctl, s.now, protocol::HeadLockOff);
		for (int i = 0; i < 40; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Engaging);
		CHECK(s.locks == 1);

		double relockAt = -1.0;
		while (s.now - exitAt < 400.0) {
			s.Tick(rig.Next());
			if (s.locks == 2) {
				relockAt = s.now;
				break;
			}
		}
		std::printf("  relocked %.1f s after the fallback (hold %.0f s)\n", relockAt - exitAt, HeadLockController::kRelockBaseSeconds);
		CHECK(relockAt > 0.0);
		CHECK(relockAt - exitAt < HeadLockController::kRelockBaseSeconds);
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(RotDeg(s.ctl.LockedMount(), rig.truth.X) < 1.5);
		CHECK(RotDeg(s.ctl.LockedMount(), lockedMount) > 2.0);
	}

	void TestRepeatedFallbacksBackOff()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		CHECK(ctl.RelockHold(0.0) == 0.0);

		spacecal::HeadLockObservation o;
		o.running = true;
		o.filterActive = true;
		o.sigmaRotDeg = 0.1;
		o.sigmaPosMm = 1.0;
		double now = 0.0;
		long long batch = 0;
		const auto settleAndLock = [&]() {
			for (int i = 0; i < 200 && ctl.Phase() != HeadLockPhase::Locked; ++i) {
				now += 0.5;
				o.time = now;
				o.batchCount = ++batch;
				ctl.Observe(o);
			}
			return ctl.Phase() == HeadLockPhase::Locked;
		};
		const auto slip = [&]() {
			o.mount.translation().x() += 0.020;
			o.mountReplaced = true;
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			const HeadLockController::Action a = ctl.Observe(o);
			o.mountReplaced = false;
			return a == HeadLockController::Action::Unlock;
		};
		const auto finishHandback = [&]() {
			NoteDriver(ctl, now, protocol::HeadLockOff);
			for (int i = 0; i < 6 && ctl.HandbackActive(); ++i) {
				now += 0.5;
				o.time = now;
				ctl.Observe(o);
			}
			return !ctl.HandbackActive();
		};

		CHECK(settleAndLock());
		CHECK(slip());
		CHECK(finishHandback());
		CHECK(ctl.RelockHold(now) == 0.0);
		CHECK(settleAndLock());
		CHECK(slip());
		CHECK(finishHandback());
		CHECK(ctl.RelockHold(now) == HeadLockController::kRelockBaseSeconds);
		CHECK(settleAndLock());
		CHECK(slip());
		CHECK(ctl.RelockHold(now) == 2.0 * HeadLockController::kRelockBaseSeconds);
		for (int i = 0; i < 12; ++i) {
			finishHandback();
			settleAndLock();
			slip();
		}
		CHECK(ctl.RelockHold(now) <= HeadLockController::kRelockMaxSeconds);
		CHECK(ctl.RelockHold(now + HeadLockController::kRelockWindowSeconds + 1.0) == 0.0);
	}

	spacecal::HeadLockObservation GoodObservation()
	{
		spacecal::HeadLockObservation o;
		o.running = true;
		o.filterActive = true;
		o.batchOk = true;
		o.sigmaRotDeg = 0.2;
		o.sigmaPosMm = 4.0;
		return o;
	}

	void TestUserStopAfterSlipDoesNotHoldRelock()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		spacecal::HeadLockObservation o = GoodObservation();
		double now = 0.0;
		long long batch = 0;
		const auto step = [&]() {
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			return ctl.Observe(o);
		};
		const auto lockWithin = [&](double seconds) {
			const double start = now;
			while (now - start < seconds && ctl.Phase() != HeadLockPhase::Locked)
				step();
			return ctl.Phase() == HeadLockPhase::Locked ? now - start : -1.0;
		};
		const auto finishHandback = [&]() {
			NoteDriver(ctl, now, protocol::HeadLockOff);
			for (int i = 0; i < 6 && ctl.HandbackActive(); ++i)
				step();
			return !ctl.HandbackActive();
		};

		CHECK(lockWithin(10.0) > 0.0);
		o.mount.translation().x() += 0.020;
		o.mountReplaced = true;
		CHECK(step() == HeadLockController::Action::Unlock);
		o.mountReplaced = false;
		const double slipAt = now;
		CHECK(finishHandback());
		CHECK(ctl.RelockWait(now) == 0.0);
		const double relock = lockWithin(120.0);
		CHECK(relock > 0.0);
		CHECK(now - slipAt < HeadLockController::kRelockBaseSeconds);

		for (int i = 0; i < 20; ++i)
			step();
		CHECK(ctl.Stop(now));
		CHECK(ctl.TakeUnlock());
		CHECK(ctl.LastFallback() == spacecal::HeadLockFallback::UserStopped);
		CHECK(finishHandback());
		ctl.Start();
		CHECK(ctl.RelockWait(now) == 0.0);
		const double again = lockWithin(10.0);
		CHECK(again > 0.0 && again <= (HeadLockController::kSettleBatches + 1) * 0.5);

		ctl.SetMode(spacecal::CalibrationMode::Continuous, now);
		CHECK(ctl.TakeUnlock());
		CHECK(ctl.LastFallback() == spacecal::HeadLockFallback::ModeChanged);
		CHECK(finishHandback());
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, now);
		ctl.Start();
		CHECK(ctl.RelockWait(now) == 0.0);
		CHECK(lockWithin(10.0) > 0.0);
	}

	void TestStageFollowsTheLockCycle()
	{
		HeadLockController ctl;
		CHECK(ctl.Report(0.0).stage == spacecal::HeadLockStage::Off);
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		spacecal::HeadLockObservation o = GoodObservation();
		o.filterActive = false;
		double now = 0.0;
		long long batch = 0;
		const auto step = [&]() {
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			return ctl.Observe(o);
		};
		for (int i = 0; i < 40; ++i)
			step();
		spacecal::HeadLockReport r = ctl.Report(now);
		CHECK(r.stage == spacecal::HeadLockStage::LearningMount);
		CHECK(std::fabs(r.stageSeconds - (now - 0.5)) < 1e-9);
		CHECK(!r.settled);

		o.filterActive = true;
		step();
		r = ctl.Report(now + 0.25);
		CHECK(r.stage == spacecal::HeadLockStage::Settling);
		CHECK(std::fabs(r.stageSeconds - 0.25) < 1e-9);
		while (ctl.Phase() != HeadLockPhase::Locked && batch < 100)
			step();
		CHECK(ctl.Report(now).stage == spacecal::HeadLockStage::Locked);
		CHECK(ctl.Report(now).stageSeconds == 0.0);

		o.mount.translation().x() += 0.020;
		o.mountReplaced = true;
		CHECK(step() == HeadLockController::Action::Unlock);
		o.mountReplaced = false;
		CHECK(ctl.Report(now).stage == spacecal::HeadLockStage::Handback);
		NoteDriver(ctl, now, protocol::HeadLockOff);
		for (int i = 0; i < 4; ++i)
			step();
		CHECK(ctl.Phase() == HeadLockPhase::Engaging);
		for (int i = 0; i < HeadLockController::kSettleBatches + 2; ++i)
			step();
		r = ctl.Report(now);
		CHECK(r.stage == spacecal::HeadLockStage::Locked);
		CHECK(r.relockWaitSeconds == 0.0);
		while (ctl.Phase() != HeadLockPhase::Locked && batch < 400)
			step();
		CHECK(ctl.Report(now).stage == spacecal::HeadLockStage::Locked);

		o.filterActive = false;
		ctl.Stop(now);
		CHECK(ctl.Report(now).stage == spacecal::HeadLockStage::Handback);
		ctl.SetMode(spacecal::CalibrationMode::Continuous, now);
		NoteDriver(ctl, now, protocol::HeadLockOff);
		for (int i = 0; i < 4; ++i)
			step();
		CHECK(ctl.Report(now).stage == spacecal::HeadLockStage::Off);
	}

	void TestGlueStopsTheLockWhenContinuousEnds()
	{
		Rig rig(55);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Frozen());
		const int pollsBefore = s.polls;
		s.Tick(rig.Next());
		CHECK(s.polls == pollsBefore + 1);
		const Affine frozen = s.published;
		s.continuous = false;
		s.Tick(rig.Next());
		CHECK(s.unlocks == 1);
		CHECK(s.ctl.LastFallback() == spacecal::HeadLockFallback::UserStopped);
		CHECK(s.ctl.HandbackActive());
		CHECK(s.published.matrix() != frozen.matrix());
		CHECK(PosMm(s.published, frozen) < 6.0);
		CHECK(!s.ctl.Config(7).enable);
		CHECK(spacecal::HeadLockSampleGate(100, false, spacecal::CalibrationMode::HeadLock) == 100);
		CHECK(spacecal::HeadLockSampleGate(100, true, spacecal::CalibrationMode::HeadLock) == spacecal::kHeadLockWarmupSamples);
		CHECK(spacecal::HeadLockSampleGate(100, true, spacecal::CalibrationMode::Continuous) == 100);
		CHECK(spacecal::HeadLockSampleGate(12, true, spacecal::CalibrationMode::HeadLock) == 12);
		CHECK(!spacecal::HeadLockRunning(true, ContinuousEngine::Legacy));
		CHECK(!spacecal::HeadLockRunning(false, ContinuousEngine::Filter));
	}

	void TestUserStopHandsBackTheShadowCalibration()
	{
		Rig rig(51);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		for (int i = 0; i < 2400; ++i)
			s.Tick(rig.Next());
		const Affine frozen = s.published;
		const bool wasLocked = s.ctl.Stop(s.now);
		CHECK(wasLocked);
		CHECK(s.ctl.TakeUnlock());
		CHECK(!s.ctl.TakeUnlock());
		CHECK(s.ctl.HandbackActive());
		CHECK(s.ctl.LastFallback() == spacecal::HeadLockFallback::UserStopped);
		CHECK(spacecal::ApplyHeadLockHandback(s.calc, s.ctl));
		const Affine handed = s.calc.Transformation();
		std::printf("  user stop: handed-back C is %.2f mm / %.3f deg from the frozen C and %.2f mm / %.3f deg from the truth\n",
		            PosMm(handed, frozen), RotDeg(handed, frozen), PosMm(handed, rig.truth.C), RotDeg(handed, rig.truth.C));
		CHECK(PosMm(handed, frozen) < 6.0);
		CHECK(RotDeg(handed, frozen) < 0.3);
		CHECK(!spacecal::ApplyHeadLockHandback(s.calc, s.ctl));

		HeadLockController stopped;
		stopped.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		stopped.Start();
		CHECK(!stopped.Stop(1.0));
		CHECK(stopped.Phase() == HeadLockPhase::Off);
		CHECK(!stopped.TakeUnlock());
	}

	void TestModeChangeWhileLockedHandsBack()
	{
		Rig rig(61);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Frozen());
		s.mode = spacecal::CalibrationMode::Continuous;
		s.Tick(rig.Next());
		CHECK(s.unlocks == 1);
		CHECK(!s.ctl.TakeUnlock());
		CHECK(s.ctl.LastFallback() == spacecal::HeadLockFallback::ModeChanged);
		CHECK(s.ctl.HandbackActive());
		CHECK(!s.ctl.Frozen());
		NoteDriver(s.ctl, s.now, protocol::HeadLockOff);
		for (int i = 0; i < 80; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Off);
		CHECK(s.locks == 1);
		for (int i = 0; i < 2400; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Off);
		CHECK(s.locks == 1);
	}

	void TestHandbackWithoutShadowUsesTheMountedPairs()
	{
		Rig rig(71);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		const Affine frozen = s.published;

		Affine drift = Affine::Identity();
		drift.linear() = Eigen::AngleAxisd(1.5 * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
		drift.translation() = Eigen::Vector3d(0.012, -0.004, 0.009);
		rig.truth.C = drift * rig.truth.C;

		for (int i = 0; i < 1200; ++i) {
			const Sample sample = rig.Next();
			s.now += 0.05;
			spacecal::HeadLockObservation o = spacecal::MakeHeadLockObservation(s.calc, s.now, true, &sample);
			o.filterActive = false;
			s.ctl.Observe(o);
		}
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.ctl.Stop(s.now));
		Affine handed;
		CHECK(s.ctl.TakeHandback(handed));
		std::printf("  no shadow: handback C is %.2f mm / %.3f deg from the drifted truth (frozen C was %.2f mm / %.3f deg away)\n",
		            PosMm(handed, rig.truth.C), RotDeg(handed, rig.truth.C), PosMm(frozen, rig.truth.C), RotDeg(frozen, rig.truth.C));
		CHECK(PosMm(handed, rig.truth.C) < 3.0);
		CHECK(RotDeg(handed, rig.truth.C) < 0.3);

		HeadLockController bare;
		bare.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		bare.Start();
		Affine none;
		CHECK(!bare.TakeHandback(none));
	}

	void TestModeHandbackWithStaleStatusAndReconnect(bool interruptedHandback)
	{
		Rig rig(73);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Frozen());
		s.mode = spacecal::CalibrationMode::Continuous;
		s.ctl.SetMode(s.mode, s.now);
		CHECK(!s.ctl.Config(7).enable);
		if (interruptedHandback) {
			s.ctl.DriverDisconnected(s.now + 0.05);
			CHECK(s.ctl.HandbackActive());
		}
		NoteDriver(s.ctl, s.now + 0.1, protocol::HeadLockOff);
		const double stoppedAt = s.now;
		const auto poll = [](double) {
		};
		auto tick = spacecal::TickHeadLock(s.calc, s.ctl, s.mode, stoppedAt + 4.0, true, nullptr, poll);
		CHECK(tick.release.released && tick.release.handedBack);
		CHECK(s.ctl.HandbackActive());
		if (interruptedHandback) {
			const Affine handedBack = s.calc.Transformation();
			s.ctl.DriverDisconnected(stoppedAt + 4.1);
			NoteDriver(s.ctl, stoppedAt + 4.2, protocol::HeadLockExiting);
			tick = spacecal::TickHeadLock(s.calc, s.ctl, s.mode, stoppedAt + 4.2, true, nullptr, poll);
			CHECK(tick.release.released && !tick.release.handedBack);
			CHECK(s.ctl.HandbackActive());
			CHECK(s.calc.Transformation().matrix() == handedBack.matrix());
		}
		tick = spacecal::TickHeadLock(s.calc, s.ctl, s.mode, stoppedAt + HeadLockController::kHandbackMaxSeconds, true, nullptr, poll);
		CHECK(!tick.release.released);
		CHECK(s.ctl.Phase() == HeadLockPhase::Off);

		s.now = stoppedAt + HeadLockController::kHandbackMaxSeconds;
		s.mode = spacecal::CalibrationMode::HeadLock;
		s.ctl.SetMode(s.mode, s.now);
		RunUntilLocked(s, rig, 120.0);
		CHECK(s.ctl.Frozen());
		s.ctl.DriverDisconnected(s.now);
		CHECK(s.ctl.Phase() == HeadLockPhase::Engaging);
		CHECK(!s.ctl.Config(7).enable);
		CHECK(!s.ctl.Report(s.now).driverStatusValid);
	}

	void TestLostTrackerStaysLocked()
	{
		Rig rig(81);
		Session s;
		s.Begin(rig.truth.X, true, true);
		RunUntilLocked(s, rig, 120.0);
		const Affine frozen = s.published;
		const long long batches = s.calc.FilterBatches();
		for (int i = 0; i < 12000; ++i) {
			s.now += 0.05;
			const spacecal::HeadLockObservation o = spacecal::MakeHeadLockObservation(s.calc, s.now, true, nullptr);
			CHECK(s.ctl.Observe(o) == HeadLockController::Action::None);
		}
		CHECK(s.calc.FilterBatches() == batches);
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.ctl.Frozen());
		CHECK(s.published.matrix() == frozen.matrix());
		for (int i = 0; i < 600; ++i)
			s.Tick(rig.Next());
		CHECK(s.ctl.Phase() == HeadLockPhase::Locked);
		CHECK(s.unlocks == 0);
	}

	void TestStatusReportAndStaleness()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		spacecal::HeadLockReport r = ctl.Report(1.0);
		CHECK(r.mode == spacecal::CalibrationMode::HeadLock);
		CHECK(r.phase == HeadLockPhase::Engaging);
		CHECK(!r.driverStatusValid);
		CHECK(r.lastFallback == spacecal::HeadLockFallback::None);

		protocol::HeadLockStatus status{};
		status.state = protocol::HeadLockHolding;
		status.reason = protocol::HeadLockReasonTrackerLost;
		status.deltaMm = 12.5f;
		status.deltaDeg = 0.75f;
		status.trackerAgeMs = 480.0f;
		ctl.NoteDriverStatus(status, 10.0);
		r = ctl.Report(10.5);
		CHECK(r.driverStatusValid);
		CHECK(r.driverState == protocol::HeadLockHolding);
		CHECK(r.holdReason == protocol::HeadLockReasonTrackerLost);
		CHECK(r.deltaMm == 12.5f && r.deltaDeg == 0.75f && r.trackerAgeMs == 480.0f);
		r = ctl.Report(10.0 + HeadLockController::kStatusStaleSeconds + 0.5);
		CHECK(!r.driverStatusValid);
		ctl.NoteDriverStatus(status, 20.0);
		ctl.ClearDriverStatus();
		CHECK(!ctl.Report(20.1).driverStatusValid);
		CHECK(ctl.StatusWanted());
		ctl.SetMode(spacecal::CalibrationMode::Continuous, 21.0);
		CHECK(!ctl.StatusWanted());
		CHECK(ctl.Report(22.0).mode == spacecal::CalibrationMode::Continuous);
	}

	void TestHandbackTimesOutWithoutDriverStatus()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		spacecal::HeadLockObservation o;
		o.running = true;
		o.filterActive = true;
		o.sigmaRotDeg = 0.1;
		o.sigmaPosMm = 1.0;
		double now = 0.0;
		long long batch = 0;
		while (ctl.Phase() != HeadLockPhase::Locked && batch < 100) {
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			ctl.Observe(o);
		}
		CHECK(ctl.Phase() == HeadLockPhase::Locked);
		CHECK(ctl.Stop(now));
		const double stoppedAt = now;
		while (now - stoppedAt < HeadLockController::kHandbackMaxSeconds - 0.6) {
			now += 0.5;
			o.time = now;
			ctl.Observe(o);
		}
		CHECK(ctl.HandbackActive());
		for (int i = 0; i < 4; ++i) {
			now += 0.5;
			o.time = now;
			ctl.Observe(o);
		}
		CHECK(!ctl.HandbackActive());
	}

	void TestSettleRuleRejectsUnsettledFilters()
	{
		using Obs = spacecal::HeadLockObservation;
		struct Case
		{
			const char* name;
			void (*apply)(Obs&, int);
		};
		const Case cases[] = {
		    {"wide rotation sigma", [](Obs& o, int) { o.sigmaRotDeg = HeadLockController::kSettleSigmaRotDeg * 1.2; }},
		    {"wide position sigma", [](Obs& o, int) { o.sigmaPosMm = HeadLockController::kSettleSigmaPosMm * 1.2; }},
		    {"filter inactive", [](Obs& o, int) { o.filterActive = false; }},
		    {"failed batch", [](Obs& o, int) { o.batchOk = false; }},
		    {"restarting", [](Obs& o, int) { o.restarted = true; }},
		    {"position creeping",
			 [](Obs& o, int i) { o.calibration.translation().x() = i * HeadLockController::kSettleStepPosMm * 1.5e-3; }},
		    {"rotation creeping",
			 [](Obs& o, int i) {
			     o.calibration.linear() =
			         Eigen::AngleAxisd(i * HeadLockController::kSettleStepRotDeg * 1.5 * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
		     }},
		};
		for (const Case& c : cases) {
			HeadLockController ctl;
			ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
			ctl.Start();
			bool locked = false;
			for (int i = 1; i <= 300; ++i) {
				Obs o = GoodObservation();
				o.time = i * 0.5;
				o.batchCount = i;
				c.apply(o, i);
				locked = ctl.Observe(o) == HeadLockController::Action::Lock || locked;
			}
			if (locked) std::printf("  settle rule let '%s' lock\n", c.name);
			CHECK(!locked);
			CHECK(ctl.Phase() == HeadLockPhase::Engaging);
		}

		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		int lockedAt = 0;
		for (int i = 1; i <= 40 && !lockedAt; ++i) {
			Obs o = GoodObservation();
			o.time = i * 0.5;
			o.batchCount = i;
			for (int repeat = 0; repeat < 5; ++repeat) {
				if (ctl.Observe(o) == HeadLockController::Action::Lock) lockedAt = i;
			}
		}
		CHECK(lockedAt == HeadLockController::kSettleBatches + 1);
		CHECK(ctl.Frozen());

		HeadLockController jumpy;
		jumpy.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		jumpy.Start();
		for (int i = 1; i <= 40; ++i) {
			Obs o = GoodObservation();
			o.time = i * 0.5;
			o.batchCount = i;
			o.restarted = i == 5;
			jumpy.Observe(o);
		}
		CHECK(jumpy.Frozen());
	}

	void TestRestartAndRecenterDoNotCauseFallback()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();
		long long batch = 0;
		double now = 0.0;
		const auto step = [&](bool restarted, double mountSlipDeg) {
			spacecal::HeadLockObservation o = GoodObservation();
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			o.restarted = restarted;
			o.mount.linear() = Eigen::AngleAxisd(mountSlipDeg * kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
			return ctl.Observe(o);
		};
		for (int i = 0; i < 20 && !ctl.Frozen(); ++i)
			step(false, 0.0);
		CHECK(ctl.Frozen());
		for (int i = 0; i < 100; ++i)
			CHECK(step(i % 3 == 0, 0.0) == HeadLockController::Action::None);
		CHECK(ctl.Frozen());
		for (int i = 0; i < HeadLockController::kSlipBatches - 1; ++i)
			CHECK(step(false, HeadLockController::kSlipRotDeg + 0.5) == HeadLockController::Action::None);
		CHECK(step(false, 0.0) == HeadLockController::Action::None);
		for (int i = 0; i < HeadLockController::kSlipBatches - 1; ++i)
			CHECK(step(false, HeadLockController::kSlipRotDeg + 0.5) == HeadLockController::Action::None);
		CHECK(ctl.Frozen());
		for (int i = 0; i < 3; ++i)
			step(false, HeadLockController::kSlipRotDeg - 0.5);
		CHECK(ctl.Frozen());
		HeadLockController::Action last = HeadLockController::Action::None;
		for (int i = 0; i < HeadLockController::kSlipBatches + 2 && last != HeadLockController::Action::Unlock; ++i)
			last = step(false, HeadLockController::kSlipRotDeg + 0.5);
		CHECK(last == HeadLockController::Action::Unlock);
		CHECK(ctl.LastFallback() == spacecal::HeadLockFallback::MountSlipped);

		HeadLockController wide;
		wide.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		wide.Start();
		long long fb = 0;
		double fnow = 0.0;
		const auto fstep = [&](double slipMm) {
			spacecal::HeadLockObservation o = GoodObservation();
			fnow += 0.5;
			o.time = fnow;
			o.batchCount = ++fb;
			o.mount.translation().y() = slipMm * 1e-3;
			return wide.Observe(o);
		};
		for (int i = 0; i < 20 && !wide.Frozen(); ++i)
			fstep(0.0);
		CHECK(wide.Frozen());
		for (int i = 0; i < 60; ++i)
			CHECK(fstep(HeadLockController::kSlipPosMm - 1.0) == HeadLockController::Action::None);
		HeadLockController::Action lastWide = HeadLockController::Action::None;
		for (int i = 0; i < HeadLockController::kSlipBatches + 2 && lastWide != HeadLockController::Action::Unlock; ++i)
			lastWide = fstep(HeadLockController::kSlipPosMm + 1.0);
		CHECK(lastWide == HeadLockController::Action::Unlock);
	}

	void TestStaleConfigGenerationExitDoesNotAbortNewLock()
	{
		HeadLockController ctl;
		ctl.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		ctl.Start();

		protocol::HeadLockStatus prev{};
		prev.state = protocol::HeadLockOff;
		prev.reason = protocol::HeadLockReasonOutputLimit;
		prev.configGeneration = 5;
		ctl.NoteDriverStatus(prev, 0.5);

		double now = 1.0;
		long long batch = 0;
		const auto lock = [&]() {
			for (int i = 0; i < 40 && ctl.Phase() != HeadLockPhase::Locked; ++i) {
				spacecal::HeadLockObservation o = GoodObservation();
				now += 0.5;
				o.time = now;
				o.batchCount = ++batch;
				ctl.Observe(o);
			}
			return ctl.Phase() == HeadLockPhase::Locked;
		};

		CHECK(lock());
		CHECK(!ctl.TakeUnlock());

		protocol::HeadLockStatus staleOff{};
		staleOff.state = protocol::HeadLockOff;
		staleOff.reason = protocol::HeadLockReasonOutputLimit;
		staleOff.configGeneration = 5;
		ctl.NoteDriverStatus(staleOff, now + 0.1);
		CHECK(ctl.Phase() == HeadLockPhase::Locked);
		CHECK(!ctl.TakeUnlock());

		protocol::HeadLockStatus staleExiting{};
		staleExiting.state = protocol::HeadLockExiting;
		staleExiting.reason = protocol::HeadLockReasonMountUnverified;
		staleExiting.configGeneration = 5;
		ctl.NoteDriverStatus(staleExiting, now + 0.2);
		CHECK(ctl.Phase() == HeadLockPhase::Locked);
		CHECK(!ctl.TakeUnlock());

		protocol::HeadLockStatus freshLocked{};
		freshLocked.state = protocol::HeadLockLocked;
		freshLocked.reason = protocol::HeadLockReasonNone;
		freshLocked.configGeneration = 6;
		ctl.NoteDriverStatus(freshLocked, now + 0.3);
		CHECK(ctl.Phase() == HeadLockPhase::Locked);

		protocol::HeadLockStatus freshExit{};
		freshExit.state = protocol::HeadLockExiting;
		freshExit.reason = protocol::HeadLockReasonOutputLimit;
		freshExit.configGeneration = 6;
		ctl.NoteDriverStatus(freshExit, now + 0.4);
		CHECK(ctl.Phase() == HeadLockPhase::Handback);
		CHECK(ctl.TakeUnlock());
		CHECK(ctl.LastFallback() == spacecal::HeadLockFallback::OutputLimit);
		Affine handback;
		CHECK(ctl.TakeHandback(handback));

		protocol::HeadLockStatus offGen6{};
		offGen6.state = protocol::HeadLockOff;
		offGen6.reason = protocol::HeadLockReasonNone;
		offGen6.configGeneration = 6;
		ctl.NoteDriverStatus(offGen6, now + 0.5);
		for (int i = 0; i < 8 && ctl.HandbackActive(); ++i) {
			spacecal::HeadLockObservation o = GoodObservation();
			now += 0.5;
			o.time = now;
			o.batchCount = ++batch;
			ctl.Observe(o);
		}
		CHECK(ctl.Phase() == HeadLockPhase::Engaging);
		CHECK(lock());

		protocol::HeadLockStatus freshUnverified{};
		freshUnverified.state = protocol::HeadLockOff;
		freshUnverified.reason = protocol::HeadLockReasonMountUnverified;
		freshUnverified.configGeneration = 7;
		ctl.NoteDriverStatus(freshUnverified, now + 0.1);
		CHECK(ctl.Phase() == HeadLockPhase::Handback);
		CHECK(ctl.TakeUnlock());
		CHECK(ctl.LastFallback() == spacecal::HeadLockFallback::MountUnverified);
		CHECK(!ctl.TakeHandback(handback));
	}

}

int main()
{
	Metrics::enableLogs = false;

	TestSettingsAcknowledgments();
	TestAlwaysOnDiagnosticFile();
	TestEngageNeedsTrustedMountAndSettling();
	TestLockedPublishesNothingAndShadowKeepsRunning();
	TestConfigCarriesTheLockedMount();
	TestSlipFallsBackAndRelocksWithHysteresis();
	TestRepeatedFallbacksBackOff();
	TestUserStopAfterSlipDoesNotHoldRelock();
	TestStageFollowsTheLockCycle();
	TestGlueStopsTheLockWhenContinuousEnds();
	TestUserStopHandsBackTheShadowCalibration();
	TestModeChangeWhileLockedHandsBack();
	TestModeHandbackWithStaleStatusAndReconnect(false);
	TestModeHandbackWithStaleStatusAndReconnect(true);
	TestHandbackWithoutShadowUsesTheMountedPairs();
	TestLostTrackerStaysLocked();
	TestStatusReportAndStaleness();
	TestHandbackTimesOutWithoutDriverStatus();
	TestSettleRuleRejectsUnsettledFilters();
	TestRestartAndRecenterDoNotCauseFallback();
	TestStaleConfigGenerationExitDoesNotAbortNewLock();

	if (failures == 0) {
		std::printf("headlock_overlay_tests: all tests passed\n");
		return 0;
	}
	std::printf("headlock_overlay_tests: %d failure(s)\n", failures);
	return 1;
}
