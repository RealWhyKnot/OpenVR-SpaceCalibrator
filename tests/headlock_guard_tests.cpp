#include <iostream>

#include "Calibration.h"
#include "CalibrationMetrics.h"
#include "CalibrationRecording.h"
#include "HeadLockObserve.h"
#include "PoseHealth.h"
#include "headlock_recorded_slices.h"

#include <cstdio>
#include <sstream>

CalibrationContext CalCtx;

namespace jointcal {
	template <class Tag, typename Tag::Member member> struct TestAccess
	{
		friend typename Tag::Member Get(Tag) { return member; }
	};

	struct MountWorkerField
	{
		using Member = MountWorker JointFilter::*;
		friend Member Get(MountWorkerField);
	};

	struct MountAdvance
	{
		using Member = void (JointFilter::*)();
		friend Member Get(MountAdvance);
	};

	struct EvaluateMountJob
	{
		using Member = void (*)(MountJob&);
		friend Member Get(EvaluateMountJob);
	};

	struct FilterEstimate
	{
		using Member = State JointFilter::*;
		friend Member Get(FilterEstimate);
	};

	template struct TestAccess<MountWorkerField, &JointFilter::mountWorker_>;
	template struct TestAccess<MountAdvance, &JointFilter::AdvanceMountCheck>;
	template struct TestAccess<EvaluateMountJob, &JointFilter::EvaluateMountJob>;
	template struct TestAccess<FilterEstimate, &JointFilter::st_>;
}

namespace {
	using namespace spacecal::headlock;
	int failures = 0;

	void Check(bool ok, const char* expression, int line)
	{
		if (ok) return;
		std::printf("line %d: %s\n", line, expression);
		++failures;
	}

#define CHECK(condition) Check(condition, #condition, __LINE__)

	::Pose ToPose(const spacecal::headlock::Pose& pose)
	{
		::Pose result;
		result.rot = Eigen::Quaterniond(pose.q.w, pose.q.x, pose.q.y, pose.q.z).normalized().toRotationMatrix();
		result.trans = {pose.p.x, pose.p.y, pose.p.z};
		return result;
	}

	Sample ToSample(const Input& frame)
	{
		return {ToPose(frame.hmd), ToPose(frame.tracker), frame.ta};
	}

	void TestExcursionAdmission()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.guardPairMotion = true;
		calc.setRelativeTransformation(Eigen::AffineCompact3d::Identity(), true);
		long long before = 0;
		uint64_t generation = 0;
		for (unsigned i = 0; i < std::size(fixtures::excursion); ++i) {
			const Sample sample = ToSample(fixtures::excursion[i]);
			const size_t initialCount = calc.SampleCount();
			if (i == fixtures::excursionStart) {
				before = calc.FilterBatches();
				generation = calc.Filter().Generation();
			}
			const bool accepted = calc.PushSample(sample);
			if (i >= fixtures::excursionStart && i < fixtures::excursionStart + 15) {
				CHECK(!accepted);
				CHECK(calc.SampleCount() == initialCount);
				CHECK(calc.FilterBatches() == before);
				CHECK(calc.Filter().Generation() > generation);
				CHECK(calc.PairStatus() == PairState::TrackerQuarantine);
				CHECK(calc.Filter().LastEvent().kind == jointcal::FilterEvent::None);
			}
		}
		CHECK(calc.PairStatus() == PairState::Accept);
		CHECK(calc.Filter().LastEvent().kind != jointcal::FilterEvent::MountReplace);
	}

	void TestDropoutAndFreshness()
	{
		CHECK(spacecal::FreshPosePair(2.0, 1.901, 1.915));
		CHECK(!spacecal::FreshPosePair(2.0, 1.899, 1.912));
		CHECK(!spacecal::FreshPosePair(2.0, 1.97, 1.996));
		vr::DriverPose_t pose{};
		pose.poseTimeOffset = -0.101;
		CHECK(!spacecal::FreshPosePair(2.0, spacecal::DevicePoseTime(2.0, pose), 1.99));

		for (const double gap : {0.10, 0.434, 1.20}) {
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.guardPairMotion = true;
			calc.setRelativeTransformation(Eigen::AffineCompact3d::Identity(), true);
			double time = 1.0;
			const spacecal::headlock::Pose eye{{}, {0.0, 1.5, 0.0}};
			auto push = [&] {
				time += 0.04;
				return calc.PushSample(ToSample({time, eye, time, eye, true}));
			};
			for (int i = 0; i < 9; ++i)
				CHECK(push());
			CHECK(!calc.PushSample(calc.LastSample()));
			const size_t count = calc.SampleCount();
			const Sample stale = ToSample({time + 0.01, eye, time - 0.101, eye, true});
			CHECK(!calc.PushSample(stale, time + 0.01, time - 0.101));
			CHECK(calc.SampleCount() == count);
			calc.InterruptSamples();
			time += gap;
			for (int i = 0; i < 9; ++i)
				CHECK(push());
			CHECK(calc.FilterBatches() == 0);
			CHECK(push());
			CHECK(calc.FilterBatches() == 1);
			const auto generation = calc.Filter().Generation();
			calc.InterruptSamples(true);
			CHECK(calc.Filter().Generation() == generation + 1);
			CHECK(calc.Filter().HasCalibration());
		}
	}

	jointcal::Sample MountSample(int i, const Eigen::AffineCompact3d& mount)
	{
		const double t = i * 0.03;
		const Eigen::Quaterniond motion = Eigen::AngleAxisd(0.8 * std::sin(t * 2.0), Eigen::Vector3d::UnitX()) *
		                                  Eigen::AngleAxisd(1.2 * std::cos(t * 1.1), Eigen::Vector3d::UnitZ()) *
		                                  Eigen::AngleAxisd(1.5 * std::sin(t * 1.7), Eigen::Vector3d::UnitY());
		const Eigen::Vector3d eye(0.3 * std::sin(t), 1.5 + 0.4 * std::cos(t * 2.1), 0.4 * std::sin(t * 0.47));
		jointcal::Sample sample;
		sample.R = motion.toRotationMatrix();
		sample.p = eye;
		sample.Q = sample.R * mount.linear();
		sample.q = eye + sample.R * mount.translation();
		sample.t = t;
		return sample;
	}

	Sample ToOverlaySample(const jointcal::Sample& sample)
	{
		::Pose reference, tracker;
		reference.rot = sample.R;
		reference.trans = sample.p;
		tracker.rot = sample.Q;
		tracker.trans = sample.q;
		return {reference, tracker, sample.t};
	}

	void TestMissingDriverBasisExpires()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.SetPairPolicy(true, true, true);
		const spacecal::headlock::Pose eye{{}, {0.0, 1.5, 0.0}};
		const spacecal::headlock::Pose jumped{{}, {2.0, 1.5, 0.0}};
		for (int i = 0; i < 12; ++i) {
			const double time = 1.0 + 0.05 * i;
			const auto& head = i < 3 ? eye : jumped;
			calc.PushSample(ToSample({time, head, time, eye, true}));
		}
		CHECK(calc.GetFilterContinuity().waitForDriverBasis);
		CHECK(Distance(calc.ReferenceBasis(), {}) < 1e-12);
		calc.AdvancePairTime(6.5);
		CHECK(calc.GetFilterContinuity().waitForDriverBasis);
		calc.AdvancePairTime(7.0);
		CHECK(!calc.GetFilterContinuity().waitForDriverBasis);
		CHECK(calc.SampleCount() == 0);
		CHECK(calc.PushSample(ToSample({7.0, jumped, 7.0, eye, true})));
		CHECK(!calc.GetFilterContinuity().waitForDriverBasis);
		CHECK(calc.SampleCount() == 1);
	}

	void TestAsynchronousOverlayBatch()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.SetPairPolicy(true, false, false);
		spacecal::PoseCallbacks reference, tracker;
		protocol::DriverPoseShmem::AugmentedPose sample{};
		auto& pose = sample.pose;
		pose.poseIsValid = pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation = {1, 0, 0, 0};
		pose.qWorldFromDriverRotation = {1, 0, 0, 0};
		const auto tick = [&](double time) {
			spacecal::MatchedPoses pair;
			const auto availability = reference.Match(tracker, time, pair);
			if (availability == spacecal::PairAvailability::Gap) calc.InterruptSamples();
			if (availability == spacecal::PairAvailability::Fresh) {
				const spacecal::headlock::Pose eye{{}, {pair.reference.vecPosition[0], 1.5, 0.0}};
				CHECK(calc.PushSample(ToSample({time, eye, time, eye, true}), pair.referenceTime, pair.targetTime));
			}
			return availability;
		};
		int waiting = 0;
		for (int i = 0; i < 22; ++i) {
			const double time = 1.0 + i * 0.015;
			reference.Push(time, sample);
			if (i % 2 == 0) tracker.Push(time - 0.005, sample);
			waiting += tick(time) == spacecal::PairAvailability::Waiting;
		}
		CHECK(waiting >= 9);
		CHECK(calc.SampleCount() == 11);
		CHECK(calc.FilterBatches() == 1);
		CHECK(tick(1.5) == spacecal::PairAvailability::Gap);
	}

	void TestReferenceFrameRetainsSamplesAcrossRepeatedBlips(ContinuousEngine engine, bool headLock)
	{
		CalibrationCalc calc;
		calc.engine = engine;
		calc.enableStaticRecalibration = true;
		calc.SetPairPolicy(true, headLock, headLock);
		spacecal::PoseCallbacks reference, target;
		protocol::DriverPoseShmem::AugmentedPose hmd{}, tracker{};
		hmd.pose.poseIsValid = hmd.pose.deviceIsConnected = true;
		hmd.pose.result = vr::TrackingResult_Running_OK;
		hmd.pose.qWorldFromDriverRotation = {1, 0, 0, 0};
		tracker.pose = hmd.pose;
		tracker.admission = protocol::PoseAdmission::Ready;
		const auto tick = [&](int frame) {
			const double time = 1.0 + frame * 0.05;
			const Vec3 rotation{0.3 * std::sin(time), 0.3 * std::sin(1.2 * time), 0.3 * std::sin(1.4 * time)};
			const Quat q = detail::Exp(rotation);
			hmd.pose.qRotation = tracker.pose.qRotation = {q.w, q.x, q.y, q.z};
			hmd.pose.vecPosition[0] = 0.1 * std::sin(1.7 * time);
			hmd.pose.vecPosition[1] = 1.5 + 0.1 * std::sin(1.1 * time);
			hmd.pose.vecPosition[2] = 0.1 * std::sin(1.3 * time);
			std::copy_n(hmd.pose.vecPosition, 3, tracker.pose.vecPosition);
			tracker.pose.vecPosition[0] -= 0.1;
			reference.Push(time, hmd);
			target.Push(time, tracker);
			spacecal::MatchedPoses pair;
			if (reference.Match(target, time, pair) != spacecal::PairAvailability::Fresh) {
				calc.InterruptSamples();
				return;
			}
			calc.SetReferenceFrame({0, 3, pair.referenceEpoch, pair.targetEpoch, pair.referenceBasisGeneration});
			CHECK(calc.PushSample(
			    {{pair.reference.qRotation, pair.reference.vecPosition}, {pair.target.qRotation, pair.target.vecPosition}, time},
			    pair.referenceTime, pair.targetTime));
		};
		for (int i = 0; i < 120; ++i) {
			hmd.admission = i % 6 == 5 ? protocol::PoseAdmission::Unavailable : protocol::PoseAdmission::Ready;
			tick(i);
		}
		CHECK(calc.SampleCount() == 100);
		CHECK(calc.SampleCount() >= spacecal::HeadLockSampleGate(
		                                80, true, headLock ? spacecal::CalibrationMode::HeadLock : spacecal::CalibrationMode::Continuous));
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.0, 0.025, false));
		CHECK((calc.Transformation().translation() - Eigen::Vector3d(0.1, 0.0, 0.0)).norm() < 0.001);

		hmd.admission = protocol::PoseAdmission::Ready;
		++hmd.continuityEpoch;
		tick(120);
		tick(121);
		CHECK(calc.SampleCount() == 1);
		tick(122);
		CHECK(calc.SampleCount() == 2);
		++hmd.referenceBasisGeneration;
		tick(123);
		tick(124);
		CHECK(calc.SampleCount() == 1);
		calc.ResetReferenceFrame();
		CHECK(calc.SampleCount() == 0);
	}

	void TestTargetEpochAndRebaseTimeout()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.enableStaticRecalibration = false;
		calc.lockRelativePosition = true;
		const Eigen::AffineCompact3d mount = Eigen::AffineCompact3d::Identity();
		calc.setRelativeTransformation(mount, true);
		calc.SetReferenceFrame({0, 3, 0, 0, 0});
		auto prior = Eigen::AffineCompact3d::Identity();
		prior.translation().x() = 0.1;
		calc.SetSolveState({true, prior, 1.0});
		const auto fill = [&](double start, double delta, double interval = 0.05) {
			for (int i = 0; i < 120; ++i) {
				auto observation = MountSample(i, mount);
				observation.t = start + i * interval;
				observation.q.x() -= delta;
				const Sample sample = ToOverlaySample(observation);
				CHECK(calc.PushSample(sample));
			}
		};
		bool lerp = false;
		fill(1.0, 0.1);
		CHECK(calc.SampleCount() == 120 && calc.isValid());
		calc.SetReferenceFrame({0, 3, 0, 1, 0});
		CHECK(calc.SampleCount() == 0 && calc.RecoveringRebase());
		fill(7.0, 0.1);
		CHECK(calc.SampleCount() > 0);
		calc.SetReferenceFrame({0, 3, 0, 1, 0, 1});
		CHECK(calc.SampleCount() == 0 && calc.RecoveringRebase());
		calc.AdvancePairTime(14.0);
		fill(14.0, -0.1, 0.04);
		CHECK(!calc.ComputeIncremental(lerp, 1.0, 0.025, false) && calc.RecoveringRebase());
		calc.AdvancePairTime(19.0);
		CHECK(calc.ComputeIncremental(lerp, 1.0, 0.025, false) && !calc.RecoveringRebase());
		CHECK(std::abs(calc.Transformation().translation().x() + 0.1) < 0.003);
	}

	void TestCalibrationAfterRebase(bool incremental)
	{
		using hlPose = spacecal::headlock::Pose;
		Filter driver;
		const hlPose origin{detail::Exp({0.0, 0.8, 0.0}), {1.2, -0.6, 0.4}};
		const hlPose eye{{}, {0.0, 1.5, 0.0}};
		for (int i = 1; i <= 35; ++i) {
			const double time = i * 0.02;
			const auto step = driver.Step({time, i < 10 ? eye : Product(origin, eye), time, eye, true});
			CHECK(Distance(step.out, eye) < 1e-10);
		}
		CHECK(driver.Rebases() == 1);
		driver.BeginExit();
		for (int i = 36; i <= 45 && !driver.ExitDone(); ++i) {
			const double time = i * 0.02;
			const auto step = driver.Step({time, Product(origin, eye), time, eye, true});
			CHECK(Distance(step.out, eye) < 1e-10);
		}
		CHECK(driver.ExitDone());

		const Eigen::AffineCompact3d expected(Eigen::Translation3d(0.35, -0.26, 0.16) * Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitY()));
		const Eigen::AffineCompact3d mount(Eigen::Translation3d(0.02, 0.09, -0.04));
		const auto inverse = expected.inverse();
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Legacy;
		calc.SetReferenceBasis(driver.Basis());
		calc.Clear();
		calc.setRelativeTransformation(mount, true);
		for (int i = 0; i < 160; ++i) {
			const auto sample = MountSample(i, mount);
			const Eigen::Quaterniond rotation(sample.R);
			const hlPose reference{{rotation.w(), rotation.x(), rotation.y(), rotation.z()}, {sample.p.x(), sample.p.y(), sample.p.z()}};
			::Pose target;
			target.rot = inverse.linear() * sample.Q;
			target.trans = inverse * sample.q;
			CHECK(calc.PushSample({ToPose(Product(origin, reference)), target, sample.t}));
			CHECK((calc.LastSample().ref.trans - sample.p).norm() < 1e-10);
			CHECK((calc.LastSample().ref.rot - sample.R).norm() < 1e-10);
		}
		bool lerp = false;
		CHECK(incremental ? calc.ComputeIncremental(lerp, 1.0, 0.05, false) : calc.ComputeOneshot(false));
		CHECK(calrec::TranslationGapMm(calc.Transformation(), expected) < 1e-7);
		CHECK(calrec::RotationGapDeg(calc.Transformation(), expected) < 1e-8);
	}

	void TestPhysicalMountEvidence(double metres, double degrees, bool physical)
	{
		using spacecal::HeadLockController;
		{
			jointcal::JointFilter filter;
			filter.cfg.lockRelative = true;
			filter.cfg.guardedPairs = true;
			filter.SetMountPrior(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), true);
			HeadLockController lock;
			lock.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
			lock.Start();
			Eigen::AffineCompact3d moved = Eigen::AffineCompact3d::Identity();
			moved.linear() = Eigen::AngleAxisd(degrees * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
			moved.translation().x() = metres;
			unsigned replaced = 0, restarts = 0, releases = 0;
			for (int i = 0; i < 1800; ++i) {
				if (i == 400) CHECK(lock.Frozen());
				const auto sample = MountSample(i, i >= 400 ? moved : Eigen::AffineCompact3d::Identity());
				if (!filter.Push(sample)) continue;
				const auto event = filter.LastEvent().kind;
				const auto& state = filter.Get();
				spacecal::HeadLockObservation o;
				o.time = sample.t;
				o.running = true;
				o.filterActive = filter.Trusted() && filter.HasCalibration();
				o.batchCount = (i + 1) / jointcal::FilterConfig::kBatch;
				o.restarted = event == jointcal::FilterEvent::Start || event == jointcal::FilterEvent::Jump;
				o.mountReplaced = event == jointcal::FilterEvent::MountReplace;
				o.batchOk = filter.LastBatchOk();
				o.mountVerified = filter.Trusted() && o.batchOk;
				o.calibration.linear() = state.Rc;
				o.calibration.translation() = state.tc;
				o.mount.linear() = state.Rx;
				o.mount.translation() = state.x;
				o.sigmaRotDeg = 0.1;
				o.sigmaPosMm = 1.0;
				restarts += event == jointcal::FilterEvent::Jump;
				replaced += o.mountReplaced;
				releases += lock.Observe(o) == HeadLockController::Action::Unlock;
			}
			std::printf("mount evidence %.1f mm / %.1f deg: %u restarts, %u replacements, %u releases\n", metres * 1000.0, degrees,
			            restarts, replaced, releases);
			CHECK(replaced == (physical ? 1u : 0u));
			CHECK(releases == (physical ? 1u : 0u));
			if (!physical) CHECK(restarts == 0 && lock.Frozen());
			CHECK((filter.Get().x - moved.translation()).norm() < 0.004);
			const auto verified = filter.Checkpoint().verifiedMount;
			const Eigen::AffineCompact3d expected = physical ? moved : Eigen::AffineCompact3d::Identity();
			CHECK((verified.x - expected.translation()).norm() < 1e-9);
			CHECK((verified.Rx - expected.linear()).norm() < 1e-9);
		}
	}

	void TestPostRebaseCorrectionAtEye()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.SetPairPolicy(true, true, true);
		const Eigen::AffineCompact3d mount = Eigen::AffineCompact3d::Identity();
		calc.setRelativeTransformation(mount, true);
		bool lerp = false;
		const double angle = 0.99 * jointcal::kDeg;
		const double translation = 0.084108034;
		const double eyeJump = 0.044028814;
		const Eigen::Vector3d eye(0, (translation - eyeJump) / std::sin(angle), 0);
		const Eigen::Vector3d offset = eye - MountSample(799, mount).p;
		const auto push = [&](int i) {
			auto sample = MountSample(i, mount);
			sample.p += offset;
			sample.q += offset;
			if (i >= 160) sample.p.x() += 0.004;
			CHECK(calc.PushSample(ToOverlaySample(sample)));
			if (calc.SampleCount() > 80) calc.ShiftSample();
		};

		for (int i = 0; i < 160; ++i)
			push(i);
		CHECK(calc.ComputeIncremental(lerp, 1.0, 0.05, false));
		for (int i = 160; i < 640; ++i) {
			push(i);
			if ((i + 1) % 10 == 0) calc.ComputeIncremental(lerp, 1.0, 0.05, false);
		}
		calc.SetReferenceBasis({}, true);
		for (int i = 640; i <= 799; ++i)
			push(i);
		CHECK(calc.GetFilterContinuity().recoveringRebase);
		const auto previous = calc.Transformation();
		auto& filter = const_cast<jointcal::JointFilter&>(calc.Filter());
		auto& estimate = filter.*Get(jointcal::FilterEstimate{});
		const auto genuine = estimate;
		const Eigen::AffineCompact3d correction(Eigen::Translation3d(translation, 0., 0.) *
		                                        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
		const Eigen::AffineCompact3d faulty = previous * correction;
		estimate.Rc = faulty.linear();
		estimate.tc = faulty.translation();
		CHECK(std::fabs((faulty * eye - previous * eye).norm() - eyeJump) < 0.001);
		CHECK(!calc.ComputeIncremental(lerp, 1.0, 0.05, false));
		CHECK(calc.Transformation().matrix() == previous.matrix());

		estimate = genuine;
		for (int i = 800; i < 1450; ++i) {
			push(i);
			if ((i + 1) % 10 == 0) CHECK(calc.ComputeIncremental(lerp, 1.0, 0.05, false));
		}
		CHECK(!calc.GetFilterContinuity().recoveringRebase);
		CHECK((calc.Transformation().translation() - Eigen::Vector3d(0.004, 0., 0.)).norm() < 0.002);
	}

	void TestLateMountJob()
	{
		jointcal::JointFilter filter;
		filter.cfg.asyncCheck = true;
		filter.SetMountPrior(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), true);
		const Eigen::AffineCompact3d mount = Eigen::AffineCompact3d::Identity();
		for (int i = 0; i < 10; ++i)
			filter.Push(MountSample(i, mount));
		CHECK(filter.HasCalibration());
		const auto estimate = filter.Get();
		auto& queued = (filter.*Get(jointcal::MountWorkerField{})).job;
		auto job = std::make_shared<jointcal::MountJob>();
		job->generation = filter.Generation();
		job->result.ok = true;
		job->result.verified = true;
		job->result.r.state = estimate;
		job->result.r.state.x.x() += 0.030;
		job->result.P = filter.Covariance();
		queued = job;
		filter.Interrupt(true);
		CHECK(!queued);
		CHECK(filter.Generation() != job->generation);
		job->done.store(true, std::memory_order_release);
		queued = std::move(job);
		(filter.*Get(jointcal::MountAdvance{}))();
		CHECK(!queued);
		CHECK((filter.Get().x - estimate.x).norm() == 0.0);
		CHECK(filter.LastEvent().kind == jointcal::FilterEvent::None);
	}

	void TestHeadLockReleaseThreshold()
	{
		using spacecal::HeadLockController;
		for (const bool rotate : {false, true}) {
			HeadLockController lock;
			lock.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
			lock.Start();
			spacecal::HeadLockObservation o;
			o.running = true;
			o.filterActive = true;
			o.sigmaRotDeg = 0.1;
			o.sigmaPosMm = 1.0;
			const auto step = [&] {
				o.time += 0.5;
				++o.batchCount;
				return lock.Observe(o);
			};
			for (int i = 0; i <= HeadLockController::kSettleBatches; ++i)
				step();
			CHECK(lock.Frozen());
			o.mountReplaced = true;
			o.mount.translation().x() = 0.0149;
			o.mount.linear() = Eigen::AngleAxisd(1.99 * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
			CHECK(step() == HeadLockController::Action::None);
			CHECK(lock.Frozen());
			if (rotate)
				o.mount.linear() = Eigen::AngleAxisd(2.0 * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix();
			else
				o.mount.translation().x() = 0.015;
			CHECK(step() == HeadLockController::Action::Unlock);
			CHECK(lock.LastFallback() == spacecal::HeadLockFallback::MountReplaced);
		}
	}

	void TestLoggingAndSegments()
	{
		Metrics::HeadLockLog log;
		protocol::HeadLockStatus status{};
		status.state = protocol::HeadLockLocking;
		CHECK(log.Observe(status, 0.0).immediate);
		int immediateOrdinary = 0;
		uint32_t flushedTransitions = 0;
		for (int i = 1; i < 120; ++i) {
			status.state = i % 2 ? protocol::HeadLockLocked : protocol::HeadLockLocking;
			const auto decision = log.Observe(status, i * 0.25);
			CHECK(!decision.summary);
			if (i == 1 || i % 4 == 1) {
				CHECK(decision.immediate);
				++immediateOrdinary;
				flushedTransitions += decision.transitions;
			}
			else {
				CHECK(!decision.immediate);
			}
		}
		CHECK(immediateOrdinary == 30);
		CHECK(flushedTransitions == 117);
		status.state = protocol::HeadLockLocking;
		const auto quiet = log.Observe(status, 30.0);
		CHECK(!quiet.immediate && !quiet.summary);
		const auto trailing = log.Observe(status, 30.25);
		CHECK(trailing.immediate && trailing.transitions == 3);
		const auto summary = log.Observe(status, 60.25);
		CHECK(summary.summary && summary.transitions == 0);
		status.state = protocol::HeadLockHolding;
		status.reason = protocol::HeadLockReasonTrackerQuarantine;
		status.innovationMm = 34.0f;
		status.rebaseMm = 1550.0f;
		CHECK(log.Observe(status, 60.5).immediate);
		spacecal::HeadLockController controller;
		controller.NoteDriverStatus(status, 60.5);
		CHECK(controller.Report(60.5).holdReason == status.reason);
		++status.rebaseGeneration;
		++status.holds;
		CHECK(log.Observe(status, 60.75).immediate);
		int poll = 0;
		for (const auto state : {protocol::HeadLockLocked, protocol::HeadLockHolding, protocol::HeadLockOff}) {
			status.state = state;
			++status.holds;
			CHECK(!log.Observe(status, 60.75 + ++poll * 0.25).immediate);
		}
		CHECK(log.Observe(status, 61.75).immediate);
		CHECK(!log.Observe(status, 62.0).immediate);
	}

	void TestRolloverResumesPartialBatch(int split)
	{
		const Eigen::AffineCompact3d mount(Eigen::Translation3d(0.02, 0.09, -0.04));
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.SetPairPolicy(true, false, false);
		calc.setRelativeTransformation(mount, true);
		std::ostringstream original, resumed;
		calrec::Recorder first(original), second(resumed);
		first.Begin(calc);
		calc.observer = &first;
		size_t preambleSize = 0;
		for (int i = 0; i < 60; ++i) {
			if (i == split) {
				CHECK(first.NeedsSegment(100));
				second.Begin(calc);
				preambleSize = static_cast<size_t>(resumed.tellp());
				calc.observer = &second;
			}
			const auto sample = MountSample(i, mount);
			::Pose reference, tracker;
			reference.rot = sample.R;
			reference.trans = sample.p;
			tracker.rot = sample.Q;
			tracker.trans = sample.q;
			CHECK(calc.PushSample({reference, tracker, sample.t}, sample.t, sample.t));
			bool lerp = false;
			if (i == split + 7 || i == 59) CHECK(calc.ComputeIncremental(lerp, 1.0, 0.05, false));
		}
		CHECK(calc.FilterBatches() == 6);
		for (const auto& contents : {original.str() + resumed.str().substr(preambleSize), resumed.str()}) {
			CalibrationCalc replay;
			std::istringstream input(contents);
			const auto report = calrec::Replay(input, replay);
			CHECK(report.ok);
			CHECK(report.samples == 60);
			CHECK(replay.SampleCount() == 60);
			CHECK(replay.Filter().HasCalibration());
			CHECK(replay.FilterBatches() == calc.FilterBatches());
			CHECK(replay.Filter().Covariance() == calc.Filter().Covariance());
			CHECK(replay.Transformation().matrix() == calc.Transformation().matrix());
			CHECK(report.solves.size() == 2);
			for (const auto& solve : report.solves)
				CHECK(calrec::SameOutcome(solve.recorded, solve.replayed));
		}
	}

	void TestRolloverResumesPendingMountCheck(bool replacement)
	{
		const Eigen::AffineCompact3d mount(Eigen::Translation3d(replacement ? 0.023 : 0.0, 0.0, 0.0));
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.setRelativeTransformation(mount, true);
		for (int i = 0; i < 600; ++i) {
			CHECK(calc.PushSample(ToOverlaySample(MountSample(i, mount))));
			if (calc.SampleCount() > 80) calc.ShiftSample();
		}
		bool lerp = false;
		CHECK(calc.ComputeIncremental(lerp, 1.0, 0.05, false));
		auto snapshot = calc.Filter().Checkpoint();
		snapshot.armed = true;
		snapshot.verifiedMount = jointcal::State();
		CHECK(calc.RestoreFilter(snapshot));
		calc.asyncMountCheck = true;

		auto& filter = const_cast<jointcal::JointFilter&>(calc.Filter());
		auto job = std::make_shared<jointcal::MountJob>();
		job->window.assign(snapshot.samples.begin(), snapshot.samples.end());
		job->m = static_cast<int>(job->window.size());
		job->prior = snapshot.verifiedMount;
		job->generation = filter.Generation();
		job->verify = true;
		(filter.*Get(jointcal::MountWorkerField{})).job = job;

		std::ostringstream original, resumed;
		calrec::Recorder first(original), second(resumed);
		first.Begin(calc);
		calc.observer = &first;
		size_t resumedHeader = 0;
		const auto compare = [&] {
			const auto liveEvent = filter.LastEvent();
			for (const std::string& recording : {original.str() + resumed.str().substr(resumedHeader), resumed.str()}) {
				CalibrationCalc replay;
				std::istringstream input(recording);
				const auto report = calrec::Replay(input, replay);
				CHECK(report.ok);
				CHECK(replay.FilterBatches() == calc.FilterBatches());
				CHECK(replay.Filter().Covariance() == filter.Covariance());
				CHECK(replay.Transformation().matrix() == calc.Transformation().matrix());
				const auto event = replay.Filter().LastEvent();
				CHECK(event.kind == liveEvent.kind && event.window == liveEvent.window && event.stat == liveEvent.stat);
				CHECK(static_cast<bool>(replay.Filter().Checkpoint().job) == static_cast<bool>(filter.Checkpoint().job));
				CHECK(!report.solves.empty());
				for (const auto& solve : report.solves)
					CHECK(calrec::SameOutcome(solve.recorded, solve.replayed));
			}
		};

		for (int i = 600; i < 620; ++i) {
			if (i == 602) {
				second.Begin(calc);
				resumedHeader = static_cast<size_t>(resumed.tellp());
				calc.observer = &second;
			}
			if (i == 610) Get(jointcal::EvaluateMountJob{})(*job);
			CHECK(calc.PushSample(ToOverlaySample(MountSample(i, mount))));
			calc.ShiftSample();
			if ((i + 1) % 10 == 0) {
				CHECK(calc.ComputeIncremental(lerp, 1.0, 0.05, false));
				CHECK(filter.LastEvent().kind == (i == 609      ? jointcal::FilterEvent::None
				                                  : replacement ? jointcal::FilterEvent::MountReplace
				                                                : jointcal::FilterEvent::MountConfirm));
				compare();
			}
		}
	}

	void TestUntrusted180DegMountLearnsUnderBriskHeadTurns()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.guardPairMotion = true;
		calc.guardOrigin = false;
		calc.useDriverBasis = false;
		calc.asyncMountCheck = false;
		const Eigen::AffineCompact3d mount =
		    Eigen::Translation3d(0.15, -0.04, 0.06) * Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitZ());
		int quarantined = 0;
		for (int i = 0; i < 400; ++i) {
			const double t = i * 0.05;
			const Eigen::Quaterniond q = Eigen::AngleAxisd(2.0 * std::sin(t * 1.7), Eigen::Vector3d::UnitY()) *
			                             Eigen::AngleAxisd(0.6 * std::sin(t * 2.3), Eigen::Vector3d::UnitX()) *
			                             Eigen::AngleAxisd(0.5 * std::cos(t * 1.9), Eigen::Vector3d::UnitZ());
			const Eigen::Vector3d p(0.25 * std::sin(t * 1.3), 1.6 + 0.15 * std::cos(t * 1.1), 0.25 * std::cos(t * 0.9));
			jointcal::Sample js;
			js.R = q.toRotationMatrix();
			js.p = p;
			js.Q = js.R * mount.linear();
			js.q = p + js.R * mount.translation();
			js.t = t;
			CHECK(calc.PushSample(ToOverlaySample(js), t, t));
			if (calc.PairStatus() == PairState::TrackerQuarantine) ++quarantined;
			if (calc.Filter().Trusted()) break;
		}
		CHECK(quarantined == 0);
		CHECK(calc.Filter().Trusted());
		CHECK((calc.Filter().Get().x - mount.translation()).norm() < 0.005);
	}

	void TestHeadLocalSigmaAndStepAt4MetersFromOrigin()
	{
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.asyncMountCheck = false;
		const Eigen::AffineCompact3d mount = Eigen::Translation3d(0.05, -0.03, 0.08) * Eigen::AffineCompact3d::Identity();
		calc.setRelativeTransformation(mount, true, true);
		spacecal::HeadLockController controller;
		controller.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		controller.Start();
		bool locked = false;
		for (int i = 0; i < 120; ++i) {
			const double t = i * 0.05;
			const Eigen::Quaterniond q = Eigen::AngleAxisd(0.4 * std::sin(t * 1.1), Eigen::Vector3d::UnitY()) *
			                             Eigen::AngleAxisd(0.2 * std::cos(t * 1.3), Eigen::Vector3d::UnitX());
			const Eigen::Vector3d headPos(4.0 + 0.05 * std::sin(t), 1.6, 0.05 * std::cos(t));
			jointcal::Sample js;
			js.R = q.toRotationMatrix();
			js.p = headPos;
			js.Q = js.R * mount.linear();
			js.q = headPos + js.R * mount.translation();
			js.t = t;
			const Sample s = ToOverlaySample(js);
			calc.PushSample(s, t, t);
			bool lerp = false;
			calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			const auto obs = spacecal::MakeHeadLockObservation(calc, t, true, &s);
			if (obs.filterActive) CHECK(obs.sigmaPosMm < 30.0);
			if (controller.Observe(obs) == spacecal::HeadLockController::Action::Lock) {
				locked = true;
				break;
			}
		}
		CHECK(locked);
	}
}

int main()
{
	Metrics::enableLogs = false;
	TestExcursionAdmission();
	TestDropoutAndFreshness();
	TestMissingDriverBasisExpires();
	TestAsynchronousOverlayBatch();
	TestTargetEpochAndRebaseTimeout();
	TestReferenceFrameRetainsSamplesAcrossRepeatedBlips(ContinuousEngine::Legacy, false);
	TestReferenceFrameRetainsSamplesAcrossRepeatedBlips(ContinuousEngine::Filter, false);
	TestReferenceFrameRetainsSamplesAcrossRepeatedBlips(ContinuousEngine::Filter, true);
	TestCalibrationAfterRebase(false);
	TestCalibrationAfterRebase(true);
	TestPostRebaseCorrectionAtEye();
	TestPhysicalMountEvidence(0.023, 3.0, true);
	TestPhysicalMountEvidence(0.015, 0.0, true);
	TestPhysicalMountEvidence(0.0, 2.0, true);
	TestPhysicalMountEvidence(0.008, 1.0, false);
	TestLateMountJob();
	TestHeadLockReleaseThreshold();
	TestLoggingAndSegments();
	TestRolloverResumesPartialBatch(2);
	TestRolloverResumesPendingMountCheck(false);
	TestRolloverResumesPendingMountCheck(true);
	TestRolloverResumesPartialBatch(12);
	TestRolloverResumesPartialBatch(32);
	TestUntrusted180DegMountLearnsUnderBriskHeadTurns();
	TestHeadLocalSigmaAndStepAt4MetersFromOrigin();
	return failures ? 1 : 0;
}
