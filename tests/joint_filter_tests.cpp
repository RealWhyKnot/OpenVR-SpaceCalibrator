#include <iostream>

#include "Calibration.h"
#include "CalibrationCalc.h"
#include "CalibrationFilter.h"
#include "CalibrationMetrics.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <thread>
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

	struct Truth
	{
		jointcal::Mat3 Rc;
		jointcal::Vec3 tc;
		jointcal::Mat3 Rx;
		jointcal::Vec3 x;
	};

	Truth MakeTruth(double yawDeg, const jointcal::Vec3& tc, const jointcal::Vec3& mountAxisAngle, const jointcal::Vec3& x)
	{
		Truth t;
		t.Rc = Eigen::AngleAxisd(yawDeg * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
		t.tc = tc;
		t.Rx = jointcal::Exp(mountAxisAngle);
		t.x = x;
		return t;
	}

	Truth DefaultTruth()
	{
		return MakeTruth(31.0, jointcal::Vec3(0.5, 0.2, -1.0), jointcal::Vec3(0.3, -0.2, 0.25), jointcal::Vec3(0.03, -0.05, 0.08));
	}

	struct Source
	{
		std::mt19937 rng;
		std::normal_distribution<double> gauss{0.0, 1.0};
		std::uniform_real_distribution<double> unit{-1.0, 1.0};
		double t = 0.0;
		double noiseRotDeg = 0.15;
		double noiseTrans = 1.5e-3;

		explicit Source(unsigned seed) : rng(seed) {}

		jointcal::Sample Next(const Truth& truth)
		{
			const jointcal::Mat3 R = Eigen::AngleAxisd(unit(rng) * EIGEN_PI, Eigen::Vector3d::UnitY()).toRotationMatrix() *
			                         Eigen::AngleAxisd(0.4 * unit(rng), Eigen::Vector3d::UnitX()).toRotationMatrix() *
			                         Eigen::AngleAxisd(0.4 * unit(rng), Eigen::Vector3d::UnitZ()).toRotationMatrix();
			const jointcal::Vec3 p(unit(rng), 1.5 + 0.3 * unit(rng), unit(rng));
			jointcal::Sample s;
			s.R = R;
			s.p = p;
			s.Q = truth.Rc.transpose() * R * truth.Rx;
			s.q = truth.Rc.transpose() * (R * truth.x + p - truth.tc);
			if (noiseRotDeg > 0.0)
				s.Q = jointcal::Exp(jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng)) * (noiseRotDeg * jointcal::kDeg)) * s.Q;
			if (noiseTrans > 0.0) s.q += noiseTrans * jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng));
			t += 0.05;
			s.t = t;
			return s;
		}
	};

	struct Tally
	{
		int starts = 0, jumps = 0, confirms = 0, replaces = 0, batches = 0;
		int firstReplaceBatch = -1, firstConfirmBatch = -1;
	};

	template <typename SampleSource>
	void Feed(jointcal::JointFilter& f, SampleSource& src, const Truth& truth, int count, Tally* tally = nullptr)
	{
		for (int i = 0; i < count; ++i) {
			if (!f.Push(src.Next(truth))) continue;
			if (!tally) continue;
			++tally->batches;
			const jointcal::FilterEvent ev = f.LastEvent();
			switch (ev.kind) {
				case jointcal::FilterEvent::Start: ++tally->starts; break;
				case jointcal::FilterEvent::Jump: ++tally->jumps; break;
				case jointcal::FilterEvent::MountConfirm:
					++tally->confirms;
					if (tally->firstConfirmBatch < 0) tally->firstConfirmBatch = tally->batches;
					break;
				case jointcal::FilterEvent::MountReplace:
					++tally->replaces;
					if (tally->firstReplaceBatch < 0) tally->firstReplaceBatch = tally->batches;
					break;
				default: break;
			}
		}
	}

	double RotErrorDeg(const jointcal::Mat3& a, const jointcal::Mat3& b)
	{
		return jointcal::Log(a * b.transpose()).norm() * kRadToDeg;
	}

	bool CovarianceHealthy(const jointcal::Mat12& P)
	{
		if (!P.allFinite()) return false;
		if ((P - P.transpose()).cwiseAbs().maxCoeff() > 1e-12 * std::max(1.0, P.cwiseAbs().maxCoeff())) return false;
		for (int i = 0; i < 12; ++i)
			if (!(P(i, i) > 0)) return false;
		Eigen::SelfAdjointEigenSolver<jointcal::Mat12> es(P);
		return es.info() == Eigen::Success && es.eigenvalues().minCoeff() > 0.0;
	}

	jointcal::JointFilter Seeded(const Truth& truth, bool trusted)
	{
		jointcal::JointFilter f;
		f.Reset();
		f.SetMountPrior(truth.Rx, truth.x, trusted);
		return f;
	}

	bool SameState(const jointcal::State& a, const jointcal::State& b)
	{
		return a.Rc == b.Rc && a.tc == b.tc && a.Rx == b.Rx && a.x == b.x;
	}

	void TestConvergence()
	{
		const Truth truth = DefaultTruth();
		Source src(11);
		jointcal::JointFilter f = Seeded(truth, true);
		Tally tally;
		Feed(f, src, truth, 3000, &tally);
		CHECK(f.HasCalibration());
		CHECK(f.Trusted());
		CHECK(f.LastBatchOk());
		const double rot = RotErrorDeg(f.Get().Rc, truth.Rc);
		const double trans = (f.Get().tc - truth.tc).norm() * 1000.0;
		const double mountRot = RotErrorDeg(f.Get().Rx, truth.Rx);
		const double mountTrans = (f.Get().x - truth.x).norm() * 1000.0;
		std::printf("  convergence: calibration %.3f deg / %.2f mm, mount %.3f deg / %.2f mm, %d starts, %d jumps\n", rot, trans, mountRot,
		            mountTrans, tally.starts, tally.jumps);
		CHECK(rot < 0.3);
		CHECK(trans < 3.0);
		CHECK(mountRot < 1.0);
		CHECK(mountTrans < 3.0);
		CHECK(tally.starts == 1);
		CHECK(tally.jumps == 0);
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestJumpDetectedAndRecovered()
	{
		const Truth before = DefaultTruth();
		Truth after = before;
		after.Rc = Eigen::AngleAxisd(9.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * before.Rc;
		after.tc = before.tc + jointcal::Vec3(0.08, 0.0, -0.05);

		Source src(21);
		jointcal::JointFilter f = Seeded(before, true);
		Tally warm;
		Feed(f, src, before, 2000, &warm);
		CHECK(warm.jumps == 0);
		CHECK(RotErrorDeg(f.Get().Rc, before.Rc) < 0.3);

		Tally tally;
		Feed(f, src, after, 600, &tally);
		const double rot = RotErrorDeg(f.Get().Rc, after.Rc);
		const double trans = (f.Get().tc - after.tc).norm() * 1000.0;
		std::printf("  jump: %d jump event(s), recovered to %.3f deg / %.2f mm\n", tally.jumps, rot, trans);
		CHECK(tally.jumps >= 1);
		CHECK(rot < 0.5);
		CHECK(trans < 5.0);
		CHECK(f.Trusted());
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestWrongMountReplaced()
	{
		const Truth truth = DefaultTruth();
		const jointcal::Mat3 flip = Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
		Source src(31);
		jointcal::JointFilter f;
		f.Reset();
		f.SetMountPrior(flip * truth.Rx, truth.x, true);
		CHECK(f.Trusted());
		Tally tally;
		Feed(f, src, truth, 3840, &tally);
		const double mountRot = RotErrorDeg(f.Get().Rx, truth.Rx);
		const double mountTrans = (f.Get().x - truth.x).norm() * 1000.0;
		std::printf("  wrong mount: %d replace(s) first at batch %d, %d jump(s), mount now %.3f deg / %.2f mm from the truth\n",
		            tally.replaces, tally.firstReplaceBatch, tally.jumps, mountRot, mountTrans);
		CHECK(tally.replaces >= 1);
		CHECK(mountRot < 2.0);
		CHECK(mountTrans < 6.0);
		CHECK(RotErrorDeg(f.Get().Rc, truth.Rc) < 1.0);
		CHECK(f.Trusted());
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestIdentitySeedUntrustedUntilDecided()
	{
		const Truth truth = DefaultTruth();
		Source src(41);
		jointcal::JointFilter f = Seeded(truth, false);
		f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		CHECK(!f.Trusted());
		Tally tally;
		bool trustedEarly = false;
		double rotAtTrust = -1, mmAtTrust = -1;
		for (int i = 0; i < 3840; ++i) {
			if (!f.Push(src.Next(truth))) continue;
			++tally.batches;
			const jointcal::FilterEvent ev = f.LastEvent();
			if (ev.kind == jointcal::FilterEvent::MountReplace && tally.firstReplaceBatch < 0) tally.firstReplaceBatch = tally.batches;
			if (ev.kind == jointcal::FilterEvent::MountConfirm && tally.firstConfirmBatch < 0) tally.firstConfirmBatch = tally.batches;
			const bool decided = tally.firstReplaceBatch >= 0 || tally.firstConfirmBatch >= 0;
			if (!decided && f.Trusted()) trustedEarly = true;
			if (f.Trusted() && rotAtTrust < 0) {
				rotAtTrust = RotErrorDeg(f.Get().Rx, truth.Rx);
				mmAtTrust = (f.Get().x - truth.x).norm() * 1000.0;
			}
		}
		std::printf("  identity seed: replace at batch %d, confirm at batch %d, mount %.3f deg / %.2f mm off when trusted\n",
		            tally.firstReplaceBatch, tally.firstConfirmBatch, rotAtTrust, mmAtTrust);
		CHECK(!trustedEarly);
		CHECK(tally.firstReplaceBatch >= 0 || tally.firstConfirmBatch >= 0);
		CHECK(rotAtTrust >= 0 && rotAtTrust < 1.0);
		CHECK(mmAtTrust >= 0 && mmAtTrust < 6.0);
		CHECK(f.Trusted());
		CHECK(RotErrorDeg(f.Get().Rx, truth.Rx) < 2.0);
		CHECK((f.Get().x - truth.x).norm() * 1000.0 < 6.0);
	}

	void TestIdentitySeedConfirmedWhenRight()
	{
		Truth truth = DefaultTruth();
		truth.Rx = jointcal::Mat3::Identity();
		truth.x = jointcal::Vec3::Zero();
		Source src(51);
		jointcal::JointFilter f;
		f.Reset();
		f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		CHECK(!f.Trusted());
		Tally tally;
		Feed(f, src, truth, 3840, &tally);
		std::printf("  identity seed that is right: confirm at batch %d, replace at batch %d\n", tally.firstConfirmBatch,
		            tally.firstReplaceBatch);
		CHECK(tally.firstConfirmBatch >= 0 || tally.firstReplaceBatch >= 0);
		CHECK(f.Trusted());
		CHECK(RotErrorDeg(f.Get().Rx, truth.Rx) < 2.0);
		CHECK((f.Get().x - truth.x).norm() * 1000.0 < 6.0);
	}

	void TestResetClearsTrust()
	{
		const Truth truth = DefaultTruth();
		Source src(61);
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, src, truth, 200);
		CHECK(f.Trusted());
		CHECK(f.HasCalibration());
		f.Reset();
		CHECK(!f.Trusted());
		CHECK(!f.HasCalibration());
		CHECK(!f.Armed());
	}

	void TestLockRelativeHoldsMount()
	{
		const Truth truth = DefaultTruth();
		Source locked(71), free(71);
		jointcal::JointFilter a = Seeded(truth, true), b = Seeded(truth, true);
		a.cfg.lockRelative = true;
		Tally ta;
		Feed(a, locked, truth, 2000, &ta);
		Feed(b, free, truth, 2000);
		const jointcal::Mat6 pa = a.Covariance().block<6, 6>(6, 6);
		const jointcal::Mat6 pb = b.Covariance().block<6, 6>(6, 6);
		const double driftRot = RotErrorDeg(a.Get().Rx, truth.Rx);
		const double driftTrans = (a.Get().x - truth.x).norm() * 1000.0;
		std::printf("  lock relative: mount drift %.3f deg / %.2f mm, mount covariance trace %.3g locked vs %.3g free\n", driftRot,
		            driftTrans, pa.trace(), pb.trace());
		CHECK(driftRot < 0.6);
		CHECK(driftTrans < 2.5);
		CHECK(pa.trace() <= pb.trace());
		CHECK(ta.replaces == 0);
		CHECK(RotErrorDeg(a.Get().Rc, truth.Rc) < 0.3);
		CHECK(CovarianceHealthy(a.Covariance()));
	}

	void TestNonFiniteRejected()
	{
		const Truth truth = DefaultTruth();
		Source src(81);
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, src, truth, 300);
		const jointcal::State before = f.Get();
		const jointcal::Mat12 pBefore = f.Covariance();

		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		for (int k = 0; k < 12; ++k) {
			jointcal::Sample bad = src.Next(truth);
			switch (k % 6) {
				case 0: bad.R(0, 0) = nan; break;
				case 1: bad.p.y() = inf; break;
				case 2: bad.Q(2, 1) = nan; break;
				case 3: bad.q.z() = -inf; break;
				case 4: bad.t = nan; break;
				default: bad.q.x() = nan; break;
			}
			CHECK(!f.Push(bad));
		}
		CHECK(SameState(before, f.Get()));
		CHECK((pBefore - f.Covariance()).cwiseAbs().maxCoeff() == 0.0);

		jointcal::JointFilter g = Seeded(truth, true);
		Source src2(82);
		int batches = 0;
		for (int i = 0; i < 9; ++i)
			batches += g.Push(src2.Next(truth)) ? 1 : 0;
		jointcal::Sample bad = src2.Next(truth);
		bad.q.x() = nan;
		CHECK(!g.Push(bad));
		CHECK(!g.HasCalibration());
		batches += g.Push(src2.Next(truth)) ? 1 : 0;
		CHECK(batches == 1);
		CHECK(g.HasCalibration());
		CHECK(g.Get().Rc.allFinite());
		CHECK(g.Get().tc.allFinite());
		CHECK(CovarianceHealthy(g.Covariance()));
	}

	void TestLongSteadyRun()
	{
		const Truth truth = DefaultTruth();
		Source src(91);
		jointcal::JointFilter f = Seeded(truth, true);
		bool healthy = true;
		for (int round = 0; round < 12; ++round) {
			Feed(f, src, truth, 500);
			healthy = healthy && CovarianceHealthy(f.Covariance()) && jointcal::Finite(f.Get());
		}
		CHECK(healthy);
		CHECK(f.LastBatchOk());
		CHECK(RotErrorDeg(f.Get().Rc, truth.Rc) < 0.3);
		CHECK((f.Get().tc - truth.tc).norm() * 1000.0 < 3.0);
		std::printf("  long run: 20000 samples, covariance healthy at every 500: %d\n", healthy ? 1 : 0);
	}

	void TestStillHeadAndIdenticalSamples()
	{
		const Truth truth = DefaultTruth();
		Source src(101);
		src.noiseRotDeg = 0.0;
		src.noiseTrans = 0.0;
		const jointcal::Sample one = src.Next(truth);
		jointcal::JointFilter f = Seeded(truth, true);
		bool healthy = true;
		for (int i = 0; i < 5000; ++i) {
			jointcal::Sample s = one;
			s.t = 0.05 * i;
			f.Push(s);
			if (i % 250 == 249) healthy = healthy && CovarianceHealthy(f.Covariance()) && jointcal::Finite(f.Get());
		}
		CHECK(healthy);
		CHECK(f.Get().Rc.allFinite());

		jointcal::JointFilter g = Seeded(truth, true);
		for (int i = 0; i < 3000; ++i) {
			jointcal::Sample s = one;
			s.t = 7.0;
			g.Push(s);
		}
		CHECK(jointcal::Finite(g.Get()));
		CHECK(g.Covariance().allFinite());

		jointcal::JointFilter h = Seeded(truth, true);
		Source src3(103);
		for (int i = 0; i < 2000; ++i) {
			jointcal::Sample s = src3.Next(truth);
			s.t = -5.0 + 0.0 * i;
			h.Push(s);
		}
		CHECK(jointcal::Finite(h.Get()));
		CHECK(h.Covariance().allFinite());
	}

	void TestHugeTranslations()
	{
		const Truth truth = DefaultTruth();
		Source src(111);
		jointcal::JointFilter f = Seeded(truth, true);
		for (int i = 0; i < 2000; ++i) {
			jointcal::Sample s = src.Next(truth);
			if (i % 7 == 0) {
				s.p *= 1.0e5;
				s.q *= 1.0e5;
			}
			f.Push(s);
		}
		CHECK(jointcal::Finite(f.Get()));
		CHECK(f.Covariance().allFinite());
		Source clean(112);
		Feed(f, clean, truth, 3000);
		CHECK(jointcal::Finite(f.Get()));
		CHECK(f.Covariance().allFinite());
		std::printf("  huge translations survived: finite state, %.3f deg off after 3000 clean samples\n",
		            RotErrorDeg(f.Get().Rc, truth.Rc));
	}

	Sample ToSample(const jointcal::Sample& s)
	{
		Pose ref, target;
		ref.rot = s.R;
		ref.trans = s.p;
		target.rot = s.Q;
		target.trans = s.q;
		return Sample(ref, target, s.t);
	}

	Eigen::AffineCompact3d MountAffine(const Truth& truth)
	{
		Eigen::AffineCompact3d m = Eigen::AffineCompact3d::Identity();
		m.linear() = truth.Rx;
		m.translation() = truth.x;
		return m;
	}

	void TestEngineUsesFilterWhenTrusted()
	{
		const Truth truth = DefaultTruth();
		Source src(121);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);
		CHECK(calc.Filter().Trusted());

		int applied = 0, held = 0;
		bool sawFilterKind = false;
		for (int i = 0; i < 600; ++i) {
			calc.PushSample(ToSample(src.Next(truth)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if (i % 5 != 0) continue;
			bool lerp = false;
			if (calc.ComputeIncremental(lerp, 1.5, 0.005, false)) {
				++applied;
				if (Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Filter) sawFilterKind = true;
			}
			else {
				++held;
			}
		}
		const Eigen::AffineCompact3d est = calc.Transformation();
		const double rot = RotErrorDeg(est.linear(), truth.Rc);
		const double mm = (est.translation() - truth.tc).norm() * 1000.0;
		std::printf("  engine: %d applied, %d held, %.3f deg / %.2f mm from the truth\n", applied, held, rot, mm);
		CHECK(calc.isValid());
		CHECK(calc.FilterActive());
		CHECK(applied > 10);
		CHECK(held > 0);
		CHECK(sawFilterKind);
		CHECK(rot < 0.5);
		CHECK(mm < 5.0);
	}

	void TestEngineFallsBackToLegacyWhenUntrusted()
	{
		const Truth truth = DefaultTruth();
		Source src(131);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(Eigen::AffineCompact3d::Identity(), false);
		CHECK(!calc.Filter().Trusted());

		int legacyApplied = 0;
		bool sawFilterKindWhileUntrusted = false;
		bool becameActive = false;
		for (int i = 0; i < 600; ++i) {
			calc.PushSample(ToSample(src.Next(truth)));
			if (i % 5 != 0 || calc.SampleCount() < 50) continue;
			const bool active = calc.FilterActive();
			bool lerp = false;
			const bool returned = calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			if (active) {
				becameActive = true;
				continue;
			}
			CHECK(!becameActive);
			if (!returned) continue;
			++legacyApplied;
			if (Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Filter) sawFilterKindWhileUntrusted = true;
		}
		std::printf("  untrusted fallback: %d legacy solve(s) applied before the filter earned trust\n", legacyApplied);
		CHECK(legacyApplied > 0);
		CHECK(!sawFilterKindWhileUntrusted);
		CHECK(becameActive);
		CHECK(calc.isValid());
	}

	double WorstShift(CalibrationCalc& calc, const Eigen::AffineCompact3d& from)
	{
		const Eigen::AffineCompact3d now = calc.Transformation();
		const double mm = (now.translation() - from.translation()).norm() * 1000.0;
		const double deg = Eigen::AngleAxisd(now.linear() * from.linear().transpose()).angle() * kRadToDeg;
		return std::max(mm / 20.0, deg);
	}

	void TestEngineHoldsTransientGlitchAndFollowsRealMove()
	{
		const Truth truth = DefaultTruth();
		Truth glitch = truth;
		glitch.Rc = Eigen::AngleAxisd(44.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;
		glitch.tc = truth.tc + jointcal::Vec3(1.5, 0.0, 2.0);
		Source src(171);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);

		auto run = [&](const Truth& t, int count, bool still, double* worst, const Eigen::AffineCompact3d& base) {
			jointcal::Sample frozen = src.Next(t);
			for (int i = 0; i < count; ++i) {
				jointcal::Sample s = still ? frozen : src.Next(t);
				if (still) {
					src.t += 0.05;
					s.t = src.t;
				}
				calc.PushSample(ToSample(s));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if (i % 5 != 0) continue;
				bool lerp = false;
				calc.ComputeIncremental(lerp, 1.5, 0.005, false);
				if (worst) *worst = std::max(*worst, WorstShift(calc, base));
			}
		};

		Eigen::AffineCompact3d base = Eigen::AffineCompact3d::Identity();
		base.linear() = truth.Rc;
		base.translation() = truth.tc;
		run(truth, 400, false, nullptr, base);
		CHECK(WorstShift(calc, base) < 1.0);

		double worst = 0.0;
		run(glitch, 70, true, &worst, base);
		run(truth, 300, false, &worst, base);
		std::printf("  transient glitch: worst published shift %.3f (1.0 = 20 mm or 1 deg)\n", worst);
		CHECK(worst < 1.0);

		Truth moved = truth;
		moved.Rc = Eigen::AngleAxisd(7.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;
		moved.tc = truth.tc + jointcal::Vec3(0.06, 0.0, -0.04);
		run(moved, 600, false, nullptr, base);
		const Eigen::AffineCompact3d est = calc.Transformation();
		const double rot = RotErrorDeg(est.linear(), moved.Rc);
		const double mm = (est.translation() - moved.tc).norm() * 1000.0;
		std::printf("  real recentre followed to %.3f deg / %.2f mm\n", rot, mm);
		CHECK(rot < 0.5);
		CHECK(mm < 5.0);
	}

	void TestEngineLegacyIgnoresFilter()
	{
		const Truth truth = DefaultTruth();
		Source src(141);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Legacy;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);
		for (int i = 0; i < 200; ++i)
			calc.PushSample(ToSample(src.Next(truth)));
		CHECK(!calc.Filter().HasCalibration());
		CHECK(!calc.FilterActive());
	}

	void TestClearAndLockPlumbing()
	{
		const Truth truth = DefaultTruth();
		Source src(151);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.lockRelativePosition = true;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);
		CHECK(calc.Filter().cfg.lockRelative);
		for (int i = 0; i < 100; ++i)
			calc.PushSample(ToSample(src.Next(truth)));
		CHECK(calc.Filter().HasCalibration());
		calc.lockRelativePosition = false;
		calc.Clear();
		CHECK(!calc.Filter().HasCalibration());
		CHECK(!calc.Filter().Trusted());
		CHECK(!calc.Filter().cfg.lockRelative);
		CHECK(!calc.isRelativeTransformationCalibrated());
	}

	void TestEngineSurvivesNonFiniteSample()
	{
		const Truth truth = DefaultTruth();
		Source src(161);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);
		for (int i = 0; i < 300; ++i) {
			Sample s = ToSample(src.Next(truth));
			if (i % 40 == 7) s.target.trans.x() = std::numeric_limits<double>::quiet_NaN();
			calc.PushSample(s);
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if (i % 5 == 0) {
				bool lerp = false;
				calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			}
		}
		const Eigen::AffineCompact3d est = calc.Transformation();
		CHECK(est.matrix().allFinite());
		CHECK(calc.Filter().Get().Rc.allFinite());
		CHECK(calc.Filter().Covariance().allFinite());
	}

	void WaitForCheck(const jointcal::JointFilter& filter)
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
		while (filter.MountCheckPending() && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}
		if (filter.MountCheckPending()) {
			std::printf("FAIL %s:%d async mount check did not finish within 30 seconds\n", __FILE__, __LINE__);
			++failures;
		}
	}

	void TestAsyncCheckReachesTheSameMountAsSync()
	{
		const Truth truth = DefaultTruth();
		Source syncSrc(181), asyncSrc(181);
		jointcal::JointFilter sync = Seeded(truth, false), async = Seeded(truth, false);
		sync.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		async.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		async.cfg.asyncCheck = true;
		Tally ts, ta;
		Feed(sync, syncSrc, truth, 3840, &ts);
		for (int i = 0; i < 3840 && !async.Trusted(); ++i) {
			if (!async.Push(asyncSrc.Next(truth))) continue;
			++ta.batches;
			if (ta.batches % 8 == 1) WaitForCheck(async);
		}
		for (int i = 0; i < 40 && !async.Trusted(); ++i) {
			WaitForCheck(async);
			Feed(async, asyncSrc, truth, 10, &ta);
		}
		std::printf("  async check: trusted %d after %d batches (sync replaced at batch %d)\n", async.Trusted() ? 1 : 0, ta.batches,
		            ts.firstReplaceBatch);
		CHECK(sync.Trusted());
		CHECK(async.Trusted());
		CHECK(RotErrorDeg(async.Get().Rx, truth.Rx) < 2.0);
		CHECK((async.Get().x - truth.x).norm() * 1000.0 < 6.0);
		CHECK(CovarianceHealthy(async.Covariance()));
	}

	void TestAsyncCheckDroppedOnReset()
	{
		const Truth truth = DefaultTruth();
		Source src(191);
		jointcal::JointFilter f;
		f.Reset();
		f.cfg.asyncCheck = true;
		f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		Tally before;
		Feed(f, src, truth, 80, &before);
		CHECK(before.batches == 8);
		WaitForCheck(f);
		f.Reset();
		f.cfg.asyncCheck = true;
		f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		Tally after;
		Feed(f, src, truth, 70, &after);
		std::printf("  async reset: %d batches after the reset, %d mount decision(s), trusted %d\n", after.batches,
		            after.replaces + after.confirms, f.Trusted() ? 1 : 0);
		CHECK(after.batches == 7);
		CHECK(after.replaces + after.confirms == 0);
		CHECK(!f.Trusted());
		WaitForCheck(f);
	}

	void TestAsyncCheckPoorExcitationStaysCheap()
	{
		const Truth truth = DefaultTruth();
		Source src(201);
		jointcal::JointFilter f = Seeded(truth, true);
		f.cfg.asyncCheck = true;
		int returnedWhileChecking = 0;
		for (int i = 0; i < 6000; ++i) {
			jointcal::Sample s = src.Next(truth);
			s.R = Eigen::AngleAxisd(0.01 * src.unit(src.rng), Eigen::Vector3d::UnitY()).toRotationMatrix();
			s.Q = truth.Rc.transpose() * s.R * truth.Rx;
			s.q = truth.Rc.transpose() * (s.R * truth.x + s.p - truth.tc);
			f.Push(s);
			if (f.MountCheckPending()) ++returnedWhileChecking;
			if (i % 40 == 39) std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
		std::printf("  async check on a still head: %d Push calls returned while the check ran\n", returnedWhileChecking);
		CHECK(returnedWhileChecking > 0);
		CHECK(jointcal::Finite(f.Get()));
		CHECK(f.Covariance().allFinite());
		WaitForCheck(f);
	}

	void TestPersistedMountStartsTrustedAndPublishesAtOnce()
	{
		const Truth truth = DefaultTruth();
		CalibrationContext ctx;
		Source src(211);
		Eigen::AffineCompact3d seed;
		bool seedTrusted = true;
		CHECK(!ctx.MountSeed(true, seed, seedTrusted));
		CHECK(!seedTrusted);

		CalibrationCalc first;
		first.engine = ContinuousEngine::Filter;
		first.Clear();
		first.setRelativeTransformation(seed, false, seedTrusted);
		CHECK(!first.Filter().Trusted());
		Eigen::AffineCompact3d learned;
		bool learnedMount = false;
		for (int i = 0; i < 4000 && !learnedMount; ++i) {
			first.PushSample(ToSample(src.Next(truth)));
			if (first.SampleCount() > 100) first.ShiftSample();
			if (i % 5 != 0) continue;
			bool lerp = false;
			first.ComputeIncremental(lerp, 1.5, 0.005, false);
			learnedMount = first.TrustedFilterMount(learned);
		}
		CHECK(learnedMount);
		CHECK(RotErrorDeg(learned.linear(), truth.Rx) < 2.0);
		CHECK((learned.translation() - truth.x).norm() * 1000.0 < 6.0);
		ctx.filterMount = learned;
		ctx.filterMountTrusted = true;

		Eigen::AffineCompact3d again;
		bool trusted = false;
		const bool calibrated = ctx.MountSeed(true, again, trusted);
		CHECK(calibrated);
		CHECK(trusted);
		CalibrationCalc second;
		second.engine = ContinuousEngine::Filter;
		second.Clear();
		second.setRelativeTransformation(again, calibrated, trusted);
		CHECK(second.Filter().Trusted());
		CHECK(!second.FilterActive());
		for (int i = 0; i < 100; ++i)
			second.PushSample(ToSample(src.Next(truth)));
		bool lerp = false;
		const bool published = second.ComputeIncremental(lerp, 1.5, 0.005, false);
		const double rot = RotErrorDeg(second.Transformation().linear(), truth.Rc);
		const double mm = (second.Transformation().translation() - truth.tc).norm() * 1000.0;
		std::printf("  persisted mount: trusted at the first sample, published after 100 samples, %.3f deg / %.2f mm from the truth\n", rot,
		            mm);
		CHECK(second.FilterActive());
		CHECK(published);
		CHECK(second.isValid());
		CHECK(rot < 1.5);
		CHECK(mm < 15.0);

		Eigen::AffineCompact3d none;
		CalibrationCalc legacy;
		legacy.engine = ContinuousEngine::Legacy;
		legacy.Clear();
		legacy.setRelativeTransformation(again, true);
		CHECK(!legacy.TrustedFilterMount(none));
	}

	void TestHoldCannotStarveTheUserForever()
	{
		const Truth a = DefaultTruth();
		Truth b = a;
		b.Rc = Eigen::AngleAxisd(35.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * a.Rc;
		b.tc = a.tc + jointcal::Vec3(0.4, 0.0, -0.3);
		Source src(221);
		CalibrationCalc calc;
		calc.enableStaticRecalibration = false;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(a), true);

		auto step = [&](const Truth& t, int i) {
			calc.PushSample(ToSample(src.Next(t)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if (i % 5 != 0) return;
			bool lerp = false;
			calc.ComputeIncremental(lerp, 1.5, 0.005, false);
		};
		for (int i = 0; i < 400; ++i)
			step(a, i);
		CHECK(RotErrorDeg(calc.Transformation().linear(), a.Rc) < 0.5);

		for (int i = 0; i < 3000; ++i)
			step((i / 10) % 2 ? b : a, i);
		CHECK(calc.Transformation().matrix().allFinite());
		CHECK(calc.Filter().Covariance().allFinite());

		for (int i = 0; i < 1500; ++i)
			step(b, i);
		const double rot = RotErrorDeg(calc.Transformation().linear(), b.Rc);
		const double mm = (calc.Transformation().translation() - b.tc).norm() * 1000.0;
		std::printf("  after a jump storm the published calibration is %.3f deg / %.2f mm from the new truth\n", rot, mm);
		CHECK(rot < 1.0);
		CHECK(mm < 10.0);
	}

	struct HeadSource
	{
		std::mt19937 rng;
		std::normal_distribution<double> gauss{0.0, 1.0};
		double t = 0.0;
		double dt = 0.05;
		double whiteRotDeg = 0.15, whiteTrans = 1.5e-3;
		double driftRotDeg = 0.1, driftTrans = 1.0e-3, driftSeconds = 2.0;
		jointcal::Vec3 driftR = jointcal::Vec3::Zero(), driftT = jointcal::Vec3::Zero();
		bool yawOnly = false;

		explicit HeadSource(unsigned seed) : rng(seed) {}

		jointcal::Vec3 Gauss3() { return jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng)); }

		jointcal::Sample Next(const Truth& truth)
		{
			constexpr double kTau = 2.0 * EIGEN_PI;
			const double yaw = 46.0 * jointcal::kDeg * (0.7 * std::sin(kTau * t / 7.0) + 0.3 * std::sin(kTau * t / 2.9 + 0.5));
			const double pitch =
			    yawOnly ? 0.0 : 14.0 * jointcal::kDeg * (0.6 * std::sin(kTau * t / 4.3 + 1.0) + 0.4 * std::sin(kTau * t / 1.7));
			const double roll = yawOnly ? 0.0 : 3.0 * jointcal::kDeg * std::sin(kTau * t / 5.3 + 2.0);
			const jointcal::Mat3 R =
			    (Eigen::AngleAxisd(0.6 + yaw, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
				 Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitZ()))
			        .toRotationMatrix();
			const jointcal::Vec3 p(0.25 * std::sin(kTau * t / 23.0), 1.6 + 0.05 * std::sin(kTau * t / 3.1),
			                       0.25 * std::cos(kTau * t / 31.0));
			const double a = std::exp(-dt / driftSeconds);
			const double b = std::sqrt(1.0 - a * a);
			driftR = a * driftR + b * driftRotDeg * jointcal::kDeg * Gauss3();
			driftT = a * driftT + b * driftTrans * Gauss3();
			jointcal::Sample s;
			s.R = R;
			s.p = p;
			s.Q = truth.Rc.transpose() * R * truth.Rx;
			s.q = truth.Rc.transpose() * (R * truth.x + p - truth.tc);
			s.Q = jointcal::Exp(driftR + whiteRotDeg * jointcal::kDeg * Gauss3()) * s.Q;
			s.q += driftT + whiteTrans * Gauss3();
			t += dt;
			s.t = t;
			return s;
		}
	};

	Truth OffsetMountTruth(double metres)
	{
		return MakeTruth(31.0, jointcal::Vec3(0.5, 0.2, -1.0), jointcal::Vec3::Zero(),
		                 jointcal::Vec3(0.3, 0.5, -0.8).normalized() * metres);
	}

	double MappedErrorMm(const jointcal::Mat3& Rc, const jointcal::Vec3& tc, const Truth& truth, const jointcal::Vec3& q)
	{
		return ((Rc * q + tc) - (truth.Rc * q + truth.tc)).norm() * 1000.0;
	}

	double WorstMappedErrorMm(const jointcal::Mat3& Rc, const jointcal::Vec3& tc, const Truth& truth)
	{
		double worst = 0.0;
		for (const double x : {-0.4, 0.4})
			for (const double y : {1.2, 2.0})
				for (const double z : {-0.4, 0.4}) {
					const jointcal::Vec3 world(x, y, z);
					const jointcal::Vec3 q = truth.Rc.transpose() * (world - truth.tc);
					worst = std::max(worst, MappedErrorMm(Rc, tc, truth, q));
				}
		return worst;
	}

	void TestHeadMotionMissingMountConverges()
	{
		for (const double offset : {0.015, 0.03, 0.06, 0.10}) {
			const Truth truth = OffsetMountTruth(offset);
			HeadSource src(601 + static_cast<unsigned>(offset * 1000.0));
			jointcal::JointFilter f;
			f.Reset();
			f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
			Tally tally;
			int trustedAt = -1;
			double mountAtTrust = 0.0, mappedAtTrust = 0.0;
			for (int i = 0; i < 4800; ++i) {
				if (!f.Push(src.Next(truth))) continue;
				++tally.batches;
				const jointcal::FilterEvent ev = f.LastEvent();
				if (ev.kind == jointcal::FilterEvent::MountReplace) ++tally.replaces;
				if (ev.kind == jointcal::FilterEvent::MountConfirm) ++tally.confirms;
				if (ev.kind == jointcal::FilterEvent::Jump) ++tally.jumps;
				if (trustedAt < 0 && f.Trusted()) {
					trustedAt = tally.batches;
					mountAtTrust = (f.Get().x - truth.x).norm() * 1000.0;
					mappedAtTrust = WorstMappedErrorMm(f.Get().Rc, f.Get().tc, truth);
				}
			}
			const double mount = (f.Get().x - truth.x).norm() * 1000.0;
			const double mountRot = RotErrorDeg(f.Get().Rx, truth.Rx);
			const double mapped = WorstMappedErrorMm(f.Get().Rc, f.Get().tc, truth);
			std::printf("  head motion, %.1f cm mount, no saved mount: trusted at batch %d with mount %.2f mm / mapped %.2f mm off; "
			            "after 4 min mount %.2f mm / %.3f deg, mapped %.2f mm (%d replace, %d confirm, %d jump)\n",
			            offset * 100.0, trustedAt, mountAtTrust, mappedAtTrust, mount, mountRot, mapped, tally.replaces, tally.confirms,
			            tally.jumps);
			CHECK(trustedAt > 0);
			CHECK(mountAtTrust < 6.0);
			CHECK(mappedAtTrust < 8.0);
			CHECK(f.Trusted());
			CHECK(mount < 5.0);
			CHECK(mountRot < 1.0);
			CHECK(mapped < 6.0);
			CHECK(CovarianceHealthy(f.Covariance()));
		}
	}

	void TestHeadMotionWrongUntrustedSeedConverges()
	{
		const Truth truth = OffsetMountTruth(0.06);
		HeadSource src(651);
		jointcal::JointFilter f;
		f.Reset();
		f.SetMountPrior(jointcal::Exp(jointcal::Vec3(0.0, 0.05, 0.0)), truth.x + jointcal::Vec3(0.04, -0.03, 0.02), false);
		int trustedAt = -1;
		double mountAtTrust = 0.0;
		int batches = 0;
		for (int i = 0; i < 4800; ++i) {
			if (!f.Push(src.Next(truth))) continue;
			++batches;
			if (trustedAt < 0 && f.Trusted()) {
				trustedAt = batches;
				mountAtTrust = (f.Get().x - truth.x).norm() * 1000.0;
			}
		}
		const double mapped = WorstMappedErrorMm(f.Get().Rc, f.Get().tc, truth);
		std::printf("  head motion, wrong unverified seed: trusted at batch %d with mount %.2f mm off, mapped %.2f mm after 4 min\n",
		            trustedAt, mountAtTrust, mapped);
		CHECK(trustedAt > 0);
		CHECK(mountAtTrust < 6.0);
		CHECK((f.Get().x - truth.x).norm() * 1000.0 < 5.0);
		CHECK(mapped < 6.0);
	}

	void TestYawOnlyNeverTrustsAWrongMount()
	{
		for (const double offset : {0.03, 0.06, 0.10}) {
			const Truth truth = OffsetMountTruth(offset);
			HeadSource src(801 + static_cast<unsigned>(offset * 1000.0));
			src.yawOnly = true;
			jointcal::JointFilter f;
			f.Reset();
			f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
			int trustedBatches = 0, batches = 0;
			double worstTrusted = 0.0;
			for (int i = 0; i < 4800; ++i) {
				if (!f.Push(src.Next(truth))) continue;
				++batches;
				if (!f.Trusted()) continue;
				++trustedBatches;
				worstTrusted = std::max(worstTrusted, (f.Get().x - truth.x).norm() * 1000.0);
			}
			std::printf("  yaw only, %.1f cm mount, no saved mount: trusted for %d of %d batches, worst trusted mount %.2f mm off\n",
			            offset * 100.0, trustedBatches, batches, worstTrusted);
			CHECK(std::isfinite(f.Get().x.norm()));
			CHECK(worstTrusted < 6.0);
		}
	}

	void TestHeadMotionTrustedMountStaysPut()
	{
		for (const double offset : {0.0, 0.06}) {
			const Truth truth = OffsetMountTruth(offset);
			HeadSource src(701 + static_cast<unsigned>(offset * 1000.0));
			jointcal::JointFilter f = Seeded(truth, true);
			Tally tally;
			double worstMapped = 0.0;
			for (int i = 0; i < 9600; ++i) {
				if (!f.Push(src.Next(truth))) continue;
				++tally.batches;
				const jointcal::FilterEvent ev = f.LastEvent();
				if (ev.kind == jointcal::FilterEvent::MountReplace) ++tally.replaces;
				if (ev.kind == jointcal::FilterEvent::Jump) ++tally.jumps;
				if (tally.batches > 30) worstMapped = std::max(worstMapped, WorstMappedErrorMm(f.Get().Rc, f.Get().tc, truth));
			}
			const double mount = (f.Get().x - truth.x).norm() * 1000.0;
			std::printf("  head motion, trusted %.0f cm mount: %d replace, %d jump in 8 min, mount %.2f mm off, worst mapped %.2f mm\n",
			            offset * 100.0, tally.replaces, tally.jumps, mount, worstMapped);
			CHECK(f.Trusted());
			CHECK(tally.replaces == 0);
			CHECK(tally.jumps == 0);
			CHECK(mount < 4.0);
			CHECK(worstMapped < 8.0);
		}
	}

	void TestEngineMissingMountPersistsAccurateMount()
	{
		for (const double offset : {0.015, 0.03, 0.06, 0.10}) {
			const Truth truth = OffsetMountTruth(offset);
			HeadSource src(801 + static_cast<unsigned>(offset * 1000.0));
			CalibrationContext ctx;
			ctx.refToTargetPose = Eigen::AffineCompact3d::Identity();
			ctx.relativePosCalibrated = false;
			Eigen::AffineCompact3d seed;
			bool seedTrusted = true;
			const bool calibrated = ctx.MountSeed(true, seed, seedTrusted);
			CHECK(!calibrated);
			CHECK(!seedTrusted);
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.asyncMountCheck = false;
			calc.Clear();
			calc.setRelativeTransformation(seed, calibrated, seedTrusted);
			Eigen::AffineCompact3d persisted;
			bool persistedOnce = false;
			double persistedErr = 0.0;
			for (int i = 0; i < 4800; ++i) {
				calc.PushSample(ToSample(src.Next(truth)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if (i % 5 != 0) continue;
				bool lerp = false;
				calc.ComputeIncremental(lerp, 1.5, 0.005, false);
				if (!persistedOnce && calc.TrustedFilterMount(persisted)) {
					persistedOnce = true;
					persistedErr = (persisted.translation() - truth.x).norm() * 1000.0;
				}
			}
			const Eigen::AffineCompact3d est = calc.Transformation();
			const double mapped = WorstMappedErrorMm(est.linear(), est.translation(), truth);
			std::printf("  engine, %.1f cm mount, no saved mount: first saved mount %.2f mm off, published %.2f mm off after 4 min\n",
			            offset * 100.0, persistedErr, mapped);
			CHECK(persistedOnce);
			CHECK(persistedErr < 6.0);
			CHECK(calc.FilterActive());
			CHECK(mapped < 6.0);
		}
	}

	void TestLegacyKeepsRelativeDuringFilterWarmup()
	{
		const Truth truth = OffsetMountTruth(0.06);
		CalibrationContext ctx;
		ctx.refToTargetPose = MountAffine(truth);
		ctx.relativePosCalibrated = true;
		ctx.filterMountTrusted = false;
		Eigen::AffineCompact3d seed;
		bool trusted = true;
		CHECK(ctx.MountSeed(true, seed, trusted));
		CHECK(!trusted);
		CHECK(seed.matrix().isApprox(ctx.refToTargetPose.matrix(), 0.0));

		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.enableStaticRecalibration = true;
		calc.asyncMountCheck = false;
		calc.Clear();
		calc.setRelativeTransformation(seed, true, trusted);
		CHECK(calc.isRelativeTransformationCalibrated());
		CHECK(!calc.Filter().Trusted());
		CHECK(!calc.FilterActive());

		HeadSource src(901);
		for (int i = 0; i < 60; ++i)
			calc.PushSample(ToSample(src.Next(truth)));
		CHECK(!calc.FilterActive());
		bool lerp = false;
		calc.ComputeIncremental(lerp, 1.5, 0.005, false);
		CHECK(calc.isRelativeTransformationCalibrated());
		CHECK((calc.RelativeTransformation().translation() - truth.x).norm() < 1e-9);
		CHECK(calc.isValid());
		const Eigen::AffineCompact3d est = calc.Transformation();
		const double mapped = WorstMappedErrorMm(est.linear(), est.translation(), truth);
		std::printf("  legacy fallback during warm-up keeps the saved mount: published %.2f mm off after 60 samples\n", mapped);
		CHECK(Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Static);
		CHECK(mapped < 10.0);

		CalibrationCalc fromProfile;
		fromProfile.engine = ContinuousEngine::Filter;
		fromProfile.Clear();
		fromProfile.setRelativeTransformation(MountAffine(truth), true, true);
		CHECK(fromProfile.Filter().Trusted());
		fromProfile.setRelativeTransformation(MountAffine(truth), true);
		CHECK(fromProfile.Filter().Trusted());
		fromProfile.setRelativeTransformation(MountAffine(truth), false);
		CHECK(!fromProfile.Filter().Trusted());
	}

	void TestTiltedSpaceConvergesWithoutTiltPriorBias()
	{
		Truth truth = DefaultTruth();
		truth.Rc = (Eigen::AngleAxisd(35.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()) *
		            Eigen::AngleAxisd(3.5 * jointcal::kDeg, Eigen::Vector3d(1.0, 0.0, 0.5).normalized()))
		               .toRotationMatrix();
		Source src(911);
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, src, truth, 200);
		CHECK(f.HasCalibration());
		const double tiltErrDeg = RotErrorDeg(f.Get().Rc, truth.Rc);
		CHECK(tiltErrDeg < 0.3);
		const Eigen::Vector3d feetOffset(0.0, -1.0, 0.0);
		const Eigen::Vector3d trueFeet = truth.Rc * feetOffset + truth.tc;
		const Eigen::Vector3d estFeet = f.Get().Rc * feetOffset + f.Get().tc;
		CHECK((estFeet - trueFeet).norm() * 1000.0 < 6.0);
	}

	void TestAdoptMountDoesNotSnapBackUnderDriftAndCapsDt()
	{
		Truth truth = DefaultTruth();
		Source src(912);
		jointcal::JointFilter f;
		f.Reset();
		f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
		bool replaced = false;
		double snapMm = 0.0;
		for (int i = 0; i < 1600; ++i) {
			truth.tc.x() = 0.5 + 0.01 * (src.t / 60.0);
			const jointcal::Sample s = src.Next(truth);
			if (!f.Push(s)) continue;
			if (f.LastEvent().kind == jointcal::FilterEvent::MountReplace || f.LastEvent().kind == jointcal::FilterEvent::MountConfirm) {
				const Eigen::Vector3d headPoint = truth.Rc * s.q + truth.tc;
				const Eigen::Vector3d estPoint = f.Get().Rc * s.q + f.Get().tc;
				snapMm = (estPoint - headPoint).norm() * 1000.0;
				replaced = true;
				break;
			}
		}
		CHECK(replaced);
		CHECK(snapMm < 3.0);

		src.t += 600.0;
		for (int i = 0; i < 20; ++i)
			f.Push(src.Next(truth));
		CHECK(f.LastBatchOk());
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestOnlineNoiseFloorAdaptsToNoisierTrackers()
	{
		const Truth truth = DefaultTruth();
		Source src(913);
		src.noiseRotDeg = 0.45;
		src.noiseTrans = 4.5e-3;
		jointcal::JointFilter f = Seeded(truth, true);
		Tally tally;
		Feed(f, src, truth, 800, &tally);
		CHECK(f.NoiseFloorRot() > jointcal::kNoiseFloorR * 1.3);
		CHECK(f.NoiseFloorTrans() > jointcal::kNoiseFloorT * 1.3);
		CHECK(tally.jumps == 0);
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestMountDecisionUnderElevatedNoiseAndJumpAboveAdaptStart()
	{
		{
			const Truth truth = DefaultTruth();
			Source src(914);
			src.noiseRotDeg = 0.45;
			src.noiseTrans = 4.5e-3;
			jointcal::JointFilter f;
			f.Reset();
			f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
			Tally tally;
			Feed(f, src, truth, 3840, &tally);
			CHECK(tally.replaces + tally.confirms >= 1);
			CHECK(f.Trusted());
			CHECK(f.SessionConfirmed());
			CHECK(RotErrorDeg(f.Get().Rx, truth.Rx) < 3.0);
			CHECK((f.Get().x - truth.x).norm() * 1000.0 < 10.0);
			CHECK(CovarianceHealthy(f.Covariance()));
		}
		{
			const Truth before = DefaultTruth();
			Truth after = before;
			after.Rc = Eigen::AngleAxisd(9.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * before.Rc;
			after.tc = before.tc + jointcal::Vec3(0.08, 0.0, -0.05);
			Source src(915);
			src.noiseRotDeg = 0.85;
			src.noiseTrans = 9.0e-3;
			jointcal::JointFilter f = Seeded(before, true);
			Feed(f, src, before, 1500);
			CHECK(f.NoiseFloorRot() > 0.55 * jointcal::kDeg);
			CHECK(f.NoiseFloorTrans() > 0.006);

			Tally afterJump;
			Feed(f, src, after, 600, &afterJump);
			CHECK(afterJump.jumps >= 1);
			CHECK(RotErrorDeg(f.Get().Rc, after.Rc) < 2.0);
			CHECK((f.Get().tc - after.tc).norm() * 1000.0 < 20.0);
			CHECK(CovarianceHealthy(f.Covariance()));
		}
	}

	void TestCheckpointPreservesNoiseFloorAndSessionConfirmed()
	{
		const Truth truth = DefaultTruth();
		Source src(916);
		src.noiseRotDeg = 0.28;
		src.noiseTrans = 2.8e-3;
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, src, truth, 3840);
		CHECK(f.SessionConfirmed());
		CHECK(f.NoiseFloorRot() > jointcal::kNoiseFloorR * 1.3);
		CHECK(f.NoiseFloorTrans() > jointcal::kNoiseFloorT * 1.3);

		const jointcal::FilterCheckpoint snap = f.Checkpoint();
		CHECK(snap.sessionConfirmed);
		CHECK(snap.estSigR == f.NoiseFloorRot());
		CHECK(snap.estSigT == f.NoiseFloorTrans());

		jointcal::JointFilter restored;
		restored.Reset();
		CHECK(restored.Restore(snap));
		CHECK(restored.SessionConfirmed());
		CHECK(restored.NoiseFloorRot() == snap.estSigR);
		CHECK(restored.NoiseFloorTrans() == snap.estSigT);
		CHECK(restored.Checkpoint().sessionConfirmed);
	}

	void TestJumpThresholdScaleNoiseFloorAndReset()
	{
		const Truth truth = DefaultTruth();
		{
			Source src(921);
			src.noiseRotDeg = 0.25;
			src.noiseTrans = 2.8e-3;
			jointcal::JointFilter f = Seeded(truth, true);
			Feed(f, src, truth, 1000);
			CHECK(f.NoiseFloorDeg() <= 0.35);
			CHECK(f.NoiseFloorMm() <= 3.5);
			CHECK(std::fabs(f.CurrentJumpThresholdScale() - 1.0) < 1e-12);
		}
		{
			Source src(922);
			jointcal::JointFilter f = Seeded(truth, true);
			Feed(f, src, truth, 20);
			const jointcal::FilterCheckpoint base = f.Checkpoint();
			double prevScale = 1.0;
			for (const double mm : {1.51, 2.5, 3.5, 4.2, 5.0, 6.0, 9.0, 12.0, 15.0}) {
				jointcal::FilterCheckpoint snap = base;
				snap.estSigR = jointcal::kNoiseFloorR;
				snap.estSigT = mm * 1e-3;
				CHECK(f.Restore(snap));
				const double scale = f.CurrentJumpThresholdScale();
				CHECK(scale >= 1.0 && scale <= 2.0);
				CHECK(scale + 1e-12 >= prevScale);
				if (mm <= 3.5) CHECK(std::fabs(scale - 1.0) < 1e-12);
				prevScale = scale;
			}
			jointcal::FilterCheckpoint atAdapt = base;
			atAdapt.estSigR = jointcal::kNoiseFloorR;
			atAdapt.estSigT = 0.006;
			CHECK(f.Restore(atAdapt));
			const double scaleAtAdaptT = f.CurrentJumpThresholdScale();
			atAdapt.estSigT = 0.015;
			CHECK(f.Restore(atAdapt));
			CHECK(std::fabs(f.CurrentJumpThresholdScale() - scaleAtAdaptT) < 1e-12);

			prevScale = 1.0;
			for (const double deg : {0.152, 0.25, 0.35, 0.42, 0.55, 0.90, 1.50}) {
				jointcal::FilterCheckpoint snap = base;
				snap.estSigR = deg * jointcal::kDeg;
				snap.estSigT = jointcal::kNoiseFloorT;
				CHECK(f.Restore(snap));
				const double scale = f.CurrentJumpThresholdScale();
				CHECK(scale >= 1.0 && scale <= 2.0);
				CHECK(scale + 1e-12 >= prevScale);
				if (deg <= 0.35) CHECK(std::fabs(scale - 1.0) < 1e-12);
				prevScale = scale;
			}
			atAdapt.estSigR = 0.55 * jointcal::kDeg;
			atAdapt.estSigT = jointcal::kNoiseFloorT;
			CHECK(f.Restore(atAdapt));
			const double scaleAtAdaptR = f.CurrentJumpThresholdScale();
			atAdapt.estSigR = 1.50 * jointcal::kDeg;
			CHECK(f.Restore(atAdapt));
			CHECK(std::fabs(f.CurrentJumpThresholdScale() - scaleAtAdaptR) < 1e-12);
		}
		{
			Source src(923);
			src.noiseRotDeg = 0.25;
			src.noiseTrans = 2.8e-3;
			jointcal::JointFilter f = Seeded(truth, true);
			Feed(f, src, truth, 800);
			CHECK(f.NoiseFloorMm() > 2.0);
			f.cfg.guardedPairs = true;
			const double sigTBefore = f.NoiseFloorMm();
			const double sigRBefore = f.NoiseFloorDeg();
			Truth jumped = truth;
			jumped.Rc = Eigen::AngleAxisd(4.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;
			jumped.tc.x() += 0.08;
			for (int i = 0; i < 10; ++i)
				f.Push(src.Next(i < 5 ? truth : jumped));
			CHECK(f.LastEvent().kind == jointcal::FilterEvent::None);
			CHECK(f.NoiseFloorMm() <= sigTBefore + 0.15);
			CHECK(f.NoiseFloorDeg() <= sigRBefore + 0.05);

			bool sawJump = false;
			for (int i = 0; i < 220 && !sawJump; ++i) {
				if (!f.Push(src.Next(jumped))) continue;
				if (f.LastEvent().kind == jointcal::FilterEvent::Jump) {
					sawJump = true;
					CHECK(std::fabs(f.NoiseFloorDeg() - jointcal::kNoiseFloorR / jointcal::kDeg) < 1e-9);
					CHECK(std::fabs(f.NoiseFloorMm() - jointcal::kNoiseFloorT * 1000.0) < 1e-9);
					CHECK(std::fabs(f.CurrentJumpThresholdScale() - 1.0) < 1e-12);
				}
			}
			CHECK(sawJump);
		}
	}

	void TestRebaseAnchorBlocksGradualRatchetingDrift()
	{
		const Truth truth = DefaultTruth();
		Source src(924);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.enableStaticRecalibration = false;
		calc.lockRelativePosition = false;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);

		for (int i = 0; i < 300; ++i) {
			calc.PushSample(ToSample(src.Next(truth)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if ((i + 1) % 10 == 0) {
				bool lerp = false;
				calc.ComputeIncremental(lerp, 1.5, 0.005, false);
			}
		}
		CHECK(calc.isValid());
		const Eigen::AffineCompact3d anchor = calc.Transformation();
		calc.SetReferenceBasis({}, true, true);
		CHECK(calc.RecoveringRebase());

		double worstEyeShiftMm = 0.0;
		int heldCount = 0;
		for (int batch = 0; batch < 12; ++batch) {
			Truth drifted = truth;
			drifted.tc.x() += 0.008 * static_cast<double>(batch + 1);
			for (int k = 0; k < 10; ++k) {
				calc.PushSample(ToSample(src.Next(drifted)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
			}
			bool lerp = false;
			if (!calc.ComputeIncremental(lerp, 1.5, 0.005, false)) ++heldCount;
			const Sample& last = calc.LastSample();
			const Eigen::Vector3d eye = last.target.trans - last.target.rot * (truth.Rx.transpose() * truth.x);
			const double eyeShiftMm = (calc.Transformation() * eye - anchor * eye).norm() * 1000.0;
			worstEyeShiftMm = std::max(worstEyeShiftMm, eyeShiftMm);
		}
		CHECK(worstEyeShiftMm <= 21.0);
		CHECK(heldCount >= 5);
		CHECK(calc.RecoveringRebase());
	}

	void TestValidateCalibrationHonorsValidsMask()
	{
		const Truth truth = DefaultTruth();
		Source src(925);
		src.noiseRotDeg = 0.05;
		src.noiseTrans = 0.5e-3;
		CalibrationCalc calc;
		calc.solveTilt = false;
		calc.Clear();
		for (int i = 0; i < 100; ++i) {
			Sample s = ToSample(src.Next(truth));
			if (i < 25) {
				const Eigen::Vector3d axis =
				    i % 3 == 0 ? Eigen::Vector3d::UnitX() : (i % 3 == 1 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ());
				s.target.rot = s.target.rot * Eigen::AngleAxisd(45.0 * jointcal::kDeg, axis).toRotationMatrix();
				s.target.trans.x() += 1.0;
			}
			calc.PushSample(s);
		}
		CHECK(calc.ComputeOneshot(true));
		CHECK(calc.isValid());
		CHECK(RotErrorDeg(calc.Transformation().linear(), truth.Rc) < 1.0);
		CHECK((calc.Transformation().translation() - truth.tc).norm() * 1000.0 < 10.0);
	}

	void TestApplyFilterUpdatesMetricsTimestampAndCurrentCal()
	{
		const Truth truth = DefaultTruth();
		Source src(926);
		(void)Metrics::timestamp();
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
		Metrics::CurrentTime = 0.0;

		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);
		for (int i = 0; i < 40; ++i)
			calc.PushSample(ToSample(src.Next(truth)));

		CHECK(calc.ApplyAutomaticFilter());
		CHECK(Metrics::CurrentTime > 0.0);
		CHECK(Metrics::calibrationApplied.last() == Metrics::AppliedSolve::Filter);
		CHECK(Metrics::calibrationApplied.lastTs() == Metrics::CurrentTime);
		CHECK(Metrics::error_currentCal.lastTs() == Metrics::CurrentTime);
		CHECK(Metrics::error_currentCal.last() < 10.0);
		CHECK(Metrics::posOffset_currentCal.lastTs() == Metrics::CurrentTime);
		CHECK((Metrics::posOffset_currentCal.last() - truth.x * 1000.0).norm() < 15.0);
		CHECK(Metrics::axisIndependence.lastTs() == Metrics::CurrentTime);
	}

	void TestRebaseRecoveryExitsOnSettledModerateShiftAndMountReplace()
	{
		const Truth truth = DefaultTruth();
		{
			Source src(927);
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.guardPairMotion = true;
			calc.asyncMountCheck = false;
			calc.enableStaticRecalibration = false;
			calc.lockRelativePosition = false;
			calc.Clear();
			calc.setRelativeTransformation(MountAffine(truth), true);

			for (int i = 0; i < 300; ++i) {
				calc.PushSample(ToSample(src.Next(truth)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
			}
			CHECK(calc.isValid());
			calc.SetReferenceBasis({}, true, true);
			CHECK(calc.RecoveringRebase());

			Truth shifted = truth;
			shifted.tc.x() += 0.028;
			shifted.Rc = Eigen::AngleAxisd(1.1 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;
			for (int i = 0; i < 1600; ++i) {
				calc.PushSample(ToSample(src.Next(shifted)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
			}
			CHECK(!calc.RecoveringRebase());
			CHECK((calc.Transformation().translation() - shifted.tc).norm() * 1000.0 < 10.0);
			CHECK(RotErrorDeg(calc.Transformation().linear(), shifted.Rc) < 0.5);
		}
		{
			Source src(928);
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.asyncMountCheck = false;
			calc.enableStaticRecalibration = false;
			calc.lockRelativePosition = false;
			calc.Clear();
			calc.setRelativeTransformation(MountAffine(truth), true);

			for (int i = 0; i < 300; ++i) {
				calc.PushSample(ToSample(src.Next(truth)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
			}
			CHECK(calc.isValid());
			calc.SetReferenceBasis({}, true, true);
			CHECK(calc.RecoveringRebase());

			Truth movedMount = truth;
			movedMount.x += jointcal::Vec3(0.04, -0.02, 0.03);
			movedMount.Rx = Eigen::AngleAxisd(12.0 * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix() * truth.Rx;
			for (int i = 0; i < 2000; ++i) {
				calc.PushSample(ToSample(src.Next(movedMount)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
				if (!calc.RecoveringRebase()) break;
			}
			CHECK(!calc.RecoveringRebase());
			CHECK((calc.Filter().Get().x - movedMount.x).norm() * 1000.0 < 10.0);
		}
	}

	void TestUntrustedMountNotWipedByJumpDetector()
	{
		const Truth truth = DefaultTruth();
		const jointcal::Mat3 flip = Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
		Source src(929);
		jointcal::JointFilter f;
		f.Reset();
		f.cfg.asyncCheck = false;
		f.SetMountPrior(flip * truth.Rx, truth.x, false);
		CHECK(!f.Trusted());
		int untrustedJumps = 0;
		for (int i = 0; i < 1600 && !f.Trusted(); ++i) {
			if (!f.Push(src.Next(truth))) continue;
			if (!f.Trusted() && f.LastEvent().kind == jointcal::FilterEvent::Jump) ++untrustedJumps;
		}
		CHECK(untrustedJumps == 0);
		CHECK(f.Trusted());
		CHECK((f.Get().x - truth.x).norm() * 1000.0 < 8.0);
	}

	void TestLighthousePlayspaceShiftDoesNotReplaceMount()
	{
		const Truth before = DefaultTruth();
		{
			Truth after = before;
			after.Rc = Eigen::AngleAxisd(8.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * before.Rc;
			after.tc = before.tc + jointcal::Vec3(0.15, 0.02, -0.10);
			HeadSource src(930);
			jointcal::JointFilter f = Seeded(before, true);
			Feed(f, src, before, 1000);
			const uint64_t genBefore = f.Generation();
			const jointcal::State verifiedBefore = f.Checkpoint().verifiedMount;

			Tally tally;
			Feed(f, src, after, 1000, &tally);
			CHECK(tally.jumps >= 1);
			CHECK(tally.replaces == 0);
			CHECK(f.Generation() > genBefore);
			CHECK(RotErrorDeg(f.Get().Rc, after.Rc) < 0.8);
			CHECK((f.Get().tc - after.tc).norm() * 1000.0 < 8.0);
			CHECK((f.Checkpoint().verifiedMount.x - verifiedBefore.x).norm() < 1e-9);
			CHECK(RotErrorDeg(f.Checkpoint().verifiedMount.Rx, verifiedBefore.Rx) < 1e-6);
		}
		{
			Truth after = before;
			after.Rc = Eigen::AngleAxisd(3.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * before.Rc;
			after.tc = before.tc + jointcal::Vec3(0.035, 0.0, -0.025);
			Source src(931);
			jointcal::JointFilter f = Seeded(before, true);
			f.cfg.lockRelative = true;
			Feed(f, src, before, 800);
			Tally tally;
			Feed(f, src, after, 800, &tally);
			CHECK(tally.replaces == 0);
			CHECK((f.Get().x - before.x).norm() * 1000.0 < 5.0);
		}
		{
			Truth slipped = before;
			slipped.x += jointcal::Vec3(0.03, -0.02, 0.02);
			slipped.Rx = Eigen::AngleAxisd(6.0 * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix() * before.Rx;
			Source src(932);
			jointcal::JointFilter f = Seeded(before, true);
			Feed(f, src, before, 600);
			Tally tally;
			Feed(f, src, slipped, 1200, &tally);
			CHECK(tally.replaces >= 1);
			CHECK((f.Get().x - slipped.x).norm() * 1000.0 < 5.0);
			CHECK(RotErrorDeg(f.Get().Rx, slipped.Rx) < 1.5);
		}
	}

	void TestSingleMissedTickDoesNotInterruptGuardOrFilter()
	{
		const Truth truth = DefaultTruth();
		HeadSource src(933);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.guardPairMotion = true;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);

		for (int i = 0; i < 10; ++i) {
			if (i == 5) src.t += 0.06;
			const Sample s = ToSample(src.Next(truth));
			CHECK(calc.PushSample(s, s.timestamp, s.timestamp));
		}
		CHECK(calc.FilterBatches() == 1);

		for (int i = 0; i < 20; ++i) {
			if (i == 13) src.t += 0.065;
			const Sample s = ToSample(src.Next(truth));
			CHECK(calc.PushSample(s, s.timestamp, s.timestamp));
		}
		CHECK(calc.FilterBatches() == 3);
		CHECK(calc.Filter().Checkpoint().innovations.size() >= 2);

		src.t += 0.30;
		const Sample afterGap = ToSample(src.Next(truth));
		CHECK(calc.PushSample(afterGap, afterGap.timestamp, afterGap.timestamp));
		CHECK(calc.Filter().Checkpoint().innovations.empty());
	}

	void TestJumpTrimsSamplesAndRobustValidationSurvivesOutlier()
	{
		const Truth before = DefaultTruth();
		{
			Truth after = before;
			after.Rc = Eigen::AngleAxisd(10.0 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * before.Rc;
			after.tc = before.tc + jointcal::Vec3(0.30, 0.0, -0.20);
			Source src(934);
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.enableStaticRecalibration = false;
			calc.Clear();
			calc.setRelativeTransformation(MountAffine(before), true);

			for (int i = 0; i < 120; ++i) {
				calc.PushSample(ToSample(src.Next(before)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if ((i + 1) % 10 == 0) {
					bool lerp = false;
					calc.ComputeIncremental(lerp, 1.5, 0.005, false);
				}
			}
			CHECK(calc.isValid());

			bool sawJump = false;
			for (int i = 0; i < 200; ++i) {
				calc.PushSample(ToSample(src.Next(after)));
				if (calc.SampleCount() > 100) calc.ShiftSample();
				if (!sawJump && calc.Filter().LastEvent().kind == jointcal::FilterEvent::Jump) {
					sawJump = true;
					const size_t maxKeep =
					    static_cast<size_t>(std::max(calc.Filter().LastEvent().window, 1)) * jointcal::FilterConfig::kBatch;
					CHECK(calc.SampleCount() <= maxKeep);
				}
				if ((i + 1) % 10 == 0) {
					bool lerp = false;
					calc.ComputeIncremental(lerp, 1.5, 0.005, false);
				}
			}
			CHECK(sawJump);
			CHECK(calc.LastApplyFromFilter());
			CHECK(RotErrorDeg(calc.Transformation().linear(), after.Rc) < 1.0);
			CHECK((calc.Transformation().translation() - after.tc).norm() * 1000.0 < 10.0);
		}
		{
			Source src(935);
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.enableStaticRecalibration = false;
			calc.Clear();
			calc.setRelativeTransformation(MountAffine(before), true);

			for (int i = 0; i < 60; ++i) {
				Sample s = ToSample(src.Next(before));
				if (i == 25) s.target.trans.x() += 1.5;
				calc.PushSample(s);
			}
			bool lerp = false;
			CHECK(calc.ComputeIncremental(lerp, 1.5, 0.005, false));
			CHECK(calc.LastApplyFromFilter());
			CHECK(RotErrorDeg(calc.Transformation().linear(), before.Rc) < 1.0);
			CHECK((calc.Transformation().translation() - before.tc).norm() * 1000.0 < 10.0);
		}
	}

	void TestApplyAutomaticFilterAfterSeedFilterAndLerpOut()
	{
		const Truth truth = DefaultTruth();
		Source src(936);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true, true);

		for (int i = 0; i < 40; ++i)
			calc.PushSample(ToSample(src.Next(truth)));

		bool initialLerp = true;
		CHECK(calc.ApplyAutomaticFilter(&initialLerp));
		CHECK(!initialLerp);
		CHECK(calc.isValid());
		CHECK(calc.LastApplyFromFilter());

		calc.setRelativeTransformation(MountAffine(truth), true, true);
		CHECK(calc.isValid());
		CHECK(!calc.LastApplyFromFilter());

		bool appliedAfterSeed = false;
		bool relockLerp = false;
		for (int i = 0; i < 40; ++i) {
			calc.PushSample(ToSample(src.Next(truth)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if (calc.ApplyAutomaticFilter(&relockLerp)) {
				appliedAfterSeed = true;
				break;
			}
		}
		CHECK(appliedAfterSeed);
		CHECK(relockLerp);
		CHECK(calc.LastApplyFromFilter());
	}

	void TestRebaseRecoveryExitsAfterDeadlineWithout64sWindow()
	{
		const Truth truth = DefaultTruth();
		Source src(937);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.guardPairMotion = true;
		calc.asyncMountCheck = false;
		calc.enableStaticRecalibration = false;
		calc.lockRelativePosition = false;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);

		for (int i = 0; i < 200; ++i) {
			calc.PushSample(ToSample(src.Next(truth)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
		}
		CHECK(calc.isValid());

		calc.SetReferenceBasis({}, true, true);
		CHECK(calc.RecoveringRebase());

		Truth shifted = truth;
		shifted.tc.x() += 0.030;
		shifted.Rc = Eigen::AngleAxisd(1.8 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;

		bool stillRecoveringBeforeDeadline = true;
		for (int i = 0; i < 250; ++i) {
			calc.PushSample(ToSample(src.Next(shifted)));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
			if (i == 79) stillRecoveringBeforeDeadline = calc.RecoveringRebase();
		}
		CHECK(stillRecoveringBeforeDeadline);
		CHECK(!calc.Filter().HasRecoveryWindow());
		CHECK(!calc.RecoveringRebase());
		CHECK((calc.Transformation().translation() - shifted.tc).norm() * 1000.0 < 10.0);
		CHECK(RotErrorDeg(calc.Transformation().linear(), shifted.Rc) < 0.5);
	}

	void TestSetReferenceFrameTargetEpochAndOneshotHitch()
	{
		const Truth truth = DefaultTruth();
		Source src(938);
		{
			CalibrationCalc calc;
			calc.engine = ContinuousEngine::Filter;
			calc.Clear();
			calc.setRelativeTransformation(MountAffine(truth), true);
			calc.SetReferenceFrame({0, 3, 0, 0, 0, 0});
			for (int i = 0; i < 60; ++i)
				calc.PushSample(ToSample(src.Next(truth)));
			CHECK(calc.ApplyAutomaticFilter());
			CHECK(calc.isValid());
			CHECK(calc.SampleCount() == 60);

			calc.SetReferenceFrame({0, 3, 0, 1, 0, 0});
			CHECK(calc.SampleCount() == 0 && calc.RecoveringRebase());
			for (int i = 0; i < 120; ++i) {
				const Sample s = ToSample(src.Next(truth));
				calc.PushSample(s);
				if (calc.SampleCount() > 100) calc.ShiftSample();
				calc.AdvancePairTime(s.timestamp);
				if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
			}
			CHECK(!calc.RecoveringRebase());

			calc.SetReferenceFrame({0, 3, 0, 1, 0, 1});
			CHECK(calc.SampleCount() == 0 && calc.RecoveringRebase());

			calc.SetReferenceFrame({0, 3, 1, 1, 0, 1});
			CHECK(calc.SampleCount() == 0 && calc.RecoveringRebase());
		}
		{
			CalibrationCalc untrusted;
			untrusted.engine = ContinuousEngine::Filter;
			untrusted.Clear();
			untrusted.setRelativeTransformation(MountAffine(truth), false);
			untrusted.SetReferenceFrame({0, 3, 0, 0, 0, 0});
			for (int i = 0; i < 30; ++i)
				untrusted.PushSample(ToSample(src.Next(truth)));
			CHECK(untrusted.SampleCount() == 30);

			untrusted.SetReferenceFrame({0, 3, 0, 1, 0, 0});
			CHECK(untrusted.SampleCount() == 30 && !untrusted.RecoveringRebase());
			untrusted.SetReferenceFrame({0, 3, 0, 1, 0, 1});
			CHECK(untrusted.SampleCount() == 30 && !untrusted.RecoveringRebase());
		}
		{
			CalibrationCalc oneshot;
			oneshot.engine = ContinuousEngine::Legacy;
			oneshot.Clear();
			oneshot.SetReferenceFrame({0, 3, 0, 0, 0, 0});
			for (int i = 0; i < 30; ++i)
				oneshot.PushSample(ToSample(src.Next(truth)));
			CHECK(oneshot.SampleCount() == 30);

			oneshot.SetReferenceFrame({0, 3, 1, 0, 0, 0});
			CHECK(oneshot.SampleCount() == 30);
			oneshot.SetReferenceFrame({0, 3, 1, 1, 0, 1});
			CHECK(oneshot.SampleCount() == 30);
			oneshot.SetReferenceFrame({0, 3, 1, 1, 1, 1});
			CHECK(oneshot.SampleCount() == 0);
		}
	}

	void TestPersistentMountSlipEscapesQuarantineWhileFlyawayStaysQuarantined()
	{
		const Truth truth = DefaultTruth();
		HeadSource src(939);
		CalibrationCalc calc;
		calc.engine = ContinuousEngine::Filter;
		calc.guardPairMotion = true;
		calc.asyncMountCheck = false;
		calc.enableStaticRecalibration = false;
		calc.Clear();
		calc.setRelativeTransformation(MountAffine(truth), true);

		for (int i = 0; i < 120; ++i) {
			const Sample s = ToSample(src.Next(truth));
			CHECK(calc.PushSample(s, s.timestamp, s.timestamp));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
		}
		CHECK(calc.isValid());
		CHECK(calc.Filter().Trusted());

		for (int i = 0; i < 4; ++i) {
			Sample fly = ToSample(src.Next(truth));
			fly.target.trans.x() += 0.30;
			CHECK(!calc.PushSample(fly, fly.timestamp, fly.timestamp));
			CHECK(calc.PairStatus() == spacecal::headlock::PairState::TrackerQuarantine);
		}
		CHECK(calc.Filter().Trusted());

		for (int i = 0; i < 20; ++i) {
			const Sample s = ToSample(src.Next(truth));
			calc.PushSample(s, s.timestamp, s.timestamp);
			if (calc.SampleCount() > 100) calc.ShiftSample();
		}
		CHECK(calc.PairStatus() == spacecal::headlock::PairState::Accept);
		CHECK(calc.Filter().Trusted());

		Truth slipped = truth;
		slipped.Rx = Eigen::AngleAxisd(20.0 * jointcal::kDeg, Eigen::Vector3d::UnitZ()).toRotationMatrix() * truth.Rx;
		slipped.x += jointcal::Vec3(0.12, -0.04, 0.05);

		bool enteredQuarantine = false;
		bool stillQuarantinedAt1s = false;
		bool escapedQuarantine = false;
		for (int i = 0; i < 100; ++i) {
			const Sample s = ToSample(src.Next(slipped));
			const bool accepted = calc.PushSample(s, s.timestamp, s.timestamp);
			if (i == 0 && !accepted && calc.PairStatus() == spacecal::headlock::PairState::TrackerQuarantine) enteredQuarantine = true;
			if (i == 20 && calc.PairStatus() == spacecal::headlock::PairState::TrackerQuarantine) stillQuarantinedAt1s = true;
			if (enteredQuarantine && accepted && calc.PairStatus() == spacecal::headlock::PairState::Accept) {
				escapedQuarantine = true;
				break;
			}
		}
		CHECK(enteredQuarantine);
		CHECK(stillQuarantinedAt1s);
		CHECK(escapedQuarantine);

		for (int i = 0; i < 3840 && !calc.Filter().Trusted(); ++i) {
			const Sample s = ToSample(src.Next(slipped));
			CHECK(calc.PushSample(s, s.timestamp, s.timestamp));
			if (calc.SampleCount() > 100) calc.ShiftSample();
			if ((i + 1) % 10 == 0) calc.ApplyAutomaticFilter();
		}
		CHECK(calc.Filter().Trusted());
		CHECK((calc.Filter().Get().x - slipped.x).norm() * 1000.0 < 8.0);
		CHECK(RotErrorDeg(calc.Filter().Get().Rx, slipped.Rx) < 2.0);
	}

	void TestAnisotropicTiltVsYawDriftUnderQuietMotion()
	{
		const Truth truth = DefaultTruth();
		HeadSource warm(940);
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, warm, truth, 400);
		CHECK(f.HasCalibration());

		std::mt19937 rng(941);
		std::normal_distribution<double> gauss(0.0, 1.0);
		double t = warm.t;
		for (int i = 0; i < 600; ++i) {
			t += 0.05;
			const double yaw = 0.01 * std::sin(0.5 * t);
			jointcal::Sample s;
			s.R = Eigen::AngleAxisd(0.6 + yaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
			s.p = jointcal::Vec3(0.0, 1.6, 0.0);
			s.Q = truth.Rc.transpose() * s.R * truth.Rx;
			s.q = truth.Rc.transpose() * (s.R * truth.x + s.p - truth.tc);
			s.Q = jointcal::Exp(jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng)) * (0.15 * jointcal::kDeg)) * s.Q;
			s.q += 1.5e-3 * jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng));
			s.t = t;
			f.Push(s);
		}
		const jointcal::Mat12 P = f.Covariance();
		CHECK(CovarianceHealthy(P));
		CHECK(P(0, 0) < P(1, 1));
		CHECK(P(2, 2) < P(1, 1));
		const jointcal::Vec3 errWorld = jointcal::Log(f.Get().Rc * truth.Rc.transpose());
		const double tiltErrDeg = std::hypot(errWorld.x(), errWorld.z()) * kRadToDeg;
		CHECK(tiltErrDeg < 0.35);
	}

	void TestSoftLockedMotionlessStability()
	{
		const Truth truth = DefaultTruth();
		Source warm(942);
		jointcal::JointFilter f = Seeded(truth, true);
		for (int i = 0; i < 3840 && !f.SessionConfirmed(); ++i)
			f.Push(warm.Next(truth));
		CHECK(f.SessionConfirmed());

		const jointcal::Mat6 pMountBefore = f.Covariance().block<6, 6>(6, 6);
		const jointcal::Vec3 xBefore = f.Get().x;
		const jointcal::Mat3 rxBefore = f.Get().Rx;

		std::mt19937 rng(943);
		std::normal_distribution<double> gauss(0.0, 1.0);
		double t = warm.t;
		int jumps = 0;
		int softLockedBatches = 0;
		for (int i = 0; i < 2000; ++i) {
			t += 0.05;
			const double tinyYaw = 0.002 * std::sin(0.3 * t);
			jointcal::Sample s;
			s.R = Eigen::AngleAxisd(0.6 + tinyYaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
			s.p = jointcal::Vec3(0.0, 1.6, 0.0);
			s.Q = truth.Rc.transpose() * s.R * truth.Rx;
			s.q = truth.Rc.transpose() * (s.R * truth.x + s.p - truth.tc);
			s.Q = jointcal::Exp(jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng)) * (0.15 * jointcal::kDeg)) * s.Q;
			s.q += 1.5e-3 * jointcal::Vec3(gauss(rng), gauss(rng), gauss(rng));
			s.t = t;
			if (!f.Push(s)) continue;
			if (f.SoftLocked()) ++softLockedBatches;
			if (f.LastEvent().kind == jointcal::FilterEvent::Jump) ++jumps;
		}
		const jointcal::Mat6 pMountAfter = f.Covariance().block<6, 6>(6, 6);
		CHECK(softLockedBatches > 150);
		CHECK(jumps == 0);
		CHECK(pMountAfter.trace() <= pMountBefore.trace() + 1e-12);
		CHECK((f.Get().x - xBefore).norm() * 1000.0 < 1.0);
		CHECK(RotErrorDeg(f.Get().Rx, rxBefore) < 0.25);
		CHECK(CovarianceHealthy(f.Covariance()));
	}

	void TestHeteroscedasticFastWhipDownweighting()
	{
		const Truth truth = DefaultTruth();
		Source warm(944);
		jointcal::JointFilter f = Seeded(truth, true);
		Feed(f, warm, truth, 300);
		const double sigRBefore = f.NoiseFloorRot();
		const double sigTBefore = f.NoiseFloorTrans();

		Source whip(945);
		whip.t = warm.t;
		whip.noiseRotDeg = 0.9;
		whip.noiseTrans = 9.0e-3;
		for (int i = 0; i < 200; ++i) {
			jointcal::Sample s = whip.Next(truth);
			s.angVelRad = 4.0;
			s.linVelMps = 1.2;
			f.Push(s);
		}
		CHECK(std::fabs(f.NoiseFloorRot() - sigRBefore) < 1e-12);
		CHECK(std::fabs(f.NoiseFloorTrans() - sigTBefore) < 1e-12);
		CHECK(CovarianceHealthy(f.Covariance()));

		Source seedSrc(946);
		jointcal::JointFilter slowF = Seeded(truth, true);
		Feed(slowF, seedSrc, truth, 400);
		jointcal::JointFilter fastF = slowF;
		const jointcal::Mat3 baseRc = slowF.Get().Rc;

		Truth perturbed = truth;
		perturbed.Rc = Eigen::AngleAxisd(0.8 * jointcal::kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix() * truth.Rc;
		Source batchSrc(947);
		batchSrc.t = seedSrc.t;
		batchSrc.noiseRotDeg = 0.0;
		batchSrc.noiseTrans = 0.0;
		for (int i = 0; i < 10; ++i) {
			jointcal::Sample slowSample = batchSrc.Next(perturbed);
			jointcal::Sample fastSample = slowSample;
			fastSample.angVelRad = 6.0;
			fastSample.linVelMps = 2.0;
			slowF.Push(slowSample);
			fastF.Push(fastSample);
		}
		const double slowShift = RotErrorDeg(slowF.Get().Rc, baseRc);
		const double fastShift = RotErrorDeg(fastF.Get().Rc, baseRc);
		CHECK(slowShift > 0.0);
		CHECK(fastShift < slowShift);
	}

	void TestDestroyFilterWhileAsyncMountCheckRunning()
	{
		const Truth truth = DefaultTruth();
		int sawPendingAtDestroy = 0;
		for (int round = 0; round < 5; ++round) {
			Source src(950 + static_cast<unsigned>(round));
			jointcal::JointFilter f;
			f.Reset();
			f.cfg.asyncCheck = true;
			f.SetMountPrior(jointcal::Mat3::Identity(), jointcal::Vec3::Zero(), false);
			for (int i = 0; i < 1600; ++i) {
				f.Push(src.Next(truth));
				if (f.MountCheckPending()) {
					++sawPendingAtDestroy;
					break;
				}
			}
		}
		CHECK(sawPendingAtDestroy > 0);
	}

}

int main()
{
	Metrics::enableLogs = false;

	TestConvergence();
	TestJumpDetectedAndRecovered();
	TestWrongMountReplaced();
	TestIdentitySeedUntrustedUntilDecided();
	TestIdentitySeedConfirmedWhenRight();
	TestResetClearsTrust();
	TestLockRelativeHoldsMount();
	TestNonFiniteRejected();
	TestLongSteadyRun();
	TestStillHeadAndIdenticalSamples();
	TestHugeTranslations();
	TestEngineUsesFilterWhenTrusted();
	TestEngineFallsBackToLegacyWhenUntrusted();
	TestEngineHoldsTransientGlitchAndFollowsRealMove();
	TestEngineLegacyIgnoresFilter();
	TestClearAndLockPlumbing();
	TestEngineSurvivesNonFiniteSample();
	TestAsyncCheckReachesTheSameMountAsSync();
	TestAsyncCheckDroppedOnReset();
	TestAsyncCheckPoorExcitationStaysCheap();
	TestPersistedMountStartsTrustedAndPublishesAtOnce();
	TestHoldCannotStarveTheUserForever();
	TestHeadMotionMissingMountConverges();
	TestHeadMotionWrongUntrustedSeedConverges();
	TestYawOnlyNeverTrustsAWrongMount();
	TestHeadMotionTrustedMountStaysPut();
	TestEngineMissingMountPersistsAccurateMount();
	TestLegacyKeepsRelativeDuringFilterWarmup();
	TestTiltedSpaceConvergesWithoutTiltPriorBias();
	TestAdoptMountDoesNotSnapBackUnderDriftAndCapsDt();
	TestOnlineNoiseFloorAdaptsToNoisierTrackers();
	TestMountDecisionUnderElevatedNoiseAndJumpAboveAdaptStart();
	TestCheckpointPreservesNoiseFloorAndSessionConfirmed();
	TestJumpThresholdScaleNoiseFloorAndReset();
	TestRebaseAnchorBlocksGradualRatchetingDrift();
	TestValidateCalibrationHonorsValidsMask();
	TestApplyFilterUpdatesMetricsTimestampAndCurrentCal();
	TestRebaseRecoveryExitsOnSettledModerateShiftAndMountReplace();
	TestUntrustedMountNotWipedByJumpDetector();
	TestLighthousePlayspaceShiftDoesNotReplaceMount();
	TestSingleMissedTickDoesNotInterruptGuardOrFilter();
	TestJumpTrimsSamplesAndRobustValidationSurvivesOutlier();
	TestApplyAutomaticFilterAfterSeedFilterAndLerpOut();
	TestRebaseRecoveryExitsAfterDeadlineWithout64sWindow();
	TestSetReferenceFrameTargetEpochAndOneshotHitch();
	TestPersistentMountSlipEscapesQuarantineWhileFlyawayStaysQuarantined();
	TestAnisotropicTiltVsYawDriftUnderQuietMotion();
	TestSoftLockedMotionlessStability();
	TestHeteroscedasticFastWhipDownweighting();
	TestDestroyFilterWhileAsyncMountCheckRunning();

	if (failures == 0) {
		std::printf("joint_filter_tests: all tests passed\n");
		return 0;
	}
	std::printf("joint_filter_tests: %d failure(s)\n", failures);
	return 1;
}
