#include "HeadLockFilter.h"
#include "headlock_recorded_slices.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace spacecal::headlock;
namespace d = spacecal::headlock::detail;

namespace {

	int failures = 0;

#define CHECK(cond)                                                                                                                        \
	do {                                                                                                                                   \
		if (!(cond)) {                                                                                                                     \
			std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);                                                                     \
			++failures;                                                                                                                    \
		}                                                                                                                                  \
	} while (0)

	constexpr double kDt = 1.0 / 90.0;
	constexpr double kStart = 100.0;
	constexpr double kRatioLimit = 1.001;

	struct Traj
	{
		double amp[3][3] = {};
		double freq[3][3] = {};
		double phase[3][3] = {};
		double posAmp[3] = {};
		double posFreq[3] = {};
		Vec3 base{0.0, 1.6, 0.0};

		static Traj Still()
		{
			Traj t;
			t.base = {0.3, 1.6, -0.4};
			return t;
		}

		static Traj Random(std::mt19937& rng, double peakDegPerSec)
		{
			std::uniform_real_distribution<double> u(0.0, 1.0);
			Traj t;
			t.base = {0.2, 1.5, -0.3};
			const double peak = peakDegPerSec * kDeg;
			for (int axis = 0; axis < 3; ++axis) {
				double sum = 0.0;
				for (int k = 0; k < 3; ++k) {
					t.freq[axis][k] = 2.0 * kPi * (0.1 + 1.0 * u(rng));
					t.phase[axis][k] = 2.0 * kPi * u(rng);
					t.amp[axis][k] = 0.2 + u(rng);
					sum += t.amp[axis][k] * t.freq[axis][k];
				}
				const double axisPeak = peak * (axis == 1 ? 1.0 : 0.3);
				for (int k = 0; k < 3; ++k)
					t.amp[axis][k] *= axisPeak / sum;
				t.posAmp[axis] = 0.03 + 0.1 * u(rng);
				t.posFreq[axis] = 2.0 * kPi * (0.2 + 0.8 * u(rng));
			}
			return t;
		}

		Pose At(double time) const
		{
			Vec3 rv{};
			double* out[3] = {&rv.x, &rv.y, &rv.z};
			for (int axis = 0; axis < 3; ++axis)
				for (int k = 0; k < 3; ++k)
					*out[axis] += amp[axis][k] * std::sin(freq[axis][k] * time + phase[axis][k]);
			Pose p;
			p.q = d::Exp(rv);
			p.p = {base.x + posAmp[0] * std::sin(posFreq[0] * time), base.y + posAmp[1] * std::sin(posFreq[1] * time + 1.0),
			       base.z + posAmp[2] * std::sin(posFreq[2] * time + 2.0)};
			return p;
		}
	};

	Pose Offsetted(const Pose& pose, const Quat& rot, const Vec3& trans)
	{
		Pose out;
		out.q = d::Normalize(d::Mul(rot, pose.q));
		out.p = d::Add(d::Rotate(rot, pose.p), trans);
		return out;
	}

	struct Rig
	{
		std::mt19937 rng;
		std::normal_distribution<double> gauss{0.0, 1.0};
		Traj traj;
		Quat offRot;
		Vec3 offTrans;
		Vec3 driftVel;
		double hmdPos = 0.00012;
		double hmdRot = 0.0286 * kDeg;
		double trkPos = 0.00026;
		double trkRot = 0.01 * kDeg;
		double lead = 0.004;

		explicit Rig(unsigned seed) : rng(seed) {}

		Vec3 Noise3(double sigma) { return {sigma * gauss(rng), sigma * gauss(rng), sigma * gauss(rng)}; }

		Pose Jitter(const Pose& pose, double posSigma, double rotSigma)
		{
			Pose out;
			out.q = d::Normalize(d::Mul(d::Exp(Noise3(rotSigma)), pose.q));
			out.p = d::Add(pose.p, Noise3(posSigma));
			return out;
		}

		double TimeOf(int i) const { return kStart + i * kDt; }

		Pose Truth(int i) const { return traj.At(TimeOf(i)); }

		Input Make(int i)
		{
			const double ta = TimeOf(i);
			Input in;
			in.ta = ta;
			in.tb = ta;
			in.trackerOk = true;
			const Vec3 drift = d::Scale(driftVel, ta - kStart);
			in.hmd = Jitter(Offsetted(traj.At(ta), offRot, d::Add(offTrans, drift)), hmdPos, hmdRot);
			in.tracker = Jitter(traj.At(ta + lead), trkPos, trkRot);
			return in;
		}
	};

	double PosErrMm(const Pose& a, const Pose& b)
	{
		return d::Norm(d::Sub(a.p, b.p)) * 1000.0;
	}

	double RotErrDeg(const Pose& a, const Pose& b)
	{
		return d::Angle(d::Mul(a.q, d::Conj(b.q))) / kDeg;
	}

	double Mask(const Params& prm, double wA)
	{
		return 1.0 + (prm.maskGain - 1.0) * std::min(1.0, wA / kMaskFullRate);
	}

	struct RateWatch
	{
		double maxRotRatio = 0.0;
		double maxPosRatio = 0.0;
		double maxViewMmPerSec = 0.0;
		double maxRotDegPerSec = 0.0;
		double boost = 1.0;
		bool have = false;
		Quat hq[kRing];
		double ht[kRing] = {};
		int hn = 0;
		int hh = 0;
		Pose prevDelta;
		double prevTime = 0.0;

		void Observe(const Filter& f, const Input& in)
		{
			const Pose delta = f.Delta();
			if (have && in.ta > prevTime) {
				const double dt = in.ta - prevTime;
				double wA = 0.0;
				if (hn > 0) {
					const int oldest = (hh + kRing - hn) % kRing;
					const double span = in.ta - ht[oldest];
					if (span > 0.0) wA = d::Norm(d::Log(d::Mul(in.hmd.q, d::Conj(hq[oldest])))) / span;
				}
				const double mask = Mask(f.Parameters(), wA);
				const double capR = f.Parameters().slewRot * mask * boost * dt;
				const double capP = f.Parameters().slewPos * mask * boost * dt;
				const double injR = d::Norm(d::Log(d::Mul(delta.q, d::Conj(prevDelta.q))));
				const Vec3 view = d::Add(d::Rotate(delta.q, in.hmd.p), delta.p);
				const Vec3 viewPrev = d::Add(d::Rotate(prevDelta.q, in.hmd.p), prevDelta.p);
				const double injP = d::Norm(d::Sub(view, viewPrev));
				maxRotRatio = std::max(maxRotRatio, injR / capR);
				maxPosRatio = std::max(maxPosRatio, injP / capP);
				maxViewMmPerSec = std::max(maxViewMmPerSec, injP * 1000.0 / dt);
				maxRotDegPerSec = std::max(maxRotDegPerSec, injR / dt / kDeg);
			}
			have = true;
			hq[hh] = in.hmd.q;
			ht[hh] = in.ta;
			hh = (hh + 1) % kRing;
			if (hn < kRing) ++hn;
			prevDelta = delta;
			prevTime = in.ta;
		}
	};

	bool SameBits(const Pose& a, const Pose& b)
	{
		return std::memcmp(&a, &b, sizeof(Pose)) == 0;
	}

	bool StateSane(const Filter& f)
	{
		const Pose delta = f.Delta();
		const double n = std::sqrt(delta.q.w * delta.q.w + delta.q.x * delta.q.x + delta.q.y * delta.q.y + delta.q.z * delta.q.z);
		return d::Finite(delta.q) && d::Finite(delta.p) && std::fabs(n - 1.0) < 1.0e-9 && std::isfinite(f.DeltaMm()) &&
		       std::isfinite(f.DeltaDeg());
	}

	bool OutSane(const Pose& out)
	{
		const double n = std::sqrt(out.q.w * out.q.w + out.q.x * out.q.x + out.q.y * out.q.y + out.q.z * out.q.z);
		return d::Finite(out.q) && d::Finite(out.p) && std::fabs(n - 1.0) < 1.0e-9;
	}

	void TestImpliedHmd()
	{
		std::mt19937 rng(5);
		std::normal_distribution<double> g;
		for (int k = 0; k < 100; ++k) {
			Pose hmd;
			hmd.q = d::Exp({g(rng), g(rng), g(rng)});
			hmd.p = {g(rng), g(rng), g(rng)};
			Pose mount;
			mount.q = d::Exp({0.3 * g(rng), 0.3 * g(rng), 0.3 * g(rng)});
			mount.p = {0.05 * g(rng), 0.05 * g(rng), 0.05 * g(rng)};
			Pose tracker;
			tracker.q = d::Normalize(d::Mul(hmd.q, mount.q));
			tracker.p = d::Add(hmd.p, d::Rotate(hmd.q, mount.p));
			const Pose back = ImpliedHmd(tracker, mount);
			CHECK(PosErrMm(back, hmd) < 1.0e-6);
			CHECK(RotErrDeg(back, hmd) < 1.0e-6);
		}
	}

	void TestRestJitter()
	{
		Rig rig(11);
		rig.traj = Traj::Still();
		Filter f;
		f.Reset();
		const int steps = 90 * 120;
		std::vector<Pose> raw, out;
		for (int i = 0; i < steps; ++i) {
			const Input in = rig.Make(i);
			const StepResult r = f.Step(in);
			raw.push_back(in.hmd);
			out.push_back(r.out);
		}
		auto stepStd = [&](const std::vector<Pose>& v, bool rot) {
			double acc = 0.0;
			int n = 0;
			for (size_t i = 8 * 90; i + 6 < v.size(); ++i) {
				const double e =
				    rot ? d::Norm(d::Log(d::Mul(v[i + 6].q, d::Conj(v[i].q)))) / kDeg : d::Norm(d::Sub(v[i + 6].p, v[i].p)) * 1000.0;
				acc += e * e;
				++n;
			}
			return std::sqrt(acc / n);
		};
		const double posRatio = stepStd(out, false) / stepStd(raw, false);
		const double rotRatio = stepStd(out, true) / stepStd(raw, true);
		std::printf("rest jitter ratio pos %.4f rot %.4f (raw step %.3f mm %.4f deg)\n", posRatio, rotRatio, stepStd(raw, false),
		            stepStd(raw, true));
		CHECK(posRatio > 0.98 && posRatio < 1.02);
		CHECK(rotRatio > 0.98 && rotRatio < 1.02);
		CHECK(f.DeltaMm() < 1.0);
		CHECK(f.DeltaDeg() < 0.1);
	}

	void TestConvergesAndRate()
	{
		Rig rig(21);
		rig.traj = Traj::Still();
		rig.offRot = d::Exp({0.0, 1.0 * kDeg, 0.0});
		rig.offTrans = {0.02, 0.01, -0.015};
		rig.driftVel = {0.0, 0.0, 0.008 / 60.0};
		Filter f;
		f.Reset();
		RateWatch watch;
		std::vector<double> posErr, rotErr;
		const int steps = 90 * 90;
		Pose firstOut, firstTruth;
		for (int i = 0; i < steps; ++i) {
			const Input in = rig.Make(i);
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			if (i == 0) {
				firstOut = r.out;
				firstTruth = rig.Truth(i);
			}
			posErr.push_back(PosErrMm(r.out, rig.Truth(i)));
			rotErr.push_back(RotErrDeg(r.out, rig.Truth(i)));
		}
		std::printf("converge: start err %.1f mm %.2f deg, final err %.2f mm %.3f deg\n", PosErrMm(firstOut, firstTruth),
		            RotErrDeg(firstOut, firstTruth), posErr.back(), rotErr.back());
		CHECK(PosErrMm(firstOut, firstTruth) > 25.0);
		double meanPos = 0.0, meanRot = 0.0;
		for (int i = steps - 450; i < steps; ++i) {
			meanPos += posErr[i] / 450.0;
			meanRot += rotErr[i] / 450.0;
		}
		CHECK(meanPos < 1.5);
		CHECK(meanRot < 0.1);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
		CHECK(f.Stats().absorbedJumps == 0 && f.Stats().flyawayRejects == 0);
	}

	void TestRandomisedRateCap()
	{
		double worstRot = 0.0, worstPos = 0.0, worstViewMm = 0.0, worstRotDeg = 0.0, peakSpeed = 0.0;
		for (unsigned seed = 1; seed <= 6; ++seed) {
			Rig rig(100 + seed);
			rig.traj = Traj::Random(rig.rng, 300.0);
			rig.offRot = d::Exp({0.0, 1.0 * kDeg, 0.0});
			rig.offTrans = {0.02, 0.01, -0.015};
			rig.driftVel = {0.0, 0.0, 0.01 / 60.0};
			Filter f;
			f.Reset();
			RateWatch watch;
			Pose prevTruth = rig.Truth(0);
			for (int i = 0; i < 90 * 120; ++i) {
				const Input in = rig.Make(i);
				const Pose truth = rig.Truth(i);
				peakSpeed = std::max(peakSpeed, d::Norm(d::Log(d::Mul(truth.q, d::Conj(prevTruth.q)))) / kDt / kDeg);
				prevTruth = truth;
				const StepResult r = f.Step(in);
				watch.Observe(f, in);
				CHECK(OutSane(r.out));
				CHECK(!r.recovering);
			}
			CHECK(f.Stats().absorbedJumps == 0);
			worstRot = std::max(worstRot, watch.maxRotRatio);
			worstPos = std::max(worstPos, watch.maxPosRatio);
			worstViewMm = std::max(worstViewMm, watch.maxViewMmPerSec);
			worstRotDeg = std::max(worstRotDeg, watch.maxRotDegPerSec);
		}
		std::printf(
		    "random runs: peak head speed %.0f deg/s, max injected %.2f deg/s %.1f mm/s at the view, cap ratios rot %.4f pos %.4f\n",
		    peakSpeed, worstRotDeg, worstViewMm, worstRot, worstPos);
		CHECK(peakSpeed > 250.0);
		CHECK(worstRot <= kRatioLimit);
		CHECK(worstPos <= kRatioLimit);
		CHECK(worstRotDeg <= 1.5 * 5.0 * 1.0001);
	}

	void TestRateCapWithSlowAndStallingTracker()
	{
		Rig rig(141);
		rig.traj = Traj::Random(rig.rng, 60.0);
		rig.offRot = d::Exp({0.0, 6.0 * kDeg, 0.0});
		rig.offTrans = {0.10, 0.0, -0.05};
		Filter f;
		f.Reset();
		RateWatch watch;
		watch.boost = f.Parameters().recoverGain;
		Input held;
		int updates = 0;
		double tailPos = 0.0;
		const int steps = 90 * 60;
		for (int i = 0; i < steps; ++i) {
			Input in = rig.Make(i);
			const bool stall = i % 180 >= 170;
			if (i % 3 != 0 || stall) {
				in.tracker = held.tracker;
				in.tb = held.tb;
			}
			else {
				held = in;
			}
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			if (r.updated) ++updates;
			if (i >= steps - 450) tailPos += PosErrMm(r.out, rig.Truth(i)) / 450.0;
		}
		std::printf("30 Hz tracker with 110 ms stalls: %d updates, cap ratios rot %.4f pos %.4f, tail error %.2f mm\n", updates,
		            watch.maxRotRatio, watch.maxPosRatio, tailPos);
		CHECK(updates > 90 * 60 / 4);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
		CHECK(tailPos < 5.0);
	}

	double Walk(double seconds, double start, double metres)
	{
		const double u = std::clamp((seconds - start) / 1.5, 0.0, 1.0);
		return metres * u * u * (3.0 - 2.0 * u);
	}

	Input WalkedInput(Rig& rig, int i, double walkAt, const Quat& questYaw)
	{
		Input in = rig.Make(i);
		const double s = rig.TimeOf(i) - kStart;
		in.tracker.p.x += Walk(s + rig.lead, walkAt, 1.5);
		in.hmd.p.x += Walk(s, walkAt, 1.5);
		in.hmd = Offsetted(in.hmd, questYaw, {});
		return in;
	}

	void TestCorrectionTurnsAboutTheEye()
	{
		Rig rig(151);
		rig.traj = Traj::Still();
		Params prm;
		prm.absorb = false;
		Filter f;
		f.Configure(prm);
		f.Reset();
		RateWatch watch;
		watch.boost = prm.recoverGain;
		const int steps = 90 * 70;
		double tailPos = 0.0, tailRot = 0.0;
		for (int i = 0; i < steps; ++i) {
			const double s = rig.TimeOf(i) - kStart;
			const double yaw = std::clamp((s - 28.0) / 2.0, 0.0, 1.0) * 4.0 * kDeg;
			const Input in = WalkedInput(rig, i, 25.0, d::Exp({0.0, yaw, 0.0}));
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			Pose truth = rig.Truth(i);
			truth.p.x += Walk(s, 25.0, 1.5);
			if (i >= steps - 450) {
				tailPos += PosErrMm(r.out, truth) / 450.0;
				tailRot += RotErrDeg(r.out, truth) / 450.0;
			}
		}
		std::printf("4 deg Quest yaw drift with the head 1.5 m from the pivot: max at the eye %.1f mm/s %.2f deg/s, cap ratios rot "
		            "%.4f pos %.4f, tail error %.2f mm %.3f deg\n",
		            watch.maxViewMmPerSec, watch.maxRotDegPerSec, watch.maxRotRatio, watch.maxPosRatio, tailPos, tailRot);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
		CHECK(tailPos < 3.0);
		CHECK(tailRot < 0.2);

		Rig exitRig(152);
		exitRig.traj = Traj::Still();
		exitRig.offRot = d::Exp({0.0, 3.0 * kDeg, 0.0});
		Filter g;
		g.Reset();
		RateWatch exitWatch;
		int i = 0;
		for (; i < 90 * 40; ++i) {
			const Input in = WalkedInput(exitRig, i, 35.0, Quat{});
			g.Step(in);
			exitWatch.Observe(g, in);
		}
		exitWatch.maxRotRatio = exitWatch.maxPosRatio = exitWatch.maxViewMmPerSec = 0.0;
		const double startDeg = g.DeltaDeg();
		g.BeginExit();
		int exitSteps = 0;
		while (!g.ExitDone() && exitSteps < 90 * 120) {
			const Input in = WalkedInput(exitRig, i++, 35.0, Quat{});
			g.Step(in);
			exitWatch.Observe(g, in);
			++exitSteps;
		}
		std::printf("exit ramp 1.5 m from the pivot: %.2f deg to identity in %.2f s, max at the eye %.1f mm/s, cap ratios rot %.4f pos "
		            "%.4f\n",
		            startDeg, exitSteps * kDt, exitWatch.maxViewMmPerSec, exitWatch.maxRotRatio, exitWatch.maxPosRatio);
		CHECK(startDeg > 2.5);
		CHECK(g.ExitDone() && g.Identity());
		CHECK(exitWatch.maxRotRatio <= kRatioLimit);
		CHECK(exitWatch.maxPosRatio <= kRatioLimit);
	}

	enum class Dropout
	{
		Frozen,
		FrozenFlaggedOk,
		DeadReckoned,
		Garbage
	};

	void RunDropout(double seconds, Dropout kind, const char* name)
	{
		Rig rig(300 + static_cast<unsigned>(seconds * 10) + static_cast<unsigned>(kind));
		rig.traj = Traj::Random(rig.rng, 120.0);
		rig.offRot = d::Exp({0.0, 1.0 * kDeg, 0.0});
		rig.offTrans = {0.02, 0.01, -0.015};
		Filter f;
		f.Reset();
		RateWatch watch;
		const int pre = 90 * 6;
		const int len = static_cast<int>(seconds * 90.0);
		Input last;
		Input beforeLast;
		Pose heldDelta;
		bool unchangedInWindow = true;
		int settleUnchanged = 0;
		bool settleCounting = false;
		std::mt19937 junk(9);
		std::uniform_real_distribution<double> u(-1.0e4, 1.0e4);
		uint32_t holdsAtStart = 0;
		for (int i = 0; i < pre + len + 90 * 4; ++i) {
			Input in = rig.Make(i);
			const bool inWindow = i >= pre && i < pre + len;
			if (i == pre) {
				heldDelta = f.Delta();
				holdsAtStart = f.Stats().holds;
			}
			if (inWindow) {
				switch (kind) {
					case Dropout::Frozen:
						in.tracker = last.tracker;
						in.tb = last.tb;
						in.trackerOk = false;
						break;
					case Dropout::FrozenFlaggedOk:
						in.tracker = last.tracker;
						in.tb = last.tb;
						in.trackerOk = true;
						break;
					case Dropout::DeadReckoned: {
						const double dtx = in.ta - last.ta;
						const Vec3 v = d::Scale(d::Sub(last.tracker.p, beforeLast.tracker.p), 1.0 / kDt);
						in.tracker.p = d::Add(last.tracker.p, d::Scale(v, dtx));
						in.trackerOk = false;
						break;
					}
					case Dropout::Garbage:
						in.tracker.p = {u(junk), u(junk), u(junk)};
						in.tracker.q = {u(junk), u(junk), u(junk), u(junk)};
						in.trackerOk = false;
						break;
				}
			}
			if (!inWindow) {
				beforeLast = last;
				last = in;
			}
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			CHECK(OutSane(r.out));
			if (inWindow && !SameBits(f.Delta(), heldDelta)) unchangedInWindow = false;
			if (i == pre + len) settleCounting = true;
			if (settleCounting && settleUnchanged >= 0) {
				if (SameBits(f.Delta(), heldDelta) && i < pre + len + 12)
					++settleUnchanged;
				else
					settleCounting = false;
			}
		}
		std::printf("dropout %s %.1fs: delta unchanged while unhealthy=%d, unchanged samples after recovery=%d, holds=%u, max rot ratio "
		            "%.4f pos %.4f\n",
		            name, seconds, unchangedInWindow ? 1 : 0, settleUnchanged, f.Stats().holds - holdsAtStart, watch.maxRotRatio,
		            watch.maxPosRatio);
		CHECK(unchangedInWindow);
		if (kind != Dropout::FrozenFlaggedOk) CHECK(settleUnchanged >= 8);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
		if (kind != Dropout::FrozenFlaggedOk) CHECK(f.Stats().holds - holdsAtStart == 1);
		CHECK(f.Stats().absorbedJumps == 0);
	}

	void TestDropouts()
	{
		const double lengths[3] = {0.1, 1.0, 18.0};
		const Dropout kinds[4] = {Dropout::Frozen, Dropout::FrozenFlaggedOk, Dropout::DeadReckoned, Dropout::Garbage};
		const char* names[4] = {"frozen", "frozen-flagged-ok", "dead-reckoned", "garbage"};
		for (double len : lengths)
			for (int k = 0; k < 4; ++k)
				RunDropout(len, kinds[k], names[k]);
	}

	void TestDropoutNoDrift()
	{
		Rig rig(77);
		rig.traj = Traj::Random(rig.rng, 100.0);
		rig.offTrans = {0.02, 0.01, -0.015};
		rig.driftVel = {0.0, 0.0, 0.01 / 60.0};
		Filter f;
		f.Reset();
		const int pre = 90 * 20;
		for (int i = 0; i < pre; ++i)
			f.Step(rig.Make(i));
		const Pose heldDelta = f.Delta();
		for (int i = pre; i < pre + 90 * 18; ++i) {
			Input in = rig.Make(i);
			in.trackerOk = false;
			const StepResult r = f.Step(in);
			CHECK(SameBits(f.Delta(), heldDelta));
			CHECK(OutSane(r.out));
		}
		CHECK(StateSane(f));
	}

	void TestFlyaway()
	{
		auto run = [&](bool inject, double& peakPos, double& peakRot) {
			Rig rig(401);
			rig.traj = Traj::Random(rig.rng, 60.0);
			rig.offTrans = {0.02, 0.0, 0.0};
			Filter f;
			f.Reset();
			peakPos = 0.0;
			peakRot = 0.0;
			const int hit = 90 * 20;
			for (int i = 0; i < 90 * 40; ++i) {
				Input in = rig.Make(i);
				if (inject && i >= hit && i < hit + 3) {
					in.tracker.p = d::Add(in.tracker.p, {0.5, 0.0, 0.0});
					in.tracker.q = d::Normalize(d::Mul(d::Exp({0.0, 45.0 * kDeg, 0.0}), in.tracker.q));
				}
				const StepResult r = f.Step(in);
				if (i < hit - 90) continue;
				peakPos = std::max(peakPos, PosErrMm(r.out, rig.Truth(i)));
				peakRot = std::max(peakRot, RotErrDeg(r.out, rig.Truth(i)));
			}
			return f.Stats().flyawayRejects;
		};
		double basePos, baseRot, hitPos, hitRot;
		run(false, basePos, baseRot);
		const uint32_t rejects = run(true, hitPos, hitRot);
		std::printf("flyaway 500 mm / 45 deg x3: peak error %.2f mm %.3f deg vs %.2f mm %.3f deg without, rejects %u\n", hitPos, hitRot,
		            basePos, baseRot, rejects);
		CHECK(hitPos - basePos < 3.0);
		CHECK(hitRot - baseRot < 0.5);
		CHECK(rejects >= 1);
	}

	struct JumpResult
	{
		double meanPosMm = 0.0;
		double meanRotDeg = 0.0;
		double maxPosMm = 0.0;
		double maxRotDeg = 0.0;
		double recoverSeconds = -1.0;
		uint32_t absorbed = 0;
		double rotRatio = 0.0;
		double posRatio = 0.0;
	};

	JumpResult RunJump(double posMm, double rotDeg, double peakDegPerSec, bool absorb, unsigned seed)
	{
		Rig rig(seed);
		rig.traj = peakDegPerSec > 0.0 ? Traj::Random(rig.rng, peakDegPerSec) : Traj::Still();
		Params prm;
		prm.absorb = absorb;
		Filter f;
		f.Configure(prm);
		f.Reset();
		RateWatch watch;
		watch.boost = prm.recoverGain;
		const int hit = 90 * 30;
		JumpResult res;
		Vec3 axisPos = d::Scale({0.6, 0.2, -0.77}, posMm / 1000.0);
		const Quat jumpRot = d::Exp({0.0, rotDeg * kDeg, 0.0});
		int settled = 0;
		for (int i = 0; i < hit + 90 * 20; ++i) {
			Input in = rig.Make(i);
			if (i >= hit) {
				in.hmd = Offsetted(in.hmd, jumpRot, axisPos);
			}
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			if (i >= hit) {
				const double pe = PosErrMm(r.out, rig.Truth(i));
				const double re = RotErrDeg(r.out, rig.Truth(i));
				if (i < hit + 90 * 2) {
					res.maxPosMm = std::max(res.maxPosMm, pe);
					res.maxRotDeg = std::max(res.maxRotDeg, re);
				}
				if (i >= hit && i < hit + 30) {
					res.meanPosMm += pe / 30.0;
					res.meanRotDeg += re / 30.0;
				}
				if (pe < 5.0 && re < 0.5) {
					if (++settled > 45 && res.recoverSeconds < 0.0) res.recoverSeconds = (i - hit - 45) * kDt;
				}
				else {
					settled = 0;
				}
			}
		}
		res.absorbed = f.Stats().absorbedJumps;
		res.rotRatio = watch.maxRotRatio;
		res.posRatio = watch.maxPosRatio;
		return res;
	}

	void TestHmdJumpsAtRest()
	{
		const double mags[2][2] = {{50.0, 5.0}, {150.0, 20.0}};
		for (const auto& m : mags) {
			int absorbed = 0;
			double worstMean = 0.0, worstRot = 0.0;
			for (unsigned seed = 1; seed <= 8; ++seed) {
				const JumpResult r = RunJump(m[0], m[1], 0.0, true, 500 + seed);
				absorbed += r.absorbed == 1 ? 1 : 0;
				worstMean = std::max(worstMean, r.meanPosMm);
				worstRot = std::max(worstRot, r.meanRotDeg);
			}
			std::printf("HMD jump %.0f mm / %.0f deg at rest: absorbed %d/8, worst mean view error over next 0.33 s %.3f mm %.3f deg\n",
			            m[0], m[1], absorbed, worstMean, worstRot);
			CHECK(absorbed == 8);
			CHECK(worstMean < 1.2);
			CHECK(worstRot < 0.1);
		}
	}

	void TestHmdJumpsMoving()
	{
		const JumpResult base = RunJump(0.0, 0.0, 150.0, false, 611);
		std::printf("moving baseline: mean error first 0.33 s %.2f mm %.3f deg, max over 2 s %.2f mm %.3f deg\n", base.meanPosMm,
		            base.meanRotDeg, base.maxPosMm, base.maxRotDeg);
		const JumpResult a = RunJump(50.0, 5.0, 150.0, false, 611);
		const JumpResult b = RunJump(50.0, 5.0, 150.0, true, 612);
		std::printf("HMD jump 50 mm / 5 deg while moving: no absorb recovery %.2f s, with absorb %.2f s (absorbed %u), cap ratios rot %.3f "
		            "pos %.3f\n",
		            a.recoverSeconds, b.recoverSeconds, b.absorbed, a.rotRatio, a.posRatio);
		CHECK(a.recoverSeconds >= 0.0 && a.recoverSeconds < 6.0);
		CHECK(b.recoverSeconds >= 0.0 && b.recoverSeconds < 6.0);
		CHECK(a.rotRatio <= kRatioLimit);
		CHECK(a.posRatio <= kRatioLimit);
		CHECK(b.rotRatio <= kRatioLimit || b.absorbed > 0);
	}

	void TestRecentre()
	{
		const JumpResult r = RunJump(300.0, 90.0, 0.0, true, 701);
		std::printf("recentre 300 mm / 90 deg at rest: absorbed %u, mean view error %.3f mm %.3f deg\n", r.absorbed, r.meanPosMm,
		            r.meanRotDeg);
		CHECK(r.absorbed == 1);
		CHECK(r.meanPosMm < 1.0 && r.meanRotDeg < 0.1);
		const JumpResult m = RunJump(300.0, 90.0, 150.0, false, 702);
		std::printf("recentre 300 mm / 90 deg while moving, no absorb: recovery %.2f s, cap ratios rot %.3f pos %.3f\n", m.recoverSeconds,
		            m.rotRatio, m.posRatio);
		CHECK(m.rotRatio <= kRatioLimit);
		CHECK(m.posRatio <= kRatioLimit);
	}

	void TestExitRamp()
	{
		Rig rig(801);
		rig.traj = Traj::Random(rig.rng, 80.0);
		rig.offRot = d::Exp({0.0, 1.0 * kDeg, 0.0});
		rig.offTrans = {0.03, 0.0, 0.0};
		Filter f;
		f.Reset();
		int i = 0;
		RateWatch watch;
		for (; i < 90 * 30; ++i) {
			const Input in = rig.Make(i);
			f.Step(in);
			watch.Observe(f, in);
		}
		const double startMm = f.DeltaMm();
		const double startDeg = f.DeltaDeg();
		CHECK(startMm > 1.0);
		f.BeginExit();
		int exitSteps = 0;
		Input in;
		while (!f.ExitDone() && exitSteps < 90 * 60) {
			in = rig.Make(i++);
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			++exitSteps;
			CHECK(OutSane(r.out));
		}
		CHECK(f.ExitDone());
		CHECK(f.Identity());
		std::printf("exit ramp: from %.1f mm %.2f deg to identity in %.2f s, max injected %.1f mm/s %.2f deg/s\n", startMm, startDeg,
		            exitSteps * kDt, watch.maxViewMmPerSec, watch.maxRotDegPerSec);
		CHECK(exitSteps * kDt < 10.0);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
		for (int k = 0; k < 20; ++k) {
			in = rig.Make(i++);
			const StepResult r = f.Step(in);
			CHECK(std::memcmp(&r.out, &in.hmd, sizeof(Pose)) == 0);
		}
	}

	void TestExitRampAtRest()
	{
		Rig rig(811);
		rig.traj = Traj::Still();
		rig.offRot = d::Exp({0.0, 1.0 * kDeg, 0.0});
		rig.offTrans = {0.03, 0.0, 0.0};
		Filter f;
		f.Reset();
		int i = 0;
		RateWatch watch;
		for (; i < 90 * 60; ++i) {
			const Input in = rig.Make(i);
			f.Step(in);
			watch.Observe(f, in);
		}
		const double startMm = f.DeltaMm();
		const double startDeg = f.DeltaDeg();
		f.BeginExit();
		int exitSteps = 0;
		double prevMm = startMm;
		bool monotone = true;
		while (!f.ExitDone() && exitSteps < 90 * 60) {
			const Input in = rig.Make(i++);
			const StepResult r = f.Step(in);
			watch.Observe(f, in);
			CHECK(OutSane(r.out));
			if (f.DeltaMm() > prevMm + 0.05) monotone = false;
			prevMm = f.DeltaMm();
			++exitSteps;
		}
		std::printf(
		    "exit ramp at rest: %.1f mm %.2f deg to identity in %.2f s, max injected %.1f mm/s %.2f deg/s, cap ratios rot %.4f pos %.4f\n",
		    startMm, startDeg, exitSteps * kDt, watch.maxViewMmPerSec, watch.maxRotDegPerSec, watch.maxRotRatio, watch.maxPosRatio);
		CHECK(f.ExitDone() && f.Identity());
		CHECK(monotone);
		CHECK(exitSteps * kDt > 1.0 && exitSteps * kDt < 6.0);
		CHECK(watch.maxRotRatio <= kRatioLimit);
		CHECK(watch.maxPosRatio <= kRatioLimit);
	}

	void TestExitFromIdentity()
	{
		Filter f;
		f.Reset();
		f.BeginExit();
		CHECK(f.ExitDone());
		Rig rig(3);
		rig.traj = Traj::Still();
		const Input in = rig.Make(0);
		const StepResult r = f.Step(in);
		CHECK(std::memcmp(&r.out, &in.hmd, sizeof(Pose)) == 0);
	}

	void TestSignFlips()
	{
		Rig rigA(901);
		Rig rigB(901);
		rigA.traj = Traj::Random(rigA.rng, 100.0);
		rigB.traj = Traj::Random(rigB.rng, 100.0);
		rigA.offTrans = rigB.offTrans = {0.02, 0.01, 0.0};
		Filter fa, fb;
		fa.Reset();
		fb.Reset();
		std::mt19937 coin(5);
		for (int i = 0; i < 90 * 40; ++i) {
			const Input a = rigA.Make(i);
			Input b = rigB.Make(i);
			if (coin() & 1) b.hmd.q = {-b.hmd.q.w, -b.hmd.q.x, -b.hmd.q.y, -b.hmd.q.z};
			if (coin() & 1) b.tracker.q = {-b.tracker.q.w, -b.tracker.q.x, -b.tracker.q.y, -b.tracker.q.z};
			fa.Step(a);
			fb.Step(b);
		}
		const Pose da = fa.Delta(), db = fb.Delta();
		std::printf("sign flips: delta differs by %.3e mm %.3e deg\n", PosErrMm(da, db), RotErrDeg(da, db));
		CHECK(PosErrMm(da, db) < 1.0e-6);
		CHECK(RotErrDeg(da, db) < 1.0e-6);
	}

	void TestOddInputs()
	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double inf = std::numeric_limits<double>::infinity();
		Rig rig(1001);
		rig.traj = Traj::Random(rig.rng, 60.0);
		rig.offTrans = {0.02, 0.0, 0.0};
		Filter f;
		f.Reset();
		int i = 0;
		for (; i < 90 * 15; ++i)
			f.Step(rig.Make(i));
		const double bad[3] = {nan, inf, -inf};
		for (double v : bad) {
			for (int field = 0; field < 7; ++field) {
				Input in = rig.Make(i++);
				double* hmdFields[7] = {&in.hmd.q.w, &in.hmd.q.x, &in.hmd.q.y, &in.hmd.q.z, &in.hmd.p.x, &in.hmd.p.y, &in.hmd.p.z};
				*hmdFields[field] = v;
				const Input snapshot = in;
				const StepResult r = f.Step(in);
				CHECK(StateSane(f));
				CHECK(std::memcmp(&r.out, &snapshot.hmd, sizeof(Pose)) == 0);
				CHECK(r.hold == Hold::BadHmd);
			}
			for (int field = 0; field < 7; ++field) {
				Input in = rig.Make(i++);
				double* trkFields[7] = {&in.tracker.q.w, &in.tracker.q.x, &in.tracker.q.y, &in.tracker.q.z,
				                        &in.tracker.p.x, &in.tracker.p.y, &in.tracker.p.z};
				*trkFields[field] = v;
				const Pose held = f.Delta();
				const StepResult r = f.Step(in);
				CHECK(StateSane(f));
				CHECK(SameBits(f.Delta(), held));
				CHECK(OutSane(r.out));
				CHECK(r.hold == Hold::TrackerUnhealthy);
			}
			{
				Input in = rig.Make(i++);
				in.tb = v;
				const Pose held = f.Delta();
				f.Step(in);
				CHECK(SameBits(f.Delta(), held));
			}
			{
				Input in = rig.Make(i++);
				in.ta = v;
				const Pose held = f.Delta();
				const Input snapshot = in;
				const StepResult r = f.Step(in);
				CHECK(SameBits(f.Delta(), held));
				CHECK(std::memcmp(&r.out, &snapshot.hmd, sizeof(Pose)) == 0);
			}
			for (int k = 0; k < 30; ++k)
				f.Step(rig.Make(i++));
		}

		{
			Input in = rig.Make(i++);
			in.hmd.q = {0.0, 0.0, 0.0, 0.0};
			const Input snapshot = in;
			const StepResult r = f.Step(in);
			CHECK(std::memcmp(&r.out, &snapshot.hmd, sizeof(Pose)) == 0);
			CHECK(StateSane(f));
		}
		{
			Input in = rig.Make(i++);
			in.tracker.q = {0.0, 0.0, 0.0, 0.0};
			const Pose held = f.Delta();
			f.Step(in);
			CHECK(SameBits(f.Delta(), held));
		}
		{
			Input in = rig.Make(i++);
			in.hmd.p = {1.0e6, 0.0, 0.0};
			const Input snapshot = in;
			const StepResult r = f.Step(in);
			CHECK(std::memcmp(&r.out, &snapshot.hmd, sizeof(Pose)) == 0);
		}
		{
			Input in = rig.Make(i++);
			in.tracker.p = {0.0, 1.0e6, 0.0};
			const Pose held = f.Delta();
			f.Step(in);
			CHECK(SameBits(f.Delta(), held));
		}

		for (int k = 0; k < 40; ++k)
			f.Step(rig.Make(i++));
		{
			Input in = rig.Make(i);
			f.Step(in);
			const StepResult dup = f.Step(in);
			CHECK(dup.hold == Hold::BadClock);
			Input older = in;
			older.ta -= 1.0;
			const Pose before2 = f.Delta();
			const StepResult back = f.Step(older);
			CHECK(back.hold == Hold::BadClock);
			CHECK(SameBits(f.Delta(), before2));
			++i;
		}

		{
			const Pose held = f.Delta();
			Input in = rig.Make(i++);
			in.ta += 10.0;
			in.tb += 10.0;
			const StepResult r = f.Step(in);
			CHECK(StateSane(f));
			CHECK(SameBits(f.Delta(), held));
			CHECK(OutSane(r.out));
			CHECK(r.hold == Hold::Seeding);
		}

		{
			const Pose held = f.Delta();
			Input in = rig.Make(i + 5000);
			in.ta = 1.0e9;
			in.tb = 1.0e9;
			f.Step(in);
			CHECK(SameBits(f.Delta(), held));
		}
	}

	void TestLongRunStaysFinite()
	{
		Rig rig(1101);
		rig.traj = Traj::Random(rig.rng, 300.0);
		rig.offRot = d::Exp({0.0, 2.0 * kDeg, 0.0});
		rig.offTrans = {0.03, 0.02, 0.0};
		Filter f;
		f.Reset();
		std::mt19937 chaos(7);
		std::uniform_real_distribution<double> u(0.0, 1.0);
		const double nan = std::numeric_limits<double>::quiet_NaN();
		bool sane = true;
		bool outSane = true;
		double clock = 0.0;
		for (int i = 0; i < 100000; ++i) {
			Input in = rig.Make(i);
			clock += kDt;
			in.ta = kStart + clock;
			in.tb = in.ta;
			const double roll = u(chaos);
			if (roll < 0.002)
				in.trackerOk = false;
			else if (roll < 0.003)
				in.tracker.p.x = nan;
			else if (roll < 0.004)
				in.hmd.q.w = nan;
			else if (roll < 0.005)
				in.tb -= 0.5;
			else if (roll < 0.0055)
				in.ta += 12.0, clock += 12.0;
			else if (roll < 0.006)
				in.tracker.q = {-in.tracker.q.w, -in.tracker.q.x, -in.tracker.q.y, -in.tracker.q.z};
			else if (roll < 0.0065)
				in.hmd.p = {1.0e6, 0.0, 0.0};
			const StepResult r = f.Step(in);
			sane = sane && StateSane(f);
			const bool hmdBad = !d::Usable(in.hmd) || !std::isfinite(in.ta);
			outSane = outSane && (hmdBad || OutSane(r.out));
		}
		std::printf("100k steps: state finite & normalised=%d, outputs finite & normalised=%d, delta %.1f mm %.2f deg\n", sane ? 1 : 0,
		            outSane ? 1 : 0, f.DeltaMm(), f.DeltaDeg());
		CHECK(sane);
		CHECK(outSane);
	}

	void TestDeltaFrozenWhenHeldBitwise()
	{
		Rig rig(1201);
		rig.traj = Traj::Random(rig.rng, 100.0);
		rig.offTrans = {0.02, 0.0, 0.0};
		Filter f;
		f.Reset();
		int i = 0;
		for (; i < 90 * 10; ++i)
			f.Step(rig.Make(i));
		const Pose held = f.Delta();
		for (int k = 0; k < 90 * 5; ++k) {
			Input in = rig.Make(i++);
			in.trackerOk = false;
			f.Step(in);
			CHECK(SameBits(f.Delta(), held));
		}
	}

	void TestConfirmedOrigin()
	{
		Filter filter;
		const Pose mount{d::Exp({0.03, -0.02, 0.03}), {0.02, 0.09, -0.04}};
		const Pose eye{d::Exp({0.01, -0.4, 0.1}), {3.1, 1.7, 2.0}};
		const Pose tracker = Product(eye, mount);
		double t = 1.0;
		Pose raw = eye;
		auto step = [&] {
			t += 0.05;
			return filter.Step({t, raw, t, ImpliedHmd(tracker, mount), true});
		};
		for (int i = 0; i < 10; ++i)
			step();
		for (const Pose& jump :
		     {Pose{d::Exp({0.0, 179.999 * kDeg, 0.0}), {1.9, -1.5, 0.3}}, Pose{d::Exp({0.0, -0.7, 0.1}), {-0.7, 1.5, -0.8}}}) {
			raw = Product(jump, raw);
			const uint32_t generation = filter.Rebases();
			const Pose delta = filter.Delta();
			for (int i = 0; i < 5; ++i) {
				const auto frame = step();
				CHECK(frame.hold == Hold::OriginPending);
				CHECK(filter.Rebases() == generation);
				CHECK(SameBits(delta, filter.Delta()));
				CHECK(Distance(frame.out, eye) < 1e-12);
				CHECK(Turn(frame.out, eye) < 1e-12);
			}
			for (int i = 0; i < 4 && filter.Rebases() == generation; ++i) {
				const auto frame = step();
				CHECK(Distance(frame.out, eye) < 1e-12);
				CHECK(Turn(frame.out, eye) < 1e-12);
			}
			CHECK(filter.Rebases() == generation + 1);
			CHECK(filter.DeltaMm() < 1e-8);
			CHECK(filter.RebaseMm() > 50);
		}
		const Pose before = step().out;
		filter.BeginExit();
		for (int i = 0; i < 10 && !filter.ExitDone(); ++i)
			CHECK(Distance(step().out, before) < 1e-10);
		CHECK(filter.ExitDone());
		CHECK(Distance(step().out, before) < 1e-10);
	}

	void TestTrackerFaultWithOriginHint()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		Pose tracker = eye;
		for (int i = 1; i <= 90; ++i) {
			const double time = i * kDt;
			if (i == 31) tracker.p.x += 5.8;
			const auto frame = filter.Step({time, eye, time, tracker, true, i == 31});
			CHECK(Distance(frame.out, eye) < 1e-12);
			CHECK(filter.Rebases() == 0);
			if (i >= 31) CHECK(frame.hold == Hold::TrackerQuarantine);
		}
	}

	void TestSmoothTrackerExcursion()
	{
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		PairGuard guard;
		Params params;
		CHECK(guard.Observe({1.0, eye, 1.0, eye, true}, params) == PairState::Accept);
		int rejected = 0;
		for (int i = 1; i <= 58; ++i) {
			const double time = 1.0 + i * 0.05;
			Pose tracker = eye;
			tracker.p.x = i * 0.1;
			const auto state = guard.Observe({time, eye, time, tracker, true}, params);
			rejected += state == PairState::TrackerQuarantine;
		}
		CHECK(rejected >= 55);
		CHECK(guard.Rebases() == 0);
	}

	void TestTrackerFaultDuringPendingOrigin()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		Pose raw = eye;
		Pose tracker = eye;
		for (int i = 1; i <= 120; ++i) {
			const double time = i * kDt;
			if (i == 31) raw.p.x += 1.0;
			if (i == 35) tracker.p.x += 5.8;
			if (i == 90) tracker = eye;
			const auto frame = filter.Step({time, raw, time, tracker, true, i == 31});
			CHECK(Distance(frame.out, eye) < 1e-12);
			if (i < 90) CHECK(filter.Rebases() == 0);
			if (i >= 35 && i < 90) CHECK(frame.hold == Hold::TrackerQuarantine);
		}
		CHECK(filter.Rebases() == 1);
	}

	void TestRecordedSlices()
	{
		Filter recenter;
		unsigned confirmed = 0;
		double maxDrift = 0.0, maxExcess = 0.0, maxTurn = 0.0;
		Pose lastOut;
		Pose lastTracker;
		for (unsigned i = 0; i < std::size(fixtures::recenter); ++i) {
			const Input& in = fixtures::recenter[i];
			const auto frame = recenter.Step(in);
			if (i >= fixtures::recenterStart) {
				maxDrift = std::max(maxDrift, recenter.DeltaMm());
				if (frame.flag == Flag::Absorbed) {
					++confirmed;
					const Pose transport = Product(lastOut, Inverse(lastTracker));
					const Pose predicted = Product(transport, in.tracker);
					maxExcess = std::max(maxExcess, Distance(frame.out, predicted));
					maxTurn = std::max(maxTurn, Turn(frame.out, predicted));
				}
				if (i < fixtures::recenterStart + 3) {
					CHECK(!frame.updated);
					CHECK(frame.flag != Flag::Absorbed);
				}
			}
			lastOut = frame.out;
			lastTracker = in.tracker;
		}
		std::printf("recorded recenter: %u confirmations, %.3f mm peak drift, %.3f mm / %.3f deg excess at confirm\n", confirmed, maxDrift,
		            maxExcess * 1000.0, maxTurn / kDeg);
		CHECK(confirmed == 1);
		CHECK(maxDrift < 50);
		CHECK(maxExcess < 0.0000005);
		CHECK(maxTurn < 0.0005 * kDeg);

		Filter excursion;
		unsigned quarantined = 0;
		double maxCorrection = 0.0;
		for (unsigned i = 0; i < std::size(fixtures::excursion); ++i) {
			const Input& in = fixtures::excursion[i];
			const Pose before = excursion.Delta();
			const auto frame = excursion.Step(in);
			if (i >= fixtures::excursionStart && frame.hold == Hold::TrackerQuarantine) {
				++quarantined;
				CHECK(SameBits(before, excursion.Delta()));
				CHECK(!frame.updated);
			}
			if (i == fixtures::excursionStart) CHECK(frame.hold == Hold::TrackerQuarantine);
			if (i >= fixtures::excursionStart) maxCorrection = std::max(maxCorrection, excursion.DeltaMm());
		}
		std::printf("recorded excursion: %u quarantined samples, %.3f mm peak drift, %u rejects\n", quarantined, maxCorrection,
		            excursion.Stats().flyawayRejects);
		CHECK(quarantined >= 10);
		CHECK(excursion.Stats().flyawayRejects == 1);
		CHECK(!excursion.Quarantined());
	}

	void TestMatchedMotionWithChangingLag()
	{
		Filter filter;
		for (int i = 1; i <= 30; ++i) {
			const double time = i * 0.062;
			const double trackerAngle = i == 2 ? 9.0 : (i >= 3 ? 6.0 : 0.0);
			const double referenceAngle = i == 2 ? 11.9 : (i >= 3 ? 3.1 : 0.0);
			const Pose tracker{d::Exp({0.0, trackerAngle * kDeg, 0.0}), {}};
			const Pose reference{d::Exp({0.0, referenceAngle * kDeg, 0.0}), {}};
			const auto frame = filter.Step({time, reference, time, tracker, true});
			CHECK(frame.hold != Hold::OriginPending);
			CHECK(frame.hold != Hold::TrackerQuarantine);
		}
		CHECK(filter.Rebases() == 0);

		Filter fastTurn;
		const Pose leadingHead{d::Exp({0.0, 16.0 * kDeg, 0.0}), {}};
		fastTurn.Step({0.062, leadingHead, 0.062, {}, true});
		const Pose turnedHead{d::Exp({0.0, 32.0 * kDeg, 0.0}), {}};
		const Pose turnedTracker{d::Exp({0.0, 38.0 * kDeg, 0.0}), {}};
		const auto frame = fastTurn.Step({0.124, turnedHead, 0.124, turnedTracker, true});
		CHECK(frame.hold != Hold::TrackerQuarantine);
		CHECK(!fastTurn.Quarantined());
	}

	void TestOriginTimeout()
	{
		Filter filter;
		const Pose eye{{}, {2.0, 1.5, -1.0}};
		for (int i = 1; i <= 12; ++i)
			filter.Step({i * 0.05, eye, i * 0.05, eye, true});
		Pose last = eye;
		for (int i = 13; i < 80; ++i) {
			const double time = i * 0.05;
			const Pose raw{{}, {i % 2 ? 4.0 : 5.0, 1.5, -1.0}};
			const auto frame = filter.Step({time, raw, time, eye, true});
			CHECK(filter.Rebases() == 0);
			CHECK(Distance(last, frame.out) <= frame.capPos + 1e-12);
			last = frame.out;
		}
		CHECK(filter.Bridging());
	}

	void TestUnmatchedHeadJumpExpires()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		const Pose jumped{{}, {2.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		const auto pending = filter.Step({1.05, jumped, 1.12, eye, true});
		CHECK(pending.hold == Hold::OriginPending);
		CHECK(filter.Pending());
		const auto resumed = filter.Step({7.0, jumped, 7.07, eye, true});
		CHECK(!filter.Pending() && !filter.Bridging());
		CHECK(filter.Rebases() == 0);
		CHECK(Distance(resumed.out, jumped) < 1e-12);
	}

	void TestBridgeExpiresWithRepeatedPoseTime()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		const Pose jumped{{}, {2.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		CHECK(filter.Step({1.05, jumped}).hold == Hold::OriginRecovery);
		CHECK(filter.Bridging());
		CHECK(filter.Step({1.05, jumped}).hold == Hold::BadClock);
		filter.AdvanceTime(1.05 + kOriginBridgeSeconds);
		CHECK(!filter.Bridging());
		CHECK(!filter.Pending());
		CHECK(filter.Rebases() == 0);
		CHECK(Distance(filter.Step({4.06, jumped}).out, jumped) < 1e-12);
	}

	void TestTrackerQuarantineKeepsBridgeRateLimit()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		const Pose jumped{{}, {2.0, 1.5, 0.0}};
		const Pose trackerFault{{}, {10.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		const auto held = filter.Step({1.05, jumped});
		const auto recovering = filter.Step({1.06, jumped, 1.06, trackerFault, true});
		CHECK(filter.Quarantined() && filter.Bridging());
		CHECK(filter.Rebases() == 0);
		CHECK(Distance(recovering.out, held.out) <= recovering.capPos + 1e-12);
	}

	void TestFirstPoseAfterTrackingLossConsumesOriginHint()
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		filter.AdvanceTime(61.0);
		double lag = 0.0;
		for (int i = 0; i < 25; ++i) {
			const double time = 61.0 + i * 0.01;
			const Pose moved{{}, {0.3 + i * 0.001, 1.5, 0.0}};
			Input in{time, moved};
			in.originEvent = true;
			in.now = time;
			lag = std::max(lag, Distance(filter.Step(in).out, moved));
		}
		CHECK(lag < 1e-12);
		CHECK(!filter.Bridging() && filter.Rebases() == 0);
	}

	void TestBridgeDeadlineEasesOffsetWhileHeadKeepsMoving(double jumpMetres)
	{
		Filter filter;
		constexpr double dt = 0.01;
		constexpr double speed = 4.0;
		constexpr double turnSpeed = 280.0 * kDeg;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		Pose last = eye;
		double maxStep = 0.0, maxTurn = 0.0, finished = 0.0;
		for (int i = 1; i <= 620; ++i) {
			const double time = 1.0 + dt * i;
			const double motion = dt * std::max(0, i - 299);
			const Pose raw{d::Exp({0.0, 70.0 * kDeg + turnSpeed * motion, 0.0}), {jumpMetres + speed * motion, 1.5, 0.0}};
			const Pose out = filter.Step({time, raw}).out;
			if (i >= 301) {
				maxStep = std::max(maxStep, Distance(last, out));
				maxTurn = std::max(maxTurn, Turn(last, out));
				if (finished == 0.0 && Distance(out, raw) < 1e-9 && Turn(out, raw) < 1e-9) finished = time;
			}
			last = out;
		}
		const double releaseSeconds = finished - (1.01 + kOriginBridgeSeconds);
		std::printf("%.0f m bridge deadline: %.2f ms frames, %.3f mm / %.3f deg largest step, %.3f s to settle after deadline\n",
		            jumpMetres, 1000.0 * dt, 1000.0 * maxStep, maxTurn / kDeg, releaseSeconds);
		CHECK(maxStep <= (speed + std::max(3.0, (jumpMetres + 0.08) / 3.0)) * dt + 1e-9);
		CHECK(maxTurn <= (turnSpeed + 250.0 * kDeg) * dt + 1e-9);
		CHECK(releaseSeconds >= std::min((jumpMetres - 0.05) / 3.0, 3.0) &&
		      releaseSeconds <= std::min((jumpMetres + 0.08) / 3.0, 3.0) + dt + 1e-9);
		CHECK(!filter.Bridging() && !filter.Pending() && filter.Rebases() == 0);
	}

	void TestReleaseFrameBudget(double metres, int skippedFrames, bool secondHint)
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		filter.Step({1.0, eye, 1.0, eye, true});
		Pose last = eye, raw;
		double maxStep = 0.0, maxTurn = 0.0;
		for (int i = 1; i <= 620; ++i) {
			if (i > 311 && i <= 311 + skippedFrames) continue;
			const bool second = secondHint && i >= 315;
			raw = {d::Exp({0.0, (second ? 40.0 : 20.0) * kDeg, 0.0}), {metres + (second ? 0.3 : 0.0), 1.5, 0.0}};
			const double time = 1.0 + 0.01 * i;
			Input input{time, raw};
			input.now = time;
			input.originEvent = i < 25 || (second && i < 340);
			const auto result = filter.Step(input);
			maxStep = std::max(maxStep, Distance(result.out, last));
			maxTurn = std::max(maxTurn, Turn(result.out, last));
			last = result.out;
			if (i >= 602) CHECK(!filter.Bridging());
		}
		std::printf("release %.1f m, %d skipped, second %d: %.3f mm / %.3f deg peak, %.3f m remaining\n", metres, skippedFrames, secondHint,
		            1000.0 * maxStep, maxTurn / kDeg, Distance(last, raw));
		CHECK(maxStep <= kBridgeMetresPerSecond * kBridgeFrameSeconds + 1e-10);
		CHECK(maxTurn <= kBridgeRadiansPerSecond * kBridgeFrameSeconds + 1e-10);
		CHECK(filter.Rebases() == 0 && !filter.Pending() && !filter.Bridging());
		CHECK(Distance(Product(filter.Delta(), raw), last) < 1e-9);
		if (metres < 1.0)
			CHECK(Distance(last, raw) < 1e-9 && Turn(last, raw) < 1e-9);
		else
			CHECK(Distance(last, raw) > 20.0 && Distance(filter.Basis(), {}) < 1e-9);
	}

	void TestWakeNeedsFreshUninterruptedTrackerPairs()
	{
		Filter filter;
		const Pose origin{d::Exp({0.0, 40.0 * kDeg, 0.0}), {0.3, 0.0, -0.1}};
		const Vec3 offset{0.07, 0.01, -0.06};
		Input seed{1.0, {}, 1.0, {}, true};
		seed.trackerOffset = offset;
		seed.now = seed.ta;
		filter.Step(seed);
		for (int i = 0; i < 110; ++i) {
			const double time = 61.0 + 0.01 * i;
			const Pose eye{d::Exp({0.0, i * 0.001, 0.0}), {0.5 + i * 0.001, 0.0, -0.4}};
			Input sample{time, Product(origin, eye), time, eye, true};
			sample.now = time;
			sample.rawOrigin = origin;
			sample.trackerOffset = d::Rotate(filter.Basis().q, d::Rotate(origin.q, offset));
			if (i == 21) sample.hmd.q = {0.0, 0.0, 0.0, 0.0};
			if (i == 40) sample.trackerOk = false;
			if (i >= 41 && i <= 59) sample.tb = 61.4;
			filter.Step(sample);
			if (i < 85) CHECK(filter.Rebases() == 0);
		}
		CHECK(filter.Rebases() == 1);
		CHECK(Distance(filter.Basis(), Inverse(origin)) < 1e-9 && Turn(filter.Basis(), Inverse(origin)) < 1e-9);
	}

	void TestTrackerReturnAfterExpiredHintKeepsBasis(int returnFrame)
	{
		Filter filter;
		for (int i = 0; i < 900; ++i) {
			const double time = 1.0 + i * 0.01;
			Input sample{time, {}, time, {}, i < 3 || i >= returnFrame};
			sample.now = time;
			if (i >= 3) sample.hmd.p.x = 0.5;
			sample.originEvent = i >= 3 && i < 25;
			filter.Step(sample);
		}
		CHECK(filter.Rebases() == 0 && !filter.Pending() && !filter.Bridging());
	}

	void TestLiveMotionWithoutTracker(bool pending)
	{
		Filter filter;
		const Pose eye{{}, {0.0, 1.5, 0.0}};
		for (int i = 0; i < 35; ++i) {
			const double time = 1.0 + i * 0.01;
			filter.Step({time, eye, time, eye, true});
		}
		Pose recentered = eye;
		recentered.p.x += 0.18;
		const auto held = filter.Step({1.35, recentered, 1.35, eye, pending});
		CHECK(held.hold == (pending ? Hold::OriginPending : Hold::OriginRecovery));
		Pose raw = recentered;
		Pose expected = held.out;
		for (int i = 1; i <= 8; ++i) {
			const Pose next = Product(raw, {d::Exp({0.0, 0.02, 0.0}), {0.003, 0.001, 0.0}});
			expected = Product(expected, Product(Inverse(raw), next));
			const Pose out = filter.Step({1.35 + i * 0.01, next}).out;
			CHECK(Distance(out, expected) < 0.003);
			CHECK(Turn(out, expected) < 0.004);
			raw = next;
		}
	}

	void TestExitWithUnspentRelease(bool loseTracking)
	{
		Filter filter;
		Pose last;
		double peakStep = 0.0, peakTurn = 0.0, finished = 0.0;
		for (int i = 0; i < 3500; ++i) {
			const double time = 1.0 + i * 0.01;
			if (i == 308) filter.BeginExit(time);
			if (loseTracking && i == 1150) {
				CHECK(filter.Exiting());
				filter.AdvanceTime(time + 1.0);
				CHECK(filter.ExitDone());
				return;
			}
			Input sample{time, {}, time, {}, i < 3};
			sample.now = time;
			if (i >= 3) sample.hmd = {d::Exp({0.0, 70.0 * kDeg, 0.0}), {90.0 + std::max(0, i - 308) * 0.0002, 0.0, 0.0}};
			const auto out = filter.Step(sample).out;
			peakStep = std::max(peakStep, Distance(last, out));
			peakTurn = std::max(peakTurn, Turn(last, out));
			last = out;
			if (filter.ExitDone()) {
				CHECK(Distance(last, sample.hmd) < 1e-9 && Turn(last, sample.hmd) < 1e-9);
				finished = time;
				break;
			}
		}
		std::printf("90 m release and exit: %.3f mm / %.3f deg largest step, %.3f s from disable to handback\n", peakStep * 1000.0,
		            peakTurn / kDeg, finished - 4.08);
		CHECK(finished > 4.08 + kExitSeconds && finished < 35.0);
		CHECK(peakStep <= 0.0502 + 1e-9 && peakTurn <= kBridgeRadiansPerSecond * kBridgeFrameSeconds + 1e-9);
		CHECK(filter.Rebases() == 0 && !filter.Bridging());
	}

	void TestNegativeTimeSkewAndDeepPoseHistory()
	{
		PoseHistory<int> history;
		for (int i = 0; i < 120; ++i) {
			history.Push(1.0 + i * 0.001, i);
		}
		const auto* match = history.Nearest(1.0 + 0.099);
		CHECK(match != nullptr && match->pose == 99);
		const auto* older = history.Nearest(1.0 + 0.010);
		CHECK(older != nullptr && older->pose == 10);

		const double omega = 100.0 * kDeg;

		Filter pos;
		Params posPrm;
		posPrm.tauLead = 0.0;
		posPrm.settleSeconds = 0.05;
		pos.Configure(posPrm);
		pos.Reset();
		CHECK(std::isnan(pos.LastPairSkewMs()));
		for (int i = 0; i < 40; ++i) {
			const double ta = 10.0 + i * 0.04;
			const double tb = ta - 0.015;
			Input in;
			in.ta = ta;
			in.tb = tb;
			in.trackerOk = true;
			in.hmd = {d::Exp({0.0, omega * ta, 0.0}), {0.0, 1.6, 0.0}};
			in.tracker = {d::Exp({0.0, omega * tb, 0.0}), {0.0, 1.6, 0.0}};
			pos.Step(in);
		}
		CHECK(std::fabs(pos.LastPairSkewMs()) < 1e-6);
		CHECK(pos.InnovationDeg() < 0.1);

		Filter neg;
		Params negPrm;
		negPrm.settleSeconds = 0.05;
		neg.Configure(negPrm);
		neg.Reset();
		CHECK(std::isnan(neg.LastPairSkewMs()));
		for (int i = 0; i < 40; ++i) {
			const double t = 10.0 + i * 0.01;
			Input in;
			in.ta = t - 0.020;
			in.tb = t;
			in.trackerOk = true;
			in.hmd = {d::Exp({0.0, omega * in.ta, 0.0}), {0.0, 1.6, 0.0}};
			in.tracker = {d::Exp({0.0, omega * (in.tb + negPrm.tauLead), 0.0}), {0.0, 1.6, 0.0}};
			neg.Step(in);
		}
		CHECK(std::fabs(neg.LastPairSkewMs()) < 1e-6);
		CHECK(neg.InnovationDeg() < 0.1);
	}

	void TestQuestProVirtualDesktopNegativeSkewNoisy250Hz()
	{
		Rig rig(1337);
		rig.traj = Traj::Random(rig.rng, 180.0);
		rig.trkPos = 0.0005;
		rig.trkRot = 0.06 * kDeg;
		Filter f;
		f.Reset();
		double t = kStart;
		double maxInnMm = 0.0, maxInnDeg = 0.0;
		double sumPosErrMm = 0.0, sumRotErrDeg = 0.0;
		double badSince = INFINITY;
		int evalCount = 0, recoveringFrames = 0, lockDrops = 0;
		constexpr int kSamples = 250 * 60;
		for (int i = 0; i < kSamples; ++i) {
			t += (i % 2 == 0) ? 0.002 : 0.006;
			const double skew = -0.0145 + 0.0095 * std::sin(0.7 * (t - kStart));
			Input in;
			in.ta = t + skew;
			in.tb = t;
			in.now = t;
			in.trackerOk = true;
			const Pose truth = rig.traj.At(in.ta);
			in.hmd = rig.Jitter(truth, rig.hmdPos, rig.hmdRot);
			in.tracker = rig.Jitter(rig.traj.At(in.tb + rig.lead), rig.trkPos, rig.trkRot);
			const StepResult r = f.Step(in);
			CHECK(OutSane(r.out));
			if (t - kStart < 1.0) continue;
			CHECK(std::fabs(f.LastPairSkewMs()) < 1e-3);
			const double innMm = f.InnovationMm();
			const double innDeg = f.InnovationDeg();
			maxInnMm = std::max(maxInnMm, innMm);
			maxInnDeg = std::max(maxInnDeg, innDeg);
			sumPosErrMm += PosErrMm(r.out, truth);
			sumRotErrDeg += RotErrDeg(r.out, truth);
			++evalCount;
			if (r.recovering) ++recoveringFrames;
			const bool bad = innMm > 12.0 || innDeg > 1.2 || f.Recovering();
			if (bad) {
				if (!std::isfinite(badSince)) badSince = t;
				if (t - badSince >= 0.30) {
					++lockDrops;
					badSince = INFINITY;
				}
			}
			else {
				badSince = INFINITY;
			}
		}
		const double meanPosMm = sumPosErrMm / evalCount;
		const double meanRotDeg = sumRotErrDeg / evalCount;
		std::printf("VD negative skew 250 Hz noisy turns: max inn %.2f mm / %.3f deg, mean err %.2f mm / %.3f deg, drops %d\n", maxInnMm,
		            maxInnDeg, meanPosMm, meanRotDeg, lockDrops);
		CHECK(maxInnMm < 12.0);
		CHECK(maxInnDeg < 1.2);
		CHECK(recoveringFrames == 0);
		CHECK(lockDrops == 0);
		CHECK(meanPosMm < 3.0);
		CHECK(meanRotDeg < 0.3);
	}

	void TestWirelessHmdTrailingTrackerBeyondPairSkew()
	{
		{
			Rig rig(1401);
			rig.traj = Traj::Random(rig.rng, 120.0);
			rig.offRot = d::Exp({0.0, 1.5 * kDeg, 0.0});
			rig.offTrans = {0.020, -0.010, 0.015};
			rig.lead = 0.0;
			Filter f;
			Params prm;
			prm.tauLead = 0.0;
			f.Configure(prm);
			f.Reset();
			int pairSkewAfterWarmup = 0, updates = 0;
			double tailPosMm = 0.0, tailRotDeg = 0.0;
			constexpr int kSteps = 90 * 60;
			for (int i = 0; i < kSteps; ++i) {
				const double now = kStart + i * kDt;
				const double ta = now - 0.059;
				const double tb = now - 0.010;
				Input in;
				in.now = now;
				in.ta = ta;
				in.tb = tb;
				in.trackerOk = true;
				in.hmd = rig.Jitter(Offsetted(rig.traj.At(ta), rig.offRot, rig.offTrans), rig.hmdPos, rig.hmdRot);
				in.tracker = rig.Jitter(rig.traj.At(tb), rig.trkPos, rig.trkRot);
				const StepResult r = f.Step(in);
				CHECK(OutSane(r.out));
				if (r.updated) ++updates;
				if (i >= 10 && r.hold == Hold::PairSkew) ++pairSkewAfterWarmup;
				if (i >= 10 && r.hold == Hold::None) CHECK(std::fabs(f.LastPairSkewMs()) <= 12.0);
				if (i >= kSteps - 270) {
					const Pose truth = rig.traj.At(ta);
					tailPosMm += PosErrMm(r.out, truth) / 270.0;
					tailRotDeg += RotErrDeg(r.out, truth) / 270.0;
				}
			}
			std::printf("wireless trailing tracker (-49 ms skew): %d updates, tail err %.2f mm / %.3f deg\n", updates, tailPosMm,
			            tailRotDeg);
			CHECK(pairSkewAfterWarmup == 0);
			CHECK(updates > 90 * 50);
			CHECK(tailPosMm < 2.0);
			CHECK(tailRotDeg < 0.2);
		}
		{
			Rig rig(1402);
			rig.traj = Traj::Random(rig.rng, 90.0);
			rig.offTrans = {0.018, 0.0, -0.012};
			rig.lead = 0.0;
			Filter f;
			Params prm;
			prm.tauLead = 0.0;
			f.Configure(prm);
			f.Reset();
			int pairSkewAfterWarmup = 0, updates = 0;
			constexpr double kHmdDt = 1.0 / 72.0;
			constexpr double kTrkDt = 1.0 / 240.0;
			double nextTrk = kStart - 0.010;
			Pose latestTrk = rig.traj.At(nextTrk);
			double latestTb = nextTrk;
			for (int i = 0; i < 72 * 15; ++i) {
				const double now = kStart + i * kHmdDt;
				const double ta = now - 0.059;
				while (nextTrk <= now - 0.010 + 1e-9) {
					latestTrk = rig.traj.At(nextTrk);
					latestTb = nextTrk;
					f.PushTracker(latestTb, latestTrk);
					nextTrk += kTrkDt;
				}
				Input in;
				in.now = now;
				in.ta = ta;
				in.tb = latestTb;
				in.trackerOk = true;
				in.hmd = Offsetted(rig.traj.At(ta), rig.offRot, rig.offTrans);
				in.tracker = latestTrk;
				const StepResult r = f.Step(in);
				if (r.updated) ++updates;
				if (i >= 10 && r.hold == Hold::PairSkew) ++pairSkewAfterWarmup;
			}
			CHECK(pairSkewAfterWarmup == 0);
			CHECK(updates > 72 * 10);
		}
		{
			Filter f;
			const Pose eye{{}, {0.1, 1.6, -0.2}};
			const Pose jump{d::Exp({0.0, 20.0 * kDeg, 0.0}), {0.25, -0.05, 0.1}};
			for (int i = 0; i < 120; ++i) {
				const double now = 10.0 + i * kDt;
				const double ta = now - 0.059;
				const double tb = now - 0.010;
				const Pose raw = i >= 30 ? Product(jump, eye) : eye;
				Input in{ta, raw, tb, eye, true};
				in.now = now;
				f.Step(in);
			}
			CHECK(f.Rebases() == 1);
			CHECK(f.DeltaMm() < 1.0);
		}
	}

	void TestSafetyExitUpdatesLastOutput()
	{
		Filter f;
		const Pose eye{{}, {0.2, 1.6, -0.3}};
		for (int i = 0; i < 20; ++i) {
			const double t = 1.0 + i * kDt;
			Input in{t, eye, t, eye, true};
			in.now = t;
			f.Step(in);
		}
		const Pose bigOffset{d::Exp({0.0, 45.0 * kDeg, 0.0}), {0.8, 0.0, 0.0}};
		f.BeginSafetyExit(bigOffset, 1.0 + 19 * kDt);
		CHECK(f.SafetyExiting());
		CHECK(f.HaveOutput());
		Pose prev = f.LastOutput();
		double maxStepMm = 0.0, maxStepDeg = 0.0;
		for (int i = 20; i < 2000 && !f.ExitDone(); ++i) {
			const double t = 1.0 + i * kDt;
			Input in{t, eye, t, eye, false};
			in.now = t;
			const StepResult r = f.Step(in);
			maxStepMm = std::max(maxStepMm, PosErrMm(prev, r.out));
			maxStepDeg = std::max(maxStepDeg, RotErrDeg(prev, r.out));
			if (!f.ExitDone()) {
				CHECK(f.HaveOutput());
				CHECK(Distance(f.LastOutput(), r.out) < 1e-12);
				CHECK(Turn(f.LastOutput(), r.out) < 1e-12);
			}
			prev = r.out;
		}
		CHECK(f.ExitDone());
		CHECK(!f.SafetyExiting());
		CHECK(maxStepMm <= 1.2);
		CHECK(maxStepDeg <= 0.2);
	}

	void TestBidirectionalCausalSkewCompensation()
	{
		const double omega = 180.0 * kDeg;
		const Vec3 vel{0.35, -0.10, 0.25};
		auto linearPose = [&](double t) -> Pose {
			const double s = t - 10.0;
			return {d::Exp({0.0, omega * s, 0.0}), {0.2 + vel.x * s, 1.6 + vel.y * s, -0.3 + vel.z * s}};
		};

		for (double skewSec : {-0.012, -0.020, 0.015}) {
			for (double tauLead : {0.0, 0.004}) {
				Filter f;
				Params prm;
				prm.tauLead = tauLead;
				prm.settleSeconds = 0.05;
				f.Configure(prm);
				f.Reset();
				double maxInnDeg = 0.0, maxInnMm = 0.0;
				for (int i = 0; i < 120; ++i) {
					const double now = 10.0 + i * kDt;
					const double ta = skewSec < 0.0 ? now + skewSec : now;
					const double tb = skewSec < 0.0 ? now : now - skewSec;
					Input in;
					in.now = now;
					in.ta = ta;
					in.tb = tb;
					in.trackerOk = true;
					in.hmd = linearPose(ta);
					in.tracker = linearPose(tb + tauLead);
					const StepResult r = f.Step(in);
					CHECK(OutSane(r.out));
					if (i >= 25) {
						maxInnDeg = std::max(maxInnDeg, f.InnovationDeg());
						maxInnMm = std::max(maxInnMm, f.InnovationMm());
						CHECK(std::fabs(f.LastPairSkewMs()) < 1e-6);
					}
				}
				CHECK(maxInnDeg < 0.05);
				CHECK(maxInnMm < 0.2);
			}
		}

		for (double skewSec : {-0.020, 0.015}) {
			Filter unbracketed;
			Params prm;
			prm.tauLead = 0.004;
			prm.settleSeconds = 0.05;
			unbracketed.Configure(prm);
			unbracketed.Reset();
			for (int i = 0; i < 40; ++i) {
				const double now = 10.0 + i * 0.060;
				const double ta = skewSec < 0.0 ? now + skewSec : now;
				const double tb = skewSec < 0.0 ? now : now - skewSec;
				Input in;
				in.now = now;
				in.ta = ta;
				in.tb = tb;
				in.trackerOk = true;
				in.hmd = linearPose(ta);
				in.tracker = linearPose(tb + prm.tauLead);
				unbracketed.Step(in);
			}
			CHECK(std::fabs(unbracketed.LastPairSkewMs() - skewSec * 1000.0) < 1e-6);
			CHECK(unbracketed.InnovationDeg() < 0.1);
			CHECK(unbracketed.InnovationMm() < 0.5);
		}

		{
			Filter f;
			const Pose origin1{d::Exp({0.0, 15.0 * kDeg, 0.0}), {0.18, 0.0, -0.05}};
			const Pose origin2{d::Exp({0.0, 28.0 * kDeg, 0.0}), {0.30, -0.04, 0.12}};
			for (int i = 0; i < 80; ++i) {
				const double now = 10.0 + i * kDt;
				const double ta = now - 0.015;
				const double tb = now;
				const Pose truth = linearPose(ta);
				const Pose rawOrigin = i < 25 ? Pose{} : (i == 25 ? origin1 : origin2);
				Input in;
				in.now = now;
				in.ta = ta;
				in.tb = tb;
				in.trackerOk = true;
				in.rawOrigin = rawOrigin;
				in.hmd = Product(rawOrigin, truth);
				in.tracker = linearPose(tb + f.Parameters().tauLead);
				f.Step(in);
				CHECK(!f.Quarantined());
			}
			CHECK(f.Rebases() == 1);
			CHECK(Distance(f.Basis(), Inverse(origin2)) < 0.002);
			CHECK(Turn(f.Basis(), Inverse(origin2)) < 0.1 * kDeg);
		}
	}
}

static bool VerifyReturningMount()
{
	namespace hl = spacecal::headlock;
	using Result = hl::MountVerification::Result;
	hl::MountVerification verification;
	verification.Begin(0.0, false);
	Result shortGap = Result::Checking;
	for (int i = 0; i <= 30; ++i)
		shortGap = verification.Observe(i * 0.01, {}, {}, true);

	verification.Begin(0.0, true);
	Result still = Result::Checking;
	for (int i = 0; i <= 130; ++i)
		still = verification.Observe(i * 0.01, {}, {}, true);

	verification.Begin(0.0, true);
	Result drift = Result::Checking;
	Result slip = Result::Checking;
	hl::MountVerification shifted;
	shifted.Begin(0.0, true);
	const hl::Pose world{{}, {0.14, 0.01, -0.02}};
	const hl::Pose mount{{}, {0.1, 0.0, 0.0}};
	for (int i = 0; i < 70; ++i) {
		const hl::Pose head{hl::detail::Exp({0.0, 0.03 * i, 0.015 * i}), {}};
		if (drift == Result::Checking) drift = verification.Observe(i * 0.01, head, hl::Product(world, head), false);
		if (slip == Result::Checking) slip = shifted.Observe(i * 0.01, head, hl::Product(head, mount), false);
	}
	return shortGap == Result::Verified && still == Result::Expired && drift == Result::Verified && slip == Result::Suspect;
}

int main()
{
	if (!VerifyReturningMount()) {
		std::printf("FAIL warm tracker return evidence\n");
		return 1;
	}

	TestImpliedHmd();
	TestRestJitter();
	TestConvergesAndRate();
	TestRandomisedRateCap();
	TestRateCapWithSlowAndStallingTracker();
	TestCorrectionTurnsAboutTheEye();
	TestDropouts();
	TestDropoutNoDrift();
	TestFlyaway();
	TestHmdJumpsAtRest();
	TestHmdJumpsMoving();
	TestRecentre();
	TestConfirmedOrigin();
	TestTrackerFaultWithOriginHint();
	TestSmoothTrackerExcursion();
	TestTrackerFaultDuringPendingOrigin();
	TestRecordedSlices();
	TestMatchedMotionWithChangingLag();
	TestOriginTimeout();
	TestUnmatchedHeadJumpExpires();
	TestBridgeExpiresWithRepeatedPoseTime();
	TestTrackerQuarantineKeepsBridgeRateLimit();
	TestFirstPoseAfterTrackingLossConsumesOriginHint();
	TestBridgeDeadlineEasesOffsetWhileHeadKeepsMoving(2.0);
	TestBridgeDeadlineEasesOffsetWhileHeadKeepsMoving(12.0);
	TestReleaseFrameBudget(0.5, 0, true);
	TestReleaseFrameBudget(0.5, 18, false);
	TestReleaseFrameBudget(40.0, 23, false);
	TestWakeNeedsFreshUninterruptedTrackerPairs();
	TestTrackerReturnAfterExpiredHintKeepsBasis(308);
	TestTrackerReturnAfterExpiredHintKeepsBasis(800);
	TestLiveMotionWithoutTracker(false);
	TestLiveMotionWithoutTracker(true);
	TestExitWithUnspentRelease(false);
	TestExitWithUnspentRelease(true);
	TestExitRamp();
	TestExitRampAtRest();
	TestExitFromIdentity();
	TestSignFlips();
	TestOddInputs();
	TestLongRunStaysFinite();
	TestDeltaFrozenWhenHeldBitwise();
	TestNegativeTimeSkewAndDeepPoseHistory();
	TestQuestProVirtualDesktopNegativeSkewNoisy250Hz();
	TestWirelessHmdTrailingTrackerBeyondPairSkew();
	TestSafetyExitUpdatesLastOutput();
	TestBidirectionalCausalSkewCompensation();
	if (failures == 0) std::printf("headlock filter tests passed\n");
	return failures == 0 ? 0 : 1;
}
