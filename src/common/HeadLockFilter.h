#pragma once

#include <cmath>
#include <cstdint>

namespace spacecal::headlock {

	inline constexpr double kPi = 3.14159265358979323846;
	inline constexpr double kDeg = kPi / 180.0;
	inline constexpr double kMaskFullRate = 0.5236;
	inline constexpr double kMaxCoordinate = 1.0e5;
	inline constexpr double kMinQuatNorm = 1.0e-6;
	inline constexpr double kMinStep = 1.0e-3;
	inline constexpr double kGapSeconds = 0.25;
	inline constexpr double kJumpWindowSeconds = 0.15;
	inline constexpr double kLongGapSeconds = 5.0;
	inline constexpr double kMaxStepSeconds = 0.05;
	inline constexpr double kRefGain = 0.25;
	inline constexpr int kRing = 6;

	struct Vec3
	{
		double x = 0.0, y = 0.0, z = 0.0;
	};

	struct Quat
	{
		double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
	};

	struct Pose
	{
		Quat q;
		Vec3 p;
	};

	namespace detail {

		inline Vec3 Add(const Vec3& a, const Vec3& b)
		{
			return {a.x + b.x, a.y + b.y, a.z + b.z};
		}

		inline Vec3 Sub(const Vec3& a, const Vec3& b)
		{
			return {a.x - b.x, a.y - b.y, a.z - b.z};
		}

		inline Vec3 Scale(const Vec3& a, double s)
		{
			return {a.x * s, a.y * s, a.z * s};
		}

		inline double Dot(const Vec3& a, const Vec3& b)
		{
			return a.x * b.x + a.y * b.y + a.z * b.z;
		}

		inline double Norm(const Vec3& a)
		{
			return std::sqrt(Dot(a, a));
		}

		inline Vec3 Cross(const Vec3& a, const Vec3& b)
		{
			return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
		}

		inline Vec3 Limit(const Vec3& v, double maxNorm)
		{
			const double n = Norm(v);
			if (n > maxNorm && n > 0.0) return Scale(v, maxNorm / n);
			return v;
		}

		inline Quat Mul(const Quat& a, const Quat& b)
		{
			return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
			        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
		}

		inline Quat Conj(const Quat& a)
		{
			return {a.w, -a.x, -a.y, -a.z};
		}

		inline Quat Normalize(const Quat& a)
		{
			const double n = std::sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
			return {a.w / n, a.x / n, a.y / n, a.z / n};
		}

		inline Vec3 Rotate(const Quat& q, const Vec3& v)
		{
			const Vec3 u{q.x, q.y, q.z};
			const Vec3 t = Scale(Cross(u, v), 2.0);
			return Add(Add(v, Scale(t, q.w)), Cross(u, t));
		}

		inline Quat Exp(const Vec3& v)
		{
			const double th = Norm(v);
			if (th < 1.0e-12) return Normalize({1.0, 0.5 * v.x, 0.5 * v.y, 0.5 * v.z});
			const double s = std::sin(0.5 * th) / th;
			return {std::cos(0.5 * th), v.x * s, v.y * s, v.z * s};
		}

		inline Vec3 Log(Quat q)
		{
			if (q.w < 0.0) q = {-q.w, -q.x, -q.y, -q.z};
			const Vec3 u{q.x, q.y, q.z};
			const double s = Norm(u);
			if (s < 1.0e-12) return Scale(u, 2.0);
			return Scale(u, 2.0 * std::atan2(s, q.w) / s);
		}

		inline double Angle(const Quat& q)
		{
			const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
			return 2.0 * std::atan2(s, std::fabs(q.w));
		}

		inline bool Finite(const Vec3& v)
		{
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		inline bool Finite(const Quat& q)
		{
			return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
		}

		inline bool Usable(const Pose& pose)
		{
			if (!Finite(pose.q) || !Finite(pose.p)) return false;
			if (std::fabs(pose.p.x) > kMaxCoordinate || std::fabs(pose.p.y) > kMaxCoordinate || std::fabs(pose.p.z) > kMaxCoordinate)
				return false;
			const double n = std::sqrt(pose.q.w * pose.q.w + pose.q.x * pose.q.x + pose.q.y * pose.q.y + pose.q.z * pose.q.z);
			return n > kMinQuatNorm && std::isfinite(n);
		}

		inline double Min(double a, double b)
		{
			return a < b ? a : b;
		}

		inline double Max(double a, double b)
		{
			return a > b ? a : b;
		}

	}

	inline Pose ImpliedHmd(const Pose& tracker, const Pose& mount)
	{
		Pose out;
		out.q = detail::Normalize(detail::Mul(tracker.q, detail::Conj(mount.q)));
		out.p = detail::Sub(tracker.p, detail::Rotate(out.q, mount.p));
		return out;
	}

	struct Params
	{
		double tauRot = 3.0;
		double tauPos = 3.0;
		double omega0 = 25.0 * kDeg;
		double alpha0 = 400.0 * kDeg;
		double slewRot = 1.5 * kDeg;
		double slewPos = 0.015;
		double maskGain = 5.0;
		double tauLead = 0.004;
		double pivotTau = 20.0;
		double flyPos = 0.10;
		double flyRot = 10.0 * kDeg;
		double jumpPos = 0.05;
		double jumpRot = 5.0 * kDeg;
		double jumpGate = 60.0 * kDeg;
		bool absorb = true;
		double settleSeconds = 0.1;
		double recoverPos = 0.03;
		double recoverRot = 3.0 * kDeg;
		double recoverAfterSeconds = 0.5;
		double recoverGain = 2.0;
		double recoverTau = 1.0;
		double recoverExitPos = 0.003;
		double recoverExitRot = 0.3 * kDeg;
	};

	enum class Flag : uint8_t
	{
		None = 0,
		Absorbed = 1,
		TrackerStep = 2,
		Ambiguous = 3,
		Flyaway = 4
	};

	enum class Hold : uint8_t
	{
		None = 0,
		BadHmd,
		BadClock,
		TrackerUnhealthy,
		TrackerNotNew,
		Seeding
	};

	struct Input
	{
		double ta = 0.0;
		Pose hmd;
		double tb = 0.0;
		Pose tracker;
		bool trackerOk = false;
	};

	struct StepResult
	{
		Pose out;
		Flag flag = Flag::None;
		Hold hold = Hold::None;
		bool updated = false;
		bool recovering = false;
		double capRot = 0.0;
		double capPos = 0.0;
	};

	struct Counters
	{
		uint32_t holds = 0;
		uint32_t flyawayRejects = 0;
		uint32_t absorbedJumps = 0;
		uint32_t trackerSteps = 0;
	};

	class Filter
	{
	public:
		void Configure(const Params& params) { prm_ = params; }

		const Params& Parameters() const { return prm_; }

		void Reset()
		{
			rot_ = Quat{};
			trans_ = Vec3{};
			identity_ = true;
			exiting_ = false;
			exitDone_ = false;
			pivot_ = Vec3{};
			haveTime_ = false;
			ringCount_ = 0;
			ringHead_ = 0;
			lastTrackerOk_ = true;
			lastFlyaway_ = false;
			recovering_ = false;
			counters_ = Counters{};
			ClearHistory();
		}

		void BeginExit()
		{
			if (identity_) {
				exiting_ = false;
				exitDone_ = true;
				return;
			}
			exiting_ = true;
			exitDone_ = false;
			haveExitTime_ = false;
		}

		void RestartTracking() { ClearHistory(); }

		void CancelExit()
		{
			exiting_ = false;
			exitDone_ = false;
			ClearHistory();
		}

		bool Exiting() const { return exiting_; }
		bool ExitDone() const { return exitDone_; }
		bool Identity() const { return identity_; }
		bool TrackerHeld() const { return !lastTrackerOk_; }
		bool Settling() const { return !(count_ >= 3 && settleAcc_ >= prm_.settleSeconds); }
		bool Recovering() const { return recovering_; }
		const Counters& Stats() const { return counters_; }
		double InnovationMm() const { return innT_ * 1000.0; }
		double InnovationDeg() const { return innR_ / kDeg; }

		Pose Delta() const { return {rot_, trans_}; }

		double DeltaMm() const { return detail::Norm(CentreOffset()) * 1000.0; }

		double DeltaDeg() const { return detail::Angle(rot_) / kDeg; }

		StepResult Step(const Input& in)
		{
			StepResult r;
			r.out = in.hmd;
			if (!detail::Usable(in.hmd) || !std::isfinite(in.ta)) {
				r.hold = Hold::BadHmd;
				return r;
			}
			const Quat qa = detail::Normalize(in.hmd.q);
			const Vec3& pa = in.hmd.p;
			if (exitDone_) return r;
			if (haveTime_ && in.ta <= timeCentre_) {
				r.hold = Hold::BadClock;
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}
			const double frameDt = haveTime_ ? detail::Min(in.ta - timeCentre_, kMaxStepSeconds) : 0.0;
			UpdatePivot(in.ta, pa);
			const double wideA = WideSpeed(qa, in.ta);
			PushRing(qa, in.ta);
			if (exiting_) return StepExit(in, qa, pa, wideA, frameDt, r);

			const bool trackerOk = in.trackerOk && detail::Usable(in.tracker) && std::isfinite(in.tb);
			if (!trackerOk) {
				if (lastTrackerOk_) ++counters_.holds;
				lastTrackerOk_ = false;
				ClearHistory();
				r.hold = Hold::TrackerUnhealthy;
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}
			lastTrackerOk_ = true;

			const Quat qb = detail::Normalize(in.tracker.q);
			const Vec3& pb = in.tracker.p;
			if (count_ > 0) {
				const double sinceUse = in.ta - timeUse_;
				const double dtb = in.tb - timeTracker_;
				if (sinceUse > kGapSeconds || dtb > kGapSeconds || (dtb < -kGapSeconds && sinceUse > kGapSeconds)) {
					ClearHistory();
				}
				else if (dtb < kMinStep || sinceUse < kMinStep) {
					r.hold = Hold::TrackerNotNew;
					r.out = Apply(qa, pa, in.hmd);
					return r;
				}
			}

			const double dtu = count_ > 0 ? in.ta - timeUse_ : 0.0;
			const double dtb = count_ > 0 ? in.tb - timeTracker_ : 0.0;
			Push(a_, {qa, pa});
			Push(b_, {qb, pb});
			timeUse_ = in.ta;
			timeTracker_ = in.tb;
			if (count_ < 3) ++count_;
			if (count_ < 2) {
				settleAcc_ = 0.0;
				r.hold = Hold::Seeding;
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}
			settleAcc_ += dtu;

			const Vec3 wb = detail::Scale(detail::Log(detail::Mul(b_[0].q, detail::Conj(b_[1].q))), 1.0 / dtb);
			const Vec3 vb = detail::Scale(detail::Sub(b_[0].p, b_[1].p), 1.0 / dtb);
			const double wmag = detail::Norm(wb);
			const double alpha = haveW_ ? detail::Norm(detail::Sub(wb, wPrev_)) / dtb : 0.0;
			wPrev_ = wb;
			haveW_ = true;

			if (count_ < 3 || settleAcc_ < prm_.settleSeconds) {
				r.hold = Hold::Seeding;
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}

			const double age = in.ta - in.tb;
			const double clampedAge = age < 0.0 ? 0.0 : (age > 0.05 ? 0.05 : age);
			const double shift = clampedAge - prm_.tauLead;
			const Quat qbAl = detail::Mul(detail::Exp(detail::Scale(wb, shift)), qb);
			const Vec3 pbAl = detail::Add(pb, detail::Scale(vb, shift));
			const Quat ri = detail::Mul(qbAl, detail::Conj(qa));
			const Vec3 ti = detail::Sub(detail::Sub(pbAl, pivot_), detail::Rotate(ri, detail::Sub(pa, pivot_)));

			double nA = 0.0, nB = 0.0;
			{
				const Vec3 ppa = detail::Add(detail::Sub(a_[0].p, detail::Scale(a_[1].p, 2.0)), a_[2].p);
				const Vec3 ppb = detail::Add(detail::Sub(b_[0].p, detail::Scale(b_[1].p, 2.0)), b_[2].p);
				const Vec3 r1 = detail::Log(detail::Mul(a_[0].q, detail::Conj(a_[1].q)));
				const Vec3 r0 = detail::Log(detail::Mul(a_[1].q, detail::Conj(a_[2].q)));
				const Vec3 s1 = detail::Log(detail::Mul(b_[0].q, detail::Conj(b_[1].q)));
				const Vec3 s0 = detail::Log(detail::Mul(b_[1].q, detail::Conj(b_[2].q)));
				nA = detail::Max(detail::Norm(ppa) / 0.02, detail::Norm(detail::Sub(r1, r0)) / 0.0349);
				nB = detail::Max(detail::Norm(ppb) / 0.02, detail::Norm(detail::Sub(s1, s0)) / 0.0349);
			}

			Vec3 innR = detail::Log(detail::Mul(ri, detail::Conj(rot_)));
			Vec3 innT = detail::Sub(ti, CentreOffset());

			bool update = true;
			Flag flag = Flag::None;
			bool refUpdate = true;
			if (!haveRef_) {
				refR_ = ri;
				refT_ = ti;
				haveRef_ = true;
				refUpdate = false;
			}
			else if (dtu < kJumpWindowSeconds && wmag < prm_.jumpGate) {
				const Vec3 dR = detail::Log(detail::Mul(ri, detail::Conj(refR_)));
				const Vec3 dT = detail::Sub(ti, refT_);
				if (detail::Norm(dT) > prm_.jumpPos || detail::Norm(dR) > prm_.jumpRot) {
					if (nA > 2.0 * nB && nB < 1.5 && prm_.absorb) {
						Compose(detail::Exp(dR), dT, pivot_);
						innR = detail::Log(detail::Mul(ri, detail::Conj(rot_)));
						innT = detail::Sub(ti, CentreOffset());
						flag = Flag::Absorbed;
						++counters_.absorbedJumps;
						refR_ = ri;
						refT_ = ti;
						refUpdate = false;
					}
					else if (nB > 2.0 * nA && nA < 1.5) {
						update = false;
						flag = Flag::TrackerStep;
						++counters_.trackerSteps;
						refUpdate = false;
					}
					else {
						update = wmag < 1.0;
						flag = Flag::Ambiguous;
					}
				}
			}

			if (refUpdate) {
				refR_ = detail::Mul(detail::Exp(detail::Scale(detail::Log(detail::Mul(ri, detail::Conj(refR_))), kRefGain)), refR_);
				refT_ = detail::Add(refT_, detail::Scale(detail::Sub(ti, refT_), kRefGain));
			}

			const double errT = detail::Norm(innT);
			const double errR = detail::Norm(innR);
			innT_ = errT;
			innR_ = errR;
			bool flyaway = false;
			if ((errT > prm_.flyPos || errR > prm_.flyRot) && flag != Flag::Absorbed && nB > 3.0) {
				update = false;
				flag = Flag::Flyaway;
				flyaway = true;
			}
			if (flyaway && !lastFlyaway_) ++counters_.flyawayRejects;
			lastFlyaway_ = flyaway;

			r.flag = flag;
			if (update) {
				if (!recovering_) {
					const bool big = errT > prm_.recoverPos || errR > prm_.recoverRot;
					bigSeconds_ = big ? bigSeconds_ + dtu : 0.0;
					if (bigSeconds_ >= prm_.recoverAfterSeconds) recovering_ = true;
				}
				else if (errT < prm_.recoverExitPos && errR < prm_.recoverExitRot) {
					recovering_ = false;
					bigSeconds_ = 0.0;
				}
				const bool recovering = recovering_;
				double wg = 1.0 / (1.0 + (wmag / prm_.omega0) * (wmag / prm_.omega0));
				wg *= 1.0 / (1.0 + (alpha / prm_.alpha0) * (alpha / prm_.alpha0));
				double tauR = prm_.tauRot, tauP = prm_.tauPos, boost = 1.0;
				if (recovering) {
					wg = 1.0;
					tauR = tauP = prm_.recoverTau;
					boost = detail::Min(prm_.recoverGain, detail::Max(1.0, detail::Max(errT / prm_.recoverPos, errR / prm_.recoverRot)));
				}
				const double ar = wg / (1.0 + tauR / dtu);
				const double ap = wg / (1.0 + tauP / dtu);
				const double mask = 1.0 + (prm_.maskGain - 1.0) * detail::Min(1.0, detail::Min(wmag, wideA) / kMaskFullRate);
				const double capDt = detail::Min(dtu, frameDt);
				const double capR = prm_.slewRot * mask * boost * capDt;
				const double capP = prm_.slewPos * mask * boost * capDt;
				const Vec3 sr = detail::Limit(detail::Scale(innR, ar), capR);
				const Vec3 sp = detail::Limit(detail::Scale(innT, ap), capP);
				Compose(detail::Exp(sr), sp, pa);
				r.updated = true;
				r.recovering = recovering;
				r.capRot = capR;
				r.capPos = capP;
			}
			else if (!recovering_) {
				bigSeconds_ = 0.0;
			}
			r.out = Apply(qa, pa, in.hmd);
			return r;
		}

		Vec3 Pivot() const { return pivot_; }

	private:
		Vec3 CentreOffset() const { return detail::Add(trans_, detail::Sub(detail::Rotate(rot_, pivot_), pivot_)); }

		double WideSpeed(const Quat& q, double t) const
		{
			if (ringCount_ == 0) return 0.0;
			const int oldest = (ringHead_ + kRing - ringCount_) % kRing;
			const double span = t - ringT_[oldest];
			if (span <= 0.0) return 0.0;
			return detail::Norm(detail::Log(detail::Mul(q, detail::Conj(ringQ_[oldest])))) / span;
		}

		void PushRing(const Quat& q, double t)
		{
			if (ringCount_ > 0 && t - ringT_[(ringHead_ + kRing - 1) % kRing] > kGapSeconds) ringCount_ = 0;
			ringQ_[ringHead_] = q;
			ringT_[ringHead_] = t;
			ringHead_ = (ringHead_ + 1) % kRing;
			if (ringCount_ < kRing) ++ringCount_;
		}

		void ClearHistory()
		{
			count_ = 0;
			settleAcc_ = 0.0;
			bigSeconds_ = 0.0;
			haveW_ = false;
			haveRef_ = false;
			wPrev_ = Vec3{};
			innT_ = 0.0;
			innR_ = 0.0;
		}

		static void Push(Pose (&history)[3], const Pose& pose)
		{
			history[2] = history[1];
			history[1] = history[0];
			history[0] = pose;
		}

		void UpdatePivot(double ta, const Vec3& pa)
		{
			if (!haveTime_ || ta - timeCentre_ > kLongGapSeconds) {
				pivot_ = pa;
				ClearHistory();
			}
			else {
				const double dt = ta - timeCentre_;
				const double ca = 1.0 / (1.0 + prm_.pivotTau / dt);
				pivot_ = detail::Add(pivot_, detail::Scale(detail::Sub(pa, pivot_), ca));
			}
			haveTime_ = true;
			timeCentre_ = ta;
		}

		void Compose(const Quat& turn, const Vec3& shift, const Vec3& centre)
		{
			const Quat next = detail::Normalize(detail::Mul(turn, rot_));
			const Vec3 moved = detail::Add(trans_, detail::Sub(detail::Rotate(rot_, centre), detail::Rotate(next, centre)));
			const Vec3 candidate = detail::Add(moved, shift);
			if (!detail::Finite(next) || !detail::Finite(candidate)) return;
			rot_ = next;
			trans_ = candidate;
			identity_ = false;
		}

		Pose Apply(const Quat& qa, const Vec3& pa, const Pose& raw) const
		{
			if (identity_) return raw;
			Pose out;
			out.q = detail::Normalize(detail::Mul(rot_, qa));
			out.p = detail::Add(detail::Rotate(rot_, pa), trans_);
			return out;
		}

		StepResult StepExit(const Input& in, const Quat& qa, const Vec3& pa, double wideA, double frameDt, StepResult r)
		{
			if (!haveExitTime_) {
				haveExitTime_ = true;
				r.hold = Hold::Seeding;
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}
			const double mask = 1.0 + (prm_.maskGain - 1.0) * detail::Min(1.0, wideA / kMaskFullRate);
			const double capR = prm_.slewRot * mask * frameDt;
			const double capP = prm_.slewPos * mask * frameDt;
			const Vec3 innR = detail::Log(detail::Conj(rot_));
			const Vec3 innT = detail::Scale(CentreOffset(), -1.0);
			Compose(detail::Exp(detail::Limit(innR, capR)), detail::Limit(innT, capP), pa);
			r.updated = true;
			r.capRot = capR;
			r.capPos = capP;
			if (detail::Norm(detail::Log(detail::Conj(rot_))) < 1.0e-9 && detail::Norm(CentreOffset()) < 1.0e-9) {
				rot_ = Quat{};
				trans_ = Vec3{};
				identity_ = true;
				exiting_ = false;
				exitDone_ = true;
			}
			r.out = Apply(qa, pa, in.hmd);
			return r;
		}

		Params prm_;
		Quat rot_;
		Vec3 trans_;
		Vec3 pivot_;
		bool identity_ = true;
		bool exiting_ = false;
		bool exitDone_ = false;
		bool haveTime_ = false;
		bool haveExitTime_ = false;
		bool lastTrackerOk_ = true;
		bool lastFlyaway_ = false;
		bool haveW_ = false;
		bool haveRef_ = false;
		bool recovering_ = false;
		int count_ = 0;
		double timeCentre_ = 0.0;
		double timeUse_ = 0.0;
		double timeTracker_ = 0.0;
		double settleAcc_ = 0.0;
		double bigSeconds_ = 0.0;
		double innT_ = 0.0;
		double innR_ = 0.0;
		Quat refR_;
		Quat ringQ_[kRing];
		double ringT_[kRing] = {};
		int ringCount_ = 0;
		int ringHead_ = 0;
		Vec3 refT_;
		Vec3 wPrev_;
		Pose a_[3];
		Pose b_[3];
		Counters counters_;
	};

}
