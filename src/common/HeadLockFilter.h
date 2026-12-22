#pragma once

#include "LatencyEstimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace spacecal::headlock {

	inline constexpr double kPi = 3.14159265358979323846;
	inline constexpr double kDeg = kPi / 180.0;
	inline constexpr double kMaskFullRate = 0.5236;
	inline constexpr double kMaxCoordinate = 1.0e5;
	inline constexpr double kMinQuatNorm = 1.0e-6;
	inline constexpr double kMinStep = 1.0e-3;
	inline constexpr double kGapSeconds = 0.25;
	inline constexpr double kMotionWindowSeconds = 0.15;
	inline constexpr double kAnchorMotionMetres = 0.025;
	inline constexpr double kAnchorMotionRadians = 5.0 * kDeg;
	inline constexpr double kPairAgeSeconds = 0.10;
	inline constexpr double kPairSkewSeconds = 0.025;
	inline constexpr double kMaxPoseLatencySeconds = latency::kMaxPoseLatencySeconds;
	inline constexpr double kMaxPosePredictionSeconds = 0.10;
	inline constexpr double kMaxUnalignedSkew = kMaxPoseLatencySeconds + kMaxPosePredictionSeconds + kPairAgeSeconds;
	inline constexpr double kMaxLatencyEstimateSeconds = latency::kMaxLagEstimateSeconds;
	inline constexpr double kLongGapSeconds = 5.0;
	inline constexpr double kMaxStepSeconds = 0.05;
	inline constexpr double kVelocityFilterTauSeconds = 0.016;
	inline constexpr double kOriginHintSeconds = 0.25;
	inline constexpr double kOriginPendingSeconds = 2.5;
	inline constexpr double kOriginBridgeSeconds = 3.0;
	inline constexpr double kBridgeReleaseMaxSeconds = 3.0;
	inline constexpr double kBridgeMetresPerSecond = 3.0;
	inline constexpr double kBridgeRadiansPerSecond = 250.0 * kDeg;
	inline constexpr double kBridgeFrameSeconds = 1.0 / 60.0;
	inline constexpr double kExitSeconds = 8.0;
	inline constexpr double kMaxOutputMetres = 0.250;
	inline constexpr double kMaxOutputRadians = 30.0 * kDeg;
	inline constexpr double kExitReleaseMetresPerSecond = 0.060;
	inline constexpr double kExitReleaseRadiansPerSecond = 10.0 * kDeg;
	inline constexpr int kRing = 6;

	inline bool ValidPoseOffset(double seconds)
	{
		return seconds >= -kMaxPoseLatencySeconds && seconds <= kMaxPosePredictionSeconds;
	}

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

	template <typename T> class PoseHistory
	{
	public:
		struct Entry
		{
			double time = 0.0;
			T pose{};
		};

		void Clear() { count_ = 0; }

		void Push(double time, const T& pose)
		{
			if (count_ > 0 && time <= entries_[(next_ + entries_.size() - 1) % entries_.size()].time) return;
			entries_[next_] = {time, pose};
			next_ = (next_ + 1) % entries_.size();
			if (count_ < entries_.size()) ++count_;
		}

		const Entry* Nearest(double time, double minimum = -INFINITY, double limit = kPairSkewSeconds) const
		{
			double skew = limit;
			const Entry* nearest = nullptr;
			for (std::size_t i = 0; i < count_; ++i) {
				const Entry& entry = entries_[(next_ + entries_.size() - 1 - i) % entries_.size()];
				const double distance = std::fabs(entry.time - time);
				if (entry.time >= minimum && distance <= skew) {
					nearest = &entry;
					skew = distance;
				}
				if (entry.time <= time) break;
			}
			return nearest;
		}

		const Entry* LatestBefore(double time, double minimum) const
		{
			for (std::size_t i = 0; i < count_; ++i) {
				const Entry& entry = entries_[(next_ + entries_.size() - 1 - i) % entries_.size()];
				if (entry.time < minimum) return nullptr;
				if (entry.time <= time) return &entry;
			}
			return nullptr;
		}

		std::size_t Count() const { return count_; }

		bool Interpolate(double time, T& out, double& upperTime, double maxGap = kGapSeconds, double maxPosJump = INFINITY,
		                 double maxRotJump = INFINITY) const
		{
			if (count_ == 0) return false;
			const Entry* hi = nullptr;
			const Entry* lo = nullptr;
			for (std::size_t i = 0; i < count_; ++i) {
				const Entry& entry = entries_[(next_ + entries_.size() - 1 - i) % entries_.size()];
				if (entry.time >= time) {
					hi = &entry;
				}
				else {
					lo = &entry;
					break;
				}
			}
			if (!hi) return false;
			if (hi->time == time) {
				out = hi->pose;
				upperTime = hi->time;
				return true;
			}
			if (!lo) return false;
			const double dt = hi->time - lo->time;
			if (dt > maxGap) return false;
			if (std::isfinite(maxPosJump) && detail::Norm(detail::Sub(hi->pose.p, lo->pose.p)) > maxPosJump) return false;
			if (std::isfinite(maxRotJump) && detail::Angle(detail::Mul(hi->pose.q, detail::Conj(lo->pose.q))) > maxRotJump) return false;
			upperTime = hi->time;
			if (dt <= kMinStep) {
				out = hi->pose;
				return true;
			}
			const double u = (time - lo->time) / dt;
			out.p = detail::Add(lo->pose.p, detail::Scale(detail::Sub(hi->pose.p, lo->pose.p), u));
			out.q = detail::Normalize(
			    detail::Mul(detail::Exp(detail::Scale(detail::Log(detail::Mul(hi->pose.q, detail::Conj(lo->pose.q))), u)), lo->pose.q));
			return true;
		}

		bool CentralBodyVelocity(double time, double halfWindow, latency::Vec3Traits::Value& omega) const
		{
			T a, b;
			double ua = 0.0, ub = 0.0;
			if (!Interpolate(time - halfWindow, a, ua, kGapSeconds, 0.25, 30.0 * kDeg) ||
			    !Interpolate(time + halfWindow, b, ub, kGapSeconds, 0.25, 30.0 * kDeg))
				return false;
			const Vec3 dq = detail::Log(detail::Mul(detail::Conj(a.q), b.q));
			if (detail::Norm(dq) > 30.0 * kDeg) return false;
			const double invSpan = 0.5 / halfWindow;
			omega = {dq.x * invSpan, dq.y * invSpan, dq.z * invSpan};
			return latency::Vec3Traits::Finite(omega);
		}

		bool MatchesRecent(const T& target, double refTime, double minAge, double maxAge, const T& xform, double posTol,
		                   double rotTol) const
		{
			auto matchPose = [&](const Vec3& p, const Quat& q) {
				return detail::Norm(detail::Sub(target.p, p)) <= posTol && detail::Angle(detail::Mul(target.q, detail::Conj(q))) <= rotTol;
			};
			auto clamp = [](double v, double lo, double hi) {
				return v < lo ? lo : (v > hi ? hi : v);
			};
			for (std::size_t i = 0; i < count_; ++i) {
				const Entry& entry = entries_[(next_ + entries_.size() - 1 - i) % entries_.size()];
				const double age = refTime - entry.time;
				if (age > maxAge) break;
				const Quat q1 = detail::Normalize(detail::Mul(xform.q, entry.pose.q));
				const Vec3 p1 = detail::Add(xform.p, detail::Rotate(xform.q, entry.pose.p));
				if (age >= minAge && matchPose(p1, q1)) return true;
				if (i + 1 >= count_) continue;
				const Entry& older = entries_[(next_ + entries_.size() - 2 - i) % entries_.size()];
				const double olderAge = refTime - older.time;
				if (olderAge < minAge) continue;
				const double dt = entry.time - older.time;
				if (dt < kMinStep || dt > kMotionWindowSeconds) continue;
				if (detail::Norm(detail::Sub(entry.pose.p, older.pose.p)) > detail::Max(0.15, 4.0 * dt) ||
				    detail::Angle(detail::Mul(entry.pose.q, detail::Conj(older.pose.q))) > detail::Max(25.0 * kDeg, 1000.0 * kDeg * dt))
					continue;
				const double uMin = clamp((refTime - maxAge - older.time) / dt, 0.0, 1.0);
				const double uMax = clamp((refTime - minAge - older.time) / dt, 0.0, 1.0);
				if (uMin > uMax) continue;
				const Quat q0 = detail::Normalize(detail::Mul(xform.q, older.pose.q));
				const Vec3 p0 = detail::Add(xform.p, detail::Rotate(xform.q, older.pose.p));
				const Vec3 dp = detail::Sub(p1, p0);
				const Vec3 w = detail::Log(detail::Mul(q1, detail::Conj(q0)));
				const double dp2 = detail::Dot(dp, dp);
				const double w2 = detail::Dot(w, w);
				const double uPos = dp2 > 1.0e-12 ? clamp(detail::Dot(detail::Sub(target.p, p0), dp) / dp2, uMin, uMax) : uMin;
				const double uRot =
				    w2 > 1.0e-12 ? clamp(detail::Dot(detail::Log(detail::Mul(target.q, detail::Conj(q0))), w) / w2, uMin, uMax) : uMin;
				const double candidates[3] = {uRot, uPos, 0.5 * (uRot + uPos)};
				for (double u : candidates) {
					const Vec3 pu = detail::Add(p0, detail::Scale(dp, u));
					const Quat qu = detail::Normalize(detail::Mul(detail::Exp(detail::Scale(w, u)), q0));
					if (matchPose(pu, qu)) return true;
				}
			}
			return false;
		}

		double RecentPeakOmega(double refTime, double window) const
		{
			double peak = 0.0;
			for (std::size_t i = 0; i + 1 < count_; ++i) {
				const Entry& hi = entries_[(next_ + entries_.size() - 1 - i) % entries_.size()];
				const Entry& lo = entries_[(next_ + entries_.size() - 2 - i) % entries_.size()];
				if (refTime - hi.time > window) break;
				const double dt = hi.time - lo.time;
				if (dt < kMinStep || dt > kMotionWindowSeconds) continue;
				const double ang = detail::Angle(detail::Mul(hi.pose.q, detail::Conj(lo.pose.q)));
				if (ang > 30.0 * kDeg) continue;
				peak = detail::Max(peak, ang / dt);
			}
			return peak;
		}

	private:
		std::array<Entry, 256> entries_;
		std::size_t next_ = 0, count_ = 0;
	};

	inline Pose Product(const Pose& a, const Pose& b)
	{
		return {detail::Normalize(detail::Mul(a.q, b.q)), detail::Add(a.p, detail::Rotate(a.q, b.p))};
	}

	inline Pose Inverse(const Pose& pose)
	{
		const Quat q = detail::Conj(pose.q);
		return {q, detail::Rotate(q, detail::Scale(pose.p, -1.0))};
	}

	inline double Distance(const Pose& a, const Pose& b)
	{
		return detail::Norm(detail::Sub(a.p, b.p));
	}
	inline double Turn(const Pose& a, const Pose& b)
	{
		return detail::Angle(detail::Mul(a.q, detail::Conj(b.q)));
	}

	inline bool OriginDiscontinuous(const Pose& a, const Pose& b)
	{
		return Distance(a, b) > 0.050 || Turn(a, b) > 5.0 * kDeg;
	}

	inline bool OriginPairAgrees(const Pose& head, const Pose& expected)
	{
		return Distance(head, expected) <= 0.020 && Turn(head, expected) <= 2.0 * kDeg;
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
		double flyPos = 0.10;
		double flyRot = 10.0 * kDeg;
		double jumpPos = 0.05;
		double jumpRot = 5.0 * kDeg;
		double jumpGate = 60.0 * kDeg;
		bool absorb = true;
		bool verifyReturns = false;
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
		Seeding,
		OriginPending,
		TrackerQuarantine,
		OriginRecovery,
		PairSkew,
		VerifyingReturn,
		MountUnverified,
		OriginUnverified
	};

	struct Input
	{
		double ta = 0.0;
		Pose hmd;
		double tb = 0.0;
		Pose tracker;
		bool trackerOk = false;
		bool originEvent = false;
		bool originPlausible = true;
		double calibratedPos = kMaxCoordinate;
		double calibratedRot = kPi;
		double now = NAN;
		Pose rawOrigin{};
		Vec3 trackerOffset{};
	};

	enum class PairState : uint8_t
	{
		Accept,
		Duplicate,
		OriginPending,
		OriginConfirmed,
		OriginTimeout,
		TrackerQuarantine
	};

	struct PairGuardState
	{
		Pose basis, trustedHead, relation, candidate, lastTracker, motionHead, motionRelation, pendingTracker;
		double lastA = 0.0, lastB = 0.0;
		double pendingSince = 0.0, candidateSince = 0.0, recoverySince = 0.0, pendingTrackerTime = 0.0;
		uint32_t rebases = 0;
		unsigned candidateCount = 0, recoveryCount = 0;
		bool havePair = false, pending = false, quarantined = false, pendingTrackerRejected = false;
	};

	class PairGuard
	{
	public:
		bool Pending() const { return pending_; }
		bool Quarantined() const { return quarantined_; }
		const Pose& Basis() const { return basis_; }
		uint32_t Rebases() const { return rebases_; }
		bool TrackerSeen(double time) const { return havePair_ && time - lastB_ < kMinStep; }
		double NextReferenceTime() const { return havePair_ ? lastA_ + kMinStep : -INFINITY; }

		PairGuardState Checkpoint() const
		{
			return {
			    basis_,          trustedHead_,    relation_,      candidate_,    lastTracker_,    motionHead_,    motionRelation_,
			    pendingTracker_, lastA_,          lastB_,         pendingSince_, candidateSince_, recoverySince_, pendingTrackerTime_,
			    rebases_,        candidateCount_, recoveryCount_, havePair_,     pending_,        quarantined_,   pendingTrackerRejected_};
		}

		void Restore(const PairGuardState& state)
		{
			basis_ = state.basis;
			trustedHead_ = state.trustedHead;
			relation_ = state.relation;
			candidate_ = state.candidate;
			lastTracker_ = state.lastTracker;
			motionHead_ = state.motionHead;
			motionRelation_ = state.motionRelation;
			pendingTracker_ = state.pendingTracker;
			lastA_ = state.lastA;
			lastB_ = state.lastB;
			pendingSince_ = state.pendingSince;
			candidateSince_ = state.candidateSince;
			recoverySince_ = state.recoverySince;
			pendingTrackerTime_ = state.pendingTrackerTime;
			rebases_ = state.rebases;
			candidateCount_ = state.candidateCount;
			recoveryCount_ = state.recoveryCount;
			havePair_ = state.havePair;
			pending_ = state.pending;
			quarantined_ = state.quarantined;
			pendingTrackerRejected_ = state.pendingTrackerRejected;
		}

		void SetBasis(const Pose& basis)
		{
			basis_ = basis;
			Reseed();
		}

		void ConfirmBasis(const Pose& basis)
		{
			SetBasis(basis);
			++rebases_;
		}

		void QuarantineTracker()
		{
			havePair_ = quarantined_ = true;
			pending_ = false;
			Interrupt();
		}

		bool Expire(double time)
		{
			if (!pending_ || time - pendingSince_ < kOriginPendingSeconds) return false;
			pending_ = false;
			candidateCount_ = 0;
			return true;
		}

		void Interrupt()
		{
			recoveryCount_ = 0;
			if (pending_) candidateCount_ = 0;
		}

		Pose Predict(const Pose& tracker) const { return Product(relation_, tracker); }
		const Pose& Relation() const { return relation_; }

		void VerifyReturn(const Input& pair)
		{
			quarantined_ = false;
			recoveryCount_ = 0;
			Trust(Product(basis_, pair.hmd), pair.tracker, true);
		}

		PairState Observe(const Input& in, const Params& params, bool confirmBasis = true)
		{
			if (havePair_ && (in.ta - lastA_ < kMinStep || in.tb - lastB_ < kMinStep)) return PairState::Duplicate;
			const double dt = in.tb - lastB_;
			const Pose previousTracker = lastTracker_;
			lastTracker_ = in.tracker;
			lastA_ = in.ta;
			lastB_ = in.tb;
			const Pose head = Product(basis_, in.hmd);
			if (!havePair_) {
				havePair_ = true;
				Trust(head, in.tracker, true);
				return PairState::Accept;
			}

			const Pose expected = Predict(in.tracker);
			const double unmatchedPos = Distance(head, expected);
			const double unmatchedRot = Turn(head, expected);
			const bool originSize = unmatchedPos > params.jumpPos || unmatchedRot > params.jumpRot;
			const bool shortStep = dt <= kMotionWindowSeconds;
			const bool continuous = dt <= kPairAgeSeconds;
			const double posLimit = detail::Max(0.060, 3.0 * dt);
			const double rotLimit = detail::Max(8.0 * kDeg, 250.0 * kDeg * dt);
			const bool calibratedStep = in.calibratedPos > 0.75 * posLimit || in.calibratedRot > 0.75 * rotLimit;
			const double trackPos = Distance(expected, trustedHead_);
			const double trackRot = Turn(expected, trustedHead_);
			const double headPos = Distance(head, trustedHead_);
			const double headRot = Turn(head, trustedHead_);
			const bool trackerStep = ((unmatchedPos > posLimit && trackPos > posLimit && trackPos > 1.5 * headPos) ||
			                          (unmatchedRot > rotLimit && trackRot > rotLimit && trackRot > 1.5 * headRot));
			const bool longTrackerStep = !shortStep && trackPos > 0.5 && trackPos > 2.0 * headPos && headRot < 0.5;
			const Vec3 anchored = detail::Add(motionRelation_.p, detail::Rotate(motionRelation_.q, in.tracker.p));
			const double cumulativeError = detail::Norm(detail::Sub(anchored, head.p));
			const bool trackerDiverged = continuous && trackPos > 1.5 * headPos && cumulativeError > 0.080 && in.calibratedPos > 0.080 &&
			                             Distance(head, motionHead_) < kAnchorMotionMetres &&
			                             Turn(head, motionHead_) < kAnchorMotionRadians;
			if (quarantined_ || (!pending_ && (longTrackerStep || (trackerStep && calibratedStep) || trackerDiverged))) {
				if (!quarantined_ && trackerDiverged) {
					trustedHead_ = motionHead_;
					relation_ = motionRelation_;
					quarantined_ = true;
					return PairState::TrackerQuarantine;
				}
				quarantined_ = true;
				const bool calibratedRecovery = in.calibratedPos <= 0.060 && in.calibratedRot <= 8.0 * kDeg;
				if ((unmatchedPos > 0.080 || unmatchedRot > 12.0 * kDeg) && !calibratedRecovery) {
					recoveryCount_ = 0;
					return PairState::TrackerQuarantine;
				}
				if (!shortStep) recoveryCount_ = 0;
				if (recoveryCount_++ == 0) recoverySince_ = in.ta;
				if (in.ta - recoverySince_ < 0.100) return PairState::TrackerQuarantine;
				quarantined_ = false;
				recoveryCount_ = 0;
				Trust(head, in.tracker, true);
				return PairState::Accept;
			}

			const bool headStep =
			    (headPos > params.jumpPos && headPos > 1.5 * trackPos) || (headRot > params.jumpRot && headRot > 1.5 * trackRot);
			if (pending_ || (params.absorb && originSize && headStep && (in.originPlausible || in.originEvent))) {
				const bool alreadyPending = pending_;
				if (!pending_) {
					pending_ = true;
					pendingSince_ = in.ta;
					pendingTracker_ = previousTracker;
					pendingTrackerTime_ = in.tb - dt;
					pendingTrackerRejected_ = false;
				}
				if (Expire(in.ta)) return PairState::OriginTimeout;
				const double trackerDt = in.tb - pendingTrackerTime_;
				const double motionDt = detail::Min(trackerDt, kMotionWindowSeconds);
				const double move = Distance(pendingTracker_, in.tracker);
				const double turn = Turn(pendingTracker_, in.tracker);
				const bool grossStep = move > 0.5 || turn > 45.0 * kDeg;
				const bool latch = pendingTrackerRejected_ || in.originEvent || grossStep;
				const bool trackerFault =
				    (shortStep || pendingTrackerRejected_) && (latch || (alreadyPending && calibratedStep)) &&
				    (move > detail::Max(0.060, 3.0 * motionDt) || turn > detail::Max(8.0 * kDeg, 250.0 * kDeg * motionDt));
				pendingTrackerRejected_ = trackerFault && latch;
				if (!pendingTrackerRejected_) {
					pendingTracker_ = in.tracker;
					pendingTrackerTime_ = in.tb;
				}
				if (trackerFault) {
					Interrupt();
					return PairState::TrackerQuarantine;
				}
				const Pose candidate = Product(expected, Inverse(head));
				if (!shortStep || candidateCount_ == 0 || Distance(Product(candidate_, head), expected) > 0.020 ||
				    Turn(candidate, candidate_) > 2.0 * kDeg) {
					candidate_ = candidate;
					candidateCount_ = 0;
					candidateSince_ = in.ta;
				}
				if (++candidateCount_ < 3 || in.ta - candidateSince_ < 0.250) return PairState::OriginPending;
				pending_ = false;
				candidateCount_ = 0;
				if ((in.originPlausible || in.originEvent) &&
				    (unmatchedPos > 0.5 * params.jumpPos || unmatchedRot > 0.5 * params.jumpRot)) {
					if (confirmBasis) {
						basis_ = Product(candidate, basis_);
						++rebases_;
						Trust(expected, in.tracker, true);
					}
					return PairState::OriginConfirmed;
				}
				Trust(head, in.tracker);
				return PairState::Accept;
			}
			Trust(head, in.tracker, !continuous);
			return PairState::Accept;
		}

		void Reseed()
		{
			havePair_ = pending_ = quarantined_ = false;
			candidateCount_ = recoveryCount_ = 0;
		}

	private:
		void Trust(const Pose& head, const Pose& tracker, bool resetMotion = false)
		{
			trustedHead_ = head;
			relation_ = Product(head, Inverse(tracker));
			if (resetMotion || Distance(head, motionHead_) >= kAnchorMotionMetres || Turn(head, motionHead_) >= kAnchorMotionRadians) {
				motionHead_ = head;
				motionRelation_ = relation_;
			}
		}

		Pose basis_, trustedHead_, relation_, candidate_, lastTracker_, motionHead_, motionRelation_, pendingTracker_;
		double lastA_ = 0.0, lastB_ = 0.0;
		double pendingSince_ = 0.0, candidateSince_ = 0.0, recoverySince_ = 0.0;
		double pendingTrackerTime_ = 0.0;
		uint32_t rebases_ = 0;
		unsigned candidateCount_ = 0, recoveryCount_ = 0;
		bool havePair_ = false, pending_ = false, quarantined_ = false;
		bool pendingTrackerRejected_ = false;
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

	class MountVerification
	{
	public:
		enum class Result
		{
			Checking,
			Verified,
			Suspect,
			Expired
		};

		void Begin(double time, bool requireMotion)
		{
			*this = {};
			start_ = time;
			requireMotion_ = requireMotion;
		}

		bool Active() const { return std::isfinite(start_); }
		bool Expired() const { return evidence_ >= 1.25; }

		Result Observe(double time, const Pose& head, const Pose& impliedHead, bool close, double pairSkewSeconds = 0.0,
		               double calibratedPos = INFINITY, double calibratedRot = INFINITY)
		{
			if (Expired()) return Result::Expired;
			auto setAnchor = [&] {
				headAnchor_ = head;
				trackerAnchor_ = impliedHead;
				anchorCalPos_ = calibratedPos;
				anchorCalRot_ = calibratedRot;
				cleanSince_ = time;
				matchedMotion_ = false;
				suspectSince_ = INFINITY;
				anchorSpeed_ = 0.0;
				anchorOmega_ = 0.0;
				needAnchorVel_ = true;
			};
			if (!std::isfinite(previous_) || time - previous_ > kMotionWindowSeconds) {
				setAnchor();
				prevHead_ = head;
			}
			const double dt = std::isfinite(previous_) ? time - previous_ : 0.0;
			double posTol = 0.015;
			double rotTol = 2.0 * kDeg;
			if (dt >= kMinStep && dt <= kMotionWindowSeconds) {
				const double skew = std::isfinite(pairSkewSeconds) ? std::fabs(pairSkewSeconds) : 0.0;
				const double effSkew = detail::Min(skew + 0.015, kPairSkewSeconds);
				const double headSpeed = Distance(prevHead_, head) / dt;
				const double headOmega = Turn(prevHead_, head) / dt;
				if (needAnchorVel_) {
					anchorSpeed_ = headSpeed;
					anchorOmega_ = headOmega;
					needAnchorVel_ = false;
				}
				posTol += detail::Min(0.025, (headSpeed + anchorSpeed_) * effSkew);
				rotTol += detail::Min(4.0 * kDeg, (headOmega + anchorOmega_) * effSkew);
			}
			prevHead_ = head;
			previous_ = time;
			if (!matchedMotion_ && convergeReanchors_ < 4 && evidence_ <= 0.95 && std::isfinite(calibratedPos) &&
			    std::isfinite(calibratedRot) && std::isfinite(anchorCalPos_) && std::isfinite(anchorCalRot_)) {
				const bool anchorUnconverged = anchorCalPos_ > 0.015 || anchorCalRot_ > 2.0 * kDeg;
				const bool convergingPos = anchorCalPos_ > 0.015 && calibratedPos + 0.010 < anchorCalPos_ &&
				                           (calibratedPos < 0.75 * anchorCalPos_ || calibratedPos < 0.015);
				const bool convergingRot = anchorCalRot_ > 2.0 * kDeg && calibratedRot + 1.5 * kDeg < anchorCalRot_ &&
				                           (calibratedRot < 0.75 * anchorCalRot_ || calibratedRot < 2.0 * kDeg);
				const bool settledNow = anchorUnconverged && calibratedPos < 0.015 && calibratedRot < 2.0 * kDeg;
				if ((settledNow || convergingPos || convergingRot) && calibratedPos <= anchorCalPos_ + 0.002 &&
				    calibratedRot <= anchorCalRot_ + 0.5 * kDeg) {
					setAnchor();
					++convergeReanchors_;
					return Result::Checking;
				}
			}
			const Pose headMotion = Product(Inverse(headAnchor_), head);
			const Pose trackerMotion = Product(Inverse(trackerAnchor_), impliedHead);
			const bool moved = Distance(headMotion, {}) >= 0.025 || Turn(headMotion, {}) >= 8.0 * kDeg;
			const bool agrees = Distance(headMotion, trackerMotion) < posTol && Turn(headMotion, trackerMotion) < rotTol;
			if (moved) evidence_ += detail::Min(dt, kMotionWindowSeconds);
			if (moved && agrees) matchedMotion_ = true;
			if (moved && !agrees) {
				if (!std::isfinite(suspectSince_)) suspectSince_ = time;
				cleanSince_ = time;
				matchedMotion_ = false;
				if (!reanchored_ && evidence_ <= 0.85 && time - suspectSince_ >= 0.15) {
					setAnchor();
					reanchored_ = true;
					return Result::Checking;
				}
				if (time - suspectSince_ >= 0.20) {
					if (std::isfinite(calibratedPos) && calibratedPos > kMaxOutputMetres) {
						setAnchor();
						evidence_ = 0.0;
						reanchored_ = false;
						return Result::Checking;
					}
					if (convergeReanchors_ < 4 && evidence_ <= 0.95 && std::isfinite(calibratedPos) && std::isfinite(calibratedRot) &&
					    calibratedPos < 0.015 && calibratedRot < 2.0 * kDeg) {
						setAnchor();
						++convergeReanchors_;
						return Result::Checking;
					}
					return Result::Suspect;
				}
			}
			else {
				suspectSince_ = INFINITY;
			}
			if (!close && !matchedMotion_) cleanSince_ = time;
			if ((!requireMotion_ || matchedMotion_) && time - cleanSince_ >= 0.25) return Result::Verified;
			return Result::Checking;
		}

	private:
		Pose headAnchor_, trackerAnchor_, prevHead_;
		double start_ = INFINITY, previous_ = -INFINITY, cleanSince_ = 0.0, suspectSince_ = INFINITY;
		double evidence_ = 0.0, anchorSpeed_ = 0.0, anchorOmega_ = 0.0;
		double anchorCalPos_ = INFINITY, anchorCalRot_ = INFINITY;
		int convergeReanchors_ = 0;
		bool requireMotion_ = false, matchedMotion_ = false, reanchored_ = false, needAnchorVel_ = true;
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
			const Params params = prm_;
			const PairGuard guard = guard_;
			*this = {};
			prm_ = params;
			guard_ = guard;
			guard_.Reseed();
		}

		void InvalidatePair()
		{
			originMatchSince_ = INFINITY;
			guard_.Interrupt();
			ClearHistory();
			referenceHistory_.Clear();
			lastObservedTrackerTime_ = -INFINITY;
			lastPairedTrackerUpper_ = -INFINITY;
			originTrackerUpper_ = -INFINITY;
		}

		void AdvanceTime(double now)
		{
			if (std::isfinite(now)) {
				if (exiting_ && now - lastRenderableHmdTime_ > kGapSeconds)
					FinishExit();
				else if (std::isfinite(lastHmdTime_) && now - lastHmdTime_ > kGapSeconds)
					ResetTrackingOutput();
			}
			AdvanceDeadlines(now);
		}

		void NoteUnpairedHmd(double now)
		{
			lastHmdTime_ = lastRenderableHmdTime_ = now;
			AdvanceTime(now);
		}

		void PushTracker(double time, const Pose& tracker)
		{
			if (!std::isfinite(time) || !detail::Usable(tracker)) return;
			trackerHistory_.Push(time, {detail::Normalize(tracker.q), tracker.p});
			latency::Vec3Traits::Value w{};
			if (latency_.CanPushTracker(time - 0.015) && trackerHistory_.CentralBodyVelocity(time - 0.015, 0.015, w))
				latency_.PushTracker(time - 0.015, w);
		}

		void ClearTrackerHistory()
		{
			trackerHistory_.Clear();
			latency_.ClearBuffers();
		}

		void BeginSafetyExit(const Pose& correction, double now, bool resetBasis = false)
		{
			if (resetBasis && guard_.Rebases() != 0) guard_.ConfirmBasis({});
			ClearBridge();
			pendingDeadline_ = INFINITY;
			releaseCarry_ = false;
			rot_ = detail::Normalize(correction.q);
			trans_ = correction.p;
			identity_ = false;
			safetyExit_ = true;
			BeginExit(now);
			lastHmdTime_ = lastRenderableHmdTime_ = now;
			if (detail::Usable(lastRaw_)) {
				lastEye_ = Product(guard_.Basis(), lastRaw_);
				lastOutput_ = Apply(lastEye_.q, lastEye_.p, lastEye_);
				haveOutput_ = true;
			}
		}

		void BeginNativeExit(const Pose& correction, double now)
		{
			BeginSafetyExit(correction, now, true);
			releaseCarry_ = true;
		}

		void BeginExit(double now = NAN)
		{
			const double start = std::isfinite(now) ? now : clockTime_;
			if (Pending() && haveOutput_) StartBridge(start, lastCaptureTime_);
			RestartTracking();
			if (identity_ && !bridging_) {
				FinishExit();
				return;
			}
			exiting_ = true;
			exitDone_ = false;
			haveExitTime_ = false;
			exitDeadline_ = start + kExitSeconds;
		}

		void RestartTracking()
		{
			haveOriginAnchor_ = false;
			wakeVerifyPending_ = false;
			wakeDeadline_ = INFINITY;
			originDeadline_ = INFINITY;
			latency_.Reset();
			ResetPairHistory();
		}

		bool Exiting() const { return exiting_; }
		bool SafetyExiting() const { return exiting_ && safetyExit_; }
		bool ReleaseCarrying() const { return releaseCarry_; }
		bool VerifyingWake() const { return wakeVerifyPending_ || std::isfinite(wakeDeadline_); }
		double EstimatedLagSeconds() const { return latency_.Lag(); }
		bool LatencyLocked() const { return latency_.Locked(); }
		bool ExitDone() const { return exitDone_; }
		bool HasBasis() const
		{
			const Pose& b = guard_.Basis();
			return b.p.x != 0.0 || b.p.y != 0.0 || b.p.z != 0.0 || b.q.x != 0.0 || b.q.y != 0.0 || b.q.z != 0.0;
		}
		bool Identity() const { return identity_ && !HasBasis(); }
		bool Pending() const { return std::isfinite(pendingDeadline_); }
		bool Quarantined() const { return guard_.Quarantined(); }
		bool Bridging() const { return bridging_; }
		Pose Basis() const { return guard_.Basis(); }
		uint32_t Rebases() const { return guard_.Rebases(); }
		double RebaseMm() const { return Distance(Product(guard_.Basis(), lastRaw_), lastRaw_) * 1000.0; }
		double RebaseDeg() const { return detail::Angle(guard_.Basis().q) / kDeg; }
		bool TrackerHeld() const { return !lastTrackerOk_; }
		bool Settling() const { return !(count_ >= 3 && settleAcc_ >= prm_.settleSeconds); }
		bool Recovering() const { return recovering_; }
		const Counters& Stats() const { return counters_; }
		double InnovationMm() const { return innT_ * 1000.0; }
		double InnovationDeg() const { return innR_ / kDeg; }
		double AngularSpeedRad() const { return haveW_ ? detail::Norm(wSmooth_) : 0.0; }
		double LinearSpeedMps() const { return haveW_ ? detail::Norm(vSmooth_) : 0.0; }
		double LastPairSkewMs() const { return lastPairSkewMs_; }
		bool HaveOutput() const { return haveOutput_; }
		Pose LastOutput() const { return lastOutput_; }

		Pose Delta() const { return Product({rot_, trans_}, guard_.Basis()); }

		Vec3 DriftAtEye() const { return detail::Sub(Product({rot_, trans_}, lastEye_).p, lastEye_.p); }
		double DeltaMm() const { return detail::Norm(DriftAtEye()) * 1000.0; }

		double DeltaDeg() const { return detail::Angle(rot_) / kDeg; }

		StepResult Step(const Input& input)
		{
			Input in = input;
			if (std::isfinite(in.now))
				AdvanceTime(in.now);
			else
				AdvanceDeadlines(in.ta);
			StepResult r;
			r.out = input.hmd;
			if (!detail::Usable(in.hmd) || !detail::Usable(in.rawOrigin) || !std::isfinite(in.ta)) {
				InvalidatePair();
				r.hold = Hold::BadHmd;
				return r;
			}
			const Pose raw{detail::Normalize(in.hmd.q), in.hmd.p};
			in.rawOrigin.q = detail::Normalize(in.rawOrigin.q);
			in.hmd = Product(guard_.Basis(), raw);
			r.out = Product({rot_, trans_}, in.hmd);
			if (exitDone_) {
				if (Identity()) r.out = input.hmd;
				return r;
			}
			if (in.ta <= lastCaptureTime_) {
				r.hold = Hold::BadClock;
				if (haveOutput_ && (Pending() || bridging_)) r.out = lastOutput_;
				return r;
			}
			if (!haveOutput_ && haveOriginAnchor_ && prm_.verifyReturns) {
				wakeVerifyPending_ = true;
				wakeDeadline_ = INFINITY;
			}
			const double renderDt = clockTime_ - lastHmdTime_;
			const double rawDt = std::isfinite(lastHmdTime_) ? in.ta - lastCaptureTime_ : 0.0;
			lastCaptureTime_ = in.ta;
			lastHmdTime_ = lastRenderableHmdTime_ = clockTime_;
			const Pose previousRaw = lastRaw_;
			lastRaw_ = raw;
			const bool changedOrigin = haveRawOrigin_ && OriginDiscontinuous(in.rawOrigin, lastOrigin_);
			const double frameDt = detail::Min(rawDt, kMaxStepSeconds);
			const double jumpDt = detail::Max(renderDt, rawDt);
			const bool unverifiedOrigin = changedOrigin && haveOriginAnchor_ && OriginDiscontinuous(lastOrigin_, trustedOrigin_);
			const bool headJump = haveOutput_ && (Distance(lastEye_, in.hmd) > detail::Max(prm_.jumpPos, 3.0 * jumpDt) ||
			                                      Turn(lastEye_, in.hmd) > detail::Max(prm_.jumpRot, 360.0 * kDeg * jumpDt));
			const bool grossHeadStep = haveOutput_ && (Distance(lastEye_, in.hmd) > detail::Max(0.15, 4.0 * jumpDt) ||
			                                           Turn(lastEye_, in.hmd) > detail::Max(20.0 * kDeg, 1000.0 * kDeg * jumpDt));
			UpdateOriginHint(in, changedOrigin, headJump);
			const Pose motionDesired = MotionBeforeOriginChange(in, r.out, changedOrigin, headJump);
			const Pose previousOrigin = lastOrigin_;
			const double carryDt = (renderDt <= kMaxStepSeconds && rawDt >= 0.0 && rawDt <= kMaxStepSeconds) ? frameDt : 0.0;
			const auto carry = [&] {
				return CarryHmdMotion(raw, previousRaw, previousOrigin, in.rawOrigin, changedOrigin, carryDt);
			};
			lastOrigin_ = in.rawOrigin;
			haveRawOrigin_ = true;
			if (exiting_) {
				if (bridging_) return StepBridge(in, r, false, carry(), motionDesired);
				lastEye_ = in.hmd;
				const double wideA = WideSpeed(in.hmd.q, in.ta);
				PushRing(in.hmd.q, in.ta);
				return StepExit(in, in.hmd.q, in.hmd.p, wideA, frameDt, r);
			}

			const bool trackerOk =
			    in.trackerOk && detail::Usable(in.tracker) && std::isfinite(in.tb) && std::fabs(in.ta - in.tb) <= kMaxUnalignedSkew;
			const bool trackerStreamAdvanced = trackerOk && in.tb > lastObservedTrackerTime_ + kMinStep;
			if (VerifyingWake() && trackerOk && !std::isfinite(wakeDeadline_)) wakeDeadline_ = clockTime_ + kOriginPendingSeconds;
			if (trackerOk) {
				in.tracker.q = detail::Normalize(in.tracker.q);
				trackerHistory_.Push(in.tb, in.tracker);
				if (in.tb > lastObservedTrackerTime_) lastObservedTrackerTime_ = in.tb;
				latency::Vec3Traits::Value trkW{};
				if (latency_.CanPushTracker(in.tb - 0.015) && trackerHistory_.CentralBodyVelocity(in.tb - 0.015, 0.015, trkW))
					latency_.PushTracker(in.tb - 0.015, trkW);
			}
			const bool fastPureTurn = headJump && !grossHeadStep && trackerOk &&
			                          Distance(lastEye_, in.hmd) <= detail::Max(prm_.jumpPos, 3.0 * jumpDt) &&
			                          trackerHistory_.RecentPeakOmega(in.tb, 0.40) >= 120.0 * kDeg;
			if (changedOrigin) {
				referenceHistory_.Clear();
				latency_.ClearBuffers();
			}
			if (changedOrigin && haveOriginAnchor_ && prm_.absorb &&
			    (!haveOutput_ || bridging_ || !trackerOk || unverifiedOrigin || std::isfinite(originDeadline_))) {
				const double originLag = latency_.Locked() ? latency_.Lag() : 0.0;
				proposedBasis_ = Product(guard_.Basis(), Product(trustedOrigin_, Inverse(in.rawOrigin)));
				if (!std::isfinite(originDeadline_)) originDeadline_ = clockTime_ + kOriginPendingSeconds;
				originMatchSince_ = INFINITY;
				originTrackerTime_ = (in.ta - originLag) - kPairSkewSeconds - kMinStep;
				originTrackerUpper_ = originTrackerTime_;
				originLastPair_ = -INFINITY;
			}
			if (std::isfinite(originDeadline_)) {
				const PairState evidence = ObserveRawOrigin(in, trackerOk, trackerStreamAdvanced);
				if (changedOrigin && headJump && !bridging_ && evidence != PairState::Accept) StartBridge(clockTime_, in.ta);
				if (evidence == PairState::Accept || evidence == PairState::OriginConfirmed) {
					wakeVerifyPending_ = false;
					wakeDeadline_ = INFINITY;
				}
				if (evidence == PairState::OriginConfirmed) {
					in.hmd = Product(guard_.Basis(), lastRaw_);
					r.out = Product({rot_, trans_}, in.hmd);
					r.flag = Flag::Absorbed;
					++counters_.absorbedJumps;
					if (haveOutput_) {
						if (!bridging_) {
							StartBridge(clockTime_, in.ta, true);
							bridgeDesired_ = Product({rot_, trans_}, lastEye_);
							haveBridgeDesired_ = true;
							bridgeDesiredTime_ = in.ta;
						}
						bridgeDeadline_ = detail::Min(bridgeDeadline_, clockTime_);
					}
				}
				if (evidence != PairState::Accept) {
					lastTrackerOk_ = trackerOk;
					if (bridging_) return StepBridge(in, r, false, carry(), motionDesired);
					r.hold = Hold::OriginPending;
					if (haveOutput_) r.out = carry();
					return SaveOutput(r, in.hmd);
				}
			}
			if (!Pending() && !bridging_ && returnVerification_.Expired()) {
				r.hold = Hold::MountUnverified;
				return SaveOutput(r, in.hmd);
			}
			if (!trackerOk) {
				if (lastTrackerOk_) ++counters_.holds;
				lastTrackerOk_ = false;
				returnVerification_ = {};
				InvalidatePair();
				trackerHistory_.Clear();
				r.hold = Hold::TrackerUnhealthy;
				if (bridging_) return StepBridge(in, r, false, carry(), motionDesired);
				if (Pending() && haveOutput_) {
					r.out = carry();
					return SaveOutput(r, in.hmd);
				}
				if (headJump && !VerifyingWake()) {
					StartBridge(clockTime_, in.ta);
					r.hold = Hold::OriginRecovery;
					r.out = carry();
					return SaveOutput(r, in.hmd);
				}
				if (releaseCarry_) {
					const double carryDt = detail::Min(frameDt, kBridgeFrameSeconds);
					const double capR = kBridgeRadiansPerSecond * carryDt;
					const double capP = kBridgeMetresPerSecond * carryDt;
					const Vec3 innR = detail::Log(detail::Conj(rot_));
					const Vec3 innT = detail::Sub(in.hmd.p, detail::Add(detail::Rotate(rot_, in.hmd.p), trans_));
					Compose(detail::Exp(detail::Limit(innR, capR)), detail::Limit(innT, capP), in.hmd.p);
					r.out = Apply(in.hmd.q, in.hmd.p, in.hmd);
					r.capRot = capR;
					r.capPos = capP;
					if (detail::Angle(rot_) < 1.0e-12 &&
					    detail::Norm(detail::Sub(in.hmd.p, detail::Add(detail::Rotate(rot_, in.hmd.p), trans_))) < 1.0e-12) {
						rot_ = {};
						trans_ = {};
						identity_ = true;
						releaseCarry_ = false;
						r.out = in.hmd;
					}
					else if (Distance(r.out, in.hmd) <= kMaxOutputMetres && Turn(r.out, in.hmd) <= kMaxOutputRadians) {
						releaseCarry_ = false;
					}
				}
				return SaveOutput(r, in.hmd);
			}
			lastTrackerOk_ = true;
			in.tracker.p = detail::Sub(in.tracker.p, in.trackerOffset);
			if (rawDt > kGapSeconds) {
				referenceHistory_.Clear();
				latency_.ClearBuffers();
			}
			referenceHistory_.Push(in.ta, lastRaw_);
			{
				latency::Vec3Traits::Value refW{};
				if (latency_.CanPushReference(in.ta - 0.015) && referenceHistory_.CentralBodyVelocity(in.ta - 0.015, 0.015, refW))
					latency_.PushReference(in.ta - 0.015, refW);
				if (!bridging_ && !guard_.Quarantined() && latency_.Update(clockTime_)) {
					if (latency_.ConsumeJump()) {
						guard_.Reseed();
						ClearHistory();
						lastPairedTrackerUpper_ = -INFINITY;
					}
				}
			}
			const double pairLag = latency_.Locked() ? latency_.Lag() : 0.0;
			const double alignedTb = in.tb + pairLag;
			const bool wasQuarantined = guard_.Quarantined();
			const bool wasPending = Pending();
			const bool wasGuardPending = guard_.Pending();
			Input rawPair = in;
			constexpr double kInterpMaxGap = kMaxStepSeconds + 1.0e-9;
			const bool trackerFresh = !guard_.TrackerSeen(in.tb) && (in.tb - lastPairedTrackerUpper_ >= kMinStep);
			bool paired = false;
			bool duplicateTracker = false;
			double pairedTrackerUpper = in.tb;

			if (alignedTb > in.ta) {
				const double targetTb = in.ta - pairLag;
				Pose interpPose;
				double upperTime = 0.0;
				if (trackerHistory_.Interpolate(targetTb, interpPose, upperTime, kInterpMaxGap, prm_.jumpPos, prm_.jumpRot)) {
					const bool upperFresh = trackerStreamAdvanced || (upperTime - lastPairedTrackerUpper_ >= kMinStep);
					if (upperFresh && !guard_.TrackerSeen(targetTb)) {
						rawPair.hmd = lastRaw_;
						rawPair.ta = in.ta;
						rawPair.tb = targetTb;
						rawPair.tracker = {interpPose.q, detail::Sub(interpPose.p, in.trackerOffset)};
						pairedTrackerUpper = upperTime;
						paired = true;
					}
					else {
						duplicateTracker = true;
					}
				}
				else if (alignedTb > in.ta + kPairSkewSeconds) {
					if (const auto* matchedTracker = trackerHistory_.Nearest(targetTb)) {
						const bool nearestFresh = trackerStreamAdvanced || (matchedTracker->time - lastPairedTrackerUpper_ >= kMinStep);
						if (nearestFresh && !guard_.TrackerSeen(matchedTracker->time)) {
							rawPair.hmd = lastRaw_;
							rawPair.ta = in.ta;
							rawPair.tb = matchedTracker->time;
							rawPair.tracker = {matchedTracker->pose.q, detail::Sub(matchedTracker->pose.p, in.trackerOffset)};
							pairedTrackerUpper = matchedTracker->time;
							paired = true;
						}
						else {
							duplicateTracker = true;
						}
					}
				}
				else if (std::fabs(in.ta - alignedTb) <= kPairSkewSeconds) {
					if (trackerFresh) {
						rawPair.hmd = lastRaw_;
						rawPair.ta = in.ta;
						rawPair.tb = in.tb;
						pairedTrackerUpper = in.tb;
						paired = true;
					}
					else {
						duplicateTracker = true;
					}
				}
			}
			else if (in.ta > alignedTb) {
				if (!trackerFresh) {
					duplicateTracker = true;
				}
				else {
					const double targetTa = alignedTb;
					Pose interpRef;
					double upperRefTime = 0.0;
					const bool bracketedRef =
					    referenceHistory_.Interpolate(targetTa, interpRef, upperRefTime, kInterpMaxGap, prm_.jumpPos, prm_.jumpRot) &&
					    !(headJump && (Distance(interpRef, lastRaw_) > prm_.jumpPos || Turn(interpRef, lastRaw_) > prm_.jumpRot));
					if (bracketedRef) {
						if (targetTa >= guard_.NextReferenceTime()) {
							rawPair.hmd = interpRef;
							rawPair.ta = targetTa;
							rawPair.tb = in.tb;
							pairedTrackerUpper = in.tb;
							paired = true;
						}
						else {
							duplicateTracker = true;
						}
					}
					else if (EarlierPair exact; MatchEarlierReference(targetTa, guard_.NextReferenceTime(), pairLag, exact) &&
					                            !guard_.TrackerSeen(exact.trackerTime) &&
					                            !(headJump && (Distance(exact.reference, lastRaw_) > prm_.jumpPos ||
					                                           Turn(exact.reference, lastRaw_) > prm_.jumpRot))) {
						rawPair.hmd = exact.reference;
						rawPair.ta = exact.referenceTime;
						rawPair.tb = exact.trackerTime;
						rawPair.tracker = {exact.tracker.q, detail::Sub(exact.tracker.p, in.trackerOffset)};
						pairedTrackerUpper = exact.trackerUpper;
						paired = true;
					}
					else {
						const auto* matched = referenceHistory_.Nearest(targetTa, guard_.NextReferenceTime());
						const bool matchedRefValid = matched && !(headJump && (Distance(matched->pose, lastRaw_) > prm_.jumpPos ||
						                                                       Turn(matched->pose, lastRaw_) > prm_.jumpRot));
						if (matchedRefValid) {
							rawPair.hmd = matched->pose;
							rawPair.ta = matched->time;
							rawPair.tb = in.tb;
							pairedTrackerUpper = in.tb;
							paired = true;
						}
						else if (headJump && std::fabs(in.ta - alignedTb) <= kPairSkewSeconds) {
							rawPair.hmd = lastRaw_;
							rawPair.ta = in.ta;
							rawPair.tb = in.tb;
							pairedTrackerUpper = in.tb;
							paired = true;
						}
					}
				}
			}
			else {
				if (trackerFresh) {
					rawPair.hmd = lastRaw_;
					rawPair.ta = in.ta;
					rawPair.tb = in.tb;
					pairedTrackerUpper = in.tb;
					paired = true;
				}
				else {
					duplicateTracker = true;
				}
			}

			if (!paired) {
				if (!duplicateTracker) lastPairSkewMs_ = (in.ta - alignedTb) * 1000.0;
				r.hold = returnVerification_.Active() ? Hold::VerifyingReturn : (!duplicateTracker ? Hold::PairSkew : Hold::TrackerNotNew);
				if (bridging_) return StepBridge(in, r, false, carry(), motionDesired);
				if (wasPending || (headJump && !fastPureTurn && !VerifyingWake())) {
					StartPending();
					r.hold = Hold::OriginPending;
					r.out = carry();
					return SaveOutput(r, in.hmd);
				}
				PushRing(in.hmd.q, in.ta);
				return SaveOutput(r, in.hmd);
			}
			const double residualSkew = (rawPair.ta - rawPair.tb) - pairLag;
			lastPairSkewMs_ = residualSkew * 1000.0;
			const Pose pairedHead = rawPair.ta == in.ta ? in.hmd : Product(guard_.Basis(), rawPair.hmd);
			if (VerifyingWake()) {
				if (!std::isfinite(wakeDeadline_)) wakeDeadline_ = clockTime_ + kOriginPendingSeconds;
				const Pose tracker{rawPair.tracker.q, detail::Add(rawPair.tracker.p, rawPair.trackerOffset)};
				if (OriginDiscontinuous(pairedHead, Product(trustedRelation_, tracker))) {
					r.hold = Hold::OriginPending;
					if (clockTime_ >= wakeDeadline_) r.hold = guard_.Quarantined() ? Hold::MountUnverified : Hold::OriginUnverified;
					return SaveOutput(r, in.hmd);
				}
				wakeVerifyPending_ = false;
				wakeDeadline_ = INFINITY;
			}
			const double gap = clockTime_ - lastTrustedPair_;
			if (haveOutput_) {
				const Pose pairedOutput = Product({rot_, trans_}, pairedHead);
				rawPair.calibratedPos = Distance(pairedOutput, rawPair.tracker);
				rawPair.calibratedRot = Turn(pairedOutput, rawPair.tracker);
				const bool uninterrupted = wasGuardPending || (!returnVerification_.Active() && gap < kGapSeconds);
				rawPair.originPlausible = (uninterrupted || changedOrigin) &&
				                          (rawPair.calibratedPos > 0.8 * prm_.jumpPos || rawPair.calibratedRot > 0.8 * prm_.jumpRot);
			}
			const double pendingDt = detail::Min(rawPair.tb - bridgeTrackerTime_, kMotionWindowSeconds);
			const PairGuardState guardBefore = guard_.Checkpoint();
			PairState state = guard_.Observe(rawPair, prm_);
			if (!changedOrigin && !in.originEvent && (!headJump || fastPureTurn) && !wasGuardPending && !wasQuarantined && !exiting_ &&
			    (state == PairState::TrackerQuarantine || state == PairState::OriginPending)) {
				const double trkStepDt = guardBefore.havePair ? detail::Max(rawPair.tb - guardBefore.lastB, kMinStep) : kMinStep;
				const bool trackerFrameJump =
				    guardBefore.havePair && (Distance(guardBefore.lastTracker, rawPair.tracker) > detail::Max(0.050, 3.0 * trkStepDt) ||
					                         Turn(guardBefore.lastTracker, rawPair.tracker) >
					                             detail::Max(6.0 * kDeg, (fastPureTurn ? 1000.0 : 360.0) * kDeg * trkStepDt));
				const double peakW =
				    detail::Max(referenceHistory_.RecentPeakOmega(in.ta, 0.40), trackerHistory_.RecentPeakOmega(in.tb, 0.40));
				if (!trackerFrameJump && peakW >= 15.0 * kDeg) {
					const Pose calXform = Product({rot_, trans_}, guard_.Basis());
					const Pose calHead = Product({rot_, trans_}, pairedHead);
					const Pose trkNoOff = rawPair.tracker;
					const Pose expected = guardBefore.havePair ? Product(guardBefore.relation, trkNoOff) : pairedHead;
					const bool matchesHistory =
					    referenceHistory_.MatchesRecent(expected, in.ta, 0.004, kMaxLatencyEstimateSeconds, guard_.Basis(), 0.040,
						                                4.5 * kDeg) ||
					    referenceHistory_.MatchesRecent(trkNoOff, in.ta, 0.004, kMaxLatencyEstimateSeconds, calXform, 0.045, 5.0 * kDeg) ||
					    trackerHistory_.MatchesRecent(calHead, in.tb, 0.004, kMaxLatencyEstimateSeconds,
						                              {{}, detail::Scale(rawPair.trackerOffset, -1.0)}, 0.045, 5.0 * kDeg) ||
					    (guardBefore.havePair &&
						 trackerHistory_.MatchesRecent(pairedHead, in.tb, 0.004, kMaxLatencyEstimateSeconds,
						                               Product(guardBefore.relation, {{}, detail::Scale(rawPair.trackerOffset, -1.0)}),
						                               0.040, 4.5 * kDeg));
					if (matchesHistory) {
						guard_.Restore(guardBefore);
						ClearHistory();
						r.hold = Hold::PairSkew;
						PushRing(in.hmd.q, in.ta);
						return SaveOutput(r, in.hmd);
					}
				}
			}
			if (state != PairState::Duplicate && pairedTrackerUpper > lastPairedTrackerUpper_) lastPairedTrackerUpper_ = pairedTrackerUpper;
			if (prm_.verifyReturns && !exiting_ && !guard_.Pending() && !wasPending && !bridging_ && state != PairState::OriginConfirmed &&
			    state != PairState::OriginTimeout) {
				if (!returnVerification_.Active() && state != PairState::Duplicate &&
				    (state == PairState::TrackerQuarantine || (std::isfinite(gap) && gap >= kGapSeconds))) {
					returnVerification_.Begin(clockTime_, state == PairState::TrackerQuarantine || gap >= kLongGapSeconds);
				}
				if (returnVerification_.Active()) {
					const bool close = rawPair.calibratedPos < 0.045 && rawPair.calibratedRot < 5.0 * kDeg;
					const auto result = state == PairState::Duplicate
					                        ? MountVerification::Result::Checking
					                        : returnVerification_.Observe(clockTime_, pairedHead, rawPair.tracker, close,
					                                                      std::fabs(residualSkew) + latency_.Uncertainty(),
					                                                      rawPair.calibratedPos, rawPair.calibratedRot);
					if (result == MountVerification::Result::Verified) {
						returnVerification_ = {};
						guard_.VerifyReturn(rawPair);
						state = PairState::Accept;
					}
					else {
						ClearHistory();
						r.hold = result == MountVerification::Result::Checking ? Hold::VerifyingReturn : Hold::MountUnverified;
						if (state == PairState::TrackerQuarantine) {
							r.flag = Flag::Flyaway;
							if (!wasQuarantined) ++counters_.flyawayRejects;
						}
						return SaveOutput(r, in.hmd);
					}
				}
			}
			else if (state == PairState::OriginConfirmed) {
				returnVerification_ = {};
			}
			if (state == PairState::Accept || state == PairState::OriginConfirmed) lastTrustedPair_ = clockTime_;
			if (state == PairState::Accept || state == PairState::OriginConfirmed) RememberOrigin(rawPair, rawPair.hmd, state);
			if (guard_.Pending()) StartPending();
			if (bridging_ && clockTime_ >= bridgeDeadline_ && state != PairState::OriginConfirmed) {
				return StepBridge(in, r, false, carry(), motionDesired);
			}
			if (state == PairState::Duplicate && wasPending && !wasQuarantined) {
				r.hold = Hold::OriginPending;
				r.out = carry();
				return SaveOutput(r, in.hmd);
			}
			if (state == PairState::OriginPending) {
				haveBridgeDesired_ = false;
				bridgeDesiredTime_ = -INFINITY;
				const Pose predicted = Product({rot_, trans_}, guard_.Predict(rawPair.tracker));
				ClearHistory();
				MeasureInnovation(pairedHead, rawPair.tracker);
				r.hold = Hold::OriginPending;
				lastBridgeTime_ = in.ta;
				r.flag = Flag::Ambiguous;
				const bool canTransport = wasGuardPending && rawPair.tb - bridgeTrackerTime_ <= kMotionWindowSeconds;
				const double motionDt = canTransport ? pendingDt : rawDt <= kMotionWindowSeconds ? frameDt : 0.0;
				const Pose base = canTransport  ? Product(Product(lastOutput_, Inverse(bridgeTracker_)), rawPair.tracker)
				                  : haveOutput_ ? carry()
				                                : r.out;
				const Vec3 position = detail::Sub(predicted.p, base.p);
				const Vec3 rotation = detail::Log(detail::Mul(predicted.q, detail::Conj(base.q)));
				r.capPos = 3.0 * motionDt;
				r.capRot = 250.0 * kDeg * motionDt;
				lastOutput_.p = detail::Add(base.p, detail::Limit(position, r.capPos));
				lastOutput_.q = detail::Normalize(detail::Mul(detail::Exp(detail::Limit(rotation, r.capRot)), base.q));
				bridgeTracker_ = rawPair.tracker;
				bridgeTrackerTime_ = rawPair.tb;
				r.out = lastOutput_;
				return SaveOutput(r, in.hmd);
			}
			if (wasPending && state == PairState::Accept) {
				pendingDeadline_ = INFINITY;
				if (haveOutput_ && (Distance(carry(), r.out) > 0.015 || Turn(carry(), r.out) > 1.5 * kDeg))
					StartBridge(clockTime_, in.ta - frameDt);
			}
			if (state == PairState::TrackerQuarantine || (state == PairState::Duplicate && wasQuarantined)) {
				if (!wasQuarantined) {
					++counters_.flyawayRejects;
					++counters_.trackerSteps;
				}
				ClearHistory();
				MeasureInnovation(pairedHead, rawPair.tracker);
				r.hold = Hold::TrackerQuarantine;
				r.flag = Flag::Flyaway;
				if (Pending()) {
					r.out = carry();
					return SaveOutput(r, in.hmd);
				}
				if (bridging_) return StepBridge(in, r, false, carry(), motionDesired);
				return SaveOutput(r, in.hmd);
			}
			if (state == PairState::OriginConfirmed) {
				ClearHistory();
				ringCount_ = 0;
				in.hmd = Product(guard_.Basis(), lastRaw_);
				const Pose desired = Product({rot_, trans_}, in.hmd);
				if (bridging_ && clockTime_ >= bridgeDeadline_) {
					pendingDeadline_ = INFINITY;
					r.out = desired;
					r.flag = Flag::Absorbed;
					++counters_.absorbedJumps;
					return StepBridge(in, r, false, carry(), motionDesired);
				}
				const Pose transported = rawPair.tb - bridgeTrackerTime_ <= kMotionWindowSeconds
				                             ? Product(Product(lastOutput_, Inverse(bridgeTracker_)), rawPair.tracker)
				                         : haveOutput_ ? carry()
				                                       : r.out;
				pendingDeadline_ = INFINITY;
				if (Distance(transported, desired) > 1e-10 || Turn(transported, desired) > 1e-10)
					StartBridge(clockTime_, in.ta, true);
				else
					ClearBridge();
				bridgeTracker_ = rawPair.tracker;
				bridgeTrackerTime_ = rawPair.tb;
				r.out = bridging_ ? transported : desired;
				recovering_ = false;
				MeasureInnovation(Product(guard_.Basis(), rawPair.hmd), rawPair.tracker);
				r.flag = Flag::Absorbed;
				++counters_.absorbedJumps;
				return SaveOutput(r, in.hmd);
			}
			if (state == PairState::OriginTimeout) {
				ResetPairHistory();
				if (haveOutput_) {
					StartBridge(clockTime_, in.ta - frameDt);
					originTimedOut_ = true;
				}
			}
			if (bridging_) return StepBridge(in, r, true, carry(), motionDesired, rawPair.tb, rawPair.tracker);
			const Quat& qa = in.hmd.q;
			const Vec3& pa = in.hmd.p;
			const Quat& qb = rawPair.tracker.q;
			const Vec3& pb = rawPair.tracker.p;
			const double wideA = WideSpeed(qa, in.ta);
			PushRing(qa, in.ta);
			if (count_ > 0 && (rawPair.ta - timeUse_ > kGapSeconds || rawPair.tb - timeTracker_ > kGapSeconds)) ClearHistory();
			if (state == PairState::Duplicate) {
				r.hold = Hold::TrackerNotNew;
				return SaveOutput(r, in.hmd);
			}

			const double dtu = count_ > 0 ? rawPair.ta - timeUse_ : 0.0;
			const double dtb = count_ > 0 ? rawPair.tb - timeTracker_ : 0.0;
			const Pose previousTracker = b_;
			b_ = {qb, pb};
			timeUse_ = rawPair.ta;
			timeTracker_ = rawPair.tb;
			if (count_ < 3) ++count_;
			if (count_ < 2) {
				settleAcc_ = 0.0;
				r.hold = Hold::Seeding;
				r.out = Apply(qa, pa, in.hmd);
				return SaveOutput(r, in.hmd);
			}
			settleAcc_ += dtu;

			const Vec3 wbRaw = detail::Scale(detail::Log(detail::Mul(qb, detail::Conj(previousTracker.q))), 1.0 / dtb);
			const Vec3 vbRaw = detail::Scale(detail::Sub(pb, previousTracker.p), 1.0 / dtb);
			if (!haveW_) {
				wSmooth_ = wbRaw;
				vSmooth_ = vbRaw;
			}
			else {
				const double velAlpha = 1.0 - std::exp(-dtb / kVelocityFilterTauSeconds);
				wSmooth_ = detail::Add(wSmooth_, detail::Scale(detail::Sub(wbRaw, wSmooth_), velAlpha));
				vSmooth_ = detail::Add(vSmooth_, detail::Scale(detail::Sub(vbRaw, vSmooth_), velAlpha));
			}
			const double wmag = detail::Norm(wSmooth_);
			const double alpha = haveW_ ? detail::Norm(detail::Sub(wSmooth_, wPrev_)) / dtb : 0.0;
			wPrev_ = wSmooth_;
			haveW_ = true;

			if (count_ < 3 || settleAcc_ < prm_.settleSeconds) {
				r.hold = Hold::Seeding;
				r.out = Apply(qa, pa, in.hmd);
				return SaveOutput(r, in.hmd);
			}

			const double age = residualSkew;
			const double clampedAge = std::clamp(age, -kPairSkewSeconds, kPairSkewSeconds);
			const double shift = latency_.Locked() ? clampedAge : (clampedAge - prm_.tauLead);
			const Quat qbAl = detail::Mul(detail::Exp(detail::Scale(wSmooth_, shift)), qb);
			const Vec3 pbAl = detail::Add(pb, detail::Scale(vSmooth_, shift));
			const Quat ri = detail::Mul(qbAl, detail::Conj(pairedHead.q));
			const Vec3 rawInnR = detail::Log(detail::Mul(ri, detail::Conj(rot_)));
			const Vec3 rawInnT = detail::Sub(pbAl, Product({rot_, trans_}, pairedHead).p);
			Vec3 innR = rawInnR;
			Vec3 innT = rawInnT;
			const double latJitter = latency_.Jitter();
			const double latUnc = latency_.Locked() ? detail::Max(0.003, latJitter) : detail::Max(0.008, latJitter);
			const double vmag = detail::Norm(vSmooth_);
			if (wmag > 1.0e-4) {
				const double wr = wmag / prm_.omega0;
				const double motionFrac = (wr * wr) / (1.0 + wr * wr);
				const double deadbandR = motionFrac * latUnc * wmag;
				const Vec3 uW = detail::Scale(wSmooth_, 1.0 / wmag);
				const double parR = detail::Dot(innR, uW);
				const double shrunkR = std::fabs(parR) > deadbandR ? (parR > 0.0 ? parR - deadbandR : parR + deadbandR) : 0.0;
				innR = detail::Add(detail::Sub(innR, detail::Scale(uW, parR)), detail::Scale(uW, shrunkR));
			}
			if (vmag > 1.0e-4) {
				const double vr = vmag / 0.15;
				const double motionFrac = (vr * vr) / (1.0 + vr * vr);
				const double deadbandT = motionFrac * latUnc * vmag;
				const Vec3 uV = detail::Scale(vSmooth_, 1.0 / vmag);
				const double parT = detail::Dot(innT, uV);
				const double shrunkT = std::fabs(parT) > deadbandT ? (parT > 0.0 ? parT - deadbandT : parT + deadbandT) : 0.0;
				innT = detail::Add(detail::Sub(innT, detail::Scale(uV, parT)), detail::Scale(uV, shrunkT));
			}
			const double errT = detail::Norm(innT);
			const double errR = detail::Norm(innR);
			innT_ = errT;
			innR_ = errR;

			{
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
				const double latR = (latJitter * wmag) / (0.35 * kDeg);
				const double latT = (latJitter * (vmag + 0.15 * wmag)) / 0.004;
				const double wLatR = 1.0 / (1.0 + latR * latR);
				const double wLatT = 1.0 / (1.0 + latT * latT);
				double tauR = prm_.tauRot, tauP = prm_.tauPos, boost = 1.0;
				if (recovering) {
					const double wr = wmag / (2.0 * prm_.omega0);
					wg = latJitter > 0.010 ? (1.0 / (1.0 + wr * wr)) : 1.0;
					tauR = tauP = prm_.recoverTau;
					boost = detail::Min(prm_.recoverGain, detail::Max(1.0, detail::Max(errT / prm_.recoverPos, errR / prm_.recoverRot)));
				}
				const double ar = (wg * wLatR) / (1.0 + tauR / dtu);
				const double ap = (wg * wLatT) / (1.0 + tauP / dtu);
				const double mask = 1.0 + (prm_.maskGain - 1.0) * detail::Min(1.0, detail::Min(wmag, wideA) / kMaskFullRate);
				const double capDt = detail::Min(dtu, frameDt);
				const double capR = prm_.slewRot * mask * boost * capDt;
				const double capP = prm_.slewPos * mask * boost * capDt;
				const Vec3 sr = detail::Limit(detail::Scale(innR, ar), capR);
				const Vec3 sp = detail::Limit(detail::Scale(innT, ap), capP);
				Compose(detail::Exp(sr), sp, pairedHead.p);
				r.updated = true;
				r.recovering = recovering;
				r.capRot = capR;
				r.capPos = capP;
			}
			r.out = Apply(qa, pa, in.hmd);
			if (releaseCarry_ && Distance(r.out, in.hmd) <= kMaxOutputMetres && Turn(r.out, in.hmd) <= kMaxOutputRadians) {
				releaseCarry_ = false;
			}
			return SaveOutput(r, in.hmd);
		}

	private:
		void UpdateOriginHint(Input& in, bool changedOrigin, bool headJump)
		{
			const bool discontinuity = changedOrigin || headJump;
			if (in.originEvent && !originEventActive_ && (discontinuity || clockTime_ >= handledDiscontinuityUntil_))
				notificationHintUntil_ = clockTime_ + kOriginHintSeconds;
			originEventActive_ = in.originEvent;
			if (discontinuity) handledDiscontinuityUntil_ = clockTime_ + kOriginHintSeconds;
			if (changedOrigin) originHintUntil_ = in.ta + kOriginHintSeconds;
			in.originEvent = (in.originEvent && clockTime_ < notificationHintUntil_) || in.ta < originHintUntil_;
		}

		void RememberOrigin(const Input& in, const Pose& pairedRawHead, PairState state)
		{
			if (haveOriginAnchor_ && state != PairState::OriginConfirmed && OriginDiscontinuous(in.rawOrigin, trustedOrigin_)) {
				const Pose tracker{in.tracker.q, detail::Add(in.tracker.p, in.trackerOffset)};
				if (!OriginPairAgrees(Product(guard_.Basis(), pairedRawHead), Product(trustedRelation_, tracker))) return;
			}
			trustedOrigin_ = in.rawOrigin;
			trustedRelation_ = Product(guard_.Relation(), {{}, detail::Scale(in.trackerOffset, -1.0)});
			haveOriginAnchor_ = true;
		}

		void ResetPairHistory()
		{
			pendingDeadline_ = INFINITY;
			guard_.Reseed();
			returnVerification_ = {};
			lastTrustedPair_ = -INFINITY;
			lastObservedTrackerTime_ = -INFINITY;
			lastPairedTrackerUpper_ = -INFINITY;
			originTrackerUpper_ = -INFINITY;
			ClearHistory();
			referenceHistory_.Clear();
			trackerHistory_.Clear();
		}

		Pose CarryHmdMotion(const Pose& raw, const Pose& previous, const Pose& previousOrigin, const Pose& origin, bool changedOrigin,
		                    double dt) const
		{
			if (!haveOutput_) return Product(Delta(), raw);
			const double rotLim = detail::Max(prm_.jumpRot, 720.0 * kDeg * dt);
			const auto movement = [&](const Pose& pose) {
				return detail::Max(Distance(pose, previous) / prm_.jumpPos, Turn(pose, previous) / rotLim);
			};
			Pose live = raw;
			if (changedOrigin) {
				const Pose previousFrame = Product(Product(previousOrigin, Inverse(origin)), raw);
				if (movement(previousFrame) < movement(live)) live = previousFrame;
			}
			if (movement(live) > 1.0) return lastOutput_;
			return Product(lastOutput_, Product(Inverse(previous), live));
		}

		Pose MotionBeforeOriginChange(const Input& in, const Pose& desired, bool changedOrigin, bool headJump) const
		{
			const bool freshBridge = bridging_ && haveBridgeDesired_ && std::isfinite(bridgeDesiredTime_) && in.ta >= bridgeDesiredTime_ &&
			                         in.ta - bridgeDesiredTime_ <= kMotionWindowSeconds;
			if (!freshBridge) return desired;
			if (!changedOrigin) return headJump ? bridgeDesired_ : desired;
			const Pose oldFrame = Product(Delta(), Product(Product(lastOrigin_, Inverse(in.rawOrigin)), lastRaw_));
			const auto movement = [&](const Pose& pose) {
				return detail::Max(Distance(pose, bridgeDesired_) / kBridgeMetresPerSecond,
				                   Turn(pose, bridgeDesired_) / kBridgeRadiansPerSecond);
			};
			return movement(oldFrame) < movement(desired) ? oldFrame : desired;
		}

		struct EarlierPair
		{
			Pose reference, tracker;
			double referenceTime = 0.0, trackerTime = 0.0, trackerUpper = 0.0;
		};

		bool MatchEarlierReference(double alignedTime, double minimum, double pairLag, EarlierPair& out) const
		{
			const auto* earlier = referenceHistory_.LatestBefore(alignedTime, minimum);
			if (!earlier) return false;
			out.reference = earlier->pose;
			out.referenceTime = earlier->time;
			out.trackerTime = earlier->time - pairLag;
			return trackerHistory_.Interpolate(out.trackerTime, out.tracker, out.trackerUpper, kMaxStepSeconds, prm_.jumpPos, prm_.jumpRot);
		}

		PairState ObserveRawOrigin(const Input& in, bool trackerOk, bool trackerStreamAdvanced)
		{
			referenceHistory_.Push(in.ta, lastRaw_);
			if (!trackerOk) {
				originMatchSince_ = INFINITY;
				return PairState::OriginPending;
			}
			constexpr double kInterpMaxGap = kMaxStepSeconds + 1.0e-9;
			const bool trackerFresh = in.tb - originTrackerTime_ >= kMinStep && in.tb - originTrackerUpper_ >= kMinStep;

			Pose matchedRaw;
			Pose matchedTracker = in.tracker;
			double matchedRefTime = 0.0;
			double matchedTrackerTime = in.tb;
			double matchedTrackerUpper = in.tb;
			bool paired = false;

			const double pairLag = latency_.Locked() ? latency_.Lag() : 0.0;
			const double alignedTb = in.tb + pairLag;
			if (alignedTb > in.ta) {
				if (in.ta >= originLastPair_ + kMinStep) {
					const double targetTb = in.ta - pairLag;
					Pose interpPose;
					double upperTime = 0.0;
					if (trackerHistory_.Interpolate(targetTb, interpPose, upperTime, kInterpMaxGap, prm_.jumpPos, prm_.jumpRot)) {
						const bool upperFresh = trackerStreamAdvanced || (upperTime - originTrackerUpper_ >= kMinStep);
						if (upperFresh && targetTb - originTrackerTime_ >= kMinStep) {
							matchedRaw = lastRaw_;
							matchedRefTime = in.ta;
							matchedTracker = interpPose;
							matchedTrackerTime = targetTb;
							matchedTrackerUpper = upperTime;
							paired = true;
						}
					}
					else if (alignedTb > in.ta + kPairSkewSeconds) {
						if (const auto* trackerMatch = trackerHistory_.Nearest(targetTb)) {
							const bool nearestFresh = trackerStreamAdvanced || (trackerMatch->time - originTrackerUpper_ >= kMinStep);
							if (nearestFresh && trackerMatch->time - originTrackerTime_ >= kMinStep) {
								matchedRaw = lastRaw_;
								matchedRefTime = in.ta;
								matchedTracker = trackerMatch->pose;
								matchedTrackerTime = trackerMatch->time;
								matchedTrackerUpper = trackerMatch->time;
								paired = true;
							}
						}
					}
					else if (std::fabs(in.ta - alignedTb) <= kPairSkewSeconds && trackerFresh) {
						matchedRaw = lastRaw_;
						matchedRefTime = in.ta;
						matchedTracker = in.tracker;
						matchedTrackerTime = in.tb;
						matchedTrackerUpper = in.tb;
						paired = true;
					}
				}
			}
			else if (in.ta > alignedTb) {
				if (trackerFresh) {
					const double targetTa = alignedTb;
					Pose interpRef;
					double upperRefTime = 0.0;
					if (referenceHistory_.Interpolate(targetTa, interpRef, upperRefTime, kInterpMaxGap, prm_.jumpPos, prm_.jumpRot)) {
						if (targetTa >= originLastPair_ + kMinStep) {
							matchedRaw = interpRef;
							matchedRefTime = targetTa;
							matchedTracker = in.tracker;
							matchedTrackerTime = in.tb;
							matchedTrackerUpper = in.tb;
							paired = true;
						}
					}
					else if (EarlierPair exact; MatchEarlierReference(targetTa, originLastPair_ + kMinStep, pairLag, exact) &&
					                            exact.trackerTime - originTrackerTime_ >= kMinStep) {
						matchedRaw = exact.reference;
						matchedRefTime = exact.referenceTime;
						matchedTracker = exact.tracker;
						matchedTrackerTime = exact.trackerTime;
						matchedTrackerUpper = exact.trackerUpper;
						paired = true;
					}
					else if (const auto* match = referenceHistory_.Nearest(targetTa, originLastPair_ + kMinStep)) {
						matchedRaw = match->pose;
						matchedRefTime = match->time;
						matchedTracker = in.tracker;
						matchedTrackerTime = in.tb;
						matchedTrackerUpper = in.tb;
						paired = true;
					}
				}
			}
			else if (trackerFresh && in.ta >= originLastPair_ + kMinStep) {
				matchedRaw = lastRaw_;
				matchedRefTime = in.ta;
				matchedTracker = in.tracker;
				matchedTrackerTime = in.tb;
				matchedTrackerUpper = in.tb;
				paired = true;
			}

			if (!paired) return PairState::Duplicate;
			originLastPair_ = matchedRefTime;
			if (matchedTrackerTime - originTrackerTime_ > kMotionWindowSeconds) originMatchSince_ = INFINITY;
			originTrackerTime_ = matchedTrackerTime;
			if (matchedTrackerUpper > originTrackerUpper_) originTrackerUpper_ = matchedTrackerUpper;
			const Pose expected = Product(trustedRelation_, matchedTracker);
			if (OriginPairAgrees(Product(guard_.Basis(), matchedRaw), expected)) {
				originDeadline_ = INFINITY;
				ResetPairHistory();
				return PairState::Accept;
			}
			if (!OriginPairAgrees(Product(proposedBasis_, matchedRaw), expected)) {
				originMatchSince_ = INFINITY;
				guard_.QuarantineTracker();
				return PairState::TrackerQuarantine;
			}
			if (!std::isfinite(originMatchSince_)) originMatchSince_ = matchedTrackerTime;
			if (matchedTrackerTime - originMatchSince_ < 0.250) return PairState::OriginPending;
			guard_.ConfirmBasis(proposedBasis_);
			trustedOrigin_ = in.rawOrigin;
			originDeadline_ = INFINITY;
			ResetPairHistory();
			return PairState::OriginConfirmed;
		}

		void AdvanceDeadlines(double now)
		{
			if (!std::isfinite(now)) return;
			clockTime_ = detail::Max(clockTime_, now);
			if (std::isfinite(originDeadline_) && clockTime_ >= originDeadline_) {
				originDeadline_ = INFINITY;
				if (!guard_.Quarantined()) ResetPairHistory();
			}
			if (exiting_ && identity_ && !bridging_) {
				FinishExit();
				return;
			}
			if (Pending() && clockTime_ >= pendingDeadline_) {
				const double expired = pendingDeadline_;
				ResetPairHistory();
				if (haveOutput_) {
					StartBridge(expired, lastCaptureTime_);
					originTimedOut_ = true;
				}
			}
			if (bridging_ && clockTime_ >= bridgeDeadline_ && clockTime_ - lastHmdTime_ > kGapSeconds) ResetTrackingOutput();
		}

		void StartPending()
		{
			if (!Pending()) pendingDeadline_ = clockTime_ + kOriginPendingSeconds;
		}

		void StartBridge(double now, double poseTime, bool confirmed = false)
		{
			if (!bridging_) {
				bridgeDeadline_ = now + kOriginBridgeSeconds;
				haveBridgeDesired_ = false;
				bridgeDesiredTime_ = -INFINITY;
			}
			bridging_ = true;
			confirmedBridge_ = confirmed;
			lastBridgeTime_ = poseTime;
		}

		void ClearBridge()
		{
			bridging_ = confirmedBridge_ = originTimedOut_ = false;
			haveBridgeDesired_ = false;
			bridgeDesiredTime_ = -INFINITY;
			bridgeDeadline_ = INFINITY;
			releaseDeadline_ = INFINITY;
		}

		void ResetTrackingOutput()
		{
			ClearBridge();
			originMatchSince_ = INFINITY;
			wakeVerifyPending_ = false;
			wakeDeadline_ = INFINITY;
			ResetPairHistory();
			ringCount_ = 0;
			haveOutput_ = false;
			recovering_ = false;
			lastHmdTime_ = -INFINITY;
			originEventActive_ = false;
			notificationHintUntil_ = handledDiscontinuityUntil_ = -INFINITY;
			haveExitTime_ = false;
		}

		void FinishExit()
		{
			ResetTrackingOutput();
			rot_ = {};
			trans_ = {};
			identity_ = true;
			releaseCarry_ = safetyExit_ = false;
			exiting_ = false;
			exitDone_ = true;
		}

		StepResult SaveOutput(StepResult result, const Pose& eye)
		{
			lastEye_ = eye;
			lastOutput_ = result.out;
			haveOutput_ = true;
			return result;
		}

		StepResult StepBridge(const Input& in, StepResult result, bool trackerOk, const Pose& carried, const Pose& motionDesired,
		                      double trackerTime = 0.0, const Pose& trackerPose = {})
		{
			if (clockTime_ >= bridgeDeadline_) return StepBridgeRelease(in, result, motionDesired);
			const Pose desired = result.out;
			bridgeDesired_ = desired;
			haveBridgeDesired_ = true;
			bridgeDesiredTime_ = in.ta;
			const double dt = detail::Min(detail::Max(in.ta - lastBridgeTime_, 0.0), kBridgeFrameSeconds);
			lastBridgeTime_ = in.ta;
			result.hold = Hold::OriginRecovery;
			result.capPos = (confirmedBridge_ ? kBridgeMetresPerSecond : prm_.slewPos) * dt;
			result.capRot = (confirmedBridge_ ? kBridgeRadiansPerSecond : prm_.slewRot) * dt;
			Pose base = carried;
			const double trackerDt = trackerTime - bridgeTrackerTime_;
			if (trackerOk && trackerDt >= kMinStep && trackerDt <= kMotionWindowSeconds &&
			    Distance(bridgeTracker_, trackerPose) <= detail::Max(0.060, 3.0 * trackerDt) &&
			    Turn(bridgeTracker_, trackerPose) <= detail::Max(8.0 * kDeg, 250.0 * kDeg * trackerDt)) {
				base = Product(Product(lastOutput_, Inverse(bridgeTracker_)), trackerPose);
			}
			if (trackerOk && trackerDt >= kMinStep) {
				bridgeTracker_ = trackerPose;
				bridgeTrackerTime_ = trackerTime;
			}
			const Vec3 pos = detail::Sub(desired.p, base.p);
			const Vec3 rot = detail::Log(detail::Mul(desired.q, detail::Conj(base.q)));
			result.out.p = detail::Add(base.p, detail::Limit(pos, result.capPos));
			result.out.q = detail::Normalize(detail::Mul(detail::Exp(detail::Limit(rot, result.capRot)), base.q));
			if (detail::Norm(pos) <= result.capPos && detail::Norm(rot) <= result.capRot) {
				if (originTimedOut_) ResetPairHistory();
				ClearBridge();
			}
			return SaveOutput(result, in.hmd);
		}

		StepResult StepBridgeRelease(const Input& in, StepResult result, const Pose& motionDesired)
		{
			const Pose desired = result.out;
			const bool freshBridgeDesired = haveBridgeDesired_ && std::isfinite(bridgeDesiredTime_) && in.ta >= bridgeDesiredTime_ &&
			                                in.ta - bridgeDesiredTime_ <= kMotionWindowSeconds;
			const Pose& previous = freshBridgeDesired ? bridgeDesired_ : motionDesired;
			const Quat carryRot = detail::Normalize(detail::Mul(lastOutput_.q, detail::Conj(previous.q)));
			const Vec3 deltaPos = detail::Sub(motionDesired.p, previous.p);
			const Vec3 base = detail::Add(lastOutput_.p, confirmedBridge_ ? detail::Rotate(carryRot, deltaPos) : deltaPos);
			const Quat rotation = detail::Normalize(detail::Mul(carryRot, motionDesired.q));
			const Vec3 residual = detail::Sub(base, desired.p);
			const Vec3 turn = detail::Log(detail::Mul(rotation, detail::Conj(desired.q)));
			const double metres = detail::Norm(residual), radians = detail::Norm(turn);
			double dt = detail::Max(0.0, clockTime_ - lastReleaseTime_);
			if (!std::isfinite(releaseDeadline_)) {
				releaseDeadline_ = bridgeDeadline_ + kBridgeReleaseMaxSeconds;
				dt = 0.0;
			}
			lastReleaseTime_ = clockTime_;
			bridgeDesired_ = desired;
			haveBridgeDesired_ = true;
			bridgeDesiredTime_ = in.ta;
			const double secondsLeft = detail::Max(0.0, releaseDeadline_ - clockTime_ + dt);
			const double duration =
			    detail::Min(secondsLeft, detail::Max(metres / kBridgeMetresPerSecond, radians / kBridgeRadiansPerSecond));
			double fraction = duration > 0.0 ? detail::Min(1.0, dt / duration) : 1.0;
			result.capPos = kBridgeMetresPerSecond * kBridgeFrameSeconds;
			result.capRot = kBridgeRadiansPerSecond * kBridgeFrameSeconds;
			if (metres > result.capPos) fraction = detail::Min(fraction, result.capPos / metres);
			if (radians > result.capRot) fraction = detail::Min(fraction, result.capRot / radians);
			result.hold = Hold::OriginRecovery;
			result.out.p = detail::Add(desired.p, detail::Scale(residual, 1.0 - fraction));
			result.out.q = detail::Normalize(detail::Mul(detail::Exp(detail::Scale(turn, 1.0 - fraction)), desired.q));
			if (fraction >= 1.0 || clockTime_ >= releaseDeadline_) {
				if (fraction < 1.0) {
					Compose(detail::Mul(result.out.q, detail::Conj(desired.q)), detail::Sub(result.out.p, desired.p), in.hmd.p);
					releaseCarry_ = true;
				}
				ClearBridge();
			}
			return SaveOutput(result, in.hmd);
		}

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
			wPrev_ = Vec3{};
			wSmooth_ = Vec3{};
			vSmooth_ = Vec3{};
			innT_ = 0.0;
			innR_ = 0.0;
		}

		void MeasureInnovation(const Pose& head, const Pose& tracker)
		{
			const Pose corrected = Product({rot_, trans_}, head);
			innT_ = Distance(corrected, tracker);
			innR_ = Turn(corrected, tracker);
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
				return SaveOutput(r, in.hmd);
			}
			const double mask = 1.0 + (prm_.maskGain - 1.0) * detail::Min(1.0, wideA / kMaskFullRate);
			const bool release = safetyExit_ || clockTime_ >= exitDeadline_;
			const double carryDt = detail::Min(frameDt, kBridgeFrameSeconds);
			const double capR = releaseCarry_ ? kBridgeRadiansPerSecond * carryDt
			                    : release     ? kExitReleaseRadiansPerSecond * carryDt
			                                  : prm_.slewRot * mask * frameDt;
			const double capP = releaseCarry_ ? kBridgeMetresPerSecond * carryDt
			                    : release     ? kExitReleaseMetresPerSecond * carryDt
			                                  : prm_.slewPos * mask * frameDt;
			const Vec3 innR = detail::Log(detail::Conj(rot_));
			const Vec3 innT = detail::Sub(pa, detail::Add(detail::Rotate(rot_, pa), trans_));
			Compose(detail::Exp(detail::Limit(innR, capR)), detail::Limit(innT, capP), pa);
			r.updated = true;
			r.capRot = capR;
			r.capPos = capP;
			if (detail::Angle(rot_) < 1.0e-12 && detail::Norm(detail::Sub(pa, detail::Add(detail::Rotate(rot_, pa), trans_))) < 1.0e-12) {
				FinishExit();
				r.out = Apply(qa, pa, in.hmd);
				return r;
			}
			r.out = Apply(qa, pa, in.hmd);
			return SaveOutput(r, in.hmd);
		}

		PairGuard guard_;
		MountVerification returnVerification_;
		double lastTrustedPair_ = -INFINITY;
		double lastObservedTrackerTime_ = -INFINITY;
		double lastPairedTrackerUpper_ = -INFINITY;
		PoseHistory<Pose> referenceHistory_;
		PoseHistory<Pose> trackerHistory_;
		latency::Estimator<latency::Vec3Traits> latency_;
		Pose lastRaw_, lastEye_, lastOutput_, bridgeTracker_;
		bool haveOutput_ = false, bridging_ = false, confirmedBridge_ = false;
		double releaseDeadline_ = INFINITY, lastReleaseTime_ = 0.0;
		Pose bridgeDesired_;
		bool haveBridgeDesired_ = false;
		double bridgeDesiredTime_ = -INFINITY;
		bool releaseCarry_ = false, safetyExit_ = false;
		Pose lastOrigin_, trustedOrigin_, trustedRelation_, proposedBasis_;
		bool haveRawOrigin_ = false, haveOriginAnchor_ = false, wakeVerifyPending_ = false;
		double wakeDeadline_ = INFINITY;
		double originDeadline_ = INFINITY, originMatchSince_ = INFINITY, originTrackerTime_ = -INFINITY, originTrackerUpper_ = -INFINITY,
		       originLastPair_ = -INFINITY;
		double lastBridgeTime_ = 0.0, bridgeTrackerTime_ = -1.0e9;
		bool originTimedOut_ = false;
		bool originEventActive_ = false;
		double notificationHintUntil_ = -INFINITY, handledDiscontinuityUntil_ = -INFINITY;
		double originHintUntil_ = -INFINITY, lastCaptureTime_ = -INFINITY;
		double clockTime_ = -INFINITY, lastHmdTime_ = -INFINITY, lastRenderableHmdTime_ = -INFINITY;
		double pendingDeadline_ = INFINITY, bridgeDeadline_ = INFINITY, exitDeadline_ = INFINITY;
		Params prm_;
		Quat rot_;
		Vec3 trans_;
		bool identity_ = true;
		bool exiting_ = false;
		bool exitDone_ = false;
		bool haveExitTime_ = false;
		bool lastTrackerOk_ = true;
		bool haveW_ = false;
		bool recovering_ = false;
		int count_ = 0;
		double timeUse_ = 0.0;
		double timeTracker_ = 0.0;
		double settleAcc_ = 0.0;
		double bigSeconds_ = 0.0;
		double innT_ = 0.0;
		double innR_ = 0.0;
		double lastPairSkewMs_ = NAN;
		Quat ringQ_[kRing];
		double ringT_[kRing] = {};
		int ringCount_ = 0;
		int ringHead_ = 0;
		Vec3 wPrev_;
		Vec3 wSmooth_;
		Vec3 vSmooth_;
		Pose b_;
		Counters counters_;
	};

}
