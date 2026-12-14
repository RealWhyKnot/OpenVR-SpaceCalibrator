#pragma once

#include "HeadLockFilter.h"
#include "Protocol.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace spacecal {

	inline constexpr double kStalePoseSec = headlock::kPairAgeSeconds;
	inline constexpr double kMaxInterpBracketSec = 0.05;
	inline constexpr double kMinVelocityDtSec = 1.0e-4;
	inline constexpr double kMaxVelocityDtSec = 0.05;

	inline double DevicePoseTime(double callbackTime, const vr::DriverPose_t& pose)
	{
		return callbackTime + (std::isfinite(pose.poseTimeOffset) ? pose.poseTimeOffset : 0.0);
	}

	enum class PairRejection
	{
		None,
		NoReference,
		ReferenceStale,
		TargetStale,
		PairDelta,
		Count
	};

	inline double PairAgeLimit(double offset, double otherOffset, double lag)
	{
		return kStalePoseSec - (std::min)({0.0, offset, otherOffset + lag});
	}

	inline PairRejection ClassifyPairTiming(double now, bool referenceCandidate, double referenceTime, double targetTime,
	                                        double referenceOffset = 0, double targetOffset = 0, double lag = 0)
	{
		if (!referenceCandidate) return PairRejection::NoReference;
		const auto stale = [now](double time, double ageLimit) {
			return !std::isfinite(now) || !std::isfinite(time) || time > now + kStalePoseSec || time < now - ageLimit;
		};
		if (stale(referenceTime, PairAgeLimit(referenceOffset, targetOffset, lag))) return PairRejection::ReferenceStale;
		if (stale(targetTime, PairAgeLimit(targetOffset, referenceOffset, -lag))) return PairRejection::TargetStale;
		if (std::fabs(referenceTime - (targetTime + lag)) > headlock::kPairSkewSeconds) return PairRejection::PairDelta;
		return PairRejection::None;
	}

	inline bool FreshPosePair(double now, double referenceTime, double targetTime)
	{
		return ClassifyPairTiming(now, true, referenceTime, targetTime) == PairRejection::None;
	}

	inline const char* PairRejectionName(PairRejection rejection)
	{
		switch (rejection) {
			case PairRejection::None: return "paired";
			case PairRejection::NoReference: return "no reference candidate";
			case PairRejection::ReferenceStale: return "reference stale";
			case PairRejection::TargetStale: return "target stale";
			case PairRejection::PairDelta: return "pair delta over limit";
			case PairRejection::Count: break;
		}
		return "unknown";
	}

	struct PairTiming
	{
		PairRejection rejection = PairRejection::None;
		bool referenceCandidate = false;
		double now = NAN, referenceTime = NAN, targetTime = NAN, referenceOffset = NAN, targetOffset = NAN;
		double lag = 0.0;
		bool lagLocked = false;

		double ResidualSeconds() const { return referenceTime - (targetTime + lag); }
	};

	enum class SampleVerdict
	{
		Use,
		Skip,
		Lost
	};

	inline bool QuaternionUsable(const vr::HmdQuaternion_t& q)
	{
		if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) return false;
		const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
		return std::isfinite(norm) && norm > headlock::kMinQuatNorm;
	}

	inline bool PoseIsFinite(const vr::DriverPose_t& pose)
	{
		const double values[] = {pose.vecPosition[0],
		                         pose.vecPosition[1],
		                         pose.vecPosition[2],
		                         pose.vecWorldFromDriverTranslation[0],
		                         pose.vecWorldFromDriverTranslation[1],
		                         pose.vecWorldFromDriverTranslation[2]};
		for (double value : values) {
			if (!std::isfinite(value)) return false;
		}
		return QuaternionUsable(pose.qRotation) && QuaternionUsable(pose.qWorldFromDriverRotation);
	}

	inline SampleVerdict ClassifySamplePose(const vr::DriverPose_t& pose)
	{
		const bool running = pose.result == vr::TrackingResult_Running_OK;
		if (pose.poseIsValid && running) return PoseIsFinite(pose) ? SampleVerdict::Use : SampleVerdict::Skip;
		if (!pose.poseIsValid && !running) return SampleVerdict::Lost;
		return SampleVerdict::Skip;
	}

	inline vr::HmdQuaternion_t SlerpQuaternion(const vr::HmdQuaternion_t& a, const vr::HmdQuaternion_t& b, double u)
	{
		const headlock::Quat qa = headlock::detail::Normalize({a.w, a.x, a.y, a.z});
		headlock::Quat qb = headlock::detail::Normalize({b.w, b.x, b.y, b.z});
		double dot = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
		if (dot < 0.0) {
			qb = {-qb.w, -qb.x, -qb.y, -qb.z};
			dot = -dot;
		}
		dot = (std::min)(dot, 1.0);
		headlock::Quat out;
		if (dot > 0.999999) {
			out = headlock::detail::Normalize(
			    {qa.w + u * (qb.w - qa.w), qa.x + u * (qb.x - qa.x), qa.y + u * (qb.y - qa.y), qa.z + u * (qb.z - qa.z)});
		}
		else {
			const double theta = std::acos(dot);
			const double invSin = 1.0 / std::sin(theta);
			const double w0 = std::sin((1.0 - u) * theta) * invSin;
			const double w1 = std::sin(u * theta) * invSin;
			out = headlock::detail::Normalize({w0 * qa.w + w1 * qb.w, w0 * qa.x + w1 * qb.x, w0 * qa.y + w1 * qb.y, w0 * qa.z + w1 * qb.z});
		}
		return {out.w, out.x, out.y, out.z};
	}

	inline bool InterpolateDriverPose(const vr::DriverPose_t& lo, const vr::DriverPose_t& hi, double u, vr::DriverPose_t& out)
	{
		if (!PoseIsFinite(lo) || !PoseIsFinite(hi) || !std::isfinite(u)) return false;
		const double alpha = std::clamp(u, 0.0, 1.0);
		out = hi;
		if (std::isfinite(lo.poseTimeOffset) && std::isfinite(hi.poseTimeOffset)) {
			out.poseTimeOffset = lo.poseTimeOffset + alpha * (hi.poseTimeOffset - lo.poseTimeOffset);
		}
		out.qRotation = SlerpQuaternion(lo.qRotation, hi.qRotation, alpha);
		for (int i = 0; i < 3; ++i) {
			out.vecPosition[i] = lo.vecPosition[i] + alpha * (hi.vecPosition[i] - lo.vecPosition[i]);
		}
		const bool worldRotDiffers = lo.qWorldFromDriverRotation.w != hi.qWorldFromDriverRotation.w ||
		                             lo.qWorldFromDriverRotation.x != hi.qWorldFromDriverRotation.x ||
		                             lo.qWorldFromDriverRotation.y != hi.qWorldFromDriverRotation.y ||
		                             lo.qWorldFromDriverRotation.z != hi.qWorldFromDriverRotation.z;
		if (worldRotDiffers) {
			out.qWorldFromDriverRotation = SlerpQuaternion(lo.qWorldFromDriverRotation, hi.qWorldFromDriverRotation, alpha);
		}
		const bool worldTransDiffers = lo.vecWorldFromDriverTranslation[0] != hi.vecWorldFromDriverTranslation[0] ||
		                               lo.vecWorldFromDriverTranslation[1] != hi.vecWorldFromDriverTranslation[1] ||
		                               lo.vecWorldFromDriverTranslation[2] != hi.vecWorldFromDriverTranslation[2];
		if (worldTransDiffers) {
			for (int i = 0; i < 3; ++i) {
				out.vecWorldFromDriverTranslation[i] = lo.vecWorldFromDriverTranslation[i] +
				                                       alpha * (hi.vecWorldFromDriverTranslation[i] - lo.vecWorldFromDriverTranslation[i]);
			}
		}
		return PoseIsFinite(out);
	}

	inline headlock::Pose DriverPoseWorld(const vr::DriverPose_t& pose)
	{
		const headlock::Quat qwd = headlock::detail::Normalize({pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x,
		                                                        pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z});
		const headlock::Quat ql = headlock::detail::Normalize({pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z});
		const headlock::Vec3 twd{pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1],
		                         pose.vecWorldFromDriverTranslation[2]};
		const headlock::Vec3 tl{pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]};
		return {headlock::detail::Normalize(headlock::detail::Mul(qwd, ql)), headlock::detail::Add(twd, headlock::detail::Rotate(qwd, tl))};
	}

	inline bool ComputePoseVelocity(double t0, const vr::DriverPose_t& p0, double t1, const vr::DriverPose_t& p1, double& angVelRad,
	                                double& linVelMps)
	{
		const double dt = t1 - t0;
		if (!std::isfinite(dt) || dt < kMinVelocityDtSec || dt > kMaxVelocityDtSec) return false;
		if (!PoseIsFinite(p0) || !PoseIsFinite(p1)) return false;
		const headlock::Pose w0 = DriverPoseWorld(p0);
		const headlock::Pose w1 = DriverPoseWorld(p1);
		const double omega = headlock::Turn(w0, w1) / dt;
		const double speed = headlock::Distance(w0, w1) / dt;
		if (!std::isfinite(omega) || !std::isfinite(speed)) return false;
		angVelRad = (std::max)(0.0, omega);
		linVelMps = (std::max)(0.0, speed);
		return true;
	}

	enum class PairAvailability
	{
		Gap,
		Waiting,
		Fresh,
		Skewed
	};

	struct MatchedPoses
	{
		vr::DriverPose_t reference, target;
		double referenceTime = 0.0, targetTime = 0.0;
		uint32_t referenceBasisGeneration = 0, referenceEpoch = 0, targetEpoch = 0, targetRuntimeEpoch = 0;
		double refAngVelRad = 0.0;
		double targetAngVelRad = 0.0;
		double refLinVelMps = 0.0;
		double targetLinVelMps = 0.0;
	};

	class PoseCallbacks
	{
	public:
		void Push(double callbackTime, const protocol::DriverPoseShmem::AugmentedPose& sample)
		{
			const double time = DevicePoseTime(callbackTime, sample.pose);
			const bool usable = sample.admission == protocol::PoseAdmission::Ready && std::isfinite(callbackTime) &&
			                    headlock::ValidPoseOffset(sample.pose.poseTimeOffset) && sample.pose.deviceIsConnected &&
			                    ClassifySamplePose(sample.pose) == SampleVerdict::Use;
			if (!usable || (std::isfinite(latestTime_) && time - latestTime_ > kStalePoseSec) ||
			    sample.referenceBasisGeneration != basisGeneration_ || sample.continuityEpoch != continuityEpoch_)
				DiscardHistory();
			basisGeneration_ = sample.referenceBasisGeneration;
			continuityEpoch_ = sample.continuityEpoch;
			admission_ = sample.admission;
			const bool outOfRange = !usable && sample.pose.deviceIsConnected && sample.pose.result == vr::TrackingResult_Running_OutOfRange;
			if (outOfRange) {
				driverOutOfRange_ = true;
				if (std::isfinite(callbackTime)) lastDriverOutOfRange_ = callbackTime;
			}
			else if (usable) {
				driverOutOfRange_ = false;
				if (std::isfinite(callbackTime)) {
					lastDriverReady_ = callbackTime;
					lastCallbackTime_ = callbackTime;
				}
				if (time > latestTime_) latestTime_ = time;
				history_.Push(time, sample.pose);
				double speed = 0.0;
				if (speedRing_.CanPush(time - 0.015) && history_.CentralAngularSpeed(time - 0.015, 0.015, speed))
					speedRing_.Push(time - 0.015, speed);
			}
			else {
				driverOutOfRange_ = false;
			}
		}

		void NoteRuntimeTracking(const vr::TrackedDevicePose_t& runtime, double now = NAN)
		{
			constexpr double kRuntimeOcclusionGraceSec = 0.50;
			constexpr double kDriverOutOfRangeMemorySec = 0.25;
			constexpr double kDriverQuietGraceSec = 0.025;
			runtimeTracking_ =
			    runtime.bDeviceIsConnected && runtime.bPoseIsValid && runtime.eTrackingResult == vr::TrackingResult_Running_OK;
			if (!runtimeTracking_) {
				const bool runtimeOutOfRange =
				    runtime.bDeviceIsConnected && !runtime.bPoseIsValid && runtime.eTrackingResult == vr::TrackingResult_Running_OutOfRange;
				bool sameOcclusion = driverOutOfRange_ && runtimeOutOfRange;
				if (std::isfinite(now)) {
					if (!std::isfinite(runtimeOutOfRangeSince_)) {
						runtimeOutOfRangeSince_ = now;
						occlusionMatchedDriver_ = false;
					}
					const double duration = now - runtimeOutOfRangeSince_;
					const bool recentDriverOutOfRange =
					    std::isfinite(lastDriverOutOfRange_) && now - lastDriverOutOfRange_ <= kDriverOutOfRangeMemorySec;
					const bool driverQuiet = !std::isfinite(lastDriverReady_) || now - lastDriverReady_ > kDriverQuietGraceSec;
					if (driverOutOfRange_ || recentDriverOutOfRange || driverQuiet) occlusionMatchedDriver_ = true;
					sameOcclusion = runtimeOutOfRange && duration <= kRuntimeOcclusionGraceSec && occlusionMatchedDriver_;
				}
				runtimeBreak_ |= !sameOcclusion;
				DiscardHistory();
			}
			else {
				runtimeOutOfRangeSince_ = INFINITY;
				occlusionMatchedDriver_ = false;
				if (runtimeBreak_) {
					++runtimeEpoch_;
					runtimeBreak_ = false;
				}
			}
		}

		bool RecoveringOrigin() const { return admission_ == protocol::PoseAdmission::RecoveringOrigin; }
		double EstimatedLagSeconds() const { return lagEstimator_.Locked() ? lagEstimator_.Lag() : 0.0; }

		bool MatchLatest(const PoseCallbacks& target, double now, MatchedPoses& pair) const
		{
			PairTiming timing;
			return FindPair(target, now, pair, timing, false) == PairAvailability::Fresh;
		}

		const PairTiming& LastTiming() const { return timing_; }

		PairAvailability Match(PoseCallbacks& target, double now, MatchedPoses& pair)
		{
			timing_ = {};
			if (gap_ || target.gap_ || !target.runtimeTracking_) {
				gap_ = target.gap_ = false;
				return PairAvailability::Gap;
			}
			if (!CallbacksFresh(target, now)) return PairAvailability::Gap;
			UpdateLagEstimate(target, now);
			const auto result = FindPair(target, now, pair, timing_, true);
			if (result == PairAvailability::Fresh) {
				consumedTime_ = timing_.referenceTime;
				target.consumedTime_ = timing_.targetTime;
			}
			return result;
		}

	private:
		struct Entry
		{
			double time = 0.0;
			vr::DriverPose_t pose{};
		};

		class DriverPoseHistory
		{
		public:
			void Clear() { count_ = 0; }

			void Push(double time, const vr::DriverPose_t& pose)
			{
				if (count_ > 0 && time <= At(0).time) return;
				entries_[next_] = {time, pose};
				next_ = (next_ + 1) % entries_.size();
				if (count_ < entries_.size()) ++count_;
			}

			const Entry* Nearest(double time, double minimum = -INFINITY, double limit = headlock::kPairSkewSeconds,
			                     std::size_t* ageOut = nullptr) const
			{
				double skew = limit;
				const Entry* nearest = nullptr;
				std::size_t nearestAge = 0;
				for (std::size_t i = 0; i < count_; ++i) {
					const Entry& entry = At(i);
					const double distance = std::fabs(entry.time - time);
					if (entry.time >= minimum && distance <= skew) {
						nearest = &entry;
						nearestAge = i;
						skew = distance;
					}
					if (entry.time <= time) break;
				}
				if (ageOut && nearest) *ageOut = nearestAge;
				return nearest;
			}

			bool InterpolateAt(double time, vr::DriverPose_t& out, double& angVelRad, double& linVelMps) const
			{
				angVelRad = 0.0;
				linVelMps = 0.0;
				if (count_ == 0 || !std::isfinite(time)) return false;
				const Entry* hi = nullptr;
				const Entry* lo = nullptr;
				std::size_t hiAge = 0;
				for (std::size_t i = 0; i < count_; ++i) {
					const Entry& entry = At(i);
					if (entry.time > time) {
						hi = &entry;
						hiAge = i;
					}
					else if (entry.time == time) {
						if (!PoseIsFinite(entry.pose)) return false;
						out = entry.pose;
						VelocityAtAge(i, angVelRad, linVelMps);
						return true;
					}
					else {
						lo = &entry;
						break;
					}
				}
				if (!lo || !hi) return false;
				const double dt = hi->time - lo->time;
				if (!(dt > 0.0) || dt > kMaxInterpBracketSec) return false;
				if (!PoseIsFinite(lo->pose) || !PoseIsFinite(hi->pose)) return false;
				const headlock::Pose wLo = DriverPoseWorld(lo->pose);
				const headlock::Pose wHi = DriverPoseWorld(hi->pose);
				if (headlock::Distance(wLo, wHi) > 0.25 || headlock::Turn(wLo, wHi) > 30.0 * headlock::kDeg) return false;
				const double u = (time - lo->time) / dt;
				if (!InterpolateDriverPose(lo->pose, hi->pose, u, out)) return false;
				if (!ComputePoseVelocity(lo->time, lo->pose, hi->time, hi->pose, angVelRad, linVelMps)) {
					VelocityAtAge(hiAge, angVelRad, linVelMps);
				}
				return true;
			}

			void VelocityAtAge(std::size_t age, double& angVelRad, double& linVelMps) const
			{
				angVelRad = 0.0;
				linVelMps = 0.0;
				if (age >= count_ || count_ < 2) return;
				if (age > 0 && age + 1 < count_) {
					const Entry& prev = At(age + 1);
					const Entry& next = At(age - 1);
					if (ComputePoseVelocity(prev.time, prev.pose, next.time, next.pose, angVelRad, linVelMps)) return;
				}
				if (age + 1 < count_) {
					const Entry& prev = At(age + 1);
					const Entry& cur = At(age);
					if (ComputePoseVelocity(prev.time, prev.pose, cur.time, cur.pose, angVelRad, linVelMps)) return;
				}
				if (age > 0) {
					const Entry& cur = At(age);
					const Entry& next = At(age - 1);
					if (ComputePoseVelocity(cur.time, cur.pose, next.time, next.pose, angVelRad, linVelMps)) return;
				}
			}

			bool CentralAngularSpeed(double time, double halfWindow, double& speedRad) const
			{
				vr::DriverPose_t a{}, b{};
				double dummyAng = 0.0, dummyLin = 0.0;
				if (!InterpolateAt(time - halfWindow, a, dummyAng, dummyLin) || !InterpolateAt(time + halfWindow, b, dummyAng, dummyLin))
					return false;
				const headlock::Pose wa = DriverPoseWorld(a);
				const headlock::Pose wb = DriverPoseWorld(b);
				const double ang = headlock::Turn(wa, wb);
				if (!std::isfinite(ang) || ang > 30.0 * headlock::kDeg) return false;
				speedRad = ang / (2.0 * halfWindow);
				return true;
			}

		private:
			const Entry& At(std::size_t age) const { return entries_[(next_ + entries_.size() - 1 - age) % entries_.size()]; }

			std::array<Entry, 256> entries_;
			std::size_t next_ = 0, count_ = 0;
		};

		bool CallbacksFresh(const PoseCallbacks& target, double now) const
		{
			return std::isfinite(lastCallbackTime_) && std::isfinite(target.lastCallbackTime_) &&
			       std::fabs(now - lastCallbackTime_) <= kStalePoseSec && std::fabs(now - target.lastCallbackTime_) <= kStalePoseSec;
		}

		PairAvailability FindPair(const PoseCallbacks& target, double now, MatchedPoses& pair, PairTiming& timing, bool consume) const
		{
			if (RecoveringOrigin() || target.RecoveringOrigin() || !target.runtimeTracking_ || !CallbacksFresh(target, now))
				return PairAvailability::Gap;
			timing.now = now;
			timing.lagLocked = lagTarget_ == &target && lagEstimator_.Locked();
			timing.lag = timing.lagLocked ? lagEstimator_.Lag() : 0.0;
			const bool anchorReference = latestTime_ < target.latestTime_ + timing.lag;
			const auto& anchor = anchorReference ? *this : target;
			const auto& other = anchorReference ? target : *this;
			const double anchorMin = consume ? anchor.consumedTime_ + headlock::kMinStep : -INFINITY;
			const double otherMin = consume ? other.consumedTime_ + headlock::kMinStep : -INFINITY;
			std::size_t anchorAge = 0;
			const Entry* first = anchor.history_.Nearest(anchor.latestTime_, anchorMin, headlock::kPairSkewSeconds, &anchorAge);
			if (!first) return PairAvailability::Waiting;

			const double want = first->time + (anchorReference ? -timing.lag : timing.lag);
			double firstAngular = 0.0, firstLinear = 0.0, otherAngular = 0.0, otherLinear = 0.0;
			Entry interpolated;
			const Entry* second = nullptr;
			if (want >= otherMin && other.history_.InterpolateAt(want, interpolated.pose, otherAngular, otherLinear)) {
				interpolated.time = want;
				second = &interpolated;
			}
			else {
				std::size_t otherAge = 0;
				second = other.history_.Nearest(want, otherMin, INFINITY, &otherAge);
				if (second) other.history_.VelocityAtAge(otherAge, otherAngular, otherLinear);
			}

			timing.referenceCandidate = anchorReference || second;
			const Entry* reference = anchorReference ? first : second;
			const Entry* tracking = anchorReference ? second : first;
			if (!reference) reference = history_.Nearest(want, -INFINITY, INFINITY);
			if (reference) {
				timing.referenceTime = reference->time;
				timing.referenceOffset = reference->pose.poseTimeOffset;
			}
			if (tracking) {
				timing.targetTime = tracking->time;
				timing.targetOffset = tracking->pose.poseTimeOffset;
			}
			timing.rejection = ClassifyPairTiming(now, timing.referenceCandidate, timing.referenceTime, timing.targetTime,
			                                      timing.referenceOffset, timing.targetOffset, timing.lag);
			if (!reference || !tracking || timing.rejection != PairRejection::None) return PairAvailability::Skewed;

			anchor.history_.VelocityAtAge(anchorAge, firstAngular, firstLinear);
			pair = {reference->pose,
			        tracking->pose,
			        reference->time,
			        tracking->time + timing.lag,
			        basisGeneration_,
			        continuityEpoch_,
			        target.continuityEpoch_,
			        target.runtimeEpoch_,
			        anchorReference ? firstAngular : otherAngular,
			        anchorReference ? otherAngular : firstAngular,
			        anchorReference ? firstLinear : otherLinear,
			        anchorReference ? otherLinear : firstLinear};
			return PairAvailability::Fresh;
		}

		void UpdateLagEstimate(const PoseCallbacks& target, double now)
		{
			if (lagTarget_ != &target) {
				lagTarget_ = &target;
				lagEstimator_.Reset();
				lastRefSpeedTime_ = -INFINITY;
				lastTargetSpeedTime_ = -INFINITY;
			}
			for (std::size_t i = speedRing_.FirstAfter(lastRefSpeedTime_); i < speedRing_.Count(); ++i) {
				const auto& s = speedRing_.At(i);
				lagEstimator_.PushReference(s.t, s.v);
				lastRefSpeedTime_ = s.t;
			}
			for (std::size_t i = target.speedRing_.FirstAfter(lastTargetSpeedTime_); i < target.speedRing_.Count(); ++i) {
				const auto& s = target.speedRing_.At(i);
				lagEstimator_.PushTracker(s.t, s.v);
				lastTargetSpeedTime_ = s.t;
			}
			lagEstimator_.Update(now, 0.004);
		}

		void DiscardHistory()
		{
			gap_ = true;
			history_.Clear();
			speedRing_.Clear();
			lagEstimator_.ClearBuffers();
			latestTime_ = -INFINITY;
			lastCallbackTime_ = -INFINITY;
		}

		DriverPoseHistory history_;
		latency::SignalRing<latency::ScalarTraits> speedRing_;
		latency::Estimator<latency::ScalarTraits> lagEstimator_;
		const PoseCallbacks* lagTarget_ = nullptr;
		PairTiming timing_;
		double latestTime_ = -INFINITY, lastCallbackTime_ = -INFINITY, consumedTime_ = -INFINITY;
		double lastRefSpeedTime_ = -INFINITY, lastTargetSpeedTime_ = -INFINITY;
		double lastDriverOutOfRange_ = -INFINITY, lastDriverReady_ = -INFINITY, runtimeOutOfRangeSince_ = INFINITY;
		uint32_t basisGeneration_ = 0, continuityEpoch_ = 0, runtimeEpoch_ = 0;
		protocol::PoseAdmission admission_ = protocol::PoseAdmission::Unavailable;
		bool gap_ = false, runtimeTracking_ = true;
		bool driverOutOfRange_ = false, runtimeBreak_ = false, occlusionMatchedDriver_ = false;
	};

	inline const char* SampleVerdictName(SampleVerdict verdict)
	{
		switch (verdict) {
			case SampleVerdict::Use: return "ok";
			case SampleVerdict::Skip: return "skipped";
			case SampleVerdict::Lost: return "lost";
		}
		return "unknown";
	}

	inline void ApplyRuntimePoseState(vr::DriverPose_t& pose, bool runtimeConnected, bool runtimePoseValid,
	                                  vr::ETrackingResult runtimeResult)
	{
		if (runtimeConnected && runtimePoseValid && runtimeResult == vr::TrackingResult_Running_OK) return;
		pose.deviceIsConnected = runtimeConnected;
		pose.poseIsValid = false;
		pose.result = runtimeResult;
	}

	inline void MarkPoseIfStale(vr::DriverPose_t& pose, double lastSampleSec, double nowSec)
	{
		if (nowSec - lastSampleSec <= kStalePoseSec) return;
		pose.poseIsValid = false;
		if (pose.result == vr::TrackingResult_Running_OK) pose.result = vr::TrackingResult_Running_OutOfRange;
	}

}
