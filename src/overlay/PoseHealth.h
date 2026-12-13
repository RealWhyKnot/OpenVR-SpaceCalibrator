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

	inline bool FreshPosePair(double now, double referenceTime, double targetTime)
	{
		return std::isfinite(referenceTime) && std::isfinite(targetTime) && std::fabs(now - referenceTime) <= headlock::kPairAgeSeconds &&
		       std::fabs(now - targetTime) <= headlock::kPairAgeSeconds &&
		       std::fabs(referenceTime - targetTime) <= headlock::kPairSkewSeconds;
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

	inline PairRejection ClassifyPairTiming(double now, bool referenceCandidate, double referenceTime, double targetTime)
	{
		if (!referenceCandidate) return PairRejection::NoReference;
		if (!std::isfinite(referenceTime) || std::fabs(now - referenceTime) > headlock::kPairAgeSeconds)
			return PairRejection::ReferenceStale;
		if (!std::isfinite(targetTime) || std::fabs(now - targetTime) > headlock::kPairAgeSeconds) return PairRejection::TargetStale;
		if (std::fabs(referenceTime - targetTime) > headlock::kPairSkewSeconds) return PairRejection::PairDelta;
		return PairRejection::None;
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
			const bool usable = sample.admission == protocol::PoseAdmission::Ready && std::fabs(time - callbackTime) <= kStalePoseSec &&
			                    sample.pose.deviceIsConnected && ClassifySamplePose(sample.pose) == SampleVerdict::Use;
			if (!usable || (std::isfinite(latestTime_) && time - latestTime_ > kStalePoseSec) ||
			    sample.referenceBasisGeneration != basisGeneration_ || sample.continuityEpoch != continuityEpoch_)
				DiscardHistory();
			basisGeneration_ = sample.referenceBasisGeneration;
			continuityEpoch_ = sample.continuityEpoch;
			admission_ = sample.admission;
			driverOutOfRange_ = sample.admission == protocol::PoseAdmission::Unavailable && sample.pose.deviceIsConnected &&
			                    !sample.pose.poseIsValid && sample.pose.result == vr::TrackingResult_Running_OutOfRange;
			if (usable) {
				if (time > latestTime_) latestTime_ = time;
				history_.Push(time, sample.pose);
			}
		}

		void NoteRuntimeTracking(const vr::TrackedDevicePose_t& runtime)
		{
			runtimeTracking_ =
			    runtime.bDeviceIsConnected && runtime.bPoseIsValid && runtime.eTrackingResult == vr::TrackingResult_Running_OK;
			if (!runtimeTracking_) {
				const bool sameOcclusion = driverOutOfRange_ && runtime.bDeviceIsConnected && !runtime.bPoseIsValid &&
				                           runtime.eTrackingResult == vr::TrackingResult_Running_OutOfRange;
				runtimeBreak_ |= !sameOcclusion;
				DiscardHistory();
			}
			else if (runtimeBreak_) {
				++runtimeEpoch_;
				runtimeBreak_ = false;
			}
		}

		bool RecoveringOrigin() const { return admission_ == protocol::PoseAdmission::RecoveringOrigin; }

		bool MatchLatest(const PoseCallbacks& target, double now, MatchedPoses& pair) const
		{
			if (RecoveringOrigin() || target.RecoveringOrigin() || !target.runtimeTracking_) return false;
			vr::DriverPose_t refPose{};
			vr::DriverPose_t targetPose{};
			double refTime = 0.0, targetTime = 0.0;
			double refAngVel = 0.0, refLinVel = 0.0;
			double targetAngVel = 0.0, targetLinVel = 0.0;
			if (latestTime_ < target.latestTime_) {
				std::size_t refAge = 0;
				const Entry* reference = history_.Nearest(latestTime_, -INFINITY, headlock::kPairSkewSeconds, &refAge);
				if (!reference) return false;
				refPose = reference->pose;
				refTime = reference->time;
				history_.VelocityAtAge(refAge, refAngVel, refLinVel);
				if (target.history_.InterpolateAt(refTime, targetPose, targetAngVel, targetLinVel)) {
					targetTime = refTime;
					if (!FreshPosePair(now, refTime, targetTime)) return false;
				}
				else {
					std::size_t tgtAge = 0;
					const Entry* tracking = target.history_.Nearest(refTime, -INFINITY, headlock::kPairSkewSeconds, &tgtAge);
					if (!tracking || !FreshPosePair(now, refTime, tracking->time)) return false;
					targetPose = tracking->pose;
					targetTime = tracking->time;
					target.history_.VelocityAtAge(tgtAge, targetAngVel, targetLinVel);
				}
			}
			else {
				std::size_t tgtAge = 0;
				const Entry* tracking = target.history_.Nearest(target.latestTime_, -INFINITY, headlock::kPairSkewSeconds, &tgtAge);
				if (!tracking) return false;
				targetPose = tracking->pose;
				targetTime = tracking->time;
				target.history_.VelocityAtAge(tgtAge, targetAngVel, targetLinVel);
				if (history_.InterpolateAt(targetTime, refPose, refAngVel, refLinVel)) {
					refTime = targetTime;
					if (!FreshPosePair(now, refTime, targetTime)) return false;
				}
				else {
					std::size_t refAge = 0;
					const Entry* reference = history_.Nearest(targetTime, -INFINITY, headlock::kPairSkewSeconds, &refAge);
					if (!reference || !FreshPosePair(now, reference->time, targetTime)) return false;
					refPose = reference->pose;
					refTime = reference->time;
					history_.VelocityAtAge(refAge, refAngVel, refLinVel);
				}
			}
			pair = {refPose,
			        targetPose,
			        refTime,
			        targetTime,
			        basisGeneration_,
			        continuityEpoch_,
			        target.continuityEpoch_,
			        target.runtimeEpoch_,
			        refAngVel,
			        targetAngVel,
			        refLinVel,
			        targetLinVel};
			return true;
		}

		const PairTiming& LastTiming() const { return timing_; }

		PairAvailability Match(PoseCallbacks& target, double now, MatchedPoses& pair)
		{
			timing_ = {};
			if (gap_ || target.gap_ || !target.runtimeTracking_) {
				gap_ = target.gap_ = false;
				return PairAvailability::Gap;
			}
			if (std::fabs(now - latestTime_) > kStalePoseSec || std::fabs(now - target.latestTime_) > kStalePoseSec)
				return PairAvailability::Gap;
			vr::DriverPose_t refPose{};
			vr::DriverPose_t targetPose{};
			double refTime = 0.0, targetTime = 0.0;
			double refAngVel = 0.0, refLinVel = 0.0;
			double targetAngVel = 0.0, targetLinVel = 0.0;
			if (latestTime_ < target.latestTime_) {
				std::size_t refAge = 0;
				const Entry* reference =
				    history_.Nearest(latestTime_, consumedTime_ + headlock::kMinStep, headlock::kPairSkewSeconds, &refAge);
				if (!reference) return PairAvailability::Waiting;
				refPose = reference->pose;
				refTime = reference->time;
				history_.VelocityAtAge(refAge, refAngVel, refLinVel);
				const bool targetStepOk = refTime >= target.consumedTime_ + headlock::kMinStep;
				if (targetStepOk && target.history_.InterpolateAt(refTime, targetPose, targetAngVel, targetLinVel) &&
				    FreshPosePair(now, refTime, refTime)) {
					targetTime = refTime;
				}
				else {
					std::size_t tgtAge = 0;
					const Entry* tracking =
					    target.history_.Nearest(refTime, target.consumedTime_ + headlock::kMinStep, headlock::kPairSkewSeconds, &tgtAge);
					if (!tracking || !FreshPosePair(now, refTime, tracking->time)) {
						const auto* candidate =
						    tracking ? tracking : target.history_.Nearest(refTime, target.consumedTime_ + headlock::kMinStep, INFINITY);
						timing_ = Timing(now, true, reference, candidate);
						return PairAvailability::Skewed;
					}
					targetPose = tracking->pose;
					targetTime = tracking->time;
					target.history_.VelocityAtAge(tgtAge, targetAngVel, targetLinVel);
				}
			}
			else {
				std::size_t tgtAge = 0;
				const Entry* tracking = target.history_.Nearest(target.latestTime_, target.consumedTime_ + headlock::kMinStep,
				                                                headlock::kPairSkewSeconds, &tgtAge);
				if (!tracking) return PairAvailability::Waiting;
				targetPose = tracking->pose;
				targetTime = tracking->time;
				target.history_.VelocityAtAge(tgtAge, targetAngVel, targetLinVel);
				const bool refStepOk = targetTime >= consumedTime_ + headlock::kMinStep;
				if (refStepOk && history_.InterpolateAt(targetTime, refPose, refAngVel, refLinVel) &&
				    FreshPosePair(now, targetTime, targetTime)) {
					refTime = targetTime;
				}
				else {
					std::size_t refAge = 0;
					const Entry* reference =
					    history_.Nearest(targetTime, consumedTime_ + headlock::kMinStep, headlock::kPairSkewSeconds, &refAge);
					if (!reference || !FreshPosePair(now, reference->time, targetTime)) {
						const auto* candidate =
						    reference ? reference : history_.Nearest(targetTime, consumedTime_ + headlock::kMinStep, INFINITY);
						const auto* shown = candidate ? candidate : history_.Nearest(targetTime, -INFINITY, INFINITY);
						timing_ = Timing(now, candidate != nullptr, shown, tracking);
						return PairAvailability::Skewed;
					}
					refPose = reference->pose;
					refTime = reference->time;
					history_.VelocityAtAge(refAge, refAngVel, refLinVel);
				}
			}
			timing_ = TimingValues(now, true, refTime, refPose.poseTimeOffset, targetTime, targetPose.poseTimeOffset);
			consumedTime_ = refTime;
			target.consumedTime_ = targetTime;
			pair = {refPose,
			        targetPose,
			        refTime,
			        targetTime,
			        basisGeneration_,
			        continuityEpoch_,
			        target.continuityEpoch_,
			        target.runtimeEpoch_,
			        refAngVel,
			        targetAngVel,
			        refLinVel,
			        targetLinVel};
			return PairAvailability::Fresh;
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

		private:
			const Entry& At(std::size_t age) const { return entries_[(next_ + entries_.size() - 1 - age) % entries_.size()]; }

			std::array<Entry, 128> entries_;
			std::size_t next_ = 0, count_ = 0;
		};

		static PairTiming TimingValues(double now, bool referenceCandidate, double referenceTime, double referenceOffset, double targetTime,
		                               double targetOffset)
		{
			PairTiming timing;
			timing.referenceCandidate = referenceCandidate;
			timing.now = now;
			timing.referenceTime = referenceTime;
			timing.referenceOffset = referenceOffset;
			timing.targetTime = targetTime;
			timing.targetOffset = targetOffset;
			timing.rejection = ClassifyPairTiming(now, referenceCandidate, timing.referenceTime, timing.targetTime);
			return timing;
		}

		static PairTiming Timing(double now, bool referenceCandidate, const Entry* reference, const Entry* target)
		{
			return TimingValues(now, referenceCandidate, reference ? reference->time : NAN,
			                    reference ? reference->pose.poseTimeOffset : NAN, target ? target->time : NAN,
			                    target ? target->pose.poseTimeOffset : NAN);
		}

		void DiscardHistory()
		{
			gap_ = true;
			history_.Clear();
			latestTime_ = -INFINITY;
		}

		DriverPoseHistory history_;
		PairTiming timing_;
		double latestTime_ = -INFINITY, consumedTime_ = -INFINITY;
		uint32_t basisGeneration_ = 0, continuityEpoch_ = 0, runtimeEpoch_ = 0;
		protocol::PoseAdmission admission_ = protocol::PoseAdmission::Unavailable;
		bool gap_ = false, runtimeTracking_ = true;
		bool driverOutOfRange_ = false, runtimeBreak_ = false;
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
