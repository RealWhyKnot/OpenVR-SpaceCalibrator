#pragma once

#include "HeadLockFilter.h"
#include "Protocol.h"

#include <cmath>
#include <cstdint>

namespace spacecal {

	inline constexpr double kStalePoseSec = headlock::kPairAgeSeconds;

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
			if (usable) {
				if (time > latestTime_) latestTime_ = time;
				history_.Push(time, sample.pose);
			}
		}

		void NoteRuntimeTracking(bool tracking)
		{
			if (!tracking) DiscardHistory();
			if (tracking && !runtimeTracking_) ++runtimeEpoch_;
			runtimeTracking_ = tracking;
		}

		bool RecoveringOrigin() const { return admission_ == protocol::PoseAdmission::RecoveringOrigin; }

		bool MatchLatest(const PoseCallbacks& target, double now, MatchedPoses& pair) const
		{
			if (RecoveringOrigin() || target.RecoveringOrigin() || !target.runtimeTracking_) return false;
			const Entry* reference = nullptr;
			const Entry* tracking = nullptr;
			if (latestTime_ < target.latestTime_) {
				reference = history_.Nearest(latestTime_);
				tracking = reference ? target.history_.Nearest(reference->time) : nullptr;
			}
			else {
				tracking = target.history_.Nearest(target.latestTime_);
				reference = tracking ? history_.Nearest(tracking->time) : nullptr;
			}
			if (!reference || !tracking || !FreshPosePair(now, reference->time, tracking->time)) return false;
			pair = {reference->pose,  tracking->pose,   reference->time,         tracking->time,
			        basisGeneration_, continuityEpoch_, target.continuityEpoch_, target.runtimeEpoch_};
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
			const Entry* reference = nullptr;
			const Entry* tracking = nullptr;
			if (latestTime_ < target.latestTime_) {
				reference = history_.Nearest(latestTime_, consumedTime_ + headlock::kMinStep);
				if (!reference) return PairAvailability::Waiting;
				tracking = target.history_.Nearest(reference->time, target.consumedTime_ + headlock::kMinStep);
				if (!tracking || !FreshPosePair(now, reference->time, tracking->time)) {
					const auto* candidate =
					    tracking ? tracking : target.history_.Nearest(reference->time, target.consumedTime_ + headlock::kMinStep, INFINITY);
					timing_ = Timing(now, true, reference, candidate);
					return PairAvailability::Skewed;
				}
			}
			else {
				tracking = target.history_.Nearest(target.latestTime_, target.consumedTime_ + headlock::kMinStep);
				if (!tracking) return PairAvailability::Waiting;
				reference = history_.Nearest(tracking->time, consumedTime_ + headlock::kMinStep);
				if (!reference || !FreshPosePair(now, reference->time, tracking->time)) {
					const auto* candidate =
					    reference ? reference : history_.Nearest(tracking->time, consumedTime_ + headlock::kMinStep, INFINITY);
					const auto* shown = candidate ? candidate : history_.Nearest(tracking->time, -INFINITY, INFINITY);
					timing_ = Timing(now, candidate != nullptr, shown, tracking);
					return PairAvailability::Skewed;
				}
			}
			timing_ = Timing(now, true, reference, tracking);
			consumedTime_ = reference->time;
			target.consumedTime_ = tracking->time;
			pair = {reference->pose,  tracking->pose,   reference->time,         tracking->time,
			        basisGeneration_, continuityEpoch_, target.continuityEpoch_, target.runtimeEpoch_};
			return PairAvailability::Fresh;
		}

	private:
		using Entry = headlock::PoseHistory<vr::DriverPose_t>::Entry;

		static PairTiming Timing(double now, bool referenceCandidate, const Entry* reference, const Entry* target)
		{
			PairTiming timing;
			timing.referenceCandidate = referenceCandidate;
			timing.now = now;
			if (target) {
				timing.targetTime = target->time;
				timing.targetOffset = target->pose.poseTimeOffset;
			}
			if (reference) {
				timing.referenceTime = reference->time;
				timing.referenceOffset = reference->pose.poseTimeOffset;
			}
			timing.rejection = ClassifyPairTiming(now, referenceCandidate, timing.referenceTime, timing.targetTime);
			return timing;
		}

		void DiscardHistory()
		{
			gap_ = true;
			history_.Clear();
			latestTime_ = -INFINITY;
		}

		headlock::PoseHistory<vr::DriverPose_t> history_;
		PairTiming timing_;
		double latestTime_ = -INFINITY, consumedTime_ = -INFINITY;
		uint32_t basisGeneration_ = 0, continuityEpoch_ = 0, runtimeEpoch_ = 0;
		protocol::PoseAdmission admission_ = protocol::PoseAdmission::Unavailable;
		bool gap_ = false, runtimeTracking_ = true;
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
