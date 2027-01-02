#pragma once

#include "Protocol.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

namespace spacecal {

	enum class CalibrationMode
	{
		Continuous = 0,
		HeadLock = 1
	};

	inline const char* CalibrationModeKey(CalibrationMode mode)
	{
		return mode == CalibrationMode::HeadLock ? "head_lock" : "continuous";
	}

	inline bool ParseCalibrationMode(const std::string& text, CalibrationMode& mode)
	{
		if (text == "continuous") {
			mode = CalibrationMode::Continuous;
			return true;
		}
		if (text == "head_lock") {
			mode = CalibrationMode::HeadLock;
			return true;
		}
		return false;
	}

	enum class HeadLockPhase
	{
		Off,
		Engaging,
		Locked,
		Handback
	};

	enum class HeadLockStage
	{
		Off,
		LearningMount,
		Settling,
		RelockHold,
		Locked,
		Handback
	};

	enum class HeadLockFallback
	{
		None,
		UserStopped,
		ModeChanged,
		MountReplaced,
		MountSlipped,
		OutputLimit,
		MountUnverified,
		OriginUnverified
	};

	inline const char* HeadLockFallbackName(HeadLockFallback why)
	{
		switch (why) {
			case HeadLockFallback::UserStopped: return "stopped by the user";
			case HeadLockFallback::ModeChanged: return "mode changed";
			case HeadLockFallback::MountReplaced: return "mount estimate replaced";
			case HeadLockFallback::MountSlipped: return "mount slipped";
			case HeadLockFallback::MountUnverified: return "mount could not be verified";
			case HeadLockFallback::OriginUnverified: return "headset origin could not be verified after standby";
			case HeadLockFallback::OutputLimit: return "headset correction reached its safety limit";
			default: return "none";
		}
	}

	inline const char* HeadLockPhaseName(HeadLockPhase phase)
	{
		switch (phase) {
			case HeadLockPhase::Engaging: return "engaging";
			case HeadLockPhase::Locked: return "locked";
			case HeadLockPhase::Handback: return "handback";
			default: return "off";
		}
	}

	inline const char* HeadLockDriverStateName(uint8_t state)
	{
		switch (state) {
			case protocol::HeadLockLocking: return "locking";
			case protocol::HeadLockLocked: return "locked";
			case protocol::HeadLockHolding: return "holding";
			case protocol::HeadLockExiting: return "exiting";
			default: return "off";
		}
	}

	inline const char* HeadLockHoldReasonName(uint8_t reason)
	{
		switch (reason) {
			case protocol::HeadLockReasonTrackerLost: return "tracker lost";
			case protocol::HeadLockReasonTrackerStale: return "tracker stale";
			case protocol::HeadLockReasonSettling: return "settling";
			case protocol::HeadLockReasonHmdInvalid: return "headset pose invalid";
			case protocol::HeadLockReasonOriginPending: return "origin change pending";
			case protocol::HeadLockReasonTrackerQuarantine: return "tracker quarantined";
			case protocol::HeadLockReasonOriginRecovery: return "origin recovery";
			case protocol::HeadLockReasonVerifyingReturn: return "verifying mount on return";
			case protocol::HeadLockReasonMountUnverified: return "mount unverified";
			case protocol::HeadLockReasonOriginUnverified: return "headset origin unverified";
			case protocol::HeadLockReasonPairSkew: return "pose timestamps skewed";
			case protocol::HeadLockReasonOutputLimit: return "headset correction reached its safety limit";
			default: return "none";
		}
	}

	struct HeadLockReport
	{
		CalibrationMode mode = CalibrationMode::Continuous;
		HeadLockPhase phase = HeadLockPhase::Off;
		HeadLockStage stage = HeadLockStage::Off;
		double stageSeconds = 0.0;
		uint8_t driverState = protocol::HeadLockOff;
		uint8_t holdReason = protocol::HeadLockReasonNone;
		bool driverStatusValid = false;
		float deltaMm = 0.0f;
		float deltaDeg = 0.0f;
		float trackerAgeMs = 0.0f;
		HeadLockFallback lastFallback = HeadLockFallback::None;
		double secondsSinceFallback = 0.0;
		double relockWaitSeconds = 0.0;
		double slipMm = 0.0;
		double slipDeg = 0.0;
		double sigmaRotDeg = INFINITY;
		double sigmaPosMm = INFINITY;
		bool settled = false;
	};

	struct HeadLockObservation
	{
		double time = 0.0;
		bool running = false;
		bool filterActive = false;
		bool batchOk = true;
		long long batchCount = 0;
		bool restarted = false;
		bool mountReplaced = false;
		bool mountVerified = true;
		Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
		Eigen::AffineCompact3d mount = Eigen::AffineCompact3d::Identity();
		double sigmaRotDeg = INFINITY;
		double sigmaPosMm = INFINITY;
		bool havePair = false;
		bool suspectPair = false;
		Eigen::AffineCompact3d hmd = Eigen::AffineCompact3d::Identity();
		Eigen::AffineCompact3d tracker = Eigen::AffineCompact3d::Identity();
	};

	class HeadLockController
	{
	public:
		static constexpr int kSettleBatches = 4;
		static constexpr double kSettleSigmaRotDeg = 1.0;
		static constexpr double kSettleSigmaPosMm = 30.0;
		static constexpr double kSettleStepRotDeg = 0.05;
		static constexpr double kSettleStepPosMm = 1.5;
		static constexpr double kSlipRotDeg = 2.0;
		static constexpr double kSlipPosMm = 15.0;
		static constexpr int kSlipBatches = 20;
		static constexpr double kRelockBaseSeconds = 30.0;
		static constexpr double kRelockMaxSeconds = 240.0;
		static constexpr double kRelockWindowSeconds = 600.0;
		static constexpr double kHandbackMinSeconds = 1.0;
		static constexpr double kHandbackMaxSeconds = 10.0;
		static constexpr double kImpliedTauSeconds = 3.0;
		static constexpr int kImpliedMinSamples = 10;
		static constexpr int kMaxExits = 8;
		static constexpr double kStatusStaleSeconds = 2.0;

		enum class Action
		{
			None,
			Lock,
			Unlock
		};

		CalibrationMode Mode() const { return mode_; }
		HeadLockPhase Phase() const { return phase_; }
		bool Frozen() const { return phase_ == HeadLockPhase::Locked; }
		bool HandbackActive() const { return phase_ == HeadLockPhase::Handback; }
		bool Wanted() const { return mode_ == CalibrationMode::HeadLock; }
		HeadLockFallback LastFallback() const { return lastFallback_; }

		void SetMode(CalibrationMode mode, double now)
		{
			if (mode == mode_) return;
			mode_ = mode;
			if (mode == CalibrationMode::Continuous) restoreNative_ = true;
			if (mode == CalibrationMode::Continuous && phase_ == HeadLockPhase::Locked) {
				BeginNativeHandback(HeadLockFallback::ModeChanged, now, status_);
				pendingUnlock_ = true;
			}
			else if (mode == CalibrationMode::Continuous && phase_ == HeadLockPhase::Engaging) {
				phase_ = HeadLockPhase::Off;
				ClearSettle();
			}
			NoteStage(now);
		}

		void Start()
		{
			if (phase_ != HeadLockPhase::Handback)
				phase_ = mode_ == CalibrationMode::HeadLock ? HeadLockPhase::Engaging : HeadLockPhase::Off;
			ClearSettle();
			lastBatch_ = -1;
			havePrev_ = false;
			filterSeen_ = false;
			slipCount_ = 0;
			ResetImplied();
		}

		bool Stop(double now)
		{
			restoreNative_ = true;
			const bool wasLocked = phase_ == HeadLockPhase::Locked;
			if (wasLocked) {
				BeginNativeHandback(HeadLockFallback::UserStopped, now, status_);
				pendingUnlock_ = true;
			}
			else {
				if (phase_ == HeadLockPhase::Engaging) phase_ = HeadLockPhase::Off;
				ClearSettle();
			}
			NoteStage(now);
			return wasLocked;
		}

		bool TakeUnlock()
		{
			const bool pending = pendingUnlock_;
			pendingUnlock_ = false;
			return pending;
		}

		bool TakeHandback(Eigen::AffineCompact3d& out)
		{
			if (!hasHandback_) return false;
			hasHandback_ = false;
			out = handback_;
			return true;
		}

		Action Observe(const HeadLockObservation& o)
		{
			filterSeen_ = o.filterActive;
			const Action action = ObserveStep(o);
			NoteStage(o.time);
			return action;
		}

		HeadLockStage Stage(double now) const
		{
			switch (phase_) {
				case HeadLockPhase::Locked: return HeadLockStage::Locked;
				case HeadLockPhase::Handback: return HeadLockStage::Handback;
				case HeadLockPhase::Engaging:
					if (!filterSeen_) return HeadLockStage::LearningMount;
					return settledNow_ && RelockWait(now) > 0.0 ? HeadLockStage::RelockHold : HeadLockStage::Settling;
				default: return HeadLockStage::Off;
			}
		}

	private:
		Action ObserveStep(const HeadLockObservation& o)
		{
			shadowValid_ = o.filterActive && o.batchOk && o.calibration.matrix().allFinite();
			if (shadowValid_) shadow_ = o.calibration;
			if (phase_ == HeadLockPhase::Locked && o.havePair && !o.suspectPair) UpdateImplied(o);
			if (phase_ == HeadLockPhase::Handback) {
				const double elapsed = o.time - handbackStart_;
				const bool fresh = o.time - statusTime_ <= kStatusStaleSeconds;
				const bool driverDone = haveStatus_ && fresh && status_.state == protocol::HeadLockOff && elapsed >= kHandbackMinSeconds;
				const bool stillExiting = haveStatus_ && fresh && status_.state == protocol::HeadLockExiting;
				if (driverDone || (elapsed >= kHandbackMaxSeconds && !stillExiting)) {
					phase_ = mode_ == CalibrationMode::HeadLock && o.running ? HeadLockPhase::Engaging : HeadLockPhase::Off;
					ClearSettle();
					slipCount_ = 0;
				}
				else {
					return Action::None;
				}
			}
			if (!o.running || mode_ != CalibrationMode::HeadLock) return Action::None;
			if (phase_ == HeadLockPhase::Off) phase_ = HeadLockPhase::Engaging;

			const bool fresh = o.batchCount != lastBatch_;
			lastBatch_ = o.batchCount;
			if (!fresh) return Action::None;
			sigmaRotDeg_ = o.sigmaRotDeg;
			sigmaPosMm_ = o.sigmaPosMm;

			if (phase_ == HeadLockPhase::Engaging) return ObserveEngaging(o);
			return ObserveLocked(o);
		}

	public:
		void NoteDriverStatus(const protocol::HeadLockStatus& status, double now)
		{
			if (awaitingFreshConfigGen_ && status.configGeneration != lockGenerationFloor_) {
				awaitingFreshConfigGen_ = false;
			}
			const bool staleExit = awaitingFreshConfigGen_ && status.configGeneration == lockGenerationFloor_ &&
			                       (status.state == protocol::HeadLockOff || status.state == protocol::HeadLockExiting);
			if (phase_ == HeadLockPhase::Locked && !staleExit) {
				if (status.reason == protocol::HeadLockReasonOutputLimit) {
					BeginNativeHandback(HeadLockFallback::OutputLimit, now, status);
				}
				else if (status.reason == protocol::HeadLockReasonMountUnverified) {
					BeginHandback(HeadLockFallback::MountUnverified, now);
				}
				else if (status.reason == protocol::HeadLockReasonOriginUnverified) {
					BeginHandback(HeadLockFallback::OriginUnverified, now);
				}
				if (phase_ == HeadLockPhase::Handback) pendingUnlock_ = true;
			}
			if (status.state != protocol::HeadLockExiting || status_.state != status.state || status_.exitSample != status.exitSample)
				statusTime_ = now;
			status_ = status;
			haveStatus_ = true;
			lastConfigGen_ = status.configGeneration;
			haveConfigGen_ = true;
			if (phase_ == HeadLockPhase::Engaging && status.state == protocol::HeadLockExiting &&
			    now - statusTime_ <= kStatusStaleSeconds) {
				phase_ = HeadLockPhase::Handback;
				handbackStart_ = now;
				ClearSettle();
				NoteStage(now);
			}
		}

		void ClearDriverStatus() { haveStatus_ = false; }

		void RequestRelock(double now)
		{
			exitCount_ = 0;
			restoreNative_ = true;
			ClearSettle();
			if (phase_ != HeadLockPhase::Locked) return;
			BeginHandback(HeadLockFallback::UserStopped, now);
			pendingUnlock_ = true;
		}

		void DriverDisconnected(double now)
		{
			ClearDriverStatus();
			haveConfigGen_ = false;
			lastConfigGen_ = 0;
			awaitingFreshConfigGen_ = false;
			if (phase_ == HeadLockPhase::Handback) {
				pendingUnlock_ = true;
			}
			else {
				phase_ = HeadLockPhase::Off;
				pendingUnlock_ = hasHandback_ = false;
			}
			shadowValid_ = false;
			Start();
			NoteStage(now);
		}

		bool StatusWanted() const { return phase_ != HeadLockPhase::Off; }

		protocol::HeadLockConfig Config(uint32_t trackerId, const Eigen::Vector3d& targetOffset = Eigen::Vector3d::Zero()) const
		{
			protocol::HeadLockConfig c = protocol::DefaultHeadLockConfig();
			if (phase_ != HeadLockPhase::Locked) {
				c.restoreNative = restoreNative_;
				return c;
			}
			const Eigen::Quaternionf q = Eigen::Quaterniond(lockedMount_.linear()).normalized().cast<float>();
			c.trackerId = trackerId;
			c.enable = 1;
			c.mountTranslation.v[0] = lockedMount_.translation().x();
			c.mountTranslation.v[1] = lockedMount_.translation().y();
			c.mountTranslation.v[2] = lockedMount_.translation().z();
			c.mountRotation.w = q.w();
			c.mountRotation.x = q.x();
			c.mountRotation.y = q.y();
			c.mountRotation.z = q.z();
			for (int i = 0; i < 3; ++i)
				c.targetOffset.v[i] = static_cast<float>(targetOffset(i));
			return c;
		}

		const Eigen::AffineCompact3d& LockedMount() const { return lockedMount_; }

		HeadLockReport Report(double now) const
		{
			HeadLockReport r;
			r.mode = mode_;
			r.phase = phase_;
			r.stage = Stage(now);
			if (r.stage == stage_) r.stageSeconds = std::max(0.0, now - stageSince_);
			r.lastFallback = lastFallback_;
			if (lastFallback_ != HeadLockFallback::None) r.secondsSinceFallback = std::max(0.0, now - lastExit_);
			r.relockWaitSeconds = RelockWait(now);
			if (haveStatus_ && now - statusTime_ <= kStatusStaleSeconds) {
				r.driverStatusValid = true;
				r.driverState = status_.state;
				r.holdReason = status_.reason;
				r.deltaMm = status_.deltaMm;
				r.deltaDeg = status_.deltaDeg;
				r.trackerAgeMs = status_.trackerAgeMs;
			}
			r.slipMm = slipMm_;
			r.slipDeg = slipDeg_;
			r.sigmaRotDeg = sigmaRotDeg_;
			r.sigmaPosMm = sigmaPosMm_;
			r.settled = settledNow_;
			return r;
		}

		double RelockWait(double now) const
		{
			if (exitCount_ == 0) return 0.0;
			return std::max(0.0, exits_[exitCount_ - 1] + RelockHold(now) - now);
		}

		double RelockHold(double now) const
		{
			int recent = 0;
			for (int i = 0; i < exitCount_; ++i) {
				if (now - exits_[i] <= kRelockWindowSeconds) ++recent;
			}
			if (recent <= 1) return 0.0;
			return std::min(kRelockBaseSeconds * std::pow(2.0, recent - 2), kRelockMaxSeconds);
		}

	private:
		static double RotationDeg(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
		{
			const Eigen::Matrix3d d = a.transpose() * b;
			const double c = std::clamp((d.trace() - 1.0) * 0.5, -1.0, 1.0);
			return std::acos(c) * 180.0 / EIGEN_PI;
		}

		void NoteStage(double now)
		{
			const HeadLockStage stage = Stage(now);
			if (stage == stage_) return;
			stage_ = stage;
			stageSince_ = now;
		}

		void ClearSettle()
		{
			settleRun_ = 0;
			settledNow_ = false;
			havePrev_ = false;
		}

		Action ObserveEngaging(const HeadLockObservation& o)
		{
			const bool usable = o.filterActive && o.batchOk && o.mountVerified && !o.suspectPair && o.calibration.matrix().allFinite() &&
			                    o.mount.matrix().allFinite();
			const bool restart = o.restarted;
			bool quiet = usable && !restart && havePrev_;
			if (usable && havePrev_) {
				const Eigen::Vector3d point = (o.havePair && o.tracker.translation().allFinite())
				                                  ? Eigen::Vector3d(o.tracker.translation())
				                                  : Eigen::Vector3d(Eigen::Vector3d::Zero());
				const double stepMm = (o.calibration * point - prevCalibration_ * point).norm() * 1000.0;
				const double stepDeg = RotationDeg(o.calibration.linear(), prevCalibration_.linear());
				quiet = quiet && stepMm <= kSettleStepPosMm && stepDeg <= kSettleStepRotDeg;
			}
			const bool tight = usable && o.sigmaRotDeg <= kSettleSigmaRotDeg && o.sigmaPosMm <= kSettleSigmaPosMm;
			if (usable) {
				prevCalibration_ = o.calibration;
				havePrev_ = true;
			}
			else {
				havePrev_ = false;
			}
			settleRun_ = quiet && tight ? settleRun_ + 1 : 0;
			settledNow_ = settleRun_ >= kSettleBatches;
			if (!settledNow_) return Action::None;
			if (RelockWait(o.time) > 0.0) return Action::None;
			restoreNative_ = false;
			lockedMount_ = o.mount;
			phase_ = HeadLockPhase::Locked;
			lockGenerationFloor_ = lastConfigGen_;
			awaitingFreshConfigGen_ = haveConfigGen_;
			slipCount_ = 0;
			slipMm_ = 0.0;
			slipDeg_ = 0.0;
			ResetImplied();
			return Action::Lock;
		}

		Action ObserveLocked(const HeadLockObservation& o)
		{
			if (!o.filterActive || !o.mount.matrix().allFinite()) return Action::None;
			if (!o.mountVerified && !o.mountReplaced) {
				slipCount_ = 0;
				return Action::None;
			}
			slipDeg_ = RotationDeg(o.mount.linear(), lockedMount_.linear());
			slipMm_ = (o.mount.translation() - lockedMount_.translation()).norm() * 1000.0;
			if (slipDeg_ + 1e-8 >= kSlipRotDeg || slipMm_ + 1e-7 >= kSlipPosMm) {
				if (o.mountReplaced || ++slipCount_ >= kSlipBatches) {
					BeginHandback(o.mountReplaced ? HeadLockFallback::MountReplaced : HeadLockFallback::MountSlipped, o.time);
					CaptureHandback();
					return Action::Unlock;
				}
			}
			else {
				slipCount_ = 0;
			}
			return Action::None;
		}

		void BeginNativeHandback(HeadLockFallback why, double now, const protocol::HeadLockStatus& status)
		{
			const bool nativeFrame = status.rebaseMm == 0.0f && status.rebaseDeg == 0.0f &&
			                         status.reason != protocol::HeadLockReasonOriginPending &&
			                         status.reason != protocol::HeadLockReasonOriginRecovery;
			BeginHandback(why, now);
			if (nativeFrame) CaptureHandback();
		}

		void BeginHandback(HeadLockFallback why, double now)
		{
			if (why == HeadLockFallback::OutputLimit || why == HeadLockFallback::OriginUnverified) restoreNative_ = true;
			lastFallback_ = why;
			lastExit_ = now;
			handbackStart_ = now;
			phase_ = HeadLockPhase::Handback;
			awaitingFreshConfigGen_ = false;
			ClearDriverStatus();
			status_ = {};
			statusTime_ = -INFINITY;
			if (why == HeadLockFallback::MountReplaced || why == HeadLockFallback::MountSlipped || why == HeadLockFallback::OutputLimit ||
			    why == HeadLockFallback::MountUnverified || why == HeadLockFallback::OriginUnverified) {
				if (exitCount_ == kMaxExits) {
					std::copy(exits_ + 1, exits_ + kMaxExits, exits_);
					--exitCount_;
				}
				exits_[exitCount_++] = now;
			}
			ClearSettle();
			slipCount_ = 0;
			hasHandback_ = false;
		}

		void CaptureHandback()
		{
			if (shadowValid_) {
				handback_ = shadow_;
				hasHandback_ = true;
			}
			else {
				CaptureImplied();
			}
		}

		void CaptureImplied()
		{
			if (impliedCount_ < kImpliedMinSamples) return;
			Eigen::AffineCompact3d c = Eigen::AffineCompact3d::Identity();
			c.linear() = impliedRot_.toRotationMatrix();
			c.translation() = impliedPos_;
			handback_ = c;
			hasHandback_ = true;
		}

		void ResetImplied()
		{
			impliedCount_ = 0;
			impliedTime_ = 0.0;
		}

		void UpdateImplied(const HeadLockObservation& o)
		{
			const Eigen::AffineCompact3d sample = o.hmd * lockedMount_ * o.tracker.inverse();
			if (!sample.matrix().allFinite()) return;
			const Eigen::Quaterniond q = Eigen::Quaterniond(sample.linear()).normalized();
			if (impliedCount_ == 0) {
				impliedRot_ = q;
				impliedPos_ = sample.translation();
				impliedCount_ = 1;
				impliedTime_ = o.time;
				return;
			}
			const double dt = std::clamp(o.time - impliedTime_, 0.0, 1.0);
			impliedTime_ = o.time;
			const double a = 1.0 - std::exp(-dt / kImpliedTauSeconds);
			impliedPos_ += a * (sample.translation() - impliedPos_);
			impliedRot_ = impliedRot_.slerp(a, q).normalized();
			++impliedCount_;
		}

		CalibrationMode mode_ = CalibrationMode::Continuous;
		HeadLockPhase phase_ = HeadLockPhase::Off;
		bool shadowValid_ = false;
		Eigen::AffineCompact3d shadow_ = Eigen::AffineCompact3d::Identity();
		long long lastBatch_ = -1;
		int settleRun_ = 0;
		bool settledNow_ = false;
		bool havePrev_ = false;
		Eigen::AffineCompact3d prevCalibration_ = Eigen::AffineCompact3d::Identity();
		Eigen::AffineCompact3d lockedMount_ = Eigen::AffineCompact3d::Identity();
		int slipCount_ = 0;
		double slipMm_ = 0.0;
		double slipDeg_ = 0.0;
		double sigmaRotDeg_ = INFINITY;
		double sigmaPosMm_ = INFINITY;

		HeadLockStage stage_ = HeadLockStage::Off;
		double stageSince_ = 0.0;
		bool filterSeen_ = false;
		HeadLockFallback lastFallback_ = HeadLockFallback::None;
		double lastExit_ = 0.0;
		double handbackStart_ = 0.0;
		double exits_[kMaxExits] = {};
		int exitCount_ = 0;
		bool restoreNative_ = false;
		bool pendingUnlock_ = false;
		bool hasHandback_ = false;
		Eigen::AffineCompact3d handback_ = Eigen::AffineCompact3d::Identity();

		Eigen::Quaterniond impliedRot_ = Eigen::Quaterniond::Identity();
		Eigen::Vector3d impliedPos_ = Eigen::Vector3d::Zero();
		int impliedCount_ = 0;
		double impliedTime_ = 0.0;

		protocol::HeadLockStatus status_{};
		double statusTime_ = 0.0;
		bool haveStatus_ = false;
		uint32_t lastConfigGen_ = 0;
		bool haveConfigGen_ = false;
		uint32_t lockGenerationFloor_ = 0;
		bool awaitingFreshConfigGen_ = false;
	};

}
