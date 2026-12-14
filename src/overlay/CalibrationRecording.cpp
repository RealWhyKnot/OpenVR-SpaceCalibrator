#include "CalibrationRecording.h"

#include "CalibrationMetrics.h"

#include <charconv>
#include <cmath>
#include <fstream>
#include <memory>
#include <ostream>
#include <string_view>

namespace calrec {

	namespace {

		void PutNumber(std::ostream& out, double value)
		{
			char buffer[64];
			const auto result = std::to_chars(buffer, buffer + sizeof buffer, value);
			out << ' ' << std::string_view(buffer, result.ptr - buffer);
		}

		void PutFlag(std::ostream& out, bool value)
		{
			out << ' ' << (value ? '1' : '0');
		}

		void PutPose(std::ostream& out, const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans)
		{
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					PutNumber(out, rot(r, c));
				}
			}
			for (int i = 0; i < 3; ++i) {
				PutNumber(out, trans(i));
			}
		}

		void PutTransform(std::ostream& out, const Eigen::AffineCompact3d& transform)
		{
			PutPose(out, transform.linear(), transform.translation());
		}

		void PutGuardPose(std::ostream& out, const spacecal::headlock::Pose& pose)
		{
			for (const double value : {pose.q.w, pose.q.x, pose.q.y, pose.q.z, pose.p.x, pose.p.y, pose.p.z})
				PutNumber(out, value);
		}

		void PutMotion(std::ostream& out, double angVelRad, double linVelMps)
		{
			PutNumber(out, angVelRad);
			PutNumber(out, linVelMps);
		}

		void PutFilterSample(std::ostream& out, const jointcal::Sample& sample)
		{
			PutNumber(out, sample.t);
			PutPose(out, sample.R, sample.p);
			PutPose(out, sample.Q, sample.q);
			PutMotion(out, sample.angVelRad, sample.linVelMps);
		}

		void PutOutcome(std::ostream& out, const SolveOutcome& outcome)
		{
			PutFlag(out, outcome.returned);
			PutFlag(out, outcome.lerp);
			PutFlag(out, outcome.valid);
			PutFlag(out, outcome.relativeCalibrated);
			PutTransform(out, outcome.transformation);
			PutTransform(out, outcome.relative);
		}

		void WriteFilterHistory(std::ostream& out, const jointcal::FilterCheckpoint& checkpoint, const CalibrationCalc& calc)
		{
			PutFlag(out, checkpoint.have);
			PutFlag(out, checkpoint.ok);
			PutFlag(out, checkpoint.hasPrev);
			PutFlag(out, checkpoint.checkingSlip);
			PutFlag(out, checkpoint.checkingRecentSlip);
			PutNumber(out, checkpoint.previousTime);
			out << ' ' << checkpoint.pending << ' ' << checkpoint.jumpEvidence << ' ' << checkpoint.event.kind << ' '
			    << checkpoint.event.window;
			PutNumber(out, checkpoint.event.stat);
			PutPose(out, checkpoint.verifiedMount.Rc, checkpoint.verifiedMount.tc);
			const auto& filter = checkpoint.progress.value();
			out << " motion " << filter.lastMountCheckBatch << ' ' << filter.batchesSinceStart;
			PutFlag(out, filter.softLocked);
			out << ' ' << checkpoint.samples.size();
			for (const auto& sample : checkpoint.samples)
				PutFilterSample(out, sample);
			out << ' ' << checkpoint.innovations.size();
			for (const auto& [information, gradient] : checkpoint.innovations) {
				for (int i = 0; i < 6; ++i) {
					for (int j = 0; j < 12; ++j)
						PutNumber(out, information(i, j));
					PutNumber(out, gradient(i));
				}
			}
			PutFlag(out, checkpoint.job != nullptr);
			if (checkpoint.job) {
				const auto& job = *checkpoint.job;
				out << ' ' << job.stride << ' ' << job.rung << ' ' << job.m;
				PutFlag(out, job.last);
				PutFlag(out, job.verify);
				PutPose(out, job.prior.Rc, job.prior.tc);
				PutPose(out, job.prior.Rx, job.prior.x);
				for (const auto& sample : job.window)
					PutFilterSample(out, sample);
			}
			const auto continuity = calc.GetFilterContinuity();
			const auto& guard = continuity.guard;
			for (const auto& pose : {guard.basis, guard.trustedHead, guard.relation, guard.candidate, guard.lastTracker, guard.motionHead,
			                         guard.motionRelation, guard.pendingTracker, continuity.guardMount, continuity.driverBasis})
				PutGuardPose(out, pose);
			for (const double value : {guard.lastA, guard.lastB, guard.pendingSince, guard.candidateSince, guard.recoverySince,
			                           guard.pendingTrackerTime, continuity.lastPairTime})
				PutNumber(out, value);
			out << ' ' << guard.rebases << ' ' << guard.candidateCount << ' ' << guard.recoveryCount << ' '
			    << static_cast<int>(continuity.pairStatus) << ' ' << continuity.batches << ' ' << continuity.age << ' ' << continuity.held;
			for (const bool flag : {guard.havePair, guard.pending, guard.quarantined, guard.pendingTrackerRejected,
			                        continuity.guardMountSet, continuity.waitForDriverBasis, continuity.fresh, continuity.recoveringRebase})
				PutFlag(out, flag);
			PutNumber(out, continuity.driverBasisDeadline);
			PutNumber(out, continuity.rebaseDeadline);
			if (continuity.recoveringRebase) {
				const auto& progress = continuity.rebase;
				PutFlag(out, progress.jumpRestarted);
				PutFlag(out, progress.mountReplaced);
				out << ' ' << progress.cleanApplies << ' ' << progress.stableBatches;
				for (const auto* pose : {&progress.anchor, &progress.candidate}) {
					PutFlag(out, pose->has_value());
					if (*pose) PutTransform(out, **pose);
				}
			}
			PutNumber(out, checkpoint.estSigR);
			PutNumber(out, checkpoint.estSigT);
			PutFlag(out, checkpoint.sessionConfirmed);
			if (continuity.quarantine) {
				const auto& progress = *continuity.quarantine;
				out << " quarantine " << progress.samples;
				for (const auto* sample : {&progress.anchor, &progress.previous}) {
					PutNumber(out, sample->timestamp);
					PutPose(out, sample->ref.rot, sample->ref.trans);
					PutPose(out, sample->target.rot, sample->target.trans);
				}
			}
		}

		void WriteFilterState(std::ostream& out, const CalibrationCalc& calc)
		{
			const jointcal::FilterCheckpoint snapshot = calc.Filter().Checkpoint();
			out << "filter-state";
			PutNumber(out, static_cast<double>(snapshot.batches));
			PutFlag(out, snapshot.trusted);
			PutFlag(out, snapshot.armed);
			PutPose(out, snapshot.estimate.Rc, snapshot.estimate.tc);
			PutPose(out, snapshot.estimate.Rx, snapshot.estimate.x);
			PutPose(out, snapshot.verifiedMount.Rx, snapshot.verifiedMount.x);
			for (int i = 0; i < 12; ++i)
				for (int j = 0; j < 12; ++j)
					PutNumber(out, snapshot.covariance(i, j));
			WriteFilterHistory(out, snapshot, calc);
			out << '\n';
		}

	}

	SolveOutcome SolveOutcome::Capture(const CalibrationCalc& calc, bool returned, bool lerp)
	{
		SolveOutcome outcome;
		outcome.returned = returned;
		outcome.lerp = lerp;
		outcome.valid = calc.isValid();
		outcome.relativeCalibrated = calc.isRelativeTransformationCalibrated();
		outcome.transformation = calc.Transformation();
		outcome.relative = calc.RelativeTransformation();
		return outcome;
	}

	void Recorder::Begin(const CalibrationCalc& calc)
	{
		lastStatusTime_ = -INFINITY;
		asyncMountCheck_.reset();
		out_ << kFormatHeader << '\n';
		OnClear();
		out_ << "engine " << (calc.engine == ContinuousEngine::Filter ? '1' : '0') << '\n';
		out_ << "settings";
		PutFlag(out_, calc.enableStaticRecalibration);
		PutFlag(out_, calc.lockRelativePosition);
		PutFlag(out_, calc.solveTilt);
		out_ << '\n';
		OnRelative(calc.RelativeTransformation(), calc.isRelativeTransformationCalibrated(), calc.isMountTrusted());
		for (const Sample& sample : calc.Samples()) {
			out_ << "retained";
			WriteSample(sample);
		}
		OnSolveState(calc);
		if (spacecal::headlock::Distance(calc.ReferenceBasis(), {}) > 0.0 || spacecal::headlock::Turn(calc.ReferenceBasis(), {}) > 0.0)
			OnReferenceBasis(calc.ReferenceBasis(), false, false);
		OnPairPolicy(calc.guardPairMotion, calc.guardOrigin, calc.useDriverBasis);
		OnMountCheckMode(calc.asyncMountCheck);
		if (calc.engine == ContinuousEngine::Filter) WriteFilterState(out_, calc);
		const auto& progress = calc.Progress();
		if (progress.pushedSamples || calc.isValid()) {
			out_ << "auto-progress " << progress.pushedSamples << ' ' << progress.lastFitSamples << ' ' << progress.lastFallbackSample
			     << ' ' << progress.oneShotProgressPct;
			PutNumber(out_, progress.lastApply);
			PutNumber(out_, progress.lastFallbackAttempt);
			PutFlag(out_, progress.lastApplyFromFilter);
			if (std::isfinite(progress.previousFit.score)) {
				PutNumber(out_, progress.previousFit.score);
				PutTransform(out_, progress.previousFit.calibration);
				PutTransform(out_, progress.previousFit.mount);
			}
			out_ << '\n';
		}
		Flush(true);
	}

	void Recorder::OnClear()
	{
		out_ << "clear\n";
		Flush(true);
	}

	void Recorder::OnSolveState(const CalibrationCalc& calc)
	{
		const CalibrationCalc::SolveState state = calc.GetSolveState();
		out_ << "state";
		PutFlag(out_, state.valid);
		PutNumber(out_, state.axisVariance);
		PutTransform(out_, state.transformation);
		out_ << '\n';
		Flush(true);
	}

	void Recorder::OnMountCheckMode(bool async)
	{
		if (async == asyncMountCheck_) return;
		asyncMountCheck_ = async;
		out_ << "mount-timing";
		PutFlag(out_, async);
		out_ << '\n';
	}

	void Recorder::OnMountConsumption(jointcal::MountConsumption consumption)
	{
		out_ << "mount-consumed " << consumption.batch;
		PutFlag(out_, consumption.ok);
		out_ << '\n';
	}

	bool Recorder::NeedsSegment(uint64_t bytes)
	{
		return out_.tellp() >= static_cast<std::streamoff>(bytes);
	}

	void Recorder::Flush(bool immediate)
	{
		const double now = Metrics::timestamp();
		if (immediate || now - lastFlush_ >= 1.0) {
			out_.flush();
			lastFlush_ = now;
		}
	}

	void Recorder::OnGap()
	{
		out_ << "gap\n";
		Flush(true);
	}

	void Recorder::OnReferenceFrame(int referenceID, int targetID, uint32_t referenceEpoch, uint32_t targetEpoch, uint32_t basisGeneration,
	                                uint32_t targetRuntimeEpoch, bool discarded, bool rebase)
	{
		out_ << "ref-frame " << referenceID << ' ' << targetID << ' ' << referenceEpoch << ' ' << targetEpoch << ' ' << basisGeneration
		     << ' ' << targetRuntimeEpoch;
		PutFlag(out_, discarded);
		PutFlag(out_, rebase);
		out_ << '\n';
		Flush(true);
	}

	void Recorder::OnReferenceBasis(const spacecal::headlock::Pose& basis, bool confirmedRebase, bool discardSamples)
	{
		out_ << "basis";
		PutGuardPose(out_, basis);
		PutFlag(out_, confirmedRebase);
		if (discardSamples) PutFlag(out_, discardSamples);
		out_ << '\n';
		Flush(true);
	}

	void Recorder::OnHeadLockStatus(double time, uint8_t phase, uint8_t state, uint8_t reason, uint32_t rebases, float innMm, float innDeg,
	                                float deltaMm, float deltaDeg, float rebaseMm, float rebaseDeg)
	{
		if (phase == phase_ && state == state_ && reason == reason_ && rebases == rebases_ && time >= lastStatusTime_ &&
		    time - lastStatusTime_ < 30.0)
			return;
		lastStatusTime_ = time;
		phase_ = phase;
		state_ = state;
		reason_ = reason;
		rebases_ = rebases;
		out_ << "hl-status";
		PutNumber(out_, time);
		out_ << ' ' << static_cast<unsigned>(phase) << ' ' << static_cast<unsigned>(state) << ' ' << static_cast<unsigned>(reason) << ' '
		     << rebases;
		PutNumber(out_, innMm);
		PutNumber(out_, innDeg);
		PutNumber(out_, deltaMm);
		PutNumber(out_, deltaDeg);
		PutNumber(out_, rebaseMm);
		PutNumber(out_, rebaseDeg);
		out_ << '\n';
		Flush(true);
	}

	void Recorder::OnSample(const Sample& sample)
	{
		out_ << "sample";
		WriteSample(sample);
	}

	void Recorder::OnTimedSample(const Sample& sample, double referenceTime, double trackerTime)
	{
		out_ << "pair";
		PutNumber(out_, referenceTime);
		PutNumber(out_, trackerTime);
		WriteSample(sample);
	}

	void Recorder::OnPairPolicy(bool motionGuard, bool originGuard, bool driverBasis)
	{
		out_ << "pair-policy";
		PutFlag(out_, motionGuard);
		PutFlag(out_, originGuard);
		PutFlag(out_, driverBasis);
		out_ << '\n';
		Flush(true);
	}

	void Recorder::WriteSample(const Sample& sample)
	{
		PutFlag(out_, sample.valid);
		PutNumber(out_, sample.timestamp);
		PutPose(out_, sample.ref.rot, sample.ref.trans);
		PutPose(out_, sample.target.rot, sample.target.trans);
		PutMotion(out_, sample.angVelRad, sample.linVelMps);
		out_ << '\n';
		Flush();
	}

	void Recorder::OnShift()
	{
		out_ << "shift-admitted\n";
	}

	void Recorder::OnRelative(const Eigen::AffineCompact3d& transform, bool calibrated, bool mountTrusted)
	{
		out_ << "relative";
		PutFlag(out_, calibrated);
		PutTransform(out_, transform);
		PutFlag(out_, mountTrusted);
		out_ << '\n';
	}

	void Recorder::OnSolve(const CalibrationCalc& calc, const SolveCall& call, bool returned, bool lerp)
	{
		out_ << (call.automatic ? "solve-auto" : "solve");
		PutFlag(out_, call.incremental);
		PutFlag(out_, calc.enableStaticRecalibration);
		PutFlag(out_, calc.lockRelativePosition);
		PutNumber(out_, call.threshold);
		PutNumber(out_, call.relPoseMaxError);
		PutFlag(out_, call.ignoreOutliers);
		PutOutcome(out_, SolveOutcome::Capture(calc, returned, lerp));
		out_ << '\n';
		Flush();
	}

	void SyncWithLogging(CalibrationCalc& calc, bool disconnect)
	{
		static std::ofstream file;
		static std::unique_ptr<Recorder> recorder;
		static double retryAt = 0, sizeCheckAt = 0;
		static ContinuousEngine recordedEngine = ContinuousEngine::Legacy;

		if (!Metrics::enableLogs || disconnect) {
			if (recorder) {
				if (calc.observer == recorder.get()) calc.observer = nullptr;
				recorder.reset();
				file.close();
			}
			retryAt = sizeCheckAt = 0;
			return;
		}
		const auto now = Metrics::timestamp();
		const bool checkSize = now >= sizeCheckAt;
		if (checkSize) sizeCheckAt = now + 1.0;
		if (recorder && (!file.good() || (checkSize && recorder->NeedsSegment(Metrics::kReplaySegmentBytes)))) {
			if (!file.good()) retryAt = now + 30;
			calc.observer = nullptr;
			recorder.reset();
			file.close();
		}
		if (recorder) {
			if (calc.engine != recordedEngine) {
				file << "engine " << (calc.engine == ContinuousEngine::Filter ? '1' : '0') << '\n';
				if (calc.engine == ContinuousEngine::Filter) WriteFilterState(file, calc);
				recorder->Flush(true);
				recordedEngine = calc.engine;
			}
			return;
		}
		if (now < retryAt) return;
		if (!Metrics::OpenLogStream(L"spacecal_replay", file)) {
			retryAt = now + 30;
			return;
		}
		recorder = std::make_unique<Recorder>(file);
		recorder->Begin(calc);
		recordedEngine = calc.engine;
		calc.observer = recorder.get();
	}

}
