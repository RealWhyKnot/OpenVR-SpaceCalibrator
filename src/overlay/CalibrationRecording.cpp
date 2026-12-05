#include "CalibrationRecording.h"

#include "CalibrationMetrics.h"
#include "HeadLockObserve.h"

#include <charconv>
#include <cmath>
#include <fstream>
#include <istream>
#include <memory>
#include <ostream>
#include <string_view>

namespace calrec {

	namespace {

		constexpr std::string_view kMagic = "spacecal-replay";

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

		void PutFilterSample(std::ostream& out, const jointcal::Sample& sample)
		{
			PutNumber(out, sample.t);
			PutPose(out, sample.R, sample.p);
			PutPose(out, sample.Q, sample.q);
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

		SolveOutcome Capture(const CalibrationCalc& calc, bool returned, bool lerp)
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

		class LineReader
		{
		public:
			explicit LineReader(std::string_view line) : rest_(line) {}

			bool Word(std::string_view& out)
			{
				const size_t start = rest_.find_first_not_of(' ');
				if (start == std::string_view::npos) return false;
				rest_.remove_prefix(start);
				const size_t end = rest_.find(' ');
				out = rest_.substr(0, end);
				rest_.remove_prefix(end == std::string_view::npos ? rest_.size() : end);
				return true;
			}

			bool Number(double& out)
			{
				std::string_view word;
				if (!Word(word)) return false;
				const auto result = std::from_chars(word.data(), word.data() + word.size(), out);
				return result.ec == std::errc() && result.ptr == word.data() + word.size();
			}

			template <typename Integer> bool IntegerValue(Integer& out)
			{
				std::string_view word;
				if (!Word(word)) return false;
				const auto result = std::from_chars(word.data(), word.data() + word.size(), out);
				return result.ec == std::errc() && result.ptr == word.data() + word.size();
			}

			template <typename Matrix> bool MatrixValues(Matrix& matrix)
			{
				for (Eigen::Index row = 0; row < matrix.rows(); ++row)
					for (Eigen::Index col = 0; col < matrix.cols(); ++col)
						if (!Number(matrix(row, col))) return false;
				return true;
			}

			bool GuardPose(spacecal::headlock::Pose& pose)
			{
				return Number(pose.q.w) && Number(pose.q.x) && Number(pose.q.y) && Number(pose.q.z) && Number(pose.p.x) &&
				       Number(pose.p.y) && Number(pose.p.z) && spacecal::headlock::detail::Usable(pose);
			}

			bool FilterSample(jointcal::Sample& sample)
			{
				return Number(sample.t) && PoseParts(sample.R, sample.p) && PoseParts(sample.Q, sample.q) && jointcal::Finite(sample);
			}

			bool Flag(bool& out)
			{
				std::string_view word;
				if (!Word(word) || (word != "0" && word != "1")) return false;
				out = word == "1";
				return true;
			}

			bool PoseParts(Eigen::Matrix3d& rot, Eigen::Vector3d& trans)
			{
				for (int r = 0; r < 3; ++r) {
					for (int c = 0; c < 3; ++c) {
						if (!Number(rot(r, c))) return false;
					}
				}
				for (int i = 0; i < 3; ++i) {
					if (!Number(trans(i))) return false;
				}
				return true;
			}

			bool SamplePose(Pose& out) { return PoseParts(out.rot, out.trans); }

			bool Transform(Eigen::AffineCompact3d& out)
			{
				Eigen::Matrix3d rot;
				Eigen::Vector3d trans;
				if (!PoseParts(rot, trans)) return false;
				out.linear() = rot;
				out.translation() = trans;
				return true;
			}

			bool Outcome(SolveOutcome& out)
			{
				return Flag(out.returned) && Flag(out.lerp) && Flag(out.valid) && Flag(out.relativeCalibrated) &&
				       Transform(out.transformation) && Transform(out.relative);
			}

			bool AtEnd() const { return rest_.find_first_not_of(' ') == std::string_view::npos; }

		private:
			std::string_view rest_;
		};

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
			PutNumber(out, checkpoint.estSigR);
			PutNumber(out, checkpoint.estSigT);
			PutFlag(out, checkpoint.sessionConfirmed);
		}

		bool ReadFilterHistory(LineReader& reader, jointcal::FilterCheckpoint& checkpoint, CalibrationCalc::FilterContinuity& continuity)
		{
			const jointcal::FilterConfig config;
			const size_t capacity = static_cast<size_t>(config.ladder.back());
			size_t count = 0;
			if (!reader.Flag(checkpoint.have) || !reader.Flag(checkpoint.ok) || !reader.Flag(checkpoint.hasPrev) ||
			    !reader.Flag(checkpoint.checkingSlip) || !reader.Flag(checkpoint.checkingRecentSlip) ||
			    !reader.Number(checkpoint.previousTime) || !reader.IntegerValue(checkpoint.pending) ||
			    !reader.IntegerValue(checkpoint.jumpEvidence) || !reader.IntegerValue(checkpoint.event.kind) ||
			    !reader.IntegerValue(checkpoint.event.window) || !reader.Number(checkpoint.event.stat) ||
			    !reader.PoseParts(checkpoint.verifiedMount.Rc, checkpoint.verifiedMount.tc) || !reader.IntegerValue(count) ||
			    count > capacity)
				return false;
			checkpoint.samples.resize(count);
			for (auto& sample : checkpoint.samples)
				if (!reader.FilterSample(sample)) return false;
			if (!reader.IntegerValue(count) || count > static_cast<size_t>(config.wins.back())) return false;
			checkpoint.innovations.resize(count);
			for (auto& [information, gradient] : checkpoint.innovations) {
				for (int i = 0; i < 6; ++i) {
					for (int j = 0; j < 12; ++j)
						if (!reader.Number(information(i, j))) return false;
					if (!reader.Number(gradient(i))) return false;
				}
			}
			bool hasJob = false;
			if (!reader.Flag(hasJob)) return false;
			if (hasJob) {
				auto job = std::make_shared<jointcal::MountJob>();
				if (!reader.IntegerValue(job->stride) || !reader.IntegerValue(job->rung) || !reader.IntegerValue(job->m) || job->m < 0 ||
				    static_cast<size_t>(job->m) > capacity || !reader.Flag(job->last) || !reader.Flag(job->verify) ||
				    !reader.PoseParts(job->prior.Rc, job->prior.tc) || !reader.PoseParts(job->prior.Rx, job->prior.x))
					return false;
				job->window.resize(static_cast<size_t>(job->m));
				for (auto& sample : job->window)
					if (!reader.FilterSample(sample)) return false;
				checkpoint.job = std::move(job);
			}
			auto& guard = continuity.guard;
			for (auto* pose : {&guard.basis, &guard.trustedHead, &guard.relation, &guard.candidate, &guard.lastTracker, &guard.motionHead,
			                   &guard.motionRelation, &guard.pendingTracker, &continuity.guardMount, &continuity.driverBasis})
				if (!reader.GuardPose(*pose)) return false;
			for (auto* time :
			     {&guard.lastA, &guard.lastB, &guard.pendingSince, &guard.candidateSince, &guard.recoverySince, &guard.pendingTrackerTime})
				if (!reader.Number(*time) || !std::isfinite(*time)) return false;
			int status;
			if (!reader.Number(continuity.lastPairTime) || std::isnan(continuity.lastPairTime) || !reader.IntegerValue(guard.rebases) ||
			    !reader.IntegerValue(guard.candidateCount) || !reader.IntegerValue(guard.recoveryCount) || !reader.IntegerValue(status) ||
			    status < 0 || status > static_cast<int>(spacecal::headlock::PairState::TrackerQuarantine) ||
			    !reader.IntegerValue(continuity.batches) || continuity.batches < 0 || !reader.IntegerValue(continuity.age) ||
			    continuity.age < 0 || !reader.IntegerValue(continuity.held) || continuity.held < 0)
				return false;
			continuity.pairStatus = static_cast<spacecal::headlock::PairState>(status);
			for (auto* flag : {&guard.havePair, &guard.pending, &guard.quarantined, &guard.pendingTrackerRejected,
			                   &continuity.guardMountSet, &continuity.waitForDriverBasis, &continuity.fresh})
				if (!reader.Flag(*flag)) return false;
			if (!reader.AtEnd() && !reader.Flag(continuity.recoveringRebase)) return false;
			if (!reader.AtEnd() && (!reader.Number(continuity.driverBasisDeadline) || !std::isfinite(continuity.driverBasisDeadline)))
				return false;
			if (!reader.AtEnd() && (!reader.Number(continuity.rebaseDeadline) || !std::isfinite(continuity.rebaseDeadline))) return false;
			if (!reader.AtEnd() && (!reader.Number(checkpoint.estSigR) || !std::isfinite(checkpoint.estSigR))) return false;
			if (!reader.AtEnd() && (!reader.Number(checkpoint.estSigT) || !std::isfinite(checkpoint.estSigT))) return false;
			if (!reader.AtEnd() && !reader.Flag(checkpoint.sessionConfirmed)) return false;
			return true;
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

		bool SameNumber(double a, double b)
		{
			return a == b || (std::isnan(a) && std::isnan(b));
		}

		bool SameTransform(const Eigen::AffineCompact3d& a, const Eigen::AffineCompact3d& b)
		{
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 4; ++c) {
					if (!SameNumber(a.matrix()(r, c), b.matrix()(r, c))) return false;
				}
			}
			return true;
		}

		std::string ReplayLine(std::string_view line, CalibrationCalc& calc, ReplayReport& report, size_t number,
		                       const ReplayOptions& options, spacecal::HeadLockController& replayLock, std::deque<bool>& admission)
		{
			LineReader reader(line);
			std::string_view kind;
			if (!reader.Word(kind)) return {};

			if (kind == "clear") {
				if (!reader.AtEnd()) return "clear takes no values";
				calc.Clear();
				admission.clear();
				replayLock.Start();
				return {};
			}
			if (kind == "shift" || kind == "shift-admitted") {
				if (!reader.AtEnd()) return "shift takes no values";
				if (kind == "shift-admitted") {
					while (!admission.empty() && !admission.front())
						admission.pop_front();
				}
				if (admission.empty() || admission.front()) calc.ShiftSample();
				if (!admission.empty()) admission.pop_front();
				return {};
			}
			if (kind == "gap") {
				if (!reader.AtEnd()) return "gap takes no values";
				calc.InterruptSamples();
				return {};
			}
			if (kind == "engine") {
				bool filter;
				if (!reader.Flag(filter) || !reader.AtEnd()) return "engine needs a filter flag";
				if (!options.solver) calc.engine = filter ? ContinuousEngine::Filter : ContinuousEngine::Legacy;
				return {};
			}
			if (kind == "settings") {
				bool enableStatic, lockRelative, solveTilt;
				if (!reader.Flag(enableStatic) || !reader.Flag(lockRelative) || !reader.Flag(solveTilt) || !reader.AtEnd())
					return "settings needs three flags";
				calc.enableStaticRecalibration = options.enableStatic.value_or(enableStatic);
				calc.lockRelativePosition = options.lockRelative.value_or(lockRelative);
				calc.solveTilt = solveTilt;
				return {};
			}
			if (kind == "filter-state") {
				jointcal::FilterCheckpoint checkpoint;
				double batches;
				if (!reader.Number(batches) || !(batches >= 0.0 && batches <= 1.0e12) || !reader.Flag(checkpoint.trusted) ||
				    !reader.Flag(checkpoint.armed) || !reader.PoseParts(checkpoint.estimate.Rc, checkpoint.estimate.tc) ||
				    !reader.PoseParts(checkpoint.estimate.Rx, checkpoint.estimate.x) ||
				    !reader.PoseParts(checkpoint.verifiedMount.Rx, checkpoint.verifiedMount.x))
					return "invalid filter state";
				if (!reader.MatrixValues(checkpoint.covariance)) return "invalid filter covariance";
				checkpoint.batches = static_cast<long long>(batches);
				const bool full = !reader.AtEnd();
				CalibrationCalc::FilterContinuity continuity;
				if (full && (!ReadFilterHistory(reader, checkpoint, continuity) || !reader.AtEnd())) return "invalid filter history";
				if (calc.engine == ContinuousEngine::Filter && !calc.RestoreFilter(checkpoint)) return "invalid filter checkpoint";
				if (full && calc.engine == ContinuousEngine::Filter) calc.RestoreFilterContinuity(continuity);
				return {};
			}

			if (kind == "basis") {
				spacecal::headlock::Pose basis;
				bool confirmedRebase = false, discardSamples = false;
				if (!reader.Number(basis.q.w) || !reader.Number(basis.q.x) || !reader.Number(basis.q.y) || !reader.Number(basis.q.z) ||
				    !reader.Number(basis.p.x) || !reader.Number(basis.p.y) || !reader.Number(basis.p.z) ||
				    (!reader.AtEnd() && !reader.Flag(confirmedRebase)) ||
				    (!reader.AtEnd() && (!reader.Flag(discardSamples) || !reader.AtEnd())))
					return "basis needs a quaternion and translation";
				calc.SetReferenceBasis(basis, confirmedRebase, discardSamples);
				if (confirmedRebase || !discardSamples) ++report.originRebases;
				return {};
			}

			if (kind == "pair-policy") {
				bool motionGuard, originGuard, driverBasis;
				if (!reader.Flag(motionGuard) || !reader.Flag(originGuard) || !reader.Flag(driverBasis) || !reader.AtEnd())
					return "pair-policy needs three flags";
				calc.SetPairPolicy(motionGuard, originGuard, driverBasis);
				return {};
			}
			if (kind == "mount-timing") {
				bool async;
				if (!reader.Flag(async) || !reader.AtEnd()) return "mount-timing needs an async flag";
				calc.ReplayMountTiming(true, async);
				return {};
			}
			if (kind == "mount-consumed") {
				jointcal::MountConsumption consumption;
				if (!reader.IntegerValue(consumption.batch) || consumption.batch <= 0 || !reader.Flag(consumption.ok) || !reader.AtEnd())
					return "mount-consumed needs a positive batch and an evaluation flag";
				calc.ScheduleMountConsumption(consumption);
				return {};
			}
			if (kind == "sample" || kind == "pair" || kind == "retained") {
				double ta = NAN, tb = NAN;
				if (kind == "pair" && (!reader.Number(ta) || !reader.Number(tb))) return "pair needs two pose timestamps";
				Sample sample;
				if (!reader.Flag(sample.valid) || !reader.Number(sample.timestamp) || !reader.SamplePose(sample.ref) ||
				    !reader.SamplePose(sample.target) || !reader.AtEnd()) {
					return "sample needs a valid flag, a timestamp and two poses of 12 numbers";
				}
				if (kind == "retained") {
					calc.RestoreRetainedSample(sample);
					++report.samples;
					++report.acceptedSamples;
					admission.push_back(true);
					if (options.keepSamples) report.kept.push_back(sample);
					return {};
				}
				const long long batches = calc.FilterBatches();
				const auto previous = calc.PairStatus();
				const bool accepted = calc.PushSample(sample, ta, tb);
				calc.ScheduleMountConsumption({});
				admission.push_back(accepted);
				const auto current = calc.PairStatus();
				using spacecal::headlock::PairState;
				if (current == PairState::OriginConfirmed) ++report.originRebases;
				if (previous != PairState::TrackerQuarantine && current == PairState::TrackerQuarantine) ++report.trackerQuarantines;
				if (accepted) ++report.acceptedSamples;
				if (batches != calc.FilterBatches()) {
					const auto event = calc.Filter().LastEvent().kind;
					if (event == jointcal::FilterEvent::Jump) ++report.filterRestarts;
					if (event == jointcal::FilterEvent::MountReplace) ++report.mountReplacements;
					const auto observation =
					    spacecal::MakeHeadLockObservation(calc, sample.timestamp, true, accepted ? &calc.LastSample() : nullptr);
					if (replayLock.Observe(observation) == spacecal::HeadLockController::Action::Unlock) ++report.headLockReleases;
				}
				++report.samples;
				if (options.keepSamples) report.kept.push_back(sample);
				return {};
			}
			if (kind == "relative") {
				bool calibrated = false;
				Eigen::AffineCompact3d transform;
				if (!reader.Flag(calibrated) || !reader.Transform(transform)) {
					return "relative needs a calibrated flag and 12 numbers";
				}
				bool mountTrusted = calibrated;
				LineReader rest = reader;
				if (!rest.AtEnd() && (!reader.Flag(mountTrusted) || !reader.AtEnd())) {
					return "relative needs a calibrated flag, 12 numbers and an optional trusted flag";
				}
				calc.setRelativeTransformation(transform, calibrated, mountTrusted);
				return {};
			}
			if (kind == "state") {
				CalibrationCalc::SolveState state;
				if (!reader.Flag(state.valid) || !reader.Number(state.axisVariance) || !reader.Transform(state.transformation) ||
				    !reader.AtEnd()) {
					return "state needs a valid flag, an axis variance and 12 numbers";
				}
				calc.SetSolveState(state);
				return {};
			}
			if (kind == "solve" || kind == "solve-auto") {
				ReplayedSolve solve;
				solve.line = number;
				solve.samplesBefore = report.samples;
				solve.call.automatic = kind == "solve-auto";
				bool enableStatic = false;
				bool lockRelative = false;
				if (!reader.Flag(solve.call.incremental) || !reader.Flag(enableStatic) || !reader.Flag(lockRelative) ||
				    !reader.Number(solve.call.threshold) || !reader.Number(solve.call.relPoseMaxError) ||
				    !reader.Flag(solve.call.ignoreOutliers) || !reader.Outcome(solve.recorded) || !reader.AtEnd()) {
					return "solve needs 6 call values and 28 outcome values";
				}
				calc.enableStaticRecalibration = options.enableStatic.value_or(enableStatic);
				calc.lockRelativePosition = options.lockRelative.value_or(lockRelative);
				bool lerp = false;
				if (options.keepSamples) Metrics::CurrentTime = static_cast<double>(number);
				bool returned;
				if (solve.call.automatic) {
					const bool hadCalibration = calc.isValid();
					returned = solve.call.incremental ? calc.ApplyAutomaticFilter() : calc.ComputeAutomaticOneshot();
					lerp = solve.call.incremental && hadCalibration && returned;
				}
				else {
					returned = solve.call.incremental ? calc.ComputeIncremental(lerp, solve.call.threshold, solve.call.relPoseMaxError,
					                                                            solve.call.ignoreOutliers)
					                                  : calc.ComputeOneshot(solve.call.ignoreOutliers);
				}
				solve.replayed = Capture(calc, returned, lerp);
				if (returned && Metrics::error_rawComputed.lastTs() == Metrics::CurrentTime)
					solve.rmsMm = Metrics::error_rawComputed.last();
				report.solves.push_back(solve);
				return {};
			}
			return "unknown record '" + std::string(kind) + "'";
		}

	}

	void Recorder::Begin(const CalibrationCalc& calc)
	{
		out_ << kMagic << ' ' << kFormatVersion << '\n';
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
		const CalibrationCalc::SolveState state = calc.GetSolveState();
		out_ << "state";
		PutFlag(out_, state.valid);
		PutNumber(out_, state.axisVariance);
		PutTransform(out_, state.transformation);
		out_ << '\n';
		if (spacecal::headlock::Distance(calc.ReferenceBasis(), {}) > 0.0 || spacecal::headlock::Turn(calc.ReferenceBasis(), {}) > 0.0)
			OnReferenceBasis(calc.ReferenceBasis(), false, false);
		OnPairPolicy(calc.guardPairMotion, calc.guardOrigin, calc.useDriverBasis);
		OnMountCheckMode(calc.asyncMountCheck);
		if (calc.engine == ContinuousEngine::Filter) WriteFilterState(out_, calc);
		Flush(true);
	}

	void Recorder::OnClear()
	{
		out_ << "clear\n";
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

	void Recorder::OnReferenceBasis(const spacecal::headlock::Pose& basis, bool confirmedRebase, bool discardSamples)
	{
		out_ << "basis";
		PutGuardPose(out_, basis);
		PutFlag(out_, confirmedRebase);
		if (discardSamples) PutFlag(out_, discardSamples);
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
		PutOutcome(out_, Capture(calc, returned, lerp));
		out_ << '\n';
		Flush(!returned || calc.Filter().LastEvent().kind != jointcal::FilterEvent::None);
	}

	ReplayReport Replay(std::istream& in, CalibrationCalc& calc, const ReplayOptions& options)
	{
		ReplayReport report;
		CalibrationObserver* const observer = calc.observer;
		const bool logging = Metrics::enableLogs;
		Metrics::enableLogs = false;
		calc.observer = nullptr;
		calc.ReplayMountTiming(false);
		calc.engine = options.solver.value_or(calc.engine);
		calc.guardPairMotion = calc.guardOrigin = options.guardPairs;
		spacecal::HeadLockController replayLock;
		replayLock.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		replayLock.Start();

		std::string line;
		std::deque<bool> admission;
		size_t number = 0;
		bool sawHeader = false;
		while (std::getline(in, line)) {
			++number;
			if (!line.empty() && line.back() == '\r') line.pop_back();
			if (!sawHeader) {
				const std::string expected = std::string(kMagic) + ' ' + std::to_string(kFormatVersion);
				if (line != expected) {
					report.error = "line 1: expected '" + expected + "'";
					break;
				}
				sawHeader = true;
				continue;
			}
			const std::string problem = ReplayLine(line, calc, report, number, options, replayLock, admission);
			if (!problem.empty()) {
				report.error = "line " + std::to_string(number) + ": " + problem;
				break;
			}
		}
		if (!sawHeader && report.error.empty()) report.error = "empty recording";

		calc.observer = observer;
		Metrics::enableLogs = logging;
		report.ok = report.error.empty();
		return report;
	}

	bool SameOutcome(const SolveOutcome& a, const SolveOutcome& b)
	{
		return a.returned == b.returned && a.lerp == b.lerp && a.valid == b.valid && a.relativeCalibrated == b.relativeCalibrated &&
		       SameTransform(a.transformation, b.transformation) && SameTransform(a.relative, b.relative);
	}

	double TranslationGapMm(const Eigen::AffineCompact3d& a, const Eigen::AffineCompact3d& b)
	{
		return (a.translation() - b.translation()).norm() * 1000.0;
	}

	double RotationGapDeg(const Eigen::AffineCompact3d& a, const Eigen::AffineCompact3d& b)
	{
		const Eigen::Quaterniond qa(Eigen::Matrix3d(a.linear()));
		const Eigen::Quaterniond qb(Eigen::Matrix3d(b.linear()));
		return qa.angularDistance(qb) * 180.0 / EIGEN_PI;
	}

	void SyncWithLogging(CalibrationCalc& calc)
	{
		static std::ofstream file;
		static std::unique_ptr<Recorder> recorder;
		static bool failed = false;
		static ContinuousEngine recordedEngine = ContinuousEngine::Legacy;

		if (!Metrics::enableLogs) {
			if (recorder) {
				if (calc.observer == recorder.get()) calc.observer = nullptr;
				recorder.reset();
				file.close();
			}
			failed = false;
			return;
		}
		if (recorder && recorder->NeedsSegment(Metrics::kReplaySegmentBytes)) {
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
		if (failed) return;
		if (!Metrics::OpenLogStream(L"spacecal_replay", file)) {
			failed = true;
			return;
		}
		recorder = std::make_unique<Recorder>(file);
		recorder->Begin(calc);
		recordedEngine = calc.engine;
		calc.observer = recorder.get();
	}

}
