#include "CalibrationRecording.h"

#include "CalibrationMetrics.h"
#include "HeadLockObserve.h"

#include <charconv>
#include <cmath>
#include <istream>
#include <limits>
#include <memory>
#include <string_view>

namespace calrec {

	namespace {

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

			bool Take(std::string_view token)
			{
				LineReader next = *this;
				std::string_view word;
				if (!next.Word(word) || word != token) return false;
				*this = next;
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

			bool Motion(double& angVelRad, double& linVelMps)
			{
				return Number(angVelRad) && std::isfinite(angVelRad) && angVelRad >= 0.0 && Number(linVelMps) && std::isfinite(linVelMps) &&
				       linVelMps >= 0.0;
			}

			bool FilterSample(jointcal::Sample& sample, bool withMotion)
			{
				return Number(sample.t) && PoseParts(sample.R, sample.p) && PoseParts(sample.Q, sample.q) &&
				       (!withMotion || Motion(sample.angVelRad, sample.linVelMps)) && jointcal::Finite(sample);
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
			    !reader.PoseParts(checkpoint.verifiedMount.Rc, checkpoint.verifiedMount.tc))
				return false;
			const bool withMotion = reader.Take("motion");
			if (withMotion) {
				auto& progress = checkpoint.progress.emplace();
				if (!reader.IntegerValue(progress.lastMountCheckBatch) || !reader.IntegerValue(progress.batchesSinceStart) ||
				    !reader.Flag(progress.softLocked))
					return false;
			}
			if (!reader.IntegerValue(count) || count > capacity) return false;
			checkpoint.samples.resize(count);
			for (auto& sample : checkpoint.samples)
				if (!reader.FilterSample(sample, withMotion)) return false;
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
					if (!reader.FilterSample(sample, withMotion)) return false;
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
			if (withMotion && continuity.recoveringRebase) {
				auto& progress = continuity.rebase;
				if (!reader.Flag(progress.jumpRestarted) || !reader.Flag(progress.mountReplaced) ||
				    !reader.IntegerValue(progress.cleanApplies) || progress.cleanApplies < 0 ||
				    !reader.IntegerValue(progress.stableBatches) || progress.stableBatches < 0)
					return false;
				for (auto* pose : {&progress.anchor, &progress.candidate}) {
					bool present;
					if (!reader.Flag(present)) return false;
					if (present && (!reader.Transform(pose->emplace()) || !pose->value().matrix().allFinite())) return false;
				}
			}
			if (!reader.AtEnd() && (!reader.Number(checkpoint.estSigR) || !std::isfinite(checkpoint.estSigR))) return false;
			if (!reader.AtEnd() && (!reader.Number(checkpoint.estSigT) || !std::isfinite(checkpoint.estSigT))) return false;
			if (!reader.AtEnd() && !reader.Flag(checkpoint.sessionConfirmed)) return false;
			if (reader.Take("quarantine")) {
				auto& progress = continuity.quarantine.emplace();
				if (!reader.IntegerValue(progress.samples) || progress.samples == 0 || progress.samples > 1000000 ||
				    continuity.pairStatus != spacecal::headlock::PairState::TrackerQuarantine)
					return false;
				for (auto* sample : {&progress.anchor, &progress.previous}) {
					if (!reader.Number(sample->timestamp) || !std::isfinite(sample->timestamp)) return false;
					for (auto* pose : {&sample->ref, &sample->target})
						if (!reader.SamplePose(*pose) || !pose->rot.allFinite() || !pose->trans.allFinite()) return false;
					sample->valid = true;
				}
				if (progress.anchor.timestamp > progress.previous.timestamp || progress.previous.timestamp > continuity.lastPairTime)
					return false;
			}
			return true;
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
			if (kind == "ref-frame") {
				int refId = 0, tgtId = 0;
				uint32_t refEpoch = 0, tgtEpoch = 0, basisGen = 0, tgtRtEpoch = 0;
				bool discarded = false, rebase = false;
				if (!reader.IntegerValue(refId) || !reader.IntegerValue(tgtId) || !reader.IntegerValue(refEpoch) ||
				    !reader.IntegerValue(tgtEpoch) || !reader.IntegerValue(basisGen) || !reader.IntegerValue(tgtRtEpoch) ||
				    !reader.Flag(discarded) || !reader.Flag(rebase) || !reader.AtEnd())
					return "ref-frame needs 6 integers and 2 flags";
				if (!discarded) calc.InterruptSamples(false);
				++report.refFrameEvents;
				return {};
			}
			if (kind == "hl-status") {
				double ts = 0.0, innMm = 0.0, innDeg = 0.0, deltaMm = 0.0, deltaDeg = 0.0, rebaseMm = 0.0, rebaseDeg = 0.0;
				unsigned phase = 0, state = 0, reason = 0;
				uint32_t rebases = 0;
				if (!reader.Number(ts) || !reader.IntegerValue(phase) || !reader.IntegerValue(state) || !reader.IntegerValue(reason) ||
				    !reader.IntegerValue(rebases) || !reader.Number(innMm) || !reader.Number(innDeg) || !reader.Number(deltaMm) ||
				    !reader.Number(deltaDeg) || !reader.Number(rebaseMm) || !reader.Number(rebaseDeg) || !reader.AtEnd())
					return "hl-status needs 11 values";
				if (!std::isfinite(ts) || ts < 0 || phase > static_cast<unsigned>(spacecal::HeadLockPhase::Handback) ||
				    state > protocol::HeadLockExiting || reason > protocol::HeadLockReasonOriginUnverified)
					return "invalid hl-status state or time";
				for (auto value : {innMm, innDeg, deltaMm, deltaDeg, rebaseMm, rebaseDeg})
					if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
						return "invalid hl-status measurement";
				++report.headLockStatusEvents;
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
			if (kind == "auto-progress") {
				CalibrationCalc::AutomaticProgress progress;
				if (!reader.IntegerValue(progress.pushedSamples) || !reader.IntegerValue(progress.lastFitSamples) ||
				    !reader.IntegerValue(progress.lastFallbackSample) || !reader.IntegerValue(progress.oneShotProgressPct) ||
				    !reader.Number(progress.lastApply) || !reader.Number(progress.lastFallbackAttempt) ||
				    !reader.Flag(progress.lastApplyFromFilter))
					return "invalid automatic solve progress";
				auto& fit = progress.previousFit;
				if (!reader.AtEnd() && (!reader.Number(fit.score) || !std::isfinite(fit.score) || !reader.Transform(fit.calibration) ||
				                        !reader.Transform(fit.mount) || !reader.AtEnd()))
					return "invalid previous fit";
				if (!calc.RestoreProgress(progress)) return "inconsistent automatic solve progress";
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
				if (discardSamples) admission.clear();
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
				    !reader.SamplePose(sample.target)) {
					return "sample needs a valid flag, a timestamp and two poses of 12 numbers";
				}
				if (!reader.AtEnd() && (!reader.Motion(sample.angVelRad, sample.linVelMps) || !reader.AtEnd()))
					return "sample motion needs nonnegative angular and linear speeds";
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
				if (accepted) {
					++report.acceptedSamples;
					if (calc.engine == ContinuousEngine::Filter && !calc.Filter().Trusted()) ++report.untrustedSamples;
				}
				if (batches != calc.FilterBatches()) {
					const auto& diag = calc.Filter().LastMountDiag();
					if (diag.evaluated) {
						++report.mountCheckAttempts;
						if (diag.accepted) {
							++report.mountCheckAccepts;
						}
						else {
							const size_t idx = static_cast<size_t>(diag.reject);
							if (idx < report.mountRejectCounts.size()) ++report.mountRejectCounts[idx];
							if (!diag.trusted && std::isfinite(diag.maxEig) && diag.maxEig < report.bestUntrustedMaxEig) {
								report.bestUntrustedMaxEig = diag.maxEig;
								report.bestUntrustedWindow = diag.window;
								report.bestUntrustedSigRDeg = diag.sigRDeg;
								report.bestUntrustedSigTMm = diag.sigTMm;
							}
						}
					}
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
					returned = solve.call.incremental ? calc.ApplyAutomaticFilter(&lerp) : calc.ComputeAutomaticOneshot();
				}
				else {
					returned = solve.call.incremental ? calc.ComputeIncremental(lerp, solve.call.threshold, solve.call.relPoseMaxError,
					                                                            solve.call.ignoreOutliers)
					                                  : calc.ComputeOneshot(solve.call.ignoreOutliers);
				}
				solve.replayed = SolveOutcome::Capture(calc, returned, lerp);
				if (returned) {
					if (calc.LastApplyFromFilter())
						++report.filterSolves;
					else if (calc.engine == ContinuousEngine::Filter)
						++report.legacyFallbackSolves;
				}
				if (returned && Metrics::error_rawComputed.lastTs() == Metrics::CurrentTime)
					solve.rmsMm = Metrics::error_rawComputed.last();
				report.solves.push_back(solve);
				return {};
			}
			return "unknown record '" + std::string(kind) + "'";
		}

	}

	ReplayReport Replay(std::istream& in, CalibrationCalc& calc, const ReplayOptions& options)
	{
		ReplayReport report;
		struct RestoreLogging
		{
			CalibrationCalc& calc;
			CalibrationObserver* observer;
			bool enabled;

			~RestoreLogging()
			{
				calc.observer = observer;
				Metrics::enableLogs = enabled;
			}
		} restore{calc, calc.observer, Metrics::enableLogs};
		Metrics::enableLogs = false;
		calc.observer = nullptr;
		calc.ReplayMountTiming(false);
		calc.engine = options.solver.value_or(calc.engine);
		calc.guardPairMotion = calc.guardOrigin = options.guardPairs;
		spacecal::HeadLockController replayLock;
		replayLock.SetMode(spacecal::CalibrationMode::HeadLock, 0.0);
		replayLock.Start();

		constexpr std::streamsize maxLine = 16 * 1024 * 1024;
		auto buffer = std::make_unique_for_overwrite<char[]>(maxLine + 1);
		std::deque<bool> admission;
		size_t number = 0;
		bool sawHeader = false;
		while (in.getline(buffer.get(), maxLine + 1)) {
			++number;
			const auto length = static_cast<size_t>(in.gcount() - (in.eof() ? 0 : 1));
			std::string_view line(buffer.get(), length);
			if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
			if (!sawHeader) {
				if (line != kFormatHeader) {
					report.error = "line 1: expected '" + std::string(kFormatHeader) + "'";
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
		if (report.error.empty() && (in.bad() || (in.fail() && !in.eof())))
			report.error = "line " + std::to_string(number + 1) + (in.bad() ? " read failed" : " exceeds the recording size limit");
		if (!sawHeader && report.error.empty()) report.error = "empty recording";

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

}
