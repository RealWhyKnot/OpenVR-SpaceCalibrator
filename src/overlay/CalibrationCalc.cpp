#include "CalibrationCalc.h"
#include "TrackingLog.h"
#include "CalibrationJoint.h"
#include "CalibrationMath.h"
#include "CalibrationMetrics.h"
#include "Protocol.h"

const double CalibrationCalc::AxisVarianceThreshold = 0.001;

namespace hl = spacecal::headlock;

namespace {
	hl::Pose FilterPose(const Eigen::Matrix3d& rot, const Eigen::Vector3d& pos)
	{
		const Eigen::Quaterniond q = Eigen::Quaterniond(rot).normalized();
		return {{q.w(), q.x(), q.y(), q.z()}, {pos.x(), pos.y(), pos.z()}};
	}

	Pose BasisPose(const hl::Pose& pose)
	{
		Pose out;
		out.rot = Eigen::Quaterniond(pose.q.w, pose.q.x, pose.q.y, pose.q.z).toRotationMatrix();
		out.trans = Eigen::Vector3d(pose.p.x, pose.p.y, pose.p.z);
		return out;
	}

	bool QuarantinePairConsistent(const Sample& a, const Sample& b, double maxRotDiffRad, double maxLeverMetres, double posSlackMetres)
	{
		const double headRot = Eigen::AngleAxisd(a.ref.rot.transpose() * b.ref.rot).angle();
		const double trackerRot = Eigen::AngleAxisd(a.target.rot.transpose() * b.target.rot).angle();
		const double headPos = (b.ref.trans - a.ref.trans).norm();
		const double trackerPos = (b.target.trans - a.target.trans).norm();
		if (!std::isfinite(headRot) || !std::isfinite(trackerRot) || !std::isfinite(headPos) || !std::isfinite(trackerPos)) return false;
		if (std::fabs(headRot - trackerRot) > maxRotDiffRad) return false;
		if (trackerPos > headPos + maxLeverMetres * headRot + posSlackMetres) return false;
		if (headPos > trackerPos + maxLeverMetres * trackerRot + posSlackMetres) return false;
		return true;
	}
}

bool CalibrationCalc::PushSample(const Sample& raw, double referenceTime, double trackerTime)
{
	if (observer) observer->OnMountCheckMode(asyncMountCheck);
	const bool accepted = AdmitSample(raw, referenceTime, trackerTime);
	if (observer) {
		if (std::isfinite(referenceTime) && std::isfinite(trackerTime))
			observer->OnTimedSample(raw, referenceTime, trackerTime);
		else
			observer->OnSample(raw);
	}
	return accepted;
}

bool CalibrationCalc::AdmitSample(Sample sample, double referenceTime, double trackerTime)
{
	if (engine == ContinuousEngine::Filter && guardPairMotion) {
		if (!sample.valid || !std::isfinite(sample.timestamp) || !sample.ref.rot.allFinite() || !sample.ref.trans.allFinite() ||
		    !sample.target.rot.allFinite() || !sample.target.trans.allFinite()) {
			InterruptSamples();
			return false;
		}
		if (sample.timestamp <= m_lastPairTime ||
		    (std::isfinite(referenceTime) && std::isfinite(trackerTime) && std::fabs(referenceTime - trackerTime) > hl::kPairSkewSeconds))
			return false;
		AdvancePairTime(sample.timestamp);
		const bool gap = sample.timestamp - m_lastPairTime > hl::kGapSeconds;
		m_lastPairTime = sample.timestamp;
		if (gap) InterruptSamples(false);
		if (m_waitForDriverBasis && useDriverBasis) return false;
		const bool trustedMount = m_filter.Trusted();
		if (trustedMount || guardOrigin) {
			hl::Pose mountForGuard;
			if (trustedMount) {
				if (!m_guardMountSet) {
					const jointcal::State& fs = m_filter.Get();
					m_guardMount = FilterPose(fs.Rx, fs.x);
					m_guardMountSet = true;
				}
				mountForGuard = m_guardMount;
			}
			hl::Input pair;
			pair.ta = std::isfinite(referenceTime) ? referenceTime : sample.timestamp;
			pair.tb = std::isfinite(trackerTime) ? trackerTime : sample.timestamp;
			pair.hmd = FilterPose(sample.ref.rot, sample.ref.trans);
			pair.tracker = hl::ImpliedHmd(FilterPose(sample.target.rot, sample.target.trans), mountForGuard);
			pair.trackerOk = true;
			hl::Params params;
			params.absorb = guardOrigin;
			if (trustedMount && m_isValid) {
				const hl::Pose normalizedHead = hl::Product(m_pairGuard.Basis(), pair.hmd);
				const hl::Pose calibratedTracker =
				    hl::Product(FilterPose(m_estimatedTransformation.linear(), m_estimatedTransformation.translation()), pair.tracker);
				pair.calibratedPos = hl::Distance(normalizedHead, calibratedTracker);
				pair.calibratedRot = hl::Turn(normalizedHead, calibratedTracker);
				pair.originPlausible = pair.calibratedPos > params.jumpPos || pair.calibratedRot > params.jumpRot;
			}
			const hl::PairState previous = m_pairStatus;
			auto state = m_pairGuard.Observe(pair, params, !useDriverBasis);
			if (state == hl::PairState::Duplicate) return false;
			if (!trustedMount && state == hl::PairState::TrackerQuarantine) {
				m_pairGuard.Reseed();
				state = hl::PairState::Accept;
			}
			if (state == hl::PairState::OriginConfirmed && useDriverBasis) {
				m_quarantine.reset();
				m_waitForDriverBasis = true;
				m_driverBasisDeadline = sample.timestamp + hl::kOriginPendingSeconds + hl::kOriginBridgeSeconds;
				m_pairStatus = hl::PairState::OriginPending;
				InterruptSamples(true);
				return false;
			}
			if (state == hl::PairState::TrackerQuarantine && m_pairGuard.Quarantined()) {
				if (ObserveQuarantineRecovery(sample)) {
					m_quarantine.reset();
					const jointcal::State oldMount = m_filter.Get();
					m_filter.Reset();
					m_filter.SetMountPrior(oldMount.Rx, oldMount.x, false);
					m_mountTrusted = false;
					m_filterAge = 0;
					m_filterHeld = 0;
					m_filterFresh = false;
					m_samples.clear();
					m_pairGuard.Reseed();
					m_guardMountSet = false;
					state = hl::PairState::Accept;
				}
			}
			else {
				m_quarantine.reset();
			}
			m_pairStatus = state;
			const bool origin = state == hl::PairState::OriginConfirmed;
			if (state == hl::PairState::OriginTimeout) {
				m_pairGuard.Reseed();
				m_samples.clear();
				InterruptSamples(true);
				return false;
			}
			const bool quarantineWipe = m_pairStatus == hl::PairState::TrackerQuarantine && !m_filter.CheckingSlip() && trustedMount;
			const bool boundary = m_pairStatus != previous && (m_pairStatus == hl::PairState::OriginPending || quarantineWipe);
			if (boundary || origin) {
				m_filter.Interrupt(true);
				m_filterFresh = false;
			}
			if (origin) {
				m_samples.clear();
				BeginRebaseRecovery();
				AdvancePairTime(sample.timestamp);
			}
			if (state != hl::PairState::Accept && !origin) {
				m_filter.Interrupt(false);
				m_filterFresh = false;
				return false;
			}
		}
		else {
			m_quarantine.reset();
			m_pairStatus = hl::PairState::Accept;
		}
	}
	const hl::Pose& referenceBasis = m_pairGuard.Basis();
	if (sample.valid && (hl::Distance(referenceBasis, {}) > 0.0 || hl::Turn(referenceBasis, {}) > 0.0)) {
		const Pose basis = BasisPose(referenceBasis);
		sample.ref.trans = basis.rot * sample.ref.trans + basis.trans;
		sample.ref.rot = basis.rot * sample.ref.rot;
	}
	m_samples.push_back(sample);
	++m_progress.pushedSamples;
	if (engine == ContinuousEngine::Filter && sample.valid) FeedFilter(sample);
	return true;
}

void CalibrationCalc::InterruptSamples(bool boundary)
{
	if (engine != ContinuousEngine::Filter) return;
	if (boundary) m_quarantine.reset();
	m_pairGuard.Interrupt();
	m_filter.Interrupt(boundary);
	m_filterFresh = false;
}

void CalibrationCalc::SetPairPolicy(bool guardMotion, bool originGuard, bool driverBasis)
{
	if (guardPairMotion == guardMotion && guardOrigin == originGuard && useDriverBasis == driverBasis) return;
	guardPairMotion = guardMotion;
	guardOrigin = originGuard;
	useDriverBasis = driverBasis;
	if ((!useDriverBasis && m_waitForDriverBasis) || (!guardOrigin && m_pairGuard.Pending())) SetReferenceBasis(m_driverBasis, false, true);
	if (observer) observer->OnPairPolicy(guardPairMotion, guardOrigin, useDriverBasis);
}

void CalibrationCalc::AdvancePairTime(double time)
{
	if (m_waitForDriverBasis && time >= m_driverBasisDeadline) SetReferenceBasis(m_driverBasis, false, true);
	if (!m_recoveringRebase || !std::isfinite(time)) return;
	if (!m_rebaseDeadline) m_rebaseDeadline = time + kRebaseRecoverySeconds;
	if (time < m_rebaseDeadline) return;

	const bool cleanNonHeld =
	    m_filterHeld == 0 && m_rebase.cleanApplies >= kFilterConfirmBatches && m_filter.LastBatchOk() && m_filter.HasCalibration();
	const bool settledCandidateReady =
	    m_filterAge >= kFilterConfirmBatches && m_filter.LastBatchOk() && m_filter.HasCalibration() &&
	    (m_rebase.jumpRestarted || m_rebase.mountReplaced ||
		 (!m_filter.CheckingSlip() && !m_filter.MountCheckPending() && m_rebase.stableBatches >= kFilterConfirmBatches));
	bool settledRecovery = false;
	if (settledCandidateReady) {
		const jointcal::State& state = m_filter.Get();
		Eigen::AffineCompact3d candidate = Eigen::AffineCompact3d::Identity();
		candidate.linear() = state.Rc;
		candidate.translation() = state.tc;
		double error = INFINITY;
		Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
		if (ValidateCalibration(candidate, &error, &posOffset, nullptr, true) && error <= kFilterHoldMetres) {
			const double mountDiff = m_relativePosCalibrated ? (posOffset - m_refToTargetPose.translation()).norm() : 0.0;
			const bool mountConsistent = m_rebase.jumpRestarted || m_rebase.mountReplaced || !m_relativePosCalibrated ||
			                             m_filter.HasRecoveryWindow() || mountDiff <= kFilterHoldMetres ||
			                             (m_filter.HasMountCheckWindow() && error <= 0.008 && mountDiff <= 0.030);
			if (mountConsistent) settledRecovery = true;
		}
	}
	if (cleanNonHeld || settledRecovery) {
		ClearRebaseRecovery();
		m_filterHeld = 0;
		m_filterFresh = true;
		m_filterAge = kFilterConfirmBatches;
	}
}

void CalibrationCalc::SetReferenceFrame(const ReferenceFrame& frame)
{
	if (frame == m_referenceFrame) return;
	const bool sameDevices = m_referenceFrame.referenceID == frame.referenceID && m_referenceFrame.targetID == frame.targetID;
	const bool basisChanged = m_referenceFrame.basisGeneration != frame.basisGeneration;
	const bool refChanged = m_referenceFrame.referenceEpoch != frame.referenceEpoch;
	const bool targetChanged =
	    m_referenceFrame.targetEpoch != frame.targetEpoch || m_referenceFrame.targetRuntimeEpoch != frame.targetRuntimeEpoch;
	const hl::Pose basis = sameDevices && !basisChanged ? m_pairGuard.Basis() : hl::Pose{};
	m_referenceFrame = frame;
	const bool oneShotCollecting = engine == ContinuousEngine::Legacy && !m_isValid;
	const bool trustedTargetJump = engine == ContinuousEngine::Filter && m_filter.Trusted() && targetChanged;
	if (sameDevices && !basisChanged &&
	    ((oneShotCollecting && (refChanged || targetChanged)) || (!refChanged && targetChanged && !trustedTargetJump))) {
		if (observer)
			observer->OnReferenceFrame(frame.referenceID, frame.targetID, frame.referenceEpoch, frame.targetEpoch, frame.basisGeneration,
			                           frame.targetRuntimeEpoch, false, false);
		InterruptSamples(false);
		return;
	}
	const bool confirmedRebase = sameDevices && (basisChanged || refChanged || trustedTargetJump);
	if (Metrics::enableLogs && sameDevices) {
		char line[220];
		snprintf(line, sizeof line, "reference frame reset: refEp=%u tgtEp=%u basisGen=%u tgtRtEp=%u cause=%s%s%s rebase=%d trusted=%d",
		         frame.referenceEpoch, frame.targetEpoch, frame.basisGeneration, frame.targetRuntimeEpoch, basisChanged ? "basis," : "",
		         refChanged ? "ref," : "", targetChanged ? "tgt" : "", confirmedRebase ? 1 : 0, m_filter.Trusted() ? 1 : 0);
		Metrics::WriteRecurring(Metrics::Recurring::FrameReset, line);
	}
	if (observer)
		observer->OnReferenceFrame(frame.referenceID, frame.targetID, frame.referenceEpoch, frame.targetEpoch, frame.basisGeneration,
		                           frame.targetRuntimeEpoch, true, confirmedRebase);
	SetReferenceBasis(basis, confirmedRebase, true);
}

void CalibrationCalc::ResetReferenceFrame()
{
	m_referenceFrame = {};
	SetReferenceBasis({}, false, true);
}

void CalibrationCalc::SetReferenceBasis(const hl::Pose& basis, bool confirmedRebase, bool discardSamples)
{
	if (!hl::detail::Usable(basis)) return;
	m_driverBasis = {hl::detail::Normalize(basis.q), basis.p};
	m_pairGuard.SetBasis(m_driverBasis);
	m_waitForDriverBasis = false;
	m_driverBasisDeadline = 0.0;
	m_pairStatus = hl::PairState::Accept;
	m_quarantine.reset();
	if (discardSamples) {
		m_samples.clear();
		m_progress.previousFit = {};
		m_progress.lastFitSamples = 0;
		m_progress.pushedSamples = 0;
		m_progress.lastFallbackSample = 0;
		m_progress.oneShotProgressPct = 0;
		if (!confirmedRebase) ClearRebaseRecovery();
	}
	InterruptSamples(true);
	if (confirmedRebase) BeginRebaseRecovery();
	if (observer) observer->OnReferenceBasis(basis, confirmedRebase, discardSamples);
}

void CalibrationCalc::BeginRebaseRecovery()
{
	m_filterAge = 0;
	m_filterHeld = 0;
	m_recoveringRebase = engine == ContinuousEngine::Filter && m_isValid;
	m_rebaseDeadline = 0.0;
	const auto previousAnchor = m_rebase.anchor;
	m_rebase = {};
	if (m_recoveringRebase) m_rebase.anchor = previousAnchor.value_or(m_estimatedTransformation);
}

void CalibrationCalc::ClearRebaseRecovery()
{
	m_recoveringRebase = false;
	m_rebaseDeadline = 0.0;
	m_rebase = {};
}

void CalibrationCalc::Clear()
{
	m_estimatedTransformation.setIdentity();
	m_isValid = false;
	m_progress = {};
	m_samples.clear();
	m_axisVariance = 0.0;
	m_refToTargetPose = Eigen::AffineCompact3d::Identity();
	m_relativePosCalibrated = false;
	m_mountTrusted = false;
	m_lastRejection = SolveRejection::None;
	m_rejectionDetail.clear();
	SeedFilter();
	if (observer) observer->OnClear();
}

bool CalibrationCalc::RestoreProgress(const AutomaticProgress& progress)
{
	const auto validTime = [](double time) {
		return std::isfinite(time) || time == -INFINITY;
	};
	if (progress.lastFitSamples > progress.pushedSamples || progress.lastFallbackSample > progress.pushedSamples ||
	    progress.pushedSamples < m_samples.size() || progress.pushedSamples > 1000000000000ULL || progress.oneShotProgressPct < 0 ||
	    progress.oneShotProgressPct > 100 || !validTime(progress.lastApply) || !validTime(progress.lastFallbackAttempt) ||
	    !(progress.previousFit.score >= 0) || !progress.previousFit.calibration.matrix().allFinite() ||
	    !progress.previousFit.mount.matrix().allFinite())
		return false;
	m_progress = progress;
	return true;
}

bool CalibrationCalc::RestoreFilter(const jointcal::FilterCheckpoint& snapshot)
{
	if (!m_filter.Restore(snapshot)) return false;
	m_filterBatches = snapshot.batches;
	m_filterAge = kFilterConfirmBatches;
	m_filterFresh = false;
	m_progress.lastApplyFromFilter = m_isValid && FilterActive();
	return true;
}

CalibrationCalc::FilterContinuity CalibrationCalc::GetFilterContinuity() const
{
	return {m_pairGuard.Checkpoint(), m_guardMount,         m_driverBasis, m_pairStatus,
	        m_lastPairTime,           m_filterBatches,      m_filterAge,   m_filterHeld,
	        m_guardMountSet,          m_waitForDriverBasis, m_filterFresh, m_recoveringRebase,
	        m_driverBasisDeadline,    m_rebaseDeadline,     m_rebase,      m_quarantine};
}

void CalibrationCalc::RestoreFilterContinuity(const FilterContinuity& continuity)
{
	m_pairGuard.Restore(continuity.guard);
	m_guardMount = continuity.guardMount;
	m_driverBasis = continuity.driverBasis;
	m_pairStatus = continuity.pairStatus;
	m_lastPairTime = continuity.lastPairTime;
	m_filterBatches = continuity.batches;
	m_filterAge = continuity.age;
	m_filterHeld = continuity.held;
	m_guardMountSet = continuity.guardMountSet;
	m_waitForDriverBasis = continuity.waitForDriverBasis;
	m_driverBasisDeadline = continuity.driverBasisDeadline;
	if (m_waitForDriverBasis) m_pairGuard.SetBasis(m_driverBasis);
	m_filterFresh = continuity.fresh;
	m_recoveringRebase = continuity.recoveringRebase;
	m_rebaseDeadline = continuity.rebaseDeadline;
	m_rebase = continuity.rebase;
	if (m_recoveringRebase && m_isValid && !m_rebase.anchor) m_rebase.anchor = m_estimatedTransformation;
	m_quarantine = continuity.quarantine;
}

bool CalibrationCalc::ObserveQuarantineRecovery(const Sample& sample)
{
	if (!m_quarantine || sample.timestamp - m_quarantine->previous.timestamp > hl::kGapSeconds ||
	    !QuarantinePairConsistent(m_quarantine->previous, sample, 3.0 * jointcal::kDeg, 0.40, 0.03) ||
	    !QuarantinePairConsistent(m_quarantine->anchor, sample, 4.0 * jointcal::kDeg, 0.50, 0.05)) {
		m_quarantine = QuarantineProgress{1, sample, sample};
		return false;
	}
	m_quarantine->previous = sample;
	++m_quarantine->samples;
	return m_quarantine->samples >= kQuarantineMinSamples &&
	       sample.timestamp - m_quarantine->anchor.timestamp >= kQuarantineRecoverySeconds;
}

void CalibrationCalc::SeedFilter()
{
	m_progress.lastApplyFromFilter = false;
	m_filter.Reset();
	m_pairGuard.Reseed();
	m_quarantine.reset();
	m_guardMountSet = false;
	m_waitForDriverBasis = false;
	m_driverBasisDeadline = 0.0;
	m_lastPairTime = -INFINITY;
	m_pairStatus = hl::PairState::Accept;
	m_filterFresh = false;
	ClearRebaseRecovery();
	m_filterAge = 0;
	m_filterHeld = 0;
	m_lastFilterDiagLogTime = -INFINITY;
	m_lastMountDiagLogTime = -INFINITY;
	m_lastLoggedJumpScale = 1.0;
	m_lastLoggedSoftLock = false;
	m_haveLoggedFilterDiag = false;
	m_usingFallback = false;
	m_filter.cfg.lockRelative = lockRelativePosition;
	if (m_relativePosCalibrated) {
		m_filter.SetMountPrior(m_refToTargetPose.linear(), m_refToTargetPose.translation(), m_mountTrusted);
		if (m_mountTrusted) {
			m_guardMount = FilterPose(m_refToTargetPose.linear(), m_refToTargetPose.translation());
			m_guardMountSet = true;
		}
	}
	else {
		m_filter.SetMountPrior(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), false);
	}
}

void CalibrationCalc::FeedFilter(const Sample& sample)
{
	jointcal::Sample js;
	js.R = sample.ref.rot;
	js.p = sample.ref.trans;
	js.Q = sample.target.rot;
	js.q = sample.target.trans;
	js.t = sample.timestamp;
	js.angVelRad = sample.angVelRad;
	js.linVelMps = sample.linVelMps;
	m_filter.cfg.lockRelative = lockRelativePosition;
	m_filter.cfg.asyncCheck = asyncMountCheck;
	m_filter.cfg.guardedPairs = guardPairMotion;
	if (!m_filter.Push(js)) return;
	const auto consumption = m_filter.LastMountConsumption();
	if (observer && consumption.batch) observer->OnMountConsumption(consumption);
	m_filterFresh = true;
	++m_filterBatches;
	const jointcal::FilterEvent event = m_filter.LastEvent();
	if (event.kind == jointcal::FilterEvent::Start || event.kind == jointcal::FilterEvent::Jump) {
		m_filterAge = 0;
		if (event.kind == jointcal::FilterEvent::Jump) {
			if (m_recoveringRebase) m_rebase.jumpRestarted = true;
			const size_t keep = std::min(m_samples.size(), static_cast<size_t>(std::max(event.window, 1)) * jointcal::FilterConfig::kBatch);
			while (m_samples.size() > keep)
				m_samples.pop_front();
		}
	}
	else if (m_filterAge < kFilterConfirmBatches) {
		++m_filterAge;
	}
	if (event.kind == jointcal::FilterEvent::MountReplace || event.kind == jointcal::FilterEvent::MountConfirm) {
		if (event.kind == jointcal::FilterEvent::MountReplace) {
			m_pairGuard.Reseed();
			if (m_recoveringRebase) m_rebase.mountReplaced = true;
		}
		m_guardMount = FilterPose(m_filter.Get().Rx, m_filter.Get().x);
		m_guardMountSet = true;
	}
	if (m_recoveringRebase && m_filter.HasCalibration() && m_filter.LastBatchOk()) {
		const jointcal::State& state = m_filter.Get();
		Eigen::AffineCompact3d candidate = Eigen::AffineCompact3d::Identity();
		candidate.linear() = state.Rc;
		candidate.translation() = state.tc;
		if (candidate.matrix().allFinite()) {
			if (m_rebase.candidate && sample.target.trans.allFinite()) {
				const double stepMove = (candidate * sample.target.trans - *m_rebase.candidate * sample.target.trans).norm();
				const double stepTurn = Eigen::AngleAxisd(candidate.linear() * m_rebase.candidate->linear().transpose()).angle();
				constexpr double kSettleMoveMetres = 0.002;
				constexpr double kSettleTurnRadians = 0.15 * EIGEN_PI / 180.0;
				if (stepMove <= kSettleMoveMetres && stepTurn <= kSettleTurnRadians) {
					if (m_rebase.stableBatches < kFilterConfirmBatches) ++m_rebase.stableBatches;
				}
				else {
					m_rebase.stableBatches = 0;
				}
			}
			else {
				m_rebase.stableBatches = 0;
			}
			m_rebase.candidate = candidate;
		}
		else {
			m_rebase.candidate.reset();
			m_rebase.stableBatches = 0;
		}
	}
	AnnotateFilterEvent(event);
	if (Metrics::enableLogs) {
		spacecal::tracking::Current().FilterBatch(*this);
		const double now = Metrics::timestamp();
		const double jumpScale = m_filter.CurrentJumpThresholdScale();
		const bool softLocked = m_filter.SoftLocked();
		const bool softChanged = m_haveLoggedFilterDiag && softLocked != m_lastLoggedSoftLock;
		const bool scaleChanged = m_haveLoggedFilterDiag && std::fabs(jumpScale - m_lastLoggedJumpScale) >= 0.15;
		const bool periodic = !m_haveLoggedFilterDiag || now - m_lastFilterDiagLogTime >= 120.0;
		if (periodic || ((softChanged || scaleChanged) && now - m_lastFilterDiagLogTime >= 30.0)) {
			m_lastFilterDiagLogTime = now;
			m_lastLoggedJumpScale = jumpScale;
			m_lastLoggedSoftLock = softLocked;
			m_haveLoggedFilterDiag = true;
			char line[180];
			snprintf(line, sizeof line, "filter diag: estSigR=%.3f deg estSigT=%.2f mm jumpScale=%.2f softLock=%d",
			         m_filter.NoiseFloorDeg(), m_filter.NoiseFloorMm(), jumpScale, softLocked ? 1 : 0);
			Metrics::WriteLogAnnotation(line);
		}
		const auto& diag = m_filter.LastMountDiag();
		if (diag.evaluated && !diag.accepted && (!m_filter.Trusted() || diag.reject != jointcal::MountReject::NotPhysical) &&
		    now - m_lastMountDiagLogTime >= 60.0) {
			m_lastMountDiagLogTime = now;
			char line[220];
			snprintf(line, sizeof line, "mount check rejected (%s): m=%d maxEig=%.2f settledEig=%.2f wald=%.1f sigR=%.3fdeg sigT=%.2fmm",
			         jointcal::MountRejectName(diag.reject), diag.window, diag.maxEig, diag.settledEig, diag.wald, diag.sigRDeg,
			         diag.sigTMm);
			Metrics::WriteLogAnnotation(line);
		}
	}
}

void CalibrationCalc::AnnotateFilterEvent(const jointcal::FilterEvent& event) const
{
	char line[160];
	switch (event.kind) {
		case jointcal::FilterEvent::Start:
			snprintf(line, sizeof line, "Filter started (mount %s)", m_filter.Trusted() ? "from profile" : "unverified");
			break;
		case jointcal::FilterEvent::Jump:
			snprintf(line, sizeof line, "Filter detected a calibration jump over %d batches (score %.1f) and restarted", event.window,
			         event.stat);
			break;
		case jointcal::FilterEvent::MountReplace:
			snprintf(line, sizeof line, "Filter %s the mount estimate (Wald %.0f over %d samples)",
			         FilterMountVerified() ? "replaced" : "provisionally adopted", event.stat, event.window);
			break;
		case jointcal::FilterEvent::MountConfirm:
			snprintf(line, sizeof line, "Filter confirmed the mount estimate (Wald %.1f over %d samples)", event.stat, event.window);
			break;
		default: return;
	}
	Metrics::WriteLogAnnotation(line);
}

void CalibrationCalc::NoteFilterHold(const char* reason, double movedMm, double turnedDeg, double rmsMm)
{
	if (!Metrics::enableLogs) return;
	char line[200];
	if (std::isfinite(rmsMm)) {
		snprintf(line, sizeof line, "ApplyFilter held (%s): delta %.1f mm / %.2f deg, rms %.2f mm", reason, movedMm, turnedDeg, rmsMm);
	}
	else {
		snprintf(line, sizeof line, "ApplyFilter held (%s): delta %.1f mm / %.2f deg", reason, movedMm, turnedDeg);
	}
	spacecal::tracking::Current().FilterHold();
	Metrics::WriteRecurring(Metrics::Recurring::FilterHeld, line);
}

void CalibrationCalc::NoteLegacyFallback()
{
	if (!Metrics::enableLogs) return;
	spacecal::tracking::Current().Fallback();
	m_usingFallback = true;
	char line[160];
	snprintf(line, sizeof line, "Filter fallback to legacy solver (filterActive=%d, trusted=%d, lastBatchOk=%d)", FilterActive() ? 1 : 0,
	         m_filter.Trusted() ? 1 : 0, m_filter.LastBatchOk() ? 1 : 0);
	Metrics::WriteRecurring(Metrics::Recurring::Fallback, line);
}

bool CalibrationCalc::RebaseCorrectionIsSafe(const Eigen::AffineCompact3d& calibration, double* movedOut, double* turnedOut) const
{
	if (movedOut) *movedOut = INFINITY;
	if (turnedOut) *turnedOut = INFINITY;
	if (m_samples.empty()) return false;
	const Sample& sample = m_samples.back();
	if (!sample.valid) return false;
	const Eigen::Vector3d eye =
	    sample.target.trans - sample.target.rot * (m_refToTargetPose.linear().transpose() * m_refToTargetPose.translation());
	const Eigen::AffineCompact3d& anchor = m_rebase.anchor ? *m_rebase.anchor : m_estimatedTransformation;
	const double moved = (calibration * eye - anchor * eye).norm();
	const double turned = Eigen::AngleAxisd(calibration.linear() * anchor.linear().transpose()).angle();
	if (movedOut) *movedOut = moved;
	if (turnedOut) *turnedOut = turned;
	return moved <= kFilterHoldMetres && turned <= kFilterHoldRadians;
}

CalibrationCalc::FilterOutcome CalibrationCalc::ApplyFilter(bool& lerp)
{
	if (!FilterActive()) return FilterOutcome::Unavailable;
	if (!m_filterFresh) return FilterOutcome::Held;
	m_filterFresh = false;
	if (!m_filter.LastBatchOk()) return FilterOutcome::Unavailable;

	const jointcal::State& state = m_filter.Get();
	Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
	calibration.linear() = state.Rc;
	calibration.translation() = state.tc;
	Eigen::AffineCompact3d relative = Eigen::AffineCompact3d::Identity();
	relative.linear() = state.Rx;
	relative.translation() = state.x;
	if (!calibration.matrix().allFinite() || !relative.matrix().allFinite()) return FilterOutcome::Unavailable;

	double moved = 0.0;
	double turned = 0.0;
	if (m_recoveringRebase && !RebaseCorrectionIsSafe(calibration, &moved, &turned)) {
		++m_filterHeld;
		m_rebase.cleanApplies = 0;
		NoteFilterHold("rebase-anchor", moved * 1000.0, turned * 180.0 / EIGEN_PI, NAN);
		return FilterOutcome::Held;
	}
	if (!m_recoveringRebase && m_isValid && m_filterAge < kFilterConfirmBatches) {
		const Eigen::Vector3d point = (!m_samples.empty() && m_samples.back().valid && m_samples.back().target.trans.allFinite())
		                                  ? Eigen::Vector3d(m_samples.back().target.trans)
		                                  : Eigen::Vector3d(Eigen::Vector3d::Zero());
		moved = (calibration * point - m_estimatedTransformation * point).norm();
		turned = Eigen::AngleAxisd(calibration.linear() * m_estimatedTransformation.linear().transpose()).angle();
		if (moved > kFilterHoldMetres || turned > kFilterHoldRadians) {
			NoteFilterHold("filter-hold", moved * 1000.0, turned * 180.0 / EIGEN_PI, NAN);
			if (++m_filterHeld <= kFilterHoldLimitBatches) return FilterOutcome::Held;
			return FilterOutcome::Unavailable;
		}
	}

	double error = INFINITY;
	Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
	if (!ValidateCalibration(calibration, &error, &posOffset, nullptr, true)) {
		NoteFilterHold("invalid", moved * 1000.0, turned * 180.0 / EIGEN_PI, std::isfinite(error) ? error * 1000.0 : NAN);
		return FilterOutcome::Unavailable;
	}
	if (m_recoveringRebase) {
		const bool highRms = error > kFilterHoldMetres;
		const bool mountJump = !m_rebase.jumpRestarted && !m_rebase.mountReplaced && m_relativePosCalibrated &&
		                       (posOffset - m_refToTargetPose.translation()).norm() > kFilterHoldMetres;
		if (highRms || mountJump) {
			++m_filterHeld;
			m_rebase.cleanApplies = 0;
			NoteFilterHold(highRms ? "rebase-rms" : "rebase-mount", moved * 1000.0, turned * 180.0 / EIGEN_PI, error * 1000.0);
			return FilterOutcome::Held;
		}
	}
	Metrics::RecordTimestamp();
	Metrics::posOffset_rawComputed.Push(posOffset * 1000);
	Metrics::error_rawComputed.Push(error * 1000);
	Metrics::posOffset_currentCal.Push(posOffset * 1000);
	Metrics::error_currentCal.Push(error * 1000);
	if (m_samples.size() >= 3) {
		const double axisVar = ComputeAxisVariance()(1);
		if (std::isfinite(axisVar)) Metrics::axisIndependence.Push(axisVar);
	}

	if (m_usingFallback) {
		Metrics::WriteRecurring(Metrics::Recurring::Resumed, "Filter resumed after legacy fallback");
		m_usingFallback = false;
	}
	m_filterHeld = 0;
	if (m_recoveringRebase) {
		if (m_rebase.cleanApplies < kFilterConfirmBatches) ++m_rebase.cleanApplies;
		if (m_filter.HasRecoveryWindow()) ClearRebaseRecovery();
	}
	lerp = m_isValid;
	m_isValid = true;
	m_progress.lastApplyFromFilter = true;
	m_estimatedTransformation = calibration;
	m_refToTargetPose = relative;
	m_relativePosCalibrated = true;
	m_guardMount = FilterPose(state.Rx, state.x);
	m_guardMountSet = true;
	if (!m_samples.empty()) ComputeInstantOffset();
	Metrics::calibrationApplied.Push(Metrics::AppliedSolve::Filter);
	return FilterOutcome::Applied;
}

bool CalibrationCalc::ComputeOneshot(const bool ignoreOutliers)
{
	const bool returned = ComputeOneshotImpl(ignoreOutliers);
	if (observer) observer->OnSolve(*this, SolveCall{false, 0.0, 0.0, ignoreOutliers}, returned, false);
	return returned;
}

bool CalibrationCalc::ComputeIncremental(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers)
{
	const bool returned = ComputeIncrementalImpl(lerp, threshold, relPoseMaxError, ignoreOutliers);
	if (returned) {
		m_lastRejection = SolveRejection::None;
		m_rejectionDetail.clear();
	}
	if (observer) observer->OnSolve(*this, SolveCall{true, threshold, relPoseMaxError, ignoreOutliers}, returned, lerp);
	return returned;
}

void CalibrationCalc::NoteRejection(SolveRejection reason, double value, double other)
{
	const bool changed = reason != m_lastRejection;
	m_lastRejection = reason;

	char line[200];
	switch (reason) {
		case SolveRejection::LowRotation:
			snprintf(line, sizeof line, "Rejected solve: not enough rotation in the samples (axis variance %.5f)", value);
			break;
		case SolveRejection::FailedValidation:
			snprintf(line, sizeof line, "Rejected solve: error too high (%.2f mm)", value * 1000.0);
			break;
		case SolveRejection::NoisierThanCurrent:
			snprintf(line, sizeof line,
			         "Rejected solve: new result doesn't beat the current one by the recalibration threshold (%.2f mm vs %.2f mm)",
			         value * 1000.0, other * 1000.0);
			break;
		default: m_rejectionDetail.clear(); return;
	}
	m_rejectionDetail = line;
	if (changed) Metrics::WriteRecurring(Metrics::Recurring::Rejected, line);
}

namespace {
	class StreamingLeastSquares3
	{
	public:
		StreamingLeastSquares3() : block_(kHeaderRows + kBlockRows, 4), qr_(kHeaderRows + kBlockRows, 4) { block_.setZero(); }

		void AddRows(const Eigen::Matrix3d& coefficients, const Eigen::Vector3d& constants)
		{
			block_.block<3, 3>(kHeaderRows + used_, 0) = coefficients;
			block_.block<3, 1>(kHeaderRows + used_, 3) = constants;
			used_ += 3;
			if (used_ == kBlockRows) Fold();
		}

		Eigen::Vector3d Solve()
		{
			Fold();
			const Eigen::Matrix3d r = block_.topLeftCorner<3, 3>().triangularView<Eigen::Upper>();
			const Eigen::Vector3d c = block_.block<3, 1>(0, 3);
			return Eigen::JacobiSVD<Eigen::Matrix3d>(r, Eigen::ComputeFullU | Eigen::ComputeFullV).solve(c);
		}

	private:
		static constexpr int kHeaderRows = 4;
		static constexpr int kBlockRows = 384;

		void Fold()
		{
			if (used_ == 0) return;
			qr_.compute(block_);
			block_.topRows<kHeaderRows>() = qr_.matrixQR().topRows<kHeaderRows>().triangularView<Eigen::Upper>();
			block_.bottomRows(kBlockRows).setZero();
			used_ = 0;
		}

		Eigen::Matrix<double, Eigen::Dynamic, 4> block_;
		Eigen::HouseholderQR<Eigen::Matrix<double, Eigen::Dynamic, 4>> qr_;
		int used_ = 0;
	};

	struct TranslationTerms
	{
		Eigen::Matrix3d refInverse, targetInverse;
		Eigen::Vector3d refOffset, targetOffset;
	};
}

Eigen::Vector3d CalibrationCalc::CalibrateRotation(const bool ignoreOutliers, const std::vector<bool>* valids) const
{
	std::vector<bool> ownedValids;
	if (ignoreOutliers && !valids) {
		ownedValids = DetectOutliers();
		valids = &ownedValids;
	}

	Eigen::Matrix2d crossCV = Eigen::Matrix2d::Zero();
	size_t count = 0;

	for (size_t i = 0; i < m_samples.size(); i++) {
		if (!m_samples[i].valid || (valids && i < valids->size() && !(*valids)[i])) continue;
		for (size_t j = 0; j < i; j++) {
			if (!m_samples[j].valid || (valids && j < valids->size() && !(*valids)[j])) continue;
			const auto delta = DeltaRotationSamples(m_samples[i], m_samples[j]);
			if (!delta.valid) continue;

			const Eigen::Vector2d ref(delta.ref[0], delta.ref[2]);
			const Eigen::Vector2d target(delta.target[0], delta.target[2]);
			crossCV.noalias() += ref * target.transpose();
			++count;
		}
	}

	if (count == 0) return Eigen::Vector3d::Zero();

	Eigen::JacobiSVD<Eigen::Matrix2d> svd(crossCV, Eigen::ComputeFullU | Eigen::ComputeFullV);

	Eigen::Matrix2d flip = Eigen::Matrix2d::Identity();
	if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) flip(1, 1) = -1;
	Eigen::Matrix2d rot = svd.matrixV() * flip * svd.matrixU().transpose();

	double yaw = std::atan2(rot(1, 0), rot(0, 0));

	Eigen::Vector3d euler(0.0, yaw * 180.0 / EIGEN_PI, 0.0);

	return euler;
}

Eigen::Matrix3d CalibrationCalc::CalibrateFullRotation(const bool ignoreOutliers, const std::vector<bool>* valids) const
{
	std::vector<bool> ownedValids;
	if (ignoreOutliers && !valids) {
		ownedValids = DetectOutliers();
		valids = &ownedValids;
	}

	Eigen::Matrix3d crossCV = Eigen::Matrix3d::Zero();
	size_t count = 0;
	for (size_t i = 0; i < m_samples.size(); i++) {
		if (!m_samples[i].valid || (valids && i < valids->size() && !(*valids)[i])) continue;
		for (size_t j = 0; j < i; j++) {
			if (!m_samples[j].valid || (valids && j < valids->size() && !(*valids)[j])) continue;
			const auto delta = DeltaRotationSamples(m_samples[i], m_samples[j]);
			if (!delta.valid) continue;
			crossCV.noalias() += delta.target * delta.ref.transpose();
			++count;
		}
	}

	if (count == 0) return Eigen::Matrix3d::Identity();

	const Eigen::JacobiSVD<Eigen::Matrix3d> svd(crossCV, Eigen::ComputeFullU | Eigen::ComputeFullV);
	Eigen::Matrix3d flip = Eigen::Matrix3d::Identity();
	if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) flip(2, 2) = -1;
	return svd.matrixV() * flip * svd.matrixU().transpose();
}

Eigen::Vector3d CalibrationCalc::CalibrateTranslation(const Eigen::Matrix3d& rotation, const std::vector<bool>* valids) const
{
	struct IndexedTerms
	{
		TranslationTerms t;
		Eigen::Matrix3d refRot;
		Eigen::Vector3d rawOffset;
	};
	std::vector<IndexedTerms> terms;
	terms.reserve(m_samples.size());
	for (size_t idx = 0; idx < m_samples.size(); ++idx) {
		const Sample& sample = m_samples[idx];
		if (!sample.valid) continue;
		if (valids && idx < valids->size() && !(*valids)[idx]) continue;
		const Eigen::Vector3d targetTrans = rotation * sample.target.trans;
		const Eigen::Matrix3d refInverse = sample.ref.rot.transpose();
		const Eigen::Matrix3d targetInverse = (rotation * sample.target.rot).transpose();
		const Eigen::Vector3d offset = sample.ref.trans - targetTrans;
		if (!offset.allFinite() || !refInverse.allFinite() || !targetInverse.allFinite()) continue;
		terms.push_back({{refInverse, targetInverse, refInverse * offset, targetInverse * offset}, sample.ref.rot, offset});
	}

	if (terms.size() < 2) return Eigen::Vector3d::Zero();

	auto solveCentered = [&](const std::vector<bool>* keep) -> Eigen::Vector3d {
		Eigen::Matrix3d meanRefInv = Eigen::Matrix3d::Zero();
		Eigen::Matrix3d meanTargetInv = Eigen::Matrix3d::Zero();
		Eigen::Vector3d meanRefOffset = Eigen::Vector3d::Zero();
		Eigen::Vector3d meanTargetOffset = Eigen::Vector3d::Zero();
		size_t count = 0;
		for (size_t i = 0; i < terms.size(); ++i) {
			if (keep && !(*keep)[i]) continue;
			meanRefInv.noalias() += terms[i].t.refInverse;
			meanTargetInv.noalias() += terms[i].t.targetInverse;
			meanRefOffset.noalias() += terms[i].t.refOffset;
			meanTargetOffset.noalias() += terms[i].t.targetOffset;
			++count;
		}
		if (count < 2) return Eigen::Vector3d::Zero();
		const double invCount = 1.0 / static_cast<double>(count);
		meanRefInv *= invCount;
		meanTargetInv *= invCount;
		meanRefOffset *= invCount;
		meanTargetOffset *= invCount;

		StreamingLeastSquares3 solver;
		for (size_t i = 0; i < terms.size(); ++i) {
			if (keep && !(*keep)[i]) continue;
			solver.AddRows(terms[i].t.refInverse - meanRefInv, terms[i].t.refOffset - meanRefOffset);
			solver.AddRows(terms[i].t.targetInverse - meanTargetInv, terms[i].t.targetOffset - meanTargetOffset);
		}
		return solver.Solve();
	};

	if (!valids || terms.size() < 8) return solveCentered(nullptr);

	auto medianVec = [](std::vector<double>& v) {
		if (v.empty()) return 0.0;
		const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
		std::nth_element(v.begin(), mid, v.end());
		const double hi = *mid;
		if (v.size() % 2 == 1) return hi;
		return 0.5 * (hi + *std::max_element(v.begin(), mid));
	};

	std::vector<double> weights(terms.size(), 1.0);
	Eigen::Vector3d tc = Eigen::Vector3d::Zero();
	Eigen::Vector3d x = Eigen::Vector3d::Zero();
	auto solveWeighted = [&]() -> bool {
		double sumW = 0.0;
		Eigen::Matrix3d SR = Eigen::Matrix3d::Zero();
		Eigen::Vector3d sd = Eigen::Vector3d::Zero();
		Eigen::Vector3d sRd = Eigen::Vector3d::Zero();
		for (size_t i = 0; i < terms.size(); ++i) {
			const double w = weights[i];
			if (!(w > 0.0)) continue;
			sumW += w;
			SR.noalias() += w * terms[i].refRot;
			sd.noalias() += w * terms[i].rawOffset;
			sRd.noalias() += w * terms[i].t.refOffset;
		}
		if (!(sumW > 1e-6)) return false;
		Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
		A.block<3, 3>(0, 0) = sumW * Eigen::Matrix3d::Identity();
		A.block<3, 3>(0, 3) = -SR;
		A.block<3, 3>(3, 0) = -SR.transpose();
		A.block<3, 3>(3, 3) = sumW * Eigen::Matrix3d::Identity();
		Eigen::Matrix<double, 6, 1> b;
		b.head<3>() = sd;
		b.tail<3>() = -sRd;
		const Eigen::Matrix<double, 6, 1> sol = A.completeOrthogonalDecomposition().solve(b);
		if (!sol.allFinite()) return false;
		tc = sol.head<3>();
		x = sol.tail<3>();
		return true;
	};

	if (!solveWeighted()) return solveCentered(nullptr);
	std::vector<double> errs(terms.size(), 0.0);
	double sigma = 0.005;
	auto updateResiduals = [&]() {
		for (size_t i = 0; i < terms.size(); ++i)
			errs[i] = (terms[i].t.refInverse * (tc - terms[i].rawOffset) - x).norm();
		std::vector<double> errsCopy = errs;
		sigma = std::max(0.005, medianVec(errsCopy) / 1.5382);
	};
	for (int iter = 0; iter < 5; ++iter) {
		updateResiduals();
		const double huber = jointcal::kDefaultHuberK * sigma;
		for (size_t i = 0; i < terms.size(); ++i)
			weights[i] = errs[i] <= huber ? 1.0 : huber / errs[i];
		if (!solveWeighted()) break;
	}
	updateResiduals();
	const double gate = std::max(0.05, 5.0 * sigma);
	std::vector<bool> keep(terms.size(), false);
	size_t kept = 0;
	for (size_t i = 0; i < terms.size(); ++i) {
		if (errs[i] <= gate) {
			keep[i] = true;
			++kept;
		}
	}
	if (kept >= 4 && kept * 10 >= terms.size() * 7 && kept < terms.size()) {
		const Eigen::Vector3d refined = solveCentered(&keep);
		if (refined.allFinite()) return refined;
	}
	return solveCentered(nullptr);
}

Eigen::AffineCompact3d CalibrationCalc::ComputeCalibration(const bool ignoreOutliers, std::vector<bool>* validsOut,
                                                           const std::vector<bool>* precomputedValids) const
{
	std::vector<bool> ownedValids;
	const std::vector<bool>* validsPtr = precomputedValids;
	if (ignoreOutliers && !validsPtr) {
		ownedValids = DetectOutliers();
		validsPtr = &ownedValids;
	}
	if (validsOut) *validsOut = validsPtr ? *validsPtr : std::vector<bool>{};

	Eigen::Matrix3d rotationMat = solveTilt ? CalibrateFullRotation(ignoreOutliers, validsPtr)
	                                        : quaternionRotateMatrix(VRRotationQuat(CalibrateRotation(ignoreOutliers, validsPtr)));
	Eigen::Vector3d translation = CalibrateTranslation(rotationMat, validsPtr);

	Eigen::AffineCompact3d rot(rotationMat);
	Eigen::Translation3d trans(translation);

	return trans * rot;
}


namespace {
	class PoseAverager
	{
	private:
		Eigen::Matrix4d quatSum = Eigen::Matrix4d::Zero();
		Eigen::Vector3d accum = Eigen::Vector3d::Zero();
		int i = 0;

	public:
		int Count() const { return i; }

		template <typename P> void Push(const P& pose)
		{
			const Eigen::Quaterniond rot(pose.linear());
			const Eigen::Vector4d q(rot.w(), rot.x(), rot.y(), rot.z());
			quatSum.noalias() += q * q.transpose();
			accum += pose.translation();
			++i;
		}

		Eigen::AffineCompact3d Average() const
		{
			if (i == 0) return Eigen::AffineCompact3d::Identity();
			Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver;
			solver.compute(quatSum);

			Eigen::Vector4d quatAvgV = solver.eigenvectors().col(3).real().normalized();
			Eigen::Quaterniond avgQ(quatAvgV(0), quatAvgV(1), quatAvgV(2), quatAvgV(3));
			avgQ.normalize();

			Eigen::AffineCompact3d pose(avgQ);
			pose.pretranslate(accum * (1.0 / i));

			return pose;
		}
	};
}

Eigen::AffineCompact3d CalibrationCalc::EstimateRefToTargetPose(const Eigen::AffineCompact3d& calibration,
                                                                const std::vector<bool>* valids) const
{
	auto average = [&](const std::vector<bool>* mask) {
		PoseAverager accum;
		for (size_t idx = 0; idx < m_samples.size(); ++idx) {
			const Sample& sample = m_samples[idx];
			if (!sample.valid) continue;
			if (mask && idx < mask->size() && !(*mask)[idx]) continue;
			Eigen::AffineCompact3d rel = Eigen::AffineCompact3d::Identity();
			rel.linear() = sample.ref.rot.transpose() * calibration.linear() * sample.target.rot;
			rel.translation() = sample.ref.rot.transpose() * (calibration * sample.target.trans - sample.ref.trans);
			if (!rel.matrix().allFinite()) continue;
			accum.Push(rel);
		}
		return accum;
	};
	const std::vector<bool>* activeMask = (valids && valids->size() == m_samples.size()) ? valids : nullptr;
	PoseAverager accum = average(activeMask);
	if (accum.Count() == 0 && activeMask) accum = average(nullptr);
	return accum.Average();
}

bool CalibrationCalc::CalibrateByRelPose(Eigen::AffineCompact3d& out) const
{
	PoseAverager accum;
	for (const Sample& sample : m_samples) {
		if (!sample.valid) continue;
		Eigen::AffineCompact3d cal = Eigen::AffineCompact3d::Identity();
		cal.linear() = sample.ref.rot * m_refToTargetPose.linear() * sample.target.rot.transpose();
		cal.translation() = sample.ref.trans + sample.ref.rot * m_refToTargetPose.translation() - cal.linear() * sample.target.trans;
		if (!cal.matrix().allFinite()) continue;
		accum.Push(cal);
	}
	out = accum.Average();
	return true;
}

RigidCalibrationFit FitRigidCalibration(const std::deque<Sample>& samples)
{
	RigidCalibrationFit fit;
	std::vector<jointcal::Sample> training, validation;
	training.reserve(samples.size());
	validation.reserve(samples.size() / 4);
	for (const Sample& s : samples) {
		if (!s.valid || !s.ref.rot.allFinite() || !s.ref.trans.allFinite() || !s.target.rot.allFinite() || !s.target.trans.allFinite())
			continue;
		auto& partition = (training.size() + validation.size()) % 4 == 3 ? validation : training;
		partition.push_back({s.ref.rot, s.ref.trans, s.target.rot, s.target.trans, s.timestamp, s.angVelRad, s.linVelMps});
	}
	if (training.size() < 12 || validation.size() < 4) return fit;

	Eigen::Matrix3d diversity = Eigen::Matrix3d::Zero();
	const auto& anchor = training.front().R;
	for (const auto& pair : training) {
		const Eigen::AngleAxisd rotation(anchor.transpose() * pair.R);
		const Eigen::Vector3d turn = rotation.axis() * rotation.angle();
		diversity.noalias() += turn * turn.transpose();
	}
	const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axes(diversity / double(training.size()), Eigen::EigenvaluesOnly);
	if (axes.info() != Eigen::Success || axes.eigenvalues()(1) < 0.0025) return fit;

	const auto solved = jointcal::JointSolve(training);
	if (!solved.ok || !jointcal::WellDetermined(training.cbegin(), training.cend(), 1, solved)) return fit;
	fit.calibration.linear() = solved.state.Rc;
	fit.calibration.translation() = solved.state.tc;
	fit.mount.linear() = solved.state.Rx;
	fit.mount.translation() = solved.state.x;
	if (!fit.calibration.matrix().allFinite() || !fit.mount.matrix().allFinite()) return fit;

	std::vector<double> errors;
	errors.reserve(validation.size());
	for (const auto& pair : validation) {
		const Eigen::Matrix3d turn = (pair.R * fit.mount.linear()).transpose() * fit.calibration.linear() * pair.Q;
		const Eigen::Vector3d offset = fit.calibration * pair.q - (pair.p + pair.R * fit.mount.translation());
		errors.push_back(std::max(offset.norm() / 0.012, Eigen::AngleAxisd(turn).angle() / (2.0 * jointcal::kDeg)));
	}
	auto limit = errors.begin() + (errors.size() - 1) * 9 / 10;
	std::nth_element(errors.begin(), limit, errors.end());
	fit.score = *limit;
	return fit;
}

bool CalibrationCalc::ComputeAutomaticOneshot()
{
	constexpr size_t kMinFitSamples = 40;
	constexpr size_t kNearCapFallbackSamples = 320;
	constexpr size_t kCapSamples = 500;

	if (m_samples.size() < kMinFitSamples) {
		m_progress.oneShotProgressPct = static_cast<int>((m_samples.size() * 35) / kMinFitSamples);
		return false;
	}
	const bool atCap = m_samples.size() >= kCapSamples;
	if (!atCap && m_progress.pushedSamples < m_progress.lastFitSamples + 12) return false;
	m_progress.lastFitSamples = m_progress.pushedSamples;

	const double axisVariance = ComputeAxisVariance()(1);
	const bool enoughRotation = std::isfinite(axisVariance) && axisVariance >= AxisVarianceThreshold;
	if (!enoughRotation) {
		NoteRejection(SolveRejection::LowRotation, std::isfinite(axisVariance) ? axisVariance : 0.0, 0.0);
		const double ratio = std::isfinite(axisVariance) ? std::clamp(axisVariance / AxisVarianceThreshold, 0.0, 1.0) : 0.0;
		m_progress.oneShotProgressPct = std::max(m_progress.oneShotProgressPct, 35 + static_cast<int>(ratio * 25.0));
	}
	else {
		if (m_lastRejection == SolveRejection::LowRotation) {
			m_lastRejection = SolveRejection::None;
			m_rejectionDetail.clear();
		}
		m_progress.oneShotProgressPct = std::max(m_progress.oneShotProgressPct, 60);
	}

	const RigidCalibrationFit fit = FitRigidCalibration(m_samples);
	const Eigen::Vector3d point = m_samples.back().target.trans;
	bool converged =
	    fit.score <= 1.0 && m_progress.previousFit.score <= 1.0 &&
	    (fit.calibration * point - m_progress.previousFit.calibration * point).norm() <= 0.008 &&
	    Eigen::AngleAxisd(fit.calibration.linear() * m_progress.previousFit.calibration.linear().transpose()).angle() <=
	        0.7 * jointcal::kDeg &&
	    (fit.mount.translation() - m_progress.previousFit.mount.translation()).norm() <= 0.008 &&
	    Eigen::AngleAxisd(fit.mount.linear() * m_progress.previousFit.mount.linear().transpose()).angle() <= 0.7 * jointcal::kDeg;
	if (fit.score <= 1.0) {
		m_progress.oneShotProgressPct = std::max(m_progress.oneShotProgressPct, 80);
	}
	m_progress.previousFit = fit;

	const auto refineInliers = [&](Eigen::AffineCompact3d& finalCal, Eigen::AffineCompact3d& finalMount) {
		std::vector<jointcal::Sample> allSamples;
		allSamples.reserve(m_samples.size());
		for (const Sample& s : m_samples) {
			if (!s.valid || !s.ref.rot.allFinite() || !s.ref.trans.allFinite() || !s.target.rot.allFinite() || !s.target.trans.allFinite())
				continue;
			allSamples.push_back({s.ref.rot, s.ref.trans, s.target.rot, s.target.trans, s.timestamp, s.angVelRad, s.linVelMps});
		}
		if (allSamples.size() < 16) return;
		jointcal::State init;
		init.Rc = finalCal.linear();
		init.tc = finalCal.translation();
		init.Rx = finalMount.linear();
		init.x = finalMount.translation();

		std::vector<double> rotErrs, transErrs;
		rotErrs.reserve(allSamples.size());
		transErrs.reserve(allSamples.size());
		jointcal::Vec3 er = jointcal::Vec3::Zero(), et = jointcal::Vec3::Zero();
		for (const jointcal::Sample& s : allSamples) {
			jointcal::Residual(s, init, er, et);
			rotErrs.push_back(er.norm());
			transErrs.push_back(et.norm());
		}
		std::vector<double> rotCopy = rotErrs;
		std::vector<double> transCopy = transErrs;
		const double rotGate = std::max(2.0 * jointcal::kDeg, 3.0 * jointcal::Median(rotCopy));
		const double transGate = std::max(0.015, 3.0 * jointcal::Median(transCopy));

		std::vector<jointcal::Sample> inliers;
		inliers.reserve(allSamples.size());
		for (size_t i = 0; i < allSamples.size(); ++i) {
			if (rotErrs[i] <= rotGate && transErrs[i] <= transGate) inliers.push_back(allSamples[i]);
		}
		const auto& refitSamples = inliers.size() >= 16 ? inliers : allSamples;
		const auto rmsPair = [](const std::vector<jointcal::Sample>& samples, const jointcal::State& st) {
			double sumR = 0.0, sumT = 0.0;
			jointcal::Vec3 r = jointcal::Vec3::Zero(), t = jointcal::Vec3::Zero();
			for (const jointcal::Sample& s : samples) {
				jointcal::Residual(s, st, r, t);
				sumR += r.squaredNorm();
				sumT += t.squaredNorm();
			}
			const double invN = 1.0 / static_cast<double>(samples.size());
			return std::pair<double, double>{std::sqrt(sumR * invN), std::sqrt(sumT * invN)};
		};
		const auto [baseRotRms, basePosRms] = rmsPair(refitSamples, init);
		const jointcal::SolveResult refit =
		    jointcal::JointSolve(refitSamples.cbegin(), refitSamples.cend(), 1, &init, true, jointcal::kDefaultHuberK);
		if (refit.ok && jointcal::WellDetermined(refitSamples.cbegin(), refitSamples.cend(), 1, refit)) {
			Eigen::AffineCompact3d refitCal = Eigen::AffineCompact3d::Identity();
			refitCal.linear() = refit.state.Rc;
			refitCal.translation() = refit.state.tc;
			Eigen::AffineCompact3d refitMount = Eigen::AffineCompact3d::Identity();
			refitMount.linear() = refit.state.Rx;
			refitMount.translation() = refit.state.x;
			const auto [refitRotRms, refitPosRms] = rmsPair(refitSamples, refit.state);
			if (refitCal.matrix().allFinite() && refitMount.matrix().allFinite() && refitPosRms <= basePosRms + 1e-9 &&
			    refitRotRms <= baseRotRms + 1e-6) {
				finalCal = refitCal;
				finalMount = refitMount;
			}
		}
	};

	if (converged) {
		Eigen::AffineCompact3d finalCal = fit.calibration;
		Eigen::AffineCompact3d finalMount = fit.mount;
		refineInliers(finalCal, finalMount);
		m_estimatedTransformation = finalCal;
		m_refToTargetPose = finalMount;
		m_relativePosCalibrated = true;
		m_isValid = true;
		m_progress.lastApplyFromFilter = false;
		m_progress.oneShotProgressPct = 100;
		m_lastRejection = SolveRejection::None;
		m_rejectionDetail.clear();
	}
	else if (m_samples.size() >= kNearCapFallbackSamples) {
		if (enoughRotation) {
			std::vector<bool> valids;
			const Eigen::AffineCompact3d calibration = ComputeCalibration(true, &valids);
			double error = INFINITY;
			Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
			if (ValidateCalibrationTight(calibration, &error, &posOffset, &valids)) {
				Eigen::AffineCompact3d finalCal = calibration;
				Eigen::AffineCompact3d finalMount = EstimateRefToTargetPose(calibration, &valids);
				refineInliers(finalCal, finalMount);
				m_estimatedTransformation = finalCal;
				m_refToTargetPose = finalMount;
				m_relativePosCalibrated = true;
				m_axisVariance = axisVariance;
				m_isValid = true;
				m_progress.lastApplyFromFilter = false;
				m_progress.oneShotProgressPct = 100;
				m_lastRejection = SolveRejection::None;
				m_rejectionDetail.clear();
				converged = true;
			}
			else {
				NoteRejection(SolveRejection::FailedValidation, error, 0.0);
			}
		}
	}
	else if (enoughRotation) {
		const int sampleProgress = 60 + static_cast<int>(std::min<size_t>(m_samples.size(), kCapSamples) * 20 / kCapSamples);
		m_progress.oneShotProgressPct = std::max(m_progress.oneShotProgressPct, std::min(sampleProgress, 85));
	}

	if (Metrics::enableLogs) spacecal::tracking::Current().Solve(converged, false, m_lastRejection);
	if (observer) observer->OnSolve(*this, SolveCall{false, 0.0, 0.0, true, true}, converged, false);
	return converged;
}

bool CalibrationCalc::ApplyAutomaticFilter(bool* lerpOut)
{
	if (lerpOut) *lerpOut = false;
	if (m_samples.size() < 30) return false;
	const auto& sample = m_samples.back();
	AdvancePairTime(sample.timestamp);

	const auto finish = [&](bool applied, bool lerp) {
		if (lerpOut) *lerpOut = applied && lerp;
		if (Metrics::enableLogs) spacecal::tracking::Current().Solve(applied, LastApplyFromFilter(), m_lastRejection);
		if (observer) observer->OnSolve(*this, SolveCall{true, 1.5, 0.005, true, true}, applied, applied && lerp);
		return applied;
	};

	bool blend = false;
	bool filterAttempted = false;
	if (FilterActive()) {
		if (!m_filterFresh) return false;
		if (m_filter.LastBatchOk()) {
			const auto& estimate = m_filter.Get();
			const int event = m_filter.LastEvent().kind;
			const bool mountUpdated =
			    !m_relativePosCalibrated || event == jointcal::FilterEvent::MountConfirm || event == jointcal::FilterEvent::MountReplace;
			if (m_isValid && m_progress.lastApplyFromFilter && !m_recoveringRebase && !mountUpdated) {
				const Eigen::Vector3d& point = sample.target.trans;
				const double delta = (estimate.Rc * point + estimate.tc - m_estimatedTransformation * point).norm();
				const double turn = Eigen::AngleAxisd(estimate.Rc * m_estimatedTransformation.linear().transpose()).angle();
				const bool meaningful = delta >= 0.00075 || turn >= 0.05 * jointcal::kDeg;
				const bool drifted = delta >= 0.008 || turn >= 0.75 * jointcal::kDeg;
				if (!meaningful || sample.timestamp - m_progress.lastApply < (drifted ? 0.20 : 0.45)) return false;
			}
			filterAttempted = true;
			const FilterOutcome outcome = ApplyFilter(blend);
			if (outcome == FilterOutcome::Applied) {
				m_progress.lastApply = sample.timestamp;
				m_lastRejection = SolveRejection::None;
				m_rejectionDetail.clear();
				return finish(true, blend);
			}
			if (outcome == FilterOutcome::Held) return finish(false, false);
		}
		else {
			m_filterFresh = false;
			filterAttempted = true;
		}
	}

	if (m_recoveringRebase) return filterAttempted ? finish(false, false) : false;
	const bool sampleCadence = m_progress.pushedSamples - m_progress.lastFallbackSample >= 10;
	const bool timeCadence = sample.timestamp - m_progress.lastFallbackAttempt >= 0.50;
	if (m_isValid ? (sample.timestamp - m_progress.lastApply < 0.80 || (!sampleCadence && !timeCadence)) : (!sampleCadence && !timeCadence))
		return filterAttempted ? finish(false, false) : false;

	m_progress.lastFallbackAttempt = sample.timestamp;
	m_progress.lastFallbackSample = m_progress.pushedSamples;
	Metrics::RecordTimestamp();
	if (engine == ContinuousEngine::Filter) NoteLegacyFallback();
	const bool accepted = ComputeLegacyIncremental(blend, 0.005, 1.5, true, m_isValid && m_relativePosCalibrated);
	if (accepted) {
		m_progress.lastApply = sample.timestamp;
		m_lastRejection = SolveRejection::None;
		m_rejectionDetail.clear();
	}
	return finish(accepted, blend);
}

bool CalibrationCalc::TryJointOneshot()
{
	if (!solveTilt || m_samples.size() < 8) return false;

	std::vector<jointcal::Sample> jsamples;
	jsamples.reserve(m_samples.size());
	for (const Sample& sample : m_samples) {
		if (!sample.valid) continue;
		jointcal::Sample js;
		js.R = sample.ref.rot;
		js.p = sample.ref.trans;
		js.Q = sample.target.rot;
		js.q = sample.target.trans;
		js.t = sample.timestamp;
		js.angVelRad = sample.angVelRad;
		js.linVelMps = sample.linVelMps;
		jsamples.push_back(js);
	}
	if (jsamples.size() < 8) return false;

	const double axisVariance = ComputeAxisVariance()(1);
	if (!std::isfinite(axisVariance)) return false;

	const jointcal::SolveResult res = jointcal::JointSolve(jsamples);
	if (!res.ok || !jointcal::WellDetermined(jsamples.cbegin(), jsamples.cend(), 1, res)) return false;

	Eigen::AffineCompact3d calibration = Eigen::AffineCompact3d::Identity();
	calibration.linear() = res.state.Rc;
	calibration.translation() = res.state.tc;
	if (!calibration.matrix().allFinite()) return false;
	if (!ValidateCalibration(calibration)) return false;

	Eigen::AffineCompact3d relative = Eigen::AffineCompact3d::Identity();
	relative.linear() = res.state.Rx;
	relative.translation() = res.state.x;

	m_estimatedTransformation = calibration;
	m_refToTargetPose = relative;
	m_relativePosCalibrated = true;
	m_axisVariance = axisVariance;
	m_isValid = true;
	m_progress.lastApplyFromFilter = false;
	return true;
}

bool CalibrationCalc::ComputeOneshotImpl(const bool ignoreOutliers)
{
	if (TryJointOneshot()) return true;

	std::vector<bool> valids;
	auto calibration = ComputeCalibration(ignoreOutliers, ignoreOutliers ? &valids : nullptr);

	double error = INFINITY;
	const bool valid = ValidateCalibration(calibration, &error, nullptr, ignoreOutliers ? &valids : nullptr);

	if (valid) {
		m_estimatedTransformation = calibration;
		m_isValid = true;
		m_progress.lastApplyFromFilter = false;
		return true;
	}
	else {
		NoteRejection(SolveRejection::FailedValidation, error, 0.0);
		return false;
	}
}

void CalibrationCalc::ComputeInstantOffset()
{
	const auto& latestSample = m_samples.back();

	const Eigen::Vector3d updatedTrans = m_estimatedTransformation * latestSample.target.trans;

	const Eigen::Vector3d hmdOriginPos = updatedTrans - latestSample.ref.trans;
	const Eigen::Vector3d hmdSpace = latestSample.ref.rot.transpose() * hmdOriginPos;

	Metrics::posOffset_lastSample.Push(hmdSpace * 1000);
}

bool CalibrationCalc::ComputeIncrementalImpl(bool& lerp, double threshold, double relPoseMaxError, const bool ignoreOutliers)
{
	Metrics::RecordTimestamp();
	if (m_samples.size() < 3) return false;
	AdvancePairTime(m_samples.back().timestamp);

	if (engine == ContinuousEngine::Filter) {
		const FilterOutcome outcome = ApplyFilter(lerp);
		if (outcome == FilterOutcome::Applied) return true;
		if (outcome == FilterOutcome::Held) return false;
		if (m_recoveringRebase) return false;
		NoteLegacyFallback();
	}

	return ComputeLegacyIncremental(lerp, relPoseMaxError, threshold, ignoreOutliers, true);
}

bool CalibrationCalc::ComputeLegacyIncremental(bool& lerp, double relPoseMaxError, double threshold, bool ignoreOutliers,
                                               bool shouldRapidCorrect)
{
	std::vector<bool> outlierMask;
	const std::vector<bool>* validsPtr = nullptr;
	if (ignoreOutliers) {
		outlierMask = DetectOutliers();
		validsPtr = &outlierMask;
	}

	double priorCalibrationError = INFINITY;
	Eigen::Vector3d priorPosOffset;
	if (m_isValid && ValidateCalibration(m_estimatedTransformation, &priorCalibrationError, &priorPosOffset, validsPtr)) {
		Metrics::posOffset_currentCal.Push(priorPosOffset * 1000);
		Metrics::error_currentCal.Push(priorCalibrationError * 1000);
	}

	if (lockRelativePosition && m_relativePosCalibrated) {
		Eigen::AffineCompact3d byRelPose;
		double relPoseError = INFINITY;
		Eigen::Vector3d relPosOffset;
		if (CalibrateByRelPose(byRelPose) && ValidateCalibration(byRelPose, &relPoseError, &relPosOffset, validsPtr)) {
			Metrics::posOffset_byRelPose.Push(relPosOffset * 1000);
			Metrics::error_byRelPose.Push(relPoseError * 1000);

			if (relPoseError * threshold < priorCalibrationError) {
				lerp = m_isValid;
				m_isValid = true;
				m_progress.lastApplyFromFilter = false;
				m_estimatedTransformation = byRelPose;
				Metrics::calibrationApplied.Push(Metrics::AppliedSolve::Lock);
				return true;
			}
		}
	}

	double newError = INFINITY;
	bool newCalibrationValid = false;
	Eigen::AffineCompact3d byRelPose;
	Eigen::AffineCompact3d calibration;
	bool usingRelPose = false;
	double relPoseError = INFINITY;

	if (enableStaticRecalibration && m_relativePosCalibrated && CalibrateByRelPose(byRelPose)) {
		Eigen::Vector3d relPosOffset;
		if (ValidateCalibration(byRelPose, &relPoseError, &relPosOffset, validsPtr)) {
			Metrics::posOffset_byRelPose.Push(relPosOffset * 1000);
			Metrics::error_byRelPose.Push(relPoseError * 1000);

			if (relPoseError < 0.025) {
				if (relPoseError * threshold < priorCalibrationError && relPoseError <= relPoseMaxError) {
					newCalibrationValid = true;
					usingRelPose = true;
					newError = relPoseError;
					calibration = byRelPose;
				}
				else {
					shouldRapidCorrect = false;
				}
			}
		}
	}

	double newVariance = 0;
	SolveRejection rejection = SolveRejection::None;
	double rejectedValue = 0.0;
	if (!newCalibrationValid) {
		calibration = ComputeCalibration(ignoreOutliers, nullptr, validsPtr);

		newVariance = ComputeAxisVariance()(1);
		Metrics::axisIndependence.Push(newVariance);

		if (newVariance < AxisVarianceThreshold && (m_axisVariance <= 0.0 || newVariance < m_axisVariance)) {
			newCalibrationValid = false;
			shouldRapidCorrect = false;
			rejection = SolveRejection::LowRotation;
			rejectedValue = newVariance;
		}
		else {
			newCalibrationValid = ValidateCalibration(calibration, &newError, &m_posOffset, validsPtr);
			Metrics::posOffset_rawComputed.Push(m_posOffset * 1000);
			Metrics::error_rawComputed.Push(newError * 1000);
			if (!newCalibrationValid) {
				rejection = SolveRejection::FailedValidation;
				rejectedValue = newError;
			}
		}

		if (m_isValid) {
			if (priorCalibrationError < newError * threshold) {
				newCalibrationValid = false;
				shouldRapidCorrect = false;
				if (rejection == SolveRejection::None) {
					rejection = SolveRejection::NoisierThanCurrent;
					rejectedValue = newError;
				}
			}
		}

		ComputeInstantOffset();
	}

	if (!newCalibrationValid && shouldRapidCorrect && m_isValid && m_relativePosCalibrated && relPoseError <= 0.1) {
		double existingPoseErrorUsingRelPosition =
		    RetargetingErrorRMS(m_refToTargetPose.translation(), m_estimatedTransformation, validsPtr);
		Metrics::error_currentCalRelPose.Push(existingPoseErrorUsingRelPosition * 1000);
		if (relPoseError * threshold < existingPoseErrorUsingRelPosition) {
			newCalibrationValid = true;
			usingRelPose = true;
			newError = relPoseError;
			calibration = byRelPose;
		}
	}

	if (newCalibrationValid) {
		lerp = m_isValid;
		m_relativePosCalibrated = m_relativePosCalibrated || newError < 0.005;
		m_isValid = true;
		m_progress.lastApplyFromFilter = false;
		m_estimatedTransformation = calibration;

		if (!usingRelPose) {
			m_axisVariance = newVariance;
			m_refToTargetPose = EstimateRefToTargetPose(m_estimatedTransformation, validsPtr);
		}

		Metrics::calibrationApplied.Push(usingRelPose ? Metrics::AppliedSolve::Static : Metrics::AppliedSolve::Full);

		return true;
	}
	else {
		NoteRejection(rejection, rejectedValue, priorCalibrationError);
		return false;
	}
}
