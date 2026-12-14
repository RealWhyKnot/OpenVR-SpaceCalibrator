#pragma once

#include "CalibrationCalc.h"
#include "HeadLockController.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace spacecal {

	inline HeadLockObservation MakeHeadLockObservation(const CalibrationCalc& calc, double time, bool running, const Sample* pair)
	{
		HeadLockObservation o;
		o.time = time;
		o.running = running;
		o.batchCount = calc.FilterBatches();
		const jointcal::JointFilter& filter = calc.Filter();
		o.filterActive = calc.FilterActive() && calc.isValid() && calc.LastApplyFromFilter();
		o.batchOk = filter.LastBatchOk();
		const int event = filter.LastEvent().kind;
		o.restarted = event == jointcal::FilterEvent::Start || event == jointcal::FilterEvent::Jump;
		o.mountReplaced = event == jointcal::FilterEvent::MountReplace;
		o.mountVerified = calc.FilterMountVerified() && o.batchOk && calc.LastApplyFromFilter();
		if (o.filterActive) {
			const jointcal::State& state = filter.Get();
			o.calibration.linear() = state.Rc;
			o.calibration.translation() = state.tc;
			o.mount.linear() = state.Rx;
			o.mount.translation() = state.x;
			const jointcal::Mat12& P = filter.Covariance();
			const double rot = std::max({P(0, 0), P(1, 1), P(2, 2)});
			const Eigen::Vector3d headPoint = (pair && pair->valid && pair->target.trans.allFinite())
			                                      ? Eigen::Vector3d(state.Rc * pair->target.trans)
			                                      : Eigen::Vector3d(Eigen::Vector3d::Zero());
			Eigen::Matrix<double, 3, 6> Ja;
			Ja.leftCols<3>() = -jointcal::Hat(headPoint);
			Ja.rightCols<3>() = Eigen::Matrix3d::Identity();
			const Eigen::Matrix3d Phead = Ja * P.topLeftCorner<6, 6>() * Ja.transpose();
			const double pos = std::max({Phead(0, 0), Phead(1, 1), Phead(2, 2)});
			if (rot > 0.0 && std::isfinite(rot)) o.sigmaRotDeg = std::sqrt(rot) / jointcal::kDeg;
			if (pos > 0.0 && std::isfinite(pos)) o.sigmaPosMm = std::sqrt(pos) * 1000.0;
		}
		if (pair && pair->valid) {
			o.havePair = true;
			o.suspectPair = calc.PairStatus() == headlock::PairState::TrackerQuarantine;
			o.hmd.linear() = pair->ref.rot;
			o.hmd.translation() = pair->ref.trans;
			o.tracker.linear() = pair->target.rot;
			o.tracker.translation() = pair->target.trans;
		}
		return o;
	}

	inline bool ApplyHeadLockHandback(CalibrationCalc& calc, HeadLockController& controller)
	{
		Eigen::AffineCompact3d handback;
		if (!controller.TakeHandback(handback)) return false;
		CalibrationCalc::SolveState state = calc.GetSolveState();
		state.valid = true;
		state.transformation = handback;
		calc.SetSolveState(state);
		return true;
	}

	inline constexpr size_t kHeadLockWarmupSamples = 30;

	inline size_t HeadLockSampleGate(size_t configured, bool continuous, CalibrationMode mode)
	{
		if (continuous && mode == CalibrationMode::HeadLock) return std::min(configured, kHeadLockWarmupSamples);
		return configured;
	}

	inline bool HeadLockRunning(bool continuous, ContinuousEngine engine)
	{
		return continuous && engine == ContinuousEngine::Filter;
	}

	struct HeadLockRelease
	{
		bool released = false;
		bool handedBack = false;
	};

	inline HeadLockRelease TakeHeadLockRelease(CalibrationCalc& calc, HeadLockController& controller)
	{
		HeadLockRelease r;
		if (!controller.TakeUnlock()) return r;
		r.released = true;
		r.handedBack = ApplyHeadLockHandback(calc, controller);
		return r;
	}

	inline void ResetHeadLockFit(CalibrationCalc& calc, const Eigen::AffineCompact3d& mount, bool keepMount)
	{
		calc.Clear();
		calc.ResetReferenceFrame();
		if (keepMount) calc.setRelativeTransformation(mount, true);
	}

	inline void ApplyMountUnverifiedFallback(CalibrationCalc& calc, const std::deque<Sample>& suspectPairs)
	{
		const auto evidence = FitRigidCalibration(suspectPairs);
		if (evidence.score <= 1.0) {
			calc.setRelativeTransformation(evidence.mount, true, false);
		}
		else if (calc.isRelativeTransformationCalibrated()) {
			calc.setRelativeTransformation(calc.RelativeTransformation(), true, false);
		}
		else {
			calc.setRelativeTransformation(Eigen::AffineCompact3d::Identity(), false, false);
		}
	}

	struct HeadLockTick
	{
		HeadLockController::Action action = HeadLockController::Action::None;
		HeadLockRelease release;
		HeadLockObservation observation;
	};

	template <class PollStatus>
	HeadLockTick TickHeadLock(CalibrationCalc& calc, HeadLockController& controller, CalibrationMode mode, double time, bool running,
	                          const Sample* pair, PollStatus&& pollStatus)
	{
		HeadLockTick r;
		controller.SetMode(mode, time);
		if (!running && controller.Phase() == HeadLockPhase::Locked) controller.Stop(time);
		r.release = TakeHeadLockRelease(calc, controller);
		pollStatus(time);
		r.observation = MakeHeadLockObservation(calc, time, running, pair);
		r.action = controller.Observe(r.observation);
		if (r.action == HeadLockController::Action::Unlock) {
			r.release.released = true;
			r.release.handedBack = ApplyHeadLockHandback(calc, controller) || r.release.handedBack;
		}
		return r;
	}

}
