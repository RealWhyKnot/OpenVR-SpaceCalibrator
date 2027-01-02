#pragma once

#include "CalibrationJoint.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace jointcal {

	struct FilterConfig
	{
		static constexpr int kBatch = 10;
		static constexpr int kWins = 6;
		static constexpr int kLadder = 6;

		double sigR = kNoiseFloorR, sigT = kNoiseFloorT, iatR = 80.1, iatT = 214.4;
		double huberK = kDefaultHuberK;
		double qRc = 1.577e-9, qHead = 2.399e-9, qXr = 1.766e-9, qXt = 3.886e-10;
		Vec3 px0Rot = Vec3(0.344, 0.455, 1.962) * kDeg;
		Vec3 px0Tr = Vec3(2.24e-3, 2.51e-3, 2.36e-3);
		Vec3 pxUnknownRot = Vec3::Constant(10.0 * kDeg);
		Vec3 pxUnknownTr = Vec3::Constant(0.15);
		Vec3 pxStepRot = Vec3(0.274, 0.363, 1.229) * kDeg;
		double sigTilt0 = 2.5 * kDeg, sigTiltStep = 0.115 * kDeg;
		std::array<int, kWins> wins = {1, 2, 4, 8, 16, 32};
		std::array<double, kWins> thr = {36.0, 36.0, 36.0, 36.0, 36.7, 59.8};
		std::array<int, kLadder> ladder = {160, 320, 640, 1280, 2560, 3840};
		int checkEvery = 8;
		int checkUse = 480;
		double waldThr = 22.458;
		double settleEig = 4.0;
		double untrustedEig = 3.6;
		bool lockRelative = false;
		bool asyncCheck = false;
		bool guardedPairs = false;
	};

	struct MountCandidate
	{
		bool ok = false;
		bool clean = false;
		bool verified = false;
		bool preRejectedNotInfo = false;
		int m = 0;
		double lowerBoundEig = INFINITY;
		SolveResult r;
		Mat12 P = Mat12::Zero();
	};

	struct MountJob
	{
		std::vector<Sample> window;
		FilterConfig cfg;
		int stride = 1;
		int m = 0;
		std::size_t rung = 0;
		uint64_t generation = 0;
		State prior;
		bool last = false;
		bool verify = false;
		MountCandidate result;
		std::atomic<bool> done{false};
		std::atomic<bool> cancel{false};
	};

	struct MountWorker
	{
		std::shared_ptr<MountJob> job;
		std::thread thread;

		MountWorker() = default;
		~MountWorker() { Cancel(); }
		MountWorker(const MountWorker& other) : job(other.job && other.job->done.load(std::memory_order_acquire) ? other.job : nullptr) {}
		MountWorker& operator=(const MountWorker& other)
		{
			if (this != &other) {
				Cancel();
				job = other.job && other.job->done.load(std::memory_order_acquire) ? other.job : nullptr;
			}
			return *this;
		}
		MountWorker(MountWorker&& other) noexcept : job(std::move(other.job)), thread(std::move(other.thread)) {}
		MountWorker& operator=(MountWorker&& other) noexcept
		{
			if (this != &other) {
				Cancel();
				job = std::move(other.job);
				thread = std::move(other.thread);
			}
			return *this;
		}

		void Join()
		{
			if (thread.joinable()) thread.join();
		}

		void Cancel()
		{
			if (job) job->cancel.store(true, std::memory_order_release);
			job.reset();
			Join();
		}
	};

	struct FilterEvent
	{
		enum Kind
		{
			None = 0,
			Start = 1,
			Jump = 2,
			MountConfirm = 3,
			MountReplace = 4
		};
		int kind = None;
		int window = 0;
		double stat = 0;
	};

	struct MountConsumption
	{
		long long batch = 0;
		bool ok = false;
	};

	enum class MountReject : uint8_t
	{
		None = 0,
		SolveFailed,
		TripsLatest,
		BadMatrix,
		NotInformative,
		NotPhysical,
		NotCorroborated,
		WorseResidual
	};

	inline const char* MountRejectName(MountReject reject)
	{
		switch (reject) {
			case MountReject::None: return "none";
			case MountReject::SolveFailed: return "solve_failed";
			case MountReject::TripsLatest: return "trips_latest";
			case MountReject::BadMatrix: return "bad_matrix";
			case MountReject::NotInformative: return "not_informative";
			case MountReject::NotPhysical: return "not_physical";
			case MountReject::NotCorroborated: return "not_corroborated";
			case MountReject::WorseResidual: return "worse_residual";
		}
		return "unknown";
	}

	struct MountCheckDiag
	{
		long long batch = 0;
		int window = 0;
		bool evaluated = false;
		bool accepted = false;
		bool trusted = false;
		bool physical = false;
		bool verified = false;
		MountReject reject = MountReject::None;
		double wald = 0.0;
		double maxEig = INFINITY;
		double settledEig = INFINITY;
		double sigRDeg = 0.0;
		double sigTMm = 0.0;
	};

	struct FilterProgress
	{
		long long lastMountCheckBatch = 0;
		long long batchesSinceStart = 0;
		bool softLocked = false;
	};

	struct FilterCheckpoint
	{
		State estimate;
		State verifiedMount;
		Mat12 covariance = Mat12::Zero();
		long long batches = 0;
		bool trusted = false;
		bool armed = false;
		bool have = true;
		bool ok = true;
		bool hasPrev = false;
		bool checkingSlip = false;
		bool checkingRecentSlip = false;
		double previousTime = 0.0;
		int pending = 0;
		int jumpEvidence = 0;
		FilterEvent event;
		std::deque<Sample> samples;
		std::deque<std::pair<Mat6x12, Vec6>> innovations;
		std::shared_ptr<const MountJob> job;
		double estSigR = kNoiseFloorR;
		double estSigT = kNoiseFloorT;
		bool sessionConfirmed = false;
		std::optional<FilterProgress> progress;
	};

	class JointFilter
	{
	public:
		FilterConfig cfg;

		void Reset()
		{
			have_ = false;
			armed_ = false;
			checkingSlip_ = false;
			trusted_ = false;
			sessionConfirmed_ = false;
			ok_ = true;
			hasPrev_ = false;
			softLocked_ = false;
			pending_ = 0;
			jumpEvidence_ = 0;
			batchesSinceStart_ = 0;
			batches_ = 0;
			lastMountCheckBatch_ = 0;
			tPrev_ = 0;
			estSigR_ = cfg.sigR;
			estSigT_ = cfg.sigT;
			++generation_;
			ev_ = FilterEvent();
			ring_.clear();
			hist_.clear();
			mountWorker_.Cancel();
			mountConsumption_ = {};
			replayMountConsumption_ = {};
			lastMountDiag_ = {};
			st_ = State();
			verifiedMount_ = State();
			P_.setZero();
		}

		void SetMountPrior(const Mat3& Rx, const Vec3& x, bool trusted)
		{
			if (!Rx.allFinite() || !x.allFinite()) return;
			st_.Rx = ProjectSO3(Rx);
			st_.x = x;
			trusted_ = trusted;
			verifiedMount_ = st_;
		}

		bool HasCalibration() const { return have_; }
		bool Trusted() const { return trusted_; }
		bool SessionConfirmed() const { return sessionConfirmed_; }
		bool CheckingSlip() const { return checkingSlip_; }
		bool LastBatchOk() const { return ok_; }
		bool Armed() const { return armed_; }
		double NoiseFloorRot() const { return estSigR_; }
		double NoiseFloorTrans() const { return estSigT_; }
		double NoiseFloorDeg() const { return estSigR_ / kDeg; }
		double NoiseFloorMm() const { return estSigT_ * 1000.0; }
		double CurrentJumpThresholdScale() const { return JumpThresholdScale(); }
		bool SoftLocked() const { return softLocked_; }
		bool HasMountCheckWindow() const { return !cfg.ladder.empty() && ring_.size() >= static_cast<size_t>(cfg.ladder.front()); }
		bool HasRecoveryWindow() const { return ring_.size() >= kRecoverySamples; }
		const State& Get() const { return st_; }
		const Mat12& Covariance() const { return P_; }
		FilterEvent LastEvent() const { return ev_; }
		MountConsumption LastMountConsumption() const { return mountConsumption_; }
		const MountCheckDiag& LastMountDiag() const { return lastMountDiag_; }
		bool MountCheckPending() const
		{
			return mountWorker_.job && !replayMountTiming_ && !mountWorker_.job->done.load(std::memory_order_acquire);
		}
		void ReplayMountTiming(bool enabled) { replayMountTiming_ = enabled; }
		void ScheduleMountConsumption(MountConsumption consumption) { replayMountConsumption_ = consumption; }

		uint64_t Generation() const { return generation_; }

		void Interrupt(bool boundary = false)
		{
			while (pending_ > 0) {
				ring_.pop_back();
				--pending_;
			}
			hist_.clear();
			jumpEvidence_ = 0;
			hasPrev_ = false;
			softLocked_ = false;
			ev_ = {};
			if (boundary) {
				++generation_;
				batchesSinceStart_ = 0;
				ring_.clear();
				mountWorker_.Cancel();
				checkingSlip_ = false;
				estSigR_ = cfg.sigR;
				estSigT_ = cfg.sigT;
			}
		}

		FilterCheckpoint Checkpoint() const
		{
			return {st_,
			        verifiedMount_,
			        P_,
			        batches_,
			        trusted_,
			        armed_,
			        have_,
			        ok_,
			        hasPrev_,
			        checkingSlip_,
			        checkingRecentSlip_,
			        tPrev_,
			        pending_,
			        jumpEvidence_,
			        ev_,
			        ring_,
			        hist_,
			        mountWorker_.job && mountWorker_.job->generation == generation_ ? mountWorker_.job : nullptr,
			        estSigR_,
			        estSigT_,
			        sessionConfirmed_,
			        FilterProgress{lastMountCheckBatch_, batchesSinceStart_, softLocked_}};
		}

		bool Restore(const FilterCheckpoint& snapshot)
		{
			if (!Finite(snapshot.estimate) || !snapshot.covariance.allFinite() ||
			    (snapshot.have && !Guard(snapshot.estimate, snapshot.covariance)) || !Finite(snapshot.verifiedMount) ||
			    snapshot.batches < 0 || snapshot.pending < 0 || snapshot.pending >= FilterConfig::kBatch ||
			    snapshot.samples.size() > Capacity() || snapshot.innovations.size() > static_cast<size_t>(cfg.wins.back()) ||
			    snapshot.innovations.size() * static_cast<size_t>(FilterConfig::kBatch) + static_cast<size_t>(snapshot.pending) >
			        snapshot.samples.size() ||
			    snapshot.jumpEvidence < 0 || snapshot.jumpEvidence > 2 || !std::isfinite(snapshot.previousTime))
				return false;
			for (const Sample& sample : snapshot.samples)
				if (!Finite(sample)) return false;
			for (const auto& [information, gradient] : snapshot.innovations)
				if (!information.allFinite() || !gradient.allFinite()) return false;
			if (snapshot.job) {
				if (snapshot.job->m < 8 * FilterConfig::kBatch || snapshot.job->window.size() > Capacity() ||
				    static_cast<size_t>(snapshot.job->m) != snapshot.job->window.size() || snapshot.job->stride < 1 ||
				    snapshot.job->rung >= cfg.ladder.size() || !Finite(snapshot.job->prior))
					return false;
				for (const Sample& sample : snapshot.job->window)
					if (!Finite(sample)) return false;
			}
			const auto progress = snapshot.progress.value_or(
			    FilterProgress{cfg.checkEvery > 0 ? snapshot.batches - (snapshot.batches % cfg.checkEvery) : snapshot.batches,
				               static_cast<long long>(snapshot.samples.size() / FilterConfig::kBatch)});
			if (progress.lastMountCheckBatch < 0 || progress.lastMountCheckBatch > snapshot.batches || progress.batchesSinceStart < 0 ||
			    progress.batchesSinceStart > snapshot.batches)
				return false;
			++generation_;
			mountWorker_.Cancel();
			st_ = snapshot.estimate;
			verifiedMount_ = snapshot.verifiedMount;
			P_ = snapshot.covariance;
			batches_ = snapshot.batches;
			lastMountCheckBatch_ = progress.lastMountCheckBatch;
			trusted_ = snapshot.trusted;
			armed_ = snapshot.armed;
			checkingSlip_ = snapshot.checkingSlip;
			checkingRecentSlip_ = snapshot.checkingRecentSlip;
			softLocked_ = progress.softLocked;
			have_ = snapshot.have;
			ok_ = snapshot.ok;
			hasPrev_ = snapshot.hasPrev;
			tPrev_ = snapshot.previousTime;
			pending_ = snapshot.pending;
			jumpEvidence_ = snapshot.jumpEvidence;
			ev_ = snapshot.event;
			ring_ = snapshot.samples;
			hist_ = snapshot.innovations;
			batchesSinceStart_ = progress.batchesSinceStart;
			estSigR_ = std::clamp(std::isfinite(snapshot.estSigR) ? snapshot.estSigR : cfg.sigR, cfg.sigR, kMaxNoiseFloorR);
			estSigT_ = std::clamp(std::isfinite(snapshot.estSigT) ? snapshot.estSigT : cfg.sigT, cfg.sigT, kMaxNoiseFloorT);
			sessionConfirmed_ = snapshot.sessionConfirmed;
			if (snapshot.job) {
				const MountJob& saved = *snapshot.job;
				mountWorker_.job = std::make_shared<MountJob>();
				mountWorker_.job->window = saved.window;
				mountWorker_.job->cfg = saved.cfg;
				mountWorker_.job->stride = saved.stride;
				mountWorker_.job->m = saved.m;
				mountWorker_.job->rung = saved.rung;
				mountWorker_.job->generation = generation_;
				mountWorker_.job->prior = saved.prior;
				mountWorker_.job->last = saved.last;
				mountWorker_.job->verify = saved.verify;
				if (!replayMountTiming_) EvaluateMountJob(*mountWorker_.job);
			}
			return true;
		}

		bool Push(const Sample& s)
		{
			if (!Finite(s)) return false;
			ring_.push_back(s);
			while (ring_.size() > Capacity())
				ring_.pop_front();
			if (++pending_ < FilterConfig::kBatch) return false;
			pending_ = 0;
			Step();
			return true;
		}

		template <typename Iter> static double MountLowerBoundMaxEig(const FilterConfig& c, Iter a, Iter b, int stride)
		{
			if (stride < 1 || !(c.sigT > 0.0) || !(c.iatT > 0.0) || !(c.px0Tr.minCoeff() > 0.0)) return 0.0;
			const double baseScale = static_cast<double>(stride) / c.iatT;
			const double sigT2 = c.sigT * c.sigT;
			double sumW = 0.0;
			Mat3 sumRRt = Mat3::Zero();
			Mat3 sumR = Mat3::Zero();
			int idx = 0;
			int count = 0;
			for (Iter it = a; it != b; ++it, ++idx) {
				if (idx % stride) continue;
				if (!Finite(*it)) return 0.0;
				const double lin = (std::isfinite(it->linVelMps) && it->linVelMps > 0.0) ? std::min(it->linVelMps, kMaxVelLinMps) : 0.0;
				const double jt = kTimingJitterSec * lin;
				const double wtUpper = baseScale / (sigT2 + jt * jt);
				if (!(wtUpper > 0.0) || !std::isfinite(wtUpper)) return 0.0;
				sumW += wtUpper;
				sumRRt.noalias() += wtUpper * (it->R * it->R.transpose());
				sumR.noalias() += wtUpper * it->R;
				++count;
			}
			if (count < 8 || !(sumW > 0.0)) return 0.0;
			sumRRt = 0.5 * (sumRRt + sumRRt.transpose()).eval();
			Eigen::LLT<Mat3> lltA(sumRRt);
			if (lltA.info() != Eigen::Success) return 0.0;
			Mat3 schurX = sumW * Mat3::Identity() - sumR.transpose() * lltA.solve(sumR);
			schurX = 0.5 * (schurX + schurX.transpose()).eval();
			const Mat3 scaled = c.px0Tr.asDiagonal() * schurX * c.px0Tr.asDiagonal();
			Eigen::SelfAdjointEigenSolver<Mat3> es(scaled, Eigen::EigenvaluesOnly);
			if (es.info() != Eigen::Success) return 0.0;
			const double minEig = es.eigenvalues().minCoeff();
			if (!(minEig > 0.0)) return INFINITY;
			return 1.0 / minEig;
		}

	private:
		using It = std::deque<Sample>::const_iterator;
		using Off = std::ptrdiff_t;

		static constexpr Off kBatchOff = FilterConfig::kBatch;
		static constexpr size_t kRecoverySamples = 1280;
		static constexpr double kMaxNoiseFloorR = 1.5 * kDeg;
		static constexpr double kMaxNoiseFloorT = 0.015;
		static constexpr double kAdaptStartR = 0.55 * kDeg;
		static constexpr double kAdaptStartT = 0.006;
		static constexpr double kJumpNoiseBaseR = 0.35 * kDeg;
		static constexpr double kJumpNoiseBaseT = 0.0035;
		static constexpr double kMaxJumpThresholdScale = 2.0;
		static constexpr double kMaxStepDt = 5.0;
		static constexpr double kMaxVerifySigR = 1.2 * kDeg;
		static constexpr double kMaxVerifySigT = 0.012;
		static constexpr double kMaxVerifyP80R = 3.0 * kDeg;
		static constexpr double kMaxVerifyP80T = 0.025;
		static constexpr double kFastAngVelRad = 1.5;

		std::size_t Capacity() const
		{
			return static_cast<std::size_t>(std::max(cfg.ladder.back(), cfg.wins.back() * FilterConfig::kBatch));
		}

		static Weights MakeWeights(const FilterConfig& c)
		{
			Weights w;
			w.sigR = c.sigR;
			w.sigT = c.sigT;
			w.scaleR = 1.0 / c.iatR;
			w.scaleT = 1.0 / c.iatT;
			w.huberK = c.huberK;
			return w;
		}

		Weights W() const
		{
			Weights w = MakeWeights(cfg);
			if (estSigR_ > kAdaptStartR) w.sigR = cfg.sigR * (estSigR_ / kAdaptStartR);
			if (estSigT_ > kAdaptStartT) w.sigT = cfg.sigT * (estSigT_ / kAdaptStartT);
			return w;
		}

		double JumpThresholdScale() const
		{
			const Weights w = W();
			const double wScaleR = cfg.sigR > 0.0 ? std::max(w.sigR / cfg.sigR, 1.0) : 1.0;
			const double wScaleT = cfg.sigT > 0.0 ? std::max(w.sigT / cfg.sigT, 1.0) : 1.0;
			const double residualR = estSigR_ / (kJumpNoiseBaseR * wScaleR);
			const double residualT = estSigT_ / (kJumpNoiseBaseT * wScaleT);
			const double ratio = std::max(residualR, residualT);
			return std::clamp(ratio * ratio, 1.0, kMaxJumpThresholdScale);
		}

		static double BatchHeadTurn(It a, It b)
		{
			if (a == b) return 0.0;
			const Mat3 R0t = a->R.transpose();
			double maxTurn = 0.0;
			for (It it = a; it != b; ++it) {
				maxTurn = std::max(maxTurn, Log(it->R * R0t).norm());
			}
			return maxTurn;
		}

		static double MedianArray(double* v, std::size_t n)
		{
			if (n == 0) return 0.0;
			const std::ptrdiff_t m = static_cast<std::ptrdiff_t>(n / 2);
			std::nth_element(v, v + m, v + static_cast<std::ptrdiff_t>(n));
			const double hi = v[static_cast<std::size_t>(m)];
			if (n % 2) return hi;
			return 0.5 * (hi + *std::max_element(v, v + m));
		}

		void UpdateNoiseFloor(It a, It b)
		{
			if (jumpEvidence_ > 0) return;
			const std::size_t total = static_cast<std::size_t>(b - a);
			constexpr std::size_t kCap = static_cast<std::size_t>(FilterConfig::kBatch);
			if (total < 2 || total > kCap) return;
			std::array<Vec3, kCap> ers, ets;
			std::array<bool, kCap> quiet{};
			Vec3 meanR = Vec3::Zero(), meanT = Vec3::Zero();
			Vec3 er = Vec3::Zero(), et = Vec3::Zero();
			std::size_t count = 0;
			std::size_t idx = 0;
			for (It it = a; it != b; ++it, ++idx) {
				if (std::isfinite(it->angVelRad) && it->angVelRad > kFastAngVelRad) continue;
				Residual(*it, st_, er, et);
				ers[idx] = er;
				ets[idx] = et;
				quiet[idx] = true;
				meanR += er;
				meanT += et;
				++count;
			}
			if (count < std::max<std::size_t>(2, total / 2)) return;
			meanR /= static_cast<double>(count);
			meanT /= static_cast<double>(count);
			if (meanR.norm() > std::max(2.0 * estSigR_, 1.0 * kDeg) || meanT.norm() > std::max(2.0 * estSigT_, 0.010)) return;
			std::array<double, kCap> nr{}, nt{}, dr{}, dt{};
			const double bessel = std::sqrt(static_cast<double>(count) / static_cast<double>(count - 1));
			constexpr double kInvSqrt2 = 0.70710678118654752440;
			std::size_t nIdx = 0, dIdx = 0;
			for (std::size_t i = 0; i < total; ++i) {
				if (!quiet[i]) continue;
				nr[nIdx] = (ers[i] - meanR).norm() * bessel;
				nt[nIdx] = (ets[i] - meanT).norm() * bessel;
				++nIdx;
				if (i > 0 && quiet[i - 1]) {
					dr[dIdx] = (ers[i] - ers[i - 1]).norm() * kInvSqrt2;
					dt[dIdx] = (ets[i] - ets[i - 1]).norm() * kInvSqrt2;
					++dIdx;
				}
			}
			if (dIdx == 0) return;
			const double rawR = MedianArray(nr.data(), nIdx) / 1.5382;
			const double rawT = MedianArray(nt.data(), nIdx) / 1.5382;
			const double diffR = MedianArray(dr.data(), dIdx) / 1.5382;
			const double diffT = MedianArray(dt.data(), dIdx) / 1.5382;
			if (rawR > std::max(2.5 * std::max(diffR, cfg.sigR), 0.5 * kDeg) || rawT > std::max(2.5 * std::max(diffT, cfg.sigT), 0.005))
				return;
			const double batchR = std::clamp(rawR, cfg.sigR, kMaxNoiseFloorR);
			const double batchT = std::clamp(rawT, cfg.sigT, kMaxNoiseFloorT);
			constexpr double kNoiseEwmaAlpha = 0.05;
			estSigR_ = std::clamp(estSigR_ + kNoiseEwmaAlpha * (batchR - estSigR_), cfg.sigR, kMaxNoiseFloorR);
			estSigT_ = std::clamp(estSigT_ + kNoiseEwmaAlpha * (batchT - estSigT_), cfg.sigT, kMaxNoiseFloorT);
		}

		static Mat6 PivotBlock(const Vec3& a, const Vec3& varRot, double varPos)
		{
			Mat6 A = Mat6::Identity();
			A.block<3, 3>(3, 0) = Hat(a);
			Vec6 d;
			d << varRot.x(), varRot.y(), varRot.z(), varPos, varPos, varPos;
			Mat6 Q = A * d.asDiagonal() * A.transpose();
			return 0.5 * (Q + Q.transpose());
		}

		template <typename Iter> static Vec3 MeanQ(Iter a, Iter b)
		{
			Vec3 m = Vec3::Zero();
			int n = 0;
			for (Iter it = a; it != b; ++it, ++n)
				m += it->q;
			return m / std::max(n, 1);
		}

		static bool FitWindowClean(It a, It b, const State& st)
		{
			double sigR = 0.0, sigT = 0.0;
			RobustScale(a, b, 1, st, sigR, sigT);
			return std::isfinite(sigR) && std::isfinite(sigT) && sigR <= kMaxVerifySigR && sigT <= kMaxVerifySigT;
		}

		static bool Guard(const State& cand, const Mat12& P)
		{
			if (!Finite(cand) || !P.allFinite()) return false;
			for (int i = 0; i < 12; ++i)
				if (!(P(i, i) > 0)) return false;
			return true;
		}

		bool Update(It a, It b, const Mat12& priorInfo, int iters, const Mat12* firstH = nullptr, const Vec12* firstG = nullptr)
		{
			const State st0 = st_;
			State cur = st_;
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			const Weights w = W();
			Eigen::LLT<Mat12> llt;
			for (int it = 0; it < iters; ++it) {
				if (it == 0 && firstH && firstG) {
					H = *firstH;
					g = *firstG;
				}
				else {
					Accumulate(a, b, 1, cur, w, H, g);
				}
				if (it > 0) g += priorInfo * Minus(cur, st0);
				const Mat12 L = priorInfo + H;
				llt.compute(L);
				if (llt.info() != Eigen::Success) return false;
				const Vec12 d = -llt.solve(g);
				if (!d.allFinite()) return false;
				Retract(cur, d);
			}
			cur.Rc = ProjectSO3(cur.Rc);
			cur.Rx = ProjectSO3(cur.Rx);
			Mat12 P = llt.solve(Mat12::Identity());
			P = 0.5 * (P + P.transpose()).eval();
			if (!Guard(cur, P)) return false;
			st_ = std::move(cur);
			P_ = P;
			return true;
		}

		bool Start(It a, It b, const Vec3& up, double varTilt, bool first, bool* preservedRing = nullptr)
		{
			if (preservedRing) *preservedRing = false;
			State cand = st_;
			StaticInit(a, b, cand);
			const Vec3 Y = Vec3::UnitY();
			Vec3 y = cand.Rc * up;
			const double yn = y.norm();
			if (yn > 1e-12) {
				y /= yn;
				const Vec3 ax = y.cross(Y);
				const double sn = ax.norm();
				const double cs = y.dot(Y);
				if (sn > 1e-12) {
					cand.Rc = Exp(ax / sn * std::atan2(sn, cs)) * cand.Rc;
				}
				else if (cs < -0.999999) {
					cand.Rc = Exp(Vec3::UnitX() * 3.14159265358979323846) * cand.Rc;
				}
			}
			MedianTranslation(a, b, cand);
			if (!Finite(cand) || !(varTilt > 0)) return false;
			Mat6 Pxx = Mat6::Zero();
			if (first) {
				Vec6 d;
				if (trusted_)
					d << cfg.px0Rot.cwiseAbs2(), cfg.px0Tr.cwiseAbs2();
				else
					d << cfg.pxUnknownRot.cwiseAbs2(), cfg.pxUnknownTr.cwiseAbs2();
				Pxx = d.asDiagonal();
			}
			else {
				Pxx = P_.block<6, 6>(6, 6);
				if (!cfg.lockRelative) Pxx.diagonal().head<3>() += cfg.pxStepRot.cwiseAbs2();
			}
			Mat12 info = Mat12::Zero();
			info(0, 0) = 1.0 / varTilt;
			info(2, 2) = 1.0 / varTilt;
			Eigen::LLT<Mat6> lx(Pxx);
			if (lx.info() != Eigen::Success) return false;
			info.block<6, 6>(6, 6) = lx.solve(Mat6::Identity());
			const bool wasArmed = armed_;
			const auto sinceStart = batchesSinceStart_;
			const State keep = st_;
			const Mat12 keepP = P_;
			st_ = std::move(cand);
			if (!Update(a, b, info, 3)) {
				st_ = keep;
				P_ = keepP;
				return false;
			}
			const bool cleanRestart = !first && FitWindowClean(a, b, st_);
			const bool eraseRing = !first && (!wasArmed || (sinceStart >= cfg.checkEvery && cleanRestart));
			if (preservedRing) *preservedRing = !first && !eraseRing;
			have_ = true;
			hist_.clear();
			jumpEvidence_ = 0;
			batchesSinceStart_ = 0;
			if (first || eraseRing) {
				mountWorker_.Cancel();
				checkingSlip_ = false;
			}
			softLocked_ = false;
			if (!first) {
				if (eraseRing) {
					++generation_;
					ring_.erase(ring_.begin(), a);
				}
				estSigR_ = cfg.sigR;
				estSigT_ = cfg.sigT;
			}
			return true;
		}

		void Predict(double dt, const Vec3& qbar, double mountNoiseScale = 1.0)
		{
			const Vec3 a = st_.Rc * qbar;
			const double qYaw = cfg.qRc * dt;
			const double qTilt = 0.05 * qYaw;
			P_.block<6, 6>(0, 0) += PivotBlock(a, Vec3(qTilt, qYaw, qTilt), cfg.qHead * dt);
			if (!cfg.lockRelative) {
				const double s = std::clamp(mountNoiseScale, 0.0, 1.0);
				for (int i = 6; i < 9; ++i)
					P_(i, i) += cfg.qXr * dt * s;
				for (int i = 9; i < 12; ++i)
					P_(i, i) += cfg.qXt * dt * s;
			}
		}

		static double Score(const Mat6x12& G, const Vec6& gg, const Mat12& P)
		{
			Mat6 S = G.leftCols<6>() + G * P * G.transpose();
			S = 0.5 * (S + S.transpose()).eval();
			Eigen::LDLT<Mat6> ldlt(S);
			if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return 0.0;
			const double T = gg.dot(ldlt.solve(gg));
			return std::isfinite(T) && T > 0 ? T : 0.0;
		}

		bool TripsOnLatest(const State& cand, const Mat12& P) const
		{
			const Weights w = W();
			const double thrScale = JumpThresholdScale();
			Mat6x12 G = Mat6x12::Zero();
			Vec6 gg = Vec6::Zero();
			const Off nb = static_cast<Off>(hist_.size());
			const Off maxBatches = static_cast<Off>(ring_.size()) / kBatchOff;
			std::size_t wi = 0;
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			for (Off j = 1; j <= nb && j <= maxBatches && wi < cfg.wins.size(); ++j) {
				const It b = ring_.end() - (j - 1) * kBatchOff;
				Accumulate(b - kBatchOff, b, 1, cand, w, H, g);
				G += H.topRows<6>();
				gg += g.head<6>();
				if (j == cfg.wins[wi]) {
					if (Score(G, gg, P) > cfg.thr[wi] * thrScale) return true;
					++wi;
				}
			}
			return false;
		}

		static double MountMaxEig(const FilterConfig& cfg, const Mat12& P)
		{
			Vec6 s0;
			s0 << cfg.px0Rot, cfg.px0Tr;
			const Mat6 N = s0.cwiseInverse().asDiagonal() * P.block<6, 6>(6, 6) * s0.cwiseInverse().asDiagonal();
			Eigen::SelfAdjointEigenSolver<Mat6> es(N, Eigen::EigenvaluesOnly);
			if (es.info() != Eigen::Success) return INFINITY;
			return es.eigenvalues().maxCoeff();
		}

		static bool MountObservable(const FilterConfig& cfg, const Mat12& P, double limit = 1.0) { return MountMaxEig(cfg, P) <= limit; }

		void AdoptMount(const MountCandidate& cand, double wald, bool physical, bool confirmSession = true)
		{
			bool refreshed = false;
			const Off recent = std::min<Off>(4 * kBatchOff, static_cast<Off>(ring_.size()));
			if (recent >= kBatchOff) {
				const It b = ring_.end();
				const It a = b - recent;
				Vec3 meanErWorld = Vec3::Zero(), meanEt = Vec3::Zero();
				Vec3 er = Vec3::Zero(), et = Vec3::Zero();
				for (It it = a; it != b; ++it) {
					Residual(*it, cand.r.state, er, et);
					meanErWorld += (cand.r.state.Rc * it->Q) * er;
					meanEt += et;
				}
				const double invN = 1.0 / static_cast<double>(recent);
				const Vec3 avgErWorld = meanErWorld * invN;
				const double tiltErr = std::hypot(avgErWorld.x(), avgErWorld.z());
				const double yawErr = std::fabs(avgErWorld.y());
				const double driftTilt = std::clamp(0.05 * kDeg + tiltErr, 0.05 * kDeg, 0.35 * kDeg);
				const double driftYaw = std::clamp(0.15 * kDeg + yawErr, 0.15 * kDeg, 2.5 * kDeg);
				const double driftPos = std::clamp(0.002 + (meanEt * invN).norm(), 0.002, 0.040);
				Mat12 Pprior = cand.P;
				const Vec3 pivot = cand.r.state.Rc * MeanQ(a, b);
				Pprior.block<6, 6>(0, 0) +=
				    PivotBlock(pivot, Vec3(driftTilt * driftTilt, driftYaw * driftYaw, driftTilt * driftTilt), driftPos * driftPos);
				Pprior = 0.5 * (Pprior + Pprior.transpose()).eval();
				Eigen::LLT<Mat12> lprior(Pprior);
				if (lprior.info() == Eigen::Success) {
					const Mat12 priorInfo = lprior.solve(Mat12::Identity());
					const State keepSt = st_;
					const Mat12 keepP = P_;
					st_ = cand.r.state;
					if (Update(a, b, priorInfo, 3)) {
						refreshed = true;
					}
					else {
						st_ = keepSt;
						P_ = keepP;
					}
				}
			}
			if (!refreshed) {
				st_ = cand.r.state;
				P_ = cand.P;
			}
			if (physical) verifiedMount_ = st_;
			armed_ = !confirmSession;
			checkingSlip_ = false;
			trusted_ = true;
			sessionConfirmed_ = confirmSession;
			hist_.clear();
			jumpEvidence_ = 0;
			mountWorker_.Cancel();
			ev_ = {physical ? FilterEvent::MountReplace : FilterEvent::MountConfirm, cand.m, wald};
		}

		template <typename Iter>
		static MountCandidate Evaluate(const FilterConfig& c, Iter a, Iter b, int stride, int m, double maxEigLimit = INFINITY)
		{
			MountCandidate cand;
			cand.m = m;
			if (std::isfinite(maxEigLimit)) {
				const double lb = MountLowerBoundMaxEig(c, a, b, stride);
				if (lb > maxEigLimit * 1.001) {
					cand.preRejectedNotInfo = true;
					cand.lowerBoundEig = lb;
					return cand;
				}
			}
			cand.r = JointSolve(a, b, stride, nullptr, true, c.huberK);
			if (!cand.r.ok) return cand;
			Weights w = MakeWeights(c);
			w.sigR = std::max(w.sigR, cand.r.sigR);
			w.sigT = std::max(w.sigT, cand.r.sigT);
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			Accumulate(a, b, stride, cand.r.state, w, H, g);
			Eigen::LLT<Mat12> llt(H);
			if (llt.info() != Eigen::Success) return cand;
			Mat12 P = llt.solve(Mat12::Identity());
			P = 0.5 * (P + P.transpose()).eval();
			if (!Guard(cand.r.state, P)) return cand;
			cand.P = P;
			cand.ok = true;
			return cand;
		}

		static bool PhysicalChange(const State& prior, const State& next)
		{
			return (next.x - prior.x).norm() + 1e-10 >= 0.015 || Log(prior.Rx.transpose() * next.Rx).norm() + 1e-10 >= 2.0 * kDeg;
		}

		static bool CalibrationShifted(const State& a, const State& b, const Vec3& qMean)
		{
			const double pos = ((a.Rc * qMean + a.tc) - (b.Rc * qMean + b.tc)).norm();
			const double rot = Log(a.Rc * b.Rc.transpose()).norm();
			return pos > 0.015 || rot > 2.0 * kDeg;
		}

		template <typename Iter> static bool FitResidualsClean(Iter a, Iter b, int stride, const SolveResult& r)
		{
			if (!r.ok || !std::isfinite(r.sigR) || !std::isfinite(r.sigT)) return false;
			if (r.sigR > kMaxVerifySigR || r.sigT > kMaxVerifySigT) return false;
			std::vector<double> nr, nt;
			const int step = std::max(stride, 1);
			const std::size_t approx = static_cast<std::size_t>(std::distance(a, b)) / static_cast<std::size_t>(step) + 1;
			nr.reserve(approx);
			nt.reserve(approx);
			int i = 0;
			Vec3 er = Vec3::Zero(), et = Vec3::Zero();
			for (Iter it = a; it != b; ++it, ++i) {
				if (i % step) continue;
				Residual(*it, r.state, er, et);
				nr.push_back(er.norm());
				nt.push_back(et.norm());
			}
			if (nr.empty()) return false;
			const std::size_t idx = (nr.size() - 1) * 4 / 5;
			std::nth_element(nr.begin(), nr.begin() + static_cast<std::ptrdiff_t>(idx), nr.end());
			std::nth_element(nt.begin(), nt.begin() + static_cast<std::ptrdiff_t>(idx), nt.end());
			return nr[idx] <= kMaxVerifyP80R && nt[idx] <= kMaxVerifyP80T;
		}

		template <typename Iter> static double ResidualCost(Iter a, Iter b, int stride, const State& fit, const Weights& w)
		{
			double cost = 0.0;
			for (auto it = a; it < b; it += std::min<decltype(b - a)>(stride, b - it)) {
				Vec3 er, et;
				Residual(*it, fit, er, et);
				double sigR = w.sigR, sigT = w.sigT;
				EffectiveSigmas(*it, w, sigR, sigT);
				const double residual = er.squaredNorm() / (sigR * sigR) + et.squaredNorm() / (sigT * sigT);
				cost += std::min(residual, 400.0);
			}
			return cost;
		}

		template <typename Iter> static double FixedMountCost(const FilterConfig& cfg, Iter a, Iter b, int stride, State fit)
		{
			StaticInit(a, b, fit);
			const Weights w = MakeWeights(cfg);
			Mat12 H;
			Vec12 g;
			for (int i = 0; i < 3; ++i) {
				Accumulate(a, b, stride, fit, w, H, g);
				const Eigen::LDLT<Mat6> solve(H.topLeftCorner<6, 6>());
				if (solve.info() != Eigen::Success || !solve.isPositive()) return INFINITY;
				Vec12 d = Vec12::Zero();
				d.head<6>() = -solve.solve(g.head<6>());
				if (!d.allFinite()) return INFINITY;
				Retract(fit, d);
			}
			return ResidualCost(a, b, stride, fit, w);
		}

		template <typename Iter>
		static MountCandidate EvaluateMount(const FilterConfig& cfg, Iter a, Iter b, int stride, int m, const State& prior, bool verify,
		                                    const std::atomic<bool>* cancel = nullptr, double maxEigLimit = INFINITY)
		{
			if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
			MountCandidate cand = Evaluate(cfg, a, b, stride, m, verify ? 1.0 : maxEigLimit);
			if (!cand.ok) return cand;
			if (!verify) {
				if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
				cand.clean = FitResidualsClean(a, b, stride, cand.r);
				return cand;
			}
			if (!PhysicalChange(prior, cand.r.state)) return cand;
			if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
			cand.clean = FitResidualsClean(a, b, stride, cand.r);
			if (!cand.clean) return cand;
			const Iter middle = a + m / 2;
			if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
			const MountCandidate first = Evaluate(cfg, a, middle, stride, m / 2, 4.0 * cfg.settleEig);
			if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
			const MountCandidate second = Evaluate(cfg, middle, b, stride, m - m / 2, 4.0 * cfg.settleEig);
			if (cancel && cancel->load(std::memory_order_acquire)) return MountCandidate();
			const Vec3 qMean = MeanQ(a, b);
			if (!first.ok || !second.ok || !FitResidualsClean(a, middle, stride, first.r) ||
			    !FitResidualsClean(middle, b, stride, second.r) || !MountObservable(cfg, first.P, 4.0 * cfg.settleEig) ||
			    !MountObservable(cfg, second.P, 4.0 * cfg.settleEig) || !PhysicalChange(prior, first.r.state) ||
			    !PhysicalChange(prior, second.r.state) || PhysicalChange(first.r.state, second.r.state) ||
			    CalibrationShifted(first.r.state, second.r.state, qMean))
				return cand;
			const double priorFirst = FixedMountCost(cfg, a, middle, stride, prior);
			const double priorSecond = FixedMountCost(cfg, middle, b, stride, prior);
			cand.verified = std::isfinite(priorFirst) && std::isfinite(priorSecond) &&
			                FixedMountCost(cfg, middle, b, stride, first.r.state) < 0.8 * priorSecond &&
			                FixedMountCost(cfg, a, middle, stride, second.r.state) < 0.8 * priorFirst;
			return cand;
		}

		bool JudgeMount(const MountCandidate& cand)
		{
			MountCheckDiag diag{};
			diag.batch = batches_;
			diag.window = cand.m;
			diag.evaluated = true;
			diag.trusted = trusted_;
			diag.verified = cand.verified;
			if (cand.ok) {
				diag.sigRDeg = cand.r.sigR / kDeg;
				diag.sigTMm = cand.r.sigT * 1000.0;
				diag.maxEig = MountMaxEig(cfg, cand.P);
			}
			diag.settledEig = MountMaxEig(cfg, P_);
			const auto reject = [&](MountReject reason) {
				diag.reject = reason;
				lastMountDiag_ = diag;
				return false;
			};
			if (cand.preRejectedNotInfo) {
				diag.maxEig = cand.lowerBoundEig;
				return reject(MountReject::NotInformative);
			}
			if (!cand.ok) return reject(MountReject::SolveFailed);
			if (TripsOnLatest(cand.r.state, cand.P)) return reject(MountReject::TripsLatest);
			const State& state = cand.r.state;
			Vec6 d;
			d.head<3>() = Log(st_.Rx.transpose() * state.Rx);
			d.tail<3>() = state.x - st_.x;
			const Mat6 S = P_.block<6, 6>(6, 6) + cand.P.block<6, 6>(6, 6);
			Eigen::LDLT<Mat6> ldlt(S);
			if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return reject(MountReject::BadMatrix);
			const double wald = d.dot(ldlt.solve(d));
			if (!std::isfinite(wald)) return reject(MountReject::BadMatrix);
			diag.wald = wald;
			const bool informative = diag.maxEig <= 1.0;
			const bool settled = diag.settledEig <= cfg.settleEig;
			const bool provisional = !trusted_ && cand.clean && diag.maxEig <= cfg.untrustedEig;
			if (!informative && !provisional && (trusted_ || wald > cfg.waldThr || !settled)) return reject(MountReject::NotInformative);
			const bool physical = PhysicalChange(verifiedMount_, state);
			diag.physical = physical;
			if (checkingSlip_ && !physical) return reject(MountReject::NotPhysical);
			const bool significant = wald > cfg.waldThr;
			const bool corroborated = physical && cand.verified && (!cfg.lockRelative || significant);
			if (trusted_ && physical && !corroborated) return reject(MountReject::NotCorroborated);
			if (trusted_ && !physical && significant && cfg.lockRelative) {
				const It b = ring_.end();
				const It a = b - std::min<Off>(4 * kBatchOff, static_cast<Off>(ring_.size()));
				const Weights w = W();
				if (ResidualCost(a, b, 1, state, w) >= ResidualCost(a, b, 1, st_, w)) return reject(MountReject::WorseResidual);
			}
			diag.accepted = true;
			lastMountDiag_ = diag;
			const bool confirmSession = informative || (!trusted_ && settled && wald <= cfg.waldThr);
			if (!trusted_ || significant || corroborated) {
				AdoptMount(cand, wald, physical || !trusted_, confirmSession);
				return true;
			}
			armed_ = false;
			trusted_ = true;
			sessionConfirmed_ = true;
			mountWorker_.Cancel();
			ev_ = {FilterEvent::MountConfirm, cand.m, wald};
			return true;
		}

		bool Rung(std::size_t li, int& m, int& stride) const
		{
			if (li >= MountCheckRungs()) return false;
			const int avail = static_cast<int>(ring_.size());
			m = cfg.ladder[li];
			if (m > avail) {
				if (li > 0 && cfg.ladder[li - 1] >= avail) return false;
				m = avail;
			}
			if (m < 8 * FilterConfig::kBatch) return false;
			stride = std::max(1, (m + cfg.checkUse - 1) / cfg.checkUse);
			return true;
		}

		std::size_t MountCheckRungs() const { return checkingSlip_ && checkingRecentSlip_ ? 3 : cfg.ladder.size(); }

		double MountEigSkipLimit() const
		{
			if (trusted_) return 1.0;
			if (MountMaxEig(cfg, P_) > cfg.settleEig) return std::max(1.0, cfg.untrustedEig);
			return INFINITY;
		}

		void MountCheck(std::size_t firstRung = 0)
		{
			const int avail = static_cast<int>(ring_.size());
			const double maxEigLimit = MountEigSkipLimit();
			for (std::size_t li = firstRung; li < cfg.ladder.size(); ++li) {
				int m = 0, stride = 1;
				if (!Rung(li, m, stride)) break;
				const It b = ring_.end();
				const It a = b - static_cast<Off>(m);
				if (JudgeMount(EvaluateMount(cfg, a, b, stride, m, verifiedMount_, trusted_, nullptr, maxEigLimit))) return;
				if (m == avail) break;
			}
			checkingSlip_ = false;
		}

		static void EvaluateMountJobWithLimit(MountJob& job, double maxEigLimit)
		{
			try {
				job.result = EvaluateMount(job.cfg, job.window.cbegin(), job.window.cend(), job.stride, job.m, job.prior, job.verify,
				                           &job.cancel, maxEigLimit);
			}
			catch (...) {
				job.result = MountCandidate();
			}
			job.done.store(true, std::memory_order_release);
		}

		static void EvaluateMountJob(MountJob& job) { EvaluateMountJobWithLimit(job, INFINITY); }

		void LaunchRung(std::size_t li)
		{
			int m = 0, stride = 1;
			if (!Rung(li, m, stride)) return;
			mountWorker_.Cancel();
			try {
				std::shared_ptr<MountJob> job = std::make_shared<MountJob>();
				job->window.assign(ring_.end() - static_cast<Off>(m), ring_.end());
				job->cfg = cfg;
				job->stride = stride;
				job->m = m;
				job->rung = li;
				job->last = m == static_cast<int>(ring_.size()) || li + 1 == MountCheckRungs();
				job->generation = generation_;
				job->prior = verifiedMount_;
				job->verify = trusted_;
				mountWorker_.job = std::move(job);
			}
			catch (...) {
				mountWorker_.job.reset();
			}
			if (!mountWorker_.job || replayMountTiming_) return;
			try {
				mountWorker_.thread = std::thread([job = mountWorker_.job] { EvaluateMountJob(*job); });
			}
			catch (const std::system_error&) {
				mountWorker_.job->done.store(true, std::memory_order_release);
			}
		}

		void AdvanceMountCheck()
		{
			constexpr std::size_t kMinMountSamples = std::size_t{8} * static_cast<std::size_t>(FilterConfig::kBatch);
			if (!cfg.asyncCheck && !mountWorker_.job) {
				if (batches_ - lastMountCheckBatch_ >= cfg.checkEvery && ring_.size() >= kMinMountSamples) {
					lastMountCheckBatch_ = batches_;
					MountCheck();
				}
				return;
			}
			if (!mountWorker_.job) {
				if (batches_ - lastMountCheckBatch_ >= cfg.checkEvery && ring_.size() >= kMinMountSamples) {
					lastMountCheckBatch_ = batches_;
					LaunchRung(0);
				}
				return;
			}
			if (replayMountTiming_) {
				if (batches_ != replayMountConsumption_.batch) return;
				if (replayMountConsumption_.ok) EvaluateMountJobWithLimit(*mountWorker_.job, MountEigSkipLimit());
			}
			else if (!mountWorker_.job->done.load(std::memory_order_acquire)) {
				return;
			}
			else {
				mountWorker_.Join();
			}
			const std::shared_ptr<MountJob> job = std::move(mountWorker_.job);
			if (job->generation != generation_) return;
			mountConsumption_ = {batches_, job->result.ok || job->result.preRejectedNotInfo};
			if (JudgeMount(job->result)) return;
			if (job->last)
				checkingSlip_ = false;
			else if (!cfg.asyncCheck)
				MountCheck(job->rung + 1);
			else
				LaunchRung(job->rung + 1);
		}

		static bool BatchOffset(It a, It b, const State& estimate, double posLimit, double rotLimit = 1.2 * kDeg)
		{
			Vec3 rot = Vec3::Zero(), pos = Vec3::Zero();
			for (auto it = a; it != b; ++it) {
				Vec3 er, et;
				Residual(*it, estimate, er, et);
				rot += er;
				pos += et;
			}
			const double count = static_cast<double>(b - a);
			return rot.norm() >= rotLimit * count || pos.norm() >= posLimit * count;
		}

		void Step()
		{
			ev_ = FilterEvent();
			mountConsumption_ = {};
			lastMountDiag_ = {};
			ok_ = true;
			const It b = ring_.end();
			const It a = b - kBatchOff;
			const double tNow = (b - 1)->t;
			const double dt = hasPrev_ ? std::min(std::max(tNow - tPrev_, 0.0), kMaxStepDt) : 0.0;
			tPrev_ = tNow;
			hasPrev_ = true;
			++batches_;
			if (!have_) {
				if (Start(a, b, Vec3::UnitY(), cfg.sigTilt0 * cfg.sigTilt0, true)) {
					ev_ = {FilterEvent::Start, 1, 0};
					armed_ = true;
				}
				return;
			}
			const double headTurn = BatchHeadTurn(a, b);
			softLocked_ = trusted_ && sessionConfirmed_ && !armed_ && !checkingSlip_ && headTurn < 1.5 * kDeg &&
			              !BatchOffset(a, b, st_, 0.004, 0.5 * kDeg);
			Predict(dt, MeanQ(a, b), softLocked_ ? 0.0 : 1.0);
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			Accumulate(a, b, 1, st_, W(), H, g);
			const Mat6x12 hTop = H.topRows<6>();
			const Vec6 gTop = g.head<6>();
			hist_.emplace_back(hTop, gTop);
			while (hist_.size() > static_cast<std::size_t>(cfg.wins.back()))
				hist_.pop_front();
			if (trusted_) {
				Mat6x12 G = Mat6x12::Zero();
				Vec6 gg = Vec6::Zero();
				std::size_t fired = cfg.wins.size(), wi = 0;
				double firedStat = 0;
				const std::size_t n = hist_.size();
				const double thrScale = JumpThresholdScale();
				for (std::size_t j = 1; j <= n && wi < cfg.wins.size(); ++j) {
					const std::pair<Mat6x12, Vec6>& h = hist_[n - j];
					G += h.first;
					gg += h.second;
					if (static_cast<int>(j) == cfg.wins[wi]) {
						const double T = Score(G, gg, P_);
						if (fired == cfg.wins.size() && T > cfg.thr[wi] * thrScale) {
							fired = wi;
							firedStat = T;
						}
						++wi;
					}
				}
				if (cfg.guardedPairs) {
					if (fired < cfg.wins.size() && BatchOffset(a, b, st_, 0.012))
						jumpEvidence_ = std::min(2, jumpEvidence_ + 1);
					else
						jumpEvidence_ = 0;
					if (jumpEvidence_ < 2) fired = cfg.wins.size();
				}
				if (fired < cfg.wins.size()) {
					const int w = cfg.wins[fired];
					const Off restartSamples = static_cast<Off>(w) * kBatchOff;
					const Vec3 up = st_.Rc.transpose() * Vec3::UnitY();
					const double vt = std::max(P_(0, 0), P_(2, 2)) + cfg.sigTiltStep * cfg.sigTiltStep;
					bool preservedRing = false;
					if (restartSamples <= static_cast<Off>(ring_.size()) && Start(b - restartSamples, b, up, vt, false, &preservedRing)) {
						ev_ = {FilterEvent::Jump, w, firedStat};
						armed_ = true;
						if (preservedRing) AdvanceMountCheck();
						return;
					}
				}
			}
			else {
				jumpEvidence_ = 0;
			}
			Eigen::LLT<Mat12> lp(P_);
			if (lp.info() != Eigen::Success || !Update(a, b, lp.solve(Mat12::Identity()), 1, &H, &g)) {
				ok_ = false;
			}
			else {
				++batchesSinceStart_;
				UpdateNoiseFloor(a, b);
			}
			if (trusted_ && !armed_ && !checkingSlip_ && batches_ % cfg.checkEvery == 0) {
				State withVerifiedMount = st_;
				withVerifiedMount.Rx = verifiedMount_.Rx;
				withVerifiedMount.x = verifiedMount_.x;
				const bool evidence = PhysicalChange(verifiedMount_, st_) || BatchOffset(a, b, withVerifiedMount, 0.009);
				if (cfg.lockRelative) {
					const bool substantialInnovation = BatchOffset(a, b, st_, 0.015, 2.0 * kDeg);
					checkingSlip_ = substantialInnovation || evidence;
					checkingRecentSlip_ = !substantialInnovation;
				}
				else {
					armed_ = evidence;
				}
			}
			if (armed_ || checkingSlip_) AdvanceMountCheck();
		}

		bool have_ = false, armed_ = false, trusted_ = false, sessionConfirmed_ = false, ok_ = true, hasPrev_ = false;
		bool checkingSlip_ = false;
		bool checkingRecentSlip_ = false;
		bool softLocked_ = false;
		int pending_ = 0;
		int jumpEvidence_ = 0;
		long long batchesSinceStart_ = 0;
		long long batches_ = 0;
		long long lastMountCheckBatch_ = 0;
		MountConsumption mountConsumption_, replayMountConsumption_;
		MountCheckDiag lastMountDiag_;
		bool replayMountTiming_ = false;
		double tPrev_ = 0;
		double estSigR_ = kNoiseFloorR;
		double estSigT_ = kNoiseFloorT;
		uint64_t generation_ = 0;
		FilterEvent ev_;
		State st_;
		State verifiedMount_;
		Mat12 P_ = Mat12::Zero();
		std::deque<Sample> ring_;
		std::deque<std::pair<Mat6x12, Vec6>> hist_;
		MountWorker mountWorker_;
	};

}
