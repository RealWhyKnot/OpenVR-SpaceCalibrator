#pragma once

#include "CalibrationJoint.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <deque>
#include <memory>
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
		double sigTilt0 = 0.343 * kDeg, sigTiltStep = 0.115 * kDeg;
		std::array<int, kWins> wins = {1, 2, 4, 8, 16, 32};
		std::array<double, kWins> thr = {36.0, 36.0, 36.0, 36.0, 36.7, 59.8};
		std::array<int, kLadder> ladder = {160, 320, 640, 1280, 2560, 3840};
		int checkEvery = 8;
		int checkUse = 480;
		double waldThr = 22.458;
		double settleEig = 4.0;
		bool lockRelative = false;
		bool asyncCheck = false;
	};

	struct MountCandidate
	{
		bool ok = false;
		int m = 0;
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
		bool last = false;
		MountCandidate result;
		std::atomic<bool> done{false};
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

	class JointFilter
	{
	public:
		FilterConfig cfg;

		void Reset()
		{
			have_ = false;
			armed_ = false;
			trusted_ = false;
			ok_ = true;
			hasPrev_ = false;
			pending_ = 0;
			batches_ = 0;
			tPrev_ = 0;
			ev_ = FilterEvent();
			ring_.clear();
			hist_.clear();
			job_.reset();
			st_ = State();
			P_.setZero();
		}

		void SetMountPrior(const Mat3& Rx, const Vec3& x, bool trusted)
		{
			if (!Rx.allFinite() || !x.allFinite()) return;
			st_.Rx = ProjectSO3(Rx);
			st_.x = x;
			trusted_ = trusted;
		}

		bool HasCalibration() const { return have_; }
		bool Trusted() const { return trusted_; }
		bool LastBatchOk() const { return ok_; }
		bool Armed() const { return armed_; }
		const State& Get() const { return st_; }
		const Mat12& Covariance() const { return P_; }
		FilterEvent LastEvent() const { return ev_; }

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

	private:
		using It = std::deque<Sample>::const_iterator;
		using Off = std::ptrdiff_t;

		static constexpr Off kBatchOff = FilterConfig::kBatch;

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

		Weights W() const { return MakeWeights(cfg); }

		static Mat6 PivotBlock(const Vec3& a, double varRot, double varPos)
		{
			Mat6 A = Mat6::Identity();
			A.block<3, 3>(3, 0) = Hat(a);
			Vec6 d;
			d << varRot, varRot, varRot, varPos, varPos, varPos;
			return A * d.asDiagonal() * A.transpose();
		}

		static Vec3 MeanQ(It a, It b)
		{
			Vec3 m = Vec3::Zero();
			int n = 0;
			for (It it = a; it != b; ++it, ++n)
				m += it->q;
			return m / std::max(n, 1);
		}

		static bool Guard(const State& cand, const Mat12& P)
		{
			if (!Finite(cand) || !P.allFinite()) return false;
			for (int i = 0; i < 12; ++i)
				if (!(P(i, i) > 0)) return false;
			return true;
		}

		bool Update(It a, It b, const Mat12& priorInfo, int iters)
		{
			const State st0 = st_;
			State cur = st_;
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			const Weights w = W();
			Eigen::LLT<Mat12> llt;
			for (int it = 0; it < iters; ++it) {
				Accumulate(a, b, 1, cur, w, H, g);
				if (it > 0) g += priorInfo * Minus(cur, st0);
				const Mat12 L = priorInfo + H;
				llt.compute(L);
				if (llt.info() != Eigen::Success) return false;
				const Vec12 d = -llt.solve(g);
				if (!d.allFinite()) return false;
				Retract(cur, d);
			}
			Mat12 P = llt.solve(Mat12::Identity());
			P = 0.5 * (P + P.transpose()).eval();
			if (!Guard(cur, P)) return false;
			st_ = std::move(cur);
			P_ = P;
			return true;
		}

		bool Start(It a, It b, const Vec3& up, double varTilt, bool first)
		{
			State cand = st_;
			StaticInit(a, b, cand);
			const Vec3 Y = Vec3::UnitY();
			Vec3 y = cand.Rc * up;
			y.normalize();
			const Vec3 ax = y.cross(Y);
			const double sn = ax.norm();
			if (sn > 1e-12) cand.Rc = Exp(ax / sn * std::atan2(sn, y.dot(Y))) * cand.Rc;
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
			const State keep = st_;
			const Mat12 keepP = P_;
			st_ = std::move(cand);
			if (!Update(a, b, info, 3)) {
				st_ = keep;
				P_ = keepP;
				return false;
			}
			have_ = true;
			hist_.clear();
			job_.reset();
			return true;
		}

		void Predict(double dt, const Vec3& qbar)
		{
			const Vec3 a = st_.Rc * qbar;
			P_.block<6, 6>(0, 0) += PivotBlock(a, cfg.qRc * dt, cfg.qHead * dt);
			if (!cfg.lockRelative) {
				for (int i = 6; i < 9; ++i)
					P_(i, i) += cfg.qXr * dt;
				for (int i = 9; i < 12; ++i)
					P_(i, i) += cfg.qXt * dt;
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
			Mat6x12 G = Mat6x12::Zero();
			Vec6 gg = Vec6::Zero();
			const Off nb = static_cast<Off>(ring_.size()) / kBatchOff;
			std::size_t wi = 0;
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			for (Off j = 1; j <= nb && wi < cfg.wins.size(); ++j) {
				const It b = ring_.end() - (j - 1) * kBatchOff;
				Accumulate(b - kBatchOff, b, 1, cand, w, H, g);
				G += H.topRows<6>();
				gg += g.head<6>();
				if (j == cfg.wins[wi]) {
					if (Score(G, gg, P) > cfg.thr[wi]) return true;
					++wi;
				}
			}
			return false;
		}

		bool MountObservable(const Mat12& P, double limit = 1.0) const
		{
			Vec6 s0;
			s0 << cfg.px0Rot, cfg.px0Tr;
			const Mat6 N = s0.cwiseInverse().asDiagonal() * P.block<6, 6>(6, 6) * s0.cwiseInverse().asDiagonal();
			Eigen::SelfAdjointEigenSolver<Mat6> es(N);
			return es.info() == Eigen::Success && es.eigenvalues().maxCoeff() <= limit;
		}

		void AdoptMount(const MountCandidate& cand, double wald)
		{
			st_ = cand.r.state;
			P_ = cand.P;
			armed_ = false;
			trusted_ = true;
			hist_.clear();
			job_.reset();
			ev_ = {FilterEvent::MountReplace, cand.m, wald};
		}

		template <typename Iter> static MountCandidate Evaluate(const FilterConfig& c, Iter a, Iter b, int stride, int m)
		{
			MountCandidate cand;
			cand.m = m;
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

		bool JudgeMount(const MountCandidate& cand)
		{
			if (!cand.ok || TripsOnLatest(cand.r.state, cand.P)) return false;
			const State& state = cand.r.state;
			Vec6 d;
			d.head<3>() = Log(st_.Rx.transpose() * state.Rx);
			d.tail<3>() = state.x - st_.x;
			const Mat6 S = P_.block<6, 6>(6, 6) + cand.P.block<6, 6>(6, 6);
			Eigen::LDLT<Mat6> ldlt(S);
			if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return false;
			const double wald = d.dot(ldlt.solve(d));
			if (!std::isfinite(wald)) return false;
			const bool informative = MountObservable(cand.P);
			const bool settled = MountObservable(P_, cfg.settleEig);
			if (!informative && (trusted_ || wald > cfg.waldThr || !settled)) return false;
			if (wald > cfg.waldThr || (!trusted_ && !settled)) {
				AdoptMount(cand, wald);
				return true;
			}
			armed_ = false;
			trusted_ = true;
			job_.reset();
			ev_ = {FilterEvent::MountConfirm, cand.m, wald};
			return true;
		}

		bool Rung(std::size_t li, int& m, int& stride) const
		{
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

		void MountCheck()
		{
			const int avail = static_cast<int>(ring_.size());
			for (std::size_t li = 0; li < cfg.ladder.size(); ++li) {
				int m = 0, stride = 1;
				if (!Rung(li, m, stride)) break;
				const It b = ring_.end();
				const It a = b - static_cast<Off>(m);
				if (JudgeMount(Evaluate(cfg, a, b, stride, m))) return;
				if (m == avail) break;
			}
		}

		void LaunchRung(std::size_t li)
		{
			if (li >= cfg.ladder.size()) return;
			int m = 0, stride = 1;
			if (!Rung(li, m, stride)) return;
			try {
				std::shared_ptr<MountJob> job = std::make_shared<MountJob>();
				job->window.assign(ring_.end() - static_cast<Off>(m), ring_.end());
				job->cfg = cfg;
				job->stride = stride;
				job->m = m;
				job->rung = li;
				job->last = m == static_cast<int>(ring_.size());
				std::thread([job] {
					try {
						job->result = Evaluate(job->cfg, job->window.cbegin(), job->window.cend(), job->stride, job->m);
					}
					catch (...) {
						job->result = MountCandidate();
					}
					job->done.store(true, std::memory_order_release);
				}).detach();
				job_ = std::move(job);
			}
			catch (...) {
				job_.reset();
			}
		}

		void AdvanceMountCheck()
		{
			if (!cfg.asyncCheck) {
				if (batches_ % cfg.checkEvery == 0) MountCheck();
				return;
			}
			if (!job_) {
				if (batches_ % cfg.checkEvery == 0) LaunchRung(0);
				return;
			}
			if (!job_->done.load(std::memory_order_acquire)) return;
			const std::shared_ptr<MountJob> job = std::move(job_);
			job_.reset();
			if (JudgeMount(job->result)) return;
			if (!job->last) LaunchRung(job->rung + 1);
		}

		void Step()
		{
			ev_ = FilterEvent();
			ok_ = true;
			const It b = ring_.end();
			const It a = b - kBatchOff;
			const double tNow = (b - 1)->t;
			const double dt = hasPrev_ ? std::max(tNow - tPrev_, 0.0) : 0.0;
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
			Predict(dt, MeanQ(a, b));
			Mat12 H = Mat12::Zero();
			Vec12 g = Vec12::Zero();
			Accumulate(a, b, 1, st_, W(), H, g);
			const Mat6x12 hTop = H.topRows<6>();
			const Vec6 gTop = g.head<6>();
			hist_.emplace_back(hTop, gTop);
			while (hist_.size() > static_cast<std::size_t>(cfg.wins.back()))
				hist_.pop_front();
			Mat6x12 G = Mat6x12::Zero();
			Vec6 gg = Vec6::Zero();
			std::size_t fired = cfg.wins.size(), wi = 0;
			double firedStat = 0;
			const std::size_t n = hist_.size();
			for (std::size_t j = 1; j <= n && wi < cfg.wins.size(); ++j) {
				const std::pair<Mat6x12, Vec6>& h = hist_[n - j];
				G += h.first;
				gg += h.second;
				if (static_cast<int>(j) == cfg.wins[wi]) {
					const double T = Score(G, gg, P_);
					if (fired == cfg.wins.size() && T > cfg.thr[wi]) {
						fired = wi;
						firedStat = T;
					}
					++wi;
				}
			}
			if (fired < cfg.wins.size()) {
				const int w = cfg.wins[fired];
				const Vec3 up = st_.Rc.transpose() * Vec3::UnitY();
				const double vt = std::max(P_(0, 0), P_(2, 2)) + cfg.sigTiltStep * cfg.sigTiltStep;
				if (Start(b - static_cast<Off>(w) * kBatchOff, b, up, vt, false)) {
					ev_ = {FilterEvent::Jump, w, firedStat};
					armed_ = true;
					return;
				}
			}
			Eigen::LLT<Mat12> lp(P_);
			if (lp.info() != Eigen::Success || !Update(a, b, lp.solve(Mat12::Identity()), 1)) ok_ = false;
			if (armed_) AdvanceMountCheck();
		}

		bool have_ = false, armed_ = false, trusted_ = false, ok_ = true, hasPrev_ = false;
		int pending_ = 0;
		long long batches_ = 0;
		double tPrev_ = 0;
		FilterEvent ev_;
		State st_;
		Mat12 P_ = Mat12::Zero();
		std::deque<Sample> ring_;
		std::deque<std::pair<Mat6x12, Vec6>> hist_;
		std::shared_ptr<MountJob> job_;
	};

}
