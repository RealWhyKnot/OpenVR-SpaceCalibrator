#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <vector>

namespace jointcal {

	using Mat3 = Eigen::Matrix3d;
	using Vec3 = Eigen::Vector3d;
	using Mat6 = Eigen::Matrix<double, 6, 6>;
	using Vec6 = Eigen::Matrix<double, 6, 1>;
	using Mat12 = Eigen::Matrix<double, 12, 12>;
	using Vec12 = Eigen::Matrix<double, 12, 1>;
	using Mat6x12 = Eigen::Matrix<double, 6, 12>;
	using Mat3x12 = Eigen::Matrix<double, 3, 12>;

	constexpr double kDeg = 3.14159265358979323846 / 180.0;
	constexpr double kDefaultHuberK = 1.345 * 1.7320508075688772;
	constexpr double kNoiseFloorR = 0.152 * kDeg;
	constexpr double kNoiseFloorT = 1.51e-3;
	constexpr double kTimingJitterSec = 0.0025;
	constexpr double kMaxVelAngRad = 20.0;
	constexpr double kMaxVelLinMps = 10.0;
	constexpr double kWellDeterminedRot = 0.5 * kDeg;
	constexpr double kWellDeterminedTrans = 2.0e-3;

	struct Sample
	{
		Mat3 R = Mat3::Identity();
		Vec3 p = Vec3::Zero();
		Mat3 Q = Mat3::Identity();
		Vec3 q = Vec3::Zero();
		double t = 0;
		double angVelRad = 0.0;
		double linVelMps = 0.0;
	};

	struct State
	{
		Mat3 Rc = Mat3::Identity();
		Vec3 tc = Vec3::Zero();
		Mat3 Rx = Mat3::Identity();
		Vec3 x = Vec3::Zero();
	};

	inline Mat3 Hat(const Vec3& v)
	{
		Mat3 m = Mat3::Zero();
		m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
		return m;
	}

	inline Mat3 Exp(const Vec3& w)
	{
		const double th = w.norm();
		const double a = th < 1e-8 ? 1.0 - th * th / 6.0 : std::sin(th) / th;
		const double b = th < 1e-8 ? 0.5 - th * th / 24.0 : (1.0 - std::cos(th)) / (th * th);
		const Mat3 K = Hat(w);
		return Mat3::Identity() + a * K + b * K * K;
	}

	inline Vec3 Log(const Mat3& R)
	{
		Eigen::Quaterniond q(R);
		if (q.w() < 0) q.coeffs() = -q.coeffs();
		const Vec3 v = q.vec();
		const double n = v.norm();
		if (n < 1e-12) return 2.0 * v;
		return v * (2.0 * std::atan2(n, q.w()) / n);
	}

	inline Mat3 ProjectSO3(const Mat3& M)
	{
		Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
		Mat3 D = Mat3::Identity();
		D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1.0 : 1.0;
		return svd.matrixU() * D * svd.matrixV().transpose();
	}

	inline bool Finite(const State& s)
	{
		return s.Rc.allFinite() && s.tc.allFinite() && s.Rx.allFinite() && s.x.allFinite();
	}

	inline bool Finite(const Sample& s)
	{
		return s.R.allFinite() && s.p.allFinite() && s.Q.allFinite() && s.q.allFinite() && std::isfinite(s.t);
	}

	inline void Residual(const Sample& s, const State& st, Vec3& er, Vec3& et)
	{
		er = Log(st.Rx.transpose() * s.R.transpose() * st.Rc * s.Q);
		et = s.R.transpose() * (st.Rc * s.q + st.tc - s.p) - st.x;
	}

	inline void Retract(State& st, const Vec12& d)
	{
		st.Rc = Exp(d.segment<3>(0)) * st.Rc;
		st.tc += d.segment<3>(3);
		st.Rx = st.Rx * Exp(d.segment<3>(6));
		st.x += d.segment<3>(9);
	}

	inline Vec12 Minus(const State& a, const State& b)
	{
		Vec12 d = Vec12::Zero();
		d.segment<3>(0) = Log(a.Rc * b.Rc.transpose());
		d.segment<3>(3) = a.tc - b.tc;
		d.segment<3>(6) = Log(b.Rx.transpose() * a.Rx);
		d.segment<3>(9) = a.x - b.x;
		return d;
	}

	inline double HuberWeight(double r, double k)
	{
		return (k <= 0 || r <= k) ? 1.0 : k / r;
	}

	inline double HuberRho(double r, double k)
	{
		return (k <= 0 || r <= k) ? 0.5 * r * r : k * r - 0.5 * k * k;
	}

	struct Weights
	{
		double sigR = 1, sigT = 1, scaleR = 1, scaleT = 1, huberK = 0;
	};

	inline void EffectiveSigmas(const Sample& s, const Weights& w, double& sigR, double& sigT)
	{
		const double omega = (std::isfinite(s.angVelRad) && s.angVelRad > 0.0) ? std::min(s.angVelRad, kMaxVelAngRad) : 0.0;
		const double lin = (std::isfinite(s.linVelMps) && s.linVelMps > 0.0) ? std::min(s.linVelMps, kMaxVelLinMps) : 0.0;
		const double jr = kTimingJitterSec * omega;
		const double jt = kTimingJitterSec * lin;
		sigR = std::sqrt(w.sigR * w.sigR + jr * jr);
		sigT = std::sqrt(w.sigT * w.sigT + jt * jt);
	}

	inline double AddSample(const Sample& s, const State& st, const Weights& w, double mult, Mat12& H, Vec12& g)
	{
		const Mat3 Rt = s.R.transpose();
		const Mat3 RcQ = st.Rc * s.Q;
		const Mat3 E = st.Rx.transpose() * Rt * RcQ;
		const Vec3 er = Log(E);
		const Vec3 u = st.Rc * s.q;
		const Vec3 et = Rt * (u + st.tc - s.p) - st.x;
		double sigR = w.sigR, sigT = w.sigT;
		EffectiveSigmas(s, w, sigR, sigT);
		const double nr = er.norm() / sigR, nt = et.norm() / sigT;
		const double wr = mult * w.scaleR * HuberWeight(nr, w.huberK) / (sigR * sigR);
		const double wt = mult * w.scaleT * HuberWeight(nt, w.huberK) / (sigT * sigT);
		const Mat3 C = -Rt * Hat(u);
		const Mat3 Ct = C.transpose();
		const Mat3 H03 = wt * (Ct * Rt);
		const Mat3 H06 = -wr * (RcQ * E.transpose());
		const Mat3 H09 = -wt * Ct;
		const Mat3 H39 = -wt * s.R;
		H.block<3, 3>(0, 0).noalias() += wr * (RcQ * RcQ.transpose()) + wt * (Ct * C);
		H.block<3, 3>(0, 3).noalias() += H03;
		H.block<3, 3>(3, 0).noalias() += H03.transpose();
		H.block<3, 3>(0, 6).noalias() += H06;
		H.block<3, 3>(6, 0).noalias() += H06.transpose();
		H.block<3, 3>(0, 9).noalias() += H09;
		H.block<3, 3>(9, 0).noalias() += H09.transpose();
		H.block<3, 3>(3, 3).noalias() += wt * (s.R * Rt);
		H.block<3, 3>(3, 9).noalias() += H39;
		H.block<3, 3>(9, 3).noalias() += H39.transpose();
		H.block<3, 3>(6, 6).noalias() += wr * (E * E.transpose());
		H(9, 9) += wt;
		H(10, 10) += wt;
		H(11, 11) += wt;
		g.segment<3>(0).noalias() += wr * (RcQ * er) + wt * (Ct * et);
		g.segment<3>(3).noalias() += wt * (s.R * et);
		g.segment<3>(6).noalias() -= wr * (E * er);
		g.segment<3>(9).noalias() -= wt * et;
		return mult * (w.scaleR * HuberRho(nr, w.huberK) + w.scaleT * HuberRho(nt, w.huberK));
	}

	template <typename It> double Accumulate(It first, It last, int stride, const State& st, const Weights& w, Mat12& H, Vec12& g)
	{
		H.setZero();
		g.setZero();
		double cost = 0;
		int i = 0;
		for (It it = first; it != last; ++it, ++i) {
			if (i % stride) continue;
			cost += AddSample(*it, st, w, static_cast<double>(stride), H, g);
		}
		return cost;
	}

	template <typename It> double Cost(It first, It last, int stride, const State& st, const Weights& w)
	{
		double cost = 0;
		int i = 0;
		Vec3 er = Vec3::Zero(), et = Vec3::Zero();
		for (It it = first; it != last; ++it, ++i) {
			if (i % stride) continue;
			Residual(*it, st, er, et);
			double sigR = w.sigR, sigT = w.sigT;
			EffectiveSigmas(*it, w, sigR, sigT);
			cost += stride * (w.scaleR * HuberRho(er.norm() / sigR, w.huberK) + w.scaleT * HuberRho(et.norm() / sigT, w.huberK));
		}
		return cost;
	}

	inline double Median(std::vector<double>& v)
	{
		if (v.empty()) return 0;
		const std::ptrdiff_t m = static_cast<std::ptrdiff_t>(v.size() / 2);
		std::nth_element(v.begin(), v.begin() + m, v.end());
		const double hi = v[static_cast<std::size_t>(m)];
		if (v.size() % 2) return hi;
		return 0.5 * (hi + *std::max_element(v.begin(), v.begin() + m));
	}

	template <typename It> void RobustScale(It first, It last, int stride, const State& st, double& sigR, double& sigT)
	{
		std::vector<double> nr, nt;
		const std::size_t count = static_cast<std::size_t>(std::distance(first, last));
		nr.reserve(count);
		nt.reserve(count);
		int i = 0;
		Vec3 er = Vec3::Zero(), et = Vec3::Zero();
		for (It it = first; it != last; ++it, ++i) {
			if (i % stride) continue;
			Residual(*it, st, er, et);
			nr.push_back(er.norm());
			nt.push_back(et.norm());
		}
		sigR = std::max(Median(nr) / 1.5382, 1e-5);
		sigT = std::max(Median(nt) / 1.5382, 1e-5);
	}

	template <typename It> void MedianTranslation(It first, It last, State& st)
	{
		const std::size_t count = static_cast<std::size_t>(std::distance(first, last));
		std::array<std::vector<double>, 3> c;
		for (std::vector<double>& axis : c)
			axis.reserve(count);
		for (It it = first; it != last; ++it) {
			const Vec3 d = it->p + it->R * st.x - st.Rc * it->q;
			for (std::size_t a = 0; a < 3; ++a)
				c[a].push_back(d[static_cast<Eigen::Index>(a)]);
		}
		for (std::size_t a = 0; a < 3; ++a)
			st.tc[static_cast<Eigen::Index>(a)] = Median(c[a]);
	}

	template <typename It> void StaticInit(It first, It last, State& st)
	{
		Mat3 M = Mat3::Zero();
		for (It it = first; it != last; ++it)
			M += it->R * st.Rx * it->Q.transpose();
		st.Rc = ProjectSO3(M);
		MedianTranslation(first, last, st);
	}

	template <typename It> bool GlobalInit(It first, It last, int stride, State& st)
	{
		std::vector<const Sample*> pts;
		pts.reserve(static_cast<std::size_t>(std::distance(first, last)) / static_cast<std::size_t>(std::max(stride, 1)) + 1);
		int idx = 0;
		for (It it = first; it != last; ++it, ++idx) {
			if (idx % stride) continue;
			pts.push_back(&(*it));
		}
		const std::size_t n = pts.size();
		if (n < 8) return false;

		std::vector<std::pair<Vec3, Vec3>> rotPairs;
		rotPairs.reserve(n <= 32 ? (n * (n - 1)) / 2 : 7 * n);

		auto accumulatePairs = [&](double minAngle, Mat3& M, std::size_t& used) {
			M.setZero();
			used = 0;
			rotPairs.clear();
			auto consider = [&](std::size_t i, std::size_t j) {
				const Vec3 wR = Log(pts[i]->R * pts[j]->R.transpose());
				const Vec3 wQ = Log(pts[i]->Q * pts[j]->Q.transpose());
				const double nr = wR.norm(), nq = wQ.norm();
				if (!(nr > minAngle && nr < 2.7 && nq > minAngle && nq < 2.7)) return;
				if (!(std::fabs(nr - nq) < 0.15 * std::max(nr, nq) + 0.05)) return;
				M.noalias() += wR * wQ.transpose();
				rotPairs.emplace_back(wR, wQ);
				++used;
			};
			if (n <= 32) {
				for (std::size_t i = 1; i < n; ++i) {
					for (std::size_t j = 0; j < i; ++j)
						consider(i, j);
				}
			}
			else {
				constexpr std::size_t kBaseLags[] = {1, 2, 4, 8, 16, 32};
				for (std::size_t lag : kBaseLags) {
					if (lag >= n) break;
					for (std::size_t i = lag; i < n; ++i)
						consider(i, i - lag);
				}
				const std::size_t quarter = n / 4;
				if (quarter > 32 && quarter < n) {
					for (std::size_t i = quarter; i < n; ++i)
						consider(i, i - quarter);
				}
				const std::size_t half = n / 2;
				if (half > 32 && half != quarter && half < n) {
					for (std::size_t i = half; i < n; ++i)
						consider(i, i - half);
				}
			}
		};

		Mat3 M = Mat3::Zero();
		std::size_t used = 0;
		accumulatePairs(0.15, M, used);
		if (used < 3) accumulatePairs(0.02, M, used);
		if (used == 0) return false;

		Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
		if (!(svd.singularValues()(1) > 1e-12 * static_cast<double>(used))) return false;
		Mat3 D = Mat3::Identity();
		D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1.0 : 1.0;
		st.Rc = svd.matrixU() * D * svd.matrixV().transpose();

		if (rotPairs.size() >= 6) {
			std::vector<double> pairErrs(rotPairs.size());
			for (int irls = 0; irls < 2; ++irls) {
				for (std::size_t k = 0; k < rotPairs.size(); ++k)
					pairErrs[k] = (rotPairs[k].first - st.Rc * rotPairs[k].second).norm();
				std::vector<double> errsCopy = pairErrs;
				const double scale = std::max(Median(errsCopy) / 1.5382, 0.02);
				Mat3 mRob = Mat3::Zero();
				double sumWeight = 0.0;
				for (std::size_t k = 0; k < rotPairs.size(); ++k) {
					const double weight = HuberWeight(pairErrs[k] / scale, kDefaultHuberK);
					mRob.noalias() += weight * (rotPairs[k].first * rotPairs[k].second.transpose());
					sumWeight += weight;
				}
				if (!(sumWeight > 0.0)) break;
				Eigen::JacobiSVD<Mat3> svdRob(mRob, Eigen::ComputeFullU | Eigen::ComputeFullV);
				if (!(svdRob.singularValues()(1) > 1e-12 * sumWeight)) break;
				Mat3 dRob = Mat3::Identity();
				dRob(2, 2) = (svdRob.matrixU() * svdRob.matrixV().transpose()).determinant() < 0 ? -1.0 : 1.0;
				st.Rc = svdRob.matrixU() * dRob * svdRob.matrixV().transpose();
			}
		}

		Mat3 MX = Mat3::Zero();
		for (const Sample* s : pts)
			MX.noalias() += s->R.transpose() * st.Rc * s->Q;
		st.Rx = ProjectSO3(MX);

		std::vector<double> rotErrs;
		rotErrs.reserve(n);
		for (const Sample* s : pts)
			rotErrs.push_back(Log(st.Rx.transpose() * s->R.transpose() * st.Rc * s->Q).norm());
		std::vector<double> rotErrsCopy = rotErrs;
		const double rotGate = std::max(0.10, 2.5 * Median(rotErrsCopy));

		Mat3 MXInlier = Mat3::Zero();
		std::size_t rotInliers = 0;
		for (std::size_t k = 0; k < n; ++k) {
			if (rotErrs[k] <= rotGate) {
				MXInlier.noalias() += pts[k]->R.transpose() * st.Rc * pts[k]->Q;
				++rotInliers;
			}
		}
		if (rotInliers >= 8) st.Rx = ProjectSO3(MXInlier);

		auto solveTranslation = [&](const std::vector<bool>& mask, Vec3& tcOut, Vec3& xOut) {
			Mat3 SR = Mat3::Zero();
			Vec3 sd = Vec3::Zero(), sRd = Vec3::Zero();
			std::size_t count = 0;
			for (std::size_t k = 0; k < n; ++k) {
				if (!mask[k]) continue;
				const Sample* s = pts[k];
				const Vec3 d = s->p - st.Rc * s->q;
				SR += s->R;
				sd += d;
				sRd += s->R.transpose() * d;
				++count;
			}
			if (count < 4) return false;
			Mat6 A = Mat6::Zero();
			A.block<3, 3>(0, 0) = static_cast<double>(count) * Mat3::Identity();
			A.block<3, 3>(0, 3) = -SR;
			A.block<3, 3>(3, 0) = -SR.transpose();
			A.block<3, 3>(3, 3) = static_cast<double>(count) * Mat3::Identity();
			Vec6 b = Vec6::Zero();
			b.head<3>() = sd;
			b.tail<3>() = -sRd;
			const Vec6 sol = A.completeOrthogonalDecomposition().solve(b);
			if (!sol.allFinite()) return false;
			tcOut = sol.head<3>();
			xOut = sol.tail<3>();
			return true;
		};

		std::vector<bool> mask(n, true);
		if (rotInliers >= 8) {
			for (std::size_t k = 0; k < n; ++k)
				mask[k] = rotErrs[k] <= rotGate;
		}
		if (!solveTranslation(mask, st.tc, st.x)) return false;

		std::vector<double> transErrs;
		transErrs.reserve(n);
		for (const Sample* s : pts)
			transErrs.push_back((s->R.transpose() * (st.Rc * s->q + st.tc - s->p) - st.x).norm());
		std::vector<double> transErrsCopy = transErrs;
		const double transGate = std::max(0.025, 2.5 * Median(transErrsCopy));
		std::vector<bool> refinedMask(n, false);
		std::size_t transInliers = 0;
		for (std::size_t k = 0; k < n; ++k) {
			if (mask[k] && transErrs[k] <= transGate) {
				refinedMask[k] = true;
				++transInliers;
			}
		}
		if (transInliers >= 8) {
			Vec3 tcRefined, xRefined;
			if (solveTranslation(refinedMask, tcRefined, xRefined)) {
				st.tc = tcRefined;
				st.x = xRefined;
			}
		}
		return Finite(st);
	}

	struct SolveResult
	{
		bool ok = false;
		bool converged = false;
		int iterations = 0;
		State state;
		double sigR = 0, sigT = 0;
		double cost = 0;
	};

	template <typename It>
	bool Minimize(It first, It last, int stride, State& st, const Weights& w, int maxIter, int& iters, double& costOut)
	{
		Mat12 H = Mat12::Zero();
		Vec12 g = Vec12::Zero();
		double cost = Accumulate(first, last, stride, st, w, H, g);
		double lambda = 1e-4;
		bool converged = false;
		for (; iters < maxIter;) {
			++iters;
			Mat12 Hd = H;
			Hd.diagonal() += lambda * H.diagonal().cwiseMax(1e-6);
			Eigen::LLT<Mat12> llt(Hd);
			if (llt.info() != Eigen::Success || !Hd.allFinite()) {
				lambda *= 10;
				if (lambda > 1e8) break;
				continue;
			}
			const Vec12 d = -llt.solve(g);
			if (!d.allFinite()) break;
			const bool stepTiny = d.segment<3>(0).norm() < 1e-8 && d.segment<3>(3).norm() < 1e-8 && d.segment<3>(6).norm() < 1e-8 &&
			                      d.segment<3>(9).norm() < 1e-8;
			if (lambda <= 1e-2 && stepTiny) {
				converged = true;
				break;
			}
			State cand = st;
			Retract(cand, d);
			const double c2 = Cost(first, last, stride, cand, w);
			if (c2 <= cost) {
				st = cand;
				const bool flat = cost - c2 <= 1e-12 * std::max(cost, 1e-300);
				cost = Accumulate(first, last, stride, st, w, H, g);
				lambda = std::max(lambda * 0.1, 1e-10);
				if ((stepTiny || flat) && (lambda <= 1e-2 || cost == 0.0)) {
					converged = true;
					break;
				}
			}
			else {
				lambda *= 10;
				if (lambda > 1e8) break;
			}
		}
		costOut = cost;
		return converged;
	}

	template <typename It> bool ValidSamples(It first, It last)
	{
		for (It it = first; it != last; ++it)
			if (!Finite(*it)) return false;
		return true;
	}

	inline bool ValidState(const State& s)
	{
		return Finite(s) && s.Rc.determinant() > 0 && s.Rx.determinant() > 0;
	}

	template <typename It> SolveResult JointSolve(It first, It last, int stride, const State* init, bool robust, double huberK)
	{
		SolveResult r;
		if (stride < 1) return r;
		if (!ValidSamples(first, last)) return r;
		if (init)
			r.state = *init;
		else if (!GlobalInit(first, last, stride, r.state))
			return r;
		if (!Finite(r.state)) return r;
		bool conv = false;
		if (robust) {
			RobustScale(first, last, stride, r.state, r.sigR, r.sigT);
			for (int round = 0; round < 3; ++round) {
				Weights w;
				w.sigR = r.sigR;
				w.sigT = r.sigT;
				w.huberK = huberK;
				int it = 0;
				conv = Minimize(first, last, stride, r.state, w, 20, it, r.cost);
				r.iterations += it;
				RobustScale(first, last, stride, r.state, r.sigR, r.sigT);
			}
		}
		else {
			Weights w;
			conv = Minimize(first, last, stride, r.state, w, 20, r.iterations, r.cost);
			RobustScale(first, last, stride, r.state, r.sigR, r.sigT);
		}
		r.converged = conv;
		r.ok = conv && ValidState(r.state) && std::isfinite(r.cost) && std::isfinite(r.sigR) && std::isfinite(r.sigT);
		return r;
	}

	inline SolveResult JointSolve(const std::vector<Sample>& samples, bool robust = true, double huberK = kDefaultHuberK)
	{
		return JointSolve(samples.begin(), samples.end(), 1, nullptr, robust, huberK);
	}

	template <typename It> double MountSpread(It first, It last, int stride, const SolveResult& r, double huberK = kDefaultHuberK)
	{
		constexpr double kUnknown = std::numeric_limits<double>::infinity();
		if (!r.ok || stride < 1 || !ValidState(r.state) || !std::isfinite(r.sigR) || !std::isfinite(r.sigT)) return kUnknown;
		if (std::distance(first, last) < 8 * static_cast<std::ptrdiff_t>(stride)) return kUnknown;
		Weights w;
		w.sigR = std::max(kNoiseFloorR, r.sigR);
		w.sigT = std::max(kNoiseFloorT, r.sigT);
		w.huberK = huberK;
		Mat12 H = Mat12::Zero();
		Vec12 g = Vec12::Zero();
		Accumulate(first, last, stride, r.state, w, H, g);
		if (!H.allFinite()) return kUnknown;
		Eigen::LLT<Mat12> llt(H);
		if (llt.info() != Eigen::Success) return kUnknown;
		const Mat12 P = llt.solve(Mat12::Identity());
		if (!P.allFinite()) return kUnknown;
		Vec6 s;
		s << Vec3::Constant(1.0 / kWellDeterminedRot), Vec3::Constant(1.0 / kWellDeterminedTrans);
		Mat6 N = s.asDiagonal() * P.block<6, 6>(6, 6) * s.asDiagonal();
		N = 0.5 * (N + N.transpose()).eval();
		Eigen::SelfAdjointEigenSolver<Mat6> es(N, Eigen::EigenvaluesOnly);
		if (es.info() != Eigen::Success || !(es.eigenvalues().minCoeff() > 0)) return kUnknown;
		return es.eigenvalues().maxCoeff();
	}

	template <typename It> bool WellDetermined(It first, It last, int stride, const SolveResult& r)
	{
		return MountSpread(first, last, stride, r) <= 1.0;
	}

}
