#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace spacecal::latency {

	inline constexpr double kMaxPoseLatencySeconds = 0.50;
	inline constexpr double kMaxLagEstimateSeconds = 0.35;
	inline constexpr double kSampleMinStepSeconds = 0.008;
	inline constexpr double kEvalIntervalSeconds = 0.10;
	inline constexpr double kEvalWindowSeconds = 0.65;
	inline constexpr double kCoarseStepSeconds = 0.010;
	inline constexpr double kFineStepSeconds = 0.002;
	inline constexpr double kDeg = 3.14159265358979323846 / 180.0;
	inline constexpr double kMinPeakOmegaRad = 10.0 * kDeg;
	inline constexpr double kMinStdOmegaRad = 4.5 * kDeg;
	inline constexpr double kHuberDeltaRad = 30.0 * kDeg;

	struct Vec3Traits
	{
		struct Value
		{
			double x = 0.0, y = 0.0, z = 0.0;
		};

		static bool Finite(const Value& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
		static Value Zero() { return {}; }
		static Value Add(const Value& a, const Value& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
		static Value Sub(const Value& a, const Value& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
		static Value Scale(const Value& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
		static Value Lerp(const Value& a, const Value& b, double u)
		{
			return {a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u};
		}
		static double Dot(const Value& a, const Value& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
		static double NormSq(const Value& a) { return Dot(a, a); }
	};

	struct ScalarTraits
	{
		using Value = double;

		static bool Finite(double v) { return std::isfinite(v); }
		static double Zero() { return 0.0; }
		static double Add(double a, double b) { return a + b; }
		static double Sub(double a, double b) { return a - b; }
		static double Scale(double a, double s) { return a * s; }
		static double Lerp(double a, double b, double u) { return a + (b - a) * u; }
		static double Dot(double a, double b) { return a * b; }
		static double NormSq(double a) { return a * a; }
	};

	template <typename Traits> class SignalRing
	{
	public:
		using Value = typename Traits::Value;

		struct Sample
		{
			double t = 0.0;
			Value v{};
		};

		void Clear() { next_ = count_ = 0; }
		std::size_t Count() const { return count_; }

		bool CanPush(double t) const { return std::isfinite(t) && (count_ == 0 || t >= At(count_ - 1).t + kSampleMinStepSeconds); }

		void Push(double t, const Value& v)
		{
			if (!CanPush(t) || !Traits::Finite(v)) return;
			if (count_ && t - At(count_ - 1).t > 1.0) Clear();
			entries_[next_] = {t, v};
			next_ = (next_ + 1) % entries_.size();
			if (count_ < entries_.size()) ++count_;
		}

		const Sample& At(std::size_t index) const
		{
			const auto distance = count_ - index;
			return entries_[(next_ < distance ? next_ + entries_.size() : next_) - distance];
		}

		std::size_t FirstAfter(double time) const
		{
			std::size_t lo = 0, hi = count_;
			while (lo < hi) {
				const auto mid = lo + (hi - lo) / 2;
				if (At(mid).t <= time)
					lo = mid + 1;
				else
					hi = mid;
			}
			return lo;
		}

		bool Interpolate(double t, Value& out, std::size_t& upper, double maxGap = 0.08) const
		{
			if (!std::isfinite(t) || count_ < 2 || t < At(0).t || t > At(count_ - 1).t) return false;
			if (upper == 0 || upper >= count_ || t < At(upper - 1).t)
				upper = (std::min)(FirstAfter(t), count_ - 1);
			else
				while (upper + 1 < count_ && At(upper).t <= t)
					++upper;
			const Sample& a = At(upper - 1);
			const Sample& b = At(upper);
			const double dt = b.t - a.t;
			if (!(dt > 0.0) || dt > maxGap) return false;
			const double u = (t - a.t) / dt;
			out = Traits::Lerp(a.v, b.v, u);
			return true;
		}

	private:
		std::array<Sample, 192> entries_{};
		std::size_t next_ = 0, count_ = 0;
	};

	template <typename Traits> class Estimator
	{
	public:
		using Value = typename Traits::Value;

		void Reset()
		{
			ref_.Clear();
			trk_.Clear();
			lag_ = 0.0;
			uncertainty_ = 0.012;
			jitter_ = 0.0;
			lastEval_ = -INFINITY;
			pendingLag_ = 0.0;
			pendingCount_ = 0;
			locked_ = false;
			jumped_ = false;
		}

		void ClearBuffers()
		{
			ref_.Clear();
			trk_.Clear();
			pendingCount_ = 0;
		}

		bool CanPushReference(double t) const { return ref_.CanPush(t); }
		bool CanPushTracker(double t) const { return trk_.CanPush(t); }
		void PushReference(double t, const Value& v) { ref_.Push(t, v); }
		void PushTracker(double t, const Value& v) { trk_.Push(t, v); }

		double Lag() const { return lag_; }
		bool Locked() const { return locked_; }
		double Uncertainty() const { return uncertainty_; }
		double Jitter() const { return jitter_; }
		bool ConsumeJump()
		{
			const bool j = jumped_;
			jumped_ = false;
			return j;
		}

		bool Update(double now, double deadbandSeconds = 0.0)
		{
			if (!std::isfinite(now)) return false;
			if (std::isfinite(lastEval_) && now - lastEval_ < kEvalIntervalSeconds) return false;
			if (trk_.Count() < 16 || ref_.Count() < 16) return false;
			lastEval_ = now;

			const double windowSec = locked_ ? 0.45 : kEvalWindowSeconds;
			const double refStart = ref_.At(0).t;
			const double refEnd = ref_.At(ref_.Count() - 1).t;
			const double trkStartAll = trk_.At(0).t;
			const double trkEndAll = trk_.At(trk_.Count() - 1).t;
			const double trkEnd = (std::min)(trkEndAll, refEnd - (locked_ ? lag_ : 0.0));
			const std::size_t endIdx = trk_.FirstAfter(trkEnd);
			const double trkStart = trkEnd - windowSec;
			std::size_t firstIdx = 0;
			while (firstIdx < endIdx && trk_.At(firstIdx).t < trkStart)
				++firstIdx;
			const std::size_t windowCount = endIdx - firstIdx;
			if (windowCount < 14) return false;

			double peakSq = 0.0;
			Value mean = Traits::Zero();
			for (std::size_t i = firstIdx; i < endIdx; ++i) {
				const Value& v = trk_.At(i).v;
				peakSq = (std::max)(peakSq, Traits::NormSq(v));
				mean = Traits::Add(mean, v);
			}
			mean = Traits::Scale(mean, 1.0 / static_cast<double>(windowCount));
			double varSum = 0.0;
			for (std::size_t i = firstIdx; i < endIdx; ++i) {
				varSum += Traits::NormSq(Traits::Sub(trk_.At(i).v, mean));
			}
			const double stdW = std::sqrt(varSum / static_cast<double>(windowCount));
			if (std::sqrt(peakSq) < kMinPeakOmegaRad || stdW < kMinStdOmegaRad) return false;

			struct EvalResult
			{
				bool ok = false;
				double cost = INFINITY;
				double r2 = -INFINITY;
				double corr = -INFINITY;
				double dot = 0.0;
				double sigVar = 0.0;
			};

			const auto evalLagOn = [&](double candidate, double evalStart, double evalEnd, double minSpan) -> EvalResult {
				EvalResult res;
				if (evalEnd - evalStart < minSpan) return res;
				const std::size_t startI = trk_.FirstAfter(evalStart - 1.0e-12);
				const std::size_t stopI = trk_.FirstAfter(evalEnd);
				if (stopI <= startI || stopI - startI < 12) return res;

				std::size_t n = 0, upper = 0;
				Value sumA = Traits::Zero();
				Value sumB = Traits::Zero();
				double costSum = 0.0;
				double mseSum = 0.0;
				double dotSum = 0.0;
				double firstT = 0.0, lastT = 0.0;
				std::array<Value, 96> aVals{}, bVals{};
				for (std::size_t i = startI; i < stopI && n < bVals.size(); ++i) {
					const auto& s = trk_.At(i);
					Value a{};
					if (s.t + candidate > refEnd) break;
					if (!ref_.Interpolate(s.t + candidate, a, upper)) continue;
					const Value diff = Traits::Sub(s.v, a);
					const double errSq = Traits::NormSq(diff);
					const double err = std::sqrt(errSq);
					const double huber = err <= kHuberDeltaRad ? 0.5 * errSq : kHuberDeltaRad * (err - 0.5 * kHuberDeltaRad);
					costSum += huber;
					mseSum += (std::min)(errSq, 4.0 * kHuberDeltaRad * kHuberDeltaRad);
					dotSum += Traits::Dot(s.v, a);
					sumA = Traits::Add(sumA, a);
					sumB = Traits::Add(sumB, s.v);
					if (n == 0) firstT = s.t;
					lastT = s.t;
					aVals[n] = a;
					bVals[n] = s.v;
					++n;
				}
				if (n < 12 || lastT - firstT < minSpan) return res;
				const double invN = 1.0 / static_cast<double>(n);
				const Value meanA = Traits::Scale(sumA, invN);
				const Value meanB = Traits::Scale(sumB, invN);
				double varA = 0.0, varB = 0.0, cov = 0.0;
				for (std::size_t i = 0; i < n; ++i) {
					const Value da = Traits::Sub(aVals[i], meanA);
					const Value db = Traits::Sub(bVals[i], meanB);
					varA += Traits::NormSq(da);
					varB += Traits::NormSq(db);
					cov += Traits::Dot(da, db);
				}
				varA *= invN;
				varB *= invN;
				cov *= invN;
				if (varB < kMinStdOmegaRad * kMinStdOmegaRad || varA < 0.25 * kMinStdOmegaRad * kMinStdOmegaRad) return res;
				res.ok = true;
				res.cost = costSum * invN;
				res.r2 = 1.0 - (mseSum * invN) / varB;
				res.corr = cov / std::sqrt(varA * varB);
				res.dot = dotSum;
				res.sigVar = varB;
				return res;
			};

			const double minSpan = 0.70 * windowSec;
			const auto evalLag = [&](double candidate) -> EvalResult {
				const double overlapStart = (std::max)(trkStartAll, refStart - candidate);
				const double overlapEnd = (std::min)(trkEndAll, refEnd - candidate);
				if (overlapEnd - overlapStart < minSpan) return {};
				const double candStart = (std::max)(overlapStart, overlapEnd - windowSec);
				return evalLagOn(candidate, candStart, overlapEnd, minSpan);
			};

			double bestCoarse = 0.0;
			EvalResult bestCoarseRes;
			std::array<EvalResult, 71> coarseRes{};
			for (std::size_t idx = 0; idx < coarseRes.size(); ++idx) {
				const double cand = (static_cast<int>(idx) - 35) * kCoarseStepSeconds;
				const EvalResult r = evalLag(cand);
				coarseRes[idx] = r;
				if (r.ok && r.cost < bestCoarseRes.cost) {
					bestCoarseRes = r;
					bestCoarse = cand;
				}
			}
			if (!bestCoarseRes.ok) return false;

			double bestLag = bestCoarse;
			EvalResult bestRes = bestCoarseRes;
			for (int k = -5; k <= 5; ++k) {
				const double cand = std::clamp(bestCoarse + k * kFineStepSeconds, -kMaxLagEstimateSeconds, kMaxLagEstimateSeconds);
				const EvalResult r = evalLag(cand);
				if (r.ok && r.cost < bestRes.cost) {
					bestRes = r;
					bestLag = cand;
				}
			}

			const EvalResult left = evalLag(std::clamp(bestLag - kFineStepSeconds, -kMaxLagEstimateSeconds, kMaxLagEstimateSeconds));
			const EvalResult right = evalLag(std::clamp(bestLag + kFineStepSeconds, -kMaxLagEstimateSeconds, kMaxLagEstimateSeconds));
			if (left.ok && right.ok) {
				const double denom = left.cost - 2.0 * bestRes.cost + right.cost;
				if (denom > 1.0e-12) {
					const double delta = std::clamp(0.5 * (left.cost - right.cost) / denom, -0.5, 0.5);
					bestLag = std::clamp(bestLag + delta * kFineStepSeconds, -kMaxLagEstimateSeconds, kMaxLagEstimateSeconds);
				}
			}

			const EvalResult curAtLag = evalLag(locked_ ? lag_ : 0.0);

			if (bestRes.r2 < 0.78 || bestRes.corr < 0.80 || bestRes.dot <= 0.0) {
				if (bestRes.ok && bestRes.r2 < 0.68 && stdW >= 16.0 * kDeg) {
					const double poorUnc = std::clamp((0.75 - (std::max)(bestRes.r2, 0.0)) * 0.16, 0.025, 0.120);
					jitter_ = (std::max)(jitter_, poorUnc);
					uncertainty_ = (std::max)(uncertainty_, poorUnc);
				}
				return false;
			}

			double farMin = INFINITY;
			for (std::size_t idx = 0; idx < coarseRes.size(); ++idx) {
				const double cand = (static_cast<int>(idx) - 35) * kCoarseStepSeconds;
				if (std::fabs(cand - bestLag) < 0.040) continue;
				const EvalResult& r = coarseRes[idx];
				if (r.ok) farMin = (std::min)(farMin, r.cost);
			}
			for (double offset : {-0.060, -0.040, 0.040, 0.060}) {
				const double probe = bestLag + offset;
				if (std::fabs(probe) > kMaxLagEstimateSeconds) continue;
				const EvalResult r = evalLag(probe);
				if (r.ok) farMin = (std::min)(farMin, r.cost);
			}
			if (!std::isfinite(farMin) || farMin < bestRes.cost * 1.25 + 0.025 * bestRes.sigVar) return false;

			if (std::fabs(bestLag) < deadbandSeconds) bestLag = 0.0;

			const auto beatsOnCommonWindow = [&](double refLag, double ratio) -> bool {
				const double commonStart = (std::max)({trkStartAll, refStart - bestLag, refStart - refLag});
				const double commonEnd = (std::min)({trkEndAll, refEnd - bestLag, refEnd - refLag});
				const double commonMin = 0.60 * windowSec;
				if (commonEnd - commonStart < commonMin) return false;
				const double winStart = (std::max)(commonStart, commonEnd - windowSec);
				const EvalResult bestCommon = evalLagOn(bestLag, winStart, commonEnd, commonMin);
				if (!bestCommon.ok || bestCommon.r2 < 0.78 || bestCommon.corr < 0.80) return false;
				const EvalResult refCommon = evalLagOn(refLag, winStart, commonEnd, commonMin);
				return !refCommon.ok || bestCommon.cost < ratio * refCommon.cost;
			};

			if (!locked_) {
				if (std::fabs(bestLag) > 0.025 && !beatsOnCommonWindow(0.0, 0.65)) return false;
				if (std::fabs(bestLag) > 0.015) jitter_ = (std::max)(jitter_, std::clamp(std::fabs(bestLag), 0.020, 0.120));
				if (pendingCount_ > 0 && std::fabs(bestLag - pendingLag_) <= 0.015) {
					++pendingCount_;
					pendingLag_ = 0.5 * (pendingLag_ + bestLag);
				}
				else {
					pendingLag_ = bestLag;
					pendingCount_ = 1;
				}
				if (pendingCount_ >= 2) {
					lag_ = pendingLag_;
					locked_ = true;
					uncertainty_ = std::clamp(0.004 + (1.0 - bestRes.r2) * 0.03, 0.004, 0.012);
					jitter_ *= 0.25;
					jumped_ = std::fabs(lag_) > 0.010;
					pendingCount_ = 0;
					return true;
				}
				return false;
			}

			const double diff = bestLag - lag_;
			if (std::fabs(diff) <= 0.045) {
				pendingCount_ = 0;
				const double gain = std::fabs(diff) > 0.015 ? 0.45 : 0.25;
				lag_ = std::clamp(lag_ + gain * diff, -kMaxLagEstimateSeconds, kMaxLagEstimateSeconds);
				const double targetUnc =
				    std::clamp(0.003 + std::fabs(diff) * 0.6 + (1.0 - (std::max)(bestRes.r2, 0.0)) * 0.025, 0.003, 0.060);
				uncertainty_ = targetUnc > uncertainty_ ? targetUnc : (0.75 * uncertainty_ + 0.25 * targetUnc);
				if (std::fabs(diff) > 0.012)
					jitter_ = (std::max)(jitter_, std::clamp(std::fabs(diff) * 1.5, 0.018, 0.100));
				else
					jitter_ *= 0.70;
				if (jitter_ < 0.002) jitter_ = 0.0;
				return true;
			}

			const EvalResult curRes = curAtLag;
			if ((!curRes.ok || bestRes.cost < 0.60 * curRes.cost) && beatsOnCommonWindow(lag_, 0.60)) {
				if (pendingCount_ > 0 && std::fabs(bestLag - pendingLag_) <= 0.020) {
					++pendingCount_;
					pendingLag_ = 0.5 * (pendingLag_ + bestLag);
				}
				else {
					pendingLag_ = bestLag;
					pendingCount_ = 1;
				}
				jitter_ = (std::max)(jitter_, std::clamp(std::fabs(diff), 0.025, 0.120));
				uncertainty_ = (std::max)(uncertainty_, jitter_);
				if (pendingCount_ >= 2) {
					lag_ = pendingLag_;
					uncertainty_ = std::clamp(std::fabs(diff) * 0.6, 0.015, 0.080);
					jitter_ = std::clamp(std::fabs(diff) * 0.6, 0.015, 0.080);
					jumped_ = true;
					pendingCount_ = 0;
					return true;
				}
			}
			else {
				pendingCount_ = 0;
			}
			return false;
		}

	private:
		SignalRing<Traits> ref_;
		SignalRing<Traits> trk_;
		double lag_ = 0.0;
		double uncertainty_ = 0.012;
		double jitter_ = 0.0;
		double lastEval_ = -INFINITY;
		double pendingLag_ = 0.0;
		int pendingCount_ = 0;
		bool locked_ = false;
		bool jumped_ = false;
	};

}
