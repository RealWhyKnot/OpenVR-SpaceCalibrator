#pragma once

#include "PoseHealth.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

namespace spacecal {

	inline constexpr double kPairingSummarySeconds = 1.0;

	struct PairingCounts
	{
		std::array<uint32_t, static_cast<size_t>(PairRejection::Count)> rejected{};
		uint32_t accepted = 0, gap = 0, waiting = 0;

		void Add(PairAvailability availability, PairRejection rejection)
		{
			switch (availability) {
				case PairAvailability::Fresh: ++accepted; break;
				case PairAvailability::Gap: ++gap; break;
				case PairAvailability::Waiting: ++waiting; break;
				case PairAvailability::Skewed:
					if (rejection > PairRejection::None && rejection < PairRejection::Count) ++rejected[static_cast<size_t>(rejection)];
					break;
			}
		}

		uint32_t RejectedTotal() const
		{
			uint32_t total = 0;
			for (const uint32_t count : rejected)
				total += count;
			return total;
		}

		bool Empty() const { return accepted == 0 && gap == 0 && waiting == 0 && RejectedTotal() == 0; }

		std::string Describe() const
		{
			const auto count = [this](PairRejection rejection) {
				return rejected[static_cast<size_t>(rejection)];
			};
			char line[256];
			snprintf(line, sizeof line, "accepted %u, %s %u, %s %u, %s %u, %s %u, gap %u, waiting %u", accepted,
			         PairRejectionName(PairRejection::NoReference), count(PairRejection::NoReference),
			         PairRejectionName(PairRejection::ReferenceStale), count(PairRejection::ReferenceStale),
			         PairRejectionName(PairRejection::TargetStale), count(PairRejection::TargetStale),
			         PairRejectionName(PairRejection::PairDelta), count(PairRejection::PairDelta), gap, waiting);
			return line;
		}
	};

	inline double PoseCallbackTime(double effectiveTime, double poseTimeOffset)
	{
		return effectiveTime - (std::isfinite(poseTimeOffset) ? poseTimeOffset : 0.0);
	}

	inline std::string DescribePairSide(const char* role, std::string_view serial, double now, double effectiveTime, double poseTimeOffset)
	{
		char text[200];
		const int serialLength = static_cast<int>(std::min<size_t>(serial.size(), 64));
		if (!std::isfinite(effectiveTime)) {
			snprintf(text, sizeof text, "%s %.*s no pose", role, serialLength, serial.data());
			return text;
		}
		snprintf(text, sizeof text, "%s %.*s callback %.4f s offset %.1f ms effective %.4f s age %.1f ms", role, serialLength,
		         serial.data(), PoseCallbackTime(effectiveTime, poseTimeOffset), poseTimeOffset * 1000.0, effectiveTime,
		         (now - effectiveTime) * 1000.0);
		return text;
	}

	inline std::string DescribePairTiming(const PairTiming& timing, std::string_view referenceSerial, std::string_view targetSerial)
	{
		std::string line = "Pair gate: ";
		line += PairRejectionName(timing.rejection);
		line += ". ";
		line += DescribePairSide("reference", referenceSerial, timing.now, timing.referenceTime, timing.referenceOffset);
		line += "; ";
		line += DescribePairSide("target", targetSerial, timing.now, timing.targetTime, timing.targetOffset);
		char tail[96];
		snprintf(tail, sizeof tail, "; delta %.1f ms (limits %.0f ms pair, %.0f ms age)",
		         (timing.referenceTime - timing.targetTime) * 1000.0, headlock::kPairSkewSeconds * 1000.0,
		         headlock::kPairAgeSeconds * 1000.0);
		line += tail;
		return line;
	}

	class SteadyPairing
	{
	public:
		bool Note(double now, PairAvailability availability, const PairTiming& timing)
		{
			if (!std::isfinite(windowStart_)) windowStart_ = lastFresh_ = now;
			if (availability == PairAvailability::Gap && inGap_) return false;
			if (availability == PairAvailability::Gap) inGap_ = true;
			if (availability == PairAvailability::Fresh) {
				lastFresh_ = now;
				inGap_ = false;
			}
			window_.Add(availability, timing.rejection);
			if (availability != PairAvailability::Skewed) return false;
			if (std::isfinite(timing.referenceTime) && std::isfinite(timing.targetTime))
				worstSkewMs_ = (std::max)(worstSkewMs_, std::fabs(timing.referenceTime - timing.targetTime) * 1000.0);
			if (loggedSkew_) return false;
			loggedSkew_ = true;
			return true;
		}

		bool Stalled(double now) const { return now - lastFresh_ >= 5.0; }

		std::string Summary(double now)
		{
			const double elapsed = now - windowStart_;
			if (!std::isfinite(elapsed) || elapsed < 60.0) return {};
			std::string summary;
			const auto skewed = window_.RejectedTotal();
			if (skewed || window_.gap) {
				char line[220];
				snprintf(line, sizeof line, "Pose pairs over %.0f s, %u fresh, %u gap%s, %u skewed", elapsed, window_.accepted, window_.gap,
				         window_.gap == 1 ? "" : "s", skewed);
				summary = line;
				if (skewed) {
					const auto count = [&](PairRejection reason) {
						return window_.rejected[static_cast<size_t>(reason)];
					};
					snprintf(line, sizeof line, " (%u over %.0f ms, %u no reference, %u stale reference, %u stale target), worst %.1f ms",
					         count(PairRejection::PairDelta), headlock::kPairSkewSeconds * 1000.0, count(PairRejection::NoReference),
					         count(PairRejection::ReferenceStale), count(PairRejection::TargetStale), worstSkewMs_);
					summary += line;
				}
			}
			window_ = {};
			worstSkewMs_ = 0.0;
			windowStart_ = now;
			return summary;
		}

	private:
		PairingCounts window_;
		double windowStart_ = NAN, lastFresh_ = NAN, worstSkewMs_ = 0.0;
		bool loggedSkew_ = false, inGap_ = false;
	};

	class PairingDiagnostics
	{
	public:
		void Begin() { *this = {}; }

		template <typename Write>
		void Note(double now, PairAvailability availability, const PairTiming& timing, std::string_view referenceSerial,
		          std::string_view targetSerial, Write&& write)
		{
			if (!std::isfinite(windowStart_)) windowStart_ = now;
			window_.Add(availability, timing.rejection);
			attempt_.Add(availability, timing.rejection);
			if (std::isfinite(timing.referenceTime) && std::isfinite(timing.targetTime))
				deltasMs_.push_back((timing.referenceTime - timing.targetTime) * 1000.0);
			if (std::isfinite(timing.referenceOffset)) referenceOffset_ = timing.referenceOffset;
			if (std::isfinite(timing.targetOffset)) targetOffset_ = timing.targetOffset;
			if (availability != PairAvailability::Fresh && availability != PairAvailability::Skewed) return;
			const PairRejection state = availability == PairAvailability::Fresh ? PairRejection::None : timing.rejection;
			if (state == logged_) return;
			if (write(std::string_view(DescribePairTiming(timing, referenceSerial, targetSerial)))) logged_ = state;
		}

		template <typename Write> void Summarize(double now, Write&& write)
		{
			if (!std::isfinite(windowStart_) || now - windowStart_ < kPairingSummarySeconds) return;
			if (!window_.Empty()) write(std::string_view(SummaryLine(now - windowStart_)));
			window_ = {};
			deltasMs_.clear();
			windowStart_ = now;
		}

		PairRejection DominantRejection() const
		{
			if (attempt_.RejectedTotal() <= attempt_.accepted) return PairRejection::None;
			const auto most = std::max_element(attempt_.rejected.begin(), attempt_.rejected.end());
			return static_cast<PairRejection>(most - attempt_.rejected.begin());
		}

		std::string AttemptLine() const { return "Pair totals this attempt: " + attempt_.Describe(); }

		const PairingCounts& Attempt() const { return attempt_; }

	private:
		std::string SummaryLine(double seconds) const
		{
			std::string line;
			char head[48];
			snprintf(head, sizeof head, "Pair summary over %.1f s: ", seconds);
			line += head;
			line += window_.Describe();
			char tail[192];
			if (deltasMs_.empty()) {
				snprintf(tail, sizeof tail, "; delta ms none");
			}
			else {
				std::vector<double> sorted = deltasMs_;
				std::sort(sorted.begin(), sorted.end());
				snprintf(tail, sizeof tail, "; delta ms min %.1f median %.1f max %.1f (n %zu)", sorted.front(), sorted[sorted.size() / 2],
				         sorted.back(), sorted.size());
			}
			line += tail;
			snprintf(tail, sizeof tail, "; offset ms reference %.1f target %.1f", referenceOffset_ * 1000.0, targetOffset_ * 1000.0);
			line += tail;
			return line;
		}

		PairingCounts window_, attempt_;
		std::vector<double> deltasMs_;
		double windowStart_ = NAN, referenceOffset_ = NAN, targetOffset_ = NAN;
		PairRejection logged_ = PairRejection::None;
	};

}
