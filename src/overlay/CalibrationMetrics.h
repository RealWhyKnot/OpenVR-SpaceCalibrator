#pragma once

#include "Protocol.h"

#include <cstdint>
#include <deque>
#include <iosfwd>
#include <string>
#include <string_view>
#include <utility>
#include <Eigen/Dense>

namespace Metrics {
	enum class DiagnosticKind
	{
		Lifecycle,
		Handshake,
		Blocker,
		Settings,
		Pairing,
		PairingSummary,
		Count
	};

	bool WriteDiagnosticEvent(DiagnosticKind kind, std::string_view message);
	bool AppendDiagnosticEvent(const std::wstring& folder, const char* utc, std::string_view message);
	extern double TimeSpan, CurrentTime;

	double timestamp();
	void RecordTimestamp();

	template <typename T> class TimeSeries
	{
		std::deque<std::pair<double, T>> Data;

	public:
		const std::deque<std::pair<double, T>>& data() const { return Data; }

		void Push(const T& data)
		{
			Data.push_back(std::make_pair(CurrentTime, data));

			double cutoff = CurrentTime - TimeSpan;
			while (!Data.empty() && (Data.front().first < cutoff || Data.size() > INT_MAX)) {
				Data.pop_front();
			}
		}

		int size() const { return (int)Data.size(); }
		const std::pair<double, T>& operator[](int index) const { return Data[index]; }

		const T& last() const
		{
			static const T fallback{};
			return Data.size() > 0 ? Data.back().second : fallback;
		}

		const double lastTs() const { return Data.size() > 0 ? Data.back().first : 0; }
	};


	extern TimeSeries<Eigen::Vector3d> posOffset_rawComputed;
	extern TimeSeries<Eigen::Vector3d> posOffset_currentCal;
	extern TimeSeries<Eigen::Vector3d> posOffset_lastSample;
	extern TimeSeries<Eigen::Vector3d> posOffset_byRelPose;

	extern TimeSeries<double> error_rawComputed, error_currentCal, error_byRelPose, error_currentCalRelPose;
	extern TimeSeries<double> axisIndependence;
	extern TimeSeries<double> computationTime;
	extern TimeSeries<double> jitterRef, jitterTarget;

	enum class AppliedSolve
	{
		Full,
		Static,
		Lock,
		Filter,
	};

	extern TimeSeries<AppliedSolve> calibrationApplied;

	extern bool enableLogs;
	bool LogsForcedOn();

	inline constexpr uint64_t kLogKeepSeconds = 14ULL * 24ULL * 3600ULL;
	inline constexpr uint64_t kLogKeepBytes = 4ULL * 1024ULL * 1024ULL * 1024ULL;

	inline constexpr uint64_t kCsvSegmentBytes = 12ULL * 1024ULL * 1024ULL;
	inline constexpr uint64_t kReplaySegmentBytes = 64ULL * 1024ULL * 1024ULL;

	struct HeadLockLogDecision
	{
		bool immediate = false;
		bool summary = false;
		uint32_t transitions = 0;
	};

	class HeadLockLog
	{
	public:
		const protocol::HeadLockStatus& Last() const { return last_; }

		HeadLockLogDecision Observe(const protocol::HeadLockStatus& status, double time)
		{
			const auto ordinary = [](uint8_t state) {
				return state == protocol::HeadLockLocked || state == protocol::HeadLockLocking;
			};
			const bool changed = status.state != last_.state || status.reason != last_.reason;
			const bool ordinaryTransition = changed && ordinary(status.state) && ordinary(last_.state);
			if (ordinaryTransition) {
				++transitions_;
				ordinaryPending_ = true;
			}
			const bool flushOrdinary = ordinaryPending_ && time - lastOrdinaryFlush_ >= 1.0;
			const bool holdChanged = changed && (status.state == protocol::HeadLockHolding || last_.state == protocol::HeadLockHolding);
			holdPending_ |= holdChanged || status.holds != last_.holds || status.flyawayRejects != last_.flyawayRejects;
			const bool flushHold = holdPending_ && time - lastHoldFlush_ >= 1.0;
			const bool lifecycle = changed && !holdChanged && (!ordinary(status.state) || !ordinary(last_.state));
			const bool critical =
			    changed &&
			    (status.reason == protocol::HeadLockReasonOutputLimit || status.reason == protocol::HeadLockReasonMountUnverified ||
				 status.reason == protocol::HeadLockReasonOriginUnverified || status.state == protocol::HeadLockExiting);
			const bool immediate = critical || lifecycle || flushOrdinary || status.rebaseGeneration != last_.rebaseGeneration || flushHold;
			const bool summary = ordinary(status.state) && time - lastSummary_ >= 30.0;
			last_ = status;
			if (ordinaryPending_ && immediate) {
				lastOrdinaryFlush_ = time;
				ordinaryPending_ = false;
			}
			if (holdPending_ && immediate) {
				lastHoldFlush_ = time;
				holdPending_ = false;
			}
			const uint32_t count = transitions_;
			if (summary || immediate) {
				lastSummary_ = time;
				transitions_ = 0;
			}
			return {immediate, summary && !immediate, count};
		}

	private:
		protocol::HeadLockStatus last_{};
		double lastSummary_ = -1.0e9;
		double lastHoldFlush_ = -1.0e9;
		double lastOrdinaryFlush_ = -1.0e9;
		uint32_t transitions_ = 0;
		bool holdPending_ = false;
		bool ordinaryPending_ = false;
	};

	void ResetHeadLockStatus();
	void AppendHeadLockTelemetry(std::string& line);
	void NoteHeadLockStatus(const protocol::HeadLockStatus& status, double time);
	void NoteCalibrationGenerations(uint64_t applied, long long shadow, bool frozen, uint8_t pairState);

	void PruneLogs(const std::wstring& folder, const wchar_t* prefix, uint64_t maxAgeSeconds, uint64_t maxBytes);
	bool OpenLogStream(const wchar_t* prefix, std::ofstream& out);
	void WriteLogAnnotation(const char* s);
	void WriteLogEntry();
}
