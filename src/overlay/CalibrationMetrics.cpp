#include "stdafx.h"
#include "CalibrationMetrics.h"
#include "HeadLockController.h"
#include "Version.h"
#include <shlobj_core.h>
#include <algorithm>
#include <array>
#include <cstring>
#include <cwchar>
#include <fstream>
#include <vector>

namespace Metrics {
	double TimeSpan = 30, CurrentTime = 0;

	TimeSeries<Eigen::Vector3d> posOffset_rawComputed;
	TimeSeries<Eigen::Vector3d> posOffset_currentCal;
	TimeSeries<Eigen::Vector3d> posOffset_lastSample;
	TimeSeries<Eigen::Vector3d> posOffset_byRelPose;

	TimeSeries<double> error_rawComputed, error_currentCal, error_byRelPose, error_currentCalRelPose;
	TimeSeries<double> axisIndependence;
	TimeSeries<double> computationTime;
	TimeSeries<double> jitterRef, jitterTarget;

	TimeSeries<AppliedSolve> calibrationApplied;

	double timestamp()
	{
		static const double frequency = [] {
			LARGE_INTEGER freq;
			QueryPerformanceFrequency(&freq);
			return static_cast<double>(freq.QuadPart);
		}();
		static long long ts_start = ~0LL;

		LARGE_INTEGER ts;
		QueryPerformanceCounter(&ts);

		if (ts_start == ~0LL) ts_start = ts.QuadPart;

		ts.QuadPart -= ts_start;

		return ts.QuadPart / frequency;
	}

	void RecordTimestamp()
	{
		CurrentTime = timestamp();
	}

	bool LogsForcedOn()
	{
		return std::strcmp(SPACECAL_CHANNEL, "dev") == 0;
	}

	bool enableLogs = LogsForcedOn();

	static std::ofstream logFile;
	static bool logFileIsOpen = false;
	static bool failedToOpenLogFile = false;
	static double lastFlush = 0.0;
	static HeadLockLog headLockLog;
	static bool haveHeadLockStatus = false;
	static uint64_t appliedGeneration = 0;
	static long long shadowGeneration = 0;
	static bool calibrationFrozen = false;
	static uint8_t pairStatus = 0;

	struct CsvField
	{
		const char* name;
		void (*writer)(std::ofstream& s);
	};

#define TS_FIELD(n) {#n, [](auto& s) { s << n.last(); }}

#define TS_CURRENT_FIELD(n)                                                                                                                \
	{#n, [](auto& s) {                                                                                                                     \
		 if (n.lastTs() == CurrentTime) s << n.last();                                                                                     \
	 }}

#define TS_VECTOR_FIELD(n)                                                                                                                 \
	{#n ".x", [](auto& s) { s << n.last()(0); }}, {#n ".y", [](auto& s) { s << n.last()(1); }},                                            \
	{                                                                                                                                      \
		#n ".z", [](auto& s) {                                                                                                             \
			s << n.last()(2);                                                                                                              \
		}                                                                                                                                  \
	}

	static const char* const headLockCsvHeader =
	    "headLockState,headLockReason,headLockInnovationMm,headLockInnovationDeg,headLockDriftMm,headLockDriftDeg,"
	    "headLockRebaseMm,headLockRebaseDeg,headLockRebaseGeneration,headLockHolds,headLockQuarantines,appliedGeneration,shadowGeneration,"
	    "calibrationFrozen,pairState";

	static const CsvField fields[] = {{"Timestamp", [](auto& s) { s << CurrentTime; }},

	                                  TS_VECTOR_FIELD(posOffset_rawComputed),
	                                  TS_VECTOR_FIELD(posOffset_currentCal),
	                                  TS_VECTOR_FIELD(posOffset_lastSample),
	                                  TS_VECTOR_FIELD(posOffset_byRelPose),

	                                  TS_CURRENT_FIELD(error_rawComputed),
	                                  TS_FIELD(error_currentCal),
	                                  TS_FIELD(error_byRelPose),
	                                  TS_FIELD(error_currentCalRelPose),
	                                  TS_FIELD(axisIndependence),
	                                  TS_FIELD(computationTime),
	                                  TS_FIELD(jitterRef),
	                                  TS_FIELD(jitterTarget),

	                                  {"calibrationApplied", [](auto& s) {
		                                   if (calibrationApplied.lastTs() == CurrentTime) {
			                                   switch (calibrationApplied.last()) {
				                                   case AppliedSolve::Full: s << "FULL"; break;
				                                   case AppliedSolve::Static: s << "STATIC"; break;
				                                   case AppliedSolve::Lock: s << "LOCK"; break;
				                                   case AppliedSolve::Filter: s << "FILTER"; break;
			                                   }
		                                   }
	                                   }}};


	void PruneLogs(const std::wstring& folder, const wchar_t* prefix, uint64_t maxAgeSeconds, uint64_t maxBytes)
	{
		struct Entry
		{
			std::wstring name;
			uint64_t written = 0;
			uint64_t bytes = 0;
		};
		std::vector<Entry> entries;

		const std::wstring searchPath = folder + L"\\" + prefix + L".*.txt";
		WIN32_FIND_DATAW found;
		HANDLE handle = FindFirstFileW(searchPath.c_str(), &found);
		if (handle == INVALID_HANDLE_VALUE) return;
		do {
			ULARGE_INTEGER written, bytes;
			written.HighPart = found.ftLastWriteTime.dwHighDateTime;
			written.LowPart = found.ftLastWriteTime.dwLowDateTime;
			bytes.HighPart = found.nFileSizeHigh;
			bytes.LowPart = found.nFileSizeLow;
			entries.push_back({found.cFileName, written.QuadPart, bytes.QuadPart});
		} while (FindNextFileW(handle, &found));
		FindClose(handle);

		FILETIME nowFile;
		GetSystemTimeAsFileTime(&nowFile);
		ULARGE_INTEGER now;
		now.HighPart = nowFile.dwHighDateTime;
		now.LowPart = nowFile.dwLowDateTime;
		const uint64_t maxAgeTicks = maxAgeSeconds * 10ULL * 1000ULL * 1000ULL;
		const uint64_t oldest = now.QuadPart > maxAgeTicks ? now.QuadPart - maxAgeTicks : 0;

		std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) { return a.written > b.written; });

		uint64_t kept = 0;
		for (const Entry& entry : entries) {
			if (entry.written >= oldest && kept + entry.bytes <= maxBytes) {
				kept += entry.bytes;
				continue;
			}
			const std::wstring filePath = folder + L"\\" + entry.name;
			DeleteFileW(filePath.c_str());
		}
	}

	static std::wstring LogFolder()
	{
		PWSTR RootPath = nullptr;
		if (S_OK != SHGetKnownFolderPath(FOLDERID_LocalAppDataLow, 0, nullptr, &RootPath)) {
			CoTaskMemFree(RootPath);
			return {};
		}

		std::wstring path(RootPath);
		CoTaskMemFree(RootPath);

		path += LR"(\SpaceCalibrator)";
		if (CreateDirectoryW(path.c_str(), 0) == 0 && GetLastError() != ERROR_ALREADY_EXISTS) {
			return {};
		}

		path += LR"(\Logs)";
		if (CreateDirectoryW(path.c_str(), 0) == 0 && GetLastError() != ERROR_ALREADY_EXISTS) {
			return {};
		}

		return path;
	}

	bool AppendDiagnosticEvent(const std::wstring& folder, const char* utc, std::string_view message)
	{
		constexpr uint64_t maxBytes = 64 * 1024;
		const auto path = folder + L"\\spacecal_events.log";
		const auto old = folder + L"\\spacecal_events.old.log";
		std::string line(utc);
		line += ' ';
		for (const char c : message.substr(0, 480))
			line += c == '\r' || c == '\n' ? ' ' : c;
		line += '\n';

		WIN32_FILE_ATTRIBUTE_DATA info{};
		if (GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &info)) {
			const uint64_t size = (static_cast<uint64_t>(info.nFileSizeHigh) << 32) | info.nFileSizeLow;
			if (size + line.size() > maxBytes && !MoveFileExW(path.c_str(), old.c_str(), MOVEFILE_REPLACE_EXISTING)) return false;
		}
		std::ofstream out(path, std::ios::binary | std::ios::app);
		out.write(line.data(), static_cast<std::streamsize>(line.size()));
		out.close();
		return out.good();
	}

	bool WriteDiagnosticEvent(DiagnosticKind kind, std::string_view message)
	{
		struct Channel
		{
			std::string last;
			ULONGLONG nextWrite = 0;
		};
		static std::array<Channel, static_cast<size_t>(DiagnosticKind::Count)> channels;
		auto& channel = channels[static_cast<size_t>(kind)];
		if (message.empty()) {
			channel.last.clear();
			return false;
		}
		const ULONGLONG now = GetTickCount64();
		if (kind != DiagnosticKind::Lifecycle && (message == channel.last || now < channel.nextWrite)) return false;
		channel.nextWrite = now + 1000;
		static const std::wstring folder = LogFolder();
		if (folder.empty()) return false;
		SYSTEMTIME utc{};
		GetSystemTime(&utc);
		char time[32];
		snprintf(time, sizeof time, "%04u-%02u-%02uT%02u:%02u:%02u.%03uZ", utc.wYear, utc.wMonth, utc.wDay, utc.wHour, utc.wMinute,
		         utc.wSecond, utc.wMilliseconds);
		if (!AppendDiagnosticEvent(folder, time, message)) return false;
		channel.last.assign(message);
		return true;
	}

	bool OpenLogStream(const wchar_t* prefix, std::ofstream& out)
	{
		std::wstring path = LogFolder();
		if (path.empty()) return false;
		const uint64_t segment = std::wcscmp(prefix, L"spacecal_replay") == 0 ? kReplaySegmentBytes : kCsvSegmentBytes;
		PruneLogs(path, prefix, kLogKeepSeconds, kLogKeepBytes - segment);

		SYSTEMTIME now{};
		GetSystemTime(&now);

		static uint32_t segmentId = 0;
		wchar_t stamp[96];
		swprintf_s(stamp, L"%04u-%02u-%02uT%02u-%02u-%02u.%03u-%lu-%u.txt", (unsigned)now.wYear, (unsigned)now.wMonth, (unsigned)now.wDay,
		           (unsigned)now.wHour, (unsigned)now.wMinute, (unsigned)now.wSecond, (unsigned)now.wMilliseconds, GetCurrentProcessId(),
		           ++segmentId);

		path += L'\\';
		path += prefix;
		path += L'.';
		path += stamp;

		out.clear();
		out.open(path, std::ios::binary);
		return !out.fail();
	}

	static bool OpenLogFile()
	{
		if (!OpenLogStream(L"spacecal_log", logFile)) {
			return false;
		}

		for (int i = 0; i < sizeof fields / sizeof fields[0]; i++) {
			if (i > 0) logFile << ",";
			logFile << fields[i].name;
		}
		logFile << ',' << headLockCsvHeader << '\n';

		logFileIsOpen = true;

		return true;
	}

	static bool CheckLogOpen()
	{
		if (!enableLogs) {
			if (logFileIsOpen) {
				logFile.close();
			}
			logFileIsOpen = false;
			failedToOpenLogFile = false;

			return false;
		}

		if (failedToOpenLogFile) return false;
		if (logFileIsOpen && logFile.tellp() >= static_cast<std::streamoff>(kCsvSegmentBytes)) {
			logFile.close();
			logFileIsOpen = false;
		}
		if (!logFileIsOpen && !OpenLogFile()) {
			failedToOpenLogFile = true;
			return false;
		}
		return true;
	}

	void WriteLogAnnotation(const char* s)
	{
		if (!CheckLogOpen()) return;

		logFile << "# [" << timestamp() << "] " << s << "\n";
		logFile.flush();
	}

	static void WriteLogRow(double time, const char* annotation = nullptr)
	{
		if (!CheckLogOpen()) return;
		if (annotation) {
			logFile << "# [" << time << "] " << annotation << "\n";
			logFile << time;
			for (size_t i = 1; i < std::size(fields); ++i)
				logFile << ',';
		}
		else {
			for (size_t i = 0; i < std::size(fields); ++i) {
				if (i > 0) logFile << ',';
				fields[i].writer(logFile);
			}
		}
		const auto& s = headLockLog.Last();
		logFile << ',' << int(s.state) << ',' << int(s.reason) << ',' << s.innovationMm << ',' << s.innovationDeg << ',' << s.deltaMm << ','
		        << s.deltaDeg << ',' << s.rebaseMm << ',' << s.rebaseDeg << ',' << s.rebaseGeneration << ',' << s.holds << ','
		        << s.flyawayRejects << ',' << appliedGeneration << ',' << shadowGeneration << ',' << calibrationFrozen << ','
		        << int(pairStatus) << '\n';
		const double now = timestamp();
		if (annotation || now - lastFlush >= 1.0) {
			logFile.flush();
			lastFlush = now;
		}
	}

	void WriteLogEntry()
	{
		WriteLogRow(CurrentTime);
	}

	void NoteCalibrationGenerations(uint64_t applied, long long shadow, bool frozen, uint8_t pairState)
	{
		appliedGeneration = applied;
		shadowGeneration = shadow;
		calibrationFrozen = frozen;
		pairStatus = pairState;
	}

	void ResetHeadLockStatus()
	{
		headLockLog = {};
		haveHeadLockStatus = false;
	}

	void AppendHeadLockTelemetry(std::string& line)
	{
		if (!haveHeadLockStatus) return;
		const auto& status = headLockLog.Last();
		char buf[192];
		snprintf(buf, sizeof buf, " inn=%.1fmm/%.2fdeg delta=%.1fmm/%.2fdeg rebase=%.1fmm/%.2fdeg age=%.0fms holds=%u", status.innovationMm,
		         status.innovationDeg, status.deltaMm, status.deltaDeg, status.rebaseMm, status.rebaseDeg, status.trackerAgeMs,
		         status.holds);
		line += buf;
	}

	void NoteHeadLockStatus(const protocol::HeadLockStatus& status, double time)
	{
		const bool rebased = haveHeadLockStatus && status.rebaseGeneration != headLockLog.Last().rebaseGeneration;
		const auto decision = headLockLog.Observe(status, time);
		haveHeadLockStatus = true;
		if (!decision.immediate && !decision.summary) return;
		if (decision.immediate) {
			std::string event = std::string("Head-Lock driver ") + spacecal::HeadLockDriverStateName(status.state) + " (" +
			                    spacecal::HeadLockHoldReasonName(status.reason) + ")";
			AppendHeadLockTelemetry(event);
			WriteDiagnosticEvent(DiagnosticKind::Lifecycle, event);
		}
		char line[384];
		snprintf(line, sizeof line,
		         "Head-Lock %s%s (%s), inn %.1f mm / %.2f deg, delta %.1f mm / %.2f deg, rebase %.1f mm / %.2f deg, age %.0f ms, "
		         "%u absorbed jumps, %u transitions, %u holds, %u tracker quarantines",
		         rebased ? "origin rebase, " : "", spacecal::HeadLockDriverStateName(status.state),
		         spacecal::HeadLockHoldReasonName(status.reason), status.innovationMm, status.innovationDeg, status.deltaMm,
		         status.deltaDeg, status.rebaseMm, status.rebaseDeg, status.trackerAgeMs, status.absorbedJumps, decision.transitions,
		         status.holds, status.flyawayRejects);
		WriteLogRow(timestamp(), line);
	}
}
