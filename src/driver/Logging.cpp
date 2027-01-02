#define _CRT_SECURE_NO_DEPRECATE
#include "Logging.h"

#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdint>

#define WIN32_LEAN_AND_MEAN
#include <io.h>
#include <share.h>
#include <windows.h>

FILE* LogFile;

namespace {

	constexpr const char* kLogPath = "space_calibrator_driver.log";
	constexpr const char* kOldLogPath = "space_calibrator_driver.old.log";
	constexpr uint64_t kMaxLogBytes = 8ull * 1024 * 1024;
	constexpr ULONGLONG kRetryIntervalMs = 1000;
	constexpr ULONGLONG kDiagnosticFlushIntervalMs = 1000;
	constexpr DWORD kLockTimeoutMs = 250;
	constexpr size_t kLineBytes = 1024;

	SRWLOCK g_lock = SRWLOCK_INIT;
	FILE* g_ownedFile = nullptr;
	bool g_logRequested = false;
	bool g_rotationPending = false;
	uint64_t g_ownedBytes = 0;
	ULONGLONG g_retryAfterMs = 0;
	ULONGLONG g_lastFlushMs = 0;
	uint64_t g_fallbackLines = 0;

	bool LockFor(DWORD timeoutMs)
	{
		if (TryAcquireSRWLockExclusive(&g_lock)) return true;
		const ULONGLONG deadline = GetTickCount64() + timeoutMs;
		do {
			Sleep(1);
			if (TryAcquireSRWLockExclusive(&g_lock)) return true;
		} while (GetTickCount64() < deadline);
		return false;
	}

	void Unlock()
	{
		ReleaseSRWLockExclusive(&g_lock);
	}

	void DeferRetry(ULONGLONG now, const char* action, unsigned long error)
	{
		g_retryAfterMs = now + kRetryIntervalMs;
		char warning[256];
		snprintf(warning, sizeof warning, "[logging] Could not %s %s (error %lu). Using stderr until the log is writable.\n", action,
		         kLogPath, error);
		fputs(warning, stderr);
		OutputDebugStringA(warning);
	}

	bool CloseOwnedLocked(ULONGLONG now)
	{
		if (!g_ownedFile) return true;
		const int status = fclose(g_ownedFile);
		g_ownedFile = nullptr;
		if (status == 0) return true;
		DeferRetry(now, "close", (unsigned long)errno);
		return false;
	}

	bool OpenOwnedLocked(ULONGLONG now)
	{
		g_ownedFile = _fsopen(kLogPath, "ab", _SH_DENYNO);
		if (!g_ownedFile) {
			DeferRetry(now, "open", (unsigned long)errno);
			return false;
		}
		const auto size = _filelengthi64(_fileno(g_ownedFile));
		if (size < 0) {
			const int error = errno;
			CloseOwnedLocked(now);
			DeferRetry(now, "read the size of", (unsigned long)error);
			return false;
		}
		g_ownedBytes = (uint64_t)size;
		g_lastFlushMs = now;
		return true;
	}

	void PrepareOwnedLocked(ULONGLONG now)
	{
		if (now < g_retryAfterMs) return;
		if (!g_ownedFile && !g_rotationPending && !OpenOwnedLocked(now)) return;
		if (g_ownedBytes > kMaxLogBytes || g_rotationPending) {
			if (!CloseOwnedLocked(now)) return;
			g_rotationPending = true;
			if (!MoveFileExA(kLogPath, kOldLogPath, MOVEFILE_REPLACE_EXISTING)) {
				const DWORD error = GetLastError();
				if (error != ERROR_FILE_NOT_FOUND) {
					DeferRetry(now, "rotate", error);
					return;
				}
			}
			g_rotationPending = false;
			g_ownedBytes = 0;
			if (!OpenOwnedLocked(now)) return;
		}

		if (g_fallbackLines != 0) {
			char notice[128];
			snprintf(notice, sizeof notice, "[logging] Driver log reopened after %llu line(s) went to stderr.\n",
			         (unsigned long long)g_fallbackLines);
			fputs(notice, stderr);
			OutputDebugStringA(notice);
			g_fallbackLines = 0;
		}
	}

	void FlushOwnedLocked(ULONGLONG now)
	{
		if (!g_ownedFile) return;
		g_lastFlushMs = now;
		if (fflush(g_ownedFile) == 0) return;
		const int error = errno;
		CloseOwnedLocked(now);
		DeferRetry(now, "flush", (unsigned long)error);
	}

	void WriteOwnedLocked(const char* line, size_t length, ULONGLONG now, bool flush)
	{
		if (!g_ownedFile || g_ownedBytes > kMaxLogBytes) PrepareOwnedLocked(now);
		if (g_ownedFile && g_ownedBytes <= kMaxLogBytes) {
			if (fwrite(line, 1, length, g_ownedFile) == length) {
				g_ownedBytes += length;
				if (flush || now - g_lastFlushMs >= kDiagnosticFlushIntervalMs) FlushOwnedLocked(now);
				if (g_ownedBytes > kMaxLogBytes) PrepareOwnedLocked(now);
				return;
			}
			const int error = errno;
			CloseOwnedLocked(now);
			DeferRetry(now, "write", (unsigned long)error);
		}
		++g_fallbackLines;
		fputs(line, stderr);
	}

}

void OpenLogFile()
{
	if (!LockFor(kLockTimeoutMs)) return;
	const ULONGLONG now = GetTickCount64();
	if (!g_logRequested) {
		g_logRequested = true;
		g_retryAfterMs = 0;
	}
	LogFile = nullptr;
	if (CloseOwnedLocked(now)) PrepareOwnedLocked(now);
	Unlock();
}

void CloseLogFile()
{
	if (!LockFor(kLockTimeoutMs)) return;
	CloseOwnedLocked(GetTickCount64());
	g_logRequested = false;
	g_rotationPending = false;
	g_fallbackLines = 0;
	LogFile = stderr;
	Unlock();
}

void OpenOwnedLogFileIfDefault()
{
	if (!LockFor(kLockTimeoutMs)) return;
	if (LogFile == nullptr) {
		const ULONGLONG now = GetTickCount64();
		if (!g_logRequested) {
			g_logRequested = true;
			g_retryAfterMs = 0;
		}
		if (!g_ownedFile) PrepareOwnedLocked(now);
	}
	Unlock();
}

void CloseOwnedLogFileIfOpen()
{
	if (!LockFor(kLockTimeoutMs)) return;
	if (LogFile == nullptr && g_logRequested) {
		CloseOwnedLocked(GetTickCount64());
		g_logRequested = false;
		g_rotationPending = false;
		g_fallbackLines = 0;
	}
	Unlock();
}

tm TimeForLog()
{
	const auto now = std::chrono::system_clock::now();
	const auto nowTime = std::chrono::system_clock::to_time_t(now);
	tm value{};
	if (localtime_s(&value, &nowTime) != 0) {
		value = tm{};
	}
	return value;
}

bool DriverVerboseLoggingEnabled()
{
	char value[2]{};
	return GetEnvironmentVariableA("SPACECAL_DRIVER_VERBOSE", value, sizeof value) == 1 && value[0] == '1';
}

void LogFlush()
{
	if (!LockFor(kLockTimeoutMs)) return;
	const ULONGLONG now = GetTickCount64();
	if (LogFile != nullptr) {
		fflush(LogFile);
		g_lastFlushMs = now;
	}
	else if (g_logRequested) {
		if (!g_ownedFile) PrepareOwnedLocked(now);
		FlushOwnedLocked(now);
	}
	Unlock();
}

static void WriteLogLine(bool flush, const char* fmt, va_list args)
{
	const auto nowPoint = std::chrono::system_clock::now();
	const auto nowSec = std::chrono::time_point_cast<std::chrono::seconds>(nowPoint);
	const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(nowPoint - nowSec).count();
	const auto nowTime = std::chrono::system_clock::to_time_t(nowSec);
	tm now{};
	if (localtime_s(&now, &nowTime) != 0) {
		now = tm{};
	}
	char line[kLineBytes];
	const int prefix = snprintf(line, sizeof line, "[%02d:%02d:%02d.%03lld] %04d-%02d-%02d ", now.tm_hour, now.tm_min, now.tm_sec,
	                            (long long)ms, now.tm_year + 1900, now.tm_mon + 1, now.tm_mday);
	if (prefix < 0 || (size_t)prefix >= sizeof line - 2) return;
	const size_t room = sizeof line - (size_t)prefix - 1;
	const int body = vsnprintf(line + prefix, room, fmt, args);
	size_t length = (size_t)prefix;
	if (body > 0) {
		length += (size_t)body < room ? (size_t)body : room - 1;
	}
	line[length++] = '\n';
	line[length] = '\0';

	if (!LockFor(kLockTimeoutMs)) return;
	const ULONGLONG tick = GetTickCount64();
	if (LogFile != nullptr || !g_logRequested) {
		FILE* out = LogFile ? LogFile : stderr;
		fputs(line, out);
		if (flush || tick - g_lastFlushMs >= kDiagnosticFlushIntervalMs) {
			fflush(out);
			g_lastFlushMs = tick;
		}
	}
	else {
		WriteOwnedLocked(line, length, tick, flush);
	}
	Unlock();
}

void LogLine(const char* fmt, ...)
{
	va_list args;
	va_start(args, fmt);
	WriteLogLine(true, fmt, args);
	va_end(args);
}

void LogDiagnosticLine(const char* fmt, ...)
{
	va_list args;
	va_start(args, fmt);
	WriteLogLine(false, fmt, args);
	va_end(args);
}
