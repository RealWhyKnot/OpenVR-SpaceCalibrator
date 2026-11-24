#define _CRT_SECURE_NO_DEPRECATE
#include "Logging.h"
#include <chrono>
#include <cstdarg>
#include <cstdint>

#define WIN32_LEAN_AND_MEAN
#include <io.h>
#include <windows.h>

FILE* LogFile;

namespace {

	constexpr const char* kLogPath = "space_calibrator_driver.log";
	constexpr const char* kOldLogPath = "space_calibrator_driver.old.log";
	constexpr uint64_t kMaxLogBytes = 8ull * 1024 * 1024;
	constexpr ULONGLONG kMaintainIntervalMs = 1000;
	constexpr DWORD kLockTimeoutMs = 250;
	constexpr size_t kLineBytes = 1024;

	SRWLOCK g_lock = SRWLOCK_INIT;
	FILE* g_ownedFile = nullptr;
	ULONGLONG g_lastMaintainMs = 0;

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

	void RotateLogIfLarge()
	{
		WIN32_FILE_ATTRIBUTE_DATA info;
		if (!GetFileAttributesExA(kLogPath, GetFileExInfoStandard, &info)) return;
		const uint64_t size = ((uint64_t)info.nFileSizeHigh << 32) | info.nFileSizeLow;
		if (size > kMaxLogBytes) {
			MoveFileExA(kLogPath, kOldLogPath, MOVEFILE_REPLACE_EXISTING);
		}
	}

	FILE* OpenOwnedLocked()
	{
		FILE* file = fopen(kLogPath, "a");
		g_ownedFile = file;
		return file ? file : stderr;
	}

	bool OwnedFileTooLarge()
	{
		const intptr_t osHandle = _get_osfhandle(_fileno(g_ownedFile));
		if (osHandle == -1) return false;
		LARGE_INTEGER size;
		if (!GetFileSizeEx(reinterpret_cast<HANDLE>(osHandle), &size)) return false;
		return (uint64_t)size.QuadPart > kMaxLogBytes;
	}

	void MaintainLocked()
	{
		const ULONGLONG nowMs = GetTickCount64();
		if (nowMs - g_lastMaintainMs < kMaintainIntervalMs) return;
		g_lastMaintainMs = nowMs;
		if (LogFile == nullptr) return;
		fflush(LogFile);
		if (g_ownedFile != nullptr && LogFile == g_ownedFile && OwnedFileTooLarge()) {
			fclose(g_ownedFile);
			RotateLogIfLarge();
			LogFile = OpenOwnedLocked();
		}
	}

}

void OpenLogFile()
{
	if (!LockFor(kLockTimeoutMs)) return;
	RotateLogIfLarge();
	LogFile = OpenOwnedLocked();
	g_lastMaintainMs = GetTickCount64();
	Unlock();
}

void CloseLogFile()
{
	if (!LockFor(kLockTimeoutMs)) return;
	if (LogFile != nullptr && LogFile != stderr && LogFile != stdout) {
		fclose(LogFile);
	}
	LogFile = stderr;
	g_ownedFile = nullptr;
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

void LogFlush()
{
	if (!LockFor(kLockTimeoutMs)) return;
	if (LogFile != nullptr) fflush(LogFile);
	Unlock();
}

void LogLine(const char* fmt, ...)
{
	const tm now = TimeForLog();
	char line[kLineBytes];
	int prefix = snprintf(line, sizeof line, "[%02d:%02d:%02d] ", now.tm_hour, now.tm_min, now.tm_sec);
	if (prefix < 0) prefix = 0;
	const size_t room = sizeof line - (size_t)prefix - 1;
	va_list args;
	va_start(args, fmt);
	const int body = vsnprintf(line + prefix, room, fmt, args);
	va_end(args);
	size_t length = (size_t)prefix;
	if (body > 0) {
		length += (size_t)body < room ? (size_t)body : room - 1;
	}
	line[length++] = '\n';
	line[length] = '\0';

	if (!LockFor(kLockTimeoutMs)) return;
	FILE* out = LogFile != nullptr ? LogFile : stderr;
	fputs(line, out);
	MaintainLocked();
	Unlock();
}
