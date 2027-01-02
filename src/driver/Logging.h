#pragma once

#include <cstdio>
#include <ctime>

extern FILE* LogFile;

void OpenLogFile();
void CloseLogFile();
void OpenOwnedLogFileIfDefault();
void CloseOwnedLogFileIfOpen();
tm TimeForLog();
void LogFlush();
void LogLine(const char* fmt, ...);
void LogDiagnosticLine(const char* fmt, ...);
bool DriverVerboseLoggingEnabled();

#ifndef LOG
#define LOG(...)                                                                                                                           \
	do {                                                                                                                                   \
		LogLine(__VA_ARGS__);                                                                                                              \
	} while (0)
#endif

#define TRACE(...)                                                                                                                         \
	{                                                                                                                                      \
	}

#ifndef TRACE
#define TRACE LOG
#endif
