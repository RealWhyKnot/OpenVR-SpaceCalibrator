#pragma once

#include <Windows.h>
#include <string>
#include <vector>

struct LegacyInstallInfo
{
	std::vector<std::string> programFilesDirs;
	std::vector<std::string> runtimeDriverDirs;
	std::vector<std::string> registryKeys;
	bool steamAppInstalled = false;
	bool requiresElevation = false;

	bool AnyRemovable() const { return !programFilesDirs.empty() || !runtimeDriverDirs.empty() || !registryKeys.empty(); }
};

enum class LegacyCleanupState
{
	Idle,
	Queued,
	Removed,
	Failed
};

std::string GetRegistryString(const HKEY hKeyGroup, const char* szRegistryKey, const char* szRegistryPropKey) noexcept;
bool GetRegistryDword(const HKEY hKeyGroup, const char* szRegistryKey, const char* szRegistryPropKey, DWORD& out) noexcept;
void CheckLegacyCleanup();
bool IsGithubVersionInstalled();
LegacyCleanupState PollLegacyCleanup();
LegacyInstallInfo DetectLegacyInstalls();
bool QueueLegacyUninstall(const LegacyInstallInfo& info, std::string& error);
