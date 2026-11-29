#include "stdafx.h"
#include "LegacyInstall.h"
#include "UninstallHelperScript.h"

#include <openvr.h>
#include <shellapi.h>
#include <shlobj.h>
#include <sddl.h>
#include <wincrypt.h>

#include <algorithm>
#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;

static bool s_showLegacyPrompt = false;
static HANDLE s_cleanup = nullptr;
static LegacyCleanupState s_cleanupState = LegacyCleanupState::Idle;

static std::string Utf8(const std::wstring& wide)
{
	if (wide.empty()) return {};
	const int size = WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), nullptr, 0, nullptr, nullptr);
	if (size <= 0) return {};
	std::string narrow(static_cast<size_t>(size), '\0');
	WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), narrow.data(), size, nullptr, nullptr);
	return narrow;
}

static fs::path KnownFolder(REFKNOWNFOLDERID folder)
{
	PWSTR raw = nullptr;
	if (FAILED(SHGetKnownFolderPath(folder, 0, nullptr, &raw))) return {};
	const fs::path path(raw);
	CoTaskMemFree(raw);
	return path;
}

static fs::path CleanupMarker()
{
	const auto local = KnownFolder(FOLDERID_LocalAppData);
	return local.empty() ? fs::path{} : local / L"SpaceCalibrator" / L"cleanup-pending";
}

static bool KeyExists(HKEY hive, const char* name)
{
	HKEY key;
	if (RegOpenKeyExA(hive, name, 0, KEY_QUERY_VALUE | KEY_WOW64_64KEY, &key) != ERROR_SUCCESS) return false;
	RegCloseKey(key);
	return true;
}

static std::string CurrentUserRegistryRoot()
{
	HANDLE token;
	if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token)) return {};
	DWORD size = 0;
	GetTokenInformation(token, TokenUser, nullptr, 0, &size);
	std::vector<unsigned char> data(size);
	const bool read = GetTokenInformation(token, TokenUser, data.data(), size, &size) != FALSE;
	CloseHandle(token);
	if (!read) return {};
	LPSTR sid = nullptr;
	if (!ConvertSidToStringSidA(reinterpret_cast<const TOKEN_USER*>(data.data())->User.Sid, &sid)) return {};
	const std::string path = std::string("Registry::HKEY_USERS\\") + sid;
	LocalFree(sid);
	return path;
}

static bool IsWithin(const fs::path& path, const fs::path& directory)
{
	std::error_code error;
	auto resolved = fs::weakly_canonical(path, error);
	if (error) return true;
	const auto parent = fs::weakly_canonical(directory, error);
	if (error) return true;
	auto part = resolved.begin();
	for (const auto& expected : parent) {
		if (part == resolved.end() || _wcsicmp(part->c_str(), expected.c_str()) != 0) return false;
		++part;
	}
	return true;
}

std::string GetRegistryString(const HKEY hKeyGroup, const char* szRegistryKey, const char* szRegistryPropKey) noexcept
{
	DWORD dwType = REG_SZ;
	HKEY hKey = 0;
	char buffer[4 * 1024] = {};
	DWORD bufferSize = sizeof(buffer);
	LSTATUS lResult = RegOpenKeyExA(hKeyGroup, szRegistryKey, 0, KEY_QUERY_VALUE, &hKey);
	if (lResult == ERROR_SUCCESS) {
		lResult = RegQueryValueExA(hKey, szRegistryPropKey, NULL, &dwType, (LPBYTE)&buffer, &bufferSize);
		RegCloseKey(hKey);
		if (lResult == ERROR_SUCCESS && (dwType == REG_SZ || dwType == REG_EXPAND_SZ)) {
			buffer[sizeof(buffer) - 1] = 0;
			return buffer;
		}
	}
	return "";
}

bool GetRegistryDword(const HKEY hKeyGroup, const char* szRegistryKey, const char* szRegistryPropKey, DWORD& out) noexcept
{
	DWORD dwType = REG_DWORD;
	HKEY hKey = 0;
	DWORD value = 0;
	DWORD valueSize = sizeof(value);
	if (RegOpenKeyExA(hKeyGroup, szRegistryKey, 0, KEY_QUERY_VALUE, &hKey) != ERROR_SUCCESS) {
		return false;
	}
	const LSTATUS lResult = RegQueryValueExA(hKey, szRegistryPropKey, NULL, &dwType, (LPBYTE)&value, &valueSize);
	RegCloseKey(hKey);
	if (lResult != ERROR_SUCCESS || dwType != REG_DWORD) {
		return false;
	}
	out = value;
	return true;
}

LegacyInstallInfo DetectLegacyInstalls()
{
	LegacyInstallInfo info;
	constexpr auto oldKey = "Software\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\OpenVRSpaceCalibrator";
	constexpr auto oldWowKey = "SOFTWARE\\WOW6432Node\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\OpenVRSpaceCalibrator";
	for (const auto* key : {oldKey, oldWowKey}) {
		if (!KeyExists(HKEY_LOCAL_MACHINE, key)) continue;
		info.registryKeys.push_back(std::string("HKLM:\\") + key);
		info.requiresElevation = true;
	}
	if (KeyExists(HKEY_CURRENT_USER, oldKey)) {
		const auto root = CurrentUserRegistryRoot();
		if (!root.empty()) info.registryKeys.push_back(root + "\\" + oldKey);
	}

	wchar_t image[32768];
	const DWORD imageLength = GetModuleFileNameW(nullptr, image, static_cast<DWORD>(std::size(image)));
	const auto active = KnownFolder(FOLDERID_LocalAppData) / L"Programs" / L"OpenVR-SpaceCalibrator";
	const auto activeUninstaller = GetRegistryString(
	    HKEY_CURRENT_USER, "Software\\Microsoft\\Windows\\CurrentVersion\\Uninstall\\SpaceCalibratorSmoothing", "UninstallString");
	const size_t endQuote = activeUninstaller.find('"', 1);
	const fs::path registered = activeUninstaller.starts_with('"') && endQuote != std::string::npos
	                                ? fs::path(activeUninstaller.substr(1, endQuote - 1)).parent_path()
	                                : fs::path(activeUninstaller).parent_path();
	const auto addDirectory = [&](const fs::path& path, std::vector<std::string>& output) {
		std::error_code error;
		if (!fs::is_directory(path, error) || !imageLength || imageLength >= std::size(image) ||
		    IsWithin(fs::path(std::wstring_view(image, imageLength)), path) || IsWithin(active, path) ||
		    (!registered.empty() && IsWithin(registered, path)))
			return;
		const auto absolute = fs::absolute(path, error);
		if (error) return;
		const auto duplicate = std::find(output.begin(), output.end(), Utf8(absolute.wstring()));
		if (duplicate == output.end()) output.push_back(Utf8(absolute.wstring()));
		info.requiresElevation = true;
	};
	for (const auto* folder : {&FOLDERID_ProgramFilesX64, &FOLDERID_ProgramFilesX86}) {
		const fs::path root = KnownFolder(*folder);
		if (!root.empty()) addDirectory(root / L"SpaceCalibrator", info.programFilesDirs);
	}
	char runtime[MAX_PATH] = {};
	unsigned runtimeLength = 0;
	if (vr::VR_GetRuntimePath(runtime, MAX_PATH, &runtimeLength)) {
		for (const auto* name : {"01spacecalibrator", "000spacecalibrator"})
			addDirectory(fs::path(std::u8string_view(reinterpret_cast<const char8_t*>(runtime))) / "drivers" / name,
			             info.runtimeDriverDirs);
	}
	DWORD installed = 0;
	info.steamAppInstalled =
	    GetRegistryDword(HKEY_CURRENT_USER, "Software\\Valve\\Steam\\Apps\\3368750", "Installed", installed) && installed != 0;
	return info;
}

static uint64_t ProcessCreationTime(HANDLE process)
{
	FILETIME creation{}, exit{}, kernel{}, user{};
	if (!GetProcessTimes(process, &creation, &exit, &kernel, &user)) return 0;
	return (uint64_t(creation.dwHighDateTime) << 32) | creation.dwLowDateTime;
}

LegacyCleanupState PollLegacyCleanup()
{
	if (!s_cleanup || WaitForSingleObject(s_cleanup, 0) == WAIT_TIMEOUT) return s_cleanupState;
	DWORD code = 1;
	GetExitCodeProcess(s_cleanup, &code);
	CloseHandle(s_cleanup);
	s_cleanup = nullptr;
	s_cleanupState = code == 0 && !DetectLegacyInstalls().AnyRemovable() ? LegacyCleanupState::Removed : LegacyCleanupState::Failed;
	std::error_code error;
	fs::remove(CleanupMarker(), error);
	return s_cleanupState;
}

void CheckLegacyCleanup()
{
	s_showLegacyPrompt = DetectLegacyInstalls().AnyRemovable();
	DWORD pid;
	uint64_t started;
	std::ifstream marker(CleanupMarker());
	if (!(marker >> pid >> started)) return;
	marker.close();
	const HANDLE process = OpenProcess(SYNCHRONIZE | PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid);
	if (process && started && ProcessCreationTime(process) == started) {
		s_cleanup = process;
		s_cleanupState = LegacyCleanupState::Queued;
	}
	else {
		if (process) CloseHandle(process);
		s_cleanupState = s_showLegacyPrompt ? LegacyCleanupState::Failed : LegacyCleanupState::Removed;
		std::error_code error;
		fs::remove(CleanupMarker(), error);
	}
	s_showLegacyPrompt = true;
}

bool IsGithubVersionInstalled()
{
	return s_showLegacyPrompt;
}

static std::wstring EncodedCommand(const std::string& script)
{
	const int chars = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, script.data(), static_cast<int>(script.size()), nullptr, 0);
	if (chars <= 1) return {};
	std::wstring wide(chars, L'\0');
	MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, script.data(), static_cast<int>(script.size()), wide.data(), chars);
	const auto* bytes = reinterpret_cast<const BYTE*>(wide.data() + 1);
	const DWORD length = (chars - 1) * sizeof(wchar_t);
	const DWORD flags = CRYPT_STRING_BASE64 | CRYPT_STRING_NOCRLF;
	DWORD needed = 0;
	if (!CryptBinaryToStringW(bytes, length, flags, nullptr, &needed)) return {};
	std::wstring encoded(needed, L'\0');
	if (!CryptBinaryToStringW(bytes, length, flags, encoded.data(), &needed)) return {};
	encoded.resize(needed);
	return encoded;
}

bool QueueLegacyUninstall(const LegacyInstallInfo&, std::string& error)
{
	if (PollLegacyCleanup() == LegacyCleanupState::Queued) return true;
	const auto info = DetectLegacyInstalls();
	if (!info.AnyRemovable()) {
		s_cleanupState = LegacyCleanupState::Removed;
		return true;
	}

	spacecal::UninstallHelperParams params;
	params.directories = info.runtimeDriverDirs;
	params.directories.insert(params.directories.end(), info.programFilesDirs.begin(), info.programFilesDirs.end());
	params.registryKeys = info.registryKeys;
	const std::wstring encoded = EncodedCommand(spacecal::BuildUninstallHelperScript(params));
	wchar_t systemDir[MAX_PATH] = {};
	const UINT length = GetSystemDirectoryW(systemDir, MAX_PATH);
	if (length == 0 || length >= MAX_PATH || encoded.empty() || encoded.size() > 30000) {
		error = "Couldn't prepare cleanup. Try again.";
		return false;
	}
	const std::wstring powershell = std::wstring(systemDir) + L"\\WindowsPowerShell\\v1.0\\powershell.exe";
	const std::wstring arguments = L"-NoProfile -NonInteractive -WindowStyle Hidden -EncodedCommand " + encoded;
	const fs::path marker = CleanupMarker();
	std::error_code ec;
	fs::create_directories(marker.parent_path(), ec);
	std::ofstream pending(marker, std::ios::trunc);
	if (!pending) {
		error = "Couldn't save cleanup status. Try again.";
		return false;
	}

	SHELLEXECUTEINFOW launch{};
	launch.cbSize = sizeof(launch);
	launch.fMask = SEE_MASK_NOCLOSEPROCESS | SEE_MASK_NOASYNC;
	launch.lpVerb = info.requiresElevation ? L"runas" : L"open";
	launch.lpFile = powershell.c_str();
	launch.lpParameters = arguments.c_str();
	launch.nShow = SW_HIDE;
	if (!ShellExecuteExW(&launch) || !launch.hProcess) {
		error = GetLastError() == ERROR_CANCELLED ? "Administrator approval is needed. Try again." : "Couldn't start cleanup. Try again.";
		pending.close();
		fs::remove(marker, ec);
		return false;
	}
	s_cleanup = launch.hProcess;
	pending << GetProcessId(s_cleanup) << ' ' << ProcessCreationTime(s_cleanup);
	s_cleanupState = LegacyCleanupState::Queued;
	return true;
}
