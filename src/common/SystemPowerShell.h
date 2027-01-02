#pragma once

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <string>

namespace spacecal {

	inline std::wstring ResolveSystemPowerShellPath()
	{
		UINT needed = GetSystemDirectoryW(nullptr, 0);
		if (needed == 0) return {};
		std::wstring dir(needed, L'\0');
		UINT written = GetSystemDirectoryW(dir.data(), needed);
		if (written == 0 || written >= needed) return {};
		dir.resize(written);
		while (!dir.empty() && (dir.back() == L'\\' || dir.back() == L'/')) {
			dir.pop_back();
		}
		if (dir.empty()) return {};
		std::wstring exe = dir + L"\\WindowsPowerShell\\v1.0\\powershell.exe";
		const DWORD attrs = GetFileAttributesW(exe.c_str());
		if (attrs == INVALID_FILE_ATTRIBUTES || (attrs & FILE_ATTRIBUTE_DIRECTORY) != 0) {
			return {};
		}
		return exe;
	}

	inline std::wstring BuildPowerShellFileCommandLine(const std::wstring& exePath, const std::wstring& scriptPath)
	{
		if (exePath.empty() || scriptPath.empty()) return {};
		const auto hasUnsafeChar = [](const std::wstring& value) {
			return value.find_first_of(L"\"\r\n\0", 0, 4) != std::wstring::npos;
		};
		if (hasUnsafeChar(exePath) || hasUnsafeChar(scriptPath)) return {};
		return L"\"" + exePath + L"\" -NoProfile -NonInteractive -ExecutionPolicy Bypass -WindowStyle Hidden -File \"" + scriptPath + L"\"";
	}

}
