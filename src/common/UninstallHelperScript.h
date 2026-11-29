#pragma once

#include "UpdateHelperScript.h"

#include <string>
#include <vector>

namespace spacecal {

	struct UninstallHelperParams
	{
		std::vector<std::string> directories;
		std::vector<std::string> registryKeys;
		bool waitForSteamVr = true;
	};

	inline std::string BuildUninstallHelperScript(const UninstallHelperParams& p)
	{
		std::string script = "\xEF\xBB\xBF";
		auto line = [&script](const std::string& text) {
			script += text + "\r\n";
		};
		line("$ErrorActionPreference = 'Stop'");
		line("function Remove-OldDirectory($path) {");
		line("    if (-not (Test-Path -LiteralPath $path)) { return }");
		line("    $item = Get-Item -LiteralPath $path -Force");
		line("    for ($parent = $item; $parent; $parent = $parent.Parent) {");
		line("        if ($parent.Attributes -band [IO.FileAttributes]::ReparsePoint) { throw 'Linked cleanup path' }");
		line("    }");
		line("    if (-not $item.PSIsContainer) { throw 'Expected cleanup folder' }");
		line("    foreach ($child in (Get-ChildItem -LiteralPath $path -Force)) {");
		line("        if ($child.Attributes -band [IO.FileAttributes]::ReparsePoint) { throw 'Linked cleanup item' }");
		line("        if ($child.PSIsContainer) { Remove-OldDirectory $child.FullName }");
		line("        else { Remove-Item -LiteralPath $child.FullName -Force }");
		line("    }");
		line("    Remove-Item -LiteralPath $path -Force");
		line("}");
		line("try {");
		if (p.waitForSteamVr)
			line("    while (Get-Process vrserver,vrmonitor,vrcompositor -ErrorAction SilentlyContinue) { Start-Sleep -Seconds 1 }");
		for (const auto& folder : p.directories)
			line("    Remove-OldDirectory " + QuotePowerShell(folder));
		for (const auto& key : p.registryKeys) {
			const std::string literal = QuotePowerShell(key);
			std::string command = "    if (Test-Path -LiteralPath ";
			command += literal;
			command += ") { Remove-Item -LiteralPath ";
			command += literal;
			command += " -Recurse -Force }";
			line(command);
		}
		line("} catch {");
		line("    Write-Error -ErrorRecord $_ -ErrorAction Continue");
		line("    exit 1");
		line("}");
		line("exit 0");
		return script;
	}

}
