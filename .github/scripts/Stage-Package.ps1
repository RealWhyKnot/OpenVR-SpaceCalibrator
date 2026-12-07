#!/usr/bin/env pwsh
#Requires -Version 7.6
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string] $OutDir,
    [string] $RepoRoot = (Get-Location).Path,
    [string] $BuildDir = ''
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$repo = (Resolve-Path -LiteralPath $RepoRoot).Path
if (-not $BuildDir) {
    $BuildDir = Join-Path $repo 'build'
}

$driverDir = Join-Path $BuildDir '01spacecalibrator'
$overlayDir = Join-Path $BuildDir 'artifacts\Release'
$overlayFiles = @('SpaceCalibrator.exe', 'openvr_api.dll', 'manifest.vrmanifest', 'icon.png', 'taskbar_icon.png')
$requiredFiles = @(
    (Join-Path $driverDir 'bin\win64\driver_01spacecalibrator.dll')
    (Join-Path $driverDir 'driver.vrdrivermanifest')
    foreach ($name in $overlayFiles) {
        Join-Path $overlayDir $name
    }
)
foreach ($required in $requiredFiles) {
    if (-not (Test-Path -LiteralPath $required)) {
        throw "missing build output: $required"
    }
}

if (Test-Path -LiteralPath $OutDir) {
    Remove-Item -LiteralPath $OutDir -Recurse -Force
}
$null = New-Item -ItemType Directory -Path $OutDir
$OutDir = (Resolve-Path -LiteralPath $OutDir).Path
$driverOut = Join-Path $OutDir '01spacecalibrator'
Copy-Item -LiteralPath $driverDir -Destination $driverOut -Recurse
Get-ChildItem -LiteralPath $driverOut -Recurse -File -Filter '*.log' | Remove-Item -Force
foreach ($name in $overlayFiles) {
    Copy-Item -LiteralPath (Join-Path $overlayDir $name) -Destination $OutDir
}
$repoFiles = @(
    'scripts\install.ps1', 'scripts\uninstall.ps1', 'README.md', 'LICENSE', 'NOTICE', 'THIRD-PARTY-NOTICES.md'
)
foreach ($name in $repoFiles) {
    Copy-Item -LiteralPath (Join-Path $repo $name) -Destination $OutDir
}
foreach ($file in @(Get-ChildItem -LiteralPath $OutDir -Recurse -File)) {
    Write-Host $file.FullName.Substring($OutDir.Length + 1)
}

$installerExcludes = @('install.ps1', 'uninstall.ps1')
$runtimeFiles = @(
    '01spacecalibrator\bin\win64\space_calibrator_driver.log'
    '01spacecalibrator\bin\win64\space_calibrator_driver.old.log'
)
$staged = @(Get-ChildItem -LiteralPath $OutDir -Recurse -File -Force)
$files = @(
    foreach ($file in $staged) {
        if ($installerExcludes -notcontains $file.Name) {
            $file.FullName.Substring($OutDir.Length + 1)
        }
    }
    $runtimeFiles
)
$folders = @(Get-ChildItem -LiteralPath $OutDir -Recurse -Directory -Force)
$depthFirst = @{ Expression = { ($_ -split '\\').Count }; Descending = $true }
$byName = @{ Expression = { $_ }; Descending = $false }
$relativeDirs = @(
    foreach ($folder in $folders) {
        $folder.FullName.Substring($OutDir.Length + 1)
    }
)
$dirs = @($relativeDirs | Sort-Object -Property $depthFirst, $byName)
$lines = @(
    foreach ($file in @($files | Sort-Object -Unique)) {
        'Delete "$INSTDIR\' + $file.Replace('$', '$$') + '"'
    }
    foreach ($dir in $dirs) {
        'RMDir "$INSTDIR\' + $dir.Replace('$', '$$') + '"'
    }
)
$uninstallList = Join-Path (Split-Path -Parent $OutDir) 'uninstall_files.nsh'
[System.IO.File]::WriteAllLines($uninstallList, [string[]]$lines, [System.Text.UTF8Encoding]::new($false))
Write-Host "wrote $uninstallList ($($files.Count) files, $($dirs.Count) folders)"
exit 0
