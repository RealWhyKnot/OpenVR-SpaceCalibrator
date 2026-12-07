#!/usr/bin/env pwsh
#Requires -Version 7.6
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string] $OutDir
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$version = '26.3.1'
$sha256 = '64E84CF13D67DD354640BF443ED0445E6A83AFD06A5729F0750B3744D633B3F1'
$url = "https://github.com/pal1000/mesa-dist-win/releases/download/$version/mesa3d-$version-release-msvc.7z"
$files = @('opengl32.dll', 'libgallium_wgl.dll')

$sevenZip = Get-Command 7z -ErrorAction SilentlyContinue
$sevenZipPath = if ($sevenZip) { $sevenZip.Source } else { Join-Path $env:ProgramFiles '7-Zip\7z.exe' }
if (-not (Test-Path -LiteralPath $sevenZipPath)) { throw "7-Zip is missing; install it to extract Mesa $version" }

$null = New-Item -ItemType Directory -Path $OutDir -Force
$OutDir = (Resolve-Path -LiteralPath $OutDir).Path
$archive = Join-Path $OutDir "mesa3d-$version-release-msvc.7z"
$ProgressPreference = 'SilentlyContinue'
Invoke-WebRequest -Uri $url -OutFile $archive
$got = (Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash
if ($got -ne $sha256) { throw "Mesa $version archive hash mismatch ($got)" }

$members = foreach ($name in $files) { "x64\$name" }
$null = & $sevenZipPath e $archive "-o$OutDir" -y @members
if ($LASTEXITCODE -ne 0) { throw "7-Zip failed to extract Mesa $version ($LASTEXITCODE)" }
Remove-Item -LiteralPath $archive -Force
foreach ($name in $files) {
    if (-not (Test-Path -LiteralPath (Join-Path $OutDir $name))) { throw "Mesa $version archive has no x64\$name" }
}
Write-Host "Mesa $version llvmpipe OpenGL in $OutDir"
exit 0
