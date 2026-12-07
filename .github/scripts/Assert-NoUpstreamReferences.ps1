#!/usr/bin/env pwsh
#Requires -Version 7.6
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string] $Path,
    [string] $Repository = 'RealWhyKnot/OpenVR-SpaceCalibrator'
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

if (-not (Test-Path -LiteralPath $Path)) {
    throw "Release body not found at $Path."
}

$text = [System.IO.File]::ReadAllText($Path)

$own = 'https://github.com/' + $Repository + '/'
$scrubbed = $text.Replace($own, '')

$pattern = '(?i)#[0-9]+\b|hyblocker|pushrax|github\.com/[^/\s]+/OpenVR-SpaceCalibrator'
$hits = @(foreach ($match in [regex]::Matches($scrubbed, $pattern)) { $match.Value }) | Select-Object -Unique

if ($hits) {
    throw "Release body references upstream: $($hits -join ', '). Check .github/release-base and the commit subjects."
}

Write-Host "No upstream references in $Path."
exit 0
