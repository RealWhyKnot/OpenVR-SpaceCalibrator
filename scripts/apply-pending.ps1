#!/usr/bin/env pwsh
#Requires -Version 5.1
[CmdletBinding()]
param([string[]] $WaitFor = @('vrserver', 'vrmonitor', 'SpaceCalibrator'))

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$pendingDir = $PSScriptRoot
$buildDir = Split-Path -Parent $pendingDir
$tree = Join-Path $pendingDir 'tree'
$pendingJson = Join-Path $pendingDir 'pending.json'
$logPath = Join-Path $pendingDir 'apply-pending.log'
$driverDll = Join-Path $buildDir '01spacecalibrator\bin\win64\driver_01spacecalibrator.dll'
$retiredDir = Join-Path $pendingDir 'retired'

function Add-ApplierLog {
    [CmdletBinding()]
    [OutputType([void])]
    param([Parameter(Mandatory)][string] $Message)
    $stamp = (Get-Date).ToString('yyyy-MM-dd HH:mm:ss')
    [IO.File]::AppendAllText($logPath, "$stamp $Message`r`n")
}

function Get-Blocker {
    [CmdletBinding()]
    [OutputType([string[]])]
    param()
    $names = @(Get-Process -Name $WaitFor -ErrorAction SilentlyContinue | Select-Object -ExpandProperty ProcessName)
    return [string[]]@($names | Sort-Object -Unique)
}

function Read-PendingBuild {
    [CmdletBinding()]
    [OutputType([pscustomobject])]
    param()
    $raw = [IO.File]::ReadAllText($pendingJson)
    if ([string]::IsNullOrWhiteSpace($raw)) { throw [IO.IOException]::new('pending.json is empty') }
    $parsed = $raw | ConvertFrom-Json
    if ($null -eq $parsed -or -not ($parsed -is [pscustomobject])) {
        throw [InvalidOperationException]::new('pending.json is not a JSON object')
    }
    if (-not $parsed.PSObject.Properties['version'] -or -not $parsed.PSObject.Properties['buildId']) {
        throw [InvalidOperationException]::new('pending.json is missing version or buildId')
    }
    if ([string]::IsNullOrWhiteSpace([string]$parsed.version) -or [string]::IsNullOrWhiteSpace([string]$parsed.buildId)) {
        throw [InvalidOperationException]::new('pending.json has empty version or buildId')
    }
    return $parsed
}

function Test-SamePendingBuild {
    [CmdletBinding()]
    [OutputType([bool])]
    param(
        [Parameter(Mandatory)][pscustomobject] $A,
        [Parameter(Mandatory)][pscustomobject] $B
    )
    if ($A.version -ne $B.version -or $A.buildId -ne $B.buildId) { return $false }
    $aStaged = if ($A.PSObject.Properties['stagedId']) { [string]$A.stagedId } else { '' }
    $bStaged = if ($B.PSObject.Properties['stagedId']) { [string]$B.stagedId } else { '' }
    return $aStaged -eq $bStaged
}

function Read-DllBuildId {
    [CmdletBinding()]
    [OutputType([string])]
    param([Parameter(Mandatory)][string] $Path)
    if (-not (Test-Path -LiteralPath $Path)) { return '' }
    $text = [Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($Path))
    $match = [regex]::Match($text, 'SPACECAL_BUILD_ID=([0-9a-f]{16})\x00')
    if ($match.Success) { return $match.Groups[1].Value }
    return ''
}

function Copy-BuildFolder {
    [CmdletBinding()]
    [OutputType([void])]
    param([Parameter(Mandatory)][string] $From, [Parameter(Mandatory)][string] $To)
    $null = & robocopy $From $To /E /R:10 /W:3 /NJH /NJS /NP /NFL /NDL
    $code = $LASTEXITCODE
    $global:LASTEXITCODE = 0
    if ($code -ge 8) { throw [IO.IOException]::new("robocopy $From to $To failed with code $code") }
}

function Test-FileLocked {
    [CmdletBinding()]
    [OutputType([bool])]
    param([Parameter(Mandatory)][string] $Path)
    if (-not (Test-Path -LiteralPath $Path)) { return $false }
    try {
        $stream = [IO.File]::Open($Path, 'Open', 'ReadWrite', 'None')
        $stream.Dispose()
        return $false
    } catch [IO.IOException] {
        return $true
    }
}

function Move-LockedDriver {
    [CmdletBinding()]
    [OutputType([string])]
    param()
    if (-not (Test-FileLocked -Path $driverDll)) { return '' }
    $null = New-Item -ItemType Directory -Force -Path $retiredDir
    $leaf = Split-Path -Leaf $driverDll
    $stamp = (Get-Date).ToString('yyyyMMdd-HHmmss-fff') + '-' + [Guid]::NewGuid().ToString('N').Substring(0, 6)
    $target = Join-Path $retiredDir ($stamp + '-' + $leaf)
    [IO.File]::Move($driverDll, $target)
    Add-ApplierLog "the driver DLL is held open by another process; moved it to $target"
    return $target
}

function Restore-RetiredDriver {
    [CmdletBinding()]
    [OutputType([void])]
    param([string] $RetiredPath)
    if ([string]::IsNullOrEmpty($RetiredPath) -or -not (Test-Path -LiteralPath $RetiredPath)) { return }
    try {
        if (Test-Path -LiteralPath $driverDll) {
            Remove-Item -LiteralPath $driverDll -Force
        }
        [IO.File]::Move($RetiredPath, $driverDll)
        Add-ApplierLog "restored driver DLL from $RetiredPath after failure"
    } catch [IO.IOException] {
        Add-ApplierLog "could not restore driver DLL from ${RetiredPath}: $($_.Exception.Message)"
    } catch [UnauthorizedAccessException] {
        Add-ApplierLog "could not restore driver DLL from ${RetiredPath}: $($_.Exception.Message)"
    }
}

function Remove-RetiredDriver {
    [CmdletBinding()]
    [OutputType([void])]
    param()
    if (-not (Test-Path -LiteralPath $retiredDir)) { return }
    foreach ($file in @(Get-ChildItem -LiteralPath $retiredDir -File)) {
        try {
            Remove-Item -LiteralPath $file.FullName -Force
            Add-ApplierLog "removed retired $($file.Name)"
        } catch [IO.IOException] {
            Add-ApplierLog "retired $($file.Name) is still in use; leaving it"
        } catch [UnauthorizedAccessException] {
            Add-ApplierLog "retired $($file.Name) is still in use; leaving it"
        }
    }
}

$mutex = [Threading.Mutex]::new($false, 'Local\SpaceCalibratorApplyPending')
$owned = $false
try {
    $owned = $mutex.WaitOne(0)
} catch [Threading.AbandonedMutexException] {
    $owned = $true
}
if (-not $owned) {
    $mutex.Dispose()
    exit 0
}

try {
    Add-ApplierLog "applier started (pid $PID)"
    $waitingOn = ''
    $failedAttempts = 0
    while (Test-Path -LiteralPath $pendingJson) {
        if ($failedAttempts -ge 5) {
            Add-ApplierLog 'giving up after 5 failed attempts; the next Space Calibrator start tries again'
            break
        }
        $running = @(Get-Blocker)
        if ($running.Count -gt 0) {
            $now = $running -join ', '
            if ($now -ne $waitingOn) {
                Add-ApplierLog "waiting for $now to exit"
                $waitingOn = $now
            }
            Start-Sleep -Seconds 3
            continue
        }
        $waitingOn = ''

        try {
            $pending = Read-PendingBuild
        } catch [IO.IOException] {
            Add-ApplierLog "could not read pending.json: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [UnauthorizedAccessException] {
            Add-ApplierLog "could not read pending.json: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [ArgumentException] {
            Add-ApplierLog "pending.json is incomplete; retrying: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [InvalidOperationException] {
            Add-ApplierLog "pending.json is incomplete; retrying: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        }

        Add-ApplierLog "applying build $($pending.version) (driver $($pending.buildId))"
        $retiredPath = ''
        try {
            $retiredPath = Move-LockedDriver
            Copy-BuildFolder -From (Join-Path $tree '01spacecalibrator') -To (Join-Path $buildDir '01spacecalibrator')
            Copy-BuildFolder -From (Join-Path $tree 'artifacts\Release') -To (Join-Path $buildDir 'artifacts\Release')
        } catch [IO.IOException] {
            Restore-RetiredDriver -RetiredPath $retiredPath
            Add-ApplierLog "copy failed: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 10
            continue
        } catch [UnauthorizedAccessException] {
            Restore-RetiredDriver -RetiredPath $retiredPath
            Add-ApplierLog "copy failed: $($_.Exception.Message)"
            $failedAttempts++
            Start-Sleep -Seconds 10
            continue
        }

        $installed = Read-DllBuildId -Path $driverDll
        if ($installed -ne $pending.buildId) {
            Restore-RetiredDriver -RetiredPath $retiredPath
            Add-ApplierLog "installed driver reads '$installed', expected '$($pending.buildId)'; retrying"
            $failedAttempts++
            Start-Sleep -Seconds 10
            continue
        }

        if (-not (Test-Path -LiteralPath $pendingJson)) {
            Add-ApplierLog "applied build $($pending.version); driver $installed is in place"
            Remove-RetiredDriver
            continue
        }
        try {
            $current = Read-PendingBuild
        } catch [IO.IOException] {
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [UnauthorizedAccessException] {
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [ArgumentException] {
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        } catch [InvalidOperationException] {
            $failedAttempts++
            Start-Sleep -Seconds 2
            continue
        }
        if (-not (Test-SamePendingBuild -A $current -B $pending)) {
            Add-ApplierLog "build $($current.version) was staged during the copy; applying again"
            continue
        }
        Remove-Item -LiteralPath $pendingJson -Force
        Add-ApplierLog "applied build $($pending.version); driver $installed is in place"
        Remove-RetiredDriver
    }
    if (-not (Test-Path -LiteralPath $pendingJson)) { Add-ApplierLog 'nothing staged, exiting' }
} finally {
    $mutex.ReleaseMutex()
    $mutex.Dispose()
}

exit 0
