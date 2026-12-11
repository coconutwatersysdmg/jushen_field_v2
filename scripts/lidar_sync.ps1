param(
    [Alias("SourcePath")][string]$RemoteShare = "",
    [Alias("DestinationPath")][string]$LocalPath = "",
    [Alias("IntervalSeconds")][double]$Interval = 10,
    [datetime]$MinFileDate = [datetime]::new(2026, 10, 1),
    [int]$ParentProcessId = 0,
    [int]$MaxScans = 0,
    [switch]$SkipAuthentication,
    [double]$StableSeconds = 0,
    [switch]$SyncExisting,
    [switch]$LatestOnlyOnStart,
    [switch]$LatestOne,
    [switch]$LocateOnly
)

$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$OutputEncoding = [Console]::OutputEncoding
$RadarIP = "10.11.207.112"
$RadarUser = "Administrator"
$RadarPass = "123456"
if ($env:RADAR_SMB_USER) { $RadarUser = $env:RADAR_SMB_USER }
if ($env:RADAR_SMB_PASSWORD) { $RadarPass = $env:RADAR_SMB_PASSWORD }
if (-not $RemoteShare) {
    $RemoteShare = "\\$RadarIP\D$\IN\点云显示1\点云显示(1)\wave"
}
if (-not $LocalPath) {
    $LocalPath = Join-Path (Split-Path -Parent $PSScriptRoot) "存itl"
}
$AuthenticationShare = "\\$RadarIP\D$"
if ($RemoteShare -match '^\\\\([^\\]+)\\([^\\]+)') {
    $AuthenticationShare = "\\$($Matches[1])\$($Matches[2])"
}
if ($Interval -le 0) { throw "Interval must be positive" }

function Write-SyncLog([string]$Message, [string]$Level = "INFO") {
    Write-Output "[RADAR_SYNC][$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')][$Level] $Message"
}

function Get-CaptureDate([System.IO.FileInfo]$File) {
    # Radar filenames preserve acquisition dates even when file mtimes are reset.
    $DateMatch = [regex]::Match($File.Name, '(?<!\d)\d{4}-\d{2}-\d{2}(?:-\d{2}-\d{2}-\d{2})?(?!\d)')
    if ($DateMatch.Success) {
        $Format = if ($DateMatch.Value.Length -eq 19) { 'yyyy-MM-dd-HH-mm-ss' } else { 'yyyy-MM-dd' }
        $ParsedDate = [datetime]::MinValue
        if ([datetime]::TryParseExact($DateMatch.Value, $Format,
                [System.Globalization.CultureInfo]::InvariantCulture,
                [System.Globalization.DateTimeStyles]::None, [ref]$ParsedDate)) {
            return $ParsedDate
        }
    }
    return $File.LastWriteTime
}

New-Item -ItemType Directory -Path $LocalPath -Force | Out-Null
Write-SyncLog "Sync started. Source: $RemoteShare"
Write-SyncLog "Target: $LocalPath"
Write-SyncLog "All file types; minimum date (inclusive): $($MinFileDate.ToString('yyyy-MM-dd HH:mm:ss')). Filename capture date first, otherwise last-write time."
Write-SyncLog "Newest first; existing local filenames are skipped without overwriting. Checking every $Interval seconds."

$Authenticated = [bool]$SkipAuthentication -or -not $RemoteShare.StartsWith("\\")
$ItlOnly = $PSBoundParameters.ContainsKey("StableSeconds") -or $SyncExisting
$SeenFiles = @{}
$StartupHistory = @{}
$StartupBaselineReady = $false
$Scan = 0
while ($MaxScans -le 0 -or $Scan -lt $MaxScans) {
    if ($ParentProcessId -gt 0 -and -not (Get-Process -Id $ParentProcessId -ErrorAction SilentlyContinue)) {
        Write-SyncLog "Parent application exited; stopping monitor."
        break
    }
    $Scan++
    $Copied = 0
    $Unchanged = 0
    $BeforeCutoff = 0
    $Failed = 0
    Write-SyncLog "Scan #$Scan starting: $RemoteShare"
    try {
        if (-not $Authenticated) {
            Write-SyncLog "Connecting SMB share $AuthenticationShare as $RadarUser"
            # Keep net.exe's diagnostics, but never print the password/command line.
            $AuthOutput = & net.exe use $AuthenticationShare "/user:$RadarUser" $RadarPass 2>&1
            $AuthCode = $LASTEXITCODE
            foreach ($Line in $AuthOutput) { Write-SyncLog "SMB: $Line" }
            $Authenticated = ($AuthCode -eq 0)
            if (-not $Authenticated) {
                Write-SyncLog "SMB authentication failed, exit=$AuthCode; checking existing connection." "ERROR"
            }
        }
        if (-not (Test-Path -LiteralPath $RemoteShare -PathType Container)) {
            throw "Remote path not accessible: $RemoteShare"
        }
        $RemoteFiles = @(Get-ChildItem -LiteralPath $RemoteShare -File -Force -ErrorAction Stop |
            Sort-Object -Property @{ Expression = { Get-CaptureDate $_ }; Descending = $true })
        if ($LatestOne) {
            # PLC 信号触发：只取最新的一个 ITL（或现场若直接给 PCD），不扫历史。
            $RemoteFiles = @($RemoteFiles | Where-Object { $_.Extension -ieq '.itl' -or $_.Extension -ieq '.pcd' } | Select-Object -First 1)
            Write-SyncLog "SIGNAL MODE: newest ITL/PCD only: $($RemoteFiles.Count) candidate"
        }
        if ($ItlOnly) {
            $RemoteFiles = @($RemoteFiles | Where-Object { $_.Extension -ieq ".itl" })
            Write-SyncLog "CONNECTED: ITL source is accessible."
        }
        if ($LatestOnlyOnStart -and -not $SyncExisting -and -not $StartupBaselineReady) {
            # Keep the newest existing recording; do not download the whole archive.
            foreach ($Older in @($RemoteFiles | Select-Object -Skip 1)) {
                $StartupHistory[$Older.Name] = "$($Older.Length):$($Older.LastWriteTimeUtc.Ticks)"
            }
            $StartupBaselineReady = $true
        }
        Write-SyncLog "Share accessible; discovered $($RemoteFiles.Count) files."
        foreach ($File in $RemoteFiles) {
            $TemporaryFile = $null
            $SourceStream = $null
            $TargetStream = $null
            try {
                if ((Get-CaptureDate $File) -lt $MinFileDate) {
                    $BeforeCutoff++
                    continue
                }
                if ($LocateOnly -and $LatestOne) {
                    # The archive worker freezes this source before copying anything.
                    Write-Output "PLC_SOURCE_READY:$($File.FullName)"
                    break
                }
                if ($StartupHistory.ContainsKey($File.Name)) {
                    if ($StartupHistory[$File.Name] -eq "$($File.Length):$($File.LastWriteTimeUtc.Ticks)") {
                        $Unchanged++
                        continue
                    }
                    $StartupHistory.Remove($File.Name)
                }
                $LocalFile = Join-Path $LocalPath $File.Name
                if (Test-Path -LiteralPath $LocalFile -PathType Leaf) {
                    $Unchanged++
                    continue
                }
                if ($ItlOnly -and $StableSeconds -gt 0) {
                    $Signature = "$($File.Length):$($File.LastWriteTimeUtc.Ticks)"
                    $Prior = $SeenFiles[$File.Name]
                    if ($null -eq $Prior -or $Prior.Signature -ne $Signature) {
                        $SeenFiles[$File.Name] = @{ Signature = $Signature; Since = [DateTime]::UtcNow }
                        continue
                    }
                    if (([DateTime]::UtcNow - $Prior.Since).TotalSeconds -lt $StableSeconds) { continue }
                }
                Write-SyncLog "Copying: $($File.Name) ($($File.Length) bytes)"
                # Deny concurrent writers/deletion for the entire transfer. A writer
                # that permits readers may otherwise publish an incomplete PCD.
                $SourceStream = [System.IO.File]::Open(
                    $File.FullName, [System.IO.FileMode]::Open,
                    [System.IO.FileAccess]::Read, [System.IO.FileShare]::Read
                )
                $TemporaryFile = Join-Path $LocalPath (".radar-" + [guid]::NewGuid().ToString('N') + ".syncing")
                $TargetStream = [System.IO.File]::Open(
                    $TemporaryFile, [System.IO.FileMode]::CreateNew,
                    [System.IO.FileAccess]::Write, [System.IO.FileShare]::None
                )
                $SourceStream.CopyTo($TargetStream)
                $TargetStream.Dispose()
                $TargetStream = $null
                $AfterCopy = Get-Item -LiteralPath $File.FullName -Force -ErrorAction Stop
                if ($File.Length -ne $AfterCopy.Length -or $File.LastWriteTimeUtc -ne $AfterCopy.LastWriteTimeUtc) {
                    throw "Source is still changing; retry next scan: $($File.Name)"
                }
                # Do not overwrite a file another process published during transfer.
                [System.IO.File]::Move($TemporaryFile, $LocalFile)
                $TemporaryFile = $null
                (Get-Item -LiteralPath $LocalFile -Force).LastWriteTimeUtc = $File.LastWriteTimeUtc
                $Copied++
                if ($LatestOne) { Write-Output "PLC_FILE_READY:$LocalFile" }
                if ($ItlOnly) { Write-SyncLog "COPIED: $($File.Name) -> $LocalFile" }
                Write-SyncLog "Copied: $($File.Name) -> $LocalFile"
            } catch {
                $Failed++
                if ($ItlOnly) { Write-SyncLog "FILE_ERROR: $($File.Name): $($_.Exception.Message)" "ERROR" }
                Write-SyncLog "Copy failed: $($File.Name): $($_.Exception.Message); retry next scan." "ERROR"
            } finally {
                if ($TargetStream) { $TargetStream.Dispose() }
                if ($SourceStream) { $SourceStream.Dispose() }
                if ($TemporaryFile -and (Test-Path -LiteralPath $TemporaryFile)) {
                    Remove-Item -LiteralPath $TemporaryFile -Force -ErrorAction SilentlyContinue
                }
            }
        }
    } catch {
        $Failed++
        $Authenticated = [bool]$SkipAuthentication -or -not $RemoteShare.StartsWith("\\")
        Write-SyncLog "Scan failed: $($_.Exception.Message); retry in $Interval seconds." "ERROR"
    }
    Write-SyncLog "Scan #$Scan complete: copied=$Copied unchanged=$Unchanged before_cutoff=$BeforeCutoff failed=$Failed"
    if ($MaxScans -gt 0 -and $Scan -ge $MaxScans) { break }
    Start-Sleep -Milliseconds ([int]($Interval * 1000))
}
Write-SyncLog "Sync stopped."
