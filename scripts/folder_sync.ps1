param(
    [Parameter(Mandatory=$true)][string]$SourcePath,
    [Parameter(Mandatory=$true)][string]$DestinationPath,
    [string]$Suffixes = ".jpg,.jpeg,.png,.bmp",
    [double]$IntervalSeconds = 5,
    [string]$User = "",
    [string]$Password = "",
    [int]$MaxScans = 0
)

$ErrorActionPreference = 'Continue'
New-Item -ItemType Directory -Force -Path $DestinationPath | Out-Null

$allowed = @($Suffixes.Split(',') | ForEach-Object { $_.Trim().TrimStart('.').ToLowerInvariant() } | Where-Object { $_ })

function Write-SyncLog([string]$message) {
    $line = "[" + (Get-Date -Format "yyyy-MM-dd HH:mm:ss") + "] FOLDER_SYNC " + $message
    Add-Content -Path (Join-Path $DestinationPath "folder_sync.log") -Value $line -Encoding UTF8
}

if ($User -and $Password) {
    $shareRoot = $SourcePath
    if ($shareRoot -match '^\\\\[^\\]+\\[^\\]+') { $shareRoot = $Matches[0] }
    & net.exe use $shareRoot "/user:$User" $Password 2>&1 | Out-Null
}

Write-SyncLog "Watching $SourcePath -> $DestinationPath ($($Suffixes))"
$scan = 0
while ($MaxScans -le 0 -or $scan -lt $MaxScans) {
    $scan++
    try {
        if (Test-Path -LiteralPath $SourcePath) {
            $files = Get-ChildItem -LiteralPath $SourcePath -File -ErrorAction Stop
            foreach ($file in $files) {
                if ($allowed.Count -gt 0 -and $allowed -notcontains $file.Extension.TrimStart('.').ToLowerInvariant()) { continue }
                $target = Join-Path $DestinationPath $file.Name
                if (Test-Path -LiteralPath $target) { continue }
                $tmp = Join-Path $DestinationPath (".sync-" + [guid]::NewGuid().ToString('N') + ".tmp")
                $stream = [System.IO.File]::Open($file.FullName, [System.IO.FileMode]::Open, [System.IO.FileAccess]::Read, [System.IO.FileShare]::Read)
                try {
                    $out = [System.IO.File]::Open($tmp, [System.IO.FileMode]::CreateNew, [System.IO.FileAccess]::Write, [System.IO.FileShare]::None)
                    try { $stream.CopyTo($out) } finally { $out.Dispose() }
                } finally { $stream.Dispose() }
                [System.IO.File]::Move($tmp, $target)
                Write-SyncLog ("Copied " + $file.Name)
            }
        }
    } catch {
        Write-SyncLog ("ERROR " + $_.Exception.Message)
    }
    Start-Sleep -Milliseconds ([int]($IntervalSeconds * 1000))
}
