param(
    [string]$SourceDB = (Join-Path $PSScriptRoot 'PaperDB'),
    [string]$TargetDB = (Join-Path $PSScriptRoot 'PaperRunDB'),
    [string]$RunFilter = 'Run_9a6f*.par'
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $SourceDB -PathType Container)) {
    throw "Source CarSim database not found: $SourceDB"
}
if (Test-Path -LiteralPath $TargetDB) {
    throw "Target already exists; refusing to overwrite: $TargetDB"
}

New-Item -ItemType Directory -Path $TargetDB | Out-Null
$queue = [System.Collections.Generic.Queue[string]]::new()
Get-ChildItem -LiteralPath (Join-Path $SourceDB 'Runs') -Filter $RunFilter -File |
    ForEach-Object { $queue.Enqueue(('Runs\' + $_.Name)) }
if ($queue.Count -eq 0) {
    throw "No run matched filter: $RunFilter"
}

$seen = [System.Collections.Generic.HashSet[string]]::new([System.StringComparer]::OrdinalIgnoreCase)
$missing = [System.Collections.Generic.List[string]]::new()

while ($queue.Count -gt 0) {
    $relative = $queue.Dequeue().Trim().Trim('"')
    if (-not $seen.Add($relative)) { continue }
    $source = Join-Path $SourceDB $relative
    if (-not (Test-Path -LiteralPath $source -PathType Leaf)) {
        $missing.Add($relative)
        continue
    }
    $dest = Join-Path $TargetDB $relative
    $destDir = Split-Path -Parent $dest
    if (-not (Test-Path -LiteralPath $destDir)) {
        New-Item -ItemType Directory -Path $destDir -Force | Out-Null
    }
    Copy-Item -LiteralPath $source -Destination $dest

    foreach ($line in Get-Content -LiteralPath $source -Encoding UTF8) {
        if ($line -match '^\s*PARSFILE\s+(.+?\.par)\s*$') {
            $queue.Enqueue($Matches[1].Trim().Trim('"'))
        }
    }
}

$versionSource = Join-Path $SourceDB 'Configuration\DatabaseVersion'
$versionDestDir = Join-Path $TargetDB 'Configuration'
New-Item -ItemType Directory -Path $versionDestDir -Force | Out-Null
Copy-Item -LiteralPath $versionSource -Destination (Join-Path $versionDestDir 'DatabaseVersion')

$pref = Get-ChildItem -LiteralPath (Join-Path $SourceDB 'Preferences') -Filter '*.par' -File | Select-Object -First 1
if ($pref) {
    $prefDir = Join-Path $TargetDB 'Preferences'
    New-Item -ItemType Directory -Path $prefDir -Force | Out-Null
    Copy-Item -LiteralPath $pref.FullName -Destination (Join-Path $prefDir $pref.Name)
}

$srcExt = Join-Path $SourceDB 'Extensions\Simulink'
if (Test-Path -LiteralPath $srcExt) {
    $dstExt = Join-Path $TargetDB 'Extensions\Simulink'
    New-Item -ItemType Directory -Path $dstExt -Force | Out-Null
    Get-ChildItem -LiteralPath $srcExt -File | Where-Object {
        $_.Name -like 'Paper4WID4WIS_*' -or $_.Name -eq 'hier_mpc_sfunc.m'
    } | Copy-Item -Destination $dstExt
}

if ($missing.Count -gt 0) {
    $missing | Set-Content -LiteralPath (Join-Path $TargetDB 'missing_dependencies.txt') -Encoding UTF8
    throw "Missing $($missing.Count) dependencies. See missing_dependencies.txt."
}

Write-Output "Created compact runtime database at $TargetDB with $($seen.Count) parsfiles."
