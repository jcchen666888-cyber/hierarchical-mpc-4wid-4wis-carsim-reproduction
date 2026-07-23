$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$wrapper = 'C:\software\carsim2023\Programs\VS_SolverWrapper_CLI_64.exe'
$matDir = Join-Path $projectRoot '04_联仿数据\MAT'
$logDir = Join-Path $projectRoot '04_联仿数据\运行日志'
New-Item -ItemType Directory -Force $matDir,$logDir | Out-Null

$runs = @(
    @{ Uuid='9a6f0021-c111-4c11-8c11-c11111111111'; Db='PaperRunDB';     Mat='Paper4WID4WIS_DLC_A.mat' },
    @{ Uuid='9a6f0022-c222-4c22-8c22-c22222222222'; Db='PaperRunDB_B';   Mat='Paper4WID4WIS_DLC_B.mat' },
    @{ Uuid='9a6f0023-c333-4c33-8c33-c33333333333'; Db='PaperRunDB_C';   Mat='Paper4WID4WIS_DLC_C.mat' },
    @{ Uuid='9a6f0024-c444-4c44-8c44-c44444444444'; Db='PaperRunDB_OVT'; Mat='Paper4WID4WIS_OVT_C.mat' }
)

foreach ($run in $runs) {
    $started = Get-Date
    $stdout = Join-Path $logDir ($run.Uuid + '.stdout.txt')
    $stderr = Join-Path $logDir ($run.Uuid + '.stderr.txt')
    $dataDir = Join-Path $PSScriptRoot $run.Db
    if (-not (Test-Path -LiteralPath $dataDir -PathType Container)) {
        throw "Runtime database not found: $dataDir"
    }
    Start-Process -FilePath $wrapper -WorkingDirectory $dataDir -WindowStyle Hidden -Wait `
        -ArgumentList @('-uuid',$run.Uuid,'-datadir',$dataDir,'-progdir','C:\software\carsim2023','-exit') `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr
    $target = Join-Path $matDir $run.Mat
    $deadline = (Get-Date).AddMinutes(8)
    while ((Get-Date) -lt $deadline) {
        if ((Test-Path -LiteralPath $target) -and (Get-Item -LiteralPath $target).LastWriteTime -gt $started) { break }
        Start-Sleep -Seconds 2
    }
    if (-not (Test-Path -LiteralPath $target) -or (Get-Item -LiteralPath $target).LastWriteTime -le $started) {
        throw "Timed out waiting for $($run.Mat). See $stderr"
    }
    Write-Output "Completed $($run.Uuid) -> $target"
}
