$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$dbSource = Join-Path $PSScriptRoot 'database'
$carSimData = 'C:\software\carsim2023\carsimdata'
$simSource = Join-Path $projectRoot '03_Simulink'

Get-ChildItem -LiteralPath $dbSource -Recurse -File | ForEach-Object {
    $relative = $_.FullName.Substring($dbSource.Length + 1)
    $target = Join-Path $carSimData $relative
    $targetDir = Split-Path -Parent $target
    if (-not (Test-Path -LiteralPath $targetDir)) { New-Item -ItemType Directory -Path $targetDir -Force | Out-Null }
    Copy-Item -LiteralPath $_.FullName -Destination $target -Force
}

$extDir = Join-Path $carSimData 'Extensions\Simulink'
Get-ChildItem -LiteralPath $simSource -File | Where-Object { $_.Extension -in '.slx','.m' } | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination (Join-Path $extDir $_.Name) -Force
}

Write-Output "Installed PaperRepro datasets and Simulink files into $carSimData"
