$ErrorActionPreference = "Stop"

$projectRoot = (Resolve-Path $PSScriptRoot).Path
$ready = Join-Path $projectRoot "ready_for_maixcam2_v15"
$archive = Join-Path $projectRoot "maixcam2_steel_ball_v15_ready.zip"
$expectedPrefix = $projectRoot.TrimEnd("\") + "\"
if (-not $ready.StartsWith($expectedPrefix,
        [System.StringComparison]::OrdinalIgnoreCase)) {
    throw "Unsafe package target: $ready"
}
if (Test-Path -LiteralPath $ready) {
    Remove-Item -LiteralPath $ready -Recurse -Force
}
New-Item -ItemType Directory -Path $ready | Out-Null
$modelDir = Join-Path $ready "steel_ball_yolo11_v15_640x480"
New-Item -ItemType Directory -Path $modelDir | Out-Null

Copy-Item -LiteralPath (Join-Path $projectRoot "deploy_maixcam2_v15\main.py") -Destination $ready
Copy-Item -LiteralPath (Join-Path $projectRoot "deploy_maixcam2_v15\control_core.py") -Destination $ready
Copy-Item -LiteralPath (Join-Path $projectRoot "deploy_maixcam2_v15\focus_assistant.py") -Destination $ready
$readme = Get-ChildItem -LiteralPath $projectRoot -Filter "README_V15_*.md" -File |
    Select-Object -First 1
if ($null -eq $readme) {
    throw "README_V15 file not found"
}
Copy-Item -LiteralPath $readme.FullName -Destination $ready
Copy-Item -LiteralPath (Join-Path $projectRoot "V15_RESULTS.md") -Destination $ready
Get-ChildItem -LiteralPath (Join-Path $projectRoot "convert_maixcam2_v15\out") -File |
    Copy-Item -Destination $modelDir

$hashLines = Get-ChildItem -LiteralPath $ready -Recurse -File |
    Where-Object { $_.Name -ne "SHA256SUMS.txt" } |
    Sort-Object FullName |
    ForEach-Object {
        $relative = $_.FullName.Substring($ready.Length + 1).Replace("\", "/")
        $hash = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLower()
        "$hash  $relative"
    }
Set-Content -LiteralPath (Join-Path $ready "SHA256SUMS.txt") -Value $hashLines -Encoding UTF8

if (Test-Path -LiteralPath $archive) {
    Remove-Item -LiteralPath $archive -Force
}
Compress-Archive -LiteralPath $ready -DestinationPath $archive -CompressionLevel Optimal
Get-Item -LiteralPath $archive | Select-Object FullName, Length, LastWriteTime
