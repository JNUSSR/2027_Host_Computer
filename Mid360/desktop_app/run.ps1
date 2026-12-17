param(
    [string]$Distro = "Ubuntu"
)

$ErrorActionPreference = "Stop"
$appDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
$python = Get-Command python -ErrorAction Stop
$venv = Join-Path $env:LOCALAPPDATA "MID360Desktop\venv"
$pythonExe = Join-Path $venv "Scripts\python.exe"

if (-not (Test-Path -LiteralPath $pythonExe)) {
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $venv) | Out-Null
    & $python.Source -m venv $venv
}

$requirements = Join-Path $appDirectory "requirements.txt"
$stamp = Join-Path $venv "requirements.stamp"
$requirementHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $requirements).Hash
$installedHash = if (Test-Path -LiteralPath $stamp) { (Get-Content -Raw -LiteralPath $stamp).Trim() } else { "" }
if ($requirementHash -ne $installedHash) {
    & $pythonExe -m pip install --disable-pip-version-check -r $requirements
    if ($LASTEXITCODE -ne 0) { throw "桌面应用依赖安装失败，退出代码 $LASTEXITCODE" }
    Set-Content -NoNewline -LiteralPath $stamp -Value $requirementHash
}

& $pythonExe (Join-Path $appDirectory "main.py") --distro $Distro
exit $LASTEXITCODE
