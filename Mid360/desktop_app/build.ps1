param([string]$Distro = "Ubuntu")
$ErrorActionPreference = "Stop"
$appDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
$pythonExe = Join-Path $env:LOCALAPPDATA "MID360Desktop\venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath $pythonExe)) {
    throw "请先运行 desktop_app\run.ps1 安装桌面环境"
}
& $pythonExe -m pip install --disable-pip-version-check "pyinstaller>=6.10"
if ($LASTEXITCODE -ne 0) { throw "PyInstaller 安装失败" }
& $pythonExe -m PyInstaller --noconfirm --clean --windowed --onedir `
    --name MID360Desktop --distpath (Join-Path $appDirectory "dist") `
    --workpath (Join-Path $appDirectory "build") --specpath (Join-Path $appDirectory "build") `
    --paths $appDirectory `
    --paths (Join-Path $appDirectory "..\scripts") `
    --exclude-module PySide6.QtWebEngineCore --exclude-module PySide6.QtWebEngineWidgets `
    --exclude-module PySide6.QtPdf --exclude-module PySide6.QtQml `
    (Join-Path $appDirectory "main.py")
if ($LASTEXITCODE -ne 0) { throw "桌面应用打包失败" }
Write-Host (Join-Path $appDirectory "dist\MID360Desktop\MID360Desktop.exe")
