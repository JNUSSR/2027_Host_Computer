param(
    [string]$Version = "0.1.0-preview.2",
    [string]$CompilerPath
)

$ErrorActionPreference = "Stop"
$InstallerDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
$AppDirectory = Split-Path -Parent $InstallerDirectory
$AppBundle = Join-Path $AppDirectory "dist\MID360Desktop"
$AppExecutable = Join-Path $AppBundle "MID360Desktop.exe"
$InstallerScript = Join-Path $InstallerDirectory "MID360Desktop.iss"
$OutputDirectory = Join-Path $InstallerDirectory "output"

if (-not (Test-Path -LiteralPath $AppExecutable -PathType Leaf)) {
    throw "找不到 $AppExecutable。请先准备当前版本的桌面应用目录。"
}

if (-not $CompilerPath) {
    $ProgramFilesX86 = [Environment]::GetFolderPath([Environment+SpecialFolder]::ProgramFilesX86)
    $CompilerCandidates = @(
        (Join-Path $ProgramFilesX86 "Inno Setup 7\ISCC.exe"),
        (Join-Path $env:ProgramFiles "Inno Setup 7\ISCC.exe"),
        (Join-Path $env:LOCALAPPDATA "CodexTools\InnoSetup7\ISCC.exe"),
        (Join-Path $ProgramFilesX86 "Inno Setup 6\ISCC.exe"),
        (Join-Path $env:ProgramFiles "Inno Setup 6\ISCC.exe")
    )
    $CompilerPath = $CompilerCandidates |
        Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } |
        Select-Object -First 1
}

if (-not $CompilerPath -or -not (Test-Path -LiteralPath $CompilerPath -PathType Leaf)) {
    throw "没有找到 Inno Setup 编译器。请安装 Inno Setup 7，并用 -CompilerPath 指定 ISCC.exe。"
}

New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
& $CompilerPath "/DAppVersion=$Version" $InstallerScript
if ($LASTEXITCODE -ne 0) {
    throw "Inno Setup 编译失败，退出码为 $LASTEXITCODE。"
}

$InstallerPath = Join-Path $OutputDirectory "MID360Desktop-$Version-win-x64-setup.exe"
if (-not (Test-Path -LiteralPath $InstallerPath -PathType Leaf)) {
    throw "编译器退出成功，但没有生成 $InstallerPath。"
}

$Digest = Get-FileHash -Algorithm SHA256 -LiteralPath $InstallerPath
$ChecksumPath = "$InstallerPath.sha256"
"$($Digest.Hash.ToLowerInvariant())  $(Split-Path -Leaf $InstallerPath)" |
    Set-Content -Encoding ascii -LiteralPath $ChecksumPath

Write-Output "安装程序：$InstallerPath"
Write-Output "SHA-256：$ChecksumPath"
