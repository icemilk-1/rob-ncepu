param([switch]$Clean, [string]$DistPath = 'dist')
$ErrorActionPreference = 'Stop'
$hostUiDir = Split-Path -Parent $PSScriptRoot
$workspace = Split-Path -Parent $hostUiDir
Set-Location -LiteralPath $workspace
$buildPython = Join-Path $hostUiDir '.venv-desktop\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $buildPython)) {
    uv venv --python 3.12 (Join-Path $hostUiDir '.venv-desktop')
    if ($LASTEXITCODE -ne 0) { throw '创建打包环境失败' }
}
uv pip install --python $buildPython -r (Join-Path $PSScriptRoot 'requirements-desktop-lock.txt')
if ($LASTEXITCODE -ne 0) { throw '安装打包依赖失败' }
$helper = Join-Path $workspace 'build/lite2_terminal_window'
$webview = Join-Path $hostUiDir '.venv-desktop/Lib/site-packages/webview/lib'
$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
$source = Join-Path $PSScriptRoot 'TerminalWindow.cs'
New-Item -Force -ItemType Directory -Path $helper | Out-Null
$dependencies = @('Microsoft.Web.WebView2.Core.dll', 'Microsoft.Web.WebView2.WinForms.dll',
                  'runtimes/win-x64/native/WebView2Loader.dll')
foreach ($dependency in $dependencies) {
    Copy-Item -Force -LiteralPath (Join-Path $webview $dependency) -Destination $helper
}
Push-Location -LiteralPath $helper
try {
    & $compiler /nologo /codepage:65001 /target:winexe /platform:x64 /out:TerminalWindow.exe `
        /r:System.Windows.Forms.dll /r:System.Drawing.dll /r:Microsoft.Web.WebView2.Core.dll `
        /r:Microsoft.Web.WebView2.WinForms.dll $source
    if ($LASTEXITCODE -ne 0) { throw '编译 WebView2 终端窗口失败' }
} finally {
    Pop-Location
}
$buildOptions = @('--noconfirm', '--distpath', $DistPath, '--workpath', 'tmp/desktop-build')
if ($Clean) { $buildOptions += '--clean' }
& $buildPython -m PyInstaller @buildOptions (Join-Path $PSScriptRoot 'Lite2HostUI.spec')
if ($LASTEXITCODE -ne 0) { throw '生成 EXE 失败' }
Write-Host "已生成 $(Join-Path $DistPath 'Lite2HostUI/Lite2HostUI.exe')（目录式，无启动临时解压）"
