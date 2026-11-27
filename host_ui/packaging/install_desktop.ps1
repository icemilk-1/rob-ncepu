$ErrorActionPreference = 'Stop'
$workspace = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$releaseDirectory = Join-Path $workspace 'dist\Lite2HostUI'
$release = Join-Path $releaseDirectory 'Lite2HostUI.exe'
if (-not (Test-Path -LiteralPath $release)) { throw '请先运行 build_desktop.ps1 生成 EXE' }
$installDirectory = Join-Path $env:LOCALAPPDATA 'Lite2HostUI\app'
New-Item -ItemType Directory -Path $installDirectory -Force | Out-Null
$installedExe = Join-Path $installDirectory 'Lite2HostUI.exe'
if (Get-Process -Name Lite2HostUI -ErrorAction SilentlyContinue) {
    throw '请先在上位机停止导航、解除使能并退出程序，再安装；不会强制结束控制进程'
}
$backupDirectory = Join-Path $env:LOCALAPPDATA ('Lite2HostUI\backups\' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
New-Item -ItemType Directory -Path $backupDirectory -Force | Out-Null
if (Test-Path -LiteralPath $installedExe) {
    Copy-Item -LiteralPath $installedExe -Destination (Join-Path $backupDirectory 'Lite2HostUI.exe')
}
if (Test-Path -LiteralPath (Join-Path $installDirectory '_internal')) {
    Copy-Item -LiteralPath (Join-Path $installDirectory '_internal') -Destination $backupDirectory -Recurse
}
Copy-Item -LiteralPath (Join-Path $releaseDirectory '_internal') -Destination $installDirectory -Recurse -Force
Copy-Item -LiteralPath $release -Destination $installedExe -Force
$shell = New-Object -ComObject WScript.Shell
$shortcutPath = Join-Path ([Environment]::GetFolderPath('Desktop')) 'Lite2 机器狗上位机.lnk'
$shortcut = $shell.CreateShortcut($shortcutPath)
$shortcut.TargetPath = $installedExe
$shortcut.WorkingDirectory = $installDirectory
$shortcut.Description = 'Lite2 机器狗上位机'
$shortcut.Save()
Write-Host "已安装 $installedExe"
Write-Host "桌面入口 $shortcutPath"
