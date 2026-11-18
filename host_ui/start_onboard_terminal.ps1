param(
    [int]$LocalPort = 8720,
    [int]$RemotePort = 8720
)
$ErrorActionPreference = 'Stop'
$pythonCommand = Get-Command python.exe -ErrorAction Stop
$python = Join-Path (Split-Path -Parent $pythonCommand.Source) 'pythonw.exe'
$launcher = Join-Path $PSScriptRoot 'onboard_terminal.py'
if (-not (Test-Path -LiteralPath $python)) {
    throw "机载任务终端运行环境不存在 $python"
}
$arguments = @(('"' + $launcher + '"'), '--local-port', [string]$LocalPort, '--remote-port', [string]$RemotePort)
Start-Process -FilePath $python -ArgumentList $arguments -WorkingDirectory (Split-Path -Parent $PSScriptRoot) -WindowStyle Hidden
