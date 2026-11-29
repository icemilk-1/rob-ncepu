param(
  [string]$HostName = "192.168.1.103",
  [string]$User = "ysc",
  [string]$RemoteRoot = "/home/ysc/airace_p6_onboard/source"
)
$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "../..")).Path
Write-Host "同步 Lite2 机载适配层到 $User@$HostName`:$RemoteRoot"
ssh -o ConnectTimeout=5 "$User@$HostName" "mkdir -p $RemoteRoot/deploy $RemoteRoot/host_ui"
if ($LASTEXITCODE -ne 0) { throw "创建 Xavier 部署目录失败" }
scp -r "$root/deploy/lite2_autostart" "$User@$HostName`:$RemoteRoot/deploy/"
if ($LASTEXITCODE -ne 0) { throw "同步 Lite2 安装脚本失败" }
# The live robot owns its calibrated config.json and runtime sessions.
$excludedNames = @("config.json", "__pycache__", ".pytest_cache", ".ruff_cache", "runs", "sessions")
$hostSources = @(Get-ChildItem -LiteralPath "$root/host_ui" -Force |
  Where-Object { $_.Name -notin $excludedNames -and $_.Name -notlike ".venv*" } |
  ForEach-Object { $_.FullName })
scp -r @hostSources "$User@$HostName`:$RemoteRoot/host_ui/"
if ($LASTEXITCODE -ne 0) { throw "Host UI upload failed" }
ssh -o ConnectTimeout=5 "$User@$HostName" "mkdir -p $RemoteRoot/lite2_sim && rm -rf $RemoteRoot/lite2_sim/.venv-host-tests"
if ($LASTEXITCODE -ne 0) { throw "清理机载 lite2_sim 目录失败" }
$simSources = @(Get-ChildItem -LiteralPath "$root/lite2_sim" -Force |
  Where-Object { $_.Name -notin $excludedNames -and $_.Name -notlike ".venv*" } |
  ForEach-Object { $_.FullName })
scp -r @simSources "$User@$HostName`:$RemoteRoot/lite2_sim/"
if ($LASTEXITCODE -ne 0) { throw "同步 Lite2 机载源码失败" }
ssh -t "$User@$HostName" "sudo bash $RemoteRoot/deploy/lite2_autostart/install.sh --deploy-root $RemoteRoot --user $User"
if ($LASTEXITCODE -ne 0) { throw "Xavier 安装命令执行失败" }
