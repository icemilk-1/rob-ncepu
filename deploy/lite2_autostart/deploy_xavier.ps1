param(
  [string]$HostName = "192.168.1.103",
  [string]$User = "ysc",
  [string]$RemoteRoot = "/home/ysc/airace_p6_onboard/source"
)
$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "../..")).Path
Write-Host "同步 Lite2 机载适配层到 $User@$HostName`:$RemoteRoot"
ssh -o ConnectTimeout=5 "$User@$HostName" "mkdir -p $RemoteRoot/onboard_lite $RemoteRoot/deploy/lite2_autostart"
scp -r "$root/onboard_lite" "$root/deploy/lite2_autostart" "$root/host_ui" "$root/lite2_sim" "$root/lite2_console" "$User@$HostName`:$RemoteRoot/"
ssh "$User@$HostName" "chmod +x $RemoteRoot/deploy/lite2_autostart/*.sh; AIRACE_SOURCE_ROOT=$RemoteRoot $RemoteRoot/deploy/lite2_autostart/install.sh"
