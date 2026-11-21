# Creates a per-user desktop shortcut without administrator rights.
param(
  [string]$Token = '',
  [string]$HostAddress = '192.168.1.103',
  [int]$Port = 8720
)
$ErrorActionPreference = 'Stop'
$base = "http://${HostAddress}:${Port}"
if ([string]::IsNullOrWhiteSpace($Token)) {
  $url = $base
} else {
  $url = "$base/?token=$([uri]::EscapeDataString($Token))"
}
$shell = New-Object -ComObject WScript.Shell
$desktop = [Environment]::GetFolderPath('Desktop')
if ([string]::IsNullOrWhiteSpace($desktop) -or -not (Test-Path -LiteralPath $desktop)) {
  $desktop = Join-Path $env:USERPROFILE 'OneDrive\Desktop'
}
if (-not (Test-Path -LiteralPath $desktop)) { New-Item -ItemType Directory -Path $desktop -Force | Out-Null }
$shortcutName = 'Lite2' + [char]0x63A7 + [char]0x5236 + [char]0x53F0 + '.lnk'
$link = $shell.CreateShortcut((Join-Path $desktop $shortcutName))
$link.TargetPath = $env:ComSpec
$link.Arguments = '/c start "" "' + $url + '"'
$link.WorkingDirectory = $desktop
$link.Description = 'Open Lite2 onboard console'
$link.IconLocation = "$env:SystemRoot\System32\imageres.dll,109"
$link.Save()
Write-Host "Shortcut created: $($link.FullName)"
Write-Host "URL: $url"