# Starts Celestron Alpaca with Windows, without a window, for the current user only.
#   powershell -ExecutionPolicy Bypass -File tools\autostart.ps1          turn on, or update after a build
#   powershell -ExecutionPolicy Bypass -File tools\autostart.ps1 -Off     turn off
# It can also be switched off in Task Manager, under Startup apps.
param([switch]$Off, [string]$Build = (Join-Path $PSScriptRoot '..\build\Release'))
$ErrorActionPreference = 'Stop'
$startup = [Environment]::GetFolderPath('Startup')
$name = 'celestron-alpaca-background'
$folder = Join-Path $env:LOCALAPPDATA 'celestron-alpaca'
$exe = Join-Path $folder "$name.exe"
$log = Join-Path $folder 'messages.txt'
$shortcut = Join-Path $startup 'Celestron Alpaca.lnk'
$source = Join-Path $Build "$name.exe"
# What it was called at first.
$oldName = 'ssag-alpaca-background'
$oldFolder = Join-Path $env:LOCALAPPDATA 'ssag-alpaca'
$oldShortcut = Join-Path $startup 'StarSense Autoguider camera.lnk'
$oldFiles = $oldShortcut, (Join-Path $oldFolder "$oldName.exe"), (Join-Path $oldFolder 'messages.txt')
if (-not $Off -and -not (Test-Path $source)) { throw "Build the project first: $source was not found." }

function Remove-Files($files) {
    foreach ($file in $files) { if (Test-Path $file) { Remove-Item $file } }
    if ((Test-Path $oldFolder) -and -not (Get-ChildItem $oldFolder -Force)) { Remove-Item $oldFolder }
}

$running = Get-Process $name, $oldName -ErrorAction SilentlyContinue
if ($running) {
    # Disconnecting first stops the mount and the focus motor, and puts the autoguider's own settings back.
    foreach ($device in 'telescope', 'focuser', 'camera') {
        try { Invoke-RestMethod -Method Put -Uri "http://127.0.0.1:11121/api/v1/$device/0/connected" -Body 'Connected=false' -TimeoutSec 20 | Out-Null } catch {}
    }
    $running | Stop-Process -Force
    $running | Wait-Process -Timeout 10
}
if ($Off) {
    Remove-Files ($oldFiles + $shortcut + $exe + $log)
    'Celestron Alpaca no longer starts with Windows. Its settings were kept.'
    return
}
New-Item -ItemType Directory -Force $folder | Out-Null
Copy-Item $source $exe -Force # a copy, so that the project can be rebuilt while it runs
$link = (New-Object -ComObject WScript.Shell).CreateShortcut($shortcut)
$link.TargetPath = $exe
$link.Arguments = "--output `"$log`""
$link.WorkingDirectory = $folder
$link.Description = 'Offers Celestron devices to astronomy programs through ASCOM Alpaca'
$link.Save()
Start-Process $shortcut
Start-Sleep 2
if (-not (Get-Process $name -ErrorAction SilentlyContinue)) { throw "It did not keep running: $(Get-Content $log -Raw)" }
Remove-Files $oldFiles
"Celestron Alpaca is running and will start with Windows. Its messages are in $log"
