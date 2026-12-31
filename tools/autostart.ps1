# Starts the camera program with Windows, without a window, for the current user only.
#   powershell -ExecutionPolicy Bypass -File tools\autostart.ps1          turn on, or update after a build
#   powershell -ExecutionPolicy Bypass -File tools\autostart.ps1 -Off     turn off
# It can also be switched off in Task Manager, under Startup apps.
param([switch]$Off, [string]$Build = (Join-Path $PSScriptRoot '..\build\Release'))
$ErrorActionPreference = 'Stop'
$name = 'ssag-alpaca-background'
$folder = Join-Path $env:LOCALAPPDATA 'ssag-alpaca'
$exe = Join-Path $folder "$name.exe"
$log = Join-Path $folder 'messages.txt'
$shortcut = Join-Path ([Environment]::GetFolderPath('Startup')) 'StarSense Autoguider camera.lnk'
$source = Join-Path $Build "$name.exe"
if (-not $Off -and -not (Test-Path $source)) { throw "Build the project first: $source was not found." }

$running = Get-Process $name -ErrorAction SilentlyContinue
if ($running) {
    # Disconnecting first stops the mount and the focus motor, and puts the autoguider's own settings back.
    foreach ($device in 'telescope', 'focuser', 'camera') {
        try { Invoke-RestMethod -Method Put -Uri "http://127.0.0.1:11121/api/v1/$device/0/connected" -Body 'Connected=false' -TimeoutSec 20 | Out-Null } catch {}
    }
    $running | Stop-Process -Force
    $running | Wait-Process -Timeout 10
}
if ($Off) {
    foreach ($file in $shortcut, $exe, $log) { if (Test-Path $file) { Remove-Item $file } }
    'The camera program no longer starts with Windows. Its settings were kept.'
    return
}
New-Item -ItemType Directory -Force $folder | Out-Null
Copy-Item $source $exe -Force # a copy, so that the project can be rebuilt while it runs
$link = (New-Object -ComObject WScript.Shell).CreateShortcut($shortcut)
$link.TargetPath = $exe
$link.Arguments = "--output `"$log`""
$link.WorkingDirectory = $folder
$link.Description = 'Presents the StarSense Autoguider as an Alpaca camera'
$link.Save()
Start-Process $shortcut
Start-Sleep 2
if (-not (Get-Process $name -ErrorAction SilentlyContinue)) { throw "It did not keep running: $(Get-Content $log -Raw)" }
"The camera program is running and will start with Windows. Its messages are in $log"
