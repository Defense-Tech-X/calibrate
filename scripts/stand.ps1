# Starts the stand for calibrate and checks it is ready:
# vision-host -> vision-client -> (optional) observer, each in its own window,
# then the vision IPC counters must grow and the virtual controller must be present.
# Start VelociDrone yourself; run calibrate from D:\projects\bpla afterwards.
param(
    [ValidateSet('debug', 'release')]
    [string]$Preset = 'debug',
    [switch]$WithObserver,
    [int]$TimeoutSec = 10
)

$ErrorActionPreference = 'Stop'
$Repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$VisionBin = Join-Path $Repo "vision\out\$Preset"

function Read-IpcCounter([string]$Mapping, [int]$Offset) {
    try {
        $file = [System.IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting(
            $Mapping, [System.IO.MemoryMappedFiles.MemoryMappedFileRights]::Read)
    } catch {
        return $null
    }
    try {
        $view = $file.CreateViewAccessor(0, 0, [System.IO.MemoryMappedFiles.MemoryMappedFileAccess]::Read)
        try { return $view.ReadUInt64($Offset) } finally { $view.Dispose() }
    } finally {
        $file.Dispose()
    }
}

function Wait-IpcGrowing([string]$Mapping, [int]$Offset) {
    $deadline = (Get-Date).AddSeconds($TimeoutSec)
    $first = $null
    while ((Get-Date) -lt $deadline) {
        $value = Read-IpcCounter $Mapping $Offset
        if ($null -ne $value) {
            if ($null -eq $first) { $first = $value }
            elseif ($value -gt $first) {
                Write-Host "ok    $Mapping is publishing (sequence $value)"
                return
            }
        }
        Start-Sleep -Milliseconds 200
    }
    if ($null -eq $first) { throw "$Mapping did not appear within $TimeoutSec s" }
    throw "$Mapping exists but its sequence does not grow (is the sim window visible?)"
}

function Start-InWindow([string]$Title, [string]$Exe, [string]$WorkDir) {
    if (-not (Test-Path $Exe)) { throw "$Exe not found; build it first" }
    Start-Process -FilePath $Exe -WorkingDirectory $WorkDir | Out-Null
    Write-Host "start $Title"
}

function Assert-Controller {
    $device = Get-PnpDevice -FriendlyName 'Virtual Drone Controller' -ErrorAction SilentlyContinue |
        Where-Object { $_.Status -eq 'OK' }
    if (-not $device) { throw 'Virtual Drone Controller is not installed or not started (see control\driver)' }
    Write-Host 'ok    Virtual Drone Controller is present'
}

Assert-Controller

if ($null -eq (Read-IpcCounter 'Local\VisionFrame' 32)) {
    Start-InWindow 'vision-host' (Join-Path $VisionBin 'vision-host.exe') $VisionBin
}
Wait-IpcGrowing 'Local\VisionFrame' 32

if ($null -eq (Read-IpcCounter 'Local\VisionPoints.v4' 24)) {
    Start-InWindow 'vision-client' (Join-Path $VisionBin 'vision-client.exe') $VisionBin
}
Wait-IpcGrowing 'Local\VisionPoints.v4' 24

if ($WithObserver) {
    $observer = Join-Path $Repo 'observer'
    Start-Process -FilePath 'cmd.exe' -ArgumentList '/k', 'npm start' -WorkingDirectory $observer | Out-Null
    Write-Host 'start observer'
}

Write-Host "stand ready; from $Repo run: .\calibrate\out\$Preset\calibrate.exe throttle_step"
