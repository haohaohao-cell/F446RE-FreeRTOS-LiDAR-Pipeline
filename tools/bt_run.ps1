# Zero the pose and send a maze cell target over Bluetooth.
[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [string]$Target = '',
    [string]$Port = 'COM10',
    [int]$SettleMs = 700,
    [switch]$Maze
)

$ErrorActionPreference = 'Stop'

. "$PSScriptRoot\bt_common.ps1"

if (-not $Maze)
{
    Write-Host 'Use maze_run.cmd "col row". The firmware accepts maze cells.' -ForegroundColor Yellow
    exit 2
}

$command = 'M'
if ($Target.Trim() -ne '') {
    $parts = $Target.Trim() -replace ',', ' ' -split '\s+'
    $col = 0
    $row = 0
    if ($parts.Count -ne 2 -or
        -not [int]::TryParse($parts[0], [ref]$col) -or
        -not [int]::TryParse($parts[1], [ref]$row) -or
        $col -lt 1 -or $col -gt 32 -or $row -lt 1 -or $row -gt 32) {
        throw 'Target must contain a column and row between 1 and 32.'
    }
    $command = "M $col $row"
}

$sp = Open-BtPort -Port $Port
if ($null -eq $sp)
{
    exit 2
}

$ok = $false
try
{
    # Prove the link carries bytes before spending the operator's trust on it.
    $linkOk = Write-BtLinkReport -Port $sp -Ms 500
    if (-not $linkOk)
    {
        Write-Host ''
        Write-Host 'NOT sending the drive command on a dead link.' -ForegroundColor Red
        Write-Host 'Double-click again in a few seconds; if it stays dead, check the module LED.' -ForegroundColor Yellow
        exit 3
    }

    # Send Z twice for the Bluetooth link startup.
    $sp.Write("Z`n")
    Start-Sleep -Milliseconds 250
    $sp.Write("Z`n")
    Write-Host 'sent: Z (twice - pose + path zeroed)' -ForegroundColor Green
    Start-Sleep -Milliseconds $SettleMs

    $sp.Write($command + [char]10)
    Write-Host "sent: $command" -ForegroundColor Green

    Start-Sleep -Milliseconds 400
    $ok = $true
}
finally
{
    try { $sp.Close(); $sp.Dispose() } catch { }
}

if (-not $ok) { exit 2 }
exit 0
