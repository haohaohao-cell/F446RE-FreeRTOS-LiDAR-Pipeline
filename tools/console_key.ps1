# console_key.ps1
#
# Send arbitrary single-key commands to the firmware's debug console over
# USART2 (ST-Link VCP) and capture whatever it prints back.
#
# WHY THIS EXISTS
# ---------------
# app_rtos.c console_poll() consumes ONE byte per 50 ms slot, so every console
# command in this project is a single character ('d', 'e', 'k', 'i', ...).
# serial_console.ps1 can send them, but only from an interactive keyboard - it
# checks [Console]::IsInputRedirected and stays read-only when driven by a
# script.  bench_p0.ps1 can send them but only inside its own fixed sequences.
# That leaves the operator hand-typing into a console window and copying lines
# out, which is exactly how numbers get lost between the car and the report.
#
# This script is the missing primitive: an ordered list of (key, wait) pairs,
# everything printed between keys captured to one log file.
#
# Usage:
#     tools\console_key.cmd "d"                 one key, 1 s of output
#     tools\console_key.cmd "h:600,e:400"       help, then read the encoders
#     tools\console_key.cmd "c:400,e:300,f:1500,e:600,x:300"
#
#     Each item is  KEY[:WAIT_MS]  where WAIT_MS is how long to listen AFTER
#     that key before sending the next one (default 400 ms).  The whole
#     conversation is saved under tools\logs\.
#
# NOTE ON TIMING: the burst commands ('f'/'b'/'l'/'r') drive the wheels for
# BENCH_HOLD_MS = 1500 ms (app_rtos.c).  To read the encoders WHILE the wheels
# are still turning, put the 'e' less than ~1400 ms after the burst key - which
# is why bench_p0.ps1 (it reads 'e' 1920 ms later) always reports rpm 0.
[CmdletBinding()]
param(
    [Parameter(Position = 0)]
    [string]$Keys   = "h",
    [string]$Port   = "COM8",
    [int]   $Baud   = 115200,
    [int]   $TailMs = 1000,
    [int]   $DefaultWaitMs = 400
)

$ErrorActionPreference = "Stop"

$logDir = Join-Path $PSScriptRoot "logs"
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$logPath = Join-Path $logDir (("console_keys_{0:yyyyMMdd_HHmmss}.txt" -f (Get-Date)))

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud, "None", 8, "One")
$sp.ReadTimeout = 200
try { $sp.Open() } catch { throw ("cannot open {0}: {1}" -f $Port, $_.Exception.Message) }
$sp.DiscardInBuffer()

$log = New-Object System.Collections.Generic.List[string]

function Pump {
    # Read for Ms milliseconds, print complete lines and keep them in $log.
    param([int]$Ms)
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $buf = ""
    while ($sw.ElapsedMilliseconds -lt $Ms) {
        $chunk = ""
        try { $chunk = $sp.ReadExisting() } catch { $chunk = "" }
        if ($chunk.Length -gt 0) { $buf += $chunk }
        while (($i = $buf.IndexOf("`n")) -ge 0) {
            $line = $buf.Substring(0, $i).TrimEnd("`r")
            $buf = $buf.Substring($i + 1)
            if ($line.Length -eq 0) { continue }
            $log.Add($line)
            if ($line -match '^\[1s\]') { Write-Host $line -ForegroundColor DarkGray }
            elseif ($line -match '^\[cmd\]|^\[enc\]|^\[i2c\]|^\[btn\]|^\[bench\]') { Write-Host $line -ForegroundColor Magenta }
            else { Write-Host $line }
        }
        if ($chunk.Length -eq 0) { Start-Sleep -Milliseconds 15 }
    }
    if ($buf.Length -gt 0) { $log.Add($buf); Write-Host $buf }
}

Write-Host ("console_key | {0} @ {1} 8N1 | keys '{2}'" -f $Port, $Baud, $Keys) -ForegroundColor White

try {
    foreach ($item in ($Keys -split ',')) {
        $part = $item.Trim()
        if ($part.Length -eq 0) { continue }
        $kv   = $part -split ':'
        $key  = $kv[0].Trim()
        $wait = $DefaultWaitMs
        if ($kv.Count -gt 1) { $wait = [int]$kv[1].Trim() }
        if ($key.Length -eq 0) { continue }

        $sp.Write($key)
        Write-Host ("  >> '{0}'  (listen {1} ms)" -f $key, $wait) -ForegroundColor DarkYellow
        Pump -Ms $wait
    }

    if ($TailMs -gt 0) {
        Write-Host ("  .. tail {0} ms" -f $TailMs) -ForegroundColor DarkGray
        Pump -Ms $TailMs
    }
}
finally {
    try { $sp.Close(); $sp.Dispose() } catch { }
    [System.IO.File]::WriteAllLines($logPath, $log, (New-Object System.Text.UTF8Encoding($false)))
    Write-Host ("log -> {0}" -f $logPath) -ForegroundColor DarkGray
}
