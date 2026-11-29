# maze_trip.ps1
#
# One run, both legs: Start -> Exit, then Exit -> Start, timed, over Bluetooth.
#
# WHY THIS EXISTS
# ---------------
# Brief section 7.2 scores two trips (S = mean of P_exit and P_return), and
# section 5b asks for the second one to use the map from the first.  Doing that
# by hand needs four things in the right order - zero, run, wait, run again
# WITHOUT zeroing - and the last one is the one that gets fumbled, because every
# other script in tools\ starts with a 'Z'.  A 'Z' here would drop the map on
# the floor and the "return" leg would explore from scratch again.
#
# So this script owns the whole sequence:
#
#     Z, Z          zero the pose (the map is dropped - correct, we start fresh)
#     M <exit>      leg 1: explore to the exit cell
#     (wait)        until the car has stopped moving
#     M <start>     leg 2: back to the start cell, MAP KEPT (no Z!)
#     (wait)        until the car has stopped moving
#
# It watches the pose in the telemetry stream to know when a leg is over: the
# downlink has no "maze finished" message (commands are one-way - see
# bt_protocol.h), but the pose is in every DATA frame, and a car that has not
# moved for two seconds has stopped.
#
# WHAT THIS IS NOT: the official timing evidence.  Section 8.3 wants the timer
# and the car number in the same uncut video frame.  These numbers are for the
# operator (and for iterating on speed) - quote them as "PC-measured", never as
# the marked time.
#
#   tools\maze_trip.cmd               5x5 MAZE5: exit 5,1 then home to 1,5
#   tools\maze_trip.cmd 5 1 1 5      the same, spelled out
#   tools\maze_trip.cmd 2 1 2 3      the 3x3 cross: north arm, then home
#
[CmdletBinding()]
param(
    [Parameter(Position = 0)][string]$ExitCell = '5 1',
    [Parameter(Position = 1)][string]$StartCell = '1 5',
    [string]$Port = 'COM10',
    [int]$StillMs = 2000,
    [int]$LegTimeoutS = 150,
    [int]$SettleMs = 700
)

$ErrorActionPreference = 'Stop'

. "$PSScriptRoot\bt_common.ps1"

# ---------------------------------------------------------------------------
# telemetry frame (telemetry.c): AA 55 01 len_lo len_hi | payload | xor
#   payload = heading,gz,ax,ay,count (10 B) + count*2 distances + x,y (4 B)
# so the pose is the last two int16 of the payload, whatever the point count is.
# ---------------------------------------------------------------------------
$Script:Sync0 = 0xAA
$Script:Sync1 = 0x55
$Script:TypeData = 0x01
$Script:Clock = $null

function ConvertFrom-Telemetry {
    param([System.Collections.Generic.List[byte]]$Acc, [ref]$Frames, [ref]$BadCrc)

    $pose = @()
    $i = 0

    while ($i -le ($Acc.Count - 6)) {
        if (($Acc[$i] -ne $Script:Sync0) -or ($Acc[$i + 1] -ne $Script:Sync1) -or
            ($Acc[$i + 2] -ne $Script:TypeData)) {
            $i++
            continue
        }
        $len = [int]$Acc[$i + 3] -bor ([int]$Acc[$i + 4] -shl 8)
        $total = 5 + $len + 1
        if (($len -lt 8) -or ($len -gt 1100)) { $i++; continue }
        if ($Acc.Count -lt ($i + $total)) { break }       # wait for more bytes

        $crc = 0
        for ($k = $i + 2; $k -lt ($i + $total - 1); $k++) { $crc = $crc -bxor $Acc[$k] }
        if ($crc -ne $Acc[$i + $total - 1]) {
            $BadCrc.Value++
            $i++
            continue
        }

        # x at payload offset len-4, y at len-2 (the pose is appended last)
        $xi = $i + 5 + $len - 4
        $x = [int]$Acc[$xi] -bor ([int]$Acc[$xi + 1] -shl 8)
        $y = [int]$Acc[$xi + 2] -bor ([int]$Acc[$xi + 3] -shl 8)
        if ($x -ge 32768) { $x -= 65536 }
        if ($y -ge 32768) { $y -= 65536 }
        $pose = @([int]$x, [int]$y)

        $Frames.Value++
        $i += $total
    }

    if ($i -gt 0) { $Acc.RemoveRange(0, $i) }
    return ,$pose
}

# Read telemetry until the car has stopped moving, or the leg times out.
# Returns: Moved, X, Y, Last (s from the command to the last real movement),
#          Frames, BadCrc, TimedOut, NoMovement.
function Wait-CarStopped {
    param(
        [System.IO.Ports.SerialPort]$Sp,
        [double]$T0,
        [string]$Label,
        [int]$StillMs,
        [int]$TimeoutS,
        [int]$NoMoveS = 20
    )

    $acc = New-Object 'System.Collections.Generic.List[byte]'
    $chunk = New-Object byte[] 4096
    $frames = 0
    $badCrc = 0
    $moved = 0.0
    $lastX = $null
    $lastY = $null
    $lastMoveAt = $T0
    $nextReport = $T0 + 2.0
    $x = 0
    $y = 0

    while ($true) {
        $now = [double]$Script:Clock.Elapsed.TotalSeconds
        $elapsed = $now - $T0

        if ($elapsed -gt [double]$TimeoutS) {
            return [pscustomobject]@{
                Moved = $moved; X = $x; Y = $y; Last = ($lastMoveAt - $T0)
                Frames = $frames; BadCrc = $badCrc; TimedOut = $true; NoMovement = $false
            }
        }
        if (($moved -lt 50.0) -and ($elapsed -gt [double]$NoMoveS)) {
            return [pscustomobject]@{
                Moved = $moved; X = $x; Y = $y; Last = 0.0
                Frames = $frames; BadCrc = $badCrc; TimedOut = $false; NoMovement = $true
            }
        }

        try {
            $n = $Sp.Read($chunk, 0, $chunk.Length)
            if ($n -gt 0) {
                $acc.AddRange([byte[]]$chunk[0..($n - 1)])
            }
        }
        catch [System.TimeoutException] { }
        catch { break }

        $pose = ConvertFrom-Telemetry -Acc $acc -Frames ([ref]$frames) -BadCrc ([ref]$badCrc)
        if ($pose.Count -eq 2) {
            $x = $pose[0]
            $y = $pose[1]
            if ($null -eq $lastX) {
                $lastX = $x
                $lastY = $y
                $lastMoveAt = $now
            }
            elseif (([Math]::Abs($x - $lastX) -gt 3) -or ([Math]::Abs($y - $lastY) -gt 3)) {
                $moved += [Math]::Sqrt([double](($x - $lastX) * ($x - $lastX) + ($y - $lastY) * ($y - $lastY)))
                $lastX = $x
                $lastY = $y
                $lastMoveAt = $now
            }
        }

        if (($moved -gt 50.0) -and ((($now - $lastMoveAt) * 1000.0) -ge $StillMs)) {
            return [pscustomobject]@{
                Moved = $moved; X = $x; Y = $y; Last = ($lastMoveAt - $T0)
                Frames = $frames; BadCrc = $badCrc; TimedOut = $false; NoMovement = $false
            }
        }

        if ($now -ge $nextReport) {
            Write-Host ("  [{0}] t={1,5:F1}s x={2,5} y={3,5} moved {4,5:F0} mm" -f $Label, $elapsed, $x, $y, $moved) -ForegroundColor DarkGray
            $nextReport = $now + 2.0
        }

        Start-Sleep -Milliseconds 20
    }

    return [pscustomobject]@{
        Moved = $moved; X = $x; Y = $y; Last = ($lastMoveAt - $T0)
        Frames = $frames; BadCrc = $badCrc; TimedOut = $true; NoMovement = $false
    }
}

function ConvertTo-Cell([string]$Text) {
    $p = ($Text.Trim() -replace ',', ' ' -split '\s+') | Where-Object { $_ -ne '' }
    if ($p.Count -ne 2) { throw ('a cell is "col row", got: ' + $Text) }
    return @([int]$p[0], [int]$p[1])
}

# brief section 7.2: P = clamp(100 * (120 - T) / 90, 0, 100)
function Get-Score([double]$T) {
    if ($T -le 0) { return 0.0 }
    $p = 100.0 * (120.0 - $T) / 90.0
    if ($p -lt 0.0) { $p = 0.0 }
    if ($p -gt 100.0) { $p = 100.0 }
    return $p
}

# ---------------------------------------------------------------------------
$exit = ConvertTo-Cell $ExitCell
$start = ConvertTo-Cell $StartCell
if (($exit[0] -eq $start[0]) -and ($exit[1] -eq $start[1])) {
    Write-Host 'exit and start cells are the same - nothing to drive' -ForegroundColor Yellow
    exit 2
}

Write-Host ''
Write-Host '  ROUND TRIP (brief 7.2): Start -> Exit -> Start, map kept for the return' -ForegroundColor Cyan
Write-Host ("  exit cell {0},{1}   start cell {2},{3}   port {4}" -f $exit[0], $exit[1], $start[0], $start[1], $Port) -ForegroundColor DarkGray
Write-Host '  the car must be standing in the START cell, facing the maze, before this starts' -ForegroundColor Yellow
Write-Host '  USB may stay plugged in for the log; unplug it for the product video' -ForegroundColor DarkGray
Write-Host ''

$sp = Open-BtPort -Port $Port
if ($null -eq $sp) { exit 2 }

try {
    if (-not (Write-BtLinkReport -Port $sp -Ms 500)) {
        Write-Host 'NOT running: the telemetry link is dead (there would be no pose to time against).' -ForegroundColor Red
        exit 3
    }

    # ---- zero -------------------------------------------------------------
    # Twice: the first write after an SPP open is sometimes swallowed, and a run
    # that starts from last time's pose is worse than no run at all.
    $sp.Write("Z`n")
    Start-Sleep -Milliseconds 250
    $sp.Write("Z`n")
    Start-Sleep -Milliseconds $SettleMs
    Write-Host 'sent: Z (twice) - pose zeroed, maze map dropped' -ForegroundColor Green

    $Script:Clock = [System.Diagnostics.Stopwatch]::StartNew()

    # ---- leg 1: explore to the exit ---------------------------------------
    $t0 = [double]$Script:Clock.Elapsed.TotalSeconds
    $sp.Write(('M {0} {1}' -f $exit[0], $exit[1]) + "`n")
    Write-Host ''
    Write-Host ("LEG 1  M {0} {1}   (Start -> Exit)" -f $exit[0], $exit[1]) -ForegroundColor Cyan
    $r1 = Wait-CarStopped -Sp $sp -T0 $t0 -Label 'leg1' -StillMs $StillMs -TimeoutS $LegTimeoutS

    if ($r1.NoMovement) {
        Write-Host 'leg 1: the car never moved.' -ForegroundColor Red
        Write-Host '  most likely the collision gate is vetoing - look at COM8 for "[guard] veto: result N"' -ForegroundColor Yellow
        Write-Host '  (result 1 = obstacle in the envelope, 2 = missing coverage, 3 = stale scan)' -ForegroundColor DarkGray
        $sp.Write("S`n")
        exit 4
    }
    if ($r1.TimedOut) {
        Write-Host ("leg 1 timed out after {0} s, moved {1:F0} mm - stopping" -f $LegTimeoutS, $r1.Moved) -ForegroundColor Red
        $sp.Write("S`n")
        exit 4
    }
    Write-Host ("leg 1 done: {0:F1} s, moved {1:F0} mm, end ({2},{3})" -f $r1.Last, $r1.Moved, $r1.X, $r1.Y) -ForegroundColor Green

    Start-Sleep -Milliseconds 300

    # ---- leg 2: back home, NO Z -------------------------------------------
    $t0 = [double]$Script:Clock.Elapsed.TotalSeconds
    $sp.Write(('M {0} {1}' -f $start[0], $start[1]) + "`n")
    Write-Host ''
    Write-Host ("LEG 2  M {0} {1}   (Exit -> Start, map kept - no Z)" -f $start[0], $start[1]) -ForegroundColor Cyan
    $r2 = Wait-CarStopped -Sp $sp -T0 $t0 -Label 'leg2' -StillMs $StillMs -TimeoutS $LegTimeoutS

    if ($r2.NoMovement) {
        Write-Host 'leg 2: the car never moved.' -ForegroundColor Red
        Write-Host '  check COM8: "[maze] map: ... carried over" and any "[guard] veto" / "no route" line' -ForegroundColor Yellow
        $sp.Write("S`n")
        exit 4
    }
    if ($r2.TimedOut) {
        Write-Host ("leg 2 timed out after {0} s, moved {1:F0} mm - stopping" -f $LegTimeoutS, $r2.Moved) -ForegroundColor Red
        $sp.Write("S`n")
        exit 4
    }
    Write-Host ("leg 2 done: {0:F1} s, moved {1:F0} mm, end ({2},{3})" -f $r2.Last, $r2.Moved, $r2.X, $r2.Y) -ForegroundColor Green

    # ---- summary ----------------------------------------------------------
    $p1 = Get-Score $r1.Last
    $p2 = Get-Score $r2.Last
    $s = 0.5 * ($p1 + $p2)
    $d = [Math]::Sqrt([double](([double]$r2.X * $r2.X) + ([double]$r2.Y * $r2.Y)))

    Write-Host ''
    Write-Host '----------------------------------------------------------------' -ForegroundColor DarkGray
    Write-Host ' ROUND TRIP SUMMARY (PC-measured, NOT the official timing video)' -ForegroundColor White
    Write-Host '----------------------------------------------------------------' -ForegroundColor DarkGray
    Write-Host ("  leg 1  Start -> Exit   {0,6:F1} s   P = {1,5:F1}" -f $r1.Last, $p1) -ForegroundColor White
    Write-Host ("  leg 2  Exit -> Start   {0,6:F1} s   P = {1,5:F1}" -f $r2.Last, $p2) -ForegroundColor White
    Write-Host ("  S_bench = mean of the two = {0,5:F1}   (brief 7.2: P = 100*(120-T)/90)" -f $s) -ForegroundColor Cyan
    Write-Host ''
    if ($d -le 100.0) {
        Write-Host ("  end pose ({0},{1}): the axle is {2:F0} mm from the start cell centre (<= 100 mm, PASS)" -f $r2.X, $r2.Y, $d) -ForegroundColor Green
    }
    else {
        Write-Host ("  end pose ({0},{1}): the axle is {2:F0} mm from the start cell centre (<= 100 mm, FAIL)" -f $r2.X, $r2.Y, $d) -ForegroundColor Red
    }
    Write-Host ("  telemetry: {0} + {1} frames, CRC errors {2} + {3}" -f $r1.Frames, $r2.Frames, $r1.BadCrc, $r2.BadCrc) -ForegroundColor DarkGray
    Write-Host ''
    Write-Host '  Cross-check COM8 (USB) - the two headers must read:' -ForegroundColor Yellow
    Write-Host '    leg 1: [maze] map: N edges starts empty (new field or pose zeroed)' -ForegroundColor DarkGray
    Write-Host '    leg 2: [maze] map: N edges carried over from the previous run'      -ForegroundColor DarkGray
    Write-Host '  If leg 2 says "starts empty", the map did not survive and this was' -ForegroundColor Yellow
    Write-Host '  two independent trips, not a round trip.'                          -ForegroundColor Yellow
}
finally
{
    try { $sp.Write("S`n"); Start-Sleep -Milliseconds 200 } catch { }
    try { $sp.Close(); $sp.Dispose() } catch { }
}
exit 0
