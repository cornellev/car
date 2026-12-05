<#
.SYNOPSIS
BENCH ONLY: drive the throttle output and the steering motor with the safety
interlocks off, then put the board back in vehicle mode (the bench_drive.sh
equivalent).

.DESCRIPTION
Switches the board to bench mode (mode.py bench), whose throttle ignores
calibration, sensor and fault interlocks (brake > 5% and the comms timeout
still cut it), and whose steering runs open loop: stick deflection sets the
motor's speed (up to BENCH_STEER_MAX_STEPS_PER_S) and direction, centered
stops it, no travel limits. The brake motor does the same from the right stick
(up = toward applied, down = toward released). Wheels off the ground and both
motors uncoupled. Quitting teleop (Q or Ctrl+C) switches back to vehicle mode.
Closing the window instead skips that: run mode.py vehicle afterwards, or
power-cycle the board (it always starts in vehicle mode). Each switch reboots
the RP2040 (clutches released) and needs the wheels still.

.EXAMPLE
.\bench_drive.ps1
.\bench_drive.ps1 --input keyboard     # extra arguments go to teleop.py
.\bench_drive.ps1 -Port COM5           # also passed to teleop.py
#>
param(
    # Default: the RP2040's COM port, auto-detected by mode.py and teleop.py.
    [string]$Port,
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$TeleopArgs
)

$ErrorActionPreference = "Stop"
# $PSScriptRoot is empty in param() defaults on Windows PowerShell 5.1.
$here = Split-Path -Parent $MyInvocation.MyCommand.Path

Write-Host @"
BENCH MODE: throttle interlocks OFF, steering and brake motors open loop with NO limits.
  - drive wheels off the ground, nobody near them
  - steering motor NOT coupled to the column (it would drive into the stops)
  - brake motor NOT coupled to the pedal, or watch it (right stick drives it, no limits)
  - e-stop within reach
"@
if ((Read-Host "Type BENCH to continue") -cne "BENCH") { Write-Host "cancelled"; exit 1 }

$python = Join-Path $here ".venv\Scripts\python.exe"
if (-not (Test-Path $python)) { $python = "python" }
$modePy = Join-Path $here "mode.py"
$portArgs = @()
if ($Port) { $portArgs = @("--port", $Port) }
if (-not $TeleopArgs) { $TeleopArgs = @() }

# Inside try, so a switch that half-worked is undone too.
try {
    & $python $modePy bench @portArgs
    if ($LASTEXITCODE -ne 0) { throw "couldn't switch to bench mode (see above)" }
    & $python (Join-Path $here "teleop.py") --max-speed 10 --speed-step 1 @portArgs @TeleopArgs
} finally {
    # mode.py keeps asking for 10 s: the firmware refuses for 3 s after the throttle was on.
    Write-Host "switching back to vehicle mode"
    & $python $modePy vehicle @portArgs
    if ($LASTEXITCODE -ne 0) {
        Write-Warning "SWITCH BACK FAILED: run mode.py vehicle, or power-cycle the board"
    }
}
