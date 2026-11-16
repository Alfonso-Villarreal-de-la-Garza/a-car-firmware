param(
    [string] $Port = 'COM8',
    [ValidateRange(0, 330)][float] $Rpm = 60,
    [ValidateRange(1, 1000000)][float] $CountsPerRev = 1132.1,
    [ValidateSet(-1, 1)][int] $EncoderSign = 1,
    [ValidateRange(0, 1)][float] $Kp = 0.001,
    [ValidateRange(0, 100)][float] $Ki = 0.0005,
    [ValidateRange(0, 1)][float] $Kd = 0.00001,
    [ValidateRange(0.001, 1)][float] $DutyLimit = 0.25,
    [ValidateRange(1, 120)][int] $Seconds = 5,
    [switch] $ConfigureOnly,
    [switch] $BoundedPidTest,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'
Write-Host 'LF practice profile. Gains are provisional. Verify encoder sign and calibration before applying motor power.'
& (Join-Path $PSScriptRoot 'motor_test.ps1') -Port $Port -Wheel LF -Rpm $Rpm `
    -CountsPerRev $CountsPerRev -EncoderSign $EncoderSign -ForwardPhase 0 `
    -Kp $Kp -Ki $Ki -Kd $Kd -DutyLimit $DutyLimit -Seconds $Seconds `
    -ConfigureOnly:$ConfigureOnly -BoundedPidTest:$BoundedPidTest -Preview:$Preview
