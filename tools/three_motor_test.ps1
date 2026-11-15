param(
    [string] $Port = 'COM6',
    [Parameter(Mandatory)][ValidateCount(3, 3)][ValidateRange(0, 330)][float[]] $Rpm,
    [Parameter(Mandatory)][ValidateCount(3, 4)][ValidateRange(1, 1000000)][float[]] $CountsPerRev,
    [Parameter(Mandatory)][ValidateCount(3, 4)][ValidateSet(-1, 1)][int[]] $EncoderSign,
    [Parameter(Mandatory)][ValidateCount(3, 3)][ValidateRange(0, 1)][float[]] $Kp,
    [Parameter(Mandatory)][ValidateCount(3, 3)][ValidateRange(0, 100)][float[]] $Ki,
    [Parameter(Mandatory)][ValidateCount(3, 3)][ValidateRange(0, 1)][float[]] $Kd,
    [ValidateCount(3, 3)][ValidateRange(0, 1)][float[]] $Feedforward = @(0, 0, 0),
    [ValidateRange(0.001, 0.5)][float] $DutyLimit = 0.25,
    [ValidateRange(0.001, 1)][float] $DerivativeFilterSeconds = 0.03,
    [ValidateRange(1, 120)][int] $Seconds = 5,
    [switch] $RearPair,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'
$culture = [Globalization.CultureInfo]::InvariantCulture
$wheels = @('LF', 'RF', 'LB', 'RB')
$encoderCount = if ($RearPair) { 4 } else { 3 }
if ($CountsPerRev.Count -ne $encoderCount -or $EncoderSign.Count -ne $encoderCount) {
    throw "This profile requires $encoderCount encoder calibrations and signs."
}
$configCommands = @()
for ($index = 0; $index -lt $encoderCount; $index++) {
    $controllerIndex = [Math]::Min($index, 2)
    $values = @($CountsPerRev[$index], $EncoderSign[$index], 0,
                $Kp[$controllerIndex], $Ki[$controllerIndex], $Kd[$controllerIndex], $Feedforward[$controllerIndex],
                $DutyLimit, $DerivativeFilterSeconds)
    foreach ($value in $values) {
        if ([double]::IsNaN($value) -or [double]::IsInfinity($value)) {
            throw 'All configuration values must be finite.'
        }
    }
    if ([float]::IsNaN($Rpm[$controllerIndex]) -or [float]::IsInfinity($Rpm[$controllerIndex])) {
        throw 'All references must be finite.'
    }
    if ($Rpm[$controllerIndex] -gt 0 -and $Kp[$controllerIndex] -eq 0 -and $Feedforward[$controllerIndex] -eq 0) {
        throw ('A positive reference requires Kp or feedforward for ' + $wheels[$index])
    }
    $text = ($values | ForEach-Object { $_.ToString($culture) }) -join ' '
    $configCommands += ('CFG ' + $wheels[$index] + ' ' + $text)
}
$fourthReference = if ($RearPair) { $Rpm[2].ToString($culture) } else { '0' }
$setCommand = 'SET ' + (($Rpm | ForEach-Object { $_.ToString($culture) }) -join ' ') + ' ' + $fourthReference

if ($Preview) {
    'STOP'
    $configCommands
    'Wait for at least 500 ms of valid standstill feedback.'
    $setCommand
    'ARM'
    ('Repeat every 100 ms for ' + $Seconds + ' s: ' + $setCommand)
    'STOP'
    return
}

$serial = [IO.Ports.SerialPort]::new($Port, 230400, 'None', 8, 'One')
$serial.ReadTimeout = 100
$serial.WriteTimeout = 200
$serial.NewLine = [string][char]10
$logDirectory = Join-Path (Split-Path $PSScriptRoot) 'captures'
$null = New-Item -ItemType Directory -Path $logDirectory -Force
$logPath = Join-Path $logDirectory ('motors_LF_RF_LB_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.log')
$log = [IO.StreamWriter]::new($logPath)
$clock = [Diagnostics.Stopwatch]::StartNew()

function Receive-Line([bool] $CheckFaults = $true) {
    try {
        $line = $serial.ReadLine().Trim()
        $log.WriteLine($line)
        if ($line.StartsWith('control ')) {
            Write-Host $line
            if ($CheckFaults -and $line -notmatch 'faults=0 drivers=0') {
                throw "Motor fault: $line"
            }
        }
        return $line
    }
    catch [TimeoutException] { return '' }
}

function Send-Command([string] $Command, [bool] $CheckFaults = $true) {
    $log.WriteLine('> ' + $Command)
    $serial.WriteLine($Command)
    $deadline = $clock.ElapsedMilliseconds + 1000
    while ($clock.ElapsedMilliseconds -lt $deadline) {
        $line = Receive-Line $CheckFaults
        if ($line -eq 'ack OK') { return }
        if ($line -eq 'ack ERROR') { throw "Command rejected: $Command" }
    }
    throw "No acknowledgement: $Command"
}

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    Send-Command 'STOP' $false
    foreach ($command in $configCommands) { Send-Command $command }
    $deadline = $clock.ElapsedMilliseconds + 1000
    while ($clock.ElapsedMilliseconds -lt $deadline) { $null = Receive-Line }
    Send-Command $setCommand
    Send-Command 'ARM'
    $end = $clock.ElapsedMilliseconds + 1000 * $Seconds
    $nextHeartbeat = $clock.ElapsedMilliseconds
    while ($clock.ElapsedMilliseconds -lt $end) {
        if ($clock.ElapsedMilliseconds -ge $nextHeartbeat) {
            Send-Command $setCommand
            $nextHeartbeat = $clock.ElapsedMilliseconds + 100
        }
        $null = Receive-Line
    }
}
finally {
    if ($serial.IsOpen) {
        try {
            Send-Command 'STOP' $false
        }
        catch {
            Write-Warning 'STOP was not acknowledged. Keep clear until the 500 ms firmware command timeout has expired.'
        }
    }
    $serial.Dispose()
    $log.Dispose()
    $clock.Stop()
    Write-Host "Capture saved at $logPath"
}
