param(
    [string] $Port = 'COM6',
    [Parameter(Mandatory)][ValidateSet('LF', 'RF', 'LB', 'RB')][string] $Wheel,
    [Parameter(Mandatory)][ValidateRange(-330, 330)][float] $Rpm,
    [Parameter(Mandatory)][ValidateRange(1, 1000000)][float] $CountsPerRev,
    [Parameter(Mandatory)][ValidateSet(-1, 1)][int] $EncoderSign,
    [Parameter(Mandatory)][ValidateSet(0, 1)][int] $ForwardPhase,
    [Parameter(Mandatory)][ValidateRange(0, 1)][float] $Kp,
    [ValidateRange(0, 100)][float] $Ki = 0,
    [ValidateRange(0, 1)][float] $Kd = 0,
    [ValidateRange(0, 1)][float] $Feedforward = 0,
    [ValidateRange(0.001, 1)][float] $DutyLimit = 0.25,
    [ValidateRange(0.001, 1)][float] $DerivativeFilterSeconds = 0.03,
    [ValidateRange(1, 120)][int] $Seconds = 5,
    [ValidateRange(0, 5)][int] $PostStopSeconds = 1,
    [switch] $ConfigureOnly,
    [switch] $DiagnosticPulse,
    [switch] $BoundedPidTest,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'
$culture = [Globalization.CultureInfo]::InvariantCulture
if ($DutyLimit -gt 0.5) {
    $pulseAllowed = $DiagnosticPulse -and $Seconds -le 3 -and
        $Kp -eq 0 -and $Ki -eq 0 -and $Kd -eq 0 -and $Feedforward -gt 0
    $pidAllowed = $BoundedPidTest -and $Wheel -eq 'LF' -and $Seconds -le 10 -and
        ($Kp -gt 0 -or $Ki -gt 0 -or $Kd -gt 0)
    if ($ConfigureOnly -or !($pulseAllowed -or $pidAllowed)) {
        throw 'Duty above 50% requires a feedforward-only DiagnosticPulse of at most three seconds, or an LF BoundedPidTest of at most ten seconds. Firmware profile limits still apply.'
    }
}
$values = @($CountsPerRev, $EncoderSign, $ForwardPhase, $Kp, $Ki, $Kd,
            $Feedforward, $DutyLimit, $DerivativeFilterSeconds)
foreach ($value in @($Rpm) + $values) {
    if ([double]::IsNaN($value) -or [double]::IsInfinity($value)) {
        throw 'All references and configuration values must be finite.'
    }
}
if ($Rpm -ne 0 -and $Kp -eq 0 -and $Feedforward -eq 0) {
    throw 'A nonzero reference requires Kp or feedforward.'
}
$text = ($values | ForEach-Object { $_.ToString($culture) }) -join ' '
$configCommand = "CFG $Wheel " + $text
$targets = @('0', '0', '0', '0')
$index = [Array]::IndexOf(@('LF', 'RF', 'LB', 'RB'), $Wheel)
$targets[$index] = $Rpm.ToString($culture)
$setCommand = 'SET ' + ($targets -join ' ')
if ($Preview) {
    'STOP'
    $configCommand
    if (!$ConfigureOnly) {
        'Wait for at least 500 ms of valid standstill feedback.'
        $setCommand
        'ARM'
        ('Repeat every 100 ms for ' + $Seconds + ' s: ' + $setCommand)
    }
    'STOP'
    return
}
$serial = [IO.Ports.SerialPort]::new($Port, 230400, 'None', 8, 'One')
$serial.ReadTimeout = 100
$serial.WriteTimeout = 200
$serial.NewLine = [string][char]10
$logDirectory = Join-Path (Split-Path $PSScriptRoot) 'captures'
$null = New-Item -ItemType Directory -Path $logDirectory -Force
$logPath = Join-Path $logDirectory ('motor_' + $Wheel + '_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.log')
$log = [IO.StreamWriter]::new($logPath)
$clock = [Diagnostics.Stopwatch]::StartNew()

function Receive-Line([bool] $CheckFaults = $true) {
    try {
        $line = $serial.ReadLine().Trim()
        $log.WriteLine($line)
        if ($line.StartsWith('control ')) {
            Write-Host $line
            if ($CheckFaults -and $line -notmatch 'faults=0 drivers=0') { throw "Motor fault: $line" }
        }
        if ($line.StartsWith('loop ')) { Write-Host $line }
        return $line
    }
    catch [TimeoutException] {
        return ''
    }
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
    Send-Command $configCommand
    $standstillDeadline = $clock.ElapsedMilliseconds + 1000
    while ($clock.ElapsedMilliseconds -lt $standstillDeadline) { $null = Receive-Line }
    if (!$ConfigureOnly) {
        Send-Command $setCommand
        Send-Command 'ARM'
        $end = $clock.ElapsedMilliseconds + $Seconds * 1000
        $nextHeartbeat = $clock.ElapsedMilliseconds
        while ($clock.ElapsedMilliseconds -lt $end) {
            if ($clock.ElapsedMilliseconds -ge $nextHeartbeat) {
                Send-Command $setCommand
                $nextHeartbeat = $clock.ElapsedMilliseconds + 100
            }
            $null = Receive-Line
        }
    }
}
finally {
    if ($serial.IsOpen) {
        $stopAcknowledged = $false
        try {
            Send-Command 'STOP' $false
            $stopAcknowledged = $true
        } catch { Write-Warning 'STOP was not acknowledged. Keep clear until the 500 ms firmware command timeout has expired.' }
        if ($stopAcknowledged) {
            try {
                $postStopDeadline = $clock.ElapsedMilliseconds + $PostStopSeconds * 1000
                while ($clock.ElapsedMilliseconds -lt $postStopDeadline) { $null = Receive-Line $false }
            } catch { Write-Warning 'STOP was acknowledged, but post-stop telemetry capture was interrupted.' }
        }
    }
    $serial.Dispose()
    $log.Dispose()
    $clock.Stop()
    Write-Host "Capture saved at $logPath"
}
