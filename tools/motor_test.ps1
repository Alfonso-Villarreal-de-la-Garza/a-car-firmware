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
    [ValidateRange(0.001, 0.5)][float] $DutyLimit = 0.3,
    [ValidateRange(0.001, 1)][float] $DerivativeFilterSeconds = 0.03,
    [ValidateRange(1, 120)][int] $Seconds = 5
)

$ErrorActionPreference = 'Stop'
$culture = [Globalization.CultureInfo]::InvariantCulture
$serial = [IO.Ports.SerialPort]::new($Port, 230400, 'None', 8, 'One')
$serial.ReadTimeout = 100
$serial.WriteTimeout = 200
$serial.NewLine = [string][char]10
$logDirectory = Join-Path (Split-Path $PSScriptRoot) 'captures'
$null = New-Item -ItemType Directory -Path $logDirectory -Force
$logPath = Join-Path $logDirectory ('motor_' + $Wheel + '_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.log')
$log = [IO.StreamWriter]::new($logPath)

function Receive-Line {
    try {
        $line = $serial.ReadLine().Trim()
        $log.WriteLine($line)
        if ($line.StartsWith('control ')) {
            Write-Host $line
            if ($line -notmatch 'faults=0 drivers=0') { throw "Motor fault: $line" }
        }
        return $line
    }
    catch [TimeoutException] {
        return ''
    }
}

function Send-Command([string] $Command) {
    $log.WriteLine('> ' + $Command)
    $serial.WriteLine($Command)
    $deadline = [DateTime]::UtcNow.AddSeconds(1)
    while ([DateTime]::UtcNow -lt $deadline) {
        $line = Receive-Line
        if ($line -eq 'ack OK') { return }
        if ($line -eq 'ack ERROR') { throw "Command rejected: $Command" }
    }
    throw "No acknowledgement: $Command"
}

try {
    $serial.Open()
    $serial.DiscardInBuffer()
    Send-Command 'STOP'
    $values = @($CountsPerRev, $EncoderSign, $ForwardPhase, $Kp, $Ki, $Kd,
                $Feedforward, $DutyLimit, $DerivativeFilterSeconds)
    $text = ($values | ForEach-Object { $_.ToString($culture) }) -join ' '
    Send-Command ("CFG $Wheel " + $text)
    $standstillDeadline = [DateTime]::UtcNow.AddSeconds(1)
    while ([DateTime]::UtcNow -lt $standstillDeadline) { $null = Receive-Line }
    $targets = @('0', '0', '0', '0')
    $index = [Array]::IndexOf(@('LF', 'RF', 'LB', 'RB'), $Wheel)
    $targets[$index] = $Rpm.ToString($culture)
    $setCommand = 'SET ' + ($targets -join ' ')
    Send-Command $setCommand
    Send-Command 'ARM'
    $end = [DateTime]::UtcNow.AddSeconds($Seconds)
    $nextHeartbeat = [DateTime]::UtcNow
    while ([DateTime]::UtcNow -lt $end) {
        if ([DateTime]::UtcNow -ge $nextHeartbeat) {
            Send-Command $setCommand
            $nextHeartbeat = [DateTime]::UtcNow.AddMilliseconds(100)
        }
        $null = Receive-Line
    }
}
finally {
    if ($serial.IsOpen) {
        try {
            $serial.WriteLine('STOP')
            $stopConfirmed = $false
            $stopDeadline = [DateTime]::UtcNow.AddSeconds(1)
            while ([DateTime]::UtcNow -lt $stopDeadline) {
                try {
                    $line = $serial.ReadLine().Trim()
                    $log.WriteLine($line)
                    if ($line -eq 'ack OK') { $stopConfirmed = $true; break }
                } catch [TimeoutException] {}
            }
            if (!$stopConfirmed) { Write-Warning 'STOP was not acknowledged. Wait for the 500 ms command timeout before approaching the motor.' }
        } catch { Write-Warning 'USB disconnected. Wait for the firmware command timeout before approaching the motor.' }
    }
    $serial.Dispose()
    $log.Dispose()
    Write-Host "Capture saved at $logPath"
}
