param(
    [ValidatePattern('^COM[1-9][0-9]*$')][string] $Port = 'COM6',
    [ValidateRange(1, 120)][int] $Seconds = 20,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'
$culture = [Globalization.CultureInfo]::InvariantCulture
if ($Preview) {
    [pscustomobject]@{
        Port = $Port
        BaudRate = 230400
        DataBits = 8
        Parity = 'None'
        StopBits = 1
        DurationSeconds = $Seconds
        Commands = @('STOP')
        StopAcknowledgementRequired = $true
        OutputDirectory = Join-Path (Split-Path $PSScriptRoot) 'captures/ensayosmanuales'
    }
    return
}

$directory = Join-Path (Split-Path $PSScriptRoot) 'captures/ensayosmanuales'
$null = New-Item -ItemType Directory -Path $directory -Force
$stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
$logPath = Join-Path $directory ('encoder_LF_' + $stamp + '.log')
$summaryPath = Join-Path $directory ('encoder_LF_' + $stamp + '.json')
$intervals = [Collections.Generic.List[long]]::new()
$stats = [ordered]@{
    started_utc = [DateTime]::UtcNow.ToString('o', $culture)
    ended_utc = $null
    port = $Port
    baud_rate = 230400
    requested_seconds = $Seconds
    captured_seconds = 0
    commands = @('STOP')
    stop_acknowledged = $false
    raw_log = $logPath
    failure = $null
    encoder = [ordered]@{
        samples = 0
        first_position_counts = $null
        last_position_counts = $null
        minimum_position_counts = $null
        maximum_position_counts = $null
        net_position_counts = [decimal]0
        absolute_travel_counts = [decimal]0
        positive_changes = 0
        negative_changes = 0
        first_read_errors = $null
        last_read_errors = $null
        read_error_counter_decreases = 0
        ab_states = [ordered]@{ '00' = 0; '01' = 0; '10' = 0; '11' = 0 }
        first_time_ms = $null
        last_time_ms = $null
        timer_wraps = 0
        possible_restarts = 0
        repeated_timestamps = 0
        intervals_ms = @()
        interpretation = $null
    }
    control = [ordered]@{
        samples = 0
        valid_lf_rpm_samples = 0
        invalid_lf_rpm_samples = 0
        minimum_lf_rpm = $null
        maximum_lf_rpm = $null
        last_lf_rpm = $null
        last_state = $null
        last_faults = $null
        last_driver_faults = $null
    }
    loop = [ordered]@{
        samples = 0
        valid_samples = 0
        nonzero_reference_samples = 0
        maximum_duty_milli = 0
        last = $null
    }
    rejected_telemetry_lines = 0
}

function Record-Telemetry([string] $Line) {
    if ($Line -match '^t=(\d+) LF=(-?\d+) A/B=([01])/([01]) err=(\d+) \| RF=') {
        [uint64] $time = 0
        [long] $position = 0
        [uint64] $errors = 0
        if (![uint64]::TryParse($Matches[1], [ref] $time) -or $time -gt 4294967295 -or
            ![long]::TryParse($Matches[2], [ref] $position) -or
            ![uint64]::TryParse($Matches[5], [ref] $errors) -or $errors -gt 4294967295) {
            $stats.rejected_telemetry_lines++
            return
        }
        $ab = $Matches[3] + $Matches[4]
        $encoder = $stats.encoder
        $newSegment = $false
        if ($encoder.samples -eq 0) {
            $encoder.first_position_counts = $position
            $encoder.minimum_position_counts = $position
            $encoder.maximum_position_counts = $position
            $encoder.first_read_errors = $errors
            $encoder.first_time_ms = $time
        }
        else {
            $previousTime = [uint64] $encoder.last_time_ms
            if ($time -lt $previousTime) {
                if ($previousTime -ge 4026531840 -and $time -le 268435455) {
                    $encoder.timer_wraps++
                    $intervals.Add([long](4294967296 - $previousTime + $time))
                }
                else {
                    $encoder.possible_restarts++
                    $newSegment = $true
                }
            }
            elseif ($time -eq $previousTime) {
                $encoder.repeated_timestamps++
            }
            else {
                $intervals.Add([long]($time - $previousTime))
            }
            if (!$newSegment) {
                $change = [decimal]$position - [decimal]$encoder.last_position_counts
                if ($change -gt 0) { $encoder.positive_changes++ }
                if ($change -lt 0) { $encoder.negative_changes++ }
                $encoder.net_position_counts += $change
                $encoder.absolute_travel_counts += [Math]::Abs($change)
            }
            if ($errors -lt $encoder.last_read_errors) { $encoder.read_error_counter_decreases++ }
        }
        $encoder.minimum_position_counts = [Math]::Min([long]$encoder.minimum_position_counts, $position)
        $encoder.maximum_position_counts = [Math]::Max([long]$encoder.maximum_position_counts, $position)
        $encoder.last_position_counts = $position
        $encoder.last_read_errors = $errors
        $encoder.last_time_ms = $time
        $encoder.ab_states[$ab]++
        $encoder.samples++
        return
    }
    if ($Line -match '^control state=([0-3]) faults=(\d+) drivers=(\d+) valid=(\d+) rpm_milli=(-?\d+),-?\d+,-?\d+,-?\d+ ') {
        [uint32] $faults = 0
        [uint32] $drivers = 0
        [uint32] $valid = 0
        [int] $rpmMilli = 0
        if (![uint32]::TryParse($Matches[2], [ref] $faults) -or
            ![uint32]::TryParse($Matches[3], [ref] $drivers) -or $drivers -gt 15 -or
            ![uint32]::TryParse($Matches[4], [ref] $valid) -or $valid -gt 15 -or
            ![int]::TryParse($Matches[5], [ref] $rpmMilli)) {
            $stats.rejected_telemetry_lines++
            return
        }
        $control = $stats.control
        $control.samples++
        $control.last_state = [int] $Matches[1]
        $control.last_faults = $faults
        $control.last_driver_faults = $drivers
        if (($valid -band 1) -ne 0) {
            $rpm = $rpmMilli / 1000.0
            if ($control.valid_lf_rpm_samples -eq 0) {
                $control.minimum_lf_rpm = $rpm
                $control.maximum_lf_rpm = $rpm
            }
            $control.valid_lf_rpm_samples++
            $control.minimum_lf_rpm = [Math]::Min($control.minimum_lf_rpm, $rpm)
            $control.maximum_lf_rpm = [Math]::Max($control.maximum_lf_rpm, $rpm)
            $control.last_lf_rpm = $rpm
        }
        else {
            $control.invalid_lf_rpm_samples++
            $control.last_lf_rpm = $null
        }
        return
    }
    if ($Line -match '^loop t=(\d+) wheel=LF ref_milli=(-?\d+) ramp_milli=(-?\d+) measured_milli=(-?\d+) error_milli=(-?\d+) duty_milli=(\d+) valid=([01])$') {
        $values = @()
        for ($index = 1; $index -le 7; $index++) {
            [long] $value = 0
            if (![long]::TryParse($Matches[$index], [ref] $value)) {
                $stats.rejected_telemetry_lines++
                return
            }
            $values += $value
        }
        if ($values[0] -gt 4294967295 -or $values[5] -gt 1000) {
            $stats.rejected_telemetry_lines++
            return
        }
        $stats.loop.samples++
        if ($values[6] -eq 1) { $stats.loop.valid_samples++ }
        if ($values[1] -ne 0) { $stats.loop.nonzero_reference_samples++ }
        $stats.loop.maximum_duty_milli = [Math]::Max($stats.loop.maximum_duty_milli, $values[5])
        $stats.loop.last = [ordered]@{
            time_ms = $values[0]
            reference_rpm = $values[1] / 1000.0
            ramp_rpm = $values[2] / 1000.0
            measured_rpm = $values[3] / 1000.0
            error_rpm = $values[4] / 1000.0
            duty_milli = $values[5]
            valid = $values[6] -eq 1
        }
        return
    }
    if ($Line -match '^(t=|control |loop )') { $stats.rejected_telemetry_lines++ }
}

$serial = [IO.Ports.SerialPort]::new($Port, 230400, 'None', 8, 'One')
$serial.ReadTimeout = 100
$serial.WriteTimeout = 200
$serial.NewLine = [string][char]10
$log = [IO.StreamWriter]::new($logPath)
$log.AutoFlush = $true
$clock = [Diagnostics.Stopwatch]::new()
try {
    $serial.Open()
    $serial.DiscardInBuffer()
    $serial.WriteLine('STOP')
    $deadline = [Diagnostics.Stopwatch]::StartNew()
    while ($deadline.ElapsedMilliseconds -lt 2000) {
        try { $line = $serial.ReadLine().Trim() }
        catch [TimeoutException] { continue }
        $log.WriteLine($line)
        if ($line -eq 'ack ERROR') { throw 'The firmware rejected STOP.' }
        if ($line -eq 'ack OK') {
            $stats.stop_acknowledged = $true
            break
        }
    }
    $deadline.Stop()
    if (!$stats.stop_acknowledged) { throw 'STOP acknowledgement was not received within two seconds.' }
    Write-Host "STOP acknowledged. Reading LF encoder for $Seconds seconds."
    $clock.Start()
    while ($clock.Elapsed.TotalSeconds -lt $Seconds) {
        try { $line = $serial.ReadLine().Trim() }
        catch [TimeoutException] { continue }
        $log.WriteLine($line)
        Record-Telemetry $line
    }
}
catch {
    $stats.failure = $_.Exception.Message
    throw
}
finally {
    $clock.Stop()
    $stats.captured_seconds = [Math]::Round($clock.Elapsed.TotalSeconds, 3)
    $stats.ended_utc = [DateTime]::UtcNow.ToString('o', $culture)
    $serial.Dispose()
    $log.Dispose()
    $stats.encoder.intervals_ms = $intervals.ToArray()
    $stats.encoder.interpretation = if ($stats.encoder.samples -eq 0) {
        'No encoder samples were captured.'
    }
    elseif ($stats.encoder.absolute_travel_counts -eq 0) {
        'No count changes were observed. Encoder connection and response remain unverified.'
    }
    else {
        'Signed count changes were observed during this capture.'
    }
    $stats | ConvertTo-Json -Depth 7 | Set-Content -LiteralPath $summaryPath -Encoding UTF8
    Write-Host "Raw serial log saved at $logPath"
    Write-Host "Summary saved at $summaryPath"
}
