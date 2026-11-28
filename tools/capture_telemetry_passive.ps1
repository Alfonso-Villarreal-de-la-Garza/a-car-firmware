param(
    [ValidatePattern('^COM[1-9][0-9]*$')][string] $Port = 'COM8',
    [ValidateRange(1, 180)][int] $Seconds = 5,
    [switch] $Preview
)

# Receive-only diagnostic. Deliberately contains no serial write, STOP, reset,
# debugger connection, or output-enable operation.
$ErrorActionPreference = 'Stop'
if ($Preview) {
    [pscustomobject]@{ Port = $Port; BaudRate = 230400; Seconds = $Seconds;
        CommandsSent = @(); DtrEnable = $false; RtsEnable = $false }
    return
}
$folder = Join-Path (Split-Path $PSScriptRoot) 'captures/bringup_20261120'
$null = New-Item -ItemType Directory -Path $folder -Force
$stem = Join-Path $folder ('passive_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$serial = [IO.Ports.SerialPort]::new($Port, 230400, 'None', 8, 'One')
$serial.Handshake = [IO.Ports.Handshake]::None
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadTimeout = 100
$bytes = [IO.MemoryStream]::new()
$buffer = [byte[]]::new(4096)
$timer = [Diagnostics.Stopwatch]::new()
$started = [DateTime]::UtcNow.ToString('o')
try {
    $serial.Open()
    $timer.Start()
    while ($timer.Elapsed.TotalSeconds -lt $Seconds) {
        $available = [Math]::Min($buffer.Length, $serial.BytesToRead)
        if ($available -gt 0) {
            $count = $serial.Read($buffer, 0, $available)
            $bytes.Write($buffer, 0, $count)
        } else {
            Start-Sleep -Milliseconds 10
        }
    }
} finally {
    $timer.Stop()
    $serial.Dispose()
}
$raw = $bytes.ToArray()
$bytes.Dispose()
[IO.File]::WriteAllBytes($stem + '.bin', $raw)
$decoded = [Text.Encoding]::ASCII.GetString($raw)
[IO.File]::WriteAllText($stem + '.log', $decoded, [Text.UTF8Encoding]::new($false))
$allTimes = @([regex]::Matches($decoded, '(?m)^t=(\d+) '))
$segmentStart = 0
for ($i = 1; $i -lt $allTimes.Count; ++$i) {
    $gap = [long]$allTimes[$i].Groups[1].Value - [long]$allTimes[$i - 1].Groups[1].Value
    if ($gap -le 0 -or $gap -gt 1000) { $segmentStart = $allTimes[$i].Index }
}
# USB buffering can retain old frames across a close/open or firmware reset.
# Preserve every raw byte, but summarize only the final contiguous time segment.
$analysisText = $decoded.Substring($segmentStart)
$control = @([regex]::Matches($analysisText,
    '(?m)^control state=(\d+) faults=(\d+) drivers=(\d+) valid=(\d+) rpm_milli=([^\r\n ]+) duty_milli=([^\r\n ]+)'))
$link = @([regex]::Matches($analysisText,
    '(?m)^link t=(\d+) uart_errors=(\d+) isr_bits=(\d+) rearm_failures=(\d+) tick_max_cycles=(\d+)'))
$times = @([regex]::Matches($analysisText, '(?m)^t=(\d+) '))
$identities = @([regex]::Matches($analysisText, '(?m)^identity [^\r\n]+'))
$summary = [ordered]@{
    started_utc = $started; ended_utc = [DateTime]::UtcNow.ToString('o')
    port = $Port; baud_rate = 230400; framing = '8N1'; handshake = 'None'
    commands_sent = @(); debugger_used = $false; reset_requested = $false
    dtr_enable = $false; rts_enable = $false; seconds = $timer.Elapsed.TotalSeconds
    bytes_received = $raw.Length; control_frames = $control.Count
    analysis_scope = 'Final contiguous report-time segment; full raw capture is preserved.'
    prefix_bytes_excluded_from_summary = $segmentStart
    total_report_headers = $allTimes.Count
    identity_lines = @($identities | ForEach-Object { $_.Value } | Select-Object -Last 1)
    state_values = @($control | ForEach-Object { [int]$_.Groups[1].Value } | Sort-Object -Unique)
    faults_values = @($control | ForEach-Object { [int]$_.Groups[2].Value } | Sort-Object -Unique)
    driver_fault_mask_values = @($control | ForEach-Object { [int]$_.Groups[3].Value } | Sort-Object -Unique)
    valid_mask_values = @($control | ForEach-Object { [int]$_.Groups[4].Value } | Sort-Object -Unique)
    duty_milli_values = @($control | ForEach-Object { $_.Groups[6].Value } | Sort-Object -Unique)
    uart_error_values = @($link | ForEach-Object { [uint32]$_.Groups[2].Value } | Sort-Object -Unique)
    uart_isr_bits_values = @($link | ForEach-Object { [uint32]$_.Groups[3].Value } | Sort-Object -Unique)
    rearm_failure_values = @($link | ForEach-Object { [uint32]$_.Groups[4].Value } | Sort-Object -Unique)
    first_report_ms = if ($times.Count) { [uint32]$times[0].Groups[1].Value } else { $null }
    last_report_ms = if ($times.Count) { [uint32]$times[-1].Groups[1].Value } else { $null }
    raw_binary = $stem + '.bin'; decoded_log = $stem + '.log'
    first_bytes_hex = if ($raw.Length) { [Convert]::ToHexString($raw[0..([Math]::Min(31, $raw.Length - 1))]) } else { '' }
}
$json = $summary | ConvertTo-Json -Depth 5
[IO.File]::WriteAllText($stem + '.json', $json, [Text.UTF8Encoding]::new($false))
$json
