param(
  [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port='COM9',
  [ValidateRange(1,180)][int]$Seconds=30,
  [string]$OutputDirectory='captures/espnow_20261125'
)
$ErrorActionPreference='Stop'
$folder=[IO.Path]::GetFullPath($OutputDirectory)
$null=New-Item -ItemType Directory -Path $folder -Force
$stem=Join-Path $folder ('receiver_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$serial=[IO.Ports.SerialPort]::new($Port,230400,'None',8,'One')
$serial.DtrEnable=$false; $serial.RtsEnable=$false
$serial.Handshake=[IO.Ports.Handshake]::None
$bytes=[IO.MemoryStream]::new(); $buffer=[byte[]]::new(4096)
$newlineOffsets=[Collections.Generic.List[long]]::new()
$newlineArrivalMs=[Collections.Generic.List[double]]::new()
$newlineReadBuckets=[Collections.Generic.List[int]]::new()
$readBucket=0; $arrivalClockStartedUtc=$null
$failure=$null; $started=[DateTime]::UtcNow.ToString('o')
$timer=$null; $captureReadEndedUtc=$null; $captureElapsedMs=$null
try {
  $serial.Open()
  $arrivalClockStartedUtc=[DateTime]::UtcNow.ToString('o')
  $timer=[Diagnostics.Stopwatch]::StartNew()
  while($timer.Elapsed.TotalSeconds -lt $Seconds){
    $available=[Math]::Min($buffer.Length,$serial.BytesToRead)
    if($available -gt 0){
      $n=$serial.Read($buffer,0,$available)
      $arrivalMs=$timer.Elapsed.TotalMilliseconds
      $readBucket++; $baseOffset=$bytes.Length
      $bytes.Write($buffer,0,$n)
      # Locate LF bytes without JSON parsing or per-byte objects in the read
      # loop. Every LF completed by this Read shares its completion timestamp.
      $search=0
      while($search -lt $n){
        $lf=[Array]::IndexOf($buffer,[byte]10,$search,$n-$search)
        if($lf -lt 0){break}
        $newlineOffsets.Add($baseOffset+$lf)
        $newlineArrivalMs.Add($arrivalMs)
        $newlineReadBuckets.Add($readBucket)
        $search=$lf+1
      }
    }
    Start-Sleep -Milliseconds 5
  }
} catch {$failure=$_.Exception.Message}
finally {
  # Record the actual read window before decoding/parsing can add wall time.
  $captureReadEndedUtc=[DateTime]::UtcNow.ToString('o')
  if($null -ne $timer){$timer.Stop();$captureElapsedMs=$timer.Elapsed.TotalMilliseconds}
  if($serial.IsOpen){$serial.Close()};$serial.Dispose()
}
$raw=$bytes.ToArray();$bytes.Dispose()
$text=[Text.Encoding]::UTF8.GetString($raw)
[IO.File]::WriteAllBytes($stem+'.bin',$raw)
[IO.File]::WriteAllText($stem+'.log',$text,[Text.UTF8Encoding]::new($false))
$parts=$text -split '\n'
$lines=@(if($text.EndsWith("`n")){$parts}else{$parts | Select-Object -SkipLast 1})
$frames=@();$bad=0
$arrivals=[Collections.Generic.List[object]]::new()
$gaps=[Collections.Generic.List[double]]::new()
$lineIndex=0; $lineStart=0L; $previousArrival=$null
foreach($line in $lines){
  if($lineIndex -ge $newlineOffsets.Count){break}
  $lfOffset=$newlineOffsets[$lineIndex]
  $completedMs=$newlineArrivalMs[$lineIndex]
  $bucket=$newlineReadBuckets[$lineIndex]
  $startOffset=$lineStart
  $lineStart=$lfOffset+1; $lineIndex++
  if(!$line.StartsWith('{')){continue}
  try {
    $value=$line | ConvertFrom-Json
    if($value.bridge -eq 'espnow' -and $value.receiver_session -gt 0){
      $frames+=$value
      $gap=if($null -eq $previousArrival){$null}else{$completedMs-$previousArrival}
      if($null -ne $gap){$gaps.Add($gap)}
      $arrivals.Add([ordered]@{
        host_read_complete_ms=$completedMs;read_bucket=$bucket
        byte_start=$startOffset;newline_byte_offset=$lfOffset;line_bytes=$lfOffset-$startOffset+1
        gap_ms=$gap;receiver_session=$value.receiver_session;sender_session=$value.snapshot.session
        publication_sequence=$value.publication_sequence;snapshot_sequence=$value.snapshot.sequence
        source_age_ms=$value.snapshot.age_ms;transport_age_estimate_ms=$value.transport_age_ms
      })
      $previousArrival=$completedMs
    }else{$bad++}
  }
  catch {$bad++}
}
$gapSummary=if($gaps.Count){$gaps | Measure-Object -Minimum -Maximum -Average}else{$null}
$report=[ordered]@{
  started_utc=$started;ended_utc=[DateTime]::UtcNow.ToString('o');port=$Port;baud=230400
  requested_seconds=$Seconds;capture_read_ended_utc=$captureReadEndedUtc;capture_elapsed_ms=$captureElapsedMs
  commands_sent=@();reset_requested=$false;dtr_enable=$false;rts_enable=$false
  bytes=$raw.Length;failure=$failure;log=$stem+'.log';frames=$frames.Count;invalid_json_lines=$bad
  receiver_sessions=@($frames | ForEach-Object receiver_session | Sort-Object -Unique)
  sender_sessions=@($frames | ForEach-Object {$_.snapshot.session} | Sort-Object -Unique)
  source_ages_ms=@($frames | ForEach-Object {$_.snapshot.age_ms} | Measure-Object -Minimum -Maximum -Average | Select-Object Minimum,Maximum,Average)
  transport_age_estimates_ms=@($frames | ForEach-Object transport_age_ms | Measure-Object -Minimum -Maximum -Average | Select-Object Minimum,Maximum,Average)
  host_arrival_clock_started_utc=$arrivalClockStartedUtc
  host_arrival_scope='Monotonic host Serial.Read completion buckets for complete JSON envelopes accepted by the existing bridge/receiver-session filter. Not RF arrival time or end-to-end latency; lines in one read share a timestamp.'
  host_read_buckets=$readBucket;complete_line_count=$newlineOffsets.Count
  host_arrivals=@($arrivals.ToArray())
  host_arrival_gaps_ms=[ordered]@{Count=$gaps.Count;Minimum=$gapSummary.Minimum;Maximum=$gapSummary.Maximum;Average=$gapSummary.Average}
  gateway_tail=@($lines | Where-Object {$_ -match '^gateway'} | Select-Object -Last 4)
  first_frame=@($frames | Select-Object -First 1);last_frame=@($frames | Select-Object -Last 1)
}
$report | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath ($stem+'.json') -Encoding utf8
$report | ConvertTo-Json -Depth 12
if($failure){throw $failure}
