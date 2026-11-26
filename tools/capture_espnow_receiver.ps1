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
$failure=$null; $started=[DateTime]::UtcNow.ToString('o')
try {
  $serial.Open()
  $timer=[Diagnostics.Stopwatch]::StartNew()
  while($timer.Elapsed.TotalSeconds -lt $Seconds){
    $available=[Math]::Min($buffer.Length,$serial.BytesToRead)
    if($available -gt 0){$n=$serial.Read($buffer,0,$available);$bytes.Write($buffer,0,$n)}
    Start-Sleep -Milliseconds 5
  }
} catch {$failure=$_.Exception.Message}
finally {if($serial.IsOpen){$serial.Close()};$serial.Dispose()}
$raw=$bytes.ToArray();$bytes.Dispose()
$text=[Text.Encoding]::UTF8.GetString($raw)
[IO.File]::WriteAllBytes($stem+'.bin',$raw)
[IO.File]::WriteAllText($stem+'.log',$text,[Text.UTF8Encoding]::new($false))
$parts=$text -split '\n'
$lines=@(if($text.EndsWith("`n")){$parts}else{$parts | Select-Object -SkipLast 1})
$frames=@();$bad=0
foreach($line in $lines){
  if(!$line.StartsWith('{')){continue}
  try {$value=$line | ConvertFrom-Json; if($value.bridge -eq 'espnow' -and $value.receiver_session -gt 0){$frames+=$value}else{$bad++}}
  catch {$bad++}
}
$report=[ordered]@{
  started_utc=$started;ended_utc=[DateTime]::UtcNow.ToString('o');port=$Port;baud=230400
  commands_sent=@();reset_requested=$false;dtr_enable=$false;rts_enable=$false
  bytes=$raw.Length;failure=$failure;log=$stem+'.log';frames=$frames.Count;invalid_json_lines=$bad
  receiver_sessions=@($frames | ForEach-Object receiver_session | Sort-Object -Unique)
  sender_sessions=@($frames | ForEach-Object {$_.snapshot.session} | Sort-Object -Unique)
  source_ages_ms=@($frames | ForEach-Object {$_.snapshot.age_ms} | Measure-Object -Minimum -Maximum -Average | Select-Object Minimum,Maximum,Average)
  transport_age_estimates_ms=@($frames | ForEach-Object transport_age_ms | Measure-Object -Minimum -Maximum -Average | Select-Object Minimum,Maximum,Average)
  gateway_tail=@($lines | Where-Object {$_ -match '^gateway'} | Select-Object -Last 4)
  first_frame=@($frames | Select-Object -First 1);last_frame=@($frames | Select-Object -Last 1)
}
$report | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath ($stem+'.json') -Encoding utf8
$report | ConvertTo-Json -Depth 12
if($failure){throw $failure}
