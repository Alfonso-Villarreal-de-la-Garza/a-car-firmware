param(
  [ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Label='manual',
  [ValidateRange(1,180)][int]$Seconds=10,
  [string]$StmPort='COM8',
  [string]$EspPort='COM9',
  [ValidateSet(115200,230400)][int]$EspBaud=115200,
  [string]$StopFile='',
  [string]$OutputDirectory=''
)

# Passive capture of both consoles. No serial writes or reset requests.
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot
$folder=if($OutputDirectory -eq '') { Join-Path $root 'captures/manual_drive_20261121' } else { [IO.Path]::GetFullPath($OutputDirectory) }
$null=New-Item -ItemType Directory -Path $folder -Force
$stem=Join-Path $folder ($Label+'_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$channels=@(
  @{Name='stm';Port=$StmPort;Baud=230400},
  @{Name='esp';Port=$EspPort;Baud=$EspBaud}
)
$started=[DateTime]::UtcNow.ToString('o')
$timer=[Diagnostics.Stopwatch]::new()
$failure=$null
$cleanupErrors=@()
foreach($channel in $channels){
  # Prepare both buffers before opening a port, so a failure opening either
  # console still produces a valid partial capture for both channels.
  $channel.Bytes=[IO.MemoryStream]::new()
  $channel.Prefix=$stem+'_'+$channel.Name
}
try {
  foreach($channel in $channels){
    # Readers can inspect the exact raw bytes while a future capture runs.
    # Flush each received chunk; the final write below also includes a chunk
    # already buffered in memory if its live-file write fails.
    $channel.LiveFile=[IO.File]::Open($channel.Prefix+'.bin',
        [IO.FileMode]::CreateNew,[IO.FileAccess]::Write,[IO.FileShare]::ReadWrite)
    $channel.Serial=[IO.Ports.SerialPort]::new($channel.Port,$channel.Baud,'None',8,'One')
    $channel.Serial.DtrEnable=$false
    $channel.Serial.RtsEnable=$false
    $channel.Serial.Handshake=[IO.Ports.Handshake]::None
    $channel.Serial.ReadTimeout=100
    $channel.Serial.Open()
  }
  $buffer=[byte[]]::new(4096)
  $timer.Start()
  while($timer.Elapsed.TotalSeconds -lt $Seconds -and
        ($StopFile -eq '' -or !(Test-Path -LiteralPath $StopFile))){
    foreach($channel in $channels){
      $available=[Math]::Min($buffer.Length,$channel.Serial.BytesToRead)
      if($available -gt 0){
        $count=$channel.Serial.Read($buffer,0,$available)
        $channel.Bytes.Write($buffer,0,$count)
        $channel.LiveFile.Write($buffer,0,$count)
        $channel.LiveFile.Flush()
      }
    }
    Start-Sleep -Milliseconds 5
  }
} catch {
  # A USB disconnect/read exception must not skip the saved evidence. Report
  # failure only after writing the partial raw, decoded logs and JSON below.
  $failure=$_.Exception.Message
} finally {
  $timer.Stop()
  foreach($channel in $channels){
    if($channel.Serial){
      try {$channel.Serial.Dispose()} catch {$cleanupErrors+=($_.Exception.Message)}
    }
    if($channel.LiveFile){
      try {$channel.LiveFile.Dispose()} catch {$cleanupErrors+=($_.Exception.Message)}
    }
  }
}
$summary=[ordered]@{
  started_utc=$started
  ended_utc=[DateTime]::UtcNow.ToString('o')
  seconds=$timer.Elapsed.TotalSeconds
  commands_sent=@()
  reset_requested=$false
  dtr_enable=$false
  rts_enable=$false
  failure=$failure
  cleanup_errors=$cleanupErrors
  channels=[ordered]@{}
}
foreach($channel in $channels){
  $raw=$channel.Bytes.ToArray()
  $channel.Bytes.Dispose()
  $prefix=$channel.Prefix
  [IO.File]::WriteAllBytes($prefix+'.bin',$raw)
  $decoded=[Text.Encoding]::UTF8.GetString($raw)
  [IO.File]::WriteAllText($prefix+'.log',$decoded,[Text.UTF8Encoding]::new($false))
  # Keep a truncated final line in the raw/log evidence, but never present
  # that fragment as a complete status, identity, event or error record.
  $parts=$decoded -split '\n'
  $complete=@(if($decoded.EndsWith("`n")){$parts}else{$parts|Select-Object -SkipLast 1})
  $lines=@($complete|ForEach-Object{$_.TrimEnd("`r")})
  $summary.channels[$channel.Name]=[ordered]@{
    port=$channel.Port
    baud=$channel.Baud
    bytes=$raw.Length
    raw=$prefix+'.bin'
    log=$prefix+'.log'
    events=@($lines|Where-Object{$_ -match '^event=|^bt_guard '})
    identity_last=@($lines|Where-Object{$_ -match '^identity '}|Select-Object -Last 1)
    manual_tail=@($lines|Where-Object{$_ -match '^manual '}|Select-Object -Last 4)
    control_tail=@($lines|Where-Object{$_ -match '^control '}|Select-Object -Last 3)
    errors=@($lines|Where-Object{$_ -match 'Guru Meditation|Brownout|assert failed|abort\(\)'})
  }
}
$json=$summary|ConvertTo-Json -Depth 7
[IO.File]::WriteAllText($stem+'.json',$json,[Text.UTF8Encoding]::new($false))
$json
if($failure){throw "Capture interrupted: $failure. Partial evidence saved to $stem.json"}
