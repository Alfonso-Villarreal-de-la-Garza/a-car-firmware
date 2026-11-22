param(
  [ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Label='manual',
  [ValidateRange(1,180)][int]$Seconds=10,
  [string]$StmPort='COM8',
  [string]$EspPort='COM9',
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
  @{Name='esp';Port=$EspPort;Baud=115200}
)
$started=[DateTime]::UtcNow.ToString('o')
$timer=[Diagnostics.Stopwatch]::new()
try {
  foreach($channel in $channels){
    $channel.Serial=[IO.Ports.SerialPort]::new($channel.Port,$channel.Baud,'None',8,'One')
    $channel.Serial.DtrEnable=$false
    $channel.Serial.RtsEnable=$false
    $channel.Serial.Handshake=[IO.Ports.Handshake]::None
    $channel.Serial.ReadTimeout=100
    $channel.Bytes=[IO.MemoryStream]::new()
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
      }
    }
    Start-Sleep -Milliseconds 5
  }
} finally {
  $timer.Stop()
  foreach($channel in $channels){
    if($channel.Serial){$channel.Serial.Dispose()}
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
  channels=[ordered]@{}
}
foreach($channel in $channels){
  $raw=$channel.Bytes.ToArray()
  $channel.Bytes.Dispose()
  $prefix=$stem+'_'+$channel.Name
  [IO.File]::WriteAllBytes($prefix+'.bin',$raw)
  $decoded=[Text.Encoding]::UTF8.GetString($raw)
  [IO.File]::WriteAllText($prefix+'.log',$decoded,[Text.UTF8Encoding]::new($false))
  $lines=$decoded -split '\r?\n'
  $summary.channels[$channel.Name]=[ordered]@{
    port=$channel.Port
    baud=$channel.Baud
    bytes=$raw.Length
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
