param(
  [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port='COM8',
  [ValidateRange(1,90)][int]$Seconds=15,
  [ValidateSet('Status','Check','Test','Live','Stop','Dump')][string]$Command='Status',
  [Parameter(Mandatory=$true)][ValidatePattern('^[a-fA-F0-9]{64}$')][string]$ExpectedSource,
  [ValidateSet('lidar-diagnostic','autonomous-lidar')][string]$ExpectedTarget='lidar-diagnostic',
  [string]$OutputDirectory='captures/lidar_20261125'
)
$ErrorActionPreference='Stop'
$folder=[IO.Path]::GetFullPath($OutputDirectory)
$null=New-Item -ItemType Directory -Path $folder -Force
$stem=Join-Path $folder ('lidar_'+$Command.ToLowerInvariant()+'_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$serial=[IO.Ports.SerialPort]::new($Port,230400,'None',8,'One')
$serial.DtrEnable=$false; $serial.RtsEnable=$false; $serial.Handshake=[IO.Ports.Handshake]::None
$serial.ReadTimeout=100; $serial.WriteTimeout=500
$bytes=[IO.MemoryStream]::new(); $buffer=[byte[]]::new(4096)
$commandsSent=@(); $failure=$null; $mayStop=$false; $commandOffset=0
$started=[DateTime]::UtcNow.ToString('o')
function Read-Available {
  $available=[Math]::Min($buffer.Length,$serial.BytesToRead)
  if($available -gt 0){$n=$serial.Read($buffer,0,$available);$bytes.Write($buffer,0,$n)}
}
function Complete-Lines([string]$text){
  $parts=$text -split '\n'
  @(if($text.EndsWith("`n")){$parts}else{$parts | Select-Object -SkipLast 1}) | ForEach-Object {$_.TrimEnd("`r")}
}
try {
  $serial.Open(); $serial.DiscardInBuffer()
  $timer=[Diagnostics.Stopwatch]::StartNew()
  while($timer.Elapsed.TotalSeconds -lt 2){Read-Available;Start-Sleep -Milliseconds 5}
  $lines=@(Complete-Lines ([Text.Encoding]::ASCII.GetString($bytes.ToArray())))
  $expectedProfile=if($ExpectedTarget -eq 'autonomous-lidar'){'4DRV8874_AUTONOMOUS_LIDAR'}else{'LIDAR_C1_DIAGNOSTIC'}
  $identity=$lines | Where-Object {$_ -match ('^identity .*\btarget='+[regex]::Escape($ExpectedTarget)+'(?:\s|$)')} | Select-Object -Last 1
  if(!$identity -or $identity -notmatch ('\bsource_sha256='+[regex]::Escape($ExpectedSource)+'(?:\s|$)')){
    throw 'No matching fresh expected LiDAR target/source identity; no command sent.'
  }
  if($identity -notmatch ('\bprofile='+[regex]::Escape($expectedProfile)+'(?:\s|$)')){
    throw 'LiDAR target/profile mismatch; no command sent.'
  }
  if($Command -in @('Test','Live')){
    $control=$lines | Where-Object {$_ -match '^control '} | Select-Object -Last 1
    $manual=$lines | Where-Object {$_ -match '^manual '} | Select-Object -Last 1
    if($identity -notmatch '\boutput_enabled=0\b' -or $control -notmatch '^control state=0 faults=0 drivers=0 ' -or $manual -notmatch '\bstate=0\b'){
      throw 'Drive must be disarmed with zero enabled outputs; no test command sent.'
    }
  }
  $mapping=@{Status='LIDAR STATUS';Check='LIDAR CHECK';Test='LIDAR TEST';Live='LIDAR LIVE';Stop='LIDAR STOP';Dump='LIDAR DUMP'}
  $commandOffset=[int]$bytes.Length; $mayStop=$Command -in @('Test','Live','Check')
  $serial.Write($mapping[$Command]+"`n"); $commandsSent+=($mapping[$Command])
  $timer.Restart()
  $scanAccepted=$Command -notin @('Test','Live')
  while($timer.Elapsed.TotalSeconds -lt $Seconds){
    Read-Available
    if(!$scanAccepted -and $timer.ElapsedMilliseconds -ge 250){
      $all=$bytes.ToArray();$after=[Text.Encoding]::ASCII.GetString($all,$commandOffset,$all.Length-$commandOffset)
      $replyLines=@(Complete-Lines $after)
      if($replyLines | Where-Object {$_ -match '^lidar event=test_begin\b'}){
        $scanAccepted=$true
        Write-Host 'LiDAR scan accepted; capturing until the requested duration.'
      } elseif($replyLines -contains 'ack ERROR'){
        throw 'Scan rejected by firmware (rest guard or busy); no scan accepted.'
      } elseif($timer.ElapsedMilliseconds -ge 3000){
        throw 'No scan acceptance received within three seconds.'
      }
    }
    Start-Sleep -Milliseconds 5
  }
  if(!$scanAccepted){throw 'Capture ended without confirmed scan acceptance.'}
} catch {$failure=$_.Exception.Message}
finally {
  if($mayStop -and $serial.IsOpen){
    try {
      $all=$bytes.ToArray(); $after=[Text.Encoding]::ASCII.GetString($all,$commandOffset,$all.Length-$commandOffset)
      $finished=@(Complete-Lines $after) | Where-Object {$_ -match '^lidar event=result\b.*\bstop_sent=1\b.*\bquiet=1\b'}
      if(!$finished){
        $serial.Write("LIDAR STOP`n"); $commandsSent+=('LIDAR STOP')
        $settle=[Diagnostics.Stopwatch]::StartNew()
        while($settle.ElapsedMilliseconds -lt 450){Read-Available;Start-Sleep -Milliseconds 5}
      }
    } catch {if(!$failure){$failure=$_.Exception.Message}}
  }
  if($serial.IsOpen){$serial.Close()}; $serial.Dispose()
}
$raw=$bytes.ToArray(); $bytes.Dispose(); $log=[Text.Encoding]::ASCII.GetString($raw)
[IO.File]::WriteAllBytes($stem+'.bin',$raw)
[IO.File]::WriteAllText($stem+'.log',$log,[Text.UTF8Encoding]::new($false))
$complete=@(Complete-Lines $log)
$result=[ordered]@{
  started_utc=$started;ended_utc=[DateTime]::UtcNow.ToString('o');port=$Port;baud=230400
  expected_source=$ExpectedSource;expected_target=$ExpectedTarget;commands_sent=$commandsSent;reset_requested=$false;dtr_enable=$false;rts_enable=$false
  bytes=$raw.Length;log=$stem+'.log';failure=$failure
  identity_last=@($complete | Where-Object {$_ -match '^identity '} | Select-Object -Last 1)
  lidar_events=@($complete | Where-Object {$_ -match '^lidar '})
  point_lines=@($complete | Where-Object {$_ -match '^lidar_point '}).Count
  live_chunk_lines=@($complete | Where-Object {$_ -match '^@L[12],'}).Count
  control_tail=@($complete | Where-Object {$_ -match '^control '} | Select-Object -Last 2)
  acknowledgements=@($complete | Where-Object {$_ -match '^ack '})
}
$result | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath ($stem+'.json') -Encoding utf8
$result | ConvertTo-Json -Depth 6
if($failure){throw $failure}
