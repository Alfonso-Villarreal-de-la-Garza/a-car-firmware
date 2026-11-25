param(
  [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port='COM8',
  [ValidateRange(1,120)][int]$Seconds=8,
  [ValidateSet('None','Status','Calibrate','Zero','Retry')][string]$Command='None',
  [string]$ExpectedSource='',
  [string]$OutputDirectory='captures/imu_20261122'
)

$ErrorActionPreference='Stop'
$folder=[IO.Path]::GetFullPath($OutputDirectory)
$null=New-Item -ItemType Directory -Path $folder -Force
$stem=Join-Path $folder ('imu_'+$Command.ToLowerInvariant()+'_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$serial=[IO.Ports.SerialPort]::new($Port,230400,'None',8,'One')
$serial.DtrEnable=$false
$serial.RtsEnable=$false
$serial.Handshake=[IO.Ports.Handshake]::None
$serial.ReadTimeout=100
$serial.WriteTimeout=500
$bytes=[IO.MemoryStream]::new()
$buffer=[byte[]]::new(4096)
$commandsSent=@()
$started=[DateTime]::UtcNow.ToString('o')
$failure=$null

function Read-Available {
  $available=[Math]::Min($buffer.Length,$serial.BytesToRead)
  if($available -gt 0){
    $count=$serial.Read($buffer,0,$available)
    $bytes.Write($buffer,0,$count)
  }
}

try {
  $serial.Open()
  $serial.DiscardInBuffer()
  if($Command -ne 'None'){
    $preflight=[Diagnostics.Stopwatch]::StartNew()
    while($preflight.Elapsed.TotalSeconds -lt 2){Read-Available;Start-Sleep -Milliseconds 5}
    $text=[Text.Encoding]::ASCII.GetString($bytes.ToArray())
    # A read may end midway through a new identity record. Never treat that
    # trailing fragment as a complete source identity or supervisor status.
    $parts=$text -split '\r?\n'
    $lines=@(if($text.EndsWith("`n")){$parts}else{$parts|Select-Object -SkipLast 1})
    $identity=@($lines | Where-Object {$_ -match '^identity .*\btarget=manual-imu\b'}) | Select-Object -Last 1
    if(!$identity){throw 'No fresh manual-imu firmware identity; no command sent.'}
    if($ExpectedSource -ne '' -and $identity -notmatch ('source_sha256='+[regex]::Escape($ExpectedSource)+'(?:\s|$)')){
      throw 'Firmware source identity mismatch; no command sent.'
    }
    if($Command -ne 'Status'){
      $control=@($lines | Where-Object {$_ -match '^control '}) | Select-Object -Last 1
      $manual=@($lines | Where-Object {$_ -match '^manual '}) | Select-Object -Last 1
      if($control -notmatch '^control state=0 faults=0 ' -or $manual -notmatch '\bstate=0\b'){
        throw 'Motor supervisor must be disarmed before changing IMU calibration.'
      }
    }
    $mapping=@{Status='IMU STATUS';Calibrate='IMU CAL';Zero='IMU ZERO';Retry='IMU RETRY'}
    $wireCommand=$mapping[$Command]
    $serial.Write($wireCommand+"`n")
    $commandsSent+=($wireCommand)
  }
  $timer=[Diagnostics.Stopwatch]::StartNew()
  while($timer.Elapsed.TotalSeconds -lt $Seconds){Read-Available;Start-Sleep -Milliseconds 5}
} catch {
  $failure=$_.Exception.Message
} finally {
  if($serial.IsOpen){$serial.Close()}
  $serial.Dispose()
}
$raw=$bytes.ToArray()
$log=[Text.Encoding]::ASCII.GetString($raw)
[IO.File]::WriteAllBytes($stem+'.bin',$raw)
[IO.File]::WriteAllText($stem+'.log',$log,[Text.UTF8Encoding]::new($false))
$complete=$log -split '\n'
$complete=if($log.EndsWith("`n")){$complete}else{$complete | Select-Object -SkipLast 1}
$complete=@($complete | ForEach-Object {$_.TrimEnd("`r")})
$result=[ordered]@{
  started_utc=$started;ended_utc=[DateTime]::UtcNow.ToString('o');port=$Port;baud=230400
  commands_sent=$commandsSent;reset_requested=$false;dtr_enable=$false;rts_enable=$false
  expected_source=$ExpectedSource;bytes=$raw.Length;log=$stem+'.log';failure=$failure
  identity_last=@($complete | Where-Object {$_ -match '^identity '} | Select-Object -Last 1)
  imu_tail=@($complete | Where-Object {$_ -match '^imu '} | Select-Object -Last 4)
  sensor_tail=@($complete | Where-Object {$_ -match '^sensor '} | Select-Object -Last 4)
  control_tail=@($complete | Where-Object {$_ -match '^control '} | Select-Object -Last 1)
  acknowledgements=@($complete | Where-Object {$_ -match '^ack '})
}
$result | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath ($stem+'.json') -Encoding utf8
$result | ConvertTo-Json -Depth 5
if($failure){throw $failure}
