param([switch]$NoBrowser)
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot
$node=(Get-Command node -ErrorAction Stop).Source
$server=Join-Path $root 'telemetry_hub/tools/offline-server.mjs'
$logs=Join-Path $root 'build/offline-gui'
$null=New-Item -ItemType Directory -Path $logs -Force
$address='http://127.0.0.1:8766'
$running=$false
try {
  $response=Invoke-WebRequest -Uri ($address+'/espnow.js') -TimeoutSec 2
  $running=$response.StatusCode -eq 200 -and $response.Content -match 'parseEspNowEnvelope'
} catch {}
if(!$running){
  $arguments=@(('"'+$server+'"'))
  $process=Start-Process -FilePath $node -ArgumentList $arguments -WorkingDirectory (Split-Path $server) -WindowStyle Hidden -RedirectStandardOutput (Join-Path $logs 'server.stdout.log') -RedirectStandardError (Join-Path $logs 'server.stderr.log') -PassThru
  $process.Id | Set-Content -LiteralPath (Join-Path $logs 'server.pid')
  $deadline=[Diagnostics.Stopwatch]::StartNew()
  while(!$running -and $deadline.ElapsedMilliseconds -lt 5000){
    try {$response=Invoke-WebRequest -Uri ($address+'/espnow.js') -TimeoutSec 1; $running=$response.StatusCode -eq 200 -and $response.Content -match 'parseEspNowEnvelope'} catch {Start-Sleep -Milliseconds 100}
    if($process.HasExited){throw 'El servidor local no inició; revisa build/offline-gui/server.stderr.log.'}
  }
}
if(!$running){throw 'No se pudo comprobar la GUI local en el puerto 8766.'}
if(!$NoBrowser){Start-Process $address}
Write-Output "GUI local lista: $address"
