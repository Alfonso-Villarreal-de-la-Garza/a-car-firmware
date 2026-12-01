param(
  [string]$ArduinoCli=(Join-Path $env:LOCALAPPDATA 'Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'),
  [string]$ArduinoData=(Join-Path $env:LOCALAPPDATA 'Arduino15'),
  [string]$Board='esp32:esp32:esp32',
  [string]$OutputDirectory=''
)
$ErrorActionPreference='Stop'
$root=Split-Path (Split-Path $PSScriptRoot)
$output=if($OutputDirectory){[IO.Path]::GetFullPath($OutputDirectory)}else{Join-Path $root 'build/esp32-espnow-receiver'}
$null=New-Item -ItemType Directory -Path $output -Force
$config=Join-Path $output 'arduino-cli.yaml'
@"
directories:
  data: $($ArduinoData.Replace('\','/'))
  downloads: $($output.Replace('\','/'))/downloads
  user: $($output.Replace('\','/'))/user
"@ | Set-Content -LiteralPath $config -Encoding utf8
$inputs=@((Join-Path $PSScriptRoot 'espnow_receiver.ino'),$PSCommandPath)
foreach($libraryName in @('AcEspNowProtocol','AcControlProtocol','AcLidarProtocol','AcNavigationProtocol','AcRouteProtocol')){
  $libraryRoot=Join-Path $root ('shared/'+$libraryName)
  $inputs+=Get-ChildItem -LiteralPath (Join-Path $libraryRoot 'src') -Recurse -File | Select-Object -ExpandProperty FullName
  $inputs+=Join-Path $libraryRoot 'library.properties'
}
$before=@{}; foreach($path in $inputs){$before[$path]=(Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash}
& $ArduinoCli --config-file $config compile --fqbn $Board --libraries (Join-Path $root 'shared') --build-path (Join-Path $output 'cache') --output-dir $output $PSScriptRoot 2>&1 | Tee-Object -FilePath (Join-Path $output 'compile.log')
if($LASTEXITCODE -ne 0){throw 'ESP-NOW receiver compilation failed.'}
$sources=[ordered]@{}
foreach($path in $inputs){
  $hash=(Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash
  if($hash -ne $before[$path]){throw 'Receiver sources changed during compilation.'}
  $sources[$path.Substring($root.Length+1).Replace('\','/')]=$hash.ToLowerInvariant()
}
$binaries=[ordered]@{}
foreach($file in Get-ChildItem -LiteralPath $output -Filter '*.bin' -File){$binaries[$file.Name]=(Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash.ToLowerInvariant()}
[ordered]@{profile='espnow-usb-receiver';firmware_version=7;fqbn=$Board;channel=6;serial_baud=230400;expected_car_mac='8c:8c:29:b2:a0:e8';motor_commands='bounded_C1_route_transaction_and_supervised_start';lidar_transport='independent kind2 assembler and queue, retained complete publication until atomic core-priority USB copy or 300ms expiry, source pose witnesses and observed transport residence';source_pre_post_verified=$true;source_files_sha256=$sources;binaries_sha256=$binaries} | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath (Join-Path $output 'build_info.json') -Encoding utf8
