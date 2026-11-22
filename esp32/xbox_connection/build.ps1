param(
    [string] $ArduinoCli = (Join-Path $env:LOCALAPPDATA 'Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'),
    [string] $ArduinoData = (Join-Path $env:LOCALAPPDATA 'Arduino15'),
    [ValidateSet('4M', '8M')][string] $FlashSize = '8M'
)

$ErrorActionPreference = 'Stop'
$root = Split-Path (Split-Path $PSScriptRoot)
$output = Join-Path $root 'build\esp32-xbox-connection'
$coreVersion = '4.1.0'
$fqbn = "esp32-bluepad32:esp32:esp32:FlashSize=$FlashSize,PartitionScheme=huge_app"
$platform = Join-Path $ArduinoData "packages\esp32-bluepad32\hardware\esp32\$coreVersion\platform.txt"
if (!(Test-Path -LiteralPath $ArduinoCli) -or !(Test-Path -LiteralPath $platform)) {
    throw 'Install Arduino CLI and the esp32-bluepad32 4.1.0 core before building.'
}

$null = New-Item -ItemType Directory -Path $output -Force
$config = Join-Path $output 'arduino-cli.yaml'
$dataPath = $ArduinoData.Replace('\', '/')
$outputPath = $output.Replace('\', '/')
@"
directories:
  data: $dataPath
  downloads: $outputPath/downloads
  user: $outputPath/user
"@ | Set-Content -LiteralPath $config -Encoding utf8

$buildInfo = Join-Path $output 'build_info.json'
if (Test-Path -LiteralPath $buildInfo) { Remove-Item -LiteralPath $buildInfo }
& $ArduinoCli --config-file $config compile --fqbn $fqbn --build-property 'build.partitions=huge_app' --build-path (Join-Path $output 'cache') --output-dir $output $PSScriptRoot 2>&1 |
    Tee-Object -FilePath (Join-Path $output 'compile.log')
if ($LASTEXITCODE -ne 0) { throw 'Xbox connection sketch compilation failed.' }

$binaries = Get-ChildItem -LiteralPath $output -Filter '*.bin' -File
$hashes = [ordered]@{}
foreach ($binary in $binaries) {
    $hashes[$binary.Name] = (Get-FileHash -LiteralPath $binary.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
}
[ordered]@{
    profile = 'xbox-connection'
    fqbn = $fqbn
    core_version = $coreVersion
    flash_size = $FlashSize.Replace('M', 'MB')
    build_partitions = 'huge_app'
    partition_scheme = 'huge_app'
    source_sha256 = (Get-FileHash -LiteralPath (Join-Path $PSScriptRoot 'xbox_connection.ino') -Algorithm SHA256).Hash.ToLowerInvariant()
    binaries_sha256 = $hashes
} | ConvertTo-Json -Depth 3 | Set-Content -LiteralPath $buildInfo -Encoding utf8
Write-Host "Build complete. Artifacts at $output"
