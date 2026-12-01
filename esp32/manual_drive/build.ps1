param(
    [string] $ArduinoCli = (Join-Path $env:LOCALAPPDATA 'Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe'),
    [string] $ArduinoData = (Join-Path $env:LOCALAPPDATA 'Arduino15'),
    [ValidateSet('4M', '8M')][string] $FlashSize = '8M',
    [ValidateSet('wifi', 'espnow')][string] $Transport = 'espnow',
    [string] $OutputDirectory = ''
)

$ErrorActionPreference = 'Stop'
$root = Split-Path (Split-Path $PSScriptRoot)
$espNowProfile = $Transport -eq 'espnow'
$outputName = if ($espNowProfile) { 'build\esp32-manual-drive-espnow' } else { 'build\esp32-manual-drive' }
$output = if ($OutputDirectory) { [IO.Path]::GetFullPath($OutputDirectory) } else { Join-Path $root $outputName }
$transportDefine = '-DACAR_ESPNOW_TELEMETRY=' + [int]$espNowProfile
$sharedLibraries = Join-Path $root 'shared'
$protocol = Join-Path $sharedLibraries 'AcManualProtocol\src\AcManualProtocol.h'
$telemetryProtocol = Join-Path $sharedLibraries 'AcTelemetryProtocol\src\AcTelemetryProtocol.h'
$diagnosticProtocol = Join-Path $sharedLibraries 'AcDiagnosticProtocol\src\AcDiagnosticProtocol.h'
$diagnosticProperties = Join-Path $sharedLibraries 'AcDiagnosticProtocol\library.properties'
$navigationProtocol = Join-Path $sharedLibraries 'AcNavigationProtocol\src\AcNavigationProtocol.h'
$navigationProperties = Join-Path $sharedLibraries 'AcNavigationProtocol\library.properties'
$routeProtocol = Join-Path $sharedLibraries 'AcRouteProtocol\src\AcRouteProtocol.h'
$routeProperties = Join-Path $sharedLibraries 'AcRouteProtocol\library.properties'
$imuProtocol = Join-Path $sharedLibraries 'AcImuProtocol\src\AcImuProtocol.h'
$imuProperties = Join-Path $sharedLibraries 'AcImuProtocol\library.properties'
$espNowProtocol = Join-Path $sharedLibraries 'AcEspNowProtocol\src\AcEspNowProtocol.h'
$espNowProperties = Join-Path $sharedLibraries 'AcEspNowProtocol\library.properties'
$credentials = Join-Path $PSScriptRoot 'NetworkCredentials.h'
$guiManifest = Join-Path $PSScriptRoot 'gui_assets.json'
$guiPublic = Join-Path $root 'telemetry_hub\public'
$guiAssetNames = @('index.html', 'app.js', 'telemetry.js', 'pid.js', 'wireless.js', 'diagnostics.js', 'routes.js', 'navigation.js', 'waypoints.js', 'imu.js', 'espnow.js', 'lidar.js', 'lidar-map.js', 'mapping-ui.js', 'map-viewport.js')
$coreVersion = '4.1.0'
$fqbn = "esp32-bluepad32:esp32:esp32:FlashSize=$FlashSize,PartitionScheme=huge_app"
$bootstrapLinkerFlags = '-Wl,--wrap=app_main,--wrap=initArduino,--wrap=gap_connect'
$platform = Join-Path $ArduinoData "packages\esp32-bluepad32\hardware\esp32\$coreVersion\platform.txt"
$sdkBootApp0 = Join-Path (Split-Path $platform) 'tools\partitions\boot_app0.bin'
if (!(Test-Path -LiteralPath $ArduinoCli) -or !(Test-Path -LiteralPath $platform) -or
    !(Test-Path -LiteralPath $protocol) -or !(Test-Path -LiteralPath $telemetryProtocol) -or
    !(Test-Path -LiteralPath $diagnosticProtocol) -or !(Test-Path -LiteralPath $diagnosticProperties) -or
    !(Test-Path -LiteralPath $navigationProtocol) -or !(Test-Path -LiteralPath $navigationProperties) -or
    !(Test-Path -LiteralPath $routeProtocol) -or !(Test-Path -LiteralPath $routeProperties) -or
    !(Test-Path -LiteralPath $imuProtocol) -or !(Test-Path -LiteralPath $imuProperties) -or
    !(Test-Path -LiteralPath $espNowProtocol) -or !(Test-Path -LiteralPath $espNowProperties) -or
    !(Test-Path -LiteralPath $sdkBootApp0)) {
    throw 'Arduino CLI, esp32-bluepad32 4.1.0 and the shared manual, telemetry, diagnostic, navigation, IMU and ESP-NOW libraries are required.'
}
$sdkRoot = Join-Path (Split-Path $platform) 'tools\sdk\esp32'
$sdkVersionHeader = Join-Path $sdkRoot 'include\esp_common\include\esp_idf_version.h'
$sdkVersionText = Get-Content -LiteralPath $sdkVersionHeader -Raw
$sdkVersionParts = foreach ($part in @('MAJOR', 'MINOR', 'PATCH')) {
    $match = [regex]::Match($sdkVersionText, "(?m)^#define ESP_IDF_VERSION_$part\s+(\d+)")
    if (!$match.Success) { throw "Cannot identify installed ESP-IDF version component $part." }
    $match.Groups[1].Value
}
$sdkVersion = $sdkVersionParts -join '.'
$sdkConfigurations = @(Get-ChildItem -LiteralPath $sdkRoot -Filter sdkconfig.h -File -Recurse | Sort-Object FullName)
if ($sdkConfigurations.Count -eq 0) { throw 'No installed ESP32 SDK configuration found.' }
$coexistenceValues = @($sdkConfigurations | ForEach-Object {
    [regex]::IsMatch((Get-Content -LiteralPath $_.FullName -Raw), '(?m)^#define CONFIG_ESP32_WIFI_SW_COEXIST_ENABLE\s+1\s*$')
} | Select-Object -Unique)
if ($coexistenceValues.Count -ne 1) { throw 'Installed SDK variants disagree about Wi-Fi software coexistence; review the selected SDK configuration.' }
$sdkConfigurationHashes = [ordered]@{}
foreach ($sdkConfiguration in $sdkConfigurations) {
    $sdkRelativePath = $sdkConfiguration.FullName.Substring($sdkRoot.Length + 1).Replace('\', '/')
    $sdkConfigurationHashes[$sdkRelativePath] = (Get-FileHash -LiteralPath $sdkConfiguration.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
}
$null = New-Item -ItemType Directory -Path $output -Force
if (!$espNowProfile -and !(Test-Path -LiteralPath $credentials)) {
    $randomBytes = [byte[]]::new(12)
    [Security.Cryptography.RandomNumberGenerator]::Fill($randomBytes)
    $password = [Convert]::ToHexString($randomBytes).ToLowerInvariant()
    $credentialText = "#ifndef ACAR_NETWORK_CREDENTIALS_H`n#define ACAR_NETWORK_CREDENTIALS_H`n#define ACAR_WIFI_SSID `"A-CAR`"`n#define ACAR_WIFI_PASSWORD `"$password`"`n#endif`n"
    [IO.File]::WriteAllText($credentials, $credentialText, [Text.UTF8Encoding]::new($false))
    Write-Host 'Generated local Wi-Fi credentials in ignored NetworkCredentials.h; do not commit that file.'
}
$config = Join-Path $output 'arduino-cli.yaml'
$dataPath = $ArduinoData.Replace('\', '/')
$outputPath = $output.Replace('\', '/')
@"
directories:
  data: $dataPath
  downloads: $outputPath/downloads
  user: $outputPath/user
"@ | Set-Content -LiteralPath $config -Encoding utf8
function Get-SourceSnapshot {
    $sourceHashes = [ordered]@{}
    $fingerprint = [Security.Cryptography.IncrementalHash]::CreateHash([Security.Cryptography.HashAlgorithmName]::SHA256)
    $fingerprint.AppendData([Text.Encoding]::UTF8.GetBytes($fqbn + '|build.partitions=huge_app|compiler.c.elf.extra_flags=' + $bootstrapLinkerFlags + '|transport=' + $Transport + '|compiler.cpp.extra_flags=' + $transportDefine + '|compiler.c.extra_flags=' + $transportDefine))
    $fingerprint.AppendData([byte[]]@(0))
    $productionExtensions = @('.ino', '.h', '.hpp', '.c', '.cpp', '.cc', '.cxx', '.s', '.ps1')
    $sourceFiles = @(Get-ChildItem -LiteralPath $PSScriptRoot -File |
        Where-Object { $_.Extension -in $productionExtensions })
    if ($espNowProfile) {
        $sourceFiles = @($sourceFiles | Where-Object { $_.Name -ne 'GuiAssets.h' })
    }
    $sketchSources = Join-Path $PSScriptRoot 'src'
    if (Test-Path -LiteralPath $sketchSources -PathType Container) {
        $sourceFiles += Get-ChildItem -LiteralPath $sketchSources -Recurse -File |
            Where-Object { $_.Extension -in $productionExtensions }
    }
    foreach ($libraryName in @('AcManualProtocol', 'AcTelemetryProtocol', 'AcDiagnosticProtocol', 'AcNavigationProtocol', 'AcImuProtocol', 'AcEspNowProtocol', 'AcControlProtocol', 'AcRouteProtocol', 'AcLidarProtocol')) {
        $libraryRoot = Join-Path $sharedLibraries $libraryName
        $sourceFiles += Get-ChildItem -LiteralPath (Join-Path $libraryRoot 'src') -Recurse -File |
            Where-Object { $_.Extension -in $productionExtensions }
        $sourceFiles += Get-Item -LiteralPath (Join-Path $libraryRoot 'library.properties')
    }
    # The radio-only build does not compile or serve GUI assets. Its provenance
    # must remain independent while the offline dashboard is being edited.
    if (!$espNowProfile) {
    $sourceFiles += Get-Item -LiteralPath $guiManifest
    $guiAssets = Get-Content -LiteralPath $guiManifest -Raw | ConvertFrom-Json
    if (@($guiAssets.PSObject.Properties).Count -ne $guiAssetNames.Count) {
        throw 'Embedded GUI manifest must contain all eleven expected assets.'
    }
    foreach ($assetName in $guiAssetNames) {
        $assetFile = Get-Item -LiteralPath (Join-Path $guiPublic $assetName)
        $assetText = [IO.File]::ReadAllText($assetFile.FullName).Replace("`r`n", "`n")
        $assetHash = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::UTF8.GetBytes($assetText))).ToLowerInvariant()
        if ($null -eq $guiAssets.$assetName -or $guiAssets.$assetName.sha256 -ne $assetHash) {
            throw "Embedded GUI manifest is stale for $assetName; regenerate the GUI assets before building."
        }
        $sourceFiles += $assetFile
    }
    }
    foreach ($sourceFile in ($sourceFiles | Sort-Object FullName -Unique)) {
        $relativePath = $sourceFile.FullName.Substring($root.Length + 1).Replace('\', '/')
        $contents = [IO.File]::ReadAllBytes($sourceFile.FullName)
        $sourceHashes[$relativePath] = (Get-FileHash -LiteralPath $sourceFile.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
        $nameBytes = [Text.Encoding]::UTF8.GetBytes($relativePath)
        $fingerprint.AppendData([BitConverter]::GetBytes([long]$nameBytes.Length))
        $fingerprint.AppendData($nameBytes)
        $fingerprint.AppendData([BitConverter]::GetBytes([long]$contents.Length))
        $fingerprint.AppendData($contents)
    }
    # The deployment also writes this SDK image, so include it without storing
    # a machine-specific external path in the workspace source-file manifest.
    $sdkBootBytes = [IO.File]::ReadAllBytes($sdkBootApp0)
    $sdkBootLabel = [Text.Encoding]::UTF8.GetBytes('@sdk/boot_app0.bin')
    $fingerprint.AppendData([BitConverter]::GetBytes([long]$sdkBootLabel.Length))
    $fingerprint.AppendData($sdkBootLabel)
    $fingerprint.AppendData([BitConverter]::GetBytes([long]$sdkBootBytes.Length))
    $fingerprint.AppendData($sdkBootBytes)
    $sdkBootHash = [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($sdkBootBytes)).ToLowerInvariant()
    $bundleHash = [Convert]::ToHexString($fingerprint.GetHashAndReset()).ToLowerInvariant()
    $fingerprint.Dispose()
    [pscustomobject]@{ hashes = $sourceHashes; bundle_hash = $bundleHash; sdk_boot_hash = $sdkBootHash; sdk_boot_bytes = $sdkBootBytes.Length }
}
$sourcesBefore = Get-SourceSnapshot
$buildInfo = Join-Path $output 'build_info.json'
if (Test-Path -LiteralPath $buildInfo) { Remove-Item -LiteralPath $buildInfo }
& $ArduinoCli --config-file $config compile --fqbn $fqbn --libraries $sharedLibraries --build-property 'build.partitions=huge_app' --build-property "compiler.c.elf.extra_flags=$bootstrapLinkerFlags" --build-property "compiler.cpp.extra_flags=$transportDefine" --build-property "compiler.c.extra_flags=$transportDefine" --build-path (Join-Path $output 'cache') --output-dir $output $PSScriptRoot 2>&1 |
    Tee-Object -FilePath (Join-Path $output 'compile.log')
if ($LASTEXITCODE -ne 0) { throw 'Manual drive sketch compilation failed.' }
$sourcesAfter = Get-SourceSnapshot
if ($sourcesBefore.bundle_hash -ne $sourcesAfter.bundle_hash) {
    throw 'Sources changed while compiling; no valid manifest was generated. Rebuild after source changes finish.'
}
$hashes = [ordered]@{}
foreach ($binary in Get-ChildItem -LiteralPath $output -Filter '*.bin' -File) {
    $hashes[$binary.Name] = (Get-FileHash -LiteralPath $binary.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
}
[ordered]@{
    profile = 'xbox-manual'
    telemetry_transport = $Transport
    firmware_version = if ($espNowProfile) { 38 } else { 19 }
    espnow_power_save = if ($espNowProfile) { 'Arduino default unchanged; actual power-save mode/channel sampled once at initialization, timing diagnostics enabled' } else { $null }
    compiler_cpp_extra_flags = $transportDefine
    compiler_c_extra_flags = $transportDefine
    telemetry_radio_channel = if ($espNowProfile) { 6 } else { $null }
    telemetry_serves_http = !$espNowProfile
    espnow_snapshot_deadline_ms = if ($espNowProfile) { 100 } else { $null }
    espnow_delivery = if ($espNowProfile) { 'unicast 08:d1:f9:a3:95:98; MAC acknowledgment; one outstanding packet' } else { $null }
    espnow_publication_families = if ($espNowProfile) { 'core/navigation nominal 200 ms; route priority on revision and 1000 ms refresh; status 2000 ms; no consecutive auxiliary substitutions; independent genuine source ages' } else { $null }
    lidar_transport = if ($espNowProfile) { 'independent kind2 binary 505-byte cloud / 37-byte status, three original pose witnesses; core schedule retained; one nonblocking fragment in idle radio intervals, 300 ms publication deadline' } else { $null }
    lidar_sensor_commands = if ($espNowProfile) { 'C1 START/STOP/RENEW; independent sensor lease; no motor ownership or deadman renewal' } else { $null }
    fqbn = $fqbn
    core_version = $coreVersion
    esp_idf_version = $sdkVersion
    wifi_software_coexistence_enabled = [bool]$coexistenceValues[0]
    wifi_buffer_profile = 'Arduino dynamic default (static buffers disabled)'
    sdk_configurations_checked = $sdkConfigurations.Count
    sdk_version_header_sha256 = (Get-FileHash -LiteralPath $sdkVersionHeader -Algorithm SHA256).Hash.ToLowerInvariant()
    sdk_boot_app0_sha256 = $sourcesBefore.sdk_boot_hash
    sdk_boot_app0_bytes = $sourcesBefore.sdk_boot_bytes
    sdk_configurations_sha256 = $sdkConfigurationHashes
    flash_size = $FlashSize.Replace('M', 'MB')
    build_partitions = 'huge_app'
    linker_extra_flags = $bootstrapLinkerFlags
    startup_order = if ($espNowProfile) { 'Arduino initialization once, Wi-Fi STA fixed channel 6 and ESP-NOW before Bluetooth, no AP or HTTP server, original Bluepad32 bootstrap' } else { 'Arduino initialization once, boot-time Wi-Fi STA-first when locally configured otherwise protected AP (STA timeout falls back to AP), original Bluepad32 bootstrap' }
    arduino_initialization_wrapped_once = $true
    original_bluepad32_bootstrap_preserved = $true
    gap_connect_observer_preserves_arguments_and_result = $true
    uart2_baud = if ($espNowProfile) { 460800 } else { 115200 }
    lidar_uart_backlog_bytes = if ($espNowProfile) { 2048 } else { 512 }
    lidar_uart_backlog_wire_ms = 512.0 * 10000.0 / 115200.0
    uart2_rx_gpio = 16
    uart2_tx_gpio = 17
    normal_reference_rpm = 80
    maximum_reference_rpm = 330
    high_mode_percent = 100
    high_mode_output_limit = 1.0
    full_power_button = 'Y'
    full_power_protocol_flag = 8
    waypoint_capture_button = 'X'
    waypoint_capture_pose_max_age_ms = if ($espNowProfile) { 30 } else { 150 }
    waypoint_capture_history = if ($espNowProfile) { 1 } else { 8 }
    waypoint_capture_is_motion_command = $false
    waypoint_storage = if ($espNowProfile) { 'STM32 authoritative session RAM, 32 points' } else { 'legacy navigation capture' }
    autonomous_route = if ($espNowProfile) { 'Xbox LB: last-to-first transfer, ordered complete circuit, first-point heading' } else { $null }
    autonomous_requires_rb = if ($espNowProfile) { $false } else { $true }
    manual_requires_rb = $true
    runtime_periodic_serial_logging = !$espNowProfile
    xbox_stable_input_liveness = 'Validated BLE owner/generation, supervision <=500 ms and independent BT loop <=200 ms; P/G token is BT loop timestamp; HID sequence stays observational for held/automatic input'
    xbox_pad_diagnostics_bound_bytes = 80
    waypoint_coordinate_limit_mm = 100000
    waypoint_taught_length_limit_mm = 200000
    autonomous_direct_return_limit_mm = 100000
    autonomous_xbox_reference_percent_of_full_manual = if ($espNowProfile) { 80 } else { $null }
    autonomous_xbox_cruise_mps = if ($espNowProfile) { 0.9399645 } else { $null }
    autonomous_xbox_wheel_reference_limit_rpm = if ($espNowProfile) { 264 } else { $null }
    autonomous_xbox_output_limit = if ($espNowProfile) { 0.85 } else { $null }
    autonomous_xbox_approach_speed_mps = if ($espNowProfile) { 0.25 } else { $null }
    autonomous_xbox_linear_accel_mps2 = if ($espNowProfile) { 0.25 } else { $null }
    autonomous_xbox_turn_rate_rad_s = if ($espNowProfile) { 0.30 } else { $null }
    autonomous_xbox_turn_accel_rad_s2 = if ($espNowProfile) { 0.60 } else { $null }
    navigation_telemetry_rpm_limit_milli = 264000
    navigation_distance_telemetry_limit_mm = 400000
    legacy_path_config_speed_limit_mm_s = 120
    autonomous_runtime_limit_ms = 1800000
    legacy_path_runtime_limit_ms = 180000
    route_chunk_wire_bound_bytes = 192
    espnow_snapshot_bound_bytes = if ($espNowProfile) { 4070 } else { $null }
    boot_version_json_bound_bytes = 32
    source_sha256 = $sourcesBefore.hashes['esp32/manual_drive/manual_drive.ino']
    source_bundle_sha256 = $sourcesBefore.bundle_hash
    source_files_sha256 = $sourcesBefore.hashes
    source_pre_post_verified = $true
    binaries_sha256 = $hashes
} | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $buildInfo -Encoding utf8
Write-Host "Build complete. Artifacts at $output"
